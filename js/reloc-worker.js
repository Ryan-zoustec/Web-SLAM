// 重新定位 Worker（一般 Worker，非 module）：用「放置時拍下的參考畫面」把模型抓回原位。
// 原理：模型放在平面上；平面上的點在兩張不同角度的畫面之間，可以用一個單應性矩陣（homography）完全對應。
// 1. 參考畫面：在 3 種尺度下偵測 FAST 角點、算 ORB 描述子（ORB 本身不具尺度不變性，靠多尺度補）
// 2. 查詢畫面：同樣算 ORB，與每張參考畫面做漢明距離最近鄰比對（比例測試）
// 3. RANSAC 求單應性，把參考畫面上的「放置點像素」換算到查詢畫面
// 影像比對函式庫：jsfeat（MIT，https://github.com/inspirit/jsfeat）
self.window = self; // jsfeat 最後會把自己掛到 window 上，Worker 裡沒有 window
// 固定種子的亂數（jsfeat 的 RANSAC 用 Math.random）：同一支測試影片每次比對結果一樣；對即時使用沒有差別
(() => {
  let seed = 98765;
  Math.random = () => {
    seed = (seed + 0x6d2b79f5) | 0;
    let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
})();
importScripts('../vendor/jsfeat/jsfeat-min.js'); // jsfeat（MIT），固定在 4c7b336 版

const MAX_CORNERS = 800;
const DESCR = 32; // ORB 描述子 32 bytes
const refs = new Map(); // id → { kps: [{x,y}], descr: Uint8Array, points: [{x,y}]（[0] = 放置點，[1] = 模型正前方一點） }

// 漢明距離用的 popcount 表
const POP = new Uint8Array(256);
for (let i = 0; i < 256; i++) POP[i] = (i & 1) + POP[i >> 1];

// ORB 需要每個角點的方向：用 intensity centroid（半徑 15）
const U_MAX = new Int32Array([15, 15, 15, 15, 14, 14, 14, 13, 13, 12, 11, 10, 9, 8, 6, 3, 0]);
function icAngle(img, px, py) {
  const w = img.cols;
  const d = img.data;
  const c = (py * w + px) | 0;
  let m01 = 0;
  let m10 = 0;
  for (let u = -15; u <= 15; u++) m10 += u * d[c + u];
  for (let v = 1; v <= 15; v++) {
    let vsum = 0;
    const r = U_MAX[v];
    for (let u = -r; u <= r; u++) {
      const top = d[c + u - v * w];
      const bot = d[c + u + v * w];
      vsum += bot - top;
      m10 += u * (top + bot);
    }
    m01 += v * vsum;
  }
  return Math.atan2(m01, m10);
}

function toGray(rgba, w, h) {
  const gray = new jsfeat.matrix_t(w, h, jsfeat.U8_t | jsfeat.C1_t);
  jsfeat.imgproc.grayscale(rgba, w, h, gray, jsfeat.COLOR_RGBA2GRAY);
  return gray;
}

// FAST 需要一個「最多可能角點數」大小的陣列；重複使用，避免每次配置十幾萬個物件
let pool = [];
function cornerPool(n) {
  while (pool.length < n) pool.push(new jsfeat.keypoint_t(0, 0, 0, 0, -1));
  return pool;
}

// 在一張灰階圖上偵測角點並算 ORB；scale 把座標換回原圖
function detectDescribe(gray, scale) {
  const w = gray.cols;
  const h = gray.rows;
  const blurred = new jsfeat.matrix_t(w, h, jsfeat.U8_t | jsfeat.C1_t);
  jsfeat.imgproc.gaussian_blur(gray, blurred, 5, 0);

  const corners = cornerPool(w * h);
  jsfeat.fast_corners.set_threshold(12);
  let count = jsfeat.fast_corners.detect(blurred, corners, 17); // 留 17 px 邊界給 ORB patch
  // 取分數最高的；複製出來（pool 會被下一次偵測覆寫）
  const best = corners
    .slice(0, count)
    .sort((a, b) => b.score - a.score)
    .slice(0, MAX_CORNERS)
    .map((k) => new jsfeat.keypoint_t(k.x, k.y, k.score, 0, -1));
  count = best.length;
  for (const k of best) k.angle = icAngle(blurred, k.x, k.y);

  const descr = new jsfeat.matrix_t(DESCR, count, jsfeat.U8_t | jsfeat.C1_t);
  if (count) jsfeat.orb.describe(blurred, best, count, descr);
  return {
    kps: best.map((k) => ({ x: k.x * scale, y: k.y * scale })),
    descr: descr.data.slice(0, count * DESCR),
  };
}

function multiScale(gray) {
  const all = { kps: [], descr: [] };
  let cur = gray;
  let scale = 1;
  for (let level = 0; level < 3; level++) {
    const r = detectDescribe(cur, scale);
    all.kps.push(...r.kps);
    all.descr.push(r.descr);
    // 縮成 0.75 倍做下一層
    const nw = Math.round(cur.cols * 0.75);
    const nh = Math.round(cur.rows * 0.75);
    if (nw < 64 || nh < 64) break;
    const next = new jsfeat.matrix_t(nw, nh, jsfeat.U8_t | jsfeat.C1_t);
    jsfeat.imgproc.resample(cur, next, nw, nh);
    scale *= cur.cols / nw;
    cur = next;
  }
  const descr = new Uint8Array(all.kps.length * DESCR);
  let off = 0;
  for (const d of all.descr) {
    descr.set(d, off);
    off += d.length;
  }
  return { kps: all.kps, descr };
}

function hamming(a, ai, b, bi) {
  let d = 0;
  for (let k = 0; k < DESCR; k++) d += POP[a[ai + k] ^ b[bi + k]];
  return d;
}

// 查詢畫面的每個特徵 → 參考畫面最近鄰（比例測試 0.8、距離 < 64）
function matchRef(q, ref) {
  const from = [];
  const to = [];
  const nq = q.kps.length;
  const nr = ref.kps.length;
  for (let i = 0; i < nq; i++) {
    let best = 999;
    let second = 999;
    let bj = -1;
    for (let j = 0; j < nr; j++) {
      const d = hamming(q.descr, i * DESCR, ref.descr, j * DESCR);
      if (d < best) {
        second = best;
        best = d;
        bj = j;
      } else if (d < second) second = d;
    }
    if (bj >= 0 && best < 64 && best < 0.8 * second) {
      from.push(ref.kps[bj]);
      to.push(q.kps[i]);
    }
  }
  return { from, to };
}

function applyH(H, x, y) {
  const d = H.data;
  const z = d[6] * x + d[7] * y + d[8];
  return { x: (d[0] * x + d[1] * y + d[2]) / z, y: (d[3] * x + d[4] * y + d[5]) / z };
}

function findHomography(from, to) {
  const count = from.length;
  if (count < 10) return null;
  const kernel = new jsfeat.motion_model.homography2d();
  const params = new jsfeat.ransac_params_t(4, 4, 0.5, 0.995);
  const model = new jsfeat.matrix_t(3, 3, jsfeat.F32_t | jsfeat.C1_t);
  const mask = new jsfeat.matrix_t(count, 1, jsfeat.U8_t | jsfeat.C1_t);
  const ok = jsfeat.motion_estimator.ransac(params, kernel, from, to, count, model, mask, 1000);
  if (!ok) return null;
  let inliers = 0;
  for (let i = 0; i < count; i++) inliers += mask.data[i];
  return { H: model, inliers, matches: count };
}

self.onmessage = (e) => {
  const m = e.data;
  try {
    if (m.type === 'removeRef') {
      refs.delete(m.id);
      return;
    }

    if (m.type === 'clear') {
      refs.clear();
      return;
    }

    if (m.type === 'addRef') {
      const gray = toGray(new Uint8ClampedArray(m.buffer), m.width, m.height);
      const f = multiScale(gray);
      refs.set(m.id, { ...f, points: m.points });
      self.postMessage({ type: 'refAdded', id: m.id, features: f.kps.length });
      return;
    }

    if (m.type === 'match') {
      const t0 = performance.now();
      const gray = toGray(new Uint8ClampedArray(m.buffer), m.width, m.height);
      const q = detectDescribe(gray, 1);
      let best = null;
      // 只比對指定的參考畫面（主程式輪流送不同批次，避免一次比 40 張太慢）
      const list = m.ids ? m.ids.map((id) => [id, refs.get(id)]).filter((x) => x[1]) : [...refs];
      for (const [id, ref] of list) {
        const { from, to } = matchRef(q, ref);
        const r = findHomography(from, to);
        if (!r) continue;
        // 單應性要合理：放置點換算後在畫面內、局部縮放不極端
        const p0 = ref.points[0];
        const a = applyH(r.H, p0.x, p0.y);
        const ax = applyH(r.H, p0.x + 1, p0.y);
        const ay = applyH(r.H, p0.x, p0.y + 1);
        const det = (ax.x - a.x) * (ay.y - a.y) - (ax.y - a.y) * (ay.x - a.x);
        const localScale = Math.sqrt(Math.abs(det));
        // 放置點可以在畫面外（只要拍到同一個平面，單應性就能推算），但不能離太遠
        const inside = a.x >= -m.width && a.y >= -m.height && a.x < 2 * m.width && a.y < 2 * m.height;
        if (!inside || !(localScale > 0.25 && localScale < 4) || det <= 0) continue;
        if (!best || r.inliers > best.inliers) {
          best = { refId: id, points: ref.points.map((p) => applyH(r.H, p.x, p.y)), inliers: r.inliers, matches: r.matches, localScale };
        }
      }
      self.postMessage({
        type: 'matchResult',
        reqId: m.reqId,
        found: !!best && best.inliers >= 10 && best.inliers >= 0.4 * best.matches,
        ...(best || {}),
        features: q.kps.length,
        ms: performance.now() - t0,
      });
    }
  } catch (err) {
    self.postMessage({ type: 'error', reqId: m.reqId, message: String((err && err.message) || err) });
  }
};
