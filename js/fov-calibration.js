// 原地轉動校正視角：使用者原地慢慢左右（或上下）轉動手機約數秒。
// 原理：純轉動時，畫面整體平移量 Δx（像素）≈ 焦距 f × tan(轉動角 θ)。
//   θ 由陀螺儀（裝置姿態）量得，Δx 由相鄰畫面的「欄亮度輪廓」互相關求出 → f = |Δx| / tan|θ|。
// 不需要 SLAM，也不需要初始化，取多筆樣本的中位數。
import { plausibleFocal } from './fov-presets.js';
import { relativeRotation } from './sensors.js';

const DEG = Math.PI / 180;
const LONG = 320; // 校正用影像長邊（像素）

// 取中間 60% 範圍的欄平均（或列平均），再取差分強調邊緣
function profiles(img, w, h) {
  const d = img.data;
  const col = new Float32Array(w);
  const row = new Float32Array(h);
  const y0 = Math.floor(h * 0.2);
  const y1 = Math.ceil(h * 0.8);
  const x0 = Math.floor(w * 0.2);
  const x1 = Math.ceil(w * 0.8);
  for (let y = 0; y < h; y++) {
    for (let x = 0; x < w; x++) {
      const i = (y * w + x) * 4;
      const l = d[i] * 0.299 + d[i + 1] * 0.587 + d[i + 2] * 0.114;
      if (y >= y0 && y < y1) col[x] += l;
      if (x >= x0 && x < x1) row[y] += l;
    }
  }
  const diff = (a) => {
    const o = new Float32Array(a.length - 1);
    for (let i = 0; i < o.length; i++) o[i] = a[i + 1] - a[i];
    return o;
  };
  return { col: diff(col), row: diff(row) };
}

// 一維互相關找位移（b 相對 a 的位移，正值 = 往右／往下），含次像素拋物線修正
function bestShift(a, b, maxS) {
  let best = -Infinity;
  let bestS = 0;
  const scores = new Map();
  for (let s = -maxS; s <= maxS; s++) {
    let sab = 0;
    let saa = 0;
    let sbb = 0;
    for (let i = maxS; i < a.length - maxS; i++) {
      const x = a[i];
      const y = b[i + s];
      sab += x * y;
      saa += x * x;
      sbb += y * y;
    }
    const ncc = sab / Math.sqrt(saa * sbb + 1e-9);
    scores.set(s, ncc);
    if (ncc > best) {
      best = ncc;
      bestS = s;
    }
  }
  const l = scores.get(bestS - 1);
  const r = scores.get(bestS + 1);
  let sub = 0;
  if (l !== undefined && r !== undefined) {
    const den = l - 2 * best + r;
    if (Math.abs(den) > 1e-9) sub = (0.5 * (l - r)) / den;
  }
  return { shift: bestS + sub, score: best, atEdge: Math.abs(bestS) >= maxS };
}

// 回傳 { fNorm, samples } 或 null（使用者略過或樣本不足）
export function runRotationCalibration({ video, sensors, ui, minSamples = 20, timeoutMs = 15000 }) {
  return new Promise((resolve) => {
    const vw = video.videoWidth;
    const vh = video.videoHeight;
    const w = vw >= vh ? LONG : Math.round((LONG * vw) / vh);
    const h = vw >= vh ? Math.round((LONG * vh) / vw) : LONG;
    const canvas = document.createElement('canvas');
    canvas.width = w;
    canvas.height = h;
    const ctx = canvas.getContext('2d', { willReadFrequently: true });

    const fs = []; // 每筆樣本解出的焦距（像素）
    let key = null; // 參考畫面 { prof, q }
    let done = false;
    const t0 = performance.now();

    const finish = (ok) => {
      if (done) return;
      done = true;
      clearInterval(timer);
      ui.scan.onDone = null;
      ui.scan.setButton('完成掃描');
      if (!ok || fs.length < minSamples * 0.6) return resolve(null);
      const sorted = [...fs].sort((a, b) => a - b);
      const f = sorted[sorted.length >> 1];
      const fNorm = f / LONG;
      // 合理範圍：等效焦距約 15–42 mm
      resolve(plausibleFocal(fNorm) ? { fNorm, samples: fs.length } : null); // 不合理的結果不採用
    };

    ui.scan.show();
    ui.scan.setButton('略過');
    ui.scan.onDone = () => finish(false);
    ui.setStatus('校正鏡頭視角：對著遠處，以手機本身為軸轉動（轉手腕，不要轉身體）');
    ui.scan.set(0, `對著遠處轉手腕，慢慢左右轉（0／${minSamples}）`, true);

    const timer = setInterval(() => {
      if (done || video.readyState < 2 || !sensors.qReady) return;
      ctx.drawImage(video, 0, 0, w, h);
      const prof = profiles(ctx.getImageData(0, 0, w, h), w, h);
      const q = sensors.q.clone();
      if (!key) {
        key = { prof, q };
        return;
      }
      const rel = relativeRotation(key.q, q);
      if (rel.angle < 2 * DEG) return; // 轉動量還太小，繼續等
      // 轉動向量（裝置座標）：y 軸 = 左右轉 → 畫面水平移動；x 軸 = 上下轉 → 畫面垂直移動
      const rx = rel.axis.x * rel.angle;
      const ry = rel.axis.y * rel.angle;
      const rz = rel.axis.z * rel.angle;
      if (rel.angle < 12 * DEG) {
        if (Math.abs(ry) > 2 * DEG && Math.abs(rx) < 0.35 * Math.abs(ry) && Math.abs(rz) < 0.35 * Math.abs(ry)) {
          const s = bestShift(key.prof.col, prof.col, Math.min(60, Math.floor(prof.col.length * 0.25)));
          if (s.score > 0.6 && !s.atEdge && Math.abs(s.shift) > 1) fs.push(Math.abs(s.shift) / Math.tan(Math.abs(ry)));
        } else if (Math.abs(rx) > 2 * DEG && Math.abs(ry) < 0.35 * Math.abs(rx) && Math.abs(rz) < 0.35 * Math.abs(rx)) {
          const s = bestShift(key.prof.row, prof.row, Math.min(60, Math.floor(prof.row.length * 0.25)));
          if (s.score > 0.6 && !s.atEdge && Math.abs(s.shift) > 1) fs.push(Math.abs(s.shift) / Math.tan(Math.abs(rx)));
        }
      }
      key = { prof, q }; // 下一段從這張開始
      ui.scan.set(Math.min(1, fs.length / minSamples), `對著遠處轉手腕，慢慢左右轉（${fs.length}／${minSamples}）`, true);
      if (fs.length >= minSamples) finish(true);
      else if (performance.now() - t0 > timeoutMs) finish(true);
    }, 50);
  });
}
