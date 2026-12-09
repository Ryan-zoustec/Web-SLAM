// 掃描階段共用工具：掃描覆蓋角度、平面融合、視角校正。
import * as THREE from 'three';

const DEG = Math.PI / 180;

// 記錄相機朝向在水平面上掃過多少角度（以 10° 為一格）
export class ScanCoverage {
  constructor(targetDeg) {
    this.target = targetDeg;
    this.reset();
  }
  reset() {
    this.bins = new Set();
    this.e1 = null;
    this.up = null;
  }
  // forward：鏡頭朝向；camUp：手機頂端方向（鏡頭朝下時，用手機頂端指的方向當作「面向」）
  add(forward, up, camUp = null) {
    if (!this.up) this.up = up.clone();
    const f = forward.clone().addScaledVector(this.up, -forward.dot(this.up));
    if (camUp) f.add(camUp.clone().addScaledVector(this.up, -camUp.dot(this.up)));
    if (f.length() < 0.25) return;
    f.normalize();
    if (!this.e1) this.e1 = f.clone();
    const e2 = new THREE.Vector3().crossVectors(this.up, this.e1);
    const yaw = Math.atan2(f.dot(e2), f.dot(this.e1));
    this.bins.add(Math.floor((yaw + Math.PI) / (10 * DEG)));
  }
  get degrees() {
    return this.bins.size * 10;
  }
  get ratio() {
    return Math.min(1, this.degrees / this.target);
  }
}

// 把很多次「單幀平面偵測」融合成一個穩定的平面：n·x = d
// 只用 AlvaAR 回傳的「平面內點中心」位置，不用它的旋轉（實測不可靠）：
//   - 有重力方向：法向量 = 重力「上」，高度取各中心點的中位數並剔除離群（地板／桌面取多數那層）
//   - 沒有重力：用 RANSAC 對各中心點擬合平面，再用 PCA 精修；中心點分布夠開（移動過）才算可靠
const _v = new THREE.Vector3();

// 3×3 對稱矩陣最小特徵值對應的特徵向量（Jacobi 法）
function smallestEigenvector(c) {
  const a = [
    [c[0], c[1], c[2]],
    [c[1], c[3], c[4]],
    [c[2], c[4], c[5]],
  ];
  const v = [
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1],
  ];
  for (let sweep = 0; sweep < 20; sweep++) {
    for (const [p, q] of [
      [0, 1],
      [0, 2],
      [1, 2],
    ]) {
      if (Math.abs(a[p][q]) < 1e-12) continue;
      const theta = (a[q][q] - a[p][p]) / (2 * a[p][q]);
      const t = Math.sign(theta || 1) / (Math.abs(theta) + Math.sqrt(theta * theta + 1));
      const cs = 1 / Math.sqrt(t * t + 1);
      const sn = t * cs;
      for (let k = 0; k < 3; k++) {
        const akp = a[k][p];
        const akq = a[k][q];
        a[k][p] = cs * akp - sn * akq;
        a[k][q] = sn * akp + cs * akq;
      }
      for (let k = 0; k < 3; k++) {
        const apk = a[p][k];
        const aqk = a[q][k];
        a[p][k] = cs * apk - sn * aqk;
        a[q][k] = sn * apk + cs * aqk;
      }
      for (let k = 0; k < 3; k++) {
        const vkp = v[k][p];
        const vkq = v[k][q];
        v[k][p] = cs * vkp - sn * vkq;
        v[k][q] = sn * vkp + cs * vkq;
      }
    }
  }
  const ev = [a[0][0], a[1][1], a[2][2]];
  const order = [0, 1, 2].sort((i, j) => ev[i] - ev[j]);
  const vecs = order.map((i) => new THREE.Vector3(v[0][i], v[1][i], v[2][i]).normalize());
  return { vec: vecs[0], vecs, values: order.map((k) => ev[k]) };
}

function fitPlanePCA(points) {
  const m = points.reduce((acc, p) => acc.add(p), new THREE.Vector3()).divideScalar(points.length);
  const c = [0, 0, 0, 0, 0, 0]; // xx xy xz yy yz zz
  for (const p of points) {
    const x = p.x - m.x;
    const y = p.y - m.y;
    const z = p.z - m.z;
    c[0] += x * x;
    c[1] += x * y;
    c[2] += x * z;
    c[3] += y * y;
    c[4] += y * z;
    c[5] += z * z;
  }
  const { vec, vecs, values } = smallestEigenvector(c.map((x) => x / points.length));
  return { normal: vec, major: vecs[2], centroid: m, values };
}

// 固定種子的亂數（平面擬合的隨機取樣）：讓同一支測試影片每次結果一樣；對即時使用沒有差別
let seed = 12345;
function rand() {
  seed = (seed + 0x6d2b79f5) | 0;
  let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
  t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
  return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
}

export class PlaneFusion {
  constructor(maxSamples = 150) {
    this.max = maxSamples;
    this.reset();
  }
  reset() {
    this.samples = [];
    this.normal = null;
    this.d = 0;
    this.center = new THREE.Vector3();
    this.inliers = 0;
    this.received = 0; // 收到的平面偵測次數
    this.mode = null; // 'gravity' | 'fit' | 'line+prior'
    this.prior = null; // 沒有重力時的法向量先驗
  }
  get ready() {
    return this.normal !== null && this.inliers >= 4;
  }

  // p: 這次偵測的平面內點中心、up: 世界座標的上方（可為 null）、camPos: 相機位置
  add(p, up, camPos) {
    if (![p.x, p.y, p.z].every(Number.isFinite)) return false;
    this.received++;
    const c = camPos ? camPos.clone() : new THREE.Vector3();
    this.samples.push({ p: p.clone(), c, dist: camPos ? camPos.distanceTo(p) : 1 });
    if (this.samples.length > this.max) this.samples.shift();
    this.solve(up);
    return true;
  }

  solve(up) {
    const S = this.samples;
    const dists = S.map((s) => s.dist).sort((a, b) => a - b);
    const scale = dists[dists.length >> 1] || 1; // 場景尺度（相機到平面的典型距離）
    let n;

    if (up) {
      n = up.clone().normalize();
      this.mode = 'gravity';
    } else if (this.prior) {
      // 沒有重力感測器：假設使用者照提示「鏡頭朝下」看著平面，法向量 ≈ 平均視線的反方向。
      // （實測 AlvaAR 的平面旋轉與中心點分布都不足以可靠地擬合方向）
      n = this.prior.clone().normalize();
      this.mode = 'view';
    } else {
      // 備用：RANSAC 對中心點擬合
      if (S.length < 6) return;
      const tol = 0.03 * scale;
      let best = null;
      let bestCount = 0;
      for (let it = 0; it < 80; it++) {
        const a = S[(rand() * S.length) | 0].p;
        const b = S[(rand() * S.length) | 0].p;
        const cc = S[(rand() * S.length) | 0].p;
        const cand = _v.subVectors(b, a).clone().cross(cc.clone().sub(a));
        if (cand.length() < 1e-4 * scale * scale) continue; // 三點幾乎共線
        cand.normalize();
        const count = S.reduce((k, s) => k + (Math.abs(cand.dot(s.p) - cand.dot(a)) < tol ? 1 : 0), 0);
        if (count > bestCount) {
          bestCount = count;
          best = { n: cand, a: a.clone() };
        }
      }
      if (!best || bestCount < 5) return;
      const inl = S.filter((s) => Math.abs(best.n.dot(s.p) - best.n.dot(best.a)) < tol).map((s) => s.p);
      const fit = fitPlanePCA(inl);
      if (fit.values[1] > 0.15 * fit.values[2]) {
        // 中心點在平面上往兩個方向都散開：平面方向可以直接擬合
        n = fit.normal;
        this.mode = 'fit';
      } else {
        // 中心點大致沿一條線（只往一個方向移動）：那條線一定在平面上，
        // 剩下的傾斜角用先驗補（AlvaAR 初始化時鏡頭朝下 → 平面法向量 ≈ 世界 +Z）
        const prior = this.prior || new THREE.Vector3(0, 0, 1);
        n = prior.clone().addScaledVector(fit.major, -prior.dot(fit.major));
        if (n.lengthSq() < 1e-6) return;
        n.normalize();
        this.mode = 'line+prior';
      }
    }

    // 法向量朝向相機那一側（相機一定在它看著的平面上方）
    if (this.mode === 'fit' || this.mode === 'line+prior') {
      const side = S.reduce((acc, s) => acc + n.dot(_v.subVectors(s.c, s.p)), 0);
      if (side < 0) n.negate();
    }

    // 高度：中位數，再剔除離群；容許誤差至少是相機距離的 5%
    const ds = S.map((s) => n.dot(s.p)).sort((a, b) => a - b);
    const med = ds[ds.length >> 1];
    const mad = ds.map((x) => Math.abs(x - med)).sort((a, b) => a - b)[ds.length >> 1];
    const tol = Math.max(3 * mad, 0.05 * scale);
    const keep = S.filter((s) => Math.abs(n.dot(s.p) - med) <= tol);
    if (!keep.length) return;

    this.normal = n;
    this.d = keep.reduce((a, s) => a + n.dot(s.p), 0) / keep.length;
    this.inliers = keep.length;
    this.center = keep.reduce((a, s) => a.add(s.p), new THREE.Vector3()).divideScalar(keep.length);
    this.center.addScaledVector(n, this.d - n.dot(this.center));
  }

  // 射線與平面交點（沒有交點回傳 null）
  intersect(origin, dir) {
    if (!this.normal) return null;
    const den = this.normal.dot(dir);
    if (Math.abs(den) < 1e-6) return null;
    const t = (this.d - this.normal.dot(origin)) / den;
    return t > 0 ? origin.clone().addScaledVector(dir, t) : null;
  }

  project(p) {
    return p.clone().addScaledVector(this.normal, this.d - this.normal.dot(p));
  }
}

// 用 IMU 的旋轉角度校正 SLAM 的焦距：
// 焦距猜錯時，SLAM 估的「上下左右轉動」角度會等比例偏差：θ_slam / θ_imu ≈ f_真 / f_猜
export class FocalCalibrator {
  constructor() {
    this.samples = [];
    this.ratios = [];
  }
  add(slamQ, imuQ, relativeRotation) {
    const cur = { s: slamQ.clone(), i: imuQ.clone() };
    // 和 8～45 個樣本前比較，角度要夠大（12°～60°）才有意義
    for (let k = 8; k <= 45 && k <= this.samples.length; k += 6) {
      const old = this.samples[this.samples.length - k];
      const ri = relativeRotation(old.i, cur.i);
      if (ri.angle < 12 * DEG || ri.angle > 60 * DEG) continue;
      if (Math.abs(ri.axis.z) > 0.5) continue; // 以「繞鏡頭軸旋轉」為主的動作跟焦距無關，略過
      const rs = relativeRotation(old.s, cur.s);
      const r = rs.angle / ri.angle;
      if (r > 0.6 && r < 1.6) this.ratios.push(r);
    }
    this.samples.push(cur);
    if (this.samples.length > 60) this.samples.shift();
    if (this.ratios.length > 400) this.ratios.splice(0, this.ratios.length - 400);
  }
  get count() {
    return this.ratios.length;
  }
  // 焦距修正倍率（中位數）
  get ratio() {
    if (this.ratios.length < 15) return null;
    const s = [...this.ratios].sort((a, b) => a - b);
    return s[s.length >> 1];
  }
}

// AlvaAR 的 fov 參數 → 焦距（像素），與 alva_ar.js 的 getCameraIntrinsics 相同
export function alvaFocal(width, height, fov) {
  const aspect = width / height;
  const fovH = width > height ? fov * aspect : fov;
  const fovV = width > height ? fov : fov * aspect;
  const fx = (width * 0.5) / Math.tan((fovH * 0.5) * DEG);
  const fy = (height * 0.5) / Math.tan((fovV * 0.5) * DEG);
  return Math.min(fx, fy);
}

// 反推：要得到某個焦距，AlvaAR 的 fov 參數該填多少（焦距隨 fov 遞減，用二分法）
export function alvaFovForFocal(width, height, focal) {
  let lo = 10;
  let hi = 150;
  for (let i = 0; i < 50; i++) {
    const mid = (lo + hi) / 2;
    if (alvaFocal(width, height, mid) > focal) lo = mid;
    else hi = mid;
  }
  return (lo + hi) / 2;
}
