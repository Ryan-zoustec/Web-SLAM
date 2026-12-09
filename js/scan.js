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
  add(forward, up) {
    if (!this.up) this.up = up.clone();
    const f = forward.clone().addScaledVector(this.up, -forward.dot(this.up));
    if (f.length() < 0.25) return; // 幾乎垂直朝下/朝上時不算方向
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

// 把很多次「單幀平面估計」融合成一個穩定的平面：n·x = d
// 有重力方向時，只收接近水平的平面並把法向量往重力拉；沒有時用多數決。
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
  }
  get ready() {
    return this.normal !== null && this.inliers >= 4;
  }

  // p: 平面上一點、n: 法向量、up: 世界座標的上方（可為 null）、camPos: 相機位置
  add(p, n, up, camPos) {
    n = n.clone().normalize();
    if (up) {
      if (n.dot(up) < 0) n.negate();
      if (n.angleTo(up) > 25 * DEG) return false; // 不是水平面（牆面等），丟掉
    } else if (camPos && n.dot(camPos.clone().sub(p)) < 0) {
      n.negate(); // 法向量朝向相機那一側
    }
    this.samples.push({ p: p.clone(), n });
    if (this.samples.length > this.max) this.samples.shift();
    this.solve(up);
    return true;
  }

  solve(up) {
    const S = this.samples;
    if (!S.length) return;

    // 1) 法向量：從重力（或平均）出發，取夾角 12° 內的樣本反覆平均
    let ref = up ? up.clone() : S.reduce((a, s) => a.add(s.n), new THREE.Vector3()).normalize();
    let inl = S;
    for (let it = 0; it < 3; it++) {
      inl = S.filter((s) => s.n.angleTo(ref) < 12 * DEG);
      if (!inl.length) return;
      ref = inl.reduce((a, s) => a.add(s.n), new THREE.Vector3()).normalize();
    }
    // 重力先驗：差不到 10° 時，大部分相信重力（單眼 SLAM 的傾斜誤差通常比 IMU 大）
    if (up && ref.angleTo(up) < 10 * DEG) ref.lerp(up, 0.7).normalize();

    // 2) 高度：中位數，再用 MAD 剔除離群（例如地板和桌面混在一起時取多數那層）
    const ds = inl.map((s) => ref.dot(s.p)).sort((a, b) => a - b);
    const med = ds[ds.length >> 1];
    const mad = [...ds].map((x) => Math.abs(x - med)).sort((a, b) => a - b)[ds.length >> 1] || 1e-6;
    const keep = inl.filter((s) => Math.abs(ref.dot(s.p) - med) <= 3 * mad + 1e-6);
    const d = keep.reduce((a, s) => a + ref.dot(s.p), 0) / keep.length;

    this.normal = ref;
    this.d = d;
    this.inliers = keep.length;
    this.center = keep.reduce((a, s) => a.add(s.p), new THREE.Vector3()).divideScalar(keep.length);
    this.center.addScaledVector(ref, d - ref.dot(this.center));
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
