// 手機動作感測器：提供「重力方向（裝置座標）」與「裝置姿態四元數」。
// 用途：(1) 讓平面法向量對齊重力，修正平面傾斜；(2) 和 SLAM 的旋轉量比對，校正相機視角。
// 桌機或拒絕授權時 available 為 false，其他功能照常運作。
import * as THREE from 'three';

const DEG = Math.PI / 180;
const isIOS = /iP(hone|ad|od)/.test(navigator.userAgent) || (navigator.platform === 'MacIntel' && navigator.maxTouchPoints > 1);

export const sensors = {
  upReady: false, // 重力方向可用
  qReady: false, // 姿態可用
  upDevice: new THREE.Vector3(0, 1, 0), // 「上」在裝置座標的方向（x 右、y 上、z 朝螢幕外）
  q: new THREE.Quaternion(), // 裝置 → 地球座標
  gyroReady: false, // 原始陀螺儀轉速可用（軸向已驗證）
  gyro: [], // 最近的原始轉速 [{ t: 事件時間 ms（performance.now 時間軸）, x, y, z: rad/s（裝置座標） }]
};

// rotationRate 的軸向：規格是 alpha=z、beta=x、gamma=y；iPad Safari 實測是 alpha=x、beta=y、gamma=z（相關 0.98）。
// 先依平台假設，再和 deviceorientation 的姿態變化比對確認（見 checkGyroAxes），對不上就不用原始陀螺儀。
let gyroMap = isIOS ? 'xyz' : 'zxy';
const gyroCheck = { n: 0, ok: 0, lastQ: null, lastT: 0 };

const rawUp = new THREE.Vector3();
let upSamples = 0;
const euler = new THREE.Euler();

// 必須在使用者點擊的同一個事件裡呼叫（iOS 規定）
export function requestSensorPermission() {
  const asks = [];
  if (typeof DeviceMotionEvent !== 'undefined' && DeviceMotionEvent.requestPermission) asks.push(DeviceMotionEvent.requestPermission());
  if (typeof DeviceOrientationEvent !== 'undefined' && DeviceOrientationEvent.requestPermission) asks.push(DeviceOrientationEvent.requestPermission());
  return Promise.allSettled(asks);
}

export function startSensors() {
  window.addEventListener('devicemotion', (e) => {
    const r = e.rotationRate;
    if (r && r.alpha != null) {
      const k = DEG;
      const v = gyroMap === 'xyz' ? [r.alpha, r.beta, r.gamma] : [r.beta, r.gamma, r.alpha];
      sensors.gyro.push({ t: e.timeStamp, x: v[0] * k, y: v[1] * k, z: v[2] * k });
      if (sensors.gyro.length > 240) sensors.gyro.splice(0, sensors.gyro.length - 240);
    }
    const a = e.accelerationIncludingGravity;
    if (!a || a.x == null) return;
    // 低通濾波取出重力
    const k = upSamples < 10 ? 0.5 : 0.1;
    rawUp.set(rawUp.x + (a.x - rawUp.x) * k, rawUp.y + (a.y - rawUp.y) * k, rawUp.z + (a.z - rawUp.z) * k);
    upSamples++;
    if (rawUp.length() < 5) return;
    // iOS 與 Android 的正負號相反：AR 使用時手機大致直立，用 y 分量判斷；判斷不了再看平台
    const sign = Math.abs(rawUp.y) > 3 ? Math.sign(rawUp.y) : isIOS ? -1 : 1;
    sensors.upDevice.copy(rawUp).multiplyScalar(sign).normalize();
    sensors.upReady = upSamples > 5;
  });

  window.addEventListener('deviceorientation', (e) => {
    if (e.alpha == null || e.beta == null || e.gamma == null) return;
    // W3C：R = Rz(alpha)·Rx(beta)·Ry(gamma)
    euler.set(e.beta * DEG, e.gamma * DEG, e.alpha * DEG, 'ZXY');
    sensors.q.setFromEuler(euler);
    sensors.qReady = true;
    checkGyroAxes(e.timeStamp);
  });
}

// 兩個姿態之間的相對旋轉（在第一個姿態的本地座標）：回傳角度與轉軸
const _r = new THREE.Quaternion();
export function relativeRotation(q1, q2) {
  _r.copy(q1).invert().multiply(q2);
  if (_r.w < 0) _r.set(-_r.x, -_r.y, -_r.z, -_r.w);
  const angle = 2 * Math.acos(Math.min(1, _r.w));
  const s = Math.sqrt(Math.max(1e-12, 1 - _r.w * _r.w));
  return { angle, axis: new THREE.Vector3(_r.x / s, _r.y / s, _r.z / s) };
}

// 確認原始陀螺儀的軸向：每 0.25 秒比較「陀螺儀積分的轉動」和「姿態的變化」，轉動夠大的區段累計對得上的比例
const _a = new THREE.Vector3();
const _b = new THREE.Vector3();
function checkGyroAxes(now) {
  if (!gyroCheck.lastQ) {
    gyroCheck.lastQ = sensors.q.clone();
    gyroCheck.lastT = now;
    return;
  }
  if (now - gyroCheck.lastT < 250) return;
  const d = gyroDelta(gyroCheck.lastT, now);
  const rel = relativeRotation(gyroCheck.lastQ, sensors.q);
  gyroCheck.lastQ = sensors.q.clone();
  gyroCheck.lastT = now;
  if (!d || rel.angle < 5 * DEG) return;
  const dg = relativeRotation(new THREE.Quaternion(), d);
  _a.copy(rel.axis).multiplyScalar(rel.angle);
  _b.copy(dg.axis).multiplyScalar(dg.angle);
  gyroCheck.n++;
  if (_a.angleTo(_b) < 25 * DEG && Math.abs(dg.angle / rel.angle - 1) < 0.35) gyroCheck.ok++;
  else if (gyroCheck.n - gyroCheck.ok >= 4 && gyroCheck.ok < gyroCheck.n / 2) {
    // 對不上：換另一種軸向再試一次；兩種都不行就不用原始陀螺儀
    gyroMap = gyroMap === 'xyz' ? 'zxy' : 'xyz';
    sensors.gyro.length = 0;
    gyroCheck.n = gyroCheck.ok = 0;
    gyroCheck.swaps = (gyroCheck.swaps || 0) + 1;
  }
  sensors.gyroReady = gyroCheck.ok >= 3 && gyroCheck.ok >= gyroCheck.n * 0.7 && (gyroCheck.swaps || 0) < 2;
}

// 兩個時間點之間的轉動（裝置座標，前一刻 → 後一刻）：把這段時間內每一筆轉速乘上它涵蓋的時間累乘起來。
// 資料不夠蓋住這段時間就回傳 null（呼叫端改用姿態相減）。
const _w = new THREE.Vector3();
const _dq = new THREE.Quaternion();
export function gyroDelta(t0, t1) {
  const g = sensors.gyro;
  if (g.length < 2 || !(t1 > t0) || g[g.length - 1].t < t1 - 40 || g[0].t > t0) return null;
  const out = new THREE.Quaternion();
  for (let i = 1; i < g.length; i++) {
    const a = Math.max(g[i - 1].t, t0);
    const b = Math.min(g[i].t, t1);
    if (b <= a) continue;
    const dt = (b - a) / 1000;
    _w.set(g[i].x, g[i].y, g[i].z);
    const ang = _w.length() * dt;
    if (ang > 1e-9) out.multiply(_dq.setFromAxisAngle(_w.normalize(), ang));
  }
  // 最後一筆之後到 t1 的一小段，沿用最後的轉速
  const last = g[g.length - 1];
  if (t1 > last.t) {
    _w.set(last.x, last.y, last.z);
    const ang = _w.length() * ((t1 - last.t) / 1000);
    if (ang > 1e-9) out.multiply(_dq.setFromAxisAngle(_w.normalize(), ang));
  }
  return out;
}
