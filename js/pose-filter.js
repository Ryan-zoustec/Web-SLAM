// 顯示用姿態：把「慢、會抖、晚一步」的 SLAM 姿態，變成「順、即時」的相機姿態。
//   旋轉：SLAM 姿態 × 陀螺儀從那一幀到現在的轉動量（陀螺儀約 60 Hz、幾乎沒有延遲）
//   位置：One Euro 濾波去抖動 + 依速度往前預測到現在（上限 120 ms）
// 這是 ARCore 這類原生 VIO 的簡化版：原生是把 IMU 放進最佳化裡，這裡只在輸出端融合。
import * as THREE from 'three';

// One Euro Filter（Casiez 2012）：靜止時強力平滑、移動快時降低延遲
class OneEuro {
  constructor(minCutoff, beta, dCutoff = 1.0) {
    this.minCutoff = minCutoff;
    this.beta = beta;
    this.dCutoff = dCutoff;
    this.x = null;
    this.dx = 0;
  }
  static alpha(cutoff, dt) {
    const tau = 1 / (2 * Math.PI * cutoff);
    return 1 / (1 + tau / dt);
  }
  filter(value, dt) {
    if (this.x === null) {
      this.x = value;
      return value;
    }
    const d = (value - this.x) / dt;
    this.dx += OneEuro.alpha(this.dCutoff, dt) * (d - this.dx);
    const cutoff = this.minCutoff + this.beta * Math.abs(this.dx);
    this.x += OneEuro.alpha(cutoff, dt) * (value - this.x);
    return this.x;
  }
  reset() {
    this.x = null;
    this.dx = 0;
  }
}

export class PosePredictor {
  constructor() {
    this.fx = new OneEuro(1.2, 0.8);
    this.fy = new OneEuro(1.2, 0.8);
    this.fz = new OneEuro(1.2, 0.8);
    this.reset();
  }

  reset() {
    this.fx.reset();
    this.fy.reset();
    this.fz.reset();
    this.hasPose = false;
    this.pos = new THREE.Vector3(); // 濾波後位置（SLAM 那一幀的時間點）
    this.vel = new THREE.Vector3(); // 每秒位移
    this.q = new THREE.Quaternion(); // SLAM 那一幀的相機旋轉
    this.imuQAtFrame = null; // 那一幀被拍下時的陀螺儀姿態
    this.frameTime = 0; // 那一幀被拍下的時間（performance.now）
    this.lastUpdate = 0;
    this.scale = 1; // 場景尺度，讓濾波參數不受單眼 SLAM 任意尺度影響
  }

  // 每次 SLAM 回傳成功追蹤時呼叫
  update(slamPos, slamQ, imuQ, frameTime, sceneScale) {
    const s = sceneScale || this.scale;
    this.scale = s;
    const dt = this.hasPose ? Math.max(0.005, (frameTime - this.frameTime) / 1000) : 1 / 30;
    const prev = this.pos.clone();
    // 濾波在「場景尺度正規化」後的座標上做
    this.pos.set(this.fx.filter(slamPos.x / s, dt) * s, this.fy.filter(slamPos.y / s, dt) * s, this.fz.filter(slamPos.z / s, dt) * s);
    if (this.hasPose) {
      const v = this.pos.clone().sub(prev).divideScalar(dt);
      this.vel.lerp(v, 0.3);
    }
    this.q.copy(slamQ);
    this.imuQAtFrame = imuQ ? imuQ.clone() : null;
    this.frameTime = frameTime;
    this.hasPose = true;
  }

  // 每次畫面更新時呼叫：算出「現在」該用的相機姿態
  apply(camera, imuQNow, now, { predictPosition = true } = {}) {
    if (!this.hasPose) return;
    // 旋轉：Δ = 那一幀的陀螺儀姿態⁻¹ × 現在的陀螺儀姿態（裝置座標 = 相機本地座標）
    if (this.imuQAtFrame && imuQNow) {
      const delta = this.imuQAtFrame.clone().invert().multiply(imuQNow);
      if (delta.w < 0) delta.set(-delta.x, -delta.y, -delta.z, -delta.w);
      const angle = 2 * Math.acos(Math.min(1, delta.w));
      // 異常大的跳動（感測器校正、指南針修正）就不用
      camera.quaternion.copy(angle < 0.6 ? this.q.clone().multiply(delta) : this.q);
    } else {
      camera.quaternion.copy(this.q);
    }
    // 位置：往前預測到現在。
    // 單眼 SLAM 在鏡頭前後方向（靠近、拉遠）的位置估計最不穩，速度也最抖；
    // 直接外插會把抖動放大成模型前後滑動，所以前後分量只保留 30%，左右上下照常預測。
    const ahead = predictPosition ? Math.min(0.12, Math.max(0, (now - this.frameTime) / 1000)) : 0;
    const fwd = new THREE.Vector3(0, 0, -1).applyQuaternion(this.q);
    const vf = this.vel.dot(fwd);
    const vPred = this.vel.clone().addScaledVector(fwd, -vf * 0.7);
    camera.position.copy(this.pos).addScaledVector(vPred, ahead);
    camera.updateMatrixWorld();
  }
}
