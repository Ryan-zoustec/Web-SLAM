// 用伺服器上的 AI 深度模型（depth-server/）估計「SLAM 單位 → 公尺」的比例。
// 單眼 SLAM 沒有真實尺度；把平面上已知的 SLAM 點投到同一張畫面，
// 比較「SLAM 算的距離」與「AI 預測的公尺深度」，多次取中位數就是尺度。
// 非同步、低頻率（約 1.5 秒一次），伺服器慢或斷線都不影響追蹤。
import * as THREE from 'three';

const STORE_KEY = 'webslam.depthApi';

// 網址 ?depth=https://… 設定並記住；?depth=off 清除
export function resolveDepthUrl(params) {
  const p = params.get('depth');
  try {
    if (p === 'off') localStorage.removeItem(STORE_KEY);
    else if (p) localStorage.setItem(STORE_KEY, p);
    return p === 'off' ? null : p || localStorage.getItem(STORE_KEY);
  } catch {
    return p && p !== 'off' ? p : null;
  }
}

export class DepthScale {
  constructor(baseUrl, { intervalMs = 800, longSide = 518 } = {}) {
    this.url = baseUrl ? baseUrl.replace(/\/+$/, '') : null;
    this.intervalMs = intervalMs;
    this.longSide = longSide;
    this.canvas = document.createElement('canvas');
    this.ctx = this.canvas.getContext('2d');
    this.busy = false;
    this.lastShot = 0;
    this.lastMs = null; // 伺服器處理時間
    this.lastRoundTrip = null; // 來回時間
    this.error = null;
    this.reset();
  }

  get enabled() {
    return !!this.url;
  }

  // 新地圖（追蹤重建）尺度不同，要重新估
  reset() {
    this.ratios = [];
    this.batches = 0; // 這段時間內成功的深度請求數（不同畫面）
    this.scale = null; // 公尺 / SLAM 單位
    this.epoch = (this.epoch || 0) + 1; // 地圖尺度改變後，還在路上的舊量測要丟掉
  }

  // 地圖被乘上 s 之後：已累積的量測換算成新單位繼續用（不清空，讓估計越來越穩），還在路上的舊量測丟掉
  rescaled(s) {
    this.ratios = this.ratios.map((r) => r / s);
    if (this.scale) this.scale /= s;
    this.epoch = (this.epoch || 0) + 1;
  }

  // 現在該不該拍一張（在送畫面給 SLAM 的同時呼叫，確保畫面與姿態是同一幀）
  due(now) {
    return this.enabled && !this.busy && now - this.lastShot > this.intervalMs;
  }

  // 拍下這一幀（裁切成與 SLAM 處理畫面相同的範圍）
  capture(video, crop, now = performance.now()) {
    const k = this.longSide / Math.max(crop.sw, crop.sh);
    this.canvas.width = Math.round(crop.sw * k);
    this.canvas.height = Math.round(crop.sh * k);
    this.ctx.drawImage(video, crop.sx, crop.sy, crop.sw, crop.sh, 0, 0, this.canvas.width, this.canvas.height);
    this.lastShot = now;
  }

  // 用這一幀的 SLAM 相機與平面上的 SLAM 點送出查詢
  async request(slamCam, worldPoints) {
    if (this.busy || !this.enabled) return;
    const cam = slamCam.clone(); // 記下這一刻的姿態，結果回來時相機已經移動
    cam.updateMatrixWorld();
    const fwd = new THREE.Vector3(0, 0, -1).applyQuaternion(cam.quaternion);
    const pts = [];
    for (const p of worldPoints) {
      const ndc = p.clone().project(cam);
      const slamDepth = p.clone().sub(cam.position).dot(fwd);
      if (slamDepth <= 0 || Math.abs(ndc.x) > 0.9 || Math.abs(ndc.y) > 0.9) continue;
      pts.push({ u: (ndc.x + 1) / 2, v: (1 - ndc.y) / 2, slamDepth });
      if (pts.length >= 12) break;
    }
    if (!pts.length) return;

    this.busy = true;
    const epoch = this.epoch;
    const t0 = performance.now();
    try {
      const blob = await new Promise((res) => this.canvas.toBlob(res, 'image/jpeg', 0.8));
      const q = pts.map((p) => `${p.u.toFixed(4)},${p.v.toFixed(4)}`).join(';');
      const resp = await fetch(`${this.url}/depth?points=${encodeURIComponent(q)}`, {
        method: 'POST',
        headers: { 'Content-Type': 'image/jpeg' },
        body: blob,
      });
      if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
      const data = await resp.json();
      this.lastMs = data.ms;
      this.lastRoundTrip = performance.now() - t0;
      this.error = null;
      if (epoch !== this.epoch) return; // 量測期間地圖被縮放或重建過
      this.batches++;
      data.depths.forEach((m, i) => {
        if (typeof m === 'number' && m > 0.05 && m < 20) this.ratios.push(m / pts[i].slamDepth);
      });
      if (this.ratios.length > 60) this.ratios.splice(0, this.ratios.length - 60);
      if (this.ratios.length >= 5) {
        const s = [...this.ratios].sort((a, b) => a - b);
        this.scale = s[s.length >> 1];
      }
    } catch (err) {
      this.error = err && err.message ? err.message : String(err);
    } finally {
      this.busy = false;
    }
  }

  // 深度初始化用：另外拍一張（與 SLAM 處理畫面同樣裁切），不影響尺度估計那張
  captureInit(video, crop) {
    if (!this.initCanvas) this.initCanvas = document.createElement('canvas');
    const c = this.initCanvas;
    const k = this.longSide / Math.max(crop.sw, crop.sh);
    c.width = Math.round(crop.sw * k);
    c.height = Math.round(crop.sh * k);
    c.getContext('2d').drawImage(video, crop.sx, crop.sy, crop.sw, crop.sh, 0, 0, c.width, c.height);
    return c;
  }

  // 查一張畫面上多個點的公尺深度。uv：[{u, v}]（0–1）。回傳與 uv 同順序的深度陣列（失敗為 null）
  async depthsAt(canvas, uv) {
    const blob = await new Promise((res) => canvas.toBlob(res, 'image/jpeg', 0.85));
    const q = uv.map((p) => `${p.u.toFixed(4)},${p.v.toFixed(4)}`).join(';');
    const t0 = performance.now();
    const resp = await fetch(`${this.url}/depth?points=${encodeURIComponent(q)}`, {
      method: 'POST',
      headers: { 'Content-Type': 'image/jpeg' },
      body: blob,
    });
    if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
    const data = await resp.json();
    this.lastRoundTrip = performance.now() - t0;
    return data.depths;
  }

  describe() {
    if (!this.enabled) return '';
    if (this.error) return ` · 深度 API 連不上（${this.error}）`;
    if (!this.scale) return ` · 深度估尺度中（${this.ratios.length}／5）`;
    return ` · 1 單位 = ${this.scale.toFixed(2)} m（深度 ${Math.round(this.lastRoundTrip ?? 0)} ms）`;
  }
}
