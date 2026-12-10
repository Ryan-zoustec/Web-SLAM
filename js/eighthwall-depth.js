// 8th Wall 版的 AI 深度量測：量出 8th Wall 世界的「1 單位 = 幾公尺」，以及它在移動中有沒有漂移。
// 相機畫面來自 8th Wall 公開的 CameraPixelArray 模組（不拆解引擎）；深度來自本機的深度 API（Depth Anything V2）。
//
// 做法：每 ~0.8 秒取一張相機畫面，同時在畫面上幾個點做 8th Wall hit-test 得到該點在 8th Wall 世界的位置，
// 算出它在相機前方的深度（單位）；AI 回傳同一點的公尺深度 → 比值 = 公尺／單位。取中位數，記錄變化。

export class EighthWallDepth {
  constructor(url, { intervalMs = 800 } = {}) {
    this.url = url ? url.replace(/\/+$/, '') : null;
    this.intervalMs = intervalMs;
    this.busy = false;
    this.lastShot = 0;
    this.samples = []; // { t, r }（每筆是一個點的比值）
    this.scale = null; // 公尺／單位（最近 40 筆中位數）
    this.firstScale = null; // 第一次穩定的值（看漂移用）
    this.batches = 0;
    this.error = null;
    this.rtt = null;
    this.orientationWarn = false;
    this.canvas = document.createElement('canvas');
    this.why = '等待畫面'; // 目前沒量的原因（顯示在狀態列）
    this.sent = 0;
  }

  get enabled() {
    return !!this.url;
  }

  // 每一格呼叫：cpa = processCpuResult.camerapixelarray；hitTest(x, y) 回傳 8th Wall 世界座標或 null
  maybeCapture(cpa, camera, hitTest) {
    if (!this.enabled || this.busy) return;
    const now = performance.now();
    if (now - this.lastShot < this.intervalMs) return;
    this.lastShot = now;
    if (typeof cpa === 'function') cpa = cpa(); // 備用來源：從 three.js 相機材質讀回（見 eighthwall-mode.js）
    if (!cpa || !cpa.pixels) {
      this.why = `沒有收到相機像素${this.debugKeys ? `（引擎給的欄位：${this.debugKeys}）` : ''}`;
      return;
    }

    const cols = cpa.cols;
    const rows = cpa.rows;
    const portraitScreen = innerHeight > innerWidth;
    if (portraitScreen !== rows > cols) {
      // 相機陣列方向和畫面不同（可能是橫的），座標換算會錯：先不量，畫面上提示
      this.orientationWarn = true;
      this.why = `相機影像 ${cols}x${rows} 方向與畫面不同`;
      return;
    }

    // 畫面上取點：中央一帶 3x3，有打到平面的才用
    const camPos = camera.getWorldPosition(new camera.position.constructor());
    const fwd = camera.getWorldDirection(new camera.position.constructor());
    const pts = [];
    for (const y of [0.45, 0.6, 0.75]) {
      for (const x of [0.3, 0.5, 0.7]) {
        const p = hitTest(x, y);
        if (!p) continue;
        const zUnits = p.clone().sub(camPos).dot(fwd);
        if (!(zUnits > 1e-4)) continue;
        // 畫面（cover 裁切後的全螢幕）→ 相機影像的正規化座標（displayAligned：影像就是畫面本身，不用換算）
        const ai = cols / rows;
        const as = innerWidth / innerHeight;
        let u = x;
        let v = y;
        if (!cpa.displayAligned) {
          if (ai > as) u = 0.5 + (x - 0.5) * (as / ai);
          else v = 0.5 + (y - 0.5) * (ai / as);
        }
        pts.push({ u, v, zUnits });
      }
    }
    if (pts.length < 2) {
      this.why = `打到的點太少（${pts.length}）`;
      return;
    }
    this.why = '';
    this.sent++;

    // 相機像素（RGBA）→ JPEG
    const c = this.canvas;
    c.width = cols;
    c.height = rows;
    const ctx = c.getContext('2d');
    const img = ctx.createImageData(cols, rows);
    const rowBytes = cpa.rowBytes || cols * 4;
    for (let r = 0; r < rows; r++) img.data.set(cpa.pixels.subarray(r * rowBytes, r * rowBytes + cols * 4), r * cols * 4);
    ctx.putImageData(img, 0, 0);
    if (new URLSearchParams(location.search).has('debug')) {
      // ?debug：右下角顯示送去 AI 的畫面與取樣點（確認方向、對位）
      let dbg = document.getElementById('depth-debug');
      if (!dbg) {
        dbg = document.createElement('canvas');
        dbg.id = 'depth-debug';
        dbg.style.cssText = 'position:fixed;right:6px;bottom:120px;width:30vw;z-index:9;border:2px solid #4fd1c5;pointer-events:none';
        document.body.appendChild(dbg);
      }
      dbg.width = cols;
      dbg.height = rows;
      const d = dbg.getContext('2d');
      d.drawImage(c, 0, 0);
      d.fillStyle = '#ff3b30';
      for (const p of pts) d.fillRect(p.u * cols - 4, p.v * rows - 4, 8, 8);
    }

    this.busy = true;
    const t0 = performance.now();
    c.toBlob(async (blob) => {
      try {
        const q = pts.map((p) => `${p.u.toFixed(4)},${p.v.toFixed(4)}`).join(';');
        const resp = await fetch(`${this.url}/depth?points=${encodeURIComponent(q)}`, { method: 'POST', headers: { 'Content-Type': 'image/jpeg' }, body: blob });
        if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
        const data = await resp.json();
        this.rtt = performance.now() - t0;
        this.error = null;
        this.batches++;
        data.depths.forEach((m, i) => {
          if (typeof m === 'number' && m > 0.05 && m < 20) this.samples.push({ t: performance.now(), r: m / pts[i].zUnits });
        });
        if (this.samples.length > 200) this.samples.splice(0, this.samples.length - 200);
        const recent = this.samples.slice(-40).map((s) => s.r).sort((a, b) => a - b);
        if (recent.length >= 8) {
          this.scale = recent[recent.length >> 1];
          if (!this.firstScale && this.batches >= 4) this.firstScale = this.scale;
        }
      } catch (e) {
        this.error = e.message || String(e);
      } finally {
        this.busy = false;
      }
    }, 'image/jpeg', 0.85);
  }

  // 尺度相對第一次穩定值的漂移（例如 +0.12 = 變大 12%）
  get drift() {
    return this.scale && this.firstScale ? this.scale / this.firstScale - 1 : null;
  }

  describe() {
    if (!this.enabled) return '深度 API 未設定';
    if (this.error) return `深度 API 連不上（${this.error}）`;
    if (this.orientationWarn && !this.scale) return '相機影像方向與畫面不同，暫不量測';
    if (!this.scale) return `深度量測中（${this.samples.length}／8${this.why ? `，${this.why}` : `，已送 ${this.sent}`}）`;
    const d = this.drift;
    return `1 單位 = ${this.scale.toFixed(2)} m${d != null ? `（漂移 ${d >= 0 ? '+' : ''}${(d * 100).toFixed(0)}%）` : ''} · 深度 ${Math.round(this.rtt ?? 0)} ms`;
  }
}
