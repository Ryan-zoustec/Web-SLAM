// 運行統計：接上本機深度 API 時，把定位運行狀況回傳到 depth-server（POST /telemetry），
// 在伺服器的 /stats 頁面分析各裝置的表現、調整參數。只送數值與事件，不送影像。
export class Telemetry {
  constructor(baseUrl, { intervalMs = 5000 } = {}) {
    this.url = baseUrl ? baseUrl.replace(/\/+$/, '') + '/telemetry' : null;
    this.intervalMs = intervalMs;
    this.session = Math.random().toString(36).slice(2, 10) + Date.now().toString(36).slice(-4);
    this.t0 = performance.now();
    this.events = [];
    this.config = null;
    this.timer = null;
    this.frames = 0;
    this.tracked = 0;
    this.errors = 0;
  }

  get enabled() {
    return !!this.url;
  }

  now() {
    return Math.round(performance.now() - this.t0);
  }

  device() {
    return {
      ua: navigator.userAgent,
      screen: `${screen.width}x${screen.height}@${window.devicePixelRatio}`,
      cores: navigator.hardwareConcurrency || null,
      memory: navigator.deviceMemory || null,
    };
  }

  setConfig(config) {
    this.config = config;
  }

  // 每處理一幀呼叫一次
  frame(trackedOk) {
    this.frames++;
    if (trackedOk) this.tracked++;
  }

  event(type, data = {}) {
    if (!this.enabled) return;
    this.events.push({ t: this.now(), type, ...data });
    if (this.events.length > 200) this.events.splice(0, this.events.length - 200);
  }

  // getSnapshot()：回傳這段時間的狀況（fps、計算時間等），每 intervalMs 送一次
  start(getSnapshot) {
    if (!this.enabled || this.timer) return;
    let lastSend = performance.now();
    const send = (final = false) => {
      const now = performance.now();
      const secs = Math.max(0.001, (now - lastSend) / 1000);
      lastSend = now;
      const snapshot = {
        t: this.now(),
        wall: new Date().toISOString(),
        frames: this.frames,
        tracked: this.tracked,
        fps: +(this.frames / secs).toFixed(1),
        ...getSnapshot(),
      };
      this.frames = 0;
      this.tracked = 0;
      const body = JSON.stringify({ session: this.session, device: this.device(), config: this.config, snapshot, events: this.events.splice(0) });
      fetch(this.url, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body, keepalive: final }).catch(() => this.errors++);
    };
    this.timer = setInterval(send, this.intervalMs);
    this.flush = () => send(true);
    // 頁面關閉或切到背景時把最後一段送出
    this.onHide = () => document.visibilityState === 'hidden' && this.flush();
    document.addEventListener('visibilitychange', this.onHide);
  }

  stop() {
    if (this.timer) {
      clearInterval(this.timer);
      this.timer = null;
      this.flush?.();
      document.removeEventListener('visibilitychange', this.onHide);
    }
  }
}
