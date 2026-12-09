// 主執行緒這一側的重新定位：拍參考畫面、送去 reloc-worker 比對。
// 參考畫面與地圖無關（只是照片＋放置點像素），所以 SLAM 地圖重建後仍然可用。

export class Relocalizer {
  constructor({ longSide = 480, maxRefs = 8 } = {}) {
    this.longSide = longSide;
    this.maxRefs = maxRefs;
    this.worker = new Worker(new URL('./reloc-worker.js', import.meta.url)); // 一般 Worker（用 importScripts 載 jsfeat）
    this.canvas = document.createElement('canvas');
    this.ctx = this.canvas.getContext('2d', { willReadFrequently: true });
    this.refs = []; // { id, dir: 視線方向（世界座標，限同一張地圖）, epoch, k: 模型尺寸／距離, features }
    this.nextId = 1;
    this.busy = false;
    this.lastTry = 0;
    this.pending = new Map();
    this.reqId = 0;
    this.lastResult = null;
    this.worker.onmessage = (e) => {
      const m = e.data;
      if (m.type === 'refAdded') {
        const r = this.refs.find((x) => x.id === m.id);
        if (r) r.features = m.features;
      } else if (m.type === 'matchResult' || m.type === 'error') {
        const resolve = this.pending.get(m.reqId);
        this.pending.delete(m.reqId);
        if (resolve) resolve(m);
      }
    };
  }

  get count() {
    return this.refs.length;
  }

  // 拍下現在的畫面（與 SLAM 處理畫面同樣的裁切範圍）
  grab(video, crop) {
    const k = this.longSide / Math.max(crop.sw, crop.sh);
    const w = Math.round(crop.sw * k);
    const h = Math.round(crop.sh * k);
    this.canvas.width = w;
    this.canvas.height = h;
    this.ctx.drawImage(video, crop.sx, crop.sy, crop.sw, crop.sh, 0, 0, w, h);
    const img = this.ctx.getImageData(0, 0, w, h);
    return { buffer: img.data.buffer, width: w, height: h };
  }

  clear() {
    this.refs = [];
    this.worker.postMessage({ type: 'clear' });
  }

  // 加一張參考畫面。pointsNdc：要記住的點在畫面上的位置（-1～1），[0] = 放置點、[1] = 模型正前方一點
  // meta：{ dir: 視線方向, epoch: 地圖編號 }。滿了就不再加（保留最早、最接近放置當下的幾張）
  addReference(frame, pointsNdc, meta) {
    if (this.refs.length >= this.maxRefs) return null;
    const id = this.nextId++;
    const points = pointsNdc.map((p) => ({ x: ((p.x + 1) / 2) * frame.width, y: ((1 - p.y) / 2) * frame.height }));
    this.refs.push({ id, ...meta, features: 0 });
    this.worker.postMessage({ type: 'addRef', id, buffer: frame.buffer, width: frame.width, height: frame.height, points }, [
      frame.buffer,
    ]);
    return id;
  }

  // 是否需要在這個視角多存一張：和同一張地圖裡已有的參考畫面視線差超過 20°
  needsMoreRefs(dir, epoch) {
    if (!this.refs.length) return true;
    return this.refs.filter((r) => r.epoch === epoch).every((r) => r.dir.angleTo(dir) > (15 * Math.PI) / 180);
  }

  due(now) {
    return this.refs.length > 0 && !this.busy && now - this.lastTry > 250;
  }

  // 比對：回傳 { found, points: [ndc...], localScale, ref, inliers }
  match(frame) {
    this.busy = true;
    this.lastTry = performance.now();
    const reqId = ++this.reqId;
    return new Promise((resolve) => {
      this.pending.set(reqId, (m) => {
        this.busy = false;
        this.lastResult = m;
        if (m.type !== 'matchResult' || !m.found) return resolve({ found: false, ...m });
        resolve({
          found: true,
          points: m.points.map((p) => ({ x: (p.x / frame.width) * 2 - 1, y: 1 - (p.y / frame.height) * 2 })),
          localScale: m.localScale,
          inliers: m.inliers,
          ref: this.refs.find((r) => r.id === m.refId),
          ms: m.ms,
        });
      });
      this.worker.postMessage({ type: 'match', reqId, buffer: frame.buffer, width: frame.width, height: frame.height }, [
        frame.buffer,
      ]);
    });
  }
}
