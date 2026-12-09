// 主執行緒這一側的重新定位：拍參考畫面、送去 reloc-worker 比對。
// 參考畫面與地圖無關（只是照片＋放置點像素），所以 SLAM 地圖重建後仍然可用。

export class Relocalizer {
  constructor({ longSide = 480, maxRefs = 40, batch = 6 } = {}) {
    this.longSide = longSide;
    this.maxRefs = maxRefs;
    this.batch = batch; // 每次比對幾張參考畫面（輪流），約 2 秒內輪完全部
    this.rr = 0; // 輪流比對的位置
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
    this.now = () => performance.now(); // 逐格測試時換成影片時間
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

  // 加一張參考畫面。pointsNdc：要記住的點在畫面上的位置（-1～1，可在畫面外），[0] = 放置點、[1] = 模型正前方一點
  // meta：{ dir: 視線方向, pos: 相機位置, epoch: 地圖編號 }。滿了就淘汰最久沒用到的（放置當下那張永遠保留）
  addReference(frame, pointsNdc, meta) {
    if (this.refs.length >= this.maxRefs) {
      let victim = -1;
      for (let i = 1; i < this.refs.length; i++) {
        const r = this.refs[i];
        if (victim < 0 || (r.lastHit || r.created) < (this.refs[victim].lastHit || this.refs[victim].created)) victim = i;
      }
      if (victim > 0) {
        const [old] = this.refs.splice(victim, 1);
        this.worker.postMessage({ type: 'removeRef', id: old.id });
      }
    }
    const id = this.nextId++;
    const points = pointsNdc.map((p) => ({ x: ((p.x + 1) / 2) * frame.width, y: ((1 - p.y) / 2) * frame.height }));
    this.refs.push({ id, ...meta, features: 0, created: this.now(), lastHit: 0 });
    this.worker.postMessage({ type: 'addRef', id, buffer: frame.buffer, width: frame.width, height: frame.height, points }, [
      frame.buffer,
    ]);
    return id;
  }

  // 是否需要在這裡多存一張：和同一張地圖裡每一張參考畫面相比，視線差 12° 以上，或相機移動超過場景尺度的 25%
  needsMoreRefs(dir, pos, epoch, scale) {
    const same = this.refs.filter((r) => r.epoch === epoch);
    if (!same.length) return true;
    return same.every((r) => r.dir.angleTo(dir) > (12 * Math.PI) / 180 || (r.pos && pos && r.pos.distanceTo(pos) > 0.25 * scale));
  }

  // 這次要比對哪幾張：最近成功過的優先，其餘輪流
  pickBatch() {
    const hits = this.refs.filter((r) => r.lastHit).sort((a, b) => b.lastHit - a.lastHit).slice(0, 2);
    const rest = this.refs.filter((r) => !hits.includes(r));
    const pick = [...hits];
    for (let i = 0; i < rest.length && pick.length < this.batch; i++) pick.push(rest[(this.rr + i) % rest.length]);
    this.rr = rest.length ? (this.rr + this.batch) % rest.length : 0;
    return pick.map((r) => r.id);
  }

  due(now) {
    return this.refs.length > 0 && !this.busy && now - this.lastTry > 250;
  }

  // 錨點校正用：只取「可信」的參考畫面（放置當下，或剛校正對齊時拍的），視線方向和現在最接近的優先
  trustedIds(dir, epoch, n = 4) {
    return this.refs
      .filter((r) => r.trusted)
      .sort((a, b) => (a.epoch === epoch && b.epoch === epoch ? a.dir.angleTo(dir) - b.dir.angleTo(dir) : 0))
      .slice(0, n)
      .map((r) => r.id);
  }

  // 比對：回傳 { found, points: [ndc...], localScale, ref, inliers }。ids 不給就輪流比對全部
  match(frame, ids = null) {
    this.busy = true;
    this.lastTry = this.now();
    const reqId = ++this.reqId;
    return new Promise((resolve) => {
      this.pending.set(reqId, (m) => {
        this.busy = false;
        this.lastResult = m;
        if (m.type !== 'matchResult' || !m.found) return resolve({ found: false, ...m });
        const hit = this.refs.find((r) => r.id === m.refId);
        if (hit) hit.lastHit = this.now();
        resolve({
          found: true,
          points: m.points.map((p) => ({ x: (p.x / frame.width) * 2 - 1, y: 1 - (p.y / frame.height) * 2 })),
          localScale: m.localScale,
          inliers: m.inliers,
          ref: this.refs.find((r) => r.id === m.refId),
          ms: m.ms,
        });
      });
      this.worker.postMessage({ type: 'match', reqId, ids: ids || this.pickBatch(), buffer: frame.buffer, width: frame.width, height: frame.height }, [
        frame.buffer,
      ]);
    });
  }
}
