// 8th Wall 版的視覺錨點（全部在裝置上，不連任何伺服器）：
//   1. 即時校正：放置時拍下參考畫面、記住沙盒控制點（中心、前緣中點、四角）在畫面上的位置；
//      之後放置區在畫面裡時，約每 0.5 秒拿目前畫面比對參考畫面（ORB＋RANSAC 單應性，js/reloc-worker.js），
//      算出控制點「應該」在畫面哪裡 → 沿射線打到平面 → 擬合位置／朝向／大小 → 通過把關才平滑地拉回去。
//   2. 記住放置點：參考畫面與控制點存在這台裝置（localStorage）。下次打開、對準同一個地方時自動放回。
//
// 把關（之前在自製 SLAM 上「錨點校正」實測變差，原因是比錯時把模型往錯的方向拉）：
//   對應點 ≥ 40 且 ≥ 一半的比對；擬合控制點 ≥ 4；連續兩次結果一致（差 < 物件大小 6%）；
//   單次修正：位移 < 物件大小 50%、轉角 < 20°、大小變化 < 25%，否則不採用。

import * as THREE from 'three';
import { Relocalizer } from './relocalizer.js';

const STORE_KEY = 'webslam.8w.anchor.v1';
const LONG = 480; // 比對用的畫面長邊

export class VisualAnchor {
  constructor() {
    this.reloc = new Relocalizer({ longSide: LONG, maxRefs: 8, batch: 4 });
    this.reloc.now = () => performance.now();
    this.refIds = []; // 這次放置的可信參考畫面
    this.savedIds = []; // 從記憶載入的參考畫面
    this.saved = null; // { refs: [...], userScale }
    this.candidate = null;
    this.lastCheck = 0;
    this.fixes = 0;
    this.lastErrPct = null;
    this.restored = false;
    this.busy = false;
    this.scratch = document.createElement('canvas');
    this.small = document.createElement('canvas');
    this.loadSaved();
  }

  // ---------- 畫面 ----------

  // 讀回的全畫面像素（RGBA、由上往下、與螢幕對齊）→ 比對用的小畫面 { buffer, width, height }
  makeFrame(pixels, w, h) {
    const s = this.scratch;
    s.width = w;
    s.height = h;
    s.getContext('2d').putImageData(new ImageData(new Uint8ClampedArray(pixels.buffer, pixels.byteOffset, w * h * 4), w, h), 0, 0);
    const k = LONG / Math.max(w, h);
    const sw = Math.round(w * k);
    const sh = Math.round(h * k);
    const c = this.small;
    c.width = sw;
    c.height = sh;
    const ctx = c.getContext('2d', { willReadFrequently: true });
    ctx.drawImage(s, 0, 0, sw, sh);
    const img = ctx.getImageData(0, 0, sw, sh);
    return { buffer: img.data.buffer, width: sw, height: sh, jpeg: () => c.toDataURL('image/jpeg', 0.8) };
  }

  // ---------- 控制點 ----------

  static controlPoints(model) {
    return model.localPoints.map(([x, z]) => model.root.localToWorld(new THREE.Vector3(x, 0, z)));
  }

  // 放置後（或確認對齊後）存一張參考畫面。cam：這一格的相機（複本）
  addReference(frame, model, cam, { save = false } = {}) {
    const ndc = VisualAnchor.controlPoints(model).map((p) => p.project(cam));
    const valid = ndc.map((p) => Math.abs(p.x) <= 2.5 && Math.abs(p.y) <= 2.5 && p.z < 1);
    if (!valid[0] || valid.filter(Boolean).length < 4) return false;
    const dir = new THREE.Vector3(0, 0, -1).applyQuaternion(cam.quaternion);
    if (this.refIds.some((id) => this.reloc.refs.find((r) => r.id === id)?.dir.angleTo(dir) < (15 * Math.PI) / 180)) return false; // 角度太接近已有的
    const jpeg = save ? frame.jpeg() : null;
    const safe = ndc.map((p, i) => (valid[i] ? p : new THREE.Vector3()));
    const id = this.reloc.addReference(frame, safe, { dir, pos: cam.position.clone(), epoch: 0, valid, trusted: true });
    this.refIds.push(id);
    if (this.refIds.length > 6) this.refIds.splice(1, 1); // 放置當下那張永遠保留
    if (save && jpeg) this.saveRef(jpeg, safe.map((p) => [p.x, p.y]), valid);
    return true;
  }

  // ---------- 比對 → 擬合 ----------

  // 比對結果的控制點（NDC）沿 cam 射線打到水平面 y = planeY → 2D 相似轉換擬合（內容 x,z → 世界 X,Z）
  fit(res, model, cam, planeY) {
    const valid = res.ref?.valid || res.points.map(() => true);
    const ray = new THREE.Raycaster();
    const plane = new THREE.Plane(new THREE.Vector3(0, 1, 0), -planeY);
    const pairs = [];
    res.points.forEach((p, i) => {
      if (!valid[i] || !model.localPoints[i]) return;
      ray.setFromCamera(p, cam);
      const hit = ray.ray.intersectPlane(plane, new THREE.Vector3());
      if (!hit) return;
      const [x, z] = model.localPoints[i];
      pairs.push({ a: [x, z], b: [hit.x, hit.z] });
    });
    if (pairs.length < 4) return null;
    const f = similarity2D(pairs);
    if (!f) return null;
    // 標準 2D 旋轉 θ（x,z 平面）↔ three.js 繞 Y 軸 φ = -θ
    return { position: new THREE.Vector3(f.tx, planeY, f.ty), yaw: -f.th, scale: f.s, n: pairs.length, rms: f.rms };
  }

  // 每一格呼叫：要不要拍一張來檢查（放置區在畫面附近、沒在忙、間隔到了）
  wantCheck(model, holder, cam) {
    if (this.busy || this.reloc.busy || performance.now() - this.lastCheck < 500) return false;
    const ids = model ? this.refIds : this.savedIds;
    if (!ids.length) return false;
    if (model) {
      const c = holder.position.clone().project(cam);
      if (c.z > 1 || Math.abs(c.x) > 1.3 || Math.abs(c.y) > 1.3) return false;
    }
    return true;
  }

  // 拍到的畫面送去比對。onResult(fit 或 null)
  check(frame, model, cam, planeY, ids, onResult) {
    this.busy = true;
    this.lastCheck = performance.now();
    const camCopy = cam.clone();
    camCopy.updateMatrixWorld();
    this.reloc.match(frame, ids).then((res) => {
      this.busy = false;
      if (!res.found || res.inliers < 40 || (res.matches && res.inliers < 0.5 * res.matches)) return onResult(null, res);
      onResult(res, camCopy);
    });
    void model;
    void planeY;
  }

  // 連續兩次一致才算數；回傳 true 表示可以採用
  agree(target, size) {
    const now = performance.now();
    const c = this.candidate;
    this.candidate = { ...target, t: now };
    return !!c && now - c.t < 2000 && c.position.distanceTo(target.position) < size * 0.06 && Math.abs(angDiff(c.yaw, target.yaw)) < 0.1;
  }

  // ---------- 記憶 ----------

  loadSaved() {
    try {
      const v = JSON.parse(localStorage.getItem(STORE_KEY) || 'null');
      if (!v || !Array.isArray(v.refs) || !v.refs.length) return;
      this.saved = v;
      v.refs.forEach((r) => {
        const img = new Image();
        img.onload = () => {
          const c = document.createElement('canvas');
          c.width = img.width;
          c.height = img.height;
          const ctx = c.getContext('2d', { willReadFrequently: true });
          ctx.drawImage(img, 0, 0);
          const data = ctx.getImageData(0, 0, c.width, c.height);
          const pts = r.points.map(([x, y]) => new THREE.Vector3(x, y, 0));
          const id = this.reloc.addReference({ buffer: data.data.buffer, width: c.width, height: c.height }, pts, {
            dir: new THREE.Vector3(0, 0, -1),
            pos: new THREE.Vector3(),
            epoch: -1,
            valid: r.valid,
            trusted: true,
          });
          this.savedIds.push(id);
        };
        img.src = r.jpeg;
      });
    } catch {
      this.saved = null;
    }
  }

  saveRef(jpeg, points, valid) {
    try {
      const v = (this.restoredFromSave ? this.saved : null) || { refs: [], userScale: 1, savedAt: 0 };
      if (!this.savingStarted) {
        v.refs = []; // 新的放置：從頭存
        this.savingStarted = true;
      }
      v.refs.push({ jpeg, points, valid });
      if (v.refs.length > 3) v.refs.splice(1, 1);
      v.savedAt = Date.now();
      localStorage.setItem(STORE_KEY, JSON.stringify(v));
      this.saved = v;
    } catch {
      /* 空間不足就算了 */
    }
  }

  setSavedUserScale(userScale) {
    if (!this.saved) return;
    this.saved.userScale = userScale;
    try {
      localStorage.setItem(STORE_KEY, JSON.stringify(this.saved));
    } catch {
      /* ignore */
    }
  }

  forget() {
    localStorage.removeItem(STORE_KEY);
    this.saved = null;
    this.savedIds = [];
  }

  // 新的放置開始（清掉這次的參考畫面）
  resetPlacement() {
    this.reloc.clear();
    this.refIds = [];
    this.savedIds = [];
    this.candidate = null;
    this.savingStarted = false;
    this.fixes = 0;
    this.lastErrPct = null;
  }
}

function angDiff(a, b) {
  const d = a - b;
  return Math.atan2(Math.sin(d), Math.cos(d));
}

// 2D 相似轉換最小平方（Umeyama）：b ≈ s·R(θ)·a + t；4 點以上剔除殘差最大的一點再算一次
function similarity2D(pairs) {
  const solve = (ps) => {
    const n = ps.length;
    let ax = 0;
    let ay = 0;
    let bx = 0;
    let by = 0;
    for (const p of ps) {
      ax += p.a[0];
      ay += p.a[1];
      bx += p.b[0];
      by += p.b[1];
    }
    ax /= n;
    ay /= n;
    bx /= n;
    by /= n;
    let sc = 0;
    let ss = 0;
    let va = 0;
    for (const p of ps) {
      const a0 = p.a[0] - ax;
      const a1 = p.a[1] - ay;
      const b0 = p.b[0] - bx;
      const b1 = p.b[1] - by;
      sc += a0 * b0 + a1 * b1;
      ss += a0 * b1 - a1 * b0;
      va += a0 * a0 + a1 * a1;
    }
    if (va < 1e-12) return null;
    const th = Math.atan2(ss, sc);
    const s = Math.hypot(sc, ss) / va;
    const c = Math.cos(th);
    const si = Math.sin(th);
    const tx = bx - s * (c * ax - si * ay);
    const ty = by - s * (si * ax + c * ay);
    let err = 0;
    const res = ps.map((p) => {
      const x = s * (c * p.a[0] - si * p.a[1]) + tx;
      const y = s * (si * p.a[0] + c * p.a[1]) + ty;
      const e = Math.hypot(x - p.b[0], y - p.b[1]);
      err += e * e;
      return e;
    });
    return { s, th, tx, ty, rms: Math.sqrt(err / n), res };
  };
  let f = solve(pairs);
  if (f && pairs.length >= 5) {
    const worst = f.res.indexOf(Math.max(...f.res));
    const f2 = solve(pairs.filter((_, i) => i !== worst));
    if (f2) f = f2;
  }
  return f;
}
