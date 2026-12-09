// 掃描時在平面上畫出「已收集到資料的區塊」：平面切成方格，被特徵點／偵測打到的格子上色。
// 顏色代表資料量：琥珀色（少）→ 淺青 → 青色（多）。格子固定在世界座標，移動手機時會留在原地。
import * as THREE from 'three';

const DEG = Math.PI / 180;
const COLORS = [
  { min: 0, color: new THREE.Color(0xf6c453) }, // 1–2 次
  { min: 3, color: new THREE.Color(0x9be7c4) }, // 3–7 次
  { min: 8, color: new THREE.Color(0x2fc6b8) }, // 8 次以上
];

export class CoverageTiles {
  constructor(scene, maxTiles = 4000) {
    this.max = maxTiles;
    const geo = new THREE.PlaneGeometry(1, 1); // XY 平面，法向量 +Z
    const mat = new THREE.MeshBasicMaterial({
      transparent: true,
      opacity: 0.3,
      depthWrite: false,
      side: THREE.DoubleSide,
    });
    this.mesh = new THREE.InstancedMesh(geo, mat, maxTiles);
    this.mesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
    this.mesh.count = 0;
    this.mesh.frustumCulled = false;
    this.mesh.renderOrder = 1;
    scene.add(this.mesh);
    this.cells = new Map();
    this.frame = null;
    this.dirty = false;
    this._m = new THREE.Matrix4();
    this._p = new THREE.Vector3();
  }

  get count() {
    return this.cells.size;
  }

  set visible(v) {
    this.mesh.visible = v;
  }

  clear() {
    this.cells.clear();
    this.frame = null;
    this.mesh.count = 0;
  }

  // 設定（或更新）格子所在的平面。法向量變化太大或格子尺寸差很多時重新開始。
  setPlane(normal, point, cellSize) {
    const f = this.frame;
    if (!f || normal.angleTo(f.n) > 8 * DEG || cellSize > f.cell * 1.6 || cellSize < f.cell / 1.6) {
      const n = normal.clone().normalize();
      const ref = Math.abs(n.y) < 0.9 ? new THREE.Vector3(0, 1, 0) : new THREE.Vector3(1, 0, 0);
      const e1 = ref.addScaledVector(n, -ref.dot(n)).normalize();
      const e2 = new THREE.Vector3().crossVectors(n, e1);
      this.cells.clear();
      this.frame = { n, e1, e2, origin: point.clone(), cell: cellSize };
      this.dirty = true;
      return;
    }
    // 小幅修正：沿用格子座標，只把原點投影到新平面、基底跟著法向量微調
    const n = normal.clone().normalize();
    f.origin.addScaledVector(n, n.dot(point) - n.dot(f.origin));
    f.e1.addScaledVector(n, -f.e1.dot(n)).normalize();
    f.e2.crossVectors(n, f.e1);
    f.n.copy(n);
    this.dirty = true;
  }

  // 世界座標的一個點落在哪一格，就把那格的計數 +1
  addPoint(p) {
    const f = this.frame;
    if (!f || this.cells.size >= this.max) return;
    this._p.subVectors(p, f.origin);
    const i = Math.floor(this._p.dot(f.e1) / f.cell);
    const j = Math.floor(this._p.dot(f.e2) / f.cell);
    const key = i * 100003 + j;
    const c = this.cells.get(key);
    if (c) c.n++;
    else this.cells.set(key, { i, j, n: 1 });
    this.dirty = true;
  }

  // 掃描過的平面範圍：用有資料的格子做 PCA 得到主方向，再取 5%–95% 分位數當長寬（擋掉零星雜點）。
  // 回傳 { center, axisMajor, axisMinor, sizeMajor, sizeMinor }（世界座標），格子太少回傳 null
  // near / radius（選用）：只用離 near 這個世界座標點 radius 以內的格子（避免遠處物體、牆面的投影把範圍撐大）
  regionBox(minCount = 2, near = null, radius = Infinity) {
    const f = this.frame;
    if (!f) return null;
    const inRange = (c) => {
      if (!near) return true;
      const p = f.origin.clone().addScaledVector(f.e1, (c.i + 0.5) * f.cell).addScaledVector(f.e2, (c.j + 0.5) * f.cell);
      return p.distanceTo(near) <= radius;
    };
    const all = [...this.cells.values()].filter(inRange);
    let cells = all.filter((c) => c.n >= minCount);
    if (cells.length < 8) cells = all;
    if (cells.length < 8) return null;
    const pts = cells.map((c) => [(c.i + 0.5) * f.cell, (c.j + 0.5) * f.cell]);
    const mx = pts.reduce((s, p) => s + p[0], 0) / pts.length;
    const my = pts.reduce((s, p) => s + p[1], 0) / pts.length;
    let sxx = 0;
    let syy = 0;
    let sxy = 0;
    for (const [x, y] of pts) {
      sxx += (x - mx) ** 2;
      syy += (y - my) ** 2;
      sxy += (x - mx) * (y - my);
    }
    const th = 0.5 * Math.atan2(2 * sxy, sxx - syy); // 主方向角度
    const u = [Math.cos(th), Math.sin(th)];
    const v = [-Math.sin(th), Math.cos(th)];
    const pu = pts.map(([x, y]) => (x - mx) * u[0] + (y - my) * u[1]).sort((a, b) => a - b);
    const pv = pts.map(([x, y]) => (x - mx) * v[0] + (y - my) * v[1]).sort((a, b) => a - b);
    const q = (arr, p) => arr[Math.min(arr.length - 1, Math.max(0, Math.round(p * (arr.length - 1))))];
    const u0 = q(pu, 0.05) - f.cell / 2;
    const u1 = q(pu, 0.95) + f.cell / 2;
    const v0 = q(pv, 0.05) - f.cell / 2;
    const v1 = q(pv, 0.95) + f.cell / 2;
    const cu = (u0 + u1) / 2;
    const cv = (v0 + v1) / 2;
    const to3 = (a, b) => f.origin.clone().addScaledVector(f.e1, a).addScaledVector(f.e2, b);
    const center = to3(mx + cu * u[0] + cv * v[0], my + cu * u[1] + cv * v[1]);
    const axU = f.e1.clone().multiplyScalar(u[0]).addScaledVector(f.e2, u[1]).normalize();
    const axV = f.e1.clone().multiplyScalar(v[0]).addScaledVector(f.e2, v[1]).normalize();
    const su = u1 - u0;
    const sv = v1 - v0;
    return su >= sv
      ? { center, axisMajor: axU, axisMinor: axV, sizeMajor: su, sizeMinor: sv }
      : { center, axisMajor: axV, axisMinor: axU, sizeMajor: sv, sizeMinor: su };
  }

  update() {
    if (!this.dirty || !this.frame) return;
    this.dirty = false;
    const f = this.frame;
    const s = f.cell * 0.9;
    const lift = f.cell * 0.02; // 稍微浮在平面上，避免和其他東西打架
    let k = 0;
    for (const c of this.cells.values()) {
      this._m.makeBasis(f.e1, f.e2, f.n);
      this._m.scale(this._p.set(s, s, 1));
      this._m.setPosition(
        f.origin.x + f.e1.x * (c.i + 0.5) * f.cell + f.e2.x * (c.j + 0.5) * f.cell + f.n.x * lift,
        f.origin.y + f.e1.y * (c.i + 0.5) * f.cell + f.e2.y * (c.j + 0.5) * f.cell + f.n.y * lift,
        f.origin.z + f.e1.z * (c.i + 0.5) * f.cell + f.e2.z * (c.j + 0.5) * f.cell + f.n.z * lift
      );
      this.mesh.setMatrixAt(k, this._m);
      let color = COLORS[0].color;
      for (const lvl of COLORS) if (c.n >= lvl.min) color = lvl.color;
      this.mesh.setColorAt(k, color);
      k++;
    }
    this.mesh.count = k;
    this.mesh.instanceMatrix.needsUpdate = true;
    if (this.mesh.instanceColor) this.mesh.instanceColor.needsUpdate = true;
  }
}
