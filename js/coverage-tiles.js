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
