// 程式產生的沙盒世界（低多邊形地景）。底面在 y = 0，寬 1（x：-0.5～0.5）、深 aspect（z：-aspect/2～aspect/2）。
// 放置時整體縮放成掃描範圍的大小；localPoints 是面錨點的控制點（中心、前緣中點、四角），用於追丟後的整面對齊。
import * as THREE from 'three';

// 固定種子的亂數：同樣大小的沙盒每次長得一樣
function rng(seed) {
  let s = seed >>> 0;
  return () => {
    s = (s * 1664525 + 1013904223) >>> 0;
    return s / 4294967296;
  };
}

export function createSandbox(aspect = 1) {
  const a = THREE.MathUtils.clamp(aspect, 0.3, 3);
  const root = new THREE.Group();
  const rand = rng(Math.round(a * 1000) + 7);
  const mat = (color, opts = {}) => new THREE.MeshStandardMaterial({ color, roughness: 0.85, flatShading: true, ...opts });
  const shadowed = (m) => {
    m.castShadow = true;
    m.receiveShadow = true;
    return m;
  };

  const H = 0.03; // 土層厚度（薄一點，貼地感較好）

  // 接收陰影的透明地面（比沙盒稍大，讓沙盒投影落在真實桌面上）
  const catcher = new THREE.Mesh(new THREE.PlaneGeometry(1.4, a + 0.4), new THREE.ShadowMaterial({ opacity: 0.35 }));
  catcher.rotation.x = -Math.PI / 2;
  catcher.position.y = 0.001;
  catcher.receiveShadow = true;
  root.add(catcher);

  // 土層 + 草地（草地稍微內縮，露出土的邊緣）
  const dirt = shadowed(new THREE.Mesh(new THREE.BoxGeometry(1, H, a), mat(0x8a5a35)));
  dirt.position.y = H / 2;
  root.add(dirt);
  const grass = shadowed(new THREE.Mesh(new THREE.BoxGeometry(0.98, 0.012, a - 0.02), mat(0x6dbb4a)));
  grass.position.y = H + 0.006;
  root.add(grass);
  const top = H + 0.012;

  // 池塘
  const pond = new THREE.Mesh(new THREE.CircleGeometry(0.13, 28), mat(0x3fa7d6, { roughness: 0.2, metalness: 0.1, transparent: true, opacity: 0.9 }));
  pond.rotation.x = -Math.PI / 2;
  pond.scale.set(1.3, Math.min(1, a), 1);
  pond.position.set(0.22, top + 0.002, -a * 0.2);
  root.add(pond);

  // 小路
  const path = new THREE.Mesh(new THREE.PlaneGeometry(0.06, a * 0.9), mat(0xd9c08c));
  path.rotation.x = -Math.PI / 2;
  path.position.set(-0.08, top + 0.001, 0);
  root.add(path);

  // 小屋
  const house = new THREE.Group();
  const walls = shadowed(new THREE.Mesh(new THREE.BoxGeometry(0.14, 0.09, 0.12), mat(0xf2e4c9)));
  walls.position.y = 0.045;
  const roof = shadowed(new THREE.Mesh(new THREE.ConeGeometry(0.12, 0.08, 4), mat(0xc4513b)));
  roof.position.y = 0.13;
  roof.rotation.y = Math.PI / 4;
  const door = new THREE.Mesh(new THREE.BoxGeometry(0.03, 0.05, 0.005), mat(0x6b3f22));
  door.position.set(0, 0.025, 0.061);
  house.add(walls, roof, door);
  house.position.set(-0.22, top, a * 0.18);
  root.add(house);

  // 風車（會轉）
  const mill = new THREE.Group();
  const tower = shadowed(new THREE.Mesh(new THREE.CylinderGeometry(0.02, 0.035, 0.2, 8), mat(0xe8e2d4)));
  tower.position.y = 0.1;
  const blades = new THREE.Group();
  for (let i = 0; i < 4; i++) {
    const b = shadowed(new THREE.Mesh(new THREE.BoxGeometry(0.012, 0.11, 0.004), mat(0xfafafa)));
    b.position.y = 0.055;
    const arm = new THREE.Group();
    arm.add(b);
    arm.rotation.z = (i * Math.PI) / 2;
    blades.add(arm);
  }
  blades.position.set(0, 0.2, 0.025);
  mill.add(tower, blades);
  mill.position.set(0.3, top, a * 0.3);
  root.add(mill);

  // 樹、石頭：避開池塘、小屋、風車、小路
  const avoid = [
    [pond.position.x, pond.position.z, 0.2],
    [house.position.x, house.position.z, 0.13],
    [mill.position.x, mill.position.z, 0.09],
  ];
  const free = (x, z) => Math.abs(x + 0.08) > 0.06 && avoid.every(([ax, az, r]) => Math.hypot(x - ax, z - az) > r);
  const trees = [];
  const nTrees = Math.round(10 * a);
  for (let i = 0, tries = 0; i < nTrees && tries < 200; tries++) {
    const x = (rand() - 0.5) * 0.88;
    const z = (rand() - 0.5) * (a - 0.12);
    if (!free(x, z)) continue;
    const s = 0.6 + rand() * 0.6;
    const t = new THREE.Group();
    const trunk = shadowed(new THREE.Mesh(new THREE.CylinderGeometry(0.008, 0.012, 0.05, 6), mat(0x7a4b2a)));
    trunk.position.y = 0.025;
    const crown = shadowed(new THREE.Mesh(new THREE.ConeGeometry(0.04, 0.11, 7), mat(rand() > 0.5 ? 0x2f8f46 : 0x3fa356)));
    crown.position.y = 0.1;
    t.add(trunk, crown);
    t.scale.setScalar(s);
    t.position.set(x, top, z);
    root.add(t);
    trees.push(t);
    avoid.push([x, z, 0.05]);
    i++;
  }
  for (let i = 0; i < Math.round(6 * a); i++) {
    const x = (rand() - 0.5) * 0.9;
    const z = (rand() - 0.5) * (a - 0.1);
    if (!free(x, z)) continue;
    const r = shadowed(new THREE.Mesh(new THREE.DodecahedronGeometry(0.012 + rand() * 0.015, 0), mat(0x9a9a92)));
    r.position.set(x, top + 0.008, z);
    r.rotation.set(rand() * 3, rand() * 3, rand() * 3);
    root.add(r);
  }

  // 光源跟著沙盒走（陰影方向穩定）
  const sun = new THREE.DirectionalLight(0xffffff, 2.2);
  sun.position.set(0.5, 1.4, 0.7);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  const sc = sun.shadow.camera;
  sc.left = sc.bottom = -Math.max(1, a);
  sc.right = sc.top = Math.max(1, a);
  sc.near = 0.1;
  sc.far = 4;
  sun.target = root;
  root.add(sun);

  function update(t) {
    const s = t / 1000;
    blades.rotation.z = s * 1.5;
    pond.material.opacity = 0.85 + 0.08 * Math.sin(s * 2);
    trees.forEach((tr, i) => (tr.rotation.z = Math.sin(s * 1.3 + i) * 0.03));
  }

  // 面錨點控制點（內容座標 x、z）：中心、前緣中點、四角
  const localPoints = [
    [0, 0],
    [0, a / 2],
    [-0.5, -a / 2],
    [0.5, -a / 2],
    [0.5, a / 2],
    [-0.5, a / 2],
  ];

  return { root, update, localPoints, kind: 'sandbox', aspect: a };
}
