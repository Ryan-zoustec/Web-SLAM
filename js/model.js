// 用 Three.js 程式產生的模型：一個站在發光圓環上的小機器人，附陰影。
// 模型高約 1 單位、腳底在 y = 0；放置時由各模式決定縮放。
import * as THREE from 'three';

export function createModel() {
  const root = new THREE.Group();

  const white = new THREE.MeshStandardMaterial({ color: 0xf6f1e7, roughness: 0.45, metalness: 0.1 });
  const accent = new THREE.MeshStandardMaterial({ color: 0xff7a59, roughness: 0.35, emissive: 0x401408 });
  const dark = new THREE.MeshStandardMaterial({ color: 0x1f2a36, roughness: 0.25 });
  const glow = new THREE.MeshStandardMaterial({ color: 0x4fd1c5, emissive: 0x1a8f86, roughness: 0.3 });

  // 接收陰影的透明地面
  const shadow = new THREE.Mesh(new THREE.CircleGeometry(0.7, 48), new THREE.ShadowMaterial({ opacity: 0.35 }));
  shadow.rotation.x = -Math.PI / 2;
  shadow.position.y = 0.002;
  shadow.receiveShadow = true;
  root.add(shadow);

  const ring = new THREE.Mesh(new THREE.TorusGeometry(0.45, 0.02, 12, 64), glow);
  ring.rotation.x = -Math.PI / 2;
  ring.position.y = 0.02;
  root.add(ring);

  const bot = new THREE.Group();
  root.add(bot);

  const add = (geo, mat, x, y, z) => {
    const m = new THREE.Mesh(geo, mat);
    m.position.set(x, y, z);
    m.castShadow = true;
    bot.add(m);
    return m;
  };

  // 腳
  add(new THREE.CylinderGeometry(0.07, 0.08, 0.12, 20), dark, -0.1, 0.06, 0);
  add(new THREE.CylinderGeometry(0.07, 0.08, 0.12, 20), dark, 0.1, 0.06, 0);
  // 身體
  add(new THREE.CapsuleGeometry(0.2, 0.18, 8, 24), white, 0, 0.42, 0);
  add(new THREE.SphereGeometry(0.06, 20, 12), accent, 0, 0.45, 0.19);
  // 手臂
  const armL = add(new THREE.CapsuleGeometry(0.045, 0.18, 6, 12), white, -0.27, 0.42, 0);
  const armR = add(new THREE.CapsuleGeometry(0.045, 0.18, 6, 12), white, 0.27, 0.42, 0);
  armL.rotation.z = 0.35;
  armR.rotation.z = -0.35;
  // 頭
  const head = new THREE.Group();
  head.position.set(0, 0.8, 0);
  bot.add(head);
  const skull = new THREE.Mesh(new THREE.SphereGeometry(0.19, 32, 20), white);
  skull.castShadow = true;
  head.add(skull);
  const visor = new THREE.Mesh(new THREE.SphereGeometry(0.15, 32, 16, -Math.PI / 2.6, Math.PI / 1.3, Math.PI / 3, Math.PI / 3.2), dark);
  visor.position.z = 0.05;
  head.add(visor);
  for (const x of [-0.06, 0.06]) {
    const eye = new THREE.Mesh(new THREE.SphereGeometry(0.025, 12, 8), glow);
    eye.position.set(x, 0.01, 0.185);
    head.add(eye);
  }
  const antenna = new THREE.Mesh(new THREE.CylinderGeometry(0.008, 0.008, 0.14, 8), dark);
  antenna.position.y = 0.24;
  head.add(antenna);
  const tip = new THREE.Mesh(new THREE.SphereGeometry(0.03, 16, 10), accent);
  tip.position.y = 0.32;
  head.add(tip);

  // 光源跟著模型走，陰影方向才會穩定
  const sun = new THREE.DirectionalLight(0xffffff, 2.2);
  sun.position.set(0.6, 1.6, 0.8);
  sun.castShadow = true;
  sun.shadow.mapSize.set(1024, 1024);
  const sc = sun.shadow.camera;
  sc.left = sc.bottom = -1;
  sc.right = sc.top = 1;
  sc.near = 0.1;
  sc.far = 4;
  sun.target = root;
  root.add(sun);

  function update(t) {
    const s = t / 1000;
    bot.position.y = Math.abs(Math.sin(s * 2.2)) * 0.04;
    head.rotation.y = Math.sin(s * 0.9) * 0.5;
    armL.rotation.x = Math.sin(s * 2.2) * 0.4;
    armR.rotation.x = -Math.sin(s * 2.2) * 0.4;
    tip.material.emissiveIntensity = 0.6 + 0.4 * Math.sin(s * 4);
    ring.rotation.z = s * 0.5;
  }

  // 錨點控制點（內容座標 x、z）：腳底中心、正前方一點
  return { root, update, localPoints: [[0, 0], [0, 0.5]], kind: 'robot' };
}

export function addSceneLights(scene) {
  scene.add(new THREE.HemisphereLight(0xffffff, 0x445066, 1.3));
}
