// 沙盒 AR：8th Wall 引擎版（Distributed Engine Binary，從 jsDelivr 載入）。
// 追蹤完全交給 8th Wall（SLAM＋IMU）；這裡只負責畫面中心瞄準圈、點擊放置沙盒、大小調整。
// 不含 Web SLAM（AlvaAR）的任何程式碼。
import * as THREE from 'three';
import { createSandbox } from './sandbox.js';

window.THREE = THREE; // 8th Wall 的 three.js 模組使用全域 THREE

const $ = (id) => document.getElementById(id);
const status = (t) => ($('status').textContent = t);
const HIT_TYPES = ['DETECTED_SURFACE', 'ESTIMATED_SURFACE', 'FEATURE_POINT'];

let model = null;
let holder = null;
let reticle = null;
let userScale = 1;
let baseScale = 1;
let scaleMode = '';

function requestMotion() {
  const asks = [];
  if (typeof DeviceMotionEvent !== 'undefined' && DeviceMotionEvent.requestPermission) asks.push(DeviceMotionEvent.requestPermission());
  if (typeof DeviceOrientationEvent !== 'undefined' && DeviceOrientationEvent.requestPermission) asks.push(DeviceOrientationEvent.requestPermission());
  return Promise.allSettled(asks);
}

const waitXR8 = () => new Promise((resolve) => (window.XR8 ? resolve(window.XR8) : window.addEventListener('xrloaded', () => resolve(window.XR8), { once: true })));

$('start').addEventListener('click', async () => {
  await requestMotion(); // iOS：動作權限必須在點擊事件裡要求
  $('msg').textContent = '載入 8th Wall 引擎中…';
  const XR8 = await waitXR8();
  $('panel').hidden = true;
  $('status').hidden = false;
  $('bar').hidden = false;
  status('慢慢移動手機，讓它看到桌面或地面');

  const absolute = $('absolute').checked;
  scaleMode = absolute ? '絕對尺度' : '相對尺度';
  XR8.XrController.configure({ scale: absolute ? 'absolute' : 'responsive' });
  XR8.addCameraPipelineModules([
    XR8.GlTextureRenderer.pipelineModule(), // 相機畫面
    XR8.Threejs.pipelineModule(), // three.js 場景
    XR8.XrController.pipelineModule(), // SLAM 追蹤
    sceneModule(),
  ]);
  const canvas = $('camerafeed');
  canvas.width = innerWidth * devicePixelRatio;
  canvas.height = innerHeight * devicePixelRatio;
  XR8.run({ canvas });
});

function sceneModule() {
  return {
    name: 'sandbox-scene',
    onStart: () => {
      const { scene, camera, renderer } = window.XR8.Threejs.xrScene();
      renderer.shadowMap.enabled = true;
      renderer.shadowMap.type = THREE.PCFSoftShadowMap;
      scene.add(new THREE.HemisphereLight(0xffffff, 0x777777, 1.2));
      camera.position.set(0, 1.4, 0); // responsive 尺度：初始相機高度（單位約略為公尺）
      window.XR8.XrController.updateCameraProjectionMatrix({ origin: camera.position, facing: camera.quaternion });

      reticle = new THREE.Mesh(new THREE.RingGeometry(0.75, 1, 40).rotateX(-Math.PI / 2), new THREE.MeshBasicMaterial({ color: 0x4fd1c5, transparent: true, opacity: 0.9, depthTest: false }));
      reticle.visible = false;
      scene.add(reticle);
      holder = new THREE.Group();
      scene.add(holder);

      canvas().addEventListener('touchstart', onTap, { passive: true });
      canvas().addEventListener('click', onTap);
    },
    onUpdate: () => {
      const { camera } = window.XR8.Threejs.xrScene();
      const hit = hitAt(0.5, 0.5);
      if (hit) {
        reticle.position.copy(hit.position);
        reticle.scale.setScalar(Math.max(0.02, hit.distance * 0.06));
        reticle.visible = true;
        if (!model) status(`點螢幕放置沙盒（${hitName(hit.type)}）`);
      } else {
        reticle.visible = false;
        if (!model) status('慢慢移動手機，讓它看到桌面或地面');
      }
      if (model) model.update(performance.now() / 1000);
      void camera;
    },
  };
}

const canvas = () => $('camerafeed');

function hitAt(x, y) {
  const hits = window.XR8.XrController.hitTest(x, y, HIT_TYPES);
  if (!hits || !hits.length) return null;
  // 優先偵測到的平面，其次估計平面，最後特徵點
  hits.sort((a, b) => HIT_TYPES.indexOf(a.type) - HIT_TYPES.indexOf(b.type));
  const h = hits[0];
  return { type: h.type, distance: h.distance, position: new THREE.Vector3(h.position.x, h.position.y, h.position.z) };
}

const hitName = (t) => ({ DETECTED_SURFACE: '已偵測平面', ESTIMATED_SURFACE: '估計平面', FEATURE_POINT: '特徵點' })[t] || t;

function onTap(e) {
  const p = e.touches ? e.touches[0] : e;
  if (e.target !== canvas()) return;
  const hit = hitAt(p.clientX / innerWidth, p.clientY / innerHeight);
  if (!hit) {
    status('這裡找不到平面，換個位置再點');
    return;
  }
  place(hit);
}

function place(hit) {
  const { camera } = window.XR8.Threejs.xrScene();
  if (model) holder.remove(model.root);
  model = createSandbox(0.7);
  holder.add(model.root);
  baseScale = Math.max(0.1, hit.distance * 0.6); // 沙盒寬約為「相機到放置點距離」的 0.6 倍
  applyScale();
  holder.position.copy(hit.position);
  // 朝向：沙盒正面對著相機（只轉水平方向）
  const to = camera.position.clone().sub(hit.position);
  holder.rotation.set(0, Math.atan2(to.x, to.z), 0);
  status(`沙盒已放置（${hitName(hit.type)}、${scaleMode}）· 點別處可移動`);
}

function applyScale() {
  if (model) model.root.scale.setScalar(baseScale * userScale);
}

$('smaller').onclick = () => {
  userScale /= 1.25;
  applyScale();
};
$('bigger').onclick = () => {
  userScale *= 1.25;
  applyScale();
};
$('recenter').onclick = () => {
  window.XR8.XrController.recenter();
  if (model) {
    holder.remove(model.root);
    model = null;
  }
  status('已重新定位，請重新放置');
};
