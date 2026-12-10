// 沙盒 AR：8th Wall 引擎版（Distributed Engine Binary，從 jsDelivr 載入）。
// 追蹤完全交給 8th Wall（SLAM＋IMU）；這裡只負責畫面中心瞄準圈、點擊放置沙盒、大小調整。
// 不含 Web SLAM（AlvaAR）的任何程式碼。
import * as THREE from 'three';
import { createSandbox } from './sandbox.js';
import { EighthWallDepth } from './eighthwall-depth.js';
import { Telemetry } from './telemetry.js';
import { resolveDepthUrl } from './depth-scale.js';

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
// AI 深度：量 8th Wall 世界的「1 單位 = 幾公尺」；尺度變了就把沙盒換算回固定的實際大小
let depth = null;
let tel = null;
let realWidthM = null; // 沙盒的實際寬度（公尺），放置後量到尺度時決定
let depthFix = true; // 依 AI 深度維持實際大小
let surfaceFix = true; // 定期以 hit-test 貼回 8th Wall 目前認為的平面
let lastRehit = 0;
let rehits = 0;
let lastRehitCm = 0;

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
  depthFix = $('depthfix').checked;
  surfaceFix = $('surfacefix').checked;
  const depthUrl = $('depthurl').value.trim() || null;
  if (depthUrl) localStorage.setItem('webslam.depthUrl.8w', depthUrl);
  depth = new EighthWallDepth(depthUrl);
  tel = new Telemetry(depthUrl);
  tel.setConfig({ engine: '8thwall', scale: absolute ? 'absolute' : 'responsive', depthFix, surfaceFix, video: false });
  tel.start(() => ({
    phase: model ? 'placed' : 'scan',
    depthScale: depth.scale ? +depth.scale.toFixed(4) : null,
    scaleDrift: depth.drift != null ? +depth.drift.toFixed(3) : null,
    realWidthM: realWidthM ? +realWidthM.toFixed(3) : null,
    rehits,
    lastRehitCm: +lastRehitCm.toFixed(1),
    depthRtt: depth.rtt ? Math.round(depth.rtt) : null,
  }));
  XR8.XrController.configure({ scale: absolute ? 'absolute' : 'responsive' });
  XR8.Threejs.configure({ renderCameraTexture: true }); // 讓 three.js 拿得到相機材質（AI 深度的備用取像來源）
  XR8.addCameraPipelineModules([
    XR8.GlTextureRenderer.pipelineModule(), // 相機畫面
    XR8.Threejs.pipelineModule(), // three.js 場景
    XR8.XrController.pipelineModule(), // SLAM 追蹤
    XR8.CameraPixelArray.pipelineModule({ luminance: false, maxDimension: 480 }), // 相機像素（給 AI 深度）
    sceneModule(),
  ]);
  const canvas = $('camerafeed');
  // 畫布用 CSS 像素大小：8th Wall 自己會乘上裝置像素比。之前這裡先乘了 devicePixelRatio，
  // 結果在 iPad（2 倍）上畫面被放大 2 倍、只看得到左上角四分之一（可視範圍變窄、瞄準圈跑到右下角）
  canvas.width = innerWidth;
  canvas.height = innerHeight;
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
    onUpdate: ({ processCpuResult }) => {
      const { camera } = window.XR8.Threejs.xrScene();
      tel?.frame(true);
      if (depth && !depth.debugKeys && processCpuResult) depth.debugKeys = Object.keys(processCpuResult).join(',') || '（無）';
      const cpa = processCpuResult?.camerapixelarray;
      depth?.maybeCapture(cpa && cpa.pixels ? cpa : readCameraTexture, camera, (x, y) => {
        const h = hitAt(x, y); // 量尺度用：平面或特徵點都可以（都有 3D 位置）
        return h ? h.position : null;
      });
      if (model) keepRealSize(camera);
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
      $('badge').textContent = `${scaleMode} · ${depth ? depth.describe() : ''}${realWidthM ? ` · 沙盒寬 ${(realWidthM * 100).toFixed(0)} cm` : ''}${rehits ? ` · 平面貼合 ${rehits} 次（上次 ${lastRehitCm.toFixed(1)} cm）` : ''}`;
    },
  };
}

const canvas = () => $('camerafeed');

// 備用取像：把 8th Wall 提供給 three.js 的相機材質畫到小的 render target 再讀回像素（畫面方向、與顯示對齊）
let rt = null;
let quadScene = null;
let quadCam = null;
function readCameraTexture() {
  const { renderer, cameraTexture } = window.XR8.Threejs.xrScene();
  if (!renderer || !cameraTexture) return null;
  const w = 360;
  const h = Math.round((w * innerHeight) / innerWidth);
  if (!rt || rt.width !== w || rt.height !== h) {
    rt = new THREE.WebGLRenderTarget(w, h);
    quadScene = new THREE.Scene();
    quadCam = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1);
    quadScene.add(new THREE.Mesh(new THREE.PlaneGeometry(2, 2), new THREE.MeshBasicMaterial({ map: cameraTexture, depthTest: false })));
  }
  const prev = renderer.getRenderTarget();
  renderer.setRenderTarget(rt);
  renderer.render(quadScene, quadCam);
  const buf = new Uint8Array(w * h * 4);
  renderer.readRenderTargetPixels(rt, 0, 0, w, h, buf);
  renderer.setRenderTarget(prev);
  // readPixels 是由下往上：翻成由上往下
  const pixels = new Uint8Array(w * h * 4);
  for (let y = 0; y < h; y++) pixels.set(buf.subarray((h - 1 - y) * w * 4, (h - y) * w * 4), y * w * 4);
  return { cols: w, rows: h, rowBytes: w * 4, pixels, displayAligned: true };
}

function hitAt(x, y, surfaceOnly = false) {
  const hits = window.XR8.XrController.hitTest(x, y, surfaceOnly ? HIT_TYPES.slice(0, 2) : HIT_TYPES);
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
  // 實際寬度：有 AI 深度尺度就用公尺記下，之後尺度怎麼變都維持這個大小
  realWidthM = depth && depth.scale ? baseScale * userScale * depth.scale : null;
  tel?.event('place', { engine: '8thwall', units: +(baseScale * userScale).toFixed(3), realWidthM: realWidthM ? +realWidthM.toFixed(3) : null });
  status(`沙盒已放置（${hitName(hit.type)}、${scaleMode}）· 點別處可移動`);
}

// 每一格：(1) 依 AI 深度把沙盒維持在固定的實際大小；(2) 每 0.3 秒在沙盒中心的畫面位置做 hit-test，貼回目前的平面
function keepRealSize(camera) {
  if (depthFix && depth && depth.scale) {
    if (!realWidthM) realWidthM = baseScale * userScale * depth.scale; // 放置時還沒量到：用第一次量到的尺度
    const targetBase = realWidthM / depth.scale / userScale;
    const prevBase = baseScale;
    baseScale += (targetBase - baseScale) * 0.05; // 約 0.3 秒時間常數，避免跳動
    if (Math.abs(baseScale / prevBase - 1) > 1e-4) applyScale();
  }
  const now = performance.now();
  if (surfaceFix && now - lastRehit > 300) {
    lastRehit = now;
    const p = holder.position.clone().project(camera);
    if (p.z < 1 && Math.abs(p.x) < 0.8 && Math.abs(p.y) < 0.8) {
      const h = hitAt((p.x + 1) / 2, (1 - p.y) / 2, true);
      const size = baseScale * userScale;
      if (h) {
        const d = h.position.distanceTo(holder.position);
        if (d > size * 0.01 && d < size * 0.5) {
          holder.position.lerp(h.position, 0.3);
          rehits++;
          lastRehitCm = d * (depth?.scale || 1) * 100;
        }
      }
    }
  }
}

function applyScale() {
  if (model) model.root.scale.setScalar(baseScale * userScale);
}

$('smaller').onclick = () => {
  userScale /= 1.25;
  if (realWidthM) realWidthM /= 1.25;
  applyScale();
};
$('bigger').onclick = () => {
  userScale *= 1.25;
  if (realWidthM) realWidthM *= 1.25;
  applyScale();
};
$('depthurl').value = localStorage.getItem('webslam.depthUrl.8w') || resolveDepthUrl(new URLSearchParams(location.search)) || 'https://192.168.0.141:8765';
$('recenter').onclick = () => {
  window.XR8.XrController.recenter();
  if (model) {
    holder.remove(model.root);
    model = null;
  }
  status('已重新定位，請重新放置');
};
