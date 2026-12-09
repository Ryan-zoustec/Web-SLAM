// WebXR 模式：Android Chrome（ARCore）、Meta Quest 等支援 immersive-ar 的瀏覽器。
// 平面偵測與追蹤都由裝置原生 SLAM 負責，網頁只做 hit-test 與錨點。
import * as THREE from 'three';
import { createModel, addSceneLights } from './model.js';
import { createSandbox } from './sandbox.js';
import { ScanCoverage } from './scan.js';
import { CoverageTiles } from './coverage-tiles.js';
import { saveFocal } from './fov-presets.js';

export async function isXRSupported() {
  try {
    return !!navigator.xr && (await navigator.xr.isSessionSupported('immersive-ar'));
  } catch {
    return false;
  }
}

export async function startXR(ui, opts = {}) {
  const session = await navigator.xr.requestSession('immersive-ar', {
    requiredFeatures: ['hit-test'],
    optionalFeatures: ['anchors', 'dom-overlay'],
    domOverlay: { root: ui.overlay },
  });

  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  renderer.setPixelRatio(window.devicePixelRatio);
  renderer.setSize(window.innerWidth, window.innerHeight);
  renderer.shadowMap.enabled = true;
  renderer.xr.enabled = true;
  renderer.xr.setReferenceSpaceType('local');
  ui.stage.appendChild(renderer.domElement);

  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(70, window.innerWidth / window.innerHeight, 0.01, 50);
  addSceneLights(scene);

  // 瞄準圈：顯示目前偵測到的平面位置
  const reticle = new THREE.Mesh(
    new THREE.RingGeometry(0.07, 0.09, 40).rotateX(-Math.PI / 2),
    new THREE.MeshBasicMaterial({ color: 0x4fd1c5 })
  );
  reticle.matrixAutoUpdate = false;
  reticle.visible = false;
  scene.add(reticle);

  // holder 的矩陣直接來自 hit-test / 錨點姿態（Y 軸 = 平面法向量）
  const holder = new THREE.Group();
  holder.matrixAutoUpdate = false;
  holder.visible = false;
  scene.add(holder);

  // 放置的內容：沙盒世界（預設）或機器人（?world=robot）。單位：公尺
  const world = opts.world === 'robot' ? 'robot' : 'sandbox';
  let model = world === 'robot' ? createModel() : createSandbox(1);
  let baseScale = world === 'robot' ? 0.2 : 0.5;
  let userScale = 1;
  const applyScale = () => model.root.scale.setScalar(baseScale * userScale);
  applyScale();
  holder.add(model.root);
  const anchorOffset = new THREE.Matrix4(); // 錨點姿態 → 內容中心（沙盒中心可能不在點擊位置）

  await renderer.xr.setSession(session);
  const refSpace = renderer.xr.getReferenceSpace();
  const viewerSpace = await session.requestReferenceSpace('viewer');
  const hitSource = await session.requestHitTestSource({ space: viewerSpace });

  // 掃描用：畫面上 3×3 條射線同時做 hit-test，打到平面的地方在地上上色（每格 12 公分）
  const tiles = new CoverageTiles(scene);
  const scanSources = [];
  if (typeof XRRay !== 'undefined') {
    for (const x of [-0.3, 0, 0.3]) {
      for (const y of [-0.45, -0.15, 0.15]) {
        try {
          const offsetRay = new XRRay({ x: 0, y: 0, z: 0, w: 1 }, { x, y, z: -1, w: 0 });
          scanSources.push(await session.requestHitTestSource({ space: viewerSpace, offsetRay }));
        } catch {
          /* 不支援 offsetRay 的瀏覽器只用中央那條 */
        }
      }
    }
  }
  const hitPos = new THREE.Vector3();
  function paintHit(result) {
    const pose = result.getPose(refSpace);
    if (!pose) return;
    const t = pose.transform.position;
    hitPos.set(t.x, t.y, t.z);
    if (!tiles.frame) tiles.setPlane(new THREE.Vector3(0, 1, 0), hitPos, 0.12);
    // 不同高度的平面（地板、桌面）分開看：離目前格子平面 8 公分以上的不畫
    if (Math.abs(hitPos.y - tiles.frame.origin.y) < 0.08) tiles.addPoint(hitPos);
  }

  const anchorsSupported = session.enabledFeatures ? session.enabledFeatures.includes('anchors') : true;
  ui.setBadge(`WebXR · 裝置原生追蹤${anchorsSupported ? ' · 錨點' : ''}`);
  ui.setStatus('慢慢環顧四周，掃描要活動的範圍');

  let lastHit = null;
  let anchor = null;

  // 掃描階段（與相機 SLAM 模式相同的流程）：先讓 ARCore 看過活動範圍，平面與追蹤會更穩
  let scanning = true;
  let hitFrames = 0;
  const coverage = new ScanCoverage(opts.scanDeg || 180);
  const up = new THREE.Vector3(0, 1, 0); // WebXR local 空間的 Y 軸就是重力反方向
  const fwd = new THREE.Vector3();
  ui.scan.show();
  ui.scan.set(0, '掃描中…', false);
  const finishScan = () => {
    if (!scanning || hitFrames < 5) return;
    scanning = false;
    tiles.visible = false;
    for (const s of scanSources) s.cancel?.();
    scanSources.length = 0;
    ui.scan.hide();
    ui.setStatus('點螢幕放置模型');
  };
  ui.scan.onDone = finishScan;

  function faceCamera() {
    holder.updateMatrixWorld(true);
    const camPos = new THREE.Vector3().setFromMatrixPosition(renderer.xr.getCamera().matrixWorld);
    const local = holder.worldToLocal(camPos);
    model.root.rotation.y = Math.atan2(local.x, local.z);
  }

  session.addEventListener('select', async () => {
    if (scanning) {
      ui.setStatus('先完成掃描，再點螢幕放置');
      return;
    }
    if (!lastHit) return;
    const pose = lastHit.getPose(refSpace);
    if (!pose) return;

    const hitM = new THREE.Matrix4().fromArray(pose.transform.matrix);
    holder.matrix.copy(hitM);
    holder.visible = true;
    faceCamera();

    if (world === 'sandbox') {
      // 面錨點：沙盒自動貼合掃描過的平面範圍（WebXR 的 local 空間 Y 軸朝上，水平面可直接用平移）
      const region = tiles.regionBox(1, new THREE.Vector3().setFromMatrixPosition(hitM), 1.5);
      const hitPos = new THREE.Vector3().setFromMatrixPosition(hitM);
      let w = 0.5;
      let d = 0.35;
      if (region && region.sizeMajor > 0.1 && Math.abs(region.center.y - hitPos.y) < 0.1) {
        w = region.sizeMajor * 0.92;
        d = region.sizeMinor * 0.92;
        holder.matrix.makeTranslation(region.center.x, hitPos.y, region.center.z);
      }
      holder.remove(model.root);
      model = createSandbox(d / w);
      holder.add(model.root);
      baseScale = w;
      applyScale();
      if (region) model.root.rotation.y = Math.atan2(region.axisMinor.x, region.axisMinor.z);
      else faceCamera();
      ui.setStatus(`沙盒已${region ? '貼合掃描範圍' : '放置'}（約 ${(w * userScale).toFixed(2)} × ${(d * userScale).toFixed(2)} 公尺）`);
    }
    anchorOffset.copy(hitM).invert().multiply(holder.matrix);

    if (anchor) {
      anchor.delete?.();
      anchor = null;
    }
    if (lastHit.createAnchor) {
      try {
        anchor = await lastHit.createAnchor();
      } catch {
        anchor = null;
      }
    }
    if (world !== 'sandbox') ui.setStatus('已放置。點其他位置可移動模型');
  });

  // 點工具列時不要觸發放置
  ui.toolbar.addEventListener('beforexrselect', (e) => e.preventDefault());

  // 讀出 ARCore 的相機視角存起來：同一支手機之後用相機 SLAM 模式（?slam）時直接用這個值
  let focalSaved = false;
  function saveArcoreFocal(frame) {
    const vp = frame.getViewerPose(refSpace);
    if (!vp || !vp.views.length) return;
    const pm = vp.views[0].projectionMatrix;
    // 直向：螢幕長邊是高度 → pm[5] = 1 / tan(垂直半視角)；焦距 ÷ 長邊 = pm[5] / 2
    // （手機螢幕比相機影像窄，畫面是把相機影像左右裁掉，長邊視角與相機一致）
    const portrait = window.innerHeight >= window.innerWidth;
    const fNorm = (portrait ? pm[5] : pm[0]) / 2;
    if (Number.isFinite(fNorm) && fNorm > 0.3 && fNorm < 2) {
      saveFocal(fNorm, 'xr');
      const deg = (2 * Math.atan(1 / (2 * fNorm)) * 180) / Math.PI;
      ui.setBadge(`WebXR · 裝置原生追蹤 · 相機長邊視角 ${deg.toFixed(1)}°（已記錄）`);
    }
    focalSaved = true;
  }

  renderer.setAnimationLoop((t, frame) => {
    if (frame && !focalSaved) saveArcoreFocal(frame);
    if (frame) {
      const hits = frame.getHitTestResults(hitSource);
      if (hits.length) {
        lastHit = hits[0];
        const p = lastHit.getPose(refSpace);
        if (p) {
          reticle.matrix.fromArray(p.transform.matrix);
          reticle.visible = true;
          hitFrames++;
          if (!holder.visible && !scanning) ui.setStatus('點螢幕放置模型');
        }
      } else {
        lastHit = null;
        reticle.visible = false;
      }

      if (scanning) {
        if (hits.length) paintHit(hits[0]);
        for (const src of scanSources) {
          const r = frame.getHitTestResults(src);
          if (r.length) paintHit(r[0]);
        }
        tiles.update();
        const xrCam = renderer.xr.getCamera();
        xrCam.getWorldDirection(fwd);
        coverage.add(fwd, up, new THREE.Vector3(0, 1, 0).applyQuaternion(xrCam.quaternion));
        const progress = 0.6 * coverage.ratio + 0.4 * Math.min(1, hitFrames / 60);
        ui.scan.set(
          progress,
          `掃描 ${coverage.degrees}°／${coverage.target}° · 平面偵測 ${hitFrames} · 已掃區塊 ${tiles.count}`,
          hitFrames >= 5
        );
        if (progress >= 1) finishScan();
      }

      if (anchor && holder.visible) {
        const ap = frame.getPose(anchor.anchorSpace, refSpace);
        if (ap) holder.matrix.fromArray(ap.transform.matrix).multiply(anchorOffset);
      }
    }
    model.update(t);
    renderer.render(scene, camera);
  });

  session.addEventListener('end', () => {
    renderer.setAnimationLoop(null);
    hitSource.cancel?.();
    for (const s of scanSources) s.cancel?.();
    renderer.domElement.remove();
    renderer.dispose();
    ui.scan.hide();
    ui.onEnd();
  });

  return {
    reset() {
      holder.visible = false;
      anchor?.delete?.();
      anchor = null;
      ui.setStatus('點螢幕重新放置模型');
    },
    scaleBy(k) {
      userScale = THREE.MathUtils.clamp(userScale * k, 0.1, 10);
      applyScale();
    },
    stop() {
      session.end();
    },
  };
}
