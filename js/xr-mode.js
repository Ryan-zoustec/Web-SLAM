// WebXR 模式：Android Chrome（ARCore）、Meta Quest 等支援 immersive-ar 的瀏覽器。
// 平面偵測與追蹤都由裝置原生 SLAM 負責，網頁只做 hit-test 與錨點。
import * as THREE from 'three';
import { createModel, addSceneLights } from './model.js';
import { ScanCoverage } from './scan.js';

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

  const model = createModel();
  let scale = 0.2; // 公尺
  model.root.scale.setScalar(scale);
  holder.add(model.root);

  await renderer.xr.setSession(session);
  const refSpace = renderer.xr.getReferenceSpace();
  const viewerSpace = await session.requestReferenceSpace('viewer');
  const hitSource = await session.requestHitTestSource({ space: viewerSpace });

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

    holder.matrix.fromArray(pose.transform.matrix);
    holder.visible = true;
    faceCamera();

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
    ui.setStatus('已放置。點其他位置可移動模型');
  });

  // 點工具列時不要觸發放置
  ui.toolbar.addEventListener('beforexrselect', (e) => e.preventDefault());

  renderer.setAnimationLoop((t, frame) => {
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
        renderer.xr.getCamera().getWorldDirection(fwd);
        coverage.add(fwd, up);
        const progress = 0.6 * coverage.ratio + 0.4 * Math.min(1, hitFrames / 60);
        ui.scan.set(progress, `掃描 ${coverage.degrees}°／${coverage.target}° · 平面偵測 ${hitFrames}`, hitFrames >= 5);
        if (progress >= 1) finishScan();
      }

      if (anchor && holder.visible) {
        const ap = frame.getPose(anchor.anchorSpace, refSpace);
        if (ap) holder.matrix.fromArray(ap.transform.matrix);
      }
    }
    model.update(t);
    renderer.render(scene, camera);
  });

  session.addEventListener('end', () => {
    renderer.setAnimationLoop(null);
    hitSource.cancel?.();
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
      scale = THREE.MathUtils.clamp(scale * k, 0.03, 3);
      model.root.scale.setScalar(scale);
    },
    stop() {
      session.end();
    },
  };
}
