// 相機 SLAM 模式：iPhone（Safari 不支援 WebXR AR）與其他沒有 WebXR 的瀏覽器。
// 相機畫面送進 Worker 裡的 AlvaAR 算相機姿態與平面，主執行緒只負責顯示。
import * as THREE from 'three';
import { createModel, addSceneLights } from './model.js';

const STATUS_INIT = 0;
const STATUS_TRACKING = 1;
const STATUS_RESET = 2;

// AlvaAR 座標 → Three.js 座標（同 AlvaAR 官方 alva_ar_three.js）
const _m = new THREE.Matrix4();
const _q = new THREE.Quaternion();
function applyPose(pose, obj) {
  _m.fromArray(pose);
  _q.setFromRotationMatrix(_m);
  obj.quaternion.set(-_q.x, _q.y, _q.z, _q.w);
  obj.position.set(pose[12], -pose[13], -pose[14]);
}

function coverCrop(srcW, srcH, dstAspect) {
  const srcAspect = srcW / srcH;
  if (srcAspect > dstAspect) {
    const sw = srcH * dstAspect;
    return { sx: (srcW - sw) / 2, sy: 0, sw, sh: srcH };
  }
  const sh = srcW / dstAspect;
  return { sx: 0, sy: (srcH - sh) / 2, sw: srcW, sh };
}

async function openVideo(opts) {
  const video = document.createElement('video');
  video.setAttribute('playsinline', '');
  video.setAttribute('webkit-playsinline', '');
  video.muted = true;
  video.autoplay = true;

  if (opts.videoUrl) {
    // 測試用：用影片檔代替相機
    video.crossOrigin = 'anonymous';
    video.loop = true;
    video.src = opts.videoUrl;
  } else {
    video.srcObject = await navigator.mediaDevices.getUserMedia({
      audio: false,
      video: { facingMode: { ideal: 'environment' }, width: { ideal: 1280 }, height: { ideal: 720 } },
    });
  }

  await new Promise((resolve, reject) => {
    video.onloadedmetadata = resolve;
    video.onerror = () => reject(new Error('無法讀取影像來源'));
  });
  await video.play();
  return video;
}

export async function startSlam(ui, opts = {}) {
  ui.setStatus('開啟相機中…');
  const video = await openVideo(opts);
  ui.stage.appendChild(video);

  const cw = ui.stage.clientWidth;
  const ch = ui.stage.clientHeight;
  const procScale = Math.min(1, (opts.maxSize || 640) / Math.max(cw, ch));
  const pw = Math.round(cw * procScale);
  const ph = Math.round(ch * procScale);

  const procCanvas = document.createElement('canvas');
  procCanvas.width = pw;
  procCanvas.height = ph;
  const procCtx = procCanvas.getContext('2d', { willReadFrequently: true });

  ui.setStatus('載入定位模組…');
  const worker = new Worker(new URL('./slam-worker.js', import.meta.url), { type: 'module' });
  const intrinsics = await new Promise((resolve, reject) => {
    worker.onmessage = (e) => {
      if (e.data.type === 'ready') resolve(e.data.intrinsics);
      else if (e.data.type === 'error') reject(new Error(e.data.message));
    };
    worker.onerror = (e) => reject(new Error(e.message || '定位模組載入失敗'));
    worker.postMessage({ type: 'init', width: pw, height: ph, fov: opts.fov || 45 });
  });

  // Three.js 相機視角要和 SLAM 使用的內參一致，模型才會貼在畫面上的正確位置
  const vfov = THREE.MathUtils.radToDeg(2 * Math.atan(ph / 2 / intrinsics.fy));
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  renderer.setPixelRatio(window.devicePixelRatio);
  renderer.setSize(cw, ch);
  renderer.setClearColor(0x000000, 0);
  renderer.shadowMap.enabled = true;
  ui.stage.appendChild(renderer.domElement);

  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(vfov, cw / ch, 0.01, 1000);
  scene.add(camera);
  addSceneLights(scene);

  // 瞄準圈（與 WebXR 模式同樣外觀）；AlvaAR 平面的法向量是本地 +Z
  const reticle = new THREE.Mesh(
    new THREE.RingGeometry(0.07, 0.09, 40),
    new THREE.MeshBasicMaterial({ color: 0x4fd1c5, side: THREE.DoubleSide })
  );
  reticle.visible = false;
  scene.add(reticle);

  const holder = new THREE.Group();
  holder.visible = false;
  scene.add(holder);
  const upright = new THREE.Group(); // 把模型的 +Y 轉到平面的 +Z
  upright.rotation.x = Math.PI / 2;
  holder.add(upright);
  const model = createModel();
  // 單眼 SLAM 沒有真實尺度，地圖單位因每次初始化而異。
  // 所以大小以「相機到平面的距離」為基準：模型高約為距離的 35%，使用者再用 ± 調整倍率。
  let userScale = 1;
  let baseScale = 1;
  const applyModelScale = () => model.root.scale.setScalar(baseScale * userScale);
  upright.add(model.root);
  const _planePos = new THREE.Vector3();
  const distanceTo = (pose) => {
    _planePos.set(pose[12], -pose[13], -pose[14]);
    return Math.max(1e-4, camera.position.distanceTo(_planePos));
  };

  const dots = ui.points;
  dots.width = cw;
  dots.height = ch;
  const dotCtx = dots.getContext('2d');

  ui.setBadge(`相機 SLAM · AlvaAR · ${pw}×${ph}`);
  ui.setStatus('左右平移手機，建立追蹤');

  let busy = false;
  let tracking = false;
  let frameCount = 0;
  let lastPlane = null;
  let placeRequested = false;
  let running = true;
  let slamMs = 0;
  const debug = (window.__slamDebug = { counts: {}, planes: { found: 0, none: 0 } });

  function place(planePose) {
    baseScale = distanceTo(planePose) * 0.35;
    applyModelScale();
    applyPose(planePose, holder);
    upright.rotation.set(Math.PI / 2, 0, 0);
    holder.updateMatrixWorld(true);
    // 如果平面法向量朝下（相機在平面背面），把模型翻正
    let local = upright.worldToLocal(camera.position.clone());
    if (local.y < 0) {
      upright.rotation.x = -Math.PI / 2;
      holder.updateMatrixWorld(true);
      local = upright.worldToLocal(camera.position.clone());
    }
    model.root.rotation.y = Math.atan2(local.x, local.z);
    holder.visible = true;
    ui.setStatus('已放置。點其他位置可移動模型');
  }

  worker.onmessage = (e) => {
    const r = e.data;
    if (r.type !== 'result') return;
    busy = false;
    slamMs = slamMs * 0.9 + r.ms * 0.1;
    debug.counts[r.status] = (debug.counts[r.status] || 0) + 1;
    if (r.planeRequest) debug.planes[r.plane ? 'found' : 'none']++;

    dotCtx.clearRect(0, 0, cw, ch);

    if (r.status === STATUS_TRACKING) {
      tracking = true;
      applyPose(r.pose, camera);
      if (r.planeRequest) {
        if (r.plane) {
          lastPlane = r.plane;
          applyPose(r.plane, reticle);
          reticle.scale.setScalar(distanceTo(r.plane) * 1.2); // 圈半徑約為距離的 10%
          reticle.visible = true;
          if (placeRequested) {
            placeRequested = false;
            place(r.plane);
          } else if (!holder.visible) {
            ui.setStatus('點螢幕放置模型');
          }
        } else {
          reticle.visible = false;
          if (!holder.visible) ui.setStatus('對準有紋理的平面');
        }
      }
      if (holder.visible) model.root.visible = true;
    } else {
      tracking = false;
      reticle.visible = false;
      model.root.visible = false;
      if (r.status === STATUS_RESET) {
        // 地圖重建後座標系不同，舊的放置位置已失效
        holder.visible = false;
        lastPlane = null;
        ui.setStatus('追蹤中斷，請左右平移手機重新建立');
      } else if (!holder.visible) {
        ui.setStatus('左右平移手機，建立追蹤');
      }
      if (r.points) {
        dotCtx.fillStyle = 'rgba(255,255,255,0.85)';
        const k = 1 / procScale;
        for (const p of r.points) dotCtx.fillRect(p.x * k - 1.5, p.y * k - 1.5, 3, 3);
      }
    }
    ui.setBadge(`相機 SLAM · AlvaAR · ${pw}×${ph} · ${slamMs.toFixed(0)} ms/幀`);
  };

  let lastVideoTime = -1;
  function sendFrame() {
    if (!running || busy || video.readyState < 2) return;
    if (video.currentTime === lastVideoTime) return; // 同一張畫面不重複送
    lastVideoTime = video.currentTime;
    const crop = coverCrop(video.videoWidth, video.videoHeight, cw / ch);
    procCtx.drawImage(video, crop.sx, crop.sy, crop.sw, crop.sh, 0, 0, pw, ph);
    const img = procCtx.getImageData(0, 0, pw, ph);
    frameCount++;
    // 每 6 幀找一次平面更新瞄準圈；使用者點擊時立刻找
    const findPlane = tracking && (placeRequested || frameCount % 6 === 0);
    busy = true;
    worker.postMessage(
      { type: 'frame', buffer: img.data.buffer, findPlane, iterations: placeRequested ? 300 : 120 },
      [img.data.buffer]
    );
  }

  // 追蹤用計時器（約 30 fps）驅動，不綁在畫面更新上，畫面掉幀時追蹤仍能持續
  const frameTimer = setInterval(sendFrame, 33);

  function loop(t) {
    if (!running) return;
    model.update(t);
    renderer.render(scene, camera);
    requestAnimationFrame(loop);
  }
  requestAnimationFrame(loop);

  function onTap(e) {
    if (e.target.closest('#toolbar, .panel')) return;
    if (!tracking) return;
    if (lastPlane && reticle.visible) place(lastPlane);
    else {
      placeRequested = true;
      ui.setStatus('尋找平面中…');
    }
  }
  window.addEventListener('pointerup', onTap);

  function onResize() {
    // 處理解析度與內參固定在啟動時；旋轉螢幕需重新整理
    if (Math.abs(ui.stage.clientWidth - cw) > 2 || Math.abs(ui.stage.clientHeight - ch) > 2) {
      ui.setStatus('畫面方向改變，請重新整理頁面');
    }
  }
  window.addEventListener('resize', onResize);

  return {
    reset() {
      holder.visible = false;
      reticle.visible = false;
      lastPlane = null;
      placeRequested = false;
      worker.postMessage({ type: 'reset' });
      ui.setStatus('左右平移手機，建立追蹤');
    },
    scaleBy(k) {
      userScale = THREE.MathUtils.clamp(userScale * k, 0.1, 10);
      applyModelScale();
    },
    stop() {
      running = false;
      clearInterval(frameTimer);
      window.removeEventListener('pointerup', onTap);
      window.removeEventListener('resize', onResize);
      worker.terminate();
      video.srcObject?.getTracks().forEach((tr) => tr.stop());
      video.remove();
      renderer.domElement.remove();
      renderer.dispose();
      dotCtx.clearRect(0, 0, cw, ch);
    },
  };
}
