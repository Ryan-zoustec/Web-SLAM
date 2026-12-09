// 相機 SLAM 模式：iPhone（Safari 不支援 WebXR AR）與其他沒有 WebXR 的瀏覽器。
// 流程：初始化（左右平移）→ 掃描（記錄平面、校正視角）→ 點螢幕放置 → 放置後持續修正平面。
// 相機畫面送進 Worker 裡的 AlvaAR 算相機姿態與平面，主執行緒只負責融合與顯示。
import * as THREE from 'three';
import { createModel, addSceneLights } from './model.js';
import { sensors, relativeRotation } from './sensors.js';
import { ScanCoverage, PlaneFusion, FocalCalibrator, alvaFocal, alvaFovForFocal } from './scan.js';

const STATUS_TRACKING = 1;
const STATUS_RESET = 2;
const Z = new THREE.Vector3(0, 0, 1);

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

// ---- 每支手機記住校正後的焦距（以影像高度為單位，換解析度、換視窗大小都適用）----
const STORE_KEY = 'webslam.focal.v1';
const deviceKey = () => `${screen.width}x${screen.height}@${window.devicePixelRatio}|${navigator.userAgent}`;
function loadFocal() {
  try {
    return JSON.parse(localStorage.getItem(STORE_KEY) || '{}')[deviceKey()] || null;
  } catch {
    return null;
  }
}
function saveFocal(fNorm) {
  try {
    const all = JSON.parse(localStorage.getItem(STORE_KEY) || '{}');
    const old = all[deviceKey()];
    let v = fNorm;
    if (old) {
      // 每次只往新值走一半、且單次最多變 15%：多用幾次會逐漸收斂，不會被一次失準的校正帶偏
      v = THREE.MathUtils.clamp(old.fNorm * 0.5 + fNorm * 0.5, old.fNorm * 0.85, old.fNorm * 1.15);
    }
    all[deviceKey()] = { fNorm: v, sessions: (old?.sessions || 0) + 1, updated: Date.now() };
    localStorage.setItem(STORE_KEY, JSON.stringify(all));
    return all[deviceKey()];
  } catch {
    return null;
  }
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
  const crop = coverCrop(video.videoWidth, video.videoHeight, cw / ch);
  // 焦距（處理影像像素）↔ 正規化焦距（影像高度單位）
  const toNorm = (f) => (f * crop.sh) / (ph * video.videoHeight);
  const fromNorm = (n) => (n * ph * video.videoHeight) / crop.sh;

  const procCanvas = document.createElement('canvas');
  procCanvas.width = pw;
  procCanvas.height = ph;
  const procCtx = procCanvas.getContext('2d', { willReadFrequently: true });

  // ---- 同步畫面模式：顯示「SLAM 正在算的那一張」而不是即時影像 ----
  // 即時模式：背景最新，但模型姿態落後一次計算 → 手機移動時模型像在滑。
  // 同步模式：背景和姿態來自同一張畫面 → 模型完全貼合，代價是整個畫面晚一點。
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const makeCanvas = () => {
    const c = document.createElement('canvas');
    c.width = Math.round(cw * dpr);
    c.height = Math.round(ch * dpr);
    return c;
  };
  const pendingCanvas = makeCanvas(); // 送去計算的那張（等結果回來才顯示）
  const pendingCtx = pendingCanvas.getContext('2d');
  const syncCanvas = makeCanvas(); // 實際顯示的同步畫面
  syncCanvas.className = 'camera-sync';
  const syncCtx = syncCanvas.getContext('2d');
  ui.stage.appendChild(syncCanvas);
  let syncMode = !!opts.sync;
  function applySyncMode() {
    // iOS 上把 video 設成 visibility:hidden 可能停止更新畫面，所以用透明度
    video.style.opacity = syncMode ? '0' : '1';
    syncCanvas.style.display = syncMode ? 'block' : 'none';
  }
  applySyncMode();
  let latency = 0; // 從取得畫面到拿到結果的時間

  // ---- 決定起始視角：網址指定 > 這支手機上次校正的結果 > 預設 45° ----
  const stored = loadFocal();
  let fovParam = opts.fov || (stored ? alvaFovForFocal(pw, ph, fromNorm(stored.fNorm)) : 45);
  const canCalibrate = !opts.fov && !opts.videoUrl;
  let calibInfo = opts.fov ? '視角手動指定' : stored ? `視角已校正 ${stored.sessions} 次` : '視角未校正';

  // ---- Three.js ----
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  renderer.setPixelRatio(window.devicePixelRatio);
  renderer.setSize(cw, ch);
  renderer.setClearColor(0x000000, 0);
  renderer.shadowMap.enabled = true;
  ui.stage.appendChild(renderer.domElement);

  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(60, cw / ch, 0.001, 1000);
  scene.add(camera);
  addSceneLights(scene);

  // 瞄準圈（與 WebXR 模式同樣外觀）：顯示畫面中心射線打到融合平面的位置
  const reticle = new THREE.Mesh(
    new THREE.RingGeometry(0.07, 0.09, 40),
    new THREE.MeshBasicMaterial({ color: 0x4fd1c5, side: THREE.DoubleSide })
  );
  reticle.visible = false;
  scene.add(reticle);

  const holder = new THREE.Group(); // 本地 +Z = 平面法向量
  holder.visible = false;
  scene.add(holder);
  const upright = new THREE.Group(); // 把模型的 +Y 轉到平面的 +Z
  upright.rotation.x = Math.PI / 2;
  holder.add(upright);
  const model = createModel();
  upright.add(model.root);
  // 單眼 SLAM 沒有真實尺度：模型高約為「放置時相機到平面距離」的 35%，使用者再用 ± 調倍率
  let userScale = 1;
  let baseScale = 1;
  const applyModelScale = () => model.root.scale.setScalar(baseScale * userScale);

  const dots = ui.points;
  dots.width = cw;
  dots.height = ch;
  const dotCtx = dots.getContext('2d');

  // ---- 狀態 ----
  let worker = null;
  let focal = 1; // 目前 SLAM 使用的焦距（處理影像像素）
  let phase = 'init'; // init → scan → ready → placed
  let busy = false;
  let tracking = false;
  let frameCount = 0;
  let running = true;
  let slamMs = 0;
  let pendingMeta = null;
  let recalibrated = false;
  let upWorld = null; // 重力「上」方向（SLAM 世界座標，隨時間平均）
  const anchor = new THREE.Vector3();
  const scanTarget = opts.scanDeg || 180;
  let coverage = new ScanCoverage(scanTarget);
  const fusion = new PlaneFusion();
  let calib = new FocalCalibrator();
  const debug = (window.__slamDebug = { counts: {}, planes: { found: 0, none: 0 } });

  const tmpPlane = new THREE.Object3D();
  const raycaster = new THREE.Raycaster();
  const tmpQ = new THREE.Quaternion();

  async function startEngine(fov) {
    if (worker) worker.terminate();
    busy = false;
    worker = new Worker(new URL('./slam-worker.js', import.meta.url), { type: 'module' });
    const intrinsics = await new Promise((resolve, reject) => {
      worker.onmessage = (e) => {
        if (e.data.type === 'ready') resolve(e.data.intrinsics);
        else if (e.data.type === 'error') reject(new Error(e.data.message));
      };
      worker.onerror = (e) => reject(new Error(e.message || '定位模組載入失敗'));
      worker.postMessage({ type: 'init', width: pw, height: ph, fov });
    });
    focal = intrinsics.fy;
    fovParam = fov;
    // Three.js 相機視角要和 SLAM 使用的焦距一致，模型才會貼在畫面上的正確位置
    camera.fov = THREE.MathUtils.radToDeg(2 * Math.atan(ph / 2 / focal));
    camera.updateProjectionMatrix();
    worker.onmessage = onResult;
  }

  function resetMapState() {
    phase = 'init';
    holder.visible = false;
    reticle.visible = false;
    fusion.reset();
    coverage.reset();
    calib.samples.length = 0; // 新地圖的座標系不同，舊樣本不能再配對
    upWorld = null;
  }

  function badge() {
    const vdeg = camera.fov.toFixed(0);
    const mode = syncMode ? '同步畫面' : '即時畫面';
    ui.setBadge(`${mode} · 延遲 ${latency.toFixed(0)} ms · ${pw}×${ph} · 視角 ${vdeg}°（${calibInfo}）`);
  }

  function updateScanUI() {
    const planeRatio = Math.min(1, fusion.inliers / 20);
    const progress = 0.6 * coverage.ratio + 0.4 * planeRatio;
    const imu = canCalibrate && sensors.qReady ? ` · 視角樣本 ${calib.count}` : '';
    ui.scan.set(
      progress,
      `掃描 ${coverage.degrees}°／${coverage.target}° · 平面樣本 ${fusion.inliers}${imu}`,
      fusion.ready
    );
    if (progress >= 1) finishScan();
  }

  async function finishScan() {
    if (phase !== 'scan' || !fusion.ready) return;

    // 視角校正：用 IMU 與 SLAM 的旋轉量比值修正焦距，結果記在這支手機上
    const ratio = canCalibrate ? calib.ratio : null;
    if (ratio) {
      const fNew = focal * ratio;
      const saved = saveFocal(toNorm(fNew));
      if (saved) calibInfo = `視角已校正 ${saved.sessions} 次`;
      if (Math.abs(ratio - 1) > 0.08 && !recalibrated) {
        // 差太多：用新的焦距重開 SLAM，掃描目標減半
        recalibrated = true;
        phase = 'restarting';
        ui.scan.set(0, '已校正相機視角，重新啟動追蹤…', false);
        await startEngine(alvaFovForFocal(pw, ph, fromNorm(saved ? saved.fNorm : toNorm(fNew))));
        coverage = new ScanCoverage(Math.min(scanTarget, 90));
        calib = new FocalCalibrator();
        resetMapState();
        ui.setStatus('視角已校正。請再左右平移手機');
        return;
      }
    }

    phase = 'ready';
    ui.scan.hide();
    ui.setStatus('點螢幕放置模型');
  }
  ui.scan.onDone = finishScan;

  function onResult(e) {
    const r = e.data;
    if (r.type !== 'result') return;
    busy = false;
    const meta = pendingMeta;
    slamMs = slamMs * 0.9 + r.ms * 0.1;
    if (meta) latency = latency * 0.9 + (performance.now() - meta.t0) * 0.1;
    debug.counts[r.status] = (debug.counts[r.status] || 0) + 1;
    if (r.planeRequest) debug.planes[r.plane ? 'found' : 'none']++;
    debug.phase = phase;
    debug.calibRatio = calib.ratio;
    debug.calibCount = calib.count;
    debug.fov = fovParam;

    dotCtx.clearRect(0, 0, cw, ch);
    if (phase === 'restarting') return;

    if (r.status === STATUS_TRACKING) {
      tracking = true;
      applyPose(r.pose, camera);
      camera.updateMatrixWorld();

      if (phase === 'init') {
        phase = 'scan';
        ui.scan.show();
        ui.setStatus('慢慢環顧四周，掃描要活動的範圍');
      }

      // 重力方向：裝置座標 → SLAM 世界座標（相機本地座標 = 裝置座標）
      if (sensors.upReady) {
        const u = sensors.upDevice.clone().applyQuaternion(camera.quaternion);
        upWorld = upWorld ? upWorld.lerp(u, 0.05).normalize() : u;
      }

      if (phase === 'scan' && canCalibrate && meta?.imuQ) calib.add(camera.quaternion, meta.imuQ, relativeRotation);

      if (r.plane) {
        applyPose(r.plane, tmpPlane);
        const n = Z.clone().applyQuaternion(tmpPlane.quaternion);
        fusion.add(tmpPlane.position, n, upWorld, camera.position);
      }

      if (phase === 'scan') {
        const fwd = new THREE.Vector3(0, 0, -1).applyQuaternion(camera.quaternion);
        coverage.add(fwd, upWorld || fusion.normal || new THREE.Vector3(0, 1, 0));
        updateScanUI();
      }
      if (holder.visible) model.root.visible = true;
    } else {
      tracking = false;
      reticle.visible = false;
      model.root.visible = false;
      if (r.status === STATUS_RESET) {
        // AlvaAR 重建地圖後座標系不同，掃描結果與放置位置都失效
        resetMapState();
        ui.scan.show();
        ui.scan.set(0, '追蹤中斷，需要重新掃描', false);
        ui.setStatus('追蹤中斷，請左右平移手機重新建立');
      } else if (phase === 'init') {
        ui.setStatus('左右平移手機，建立追蹤');
      } else {
        ui.setStatus('追蹤暫時遺失，請回到剛才的畫面');
      }
    }

    if (r.points) {
      dotCtx.fillStyle = tracking ? 'rgba(79,209,197,0.8)' : 'rgba(255,255,255,0.85)';
      const k = 1 / procScale;
      for (const p of r.points) dotCtx.fillRect(p.x * k - 1.5, p.y * k - 1.5, 3, 3);
    }

    if (syncMode && meta?.synced) {
      // 背景換成這次計算用的畫面，並立刻用同一個姿態畫模型，兩者在同一個時間點更新
      syncCtx.drawImage(pendingCanvas, 0, 0);
      renderer.render(scene, camera);
    }
    badge();
  }

  let lastVideoTime = -1;
  function sendFrame() {
    if (!running || busy || !worker || phase === 'restarting' || video.readyState < 2) return;
    if (video.currentTime === lastVideoTime) return; // 同一張畫面不重複送
    lastVideoTime = video.currentTime;
    const t0 = performance.now();
    procCtx.drawImage(video, crop.sx, crop.sy, crop.sw, crop.sh, 0, 0, pw, ph);
    // 同步模式：同一瞬間另存一張顯示用的高解析畫面
    if (syncMode) pendingCtx.drawImage(video, crop.sx, crop.sy, crop.sw, crop.sh, 0, 0, pendingCanvas.width, pendingCanvas.height);
    const img = procCtx.getImageData(0, 0, pw, ph);
    frameCount++;
    // 找平面：掃描時每 3 幀一次；掃描完成後每 15 幀一次，只用來微調平面（減輕運算）
    const every = phase === 'scan' || phase === 'init' ? 3 : 15;
    const findPlane = tracking && frameCount % every === 0;
    pendingMeta = { imuQ: sensors.qReady ? sensors.q.clone() : null, t0, synced: syncMode };
    busy = true;
    worker.postMessage(
      { type: 'frame', buffer: img.data.buffer, findPlane, iterations: 120, wantPoints: phase === 'scan' },
      [img.data.buffer]
    );
  }

  function place(point) {
    anchor.copy(point);
    baseScale = camera.position.distanceTo(point) * 0.35;
    applyModelScale();
    holder.position.copy(point);
    holder.quaternion.setFromUnitVectors(Z, fusion.normal);
    holder.updateMatrixWorld(true);
    const local = upright.worldToLocal(camera.position.clone());
    model.root.rotation.y = Math.atan2(local.x, local.z); // 面向使用者
    holder.visible = true;
    phase = 'placed';
    ui.setStatus('已放置。點其他位置可移動模型');
  }

  function loop(t) {
    if (!running) return;

    if (tracking && fusion.ready && phase !== 'scan' && phase !== 'init') {
      // 瞄準圈：畫面中心射線 ∩ 融合平面
      raycaster.setFromCamera({ x: 0, y: 0 }, camera);
      const hit = fusion.intersect(raycaster.ray.origin, raycaster.ray.direction);
      if (hit) {
        reticle.position.copy(hit);
        reticle.quaternion.setFromUnitVectors(Z, fusion.normal);
        reticle.scale.setScalar(camera.position.distanceTo(hit) * 1.2);
        reticle.visible = true;
      } else reticle.visible = false;
    }

    if (phase === 'placed' && fusion.ready) {
      // 持續修正：平面估計越來越準時，模型平滑地跟著貼回平面
      const target = fusion.project(anchor);
      anchor.copy(target);
      holder.position.lerp(target, 0.08);
      tmpQ.setFromUnitVectors(Z, fusion.normal);
      holder.quaternion.slerp(tmpQ, 0.08);
    }

    model.update(t);
    renderer.render(scene, camera);
    requestAnimationFrame(loop);
  }

  function onTap(e) {
    if (e.target.closest('#toolbar, .panel, #scan')) return;
    if (!tracking) return;
    if (phase === 'scan') {
      ui.setStatus('先完成掃描，再點螢幕放置');
      return;
    }
    if (phase !== 'ready' && phase !== 'placed') return;
    // 點哪裡放哪裡：點擊位置的射線 ∩ 融合平面
    const rect = renderer.domElement.getBoundingClientRect();
    const ndc = { x: ((e.clientX - rect.left) / rect.width) * 2 - 1, y: -((e.clientY - rect.top) / rect.height) * 2 + 1 };
    raycaster.setFromCamera(ndc, camera);
    const hit = fusion.intersect(raycaster.ray.origin, raycaster.ray.direction) || fusion.center;
    place(hit);
  }

  function onResize() {
    // 處理解析度與內參固定在啟動時；旋轉螢幕需重新整理
    if (Math.abs(ui.stage.clientWidth - cw) > 2 || Math.abs(ui.stage.clientHeight - ch) > 2) {
      ui.setStatus('畫面方向改變，請重新整理頁面');
    }
  }

  ui.setStatus('載入定位模組…');
  await startEngine(fovParam);
  ui.setStatus('左右平移手機，建立追蹤');
  badge();

  // 追蹤用計時器（約 30 fps）驅動，不綁在畫面更新上，畫面掉幀時追蹤仍能持續
  const frameTimer = setInterval(sendFrame, 33);
  requestAnimationFrame(loop);
  window.addEventListener('pointerup', onTap);
  window.addEventListener('resize', onResize);

  return {
    reset() {
      worker.postMessage({ type: 'reset' });
      resetMapState();
      ui.scan.show();
      ui.scan.set(0, '重新掃描', false);
      ui.setStatus('左右平移手機，建立追蹤');
    },
    scaleBy(k) {
      userScale = THREE.MathUtils.clamp(userScale * k, 0.1, 10);
      applyModelScale();
    },
    toggleSync() {
      syncMode = !syncMode;
      if (syncMode) syncCtx.clearRect(0, 0, syncCanvas.width, syncCanvas.height);
      applySyncMode();
      badge();
      return syncMode;
    },
    stop() {
      running = false;
      clearInterval(frameTimer);
      window.removeEventListener('pointerup', onTap);
      window.removeEventListener('resize', onResize);
      worker.terminate();
      video.srcObject?.getTracks().forEach((tr) => tr.stop());
      video.remove();
      syncCanvas.remove();
      renderer.domElement.remove();
      renderer.dispose();
      dotCtx.clearRect(0, 0, cw, ch);
      ui.scan.hide();
    },
  };
}
