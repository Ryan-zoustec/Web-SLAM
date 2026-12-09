// 相機 SLAM 模式：iPhone（Safari 不支援 WebXR AR）與其他沒有 WebXR 的瀏覽器。
// 流程：初始化（左右平移）→ 掃描（記錄平面、校正視角）→ 點螢幕放置 → 放置後持續修正平面。
// 相機畫面送進 Worker 裡的 AlvaAR 算相機姿態與平面，主執行緒只負責融合與顯示。
import * as THREE from 'three';
import { createModel, addSceneLights } from './model.js';
import { createSandbox } from './sandbox.js';
import { sensors, relativeRotation, gyroDelta } from './sensors.js';
import { ScanCoverage, PlaneFusion, FocalCalibrator, alvaFovForFocal } from './scan.js';
import { CoverageTiles } from './coverage-tiles.js';
import { PosePredictor } from './pose-filter.js';
import { loadFocal, saveFocal, presetFocal, describeFocal } from './fov-presets.js';
import { runRotationCalibration } from './fov-calibration.js';
import { DepthScale } from './depth-scale.js';
import { Relocalizer } from './relocalizer.js';
import { Telemetry } from './telemetry.js';

const STATUS_TRACKING = 1;
const STATUS_RESET = 2;
const STATUS_RELOCALIZING = 4; // 修改版核心：追丟但地圖保留，正在重新定位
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

const waitFor = (cond, ms) =>
  new Promise((resolve) => {
    const t0 = performance.now();
    const tick = () => (cond() || performance.now() - t0 > ms ? resolve() : setTimeout(tick, 50));
    tick();
  });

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
    // 逐格模式要能任意跳格：整支影片先讀進記憶體（有些伺服器不支援分段讀取，直接用網址會無法跳轉）
    video.src = opts.step ? URL.createObjectURL(await (await fetch(opts.videoUrl)).blob()) : opts.videoUrl;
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
  // 逐格模式不需要播放（只靠跳格）；背景分頁的瀏覽器也可能拒絕播放
  if (!opts.step) await video.play();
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
  const crop = coverCrop(video.videoWidth, video.videoHeight, cw / ch);
  // 焦距（處理影像像素）↔ 正規化焦距（焦距 ÷ 影像長邊，與解析度、裁切無關）
  const longPx = Math.max(video.videoWidth, video.videoHeight);
  const toNorm = (f) => (f * crop.sh) / (ph * longPx);
  const fromNorm = (n) => (n * longPx * ph) / crop.sh;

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

  // ---- 決定起始視角（三層來源）----
  //   網址 ?fov= 手動指定 > 這支手機記錄的值（ARCore 實測／原地轉動校正／掃描自我校正）> 機型預設 > 45°
  //   沒有任何記錄、又有陀螺儀時，先做一次「原地轉動校正」（可略過）
  // 測試影片：ARCore 錄製的實測焦距（?fnorm=，焦距 ÷ 影像長邊）
  let focalInfo = opts.fnorm ? { fNorm: opts.fnorm, source: 'xr', sessions: 1 } : opts.fov ? null : loadFocal();
  // 原地轉動校正只在 ?calibrate 時做（不再自動）：轉身時手機會位移，近物多移動，算出來的視角偏窄。
  // 結果和機型預設差超過 15% 就不採用（機型預設實測已相當接近）
  if (!opts.fov && !opts.videoUrl && opts.recalibrate) {
    await waitFor(() => sensors.qReady, 1500);
    if (sensors.qReady) {
      const r = await runRotationCalibration({ video, sensors, ui });
      const ref = await presetFocal();
      if (r && (!ref || Math.abs(Math.log(r.fNorm / ref.fNorm)) < Math.log(1.15))) focalInfo = saveFocal(r.fNorm, 'rotation');
      ui.scan.hide();
    }
  }
  const preset = opts.fov || focalInfo ? null : await presetFocal();
  const fNormStart = focalInfo?.fNorm ?? preset?.fNorm ?? null;
  let fovParam = opts.fov || (fNormStart ? alvaFovForFocal(pw, ph, fromNorm(fNormStart)) : 45);
  // 掃描時用「SLAM 轉動 vs 陀螺儀」微調；ARCore 實測過的值已經很準，就不再微調
  const canCalibrate = !opts.fov && !opts.videoUrl && focalInfo?.source !== 'xr';
  let calibInfo = opts.fov
    ? '視角手動指定'
    : focalInfo
      ? describeFocal(focalInfo)
      : preset
        ? `視角：機型預設（${preset.name}）`
        : '視角未校正';

  // ---- Three.js ----
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  renderer.setPixelRatio(window.devicePixelRatio);
  renderer.setSize(cw, ch);
  renderer.setClearColor(0x000000, 0);
  renderer.shadowMap.enabled = true;
  ui.stage.appendChild(renderer.domElement);

  const scene = new THREE.Scene();
  // camera：畫面上用的相機（陀螺儀預測、去抖動後的姿態）
  // slamCam：SLAM 那一幀的原始姿態，所有計算（平面、上色、校正）都用它
  const camera = new THREE.PerspectiveCamera(60, cw / ch, 0.001, 1000);
  const slamCam = new THREE.PerspectiveCamera(60, cw / ch, 0.001, 1000);
  scene.add(camera);
  const predictor = new PosePredictor();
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
  // 放置的內容：沙盒世界（預設）或機器人（?world=robot）
  const world = opts.world === 'robot' ? 'robot' : 'sandbox';
  let model = world === 'robot' ? createModel() : createSandbox(1);
  upright.add(model.root);
  function setContent(c) {
    upright.remove(model.root);
    model = c;
    upright.add(model.root);
    applyModelScale();
  }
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
  // ARCore 錄製的感測器資料（?track=…json，tools/arcore_to_test.py 產生）
  const sensorTrack = opts.track ? await (await fetch(opts.track)).json() : null;
  // 逐格模式（測試影片）與時鐘：逐格時所有「隔多久做一次」的判斷都用影片時間，結果才可重現
  const stepMode = !!(opts.step && opts.videoUrl);
  const clock = () => (stepMode ? video.currentTime * 1000 : performance.now());
  let recalibrated = false;
  let upWorld = null; // 重力「上」方向（SLAM 世界座標，隨時間平均）
  let upFlip = false; // 感測器正負號被判斷反了時設為 true
  const upSide = { right: 0, wrong: 0 };
  let lastTrackT = 0; // 最後一次成功追蹤的時間
  let core = 'legacy'; // 'sensors'：本專案修改過的 AlvaAR（陀螺儀輔助）；'legacy'：原版
  let gpuFlow = false; // 光流在 WebGPU 上算
  let canDepthInit = false; // 核心支援深度初始化
  let canRescale = false; // 核心支援整張地圖縮放（持續尺度校正）
  let simdCore = false;
  const scaleFix = { pending: false, last: 0, count: 0, lastS: 1, converged: false };
  const depthInit = { busy: false, lastTry: 0, points: 0 };
  let gpuMs = 0;
  let lastSentImuQ = null; // 上一張送出畫面時的陀螺儀姿態（算兩幀之間的轉動量）
  let lastFrameMeta = null; // requestVideoFrameCallback 給的這一格資訊（拍攝時間）
  let lastSentCapT = 0; // 上一張送出畫面的拍攝時間（performance.now 時間軸）
  let gyroFrames = 0; // 用原始陀螺儀算轉動的畫格數（徽章顯示）
  let coasting = false; // 地圖重建期間：模型留在畫面上，靠陀螺儀維持
  let relocalizing = false; // 核心正在對原地圖重新定位（地圖、平面、模型位置都還有效）
  let relocalizeStart = 0;
  let relocCount = 0; // 核心重新定位成功次數
  // 伺服器 AI 深度 → 真實尺度（有設定 ?depth= 才啟用）
  const depth = new DepthScale(opts.depthUrl);
  const MODEL_HEIGHT_M = 0.3; // 有真實尺度時，模型高 30 公分
  // 運行統計：有接本機深度 API 時，回傳定位狀況到伺服器（/stats 分析）
  const tel = new Telemetry(opts.depthUrl);
  // 一開始就確認深度 API 連得上；連不上時明白告訴使用者（手機上常見原因：這個瀏覽器還沒接受伺服器憑證、不在同一個網段）
  if (depth.enabled) {
    fetch(`${depth.url}/health`, { cache: 'no-store' })
      .then((r) => (r.ok ? (depth.healthy = true) : Promise.reject(new Error(`HTTP ${r.status}`))))
      .catch((err) => {
        depth.error = err && err.message ? err.message : String(err);
        ui.setStatus(`深度 API 連不上（${depth.url}）：請先在這個瀏覽器開該網址接受憑證，並確認手機與電腦在同一個網段`);
      });
  }
  let lostSince = 0;
  // 重新定位：放置時拍下參考畫面（放置點＋模型正前方一點），地圖重建後用平面單應性找回位置、朝向、大小
  const reloc = new Relocalizer();
  reloc.now = clock;
  let mapEpoch = 0; // 每次 AlvaAR 重建地圖 +1（不同地圖的座標不能比較）
  let recoverStart = 0;
  let lastRefCheck = 0;
  const RELOC_FALLBACK_MS = 8000; // 這麼久還比對不到，就改用「模型在畫面上的位置」放回
  let pendingReplace = null; // 追蹤中斷後要自動放回的模型位置
  let resetCount = 0; // AlvaAR 重建地圖（追蹤中斷）的次數
  const HOLD_MS = 3000; // 追蹤短暫遺失時，靠陀螺儀維持顯示的時間
  // 場景尺度：相機到平面的典型距離（單眼 SLAM 的單位是任意的）
  const sceneScale = () => {
    if (!fusion.samples.length) return predictor.scale || 1;
    const d = fusion.samples.map((s) => s.dist).sort((a, b) => a - b);
    return d[d.length >> 1] || 1;
  };
  const anchor = new THREE.Vector3();
  const scanTarget = opts.scanDeg || 180;
  let coverage = new ScanCoverage(scanTarget);
  const fusion = new PlaneFusion();
  let calib = new FocalCalibrator();
  const debug = (window.__slamDebug = { counts: {}, planes: { found: 0, none: 0 }, fusion, camera, slamCam, holder, depth, reloc });

  const raycaster = new THREE.Raycaster();
  const tiles = new CoverageTiles(scene);

  // 把這一幀追蹤到的特徵點投到融合平面上，打到的格子上色
  function paintCoverage(points) {
    if (!fusion.ready || !points || !points.length) return;
    const dists = fusion.samples.map((s) => s.dist).sort((a, b) => a - b);
    const scale = dists[dists.length >> 1] || 1;
    tiles.setPlane(fusion.normal, fusion.center, scale * 0.06);
    const step = Math.max(1, Math.floor(points.length / 150)); // 每幀最多投 150 個點
    const ndc = new THREE.Vector2();
    for (let i = 0; i < points.length; i += step) {
      ndc.set((points[i].x / pw) * 2 - 1, -(points[i].y / ph) * 2 + 1);
      raycaster.setFromCamera(ndc, slamCam);
      const hit = fusion.intersect(raycaster.ray.origin, raycaster.ray.direction);
      if (hit && hit.distanceTo(slamCam.position) < scale * 4) tiles.addPoint(hit);
    }
    tiles.update();
  }
  const tmpQ = new THREE.Quaternion();

  async function startEngine(fov) {
    if (worker) worker.terminate();
    busy = false;
    worker = new Worker(new URL('./slam-worker.js', import.meta.url), { type: 'module' });
    const intrinsics = await new Promise((resolve, reject) => {
      worker.onmessage = (e) => {
        if (e.data.type === 'ready') {
          core = e.data.core || 'legacy';
          gpuFlow = !!e.data.gpu;
          canDepthInit = !!e.data.depthInit;
          canRescale = !!e.data.rescale;
          simdCore = !!e.data.simd;
          debug.simd = simdCore;
          debug.gpu = gpuFlow;
          debug.core = core;
          resolve(e.data.intrinsics);
        }
        else if (e.data.type === 'error') reject(new Error(e.data.message));
      };
      worker.onerror = (e) => reject(new Error(e.message || '定位模組載入失敗'));
      worker.postMessage({ type: 'init', width: pw, height: ph, fov, core: opts.legacy ? 'legacy' : opts.simd ? 'sensors-simd' : 'sensors', gpu: opts.gpu !== false, deterministic: !!(opts.step && opts.videoUrl) });
    });
    focal = intrinsics.fy;
    fovParam = fov;
    // Three.js 相機視角要和 SLAM 使用的焦距一致，模型才會貼在畫面上的正確位置
    camera.fov = slamCam.fov = THREE.MathUtils.radToDeg(2 * Math.atan(ph / 2 / focal));
    camera.updateProjectionMatrix();
    slamCam.updateProjectionMatrix();
    worker.onmessage = onResult;
  }

  function resetMapState() {
    phase = 'init';
    holder.visible = false;
    reticle.visible = false;
    fusion.reset();
    coverage.reset();
    calib.samples.length = 0; // 新地圖的座標系不同，舊樣本不能再配對
    depth.reset(); // 新地圖的尺度也不同
    scaleFix.pending = false;
    scaleFix.converged = false; // 新地圖重新收斂
    upWorld = null;
    upSide.right = upSide.wrong = 0;
    tiles.clear();
    tiles.visible = true;
  }

  function badge() {
    const vdeg = camera.fov.toFixed(0);
    const mode = syncMode ? '同步畫面' : sensors.qReady ? '即時畫面＋陀螺儀預測' : '即時畫面';
    const fps = slamMs > 0 ? Math.min(30, 1000 / Math.max(slamMs, 33)).toFixed(0) : '–';
    ui.setBadge(
      `${core === 'sensors' ? (simdCore ? '陀螺儀核心（SIMD）' : '陀螺儀核心') : '原版核心'}${gpuFlow ? `＋GPU 光流（${gpuMs.toFixed(1)} ms）` : ''} · ${mode} · 計算 ${slamMs.toFixed(0)} ms（約 ${fps} fps）· 中斷 ${resetCount} 次 · ${pw}×${ph} · ${vdeg}°（${calibInfo}）` +
        (useBitmap ? ' · 快速取像' : '') +
        (core === 'sensors' && sensors.qReady ? ` · 陀螺儀：${sensors.gyroReady ? `原始轉速（${gyroFrames} 格）` : '姿態相減'}` : '') +
        (reloc.count ? ` · 接回參考 ${reloc.count} 張（可信 ${reloc.refs.filter((r) => r.trusted).length}）` : '') +
        (anchorFix.count ? ` · 錨點校正 ${anchorFix.count} 次` : '') +
        (scaleFix.count ? ` · 尺度校正 ${scaleFix.count} 次（上次 ×${scaleFix.lastS.toFixed(2)}）` : '') +
        depth.describe()
    );
  }

  function updateScanUI() {
    const planeRatio = fusion.ready ? Math.min(1, fusion.inliers / 15) : 0;
    const progress = 0.6 * coverage.ratio + 0.4 * planeRatio;
    const imu = canCalibrate && sensors.qReady ? ` · 視角樣本 ${calib.count}` : '';
    const area = tiles.count ? ` · 已掃區塊 ${tiles.count}` : '';
    // 沒有重力感測器時，平面方向要靠「在不同位置看到的平面」擬合，必須實際移動過
    const tiltHint = !upWorld && fusion.received >= 8 && !fusion.ready ? ' · 請多往不同方向移動' : '';
    ui.scan.set(
      progress,
      `掃描 ${coverage.degrees}°／${coverage.target}° · 平面樣本 ${fusion.inliers}／${fusion.received}${area}${imu}${tiltHint}`,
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
      const saved = saveFocal(toNorm(fNew), 'slam');
      if (saved) calibInfo = describeFocal(saved);
      if (saved && Math.abs(ratio - 1) > 0.08 && !recalibrated) { // 校正結果不合理（saved 為 null）就不採用
        // 差太多：用新的焦距重開 SLAM，掃描目標減半
        recalibrated = true;
        phase = 'restarting';
        ui.scan.set(0, '已校正相機視角，重新啟動追蹤…', false);
        await startEngine(alvaFovForFocal(pw, ph, fromNorm(saved.fNorm)));
        coverage = new ScanCoverage(Math.min(scanTarget, 90));
        calib = new FocalCalibrator();
        resetMapState();
        ui.setStatus('視角已校正。請再左右平移手機');
        return;
      }
    }

    phase = 'ready';
    tiles.visible = false;
    ui.scan.hide();
    ui.setStatus('點螢幕放置模型');
  }
  ui.scan.onDone = finishScan;

  function onResult(e) {
    const r = e.data;
    if (r.type === 'nobitmap') {
      useBitmap = false;
      busy = false;
      return;
    }
    if (r.type !== 'result') return;
    busy = false;
    const meta = pendingMeta;
    if (stepMode && (debug.trace = debug.trace || []).length < 3000)
      debug.trace.push([meta ? +meta.vt.toFixed(3) : null, r.status, r.pose ? r.pose.slice(12, 15).map((x) => +x.toFixed(5)) : null, r.points ? r.points.length : 0, r.plane ? 1 : 0, phase]);
    if (stepMode) {
      autoMeasureStep(meta);
      setTimeout(stepNext, 0);
    }
    if (r.status !== STATUS_TRACKING) {
      measureFrame(meta, false);
      if (meta?.refShot) refWanted = { trusted: meta.refShot.trusted }; // 這幀沒追蹤到，下一幀再拍
    }
    tel.frame(r.status === STATUS_TRACKING);
    if (r.status !== STATUS_TRACKING && tracking && !lostSince) {
      lostSince = performance.now();
      tel.event('lost_start', { status: r.status, phase });
    } else if (r.status === STATUS_TRACKING && lostSince) {
      tel.event('lost_end', { ms: Math.round(performance.now() - lostSince), phase });
      lostSince = 0;
    }
    slamMs = slamMs * 0.9 + r.ms * 0.1;
    if (r.gpuMs != null) gpuMs = gpuMs * 0.9 + r.gpuMs * 0.1;
    if (meta) latency = latency * 0.9 + (performance.now() - meta.t0) * 0.1;
    debug.counts[r.status] = (debug.counts[r.status] || 0) + 1;
    if (r.planeRequest) debug.planes[r.plane ? 'found' : 'none']++;
    debug.phase = phase;
    debug.calibRatio = calib.ratio;
    debug.calibCount = calib.count;
    debug.fov = fovParam;
    debug.useBitmap = useBitmap;
    debug.slamMs = slamMs;

    dotCtx.clearRect(0, 0, cw, ch);
    if (phase === 'restarting') return;

    // 核心已把地圖乘上 r.rescaled：網頁端所有世界座標的東西一起縮放（相機也縮放，投影不變，畫面不會跳）
    if (r.rescaled > 0) {
      scaleWorld(r.rescaled);
      depth.rescaled(r.rescaled); // 已累積的量測換算成新單位，不必重新累積
      scaleFix.pending = false;
      scaleFix.count++;
      scaleFix.lastS = r.rescaled;
      tel.event('rescale', { s: +r.rescaled.toFixed(4) });
      debug.rescales = scaleFix.count;
    }

    if (r.depthInitUsed > 0) {
      depthInit.points = r.depthInitUsed;
      tel.event('depth_init', { points: r.depthInitUsed });
      debug.depthInit = r.depthInitUsed;
      ui.setStatus(`已用 AI 深度完成初始化（${r.depthInitUsed} 點，公尺單位）`);
    }
    // 送特徵點去查深度：拿到後交給核心初始化（不必左右平移）
    if (meta?.depthInitShot && r.keypoints && r.keypoints.length >= 120 && r.status === 3 && !depthInit.busy) {
      const kp = r.keypoints; // [id, x, y] * n
      const n = Math.min(kp.length / 3, 300);
      const uv = [];
      for (let i = 0; i < n; i++) uv.push({ u: kp[i * 3 + 1] / pw, v: kp[i * 3 + 2] / ph });
      depthInit.busy = true;
      depth
        .depthsAt(meta.depthInitShot, uv)
        .then((ds) => {
          const data = new Float32Array(n * 4);
          for (let i = 0; i < n; i++) {
            data[i * 4] = kp[i * 3];
            data[i * 4 + 1] = kp[i * 3 + 1];
            data[i * 4 + 2] = kp[i * 3 + 2];
            data[i * 4 + 3] = typeof ds[i] === 'number' ? ds[i] : -1;
          }
          if (phase === 'init') worker.postMessage({ type: 'initFromDepth', data: data.buffer }, [data.buffer]);
        })
        .catch((err) => (depth.error = err && err.message ? err.message : String(err)))
        .finally(() => (depthInit.busy = false));
    }

    if (r.status === STATUS_TRACKING) {
      if (relocalizing) {
        // 核心在原地圖上找回相機位置：地圖、平面、模型都沒變，直接接續
        relocalizing = false;
        relocCount++;
        debug.coreRelocs = relocCount;
        tel.event('core_reloc', { ms: Math.round(performance.now() - relocalizeStart) });
        predictor.reset();
        if (phase === 'placed') ui.setStatus(`已在原地圖接回追蹤（${((performance.now() - relocalizeStart) / 1000).toFixed(1)} 秒）`);
      }
      tracking = true;
      applyPose(r.pose, slamCam);
      slamCam.updateMatrixWorld();
      measureFrame(meta, true);
      if (meta?.refShot && phase === 'placed') captureReference(slamCam, meta.refShot.trusted, meta.refShot.frame);
      if (stepMode) {
        anchorFix.step(clock());
        checkReferences(clock(), slamCam);
      }
      lastTrackT = clock();
      if (!coasting) predictor.update(slamCam.position, slamCam.quaternion, meta?.imuQ, meta?.t0 ?? performance.now(), sceneScale());

      if (phase === 'init') {
        // （之前這裡會在「初始化當下鏡頭沒朝下」時強制重來，但平移時手機自然會傾斜，
        //   造成剛建好的地圖一直被清掉、看起來像一直中斷，所以拿掉；只保留初始化前的朝下提示）
        if (pendingReplace) {
          // 追蹤中斷後自動復原：不用重新掃描，找到平面就把模型放回原來在畫面上的位置
          phase = 'recover';
          recoverStart = clock();
          ui.setStatus(reloc.count ? '追蹤已重建，比對放置點畫面中…' : '追蹤已重建，正在找回平面…');
        } else {
          phase = 'scan';
          ui.scan.show();
          ui.setStatus('鏡頭保持朝下，沿著活動範圍慢慢走一圈');
        }
      }

      // 重力方向：裝置座標 → SLAM 世界座標（相機本地座標 = 裝置座標）
      if (sensors.upReady) {
        const u = sensors.upDevice.clone().applyQuaternion(slamCam.quaternion);
        if (upFlip) u.negate();
        upWorld = upWorld ? upWorld.lerp(u, 0.05).normalize() : u;
      }

      if (phase === 'scan' && canCalibrate && meta?.imuQ) calib.add(slamCam.quaternion, meta.imuQ, relativeRotation);

      if (r.plane) {
        // 只用 AlvaAR 平面的位置（內點中心）；它回傳的旋轉實測不可靠，法向量由融合自己算
        const pl = r.plane;
        const p = new THREE.Vector3(pl[12], -pl[13], -pl[14]);
        const camFwd = new THREE.Vector3(0, 0, -1).applyQuaternion(slamCam.quaternion);
        // 沒有重力感測器時的法向量先驗：掃描期間視線方向的平均（取反向）
        if (!upWorld && (phase === 'scan' || phase === 'recover' || !fusion.prior)) {
          // 沒有重力時，核心的平面方向（RANSAC 找主平面）實測會抓到別的面，這裡用相機姿態近似；有重力的手機不走這裡。
          // 假設手機正著拿、斜 45° 左右看著桌面／地面：法向量 ≈ 「畫面上方」與「視線反方向」的平均
          // （只用視線反方向等於假設鏡頭垂直朝下，斜看桌面時會把平面算成接近直立）
          const camUp = new THREE.Vector3(0, 1, 0).applyQuaternion(slamCam.quaternion);
          const target = camFwd.clone().negate().add(camUp).normalize();
          fusion.prior = fusion.prior ? fusion.prior.lerp(target, 0.1).normalize() : target;
        }
        if (upWorld && Number.isFinite(p.x)) {
          // 鏡頭看著地面／桌面時一定是往下看：重力「上」若和鏡頭朝向同側，代表感測器正負號判斷錯了，翻過來
          if (upWorld.dot(camFwd) > 0) upSide.wrong++;
          else upSide.right++;
          if (upSide.wrong > upSide.right + 3) {
            upFlip = !upFlip;
            upWorld.negate();
            upSide.wrong = upSide.right = 0;
            fusion.reset();
          }
        }
        fusion.add(p, upWorld, slamCam.position);
        // 備用：沒有參考畫面、或比對了 8 秒還找不到 → 用「模型此刻在畫面上的位置」放回
        if (phase === 'recover' && fusion.ready && (reloc.count === 0 || clock() - recoverStart > RELOC_FALLBACK_MS)) {
          const ndc = holder.position.clone().project(camera);
          const at = coasting
            ? new THREE.Vector2(THREE.MathUtils.clamp(ndc.x, -0.9, 0.9), THREE.MathUtils.clamp(ndc.y, -0.9, 0.9))
            : pendingReplace.ndc;
          raycaster.setFromCamera(at, slamCam);
          const hit = fusion.intersect(raycaster.ray.origin, raycaster.ray.direction) || fusion.center;
          finishRecover(hit, slamCam, meta, {});
          tel.event('fallback_replace', { refs: reloc.count, ms: Math.round(performance.now() - recoverStart) });
          ui.setStatus(reloc.count ? '畫面比對不到，已依畫面位置接回' : '已接回新地圖');
        }
      }

      if (meta?.relocFrame && phase === 'recover' && fusion.ready) {
        const cam = slamCam.clone(); // 這一幀的姿態（比對結果回來時相機已經移動）
        cam.updateMatrixWorld();
        reloc.match(meta.relocFrame).then((res) => onRelocResult(res, cam, meta));
      } else if (meta?.relocFrame && phase === 'placed' && fusion.ready) {
        const cam = slamCam.clone();
        cam.updateMatrixWorld();
        const dir = new THREE.Vector3(0, 0, -1).applyQuaternion(cam.quaternion);
        const ids = reloc.trustedIds(dir, mapEpoch);
        if (ids.length) reloc.match(meta.relocFrame, ids).then((res) => onAnchorCheck(res, cam, meta.vt));
      }

      // 持續尺度校正：把地圖縮放成公尺。
      // 第一次（尚未收斂）：3 張畫面的中位數，一次校正到位。
      // 收斂之後：單張 AI 深度的雜訊有 ±30%，用幾秒的量測就大幅校正會讓整個世界忽大忽小（看起來就是模型前後亂跑）。
      // 所以改成用最近 60 筆量測（約 8–10 張畫面）的中位數，偏差超過 8% 才動，而且每次最多只改 4%、間隔至少 6 秒，慢慢追。
      const sinceFix = clock() - scaleFix.last;
      if (canRescale && depth.scale && !scaleFix.pending) {
        const s = THREE.MathUtils.clamp(depth.scale, 0.02, 50);
        const err = Math.abs(Math.log(s));
        let apply = 0;
        if (!scaleFix.converged) {
          if (depth.batches >= 3 && depth.ratios.length >= 15 && sinceFix > 3000) {
            if (err > Math.log(1.05)) apply = s;
            scaleFix.converged = true;
          }
        } else if (depth.batches >= 8 && depth.ratios.length >= 40 && sinceFix > 6000 && err > Math.log(1.08)) {
          apply = THREE.MathUtils.clamp(Math.sqrt(s), 0.96, 1.04);
        }
        if (apply) {
          scaleFix.pending = true;
          scaleFix.last = clock();
          worker.postMessage({ type: 'rescale', s: THREE.MathUtils.clamp(apply, 0.21, 4.9) });
        }
      }

      if (meta?.depthShot && fusion.ready) {
        // 平面上的已知點：融合平面中心 + 最近幾次偵測到的平面中心（投到平面上）
        const pts = [fusion.center.clone(), ...fusion.samples.slice(-10).map((x) => fusion.project(x.p))];
        depth.request(slamCam, pts);
      }

      if (phase === 'scan') {
        const fwd = new THREE.Vector3(0, 0, -1).applyQuaternion(slamCam.quaternion);
        const camUp = new THREE.Vector3(0, 1, 0).applyQuaternion(slamCam.quaternion);
        coverage.add(fwd, upWorld || fusion.normal || new THREE.Vector3(0, 1, 0), camUp);
        paintCoverage(r.points);
        updateScanUI();
      }
    } else {
      tracking = false;
      reticle.visible = false;
      if (r.status === STATUS_RELOCALIZING) {
        if (!relocalizing) {
          relocalizing = true;
          relocalizeStart = clock();
        }
        ui.setStatus('追蹤遺失：地圖保留中，回到剛才看過的地方就會接回');
      } else if (r.status === STATUS_RESET) {
        relocalizing = false;
        tel.event('reset', { phase });
        resetCount++;
        mapEpoch++;
        debug.resets = resetCount;
        // AlvaAR 重建地圖後座標系不同，舊的平面與位置都失效。
        // 若模型已放置：記下它在畫面上的位置，新地圖建好、找到平面後自動放回去
        if (phase === 'placed' || phase === 'recover') {
          if (phase === 'placed') {
            const ndc = holder.position.clone().project(camera);
            pendingReplace = {
              ndc: new THREE.Vector2(THREE.MathUtils.clamp(ndc.x, -0.9, 0.9), THREE.MathUtils.clamp(ndc.y, -0.9, 0.9)),
              userScale,
            };
          }
          resetMapState();
          // 最大化維持：有陀螺儀時模型不消失，留在原地靠陀螺儀轉向，直到新地圖找到平面再無縫接回
          coasting = sensors.qReady;
          if (coasting) {
            holder.visible = true;
            tiles.visible = false;
          } else {
            predictor.reset();
          }
          ui.setStatus('重建地圖中，模型維持顯示…');
        } else {
          resetMapState();
          predictor.reset();
          ui.scan.show();
          ui.scan.set(0, '追蹤中斷，需要重新掃描', false);
          ui.setStatus('追蹤中斷，請左右平移手機重新建立');
        }
      } else if (phase === 'init') {
        const base =
          canDepthInit && depth.enabled
            ? 'AI 深度初始化中…（對準地面或桌面，不用平移）'
            : sensors.upReady
              ? '鏡頭朝下對準地面，左右平移手機'
              : '鏡頭朝下對準地面或桌面，左右平移手機';
        ui.setStatus(pendingReplace ? `${base}（模型會自動放回）` : base);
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
      // 背景換成這次計算用的畫面，並立刻用同一個（未預測的）姿態畫模型，兩者在同一個時間點更新
      syncCtx.drawImage(pendingCanvas, 0, 0);
      camera.position.copy(slamCam.position);
      camera.quaternion.copy(slamCam.quaternion);
      camera.updateMatrixWorld();
      renderer.render(scene, camera);
    }
    badge();
  }

  let lastVideoTime = -1;
  function sendFrame() {
    if (!running || busy || !worker || phase === 'restarting' || video.readyState < 2) return;
    if (video.currentTime === lastVideoTime) return; // 同一張畫面不重複送
    // 初始化前：有重力感測器時，等鏡頭大致朝下（與垂直夾角 < 35°）才開始送畫面
    // （用絕對值：iOS 正負號可能判斷反，朝下或朝上都先放行，朝天花板的情況很少）
    // （修改版核心用重力判斷水平面，不需要朝下初始化）
    if (core === 'legacy' && phase === 'init' && !tracking && sensors.upReady && Math.abs(sensors.upDevice.z) < 0.82) {
      const tilt = Math.round((Math.acos(Math.min(1, Math.abs(sensors.upDevice.z))) * 180) / Math.PI);
      ui.setStatus(`請把鏡頭朝下對準地面（目前偏 ${tilt}°）`);
      return;
    }
    lastVideoTime = video.currentTime;
    const t0 = performance.now();
    const tc = clock();
    // 同步模式：同一瞬間另存一張顯示用的高解析畫面
    if (syncMode) pendingCtx.drawImage(video, crop.sx, crop.sy, crop.sw, crop.sh, 0, 0, pendingCanvas.width, pendingCanvas.height);
    frameCount++;
    // 找平面：掃描時每 3 幀一次；掃描完成後每 15 幀一次，只用來微調平面（減輕運算）
    const every = phase === 'scan' || phase === 'init' || phase === 'recover' ? 3 : 8;
    const findPlane = tracking && frameCount % every === 0;
    // 深度 API：與這張 SLAM 畫面同一瞬間拍下，結果回來時用這一幀的姿態比對
    let depthShot = false;
    if (tracking && fusion.ready && depth.due(tc)) {
      depth.capture(video, crop, tc);
      depthShot = true;
    }
    // 重新定位：地圖重建後，與這張 SLAM 畫面同一瞬間拍下，拿去和參考畫面比對
    const relocFrame =
      (phase === 'recover' && tracking && fusion.ready && reloc.due(tc)) || anchorCheckDue(tc) ? reloc.grab(video, crop) : null;
    // 深度初始化：初始化階段每 0.5 秒拍一張，核心處理完這一幀時順便回傳它的特徵點
    const wantDepthInit =
      canDepthInit && depth.enabled && phase === 'init' && !tracking && !depthInit.busy && tc - depthInit.lastTry > 500;
    const depthInitShot = wantDepthInit ? depth.captureInit(video, crop) : null;
    if (wantDepthInit) depthInit.lastTry = tc;
    const refShot = refWanted && phase === 'placed' ? { frame: reloc.grab(video, crop), trusted: refWanted.trusted } : null;
    if (refShot) refWanted = null;
    pendingMeta = { imuQ: sensors.qReady ? sensors.q.clone() : null, t0, synced: syncMode, depthShot, relocFrame, depthInitShot, refShot, vt: video.currentTime };
    busy = true;
    // 畫格時間：測試影片用影片時間；相機用送出這張畫面的時間（都比核心自己在處理當下讀時鐘準）
    const frameTime = opts.videoUrl ? video.currentTime * 1000 : t0;
    // ARCore 錄製的測試影片：把這一格的 ARCore 姿態（陀螺儀）與重力方向當作感測器資料（模擬手機上的情況）
    if (sensorTrack) {
      const row = sensorTrack.frames[Math.round(video.currentTime * sensorTrack.fps - 0.5)];
      if (row) {
        sensors.q.set(row.q[0], row.q[1], row.q[2], row.q[3]);
        sensors.qReady = true;
        sensors.upDevice.set(row.up[0], row.up[1], row.up[2]);
        sensors.upReady = true;
      }
    }
    // 這一格的拍攝時間：rVFC 的 captureTime（相機實際拍下）＞ presentationTime ＞ 送出時間
    const capT = lastFrameMeta?.captureTime || lastFrameMeta?.presentationTime || t0;
    lastFrameMeta = null;
    const msg = { type: 'frame', findPlane, iterations: 120, wantPoints: phase === 'scan', sensors: sensorPacket(capT), wantKeypoints: !!depthInitShot, frameTime };

    if (useBitmap) {
      // 快速路徑：瀏覽器在背景裁切、縮小成處理用的尺寸，Worker 裡再讀像素（主執行緒不卡）
      createImageBitmap(video, crop.sx, crop.sy, crop.sw, crop.sh, { resizeWidth: pw, resizeHeight: ph, resizeQuality: 'medium' })
        .then((bitmap) => worker.postMessage({ ...msg, bitmap }, [bitmap]))
        .catch(() => {
          useBitmap = false; // 不支援就退回一般路徑
          busy = false;
        });
      return;
    }
    procCtx.drawImage(video, crop.sx, crop.sy, crop.sw, crop.sh, 0, 0, pw, ph);
    const img = procCtx.getImageData(0, 0, pw, ph);
    worker.postMessage({ ...msg, buffer: img.data.buffer }, [img.data.buffer]);
  }
  // 快速路徑只在 Chromium（Android Chrome、桌機 Chrome／Edge）預設開啟：
  // Safari 從 video 建 ImageBitmap 可能會複製整張全解析度畫面，反而更慢、更容易追丟
  let useBitmap =
    typeof createImageBitmap === 'function' &&
    typeof OffscreenCanvas !== 'undefined' &&
    ('userAgentData' in navigator || opts.bitmap) &&
    !opts.noBitmap;

  // 給修改版核心的感測器資料：[旗標, 兩幀間轉動四元數 w x y z, 重力上方 x y z]
  // 裝置座標（x 右、y 上、z 朝使用者）→ OpenCV 相機座標（x 右、y 下、z 朝前）：y、z 取負
  function sensorPacket(capT = performance.now()) {
    if (core !== 'sensors') return null;
    const out = [0, 1, 0, 0, 0, 0, 0, 0];
    const q = sensors.qReady ? sensors.q.clone() : null;
    // 兩幀之間的轉動：優先用原始陀螺儀在「上一格拍攝 → 這一格拍攝」之間積分（時間準、不經過系統的姿態融合）；
    // 沒有就用兩次姿態快照相減（舊做法）
    const dg = !sensorTrack && sensors.gyroReady && lastSentCapT ? gyroDelta(lastSentCapT, capT) : null;
    lastSentCapT = capT;
    if (dg) gyroFrames++;
    if (dg || (q && lastSentImuQ)) {
      const d = dg || lastSentImuQ.clone().invert().multiply(q);
      if (d.w < 0) d.set(-d.x, -d.y, -d.z, -d.w);
      if (2 * Math.acos(Math.min(1, d.w)) < 1.0) {
        out[0] |= 1;
        out[1] = d.w;
        out[2] = d.x;
        out[3] = -d.y;
        out[4] = -d.z;
      }
    }
    lastSentImuQ = q;
    if (sensors.upReady) {
      const u = sensors.upDevice;
      const sgn = upFlip ? -1 : 1;
      out[0] |= 2;
      out[5] = u.x * sgn;
      out[6] = -u.y * sgn;
      out[7] = -u.z * sgn;
    }
    return out;
  }

  // opts.totalScale：指定整體大小（內容單位 → 世界；重新定位時沿用原本的實際大小）
  // opts.yawDir：內容正面（+Z）要朝的世界方向；沒給就面向使用者
  // opts.keepRefs：重新定位放回（保留參考畫面與內容）；使用者放置時會清掉重拍
  function place(point, cam = camera, opts = {}) {
    let center = point;
    let yawDir = opts.yawDir;
    let fitted = false;

    if (!opts.keepRefs && world === 'sandbox') {
      // 面錨點：以點擊位置為中心，方向與長寬比取自點擊點附近掃描過的平面範圍。
      // 大小限制在「相機到點擊點距離」的 0.4–1 倍：掃描時物體、牆面上的特徵點也會投到平面上把範圍撐大，
      // 而大面積對平面傾角誤差非常敏感（邊緣會浮起或陷下），不能讓沙盒無限放大。
      const dist = cam.position.distanceTo(point);
      const region = tiles.regionBox(2, point, dist * 1.2);
      let w = dist * 0.6;
      let d = w * 0.7;
      if (region && region.sizeMajor > 0 && region.sizeMinor > 0) {
        w = THREE.MathUtils.clamp(region.sizeMajor * 0.92, dist * 0.4, dist * 1.0);
        d = THREE.MathUtils.clamp(region.sizeMinor * 0.92, w * 0.4, w);
        yawDir = region.axisMinor.clone();
        fitted = true;
      }
      setContent(createSandbox(d / w));
      opts = { ...opts, totalScale: w * userScale };
    }

    anchor.copy(center);
    if (opts.totalScale != null) baseScale = opts.totalScale / userScale;
    else if (opts.baseScale != null) baseScale = opts.baseScale;
    // 機器人：有 AI 深度算出的真實尺度就高 30 公分；沒有就高約為相機到平面距離的 35%
    else baseScale = depth.scale ? MODEL_HEIGHT_M / depth.scale : cam.position.distanceTo(center) * 0.35;
    applyModelScale();
    holder.position.copy(center);
    holder.quaternion.setFromUnitVectors(Z, fusion.normal);
    holder.updateMatrixWorld(true);
    const target = yawDir ? center.clone().add(yawDir) : cam.position.clone();
    const local = upright.worldToLocal(target).sub(upright.worldToLocal(center.clone()));
    model.root.rotation.y = Math.atan2(local.x, local.z);
    holder.visible = true;
    phase = 'placed';
    if (!opts.keepRefs) {
      reloc.clear();
      captureReference(cam, true); // 放置當下：模型位置就是使用者點的位置，最可信
      anchorFix.reset();
      tel.event('place', { metric: !!depth.scale, world, fitted });
    }
    if (world === 'sandbox') {
      const m = depth.enabled && (scaleFix.count || depthInit.points) ? `約 ${(baseScale * userScale).toFixed(2)} 公尺寬` : '';
      ui.setStatus(`${fitted ? '沙盒已貼合掃描範圍' : '沙盒已放置（掃描範圍不足，用預設大小）'}${m ? `，${m}` : ''}`);
    } else {
      ui.setStatus(depth.scale ? '已放置（實際高 30 公分）。點其他位置可移動模型' : '已放置。點其他位置可移動模型');
    }
  }

  // 整個世界（SLAM 座標）乘上 s：相機、模型、平面、方格、參考畫面位置
  function scaleWorld(s) {
    const mul = (v) => v && v.multiplyScalar(s);
    mul(slamCam.position);
    mul(camera.position);
    mul(predictor.pos);
    mul(predictor.vel);
    mul(holder.position);
    mul(anchor);
    baseScale *= s;
    applyModelScale();
    for (const smp of fusion.samples) {
      mul(smp.p);
      mul(smp.c);
      smp.dist *= s;
    }
    mul(fusion.center);
    fusion.d *= s;
    if (tiles.frame) {
      mul(tiles.frame.origin);
      tiles.frame.cell *= s;
      tiles.dirty = true;
      tiles.update();
    }
    for (const ref of reloc.refs) if (ref.epoch === mapEpoch) mul(ref.pos);
    slamCam.updateMatrixWorld();
    camera.updateMatrixWorld();
    holder.updateMatrixWorld(true);
  }

  // 面錨點的控制點（世界座標）：沙盒是中心、前緣中點、四角；機器人是腳底中心、正前方一點
  // 錨點校正：追蹤中只要放置區域在畫面裡，約每 0.4 秒拿目前畫面比對「可信」參考畫面，
  // 算出模型應在的位置／朝向／大小，平滑地把模型拉回去。
  // 原因：核心沒有閉環修正，鏡頭離開放置區（看櫃子、地板）時位置會慢慢漂，轉回來模型就整片偏掉，而且追蹤沒中斷、不會觸發接回。
  const anchorFix = {
    last: 0,
    target: null, // { center, yaw, base }
    candidate: null, // 大幅修正要連續兩次結果一致才採用（避免比錯）
    lastGood: 0,
    settledAt: 0,
    count: 0,
    lastErr: 0,
    reset() {
      this.target = null;
      this.candidate = null;
      this.lastGood = 0;
      this.settledAt = clock();
    },
    settledRecently(now) {
      return !this.target && this.lastGood > 0 && now - this.lastGood < 800;
    },
    // 每一幀把模型往目標移一點（時間常數約 0.25 秒）
    step(now) {
      const t = this.target;
      if (!t || phase !== 'placed') return;
      const dt = Math.min(0.1, (now - (this.lastStep || now)) / 1000);
      this.lastStep = now;
      const a = 1 - Math.exp(-dt / 0.25);
      holder.position.lerp(t.center, a);
      anchor.copy(holder.position);
      let dy = t.yaw - model.root.rotation.y;
      dy = Math.atan2(Math.sin(dy), Math.cos(dy));
      model.root.rotation.y += dy * a;
      baseScale += (t.base - baseScale) * a;
      applyModelScale();
      holder.updateMatrixWorld(true);
      const size = baseScale * userScale;
      if (holder.position.distanceTo(t.center) < size * 0.01 && Math.abs(dy) < 0.01 && Math.abs(t.base / baseScale - 1) < 0.01) {
        this.target = null;
        this.lastGood = now;
      }
    },
  };
  debug.anchorFix = anchorFix;

  anchorFix.why = {};
  function anchorCheckDue(now) {
    const no = (k) => ((anchorFix.why[k] = (anchorFix.why[k] || 0) + 1), false);
    if (opts.anchorFix === false || phase !== 'placed' || !tracking || !fusion.ready) return false;
    if (reloc.busy) return no('busy');
    if (now - anchorFix.last < 400) return false;
    if (!reloc.refs.some((r) => r.trusted)) return no('noTrusted');
    // 放置點大致在畫面附近、鏡頭有看著平面。範圍放寬到畫面的 1.6 倍：
    // 模型已經漂移時，算出來的位置可能在畫面外，但真正的放置區其實就在畫面裡——這正是最需要校正的時候
    const c = holder.position.clone().project(slamCam);
    if (c.z > 1 || Math.abs(c.x) > 1.6 || Math.abs(c.y) > 1.6) return no('offscreen');
    const dir = new THREE.Vector3(0, 0, -1).applyQuaternion(slamCam.quaternion);
    if (dir.dot(fusion.normal) > -0.25) return no('notFacingPlane');
    anchorFix.last = now;
    return true;
  }

  function yawFor(center, yawDir) {
    const target = center.clone().add(yawDir);
    const local = upright.worldToLocal(target).sub(upright.worldToLocal(center.clone()));
    return Math.atan2(local.x, local.z);
  }

  anchorFix.log = [];
  function onAnchorCheck(res, cam, vt) {
    const L = { vt: vt != null ? +vt.toFixed(2) : null, found: !!res.found, inl: res.inliers || 0, ref: res.ref?.id };
    if (anchorFix.log.length < 500) anchorFix.log.push(L);
    if (phase !== 'placed' || !res.found || !fusion.ready) return;
    const f = fitFromMatch(res, cam);
    if (!f || f.pairs.length < 3) return;
    L.pairs = f.pairs.length;
    const now = clock();
    const size = baseScale * userScale;
    const t = { center: f.center, yaw: yawFor(f.center, f.yawDir), base: f.s / userScale };
    const move = holder.position.distanceTo(t.center) / size;
    let dyaw = t.yaw - model.root.rotation.y;
    dyaw = Math.abs(Math.atan2(Math.sin(dyaw), Math.cos(dyaw)));
    const ds = Math.abs(Math.log(t.base / baseScale));
    anchorFix.lastErr = move;
    Object.assign(L, { move: +move.toFixed(3), dyawDeg: +((dyaw * 180) / Math.PI).toFixed(1), ds: +Math.exp(ds).toFixed(3) });
    // 太離譜的結果（大小差 1.6 倍以上、轉 60° 以上）直接丟掉
    if (ds > Math.log(1.6) || dyaw > Math.PI / 3) return;
    // 差很少：就當作已對齊（讓之後拍的參考畫面可信）
    if (move < 0.02 && dyaw < 0.02 && ds < 0.02) {
      if (!anchorFix.target) anchorFix.lastGood = now;
      return;
    }
    // 大幅修正（超過模型寬度 20%、或轉 10° 以上）要連續兩次比對結果一致才採用
    if (move > 0.2 || dyaw > 0.17) {
      const c = anchorFix.candidate;
      const agree = c && now - c.t < 2000 && c.center.distanceTo(t.center) < size * 0.08;
      anchorFix.candidate = { ...t, t: now };
      if (!agree) return;
    }
    anchorFix.candidate = null;
    anchorFix.target = t;
    L.applied = true;
    anchorFix.count++;
    debug.anchorFixes = anchorFix.count;
    tel.event('anchor_fix', { move: +move.toFixed(3), yawDeg: +((dyaw * 180) / Math.PI).toFixed(1), scale: +Math.exp(ds).toFixed(3), inliers: res.inliers, ref: res.ref?.id });
  }

  // 量測用（測試影片）：每一幀把模型控制點（中心＋四角…）用「這一幀的 SLAM 姿態」投影回原始影片的像素座標，
  // 離線再用影像比對算出真實位置，差值就是模型偏移（tools/measure_drift.py）。
  // 主控台：__slamDebug.measure.start() 開始記錄；__slamDebug.measure.rows 取資料
  const measure = (debug.measure = {
    on: false,
    rows: [],
    start() {
      this.rows = [];
      this.on = true;
    },
  });
  function measureFrame(meta, ok) {
    if (!measure.on || !meta || phase !== 'placed' && phase !== 'recover') return;
    const row = { vt: +meta.vt.toFixed(4), ok, phase, pts: null, dist: null };
    if (ok && phase === 'placed') {
      row.pts = controlPointsWorld().map((p) => {
        const n = p.clone().project(slamCam);
        return [+(crop.sx + ((n.x + 1) / 2) * crop.sw).toFixed(1), +(crop.sy + ((1 - n.y) / 2) * crop.sh).toFixed(1), n.z < 1];
      });
      row.dist = +slamCam.position.distanceTo(holder.position).toFixed(4);
    }
    measure.rows.push(row);
  }

  function controlPointsWorld() {
    holder.updateMatrixWorld(true);
    return model.localPoints.map(([x, z]) => model.root.localToWorld(new THREE.Vector3(x, 0, z)));
  }

  // 拍一張參考畫面：記下每個控制點在畫面上的位置（可在畫面外：只要拍到同一個平面，單應性就能推算；限畫面範圍 3 倍內）
  // 參考畫面要和姿態同一幀：沒給 frame 時只登記需求，下一張送去 SLAM 的畫面會順便拍下，
  // 結果回來後用那一幀的姿態（slamCam）投影控制點再存（否則畫面和控制點位置會差一段移動量）
  let refWanted = null;
  // 持續追蹤時，從各種角度、各個位置一直累積參考畫面（每 0.5 秒檢查一次）
  function checkReferences(now, cam) {
    if (phase !== 'placed' || !tracking || now - lastRefCheck <= 500) return;
    lastRefCheck = now;
    const dir = new THREE.Vector3(0, 0, -1).applyQuaternion(cam.quaternion);
    // 剛被畫面比對確認過位置（且已平滑到位）時拍的參考畫面才可信，可以拿來做之後的錨點校正
    if (reloc.needsMoreRefs(dir, cam.position, mapEpoch, sceneScale())) captureReference(cam, anchorFix.settledRecently(now));
  }
  function captureReference(cam, trusted = false, frame = null) {
    if (!frame) {
      refWanted = { trusted: trusted || (refWanted && refWanted.trusted) };
      return true;
    }
    if (!fusion.ready) return false;
    cam.updateMatrixWorld();
    const dir = new THREE.Vector3(0, 0, -1).applyQuaternion(cam.quaternion);
    if (dir.dot(fusion.normal) > -0.25) return false; // 幾乎沒看著平面（平視、看牆）的畫面，平面特徵太少
    const pts = controlPointsWorld().map((p) => p.project(cam));
    const valid = pts.map((p) => Math.abs(p.x) <= 3 && Math.abs(p.y) <= 3 && p.z <= 1);
    if (!valid[0] || valid.filter(Boolean).length < 2) return false;
    const safe = pts.map((p, i) => (valid[i] ? p : new THREE.Vector3(0, 0, 0)));
    reloc.addReference(frame, safe, { dir, pos: cam.position.clone(), epoch: mapEpoch, valid, trusted });
    return true;
  }

  // 2D 相似轉換最小平方擬合（Umeyama）：內容座標 a → 平面座標 b，求旋轉 θ、縮放 s、平移 t
  function fitSimilarity(pairs) {
    const solve = (ps) => {
      const n = ps.length;
      const ax = ps.reduce((v, p) => v + p.a[0], 0) / n;
      const ay = ps.reduce((v, p) => v + p.a[1], 0) / n;
      const bx = ps.reduce((v, p) => v + p.b[0], 0) / n;
      const by = ps.reduce((v, p) => v + p.b[1], 0) / n;
      let sd = 0;
      let sc = 0;
      let va = 0;
      for (const p of ps) {
        const a0 = p.a[0] - ax;
        const a1 = p.a[1] - ay;
        const b0 = p.b[0] - bx;
        const b1 = p.b[1] - by;
        sd += a0 * b0 + a1 * b1;
        sc += a0 * b1 - a1 * b0;
        va += a0 * a0 + a1 * a1;
      }
      const th = Math.atan2(sc, sd);
      const c = Math.cos(th);
      const sn = Math.sin(th);
      const sc2 = (c * sd + sn * sc) / Math.max(va, 1e-12);
      const tx = bx - sc2 * (c * ax - sn * ay);
      const ty = by - sc2 * (sn * ax + c * ay);
      const res = ps.map((p) => Math.hypot(sc2 * (c * p.a[0] - sn * p.a[1]) + tx - p.b[0], sc2 * (sn * p.a[0] + c * p.a[1]) + ty - p.b[1]));
      return { th, s: sc2, tx, ty, res };
    };
    let fit = solve(pairs);
    if (pairs.length >= 4) {
      // 剔除離群點（偏差大於中位數 3 倍）後重算
      const med = [...fit.res].sort((x, y) => x - y)[fit.res.length >> 1];
      const keep = pairs.filter((p, i) => fit.res[i] <= Math.max(3 * med, 0.02 * fit.s));
      if (keep.length >= 3 && keep.length < pairs.length) fit = solve(keep);
    }
    return fit;
  }

  // 重新定位比對結果：所有控制點投到新地圖的平面 → 最小平方擬合整個面的位置、方向、大小
  // 比對結果 → 模型在平面上的位置／朝向／大小（控制點射線 ∩ 平面，再擬合 2D 相似轉換）
  function fitFromMatch(res, cam) {
    const valid = res.ref?.valid || res.points.map(() => true);
    const n = fusion.normal;
    const ref = Math.abs(n.y) < 0.9 ? new THREE.Vector3(0, 1, 0) : new THREE.Vector3(1, 0, 0);
    const e1 = ref.addScaledVector(n, -ref.dot(n)).normalize();
    const e2 = new THREE.Vector3().crossVectors(n, e1);
    const pairs = [];
    res.points.forEach((p, i) => {
      if (!valid[i] || !model.localPoints[i]) return;
      raycaster.setFromCamera(p, cam);
      const h = fusion.intersect(raycaster.ray.origin, raycaster.ray.direction);
      if (!h) return;
      const [x, z] = model.localPoints[i];
      pairs.push({ a: [z, x], b: [h.dot(e1), h.dot(e2)] }); // 內容 (z, x) ↔ 平面 (e1, e2)，與 three.js 右手座標一致
    });
    if (pairs.length < 2) return null;
    const fit = fitSimilarity(pairs);
    if (!(fit.s > 1e-6)) return null;
    const center = e1.clone().multiplyScalar(fit.tx).addScaledVector(e2, fit.ty).addScaledVector(n, fusion.d);
    const yawDir = e1.clone().multiplyScalar(Math.cos(fit.th)).addScaledVector(e2, Math.sin(fit.th));
    return { center, yawDir, s: fit.s, pairs };
  }

  function onRelocResult(res, cam, meta) {
    if (phase !== 'recover' || !res.found || !fusion.ready) return;
    const f = fitFromMatch(res, cam);
    if (!f) return;
    const { center, yawDir, pairs } = f;
    finishRecover(center, cam, meta, { totalScale: f.s, yawDir });
    tel.event('image_reloc', { inliers: res.inliers, ref: res.ref?.id, refs: reloc.count, points: pairs.length, ms: Math.round(performance.now() - recoverStart) });
    ui.setStatus(`已依畫面比對整面接回（${pairs.length} 個控制點、對應點 ${res.inliers}）`);
  }

  // 切換到新地圖並放回模型
  function finishRecover(hit, cam, meta, opts) {
    userScale = pendingReplace ? pendingReplace.userScale : userScale;
    pendingReplace = null;
    tiles.visible = false;
    coasting = false;
    predictor.reset();
    predictor.update(cam.position, cam.quaternion, meta?.imuQ, meta?.t0 ?? performance.now(), sceneScale());
    predictor.apply(camera, sensors.qReady ? sensors.q : null, performance.now());
    place(hit, cam, { ...opts, keepRefs: true });
  }

  function loop(t) {
    if (!running) return;
    const now = performance.now();
    const lost = !tracking;

    // 即時畫面：陀螺儀預測旋轉、位置去抖動並往前預測。同步畫面在 onResult 裡直接用原始姿態。
    if (!syncMode) {
      predictor.apply(camera, sensors.qReady ? sensors.q : null, now, { predictPosition: !lost && !coasting });
    }

    // 追蹤短暫遺失：已放置的模型靠陀螺儀維持顯示一小段時間（類似 ARCore 的「受限追蹤」）
    const holding = lost && phase === 'placed' && sensors.qReady && now - lastTrackT < HOLD_MS;
    // 核心重新定位期間（地圖保留）：有陀螺儀就一直顯示模型，接回後位置本來就對
    model.root.visible = coasting || !lost || holding || (relocalizing && sensors.qReady);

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

    if (!stepMode) anchorFix.step(now);

    // 持續追蹤時，從各種角度、各個位置一直累積參考畫面（最多 40 張，滿了淘汰最久沒用到的）。
    // 追丟後任何一張比對成功就能接回，不論使用者當時從哪個方向看。
    if (!stepMode) checkReferences(now, camera);

    if (phase === 'placed' && depth.scale && model.kind === 'robot') {
      // 真實尺度估出來（或變得更準）後，模型大小平滑地調整成 30 公分
      const target = MODEL_HEIGHT_M / depth.scale;
      if (Math.abs(target - baseScale) > target * 0.01) {
        baseScale += (target - baseScale) * 0.05;
        applyModelScale();
      }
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

  // 逐格自動量測：掃描一完成就結束掃描、開始記錄；到指定影片時間在畫面下方 1/3 處放置（全部依畫格觸發，結果可重現）
  let autoPlaced = false;
  function autoMeasureStep(meta) {
    if (opts.autoPlaceAt == null || !meta) return;
    if (phase === 'scan' && fusion.ready) {
      finishScan();
      measure.start();
    }
    if (!autoPlaced && phase === 'ready' && tracking && meta.vt >= opts.autoPlaceAt) {
      autoPlaced = true;
      raycaster.setFromCamera({ x: 0, y: -0.3 }, slamCam);
      place(fusion.intersect(raycaster.ray.origin, raycaster.ray.direction) || fusion.center, slamCam);
    }
  }
  debug.autoMeasure = opts.autoPlaceAt != null;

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
  tel.setConfig({
    core,
    simd: simdCore,
    gpu: gpuFlow,
    proc: `${pw}x${ph}`,
    vfovDeg: +camera.fov.toFixed(1),
    focal: calibInfo,
    depthInit: canDepthInit,
    video: !!opts.videoUrl,
  });
  tel.start(() => ({
    phase,
    slamMs: +slamMs.toFixed(1),
    gpuMs: gpuFlow ? +gpuMs.toFixed(1) : null,
    latency: +latency.toFixed(1),
    depthScale: depth.scale ? +depth.scale.toFixed(4) : null,
    depthRtt: depth.lastRoundTrip ? Math.round(depth.lastRoundTrip) : null,
    refs: reloc.count,
    planeInliers: fusion.inliers,
    resets: resetCount,
    rescales: scaleFix.count,
    relocalizing,
    coasting,
  }));

  // 送畫面時機：有「新影格通知」（requestVideoFrameCallback）就在每張新畫面出現時立刻送，延遲最小；
  // 另外保留約 30 fps 的計時器當備援（畫面掉幀或背景分頁時通知可能變慢）
  // 逐格模式（?step，測試影片用）：影片暫停，每一格處理完才跳下一格（約 30 fps 影片的每一格）。
  // 結果和電腦快慢、播放時機無關，同一支影片每次跑出來都一樣，才能比較不同設定。
  let lastStep = 0;
  let stepIdx = -1;
  function stepNext() {
    // 等非同步的比對／深度做完才跳下一格（否則結果落在哪一格取決於電腦快慢）
    if (!running || busy || video.seeking || reloc.busy || depth.busy || depthInit.busy) return;
    lastStep = performance.now();
    stepIdx++;
    let t = (stepIdx + 0.5) / 30; // 用畫格編號算時間（每次都落在同一批畫格上）
    if (t >= video.duration - 0.02) {
      stepIdx = 0;
      t = 0.5 / 30;
    }
    video.currentTime = t;
  }
  if (stepMode) {
    video.pause();
    video.addEventListener('seeked', () => sendFrame());
    setInterval(() => {
      if (!busy && !video.seeking && performance.now() - lastStep > 150) stepNext();
    }, 50);
    stepNext();
  }
  debug.stepNext = stepNext;

  if (!stepMode && 'requestVideoFrameCallback' in HTMLVideoElement.prototype) {
    const onVideoFrame = (now, meta) => {
      lastFrameMeta = meta;
      if (!running) return;
      sendFrame();
      video.requestVideoFrameCallback(onVideoFrame);
    };
    video.requestVideoFrameCallback(onVideoFrame);
  }
  const frameTimer = stepMode ? 0 : setInterval(sendFrame, 33);
  // 除錯用：模擬一次「追蹤中斷、地圖重建」（主控台呼叫 __slamDebug.simulateTrackingLoss()）
  // 除錯用：讓修改版核心進入「追丟、保留地圖、重新定位中」（__slamDebug.simulateCoreLost()）
  debug.simulateCoreLost = () => worker.postMessage({ type: 'forceLost' });
  debug.simulateTrackingLoss = () => {
    worker.postMessage({ type: 'reset' });
    onResult({ data: { type: 'result', status: STATUS_RESET, pose: null, plane: null, points: [], ms: 0 } });
  };
  requestAnimationFrame(loop);
  window.addEventListener('pointerup', onTap);
  window.addEventListener('resize', onResize);

  return {
    reset() {
      worker.postMessage({ type: 'reset' });
      pendingReplace = null;
      coasting = false;
      reloc.clear();
      resetMapState();
      predictor.reset();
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
      tel.stop();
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
