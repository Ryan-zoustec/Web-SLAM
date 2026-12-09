// 定位模組（GPL-3.0 的 AlvaAR 只在這個 Worker 裡載入）。
// 與主程式只交換簡單資料：影像（像素或 ImageBitmap）＋手機感測器進來，4x4 姿態矩陣、平面矩陣、特徵點出去。
//
// 核心有兩版：
//   sensors：本專案修改過的 AlvaAR（alvaar-core/），追蹤時用陀螺儀預測旋轉、追丟時靠陀螺儀撐住、平面偵測修正
//   legacy ：原版 AlvaAR（vendor/alvaar/），只用影像
// 預設先載入 sensors 版，沒有（還沒編譯好）或載入失敗就用 legacy。

import { GpuKlt } from './gpu-klt.js';

let alva = null;
let gpu = null; // WebGPU 光流（金字塔 KLT）；沒有就用核心裡的 CPU 版
let pendingDepthInit = null; // 主程式送來的深度初始化資料，在下一幀處理前套用
let pendingRescale = null; // 尺度校正倍率，在下一幀處理前套用
let core = 'legacy';
let simd = false;
let width = 0;
let height = 0;
let octx = null; // 把 ImageBitmap 轉成像素用的 OffscreenCanvas

async function loadCore(prefer) {
  // 依序嘗試：SIMD 版（?simd）→ 陀螺儀版 → 原版。舊瀏覽器不支援 WebAssembly SIMD 時會自動往下退
  const order =
    prefer === 'legacy'
      ? [['../vendor/alvaar/alva_ar.js', 'legacy']]
      : [
          ...(prefer === 'sensors-simd' ? [['../vendor/alvaar-sensors-simd/alva_ar.js', 'sensors']] : []),
          ['../vendor/alvaar-sensors/alva_ar.js', 'sensors'],
          ['../vendor/alvaar/alva_ar.js', 'legacy'],
        ];
  let lastErr = null;
  for (const [path, name] of order) {
    try {
      const mod = await import(path);
      return { AlvaAR: mod.AlvaAR, core: name, simd: path.includes('simd') };
    } catch (err) {
      lastErr = err;
    }
  }
  throw lastErr;
}

self.onmessage = async (e) => {
  const m = e.data;

  if (m.type === 'init') {
    try {
      width = m.width;
      height = m.height;
      let loaded = await loadCore(m.core);
      core = loaded.core;
      try {
        alva = await loaded.AlvaAR.Initialize(m.width, m.height, m.fov);
      } catch (err) {
        // SIMD 版在不支援的瀏覽器上會在這裡（編譯 WebAssembly 時）失敗：改用一般版
        if (!loaded.simd) throw err;
        loaded = await loadCore('sensors');
        core = loaded.core;
        alva = await loaded.AlvaAR.Initialize(m.width, m.height, m.fov);
      }
      simd = !!loaded.simd;
      if (core === 'sensors' && typeof alva.findCameraPoseWithSensors !== 'function') core = 'legacy';
      // WebGPU 光流：需要修改版核心的「分段處理」介面
      if (m.gpu !== false && core === 'sensors' && typeof alva.beginFrameExternal === 'function') {
        gpu = await GpuKlt.create(m.width, m.height);
      }
      // 測試影片逐格模式：固定核心的亂數種子（RANSAC、平面取樣），同一支影片每次結果一樣
      if (m.deterministic && typeof alva.system.setDeterministic === 'function') alva.system.setDeterministic(true);
      const { fx, fy, cx, cy } = alva.intrinsics;
      const depthInit = core === 'sensors' && typeof alva.initFromDepth === 'function';
      const rescale = core === 'sensors' && typeof alva.system.rescaleMap === 'function';
      self.postMessage({ type: 'ready', intrinsics: { fx, fy, cx, cy }, core, gpu: !!gpu, depthInit, rescale, simd });
    } catch (err) {
      self.postMessage({ type: 'error', message: String((err && err.message) || err) });
    }
    return;
  }

  if (!alva) return;

  if (m.type === 'frame') {
    const t0 = performance.now();
    // 畫格時間（毫秒）：核心的運動模型用兩幀的時間差推估移動，要用畫格本身的時間，不是處理當下的時間
    if (m.frameTime != null && typeof alva.system.setFrameTime === 'function') alva.system.setFrameTime(m.frameTime);

    // 深度初始化：在兩幀之間套用（不能插在 GPU 光流的前後半段中間）
    let depthInitUsed = null;
    if (pendingDepthInit) {
      depthInitUsed = alva.initFromDepth(pendingDepthInit);
      pendingDepthInit = null;
    }
    let rescaled = 0;
    if (pendingRescale && typeof alva.system.rescaleMap === 'function') {
      if (alva.system.rescaleMap(pendingRescale)) rescaled = pendingRescale;
      pendingRescale = null;
    }

    let pixels;
    if (m.bitmap) {
      if (!octx) {
        if (typeof OffscreenCanvas === 'undefined') {
          m.bitmap.close();
          self.postMessage({ type: 'nobitmap' });
          return;
        }
        octx = new OffscreenCanvas(width, height).getContext('2d', { willReadFrequently: true });
      }
      octx.drawImage(m.bitmap, 0, 0, width, height); // 指定尺寸：瀏覽器沒照 resizeWidth 縮時也正確
      m.bitmap.close();
      pixels = octx.getImageData(0, 0, width, height);
    } else {
      pixels = { data: new Uint8ClampedArray(m.buffer) };
    }

    // 1 = 追蹤中、2 = 追蹤重設（地圖座標系已改變）、3 = 還在初始化、4 = 追丟但地圖保留、重新定位中（修改版核心）
    let status;
    let pose = null;
    let gpuMs = null;
    if (gpu && !gpu.lost && m.sensors) {
      // GPU 路徑：這一幀的金字塔在 GPU 上建好 → 核心前半段列出要追的點 → GPU KLT → 核心後半段
      gpu.pushFrame(pixels.data);
      const b = alva.beginFrameExternal(pixels, m.sensors);
      if (b.done) {
        status = b.status;
        if (b.pose) pose = Array.from(b.pose);
      } else {
        const tracked = await gpu.track(b.requests, b.count);
        gpuMs = gpu.lastMs;
        const e = alva.endFrameExternal(tracked, b.count);
        status = e.status;
        if (e.pose) pose = Array.from(e.pose);
      }
    } else if (core === 'sensors' && m.sensors) {
      const r = alva.findCameraPoseWithSensors(pixels, m.sensors);
      status = r.status;
      if (r.pose) pose = Array.from(r.pose);
    } else {
      alva.memImg.write(pixels.data);
      status = alva.system.findCameraPose(alva.memImg.heap.byteOffset, alva.memCam.ptr);
      if (status === 1) pose = Array.from(alva.memCam.read(16));
    }

    let plane = null;
    let points = null;
    if (status === 1 && m.findPlane) {
      const p = alva.findPlane(m.iterations || 150);
      plane = p ? Array.from(p) : null;
    }
    if (status !== 1 || m.wantPoints) {
      points = alva.getFramePoints();
    }

    // 初始化中、主程式要做深度初始化：附上這一幀的特徵點（編號＋像素位置）
    const keypoints = m.wantKeypoints && status === 3 && typeof alva.getFrameKeypoints === 'function' ? Array.from(alva.getFrameKeypoints()) : null;

    const reply = { type: 'result', status, pose, plane, planeRequest: m.findPlane, points, ms: performance.now() - t0, gpuMs, keypoints, depthInitUsed, rescaled };
    if (m.buffer) {
      reply.buffer = m.buffer;
      self.postMessage(reply, [m.buffer]);
    } else {
      self.postMessage(reply);
    }
    return;
  }

  if (m.type === 'reset') {
    alva.reset();
    pendingDepthInit = null;
    pendingRescale = null;
  }

  if (m.type === 'rescale') {
    pendingRescale = m.s;
  }

  if (m.type === 'initFromDepth') {
    pendingDepthInit = new Float32Array(m.data);
  }

  // 測試用：讓修改版核心進入「追丟、保留地圖、重新定位中」狀態
  if (m.type === 'forceLost' && typeof alva.system.forceLost === 'function') {
    alva.system.forceLost();
  }
};
