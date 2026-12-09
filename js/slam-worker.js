// 定位模組（GPL-3.0 的 AlvaAR 只在這個 Worker 裡載入）。
// 與主程式只交換簡單資料：影像像素進來，4x4 姿態矩陣、平面矩陣、特徵點出去。
import { AlvaAR } from '../vendor/alvaar/alva_ar.js';

let alva = null;

self.onmessage = async (e) => {
  const m = e.data;

  if (m.type === 'init') {
    try {
      alva = await AlvaAR.Initialize(m.width, m.height, m.fov);
      const { fx, fy, cx, cy } = alva.intrinsics;
      self.postMessage({ type: 'ready', intrinsics: { fx, fy, cx, cy } });
    } catch (err) {
      self.postMessage({ type: 'error', message: String(err && err.message || err) });
    }
    return;
  }

  if (!alva) return;

  if (m.type === 'frame') {
    const t0 = performance.now();
    alva.memImg.write(new Uint8ClampedArray(m.buffer));
    // 1 = 追蹤中、2 = 追蹤重設（地圖座標系已改變）、3 = 還在初始化
    const status = alva.system.findCameraPose(alva.memImg.heap.byteOffset, alva.memCam.ptr);

    let pose = null;
    let plane = null;
    let points = null;

    if (status === 1) {
      pose = Array.from(alva.memCam.read(16));
      if (m.findPlane) {
        const p = alva.findPlane(m.iterations || 150);
        plane = p ? Array.from(p) : null;
      }
    }
    if (status !== 1 || m.wantPoints) {
      points = alva.getFramePoints();
    }

    self.postMessage(
      { type: 'result', status, pose, plane, planeRequest: m.findPlane, points, ms: performance.now() - t0, buffer: m.buffer },
      [m.buffer]
    );
    return;
  }

  if (m.type === 'reset') {
    alva.reset();
  }
};
