// 定位模組（GPL-3.0 的 AlvaAR 只在這個 Worker 裡載入）。
// 與主程式只交換簡單資料：影像（像素或 ImageBitmap）進來，4x4 姿態矩陣、平面矩陣、特徵點出去。
import { AlvaAR } from '../vendor/alvaar/alva_ar.js';

let alva = null;
let width = 0;
let height = 0;
let octx = null; // 把 ImageBitmap 轉成像素用的 OffscreenCanvas

self.onmessage = async (e) => {
  const m = e.data;

  if (m.type === 'init') {
    try {
      width = m.width;
      height = m.height;
      alva = await AlvaAR.Initialize(m.width, m.height, m.fov);
      const { fx, fy, cx, cy } = alva.intrinsics;
      self.postMessage({ type: 'ready', intrinsics: { fx, fy, cx, cy } });
    } catch (err) {
      self.postMessage({ type: 'error', message: String((err && err.message) || err) });
    }
    return;
  }

  if (!alva) return;

  if (m.type === 'frame') {
    const t0 = performance.now();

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
      alva.memImg.write(octx.getImageData(0, 0, width, height).data);
    } else {
      alva.memImg.write(new Uint8ClampedArray(m.buffer));
    }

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

    const reply = { type: 'result', status, pose, plane, planeRequest: m.findPlane, points, ms: performance.now() - t0 };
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
  }
};
