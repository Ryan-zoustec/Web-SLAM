// 感測器錄影：相機（和 AR 程式相同的設定）＋陀螺儀／姿態／重力，全部附 performance.now 時間。
// 錄完上傳到深度伺服器 /record/<名稱>/file/…（video.mp4 或 video.webm、capture.json）；失敗時提供下載。
// 電腦端：python tools/capture_to_test.py test-videos/arcore/<名稱> → 測試影片＋感測器紀錄（track.json）。
import { resolveDepthUrl } from './depth-scale.js';
// 不引用 sensors.js（它依賴 three.js，這頁沒有載入 three）
function requestSensorPermission() {
  const asks = [];
  if (typeof DeviceMotionEvent !== 'undefined' && DeviceMotionEvent.requestPermission) asks.push(DeviceMotionEvent.requestPermission());
  if (typeof DeviceOrientationEvent !== 'undefined' && DeviceOrientationEvent.requestPermission) asks.push(DeviceOrientationEvent.requestPermission());
  return Promise.allSettled(asks);
}

const $ = (id) => document.getElementById(id);
const KEY = 'webslam.recordServer';
$('server').value = localStorage.getItem(KEY) || resolveDepthUrl(new URLSearchParams(location.search)) || 'https://192.168.0.141:8765';
let serverOk = null; // 開相機後檢查一次：true 已連線、false 連不上
$('name').value = `cap-${new Date().toISOString().slice(5, 16).replace(/[-:T]/g, '')}`;

const log = { ori: [], mot: [], frames: [], startT: null, stopT: null, settings: null, ua: navigator.userAgent, focal: null };
let recording = false;
const rate = { ori: [], mot: [], frame: [] }; // 最近 1 秒的事件時間（算頻率）
const last = { ori: null, mot: null };
const hz = (a, now) => {
  while (a.length && now - a[0] > 1000) a.shift();
  return a.length;
};

$('start').addEventListener('click', async () => {
  requestSensorPermission(); // iOS 必須在點擊事件裡要求
  localStorage.setItem(KEY, $('server').value.trim());
  try {
    log.focal = JSON.parse(localStorage.getItem('webslam.focal.v1') || 'null'); // 這台裝置在 AR 程式裡校正過的視角（參考）
  } catch {}
  let stream;
  try {
    stream = await navigator.mediaDevices.getUserMedia({
      audio: false,
      video: { facingMode: { ideal: 'environment' }, width: { ideal: 1280 }, height: { ideal: 720 } },
    });
  } catch (e) {
    $('msg').textContent = `無法開啟相機：${e.message}`;
    $('msg').className = 'warn';
    return;
  }
  const srv = $('server').value.trim().replace(/\/+$/, '');
  fetch(`${srv}/health`, { cache: 'no-store' })
    .then((r) => (serverOk = r.ok))
    .catch(() => (serverOk = false));
  const video = $('video');
  video.srcObject = stream;
  await video.play();
  log.settings = stream.getVideoTracks()[0].getSettings();
  $('panel').hidden = true;
  $('hud').hidden = false;
  $('cross').hidden = false;
  $('rec').hidden = false;

  window.addEventListener('deviceorientation', (e) => {
    if (e.alpha == null) return;
    last.ori = e;
    rate.ori.push(e.timeStamp);
    if (recording) log.ori.push([+e.timeStamp.toFixed(2), e.alpha, e.beta, e.gamma]);
  });
  window.addEventListener('devicemotion', (e) => {
    const g = e.accelerationIncludingGravity;
    const r = e.rotationRate;
    if (!g || g.x == null) return;
    last.mot = e;
    rate.mot.push(e.timeStamp);
    if (recording) log.mot.push([+e.timeStamp.toFixed(2), g.x, g.y, g.z, r ? r.alpha : null, r ? r.beta : null, r ? r.gamma : null, e.interval]);
  });

  // 每一張相機畫面的時間（之後用來對齊影片與感測器）
  if ('requestVideoFrameCallback' in video) {
    const onFrame = (now, meta) => {
      rate.frame.push(now);
      if (recording) log.frames.push([+now.toFixed(2), meta.mediaTime, meta.presentationTime, meta.captureTime ?? null, meta.width, meta.height]);
      video.requestVideoFrameCallback(onFrame);
    };
    video.requestVideoFrameCallback(onFrame);
  }

  const f = (v, n = 1) => (v == null ? '  -  ' : v.toFixed(n).padStart(7));
  setInterval(() => {
    const now = performance.now();
    const s = log.settings || {};
    const o = last.ori;
    const m = last.mot;
    const g = m?.accelerationIncludingGravity;
    const r = m?.rotationRate;
    $('hud').textContent =
      `相機 ${video.videoWidth}x${video.videoHeight}（要求 1280x720，設定 ${s.width}x${s.height} @${s.frameRate ?? '?'}）  畫面 ${hz(rate.frame, now)} fps\n` +
      `姿態 α${f(o?.alpha)} β${f(o?.beta)} γ${f(o?.gamma)}  ${hz(rate.ori, now)} Hz\n` +
      `轉速 α${f(r?.alpha)} β${f(r?.beta)} γ${f(r?.gamma)} °/s  ${hz(rate.mot, now)} Hz\n` +
      `重力 x${f(g?.x, 2)} y${f(g?.y, 2)} z${f(g?.z, 2)}\n` +
      `伺服器：${serverOk == null ? '檢查中…' : serverOk ? '已連線（錄完會自動上傳）' : '連不上 ⚠ 錄完要手動下載兩個檔案'}\n` +
      (recording ? `● 錄影中 ${((now - log.startT) / 1000).toFixed(1)} s · 畫面 ${log.frames.length} · 姿態 ${log.ori.length} · 動作 ${log.mot.length}` : '按下方按鈕開始錄影') +
      (!o || !m ? '\n⚠ 沒有收到感測器資料：iOS 請允許「動作與方向」' : '');
  }, 100);

  let recorder;
  let chunks = [];
  const mime = ['video/mp4;codecs=avc1', 'video/mp4', 'video/webm;codecs=vp9', 'video/webm'].find((t) => MediaRecorder.isTypeSupported(t)) || '';
  $('rec').onclick = () => {
    if (!recording) {
      chunks = [];
      log.ori = [];
      log.mot = [];
      log.frames = [];
      recorder = new MediaRecorder(stream, { mimeType: mime, videoBitsPerSecond: 10_000_000 });
      recorder.ondataavailable = (e) => e.data.size && chunks.push(e.data);
      recorder.onstart = () => {
        log.startT = performance.now();
        recording = true;
      };
      recorder.onstop = () => finish(new Blob(chunks, { type: recorder.mimeType || mime }), recorder.mimeType || mime);
      recorder.start(1000);
      $('rec').textContent = '■ 停止';
      $('rec').classList.add('on');
    } else {
      recording = false;
      log.stopT = performance.now();
      recorder.stop();
      $('rec').textContent = '● 開始錄影';
      $('rec').classList.remove('on');
    }
  };
});

async function finish(blob, mime) {
  const name = ($('name').value.trim() || 'cap').replace(/[^\w.-]/g, '_');
  const server = $('server').value.trim().replace(/\/+$/, '');
  const ext = mime.includes('mp4') ? 'mp4' : 'webm';
  log.mime = mime;
  const json = new Blob([JSON.stringify(log)], { type: 'application/json' });
  const box = $('done');
  box.hidden = false;
  box.textContent = `上傳中…（影片 ${(blob.size / 1e6).toFixed(1)} MB）`;
  let ok = false;
  if (server) {
    try {
      for (const [file, body] of [
        [`video.${ext}`, blob],
        ['capture.json', json],
      ]) {
        const r = await fetch(`${server}/record/${name}/file/${file}`, { method: 'POST', body });
        if (!r.ok) throw new Error(`HTTP ${r.status}`);
      }
      ok = true;
    } catch (e) {
      box.textContent = `上傳失敗（${e.message}）。`;
    }
  }
  if (ok) {
    box.textContent = `已傳到電腦：test-videos/arcore/${name}/（${log.frames.length} 格、姿態 ${log.ori.length} 筆、動作 ${log.mot.length} 筆）。可以再錄一段。`;
  } else {
    const a1 = document.createElement('a');
    a1.href = URL.createObjectURL(blob);
    a1.download = `${name}.${ext}`;
    a1.textContent = `下載影片`;
    const a2 = document.createElement('a');
    a2.href = URL.createObjectURL(json);
    a2.download = `${name}.json`;
    a2.textContent = '下載感測器紀錄';
    a2.textContent = '① 下載感測器紀錄（必要）';
    a1.textContent = '② 下載影片';
    box.append(' ', a2, '　', a1, '　兩個檔案都要傳給我');
  }
}
