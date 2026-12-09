// 進入點：自動選擇追蹤方式。
//   有 WebXR immersive-ar（Android Chrome、Quest）→ 裝置原生追蹤
//   沒有（iPhone Safari、桌機）→ 相機 SLAM（AlvaAR，在 Worker 裡執行）
// 網址參數：?slam 強制相機 SLAM；?fov=50 調整相機視角；?video=URL 用影片代替相機測試
import { isXRSupported, startXR } from './xr-mode.js';

const $ = (id) => document.getElementById(id);
const params = new URLSearchParams(location.search);

const ui = {
  stage: $('stage'),
  overlay: $('overlay'),
  points: $('points'),
  toolbar: $('toolbar'),
  setStatus: (t) => ($('status').textContent = t),
  setBadge: (t) => ($('badge').textContent = t),
  onEnd: () => {
    $('hud').hidden = true;
    $('intro').hidden = false;
  },
};

let controller = null;

async function main() {
  if (!window.isSecureContext) $('secure-warning').hidden = false;

  const forceSlam = params.has('slam') || params.has('video');
  const useXR = !forceSlam && (await isXRSupported());

  $('mode-label').textContent = useXR ? '追蹤方式：WebXR（裝置原生 AR）' : '追蹤方式：相機 SLAM（AlvaAR）';
  $('mode-switch').hidden = !useXR;
  $('exit-btn').hidden = !useXR;
  $('start').disabled = false;

  $('start').addEventListener('click', async () => {
    $('start').disabled = true;
    try {
      $('intro').hidden = true;
      $('hud').hidden = false;
      if (useXR) {
        controller = await startXR(ui);
      } else {
        const { startSlam } = await import('./slam-mode.js');
        controller = await startSlam(ui, {
          fov: Number(params.get('fov')) || 45,
          videoUrl: params.get('video') || null,
          maxSize: Number(params.get('size')) || 640,
        });
      }
    } catch (err) {
      console.error(err);
      $('hud').hidden = true;
      $('intro').hidden = false;
      $('mode-label').textContent = '啟動失敗：' + (err && err.message ? err.message : err);
    } finally {
      $('start').disabled = false;
    }
  });

  $('toolbar').addEventListener('click', (e) => {
    const act = e.target.closest('button')?.dataset.act;
    if (!act || !controller) return;
    if (act === 'reset') controller.reset();
    if (act === 'bigger') controller.scaleBy(1.25);
    if (act === 'smaller') controller.scaleBy(0.8);
    if (act === 'exit') controller.stop();
  });
}

main();
