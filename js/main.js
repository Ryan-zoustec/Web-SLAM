// 進入點：自動選擇追蹤方式。
//   有 WebXR immersive-ar（Android Chrome、Quest）→ 裝置原生追蹤
//   沒有（iPhone Safari、桌機）→ 相機 SLAM（AlvaAR，在 Worker 裡執行）
// 網址參數：?slam 強制相機 SLAM；?fov=50 手動指定視角；?scan=360 掃描目標角度；
//           預設同步畫面（背景與姿態同一格，模型不會在轉動時滑動）；?live 改用即時畫面；?calibrate 重新做原地轉動校正；?video=URL 用影片代替相機測試
import { isXRSupported, startXR } from './xr-mode.js';
import { requestSensorPermission, startSensors } from './sensors.js';
import { resolveDepthUrl } from './depth-scale.js';

const $ = (id) => document.getElementById(id);

// 版本標示：手機上確認載到的是不是最新版（GitHub Pages／Safari 會快取幾分鐘）
export const APP_VERSION = '2026-12-09 sync-gyro b13';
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
    ui.scan.hide();
  },
  // 掃描進度（兩種模式共用）
  scan: {
    onDone: null,
    show: () => ($('scan').hidden = false),
    hide: () => ($('scan').hidden = true),
    setButton: (label) => ($('scan-done').textContent = label),
    set(progress, text, canFinish) {
      $('scan-fill').style.width = `${Math.round(Math.min(1, progress) * 100)}%`;
      $('scan-text').textContent = text;
      $('scan-done').disabled = !canFinish;
    },
  },
};

$('scan-done').addEventListener('click', () => ui.scan.onDone?.());
// WebXR 的 dom-overlay：點掃描面板時不要觸發放置
$('scan').addEventListener('beforexrselect', (e) => e.preventDefault());

let controller = null;

async function main() {
  if (!window.isSecureContext) $('secure-warning').hidden = false;
  $('version').textContent = `版本 ${APP_VERSION}`;

  const forceSlam = params.has('slam') || params.has('video');
  const useXR = !forceSlam && (await isXRSupported());

  $('mode-label').textContent = useXR ? '追蹤方式：WebXR（裝置原生 AR）' : '追蹤方式：相機 SLAM（AlvaAR）';
  $('mode-switch').hidden = !useXR;
  $('exit-btn').hidden = !useXR;
  $('sync-btn').hidden = useXR; // WebXR 的相機畫面與姿態本來就由裝置同步
  $('start').disabled = false;

  const scanDeg = Number(params.get('scan')) || undefined;

  $('start').addEventListener('click', async () => {
    // iOS 規定：動作感測器授權必須在點擊當下要求，不能等其他 await 之後
    const sensorAsk = useXR ? null : requestSensorPermission();
    $('start').disabled = true;
    try {
      $('intro').hidden = true;
      $('hud').hidden = false;
      if (useXR) {
        controller = await startXR(ui, { scanDeg, world: params.get('world') || 'sandbox' });
      } else {
        await sensorAsk;
        startSensors();
        const { startSlam } = await import('./slam-mode.js');
        controller = await startSlam(ui, {
          fov: Number(params.get('fov')) || null,
          videoUrl: params.get('video') || null,
          // 行動裝置處理解析度預設 480（iPad 上 640 只有約 12 FPS；畫格數比解析度更影響追蹤穩定與前後判斷）
          maxSize: Number(params.get('size')) || (navigator.maxTouchPoints > 0 ? 480 : 640),
          // 預設同步畫面：背景顯示送進 SLAM 的那一格，和姿態完全鎖在一起（延遲一格，但不會因預測誤差而滑動）
          sync: !params.has('live'),
          recalibrate: params.has('calibrate'),
          bitmap: params.has('bitmap'), // 強制開快速取像（測 Safari 用）
          legacy: params.has('legacy'), // 用原版 AlvaAR 核心（比較用）
          gpu: params.get('gpu') !== '0', // ?gpu=0 強制用 CPU 光流（比較用）
          simd: !params.has('nosimd'), // 預設用 SIMD 版核心（載入失敗會自動退回）；?nosimd 比較用
          world: params.get('world') || 'sandbox', // 放置內容：sandbox（沙盒世界）或 robot
          depthUrl: resolveDepthUrl(params), // AI 深度 API（?depth=https://… 設定一次會記住）
          noBitmap: params.has('nobitmap'), // 強制關快速取像
          anchorFix: params.get('anchorfix') === '1', // 錨點校正（實驗中，預設關）：?anchorfix=1 開啟
          step: params.has('step'), // 測試影片逐格處理（結果可重現）
          fnorm: Number(params.get('fnorm')) || null, // 測試影片的焦距（焦距 ÷ 影像長邊，ARCore 錄製時算好）
          track: params.get('track') || null, // ARCore 錄製的姿態／重力（當作感測器資料）
          autoPlaceAt: params.has('step') && params.has('measure') ? Number(params.get('place')) || 4 : null,
          scanDeg,
        });
        // 量測結果存到哪台伺服器：?save=（逐格可重現時深度要關掉，就用這個指定），沒給就用深度 API
        if (params.has('measure') && params.get('video')) runMeasure(params.get('measure') || 'run', Number(params.get('place')) || 4, params.get('save') || resolveDepthUrl(params));
        $('sync-btn').textContent = params.has('live') ? '即時畫面' : '同步畫面';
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
    if (act === 'sync' && controller.toggleSync) {
      $('sync-btn').textContent = controller.toggleSync() ? '同步畫面' : '即時畫面';
    }
  });
}

main();


// 自動量測（測試影片）：完成掃描 → 在指定影片時間點螢幕放置 → 記錄到影片播完一輪 → 存到本機深度伺服器 /measure/<名稱>
// 例：?video=test-videos/desk.mp4&scan=30&measure=b6-a&place=4&depth=http://localhost:8766
async function runMeasure(name, placeAt, depthUrl) {
  const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
  const video = () => document.querySelector('#stage video');
  for (let i = 0; i < 600 && !window.__slamDebug; i++) await sleep(50);
  const D = window.__slamDebug;
  if (D.autoMeasure) {
    // 逐格模式：掃描完成、放置都由 SLAM 那邊依畫格觸發，這裡只等它開始記錄
    while (!D.measure.on) await sleep(50);
  } else {
    for (let i = 0; i < 600 && (!video() || $('scan-done').disabled); i++) await sleep(50);
    $('scan-done').click();
    D.measure.start();
    while (video().currentTime < placeAt) await sleep(20);
    const canvas = $('stage').querySelector('canvas:last-of-type');
    canvas.dispatchEvent(new PointerEvent('pointerup', { bubbles: true, clientX: innerWidth / 2, clientY: innerHeight * 0.65 }));
  }
  let prev = video().currentTime;
  for (;;) {
    await sleep(50);
    const t = video().currentTime;
    if (t < prev - 1) break;
    prev = t;
  }
  D.measure.on = false;
  const rows = [];
  for (const r of D.measure.rows) {
    if (rows.length && r.vt < rows[rows.length - 1].vt - 1) break;
    rows.push([r.vt, r.ok ? 1 : 0, r.dist, r.pts ? r.pts.map((p) => [Math.round(p[0]), Math.round(p[1])]) : null]);
  }
  const out = { rows, anchorLog: D.anchorFix?.log || [], anchorFixes: D.anchorFixes || 0, badge: $('badge').textContent };
  let saved = 'not saved';
  if (depthUrl) {
    try {
      const r = await fetch(`${depthUrl.replace(/\/+$/, '')}/measure/${encodeURIComponent(name)}`, { method: 'POST', body: JSON.stringify(out) });
      saved = (await r.json()).saved;
    } catch (e) {
      saved = String(e);
    }
  }
  window.__measureDone = { name, saved, frames: rows.length, tracked: rows.filter((r) => r[1]).length };
}
