import { ANDROID_FNORM } from './device-intrinsics.js';

// 相機視角（焦距）的來源與儲存。三層來源，越下面越可信：
//   1. 機型預設：依手機型號／螢幕尺寸查表（估計值）
//   2. 原地轉動校正：陀螺儀轉動角度 × 畫面平移量解出焦距（js/fov-calibration.js）
//   3. ARCore 實測：Android 進入 WebXR 時，從投影矩陣讀出原廠校正的視角（js/xr-mode.js）
//   另外相機 SLAM 掃描時也會持續微調（slam 來源）。
//
// 焦距一律存成「焦距 ÷ 影像長邊」（fLong，與解析度、裁切無關）。
// 35 mm 等效焦距換算：4:3 感光元件長邊等效 34.6 mm → fLong = 等效焦距 / 34.6。

// v2：v1 裡大多是「原地轉動校正」的值，實測會把轉身時手機的位移當成轉動，視角偏窄（iPad 校成 0.94，實際約 0.70），全部捨棄
const STORE_KEY = 'webslam.focal.v2';
const EQUIV_LONG_MM = 34.6;
const mm = (equivMM) => equivMM / EQUIV_LONG_MM;

export const deviceKey = () => `${screen.width}x${screen.height}@${window.devicePixelRatio}|${navigator.userAgent}`;

// 來源可信度：高可信度的值不會被低可信度的覆蓋
// 原地轉動校正會被手機位移污染，可信度排在掃描自我校正（SLAM 旋轉 vs 陀螺儀，已扣除平移）之下
const RANK = { preset: 0, rotation: 1, slam: 2, xr: 3 };
const LABEL = { preset: '機型預設', slam: '掃描自我校正', rotation: '原地轉動校正', xr: 'ARCore 實測' };

// 手機主鏡頭的合理範圍：焦距 ÷ 影像長邊 0.6–1.0（長邊視角約 53°–80°）。
// 超出範圍的校正結果（例如 Android 實測被校成 88°）會讓 SLAM 幾何整個錯掉：尺度一直漂、追丟、接不回。
export const FNORM_MIN = 0.6;
export const FNORM_MAX = 1.0;
export const plausibleFocal = (f) => Number.isFinite(f) && f >= FNORM_MIN && f <= FNORM_MAX;

export function loadFocal() {
  try {
    const v = JSON.parse(localStorage.getItem(STORE_KEY) || '{}')[deviceKey()];
    if (!v || !plausibleFocal(v.fNorm)) return null; // 之前存錯的值直接丟掉，改用機型預設
    return { source: 'slam', ...v };
  } catch {
    return null;
  }
}

// 儲存：xr／rotation 直接覆蓋較低來源；同來源或 slam 微調時只往新值走一半、單次最多變 15%
export function saveFocal(fNorm, source) {
  if (!plausibleFocal(fNorm)) return null;
  try {
    const all = JSON.parse(localStorage.getItem(STORE_KEY) || '{}');
    const old = all[deviceKey()] ? { source: 'slam', ...all[deviceKey()] } : null;
    let v = fNorm;
    let src = source;
    if (old) {
      if (RANK[source] < RANK[old.source]) {
        // 例如 ARCore 實測過的值，不讓掃描時的粗估把它帶偏：只做很小的修正
        v = old.fNorm * 0.9 + fNorm * 0.1;
        v = Math.min(Math.max(v, old.fNorm * 0.97), old.fNorm * 1.03);
        src = old.source;
      } else if (RANK[source] === RANK[old.source]) {
        v = Math.min(Math.max(old.fNorm * 0.5 + fNorm * 0.5, old.fNorm * 0.85), old.fNorm * 1.15);
      }
    }
    all[deviceKey()] = { fNorm: v, source: src, sessions: (old?.sessions || 0) + 1, updated: Date.now() };
    localStorage.setItem(STORE_KEY, JSON.stringify(all));
    return all[deviceKey()];
  } catch {
    return null;
  }
}

export function describeFocal(info) {
  if (!info) return '視角未校正';
  const label = LABEL[info.source] || '已校正';
  return info.sessions > 1 ? `視角：${label}·${info.sessions} 次` : `視角：${label}`;
}

const isIOS = () => /iP(hone|ad|od)/.test(navigator.userAgent) || (navigator.platform === 'MacIntel' && navigator.maxTouchPoints > 1);
const isAndroid = () => /Android/i.test(navigator.userAgent);

// iPhone：瀏覽器不告訴你是哪一代，只能用螢幕尺寸（直向 CSS 像素）+ 像素密度分組。
// 主鏡頭等效焦距：多數 26 mm；14 Pro 之後的 Pro 機型 24 mm；同一組混到兩種時取 25 mm。
// fNorm：8th Wall 開源版（MIT）實測焦距（js/device-intrinsics.js）同組機型的中位數；沒有實測的組用等效焦距推估。
const IPHONE_GROUPS = [
  { w: 375, h: 667, dpr: 2, equiv: 28, fNorm: 0.798, name: 'iPhone 8／SE' },
  { w: 375, h: 812, dpr: 3, equiv: 26, fNorm: 0.759, name: 'iPhone X／XS／11 Pro／mini' },
  { w: 414, h: 896, dpr: 2, equiv: 26, fNorm: 0.758, name: 'iPhone XR／11' },
  { w: 414, h: 896, dpr: 3, equiv: 26, fNorm: 0.765, name: 'iPhone XS Max／11 Pro Max' },
  { w: 390, h: 844, dpr: 3, equiv: 26, fNorm: 0.760, name: 'iPhone 12／13／14' },
  { w: 428, h: 926, dpr: 3, equiv: 26, fNorm: 0.765, name: 'iPhone 12–13 Pro Max／14 Plus' },
  { w: 393, h: 852, dpr: 3, equiv: 25, fNorm: 0.71, name: 'iPhone 14 Pro／15／15 Pro／16' },
  { w: 430, h: 932, dpr: 3, equiv: 25, fNorm: 0.718, name: 'iPhone 14 Pro Max／15 Plus／15 Pro Max／16 Plus' },
  { w: 402, h: 874, dpr: 3, equiv: 24, name: 'iPhone 16 Pro／17 系列' },
  { w: 440, h: 956, dpr: 3, equiv: 24, name: 'iPhone 16 Pro Max／17 Pro Max' },
  // 我們自己用感測器錄影量的（capture.html → 焦距掃描，誤差最小在 0.70）
  { w: 744, h: 1133, dpr: 2, equiv: 24, fNorm: 0.70, name: 'iPad mini 6（實測）' },
];

// Android：Chrome 的瀏覽器識別字串已不含型號，要用 Client Hints 取得。
// 型號只用來顯示；目前各家主鏡頭多在 23–26 mm，沒有可靠的公開對照表，先用 24 mm。
export async function androidModel() {
  try {
    if (navigator.userAgentData?.getHighEntropyValues) {
      const v = await navigator.userAgentData.getHighEntropyValues(['model']);
      return v.model || null;
    }
  } catch {
    /* 不支援就算了 */
  }
  return null;
}

// 回傳 { fNorm, source: 'preset', name } 或 null（桌機等未知裝置）
export async function presetFocal() {
  if (isIOS()) {
    const w = Math.min(screen.width, screen.height);
    const h = Math.max(screen.width, screen.height);
    const dpr = Math.round(window.devicePixelRatio);
    const g = IPHONE_GROUPS.find((x) => x.w === w && x.h === h && x.dpr === dpr);
    const fNorm = g ? g.fNorm ?? mm(g.equiv) : mm(26);
    return { fNorm, source: 'preset', name: g ? g.name : 'iPhone／iPad（未知機型）', sessions: 0 };
  }
  if (isAndroid()) {
    const model = await androidModel();
    const hit = model ? lookupAndroid(model) : null;
    if (hit) return { fNorm: hit, source: 'preset', name: `${model}（實測表）`, sessions: 0 };
    return { fNorm: mm(24), source: 'preset', name: model ? `Android ${model}` : 'Android', sessions: 0 };
  }
  return null;
}

// Android 型號 → 實測焦距。比對方式照 8th Wall：三星取前 7 碼（SM-G991B → SM-G991），華為取「-」之前，其餘整串比對
export function lookupAndroid(model) {
  const m = model.trim().toUpperCase();
  if (ANDROID_FNORM[m]) return ANDROID_FNORM[m];
  if (m.startsWith('SM-') && ANDROID_FNORM[m.slice(0, 7)]) return ANDROID_FNORM[m.slice(0, 7)];
  const base = m.split('-')[0];
  if (ANDROID_FNORM[base]) return ANDROID_FNORM[base];
  return null;
}
