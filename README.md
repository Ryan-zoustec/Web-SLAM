# Web 平面 AR 原型

偵測地面或桌面，把 Three.js 程式產生的模型放上去並持續追蹤。依 `reports/Web SLAM 技術現況.md` 的結論採雙路線：

| 裝置 | 追蹤方式 | 說明 |
|---|---|---|
| Android Chrome、Meta Quest | WebXR `immersive-ar` + hit-test + anchors | 裝置原生 SLAM（ARCore 等），有真實尺度（公尺） |
| iPhone / iPad Safari、桌機 | 相機畫面 → AlvaAR（WASM，在 Web Worker 執行） | 單眼視覺 SLAM，沒有真實尺度，模型大小依相機到平面距離自動調整 |

兩條路線共用同一套 UI、同一個模型（`js/model.js`）、同樣的流程與操作：

1. **初始化**：左右平移手機（相機 SLAM 需要）。
2. **掃描**：環顧要活動的範圍，進度條滿了自動完成，也可以按「完成掃描」提早結束。
3. **放置**：點螢幕，模型放在點擊位置對應的平面上。
4. **持續修正**：放置後仍持續收集平面樣本，模型平滑地貼回更準的平面。

## 相機 SLAM 的精度修正（iPhone／桌機）

| 機制 | 做法 |
|---|---|
| 平面融合 | 掃描時每 3 幀找一次平面，只取 AlvaAR 回傳的「平面中心位置」（它回傳的平面旋轉實測不可靠），多次融合：高度取中位數並剔除離群 |
| 平面方向 | 有動作感測器（手機）：法向量直接用重力。沒有（桌機測試）：假設鏡頭朝下，用掃描期間平均視線的反方向，只是近似 |
| 初始化朝下 | AlvaAR 只找「和初始化時鏡頭方向垂直」的平面，所以有重力感測器時會等鏡頭朝下（偏差 < 25°）才開始建立追蹤 |
| 掃描上色 | 掃描時把每幀追蹤到的特徵點投到平面上，平面切成方格，被打到的格子上色：琥珀色（資料少）→ 淺青 → 青色（資料多）。WebXR 路線用畫面上 3×3 條 hit-test 射線上色（每格 12 公分）。完成掃描後色塊隱藏 |
| 視角（焦距）來源 | 三層，見下一節 |

## 相機視角的三層來源

| 可信度 | 來源 | 做法 | 檔案 |
|---|---|---|---|
| 低 | 機型預設 | iPhone 依螢幕尺寸與像素密度分組查主鏡頭等效焦距（24／25／26／28 mm）；Android 用 Client Hints 取型號（只顯示），焦距先用 24 mm。桌機等未知裝置用 45° | `js/fov-presets.js` |
| 中 | 掃描自我校正 | 掃描時比較 SLAM 估的轉動角度與陀螺儀，反推焦距；差距超過 8% 會用新焦距重新啟動一次 | `js/scan.js` |
| 中高 | 原地轉動校正 | 第一次使用（沒有任何記錄）時，請使用者原地慢慢左右轉動手機：純轉動時畫面平移量 ≈ 焦距 × tan(轉動角)，轉動角由陀螺儀量、平移量由相鄰畫面的亮度輪廓互相關求出，取約 20 筆中位數。可略過，網址加 `?calibrate` 可重做 | `js/fov-calibration.js` |
| 高 | ARCore 實測 | Android 進入 WebXR 時，從投影矩陣讀出 ARCore 原廠校正的視角並記下；同一支手機之後用 `?slam` 相機 SLAM 模式時直接用 | `js/xr-mode.js` |

結果存在這支手機的瀏覽器（localStorage），以「焦距 ÷ 影像長邊」記錄（與解析度、裁切無關）。低可信度的來源不會蓋掉高可信度的值（例如掃描時的粗估只能讓 ARCore 實測值變動 3% 以內）。

假設與限制：
- 換算假設相機影像是 4:3 感光元件、影片串流保留完整長邊；若瀏覽器開了防手震裁切，實際視角會更窄，要靠校正修正。
- iPhone 同一組螢幕尺寸混了 24 mm 與 26 mm 機型時取 25 mm。
- iOS 的 Safari 可能使用多鏡頭虛擬相機，近距離時自動切到超廣角，視角會突然改變，網頁無法控制。
| 降低負載 | 掃描完成後，找平面改為每 15 幀一次（只做微調） |

限制：AlvaAR 不能儲存或重新載入地圖，「掃描結果」只在這次開啟頁面、且追蹤沒有中斷時有效；追蹤中斷（地圖重建）後需要重新掃描。跨次使用只記住相機視角。

## 與原生 ARCore 的差距補強（相機 SLAM）

| ARCore 有的 | 這裡的做法 | 檔案 |
|---|---|---|
| IMU 與相機融合、姿態預測 | 畫面上的相機旋轉 = SLAM 那一幀的旋轉 × 陀螺儀從那一幀到現在的轉動量，旋轉幾乎沒有延遲；位置依速度往前預測（上限 120 ms） | `js/pose-filter.js` |
| 平滑的輸出姿態 | 位置用 One Euro 濾波去抖動（依場景尺度正規化，不受單眼 SLAM 任意尺度影響） | `js/pose-filter.js` |
| 受限追蹤（短暫遺失仍顯示） | 追蹤遺失 1.5 秒內，模型靠陀螺儀維持顯示 | `js/slam-mode.js` |
| 重新定位 | AlvaAR 不能重新定位；改成追蹤中斷後記住模型在畫面上的位置，新地圖建好、找到平面就自動放回，不用重新掃描 | `js/slam-mode.js` |
| 相機直接出圖、低延遲 | 用 `requestVideoFrameCallback` 在新影格出現時立刻處理；用 `createImageBitmap` 讓瀏覽器在背景裁切縮小，Worker 裡再讀像素，主執行緒不卡 | `js/slam-mode.js`、`js/slam-worker.js` |
| 原廠相機校正 | 三層視角來源（見上一節），Android 可直接讀 ARCore 的實測值 | `js/fov-presets.js`、`js/fov-calibration.js` |

做不到的部分：IMU 沒有放進 SLAM 的最佳化裡（要改 AlvaAR 的 C++ 重新編譯），所以快速移動時仍會追丟、沒有真實尺度；AlvaAR 仍是單執行緒、只用 CPU。AlvaAR 內建的 `findCameraPoseWithIMU` 只是直接拿手機姿態當旋轉、沒有真的融合，所以沒用。

## 追蹤中斷後把模型抓回原位（畫面比對重新定位）

放置模型時拍下第一張參考畫面，之後只要還在追蹤，每 0.5 秒檢查一次：和已有的每一張相比視線差 12° 以上、或相機移動超過場景尺度 25%，就再存一張（最多 40 張，滿了淘汰最久沒比對成功的，放置當下那張永遠保留）。每張記住兩個點在畫面上的位置：放置點、模型正前方一點；放置點可以不在畫面裡，只要拍到同一個平面就能用單應性推算。追丟後每次比對一批（最近成功過的優先、其餘輪流），任一張比對成功就接回。AlvaAR 追丟重建地圖後，拿新畫面和參考畫面比對：

1. ORB 特徵（參考畫面 3 種尺度）＋漢明距離比對＋比例測試
2. RANSAC 求單應性：模型放在平面上，平面上的點在兩張畫面之間剛好是單應性關係
3. 兩個點換算到新畫面 → 投到新地圖的平面 → 位置、朝向（兩點連線）、大小（兩點距離）全部還原

找不到（8 秒內比對不到）才改用「模型在畫面上的位置」接回。影像比對用 jsfeat（MIT，`vendor/jsfeat/`），在獨立 Worker 執行，比對一次約 10–20 ms。

實測（測試影片、累積參考畫面後隨機模擬中斷 4 次）：4 次都接回，分別比對到第 1、6、3、8 張參考畫面，對應點 48–64 個，約 0.8–2.3 秒放回。主控台可用 `__slamDebug.simulateTrackingLoss()` 模擬中斷。

## 核心重新定位（追丟時保留地圖）

修改版 AlvaAR 追丟時（陀螺儀撐 1 秒仍失敗）不再清除地圖，而是進入「重新定位中」（狀態 4）：
每隔一幀偵測特徵點並用與地圖點相同的 ORB 設定描述 → 與所有地圖點做漢明距離比對 → P3P RANSAC → Ceres PnP 精修 → 有陀螺儀時檢查旋轉一致。
成功就在找回的姿態建立關鍵幀，由原本的建圖流程重新關聯附近地圖點，追蹤在**原地圖**上接續：地圖、平面、尺度、模型位置都不變，不必重新掃描或放回。10 秒內找不到才重建地圖（此時再用上一節的畫面比對把模型放回）。

實測（測試影片，`__slamDebug.simulateCoreLost()` 強制追丟 5 次）：5 次都在原地圖接回，約 165–470 ms（1–7 幀），沒有重建地圖。

## WebGPU 光流

修改版核心把每一幀拆成前後兩段（`beginFrameExternal`／`endFrameExternal`），中間的影像金字塔與 KLT 光流改在 WebGPU 上算（`js/gpu-klt.js`）：灰階 → 4 層金字塔（與 OpenCV pyrDown 相同）→ 每點一條執行緒的金字塔 KLT（9×9 視窗）＋前後向檢查。金字塔留在 GPU 上，只讀回點座標。這條路徑上核心不再建 CPU 金字塔。

- 有 WebGPU 且核心支援時自動使用；`?gpu=0` 強制用 CPU 光流比較。徽章會顯示「＋GPU 光流（X ms）」。
- 桌機實測（RTX 3060 Ti）：位移誤差 0.003–0.1 像素；220 點連同上傳、金字塔、讀回約 5 ms。整體追蹤品質與 CPU 相同，但桌機 CPU 本來就快、GPU 路徑每幀要等讀回，處理的幀數反而較少（22 秒 430 幀 vs CPU 547 幀）。手機 CPU 慢很多，效益要實機比較。

## AI 深度輔助初始化

有設定深度 API（`?depth=`）時，初始化階段每 0.5 秒拍一張畫面，核心回傳該幀特徵點（編號＋像素位置），送去深度 API 取得公尺深度，再交給核心 `initFromDepth`：沿相機射線把特徵點放到對應深度，寫成 3D 地圖點並直接標記初始化完成（至少 40 點）。不必左右平移產生視差，地圖一開始就是公尺單位。沒有深度 API 時照舊用平移初始化。

實測（測試影片 0.1 倍速、畫面幾乎不動）：約 1.2 秒以 57 點完成初始化，啟動時沒有重建地圖；不開深度時第一次初始化失敗重建一次。初始化當下尺度約 1 單位 = 0.96 m，但 15 秒後量到 1.57——地圖尺度沒有一直維持公尺，需要再做持續尺度校正。

## AI 深度 API（真實尺度）

`depth-server/` 是跑在本機 GPU 上的深度預測服務（Depth Anything V2 Metric 室內 Small，Apache-2.0）。網頁每約 1.5 秒送一張關鍵幀與平面上幾個點的位置，伺服器回傳那些點的公尺深度；網頁比較 SLAM 距離與公尺深度，得出「1 單位 = 幾公尺」，模型就以實際 30 公分高擺放。非同步、低頻率，伺服器慢或斷線都不影響追蹤。

實測（RTX 3060 Ti）：伺服器推論約 35–45 ms，瀏覽器來回約 75 ms。

```
cd depth-server
python -m venv .venv
.venv\Scripts\pip install torch --index-url https://download.pytorch.org/whl/cu124
.venv\Scripts\pip install -r requirements.txt
.venv\Scripts\python server.py          # https://0.0.0.0:8765（用 ../certs 的自簽憑證）
```

手機使用：
1. 先用手機開 `https://<這台電腦IP>:8765/`，略過憑證警告，看到「深度 API 運作中」。
2. AR 網頁網址加 `?depth=https://<這台電腦IP>:8765`（會記住，`?depth=off` 關閉）。徽章會顯示「1 單位 = … m」。
3. Windows 防火牆要允許 Python 的 8765 連接埠。

對外開放：可在前面接 Cloudflare Tunnel（`DEPTH_NO_TLS=1` 讓伺服器改用 HTTP，由 Tunnel 提供 HTTPS），並設 `DEPTH_API_KEY`。Cloudflare Workers／Workers AI 本身不能跑這個模型（沒有 GPU 與 PyTorch，模型目錄也沒有深度模型）。

## 即時畫面／同步畫面（相機 SLAM）

工具列的「即時畫面／同步畫面」按鈕可切換背景：

- **即時畫面**：背景是相機最新畫面，模型姿態落後一次計算的時間，快速移動時模型看起來像在滑動。
- **同步畫面**：背景改顯示「SLAM 正在計算的那一張」，和模型姿態同一時間更新，模型完全貼合；代價是整個畫面延遲。

徽章會顯示目前模式與實測延遲（取得畫面到拿到結果的時間）。WebXR 路線由裝置本身同步相機與姿態，沒有這個切換。

## 檔案

```
index.html            介面
css/style.css
js/main.js            偵測裝置能力、選擇路線
js/model.js           Three.js 程式產生的機器人模型（兩條路線共用）
js/scan.js            掃描覆蓋角度、平面融合、視角校正
js/sensors.js         動作感測器（重力方向、裝置姿態）
js/coverage-tiles.js  掃描時在平面上畫已收集資料的色塊
js/pose-filter.js     顯示用姿態：陀螺儀預測旋轉、位置去抖動與預測
js/fov-presets.js     相機視角來源：機型預設表、儲存與可信度
js/fov-calibration.js 原地轉動校正視角
js/gpu-klt.js         WebGPU 影像金字塔與 KLT 光流
js/depth-scale.js     呼叫 AI 深度 API，估計真實尺度
js/relocalizer.js     重新定位：拍參考畫面、送去比對
js/reloc-worker.js    重新定位 Worker：ORB 比對、RANSAC 單應性
depth-server/         AI 深度 API 伺服器（Python、GPU）
alvaar-core/          修改過的 AlvaAR 核心原始碼（陀螺儀輔助），由 GitHub Actions 編譯
js/xr-mode.js         WebXR 路線
js/slam-mode.js       相機 SLAM 路線（相機、畫面裁切、Three.js 顯示）
js/slam-worker.js     定位模組：唯一載入 AlvaAR 的地方
vendor/alvaar/        AlvaAR（GPL-3.0，github.com/alanross/AlvaAR 的 dist/alva_ar.js）
server.py             開發用 HTTPS 伺服器（自簽憑證）
```

## 在手機上測試

```
python server.py
```

會印出 `https://192.168.x.x:8443/`。手機和電腦連同一個 Wi-Fi，用手機開這個網址，略過憑證警告（自簽憑證）。

- iPhone Safari：「顯示詳細資訊」→「瀏覽此網站」，再允許相機。
- Android Chrome：「進階」→「繼續前往」。若 WebXR 因憑證被拒，可改用 USB 連線 + `chrome://inspect` 的 Port forwarding，在手機開 `http://localhost:8443`（需搭配 `python server.py 8443 --http`）。

只在電腦上測試：`python server.py 8080 --http`，開 `http://localhost:8080/`。

## 網址參數

| 參數 | 用途 |
|---|---|
| `?slam` | 在 Android 上也強制用相機 SLAM，方便兩條路線比較 |
| `?fov=50` | 手動指定相機 SLAM 的視角（會停用自動校正） |
| `?calibrate` | 重新做一次原地轉動校正 |
| `?scan=360` | 掃描目標角度（預設 180） |
| `?sync` | 一開始就用同步畫面 |
| `?size=480` | 相機 SLAM 處理解析度的長邊（預設 640，越小越快） |
| `?video=URL` | 用影片代替相機測試，例如 AlvaAR 的示範影片 `https://alanross.github.io/AlvaAR/examples/public/assets/video.mp4` |

## 已知限制

- 相機 SLAM 啟動時要「左右平移」手機讓單眼 SLAM 初始化；純旋轉無法初始化。
- 單眼 SLAM 沒有真實尺度、會漂移；追蹤中斷重建後座標系會變，需要重新掃描與放置。
- iOS 的重力方向正負號用「手機大致直立」來判斷，手機平放朝下開始使用時可能判斷錯。
- AlvaAR 沒有用 IMU、只用 CPU；白牆、反光、暗處等低紋理表面不易追蹤。
- 相機 SLAM 的處理解析度在啟動時固定，旋轉螢幕後要重新整理。
- 視角自動校正需要動作感測器（iPhone 要在開始時允許「動作與方向」）；用影片測試或桌機上不會校正。

## 授權

本專案以 GPL-3.0 釋出（見 `LICENSE`）。

`vendor/alvaar/alva_ar.js` 來自 [AlvaAR](https://github.com/alanross/AlvaAR)（Alan Ross，GPL-3.0，原始碼在該 repo 的 `src/`）。公開發佈的網頁會把這個檔案傳到使用者瀏覽器，等同「散布」，因此適用 GPL。
本專案把 AlvaAR 限制在 `js/slam-worker.js` 這個 Worker 裡，與主程式只用 `postMessage` 交換影像像素與 4×4 矩陣，方便日後把定位模組整個換掉（例如自行開發、改用後端定位或商用 SDK）。
這種切分能否讓其他程式碼不受 GPL 約束，屬於法律判斷，正式商用前請諮詢律師。內部測試、不對外發佈時不受影響。
