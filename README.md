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
| 平面融合 | 掃描時每 3 幀找一次平面，把多次估計融合（法向量平均、高度取中位數並剔除離群），比單次估計穩定 |
| 重力校正 | 有動作感測器時，只接受接近水平的平面，並把法向量往重力方向拉，修正單眼 SLAM 的傾斜誤差 |
| 視角自我校正 | 比較 SLAM 估的轉動角度與陀螺儀的轉動角度，反推相機焦距；差距超過 8% 會用新焦距重新啟動一次。結果存在這支手機的瀏覽器（localStorage），每次使用往新值靠近一半，逐次收斂 |
| 降低負載 | 掃描完成後，找平面改為每 15 幀一次（只做微調） |

限制：AlvaAR 不能儲存或重新載入地圖，「掃描結果」只在這次開啟頁面、且追蹤沒有中斷時有效；追蹤中斷（地圖重建）後需要重新掃描。跨次使用只記住相機視角。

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
