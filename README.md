# Web 平面 AR 原型

偵測地面或桌面，把 Three.js 程式產生的模型放上去並持續追蹤。依 `reports/Web SLAM 技術現況.md` 的結論採雙路線：

| 裝置 | 追蹤方式 | 說明 |
|---|---|---|
| Android Chrome、Meta Quest | WebXR `immersive-ar` + hit-test + anchors | 裝置原生 SLAM（ARCore 等），有真實尺度（公尺） |
| iPhone / iPad Safari、桌機 | 相機畫面 → AlvaAR（WASM，在 Web Worker 執行） | 單眼視覺 SLAM，沒有真實尺度，模型大小依相機到平面距離自動調整 |

兩條路線共用同一套 UI、同一個模型（`js/model.js`）、同樣的瞄準圈與操作（點螢幕放置、± 縮放、重設）。

## 檔案

```
index.html            介面
css/style.css
js/main.js            偵測裝置能力、選擇路線
js/model.js           Three.js 程式產生的機器人模型（兩條路線共用）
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
| `?fov=50` | 相機 SLAM 使用的視角（預設 45，模型貼合不準時調整） |
| `?size=480` | 相機 SLAM 處理解析度的長邊（預設 640，越小越快） |
| `?video=URL` | 用影片代替相機測試，例如 AlvaAR 的示範影片 `https://alanross.github.io/AlvaAR/examples/public/assets/video.mp4` |

## 已知限制

- 相機 SLAM 啟動時要「左右平移」手機讓單眼 SLAM 初始化；純旋轉無法初始化。
- 單眼 SLAM 沒有真實尺度、會漂移；追蹤中斷重建後座標系會變，模型需要重新放置。
- AlvaAR 沒有用 IMU、只用 CPU；白牆、反光、暗處等低紋理表面不易追蹤。
- 相機 SLAM 的處理解析度在啟動時固定，旋轉螢幕後要重新整理。
- 相機內參是用固定視角估計的，不同手機可能需要調 `?fov=`。

## 授權

本專案以 GPL-3.0 釋出（見 `LICENSE`）。

`vendor/alvaar/alva_ar.js` 來自 [AlvaAR](https://github.com/alanross/AlvaAR)（Alan Ross，GPL-3.0，原始碼在該 repo 的 `src/`）。公開發佈的網頁會把這個檔案傳到使用者瀏覽器，等同「散布」，因此適用 GPL。
本專案把 AlvaAR 限制在 `js/slam-worker.js` 這個 Worker 裡，與主程式只用 `postMessage` 交換影像像素與 4×4 矩陣，方便日後把定位模組整個換掉（例如自行開發、改用後端定位或商用 SDK）。
這種切分能否讓其他程式碼不受 GPL 約束，屬於法律判斷，正式商用前請諮詢律師。內部測試、不對外發佈時不受影響。
