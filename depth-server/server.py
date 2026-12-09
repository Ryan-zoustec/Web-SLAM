"""深度預測 API：手機網頁送一張畫面，回傳指定點的真實深度（公尺）。

模型：Depth Anything V2 Metric（預設室內 Small 版，Apache-2.0），在本機 GPU 上跑。
網頁用它算出「SLAM 單位 → 公尺」的比例，讓模型用真實大小擺放。

啟動：.venv\\Scripts\\python.exe server.py
  預設 https://0.0.0.0:8765 ，用 ../certs/ 的自簽憑證（與開發用網頁伺服器同一組）。
  手機第一次要先開 https://<這台電腦IP>:8765/ 並略過憑證警告，網頁才能呼叫。

環境變數：
  DEPTH_MODEL    Hugging Face 模型名稱（預設 depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf）
  DEPTH_PORT     連接埠（預設 8765）
  DEPTH_API_KEY  設定後要求請求帶 X-API-Key 標頭（對外開放時用）
  DEPTH_NO_TLS   設成 1 改用 HTTP（例如前面接 Cloudflare Tunnel 時）
"""
import io
import os
import threading
import time
from pathlib import Path

import numpy as np
import torch
from fastapi import FastAPI, HTTPException, Request
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import HTMLResponse, JSONResponse
from PIL import Image
from transformers import AutoImageProcessor, AutoModelForDepthEstimation

MODEL_ID = os.environ.get("DEPTH_MODEL", "depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf")
PORT = int(os.environ.get("DEPTH_PORT", "8765"))
API_KEY = os.environ.get("DEPTH_API_KEY") or None
ROOT = Path(__file__).resolve().parent
CERT_DIR = ROOT.parent / "certs"

device = "cuda" if torch.cuda.is_available() else "cpu"
dtype = torch.float16 if device == "cuda" else torch.float32
print(f"載入模型 {MODEL_ID}（{device}）…", flush=True)
processor = AutoImageProcessor.from_pretrained(MODEL_ID)
model = AutoModelForDepthEstimation.from_pretrained(MODEL_ID, torch_dtype=dtype).to(device).eval()
gpu_lock = threading.Lock()

app = FastAPI(title="Web-SLAM depth API")
app.add_middleware(
    CORSMiddleware,
    allow_origins=["https://ryan-zoustec.github.io", "https://localhost:8443", "http://localhost:8080"],
    allow_origin_regex=r"https://192\.168\.\d+\.\d+(:\d+)?",
    allow_methods=["GET", "POST", "OPTIONS"],
    allow_headers=["*"],
)


@app.middleware("http")
async def private_network_access(request: Request, call_next):
    # Chrome 的 Private Network Access：公開網站（github.io）呼叫區網 IP 時，預檢要回這個標頭
    response = await call_next(request)
    if request.headers.get("access-control-request-private-network"):
        response.headers["Access-Control-Allow-Private-Network"] = "true"
    return response


@app.get("/", response_class=HTMLResponse)
def index():
    return (
        "<meta name=viewport content='width=device-width'>"
        "<h2>深度 API 運作中</h2><p>憑證已接受，可以回到 AR 網頁了。</p>"
        f"<p style='color:#888'>{MODEL_ID} · {device}</p>"
    )


@app.get("/health")
def health():
    return {"ok": True, "model": MODEL_ID, "device": device}


def infer(img: Image.Image) -> np.ndarray:
    inputs = processor(images=img, return_tensors="pt").to(device)
    inputs["pixel_values"] = inputs["pixel_values"].to(dtype)
    with gpu_lock, torch.inference_mode():
        pred = model(**inputs).predicted_depth  # (1, h, w)，公尺
        pred = torch.nn.functional.interpolate(
            pred.unsqueeze(1).float(), size=(img.height, img.width), mode="bilinear", align_corners=False
        )[0, 0]
    return pred.cpu().numpy()


@app.post("/depth")
async def depth(request: Request, points: str = "", grid: int = 0):
    """body：JPEG／PNG 圖片原始位元組。
    points：要查的點，正規化座標 "x,y;x,y;…"（0–1，左上為原點）。
    grid：>0 時另外回傳 grid 欄寬的粗略深度網格（公尺，float，列優先）。"""
    if API_KEY and request.headers.get("x-api-key") != API_KEY:
        raise HTTPException(status_code=401, detail="bad api key")
    t0 = time.perf_counter()
    body = await request.body()
    if not body or len(body) > 8 * 1024 * 1024:
        raise HTTPException(status_code=400, detail="image required (<= 8 MB)")
    try:
        img = Image.open(io.BytesIO(body)).convert("RGB")
    except Exception:
        raise HTTPException(status_code=400, detail="cannot decode image")

    d = infer(img)
    h, w = d.shape

    out = []
    for token in filter(None, points.split(";")):
        try:
            x, y = (float(v) for v in token.split(","))
        except ValueError:
            out.append(None)
            continue
        px = int(round(min(max(x, 0.0), 1.0) * (w - 1)))
        py = int(round(min(max(y, 0.0), 1.0) * (h - 1)))
        win = d[max(0, py - 3) : py + 4, max(0, px - 3) : px + 4]  # 7×7 中位數，避開邊緣雜訊
        out.append(round(float(np.median(win)), 4))

    result = {"depths": out, "width": w, "height": h, "model": MODEL_ID, "ms": 0}
    if grid > 0:
        gw = min(int(grid), 64)
        gh = max(1, round(gw * h / w))
        small = torch.nn.functional.interpolate(
            torch.from_numpy(d)[None, None], size=(gh, gw), mode="area"
        )[0, 0].numpy()
        result["grid"] = {"w": gw, "h": gh, "data": [round(float(v), 3) for v in small.ravel()]}
    result["ms"] = round((time.perf_counter() - t0) * 1000, 1)
    return JSONResponse(result)


if __name__ == "__main__":
    import uvicorn

    use_tls = os.environ.get("DEPTH_NO_TLS") != "1" and (CERT_DIR / "cert.pem").exists()
    if use_tls:
        print(f"HTTPS：https://0.0.0.0:{PORT}/（憑證 {CERT_DIR}）", flush=True)
        uvicorn.run(app, host="0.0.0.0", port=PORT, ssl_certfile=str(CERT_DIR / "cert.pem"), ssl_keyfile=str(CERT_DIR / "key.pem"))
    else:
        print(f"HTTP：http://0.0.0.0:{PORT}/", flush=True)
        uvicorn.run(app, host="0.0.0.0", port=PORT)
