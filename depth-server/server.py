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
import datetime
import html
import io
import json
import os
import statistics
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
TELEMETRY_DIR = ROOT / "telemetry"  # 運行統計（每行一筆 JSON），只存在這台電腦
telemetry_lock = threading.Lock()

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


# ---------------------------------------------------------------------------
# 運行統計：手機定期回傳追蹤狀況，用來分析各裝置的定位表現、調整參數。
# 只收數值與事件（不收影像）。POST /telemetry 寫入 telemetry/YYYY-MM-DD.jsonl；GET /stats 看分析頁。
# ---------------------------------------------------------------------------


# 量測結果（測試影片的逐幀資料）：只收本機（127.0.0.1）送來的，存到 ../test-videos/results/<name>.json
MEASURE_DIR = ROOT.parent / "test-videos" / "results"


@app.post("/measure/{name}")
async def save_measure(name: str, request: Request):
    if request.client is None or request.client.host not in ("127.0.0.1", "::1"):
        raise HTTPException(status_code=403, detail="local only")
    safe = "".join(c for c in name if c.isalnum() or c in "-_.")[:80] or "run"
    data = await request.body()
    json.loads(data)  # 確認是 JSON
    MEASURE_DIR.mkdir(parents=True, exist_ok=True)
    (MEASURE_DIR / f"{safe}.json").write_bytes(data)
    return {"saved": f"test-videos/results/{safe}.json"}


# ARCore 基準錄製（record.html）：手機逐格上傳相機畫面＋姿態紀錄，存到 ../test-videos/arcore/<名稱>/
# 只收區網／本機位址送來的（不是公開服務）
RECORD_DIR = ROOT.parent / "test-videos" / "arcore"


def _lan_only(request: Request):
    host = request.client.host if request.client else ""
    ok = host in ("127.0.0.1", "::1") or host.startswith(("192.168.", "10.")) or (
        host.startswith("172.") and 16 <= int(host.split(".")[1]) <= 31
    )
    if not ok:
        raise HTTPException(status_code=403, detail="LAN only")


def _record_path(name: str) -> Path:
    safe = "".join(c for c in name if c.isalnum() or c in "-_.")[:80] or "rec"
    d = RECORD_DIR / safe
    (d / "frames").mkdir(parents=True, exist_ok=True)
    return d


@app.post("/record/{name}/frame/{idx}")
async def record_frame(name: str, idx: int, request: Request):
    _lan_only(request)
    if idx < 0 or idx > 200000:
        raise HTTPException(status_code=400, detail="bad index")
    data = await request.body()
    if not data.startswith(b"\xff\xd8"):
        raise HTTPException(status_code=400, detail="not jpeg")
    (_record_path(name) / "frames" / f"{idx:06d}.jpg").write_bytes(data)
    return {"ok": True}


@app.post("/record/{name}/log")
async def record_log(name: str, request: Request):
    _lan_only(request)
    rows = json.loads(await request.body())
    if not isinstance(rows, list):
        raise HTTPException(status_code=400, detail="expected list")
    with telemetry_lock, (_record_path(name) / "log.jsonl").open("a", encoding="utf-8") as f:
        for r in rows:
            f.write(json.dumps(r) + "\n")
    return {"ok": True, "rows": len(rows)}


@app.post("/record/{name}/file/{fname}")
async def record_file(name: str, fname: str, request: Request):
    """感測器錄影（capture.html）：整支影片與感測器紀錄。只收固定的檔名。"""
    _lan_only(request)
    if fname not in ("video.mp4", "video.webm", "capture.json"):
        raise HTTPException(status_code=400, detail="bad file name")
    data = await request.body()
    if len(data) > 1_500_000_000:
        raise HTTPException(status_code=413, detail="too large")
    (_record_path(name) / fname).write_bytes(data)
    return {"ok": True, "bytes": len(data)}


@app.post("/record/{name}/done")
async def record_done(name: str, request: Request):
    _lan_only(request)
    (_record_path(name) / "done.json").write_bytes(await request.body())
    return {"ok": True}


@app.post("/telemetry")
async def telemetry(request: Request):
    if API_KEY and request.headers.get("x-api-key") != API_KEY:
        raise HTTPException(status_code=401, detail="bad api key")
    body = await request.body()
    if len(body) > 256 * 1024:
        raise HTTPException(status_code=413, detail="too large")
    try:
        data = json.loads(body)
    except Exception:
        raise HTTPException(status_code=400, detail="bad json")
    data["received"] = datetime.datetime.now().isoformat(timespec="seconds")
    TELEMETRY_DIR.mkdir(exist_ok=True)
    path = TELEMETRY_DIR / f"{datetime.date.today().isoformat()}.jsonl"
    with telemetry_lock, path.open("a", encoding="utf-8") as f:
        f.write(json.dumps(data, ensure_ascii=False) + "\n")
    return {"ok": True}


def load_sessions(days=7):
    """把最近幾天的紀錄依 session 彙整。"""
    sessions = {}
    if not TELEMETRY_DIR.exists():
        return sessions
    for path in sorted(TELEMETRY_DIR.glob("*.jsonl"))[-days:]:
        for line in path.read_text(encoding="utf-8").splitlines():
            try:
                r = json.loads(line)
            except Exception:
                continue
            sid = r.get("session", "?")
            s = sessions.setdefault(sid, {"session": sid, "device": r.get("device"), "config": r.get("config"), "snapshots": [], "events": []})
            if r.get("config"):
                s["config"] = r["config"]
            if r.get("snapshot"):
                s["snapshots"].append(r["snapshot"])
            s["events"].extend(r.get("events") or [])
    return sessions


def summarize(s):
    snaps = s["snapshots"]
    ev = s["events"]
    def vals(key):
        return [x[key] for x in snaps if isinstance(x.get(key), (int, float))]
    def med(a):
        return round(statistics.median(a), 1) if a else None
    frames = sum(x.get("frames", 0) for x in snaps)
    tracked = sum(x.get("tracked", 0) for x in snaps)
    losses = [e for e in ev if e.get("type") == "lost_end"]
    core_relocs = [e for e in ev if e.get("type") == "core_reloc"]
    image_relocs = [e for e in ev if e.get("type") == "image_reloc"]
    fallback = [e for e in ev if e.get("type") == "fallback_replace"]
    rescales = [e for e in ev if e.get("type") == "rescale"]
    depth_init = [e for e in ev if e.get("type") == "depth_init"]
    duration = (snaps[-1].get("t", 0) - snaps[0].get("t", 0)) / 1000 if len(snaps) > 1 else 0
    return {
        "session": s["session"],
        "start": snaps[0].get("wall") if snaps else None,
        "device": s.get("device") or {},
        "config": s.get("config") or {},
        "duration_s": round(duration),
        "fps_median": med(vals("fps")),
        "slam_ms_median": med(vals("slamMs")),
        "gpu_ms_median": med(vals("gpuMs")),
        "tracking_pct": round(100 * tracked / frames, 1) if frames else None,
        "resets": sum(1 for e in ev if e.get("type") == "reset"),
        "losses": len(losses),
        "loss_ms_median": med([e.get("ms") for e in losses if isinstance(e.get("ms"), (int, float))]),
        "core_relocs": len(core_relocs),
        "core_reloc_ms_median": med([e.get("ms") for e in core_relocs if isinstance(e.get("ms"), (int, float))]),
        "image_relocs": len(image_relocs),
        "fallback_replaces": len(fallback),
        "depth_init_points": depth_init[-1].get("points") if depth_init else None,
        "rescales": len(rescales),
        "last_scale": (snaps[-1].get("depthScale") if snaps else None),
        "depth_rtt_median": med(vals("depthRtt")),
    }


@app.get("/stats.json")
def stats_json(days: int = 7):
    return [summarize(s) for s in load_sessions(days).values()]


@app.get("/stats", response_class=HTMLResponse)
def stats_page(days: int = 7):
    rows = sorted((summarize(s) for s in load_sessions(days).values()), key=lambda r: r["start"] or "", reverse=True)
    def cell(v):
        return "–" if v is None else html.escape(str(v))
    cols = [
        ("開始", "start"), ("裝置", None), ("核心", None), ("時長 s", "duration_s"), ("fps", "fps_median"),
        ("計算 ms", "slam_ms_median"), ("GPU ms", "gpu_ms_median"), ("追蹤 %", "tracking_pct"),
        ("遺失次數", "losses"), ("遺失 ms", "loss_ms_median"), ("地圖重建", "resets"),
        ("核心接回", "core_relocs"), ("接回 ms", "core_reloc_ms_median"), ("畫面比對接回", "image_relocs"),
        ("備用接回", "fallback_replaces"), ("深度初始化點數", "depth_init_points"), ("尺度校正", "rescales"),
        ("最後尺度 m/單位", "last_scale"), ("深度 RTT ms", "depth_rtt_median"),
    ]
    head = "".join(f"<th>{c[0]}</th>" for c in cols)
    body = []
    for r in rows:
        dev = r["device"]
        cfg = r["config"]
        tds = []
        for title, key in cols:
            if title == "裝置":
                tds.append(f"<td title='{cell(dev.get('ua'))}'>{cell(dev.get('name') or dev.get('screen'))}</td>")
            elif title == "核心":
                core = f"{cfg.get('core', '')}{'+SIMD' if cfg.get('simd') else ''}{'+GPU' if cfg.get('gpu') else ''}"
                tds.append(f"<td>{cell(core)}</td>")
            else:
                tds.append(f"<td>{cell(r.get(key))}</td>")
        body.append(f"<tr><td><a href='/stats/{cell(r['session'])}'>{cell(r['session'][:6])}</a></td>{''.join(tds)}</tr>")
    return (
        "<meta charset='utf-8'><meta name=viewport content='width=device-width'>"
        "<style>body{font-family:system-ui,'Microsoft JhengHei',sans-serif;margin:16px}table{border-collapse:collapse;font-size:13px}"
        "td,th{border:1px solid #ccc;padding:4px 6px;text-align:right}th{background:#f3f3f3;position:sticky;top:0}td:nth-child(3){text-align:left}</style>"
        f"<h2>定位運行統計（最近 {days} 天，{len(rows)} 次測試）</h2>"
        "<p>每列一次測試。點編號看事件明細。資料在 depth-server/telemetry/。</p>"
        f"<table><tr><th>編號</th>{head}</tr>{''.join(body)}</table>"
    )


@app.get("/stats/{session}", response_class=HTMLResponse)
def stats_session(session: str, days: int = 7):
    s = load_sessions(days).get(session)
    if not s:
        raise HTTPException(status_code=404, detail="no such session")
    r = summarize(s)
    events = "".join(
        f"<tr><td>{e.get('t', 0) / 1000:.1f}</td><td>{html.escape(str(e.get('type')))}</td><td>{html.escape(json.dumps({k: v for k, v in e.items() if k not in ('t', 'type')}, ensure_ascii=False))}</td></tr>"
        for e in sorted(s["events"], key=lambda e: e.get("t", 0))
    )
    return (
        "<meta charset='utf-8'><style>body{font-family:system-ui,'Microsoft JhengHei',sans-serif;margin:16px}table{border-collapse:collapse;font-size:13px}td,th{border:1px solid #ccc;padding:4px 6px}</style>"
        f"<p><a href='/stats'>← 全部</a></p><h2>測試 {html.escape(session)}</h2>"
        f"<pre>{html.escape(json.dumps(r, ensure_ascii=False, indent=2))}</pre>"
        f"<h3>事件</h3><table><tr><th>秒</th><th>事件</th><th>內容</th></tr>{events}</table>"
    )


if __name__ == "__main__":
    import uvicorn

    use_tls = os.environ.get("DEPTH_NO_TLS") != "1" and (CERT_DIR / "cert.pem").exists()
    if use_tls:
        print(f"HTTPS：https://0.0.0.0:{PORT}/（憑證 {CERT_DIR}）", flush=True)
        uvicorn.run(app, host="0.0.0.0", port=PORT, ssl_certfile=str(CERT_DIR / "cert.pem"), ssl_keyfile=str(CERT_DIR / "key.pem"))
    else:
        print(f"HTTP：http://0.0.0.0:{PORT}/", flush=True)
        uvicorn.run(app, host="0.0.0.0", port=PORT)
