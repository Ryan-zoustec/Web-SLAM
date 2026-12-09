"""模型偏移量測：程式畫出的放置點 vs 影片裡的真實位置。

用法：
  python tools/measure_drift.py 影片.mp4 量測.json [輸出.html]

量測.json 是測試頁裡 __slamDebug.measure.rows 的內容（每一幀：影片時間 vt、這一幀的 SLAM 姿態
投影到原始影片像素的控制點 pts、相機到放置點距離 dist）。

真實位置：放置當下那一幀當參考，之後每一幀用 SIFT 特徵比對參考幀、只取放置區域（桌面）上的特徵，
RANSAC 算平面單應性，把參考幀的控制點映到這一幀。放置點本身就在這個平面上，所以這是它在影片裡的真實位置。
差值 = 模型偏移（像素，以及佔畫面寬度的百分比）。參考區域不在畫面內或比對不到的幀不計。
"""
import json
import sys

import cv2
import numpy as np

SCALE = 0.5  # 影像縮小一半做比對（速度），座標換算回原始像素
MIN_INLIERS = 25


def load_frames(path):
    cap = cv2.VideoCapture(path)
    fps = cap.get(cv2.CAP_PROP_FPS) or 30
    frames, times = [], []
    while True:
        ok, f = cap.read()
        if not ok:
            break
        times.append(cap.get(cv2.CAP_PROP_POS_MSEC) / 1000)
        g = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
        frames.append(cv2.resize(g, None, fx=SCALE, fy=SCALE, interpolation=cv2.INTER_AREA))
    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    return frames, np.array(times), fps, w


def nearest(times, vt):
    return int(np.argmin(np.abs(times - vt)))


def main():
    video, rows_path = sys.argv[1], sys.argv[2]
    out = sys.argv[3] if len(sys.argv) > 3 else rows_path.rsplit('.', 1)[0] + '_drift.html'
    rows = json.load(open(rows_path, encoding='utf-8'))
    # 也接受精簡格式：[[vt, ok, dist, pts], ...]，或瀏覽器工具輸出的 [{type, text}] 包裝
    if isinstance(rows, dict) and 'rows' in rows:
        rows = rows['rows']
    if rows and isinstance(rows[0], dict) and 'text' in rows[0]:
        rows = json.loads(rows[0]['text'])
        if isinstance(rows, str):
            rows = json.loads(rows)
    if isinstance(rows, dict) and 'rows' in rows:
        rows = rows['rows']
    if rows and isinstance(rows[0], list):
        rows = [{'vt': r[0], 'ok': bool(r[1]), 'dist': r[2], 'pts': r[3]} for r in rows]
    frames, times, fps, vw = load_frames(video)

    ref_row = next(r for r in rows if r['ok'] and r['pts'])
    ref_i = nearest(times, ref_row['vt'])
    ref_pts = np.array([[p[0], p[1]] for p in ref_row['pts']], np.float32) * SCALE
    ref = frames[ref_i]

    # 參考區域：控制點外框往外擴 40%（只取桌面上、放置點附近的特徵）
    hull = cv2.convexHull(ref_pts.astype(np.float32))
    c = ref_pts.mean(0)
    grown = ((hull.reshape(-1, 2) - c) * 1.4 + c).astype(np.int32)
    mask = np.zeros_like(ref)
    cv2.fillPoly(mask, [grown], 255)
    sift = cv2.SIFT_create(nfeatures=1500)
    kr, dr = sift.detectAndCompute(ref, mask)
    matcher = cv2.BFMatcher(cv2.NORM_L2)
    print(f'參考幀 {ref_i}（{times[ref_i]:.2f}s），參考區域特徵 {len(kr)} 個')

    res = []
    for r in rows:
        i = nearest(times, r['vt'])
        item = {'vt': r['vt'], 'ok': r['ok'], 'dist': r.get('dist'), 'err': None, 'errC': None, 'inl': 0}
        if r['ok'] and r['pts'] and i >= ref_i:
            kf, df = sift.detectAndCompute(frames[i], None)
            if df is not None and len(kf) >= 8:
                ms = matcher.knnMatch(dr, df, k=2)
                good = [m for m, n in (x for x in ms if len(x) == 2) if m.distance < 0.75 * n.distance]
                if len(good) >= MIN_INLIERS:
                    src = np.float32([kr[m.queryIdx].pt for m in good])
                    dst = np.float32([kf[m.trainIdx].pt for m in good])
                    H, inl = cv2.findHomography(src, dst, cv2.RANSAC, 3.0)
                    n_inl = int(inl.sum()) if inl is not None else 0
                    if H is not None and n_inl >= MIN_INLIERS:
                        truth = cv2.perspectiveTransform(ref_pts.reshape(-1, 1, 2), H).reshape(-1, 2) / SCALE
                        app = np.array([[p[0], p[1]] for p in r['pts']], np.float32)
                        d = np.linalg.norm(app - truth, axis=1)
                        item.update(err=float(d.mean()), errC=float(d[0]), inl=n_inl,
                                    dx=float((app - truth)[0][0]), dy=float((app - truth)[0][1]))
        res.append(item)

    valid = [x for x in res if x['err'] is not None]
    tracked = [x for x in res if x['ok']]
    e = np.array([x['err'] for x in valid]) if valid else np.array([np.nan])
    pct = e / vw * 100
    summary = {
        'frames': len(res),
        'tracked_pct': round(100 * len(tracked) / max(1, len(res)), 1),
        'measured_frames': len(valid),
        'err_px_median': round(float(np.nanmedian(e)), 1),
        'err_px_p90': round(float(np.nanpercentile(e, 90)), 1),
        'err_pct_width_median': round(float(np.nanmedian(pct)), 2),
        'err_pct_width_p90': round(float(np.nanpercentile(pct, 90)), 2),
    }
    # 前後移動時的誤差：相機到放置點的距離變化率大的幀 vs 小的幀
    dd = []
    for a, b in zip(valid, valid[1:]):
        if a['dist'] and b['dist'] and b['vt'] > a['vt']:
            dd.append((abs(np.log(b['dist'] / a['dist'])) / (b['vt'] - a['vt']), b['err']))
    if len(dd) >= 10:
        dd = np.array(dd)
        k = np.median(dd[:, 0])
        summary['err_px_when_moving_in_out'] = round(float(np.median(dd[dd[:, 0] > k * 2, 1])) if (dd[:, 0] > k * 2).any() else float('nan'), 1)
        summary['err_px_otherwise'] = round(float(np.median(dd[dd[:, 0] <= k * 2, 1])), 1)
    print(json.dumps(summary, ensure_ascii=False, indent=1))
    by = {}
    for x in valid:
        by.setdefault(int(x['vt']), []).append(x)
    for sec in sorted(by):
        xs = by[sec]
        print(f"{sec:3d}s  n={len(xs):2d}  偏移 {np.median([x['err'] for x in xs]):6.1f}px  "
              f"中心 dx={np.median([x['dx'] for x in xs]):6.1f} dy={np.median([x['dy'] for x in xs]):6.1f}")
    write_html(out, res, summary, vw)
    print('報告：', out)


def write_html(out, res, summary, vw):
    W, H = 900, 260
    t0 = min(x['vt'] for x in res)
    t1 = max(x['vt'] for x in res)
    sx = lambda t: 40 + (t - t0) / max(1e-6, t1 - t0) * (W - 60)
    emax = max([x['err'] for x in res if x['err'] is not None] + [50])
    sy = lambda v: H - 30 - v / emax * (H - 50)
    pts = ' '.join(f"{sx(x['vt']):.1f},{sy(x['err']):.1f}" for x in res if x['err'] is not None)
    ds = [x['dist'] for x in res if x['dist']]
    dmax = max(ds + [1e-6])
    dpts = ' '.join(f"{sx(x['vt']):.1f},{H - 30 - x['dist'] / dmax * (H - 50):.1f}" for x in res if x['dist'])
    lost = ''.join(f'<rect x="{sx(x["vt"]):.1f}" y="10" width="3" height="{H - 40}" fill="#f2b8b5"/>' for x in res if not x['ok'])
    grid = ''.join(f'<line x1="40" x2="{W - 20}" y1="{sy(v):.1f}" y2="{sy(v):.1f}" stroke="#ddd"/><text x="4" y="{sy(v) + 4:.1f}" font-size="11">{v:.0f}px</text>'
                   for v in np.linspace(0, emax, 5))
    ticks = ''.join(f'<text x="{sx(t):.1f}" y="{H - 10}" font-size="11" text-anchor="middle">{t:.0f}s</text>'
                    for t in np.arange(np.ceil(t0), t1 + 0.01, 2))
    rows = ''.join(f'<tr><td>{k}</td><td>{v}</td></tr>' for k, v in summary.items())
    html = f"""<!doctype html><meta charset="utf-8"><title>模型偏移量測</title>
<body style="font-family:system-ui,sans-serif;margin:24px;color:#222">
<h2>模型偏移量測</h2>
<p>藍線：放置點（模型控制點平均）在畫面上的偏移（像素，影片寬 {vw}px）。灰線：相機到放置點的距離（相對值，SLAM 單位）。紅色：追蹤遺失的幀。</p>
<svg width="{W}" height="{H}" style="background:#fafafa;border:1px solid #ddd">{grid}{lost}
<polyline points="{dpts}" fill="none" stroke="#999" stroke-width="1.5" stroke-dasharray="4 3"/>
<polyline points="{pts}" fill="none" stroke="#1f6feb" stroke-width="1.8"/>{ticks}</svg>
<table style="margin-top:16px;border-collapse:collapse" border="1" cellpadding="6">{rows}</table></body>"""
    open(out, 'w', encoding='utf-8').write(html)


if __name__ == '__main__':
    main()
