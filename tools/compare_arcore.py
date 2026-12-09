"""Web SLAM vs ARCore：同一段畫面，逐格比較放置點在畫面上的位置。

用法：
  python tools/compare_arcore.py test-videos/arcore/<名稱> test-videos/results/<名稱>-ours.json

做法：
  1. 我們的放置：量測紀錄第一筆有控制點的格（放置那一格）與放置點像素 p0。
  2. ARCore 的標準答案：同一格，沿 p0 的射線打到 ARCore 的平面（那一格附近的平面交點＋法向量）→ 世界座標錨點 A。
  3. 之後每一格：A 用 ARCore 姿態投影回畫面 = 標準答案；和我們畫出來的放置點比較像素差。
  錨點在畫面外也有答案（ARCore 一直知道它在哪），所以可以分開看「看得到時」與「轉走時」的偏移。
"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from arcore_to_test import mat, project  # noqa: E402


def main():
    rec = Path(sys.argv[1])
    track = json.loads((rec / "track.json").read_text(encoding="utf-8"))
    data = json.loads(Path(sys.argv[2]).read_text(encoding="utf-8"))
    rows = data["rows"] if isinstance(data, dict) else data
    rows = [{"vt": r[0], "ok": bool(r[1]), "pts": r[3]} if isinstance(r, list) else r for r in rows]
    fps = track["fps"]
    frames = track["frames"]
    W, H = track["W"], track["H"]

    def frame_of(vt):
        k = int(round(vt * fps - 0.5))
        return k, (frames[k] if 0 <= k < len(frames) else None)

    r0 = next(r for r in rows if r["ok"] and r["pts"])
    k0, f0 = frame_of(r0["vt"])
    p0 = np.array(r0["pts"][0][:2], dtype=float)

    # 放置那一格附近（前後 15 格內）最近的 ARCore 平面交點
    hit = None
    for dk in range(0, 16):
        for k in (k0 - dk, k0 + dk):
            if 0 <= k < len(frames) and frames[k] and frames[k]["hit"]:
                hit = mat(frames[k]["hit"])
                break
        if hit is not None:
            break
    if hit is None:
        sys.exit("放置那一格附近 ARCore 沒有平面交點")
    plane_p = hit[:3, 3]
    plane_n = hit[:3, 1]  # 交點姿態的 y 軸 = 平面法向量

    # p0 的射線（ARCore 第 k0 格的相機）∩ 平面 → 錨點 A
    M = mat(f0["view"])
    P = mat(f0["proj"])
    ndc = np.array([p0[0] / W * 2 - 1, 1 - p0[1] / H * 2])
    d_cam = np.array([(ndc[0] - P[0, 2]) / P[0, 0], (ndc[1] - P[1, 2]) / P[1, 1], -1.0])
    d = M[:3, :3] @ d_cam
    o = M[:3, 3]
    t = np.dot(plane_p - o, plane_n) / np.dot(d, plane_n)
    A = o + t * d
    print(f"放置：第 {k0} 格、像素 ({p0[0]:.0f}, {p0[1]:.0f})，ARCore 錨點距相機 {np.linalg.norm(A - o):.2f} m")

    res = []
    for r in rows:
        k, f = frame_of(r["vt"])
        if not f or f.get("missing") or f.get("emulated") or k < k0:
            continue
        truth = project(A, f)
        if truth is None:
            continue
        visible = bool(0 <= truth[0] <= W and 0 <= truth[1] <= H)
        cam = mat(f["view"])[:3, 3]
        item = {"k": k, "vt": r["vt"], "visible": visible, "dist": float(np.linalg.norm(A - cam)), "lost": not r["ok"]}
        if r["ok"] and r["pts"]:
            ours = np.array(r["pts"][0][:2], dtype=float)
            item["err"] = float(np.linalg.norm(ours - truth))
            item["dx"], item["dy"] = (ours - truth).tolist()
        res.append(item)

    def stats(xs):
        e = np.array([x["err"] for x in xs if "err" in x])
        if not len(e):
            return "（無資料）"
        return f"中位數 {np.median(e):.1f}px（{np.median(e) / W * 100:.1f}% 寬）、90% {np.percentile(e, 90):.1f}px、n={len(e)}"

    vis = [x for x in res if x["visible"]]
    print(f"格數 {len(res)}，我們追蹤遺失 {sum(x['lost'] for x in res)} 格")
    print("錨點在畫面內：", stats(vis))
    print("錨點在畫面外：", stats([x for x in res if not x["visible"]]))
    # 前後移動：ARCore 量到的相機距錨點距離變化快的格
    dd = []
    for a, b in zip(vis, vis[1:]):
        if b["k"] == a["k"] + 1 and "err" in b:
            dd.append((abs(b["dist"] - a["dist"]) * fps / max(a["dist"], 1e-3), b))
    if len(dd) > 10:
        th = np.percentile([x[0] for x in dd], 75)
        print("畫面內、前後移動快（前 25%）：", stats([b for v, b in dd if v >= th]))
        print("畫面內、其他：", stats([b for v, b in dd if v < th]))
    by = {}
    for x in vis:
        if "err" in x:
            by.setdefault(int(x["vt"]), []).append(x)
    for s in sorted(by):
        xs = by[s]
        print(f"{s:3d}s n={len(xs):2d} 偏移 {np.median([x['err'] for x in xs]):6.1f}px  dx={np.median([x['dx'] for x in xs]):6.1f} dy={np.median([x['dy'] for x in xs]):6.1f}  距離 {np.median([x['dist'] for x in xs]):.2f}m")
    out = Path(sys.argv[2]).with_name(Path(sys.argv[2]).stem + "_vs_arcore.json")
    out.write_text(json.dumps(res), encoding="utf-8")
    write_video(rec, rows, A, frames, fps, W, H, k0, Path(sys.argv[2]).with_name(Path(sys.argv[2]).stem + "_vs_arcore.mp4"))


def write_video(rec, rows, A, frames, fps, W, H, k0, out):
    """同一段畫面上疊兩個放置點：綠 = ARCore（標準答案）、紅 = Web SLAM，連線長度就是偏移。"""
    import subprocess

    import cv2

    ours = {}
    for r in rows:
        k = int(round(r["vt"] * fps - 0.5))
        ours[k] = r
    cap = cv2.VideoCapture(str(rec / "video.mp4"))
    tmp = out.with_suffix(".raw.mp4")
    vw = cv2.VideoWriter(str(tmp), cv2.VideoWriter_fourcc(*"mp4v"), fps, (W, H))
    k = 0
    while True:
        ok, img = cap.read()
        if not ok:
            break
        f = frames[k] if k < len(frames) else None
        if k >= k0 and f:
            t = project(A, f)
            r = ours.get(k)
            o = np.array(r["pts"][0][:2], dtype=float) if r and r["ok"] and r["pts"] else None
            if t is not None and o is not None:
                cv2.line(img, (int(t[0]), int(t[1])), (int(o[0]), int(o[1])), (255, 255, 255), 1)
            if t is not None:
                cv2.circle(img, (int(t[0]), int(t[1])), 10, (80, 220, 80), 3)
            if o is not None:
                cv2.circle(img, (int(o[0]), int(o[1])), 10, (60, 60, 240), 3)
            label = f"{k}  ARCore=green  WebSLAM=red"
            if t is not None and o is not None:
                label += f"  {np.linalg.norm(o - t):.0f}px"
            elif r and not r["ok"]:
                label += "  WebSLAM lost"
            cv2.putText(img, label, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3)
            cv2.putText(img, label, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
        vw.write(img)
        k += 1
    vw.release()
    subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-i", str(tmp), "-c:v", "libx264", "-pix_fmt", "yuv420p", str(out)], check=True)
    tmp.unlink()
    print("對照影片：", out)


if __name__ == "__main__":
    main()
