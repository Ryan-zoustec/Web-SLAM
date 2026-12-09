"""ARCore 錄製（record.html 上傳到 test-videos/arcore/<名稱>/）→ Web SLAM 測試影片＋姿態紀錄。

用法：
  python tools/arcore_to_test.py test-videos/arcore/<名稱>

產生（同一個資料夾）：
  video.mp4   每一格一張、30 fps、全關鍵格（逐格跳轉精準）
  track.json  每一格的 ARCore 相機姿態、投影矩陣、平面交點；以及給 Web SLAM 用的感測器資料（姿態四元數、重力）
  check.mp4   檢查用：把某一格的平面交點用 ARCore 姿態投影到每一格（點應該一直黏在同一個位置上）
並印出給 Web SLAM 逐格跑的網址。
"""
import json
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np

FPS = 30


def mat(m):
    """WebXR 的 16 個數（column-major）→ 4x4 numpy 矩陣。"""
    return np.array(m, dtype=np.float64).reshape(4, 4).T


def quat_from_rot(R):
    """旋轉矩陣 → 四元數 [x, y, z, w]。"""
    t = np.trace(R)
    if t > 0:
        s = np.sqrt(t + 1.0) * 2
        w, x, y, z = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w, x, y, z = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w, x, y, z = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w, x, y, z = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    return [float(x), float(y), float(z), float(w)]


def project(P_world, row):
    """世界點 → 這一格影像像素（OpenGL 相機：-z 朝前）。看不到（在相機後方）回傳 None。"""
    M = mat(row["view"])
    Pc = np.linalg.inv(M) @ np.append(P_world, 1.0)
    if Pc[2] >= -1e-6:
        return None
    clip = mat(row["proj"]) @ Pc
    ndc = clip[:2] / clip[3]
    return np.array([(ndc[0] + 1) / 2 * row["W"], (1 - ndc[1]) / 2 * row["H"]])


def main():
    d = Path(sys.argv[1])
    rows = {}
    for line in (d / "log.jsonl").read_text(encoding="utf-8").splitlines():
        r = json.loads(line)
        rows[r["i"]] = r
    n = max(rows) + 1
    frames_dir = d / "frames"
    missing = [i for i in range(n) if i not in rows or not (frames_dir / f"{i:06d}.jpg").exists()]
    print(f"{n} 格，缺 {len(missing)} 格{'（用前一格補上，比較時略過）' if missing else ''}")

    # 缺的格用前一格補（保持「影片第 k 格 = 紀錄第 k 筆」）
    seq = d / "seq"
    seq.mkdir(exist_ok=True)
    last = None
    for i in range(n):
        src = frames_dir / f"{i:06d}.jpg"
        if src.exists():
            last = src
        if last is None:
            continue
        dst = seq / f"{i:06d}.jpg"
        if not dst.exists():
            dst.write_bytes(last.read_bytes())
    first = min(i for i in range(n) if (seq / f"{i:06d}.jpg").exists())

    r0 = rows[min(rows)]
    W, H = r0["W"], r0["H"]
    vpw, vph = r0["vp"]
    if abs(W / H - vpw / vph) > 0.01:
        print(f"警告：相機畫面比例 {W}x{H} 和畫面 {vpw}x{vph} 不同，內參換算可能不準")

    # 焦距：投影矩陣 [1][1] = 2·fy / 高 → fy（像素）= proj[5]·H/2；正規化 = fy / 長邊
    f_norm = float(np.median([r["proj"][5] * r["H"] / 2 / max(r["W"], r["H"]) for r in rows.values()]))

    video = d / "video.mp4"
    subprocess.run(
        ["ffmpeg", "-loglevel", "error", "-y", "-framerate", str(FPS), "-start_number", str(first), "-i", str(seq / "%06d.jpg"),
         "-c:v", "libx264", "-crf", "16", "-g", "1", "-pix_fmt", "yuv420p", str(video)],
        check=True,
    )

    track = {"fps": FPS, "W": W, "H": H, "fnorm": f_norm, "first": first, "frames": []}
    for i in range(first, n):
        r = rows.get(i)
        if not r:
            track["frames"].append(None)
            continue
        R = mat(r["view"])[:3, :3]  # 相機 → 世界（ARCore 世界 y 朝上）
        up_cam = R.T @ np.array([0.0, 1.0, 0.0])  # 重力「上」在相機（裝置）座標
        track["frames"].append({
            "q": quat_from_rot(R),
            "up": [float(v) for v in up_cam],
            "view": r["view"], "proj": r["proj"], "hit": r["hit"], "W": r["W"], "H": r["H"],
            "emulated": r.get("emulated", False), "missing": i in missing,
        })
    (d / "track.json").write_text(json.dumps(track), encoding="utf-8")

    # 檢查影片：取第一個有平面交點的格，把交點投影到之後每一格
    k0 = next((k for k, f in enumerate(track["frames"]) if f and f["hit"]), None)
    if k0 is not None:
        A = mat(track["frames"][k0]["hit"])[:3, 3]
        cap = cv2.VideoCapture(str(video))
        out = cv2.VideoWriter(str(d / "check_raw.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), FPS, (W, H))
        k = 0
        while True:
            ok, img = cap.read()
            if not ok:
                break
            f = track["frames"][k] if k < len(track["frames"]) else None
            if f and k >= k0:
                p = project(A, f)
                if p is not None:
                    cv2.circle(img, (int(p[0]), int(p[1])), 12, (0, 255, 255), 3)
                    cv2.drawMarker(img, (int(p[0]), int(p[1])), (0, 0, 255), cv2.MARKER_CROSS, 18, 2)
            cv2.putText(img, f"{k}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)
            out.write(img)
            k += 1
        out.release()
        subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-i", str(d / "check_raw.mp4"), "-c:v", "libx264", "-pix_fmt", "yuv420p", str(d / "check.mp4")], check=True)
        (d / "check_raw.mp4").unlink()
        print(f"檢查影片：{d / 'check.mp4'}（第 {k0} 格的平面交點應該一直黏在桌面同一個位置）")

    rel = d.as_posix()
    rel = rel[rel.index("test-videos"):] if "test-videos" in rel else rel
    place = round((k0 if k0 is not None else 0) / FPS + 1.0, 2)
    print(f"焦距（正規化）{f_norm:.4f}，畫面 {W}x{H}")
    print("Web SLAM 逐格跑（建議把瀏覽器視窗調成和影片同比例）：")
    print(f"http://localhost:8080/?video={rel}/video.mp4&track={rel}/track.json&fnorm={f_norm:.4f}"
          f"&step&depth=off&save=http://localhost:8766&measure={d.name}-ours&place={place}&scan=30")


if __name__ == "__main__":
    main()
