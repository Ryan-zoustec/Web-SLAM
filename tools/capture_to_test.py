"""感測器錄影（capture.html）→ Web SLAM 測試影片＋感測器紀錄。

用法：
  python tools/capture_to_test.py test-videos/arcore/<名稱>

輸入（資料夾內）：video.mp4 或 video.webm、capture.json（姿態 ori、動作 mot、畫面時間 frames、錄影開始 startT）
輸出：
  test.mp4    30 fps、每格一張、全關鍵格
  track.json  每一格的手機姿態四元數 q（裝置 → 地球）與重力「上」up（裝置座標），焦距 fnorm、時間差 offsetMs
並印出逐格跑 Web SLAM 的網址。

自動估計：
  時間差：影像移動速度（光流中位數）和陀螺儀轉速做互相關。
  焦距：轉動明顯的相鄰格，影像的轉動角（單應性）要等於陀螺儀量到的轉動角。
"""
import json
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np

FPS = 30
DEG = np.pi / 180


def rot_ori(alpha, beta, gamma):
    """W3C deviceorientation：R = Rz(α)·Rx(β)·Ry(γ)（裝置 → 地球；與 sensors.js 的 Euler 'ZXY' 相同）。"""
    a, b, g = alpha * DEG, beta * DEG, gamma * DEG
    Rz = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
    Rx = np.array([[1, 0, 0], [0, np.cos(b), -np.sin(b)], [0, np.sin(b), np.cos(b)]])
    Ry = np.array([[np.cos(g), 0, np.sin(g)], [0, 1, 0], [-np.sin(g), 0, np.cos(g)]])
    return Rz @ Rx @ Ry


def quat(R):
    t = np.trace(R)
    if t > 0:
        s = np.sqrt(t + 1.0) * 2
        return np.array([(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s])
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = np.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2
    q = np.zeros(4)
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    q[3] = (R[k, j] - R[j, k]) / s
    return q


def slerp(q0, q1, t):
    d = float(np.dot(q0, q1))
    if d < 0:
        q1, d = -q1, -d
    if d > 0.9995:
        q = q0 + t * (q1 - q0)
        return q / np.linalg.norm(q)
    th = np.arccos(d)
    return (np.sin((1 - t) * th) * q0 + np.sin(t * th) * q1) / np.sin(th)


def qrot(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def main():
    d = Path(sys.argv[1])
    cap = json.loads((d / "capture.json").read_text(encoding="utf-8"))
    src = d / "video.mp4" if (d / "video.mp4").exists() else d / "video.webm"
    out = d / "test.mp4"
    subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-i", str(src), "-an", "-vf", f"setpts=PTS-STARTPTS,fps={FPS}",
                    "-c:v", "libx264", "-crf", "16", "-g", "1", "-pix_fmt", "yuv420p", str(out)], check=True)
    vc = cv2.VideoCapture(str(out))
    grays = []
    while True:
        ok, f = vc.read()
        if not ok:
            break
        grays.append(cv2.cvtColor(cv2.resize(f, (f.shape[1] // 2, f.shape[0] // 2)), cv2.COLOR_BGR2GRAY))
    H2, W2 = grays[0].shape
    W, H = W2 * 2, H2 * 2
    n = len(grays)
    print(f"{n} 格（{n / FPS:.1f} s），{W}x{H}；姿態 {len(cap['ori'])} 筆、動作 {len(cap['mot'])} 筆")

    ori = np.array(cap["ori"], dtype=float)  # [t, α, β, γ]
    qs = np.array([quat(rot_ori(a, b, g)) for _, a, b, g in ori])
    for i in range(1, len(qs)):
        if np.dot(qs[i], qs[i - 1]) < 0:
            qs[i] = -qs[i]
    t0 = cap["startT"]

    def q_at(T):
        i = np.searchsorted(ori[:, 0], T)
        if i <= 0:
            return qs[0]
        if i >= len(ori):
            return qs[-1]
        a, b = ori[i - 1, 0], ori[i, 0]
        return slerp(qs[i - 1], qs[i], (T - a) / max(b - a, 1e-6))

    # 相鄰格：光流與單應性
    flows, Hs = [], []
    for a, b in zip(grays, grays[1:]):
        pa = cv2.goodFeaturesToTrack(a, 400, 0.01, 6)
        fl, Hm = 0.0, None
        if pa is not None and len(pa) >= 20:
            pb, st, _ = cv2.calcOpticalFlowPyrLK(a, b, pa, None, winSize=(21, 21), maxLevel=4)
            g = st.ravel() == 1
            if g.sum() >= 20:
                fl = float(np.median(np.linalg.norm((pb - pa)[g].reshape(-1, 2), axis=1)))
                Hm, inl = cv2.findHomography(pa[g] * 2, pb[g] * 2, cv2.RANSAC, 2.0)
                if inl is None or inl.sum() < 20:
                    Hm = None
        flows.append(fl)
        Hs.append(Hm)
    flows = np.array(flows)

    # 時間差：陀螺儀轉速（姿態差分）vs 影像移動速度，互相關
    def gyro_speed(offset):
        sp = []
        for k in range(n - 1):
            T1 = t0 + offset + k * 1000 / FPS
            T2 = T1 + 1000 / FPS
            q1, q2 = q_at(T1), q_at(T2)
            sp.append(2 * np.arccos(min(1.0, abs(float(np.dot(q1, q2))))))
        return np.array(sp)

    best = (-2, 0)
    for off in range(-300, 301, 10):
        g = gyro_speed(off)
        if g.std() < 1e-9 or flows.std() < 1e-9:
            continue
        c = float(np.corrcoef(g, flows)[0, 1])
        best = max(best, (c, off))
    offset = best[1]
    print(f"影片與感測器時間差 {offset} ms（相關係數 {best[0]:.2f}）")

    # 焦距：影像轉動角 = 陀螺儀轉動角
    gs = gyro_speed(offset)
    pairs = [(Hs[k], gs[k]) for k in range(n - 1) if Hs[k] is not None and gs[k] > 1.0 * DEG]
    longside = max(W, H)
    best_f = None
    if len(pairs) >= 20:
        cands = np.linspace(0.45, 1.4, 191) * longside
        scores = []
        for fv in cands:
            K = np.array([[fv, 0, W / 2], [0, fv, H / 2], [0, 0, 1.0]])
            Ki = np.linalg.inv(K)
            r = []
            for Hm, ga in pairs:
                M = Ki @ Hm @ K
                M /= np.cbrt(np.linalg.det(M))
                U, _, Vt = np.linalg.svd(M)
                R = U @ Vt
                ia = np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))
                r.append(abs(np.log(max(ia, 1e-6) / ga)))
            scores.append(np.median(r))
        best_f = float(cands[int(np.argmin(scores))])
        print(f"焦距 {best_f:.0f}px（÷長邊 {best_f / longside:.3f}，長邊視角 {np.degrees(2 * np.arctan(longside / 2 / best_f)):.1f}°），用了 {len(pairs)} 組")
    elif cap.get("focal"):
        print("轉動不夠，焦距改用裝置上存的校正值")
    fnorm = best_f / longside if best_f else 0.75

    frames = []
    for k in range(n):
        q = q_at(t0 + offset + k * 1000 / FPS)
        up = qrot(q).T @ np.array([0.0, 0.0, 1.0])  # 地球「上」在裝置座標
        frames.append({"q": [float(v) for v in q], "up": [float(v) for v in up]})
    track = {"fps": FPS, "W": W, "H": H, "fnorm": fnorm, "offsetMs": offset, "frames": frames, "source": "capture"}
    (d / "track.json").write_text(json.dumps(track), encoding="utf-8")
    rel = d.as_posix()
    rel = rel[rel.index("test-videos"):] if "test-videos" in rel else rel
    print(f"http://localhost:8080/?video={rel}/test.mp4&track={rel}/track.json&fnorm={fnorm:.4f}"
          f"&step&depth=off&save=http://localhost:8766&measure={d.name}&place=3&scan=30")


if __name__ == "__main__":
    main()
