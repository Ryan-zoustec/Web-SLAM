"""從一般相機影片推算「陀螺儀」資料（沒有感測器紀錄的測試影片用）。

做法：相鄰兩格用光流追特徵點 → RANSAC 單應性 H。純轉動時 H = K·R·K⁻¹，
  1. 焦距：在轉動量大的格上找使 K⁻¹·H·K 最接近純旋轉的焦距（奇異值最接近 1）。
  2. 每一格的相對旋轉 R = 正交化(K⁻¹·H·K)，累積成相機姿態四元數。
  3. 重力：假設第一格大約 45° 朝下看（手機正拿），隨姿態轉到每一格。
有平移的段落 H 不是純旋轉，推出來的轉動量會有一點誤差（真正的陀螺儀沒有這個問題）。

用法：
  python tools/video_gyro.py 影片.mp4 test-videos/<名稱>
輸出（資料夾內）：video.mp4（30 fps、每格一張、全關鍵格）、track.json（和 ARCore 錄製同格式的 q / up，以及 fnorm）
"""
import json
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np

FPS = 30
S = np.diag([1.0, -1.0, -1.0])  # OpenCV 相機（y 下、z 前）↔ 裝置／GL（y 上、z 朝使用者）


def quat_from_rot(R):
    t = np.trace(R)
    if t > 0:
        s = np.sqrt(t + 1.0) * 2
        return [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s]
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = np.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2
    q = [0.0, 0.0, 0.0, (R[k, j] - R[j, k]) / s]
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    return q


def nearest_rotation(M):
    U, _, Vt = np.linalg.svd(M)
    R = U @ Vt
    if np.linalg.det(R) < 0:
        U[:, -1] *= -1
        R = U @ Vt
    return R


def main():
    src, out = sys.argv[1], Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    video = out / "video.mp4"
    # 每一格一張、時間戳 k/30、全關鍵格（逐格跳轉精準）
    subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-i", src, "-an", "-vf", f"setpts=N/{FPS}/TB", "-r", str(FPS),
                    "-c:v", "libx264", "-crf", "16", "-g", "1", "-pix_fmt", "yuv420p", str(video)], check=True)
    cap = cv2.VideoCapture(str(video))
    grays = []
    while True:
        ok, f = cap.read()
        if not ok:
            break
        grays.append(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY))
    h, w = grays[0].shape
    print(f"{len(grays)} 格，{w}x{h}")

    # 相鄰格的單應性
    Hs = []
    for a, b in zip(grays, grays[1:]):
        pa = cv2.goodFeaturesToTrack(a, 600, 0.01, 8)
        Hm = None
        if pa is not None and len(pa) >= 30:
            pb, st, _ = cv2.calcOpticalFlowPyrLK(a, b, pa, None, winSize=(21, 21), maxLevel=4)
            good = st.ravel() == 1
            if good.sum() >= 30:
                Hm, inl = cv2.findHomography(pa[good], pb[good], cv2.RANSAC, 2.0)
                if inl is None or inl.sum() < 25:
                    Hm = None
        Hs.append(Hm)

    cx, cy = w / 2, h / 2
    longside = max(w, h)

    def K(f):
        return np.array([[f, 0, cx], [0, f, cy], [0, 0, 1.0]])

    def rot_err(Hm, f):
        Kf = K(f)
        M = np.linalg.inv(Kf) @ Hm @ Kf
        M /= np.cbrt(np.linalg.det(M))
        sv = np.linalg.svd(M, compute_uv=False)
        return float(np.sum((sv - 1) ** 2))

    # 焦距：用轉動量大的格（影像位移大）估
    moving = [Hm for Hm in Hs if Hm is not None and np.hypot(Hm[0, 2], Hm[1, 2]) > 0.02 * longside]
    cands = np.linspace(0.45, 1.3, 86) * longside
    errs = [np.median([rot_err(Hm, f) for Hm in moving]) for f in cands]
    f = float(cands[int(np.argmin(errs))])
    print(f"估計焦距 {f:.0f}px（÷長邊 = {f / longside:.3f}，長邊視角 {np.degrees(2 * np.arctan(longside / 2 / f)):.1f}°），用了 {len(moving)} 組")

    # 用「回到看過的地方」修正焦距：直接比對兩張相隔很久但畫面相同的格，正確的焦距會讓累積的轉動回到一致
    sift = cv2.SIFT_create(1200)
    bf = cv2.BFMatcher()
    small = [cv2.resize(g, (w // 2, h // 2)) for g in grays]
    feats = {}

    def feat(k):
        if k not in feats:
            feats[k] = sift.detectAndCompute(small[k], None)
        return feats[k]

    loops = []
    for a in range(0, len(grays), 30):
        ka, da = feat(a)
        if da is None:
            continue
        for b in range(a + 150, len(grays), 6):
            kb, db = feat(b)
            if db is None:
                continue
            ms = [m for m, n2 in (x for x in bf.knnMatch(da, db, k=2) if len(x) == 2) if m.distance < 0.75 * n2.distance]
            if len(ms) < 60:
                continue
            Hab, inl = cv2.findHomography(np.float32([ka[m.queryIdx].pt for m in ms]) * 2, np.float32([kb[m.trainIdx].pt for m in ms]) * 2, cv2.RANSAC, 3.0)
            if Hab is not None and inl.sum() >= 120:
                loops.append((a, b, Hab))
    print(f"找到 {len(loops)} 組「回到看過的畫面」")

    def integrate(fv):
        Kv = K(fv)
        Ki = np.linalg.inv(Kv)
        Rs = [np.eye(3)]
        for Hm in Hs:
            Rw_ = Rs[-1]
            if Hm is not None:
                M = Ki @ Hm @ Kv
                Rs.append(Rw_ @ nearest_rotation(M / np.cbrt(np.linalg.det(M))).T)
            else:
                Rs.append(Rw_)
        return Rs

    def loop_err(fv):
        Rs = integrate(fv)
        Kv = K(fv)
        Ki = np.linalg.inv(Kv)
        e = []
        for a, b, Hab in loops:
            M = Ki @ Hab @ Kv
            Rd = nearest_rotation(M / np.cbrt(np.linalg.det(M)))  # 直接比對：a → b
            Ri = (Rs[a].T @ Rs[b]).T  # 累積：a → b
            D = Rd @ Ri.T
            e.append(np.degrees(np.arccos(np.clip((np.trace(D) - 1) / 2, -1, 1))))
        return float(np.median(e)) if e else 0.0

    if loops:
        cands2 = np.linspace(0.45, 1.3, 171) * longside
        errs2 = [loop_err(fv) for fv in cands2]
        f2 = float(cands2[int(np.argmin(errs2))])
        # 參考用：閉環誤差對焦距不敏感（主要誤差來自模糊格），焦距仍以純旋轉一致性估計為準
        print(f"（參考）閉環誤差最小的焦距 {f2:.0f}px；採用 {f:.0f}px")

    # 閉環修正：逐一套用「回到看過的畫面」的約束，把累積誤差分攤到 a～b 之間（世界座標左乘），b 之後整段跟著修
    Rs = integrate(f)
    if loops:
        Kv = K(f)
        Ki = np.linalg.inv(Kv)
        before = loop_err(f)
        for a, b, Hab in sorted(loops, key=lambda x: x[1]):
            M = Ki @ Hab @ Kv
            Rd = nearest_rotation(M / np.cbrt(np.linalg.det(M)))
            Rb_new = Rs[a] @ Rd.T  # 期望：Rs[a]ᵀ·Rs[b] = Rdᵀ
            Ew = Rb_new @ Rs[b].T
            rv, _ = cv2.Rodrigues(Ew)
            for k in range(a + 1, len(Rs)):
                frac = min(1.0, (k - a) / (b - a))
                Ck, _ = cv2.Rodrigues(rv * frac)
                Rs[k] = Ck @ Rs[k]
        e = []
        for a, b, Hab in loops:
            M = Ki @ Hab @ Kv
            Rd = nearest_rotation(M / np.cbrt(np.linalg.det(M)))
            D = Rd @ (Rs[a].T @ Rs[b])
            e.append(np.degrees(np.arccos(np.clip((np.trace(D) - 1) / 2, -1, 1))))
        print(f"閉環修正後誤差：{before:.1f}° → {np.median(e):.1f}°（中位數）")

    Kf = K(f)
    Kinv = np.linalg.inv(Kf)
    # 姿態：Rw_k（相機 → 世界，OpenCV 相機座標）；x_k ~ K·R_k←k-1·K⁻¹·x_k-1
    Rw = np.eye(3)
    frames = []
    # 第一格：假設往下看 45°（手機正拿）。世界「上」在第一格相機（OpenCV）座標 = (0, -cos45, -sin45)…取裝置座標再換
    up_dev0 = np.array([0.0, 1.0, 1.0]) / np.sqrt(2)  # 裝置座標：畫面上方＋朝使用者
    up_world = Rw @ (S @ up_dev0)  # 存成 OpenCV 世界
    for k in range(len(grays)):
        Rw = Rs[k]
        R_dev = S @ Rw @ S  # 裝置座標的姿態（裝置 → 世界）
        up_dev = S @ (Rw.T @ up_world)
        frames.append({"q": [float(v) for v in quat_from_rot(R_dev)], "up": [float(v) for v in up_dev / np.linalg.norm(up_dev)]})
    track = {"fps": FPS, "W": w, "H": h, "fnorm": f / longside, "frames": frames, "source": "video-homography"}
    (out / "track.json").write_text(json.dumps(track), encoding="utf-8")
    missing = sum(1 for Hm in Hs if Hm is None)
    print(f"推不出轉動的格：{missing}")
    rel = out.as_posix()
    rel = rel[rel.index("test-videos"):] if "test-videos" in rel else rel
    print(f"http://localhost:8080/?video={rel}/video.mp4&track={rel}/track.json&fnorm={f / longside:.4f}"
          f"&step&depth=off&save=http://localhost:8766&measure=NAME&place=SECONDS&scan=30")


if __name__ == "__main__":
    main()
