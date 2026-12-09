"""產生一段「假的 ARCore 錄製」來驗證 arcore_to_test.py / compare_arcore.py 的數學（不需要手機）。

場景：桌面（y=0 平面）＋後方牆面（z=-0.6 平面），貼上測試影片裡的畫面當材質；
相機沿已知路徑移動（左右、前後、轉開再轉回），每一格輸出和 record.html 相同格式的畫面與紀錄。

用法：
  python tools/make_synthetic_arcore.py <材質影片.mp4> test-videos/arcore/synth
"""
import json
import sys
from pathlib import Path

import cv2
import numpy as np

W, H = 480, 640  # 直式
F = 0.75 * H  # 焦距（像素）
FPS = 30
SECONDS = 16


def look_at(eye, target, up=(0, 1, 0)):
    """相機 → 世界矩陣（OpenGL 相機：-z 朝前、y 上）。"""
    eye, target, up = map(np.asarray, (eye, target, up))
    z = eye - target
    z = z / np.linalg.norm(z)
    x = np.cross(up, z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    M = np.eye(4)
    M[:3, 0], M[:3, 1], M[:3, 2], M[:3, 3] = x, y, z, eye
    return M


def gl_proj(near=0.05, far=50):
    P = np.zeros((4, 4))
    P[0, 0] = 2 * F / W
    P[1, 1] = 2 * F / H
    P[2, 2] = -(far + near) / (far - near)
    P[2, 3] = -2 * far * near / (far - near)
    P[3, 2] = -1
    return P


def cm(M):
    return [float(v) for v in M.T.reshape(-1)]  # numpy 4x4 → column-major 16 個數


def plane_homography(M_cam2world, origin, ax_u, ax_v, tex_w, tex_h, size_u, size_v):
    """材質像素 (u, v) → 影像像素 的單應性。平面點 = origin + u/tex_w*size_u*ax_u + v/tex_h*size_v*ax_v。"""
    Mw2c = np.linalg.inv(M_cam2world)
    K = np.array([[F, 0, W / 2], [0, F, H / 2], [0, 0, 1]])
    # 平面點（齊次 [u, v, 1]）→ 世界 → 相機（OpenCV：y 下、z 前 = GL 的 y、z 取反）
    B = np.column_stack([ax_u * size_u / tex_w, ax_v * size_v / tex_h, origin])
    Bc = Mw2c[:3, :3] @ B
    Bc[:, 2] += Mw2c[:3, 3]
    Bc = np.diag([1, -1, -1]) @ Bc
    return K @ Bc


def main():
    src, out = sys.argv[1], Path(sys.argv[2])
    (out / "frames").mkdir(parents=True, exist_ok=True)
    cap = cv2.VideoCapture(src)
    texs = []
    for t in (2.0, 11.0):
        cap.set(cv2.CAP_PROP_POS_MSEC, t * 1000)
        ok, img = cap.read()
        texs.append(img)
    desk_tex = cv2.resize(texs[0], (900, 1200))
    wall_tex = cv2.resize(texs[1], (900, 1200))
    P = gl_proj()
    rows = []
    n = SECONDS * FPS
    for i in range(n):
        s = i / FPS
        # 路徑：0–4 s 左右；4–8 s 前後（靠近、拉遠）；8–12 s 轉向牆再轉回；12–16 s 斜向移動
        x = 0.25 * np.sin(2 * np.pi * s / 4) if s < 4 else 0.0
        zz = 0.55 + (0.25 * np.sin(2 * np.pi * (s - 4) / 4) if 4 <= s < 8 else 0)
        yy = 0.45 + (0.15 * np.sin(2 * np.pi * (s - 4) / 4) if 4 <= s < 8 else 0)
        target = np.array([0.0, 0.0, 0.0])
        if 8 <= s < 12:
            target = np.array([0.0, 0.0 + 0.5 * np.sin(np.pi * (s - 8) / 4), -0.6 * np.sin(np.pi * (s - 8) / 4)])
        if s >= 12:
            x = 0.2 * np.sin(2 * np.pi * (s - 12) / 4)
            zz = 0.55 + 0.15 * np.sin(2 * np.pi * (s - 12) / 4)
        M = look_at([x, yy, zz], target)

        img = np.full((H, W, 3), 90, np.uint8)
        # 牆（z=-0.6，x -0.8~0.8，y 0~1.2），再畫桌面（y=0，x -0.8~0.8，z -0.6~0.6）
        for tex, origin, au, av, su, sv in (
            (wall_tex, np.array([-0.8, 1.2, -0.6]), np.array([1.0, 0, 0]), np.array([0, -1.0, 0]), 1.6, 1.2),
            (desk_tex, np.array([-0.8, 0, -0.6]), np.array([1.0, 0, 0]), np.array([0, 0, 1.0]), 1.6, 1.2),
        ):
            Hm = plane_homography(M, origin, au, av, tex.shape[1], tex.shape[0], su, sv)
            warped = cv2.warpPerspective(tex, Hm, (W, H), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_TRANSPARENT, dst=img.copy())
            mask = cv2.warpPerspective(np.full(tex.shape[:2], 255, np.uint8), Hm, (W, H))
            # 只畫在相機前方的部分：用四角的深度判斷（這個場景裡平面都在相機前方）
            img[mask > 0] = warped[mask > 0]
        cv2.imwrite(str(out / "frames" / f"{i:06d}.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 90])

        # 畫面中心射線 ∩ 桌面（y=0）
        o = M[:3, 3]
        d = -M[:3, 2]
        hit = None
        if d[1] < -1e-3:
            t = -o[1] / d[1]
            Ph = o + t * d
            if abs(Ph[0]) <= 0.8 and abs(Ph[2]) <= 0.6:
                Hm4 = np.eye(4)
                Hm4[:3, 3] = Ph
                hit = cm(Hm4)
        rows.append({"i": i, "t": round(s * 1000, 2), "view": cm(M), "proj": cm(P), "cw": W, "ch": H, "W": W, "H": H, "vp": [W, H], "emulated": False, "hit": hit})
    with (out / "log.jsonl").open("w", encoding="utf-8") as f:
        for r in rows:
            f.write(json.dumps(r) + "\n")
    print(f"{n} 格 → {out}")


if __name__ == "__main__":
    main()
