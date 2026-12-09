"""從 8th Wall 開源版（MIT）的實測焦距表產生 js/device-intrinsics.js。

來源：https://github.com/8thwall/8thwall
  c8/geometry/intrinsics.cc   MODEL_TO_INTRINSIC(機型, fx)：直向 480x640 畫面的焦距（像素）
  c8/camera/device-infos.cc   {"型號字串", 機型}：Android 型號（Client Hints 的 model）對應

換算：fNorm = fx / 640（焦距 ÷ 影像長邊）。
排除：8th Wall 自己註明低解析度時會拿到裁切畫面的機型（值只適用於它的解析度），以及超出 0.6–1.0 的值。

用法：python tools/gen_intrinsics.py <8thwall 開源版資料夾>
"""
import json
import re
import sys
from pathlib import Path

CROPPED = {"GOOGLE_PIXEL4", "GOOGLE_PIXEL4_XL", "GOOGLE_PIXEL5", "GOOGLE_PIXEL5A", "GOOGLE_PIXEL5_XL",
           "GOOGLE_PIXEL6", "GOOGLE_PIXEL6_PRO"}


def main():
    root = Path(sys.argv[1])
    intr = (root / "c8/geometry/intrinsics.cc").read_text(encoding="utf-8")
    infos = (root / "c8/camera/device-infos.cc").read_text(encoding="utf-8")
    fx = {m: float(v) for m, v in re.findall(r"MODEL_TO_INTRINSIC\((\w+),\s*([\d.]+)f?\)", intr)}
    pairs = re.findall(r'\{"([^"]+)",\s*(\w+)\}', infos)
    android = {}
    for key, enum in pairs:
        if key.startswith(("IPHONE", "IPAD")) or enum not in fx or enum in CROPPED:
            continue
        f = round(fx[enum] / 640, 4)
        if 0.6 <= f <= 1.0:
            android[key.upper()] = f
    names = dict(re.findall(r"MODEL_INFO\(DeviceInfos::DeviceModel::(\w+),\s*\"([^\"]+)\"", infos))
    iphone = {names.get(e, e): round(v / 640, 4) for e, v in fx.items() if e.startswith("APPLE_")}

    out = Path(__file__).resolve().parent.parent / "js" / "device-intrinsics.js"
    out.write_text(
        "// 各機型實測焦距（fNorm = 焦距 ÷ 影像長邊），由 tools/gen_intrinsics.py 從 8th Wall 開源版產生。\n"
        "// 資料來源：https://github.com/8thwall/8thwall（c8/geometry/intrinsics.cc、c8/camera/device-infos.cc）\n"
        "//\n"
        "// Copyright 2026 Niantic Spatial, Inc.\n"
        "// Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated\n"
        "// documentation files (the \"Software\"), to deal in the Software without restriction, including without limitation\n"
        "// the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to\n"
        "// permit persons to whom the Software is furnished to do so, subject to the following conditions:\n"
        "// The above copyright notice and this permission notice shall be included in all copies or substantial portions of\n"
        "// the Software.\n"
        "// THE SOFTWARE IS PROVIDED \"AS IS\", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO\n"
        "// THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE\n"
        "// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,\n"
        "// TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE\n"
        "// SOFTWARE.\n\n"
        "// Android：Client Hints 型號（大寫）→ fNorm。三星比對前 7 碼（SM-G991…），華為比對「-」之前。\n"
        f"export const ANDROID_FNORM = {json.dumps(android, indent=0, sort_keys=True)};\n\n"
        "// iPhone／iPad（瀏覽器分辨不出型號，僅供參考與分組時取值）\n"
        f"export const APPLE_FNORM = {json.dumps(iphone, indent=0, ensure_ascii=False)};\n",
        encoding="utf-8",
    )
    print(f"Android {len(android)} 筆、Apple {len(iphone)} 筆 → {out}")


if __name__ == "__main__":
    main()
