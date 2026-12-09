"""讓 OpenCV 4.5.5 的 WebAssembly SIMD 程式能用較新的 Emscripten 編譯。
新版 wasm_simd128.h 把幾個 intrinsic 改名或移除，這裡改成新名稱，並補上 i8x16 乘法。"""
import sys
from pathlib import Path

p = Path(sys.argv[1]) / "modules/core/include/opencv2/core/hal/intrin_wasm.hpp"
s = p.read_text(encoding="utf-8")
s = s.replace("wasm_trunc_saturate_i32x4_f32x4", "wasm_i32x4_trunc_sat_f32x4")
s = s.replace("wasm_convert_f32x4_i32x4", "wasm_f32x4_convert_i32x4")
helper = """
#ifndef WEB_SLAM_I8X16_MUL
#define WEB_SLAM_I8X16_MUL
// [Web-SLAM] i8x16 multiply was removed from the WebAssembly SIMD spec: emulate with i16x8
static inline v128_t web_slam_i8x16_mul(v128_t a, v128_t b)
{
    v128_t lo = wasm_i16x8_mul(wasm_i16x8_extend_low_i8x16(a), wasm_i16x8_extend_low_i8x16(b));
    v128_t hi = wasm_i16x8_mul(wasm_i16x8_extend_high_i8x16(a), wasm_i16x8_extend_high_i8x16(b));
    return wasm_i8x16_shuffle(lo, hi, 0, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22, 24, 26, 28, 30);
}
#endif
"""
anchor = '#include "opencv2/core/saturate.hpp"'
assert anchor in s, "saturate.hpp include not found"
s = s.replace(anchor, anchor + "\n#include <wasm_simd128.h>\n" + helper, 1)
s = s.replace("wasm_i8x16_mul", "web_slam_i8x16_mul").replace("static inline v128_t web_slam_web_slam_i8x16_mul", "static inline v128_t web_slam_i8x16_mul")
p.write_text(s, encoding="utf-8")
print("patched", p)
