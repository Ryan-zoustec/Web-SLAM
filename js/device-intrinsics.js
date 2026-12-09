// 各機型實測焦距（fNorm = 焦距 ÷ 影像長邊），由 tools/gen_intrinsics.py 從 8th Wall 開源版產生。
// 資料來源：https://github.com/8thwall/8thwall（c8/geometry/intrinsics.cc、c8/camera/device-infos.cc）
//
// Copyright 2026 Niantic Spatial, Inc.
// Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated
// documentation files (the "Software"), to deal in the Software without restriction, including without limitation
// the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to
// permit persons to whom the Software is furnished to do so, subject to the following conditions:
// The above copyright notice and this permission notice shall be included in all copies or substantial portions of
// the Software.
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO
// THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,
// TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

// Android：Client Hints 型號（大寫）→ fNorm。三星比對前 7 碼（SM-G991…），華為比對「-」之前。
export const ANDROID_FNORM = {
"ALP": 0.8311,
"ANE": 0.7635,
"ASUS_Z00AD": 0.8542,
"BE2026": 0.6933,
"EMBT3C": 0.7606,
"EML": 0.763,
"FRD": 0.7795,
"H450R": 0.9509,
"HTC ONE_M8": 0.9549,
"KB2005": 0.6061,
"LE2115": 0.7125,
"LE2125": 0.7234,
"LENOVO K53A48": 0.7912,
"MHA": 0.8144,
"MIX 2": 0.7711,
"MOTOG3": 0.7694,
"NEXUS 4": 0.9081,
"NEXUS 5": 0.8749,
"NEXUS 5X": 0.749,
"NEXUS 6": 0.8409,
"NEXUS 6P": 0.7849,
"PB2-690Y": 0.9672,
"PIXEL": 0.7684,
"PIXEL 2": 0.7801,
"PIXEL 2 XL": 0.7668,
"PIXEL 3": 0.8125,
"PIXEL 3 XL": 0.8038,
"PIXEL 7": 0.8153,
"PIXEL 7 PRO": 0.8151,
"PIXEL XL": 0.78,
"R7-W": 0.887,
"RAZR+": 0.7518,
"REDMI 4X": 0.8775,
"SM-F711": 0.7794,
"SM-F926": 0.6438,
"SM-G360": 0.8985,
"SM-G920": 0.9773,
"SM-G930": 0.768,
"SM-G935": 0.7993,
"SM-G950": 0.7942,
"SM-G955": 0.794,
"SM-G960": 0.7812,
"SM-G965": 0.7801,
"SM-G973": 0.7689,
"SM-G975": 0.7732,
"SM-G991": 0.7627,
"SM-G998": 0.7266,
"SM-N975": 0.7585,
"SM-S906": 0.6873,
"SM-T580": 0.8,
"STF": 0.8014,
"VOG": 0.8033
};

// iPhone／iPad（瀏覽器分辨不出型號，僅供參考與分組時取值）
export const APPLE_FNORM = {
"iPad 3rd generation": 0.9423,
"iPad 5th generation": 0.9029,
"iPad 6th generation": 0.8996,
"APPLE_IPAD_PRO12_G2": 0.8165,
"iPhone 5C": 0.913,
"iPhone 5S": 0.8975,
"iPhone 6": 0.8783,
"iPhone 6 Plus": 0.839,
"iPhone 6s": 0.8296,
"iPhone SE": 0.854,
"iPhone 7": 0.8406,
"iPhone 7 Plus": 0.8218,
"iPhone 8": 0.7977,
"iPhone 8 Plus": 0.7981,
"iPhone X": 0.7913,
"iPhone XS": 0.7593,
"iPhone XS Max": 0.765,
"iPhone XR": 0.7627,
"iPhone 11": 0.7528,
"iPhone 11 Pro": 0.7784,
"iPhone 12 Mini": 0.7573,
"iPhone 12": 0.7417,
"iPhone 12 Pro": 0.7644,
"iPhone 12 Pro Max": 0.775,
"iPhone 13": 0.7465,
"iPhone 13 Pro": 0.7597,
"iPhone 13 Pro Max": 0.755,
"iPhone 13 Mini": 0.7582,
"iPhone 14": 0.7649,
"iPhone 14 Plus": 0.7649,
"iPhone 14 Pro": 0.7022,
"iPhone 14 Pro Max": 0.7179
};
