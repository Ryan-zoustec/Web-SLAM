// WebGPU 光流（金字塔 KLT）：取代 AlvaAR 在 CPU 上的 buildOpticalFlowPyramid + fbKltTracking。
// 每一幀：上傳 RGBA → 灰階 → 4 層金字塔（與 OpenCV pyrDown 相同的 5×5 高斯）→
// 每個點一條 GPU 執行緒做金字塔 KLT（9×9 視窗），同一條執行緒裡再反向追回去做前後向檢查。
// 只讀回最後的點座標（每點 16 bytes），金字塔整個留在 GPU 上，下一幀當「前一張」直接用。

const LEVELS = 4; // OpenCV buildOpticalFlowPyramid(maxLevel = 3) → 4 層
const MAX_POINTS = 2048;

const GRAY_WGSL = /* wgsl */ `
@group(0) @binding(0) var src: texture_2d<f32>;
@group(0) @binding(1) var dst: texture_storage_2d<r32float, write>;
@compute @workgroup_size(8, 8)
fn main(@builtin(global_invocation_id) id: vec3<u32>) {
  let d = textureDimensions(dst);
  if (id.x >= d.x || id.y >= d.y) { return; }
  let c = textureLoad(src, vec2<i32>(id.xy), 0);
  // 與 cv::COLOR_RGBA2GRAY 相同的權重，值域 0–255
  textureStore(dst, vec2<i32>(id.xy), vec4<f32>(dot(c.rgb, vec3<f32>(0.299, 0.587, 0.114)) * 255.0, 0.0, 0.0, 1.0));
}`;

const PYRDOWN_WGSL = /* wgsl */ `
@group(0) @binding(0) var src: texture_2d<f32>;
@group(0) @binding(1) var dst: texture_storage_2d<r32float, write>;
@compute @workgroup_size(8, 8)
fn main(@builtin(global_invocation_id) id: vec3<u32>) {
  let d = textureDimensions(dst);
  if (id.x >= d.x || id.y >= d.y) { return; }
  let s = vec2<i32>(textureDimensions(src));
  let w = array<f32, 5>(1.0, 4.0, 6.0, 4.0, 1.0);
  var sum = 0.0;
  for (var j = -2; j <= 2; j++) {
    for (var i = -2; i <= 2; i++) {
      let p = clamp(vec2<i32>(i32(id.x) * 2 + i, i32(id.y) * 2 + j), vec2<i32>(0), s - vec2<i32>(1));
      sum += w[i + 2] * w[j + 2] * textureLoad(src, p, 0).r;
    }
  }
  textureStore(dst, vec2<i32>(id.xy), vec4<f32>(sum / 256.0, 0.0, 0.0, 1.0));
}`;

const KLT_WGSL = /* wgsl */ `
struct Params { n: u32, iters: u32, maxFb: f32, maxErr: f32, minEig: f32, w: f32, h: f32, pad: f32 };
@group(0) @binding(0) var<uniform> P: Params;
@group(0) @binding(1) var<storage, read> req: array<vec4<f32>>;        // prev.xy, prior.xy
@group(0) @binding(2) var<storage, read_write> outp: array<vec4<f32>>; // x, y, ok, err
@group(0) @binding(3) var a0: texture_2d<f32>;  // 前一張金字塔
@group(0) @binding(4) var a1: texture_2d<f32>;
@group(0) @binding(5) var a2: texture_2d<f32>;
@group(0) @binding(6) var a3: texture_2d<f32>;
@group(0) @binding(7) var b0: texture_2d<f32>;  // 這一張金字塔
@group(0) @binding(8) var b1: texture_2d<f32>;
@group(0) @binding(9) var b2: texture_2d<f32>;
@group(0) @binding(10) var b3: texture_2d<f32>;

const HW: i32 = 4; // 9×9 視窗（state_->kltWinSizeWH_ = 9）

fn samp(t: texture_2d<f32>, pos: vec2<f32>) -> f32 {
  let dim = vec2<i32>(textureDimensions(t)) - vec2<i32>(1);
  let p0 = floor(pos);
  let f = pos - p0;
  let i0 = clamp(vec2<i32>(p0), vec2<i32>(0), dim);
  let i1 = clamp(vec2<i32>(p0) + vec2<i32>(1), vec2<i32>(0), dim);
  let v00 = textureLoad(t, vec2<i32>(i0.x, i0.y), 0).r;
  let v10 = textureLoad(t, vec2<i32>(i1.x, i0.y), 0).r;
  let v01 = textureLoad(t, vec2<i32>(i0.x, i1.y), 0).r;
  let v11 = textureLoad(t, vec2<i32>(i1.x, i1.y), 0).r;
  return mix(mix(v00, v10, f.x), mix(v01, v11, f.x), f.y);
}

// 單層 Lucas-Kanade：在 I 的 p 點取樣板，於 J 找位移 g。回傳 (g, 平均誤差, 最小特徵值/像素)
fn lk(I: texture_2d<f32>, J: texture_2d<f32>, p: vec2<f32>, gIn: vec2<f32>) -> vec4<f32> {
  var tI: array<f32, 81>;
  var tx: array<f32, 81>;
  var ty: array<f32, 81>;
  var a11 = 0.0; var a12 = 0.0; var a22 = 0.0;
  var k = 0;
  for (var dy = -HW; dy <= HW; dy++) {
    for (var dx = -HW; dx <= HW; dx++) {
      let q = p + vec2<f32>(f32(dx), f32(dy));
      let ix = (samp(I, q + vec2<f32>(1.0, 0.0)) - samp(I, q - vec2<f32>(1.0, 0.0))) * 0.5;
      let iy = (samp(I, q + vec2<f32>(0.0, 1.0)) - samp(I, q - vec2<f32>(0.0, 1.0))) * 0.5;
      tI[k] = samp(I, q); tx[k] = ix; ty[k] = iy;
      a11 += ix * ix; a12 += ix * iy; a22 += iy * iy;
      k++;
    }
  }
  let det = a11 * a22 - a12 * a12;
  let minEig = (a11 + a22 - sqrt((a11 - a22) * (a11 - a22) + 4.0 * a12 * a12)) * 0.5 / 81.0;
  var g = gIn;
  var err = 1e9;
  if (det < 1e-6) { return vec4<f32>(g, err, 0.0); }
  for (var it = 0u; it < P.iters; it++) {
    var b1 = 0.0; var b2 = 0.0; var e = 0.0;
    k = 0;
    for (var dy = -HW; dy <= HW; dy++) {
      for (var dx = -HW; dx <= HW; dx++) {
        let d = samp(J, p + g + vec2<f32>(f32(dx), f32(dy))) - tI[k];
        b1 += d * tx[k]; b2 += d * ty[k]; e += abs(d);
        k++;
      }
    }
    let delta = vec2<f32>((a22 * b1 - a12 * b2) / det, (a11 * b2 - a12 * b1) / det);
    g -= delta;
    err = e / 81.0;
    if (dot(delta, delta) < 1e-4) { break; }
  }
  return vec4<f32>(g, err, minEig);
}

fn lkLevel(level: u32, forward: bool, p: vec2<f32>, g: vec2<f32>) -> vec4<f32> {
  switch level {
    case 0u: { if (forward) { return lk(a0, b0, p, g); } return lk(b0, a0, p, g); }
    case 1u: { if (forward) { return lk(a1, b1, p, g); } return lk(b1, a1, p, g); }
    case 2u: { if (forward) { return lk(a2, b2, p, g); } return lk(b2, a2, p, g); }
    default: { if (forward) { return lk(a3, b3, p, g); } return lk(b3, a3, p, g); }
  }
}

// 金字塔：從最上層開始，位移往下一層時乘 2
fn pyrTrack(forward: bool, start: vec2<f32>, guess: vec2<f32>) -> vec4<f32> {
  var g = guess / 8.0;
  var r = vec4<f32>(0.0);
  for (var L = 3; L >= 0; L--) {
    let s = 1.0 / f32(1 << u32(L));
    r = lkLevel(u32(L), forward, start * s, g);
    g = r.xy;
    if (L > 0) { g = g * 2.0; }
  }
  return vec4<f32>(start + g, r.z, r.w);
}

@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) id: vec3<u32>) {
  let i = id.x;
  if (i >= P.n) { return; }
  let prev = req[i].xy;
  let prior = req[i].zw;
  let f = pyrTrack(true, prev, prior - prev);        // 前一張 → 這一張（從預測位置開始）
  let b = pyrTrack(false, f.xy, prev - f.xy);        // 這一張 → 前一張（前後向檢查）
  let inside = f.x >= 0.0 && f.y >= 0.0 && f.x <= P.w - 1.0 && f.y <= P.h - 1.0;
  let ok = inside && distance(b.xy, prev) < P.maxFb && f.z < P.maxErr && f.w > P.minEig;
  outp[i] = vec4<f32>(f.xy, select(0.0, 1.0, ok), f.z);
}`;

export class GpuKlt {
  // 建立失敗（沒有 WebGPU、裝置不支援）回傳 null，呼叫端退回 CPU
  static async create(width, height, opts = {}) {
    try {
      if (!self.navigator?.gpu) return null;
      const adapter = await navigator.gpu.requestAdapter({ powerPreference: 'high-performance' });
      if (!adapter) return null;
      const device = await adapter.requestDevice();
      const k = new GpuKlt(device, width, height, opts);
      device.lost.then(() => (k.lost = true));
      return k;
    } catch {
      return null;
    }
  }

  constructor(device, width, height, { iters = 20, maxFb = 0.5, maxErr = 30, minEig = 0.5 } = {}) {
    this.device = device;
    this.width = width;
    this.height = height;
    this.lost = false;
    this.cur = 0;
    this.frames = 0;
    this.lastMs = 0;
    const d = device;

    this.rgbaTex = d.createTexture({
      size: [width, height],
      format: 'rgba8unorm',
      usage: GPUTextureUsage.TEXTURE_BINDING | GPUTextureUsage.COPY_DST,
    });
    // 兩組金字塔輪流當「前一張／這一張」
    this.pyr = [0, 1].map(() => {
      const levels = [];
      let w = width;
      let h = height;
      for (let l = 0; l < LEVELS; l++) {
        levels.push(
          d.createTexture({ size: [w, h], format: 'r32float', usage: GPUTextureUsage.TEXTURE_BINDING | GPUTextureUsage.STORAGE_BINDING })
        );
        w = Math.max(1, Math.ceil(w / 2));
        h = Math.max(1, Math.ceil(h / 2));
      }
      return levels;
    });

    // 明確的綁定版面：r32float 不能被當成可濾波貼圖，要宣告成 unfilterable-float
    const C = GPUShaderStage.COMPUTE;
    const tex = (binding, sampleType) => ({ binding, visibility: C, texture: { sampleType } });
    const store = (binding) => ({ binding, visibility: C, storageTexture: { access: 'write-only', format: 'r32float' } });
    this.grayLayout = d.createBindGroupLayout({ entries: [tex(0, 'float'), store(1)] });
    this.pyrLayout = d.createBindGroupLayout({ entries: [tex(0, 'unfilterable-float'), store(1)] });
    this.kltLayout = d.createBindGroupLayout({
      entries: [
        { binding: 0, visibility: C, buffer: { type: 'uniform' } },
        { binding: 1, visibility: C, buffer: { type: 'read-only-storage' } },
        { binding: 2, visibility: C, buffer: { type: 'storage' } },
        ...[3, 4, 5, 6, 7, 8, 9, 10].map((b) => tex(b, 'unfilterable-float')),
      ],
    });
    const mk = (code, layout) =>
      d.createComputePipeline({
        layout: d.createPipelineLayout({ bindGroupLayouts: [layout] }),
        compute: { module: d.createShaderModule({ code }), entryPoint: 'main' },
      });
    this.grayPipe = mk(GRAY_WGSL, this.grayLayout);
    this.pyrPipe = mk(PYRDOWN_WGSL, this.pyrLayout);
    this.kltPipe = mk(KLT_WGSL, this.kltLayout);

    this.grayGroups = this.pyr.map((p) =>
      d.createBindGroup({
        layout: this.grayLayout,
        entries: [
          { binding: 0, resource: this.rgbaTex.createView() },
          { binding: 1, resource: p[0].createView() },
        ],
      })
    );
    this.pyrGroups = this.pyr.map((p) =>
      [1, 2, 3].map((l) =>
        d.createBindGroup({
          layout: this.pyrLayout,
          entries: [
            { binding: 0, resource: p[l - 1].createView() },
            { binding: 1, resource: p[l].createView() },
          ],
        })
      )
    );

    this.params = d.createBuffer({ size: 32, usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST });
    this.reqBuf = d.createBuffer({ size: MAX_POINTS * 16, usage: GPUBufferUsage.STORAGE | GPUBufferUsage.COPY_DST });
    this.outBuf = d.createBuffer({ size: MAX_POINTS * 16, usage: GPUBufferUsage.STORAGE | GPUBufferUsage.COPY_SRC });
    this.readBuf = d.createBuffer({ size: MAX_POINTS * 16, usage: GPUBufferUsage.MAP_READ | GPUBufferUsage.COPY_DST });
    this.settings = { iters, maxFb, maxErr, minEig };

    // KLT bind group：cur 是「這一張」，另一組是「前一張」
    this.kltGroups = [0, 1].map((cur) => {
      const a = this.pyr[cur ^ 1];
      const b = this.pyr[cur];
      return d.createBindGroup({
        layout: this.kltLayout,
        entries: [
          { binding: 0, resource: { buffer: this.params } },
          { binding: 1, resource: { buffer: this.reqBuf } },
          { binding: 2, resource: { buffer: this.outBuf } },
          ...a.map((t, i) => ({ binding: 3 + i, resource: t.createView() })),
          ...b.map((t, i) => ({ binding: 7 + i, resource: t.createView() })),
        ],
      });
    });
  }

  // 上傳這一幀並建金字塔（每一幀都要做，下一幀才有「前一張」）
  pushFrame(rgba) {
    const d = this.device;
    this.cur ^= 1;
    d.queue.writeTexture({ texture: this.rgbaTex }, rgba, { bytesPerRow: this.width * 4 }, [this.width, this.height]);
    const enc = d.createCommandEncoder();
    const pass = enc.beginComputePass();
    pass.setPipeline(this.grayPipe);
    pass.setBindGroup(0, this.grayGroups[this.cur]);
    pass.dispatchWorkgroups(Math.ceil(this.width / 8), Math.ceil(this.height / 8));
    pass.setPipeline(this.pyrPipe);
    let w = this.width;
    let h = this.height;
    for (let l = 1; l < LEVELS; l++) {
      w = Math.max(1, Math.ceil(w / 2));
      h = Math.max(1, Math.ceil(h / 2));
      pass.setBindGroup(0, this.pyrGroups[this.cur][l - 1]);
      pass.dispatchWorkgroups(Math.ceil(w / 8), Math.ceil(h / 8));
    }
    pass.end();
    d.queue.submit([enc.finish()]);
    this.frames++;
  }

  // requests: Float32Array [prevX, prevY, priorX, priorY, is3d] * n → Float32Array [x, y, ok] * n
  async track(requests, n) {
    const t0 = performance.now();
    const d = this.device;
    n = Math.min(n, MAX_POINTS);
    const out = new Float32Array(n * 3);
    if (n === 0 || this.frames < 2) return out;

    const req = new Float32Array(n * 4);
    for (let i = 0; i < n; i++) {
      req[i * 4] = requests[i * 5];
      req[i * 4 + 1] = requests[i * 5 + 1];
      req[i * 4 + 2] = requests[i * 5 + 2];
      req[i * 4 + 3] = requests[i * 5 + 3];
    }
    const s = this.settings;
    const params = new ArrayBuffer(32);
    new Uint32Array(params, 0, 2).set([n, s.iters]);
    new Float32Array(params, 8, 6).set([s.maxFb, s.maxErr, s.minEig, this.width, this.height, 0]);
    d.queue.writeBuffer(this.params, 0, params);
    d.queue.writeBuffer(this.reqBuf, 0, req);

    const enc = d.createCommandEncoder();
    const pass = enc.beginComputePass();
    pass.setPipeline(this.kltPipe);
    pass.setBindGroup(0, this.kltGroups[this.cur]);
    pass.dispatchWorkgroups(Math.ceil(n / 64));
    pass.end();
    enc.copyBufferToBuffer(this.outBuf, 0, this.readBuf, 0, n * 16);
    d.queue.submit([enc.finish()]);

    await this.readBuf.mapAsync(GPUMapMode.READ, 0, n * 16);
    const r = new Float32Array(this.readBuf.getMappedRange(0, n * 16).slice(0));
    this.readBuf.unmap();
    for (let i = 0; i < n; i++) {
      out[i * 3] = r[i * 4];
      out[i * 3 + 1] = r[i * 4 + 1];
      out[i * 3 + 2] = r[i * 4 + 2];
    }
    this.lastMs = performance.now() - t0;
    return out;
  }
}
