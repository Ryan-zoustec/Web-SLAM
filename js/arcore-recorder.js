// ARCore 基準錄製（Android Chrome、WebXR）：每一格存下
//   相機畫面（WebXR camera-access）、相機姿態（view.transform）、投影矩陣（內參）、畫面中心射線的平面交點（hit-test）
// 傳到電腦的深度伺服器（/record/<名稱>/…）。之後 tools/arcore_to_test.py 轉成測試影片＋姿態紀錄，
// 讓 Web SLAM 逐格跑同一段畫面，以 ARCore 為標準答案比較偏移（tools/compare_arcore.py）。
import { resolveDepthUrl } from './depth-scale.js';

const $ = (id) => document.getElementById(id);
const KEY = 'webslam.recordServer';
const LONG = 640; // 存檔畫面的長邊（與 Web SLAM 處理解析度同級）

$('server').value = localStorage.getItem(KEY) || resolveDepthUrl(new URLSearchParams(location.search)) || '';
$('name').value = `desk-${new Date().toISOString().slice(5, 16).replace(/[-:T]/g, '')}`;

const msg = (t, warn) => {
  $('msg').textContent = t;
  $('msg').className = warn ? 'warn' : 'hint';
};

(async () => {
  const ok = navigator.xr && (await navigator.xr.isSessionSupported('immersive-ar').catch(() => false));
  if (!ok) {
    $('start').textContent = '這台裝置不支援 WebXR AR';
    msg('需要 Android 手機上的 Chrome（支援 ARCore）。', true);
    return;
  }
  $('start').disabled = false;
  $('start').textContent = '開始錄製';
})();

$('start').addEventListener('click', async () => {
  const server = $('server').value.trim().replace(/\/+$/, '');
  const name = ($('name').value.trim() || 'rec').replace(/[^\w.-]/g, '_');
  if (!server) return msg('請填伺服器網址', true);
  localStorage.setItem(KEY, server);
  try {
    const r = await fetch(`${server}/health`, { cache: 'no-store' });
    if (!r.ok) throw new Error(`HTTP ${r.status}`);
  } catch (e) {
    return msg(`連不到伺服器（${e.message}）：先在這個瀏覽器開 ${server} 接受憑證，並確認手機與電腦在同一個網段`, true);
  }
  try {
    await record(server, name);
  } catch (e) {
    msg(`無法開始：${e.message}（需要支援 camera-access 的 Chrome）`, true);
  }
});

async function record(server, name) {
  const overlay = $('overlay');
  const session = await navigator.xr.requestSession('immersive-ar', {
    requiredFeatures: ['camera-access', 'hit-test', 'local'],
    optionalFeatures: ['dom-overlay'],
    domOverlay: { root: overlay },
  });
  overlay.hidden = false;

  const canvas = document.createElement('canvas');
  const gl = canvas.getContext('webgl2', { xrCompatible: true, alpha: true });
  await gl.makeXRCompatible();
  session.updateRenderState({ baseLayer: new XRWebGLLayer(session, gl) });
  const binding = new XRWebGLBinding(session, gl);
  const refSpace = await session.requestReferenceSpace('local');
  const viewerSpace = await session.requestReferenceSpace('viewer');
  const hitSource = await session.requestHitTestSource({ space: viewerSpace });

  // 把相機材質畫到小尺寸的 framebuffer 再讀回（上下翻轉，讀出來第 0 列就是畫面最上方）
  const prog = program(
    gl,
    `#version 300 es
     in vec2 p; out vec2 uv;
     void main() { uv = vec2(p.x * 0.5 + 0.5, 0.5 - p.y * 0.5); gl_Position = vec4(p, 0.0, 1.0); }`,
    `#version 300 es
     precision mediump float; in vec2 uv; uniform sampler2D tex; out vec4 o;
     void main() { o = texture(tex, uv); }`
  );
  const vbo = gl.createBuffer();
  gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
  gl.bufferData(gl.ARRAY_BUFFER, new Float32Array([-1, -1, 3, -1, -1, 3]), gl.STATIC_DRAW);
  let fbo = null;
  let fboTex = null;
  let W = 0;
  let H = 0;
  let pixels = null;
  const c2 = document.createElement('canvas');
  const ctx2 = c2.getContext('2d');
  let img = null;

  // 上傳佇列（最多 4 個同時）
  const queue = [];
  let logRows = [];
  let inflight = 0;
  let sent = 0;
  let failed = 0;
  let idx = 0;
  let stopping = false;
  const pump = () => {
    while (inflight < 4 && queue.length) {
      const job = queue.shift();
      inflight++;
      fetch(job.url, { method: 'POST', body: job.body, headers: job.type ? { 'Content-Type': job.type } : {} })
        .then((r) => {
          if (!r.ok) throw new Error(r.status);
          sent++;
        })
        .catch(() => failed++)
        .finally(() => {
          inflight--;
          pump();
        });
    }
  };
  const flushLog = () => {
    if (!logRows.length) return;
    queue.push({ url: `${server}/record/${name}/log`, body: JSON.stringify(logRows), type: 'application/json' });
    logRows = [];
    pump();
  };

  const stat = (t) => ($('stat').textContent = t);
  $('stop').onclick = () => {
    stopping = true;
    session.end();
  };

  session.addEventListener('end', async () => {
    flushLog();
    stat('上傳中…');
    while (queue.length || inflight) {
      $('msg').textContent = `上傳中：剩 ${queue.length + inflight} 筆`;
      await new Promise((r) => setTimeout(r, 300));
    }
    await fetch(`${server}/record/${name}/done`, { method: 'POST', body: JSON.stringify({ frames: idx, failed, ua: navigator.userAgent }) }).catch(() => {});
    overlay.hidden = true;
    msg(`完成：${idx} 格，上傳失敗 ${failed} 筆。檔案在電腦的 test-videos/arcore/${name}/`, failed > 0);
  });

  session.requestAnimationFrame(function onFrame(t, frame) {
    if (stopping) return;
    session.requestAnimationFrame(onFrame);
    const layer = session.renderState.baseLayer;
    gl.bindFramebuffer(gl.FRAMEBUFFER, layer.framebuffer);
    gl.clearColor(0, 0, 0, 0);
    gl.clear(gl.COLOR_BUFFER_BIT);

    const pose = frame.getViewerPose(refSpace);
    if (!pose) {
      stat(`ARCore 尚未追蹤… 已錄 ${idx} 格`);
      return;
    }
    const view = pose.views[0];
    if (!view.camera) {
      stat('這個瀏覽器沒有提供相機畫面（camera-access）');
      return;
    }
    const cw = view.camera.width;
    const ch = view.camera.height;
    if (!fbo || W !== Math.round((cw * LONG) / Math.max(cw, ch))) {
      W = Math.round((cw * LONG) / Math.max(cw, ch));
      H = Math.round((ch * LONG) / Math.max(cw, ch));
      fboTex = gl.createTexture();
      gl.bindTexture(gl.TEXTURE_2D, fboTex);
      gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, W, H, 0, gl.RGBA, gl.UNSIGNED_BYTE, null);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
      fbo = gl.createFramebuffer();
      gl.bindFramebuffer(gl.FRAMEBUFFER, fbo);
      gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, fboTex, 0);
      pixels = new Uint8ClampedArray(W * H * 4);
      c2.width = W;
      c2.height = H;
      img = new ImageData(W, H);
    }
    const camTex = binding.getCameraImage(view.camera);
    gl.bindFramebuffer(gl.FRAMEBUFFER, fbo);
    gl.viewport(0, 0, W, H);
    gl.useProgram(prog);
    gl.activeTexture(gl.TEXTURE0);
    gl.bindTexture(gl.TEXTURE_2D, camTex);
    gl.uniform1i(gl.getUniformLocation(prog, 'tex'), 0);
    gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
    const loc = gl.getAttribLocation(prog, 'p');
    gl.enableVertexAttribArray(loc);
    gl.vertexAttribPointer(loc, 2, gl.FLOAT, false, 0, 0);
    gl.drawArrays(gl.TRIANGLES, 0, 3);
    gl.readPixels(0, 0, W, H, gl.RGBA, gl.UNSIGNED_BYTE, pixels);
    gl.bindFramebuffer(gl.FRAMEBUFFER, layer.framebuffer);
    img.data.set(pixels);
    ctx2.putImageData(img, 0, 0);

    const i = idx++;
    c2.toBlob((b) => {
      queue.push({ url: `${server}/record/${name}/frame/${i}`, body: b, type: 'image/jpeg' });
      pump();
    }, 'image/jpeg', 0.88);

    const hits = frame.getHitTestResults(hitSource);
    const hp = hits.length ? hits[0].getPose(refSpace) : null;
    logRows.push({
      i,
      t: +t.toFixed(2),
      view: Array.from(view.transform.matrix), // 相機 → 世界（OpenGL 相機：x 右、y 上、-z 前；世界 y 朝上）
      proj: Array.from(view.projectionMatrix),
      cw,
      ch,
      W,
      H,
      vp: [layer.getViewport(view).width, layer.getViewport(view).height],
      emulated: !!pose.emulatedPosition,
      hit: hp ? Array.from(hp.transform.matrix) : null, // 畫面中心射線與平面的交點（矩陣的 y 軸是平面法向量）
    });
    if (logRows.length >= 30) flushLog();
    stat(`錄製中 ${i + 1} 格 · 已上傳 ${sent} · 待傳 ${queue.length + inflight}${failed ? ` · 失敗 ${failed}` : ''}${hp ? '' : ' · 尚未找到平面'}`);
    $('cross').style.background = hp ? 'rgba(79,209,197,.6)' : 'transparent';
  });
}

function program(gl, vs, fs) {
  const p = gl.createProgram();
  for (const [type, src] of [
    [gl.VERTEX_SHADER, vs],
    [gl.FRAGMENT_SHADER, fs],
  ]) {
    const s = gl.createShader(type);
    gl.shaderSource(s, src);
    gl.compileShader(s);
    if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s));
    gl.attachShader(p, s);
  }
  gl.linkProgram(p);
  if (!gl.getProgramParameter(p, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(p));
  return p;
}
