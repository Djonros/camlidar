"use strict";
const $ = (id) => document.getElementById(id);

// ---- license request: builds an email, nothing is sent from here ----
function request() {
  const input = $("code");
  const hex = input.value.replace(/[-:\s]/g, "").toLowerCase();
  const ok = /^[0-9a-f]{32}$/.test(hex);
  input.setAttribute("aria-invalid", String(!ok));
  $("codeerr").textContent = ok ? "" :
    "Нужны 32 знака: цифры и буквы от a до f. Скопируйте код в приложении.";
  if (!ok) {
    input.focus();
    return null;
  }
  const lines = [
    "Здравствуйте!", "", "Прошу выслать мне лицензию Camlidar.", "",
    "Срок: " + document.querySelector("[name=term]:checked").value,
    "Код устройства: " + hex.match(/.{8}/g).join("-"),
  ];
  const phone = $("phone").value.trim();
  if (phone) lines.push("Телефон: " + phone);
  return lines.join("\r\n");
}
$("order").addEventListener("submit", (e) => {
  e.preventDefault();
  const body = request();
  if (!body) return;
  $("note").textContent =
    "Письмо должно открыться в почтовой программе. Если не открылось, скопируйте заявку и отправьте на djonros@gmail.com.";
  location.href = "mailto:djonros@gmail.com?subject=" +
    encodeURIComponent("Запрос лицензии Camlidar") + "&body=" + encodeURIComponent(body);
});
$("copy").addEventListener("click", async () => {
  const body = request();
  if (!body) return;
  try {
    await navigator.clipboard.writeText(body);
    $("note").textContent = "Заявка скопирована. Отправьте её на djonros@gmail.com.";
  } catch {
    $("note").textContent = "Браузер не дал скопировать. Нажмите «Открыть письмо с заявкой».";
  }
});

// ---- direct link to the newest APK; the plain link works without it ----
fetch("https://api.github.com/repos/Djonros/camlidar/releases/latest")
  .then((r) => (r.ok ? r.json() : null))
  .then((rel) => {
    const apk = rel && rel.assets.find((a) => a.name.endsWith("-arm64.apk"));
    if (!apk) return;
    $("get").href = apk.browser_download_url;
    $("ver").textContent = "Версия " + rel.tag_name.replace(/^v/, "") + ", " +
      Math.round(apk.size / 1e6) + " МБ. ";
  })
  .catch(() => {});

// ---- the scan: u32 vertices, u32 triangles, i16 xyz, u8 rgb, u16 indices ----
async function viewer() {
  const canvas = $("scan");
  const gl = canvas.getContext("webgl2", { antialias: true, alpha: true });
  if (!gl) return;
  const res = await fetch("assets/scan.bin");
  if (!res.ok) return;
  const data = await res.arrayBuffer();
  const [nv, nt] = new Uint32Array(data, 0, 2);
  const at = 8 + nv * 9 + (nv % 2);
  const sh = (type, src) => {
    const o = gl.createShader(type);
    gl.shaderSource(o, src);
    gl.compileShader(o);
    return o;
  };
  const p = gl.createProgram();
  gl.attachShader(p, sh(gl.VERTEX_SHADER, `#version 300 es
    layout(location=0) in vec3 a; layout(location=1) in vec3 c;
    uniform vec4 r; uniform vec2 s; uniform float d; out vec3 q; out vec3 k;
    void main(){ vec3 v=vec3(r.x*a.x+r.y*a.z,a.y,-r.y*a.x+r.x*a.z);
      v=vec3(v.x,r.z*v.y-r.w*v.z,r.w*v.y+r.z*v.z); q=v; k=c; float w=4.2-v.z;
      gl_Position=vec4(v.xy*s*4.0,(w-4.2)*2.0,w); gl_PointSize=d*4.2/w; }`));
  gl.attachShader(p, sh(gl.FRAGMENT_SHADER, `#version 300 es
    precision highp float; in vec3 q; in vec3 k; uniform int m; out vec4 o;
    void main(){ if(m==0){ if(length(gl_PointCoord-.5)>.5) discard; o=vec4(.96,.55,.2,1); return; }
      vec3 n=normalize(cross(dFdx(q),dFdy(q)));
      float l=max(dot(n,normalize(vec3(-.4,.7,.8))),0.0);
      o=vec4(m==1?vec3(.72,.77,.86)*(.25+.8*l):min(k*(.85+.45*l),1.0),1); }`));
  gl.linkProgram(p);
  if (!gl.getProgramParameter(p, gl.LINK_STATUS)) return;
  gl.useProgram(p);
  const buf = (target, view) => {
    gl.bindBuffer(target, gl.createBuffer());
    gl.bufferData(target, view, gl.STATIC_DRAW);
  };
  buf(gl.ARRAY_BUFFER, new Int16Array(data, 8, nv * 3));
  gl.enableVertexAttribArray(0);
  gl.vertexAttribPointer(0, 3, gl.SHORT, true, 0, 0);
  buf(gl.ARRAY_BUFFER, new Uint8Array(data, 8 + nv * 6, nv * 3));
  gl.enableVertexAttribArray(1);
  gl.vertexAttribPointer(1, 3, gl.UNSIGNED_BYTE, true, 0, 0);
  buf(gl.ELEMENT_ARRAY_BUFFER, new Uint16Array(data, at, nt * 3));
  gl.enable(gl.DEPTH_TEST);
  const u = (n) => gl.getUniformLocation(p, n);
  const [ur, us, ud, um] = [u("r"), u("s"), u("d"), u("m")];

  let yaw = 0.6, tilt = 0.45, mode = 2, queued = false, last = 0;
  let turning = !matchMedia("(prefers-reduced-motion: reduce)").matches;
  let visible = true;
  const ask = () => {
    if (!queued) {
      queued = true;
      requestAnimationFrame(draw);
    }
  };
  function draw(now) {
    queued = false;
    const dpr = Math.min(devicePixelRatio || 1, 2);
    const w = Math.round(canvas.clientWidth * dpr), h = Math.round(canvas.clientHeight * dpr);
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = w;
      canvas.height = h;
    }
    if (turning) yaw += Math.min(now - last, 50) * 0.00025;
    last = now;
    gl.viewport(0, 0, w, h);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    const fit = 0.92 * Math.min(w, h * 1.15);
    gl.uniform4f(ur, Math.cos(yaw), Math.sin(yaw), Math.cos(tilt), Math.sin(tilt));
    gl.uniform2f(us, fit / w, fit / h);
    gl.uniform1f(ud, 2.1 * dpr);
    gl.uniform1i(um, mode);
    // Vertices are stored shuffled, so a prefix is an even sample.
    if (mode === 0) gl.drawArrays(gl.POINTS, 0, Math.min(nv, 16000));
    else gl.drawElements(gl.TRIANGLES, nt * 3, gl.UNSIGNED_SHORT, 0);
    if (turning && visible) ask();
  }
  canvas.hidden = false;
  $("modes").hidden = false;
  document.querySelector(".still").hidden = true;
  $("drag").textContent = ". Поверните его пальцем или мышью";
  canvas.addEventListener("pointerdown", (e) => {
    turning = false;
    canvas.setPointerCapture(e.pointerId);
  });
  canvas.addEventListener("pointermove", (e) => {
    if (!canvas.hasPointerCapture(e.pointerId)) return;
    yaw += e.movementX * 0.008;
    tilt = Math.max(-0.2, Math.min(1.3, tilt + e.movementY * 0.006));
    ask();
  });
  $("modes").addEventListener("click", (e) => {
    const b = e.target.closest("button");
    if (!b) return;
    mode = Number(b.dataset.m);
    for (const x of $("modes").children) x.setAttribute("aria-pressed", String(x === b));
    ask();
  });
  new ResizeObserver(ask).observe(canvas);
  new IntersectionObserver(([x]) => {
    visible = x.isIntersecting;
    if (visible) ask();
  }).observe(canvas);
  ask();
}
viewer().catch(() => {});
