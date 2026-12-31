"use strict";
const $ = (id) => document.getElementById(id);

// ---- license order ----
// YooKassa shop number. While empty the form writes an email; once YooKassa
// has approved a shop for THIS site, put its number here and the same form
// sends the buyer to the YooKassa payment page (docs/site.md).
const SHOP_ID = "";
const SITE = "https://djonros.github.io/camlidar/";

if (SHOP_ID) {
  for (const x of document.querySelectorAll("[data-pay]")) x.hidden = false;
  for (const x of document.querySelectorAll("[data-mail]")) x.hidden = true;
}
const term = () => document.querySelector("[name=term]:checked");
function label() {
  if (SHOP_ID) $("send").textContent = "Оплатить " + term().dataset.sum + " \u20bd";
}
label();
for (const x of document.querySelectorAll("[name=term]")) x.addEventListener("change", label);

// Validated order, or null with the first problem focused.
function order() {
  const bad = [];
  const check = (id, err, ok, text) => {
    $(id).setAttribute("aria-invalid", String(!ok));
    $(err).textContent = ok ? "" : text;
    if (!ok) bad.push(id);
  };
  const hex = $("code").value.replace(/[-:\s]/g, "").toLowerCase();
  check("code", "codeerr", /^[0-9a-f]{32}$/.test(hex),
    "Нужны 32 знака: цифры и буквы от a до f. Скопируйте код в приложении.");
  const email = $("email").value.trim();
  if (SHOP_ID) {
    check("email", "emailerr", /^[^\s@]+@[^\s@]+\.[^\s@]+$/.test(email),
      "Укажите почту, на неё придут лицензия и чек.");
  }
  const agreed = $("offer").checked && $("consent").checked;
  $("checkerr").textContent = agreed ? "" : "Отметьте оба пункта, без них заказ не принять.";
  if (!agreed) bad.push($("offer").checked ? "consent" : "offer");
  if (bad.length) {
    $(bad[0]).focus();
    return null;
  }
  return { hex, email, months: term().value, sum: term().dataset.sum, name: term().dataset.name };
}
function letter(o) {
  const lines = [
    "Здравствуйте!", "", "Прошу выслать мне лицензию Camlidar.", "",
    "Срок: " + o.name + ", " + o.sum + " руб.",
    "Код устройства: " + o.hex.match(/.{8}/g).join("-"),
  ];
  const phone = $("phone").value.trim();
  if (phone) lines.push("Телефон: " + phone);
  lines.push("", "С офертой и обработкой персональных данных согласен(на).");
  return lines.join("\r\n");
}
function pay(o) {
  const form = document.createElement("form");
  form.method = "post";
  form.acceptCharset = "utf-8";
  form.action = "https://yookassa.ru/integration/simplepay/payment";
  const fields = {
    shopId: SHOP_ID,
    sum: o.sum,
    // Shown with the payment: term and device code, all a license needs.
    customerNumber: "Camlidar " + o.months + " мес " + o.hex,
    cps_email: o.email,
    shopSuccessURL: SITE + "thanks.html",
  };
  for (const [name, value] of Object.entries(fields)) {
    const input = document.createElement("input");
    input.type = "hidden";
    input.name = name;
    input.value = value;
    form.append(input);
  }
  document.body.append(form);
  form.submit();
}
$("order").addEventListener("submit", (e) => {
  e.preventDefault();
  const o = order();
  if (!o) return;
  if (SHOP_ID) {
    pay(o);
    return;
  }
  $("note").textContent =
    "Письмо должно открыться в почтовой программе. Если не открылось, скопируйте заявку и отправьте на djonros@gmail.com.";
  location.href = "mailto:djonros@gmail.com?subject=" +
    encodeURIComponent("Запрос лицензии Camlidar") + "&body=" + encodeURIComponent(letter(o));
});
$("copy").addEventListener("click", async () => {
  const o = order();
  if (!o) return;
  try {
    await navigator.clipboard.writeText(letter(o));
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
