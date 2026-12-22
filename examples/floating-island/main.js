import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

/*
 * The Floating Island — an interactive Three.js vignette.
 *
 * - Procedural low-poly island (lathe geometry with vertex colours)
 *   carrying a cottage, trees, a pond + waterfall, rocks and crystals.
 * - Seven lanterns (six on posts around the path, one on the cottage).
 *   Click the island (or the button / press L) to light them all in a
 *   cascade; click a single lantern to toggle just that one.
 * - OrbitControls with damping and gentle auto-orbit, a day <-> dusk
 *   atmosphere blend (sky, fog, sun, stars), and soft shadowing.
 * - Everything is built from primitives — no external assets.
 */

// --------------------------------------------------------------- utilities

const TAU = Math.PI * 2;
const prefersReducedMotion = window.matchMedia('(prefers-reduced-motion: reduce)').matches;

/** Deterministic RNG so the island looks the same on every load. */
function mulberry32(seed) {
  return function next() {
    seed |= 0;
    seed = (seed + 0x6d2b79f5) | 0;
    let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}
const rng = mulberry32(20261222);
const rand = (min, max) => min + rng() * (max - min);
const pick = (arr) => arr[Math.floor(rng() * arr.length)];
const lerp = (a, b, t) => a + (b - a) * t;
const clamp01 = (v) => Math.min(1, Math.max(0, v));

const container = document.getElementById('scene-container');

// ---------------------------------------------------------------- renderer

let renderer;
try {
  renderer = new THREE.WebGLRenderer({ antialias: true });
} catch (err) {
  const el = document.getElementById('loadError');
  if (el) {
    el.hidden = false;
    el.querySelector('strong').textContent = 'WebGL is not available.';
    el.querySelector('span').textContent =
      'This scene needs a browser with WebGL enabled to render the island.';
  }
  throw err;
}
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.setSize(window.innerWidth, window.innerHeight);
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.06;
renderer.outputColorSpace = THREE.SRGBColorSpace;
container.appendChild(renderer.domElement);
renderer.domElement.style.cursor = 'grab';

const scene = new THREE.Scene();
scene.fog = new THREE.Fog(new THREE.Color('#dceffc'), 20, 60);

const camera = new THREE.PerspectiveCamera(42, window.innerWidth / window.innerHeight, 0.1, 160);
camera.position.set(10.5, 6.4, 12.5);
if (camera.aspect < 1) {
  // Portrait screens: pull back so the whole island fits the narrow view.
  camera.position.multiplyScalar(1 + (1 - camera.aspect) * 0.9);
}

const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(0, 0.1, 0);
controls.enableDamping = true;
controls.dampingFactor = 0.06;
controls.enablePan = false;
controls.rotateSpeed = 0.55;
controls.zoomSpeed = 0.8;
controls.minDistance = 5.5;
controls.maxDistance = 26;
controls.minPolarAngle = 0.15;
controls.maxPolarAngle = 2.25; // allow slipping below the island rim
controls.autoRotate = true;
controls.autoRotateSpeed = 0.65;

// ------------------------------------------------------------------- sky

const skyUniforms = {
  topColor: { value: new THREE.Color('#5fb2e8') },
  horizonColor: { value: new THREE.Color('#e6f3ff') },
  bottomColor: { value: new THREE.Color('#bfd9ee') },
};
const sky = new THREE.Mesh(
  new THREE.SphereGeometry(52, 32, 16),
  new THREE.ShaderMaterial({
    uniforms: skyUniforms,
    side: THREE.BackSide,
    depthWrite: false,
    vertexShader: /* glsl */ `
      varying vec3 vDirection;
      void main() {
        vDirection = (modelMatrix * vec4(position, 1.0)).xyz;
        gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
      }
    `,
    fragmentShader: /* glsl */ `
      uniform vec3 topColor;
      uniform vec3 horizonColor;
      uniform vec3 bottomColor;
      varying vec3 vDirection;
      void main() {
        float h = normalize(vDirection).y;
        vec3 color = h > 0.0
          ? mix(horizonColor, topColor, pow(h, 0.55))
          : mix(horizonColor, bottomColor, pow(-h, 0.6));
        gl_FragColor = vec4(color, 1.0);
        #include <tonemapping_fragment>
        #include <colorspace_fragment>
      }
    `,
  }),
);
sky.frustumCulled = false;
scene.add(sky);

// ---------------------------------------------------------------- textures

function makeSoftTexture() {
  const canvas = document.createElement('canvas');
  canvas.width = canvas.height = 128;
  const ctx = canvas.getContext('2d');
  const gradient = ctx.createRadialGradient(64, 64, 0, 64, 64, 64);
  gradient.addColorStop(0, 'rgba(255,255,255,1)');
  gradient.addColorStop(0.35, 'rgba(255,255,255,0.55)');
  gradient.addColorStop(1, 'rgba(255,255,255,0)');
  ctx.fillStyle = gradient;
  ctx.fillRect(0, 0, 128, 128);
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  return texture;
}
const softTexture = makeSoftTexture();

function makeWaterfallTexture() {
  const canvas = document.createElement('canvas');
  canvas.width = 128;
  canvas.height = 256;
  const ctx = canvas.getContext('2d');
  ctx.clearRect(0, 0, 128, 256);
  const texRng = mulberry32(77);
  for (let i = 0; i < 90; i++) {
    const x = texRng() * 128;
    const width = 1 + texRng() * 2.5;
    const alpha = 0.12 + texRng() * 0.45;
    const shade = texRng();
    ctx.strokeStyle = shade > 0.5
      ? `rgba(255,255,255,${alpha})`
      : `rgba(170,224,250,${alpha})`;
    ctx.lineWidth = width;
    ctx.beginPath();
    const phase = texRng() * TAU;
    for (let y = -10; y <= 266; y += 14) {
      const xx = x + Math.sin(y * 0.05 + phase) * 2.2;
      if (y === -10) ctx.moveTo(xx, y);
      else ctx.lineTo(xx, y);
    }
    ctx.stroke();
  }
  const texture = new THREE.CanvasTexture(canvas);
  texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
  texture.repeat.set(1, 1.7);
  texture.colorSpace = THREE.SRGBColorSpace;
  return texture;
}
const waterfallTexture = makeWaterfallTexture();

// ------------------------------------------------------------------ lights

const hemisphere = new THREE.HemisphereLight(new THREE.Color('#bfe3ff'), new THREE.Color('#8fbf7a'), 1.0);
scene.add(hemisphere);

const sunLight = new THREE.DirectionalLight(new THREE.Color('#fff1d6'), 2.6);
sunLight.position.set(9, 14, 7);
sunLight.castShadow = true;
sunLight.shadow.mapSize.set(2048, 2048);
sunLight.shadow.camera.left = -11;
sunLight.shadow.camera.right = 11;
sunLight.shadow.camera.top = 11;
sunLight.shadow.camera.bottom = -11;
sunLight.shadow.camera.near = 2;
sunLight.shadow.camera.far = 45;
sunLight.shadow.bias = -0.0004;
sunLight.shadow.normalBias = 0.03;
scene.add(sunLight);
scene.add(sunLight.target);

const fillLight = new THREE.DirectionalLight(new THREE.Color('#cfe6ff'), 0.45);
fillLight.position.set(-8, 5, -9);
scene.add(fillLight);

// Sun glow, moon and stars (all driven by the day <-> dusk blend).
const sunSprite = new THREE.Sprite(new THREE.SpriteMaterial({
  map: softTexture, color: new THREE.Color('#ffdf8a'), transparent: true,
  opacity: 0.95, depthWrite: false, blending: THREE.AdditiveBlending, fog: false,
}));
sunSprite.scale.setScalar(9);
scene.add(sunSprite);

const moonSprite = new THREE.Sprite(new THREE.SpriteMaterial({
  map: softTexture, color: new THREE.Color('#dfe9ff'), transparent: true,
  opacity: 0, depthWrite: false, blending: THREE.AdditiveBlending, fog: false,
}));
moonSprite.position.set(19, 17, -25);
moonSprite.scale.setScalar(5);
scene.add(moonSprite);

const starCount = 420;
const starPositions = new Float32Array(starCount * 3);
for (let i = 0; i < starCount; i++) {
  const theta = rng() * TAU;
  const y = rand(0.08, 1);
  const r = Math.sqrt(1 - y * y) * 46;
  starPositions.set([Math.cos(theta) * r, y * 46, Math.sin(theta) * r], i * 3);
}
const starGeometry = new THREE.BufferGeometry();
starGeometry.setAttribute('position', new THREE.Float32BufferAttribute(starPositions, 3));
const starMaterial = new THREE.PointsMaterial({
  color: 0xffffff, size: 1.6, sizeAttenuation: false, transparent: true,
  opacity: 0, depthWrite: false, fog: false,
});
const stars = new THREE.Points(starGeometry, starMaterial);
stars.frustumCulled = false;
scene.add(stars);

// ------------------------------------------------------------- day / dusk

const DAY = {
  top: new THREE.Color('#5fb2e8'),
  horizon: new THREE.Color('#e6f3ff'),
  bottom: new THREE.Color('#bfd9ee'),
  fog: new THREE.Color('#dceffc'),
  hemiSky: new THREE.Color('#bfe3ff'),
  hemiGround: new THREE.Color('#8fbf7a'),
  sun: new THREE.Color('#fff1d6'),
  sunSprite: new THREE.Color('#ffdf8a'),
  sunPos: new THREE.Vector3(9, 14, 7),
  hemi: 1.0,
  sunIntensity: 2.6,
  exposure: 1.06,
};
const DUSK = {
  top: new THREE.Color('#27326e'),
  horizon: new THREE.Color('#ff9d68'),
  bottom: new THREE.Color('#6b4a78'),
  fog: new THREE.Color('#c77e6d'),
  hemiSky: new THREE.Color('#7a86c8'),
  hemiGround: new THREE.Color('#4a4258'),
  sun: new THREE.Color('#ff9550'),
  sunSprite: new THREE.Color('#ff9a4d'),
  sunPos: new THREE.Vector3(-11, 5, 7),
  hemi: 0.45,
  sunIntensity: 1.15,
  exposure: 0.98,
};

let isDusk = false;
let duskTarget = 0;
let duskAmount = 0;
const sunScratch = new THREE.Vector3();

function applyAtmosphere(amount) {
  skyUniforms.topColor.value.lerpColors(DAY.top, DUSK.top, amount);
  skyUniforms.horizonColor.value.lerpColors(DAY.horizon, DUSK.horizon, amount);
  skyUniforms.bottomColor.value.lerpColors(DAY.bottom, DUSK.bottom, amount);
  scene.fog.color.lerpColors(DAY.fog, DUSK.fog, amount);

  hemisphere.color.lerpColors(DAY.hemiSky, DUSK.hemiSky, amount);
  hemisphere.groundColor.lerpColors(DAY.hemiGround, DUSK.hemiGround, amount);
  hemisphere.intensity = lerp(DAY.hemi, DUSK.hemi, amount);

  sunLight.color.lerpColors(DAY.sun, DUSK.sun, amount);
  sunLight.intensity = lerp(DAY.sunIntensity, DUSK.sunIntensity, amount);
  sunLight.position.lerpVectors(DAY.sunPos, DUSK.sunPos, amount);

  sunScratch.copy(sunLight.position).normalize().multiplyScalar(42);
  sunSprite.position.copy(sunScratch);
  sunSprite.material.color.lerpColors(DAY.sunSprite, DUSK.sunSprite, amount);
  sunSprite.material.opacity = lerp(0.95, 0.75, amount);
  sunSprite.scale.setScalar(lerp(9, 13, amount));

  moonSprite.material.opacity = amount * 0.9;
  starMaterial.opacity = amount * 0.9;
  renderer.toneMappingExposure = lerp(DAY.exposure, DUSK.exposure, amount);
}
applyAtmosphere(0);

// -------------------------------------------------------------- materials

const std = (color, opts = {}) => new THREE.MeshStandardMaterial({
  color: new THREE.Color(color),
  roughness: opts.roughness ?? 0.9,
  metalness: opts.metalness ?? 0,
  flatShading: opts.flatShading ?? false,
  transparent: opts.transparent ?? false,
  opacity: opts.opacity ?? 1,
  emissive: opts.emissive !== undefined ? new THREE.Color(opts.emissive) : new THREE.Color(0x000000),
  emissiveIntensity: opts.emissiveIntensity ?? 1,
});

const woodMat = std('#8a5f3d', { roughness: 0.85 });
const woodDarkMat = std('#5d3f28', { roughness: 0.9 });
const trunkMat = std('#7a5133', { roughness: 0.95, flatShading: true });
const stoneMat = std('#9a958c', { roughness: 1, flatShading: true });
const stoneDarkMat = std('#7d766c', { roughness: 1, flatShading: true });
const pathMatA = std('#b8ac96', { roughness: 1, flatShading: true });
const pathMatB = std('#a2967f', { roughness: 1, flatShading: true });
const grassMat = std('#69b364', { roughness: 0.95, flatShading: true });
const leafMats = ['#5da85c', '#6fb96a', '#4c9856', '#83c473'].map((c) =>
  std(c, { roughness: 0.95, flatShading: true }));
const pineMats = ['#3f7d53', '#4c8a5a', '#35704a'].map((c) =>
  std(c, { roughness: 0.95, flatShading: true }));
const crystalMat = std('#7ee0d2', {
  roughness: 0.2, metalness: 0.1, flatShading: true,
  emissive: '#2aa79b', emissiveIntensity: 0.35, transparent: true, opacity: 0.96,
});
const windowMat = new THREE.MeshStandardMaterial({
  color: new THREE.Color('#2e3d47'), roughness: 0.25, metalness: 0.15,
  emissive: new THREE.Color('#ffb45e'), emissiveIntensity: 0,
});
const hitMat = new THREE.MeshBasicMaterial({ transparent: true, opacity: 0, depthWrite: false });

function shadowed(mesh, cast = true, receive = true) {
  mesh.castShadow = cast;
  mesh.receiveShadow = receive;
  return mesh;
}

// ------------------------------------------------------------ island body

const islandGroup = new THREE.Group();
scene.add(islandGroup);

const swayingFoliage = [];
const mistSprites = [];

function buildIslandBody() {
  const profilePoints = [
    [0.0, -4.35], [0.55, -4.05], [1.15, -3.45], [1.9, -2.7], [2.7, -1.95],
    [3.35, -1.25], [3.85, -0.55], [4.05, -0.05], [4.18, 0.32], [3.95, 0.58],
    [3.1, 0.78], [1.8, 0.9], [0.0, 0.95],
  ].map(([x, y]) => new THREE.Vector2(x, y));

  const geometry = new THREE.LatheGeometry(profilePoints, 56);
  const pos = geometry.attributes.position;
  const colors = new Float32Array(pos.count * 3);

  const grassA = new THREE.Color('#67b96a');
  const grassB = new THREE.Color('#8fd07a');
  const grassC = new THREE.Color('#4ea85e');
  const dirt = new THREE.Color('#8a6a4a');
  const rockA = new THREE.Color('#776655');
  const rockB = new THREE.Color('#9b8a74');
  const rockTip = new THREE.Color('#66584a');
  const scratch = new THREE.Color();

  for (let i = 0; i < pos.count; i++) {
    let x = pos.getX(i);
    let y = pos.getY(i);
    let z = pos.getZ(i);
    const radius = Math.hypot(x, z);
    const angle = Math.atan2(z, x);

    if (radius > 0.05) {
      const noise = Math.sin(angle * 3 + y * 1.35) * 0.5
        + Math.sin(angle * 7 - y * 2.1) * 0.3
        + Math.sin(angle * 12 + y * 4.0) * 0.2;
      const amp = y < 0 ? 0.085 : 0.04;
      const factor = 1 + noise * amp;
      x *= factor;
      z *= factor;
      if (y > 0.5) y += Math.sin(angle * 9) * 0.03;
      pos.setXYZ(i, x, y, z);
    }

    const speckle = 0.5 + 0.5 * Math.sin(angle * 23 + y * 31) * Math.sin(angle * 5 - y * 17);
    if (y > 0.55) {
      scratch.lerpColors(grassA, grassB, speckle);
      if (speckle > 0.82) scratch.lerp(grassC, 0.6);
    } else if (y > 0.25) {
      scratch.lerpColors(dirt, grassA, (y - 0.25) / 0.3);
    } else {
      const band = 0.5 + 0.5 * Math.sin(y * 5.2 + Math.sin(angle * 4) * 0.8);
      scratch.lerpColors(rockA, rockB, band);
      scratch.lerp(rockTip, THREE.MathUtils.clamp((-y - 2.2) / 2.1, 0, 0.75));
    }
    colors.set([scratch.r, scratch.g, scratch.b], i * 3);
  }

  geometry.setAttribute('color', new THREE.BufferAttribute(colors, 3));
  geometry.computeVertexNormals();

  const material = new THREE.MeshStandardMaterial({
    vertexColors: true, flatShading: true, roughness: 0.96, metalness: 0,
  });
  const island = new THREE.Mesh(geometry, material);
  shadowed(island, true, true);
  islandGroup.add(island);
}
buildIslandBody();

const TOP_Y = 0.9;

// ------------------------------------------------------------------- trees

function makeLeafyTree(scale = 1) {
  const group = new THREE.Group();
  const trunk = shadowed(new THREE.Mesh(new THREE.CylinderGeometry(0.09, 0.15, 0.95, 7), trunkMat));
  trunk.position.y = 0.46;
  group.add(trunk);

  const pivot = new THREE.Group();
  pivot.position.y = 0.85;
  const blobs = [
    [0, 0.58, 0, 0.62], [-0.42, 0.34, 0.12, 0.42], [0.4, 0.38, -0.1, 0.45], [0.02, 0.3, 0.38, 0.4],
  ];
  blobs.forEach(([x, y, z, r], i) => {
    const blob = shadowed(new THREE.Mesh(new THREE.IcosahedronGeometry(r, 1), leafMats[i % leafMats.length]), true, false);
    blob.position.set(x, y, z);
    pivot.add(blob);
  });
  group.add(pivot);
  swayingFoliage.push({ pivot, phase: rng() * TAU, amp: 0.03 });

  group.scale.setScalar(scale);
  return group;
}

function makePineTree(scale = 1) {
  const group = new THREE.Group();
  const trunk = shadowed(new THREE.Mesh(new THREE.CylinderGeometry(0.07, 0.12, 0.8, 7), trunkMat));
  trunk.position.y = 0.38;
  group.add(trunk);

  const pivot = new THREE.Group();
  pivot.position.y = 0.65;
  [[0.62, 0.9, 0.3], [0.48, 0.85, 0.85], [0.33, 0.8, 1.38]].forEach(([r, h, y], i) => {
    const cone = shadowed(new THREE.Mesh(new THREE.ConeGeometry(r, h, 8), pineMats[i % pineMats.length]), true, false);
    cone.position.y = y;
    pivot.add(cone);
  });
  group.add(pivot);
  swayingFoliage.push({ pivot, phase: rng() * TAU, amp: 0.022 });

  group.scale.setScalar(scale);
  return group;
}

const treePlaints = [
  [makeLeafyTree(1.25), -2.6, 1.5],
  [makePineTree(1.15), 2.3, -1.7],
  [makeLeafyTree(0.85), -0.7, 2.55],
  [makePineTree(0.95), -2.85, -1.55],
  [makeLeafyTree(0.7), 2.95, 0.45],
  [makePineTree(0.75), 1.15, -2.7],
];
for (const [tree, x, z] of treePlaints) {
  tree.position.set(x, TOP_Y - 0.04, z);
  tree.rotation.y = rng() * TAU;
  islandGroup.add(tree);
}

// ----------------------------------------------------------------- cottage

function buildCottage() {
  const cottage = new THREE.Group();
  const creamMat = std('#f3e5c3', { roughness: 0.9, flatShading: true });
  const roofMat = std('#c96f4a', { roughness: 0.85, flatShading: true });

  const base = shadowed(new THREE.Mesh(new THREE.BoxGeometry(1.85, 0.18, 1.5), stoneDarkMat));
  base.position.y = 0.09;
  cottage.add(base);

  const walls = shadowed(new THREE.Mesh(new THREE.BoxGeometry(1.7, 1.1, 1.35), creamMat));
  walls.position.y = 0.64;
  cottage.add(walls);

  // Timber corners
  for (const sx of [-1, 1]) {
    for (const sz of [-1, 1]) {
      const beam = shadowed(new THREE.Mesh(new THREE.BoxGeometry(0.09, 1.1, 0.09), woodDarkMat), false, true);
      beam.position.set(sx * 0.83, 0.64, sz * 0.66);
      cottage.add(beam);
    }
  }

  const roof = shadowed(new THREE.Mesh(new THREE.ConeGeometry(1.55, 0.95, 4), roofMat));
  roof.position.y = 1.62;
  roof.rotation.y = Math.PI / 4;
  roof.scale.set(1, 1, 0.8);
  cottage.add(roof);

  const chimney = shadowed(new THREE.Mesh(new THREE.BoxGeometry(0.22, 0.6, 0.22), stoneMat));
  chimney.position.set(0.45, 1.85, -0.25);
  cottage.add(chimney);
  const chimneyCap = shadowed(new THREE.Mesh(new THREE.BoxGeometry(0.3, 0.08, 0.3), stoneDarkMat));
  chimneyCap.position.set(0.45, 2.17, -0.25);
  cottage.add(chimneyCap);

  // Door + step
  const door = shadowed(new THREE.Mesh(new THREE.BoxGeometry(0.42, 0.78, 0.06), std('#7a4a2b', { roughness: 0.8 })), false, true);
  door.position.set(-0.35, 0.56, 0.7);
  cottage.add(door);
  const knob = new THREE.Mesh(new THREE.SphereGeometry(0.035, 8, 8), std('#d9a84e', { roughness: 0.4, metalness: 0.5 }));
  knob.position.set(-0.2, 0.56, 0.75);
  cottage.add(knob);
  const step = shadowed(new THREE.Mesh(new THREE.BoxGeometry(0.6, 0.09, 0.3), stoneMat), false, true);
  step.position.set(-0.35, 0.12, 0.85);
  cottage.add(step);

  // Windows (front + side) — they warm up as the lanterns light.
  const frameMat = std('#6e4a2f', { roughness: 0.85 });
  const frontFrame = new THREE.Mesh(new THREE.BoxGeometry(0.42, 0.42, 0.04), frameMat);
  frontFrame.position.set(0.45, 0.72, 0.68);
  cottage.add(frontFrame);
  const frontWindow = new THREE.Mesh(new THREE.BoxGeometry(0.34, 0.34, 0.03), windowMat);
  frontWindow.position.set(0.45, 0.72, 0.705);
  cottage.add(frontWindow);

  const sideFrame = new THREE.Mesh(new THREE.BoxGeometry(0.04, 0.42, 0.42), frameMat);
  sideFrame.position.set(0.86, 0.72, 0.1);
  cottage.add(sideFrame);
  const sideWindow = new THREE.Mesh(new THREE.BoxGeometry(0.03, 0.34, 0.34), windowMat);
  sideWindow.position.set(0.885, 0.72, 0.1);
  cottage.add(sideWindow);

  // Porch post + bracket for the hanging lantern.
  const porchPost = shadowed(new THREE.Mesh(new THREE.CylinderGeometry(0.045, 0.055, 1.15, 7), woodDarkMat));
  porchPost.position.set(0.82, 0.6, 0.95);
  cottage.add(porchPost);
  const porchArm = shadowed(new THREE.Mesh(new THREE.BoxGeometry(0.07, 0.07, 0.42), woodDarkMat), false, true);
  porchArm.position.set(0.82, 1.2, 0.92);
  cottage.add(porchArm);

  // Barrel by the wall.
  const barrel = shadowed(new THREE.Mesh(new THREE.CylinderGeometry(0.16, 0.19, 0.42, 9), woodMat), false, true);
  barrel.position.set(-0.95, 0.3, 0.45);
  cottage.add(barrel);

  cottage.position.set(-1.55, TOP_Y - 0.02, -1.05);
  cottage.rotation.y = 0.7;
  islandGroup.add(cottage);
  return cottage;
}
const cottage = buildCottage();

// ------------------------------------------------------- path, rocks, flora

function buildPathStones() {
  const stoneGeo = new THREE.CylinderGeometry(0.3, 0.35, 0.07, 7);
  for (let i = 0; i < 14; i++) {
    const angle = (i / 14) * TAU + 0.18;
    const radius = 2.55 + Math.sin(i * 1.7) * 0.12;
    const stone = new THREE.Mesh(stoneGeo, i % 2 ? pathMatA : pathMatB);
    stone.position.set(Math.cos(angle) * radius, TOP_Y + 0.03, Math.sin(angle) * radius);
    stone.rotation.y = rng() * TAU;
    stone.scale.setScalar(rand(0.8, 1.2));
    stone.receiveShadow = true;
    islandGroup.add(stone);
  }
  // Branch from the cottage door out to the ring path.
  const from = new THREE.Vector3(-1.26, TOP_Y + 0.03, -0.32);
  const to = new THREE.Vector3(-2.31, TOP_Y + 0.03, -0.95);
  for (let i = 1; i <= 3; i++) {
    const stone = new THREE.Mesh(stoneGeo, pathMatA);
    stone.position.lerpVectors(from, to, i / 4);
    stone.position.x += rand(-0.08, 0.08);
    stone.position.z += rand(-0.08, 0.08);
    stone.rotation.y = rng() * TAU;
    stone.scale.setScalar(0.85);
    stone.receiveShadow = true;
    islandGroup.add(stone);
  }
}
buildPathStones();

function buildRocksAndCrystals() {
  const rockGeo = new THREE.DodecahedronGeometry(0.3, 0);
  const rockSpots = [
    [3.45, -0.9, 1.1], [-3.3, -0.5, 0.9], [1.4, 3.35, 0.8], [-1.9, -3.0, 1.2], [0.4, -3.5, 0.7],
  ];
  for (const [x, z, s] of rockSpots) {
    const rock = shadowed(new THREE.Mesh(rockGeo, pick([stoneMat, stoneDarkMat])));
    rock.position.set(x, TOP_Y + 0.08 * s, z);
    rock.scale.set(s, s * 0.62, s * rand(0.75, 1));
    rock.rotation.set(rng() * 0.4, rng() * TAU, rng() * 0.4);
    islandGroup.add(rock);
  }

  const crystalGeo = new THREE.OctahedronGeometry(0.16, 0);
  const crystalClusters = [
    [3.15, -0.75], [-3.05, -0.65], [1.7, 3.1],
  ];
  for (const [cx, cz] of crystalClusters) {
    const cluster = new THREE.Group();
    for (let i = 0; i < 3; i++) {
      const crystal = shadowed(new THREE.Mesh(crystalGeo, crystalMat), true, false);
      crystal.position.set(rand(-0.16, 0.16), 0.16 + i * 0.05, rand(-0.16, 0.16));
      crystal.scale.set(1, rand(1.8, 2.8), 1);
      crystal.rotation.set(rand(-0.3, 0.3), rng() * TAU, rand(-0.3, 0.3));
      cluster.add(crystal);
    }
    cluster.position.set(cx, TOP_Y, cz);
    islandGroup.add(cluster);
  }
}
buildRocksAndCrystals();

function buildFlora() {
  const flowerColors = ['#ff8fb2', '#ffd166', '#f6f0ff', '#ff9d5c'];
  const flowerMats = flowerColors.map((c) => std(c, { roughness: 0.7 }));
  const flowerGeo = new THREE.SphereGeometry(0.045, 7, 6);
  const tuftGeo = new THREE.ConeGeometry(0.06, 0.22, 5);
  const tuftMat = std('#4e9a52', { roughness: 1, flatShading: true });

  for (let i = 0; i < 80; i++) {
    const angle = rng() * TAU;
    const radius = 0.6 + Math.sqrt(rng()) * 3.1;
    const x = Math.cos(angle) * radius;
    const z = Math.sin(angle) * radius;
    const isFlower = rng() > 0.45;
    const mesh = new THREE.Mesh(isFlower ? flowerGeo : tuftGeo, isFlower ? pick(flowerMats) : tuftMat);
    mesh.position.set(x, TOP_Y + (isFlower ? 0.09 : 0.12), z);
    if (!isFlower) mesh.rotation.set(rand(-0.25, 0.25), rng() * TAU, rand(-0.25, 0.25));
    mesh.receiveShadow = true;
    islandGroup.add(mesh);
  }
}
buildFlora();

// --------------------------------------------------- pond + waterfall

function buildWaterfall() {
  const angle = 0.92; // front-right rim, facing the starting camera
  const group = new THREE.Group();
  const edge = new THREE.Vector3(Math.cos(angle) * 3.95, 0.6, Math.sin(angle) * 3.95);
  group.position.copy(edge);
  group.rotation.y = Math.PI / 2 - angle; // local +z points out over the edge
  islandGroup.add(group);

  // Pond on top.
  const pondMat = std('#7fd4e6', { roughness: 0.15, metalness: 0.1, transparent: true, opacity: 0.9 });
  const pond = new THREE.Mesh(new THREE.CircleGeometry(0.62, 24), pondMat);
  pond.rotation.x = -Math.PI / 2;
  pond.scale.set(1.25, 0.9, 1);
  pond.position.set(0, TOP_Y + 0.06 - 0.6, -0.85);
  group.add(pond);

  // Short stream from pond to the rim.
  const stream = new THREE.Mesh(new THREE.PlaneGeometry(0.42, 0.9), pondMat);
  stream.rotation.x = -Math.PI / 2;
  stream.position.set(0, TOP_Y + 0.06 - 0.6, -0.28);
  group.add(stream);

  // Falling sheets.
  const sheetMat = new THREE.MeshBasicMaterial({
    map: waterfallTexture, transparent: true, opacity: 0.9,
    depthWrite: false, side: THREE.DoubleSide,
  });
  const mainSheet = new THREE.Mesh(new THREE.PlaneGeometry(0.78, 4.7), sheetMat);
  mainSheet.position.set(0, -2.05, 0.16);
  mainSheet.rotation.x = 0.05;
  group.add(mainSheet);

  const sideSheet = new THREE.Mesh(new THREE.PlaneGeometry(0.5, 4.4), sheetMat);
  sideSheet.position.set(0.1, -2.0, 0.3);
  sideSheet.rotation.y = 0.55;
  group.add(sideSheet);

  // Mist where the fall lands in the cloud sea.
  for (let i = 0; i < 4; i++) {
    const mat = new THREE.SpriteMaterial({
      map: softTexture, color: 0xffffff, transparent: true,
      opacity: rand(0.16, 0.3), depthWrite: false,
    });
    const sprite = new THREE.Sprite(mat);
    const baseScale = rand(1.4, 2.4);
    sprite.position.set(rand(-0.5, 0.5), -4.15 + rand(-0.15, 0.2), rand(0.1, 0.55));
    sprite.scale.set(baseScale, baseScale * 0.72, 1);
    group.add(sprite);
    mistSprites.push({ sprite, baseScale, phase: rng() * TAU });
  }
}
buildWaterfall();

// ---------------------------------------------------------------- lanterns

const lanterns = [];
const lanternHitMeshes = [];

function createLantern(parent, anchor, stringLength = 0.16) {
  const pivot = new THREE.Group();
  pivot.position.copy(anchor);
  parent.add(pivot);

  if (stringLength > 0.02) {
    const string = new THREE.Mesh(new THREE.CylinderGeometry(0.014, 0.014, stringLength, 5), woodDarkMat);
    string.position.y = -stringLength / 2;
    pivot.add(string);
  }

  const bodyY = -stringLength - 0.2;
  const frameMat = std('#3d332a', { roughness: 0.6, metalness: 0.35 });

  const cap = new THREE.Mesh(new THREE.ConeGeometry(0.2, 0.13, 8), frameMat);
  cap.position.y = bodyY + 0.2;
  pivot.add(cap);

  const ringGeo = new THREE.TorusGeometry(0.095, 0.016, 6, 14);
  const topRing = new THREE.Mesh(ringGeo, frameMat);
  topRing.rotation.x = Math.PI / 2;
  topRing.position.y = bodyY + 0.135;
  pivot.add(topRing);
  const bottomRing = new THREE.Mesh(ringGeo, frameMat);
  bottomRing.rotation.x = Math.PI / 2;
  bottomRing.position.y = bodyY - 0.19;
  pivot.add(bottomRing);

  const paperMat = new THREE.MeshStandardMaterial({
    color: new THREE.Color('#fff1cf'), roughness: 0.6,
    emissive: new THREE.Color('#ffa63e'), emissiveIntensity: 0,
  });
  const paper = new THREE.Mesh(new THREE.SphereGeometry(0.155, 14, 10), paperMat);
  paper.scale.set(1, 1.18, 1);
  paper.position.y = bodyY;
  pivot.add(paper);

  const bulb = new THREE.Mesh(new THREE.SphereGeometry(0.05, 8, 8), paperMat);
  bulb.position.y = bodyY;
  pivot.add(bulb);

  const glowMat = new THREE.SpriteMaterial({
    map: softTexture, color: new THREE.Color('#ffb763'), transparent: true,
    opacity: 0, depthWrite: false, blending: THREE.AdditiveBlending,
  });
  const glow = new THREE.Sprite(glowMat);
  glow.position.y = bodyY;
  glow.scale.setScalar(0.001);
  glow.visible = false;
  pivot.add(glow);

  const light = new THREE.PointLight(new THREE.Color('#ffb45e'), 0, 8, 2);
  light.position.y = bodyY;
  light.visible = false;
  pivot.add(light);

  const hit = new THREE.Mesh(new THREE.SphereGeometry(0.5, 8, 6), hitMat);
  hit.position.y = bodyY;
  hit.userData.isLanternHit = true;
  hit.userData.lanternIndex = lanterns.length;
  pivot.add(hit);
  lanternHitMeshes.push(hit);

  const lantern = {
    pivot, paperMat, glowMat, glow, light, hit,
    phase: rng() * TAU,
    glowLevel: 0, target: 0, isLit: false, timer: null,
  };
  lanterns.push(lantern);
  return lantern;
}

function makePostLantern(angle) {
  const group = new THREE.Group();
  const radius = 2.82;
  group.position.set(Math.cos(angle) * radius, TOP_Y - 0.02, Math.sin(angle) * radius);
  // Face the arm in toward the island centre, over the path.
  const inward = new THREE.Vector3(-Math.cos(angle), 0, -Math.sin(angle));
  group.rotation.y = Math.atan2(inward.x, inward.z);
  islandGroup.add(group);

  const base = shadowed(new THREE.Mesh(new THREE.CylinderGeometry(0.13, 0.17, 0.16, 8), stoneDarkMat), false, true);
  base.position.y = 0.06;
  group.add(base);

  const post = shadowed(new THREE.Mesh(new THREE.CylinderGeometry(0.045, 0.065, 1.32, 8), woodDarkMat));
  post.position.y = 0.72;
  group.add(post);

  const arm = shadowed(new THREE.Mesh(new THREE.BoxGeometry(0.07, 0.07, 0.58), woodDarkMat), false, true);
  arm.position.set(0, 1.4, 0.2);
  group.add(arm);

  const brace = shadowed(new THREE.Mesh(new THREE.CylinderGeometry(0.025, 0.025, 0.44, 6), woodDarkMat), false, false);
  brace.position.set(0, 1.27, 0.2);
  brace.rotation.x = 0.85;
  group.add(brace);

  createLantern(group, new THREE.Vector3(0, 1.4, 0.46), 0.13);
}

// Six post lanterns around the ring path, in cascade order…
for (const angle of [0.45, 1.25, 2.15, 3.15, 4.15, 5.25]) {
  makePostLantern(angle);
}
// …and one hanging from the cottage porch, lit last like a finale.
createLantern(cottage, new THREE.Vector3(0.82, 1.2, 1.1), 0.1);

// Collect island meshes for click detection (excluding lantern hit spheres).
const islandMeshes = [];
islandGroup.traverse((obj) => {
  if (obj.isMesh && !obj.userData.isLanternHit) islandMeshes.push(obj);
});

// --------------------------------------------------- clouds + floating islets

const cloudMat = std('#ffffff', { roughness: 1, flatShading: true, transparent: true, opacity: 0.95 });
const cloudPuffGeo = new THREE.SphereGeometry(1, 10, 8);

function makeCloud(scale = 1) {
  const group = new THREE.Group();
  const puffCount = 4 + Math.floor(rng() * 3);
  for (let i = 0; i < puffCount; i++) {
    const puff = new THREE.Mesh(cloudPuffGeo, cloudMat);
    puff.position.set(rand(-1.1, 1.1), rand(-0.18, 0.22), rand(-0.45, 0.45));
    puff.scale.set(rand(0.7, 1.25), rand(0.34, 0.5), rand(0.55, 0.85));
    group.add(puff);
  }
  group.scale.setScalar(scale);
  return group;
}

const driftingClouds = [];
for (let i = 0; i < 9; i++) {
  const cloud = makeCloud(rand(0.9, 1.7));
  scene.add(cloud);
  driftingClouds.push({
    group: cloud,
    baseAngle: rng() * TAU,
    radius: rand(9.5, 17),
    y: rand(-3.4, 3.6),
    speed: rand(0.008, 0.02),
    phase: rng() * TAU,
  });
}

// A soft sea of cloud below the island that the waterfall falls into.
const cloudSea = new THREE.Group();
scene.add(cloudSea);
for (let i = 0; i < 16; i++) {
  const puff = new THREE.Mesh(cloudPuffGeo, cloudMat);
  const angle = rng() * TAU;
  const radius = rand(1.2, 6.4);
  puff.position.set(Math.cos(angle) * radius, -5.1 + rand(-0.35, 0.35), Math.sin(angle) * radius);
  puff.scale.set(rand(1.3, 2.4), rand(0.5, 0.8), rand(1.1, 2));
  cloudSea.add(puff);
}

const floatingIslets = [];
function makeFloatingIslet(scale, decor) {
  const group = new THREE.Group();
  const rock = new THREE.Mesh(new THREE.ConeGeometry(0.75, 1.5, 7), std('#8a7663', { roughness: 1, flatShading: true }));
  rock.rotation.x = Math.PI;
  rock.position.y = -0.72;
  group.add(rock);
  const top = new THREE.Mesh(new THREE.CylinderGeometry(0.78, 0.64, 0.3, 7), grassMat);
  top.position.y = 0.08;
  group.add(top);
  if (decor === 'tree') {
    const tree = rng() > 0.5 ? makeLeafyTree(0.55) : makePineTree(0.5);
    tree.position.y = 0.2;
    group.add(tree);
  } else {
    const crystal = new THREE.Mesh(new THREE.OctahedronGeometry(0.18, 0), crystalMat);
    crystal.position.y = 0.42;
    crystal.scale.set(1, 2, 1);
    crystal.rotation.z = 0.25;
    group.add(crystal);
  }
  group.scale.setScalar(scale);
  scene.add(group);
  return group;
}
const isletSpecs = [
  [0.8, 'tree'], [0.55, 'crystal'], [0.65, 'tree'], [0.45, 'crystal'], [0.7, 'tree'],
];
isletSpecs.forEach(([scale, decor], i) => {
  const group = makeFloatingIslet(scale, decor);
  floatingIslets.push({
    group,
    baseAngle: (i / isletSpecs.length) * TAU + rand(-0.3, 0.3) + 0.6,
    radius: rand(6.8, 9.6),
    y: rand(-1.7, 2.3),
    speed: rand(0.01, 0.022),
    phase: rng() * TAU,
  });
});

// --------------------------------------------------------------------- birds

const birds = [];
function makeBird() {
  const group = new THREE.Group();
  const mat = new THREE.MeshBasicMaterial({ color: new THREE.Color('#41566b'), side: THREE.DoubleSide });

  const bodyGeo = new THREE.CapsuleGeometry(0.06, 0.22, 3, 8);
  const body = new THREE.Mesh(bodyGeo, mat);
  body.rotation.x = Math.PI / 2;
  group.add(body);

  const wingShape = new THREE.BufferGeometry();
  wingShape.setAttribute('position', new THREE.Float32BufferAttribute([
    0, 0, 0.1, 0.62, 0, -0.06, 0, 0, -0.14,
  ], 3));
  wingShape.setIndex([0, 1, 2]);
  wingShape.computeVertexNormals();

  const wingPivots = [];
  for (const side of [1, -1]) {
    const pivot = new THREE.Group();
    const wing = new THREE.Mesh(wingShape, mat);
    wing.scale.x = side;
    pivot.add(wing);
    group.add(pivot);
    wingPivots.push({ pivot, side });
  }
  scene.add(group);
  return { group, wingPivots };
}
for (let i = 0; i < 3; i++) {
  const bird = makeBird();
  birds.push({
    ...bird,
    angle: rng() * TAU,
    radius: rand(8, 10.5),
    y: rand(2.6, 3.8),
    speed: rand(0.07, 0.11),
    phase: rng() * TAU,
  });
}

// ----------------------------------------------------------------- fireflies

const fireflyCount = 140;
const fireflyPositions = new Float32Array(fireflyCount * 3);
for (let i = 0; i < fireflyCount; i++) {
  const angle = rng() * TAU;
  const radius = rand(1, 5.6);
  fireflyPositions.set(
    [Math.cos(angle) * radius, rand(-1.1, 3), Math.sin(angle) * radius],
    i * 3,
  );
}
const fireflyGeometry = new THREE.BufferGeometry();
fireflyGeometry.setAttribute('position', new THREE.Float32BufferAttribute(fireflyPositions, 3));
const fireflyMaterial = new THREE.PointsMaterial({
  map: softTexture, color: new THREE.Color('#ffc978'), size: 0.13,
  transparent: true, opacity: 0, depthWrite: false, blending: THREE.AdditiveBlending,
});
const fireflies = new THREE.Points(fireflyGeometry, fireflyMaterial);
fireflies.frustumCulled = false;
scene.add(fireflies);

// ---------------------------------------------------------- lantern state/UI

const lanternButton = document.getElementById('lanternButton');
const lanternButtonLabel = document.getElementById('lanternButtonLabel');
const lanternButtonDot = lanternButton.querySelector('.status-dot');
const duskButton = document.getElementById('duskButton');
const duskButtonLabel = document.getElementById('duskButtonLabel');
const orbitButton = document.getElementById('orbitButton');
const litCountEl = document.getElementById('litCount');
const chipDot = document.getElementById('chipDot');
const tooltip = document.getElementById('lanternTooltip');

function refreshLanternUI() {
  const lit = lanterns.filter((l) => l.isLit).length;
  litCountEl.textContent = `${lit} / ${lanterns.length}`;
  chipDot.classList.toggle('is-on', lit > 0);
  lanternButtonDot.classList.toggle('is-on', lit > 0);
  lanternButton.setAttribute('aria-pressed', String(lit === lanterns.length && lit > 0));
  lanternButtonLabel.textContent = lit === 0
    ? 'Light the lanterns'
    : lit === lanterns.length
      ? 'Extinguish lanterns'
      : 'Light all lanterns';
}

function setLantern(lantern, on) {
  if (lantern.timer) {
    clearTimeout(lantern.timer);
    lantern.timer = null;
  }
  lantern.isLit = on;
  lantern.target = on ? 1 : 0;
  refreshLanternUI();
}

function setAllLanterns(on) {
  for (const lantern of lanterns) {
    if (lantern.timer) clearTimeout(lantern.timer);
  }
  const order = on ? lanterns : [...lanterns].reverse();
  order.forEach((lantern, i) => {
    lantern.isLit = on; // anticipated state, so rapid re-clicks behave
    lantern.timer = window.setTimeout(() => {
      lantern.target = on ? 1 : 0;
      lantern.timer = null;
    }, i * 170);
  });
  refreshLanternUI();
}

function toggleAllLanterns() {
  setAllLanterns(lanterns.some((l) => !l.isLit));
}

function toggleLantern(lantern) {
  setLantern(lantern, !lantern.isLit);
  if (hoveredLantern === lantern) updateTooltipText(lantern);
}

function setDusk(on) {
  isDusk = on;
  duskTarget = on ? 1 : 0;
  document.body.classList.toggle('dusk', on);
  duskButton.setAttribute('aria-pressed', String(on));
  duskButton.classList.toggle('is-active', on);
  duskButtonLabel.textContent = on ? 'Day' : 'Dusk';
}

function setAutoOrbit(on) {
  controls.autoRotate = on;
  orbitButton.setAttribute('aria-pressed', String(on));
  orbitButton.classList.toggle('is-active', on);
}

lanternButton.addEventListener('click', toggleAllLanterns);
duskButton.addEventListener('click', () => setDusk(!isDusk));
orbitButton.addEventListener('click', () => setAutoOrbit(!controls.autoRotate));

window.addEventListener('keydown', (event) => {
  if (event.repeat || event.metaKey || event.ctrlKey || event.altKey) return;
  const key = event.key.toLowerCase();
  if (key === 'l') toggleAllLanterns();
  else if (key === 'd') setDusk(!isDusk);
  else if (key === 'r') setAutoOrbit(!controls.autoRotate);
});

if (prefersReducedMotion) setAutoOrbit(false);
refreshLanternUI();

// --------------------------------------------------------------- interaction

const raycaster = new THREE.Raycaster();
const pointerNDC = new THREE.Vector2();
let hoveredLantern = null;
let downInfo = null;

function setPointerFromEvent(event) {
  pointerNDC.set(
    (event.clientX / window.innerWidth) * 2 - 1,
    -(event.clientY / window.innerHeight) * 2 + 1,
  );
}

function updateTooltipText(lantern) {
  tooltip.textContent = lantern.isLit
    ? 'Click to extinguish this lantern'
    : 'Click to light this lantern';
}

function hideTooltip() {
  tooltip.classList.remove('is-visible');
  tooltip.setAttribute('aria-hidden', 'true');
}

function pickLantern(event) {
  setPointerFromEvent(event);
  raycaster.setFromCamera(pointerNDC, camera);
  const hits = raycaster.intersectObjects(lanternHitMeshes, false);
  if (hits.length === 0) return null;
  return lanterns[hits[0].object.userData.lanternIndex] ?? null;
}

renderer.domElement.addEventListener('pointermove', (event) => {
  tooltip.style.left = `${event.clientX}px`;
  tooltip.style.top = `${event.clientY}px`;

  const lantern = pickLantern(event);
  if (lantern !== hoveredLantern) {
    hoveredLantern = lantern;
    if (lantern) {
      updateTooltipText(lantern);
      tooltip.classList.add('is-visible');
      tooltip.setAttribute('aria-hidden', 'false');
      renderer.domElement.style.cursor = 'pointer';
    } else {
      hideTooltip();
      renderer.domElement.style.cursor = 'grab';
    }
  }
});

renderer.domElement.addEventListener('pointerleave', () => {
  hoveredLantern = null;
  hideTooltip();
  renderer.domElement.style.cursor = 'grab';
});

renderer.domElement.addEventListener('pointerdown', (event) => {
  downInfo = { x: event.clientX, y: event.clientY, time: performance.now() };
  hideTooltip();
  renderer.domElement.style.cursor = 'grabbing';
});

renderer.domElement.addEventListener('pointerup', (event) => {
  renderer.domElement.style.cursor = hoveredLantern ? 'pointer' : 'grab';
  if (!downInfo) return;
  const moved = Math.hypot(event.clientX - downInfo.x, event.clientY - downInfo.y);
  const elapsed = performance.now() - downInfo.time;
  downInfo = null;
  if (moved > 7 || elapsed > 500) return; // it was a drag, not a click

  // A click on a single lantern toggles just that one…
  const lantern = pickLantern(event);
  if (lantern) {
    toggleLantern(lantern);
    return;
  }
  // …a click anywhere else on the island lights (or douses) them all.
  setPointerFromEvent(event);
  raycaster.setFromCamera(pointerNDC, camera);
  if (raycaster.intersectObjects(islandMeshes, false).length > 0) {
    toggleAllLanterns();
  }
});

// ------------------------------------------------------------------- animate

const clock = new THREE.Clock();
const bobFactor = prefersReducedMotion ? 0.35 : 1;
let firstFrame = true;

const birdNext = new THREE.Vector3();

function animate() {
  requestAnimationFrame(animate);
  const dt = Math.min(clock.getDelta(), 0.05);
  const t = clock.elapsedTime;

  // Gentle island bob and sway.
  islandGroup.position.y = Math.sin(t * 0.55) * 0.14 * bobFactor;
  islandGroup.rotation.z = Math.sin(t * 0.4) * 0.008 * bobFactor;
  islandGroup.rotation.x = Math.cos(t * 0.33) * 0.006 * bobFactor;

  // Tree canopies breathing in the breeze.
  for (const { pivot, phase, amp } of swayingFoliage) {
    pivot.rotation.z = Math.sin(t * 0.8 + phase) * amp * bobFactor;
    pivot.rotation.x = Math.cos(t * 0.63 + phase) * amp * 0.6 * bobFactor;
  }

  // Drifting clouds + the cloud sea below.
  for (const cloud of driftingClouds) {
    const angle = cloud.baseAngle + t * cloud.speed;
    cloud.group.position.set(
      Math.cos(angle) * cloud.radius,
      cloud.y + Math.sin(t * 0.3 + cloud.phase) * 0.18,
      Math.sin(angle) * cloud.radius,
    );
    cloud.group.rotation.y = -angle;
  }
  cloudSea.rotation.y = t * 0.012;

  // Satellite islets bobbing on their slow orbits.
  for (const islet of floatingIslets) {
    const angle = islet.baseAngle + t * islet.speed;
    islet.group.position.set(
      Math.cos(angle) * islet.radius,
      islet.y + Math.sin(t * 0.6 + islet.phase) * 0.22 * bobFactor,
      Math.sin(angle) * islet.radius,
    );
    islet.group.rotation.y = -angle;
  }

  // Waterfall flow + mist pulsing.
  waterfallTexture.offset.y -= dt * 0.55;
  for (const mist of mistSprites) {
    const pulse = 1 + Math.sin(t * 1.3 + mist.phase) * 0.12;
    mist.sprite.scale.set(mist.baseScale * pulse, mist.baseScale * 0.72 * pulse, 1);
  }

  // Lanterns: sway, warm up, flicker.
  let glowSum = 0;
  for (const lantern of lanterns) {
    lantern.pivot.rotation.x = Math.sin(t * 0.95 + lantern.phase) * 0.055 * bobFactor;
    lantern.pivot.rotation.z = Math.cos(t * 0.72 + lantern.phase) * 0.07 * bobFactor;

    const responsiveness = 1 - Math.exp(-dt * 5.5);
    lantern.glowLevel += (lantern.target - lantern.glowLevel) * responsiveness;
    if (Math.abs(lantern.target - lantern.glowLevel) < 0.002) {
      lantern.glowLevel = lantern.target;
    }
    glowSum += lantern.glowLevel;

    const flicker = lantern.glowLevel > 0.02
      ? Math.sin(t * 11 + lantern.phase * 7) * 0.1 + Math.sin(t * 5.3 + lantern.phase) * 0.07
      : 0;
    const level = THREE.MathUtils.clamp(lantern.glowLevel * (1 + flicker), 0, 1.15);

    lantern.paperMat.emissiveIntensity = level * 2.6;
    lantern.light.intensity = level * 8;
    lantern.light.visible = lantern.glowLevel > 0.02;
    lantern.glow.visible = lantern.glowLevel > 0.02;
    lantern.glowMat.opacity = lantern.glowLevel * 0.75;
    const glowScale = Math.max(level * 1.7, 0.001);
    lantern.glow.scale.set(glowScale, glowScale, 1);
  }

  const litRatio = lanterns.length ? glowSum / lanterns.length : 0;
  windowMat.emissiveIntensity = litRatio * 2.4 + duskAmount * 0.08;
  crystalMat.emissiveIntensity = 0.35 + Math.sin(t * 1.4) * 0.08;

  // Fireflies come out once the lanterns are lit.
  fireflies.rotation.y = t * 0.04;
  fireflies.position.y = Math.sin(t * 0.5) * 0.15;
  fireflyMaterial.opacity = litRatio * 0.85 * (0.8 + 0.2 * Math.sin(t * 2.3));

  // Birds circling the island, wings flapping.
  for (const bird of birds) {
    bird.angle += dt * bird.speed;
    const y = bird.y + Math.sin(t * 0.8 + bird.phase) * 0.25;
    bird.group.position.set(Math.cos(bird.angle) * bird.radius, y, Math.sin(bird.angle) * bird.radius);
    const nextAngle = bird.angle + 0.05;
    birdNext.set(Math.cos(nextAngle) * bird.radius, y, Math.sin(nextAngle) * bird.radius);
    bird.group.lookAt(birdNext);
    const flap = Math.sin(t * 9 + bird.phase) * 0.55;
    for (const { pivot, side } of bird.wingPivots) {
      pivot.rotation.z = flap * side;
    }
  }

  // Day <-> dusk atmosphere blend.
  if (Math.abs(duskTarget - duskAmount) > 0.0005) {
    duskAmount += (duskTarget - duskAmount) * (1 - Math.exp(-dt * 2.2));
    if (Math.abs(duskTarget - duskAmount) < 0.002) duskAmount = duskTarget;
    applyAtmosphere(duskAmount);
  }

  controls.update();
  renderer.render(scene, camera);

  if (firstFrame) {
    firstFrame = false;
    window.__floatingIslandReady = true;
    const loader = document.getElementById('loader');
    const err = document.getElementById('loadError');
    if (err) err.hidden = true;
    if (loader) {
      loader.classList.add('is-done');
      window.setTimeout(() => loader.remove(), 800);
    }
  }
}
animate();

// -------------------------------------------------------------------- resize

window.addEventListener('resize', () => {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
});
