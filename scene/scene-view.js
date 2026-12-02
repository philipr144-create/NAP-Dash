let surroundingsLayer = null;
"use strict";
const $ = (id) => document.getElementById(id), scene = new THREE.Scene();
const perspectiveCamera = new THREE.PerspectiveCamera(42, 1, 0.5, 300);
const birdCamera = new THREE.OrthographicCamera(-35.2, 35.2, 22, -22, 0.5, 500);
let camera = perspectiveCamera;
const qualityQuery = new URLSearchParams(location.search).get("quality");
let savedQuality;
try {
  savedQuality = localStorage.getItem("nap-graphics-quality");
} catch (e) {
}
const legacyIOS = /OS (?:[1-9]|1[0-2])_/i.test(navigator.userAgent);
const legacyDisplay = /Tesla|QtCarBrowser|Atom/i.test(navigator.userAgent) || legacyIOS;
const quality = qualityQuery === "mcu2" || qualityQuery === "low" ? "low" : qualityQuery === "high" ? "high" : ["low", "high"].includes(savedQuality) ? savedQuality : legacyDisplay ? "low" : "high";
const mcuDisplay = quality === "low";
const targetRenderFps = mcuDisplay && legacyIOS ? 15 : 30;
$("graphics-quality").value = quality;
$("graphics-quality").onchange = (e) => {
  try {
    localStorage.setItem("nap-graphics-quality", e.target.value);
  } catch (err) {
  }
  const url = new URL(location.href);
  url.searchParams.set("quality", e.target.value);
  location.assign(url.href);
};
const SceneRenderer = THREE.WebGL1Renderer || THREE.WebGLRenderer;
const renderer = new SceneRenderer({ antialias: false, stencil: true, depth: true, alpha: false, precision: "highp", powerPreference: "low-power" });
const sceneGL = renderer.getContext();
const sceneStencilBits = sceneGL.getParameter(sceneGL.STENCIL_BITS) || 0;
const surfaceStencil = sceneStencilBits > 0;
renderer.autoClearStencil = true;
function mapSurfaceMaterial(material) {
  if (surfaceStencil) Object.assign(material, { stencilWrite: true, stencilRef: 1, stencilFunc: THREE.NotEqualStencilFunc, stencilFuncMask: 255, stencilWriteMask: 0, stencilFail: THREE.KeepStencilOp, stencilZFail: THREE.KeepStencilOp, stencilZPass: THREE.KeepStencilOp });
  return material;
}
renderer.setPixelRatio(1);
renderer.outputEncoding = THREE.sRGBEncoding;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.05;
$("view").appendChild(renderer.domElement);
const labelsContainer = document.createElement("div");
labelsContainer.className = "object-labels";
labelsContainer.style.cssText = "position:fixed;inset:0;pointer-events:none;z-index:5;overflow:hidden;";
$("view").appendChild(labelsContainer);
const controls = new THREE.OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.12;
controls.screenSpacePanning = true;
controls.minZoom = 0.4;
controls.maxZoom = 4;
controls.minDistance = 4;
controls.maxDistance = 140;
controls.maxPolarAngle = Math.PI * 0.485;
controls.panSpeed = 0.8;
controls.rotateSpeed = 0.65;
controls.zoomSpeed = 0.7;
controls.touches.ONE = THREE.TOUCH.ROTATE;
controls.touches.TWO = THREE.TOUCH.DOLLY_PAN;
const hemi = new THREE.HemisphereLight(14412542, 1976635, 0.75);
scene.add(hemi);
const sun = new THREE.DirectionalLight(16777215, 1.05);
sun.position.set(-18, 32, -16);
scene.add(sun);
const fill = new THREE.DirectionalLight(3718648, 0.32);
fill.position.set(20, 12, 25);
scene.add(fill);
const paint = new THREE.MeshPhongMaterial({ color: 3884628, specular: 9741240, shininess: 75 });
const cutInPaint = new THREE.MeshPhongMaterial({ color: 14251782, emissive: 4528643, specular: 16639626, shininess: 80 });
const darkPaint = new THREE.MeshPhongMaterial({ color: 2436925, specular: 6583435, shininess: 60 });
const glass = new THREE.MeshPhongMaterial({ color: 988970, specular: 9684477, shininess: 95 });
const rubber = new THREE.MeshLambertMaterial({ color: 1120295 });
const metal = new THREE.MeshPhongMaterial({ color: 9741240, specular: 16777215, shininess: 85 });
const pedestrianMat = new THREE.MeshPhongMaterial({ color: 13358561, emissive: 1976635, shininess: 40 });
const whiteLamp = new THREE.MeshBasicMaterial({ color: 15792639 });
const rearLampIdle = new THREE.MeshBasicMaterial({ color: 5573138 });
const rearLampBrake = new THREE.MeshBasicMaterial({ color: 16711731 });
const blinkerLamp = new THREE.MeshBasicMaterial({ color: 16096779 });
const neutralMat = new THREE.MeshLambertMaterial({ color: 6583435 });
const boxGeo = new THREE.BoxGeometry(1, 1, 1), sphereGeo = new THREE.SphereGeometry(1, 16, 10);
const wheelGeo = new THREE.CylinderGeometry(0.33, 0.33, 0.22, 16);
wheelGeo.rotateZ(Math.PI / 2);
const rimGeo = new THREE.CylinderGeometry(0.23, 0.23, 0.23, 12);
rimGeo.rotateZ(Math.PI / 2);
function mesh(g, geo, mat, x = 0, y = 0, z = 0) {
  const m = new THREE.Mesh(geo, mat);
  m.position.set(x, y, z);
  g.add(m);
  return m;
}
function box(g, w, h, l, x, y, z, mat = paint) {
  const m = mesh(g, boxGeo, mat, x, y, z);
  m.scale.set(w, h, l);
  return m;
}
function ellipsoid(g, x, y, z, w, h, l, mat = paint) {
  const m = mesh(g, sphereGeo, mat, x, y, z);
  m.scale.set(w, h, l);
  return m;
}
function roundedGeometry(w, h, l, r = 0.12) {
  const s = new THREE.Shape(), x = -w / 2, y = -h / 2;
  s.moveTo(x + r, y);
  s.lineTo(x + w - r, y);
  s.quadraticCurveTo(x + w, y, x + w, y + r);
  s.lineTo(x + w, y + h - r);
  s.quadraticCurveTo(x + w, y + h, x + w - r, y + h);
  s.lineTo(x + r, y + h);
  s.quadraticCurveTo(x, y + h, x, y + h - r);
  s.lineTo(x, y + r);
  s.quadraticCurveTo(x, y, x + r, y);
  const geo = new THREE.ExtrudeGeometry(s, { depth: l, steps: 1, bevelEnabled: true, bevelSegments: 2, bevelSize: 0.035, bevelThickness: 0.035, curveSegments: 4 });
  geo.translate(0, 0, -l / 2);
  geo.computeVertexNormals();
  return geo;
}
function wheel(g, x, z) {
  mesh(g, wheelGeo, rubber, x, 0.34, z);
  mesh(g, rimGeo, metal, x, 0.34, z);
}
function sedanCabin() {
  const s = new THREE.Shape();
  s.moveTo(-1.05, 1.02);
  s.lineTo(-0.35, 1.61);
  s.lineTo(0.75, 1.61);
  s.lineTo(1.3, 1.02);
  s.closePath();
  const g = new THREE.ExtrudeGeometry(s, { depth: 1.42, bevelEnabled: true, bevelSize: 0.035, bevelThickness: 0.035, bevelSegments: 2, steps: 1 });
  g.rotateY(Math.PI / 2);
  g.translate(-0.71, 0, 0);
  return g;
}
function sedanHull() {
  const sections = [[-2.25, 0.65, 0.65], [-1.95, 0.88, 0.91], [-0.9, 0.94, 1.02], [0.8, 0.94, 1.02], [1.8, 0.82, 0.85], [2.25, 0.57, 0.62]], p = [], idx = [];
  sections.forEach(([z, w, h]) => {
    [[w * 0.84, 0.4], [w, 0.55], [w, h - 0.15], [w * 0.8, h], [-w * 0.8, h], [-w, h - 0.15], [-w, 0.55], [-w * 0.84, 0.4]].forEach(([x, y]) => p.push(x, y, z));
  });
  for (let i = 0; i < sections.length - 1; i++) for (let k = 0; k < 8; k++) {
    const a = i * 8 + k, b = i * 8 + (k + 1) % 8, c = b + 8, d = a + 8;
    idx.push(a, b, c, a, c, d);
  }
  for (let k = 1; k < 7; k++) {
    idx.push(0, k + 1, k);
    const a = (sections.length - 1) * 8;
    idx.push(a, a + k, a + k + 1);
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.Float32BufferAttribute(p, 3));
  g.setIndex(idx);
  g.computeVertexNormals();
  return g;
}
function limb(g, a, b, r, mat = pedestrianMat) {
  const va = new THREE.Vector3(...a), vb = new THREE.Vector3(...b), d = vb.clone().sub(va);
  const m = mesh(g, new THREE.CylinderGeometry(r, r * 0.9, d.length(), 10), mat);
  m.position.copy(va.add(vb).multiplyScalar(0.5));
  m.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), d.normalize());
  return m;
}
function person(g, cycling = false) {
  ellipsoid(g, 0, 1.54, 0, 0.14, 0.17, 0.14, pedestrianMat);
  ellipsoid(g, 0, 1.08, cycling ? 0.14 : 0, 0.22, 0.34, 0.14, pedestrianMat);
  const legL = limb(g, [-0.11, 0.85, 0], [-0.12, 0.12, cycling ? 0.22 : 0.04], 0.08);
  const legR = limb(g, [0.11, 0.85, 0], [0.12, 0.12, cycling ? -0.22 : -0.04], 0.08);
  const armL = limb(g, [-0.23, 1.28, 0], [-0.26, 0.76, cycling ? 0.35 : -0.04], 0.06);
  const armR = limb(g, [0.23, 1.28, 0], [0.26, 0.76, cycling ? 0.35 : 0.04], 0.06);
  g.userData.limbs = { legL, legR, armL, armR };
}
function buildVehicleModel(cat) {
  if (mcuDisplay) {
    const g2 = new THREE.Group(), large = cat === "truck" || cat === "bus", person2 = cat === "person", bike = cat === "bicycle" || cat === "motorcycle";
    const body = box(g2, person2 ? 0.5 : bike ? 0.65 : large ? 2.35 : 1.9, person2 ? 1.65 : large ? 2.3 : 1.1, person2 ? 0.5 : bike ? 1.9 : large ? 7 : 4.6, 0, person2 ? 0.85 : large ? 1.4 : 0.75, 0, paint);
    if (!person2 && !bike) box(g2, large ? 2.1 : 1.5, 0.55, large ? 2 : 2.3, 0, large ? 2.5 : 1.55, 0, glass);
    const brake = box(g2, person2 ? 0.3 : 1.4, 0.07, 0.05, 0, 0.7, person2 ? -0.26 : large ? -3.52 : -2.32, rearLampIdle);
    g2.userData = { brakeMeshes: [brake], bodyMeshes: [body] };
    return g2;
  }
  const g = new THREE.Group();
  const brakeMeshes = [];
  const bodyMeshes = [];
  if (cat === "car") {
    bodyMeshes.push(mesh(g, sedanHull(), paint));
    mesh(g, sedanCabin(), glass);
    bodyMeshes.push(mesh(g, roundedGeometry(1.22, 0.035, 1.03, 0.04), paint, 0, 1.63, -0.2));
    bodyMeshes.push(box(g, 1.3, 0.045, 0.32, 0, 1.02, 1.5, paint));
    brakeMeshes.push(box(g, 1.52, 0.055, 0.06, 0, 0.82, -2.21, rearLampIdle));
    for (const x of [-1, 1]) {
      wheel(g, x * 0.93, -1.4);
      wheel(g, x * 0.93, 1.4);
      box(g, 0.38, 0.07, 0.07, x * 0.58, 0.72, 2.18, whiteLamp);
      brakeMeshes.push(box(g, 0.48, 0.08, 0.06, x * 0.55, 0.79, -2.19, rearLampIdle));
      bodyMeshes.push(ellipsoid(g, x * 1.01, 1.14, 0.55, 0.13, 0.07, 0.16, paint));
    }
  } else if (cat === "truck" || cat === "bus") {
    const bus = cat === "bus", length = bus ? 10 : 6.2;
    bodyMeshes.push(mesh(g, roundedGeometry(2.35, bus ? 2.7 : 2.1, bus ? 9.8 : 4.2, 0.14), paint, 0, 1.55, bus ? 0 : -0.9));
    if (bus) {
      box(g, 2.48, 0.85, 8.4, 0, 2.1, 0, glass);
    } else {
      bodyMeshes.push(mesh(g, roundedGeometry(2.25, 1.75, 2.1, 0.2), darkPaint, 0, 1.25, 1.8));
      box(g, 2, 0.65, 0.08, 0, 1.72, 2.86, glass);
    }
    brakeMeshes.push(box(g, 2.1, 0.09, 0.07, 0, 0.78, -length / 2 - 0.02, rearLampIdle));
    for (const x of [-1, 1]) {
      wheel(g, x * 1.12, -length * 0.32);
      wheel(g, x * 1.12, length * 0.32);
      box(g, 0.35, 0.08, 0.06, x * 0.82, 0.72, length / 2 - 0.03, whiteLamp);
      brakeMeshes.push(box(g, 0.38, 0.1, 0.06, x * 0.85, 0.75, -length / 2 + 0.02, rearLampIdle));
    }
  } else if (cat === "person") {
    person(g);
  } else if (cat === "bicycle" || cat === "motorcycle") {
    const moto = cat === "motorcycle";
    for (const z of [-0.7, 0.7]) {
      const geo = new THREE.TorusGeometry(0.34, moto ? 0.085 : 0.045, 8, 16);
      geo.rotateY(Math.PI / 2);
      mesh(g, geo, rubber, 0, 0.35, z);
    }
    limb(g, [0, 0.36, -0.7], [0, 0.8, 0], 0.045, metal);
    limb(g, [0, 0.36, 0.7], [0, 0.8, 0.4], 0.045, metal);
    box(g, 0.55, 0.06, 0.08, 0, 1.04, 0.65, metal);
    if (moto) ellipsoid(g, 0, 0.75, 0.1, 0.23, 0.2, 0.5, darkPaint);
    person(g, true);
    brakeMeshes.push(box(g, 0.16, 0.08, 0.06, 0, 0.78, -0.85, rearLampIdle));
  } else {
    bodyMeshes.push(mesh(g, roundedGeometry(1.55, 0.8, 2.3, 0.2), neutralMat, 0, 0.55, 0));
  }
  g.userData.brakeMeshes = brakeMeshes;
  g.userData.bodyMeshes = bodyMeshes;
  return g;
}
const ego = new THREE.Group();
scene.add(ego);
const fallbackEgo = buildVehicleModel("car");
ego.add(fallbackEgo);
let modelLoaded = false;
let egoGroundMin=new THREE.Box3().setFromObject(fallbackEgo).min.y;
if (!mcuDisplay) new THREE.GLTFLoader().load("/vendor/model-s/model-s-isteven-v1.glb", (gltf) => {
  const m = gltf.scene;
  m.updateMatrixWorld(true);
  let bounds = new THREE.Box3().setFromObject(m), size = bounds.getSize(new THREE.Vector3());
  if (size.x > size.z) m.rotation.y += Math.PI / 2;
  m.updateMatrixWorld(true);
  let grille = null;
  m.traverse((o) => {
    if (o.isMesh && /grill/i.test(o.name)) grille = o;
  });
  if (grille && new THREE.Box3().setFromObject(grille).getCenter(new THREE.Vector3()).z < 0) m.rotation.y += Math.PI;
  m.updateMatrixWorld(true);
  bounds = new THREE.Box3().setFromObject(m);
  size = bounds.getSize(new THREE.Vector3());
  const center = bounds.getCenter(new THREE.Vector3()), scale = 4.97 / size.z;
  m.scale.multiplyScalar(scale);
  m.position.add(new THREE.Vector3(-center.x * scale, -bounds.min.y * scale, -center.z * scale));
  m.traverse((o) => {
    if (!o.isMesh) return;
    const old = o.material, painted = /bod/i.test(o.name);
    o.material = painted ? new THREE.MeshPhongMaterial({ color: 14477042, specular: 16777215, shininess: 90 }) : new THREE.MeshLambertMaterial({ color: old.color, map: old.map || null, transparent: !!old.transparent, opacity: old.opacity });
    o.material.depthWrite = !o.material.transparent;
  });
  m.updateMatrixWorld(true);const loadedGroundMin=new THREE.Box3().setFromObject(m).min.y;
  ego.clear();
  ego.add(m);
  ego.userData.brakeBar = box(ego, 1.48, 0.055, 0.06, 0, 0.84, -2.42, rearLampIdle);
  ego.userData.leftTurn = box(ego, 0.18, 0.06, 0.06, 0.72, 0.8, -2.42, rearLampIdle);
  ego.userData.rightTurn = box(ego, 0.18, 0.06, 0.06, -0.72, 0.8, -2.42, rearLampIdle);
  egoGroundMin=loadedGroundMin;
  modelLoaded = true;
}, void 0, () => {
});
const groundMat = new THREE.MeshBasicMaterial({ color: 527121, toneMapped: false, depthWrite: false });
const ground = mesh(scene, new THREE.PlaneGeometry(700, 700), groundMat, 0, -0.05, 100);
ground.rotation.x = -Math.PI / 2;
ground.renderOrder=-30;
const shadowCanvas = document.createElement("canvas");
shadowCanvas.width = 128;
shadowCanvas.height = 128;
const sctx = shadowCanvas.getContext("2d"), grad = sctx.createRadialGradient(64, 64, 10, 64, 64, 62);
grad.addColorStop(0, "rgba(0,0,0,0.65)");
grad.addColorStop(1, "rgba(0,0,0,0)");
sctx.fillStyle = grad;
sctx.fillRect(0, 0, 128, 128);
const shadowGeo = new THREE.PlaneGeometry(1, 1);
shadowGeo.rotateX(-Math.PI / 2);
const shadowMat = new THREE.MeshBasicMaterial({ map: new THREE.CanvasTexture(shadowCanvas), transparent: true, depthWrite: false, opacity: 0.8 });
const egoShadow = mesh(scene, shadowGeo, shadowMat, 0, 5e-3, 0);
egoShadow.scale.set(3.4, 1, 6.4);
const terrainMaterial = new THREE.MeshBasicMaterial({ color: 1778719, side: THREE.DoubleSide, depthWrite: false });
const terrain = new THREE.Mesh(new THREE.PlaneGeometry(1e3, 1e3), terrainMaterial);
terrain.renderOrder = -20;
terrain.rotation.x = -Math.PI / 2;
terrain.position.set(0, -0.12, 180);
scene.add(terrain);
function placeGroundFrame(data){
 const y=SceneCore.displayGroundHeight(data,0,0,mapMode);
 ego.position.y=y-egoGroundMin+.012;ground.position.y=y-.05;terrain.position.y=y-.12;egoShadow.position.y=y+.005;
 return y;
}
const roadSurfaceGroup = new THREE.Group();
scene.add(roadSurfaceGroup);
const ribbonGroup = new THREE.Group();
scene.add(ribbonGroup);
const pixelHealth = new SceneCore.SceneHealth();
const pixelSceneGroup = new THREE.Group();
scene.add(pixelSceneGroup);
function renderPixelScene(s) {
  var _a, _b, _c, _d, _e, _f, _g, _h, _i;
  const oldKey = pixelSceneGroup.userData.key;
  const key = (s == null ? void 0 : s.available) ? JSON.stringify([s.capture_key, s.vertices, (_a = s.objects) == null ? void 0 : _a.length, (_c = (_b = s.depth_surface) == null ? void 0 : _b.triangles) == null ? void 0 : _c.length, layers.depth, !!(surroundingsLayer && surroundingsLayer.available), quality]) : "none";
  if (key === oldKey) return;
  pixelSceneGroup.userData.key = key;
  pixelSceneGroup.children.slice().forEach((o) => {
    var _a2, _b2;
    pixelSceneGroup.remove(o);
    (_a2 = o.geometry) == null ? void 0 : _a2.dispose();
    (_b2 = o.material) == null ? void 0 : _b2.dispose();
  });
  if (!(s == null ? void 0 : s.available)) return;
  if (s.vertices.length && s.triangles.length) {
    const geo = new THREE.BufferGeometry();
    const v = [];
    const colors = [];
    const baseR = night ? 0.13 : 0.22;
    const baseG = night ? 0.18 : 0.28;
    const baseB = night ? 0.23 : 0.35;
    for (const p of s.vertices) {
      const q = SceneCore.renderPoint(p);
      v.push(q[0], q[1] + 8e-3, q[2]);
      const distRatio = Math.min(1.0, Math.max(0.0, (q[2] - 30) / 35));
      const fade = 1.0 - distRatio * 0.72;
      colors.push(baseR * fade, baseG * fade, baseB * fade);
    }
    geo.setAttribute("position", new THREE.Float32BufferAttribute(v, 3));
    geo.setAttribute("color", new THREE.Float32BufferAttribute(colors, 3));
    geo.setIndex([].concat(...s.triangles));
    const mat = new THREE.MeshBasicMaterial({ vertexColors: true, side: THREE.DoubleSide, transparent: true, opacity: 0.72, depthWrite: false });
    const mesh2 = new THREE.Mesh(geo, mat);
    mesh2.renderOrder = -5;
    pixelSceneGroup.add(mesh2);
  }
  if (layers.depth && !(surroundingsLayer && surroundingsLayer.available) && ((_f = (_e = s.depth_surface) == null ? void 0 : _e.triangles) == null ? void 0 : _f.length)) {
    const ds = s.depth_surface, g = new THREE.BufferGeometry(), v = [], colors = [];
    for (const p of ds.vertices) {
      const q = SceneCore.renderPoint(p);
      v.push(q[0], q[1] + 0.02, q[2]);
      const h = Math.min(1, Math.max(0, (-p[2] - 0.1) / 2.2));
      colors.push(0.92 - h * 0.65, 0.48 + h * 0.32, 0.18 + h * 0.72);
    }
    g.setAttribute("position", new THREE.Float32BufferAttribute(v, 3));
    g.setAttribute("color", new THREE.Float32BufferAttribute(colors, 3));
    g.setIndex(ds.triangles.slice(0, mcuDisplay ? 256 : 1024).reduce((a, t) => a.concat(t), []));
    g.computeVertexNormals();
    pixelSceneGroup.add(new THREE.Mesh(g, new THREE.MeshLambertMaterial({ vertexColors: true, side: THREE.DoubleSide, transparent: true, opacity: 0.80, depthWrite: false })));
  }
  for (const f of s.features || []) if (f.kind === "curb_candidate" && f.height_supported) {
    const a = SceneCore.renderPoint(f.pts[0]), b = SceneCore.renderPoint(f.pts[1]), g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.Float32BufferAttribute([a[0], -(((_g = f.ground_z) == null ? void 0 : _g[0]) || 0), a[2], b[0], -(((_h = f.ground_z) == null ? void 0 : _h[1]) || 0), b[2], a[0], a[1], a[2], b[0], b[1], b[2]], 3));
    g.setIndex([0, 1, 2, 1, 3, 2]);
    g.computeVertexNormals();
    pixelSceneGroup.add(new THREE.Mesh(g, new THREE.MeshLambertMaterial({ color: 0xe2a83b, side: THREE.DoubleSide })));
  }
  for (const kind of ["curb_candidate", "marking"]) {
    const coords = [];
    for (const f of s.features) if (f.kind === kind) for (const p of f.pts) {
      const q = SceneCore.renderPoint(p);
      coords.push(q[0], q[1] + 0.06, q[2]);
    }
    if (coords.length) {
      const geo = new THREE.BufferGeometry();
      geo.setAttribute("position", new THREE.Float32BufferAttribute(coords, 3));
      const mat = new THREE.LineBasicMaterial({ color: kind === "marking" ? 15261627 : 14399087, transparent: true, opacity: 0.8, depthWrite: false });
      pixelSceneGroup.add(new THREE.LineSegments(geo, mat));
    }
  }
  if (layers.depth && !(surroundingsLayer && surroundingsLayer.available) && ((_i = s.depth_points) == null ? void 0 : _i.length)) {
    const coords = [], colors = [];
    const maxPts = mcuDisplay ? 160 : 300;
    for (const p of s.depth_points.slice(0, maxPts)) {
      const q = SceneCore.renderPoint(p);
      coords.push(...q);
      const range = Math.max(0,Math.min(1,(p[0]-2)/53));
      const color = new THREE.Color().setHSL(.02+.62*range,.9,.6);
      colors.push(color.r,color.g,color.b);
    }
    const geo = new THREE.BufferGeometry();
    geo.setAttribute("position", new THREE.Float32BufferAttribute(coords, 3));
    geo.setAttribute("color", new THREE.Float32BufferAttribute(colors, 3));
    const depthDots = new THREE.Points(geo, new THREE.PointsMaterial({ vertexColors: true, size: mcuDisplay ? 3 : 4, sizeAttenuation: false, transparent: true, opacity: 0.72, depthWrite: false, depthTest: false }));
    depthDots.renderOrder = 20;
    pixelSceneGroup.add(depthDots);
  }
}
function buildRibbonGeometry(pts, widthM, yOffset = 0.025) {
  const v = [], uvs = [], indices = [];
  const valid = pts.slice(0, 128);
  if (valid.length < 2) return null;
  let distAcc = 0;
  for (let i = 0; i < valid.length; i++) {
    const p = SceneCore.renderPoint(valid[i]);
    const prev = SceneCore.renderPoint(valid[Math.max(0, i - 1)]);
    const next = SceneCore.renderPoint(valid[Math.min(valid.length - 1, i + 1)]);
    if (i > 0) {
      const prevActual = SceneCore.renderPoint(valid[i - 1]);
      distAcc += Math.hypot(p[0] - prevActual[0], p[2] - prevActual[2]);
    }
    const dx = next[0] - prev[0], dz = next[2] - prev[2], len = Math.hypot(dx, dz) || 1;
    const nx = dz / len * (widthM * 0.5), nz = -(dx / len) * (widthM * 0.5);
    v.push(p[0] - nx, p[1] + yOffset, p[2] - nz, p[0] + nx, p[1] + yOffset, p[2] + nz);
    uvs.push(0, distAcc, 1, distAcc);
    if (i > 0) {
      const k = (i - 1) * 2;
      indices.push(k, k + 1, k + 2, k + 1, k + 3, k + 2);
    }
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute("position", new THREE.Float32BufferAttribute(v, 3));
  geo.setAttribute("uv", new THREE.Float32BufferAttribute(uvs, 2));
  geo.setIndex(indices);
  return geo;
}
function buildDrivableCorridor(edges, path) {
  roadSurfaceGroup.children.slice().forEach((o) => {
    var _a, _b;
    roadSurfaceGroup.remove(o);
    (_a = o.geometry) == null ? void 0 : _a.dispose();
    (_b = o.material) == null ? void 0 : _b.dispose();
  });
  let leftPts = null, rightPts = null;
  if (edges.length >= 2 && edges[0].pts.length >= 4 && edges[1].pts.length >= 4) {
    leftPts = edges[0].pts;
    rightPts = edges[1].pts;
  } else if (path.length >= 4) {
    leftPts = path.map((p) => [p[0], p[1] - 3.6, p[2] || 0]);
    rightPts = path.map((p) => [p[0], p[1] + 3.6, p[2] || 0]);
  }
  if (!leftPts || !rightPts) return;
  const extend = (pts) => {
    const a = pts[0], b = pts[1], dx = Math.max(1, b[0] - a[0]);
    return [[-18, a[1] - (a[0] + 18) * (b[1] - a[1]) / dx, a[2] || 0], ...pts];
  };
  leftPts = extend(leftPts);
  rightPts = extend(rightPts);
  const count = Math.min(leftPts.length, rightPts.length, 64);
  const v = [], indices = [];
  for (let i = 0; i < count; i++) {
    const pl = SceneCore.renderPoint(leftPts[i]);
    const pr = SceneCore.renderPoint(rightPts[i]);
    v.push(pl[0], pl[1] + 8e-3, pl[2], pr[0], pr[1] + 8e-3, pr[2]);
    if (i > 0) {
      const k = (i - 1) * 2;
      indices.push(k, k + 1, k + 2, k + 1, k + 3, k + 2);
    }
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute("position", new THREE.Float32BufferAttribute(v, 3));
  geo.setIndex(indices);
  const mat = new THREE.MeshBasicMaterial({
    color: night ? 3490381 : 6582651,
    transparent: false,
    opacity: 1,
    side: THREE.DoubleSide,
    depthWrite: true
  });
  mat.color.convertSRGBToLinear();
  if (surfaceStencil) Object.assign(mat, { stencilWrite: true, stencilRef: 1, stencilFunc: THREE.AlwaysStencilFunc, stencilFuncMask: 255, stencilWriteMask: 255, stencilFail: THREE.KeepStencilOp, stencilZFail: THREE.KeepStencilOp, stencilZPass: THREE.ReplaceStencilOp });
  const surface = new THREE.Mesh(geo, mat);
  surface.renderOrder = -10;
  roadSurfaceGroup.add(surface);
}
function renderSceneRibbons(data, now) {
  data=SceneCore.roadDisplayData(data,mapMode);
  var _a, _b;
  ribbonGroup.children.slice().forEach((o) => {
    var _a2, _b2;
    ribbonGroup.remove(o);
    (_a2 = o.geometry) == null ? void 0 : _a2.dispose();
    (_b2 = o.material) == null ? void 0 : _b2.dispose();
  });
  buildDrivableCorridor([], []);
  if (layers.path && data.path && data.path.length > 1) {
    const isLaneChange = ((_a = data.car) == null ? void 0 : _a.leftBlinker) || ((_b = data.car) == null ? void 0 : _b.rightBlinker);
    const pathGeo = buildRibbonGeometry(data.path, 2.85, 0.022);
    if (pathGeo) {
      const pathColor = (isLaneChange ? new THREE.Color(11032055) : data.driveActive ? new THREE.Color(61695) : new THREE.Color(3718648)).convertSRGBToLinear();
      const pathShader = new THREE.ShaderMaterial({
        transparent: true,
        depthWrite: false,
        side: THREE.DoubleSide,
        polygonOffset: true,
        polygonOffsetFactor: -1,
        polygonOffsetUnits: -2,
        uniforms: {
          uColor: { value: pathColor },
          uTime: { value: now * 3e-3 }
        },
        vertexShader: "\n          varying vec2 vUv;\n          void main(){ vUv = uv; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }\n        ",
        fragmentShader: "\n          uniform vec3 uColor;\n          uniform float uTime;\n          varying vec2 vUv;\n          void main(){\n            float edge = smoothstep(0.0, 0.18, vUv.x) * (1.0 - smoothstep(0.82, 1.0, vUv.x));\n            float distFade = clamp(1.0 - vUv.y / 95.0, 0.0, 1.0);\n            float pulse = 1.0;\n            float centerLine = smoothstep(0.47, 0.5, vUv.x) * (1.0 - smoothstep(0.5, 0.53, vUv.x)) * 0.35;\n            gl_FragColor = vec4(uColor, (edge * 0.42 * pulse + centerLine) * distFade);\n            #include <tonemapping_fragment>\n            #include <encodings_fragment>\n          }\n        "
      });
      ribbonGroup.add(new THREE.Mesh(pathGeo, pathShader));
    }
  }
  if (layers.lanes) {
    for (const l of data.lines || []) {
      const width = l.isEgo ? 0.18 : 0.12;
      const geo = buildRibbonGeometry(l.pts, width, 0.03);
      if (!geo) continue;
      const color = l.isEgo ? night ? 16317180 : 1976635 : night ? 6583435 : 6583435;
      const mat = new THREE.MeshBasicMaterial({
        color,
        transparent: true,
        opacity: l.isEgo ? Math.max(0.55, l.confidence) : Math.max(0.28, l.confidence * 0.65),
        side: THREE.DoubleSide,
        depthWrite: false,
        polygonOffset: true,
        polygonOffsetFactor: -1,
        polygonOffsetUnits: -2
      });
      ribbonGroup.add(new THREE.Mesh(geo, mat));
    }
    for (const e of data.edges || []) {
      const geo = buildRibbonGeometry(e.pts, 0.22, 0.032);
      if (!geo) continue;
      const mat = new THREE.MeshBasicMaterial({
        color: night ? 4674921 : 9741240,
        transparent: true,
        opacity: Math.max(0.3, e.confidence * 0.65),
        side: THREE.DoubleSide,
        depthWrite: false,
        polygonOffset: true,
        polygonOffsetFactor: -1,
        polygonOffsetUnits: -2
      });
      ribbonGroup.add(new THREE.Mesh(geo, mat));
    }
  }
}
const ringGeo = new THREE.RingGeometry(0.95, 1.02, 40);
ringGeo.rotateX(-Math.PI / 2);
const nodes = /* @__PURE__ */ new Map();
const primitiveNodes=new Map(),primitiveRoot=new THREE.Group();scene.add(primitiveRoot);
const primitiveBox=new THREE.BoxGeometry(1,1,1),primitiveCrown=new THREE.SphereGeometry(.5,10,7),primitiveTrunk=new THREE.CylinderGeometry(.12,.18,1,7);
function updateClientPrimitives(data,dt){
 const alive=new Set();
 for(const p of data.clientPrimitives||[]){
  alive.add(p.id);let g=primitiveNodes.get(p.id);
  if(g&&g.userData.kind!==p.kind){primitiveRoot.remove(g);g.traverse(o=>{if(o.material)o.material.dispose();});primitiveNodes.delete(p.id);g=null;}
  if(!g){
   g=new THREE.Group();g.userData.kind=p.kind;g.userData.material=new THREE.MeshLambertMaterial({color:p.kind==='tree'||p.kind==='shrub'?0x496d48:p.kind==='building'?0x899291:0x9b987d,transparent:true,opacity:.8});
   const crown=p.kind==='tree'||p.kind==='shrub';g.add(new THREE.Mesh(crown?primitiveCrown:primitiveBox,g.userData.material));
   if(p.kind==='tree'){const trunk=new THREE.Mesh(primitiveTrunk,new THREE.MeshLambertMaterial({color:0x665440,transparent:true}));g.add(trunk);}
   primitiveRoot.add(g);primitiveNodes.set(p.id,g);
  }
  const size=p.size,shape=g.children[0];shape.scale.set(size[0],p.kind==='tree'?size[1]*.7:size[1],size[2]);shape.position.y=p.kind==='tree'?size[1]*.65:size[1]*.5;
  if(p.kind==='tree'){g.children[1].scale.y=size[1]*.45;g.children[1].position.y=size[1]*.225;g.children[1].material.opacity=p.opacity;}
  const z=p.z,target=new THREE.Vector3(-p.x,SceneCore.groundHeight(data,p.x,z),z);
  g.position.copy(target);
  g.rotation.y=-p.yaw;g.userData.material.opacity=p.opacity*.8;
 }
 for(const[id,g]of primitiveNodes)if(!alive.has(id)){primitiveRoot.remove(g);g.traverse(o=>{if(o.material)o.material.dispose();});primitiveNodes.delete(id);}
}

let selected = null;
function nodeFor(o) {
  if (nodes.has(o.id)) return nodes.get(o.id);
  const n = new THREE.Group();
  const vehicleMesh = buildVehicleModel(o.cat);
  n.add(vehicleMesh);
  const ring = mesh(n, ringGeo, new THREE.MeshBasicMaterial({ color: 3718648, transparent: true, opacity: 0.55, depthWrite: false, side: THREE.DoubleSide }), 0, 0.025, 0);
  const sh = mesh(n, shadowGeo, shadowMat, 0, 5e-3, 0);
  sh.scale.set(o.cat === "person" ? 1.2 : 2.7, 1, o.cat === "truck" || o.cat === "bus" ? 9.5 : o.cat === "person" ? 1.2 : 5.3);
  const labelEl = document.createElement("div");
  labelEl.style.cssText = "position:absolute;transform:translate(-50%,-100%);padding:3px 8px;border-radius:999px;background:rgba(15,23,42,0.82);backdrop-filter:blur(8px);border:1px solid rgba(148,163,184,0.35);color:#f8fafc;font:650 11px system-ui,-apple-system,sans-serif;white-space:nowrap;box-shadow:0 4px 12px rgba(0,0,0,0.45);";
  labelsContainer.appendChild(labelEl);
  n.userData = { id: o.id, cat: o.cat, data: o, vehicleMesh, ring, labelEl, initialized: false,groundMin:new THREE.Box3().setFromObject(vehicleMesh).min.y };
  scene.add(n);
  nodes.set(o.id, n);
  return n;
}
function releaseSceneNode(n){
 scene.remove(n);const materials=new Set(),geometries=new Set();
 n.traverse(p=>{if(p.geometry&&p.geometry!==ringGeo&&p.geometry!==shadowGeo)geometries.add(p.geometry);if(p.material&&p.material.userData&&p.material.userData.presentationOwned)materials.add(p.material);});
 for(const g of geometries)g.dispose();for(const m of materials)m.dispose();
 if(n.userData.labelEl)n.userData.labelEl.remove();nodes.delete(n.userData.id);
}
let state = {}, received = 0, source = "live", frames = null, frame = 0, paused = false, lastReplay = 0, lastRender = 0, packetKey = "", latest = { objects: [], lines: [], edges: [], structures: [], path: [], fresh: false }, cameraMode = "follow", night = true;
const actorMemory=new SceneCore.ActorMemory();
const layers = { mapPerception: false, lanes: true, path: true, evidence: true, uncertainty: false, radar: true, pixel: true, depth: true, depthPreview: false, labels: false };
try {
  const selected2 = localStorage.getItem("nap-experimental-pixel-scene");
  layers.pixel = selected2 === null || selected2 === "1";
} catch (e) {
  layers.pixel = true;
}
$("layer-pixel").checked = layers.pixel;
try{layers.mapPerception=localStorage.getItem('nap-map-perception')==='1';}catch(error){}
$('layer-map-perception').checked=layers.mapPerception;
function sceneOverlayEnabled(){return mapMode==='scene'||layers.mapPerception;}
try {
  const savedDepth = localStorage.getItem("nap-layer-depth");
  if (savedDepth !== null) layers.depth = savedDepth === "1";
} catch (e) {}
if ($("layer-depth")) $("layer-depth").checked = layers.depth;
try {
  layers.depthPreview = localStorage.getItem("nap-layer-depth-preview") === "1";
} catch (e) {}
if ($("layer-depth-preview")) $("layer-depth-preview").checked = layers.depthPreview;
try {
  layers.labels = localStorage.getItem("nap-object-labels") === "1";
} catch (e) {
}
$("layer-labels").checked = layers.labels;
labelsContainer.hidden = !layers.labels;
for (const name of Object.keys(layers)) {
  const el = $("layer-" + (name === "depthPreview" ? "depth-preview" : name === "mapPerception" ? "map-perception" : name));
  if (el) el.onchange = (e) => {
    layers[name] = e.target.checked;
    if(name==='mapPerception')try{localStorage.setItem('nap-map-perception',layers.mapPerception?'1':'0');}catch(error){}
    if (name === "labels") {
      labelsContainer.hidden = !layers.labels;
      try {
        localStorage.setItem("nap-object-labels", layers.labels ? "1" : "0");
      } catch (err) {
      }
    }
    if (name === "pixel") try {
      localStorage.setItem("nap-experimental-pixel-scene", layers.pixel ? "1" : "0");
    } catch (e2) {
    }
    if (name === "depth") try {
      localStorage.setItem("nap-layer-depth", layers.depth ? "1" : "0");
    } catch (e2) {
    }
    if (name === "depthPreview") try {
      localStorage.setItem("nap-layer-depth-preview", layers.depthPreview ? "1" : "0");
    } catch (e2) {
    }
    packetKey = "";
  };
}
function setTheme(dark) {
  night = dark;
  document.body.classList.toggle("night", dark);
  terrainMaterial.color.setHex(dark ? 1778719 : 10857886).convertSRGBToLinear();
  scene.background = new THREE.Color(dark ? 526862 : 15593714);
  scene.fog = new THREE.FogExp2(dark ? 526862 : 15593714, 65e-4);
  groundMat.color.setHex(dark ? 526862 : 14870768).convertSRGBToLinear();
  scene.fog.color.convertSRGBToLinear();
  hemi.intensity = dark ? 0.65 : 0.75;
  sun.intensity = dark ? 0.85 : 1;
  packetKey = "";
  try {
    localStorage.setItem("nap-spatial-theme", dark ? "night" : "day");
  } catch (e) {
  }
}
setTheme(localStorage.getItem("nap-spatial-theme") !== "day");
$("theme").onclick = () => setTheme(!night);
let cameraSelectionMade = false;
const followCameraButton = document.querySelector('[data-camera="follow"]');
if (followCameraButton) {
  const surroundingsButton = document.createElement('button');
  surroundingsButton.type = 'button';
  surroundingsButton.className = followCameraButton.className;
  surroundingsButton.dataset.camera = 'surroundings';
  surroundingsButton.textContent = 'Surroundings';
  followCameraButton.parentNode.insertBefore(surroundingsButton, followCameraButton);
}
function setCamera(mode, reset = false) {
  cameraMode = mode;
  perspectiveCamera.fov = mode === 'surroundings' ? 26 : 42;
  perspectiveCamera.updateProjectionMatrix();
  ego.visible = mode !== 'surroundings';
  camera = mode === "top" ? birdCamera : perspectiveCamera;
  controls.object = camera;
  controls.enabled = mode !== "follow";
  controls.maxPolarAngle = mode === "surroundings" ? Math.PI / 2 : Math.PI * .485;
  controls.enableRotate = mode === "free" || mode === "surroundings";
  controls.screenSpacePanning = mode !== "top";
  controls.mouseButtons.LEFT = mode === "top" ? THREE.MOUSE.PAN : THREE.MOUSE.ROTATE;
  controls.touches.ONE = mode === "top" ? THREE.TOUCH.PAN : THREE.TOUCH.ROTATE;
  document.querySelectorAll("[data-camera]").forEach((b) => b.classList.toggle("active", b.dataset.camera === mode));
  $("hint").hidden = mode === "follow";
  if (mode === "free") {
    controls.target.set(0, 1, 16);
    camera.position.set(0, 8.5, -13.5);
  } else if (mode === "follow") {
    camera.position.set(0, 9, -17);
    controls.target.set(0, 0.8, 11);
  } else {
    camera.zoom = 1;
    camera.updateProjectionMatrix();
    camera.position.set(0, 62, 10);
    controls.target.set(0, 0, 10);
  }
  const sensorHeight = surroundingsLayer && surroundingsLayer.current ? surroundingsLayer.current.view_matrix[13] : 1.22;
  const preset = mode === 'surroundings' ? {up:[0,1,0], position:[0,Math.max(.7,Math.min(2,sensorHeight)),0], target:[0,Math.max(.7,Math.min(2,sensorHeight)),25]} : SceneCore.cameraPreset(mode);
  camera.up.set(...preset.up);
  camera.position.set(...preset.position);
  controls.target.set(...preset.target);
  camera.lookAt(controls.target);
  controls.update();
}
setCamera("follow");
document.querySelectorAll("[data-camera]").forEach((b) => b.onclick = () => { cameraSelectionMade = true; setCamera(b.dataset.camera, true); });
$("center").onclick = () => {
  selected = null;
  $("selection").style.display = "none";
  setCamera(cameraMode, true);
};
$("fullscreen").onclick = () => {
  var _a, _b;
  if (document.fullscreenElement) document.exitFullscreen();
  else (_b = (_a = document.documentElement).requestFullscreen) == null ? void 0 : _b.call(_a);
};
function resize() {
  renderer.setSize(innerWidth, innerHeight);
  perspectiveCamera.aspect = innerWidth / innerHeight;
  perspectiveCamera.fov = innerWidth < 650 ? 50 : 42;
  perspectiveCamera.updateProjectionMatrix();
  birdCamera.left = -22 * innerWidth / innerHeight;
  birdCamera.right = 22 * innerWidth / innerHeight;
  birdCamera.top = 22;
  birdCamera.bottom = -22;
  birdCamera.updateProjectionMatrix();
}
addEventListener("resize", resize);
resize();
let sse=null,lastStreamMessage=0,streamStarted=0,fallbackPending=false,nextFallback=0;
function connectStream(){
  if(sse||document.hidden||source!=="live"||typeof EventSource==="undefined")return;
  const stream=new EventSource("/api/state/stream");sse=stream;streamStarted=performance.now();
  stream.onmessage=e=>{
    if(sse!==stream||source!=="live")return;
    try{const value=JSON.parse(e.data);if(!value||typeof value!=="object")return;
      state=value;received=performance.now();lastStreamMessage=received;
    }catch(error){}
  };
  stream.onerror=()=>{
    if(sse!==stream)return;
    stream.close();sse=null;setTimeout(connectStream,1500);
  };
}
connectStream();
async function poll(){
  const now=performance.now(),streamFresh=lastStreamMessage>0&&now-lastStreamMessage<900;
  // An EventSource object may be connecting or silently stalled. Only actual
  // messages suppress fallback; never overlap requests or catch up in bursts.
  if(source==="live"&&!document.hidden&&!streamFresh&&!fallbackPending&&now>=nextFallback){
    nextFallback=now+500;fallbackPending=true;
    const began=now,controller=new AbortController(),timer=setTimeout(()=>controller.abort(),1000);
    try{
      const response=await fetch("/api/state?view=world3d",{cache:"no-store",signal:controller.signal});
      if(response.ok){const value=await response.json();
        // A delayed HTTP response must not replace a newer streamed snapshot.
        if(received<=began&&value&&typeof value==="object"){state=value;received=performance.now();}
      }
    }catch(error){}finally{clearTimeout(timer);fallbackPending=false;}
  }
  if(sse&&now-Math.max(streamStarted,lastStreamMessage)>5000){
    sse.close();sse=null;setTimeout(connectStream,1500);
  }
  setTimeout(poll,250);
}
poll();
document.addEventListener("visibilitychange",()=>{
  if(document.hidden){if(sse)sse.close();sse=null;lastStreamMessage=0;}
  else{nextFallback=0;connectStream();}
});
function applySnapshot(data, now) {
  const alive = /* @__PURE__ */ new Set();
  for (const o of data.objects.slice(0, 48)) {
    if (o.source !== "vision" && o.source !== "fused" && o.source !== "pixel-experimental" && !layers.radar) continue;
    alive.add(o.id);
    const n = nodeFor(o);
    if (n.userData.cat !== o.cat) {
      const position=n.position.clone(),rotation=n.rotation.clone();
      releaseSceneNode(n);const replacement=nodeFor(o);replacement.position.copy(position);replacement.rotation.copy(rotation);replacement.userData.initialized=true;
    } else {
      n.userData.data = o;
    }
  }
  for (const [id, n] of nodes) {
    if (!alive.has(id)) {
      if (!n.userData.vanishAt) n.userData.vanishAt = now;
      if (now >= n.userData.vanishAt) {
        releaseSceneNode(n);
        if (selected === id) {
          selected = null;
          $("selection").style.display = "none";
        }
      }
    } else {
      delete n.userData.vanishAt;
    }
  }
  renderSceneRibbons(data, now);
  renderPixelScene(sceneOverlayEnabled()?data.experimental:{...data.experimental,available:false,vertices:[],triangles:[],features:[]});
}
const mapAnchor = new SceneCore.MapAnchor(), mapRoot = new THREE.Group();
let mapStore=null;try{mapStore=localStorage;}catch(error){}
const mapMemory=new SceneCore.MapViewMemory(mapStore);
let savedMapShowing=false,nextMapSave=0,savedCameraReturn=null;
addEventListener('pagehide',()=>mapMemory.flush(performance.now()));

scene.add(mapRoot);
mapRoot.scale.x = -1;
mapRoot.visible = false;
const mapRoadMaterial = mapSurfaceMaterial(new THREE.MeshBasicMaterial({ color: 1976635, toneMapped: false, side: THREE.DoubleSide, depthWrite: true }));
const mapParkingMaterial = mapSurfaceMaterial(new THREE.MeshBasicMaterial({ color: 1515568, toneMapped: false, side: THREE.DoubleSide, depthWrite: true }));
const mapLineMaterial = mapSurfaceMaterial(new THREE.LineDashedMaterial({ color: 4674921, transparent: true, opacity: 0.65, dashSize: 2.2, gapSize: 2 }));
let mapMode = localStorage.getItem("nap-spatial-map-mode") === "map" ? "map" : "scene", builtMap = "", mapAttribution = "";
function mapModeLabel() {
  const labels = { map: "Map", scene: "Scene" };
  $("map-mode").textContent = labels[mapMode];
  $("map-mode").classList.toggle("active", mapMode !== "scene");
}
mapModeLabel();
$("map-mode").onclick = () => {
  mapMode = mapMode === "map" ? "scene" : "map";
  packetKey = "";
  localStorage.setItem("nap-spatial-map-mode", mapMode);
  mapModeLabel();
};
function buildMap(payload, layer, alignment={}) {
  const laneWidth = Number.isFinite(alignment.displayLaneWidthM) ? Math.round(alignment.displayLaneWidthM*4)/4 : null;
  const laneKey = laneWidth === null ? '' : ':'+alignment.matchedWay+':'+laneWidth;
  const id = payload.geometry_id + ":" + layer + ":" + (night ? "n" : "d") + laneKey;
  if (builtMap === id) return;
  mapRoot.children.slice().forEach((o) => {
    var _a;
    mapRoot.remove(o);
    (_a = o.geometry) == null ? void 0 : _a.dispose();
    if (o.userData.ownedMaterial) o.material.dispose();
  });
  mapRoadMaterial.color.setHex(night ? 5792621 : 6846079).convertSRGBToLinear();
  mapParkingMaterial.color.setHex(night ? 3950672 : 11582144).convertSRGBToLinear();
  const v = [], indices = [], pv = [], pIndices = [], center = [], laneMarks = [];
  for (const r of payload.roads.slice(0, 160)) {
    if ((r.layer || 0) !== layer) continue;
    const pts = (r.points || []).filter((p) => Array.isArray(p) && p.length >= 2 && p.every(Number.isFinite) && Math.abs(p[0]) < 600 && Math.abs(p[1]) < 600).slice(0, 256);
    if (pts.length < 2) continue;
    const isPark = !!r.is_parking;
    const mappedWidth = Number.isFinite(r.width_m) ? Math.max(3.2, Math.min(34, r.width_m)) : 5.8;
    // Model width adjusts only the matched roadway, never buildings/other roads.
    const width = laneWidth !== null && String(r.way_id) === alignment.matchedWay && Number.isInteger(r.lanes_mapped) && r.lanes_mapped > 0 ? Math.max(mappedWidth*.8,Math.min(mappedWidth*1.25,laneWidth*r.lanes_mapped)) : mappedWidth;
    const targetV = isPark ? pv : v;
    const targetIdx = isPark ? pIndices : indices;
    const start = targetV.length / 3;
    pts.forEach((p, i) => {
      const a = pts[Math.max(0, i - 1)], b = pts[Math.min(pts.length - 1, i + 1)], dx = b[0] - a[0], dz = b[1] - a[1], len = Math.hypot(dx, dz) || 1;
      const nx = dz / len * (width / 2), nz = -(dx / len) * (width / 2);
      targetV.push(p[0] - nx, -0.018, p[1] - nz, p[0] + nx, -0.018, p[1] + nz);
      if (i) {
        const k = start + (i - 1) * 2;
        targetIdx.push(k, k + 1, k + 2, k + 1, k + 3, k + 2);
      }
    });
    {
      if (!r.oneway) for (let i = 1; i < pts.length; i++) center.push(pts[i - 1][0], 6e-3, pts[i - 1][1], pts[i][0], 6e-3, pts[i][1]);
      const count = Number.isInteger(r.lanes_mapped) ? r.lanes_mapped : 0;
      for (let lane = 1; lane < count; lane++) {
        if (!r.oneway && lane === count / 2) continue;
        const offset = -width / 2 + lane * width / count;
        for (let i = 1; i < pts.length; i++) {
          const a = pts[i - 1], b = pts[i], dx = b[0] - a[0], dz = b[1] - a[1], len = Math.hypot(dx, dz) || 1;
          laneMarks.push(a[0] + dz / len * offset, 8e-3, a[1] - dx / len * offset, b[0] + dz / len * offset, 8e-3, b[1] - dx / len * offset);
        }
      }
    }
  }
  if (v.length) {
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.Float32BufferAttribute(v, 3));
    g.setIndex(indices);
    const m = new THREE.Mesh(g, mapRoadMaterial);
    m.frustumCulled = false;
    mapRoot.add(m);
  }
  if (pv.length) {
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.Float32BufferAttribute(pv, 3));
    g.setIndex(pIndices);
    const m = new THREE.Mesh(g, mapParkingMaterial);
    m.frustumCulled = false;
    mapRoot.add(m);
  }
  if (center.length) {
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.Float32BufferAttribute(center, 3));
    const l = new THREE.LineSegments(g, mapLineMaterial);
    l.computeLineDistances();
    l.frustumCulled = false;
    mapRoot.add(l);
  }
  if (laneMarks.length) {
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.Float32BufferAttribute(laneMarks, 3));
    const mat = mapSurfaceMaterial(new THREE.LineDashedMaterial({ color: 11845317, dashSize: 3, gapSize: 5, transparent: true, opacity: 0.7 }));
    const line = new THREE.LineSegments(g, mat);
    line.computeLineDistances();
    line.userData.ownedMaterial = true;
    mapRoot.add(line);
  }
  for (const control of (payload.controls || []).slice(0, 32)) {
    if ((control.layer || 0) !== layer || !Array.isArray(control.xy)) continue;
    const mat = new THREE.MeshBasicMaterial({ color: control.type === "stop_mapped" ? 14125936 : 11909556, side: THREE.DoubleSide });
    const mark = new THREE.Mesh(new THREE.CylinderGeometry(0.65, 0.65, 0.15, control.type === "stop_mapped" ? 8 : 12), mat);
    mark.position.set(control.xy[0], 0.12, control.xy[1]);
    mark.userData.ownedMaterial = true;
    mapRoot.add(mark);
  }
  for (const j of (payload.junctions || []).slice(0, 48)) {
    if ((j.layer || 0) !== layer || !Array.isArray(j.xy)) continue;
    const m = new THREE.Mesh(new THREE.CylinderGeometry(3.4, 3.4, 0.015, 20), mapRoadMaterial);
    m.position.set(j.xy[0], -0.016, j.xy[1]);
    mapRoot.add(m);
  }
  mapAttribution = payload.attribution || "Map: OpenStreetMap contributors";
  builtMap = id;
  mapRoot.userData.placed = false;
}
async function mapFetch(kind) {
  if (source === "live" && !document.hidden && mapMode !== "scene") {
    try {
      const controller = new AbortController(), timer = setTimeout(() => controller.abort(), 1500);
      try {
        const r = await fetch("/api/world/" + kind + (kind === "map" && mapAnchor.geometry ? "?geometry_id="+encodeURIComponent(mapAnchor.geometry.geometry_id) : ""), { cache: "no-store", signal: controller.signal });
        if (r.ok) {
          const p = await r.json();
          if (kind === "map") {if(!p.geometry_unchanged){mapAnchor.geometryUpdate(p, performance.now());mapMemory.seed(p,Date.now(),performance.now());}}
          else mapAnchor.poseUpdate(p, performance.now());
        }
      } finally {
        clearTimeout(timer);
      }
    } catch (e) {
    }
  }
  setTimeout(() => mapFetch(kind), kind === "map" ? (savedMapShowing?5000:2000) : (savedMapShowing?1000:250));
}
mapFetch("map");
mapFetch("pose");
let previewGeometry = "";
function mapPreview(g, visible) {
  const box2 = $("map-preview");
  box2.hidden = visible || mapMode === "scene" || !g || selected !== null;
  if (box2.hidden) return;
  if (previewGeometry === g.geometry_id + ":" + night) return;
  previewGeometry = g.geometry_id + ":" + night;
  const cvs = $("map-preview-canvas"), c = cvs.getContext("2d"), pts = [].concat(...g.roads.map((r) => r.points || [])).filter((p) => Array.isArray(p) && p.length === 2 && p.every(Number.isFinite));
  if (!pts.length) return;
  const minX = Math.min(...pts.map((p) => p[0])), maxX = Math.max(...pts.map((p) => p[0])), minY = Math.min(...pts.map((p) => p[1])), maxY = Math.max(...pts.map((p) => p[1]));
  const scale = Math.min(176 / Math.max(1, maxX - minX), 110 / Math.max(1, maxY - minY));
  c.clearRect(0, 0, 200, 140);
  c.strokeStyle = night ? "#9aadb7" : "#607580";
  c.lineWidth = 2;
  for (const r of g.roads) {
    c.beginPath();
    r.points.forEach((p, i) => {
      const x = 12 + (p[0] - minX) * scale, y = 125 - (p[1] - minY) * scale;
      i ? c.lineTo(x, y) : c.moveTo(x, y);
    });
    c.stroke();
  }
  c.fillStyle = c.strokeStyle;
  c.font = "11px system-ui";
  c.fillText("N \u2191", 170, 14);
}
let visualAnchorLosses = 0, visualLastAnchor = false, relativeTrafficShowing = false, relativeSessionActive=false, relativeSessionScope='';
function mapAgeLabel(seconds){
  if(seconds<60)return 'just now';
  if(seconds<3600)return Math.floor(seconds/60)+' min ago';
  if(seconds<86400)return Math.floor(seconds/3600)+' hr ago';
  return Math.floor(seconds/86400)+' days ago';
}
function mapTick(now, dt) {
  const live=mapAnchor.frame(now),wasSaved=savedMapShowing;
  if(live.valid&&now>=nextMapSave){mapMemory.capture(live,Date.now(),now);nextMapSave=now+1000;}
  const saved=!live.valid?mapMemory.frame():null,m=live.valid?live:saved||live;
  if (mapMode === "map" && visualLastAnchor && !live.valid) visualAnchorLosses++;
  visualLastAnchor = mapMode === "map" && live.valid;
  const recentTraffic=latest.objects.some(o=>Number.isFinite(o.presentationAgeMs)&&o.presentationAgeMs<1000)||(latest.clientPrimitives||[]).some(p=>p.opacity>0);
  const scope=source+':'+mapMode+':'+sceneOverlayEnabled()+':'+(state.perception&&state.perception.session_id||'');
  if(scope!==relativeSessionScope||live.valid){relativeSessionActive=false;relativeSessionScope=scope;}
  if(!live.valid&&recentTraffic&&sceneOverlayEnabled())relativeSessionActive=true;
  // Hold the presentation frame, never the detections. A missed observation
  // must not fly the camera to unrelated saved roads and back again.
  const trafficState=SceneCore.trafficLayerState(live.valid,!!saved,recentTraffic,sceneOverlayEnabled(),relativeSessionActive);
  relativeTrafficShowing=source==='live'&&mapMode==='map'&&trafficState.relativeOnly;
  savedMapShowing=source==='live'&&mapMode==='map'&&trafficState.showSaved;
  if(savedMapShowing&&!wasSaved&&!cameraSelectionMade&&cameraMode==='follow'){
    savedCameraReturn=cameraMode;setCamera('top');camera.position.set(0,62,0);controls.target.set(0,0,0);camera.zoom=.8;camera.updateProjectionMatrix();camera.lookAt(controls.target);controls.update();
  }
  if(!savedMapShowing&&wasSaved&&savedCameraReturn){if(!cameraSelectionMade)setCamera(savedCameraReturn);savedCameraReturn=null;}
  if(savedMapShowing&&!wasSaved)mapMemory.flush(now);
  const visible=source==='live'&&mapMode!=='scene'&&(live.valid||savedMapShowing);
  const mapDisplayState=savedMapShowing?'saved':visible?'live':'waiting';
  if(document.body.dataset.mapState!==mapDisplayState)document.body.dataset.mapState=mapDisplayState;
  mapRoot.visible=visible;
  roadSurfaceGroup.visible=false;
  ribbonGroup.visible=!savedMapShowing&&sceneOverlayEnabled();
  pixelSceneGroup.visible=!savedMapShowing&&sceneOverlayEnabled()&&layers.pixel;
  for(const n of nodes.values()){n.visible=!savedMapShowing&&sceneOverlayEnabled();if(savedMapShowing&&n.userData.labelEl)n.userData.labelEl.style.display='none';}
  if(savedMapShowing){$('selection').style.display='none';if(surroundingsLayer&&surroundingsLayer.mesh)surroundingsLayer.mesh.visible=false;}
  if (visible) {
    buildMap(m.geometry,m.layer,m);
    // Hidden foreground geometry must not hide cached roads in low graphics mode.
    if (!surfaceStencil) for (const node of mapRoot.children) {
      if (node.material===mapRoadMaterial||node.material===mapParkingMaterial||node.material===mapLineMaterial||node.isLineSegments) node.visible=true;
    }
    const a=m.bearing*Math.PI/180,c=Math.cos(a),sn=Math.sin(a),target=new THREE.Vector3(m.offset[0]*c-m.offset[1]*sn,0,-m.offset[0]*sn-m.offset[1]*c);
    // MapAnchor already filters the common pose. A second render-clock
    // filter makes translation and heading lag again on slower displays.
    mapRoot.position.copy(target);mapRoot.rotation.y=a;mapRoot.userData.placed=true;
  }
  mapPreview(m.geometry,visible);
  $('map-status').textContent=mapMode==='scene'?'Map layer off':source!=='live'?'Replay · map layer off':relativeTrafficShowing?'Camera traffic · geographic map unanchored':savedMapShowing?'Last known location · '+mapAgeLabel(m.age)+' · position frozen':visible?(m.source==='tesla_mcu_can'?'MCU position':'Comma GPS')+' · '+(m.coasting?'motion hold':m.matchTrusted?'visual road alignment':'road match uncertain')+' · '+(m.laneReason||'lane unknown'):'Map unanchored · '+m.reason.split('_').join(' ');
  $('map-attribution').textContent=visible?mapAttribution:!$('map-preview').hidden?m.geometry.attribution||'© OpenStreetMap contributors':'';
}

let cleanView = false;
try {
  cleanView = localStorage.getItem("nap-clean-view") === "1";
} catch (e) {
}
function applyCleanView() {
  document.body.classList.toggle("clean-screen", cleanView);
  $("clean-screen").textContent = cleanView ? "Show controls" : "Clean view";
  $("clean-screen").setAttribute("aria-pressed", String(cleanView));
}
$("clean-screen").onclick = () => {
  cleanView = !cleanView;
  try {
    localStorage.setItem("nap-clean-view", cleanView ? "1" : "0");
  } catch (e) {
  }
  applyCleanView();
};
applyCleanView();
let depthPreviewKey = "";
let lastDepthAvailableTime = 0;
function depthTick(s, elapsed) {
  const d = SceneCore.depthFrame(s, elapsed), box2 = $("depth-preview"), status = $("depth-status");
  const visible = sceneOverlayEnabled() && layers.depthPreview;
  if (d.available) {
    lastDepthAvailableTime = performance.now();
  }
  const keepShowing = (performance.now() - lastDepthAvailableTime) < 800;
  if (box2) box2.hidden = !visible || (!d.available && !keepShowing);
  if (status) status.textContent = !layers.depth ? "Depth display off" : d.available ? (s == null ? void 0 : s.depth_fit) ? "3D depth overlay · " + ((s.depth_points || []).length) + " samples · " + (((s.depth_surface && s.depth_surface.triangles) || []).length) + " surface faces · near=orange / far=blue · estimated, see-through" : "Depth running · relative image only; 3D scale not validated" : "Depth: " + d.reason.split("_").join(" ") + (d.reason === "depth_model_off" ? " · select Combined road + depth on Pixel" : "");
  const c = s == null ? void 0 : s.calibration;
  const cal = $("calibration-status");
  if (cal) cal.textContent = (c == null ? void 0 : c.available) ? "Camera: " + (c.saved ? "saved Comma calibration" : "live Comma calibration") + " · " + c.sensor + " · " + c.height_m.toFixed(2) + " m height · pitch " + c.rpy_deg[1].toFixed(2) + "° · yaw " + c.rpy_deg[2].toFixed(2) + "°" : "Camera: waiting for validated Comma calibration";
  if (!visible || (!d.available && !keepShowing)) return;
  if (!d.preview) return;
  const key = JSON.stringify(d.preview);
  if (key === depthPreviewKey) return;
  depthPreviewKey = key;
  const cvs = $("depth-preview-canvas");
  if (!cvs) return;
  const ctx = cvs.getContext("2d");
  cvs.width = d.preview.w;
  cvs.height = d.preview.h;
  const img = ctx.createImageData(cvs.width, cvs.height);
  d.preview.values.forEach((v, i) => {
    img.data[i * 4] = v;
    img.data[i * 4 + 1] = Math.round(v * 0.65);
    img.data[i * 4 + 2] = 255 - v;
    img.data[i * 4 + 3] = 255;
  });
  ctx.putImageData(img, 0, 0);
}
let visualPerfStart = 0, visualPerfFrames = 0, visualRenderTimes = [];
const visualDebug = new URLSearchParams(location.search).get("diagnostics") === "1" ? document.createElement("div") : null;
if (visualDebug) {
  visualDebug.id = "visual-performance";
  visualDebug.style.cssText = "font-size:11px;line-height:1.5;color:var(--muted)";
  document.querySelector(".statuscard").appendChild(visualDebug);
}
function animate(now) {
  var _a, _b, _c, _d, _e, _f, _g, _h, _i, _j, _k, _l, _m, _n, _o, _p, _q, _r, _s, _t, _u, _v, _w, _x, _y, _z;
  requestAnimationFrame(animate);
  if (document.hidden) return;
  if (lastRender && now - lastRender < 1e3 / targetRenderFps - 0.5) return;
  const dt = lastRender ? Math.min(0.1, (now - lastRender) / 1e3) : 0.033;
  lastRender = now;
  const age = received ? now - received : Infinity;
  let data = SceneCore.withExperimental(SceneCore.normalize(age < 1500 ? state : {}, age), state.experimental_pixel_scene, age, layers.pixel&&sceneOverlayEnabled());
  const presentationSequence=String(state.perception&&state.perception.sequence!=null?state.perception.sequence:state.ts)+':'+(data.experimental.capture_key||'');
  const presentationScope=source+':'+(state.perception&&state.perception.session_id||'legacy')+':'+sceneOverlayEnabled();
  actorMemory.observe(sceneOverlayEnabled()?data.objects.map(o=>({...o,label:o.cat,yaw:o.heading*Math.PI/180,position:[o.x,o.up||0,o.z],last_seen_age_ms:(o.observedAge||0)+age+(['vision','fused','pixel-experimental'].includes(o.source)?(state.perception&&state.perception.receive_age_ms||0):0)})):[],presentationSequence,now,presentationScope);
  data={...data,objects:actorMemory.sample(now).map(o=>({...o,cat:o.label,heading:o.yaw*180/Math.PI}))};
  const egoSurfaceY=placeGroundFrame(data);
  if(layers.pixel&&sceneOverlayEnabled())updateClientPrimitives({...data,clientPrimitives:(data.clientPrimitives||[]).slice(0,mcuDisplay?8:24)},dt);else updateClientPrimitives({...data,clientPrimitives:[]},dt);
  const health = pixelHealth.update(state, age, now);
  depthTick(state.experimental_pixel_scene, age);
  if (surroundingsLayer) {
    surroundingsLayer.tick();
    if (surroundingsLayer.available && layers.depth && $("depth-status")) $("depth-status").textContent = surroundingsLayer.status;
  }
  $("pixel-scene-status").textContent = !layers.pixel ? "Off \xB7 visual estimates only" : data.experimental.available ? "Active \xB7 " + (data.experimental.motion_compensated === false ? "camera estimate (no motion feed)" : "motion-corrected estimate") + " \xB7 " + data.experimental.age_ms + " ms \xB7 " + (data.experimental.depth_fit ? "depth ground-scaled" : "depth unscaled") + (data.experimental.triangles.length ? " \xB7 " + data.experimental.triangles.length + " road faces" : " \xB7 no confident road") : "Waiting \xB7 " + (data.experimental.reason || "no fresh scene").split("_").join(" ");
  mapAnchor.updateVehicleState(data.car, data.laneTelemetry);
  const egoBraking = ((_a = data.car) == null ? void 0 : _a.brakePressed) || ((_b = data.car) == null ? void 0 : _b.aEgo) < -0.65;
  const blinkOn = Math.floor(now / 320) % 2 === 0;
  if (ego.userData.brakeBar) ego.userData.brakeBar.material = egoBraking ? rearLampBrake : rearLampIdle;
  if (ego.userData.leftTurn) ego.userData.leftTurn.material = ((_c = data.car) == null ? void 0 : _c.leftBlinker) && blinkOn ? blinkerLamp : rearLampIdle;
  if (ego.userData.rightTurn) ego.userData.rightTurn.material = ((_d = data.car) == null ? void 0 : _d.rightBlinker) && blinkOn ? blinkerLamp : rearLampIdle;
  const key = JSON.stringify([state.ts, (_e = state.perception) == null ? void 0 : _e.session_id, (_f = state.perception) == null ? void 0 : _f.sequence, data.fresh, data.objects.map((o) => o.id), data.lines.length, mapMode, data.experimental.available, data.experimental.capture_key, (_g = data.experimental.triangles) == null ? void 0 : _g.length]);
  if (key !== packetKey) {
    latest = data;
    applySnapshot(data, now);
    packetKey = key;
  }
  for (const n of nodes.values()) {
    const o = n.userData.data, h = Math.min((o.presentationAgeMs||0) / 1e3, 0.25);
    const x=o.x+(o.vx||0)*h,z=o.z+(o.vz||0)*h;
    const target=new THREE.Vector3(-x,SceneCore.displayGroundHeight(data,x,z,mapMode)-(n.userData.groundMin||0)+.012,z);
    if (!n.userData.initialized) {
      n.position.copy(target);
      n.rotation.y = -o.heading * Math.PI / 180;
      n.userData.initialized = true;
    } else {
      n.position.lerp(target, 1 - Math.exp(-16 * dt));
      n.rotation.y += SceneCore.angleDelta(n.rotation.y, -o.heading * Math.PI / 180) * (1 - Math.exp(-9 * dt));
    }
    const vm = n.userData.vehicleMesh;
    if ((_h = vm == null ? void 0 : vm.userData) == null ? void 0 : _h.brakeMeshes) {
      const bMat = o.braking ? rearLampBrake : rearLampIdle;
      for (const bm of vm.userData.brakeMeshes){bm.material=bMat;bm.visible=o.directionKnown;}
    }
    if ((_i = vm == null ? void 0 : vm.userData) == null ? void 0 : _i.bodyMeshes) {
      const pMat = o.cutIn ? cutInPaint : paint;
      for (const bm of vm.userData.bodyMeshes) bm.material = pMat;
    }
    if (o.cat === "person" && ((_j = vm == null ? void 0 : vm.userData) == null ? void 0 : _j.limbs)) {
      const walkSpeed = Math.hypot(o.vx || 0, (((_k = data.car) == null ? void 0 : _k.vEgo) || 0) + (o.vz || 0));
      const swing = walkSpeed > 0.25 ? Math.sin(now * 9e-3) * 0.35 : 0;
      vm.userData.limbs.legL.rotation.x = swing;
      vm.userData.limbs.legR.rotation.x = -swing;
    }
    const opacity=o.presentationOpacity==null?1:o.presentationOpacity;
    if(!n.userData.fadeMaterials)n.userData.fadeMaterials=new Map();
    n.traverse(part=>{if(!part.material)return;const cache=n.userData.fadeMaterials;
      let owned=cache.get(part.material);
      if(!owned){owned=part.material.clone();owned.userData={...owned.userData,presentationBase:part.material.opacity,presentationOwned:true};cache.set(part.material,owned);cache.set(owned,owned);}
      part.material=owned;owned.opacity=owned.userData.presentationBase*opacity;owned.transparent=owned.opacity<.999;owned.depthWrite=owned.opacity>=.999;
    });
    const labelEl = n.userData.labelEl;labelEl.style.opacity=String(opacity);
    if (o.z < (mcuDisplay ? 45 : 90)) {
      const worldPos = n.position.clone().add(new THREE.Vector3(0, o.cat === "truck" ? 2.6 : 2, 0));
      worldPos.project(camera);
      if (worldPos.z > 0 && worldPos.z < 1) {
        const sx = (worldPos.x * 0.5 + 0.5) * innerWidth;
        const sy = (-worldPos.y * 0.5 + 0.5) * innerHeight;
        labelEl.style.display = "block";
        labelEl.style.left = "".concat(sx.toFixed(1), "px");
        labelEl.style.top = "".concat(sy.toFixed(1), "px");
        const icon = o.cat === "person" ? "\u{1F6B6}" : o.cat === "truck" || o.cat === "bus" ? "\u{1F69A}" : "\u{1F697}";
        const warn = o.cutIn ? " \u26A0\uFE0F CUT-IN" : o.braking ? " \u{1F534}" : "";
        labelEl.textContent = "".concat(o.source === "pixel-experimental" ? "Vision est." : o.source === "vision" ? "Pixel" : o.source === "fused" ? "Pixel+radar" : "Comma", " ").concat(icon, " ").concat(Math.round(o.speedMph || 0), " mph \xB7 ").concat(Math.round(o.z), "m \xB7 ").concat(o.laneContext || "unresolved").concat(warn);
        labelEl.style.borderColor = o.cutIn ? "#f59e0b" : o.braking ? "#ef4444" : "rgba(56,189,248,0.45)";
      } else {
        labelEl.style.display = "none";
      }
    } else {
      labelEl.style.display = "none";
    }
  }
  mapTick(now, dt);if(mapRoot.visible)mapRoot.position.y=egoSurfaceY;
  controls.update();
  $("speed").textContent = age < 1500 && Number.isFinite(data.speed) ? Math.round(data.speed * 2.236936) : "\u2014";
  $("status").textContent = state.test_fixture === true ? "Recorded / synthetic test" : age >= 1500 ? "Telemetry unavailable" : mapMode === "map" ? "Map \xB7 Comma localization" : !layers.pixel ? "Scene \xB7 Pixel layer off" : health.phase === "active" ? "Scene \xB7 Pixel models active" : health.phase === "delayed" ? "Scene \xB7 Pixel result delayed" : "Scene \xB7 waiting for Pixel";
  $("dot").className = "dot" + (age < 1500 ? "" : " offline");
  const transport = state.pixel_transport || {}, projection = state.experimental_pixel_scene || {}, trace = projection.trace || {}, exp = data.experimental || {};
  $("pixel-pipeline").hidden = !sceneOverlayEnabled();
  $("pixel-pipeline").textContent = "Vision RX " + ((_m = (_l = transport.raw_objects) != null ? _l : trace.received_objects) != null ? _m : 0) + " boxes \xB7 projected " + ((_n = trace.projected) != null ? _n : 0) + " \xB7 drawn " + [...nodes.values()].filter((n) => n.userData.data.source === "pixel-experimental").length + " \xB7 matched " + (exp.linked || 0) + (layers.pixel ? " \xB7 " + (exp.available ? exp.display_rejected ? exp.display_rejected + " filtered" : "active" : (exp.reason || "waiting").split("_").join(" ")) : " \xB7 experimental layer OFF");
  const pixelCount = [...nodes.values()].filter((n) => ["vision", "fused", "pixel-experimental"].includes(n.userData.data.source)).length;
  $("detail").textContent = "Pixel ".concat(pixelCount, " tracks") + (data.pixelReceived && data.detectorCount !== null ? " / ".concat(data.detectorCount, " detections \xB7 ").concat(data.tentativeCount, " pending") : "") + " \xB7 Comma ".concat(nodes.size - pixelCount, " leads \xB7 ").concat(data.lines.length, " lanes") + (data.unlocatedPixel ? " \xB7 ".concat(data.unlocatedPixel, " image detections not placed") : "");
  if(data.clientScene&&mapMode==='scene'){$('status').textContent=age>=1500?'Telemetry unavailable':data.fresh?'Mac perception · estimated 3D scene':'Mac video gap · waiting for fresh scene';$('detail').textContent='Mac '+nodes.size+' tracks · '+primitiveNodes.size+' observed surroundings · '+data.lines.length+' lanes';$('pixel-pipeline').textContent='Compact Mac scene · no mesh streaming';}
  if(relativeTrafficShowing){$('status').textContent='Camera traffic · relative positions';$('map-status').textContent='Live traffic shown relative to you · map location unavailable';}
  if(savedMapShowing){$('status').textContent='Last known location';$('detail').textContent='Saved roads · waiting for current position';$('speed').textContent='—';$('dot').className='dot offline';}
  const visualRenderStart = performance.now();
  renderer.render(scene, camera);
  visualRenderTimes.push(performance.now() - visualRenderStart);
  if (visualRenderTimes.length > 120) visualRenderTimes.shift();
  visualPerfFrames++;
  if (!visualPerfStart) visualPerfStart = now;
  if (now - visualPerfStart >= 1e3) {
    const sorted = visualRenderTimes.slice().sort((a, b) => a - b), anchor = mapAnchor.frame(now);
    window.NAPVisualDiagnostics = {
      version: 1,
      build: "20261127-map-ground-v1",
      geometryPrecision: renderer.capabilities.precision,
      backgroundDepthWrites: ground.material.depthWrite||terrain.material.depthWrite,
      egoGroundClearanceM: ego.position.y+egoGroundMin-egoSurfaceY,
      experimentalPixel: { enabled: layers.pixel, available: !!((_o = data.experimental) == null ? void 0 : _o.available), reason: (_p = data.experimental) == null ? void 0 : _p.reason, triangles: ((_r = (_q = data.experimental) == null ? void 0 : _q.triangles) == null ? void 0 : _r.length) || 0, depthPoints: ((_t = (_s = data.experimental) == null ? void 0 : _s.depth_points) == null ? void 0 : _t.length) || 0, depthFaces: ((_w = (_v = (_u = data.experimental) == null ? void 0 : _u.depth_surface) == null ? void 0 : _v.triangles) == null ? void 0 : _w.length) || 0, raisedCurbs: (((_x = data.experimental) == null ? void 0 : _x.features) || []).filter((f) => f.height_supported).length },
      updatedAt: Date.now(),
      mcuProfile: mcuDisplay,
      quality,
      mode: mapMode,
      cleanView,
      labels: layers.labels,
      depthPreview: layers.depthPreview,
      cameraMode,
      depth: SceneCore.depthFrame(state.experimental_pixel_scene, age),
      calibration: (_y = state.experimental_pixel_scene) == null ? void 0 : _y.calibration,
      pixelHealth: health.phase,
      targetFps: targetRenderFps,
      fps: visualPerfFrames * 1e3 / (now - visualPerfStart),
      renderP95Ms: sorted[Math.floor((sorted.length - 1) * 0.95)] || 0,
      drawCalls: renderer.info.render.calls,
      triangles: renderer.info.render.triangles,
      foregroundMaskWriters: roadSurfaceGroup.children.filter((n) => n.material.stencilWrite && n.material.stencilRef === 1).length,
      mappedMaskReaders: mapRoot.children.filter((n) => {
        var _a2;
        return ((_a2 = n.material) == null ? void 0 : _a2.stencilFunc) === THREE.NotEqualStencilFunc;
      }).length,
      leads: data.objects.slice(0, 4).map((o) => ({ id: o.id, source: o.source, forwardM: o.z, rightM: o.x })),
      positionFrame: "ego_forward_right_m",
      surfaceComposition: surfaceStencil ? "stencil-foreground" : "exclusive-fallback",
      stencilBits: sceneStencilBits,
      depthBits: sceneGL.getParameter(sceneGL.DEPTH_BITS),
      webglVersion: sceneGL.getParameter(sceneGL.VERSION),
      roadSurfaces: roadSurfaceGroup.children.length,
      mapSurfaces: mapRoot.children.length,
      groundReferenceM: data.groundReferenceM,
      anchored: anchor.valid,
      savedMapShowing,
      mapCacheAgeS: mapMemory.frame()?mapMemory.frame().age:null,
      anchorLosses: visualAnchorLosses,
      source: anchor.source || null,
      gpsAgeS: (_z = anchor.age) != null ? _z : null,
      lane: anchor.laneReason || "unknown",
      coasting: !!anchor.coasting
    };
    document.documentElement.dataset.napVisualMetrics = JSON.stringify(window.NAPVisualDiagnostics);
    if (visualDebug) visualDebug.textContent = window.NAPVisualDiagnostics.fps.toFixed(1) + " fps \xB7 " + window.NAPVisualDiagnostics.targetFps + " target \xB7 " + visualAnchorLosses + " anchor losses \xB7 v12 \xB7 " + (surfaceStencil ? "masked surfaces" : "one surface") + " \xB7 depth " + sceneGL.getParameter(sceneGL.DEPTH_BITS);
    visualPerfStart = now;
    visualPerfFrames = 0;
  }
}
requestAnimationFrame(animate);

(function(root){
'use strict';
function parseSurface(buffer){
  if(!(buffer instanceof ArrayBuffer)||buffer.byteLength<8||buffer.byteLength>1600000)throw Error('Surface body size');
  const bytes=new Uint8Array(buffer),dv=new DataView(buffer);
  if(String.fromCharCode.apply(null,bytes.subarray(0,4))!=='SRF1')throw Error('Surface protocol');
  const n=dv.getUint32(4,true);if(n>8192||8+n>bytes.length)throw Error('Surface header');
  const h=JSON.parse(new TextDecoder().decode(bytes.subarray(8,8+n))),nv=h.vertices,nf=h.triangles;
  if(h.version!==1||h.compression!=='none'||h.axes!=='right_up_forward'||h.units!=='centimeters'||!Number.isInteger(nv)||!Number.isInteger(nf)||nv<0||nv>60000||nf<0||nf>100000||!Number.isInteger(h.frame_id)||h.frame_id<0)throw Error('Surface schema');
  if(!Array.isArray(h.view_matrix)||h.view_matrix.length!==16||!h.view_matrix.every(Number.isFinite)||h.view_matrix.some(v=>Math.abs(v)>300))throw Error('Surface transform');
  let offset=8+n;if(bytes.length-offset!==nv*9+nf*6)throw Error('Surface length');
  const position=new Float32Array(nv*3);for(let i=0;i<position.length;i++)position[i]=dv.getInt16(offset+i*2,true)/100;offset+=nv*6;
  const color=bytes.slice(offset,offset+nv*3);offset+=nv*3;
  const index=new Uint16Array(nf*3);for(let i=0;i<index.length;i++){index[i]=dv.getUint16(offset+i*2,true);if(index[i]>=nv)throw Error('Surface index')}
  return {header:h,position:position,color:color,index:index};
}
const linearColor=new Float32Array(256);for(let i=0;i<256;i++){const c=i/255;linearColor[i]=c<=.04045?c/12.92:Math.pow((c+.055)/1.055,2.4)}
function Layer(THREE,scene,options){
  this.THREE=THREE;this.scene=scene;this.options=options;this.mesh=null;this.lastAt=0;this.sequence='';this.available=false;this.status='Waiting for reconstructed surfaces';this.disposed=false;this.current=null;
  this.poll();
}
Layer.prototype.clear=function(){if(this.mesh){this.scene.remove(this.mesh);this.mesh.geometry.dispose();this.mesh.material.dispose();this.mesh=null}this.available=false;this.current=null;this.sequence=''};
Layer.prototype.apply=function(data){
  const THREE=this.THREE,h=data.header,key=(h.metadata||{}).session_id+':'+h.frame_id;
  if(!this.mesh||this.sequence!==key){
    this.clear();const g=new THREE.BufferGeometry();g.setAttribute('position',new THREE.BufferAttribute(data.position,3));const colors=new Float32Array(data.color.length);for(let i=0;i<colors.length;i++)colors[i]=linearColor[data.color[i]];g.setAttribute('color',new THREE.BufferAttribute(colors,3));g.setIndex(new THREE.BufferAttribute(data.index,1));g.computeBoundingSphere();
    this.mesh=new THREE.Mesh(g,new THREE.MeshBasicMaterial({vertexColors:true,side:THREE.DoubleSide,depthWrite:true,transparent:false,toneMapped:false}));this.mesh.matrixAutoUpdate=false;this.scene.add(this.mesh);this.sequence=key;
  }
  this.mesh.matrix.fromArray(h.view_matrix);this.mesh.matrixWorldNeedsUpdate=true;this.lastAt=performance.now();this.available=true;this.current=h;
  this.status='Reconstructed surfaces · '+h.triangles.toLocaleString()+' faces · '+(h.display_age_ms||0)+' ms · estimated';
};
Layer.prototype.tick=function(){
  const on=this.options.enabled();if(this.mesh)this.mesh.visible=on&&performance.now()-this.lastAt<1500;
  if(performance.now()-this.lastAt>=1500&&this.available){this.clear();this.status='Waiting for fresh reconstructed surfaces'}
  if(this.options.status)this.options.status(this.status,this.available,this.current);
};
Layer.prototype.poll=async function(){
  if(this.disposed)return;
  if(this.options.enabled()&&!document.hidden){
    const controller=new AbortController(),timer=setTimeout(()=>controller.abort(),1200);
    try{
      const r=await fetch(location.protocol+'//'+location.hostname+':7073/api/surroundings/frame',{cache:'no-store',signal:controller.signal});
      if(r.status===204){this.clear();this.status='Waiting for fresh reconstructed surfaces'}
      else{if(!r.ok)throw Error('Surface HTTP '+r.status);const length=Number(r.headers.get('Content-Length'));if(length>1600000)throw Error('Surface response limit');
        const reader=r.body.getReader(),parts=[];let size=0;
        while(true){const item=await reader.read();if(item.done)break;size+=item.value.length;if(size>1600000){await reader.cancel();throw Error('Surface response limit')}parts.push(item.value)}
        const body=new Uint8Array(size);let at=0;for(const part of parts){body.set(part,at);at+=part.length}this.apply(parseSurface(body.buffer));}
    }catch(e){this.status='Surfaces: '+String(e.message||e);if(performance.now()-this.lastAt>1500)this.clear()}
    finally{clearTimeout(timer)}
  }
  this.tick();this.timer=setTimeout(()=>this.poll(),400);
};
Layer.prototype.dispose=function(){this.disposed=true;clearTimeout(this.timer);this.clear()};
root.SurfaceLayer={parse:parseSurface,Layer:Layer};
if(typeof module!=='undefined')module.exports=root.SurfaceLayer;
})(typeof window!=='undefined'?window:globalThis);

// Connected surroundings share the existing depth switch and expire independently.
surroundingsLayer = new SurfaceLayer.Layer(THREE, scene, {
  enabled: function() { return source === 'live' && layers.pixel && layers.depth && sceneOverlayEnabled(); },
  status: function(text, available) {
    if (available && !cameraSelectionMade && mapMode === 'scene') {
      setCamera('surroundings');
      cameraSelectionMade = true;
    }
  }
});
