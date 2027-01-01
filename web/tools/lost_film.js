// A robot that has lost its place in an office of rooms much alike
// (robot-autonomy's scripts/ros2/stairs_worlds.py), and where it may be, as
// pictures:
//   node web/tools/lost_film.js SITE DIR NAME [WxH, 1280x590]
//     DIR/lost.json, from `lost_video.py data`, as DIR/NAME/0000.jpg...;
//     ONLY=0,40 those alone. Higher than wide: along the building. With a
//     hole in its floor for hole_video.py: world.hole, and where to look.
// SITE: web/www. Needs playwright with its Chromium.
const http = require("http"), fs = require("fs"), path = require("path");
const { chromium } = require("playwright");
const [, , site, dir, name, size] = process.argv, root = path.resolve(site);
const [width, height] = (size || "1280x590").split("x").map(Number);
const TYPES = { ".js": "text/javascript", ".json": "application/json", ".webp": "image/webp" };

const code = `
import * as THREE from "three";
import { makeRoom, surface, roomLight } from "/room.js";
import { makeTable, makeShelf, makeLoft } from "/models.js";
import { loadPeople, makeBody } from "/people.js";
import { loadGo2, makeGo2 } from "/robots.js";
const q = await fetch("/lost.json").then((r) => r.json());
const [W, H] = q.world.size, CELL = 0.1, GW = Math.round(W / CELL), GH = Math.round(H / CELL), LOFT = q.world.loft, TOP = 2.6;
const V = (x, y, z = 0) => new THREE.Vector3(x - W / 2, z, H / 2 - y);
const renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
renderer.setPixelRatio(devicePixelRatio);
renderer.setSize(innerWidth, innerHeight);
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
document.body.append(renderer.domElement);
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x10181f);
scene.environment = new THREE.PMREMGenerator(renderer).fromEquirectangular(await roomLight()).texture;
scene.environmentIntensity = 0.75;
scene.add(new THREE.HemisphereLight(0xffffff, 0x8a8f99, 0.4));
const sun = new THREE.DirectionalLight(0xfff4e6, 2.5);
sun.position.set(-5, 16, 8);
sun.castShadow = true;
sun.shadow.normalBias = 0.03;
sun.shadow.mapSize.set(4096, 4096);
Object.assign(sun.shadow.camera, { left: -14, right: 14, top: 10, bottom: -10, near: 1, far: 40 });
scene.add(sun);

// The building.
const s = await surface("vinyl");
for (const k of ["map", "normalMap", "roughnessMap"]) s[k].repeat.set(W / s.size, H / s.size);
const vinyl = new THREE.MeshStandardMaterial({ map: s.map, normalMap: s.normalMap, roughnessMap: s.roughnessMap }), hole = q.world.hole;
// A piece of the floor, its picture where the whole floor would have it.
const [fx0, fy0, fx1, fy1, rises, steps] = q.world.flight, upper = (x, y) => q.world.up.some(([a, b, c, d]) => x >= a && y >= b && x < c && y < d);
const along = (x) => (rises === "-x" ? fx1 - x : x - fx0) / (fx1 - fx0), inFlight = (x, y) => x >= fx0 && x < fx1 && y >= fy0 && y < fy1;
const ground = (x, y) => (upper(x, y) ? LOFT : inFlight(x, y) ? along(x) * LOFT : 0);
const tread = (x, y) => (upper(x, y) ? LOFT : inFlight(x, y) ? (Math.min(steps - 1, Math.floor(along(x) * steps)) + 1) * LOFT / steps : 0);
const piece = (x0, y0, x1, y1) => {
  const g = new THREE.PlaneGeometry(x1 - x0, y1 - y0), uv = g.attributes.uv;
  for (let k = 0; k < uv.count; k++) uv.setXY(k, (x0 + uv.getX(k) * (x1 - x0)) / W, (y0 + uv.getY(k) * (y1 - y0)) / H);
  const m = new THREE.Mesh(g, vinyl);
  m.rotation.x = -Math.PI / 2;
  m.position.copy(V((x0 + x1) / 2, (y0 + y1) / 2));
  m.receiveShadow = true;
  scene.add(m);
};
if (hole) {
  const [x0, y0, x1, y1, deep] = hole;
  const base = ground((x0 + x1) / 2, (y0 + y1) / 2);
  if (base > deep) piece(0, 0, W, H);
  else for (const r of [[0, 0, W, y0], [0, y1, W, H], [0, y0, x0, y1], [x1, y0, W, y1]]) piece(...r);
  const pit = new THREE.Mesh(new THREE.BoxGeometry(x1 - x0 - 0.02, deep, y1 - y0 - 0.02), new THREE.MeshStandardMaterial({ color: 0x4a4540, roughness: 1, side: THREE.BackSide }));
  pit.material = Array.from({ length: 6 }, (_, k) => { const m = pit.material.clone(); m.visible = k !== 2; return m; }); // open above
  pit.position.copy(V((x0 + x1) / 2, (y0 + y1) / 2, base - deep / 2 - 0.002));
  pit.receiveShadow = true;
  scene.add(pit);
} else piece(0, 0, W, H);
const full = new Uint8Array(GW * GH);
const fill = (x0, y0, x1, y1) => { for (let j = Math.round(y0 / CELL); j < Math.round(y1 / CELL); j++) for (let i = Math.round(x0 / CELL); i < Math.round(x1 / CELL); i++) full[j * GW + i] = 1; };
fill(0, 0, W, 0.1); fill(0, H - 0.1, W, H); fill(0, 0, 0.1, H); fill(W - 0.1, 0, W, H);
const place = (o, x0, y0, x1, y1, z = 0) => { o.position.copy(V((x0 + x1) / 2, (y0 + y1) / 2, z)); scene.add(o); };
q.world.boxes.forEach(([x0, y0, x1, y1, top], n) => {
  if (top >= TOP) return fill(x0, y0, x1, y1);
  const z = upper((x0 + x1) / 2, (y0 + y1) / 2) ? LOFT : 0, h = top - z;
  place((h < 0.9 ? makeTable : makeShelf)(x1 - x0, y1 - y0, h, n), x0, y0, x1, y1, z);
});
for (const [x0, y0, x1, y1] of q.world.up) {
  const [a, b, c, d] = hole || [0, 0, 0, 0];
  const cut = hole && a >= x0 && c <= x1 && b >= y0 && d <= y1;
  for (const [p0, p1, p2, p3] of cut ? [[x0, y0, x1, b], [x0, d, x1, y1], [x0, b, a, d], [c, b, x1, d]] : [[x0, y0, x1, y1]]) place(makeLoft(p2 - p0, p3 - p1, LOFT), p0, p1, p2, p3);
}
for (let k = 0; k < steps; k++) {
  const w = (fx1 - fx0) / steps;
  const n = rises === "-x" ? steps - 1 - k : k;
  place(makeLoft(w, fy1 - fy0, ((n + 1) * LOFT) / steps), fx0 + k * w, fy0, fx0 + (k + 1) * w, fy1);
}
const room = makeRoom((i, j) => full[j * GW + i] === 1, GW, GH, CELL, TOP, V, "vinyl");
scene.add(room.group); // without the glass over the cut walls, to see in

// Who is in it.
await Promise.all([loadPeople(true), loadGo2()]);
const people = q.pictures[0].people.map((_, n) => { const m = makeBody(n + 1); m.userData.phase = n; scene.add(m); return m; });
const dog = makeGo2(new THREE.MeshStandardMaterial({ color: "#f27300", roughness: 0.5 }));
// Its legs take its own place for the middle: it is moved with what holds it.
const robot = new THREE.Group();
const tilt = new THREE.Group();
tilt.add(dog);
robot.add(tilt);
scene.add(robot);
const flat = (color, opacity) => new THREE.MeshBasicMaterial({ color, transparent: true, opacity, depthWrite: false, toneMapped: false });
const ringGeo = new THREE.RingGeometry(0.44, 0.54, 48).rotateX(-Math.PI / 2), discGeo = new THREE.CircleGeometry(0.44, 48).rotateX(-Math.PI / 2);
const noseGeo = new THREE.BufferGeometry().setFromPoints([[0.82, 0], [0.58, 0.16], [0.58, -0.16]].map(([x, z]) => new THREE.Vector3(x, 0, z)));
const spot = (color) => {
  const g = new THREE.Group(), body = makeGo2(new THREE.MeshBasicMaterial()), line = flat(color, 1), pale = flat(color, 1), skin = flat(color, 1);
  line.side = THREE.DoubleSide;
  line.depthTest = false; // seen behind a low wall too
  body.traverse((o) => { if (o.isMesh) { o.material = skin; o.castShadow = o.receiveShadow = false; } });
  g.add(body, new THREE.Mesh(ringGeo, line), new THREE.Mesh(discGeo, pale), new THREE.Mesh(noseGeo, line));
  g.children.slice(1).forEach((m) => { m.position.y = 0.03; });
  g.userData.see = (a) => { line.opacity = 0.95 * a; pale.opacity = 0.3 * a; skin.opacity = 0.8 * a; };
  scene.add(g);
  return g;
};
const HUES = { may: 0x9b4dff, wrong: 0xff4d5a, sure: 0x2fe0a0 };
const spots = {};
for (const [k, c] of Object.entries(HUES)) spots[k] = Array.from({ length: k === "may" ? 24 : 1 }, () => spot(c));
const goal = new THREE.Group();
for (const [a, b] of [[0.34, 0.44], [0, 0.16]]) goal.add(new THREE.Mesh(new THREE.RingGeometry(a, b, 48).rotateX(-Math.PI / 2), flat(0x2f7dff, 0.95)));
goal.position.copy(V(...q.world.goal, LOFT + 0.03));
scene.add(goal);
const plan = new THREE.Mesh(new THREE.BufferGeometry(), new THREE.MeshBasicMaterial({ color: 0x1fb98a }));
scene.add(plan);
// Where it sees no floor.
const gone = new THREE.InstancedMesh(new THREE.PlaneGeometry(0.1, 0.1).rotateX(-Math.PI / 2), flat(0xff3344, 0.6), 2000);
gone.frustumCulled = false;
gone.count = 0;
scene.add(gone);

// The floor before its feet that its laser does not see.
const blind = new THREE.Mesh(new THREE.BufferGeometry(), flat(0xffb020, 0.5));
blind.material.side = THREE.DoubleSide;
scene.add(blind);

// Upright, the building's length goes away from us.
const tall = innerHeight > innerWidth, camera = new THREE.PerspectiveCamera(26, innerWidth / innerHeight, 0.1, 100);
const FAR = tall ? [[-27.5, 24.5, 0], [-1.9, 0, 0]] : [[0, 22.5, 16.6], [0, 0, 0.35]];
const LOOK = (q.world.look ?? (tall ? 7.6 : 9.3)) - W / 2; // the middle of the near view
const NEAR = tall ? [[LOOK - 15.8, 15.6, 0], [LOOK, 0, 0]] : [[LOOK, 16.8, 13.2], [LOOK, 0, 0.45]];
if (q.world.near) { // its own middle of the near view, and its own size
  const [x, y] = q.world.near, c = V(x, y, LOFT / 2);
  const k = W / 24, off = tall ? [-15.8, 15.6, 0] : [0, 16.3, 13.2];
  for (const at of FAR) at.forEach((v, n) => { at[n] = v * (tall ? 0.62 : Math.max(k, 0.56)); });
  NEAR[1] = [c.x, c.y, c.z];
  NEAR[0] = NEAR[1].map((v, n) => v + 0.55 * off[n]);
} else if (hole) NEAR[0] = NEAR[0].map((v, k) => NEAR[1][k] + 0.7 * (v - NEAR[1][k])); // nearer, to see into it
window.count = q.pictures.length;
window.show = (i, draw) => {
  const p = q.pictures[i], [t, x, y, th] = p.robot;
  robot.position.copy(V(x, y, ground(x, y)));
  robot.rotation.y = th;
  if (p.fall) { // drawn: a run ends with a foot over the edge
    const u = p.fall;
    robot.position.add(new THREE.Vector3(Math.cos(th), 0, -Math.sin(th)).multiplyScalar(0.42 * Math.min(1, 1.6 * u)));
    robot.position.y -= u * u * (hole[4] - 0.05);
  }
  tilt.rotation.z = -0.55 * Math.sin(Math.PI * Math.min(1, (p.fall || 0) * 0.85));
  dog.getObjectByName("trunk").rotation.z = -(p.nod || 0);
  dog.userData.walk(t, x, y, ground(x, y), th, tread);
  people.forEach((m, n) => {
    if (!(m.visible = !!p.people[n])) return;
    const [px, py, pth, v] = p.people[n], u = m.userData, dt = i ? t - q.pictures[i - 1].robot[0] : 0;
    m.position.copy(V(px, py, ground(px, py)));
    m.rotation.y = pth;
    u.phase += (v * dt) / 0.226;
    u.amount = (u.amount ?? (v > 0.1 ? 1 : 0)) + ((v > 0.1 ? 1 : 0) - (u.amount ?? 0)) * Math.min(1, dt / 0.2);
    u.pose(u.phase, u.amount);
  });
  if (!draw) return;
  for (const [k, all] of Object.entries(spots)) all.forEach((g, n) => {
    const at = p[k][n];
    if (!(g.visible = !!at)) return;
    g.position.copy(V(at[0], at[1], ground(at[0], at[1])));
    g.rotation.y = at[2];
    g.children[0].visible = k !== "sure";
    g.userData.see(at[3]);
  });
  const at = new THREE.Matrix4();
  (p.drops || []).forEach(([x, y], n) => gone.setMatrixAt(n, at.makeTranslation(V(x, y, ground(x, y) + 0.025))));
  gone.count = (p.drops || []).length;
  gone.instanceMatrix.needsUpdate = true;
  if ((blind.visible = p.blind > 0.36)) {
    blind.geometry.dispose();
    blind.geometry = new THREE.RingGeometry(0.34, p.blind, 40, 1, -0.6, 1.2).rotateX(-Math.PI / 2);
    blind.position.copy(V(x, y, Math.max(ground(x, y), ground(x + 0.5 * Math.cos(th), y + 0.5 * Math.sin(th))) + 0.03));
    blind.rotation.y = th;
  }
  if ((plan.visible = p.plan.length > 2)) {
    plan.geometry.dispose();
    plan.geometry = new THREE.TubeGeometry(new THREE.CatmullRomCurve3(p.plan.map(([a, b]) => V(a, b, ground(a, b) + 0.1))), 80, 0.045, 6);
  }
  const [from, to] = [0, 1].map((k) => new THREE.Vector3(...FAR[k]).lerp(new THREE.Vector3(...NEAR[k]), p.near));
  camera.position.copy(from);
  camera.lookAt(to);
  renderer.render(scene, camera);
};
window.ready = true;
`;
const html = `<body style="margin:0;overflow:hidden"><script type="importmap">{"imports":{"three":"/three/three.module.min.js","three/addons/":"/three/"}}</script><script type="module">${code}</script>`;
const server = http.createServer((req, res) => {
  const url = req.url.split("?")[0];
  if (url === "/") { res.writeHead(200, { "content-type": "text/html" }); return res.end(html); }
  const f = url === "/lost.json" ? path.join(dir, "lost.json") : path.join(root, path.normalize(url));
  if (url !== "/lost.json" && (!f.startsWith(root) || !fs.existsSync(f) || fs.statSync(f).isDirectory())) { res.writeHead(404); return res.end(); }
  res.writeHead(200, { "content-type": TYPES[path.extname(f)] || "application/octet-stream" });
  fs.createReadStream(f).pipe(res);
});

server.listen(0, async () => {
  const browser = await chromium.launch();
  const tab = await browser.newPage({ viewport: { width, height }, deviceScaleFactor: 1.5 });
  tab.on("pageerror", (e) => console.error(String(e)));
  tab.on("console", (m) => { if (["error", "warning"].includes(m.type())) console.error(m.text()); });
  await tab.goto(`http://127.0.0.1:${server.address().port}/`);
  await tab.waitForFunction(() => window.ready, null, { timeout: 120000 });
  const to = path.join(dir, name), only = process.env.ONLY && process.env.ONLY.split(",").map(Number);
  fs.mkdirSync(to, { recursive: true });
  const n = await tab.evaluate(() => window.count), [part, parts] = (process.env.PART || "0/1").split("/").map(Number);
  // PART=1/2: its share of the pictures; everyone still walks through all.
  for (let i = 0; i < n; i++) {
    const draw = only ? only.includes(i) : Math.floor((i * parts) / n) === part;
    await tab.evaluate(([a, b]) => window.show(a, b), [i, draw]);
    if (draw) await tab.screenshot({ path: path.join(to, String(i).padStart(4, "0") + ".jpg"), type: "jpeg", quality: 93 });
  }
  await browser.close();
  server.close();
});
