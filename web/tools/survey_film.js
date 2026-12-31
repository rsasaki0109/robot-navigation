// The heights a robot has made of a building (robot-autonomy's `nav_brain
// --survey`), seen from where the live demo sees it, as pictures:
//   node web/tools/survey_film.js SITE DIR NAME [WxH, 640x400]
//     DIR/NAME.map.json, from `survey_video.py data`, as DIR/NAME.map/0000.jpg...
// SITE: web/www. Needs playwright with its Chromium.
const http = require("http"), fs = require("fs"), path = require("path");
const { chromium } = require("playwright");
const [, , site, dir, name, size] = process.argv, root = path.resolve(site);
const [width, height] = (size || "640x400").split("x").map(Number);

function page() {
  /* global THREE */
  const W = 14, H = 8, V = (x, y, z = 0) => new THREE.Vector3(x - W / 2, z, H / 2 - y);
  const renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
  renderer.setPixelRatio(devicePixelRatio);
  renderer.setSize(innerWidth, innerHeight);
  renderer.shadowMap.enabled = true;
  document.body.append(renderer.domElement);
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x10181f);
  const aspect = innerWidth / innerHeight;
  // As sim.js has it.
  const across = 2 * Math.atan(Math.tan((32 * Math.PI) / 360) * 1.6);
  const fov = aspect >= 1.6 ? 32 : (2 * Math.atan(Math.tan(across / 2) / aspect) * 180) / Math.PI;
  const camera = new THREE.PerspectiveCamera(fov, aspect, 0.1, 100);
  camera.position.set(0, 12.5, 12.5);
  camera.lookAt(0, 0.9, 0.3);
  scene.add(new THREE.HemisphereLight(0xffffff, 0x405060, 1.6));
  const sun = new THREE.DirectionalLight(0xffffff, 2.2);
  sun.position.set(-6, 12, 7);
  sun.castShadow = true;
  Object.assign(sun.shadow.camera, { left: -9, right: 9, top: 7, bottom: -7 });
  sun.shadow.mapSize.set(2048, 2048);
  scene.add(sun);

  const cells = new THREE.InstancedMesh(new THREE.BoxGeometry(1, 1, 1), new THREE.MeshLambertMaterial(), 16000);
  cells.castShadow = cells.receiveShadow = true;
  cells.frustumCulled = false;
  scene.add(cells);
  // Low to high, up to the loft; what is a wall, grey.
  const RAMP = [[0, 0x2b6f8f], [0.3, 0x2fa58c], [0.6, 0x8fc35a], [1.0, 0xf2b134]].map(([z, c]) => [z, new THREE.Color(c)]);
  const colour = (z) => {
    if (z > 1.25) return new THREE.Color(0x8d9aa8);
    const k = Math.max(1, RAMP.findIndex((q) => q[0] >= z)), [z0, a] = RAMP[k - 1], [z1, b] = RAMP[z >= 1 ? 3 : k];
    return a.clone().lerp(b, Math.min(1, Math.max(0, (z - z0) / (z1 - z0 || 1))));
  };
  const body = new THREE.Group();
  const blue = new THREE.MeshLambertMaterial({ color: 0x4aa3ff });
  const part = (x, y, z, w, d, h) => { const m = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), blue); m.position.set(x, z, y); m.castShadow = true; body.add(m); };
  part(0, 0, 0.32, 0.62, 0.26, 0.14);
  part(0.38, 0, 0.38, 0.16, 0.16, 0.12);
  for (const x of [-0.24, 0.24]) for (const y of [-0.13, 0.13]) part(x, y, 0.13, 0.07, 0.07, 0.26);
  body.scale.setScalar(1.25);
  scene.add(body);
  const lit = new THREE.Points(new THREE.BufferGeometry(), new THREE.PointsMaterial({ color: 0xd8f3ff, size: 0.075 }));
  const line = new THREE.Mesh(new THREE.BufferGeometry(), new THREE.MeshBasicMaterial({ color: 0x7ee0c0 }));
  scene.add(lit, line);
  const red = new THREE.MeshLambertMaterial({ color: 0xff4d5a, transparent: true, opacity: 0.85 });
  const who = Array.from({ length: 12 }, () => { const m = new THREE.Mesh(new THREE.CapsuleGeometry(0.22, 1.2), red); m.castShadow = true; scene.add(m); return m; });

  let shown = null;
  window.show = (q, map) => {
    if (map && shown !== q.map) {
      shown = q.map;
      let n = 0;
      const m = new THREE.Matrix4();
      for (const [x, y, z] of map) {
        // Walls cut off, the near one to its foot, to see in.
        const top = y < 0.25 ? Math.min(z, 0.12) : z > 1.25 ? 1.45 : z, h = top + 0.12;
        m.compose(V(x, y, top - h / 2), new THREE.Quaternion(), new THREE.Vector3(0.1, h, 0.1));
        cells.setMatrixAt(n, m);
        cells.setColorAt(n++, colour(y < 0.25 ? 9 : z));
      }
      cells.count = n;
      cells.instanceMatrix.needsUpdate = true;
      if (cells.instanceColor) cells.instanceColor.needsUpdate = true;
    }
    const [x, y, z, th, rise] = q.robot;
    body.position.copy(V(x, y, z));
    body.rotation.set(0, th, Math.atan(rise), "YZX");
    lit.geometry.dispose();
    lit.geometry = new THREE.BufferGeometry().setFromPoints(q.points.map((p) => V(...p)));
    line.visible = q.plan.length > 2;
    if (line.visible) {
      line.geometry.dispose();
      line.geometry = new THREE.TubeGeometry(new THREE.CatmullRomCurve3(q.plan.map((p) => V(...p))), 60, 0.035, 6);
    }
    who.forEach((m, k) => { m.visible = k < q.people.length; if (m.visible) m.position.copy(V(q.people[k][0], q.people[k][1], q.people[k][2] + 0.85)); });
    renderer.render(scene, camera);
  };
}

const html = `<body style="margin:0;overflow:hidden"><script type="module">import * as T from "/three/three.module.min.js"; window.THREE = T; (${page})(); window.ready = true;</script>`;
const server = http.createServer((req, res) => {
  if (req.url === "/") { res.writeHead(200, { "content-type": "text/html" }); return res.end(html); }
  const f = path.join(root, path.normalize(req.url));
  if (!f.startsWith(root) || !fs.existsSync(f) || fs.statSync(f).isDirectory()) { res.writeHead(404); return res.end(); }
  res.writeHead(200, { "content-type": "text/javascript" });
  fs.createReadStream(f).pipe(res);
});

server.listen(0, async () => {
  const browser = await chromium.launch();
  const tab = await browser.newPage({ viewport: { width, height }, deviceScaleFactor: 1.5 });
  tab.on("pageerror", (e) => console.error(String(e)));
  await tab.goto(`http://127.0.0.1:${server.address().port}/`);
  await tab.waitForFunction(() => window.ready);
  const { maps, pictures } = JSON.parse(fs.readFileSync(path.join(dir, `${name}.map.json`)));
  const to = path.join(dir, `${name}.map`);
  fs.mkdirSync(to, { recursive: true });
  let last = null;
  for (const [i, q] of pictures.entries()) {
    if (process.env.ONLY && !process.env.ONLY.split(",").includes(String(i))) continue;
    await tab.evaluate(([a, b]) => window.show(a, b), [q, q.map === last ? null : maps[q.map]]);
    last = q.map;
    await tab.screenshot({ path: path.join(to, String(i).padStart(4, "0") + ".jpg"), type: "jpeg", quality: 93 });
  }
  await browser.close();
  server.close();
});
