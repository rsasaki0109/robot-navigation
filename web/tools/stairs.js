// The "Stairs to a loft" scene beside the real Nav2 (scripts/ros2/stairs_nav2.py
// in robot-autonomy, whose people walk as this scene's):
//   node web/tools/stairs.js runs SITE OUT.jsonl [starts, 20]
//     this planner from start k, people 1.7 k + OFF s further on (environment
//     variable, 0); plans 0.1 s late; EYES=laser or look: on its own laser,
//     told where people are otherwise. SCENE=lobby, MODE=now: others
//     MORE=shins=0: its laser meets round bodies, not people's two legs
//   node web/tools/stairs.js film SITE DIR NAME [SECONDS, 37]
//     start 0 as pictures DIR/NAME/0000.jpg, 1/15 s apart, for stairs_video.py;
//     NAME ours, or another's run: its trace is DIR/NAME.0.json (of Nav2's,
//     or of robot-autonomy's examples/stairs_laser.rs). SCAN=1 draws its
//     laser too, larger; BEFORE has people walked that many s before.
//     With MODE (and SCENE, EYES) it films this planner so instead: for
//     flow_video.py.
//     STEP=2 is how many 1/30 s there are from picture to picture, VIEW=640x300
//     their size (times 1.5).
// SITE: web/www with nav.wasm in it. Needs playwright with its Chromium.
const http = require("http"), fs = require("fs"), path = require("path");
const { chromium } = require("playwright");
const [, , what, site, out, arg, secs] = process.argv, root = path.resolve(site);
const VIEW = (process.env.VIEW || "640x300").split("x").map(Number), STEP = Number(process.env.STEP || 2);
const TYPES = { ".html": "text/html", ".js": "text/javascript", ".css": "text/css", ".json": "application/json", ".wasm": "application/wasm" };
const server = http.createServer((req, res) => {
  const [p, q] = req.url.split("?");
  if (p === "/film") {
    res.writeHead(200, { "content-type": "text/html" });
    return res.end(`<body style="margin:0"><iframe style="border:0;width:${VIEW[0]}px;height:${VIEW[1]}px;display:block" src="/index.html?${q}"></iframe>`);
  }
  const f = path.join(root, path.normalize(p));
  if (!f.startsWith(root) || !fs.existsSync(f) || fs.statSync(f).isDirectory()) { res.writeHead(404); return res.end(); }
  res.writeHead(200, { "content-type": TYPES[path.extname(f)] || "application/octet-stream" });
  fs.createReadStream(f).pipe(res);
});

async function runs(browser, base) {
  const n = Number(arg || 20), rows = [];
  let next = 0;
  const work = async () => {
    while (next < n) {
      const k = next++, page = await browser.newPage();
      await page.route("**/*.mp4", (r) => r.fulfill({ status: 200, body: "" }));
      await page.addInitScript(() => { for (const f of ["drawElements", "drawArrays", "drawElementsInstanced", "drawArraysInstanced", "clear"]) WebGL2RenderingContext.prototype[f] = () => {}; });
      await page.goto(`${base}/index.html?record&scene=${process.env.SCENE || "loft"}&mode=${process.env.MODE || "forecast"}&eyes=${process.env.EYES || "told"}&lag=0.1&${process.env.MORE || ""}&before=${(1.7 * k + Number(process.env.OFF || 0)).toFixed(2)}`);
      await page.waitForFunction(() => window.__rec && window.demo);
      const open = await page.evaluate(() => window.demo.eyes.open);
      if (open !== ((process.env.EYES || "told") !== "told")) throw new Error(`EYES=${process.env.EYES}, but its laser is ${open ? "on" : "off"}`);
      let r;
      for (let i = 0; i < 900 && !(r && r.arrived != null); i++) r = await page.evaluate(() => window.__rec(3));
      rows[k] = { start: k, there: r.arrived != null, time_s: r.arrived && +r.arrived.toFixed(1), contacts: r.contacts, closest_m: +r.closest.toFixed(3) };
      console.log(JSON.stringify(rows[k]));
      await page.close();
    }
  };
  await Promise.all([work(), work()]);
  fs.writeFileSync(out, rows.map((r) => JSON.stringify(r) + "\n").join(""));
}

async function film(browser, base) {
  const scan = !!process.env.SCAN;
  const page = await browser.newPage({ viewport: scan ? { width: 1280, height: 720 } : { width: VIEW[0], height: VIEW[1] }, deviceScaleFactor: 1.5 });
  await page.goto(`${base}/film?embed&record&scene=${process.env.SCENE || "loft"}&lag=0.1&mode=${process.env.MODE || (arg === "ours" ? "forecast" : "now")}&eyes=${process.env.EYES || "told"}&before=${process.env.BEFORE || 0}`);
  if (scan) await page.evaluate(() => { const s = document.querySelector("iframe").style; s.width = "1280px"; s.height = "720px"; });
  const f = page.frames().find((x) => x.url().includes("index.html"));
  await f.waitForFunction(() => window.__rec);
  if (arg !== "ours" && !process.env.MODE) {
    const run = JSON.parse(fs.readFileSync(path.join(out, `${arg}.0.json`)));
    await f.evaluate(([way, there]) => { window.__way = way; window.__there = there; }, [run.trace.map((q) => q.slice(0, 4)), run.there ? run.time_s : null]);
    if (scan) await f.evaluate((rows) => { window.__scan = rows; }, run.trace.map((q) => [q[0], q[5], q[6]]));
  }
  fs.mkdirSync(path.join(out, arg), { recursive: true });
  const log = [];
  for (let i = 0; i < Number(secs || 37) * 30 / STEP; i++) {
    const r = await f.evaluate((n) => window.__rec(n), STEP);
    log.push([r.t, r.contacts, r.arrived]);
    await page.screenshot({ path: path.join(out, arg, String(i).padStart(4, "0") + ".jpg"), type: "jpeg", quality: 93 });
  }
  fs.writeFileSync(path.join(out, `${arg}.json`), JSON.stringify(log));
}

server.listen(0, async () => {
  const browser = await chromium.launch();
  await { runs, film }[what](browser, `http://127.0.0.1:${server.address().port}`);
  await browser.close();
  server.close();
});
