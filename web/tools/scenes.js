// The scenes of the videos at the top of the page (scenes_video.py):
//   node web/tools/scenes.js count SITE OUT.jsonl [TIMINGS, 20] [scene ...]
//     every scene, planning for where people will be and round where they are
//     now, both told where people are; timing k has them walked 0.1 k s before
//   node web/tools/scenes.js film SITE DIR SCENE MODE TIMING SECONDS [QUERY]
//     one of those as pictures DIR/SCENE-MODE/0000.jpg, 1/15 s apart, and
//     DIR/SCENE-MODE.json: [t, contacts, cuts through a group or queue, arrived]
// In the corridor and at the door people stop for a robot in front of them.
// MODES=forecast (count): only that side. SIZE=640x360 (film): the pictures' size, at 1.5 times.
// SITE: web/www with nav.wasm in it. Needs playwright with its Chromium.
const http = require("http"), fs = require("fs"), path = require("path");
const { chromium } = require("playwright");
const [, , what, site, out, ...rest] = process.argv, root = path.resolve(site);
const SCENES = ["corner", "flow", "turn", "groups", "talk", "queue", "lift", "gap", "hurry", "wheelchair", "carry", "child", "meet", "autodoor", "blind"];
const TYPES = { ".html": "text/html", ".js": "text/javascript", ".css": "text/css", ".json": "application/json", ".wasm": "application/wasm", ".webp": "image/webp" };
const server = http.createServer((req, res) => {
  const [p, q] = req.url.split("?");
  if (p === "/film") {
    res.writeHead(200, { "content-type": "text/html" });
    return res.end(`<body style="margin:0;overflow:hidden"><iframe style="border:0;width:100vw;height:100vh;display:block" src="/index.html?${q}"></iframe>`);
  }
  const f = path.join(root, path.normalize(p));
  if (!f.startsWith(root) || !fs.existsSync(f) || fs.statSync(f).isDirectory()) { res.writeHead(404); return res.end(); }
  res.writeHead(200, { "content-type": TYPES[path.extname(f)] || "application/octet-stream" });
  fs.createReadStream(f).pipe(res);
});
const query = (scene, mode, k) => `record&q=0&lag=0.1&eyes=told&scene=${scene}&mode=${mode}&before=${(0.1 * k).toFixed(2)}`;

const STOPS = { corridor: "1.2", door: "1.2" };
const react = (f, scene) => STOPS[scene] && f.evaluate((v) => {
  const e = document.getElementById("react");
  if (![...e.options].some((o) => o.value === v)) throw new Error("no such option: " + v);
  e.value = v;
  e.dispatchEvent(new Event("change"));
}, STOPS[scene]);

async function count(browser, base) {
  const n = Number(rest[0] || 20), jobs = [];
  for (let k = 0; k < n; k++) for (const s of rest.length > 1 ? rest.slice(1) : SCENES) for (const m of (process.env.MODES || "forecast,now").split(",")) jobs.push([s, m, k]);
  const file = fs.createWriteStream(out);
  const work = async () => {
    for (let j; (j = jobs.shift());) {
      const page = await browser.newPage();
      await page.route("**/*.mp4", (r) => r.fulfill({ status: 200, body: "" }));
      await page.addInitScript(() => { for (const f of ["drawElements", "drawArrays", "drawElementsInstanced", "drawArraysInstanced", "clear"]) WebGL2RenderingContext.prototype[f] = () => {}; });
      await page.goto(`${base}/index.html?plain&${query(...j)}`);
      await page.waitForFunction(() => window.__rec && window.demo);
      await react(page, j[0]);
      let r;
      for (let i = 0; i < 450 && !(r && r.arrived != null); i++) r = await page.evaluate(() => window.__rec(3));
      file.write(JSON.stringify({ scene: j[0], mode: j[1], k: j[2], time_s: r.arrived && +r.arrived.toFixed(1), contacts: r.contacts, cuts: r.cuts, closest_m: +r.closest.toFixed(3) }) + "\n");
      await page.close();
    }
  };
  await Promise.all([work(), work(), work(), work()]);
  await new Promise((done) => file.end(done));
}

async function film(browser, base) {
  const [scene, mode, k, secs, more] = rest, name = `${scene}-${mode}`, [width, height] = (process.env.SIZE || "812x346").split("x").map(Number);
  const page = await browser.newPage({ viewport: { width, height }, deviceScaleFactor: 1.5 });
  await page.goto(`${base}/film?embed&${query(scene, mode, Number(k))}${more ? "&" + more : ""}`);
  const f = page.frames().find((x) => x.url().includes("index.html"));
  await f.waitForFunction(() => window.__rec && window.demo);
  await react(f, scene);
  await f.addStyleTag({ content: "#hud, #lines { visibility: hidden }" });
  fs.mkdirSync(path.join(out, name), { recursive: true });
  const log = [];
  for (let i = 0; i < Number(secs) * 15; i++) {
    const r = await f.evaluate(() => window.__rec(2));
    log.push([r.t, r.contacts, r.cuts, r.arrived]);
    await page.screenshot({ path: path.join(out, name, String(i).padStart(4, "0") + ".jpg"), type: "jpeg", quality: 92 });
  }
  fs.writeFileSync(path.join(out, `${name}.json`), JSON.stringify(log));
}

server.listen(0, async () => {
  const browser = await chromium.launch();
  await { count, film }[what](browser, `http://127.0.0.1:${server.address().port}`);
  await browser.close();
  server.close();
});
