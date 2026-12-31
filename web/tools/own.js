// The stairs on maps the robot makes itself, in the page (web/www/own.js):
//   node web/tools/own.js SITE OUT [drives, 3] [starts on each, 34]
//     each drive is "Drive it for me", people SKIP + 21 k s on (environment
//     variable, 53), at SPEED (1.0 m/s); then starts, people 1.7 n s further
//     on for start n, plans 0.1 s late. OUT/map.K.json, OUT/runs.jsonl.
//     EXACT=1: the same starts on the page's own heights.
// SITE: web/www with nav.wasm in it. Needs playwright with its Chromium.
const http = require("http"), fs = require("fs"), path = require("path");
const { chromium } = require("playwright");
const [, , site, out, drives = 3, starts = 34] = process.argv, root = path.resolve(site);
const TYPES = { ".html": "text/html", ".js": "text/javascript", ".css": "text/css", ".json": "application/json", ".wasm": "application/wasm" };
const server = http.createServer((req, res) => {
  const f = path.join(root, path.normalize(req.url.split("?")[0]));
  if (!f.startsWith(root) || !fs.existsSync(f) || fs.statSync(f).isDirectory()) { res.writeHead(404); return res.end(); }
  res.writeHead(200, { "content-type": TYPES[path.extname(f)] || "application/octet-stream" });
  fs.createReadStream(f).pipe(res);
});
fs.mkdirSync(out, { recursive: true });
const SKIP = Number(process.env.SKIP || 53), exact = !!process.env.EXACT;

async function open(browser, before, eyes) {
  const page = await browser.newPage();
  page.on("pageerror", (e) => { console.error(String(e)); process.exitCode = 1; });
  await page.addInitScript(() => { for (const f of ["drawElements", "drawArrays", "drawElementsInstanced", "drawArraysInstanced", "clear"]) WebGL2RenderingContext.prototype[f] = () => {}; });
  await page.goto(`http://127.0.0.1:${server.address().port}/index.html?record&plain&scene=loft&mode=forecast&lag=0.1&eyes=${eyes || "told"}&before=${before}`);
  await page.waitForFunction(() => window.__rec && window.demo);
  return page;
}
async function drive(browser, k) {
  const page = await open(browser, SKIP + 21 * k);
  await page.evaluate(async (speed) => { document.getElementById("speed").value = speed; await window.demo.own("drive"); window.demo.mine.auto = true; }, process.env.SPEED || "1.0");
  let r, ready = null;
  do {
    r = await page.evaluate(async () => { const q = await window.__rec(10); return { t: q.t, contacts: q.contacts, auto: window.demo.mine.auto, ok: !document.querySelector("#own .go").disabled }; });
    if (r.ok) ready ??= r.t;
  } while (r.auto && r.t < 300);
  const map = await page.evaluate(async () => { await window.__rec(33); return { ...window.demo.mine.map, from: window.demo.mine.from }; });
  // What is there: the top of each cell.
  const there = await page.evaluate(() => { const o = window.demo.occ(), z = new Array(140 * 80).fill(0); o.forEach((v, i) => { if (v) z[i % z.length] = Math.max(z[i % z.length], (Math.floor(i / z.length) + 1) / 10); }); return z; });
  await page.close();
  let near = 0, flat = 0, lost = 0, left = 0, gone = 0;
  map.top.forEach((z, i) => {
    const h = there[i];
    if (h > 1.25) { if (z != null && z < 1.2) gone++; return; }
    // Nor beside something as high: noise puts a wall's points a cell off.
    if (z > h + 0.3 && ![-141, -140, -139, -1, 1, 139, 140, 141].some((d) => there[i + d] > z - 1)) left++;
    flat++;
    if (z == null) lost++; else if (Math.abs(z - h) < 0.05) near++;
  });
  console.log(JSON.stringify({ drive: k, took_s: +r.t.toFixed(1), way_known_s: ready, from: map.from?.map((v) => +v.toFixed(1)), within_5cm: +(near / flat).toFixed(3), unseen: +(lost / flat).toFixed(3), people_left_cells: left, walls_lost_cells: gone }));
  fs.writeFileSync(path.join(out, `map.${k}.json`), JSON.stringify(map));
  return map;
}

server.listen(0, async () => {
  const browser = await chromium.launch(), rows = [], maps = [];
  if (!exact) maps.push(...await Promise.all(Array.from({ length: Number(drives) }, (_, k) => drive(browser, k))));
  let next = 0;
  await Promise.all([0, 1, 2].map(async () => {
    while (next < drives * starts) {
      const n = next++, k = Math.floor(n / starts), page = await open(browser, (1.7 * n).toFixed(2), "mid");
      if (!exact) await page.evaluate((map) => window.demo.own("go", map), maps[k]);
      let r;
      for (let i = 0; i < 900 && !(r && r.arrived != null); i++) r = await page.evaluate(() => window.__rec(3));
      rows[n] = { start: n, drive: exact ? undefined : k, there: r.arrived != null, time_s: r.arrived && +r.arrived.toFixed(1), contacts: r.contacts, closest_m: +r.closest.toFixed(3) };
      await page.close();
    }
  }));
  fs.writeFileSync(path.join(out, exact ? "exact.jsonl" : "runs.jsonl"), rows.map((r) => JSON.stringify(r) + "\n").join(""));
  if (!rows.length) { await browser.close(); return server.close(); }
  const times = rows.filter((r) => r.there).map((r) => r.time_s).sort((a, b) => a - b);
  console.log(JSON.stringify({ starts: rows.length, there: times.length, touched: rows.filter((r) => r.contacts).map((r) => r.start), median_s: times[times.length >> 1] }));
  await browser.close();
  server.close();
});
