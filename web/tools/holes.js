// Holes on no map, in the page's stairs scene (web/www/holes.js):
//   node web/tools/holes.js runs SITE OUT.jsonl [starts, 40] [CASES, way,trench,none]
//     from start k, people 1.7 k s further on, plans 0.1 s late: a hole of
//     0.6 to 1.2 m a side on the way it means to go, 2 to 6 m on; a trench
//     across the whole room (30 s); none. EYES=mid, the laser that sees the floor
//     (with EYES=look or told, or MODE=now, it is not looked at). FROM=40: starts from that one on.
//     `seen`: whether it ever took floor to be missing.
//   node web/tools/holes.js look SITE OUT.png [SECONDS, 3] [query]
//     a picture so long after "Dig a hole in its way".
// SITE: web/www with nav.wasm in it. Needs playwright with its Chromium.
const http = require("http"), fs = require("fs"), path = require("path");
const { chromium } = require("playwright");
const [, , what, site, out, arg, more] = process.argv, root = path.resolve(site);
const TYPES = { ".html": "text/html", ".js": "text/javascript", ".css": "text/css", ".json": "application/json", ".wasm": "application/wasm" };
const server = http.createServer((req, res) => {
  const f = path.join(root, path.normalize(req.url.split("?")[0]));
  if (!f.startsWith(root) || !fs.existsSync(f) || fs.statSync(f).isDirectory()) { res.writeHead(404); return res.end(); }
  res.writeHead(200, { "content-type": TYPES[path.extname(f)] || "application/octet-stream" });
  fs.createReadStream(f).pipe(res);
});
const url = (q) => `http://127.0.0.1:${server.address().port}/index.html?record&scene=loft&${q}`;

async function runs(browser) {
  const todo = [], rows = [];
  for (const c of (more || "way,trench,none").split(",")) for (let k = 0; k < Number(arg || 40); k++) todo.push([c, k + Number(process.env.FROM || 0)]);
  const work = async () => {
    for (let job; (job = todo.shift()); ) {
      const [c, k] = job, page = await browser.newPage();
      page.on("pageerror", (e) => { console.error(String(e)); process.exitCode = 1; });
      await page.route("**/*.mp4", (r) => r.fulfill({ status: 200, body: "" }));
      await page.addInitScript(() => { for (const f of ["drawElements", "drawArrays", "drawElementsInstanced", "drawArraysInstanced", "clear"]) WebGL2RenderingContext.prototype[f] = () => {}; });
      await page.goto(url(`plain&mode=${process.env.MODE || "forecast"}&eyes=${process.env.EYES || "mid"}&lag=0.1&before=${(1.7 * k).toFixed(2)}`));
      await page.waitForFunction(() => window.__rec && window.demo);
      const hole = await page.evaluate(async ([c, k]) => {
        const u = (n) => { const v = Math.sin(12.9898 * (k + 1) + 78.233 * n) * 43758.5453; return v - Math.floor(v); };
        await window.__rec(10);
        if (c === "none") return null;
        const { holes } = window.demo;
        for (let n = 0; n < 200; n++) {
          let h;
          if (c === "trench") { const x = Math.round(10 * (3 + 2.4 * u(n))) / 10; h = [x, 0.1, x + 0.6 + Math.round(4 * u(n + 0.5)) / 10, 7.9]; }
          else {
            const at = window.demo.way(2 + 4 * u(n)), a = 0.3 + 0.3 * u(n + 0.3), b = 0.3 + 0.3 * u(n + 0.6);
            if (!at) continue;
            h = holes.between(at[0] - a, at[1] - b, at[0] + a, at[1] + b);
          }
          if (!holes.fits(h)) continue;
          holes.dig(h);
          window.demo.tell();
          return h;
        }
        throw new Error("no hole fits");
      }, [c, k]);
      let r, seen = false;
      for (let i = 0; i < (c === "trench" ? 150 : 300) && !(r && (r.arrived != null || r.fell)); i++) { r = await page.evaluate(async () => ({ ...(await window.__rec(6)), seen: window.demo.holes.seen.length })); seen ||= r.seen > 0; }
      const row = { case: c, start: k, hole, fell: r.fell, there: r.arrived != null, time_s: r.arrived && +r.arrived.toFixed(1), contacts: r.contacts, seen, at: r.robot.map((v) => +v.toFixed(2)) };
      rows.push(row);
      await page.close();
    }
  };
  await Promise.all([work(), work(), work()]);
  rows.sort((a, b) => a.case.localeCompare(b.case) || a.start - b.start);
  fs.writeFileSync(out, rows.map((r) => JSON.stringify(r) + "\n").join(""));
  for (const c of new Set(rows.map((r) => r.case))) {
    const of = rows.filter((r) => r.case === c), n = (f) => of.filter(f).length, t = of.filter((r) => r.there).map((r) => r.time_s).sort((a, b) => a - b);
    console.log(`${c}: fell in ${n((r) => r.fell)}, there ${n((r) => r.there)}, touched someone ${n((r) => r.contacts)}, took floor to be missing ${n((r) => r.seen)} of ${of.length}; median ${t[t.length >> 1]} s`);
  }
}

async function look(browser) {
  const page = await browser.newPage({ viewport: { width: 1200, height: 1500 } });
  page.on("pageerror", (e) => { console.error(String(e)); process.exitCode = 1; });
  await page.goto(url(more || "eyes=look"));
  await page.waitForFunction(() => window.__rec && window.demo);
  await page.evaluate(async (s) => {
    await window.__rec(20);
    [...document.querySelectorAll("#own button")].at(-1).click();
    await window.__rec(Math.round(30 * s));
  }, Number(arg || 3));
  await page.locator("#stage").screenshot({ path: out });
  console.log(await page.evaluate(() => JSON.stringify([window.demo.holes.list, window.demo.holes.seen.length, document.getElementById("status").textContent, document.querySelector(".hud").textContent])));
}

server.listen(0, async () => {
  const browser = await chromium.launch();
  await { runs, look }[what](browser);
  await browser.close();
  server.close();
});
