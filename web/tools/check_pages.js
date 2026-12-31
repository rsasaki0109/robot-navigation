// Runs the demo pages in a headless browser and fails on any error:
//   node web/tools/check_pages.js SITE_DIR [ONLY]
// SITE_DIR: web/www with nav.wasm in it. Needs playwright with its Chromium.
// ONLY: a regular expression; just the scenes and pages it matches.
//
// 1. Every scene, planned on a forecast and on a costmap's view, for a few
//    seconds: no error, and plans come back.
// 2. The scenes the pages make a claim about, on a forecast, to the goal:
//    there, touching no one and cutting through no one.
// 3. The map it makes itself on the stairs, and up to the goal on that.
// 4. Each page as a visitor opens it, drawn, both sides of the compare page.
const http = require("http"), fs = require("fs"), path = require("path");
const { chromium } = require("playwright");

const root = path.resolve(process.argv[2] || "web/www");
const CLAIMS = ["meet", "groups", "talk", "autodoor", "turn", "blind", "corner", "flow", "queue", "lift", "gap", "hurry", "wheelchair", "carry", "child"];
// And on nothing but its own laser.
const LASER = ["lobby", "flow", "turn", "thor", "crowdbot"];
// By design: on a costmap's one floor the stairs to the loft are walls.
const NO_WAY = { "loft now": "goal is blocked" };
const only = new RegExp(process.argv[3] || "");
const SHORT_S = 3, LONG_S = 40, WORKERS = 3;
const TYPES = { ".html": "text/html", ".js": "text/javascript", ".css": "text/css", ".json": "application/json", ".wasm": "application/wasm", ".jpg": "image/jpeg" };

const server = http.createServer((req, res) => {
  const file = path.join(root, path.normalize(decodeURIComponent(req.url.split("?")[0])));
  if (!file.startsWith(root) || !fs.existsSync(file) || fs.statSync(file).isDirectory()) { res.writeHead(404); return res.end(); }
  res.writeHead(200, { "content-type": TYPES[path.extname(file)] || "application/octet-stream" });
  fs.createReadStream(file).pipe(res);
});

let failed = 0;
function report(name, problems, note = "") {
  if (problems.length) failed++;
  console.log(`${problems.length ? "FAIL" : "ok  "} ${name} ${note}`);
  for (const p of new Set(problems)) console.log("       " + p);
}

// A tab whose errors, and those of its frames and workers, are collected.
async function open(browser, url, { draw }) {
  const page = await browser.newPage({ viewport: { width: 1000, height: 700 } });
  const errors = [];
  page.on("pageerror", (e) => errors.push(e.stack.split("\n").slice(0, 2).join(" ")));
  page.on("console", (m) => { if (m.type() === "error") errors.push(m.text()); });
  page.on("requestfailed", (r) => { if (!r.url().endsWith(".mp4")) errors.push(`not loaded: ${r.url()}`); });
  // One file another site fails to give, and the demo never starts.
  page.on("request", (r) => { if (/^https?:/.test(r.url()) && !r.url().startsWith(new URL(url).origin + "/")) errors.push(`from another site: ${r.url()}`); });
  // The videos are large, and not what is checked.
  await page.route("**/*.mp4", (r) => r.fulfill({ status: 200, contentType: "video/mp4", body: "" }));
  await page.addInitScript((draw) => {
    // Without a GPU drawing is most of the time, and does not change the run.
    if (!draw) for (const f of ["drawElements", "drawArrays", "drawElementsInstanced", "drawArraysInstanced", "clear"]) WebGL2RenderingContext.prototype[f] = () => {};
    window.__plans = { ok: 0, last: "" };
    const post = Worker.prototype.postMessage;
    Worker.prototype.postMessage = function (...a) {
      if (!this.counted) {
        this.counted = true;
        this.addEventListener("message", (e) => { if (e.data.plan) window.__plans.ok++; else if (e.data.error) window.__plans.last = e.data.error; });
      }
      return post.apply(this, a);
    };
  }, draw);
  await page.goto(url, { waitUntil: "load", timeout: 60000 });
  return { page, errors };
}

async function run(browser, base, { scene, mode, seconds, claim, eyes = "told" }) {
  const name = `${scene} (${mode}${eyes === "told" ? "" : ", on its " + eyes}${claim ? ", to the goal" : ""})`;
  let page, errors = [], note = "";
  try {
    ({ page, errors } = await open(browser, `${base}/index.html?scene=${scene}&mode=${mode}&eyes=${eyes}&record&q=2`, { draw: false }));
    await page.waitForFunction(() => window.__rec, null, { timeout: 60000 });
    const got = await page.$eval("#scene", (e) => e.value);
    if (got !== scene) errors.push(`showed ${got} instead`);
    let r;
    for (let i = 0; i < seconds; i++) {
      r = await page.evaluate(() => window.__rec(30));
      if (r.arrived != null) break;
    }
    const plans = await page.evaluate(() => window.__plans);
    const noWay = NO_WAY[`${scene} ${mode}`];
    if (noWay) {
      if (plans.ok || !plans.last.includes(noWay)) errors.push(`has a way to the goal, or another error: ${plans.last}`);
      note = "no way there, as it should be";
    } else if (!plans.ok) errors.push(`no plan came back ${plans.last}`);
    if (claim) {
      const cuts = await page.$eval('[data-h="cuts"]', (e) => (e.hidden ? "" : e.textContent));
      if (r.arrived == null) errors.push(`not there after ${seconds} s`);
      if (r.contacts) errors.push(`${r.contacts} contacts`);
      if (cuts) errors.push(cuts);
      note = r.arrived == null ? "" : `${r.arrived.toFixed(1)} s, closest ${r.closest.toFixed(2)} m`;
    }
  } catch (e) { errors.push(e.message.split("\n")[0]); }
  report(name, errors, note);
  if (page) await page.close();
}

async function ownMap(browser, base) {
  let page, errors = [], note = "";
  try {
    ({ page, errors } = await open(browser, `${base}/index.html?scene=loft&own&record&q=2`, { draw: false }));
    await page.waitForFunction(() => window.__rec && window.demo?.mine?.on === "drive", null, { timeout: 60000 });
    await page.click("#own .group button:nth-of-type(2)"); // Drive it for me
    let s = 0;
    while (s++ < 90 && await page.evaluate(async () => { await window.__rec(30); return window.demo.mine.auto; }));
    if (await page.$eval("#own .go", (b) => b.disabled)) errors.push(`no way to the goal on its map after ${s} s`);
    else {
      await page.click("#own .go");
      let r;
      for (let i = 0; i < LONG_S && !(r && r.arrived != null); i++) r = await page.evaluate(() => window.__rec(30));
      if (r.arrived == null) errors.push(`not there on its map after ${LONG_S} s`);
      note = `driven ${s} s, then ${r.arrived?.toFixed(1)} s, ${r.contacts} contacts`;
    }
  } catch (e) { errors.push(e.message.split("\n")[0]); }
  report("loft on a map of its own", errors, note);
  if (page) await page.close();
}

async function visit(browser, base, file) {
  let page, errors = [];
  try {
    ({ page, errors } = await open(browser, `${base}/${file}`, { draw: true }));
    // Each simulator on it, in the page or its frames, plans.
    const sims = () => page.frames().filter((f) => /\/(index|ja)\.html/.test(f.url()));
    await page.waitForFunction(() => document.readyState === "complete");
    const want = file.startsWith("compare") ? 2 : 1;
    if (sims().length !== want) errors.push(`${sims().length} simulators, not ${want}`);
    for (const f of sims()) await f.waitForFunction(() => window.__plans.ok > 2, null, { timeout: 60000 });
    // Every scene a page offers is one there is.
    const known = await sims()[0].$$eval("#scene option", (o) => o.map((x) => x.value));
    for (const s of await page.$$eval("[data-scene]", (b) => b.map((x) => x.dataset.scene)))
      if (!known.includes(s.replace(/-aside$/, ""))) errors.push(`offers "${s}", which is no scene`);
  } catch (e) { errors.push(e.message.split("\n")[0]); }
  report(file, errors);
  if (page) await page.close();
}

(async () => {
  await new Promise((ok) => server.listen(0, "127.0.0.1", ok));
  const base = `http://127.0.0.1:${server.address().port}`;
  const browser = await chromium.launch();
  const { page } = await open(browser, `${base}/index.html?record`, { draw: false });
  const scenes = await page.$$eval("#scene option", (o) => o.map((x) => x.value));
  await page.close();
  for (const s of CLAIMS) if (!scenes.includes(s)) report(s, ["no such scene"]);
  if (!scenes.length) report("index.html", ["no scenes"]);
  const jobs = CLAIMS.filter((s) => only.test(s)).map((scene) => () => run(browser, base, { scene, mode: "forecast", seconds: LONG_S, claim: true }));
  for (const scene of LASER.filter((s) => only.test(s))) jobs.push(() => run(browser, base, { scene, mode: "forecast", seconds: LONG_S, claim: true, eyes: "laser" }));
  for (const scene of scenes.filter((s) => only.test(s))) for (const mode of ["forecast", "now"])
    if (mode === "now" || !CLAIMS.includes(scene)) jobs.push(() => run(browser, base, { scene, mode, seconds: SHORT_S }));
  if (only.test("loft")) jobs.unshift(() => ownMap(browser, base));
  await Promise.all(Array.from({ length: WORKERS }, async () => { while (jobs.length) await jobs.shift()(); }));
  for (const f of ["index.html", "ja.html", "compare.html", "compare.ja.html"]) if (only.test(f)) await visit(browser, base, f);
  await browser.close();
  server.close();
  console.log(failed ? `${failed} failed` : "all ok");
  process.exit(failed ? 1 : 0);
})();
