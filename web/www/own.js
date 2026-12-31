// A map of its own for the robot on the stairs: driven round by hand (keys,
// or a pad on the view), it finds the heights of the building with its own
// 3D laser (web/src/survey.rs, in the worker), and then plans, and tells
// people from the building, on that alone. Fetched when first asked for.
import * as THREE from "three";

const STAND_M = 0.2, NOT_THERE_M = 10, TURN = 4;
// The way "Drive it for me" takes: over the floor, up, round the loft, down.
const ROUTE = [[5.5, 1.5], [12.5, 1.5], [12.5, 3.2], [6.0, 3.2], [1.5, 6.5], [5.0, 7.0], [5.5, 5.7], [9.8, 5.7],
  [12.8, 5.3], [12.8, 7.2], [10.0, 7.2], [9.8, 5.7], [5.5, 5.7]];
const RAMP = [[0, "#2b6f8f"], [0.3, "#2fa58c"], [0.6, "#8fc35a"], [1.0, "#f2b134"]].map(([z, c]) => [z, new THREE.Color(c)]);
function colour(z, out) {
  const k = Math.max(1, RAMP.findIndex((q) => q[0] >= z)), [z1, b] = z >= 1 ? RAMP[3] : RAMP[k], [z0, a] = z >= 1 ? RAMP[2] : RAMP[k - 1];
  return out.copy(a).lerp(b, Math.min(1, Math.max(0, (z - z0) / (z1 - z0))));
}

// `sim`: what of the page it needs (see sim.js).
export function makeOwn(sim, L) {
  const { stage, panel, W, H, CELL, V, scene } = sim, GW = Math.round(W / CELL), SW = Math.round(W / STAND_M), SH = Math.round(H / STAND_M);
  const own = { on: null, map: null, auto: false }; // on: "drive", or "go" on its map
  const put = (tag, text, act) => { const e = document.createElement(tag); e.textContent = text; if (act) e.addEventListener("click", act); return e; };

  const say = put("p", ""), found = put("p", ""), go = put("button", L.go, () => sim.start("go")), drive = put("button", L.auto, () => { own.auto = !own.auto; leg = 0; show(); });
  const again = put("button", L.again, () => sim.start("drive")), stop = put("button", L.stop, () => sim.start(null));
  say.className = "say"; found.className = "found"; found.setAttribute("role", "status"); go.className = "go";
  const buttons = document.createElement("div");
  buttons.className = "group";
  buttons.append(go, drive, again, stop);
  const pad = document.createElement("div"), knob = document.createElement("i");
  pad.className = "pad"; pad.setAttribute("aria-hidden", "true"); pad.append(knob);
  stage.append(pad);

  // --------------------------------------------------------------- driving
  let push = null, leg = 0, been = [];
  const keys = new Set();
  const KEY = { ArrowUp: [0, 1], KeyW: [0, 1], ArrowDown: [0, -1], KeyS: [0, -1], ArrowLeft: [-1, 0], KeyA: [-1, 0], ArrowRight: [1, 0], KeyD: [1, 0] };
  addEventListener("keydown", (e) => {
    if (own.on !== "drive" || !KEY[e.code] || e.ctrlKey || e.metaKey || e.altKey || e.target.closest?.("input, select, textarea, video")) return;
    e.preventDefault();
    keys.add(e.code);
    if (own.auto) { own.auto = false; show(); }
  });
  addEventListener("keyup", (e) => keys.delete(e.code));
  addEventListener("blur", () => { keys.clear(); push = null; });
  const press = (e) => {
    const r = pad.getBoundingClientRect(), half = r.width / 2;
    let x = (e.clientX - r.left - half) / half, y = -(e.clientY - r.top - half) / half;
    const d = Math.max(1, Math.hypot(x, y));
    x /= d; y /= d;
    push = [x, y];
    knob.style.transform = `translate(${x * half * 0.6}px, ${-y * half * 0.6}px)`;
  };
  const release = () => { push = null; knob.style.transform = ""; };
  pad.addEventListener("pointerdown", (e) => { pad.setPointerCapture(e.pointerId); own.auto = false; show(); press(e); e.preventDefault(); });
  pad.addEventListener("pointermove", (e) => { if (push) press(e); });
  for (const n of ["pointerup", "pointercancel", "lostpointercapture"]) pad.addEventListener(n, release);

  // Up on the pad is away from who looks: which way on the floor, and how
  // fast (0 to 1).
  function wish(robot, people) {
    if (own.auto) {
      while (leg < ROUTE.length && Math.hypot(ROUTE[leg][0] - robot.x, ROUTE[leg][1] - robot.y) < 0.1) leg++;
      if (leg === ROUTE.length) { own.auto = false; show(); return null; }
      const dx = ROUTE[leg][0] - robot.x, dy = ROUTE[leg][1] - robot.y, d = Math.hypot(dx, dy), ux = dx / d, uy = dy / d;
      // It waits for who is in the way.
      if (people.some((p) => Math.hypot(robot.x + 0.4 * ux - p.x, robot.y + 0.4 * uy - p.y) < 0.75)) return null;
      return [ux, uy, 1];
    }
    let [x, y] = push || [0, 0];
    for (const k of keys) { x += KEY[k][0]; y += KEY[k][1]; }
    const d = Math.hypot(x, y);
    if (d < 0.15) return null;
    const [ax, ay] = sim.away();
    return [(ax * y + ay * x) / d, (ay * y - ax * x) / d, Math.min(1, d)];
  }
  own.step = (dt, robot, people, speed) => {
    const last = been[been.length - 1];
    if (!last || Math.hypot(robot.x - last[0], robot.y - last[1]) > 0.2) been.push([robot.x, robot.y, robot.th]);
    const w = wish(robot, people);
    if (!w) return;
    const want = Math.atan2(w[1], w[0]), off = Math.atan2(Math.sin(want - robot.th), Math.cos(want - robot.th));
    robot.th += Math.max(-TURN * dt, Math.min(TURN * dt, off));
    if (own.auto && Math.abs(off) > 0.3) return;
    const s = speed * w[2] * dt, x = robot.x + w[0] * s, y = robot.y + w[1] * s;
    // Along a wall rather than into it.
    for (const [a, b] of [[x, y], [x, robot.y], [robot.x, y]]) if (sim.free(a, b)) { robot.x = a; robot.y = b; return; }
  };

  // --------------------------------------------------------------- its map
  own.ground = (x, y) => {
    const z = own.map.walk[Math.floor(y / CELL) * GW + Math.floor(x / CELL)];
    return z ?? 0;
  };
  // Where on the way it was driven it can first set off for `to` from: where
  // its map has a way, wide enough and no steeper than it walks (what is near
  // where it began it may never have faced); null if nowhere. Between four
  // places it can stand on, as the planner has the ground.
  function setsOff(to) {
    const z = own.map.stand, seen = new Uint8Array(z.length);
    const ok = (n) => {
      if (n < 0 || n % SW === SW - 1 || n >= SW * (SH - 1)) return false;
      const four = [z[n], z[n + 1], z[n + SW], z[n + SW + 1]], lo = Math.min(...four), hi = Math.max(...four);
      return hi < NOT_THERE_M && hi - lo <= 0.26;
    };
    const place = ([x, y]) => Math.floor(y / STAND_M - 0.5) * SW + Math.floor(x / STAND_M - 0.5);
    const todo = [place(to)].filter(ok);
    todo.forEach((n) => { seen[n] = 1; });
    while (todo.length) {
      const c = todo.pop();
      for (const n of [c - 1, c + 1, c - SW, c + SW]) if (ok(n) && !seen[n]) { seen[n] = 1; todo.push(n); }
    }
    return been.find((p) => seen[place(p)]) ?? null;
  }
  own.learn = (map) => {
    own.map = map;
    paint();
    show();
  };

  // What it has found, painted on the building.
  const tiles = new THREE.InstancedMesh(new THREE.BoxGeometry(CELL * 0.92, 0.012, CELL * 0.92), new THREE.MeshBasicMaterial({ transparent: true, opacity: 0.6, depthWrite: false }), GW * Math.round(H / CELL));
  tiles.frustumCulled = false;
  tiles.visible = false;
  scene.add(tiles);
  const m = new THREE.Matrix4(), c = new THREE.Color();
  function paint() {
    let n = 0;
    own.map.top.forEach((z, k) => {
      if (z == null || z > 1.25) return; // a wall
      m.setPosition(V(((k % GW) + 0.5) * CELL, (Math.floor(k / GW) + 0.5) * CELL, z + 0.03));
      tiles.setMatrixAt(n, m);
      tiles.setColorAt(n++, colour(z, c));
    });
    tiles.count = n;
    tiles.instanceMatrix.needsUpdate = true;
    if (tiles.instanceColor) tiles.instanceColor.needsUpdate = true;
  }

  function show() {
    const drives = own.on === "drive", ok = !drives || !!(own.from = own.map && setsOff(sim.to()));
    say.textContent = drives ? (own.auto ? L.driven : L.drive) : L.goes;
    found.textContent = !own.map ? "" : ok ? (drives ? L.ready : "") : L.notYet;
    found.classList.toggle("ok", ok);
    go.hidden = !drives; go.disabled = !ok;
    drive.hidden = !drives; drive.setAttribute("aria-pressed", own.auto);
    pad.hidden = !drives;
    tiles.visible = !!own.on && !!own.map;
    tiles.material.opacity = drives ? 0.6 : 0.35;
  }
  own.show = show;
  own.set = (on) => {
    if (on === "drive") { own.map = null; own.from = null; own.auto = false; leg = 0; been = []; }
    own.on = on;
    keys.clear(); release();
    panel.replaceChildren(...(on ? [say, found, buttons] : []));
    show();
  };
  return own;
}
