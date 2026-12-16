// The interactive demo: a 14 m x 8 m floor, people walking back and forth,
// and a robot that plans in space and time (nav.wasm in worker.js) around
// where they will be, or, for comparison, around where they are now.
const W = 14, H = 8, CELL = 0.1;
const GW = Math.round(W / CELL), GH = Math.round(H / CELL);
const REPLAN_S = 0.3;

const canvas = document.getElementById("view");
const ctx = canvas.getContext("2d");
const $ = (id) => document.getElementById(id);
const worker = new Worker("worker.js");

const SHAPES = {
  round: { radius: 0.25, outline: null },
  long: {
    // 0.8 m x 0.3 m, turning about its middle; it can back up.
    radius: 0.35,
    outline: [[0.4, 0.15], [-0.4, 0.15], [-0.4, -0.15], [0.4, -0.15]],
    limits: [0, 1.5],
  },
};

let occ = new Uint8Array(GW * GH);
let people = [];
let robot, start, goal, shape, plan, nextPlan, t, stats, pending;
let planId = 0;
let tool = "goal";
let paused = false;
let drag = null;

// ---------------------------------------------------------------- scenes

function wall(x0, y0, x1, y1, on = 1) {
  for (let j = Math.round(y0 / CELL); j < Math.round(y1 / CELL); j++)
    for (let i = Math.round(x0 / CELL); i < Math.round(x1 / CELL); i++)
      if (i >= 0 && j >= 0 && i < GW && j < GH) occ[j * GW + i] = on;
}

function border() {
  wall(0, 0, W, 0.1); wall(0, H - 0.1, W, H); wall(0, 0, 0.1, H); wall(W - 0.1, 0, W, H);
}

function person(ax, ay, bx, by, v = 1.0, phase = 0) {
  return { a: [ax, ay], b: [bx, by], v, r: 0.25, s: phase, dir: 1, wait: 0, x: ax, y: ay, vx: 0, vy: 0 };
}

const SCENES = {
  crossing: {
    label: "Corridor with side doors",
    build() {
      border();
      wall(0, 2.6, 4.5, 2.8); wall(6.5, 2.6, 8.5, 2.8); wall(10.5, 2.6, W, 2.8);
      wall(0, 5.2, 4.5, 5.4); wall(6.5, 5.2, 8.5, 5.4); wall(10.5, 5.2, W, 5.4);
      people = [
        person(5.5, 0.8, 5.5, 7.2, 1.1, 0.1),
        person(9.5, 7.2, 9.5, 0.8, 1.0, 0.4),
        person(12, 3.4, 1.5, 3.4, 0.9, 0.2),
        person(2.5, 4.5, 12.5, 4.5, 0.7, 0.6),
      ];
      return { shape: "round", start: [1.0, 4.0, 0], goal: [13.0, 4.0, null] };
    },
  },
  lobby: {
    label: "Lobby with pillars",
    build() {
      border();
      for (const [x, y] of [[4, 2.5], [4, 5.5], [7, 4], [10, 2.5], [10, 5.5]]) wall(x - 0.3, y - 0.3, x + 0.3, y + 0.3);
      people = [
        person(1.5, 1.6, 12.5, 1.6, 0.9, 0.3), person(12.5, 6.4, 1.5, 6.4, 1.0, 0.0),
        person(5.5, 0.8, 5.5, 7.2, 1.1, 0.5), person(8.5, 7.2, 8.5, 0.8, 0.8, 0.7),
        person(2.6, 7.2, 2.6, 0.8, 0.7, 0.2), person(11.8, 0.8, 11.8, 7.2, 1.0, 0.8),
      ];
      return { shape: "round", start: [1.0, 1.0, 0], goal: [13.0, 7.0, null] };
    },
  },
  bays: {
    label: "Long robot, narrow bays",
    build() {
      border();
      // Bays 0.7 m wide along the bottom, 1.2 m deep: too narrow for the
      // 0.8 m robot to turn in, so to face out it must back in.
      for (let k = 0; k < 10; k++) wall(3 + 0.9 * k, 0.1, 3.2 + 0.9 * k, 1.3);
      wall(0.1, 3.6, 2.5, 3.8); wall(11.5, 3.6, W - 0.1, 3.8);
      people = [person(1.5, 2.3, 12.5, 2.3, 0.6, 0.3), person(12.5, 5.5, 1.5, 5.5, 0.9, 0.0)];
      return { shape: "long", start: [1.2, 5.5, 0], goal: [7.15, 0.75, Math.PI / 2] };
    },
  },
};

function loadScene(name) {
  occ = new Uint8Array(GW * GH);
  const s = SCENES[name].build();
  $("shape").value = s.shape;
  start = s.start;
  goal = s.goal;
  sendMap();
  reset();
}

function reset() {
  shape = SHAPES[$("shape").value];
  robot = { x: start[0], y: start[1], th: start[2] };
  plan = nextPlan = null;
  pending = false;
  planId++; // answers to earlier queries are dropped
  t = 0;
  for (const p of people) p.s0 = p.s0 ?? p.s;
  for (const p of people) { p.s = p.s0; p.dir = 1; p.wait = 0; place(p); }
  stats = { contacts: 0, touching: false, closest: Infinity, ms: [], msWay: [], arrived: null, path: 0 };
  lastReplan = -1;
}

function sendMap() {
  const occupied = [];
  for (let i = 0; i < occ.length; i++) if (occ[i]) occupied.push(i);
  worker.postMessage({ kind: "map", body: { width: GW, height: GH, cell: CELL, origin: [0, 0], occupied } });
}

// ---------------------------------------------------------------- people

function place(p) {
  const dx = p.b[0] - p.a[0], dy = p.b[1] - p.a[1];
  p.x = p.a[0] + dx * p.s;
  p.y = p.a[1] + dy * p.s;
  const len = Math.hypot(dx, dy) || 1;
  const moving = p.wait <= 0;
  p.vx = moving ? (p.dir * p.v * dx) / len : 0;
  p.vy = moving ? (p.dir * p.v * dy) / len : 0;
}

function stepPeople(dt) {
  for (const p of people) {
    const len = Math.hypot(p.b[0] - p.a[0], p.b[1] - p.a[1]) || 1;
    if (p.wait > 0) p.wait -= dt;
    else {
      p.s += (p.dir * p.v * dt) / len;
      if (p.s >= 1 || p.s <= 0) { p.s = Math.min(1, Math.max(0, p.s)); p.dir = -p.dir; p.wait = 0.8; }
    }
    place(p);
  }
}

// ---------------------------------------------------------------- robot

function at(pl, tt) {
  const pts = pl.pts;
  if (tt <= pts[0][0]) return [pts[0][1], pts[0][2], 0];
  for (let i = 1; i < pts.length; i++) {
    if (pts[i][0] >= tt) {
      const [t0, x0, y0] = pts[i - 1], [t1, x1, y1] = pts[i];
      const u = t1 > t0 ? (tt - t0) / (t1 - t0) : 1;
      return [x0 + u * (x1 - x0), y0 + u * (y1 - y0), i];
    }
  }
  const e = pts[pts.length - 1];
  return [e[1], e[2], pts.length - 1];
}

function requestPlan() {
  if (pending || !goal) return;
  // Plan from where the robot will be once the answer is back.
  const avg = stats.ms.length ? stats.ms.slice(-5).reduce((a, b) => a + b, 0) / Math.min(5, stats.ms.length) : 100;
  const lead = Math.min(1.0, Math.max(0.15, (1.5 * avg) / 1000));
  const tq = t + lead;
  const [x, y] = plan ? at(plan, tq) : [robot.x, robot.y];
  const forecastOn = $("mode").value === "forecast";
  pending = true;
  worker.postMessage({
    kind: "plan",
    id: ++planId,
    body: {
      start: [x, y, robot.th],
      goal: goal[2] == null || !shape.outline ? [goal[0], goal[1]] : goal,
      t: tq,
      radius: shape.radius,
      speed: Number($("speed").value),
      people: people.map((p) => [p.x + p.vx * lead, p.y + p.vy * lead, forecastOn ? p.vx : 0, forecastOn ? p.vy : 0, p.r]),
      sigma_growth: forecastOn ? 0.1 : 0.0,
      footprint: shape.outline,
      limits: shape.limits ? [Number($("speed").value), 0, Number($("speed").value), shape.limits[1]] : undefined,
      expansions: Number($("budget").value),
    },
  });
}

worker.onmessage = (e) => {
  const r = e.data;
  pending = false;
  stats.ms.push(r.ms);
  if (stats.arrived == null) stats.msWay.push(r.ms);
  if (r.id !== planId) return;
  if (r.error) { $("status").textContent = "No plan: " + r.error; return; }
  const end = r.plan[r.plan.length - 1];
  const target = r.aim || goal;
  const short = target && Math.hypot(end[1] - target[0], end[2] - target[1]) > 0.2;
  $("status").textContent = short ? "Partial plan: the search stopped at its budget before reaching the goal." : "";
  nextPlan = { pts: r.plan, facing: r.facing, aim: r.aim };
};

function stepRobot(dt) {
  if (nextPlan && t >= nextPlan.pts[0][0]) { plan = nextPlan; nextPlan = null; }
  if (!plan) return;
  const [x, y, i] = at(plan, t);
  const moved = Math.hypot(x - robot.x, y - robot.y);
  stats.path += moved;
  let want = robot.th;
  if (shape.outline && plan.facing && plan.facing[i] != null) want = plan.facing[i];
  else if (moved > 0.02 * dt * 30) want = Math.atan2(y - robot.y, x - robot.x);
  const err = Math.atan2(Math.sin(want - robot.th), Math.cos(want - robot.th));
  robot.th += Math.max(-6 * dt, Math.min(6 * dt, err));
  robot.x = x;
  robot.y = y;
  if (goal && stats.arrived == null && Math.hypot(goal[0] - x, goal[1] - y) <= 0.15) stats.arrived = t;
}

// The robot's outline (or circle) against a person: overlapping?
function robotGap(p) {
  if (!shape.outline) return Math.hypot(p.x - robot.x, p.y - robot.y) - shape.radius - p.r;
  const c = Math.cos(robot.th), s = Math.sin(robot.th);
  const lx = c * (p.x - robot.x) + s * (p.y - robot.y), ly = -s * (p.x - robot.x) + c * (p.y - robot.y);
  const o = shape.outline;
  const minx = Math.min(...o.map((v) => v[0])), maxx = Math.max(...o.map((v) => v[0]));
  const miny = Math.min(...o.map((v) => v[1])), maxy = Math.max(...o.map((v) => v[1]));
  const dx = Math.max(minx - lx, 0, lx - maxx), dy = Math.max(miny - ly, 0, ly - maxy);
  return Math.hypot(dx, dy) - p.r;
}

function score() {
  let touching = false;
  for (const p of people) {
    const g = robotGap(p);
    if (stats.arrived == null) stats.closest = Math.min(stats.closest, g);
    if (g < 0) touching = true;
  }
  if (touching && !stats.touching && stats.arrived == null) stats.contacts++;
  stats.touching = touching;
}

// ---------------------------------------------------------------- loop

let lastReplan = -1, last = performance.now();
function frame(now) {
  const dt = Math.min(0.05, (now - last) / 1000) * Number($("rate").value);
  last = now;
  if (!paused) {
    t += dt;
    stepPeople(dt);
    stepRobot(dt);
    score();
    if (t - lastReplan >= REPLAN_S && !pending && !(stats.arrived != null && !people.length)) {
      lastReplan = t;
      requestPlan();
    }
  }
  draw();
  requestAnimationFrame(frame);
}

// ---------------------------------------------------------------- drawing

let scale = 60;
function resize() {
  // The whole floor in view: no wider than the page, no taller than 70% of it.
  scale = Math.min(canvas.parentElement.clientWidth / W, (0.7 * window.innerHeight) / H);
  const w = W * scale;
  const dpr = window.devicePixelRatio || 1;
  canvas.style.width = w + "px";
  canvas.style.height = H * scale + "px";
  canvas.width = Math.round(w * dpr);
  canvas.height = Math.round(H * scale * dpr);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
}
const X = (x) => x * scale, Y = (y) => (H - y) * scale;
const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();

function drawRobotShape(x, y, th, fill, stroke) {
  ctx.beginPath();
  if (shape.outline) {
    const c = Math.cos(th), s = Math.sin(th);
    shape.outline.forEach(([px, py], k) => {
      const wx = x + c * px - s * py, wy = y + s * px + c * py;
      k ? ctx.lineTo(X(wx), Y(wy)) : ctx.moveTo(X(wx), Y(wy));
    });
    ctx.closePath();
  } else ctx.arc(X(x), Y(y), shape.radius * scale, 0, Math.PI * 2);
  if (fill) { ctx.fillStyle = fill; ctx.fill(); }
  if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = 1.5; ctx.stroke(); }
}

function draw() {
  const W_ = canvas.width, H_ = canvas.height;
  ctx.fillStyle = css("--floor");
  ctx.fillRect(0, 0, W_, H_);
  ctx.fillStyle = css("--wall");
  for (let j = 0; j < GH; j++)
    for (let i = 0; i < GW; i++)
      if (occ[j * GW + i]) ctx.fillRect(X(i * CELL), Y((j + 1) * CELL), CELL * scale + 0.5, CELL * scale + 0.5);

  const forecastOn = $("mode").value === "forecast";
  // People: now, and where the planner expects them in 1, 2, 3 s.
  for (const p of people) {
    ctx.strokeStyle = css("--route");
    ctx.setLineDash([4, 4]);
    ctx.beginPath(); ctx.moveTo(X(p.a[0]), Y(p.a[1])); ctx.lineTo(X(p.b[0]), Y(p.b[1])); ctx.stroke();
    ctx.setLineDash([]);
    if (forecastOn)
      for (let k = 1; k <= 3; k++) {
        ctx.beginPath();
        ctx.arc(X(p.x + p.vx * k), Y(p.y + p.vy * k), (p.r + 0.1 * k) * scale, 0, Math.PI * 2);
        ctx.fillStyle = css("--person-ghost");
        ctx.fill();
      }
    ctx.beginPath();
    ctx.arc(X(p.x), Y(p.y), p.r * scale, 0, Math.PI * 2);
    ctx.fillStyle = css("--person");
    ctx.fill();
  }

  // The plan, and where it has the robot in 1, 2, 3 s.
  if (plan) {
    ctx.strokeStyle = css("--plan");
    ctx.lineWidth = 2;
    ctx.beginPath();
    plan.pts.forEach(([, x, y], k) => (k ? ctx.lineTo(X(x), Y(y)) : ctx.moveTo(X(x), Y(y))));
    ctx.stroke();
    for (let k = 1; k <= 3; k++) {
      const [x, y, i] = at(plan, t + k);
      const th = shape.outline && plan.facing ? plan.facing[i] ?? robot.th : robot.th;
      drawRobotShape(x, y, th, null, css("--plan"));
    }
  }

  if (plan && plan.aim && goal && Math.hypot(plan.aim[0] - goal[0], plan.aim[1] - goal[1]) > 0.2) {
    // Where this plan aims: 4 m along the route around the walls.
    const [ax, ay] = plan.aim;
    ctx.strokeStyle = css("--goal");
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(X(ax) - 5, Y(ay) - 5); ctx.lineTo(X(ax) + 5, Y(ay) + 5);
    ctx.moveTo(X(ax) + 5, Y(ay) - 5); ctx.lineTo(X(ax) - 5, Y(ay) + 5);
    ctx.stroke();
  }
  if (goal) {
    ctx.strokeStyle = css("--goal");
    ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(X(goal[0]), Y(goal[1]), 0.15 * scale, 0, Math.PI * 2); ctx.stroke();
    if (goal[2] != null) {
      ctx.beginPath(); ctx.moveTo(X(goal[0]), Y(goal[1]));
      ctx.lineTo(X(goal[0] + 0.4 * Math.cos(goal[2])), Y(goal[1] + 0.4 * Math.sin(goal[2]))); ctx.stroke();
    }
  }

  drawRobotShape(robot.x, robot.y, robot.th, stats.touching ? css("--contact") : css("--robot"), null);
  ctx.strokeStyle = css("--floor");
  ctx.lineWidth = 2;
  ctx.beginPath(); ctx.moveTo(X(robot.x), Y(robot.y));
  ctx.lineTo(X(robot.x + 0.2 * Math.cos(robot.th)), Y(robot.y + 0.2 * Math.sin(robot.th))); ctx.stroke();

  if (drag && drag.kind === "person") {
    ctx.strokeStyle = css("--person"); ctx.setLineDash([4, 4]);
    ctx.beginPath(); ctx.moveTo(X(drag.x0), Y(drag.y0)); ctx.lineTo(X(drag.x), Y(drag.y)); ctx.stroke();
    ctx.setLineDash([]);
  }

  const ms = stats.msWay.length ? stats.msWay : stats.ms.slice(-20);
  $("contacts").textContent = stats.contacts;
  $("closest").textContent = isFinite(stats.closest) ? Math.max(0, stats.closest).toFixed(2) + " m" : "–";
  $("arrived").textContent = stats.arrived != null ? stats.arrived.toFixed(1) + " s" : "–";
  $("ms").textContent = ms.length ? (ms.reduce((a, b) => a + b, 0) / ms.length).toFixed(0) + " ms" : "–";
  $("clock").textContent = t.toFixed(1) + " s";
}

// ---------------------------------------------------------------- input

function world(e) {
  const r = canvas.getBoundingClientRect();
  return [(e.clientX - r.left) / scale, H - (e.clientY - r.top) / scale];
}

canvas.addEventListener("contextmenu", (e) => e.preventDefault());
canvas.addEventListener("pointerdown", (e) => {
  const [x, y] = world(e);
  if (e.button === 2) {
    // Right-click: remove the nearest person.
    let best = -1, bd = 0.6;
    people.forEach((p, k) => { const d = Math.hypot(p.x - x, p.y - y); if (d < bd) { bd = d; best = k; } });
    if (best >= 0) people.splice(best, 1);
    return;
  }
  canvas.setPointerCapture(e.pointerId);
  drag = { kind: tool, x0: x, y0: y, x, y, erase: e.shiftKey };
  if (tool === "wall") paint(x, y, drag.erase);
});
canvas.addEventListener("pointermove", (e) => {
  if (!drag) return;
  [drag.x, drag.y] = world(e);
  if (drag.kind === "wall") paint(drag.x, drag.y, drag.erase);
});
canvas.addEventListener("pointerup", () => {
  if (!drag) return;
  const { kind, x0, y0, x, y } = drag;
  const far = Math.hypot(x - x0, y - y0) > 0.2;
  if (kind === "goal") {
    goal = [x0, y0, far ? Math.atan2(y - y0, x - x0) : null];
    stats.arrived = null; stats.contacts = 0; stats.closest = Infinity; stats.msWay = [];
    plan = nextPlan = null; lastReplan = -1; planId++;
  } else if (kind === "person" && far) {
    const p = person(x0, y0, x, y, Number($("pspeed").value), 0);
    p.s0 = 0;
    people.push(p);
  } else if (kind === "robot") {
    start = [x0, y0, far ? Math.atan2(y - y0, x - x0) : 0];
    reset();
  } else if (kind === "wall") sendMap();
  drag = null;
});

function paint(x, y, erase) {
  wall(x - 0.15, y - 0.15, x + 0.15, y + 0.15, erase ? 0 : 1);
}

document.querySelectorAll("[data-tool]").forEach((b) =>
  b.addEventListener("click", () => {
    tool = b.dataset.tool;
    document.querySelectorAll("[data-tool]").forEach((o) => o.setAttribute("aria-pressed", o === b));
  })
);
$("scene").addEventListener("change", () => loadScene($("scene").value));
$("shape").addEventListener("change", reset);
$("mode").addEventListener("change", reset);
$("reset").addEventListener("click", reset);
$("pause").addEventListener("click", () => {
  paused = !paused;
  $("pause").textContent = paused ? "Play" : "Pause";
});
window.addEventListener("resize", resize);

for (const [k, s] of Object.entries(SCENES)) {
  const o = document.createElement("option");
  o.value = k; o.textContent = s.label;
  $("scene").appendChild(o);
}
resize();
loadScene("crossing");
requestAnimationFrame(frame);
