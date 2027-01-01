// The interactive demo, in 3D: a 14 m x 8 m room 2.6 m high, people walking
// back and forth, and a robot that plans in space and time (nav.wasm in
// worker.js) around where they will be, or, for comparison, around where
// they are now. A drone plans over people and furniture, under the ceiling.
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { RoomEnvironment } from "three/addons/environments/RoomEnvironment.js";
import { Crowd, makePerson, makeTable, makeCounter, makePillar, makeShelf, makeStall, makeStep, makeLoft, makeRail, makeLowTable, floorTexture, FLOOR_M, makeRoundRobot, makeDrone, makeCarrier } from "./models.js";
import { loadPeople, bodyReady, warmPeople, makeBody } from "./people.js";
import { loadGo2, go2Ready, makeGo2 } from "./robots.js";
import { makeRoom, surface, roomLight } from "./room.js";
import { makeHoles, DEEP } from "./holes.js";

const W = 14, H = 8, TOP = 2.6, CELL = 0.1;
const GW = Math.round(W / CELL), GH = Math.round(H / CELL), GD = Math.round(TOP / CELL);
const REPLAN_S = 0.3;
const PERSON_TALL = 1.75;

const $ = (id) => document.getElementById(id);
const worker = new Worker("worker.js");
// The page's language (ja.html sets lang="ja"); English otherwise.
const JA = document.documentElement.lang === "ja";
const L = JA
  ? {
      noPlan: (e) => `経路なし（${e}）。待機します。`,
      oneFloor: "1 フロアの地図では階段も中2階も壁: ゴールへの道がありません。待機します。",
      partial: "途中までの経路: ゴールに届く前に探索が上限に達しました。",
      contact: "接触！",
      noGL: "このデモには WebGL が必要ですが、このブラウザでは使えません。",
      view: "部屋・人・ロボットの3D表示",
      now: "今",
      forecast: "予測",
      costmap: "コストマップ",
      contacts: (n) => `接触 ${n} 回`,
      floor: "床の上",
      reached: (t, n, st) => `${t} 秒で到着 · 接触 ${n} 回 · ${st}`,
      best: " 自己ベスト",
      tally: (d, c) => `ゴール ${d} 回、うち誰にも触れずに ${c} 回`,
      play: "再生",
      pause: "一時停止",
      sec: " 秒",
      cut: "立ち話の輪を横切りました",
      cutLine: "行列を横切りました",
      slow: "減速: ドアの向こうが見えません",
      looks: "体を傾けて、階段の上を見ています",
      hole: {
        dig: "行く手の床に穴をあける", eyes: "床も見えるように、背中の 3D レーザーに替えました", sees: "床がないと気づきました", waits: "穴の向こうへ行く道がありません。人の通り道を空けて待ちます。", fell: "穴に落ちた！",
        blind: "レーザーで床が見える前に落ちました。足元から約 1.3 m は見えません。「やり直し」でスタートに戻ります。",
        costmap: "この設定のロボットは床を見ていないので、落ちました。「やり直し」でスタートに戻ります。",
        who: "穴に気づけるのは、自分で歩く四足ロボットだけです", where: "穴をあけられるのは、1 階の何もない床だけです", near: "ロボットに近すぎます", pick: "床をクリックかドラッグすると、そこに穴があきます",
      },
      own: {
        begin: "地図も自分で作らせる: 一度運転する", go: "この地図で、自分で登る", auto: "おまかせで一周", again: "地図を作り直す", stop: "やめる",
        drive: "矢印キー（WASD）か右下のパッドで運転してください。背中の 3D レーザーで見つけた床と段が塗られていきます。人はよけません。",
        driven: "決まった道を運転中です。キーかパッドに触れると、いつでも替われます。",
        ready: "ゴールまでの道が地図でつながりました。もう自分で行けます。", notYet: "この地図では、まだゴールまでの道が分かりません。塗られていない所へ顔を向けてください。",
        goes: "いま作った地図だけを使って、自分で歩いています。人を見分けるのも、この地図と比べてです。",
      },
      cuts: (n) => `輪を横切った ${n} 回`,
      cutsLine: (n) => `行列を横切った ${n} 回`,
      why: { wait: (s) => `${s} 秒待ちます: 人が通り過ぎるまで`, behind: "人の後ろを通ります", ahead: "人より先に前を通ります", way: "向かってくる人に道を空けます", overtake: "前の人を追い越します" },
    }
  : {
      noPlan: (e) => "No plan: " + e + " Waiting.",
      oneFloor: "On a one-floor map the stairs and the loft are walls: no way to the goal. Waiting.",
      partial: "Partial plan: the search stopped at its budget before reaching the goal.",
      contact: "Contact!",
      noGL: "This demo needs WebGL, which this browser does not offer.",
      view: "3D view of the room, people and robot",
      now: "now",
      forecast: "forecast",
      costmap: "costmap view",
      contacts: (n) => n + (n === 1 ? " contact" : " contacts"),
      cut: "Cut through a group talking",
      cutLine: "Cut through a queue",
      slow: "Slowing: can't see through the doorway",
      looks: "Leaning back to look up the stairs",
      hole: {
        dig: "Dig a hole in its way", eyes: "Now with the 3D laser on its back, which sees the floor", sees: "It sees that the floor is not there", waits: "No way past the hole. It waits where nobody walks.", fell: "It fell in!",
        blind: "It fell in before its laser saw that the floor is not there: it sees none nearer than some 1.3 m. Restart puts it back.",
        costmap: "Set like this it does not look at the floor, and fell in. Restart puts it back.",
        who: "Only for the quadruped, walking by itself", where: "Holes go in the ground floor, where nothing stands", near: "Too close to the robot", pick: "Click the floor, or drag over it, for a hole there",
      },
      own: {
        begin: "Let it make its own map: drive it round once", go: "Climb by itself, on this map", auto: "Drive it for me", again: "New map", stop: "Stop this",
        drive: "Drive it: arrow keys (WASD) or the pad on the view. The floor and steps it finds with the 3D laser on its back are painted in. It does not avoid people while you drive.",
        driven: "Driving a set round. Touch a key or the pad to take over.",
        ready: "Its map now has a way to the goal: it can go by itself.", notYet: "Its map has no way to the goal yet: turn it to face what is not painted.",
        goes: "It walks by itself on the map it has just made, and on nothing else: people, too, are what does not fit that map.",
      },
      cuts: (n) => `cut through a group ${n}×`,
      cutsLine: (n) => `cut through a queue ${n}×`,
      why: { wait: (s) => `Waiting ${s} s for someone to pass`, behind: "Passing behind someone", ahead: "Going ahead of someone", way: "Making way for someone coming", overtake: "Overtaking someone" },
      floor: "on the floor",
      reached: (t, n, st) => `Reached in ${t} s · ${n} contact${n === 1 ? "" : "s"} · ${st}`,
      best: " best",
      tally: (d, c) => `${d} goal${d === 1 ? "" : "s"} reached, ${c} without touching anyone`,
      play: "Play",
      pause: "Pause",
      sec: " s",
    };

// compare.html shows two of this page side by side (?embed), each told
// which way to see people, and keeps them in step by messages.
const Q = new URLSearchParams(location.search);
const EMBED = Q.has("embed") && window.parent !== window;
// ?record: the page steps only when told (window.__rec), 1/30 s at a
// time, waiting for each plan, so a video shows the sim at an even pace
// however slow the machine. Clocks for animation follow the sim's.
const RECORD = Q.has("record");
// ?before=S: people have walked for S s when the robot starts.
const BEFORE = Number(Q.get("before")) || 0;
// ?record&lag=S: each plan is held until S s of sim time after it was
// asked for, as on a machine that plans that slowly.
const LAG = RECORD ? Number(Q.get("lag")) || 0 : 0;
let lagged = null;
const AMARGIN = Number(Q.get("amargin")) || 0;
let recClock = 0;
const wall = () => (RECORD ? recClock * 1000 : performance.now());
const post = (m) => { if (EMBED) window.parent.postMessage(m, location.origin); };
if (EMBED) document.body.classList.add("embed");
const SHAPES = {
  round: { radius: 0.25, z: 0.15, tall: 0.3 },
  long: {
    // 0.8 m x 0.3 m, turning about its middle; it can back up.
    radius: 0.35, z: 0.15, tall: 0.3,
    outline: [[0.4, 0.15], [-0.4, 0.15], [-0.4, -0.15], [0.4, -0.15]],
    turn: 1.5,
  },
  // Flies at the height picked (a cell's middle), climbing 0.5 m/s.
  drone: { radius: 0.25, climb: 0.5, tall: 0.1 },
  // A quadruped: walks on the ground, stairs included, where a scene has
  // one (see terrain); elsewhere a round robot.
  legged: { radius: 0.3, z: 0.3, tall: 0.5, legs: true },
};
// The ground of a scene with more than one level: its height at (x, y).
let terrain = null;
// Other robots of the same shape, planned with this one each round (see
// "team" in web/src/lib.rs): [x, y, heading, goal x, goal y] each, and
// their state.
let teamSpec = [], mates = [];
// A scene whose goal is a person walking (their index): meet them, 0.8 m
// to their side. The forecast planner goes to where it can be when they
// pass; the costmap side re-plans to where they are now, as following a
// moving goal does.
let meet = null;
// The explanation on show (see explain) and till when.
let lastWhy = null, whyUntil = -1;
// People standing together talking: [x, y, r] of the space they face into,
// drawn on the floor; going through it is counted. In "People talking in
// groups" neither planner is told about them; in "A pair talking across
// the way" the forecast planner finds them (tellGroups) from who stands
// in sight and which way they face, and plans round a still disc on the
// space between them, unless ?untold. ?facenoise=D errs each person's
// facing by up to D degrees, as a body-pose estimate would.
let groups = [], tellGroups = false, found = [];
// Conversations among the people in sight: two standing people within
// 3.5 m who each face within 60 degrees of the other are talking; those
// linked so are one group, its space centred among them, as wide as they
// stand from its centre.
function findGroups(on) {
  const noise = Number(Q.get("facenoise") || 0) * Math.PI / 180;
  const st = on.filter((p) => !p.v && p.face != null);
  const face = st.map((p, i) => p.face + noise * Math.sin(12.9898 * (i + 1) * 78.233));
  const link = st.map((_, i) => i);
  const root = (i) => (link[i] === i ? i : (link[i] = root(link[i])));
  const off = (a) => Math.abs(Math.atan2(Math.sin(a), Math.cos(a)));
  for (let i = 0; i < st.length; i++) for (let j = i + 1; j < st.length; j++) {
    const dx = st[j].x - st[i].x, dy = st[j].y - st[i].y, ang = Math.atan2(dy, dx);
    if (Math.hypot(dx, dy) < 3.5 && off(face[i] - ang) < Math.PI / 3 && off(face[j] - ang - Math.PI) < Math.PI / 3) link[root(i)] = root(j);
  }
  const by = new Map();
  st.forEach((p, i) => { const r = root(i); if (!by.has(r)) by.set(r, []); by.get(r).push(p); });
  return [...by.values()].filter((g) => g.length > 1).map((g) => {
    const cx = g.reduce((a, p) => a + p.x, 0) / g.length, cy = g.reduce((a, p) => a + p.y, 0) / g.length;
    return [cx, cy, g.reduce((a, p) => a + Math.hypot(p.x - cx, p.y - cy), 0) / g.length];
  });
}
// People standing in a queue: [x0, y0, x1, y1], its front to its back,
// drawn on the floor; going between them is counted. The forecast planner
// finds them (tellQueues) from who stands in sight and which way they
// face, and stays out of the strip they stand in as of a wall, unless
// ?untold. ?facenoise=D errs each person's facing as for conversations.
let queues = [], tellQueues = false, foundQ = [];
const QUEUE_HALF_M = 0.3;
// Queues among the people in sight: two standing people within 1.8 m who
// face within 30 degrees of the same way, one within 30 degrees of
// straight behind the other, are in line; those linked so are one queue,
// of three or more. Returns each as its people front to back.
function findQueues(on) {
  const noise = Number(Q.get("facenoise") || 0) * Math.PI / 180;
  const st = on.filter((p) => !p.v && p.face != null).map((p, i) => ({ p, face: p.face + noise * Math.sin(12.9898 * (i + 1) * 78.233) }));
  const link = st.map((_, i) => i);
  const root = (i) => (link[i] === i ? i : (link[i] = root(link[i])));
  const off = (a) => Math.abs(Math.atan2(Math.sin(a), Math.cos(a)));
  for (let i = 0; i < st.length; i++) for (let j = i + 1; j < st.length; j++) {
    const a = st[i], b = st[j], dx = b.p.x - a.p.x, dy = b.p.y - a.p.y, ang = Math.atan2(dy, dx);
    if (Math.hypot(dx, dy) < 1.8 && off(a.face - b.face) < Math.PI / 6 && (off(ang - a.face) < Math.PI / 6 || off(ang - a.face - Math.PI) < Math.PI / 6)) link[root(i)] = root(j);
  }
  const by = new Map();
  st.forEach(({ p }, i) => { const r = root(i); if (!by.has(r)) by.set(r, []); by.get(r).push(p); });
  return [...by.values()].filter((q) => q.length > 2).map((q) => {
    const ux = Math.cos(q[0].face), uy = Math.sin(q[0].face);
    return q.sort((a, b) => b.x * ux + b.y * uy - (a.x * ux + a.y * uy));
  });
}
// Blind doorways: both planners are sent only the people in sight (a
// clear line at 1 m up), as sensors would see them. Each lane is a way
// someone may step out, [deep x, y, mouth x, y]. While part of a lane is
// out of sight, the forecast planner caps its speed by how near the mouth
// ahead of it is (0.35 m/s within 1 m, rising 0.35 m/s a metre): it could stop, or
// step aside, for someone who steps out. A costmap has no notion of what
// it cannot see.
let blind = [], blindSlow = true;
const PH = (Q.get("ph") || "0.9,0.17").split(",").map(Number);
// Whether the last plan was slowed for a doorway it cannot see through.
let slowed = false;
function los(x0, y0, x1, y1) {
  const n = Math.ceil(Math.hypot(x1 - x0, y1 - y0) / 0.05), k = Math.round(1.0 / CELL);
  for (let s = 1; s < n; s++) {
    const i = Math.floor((x0 + ((x1 - x0) * s) / n) / CELL), j = Math.floor((y0 + ((y1 - y0) * s) / n) / CELL);
    if (occ[(k * GH + j) * GW + i]) return false;
  }
  return true;
}
function blindCap(x, y, vmax) {
  let cap = vmax;
  const gx = goal[0] - x, gy = goal[1] - y, gl = Math.hypot(gx, gy) || 1;
  for (const [ax, ay, bx, by] of blind) {
    // Behind it (by more than 0.5 m, on the way to the goal): left behind.
    if (((bx - x) * gx + (by - y) * gy) / gl < -0.5) continue;
    const len = Math.hypot(ax - bx, ay - by);
    let hidden = false;
    for (let d = 0; d <= len && !hidden; d += 0.1) hidden = !los(x, y, bx + ((ax - bx) * d) / len, by + ((ay - by) * d) / len);
    if (hidden) cap = Math.min(cap, Math.max(0.35, 0.35 + 0.35 * (Math.hypot(x - bx, y - by) - 1)));
  }
  return cap;
}
// A sliding door on a timer: one 2 m panel across the doorway at x = 7
// (y 3 to 5) that slides down into the wall. Open till 4.5 s, closed from
// 5.5 s to 15 s, open again from 16 s; every 24 s.
let door = false;
// (s: how open it is that far into its timetable, 0 to 1).
const DOORS = {
  auto: { x: 7.0, y0: 3.0, len: 2.0, r: 0.15, every: 24, open: (s) => (s < 4.5 ? 1 : s < 5.5 ? 5.5 - s : s < 15 ? 0 : s < 16 ? s - 15 : 1) },
  // A lift's: it comes, and opens, at 5 s, with people in it.
  lift: { x: 8.5, y0: 3.4, len: 1.2, r: 0.15, every: 60, open: (s) => (s < LIFT_S ? 0 : s < LIFT_S + 1 ? s - LIFT_S : s < 58 ? 1 : 0) },
};
const LIFT_S = 5;
let DOOR = DOORS.auto;
function doorOpen(tt) {
  return DOOR.open(((tt % DOOR.every) + DOOR.every) % DOOR.every);
}
const doorLo = (tt) => DOOR.y0 - DOOR.len * doorOpen(tt);
// The panel as discs every 0.25 m, at time tt.
function doorDiscs(tt) {
  const lo = doorLo(tt), out = [];
  for (let d = DOOR.r; d <= DOOR.len - DOOR.r + 1e-6; d += 0.25) out.push([DOOR.x, lo + d]);
  return out;
}
// A scene where the quadruped may crouch: it is planned in posture space,
// x and y and, as the third axis, crouched (z 0.05) or standing (0.15),
// as examples/splat_crawl.rs does. Standing it needs 0.55 m, crouched 0.35.
let posture = false;
const POSE = { crouch: 0.05, stand: 0.15, standTop: 0.55, crouchTop: 0.35 };
const crawling = () => posture && shape.legs;
const onGround = () => !!(terrain && shape.legs);
// The map of heights it makes itself (own.js), once asked for: while it is
// driven ("drive"), and then on it ("go").
let own = null;
const driven = () => own?.on === "drive", onOwn = () => own?.on === "go";
const groundAt = (x, y) => (terrain ? terrain(x, y) : 0);
// As the robot has it.
const groundTo = (x, y) => (onOwn() ? own.ground(x, y) : groundAt(x, y));
const eyesKind = () => (own?.on ? "mid" : $("eyes").value);

// How the quadruped knows of people where there are stairs: told ("told"),
// or by the laser on its body ("laser": held level; "look": it leans its
// body to see where it is going; "dome": one that sees all round and up;
// "chin": that one where a Go2 has it, under the chin, facing down;
// "mid": a Mid-360 on its back, 13 degrees nose down). The laser, whom it finds and the tracks
// are the module's `sense`, in a worker of its own, 10 times a second.
// So is the round robot's in a scene with `eyes` (it cannot lean).
let sensed = false;
const hasEyes = () => $("mode").value === "forecast" && (onGround() || (sensed && !shape.climb && !crawling()));
const leaner = () => onGround() && eyesKind() === "look";
const chinned = () => onGround() && eyesKind() === "chin";
const domed = () => onGround() && ["dome", "chin", "mid"].includes(eyesKind());
const eyesOpen = () => hasEyes() && eyesKind() !== "told";
const EYE = { hz: 10, leanRate: 1.2, lookM: 5, narrow: 0.1 };
// Whether it plans on people stepping aside, where they do: as set by hand;
// else when told where people are, not on its own laser, where with a
// quarter of them walking on regardless it touched someone in 15 of 40
// runs, 3 without.
let knowsWish = null;
let eyesWish = "told"; // as picked; where it cannot lean, "look" is "laser"
let eyeWorker = null, tracks = [], scan = null, sensing = 0, scans = 0, scanned = -1; // sensing: scans not yet answered
let lean = [0, 0], leans = [0, 0], eyeRun = 0;
// On the stairs its laser's plane tilts with it: who comes down is out of it
// as soon as it has stepped back to let them by, and it set off up again into
// them. So whom it saw walk it keeps in mind a while (`hold` s; ?mind=0: not),
// walking on; and someone lost for long (their place unsure by `lost` m) it
// leaves out: they might be anywhere, and no plan was free of them.
const MIND = { hold: Number(Q.get("mind") ?? 4), since: 0.5, sure: 0.4, lost: 0.6, same: 0.8, walks: 0.4 };
let known = new Map(); // id: who, as last seen well
function remember({ tracks, t }) {
  if (!MIND.hold || !onGround()) return;
  const sure = tracks.filter((q) => q[5] < MIND.sure);
  const by = (k, x, y) => Math.hypot(x - k.x - k.vx * (t - k.t), y - k.y - k.vy * (t - k.t)) < MIND.same;
  for (const [id, x, y, vx, vy] of sure) {
    let from = known.get(id)?.from ?? t;
    // The same person under a new number.
    for (const [other, k] of known) if (other !== id && !sure.some((q) => q[0] === other) && by(k, x, y)) { from = Math.min(from, k.from); known.delete(other); }
    known.set(id, { from, t, x, y, vx, vy });
  }
  for (const [id, k] of known)
    if (k.t !== t && (t - k.t > MIND.hold || k.t - k.from < MIND.since || Math.hypot(k.vx, k.vy) < MIND.walks)) known.delete(id);
}
function eyeMessage(e) {
  if (e.data.id !== eyeRun) return; // from before a reset
  sensing--;
  if (e.data.blind) { eyesWish = "told"; reset(); return; }
  if (e.data.error) return;
  if (e.data.map && driven()) own.learn(e.data.map);
  if (e.data.drops && holes.found(e.data.drops)) noFloor();
  remember(e.data);
  tracks = e.data.tracks;
  scan = e.data;
  if (e.data.looked && !chinned()) leans = e.data.lean;
}
// What the laser can hit, and nothing seen yet.
function openEyes() {
  eyeRun++;
  walkers = new Map();
  went = [];
  streams = [];
  ahead = null;
  tracks = []; scan = null; lately = []; sensing = 0; scans = 0; scanned = -1; known = new Map();
  lean = [0, 0]; leans = [0, 0];
  $("eyes").value = ["look", "dome", "chin", "mid"].includes(eyesWish) && !onGround() ? "laser" : eyesWish;
  if (holes.found([])) postGround();
  const on = eyesOpen();
  $("knows").checked = knowsWish ?? !on;
  $("eyes").disabled = !hasEyes() || !!own?.on;
  for (const v of ["look", "dome", "chin", "mid"]) $("eyes").querySelector(`[value=${v}]`).disabled = !onGround();
  if (!on) return;
  if (!eyeWorker) { eyeWorker = new Worker("worker.js"); eyeWorker.onmessage = eyeMessage; }
  sendTops();
}
// `same`: the same building, but for its holes; what it has seen is kept.
function sendTops(same) {
  const z = new Array(GW * GH).fill(0);
  for (let i = 0; i < occ.length; i++) if (occ[i]) z[i % (GW * GH)] = Math.max(z[i % (GW * GH)], Math.round((Math.floor(i / (GW * GH)) + 1) * 10) / 100);
  eyeWorker.postMessage({ kind: "tops", body: { width: GW, height: GH, cell: CELL, z, known: onOwn() ? own.map.top : undefined, holes: holes.list.map((h) => [...h, DEEP]), same } });
}
// The laser meets shins, not bodies: which way someone faces, and how far one
// leg is before the other (m): a step of up to 0.2 m either way, two in 1.1 m.
const SHINS = Q.get("shins") !== "0"; // ?shins=0: round bodies, as before
function stride(p) {
  if (!SHINS || p.kind === "chair") return [];
  const s = (p.stride ??= { x: p.x, y: p.y, gone: 0, to: p.face ?? 0 });
  const dx = p.x - s.x, dy = p.y - s.y, d = Math.hypot(dx, dy);
  if (d > 1e-3 && d < 0.5) { s.gone += d; s.to = Math.atan2(dy, dx); }
  s.x = p.x; s.y = p.y;
  return [s.to, 0.2 * Math.sin((2 * Math.PI * s.gone) / 1.1)];
}
function look(at_s) {
  const slope = (groundAt(robot.x + 0.3, robot.y) - groundAt(robot.x - 0.3, robot.y)) / 0.6;
  // Where the plan goes in the next 5 m, every third scan, to lean for.
  const ahead = [], looked = leaner() && plan && scans % 3 === 0;
  if (looked) {
    let [lx, ly] = [robot.x, robot.y], gone = 0;
    for (let s = t; s <= plan.pts[plan.pts.length - 1][0] && gone <= EYE.lookM; s += 0.2) {
      const [x, y] = at(plan, s);
      gone += Math.hypot(x - lx, y - ly); lx = x; ly = y;
      if (Math.hypot(x - robot.x, y - robot.y) > shape.radius + 0.25) ahead.push([x, y, groundAt(x, y)]);
    }
  }
  sensing++;
  eyeWorker.postMessage({
    kind: driven() ? "survey" : "sense", id: eyeRun, looked,
    body: {
      t: at_s, at: [robot.x, robot.y, groundAt(robot.x, robot.y)], slope: Math.abs(slope) < 0.5 ? slope : 0, lean,
      people: people.filter((p) => p.on !== false).map((p) => [p.x, p.y, groundAt(p.x, p.y), p.r, PERSON_TALL, ...stride(p)]),
      seed: scans++, ahead, dome: domed(), chin: chinned() ? robot.th : undefined,
      map: driven() && scans % 10 === 0 ? shape.radius : undefined,
      mid: eyesKind() === "mid" ? [robot.th, 13 * Math.PI / 180] : undefined,
    },
  });
}
function stepEyes(dt) {
  if (!eyesOpen() || fell) return;
  if (chinned()) {
    // And with its front up, when the ground ahead of it is higher.
    const c = Math.cos(robot.th), s = Math.sin(robot.th), g = groundAt(robot.x, robot.y);
    const up = [1, 2, 3].some((d) => groundAt(robot.x + c * d, robot.y + s * d) > g + 0.1);
    leans = up ? [0.4 * c, 0.4 * s] : [0, 0];
  }
  const dx = leans[0] - lean[0], dy = leans[1] - lean[1], d = Math.hypot(dx, dy), k = d > EYE.leanRate * dt ? (EYE.leanRate * dt) / d : 1;
  lean = [lean[0] + dx * k, lean[1] + dy * k];
  if (sensing || t - scanned < 1 / EYE.hz - 1e-6) return;
  scanned = t;
  look(t);
}

let occ = new Uint8Array(GW * GH * GD);
let people = [];
let robot, start, goal, shape, plan, nextPlan, t, stats, pending;
let planId = 0, lastReplan = -1, askedAt = 0;
let tool = "goal";
let paused = false;
let drag = null;
let mapDirty = true;
// What the last plan was asked on: the people as sent ([x, y, vx, vy, r,
// tall]) at sim time t, and how their uncertainty grows (m/s).
let seen = null;

// ---------------------------------------------------------------- scenes

function box(x0, y0, x1, y1, z1 = TOP, on = 1, z0 = 0) {
  const kk = Math.min(GD, Math.round(z1 / CELL));
  for (let k = Math.round(z0 / CELL); k < kk; k++)
    for (let j = Math.round(y0 / CELL); j < Math.round(y1 / CELL); j++)
      for (let i = Math.round(x0 / CELL); i < Math.round(x1 / CELL); i++)
        if (i >= 0 && j >= 0 && i < GW && j < GH) occ[(k * GH + j) * GW + i] = on;
  mapDirty = true;
}

// Furniture drawn as a model rather than as blocks: [kind, x0, y0, x1, y1,
// height]. Its cells are in the map as any wall's.
let props = [];
function prop(kind, x0, y0, x1, y1, z1) {
  box(x0, y0, x1, y1, z1);
  props.push([kind, x0, y0, x1, y1, z1]);
}

// A low table: four legs and a top, with room under it (but not much).
function lowTable(x0, y0, x1, y1, h) {
  for (const [x, y] of [[x0, y0], [x1 - 0.1, y0], [x0, y1 - 0.1], [x1 - 0.1, y1 - 0.1]]) box(x, y, x + 0.1, y + 0.1, h);
  box(x0, y0, x1, y1, h, 1, h - 0.1);
  props.push(["lowtable", x0, y0, x1, y1, h]);
}

function border() {
  box(0, 0, W, 0.1); box(0, H - 0.1, W, H); box(0, 0, 0.1, H); box(W - 0.1, 0, W, H);
}

function person(ax, ay, bx, by, v = 1.0, phase = 0) {
  return { a: [ax, ay], b: [bx, by], v, r: 0.25, s: phase, s0: phase, dir: 1, wait: 0, x: ax, y: ay, vx: 0, vy: 0 };
}
// Someone who walks to a junction at c and turns there for b; `ways` are
// the ways they might go from c (unit vectors), the one they take among them.
function turner(ax, ay, cx, cy, bx, by, v, ways) {
  return { ...person(ax, ay, bx, by, v, 0), poly: [[ax, ay], [cx, cy], [bx, by]], ways };
}
// Someone in a wheelchair: wider (a 0.84 m circle), and stops for no one.
function wheeler(ax, ay, bx, by, v) {
  return { ...person(ax, ay, bx, by, v, 0), r: 0.42, once: true, kind: "chair" };
}
// A child who stands till `leaves` s, then runs off to b and stays there.
function runner(ax, ay, bx, by, v, leaves) {
  return { ...person(ax, ay, bx, by, v, 0), r: 0.2, once: true, wait0: leaves, wait: leaves, kind: "child", face: Math.atan2(by - ay, bx - ax) };
}
const DASH = 2.2;
// How much wider a berth a child standing there gets (m).
const BERTH = 1.6;
// Someone carrying a flat box 0.84 m wide: a 1.1 m circle takes in both.
function carrier(ax, ay, bx, by, v) {
  return { ...person(ax, ay, bx, by, v, 0), r: 0.55, once: true, kind: "load" };
}
const unit = ([x0, y0], [x1, y1]) => { const l = Math.hypot(x1 - x0, y1 - y0); return [(x1 - x0) / l, (y1 - y0) / l]; };
// Someone in the lift: stands till `leaves` s, then walks out to c and
// off to b, and stays there. In sight once the door is part open.
function passenger(a, c, b, v, leaves, ways) {
  return { ...turner(a[0], a[1], c[0], c[1], b[0], b[1], v, ways), wait0: leaves, once: true, aboard: true, face: Math.PI, out: unit(a, c) };
}
// Along a turner's two legs: the position at s (0 to 1) and the leg's
// direction.
function polyAt(p, s) {
  const [a, c, b] = p.poly, l1 = Math.hypot(c[0] - a[0], c[1] - a[1]), l2 = Math.hypot(b[0] - c[0], b[1] - c[1]);
  const d = s * (l1 + l2);
  if (d <= l1) return [a[0] + ((c[0] - a[0]) * d) / l1, a[1] + ((c[1] - a[1]) * d) / l1, (c[0] - a[0]) / l1, (c[1] - a[1]) / l1, l1 - d];
  const e = d - l1;
  return [c[0] + ((b[0] - c[0]) * e) / l2, c[1] + ((b[1] - c[1]) * e) / l2, (b[0] - c[0]) / l2, (b[1] - c[1]) / l2, -1];
}

const SCENES = {
  counter: {
    floor: "wood",
    label: JA ? "カウンターと人だかり（ドローン）" : "Counter and a crowd (drone)",
    build() {
      border();
      // A 1.1 m counter across the room, its one gap crowded.
      prop("counter", 6.9, 0.1, 7.1, 3.4, 1.1); prop("counter", 6.9, 4.6, 7.1, H - 0.1, 1.1);
      // Tables (0.75 m) to fly over.
      for (const [x, y] of [[3, 2], [3, 6], [10.5, 2], [10.5, 6]]) prop("table", x - 0.5, y - 0.4, x + 0.5, y + 0.4, 0.75);
      people = [
        person(6.2, 3.7, 7.8, 3.7, 0.5, 0.0), person(7.8, 4.3, 6.2, 4.3, 0.5, 0.3),
        person(6.4, 4.0, 7.6, 4.0, 0.4, 0.6), person(2.0, 1.0, 2.0, 7.0, 0.9, 0.2),
        person(12.5, 7.0, 12.5, 1.0, 1.0, 0.5),
      ];
      return { shape: "drone", start: [1.0, 4.0, 0], goal: [13.0, 4.0, null] };
    },
  },
  passage: {
    floor: "tiles",
    label: JA ? "通路の人だかり（ドローン）" : "Crowd in a passage (drone)",
    build() {
      border();
      // One way through, 1.8 m wide and 4 m long; people stand talking
      // across it, so the way on is over their heads (a drone at 2.0 m
      // and over clears a 1.75 m person; the ceiling is 2.6 m).
      box(5, 0.1, 9, 3.1); box(5, 4.9, 9, H - 0.1);
      people = [
        person(6.6, 3.6, 6.6, 3.6, 0), person(6.6, 4.4, 6.6, 4.4, 0), person(7.1, 4.0, 7.1, 4.0, 0),
        person(8.7, 3.45, 5.3, 3.45, 0.7, 0.0), person(5.3, 4.55, 8.7, 4.55, 0.7, 0.5),
        person(2.5, 1.0, 2.5, 7.0, 0.9, 0.3), person(11.5, 7.0, 11.5, 1.0, 1.0, 0.6),
      ];
      return { shape: "drone", start: [1.0, 4.0, 0], goal: [13.0, 4.0, null] };
    },
  },
  door: {
    floor: "tiles",
    label: JA ? "狭いドア（人が止まる）" : "Narrow door (people stop)",
    build() {
      border();
      // A wall across the room with a 0.8 m door: one at a time. People
      // here stop for a robot near ahead of them, so one that waits for
      // them in front of the door is waited for in turn.
      box(7, 0.1, 7.2, 3.6); box(7, 4.4, 7.2, H - 0.1);
      people = [person(11.5, 4.0, 2.5, 4.0, 0.8, 0.1), person(12, 1.5, 12, 6.5, 0.7, 0.4)];
      return { shape: "round", start: [1.0, 4.0, 0], goal: [13.0, 4.0, null], react: 1.2 };
    },
  },
  corridor: {
    floor: "tiles",
    label: JA ? "狭い廊下（人が止まる）" : "Narrow corridor (people stop)",
    build() {
      border();
      // A corridor 0.8 m wide and 6 m long, too narrow to pass in, and
      // someone coming the other way who stops for a robot near ahead of
      // them. A robot waiting in front of the corridor is waited for.
      box(4, 0.1, 10, 3.6); box(4, 4.4, 10, H - 0.1);
      people = [person(11.5, 4.0, 2.5, 4.0, 0.8, 0.0)];
      return { shape: "round", start: [1.0, 4.0, 0], goal: [13.0, 4.0, null], react: 1.2 };
    },
  },
  crossing: {
    floor: "tiles",
    label: JA ? "横にドアのある廊下" : "Corridor with side doors",
    build() {
      border();
      box(0, 2.6, 4.5, 2.8); box(6.5, 2.6, 8.5, 2.8); box(10.5, 2.6, W, 2.8);
      box(0, 5.2, 4.5, 5.4); box(6.5, 5.2, 8.5, 5.4); box(10.5, 5.2, W, 5.4);
      people = [
        person(5.5, 0.8, 5.5, 7.2, 1.1, 0.1), person(9.5, 7.2, 9.5, 0.8, 1.0, 0.4),
        person(12, 3.4, 1.5, 3.4, 0.9, 0.2), person(2.5, 4.5, 12.5, 4.5, 0.7, 0.6),
      ];
      return { shape: "round", start: [1.0, 4.0, 0], goal: [13.0, 4.0, null] };
    },
  },
  lobby: {
    eyes: true,
    floor: "tiles",
    label: JA ? "柱のあるロビー" : "Lobby with pillars",
    build() {
      border();
      for (const [x, y] of [[4, 2.5], [4, 5.5], [7, 4], [10, 2.5], [10, 5.5]]) prop("pillar", x - 0.3, y - 0.3, x + 0.3, y + 0.3, TOP);
      people = [
        person(1.5, 1.6, 12.5, 1.6, 0.9, 0.3), person(12.5, 6.4, 1.5, 6.4, 1.0, 0.0),
        person(5.5, 0.8, 5.5, 7.2, 1.1, 0.5), person(8.5, 7.2, 8.5, 0.8, 0.8, 0.7),
        person(2.6, 7.2, 2.6, 0.8, 0.7, 0.2), person(11.8, 0.8, 11.8, 7.2, 1.0, 0.8),
      ];
      return { shape: "round", start: [1.0, 1.0, 0], goal: [13.0, 7.0, null] };
    },
  },
  thor: {
    eyes: true,
    floor: "vinyl",
    label: JA ? "THÖR の実験室（記録された人）" : "THÖR lab (recorded people)",
    build() {
      // People walking between goals in a lab, recorded with no robot
      // about: replayed as they walked, not reacting.
      return recordedScene(REC.thor, {
        t0: REC.thor && busiest(REC.thor), aside: false, clear: 2,
        start: [2.4, 4.0, 0], goal: [11.6, 4.0, null],
      });
    },
  },
  crowdbot: {
    eyes: true,
    floor: "cobbles",
    label: JA ? "CrowdBot のクリスマス市（記録された人）" : "CrowdBot Christmas market (recorded people)",
    build() {
      // A market crowd that made room for the robot recorded in it (Qolo,
      // not shown): they step aside, as fitted on these recordings. The
      // robot starts where and when Qolo came in and goes where it left.
      const d = REC.crowdbot;
      return recordedScene(d, d ? { t0: d.t0, aside: true, stalls: true, clear: 1, start: [...d.start, 0], goal: [...d.goal, null] } : {});
    },
  },
  loft: {
    floor: "wood",
    label: JA ? "階段と中2階（四足ロボット）" : "Stairs to a loft (quadruped)",
    build() {
      border();
      // A loft 1 m up over the far corner, railed, and stairs up to it
      // 1.4 m wide: five 0.2 m steps 0.5 m deep (walked as a 22 degree
      // slope). On a one-floor map, as a costmap has it, the stairs and
      // the loft are walls.
      prop("loft", 9, 4.5, W - 0.1, H - 0.1, LOFT);
      for (let k = 0; k < 5; k++) prop("step", 6.5 + 0.5 * k, 5.0, 7.0 + 0.5 * k, 6.4, 0.2 * (k + 1));
      prop("rail", 9, 4.4, W - 0.1, 4.5, LOFT + 1); prop("rail", 9, 4.5, 9.1, 5.0, LOFT + 1); prop("rail", 9, 6.4, 9.1, H - 0.1, LOFT + 1);
      people = [
        person(12.6, 5.7, 4.2, 5.7, 0.8, 0.15), person(3.4, 7.2, 3.4, 0.8, 0.9, 0.3),
        person(12.8, 1.0, 7.2, 3.6, 0.9, 0.5), person(13.2, 5.2, 10.2, 7.4, 0.6, 0.2),
      ];
      return { shape: "legged", start: [1.1, 1.5, 0], goal: [12.5, 6.9, null], ground: loftGround };
    },
  },
  team: {
    floor: "vinyl",
    label: JA ? "4台のロボットと1つのドア" : "Four robots, one door",
    build() {
      border();
      // A wall across the room with one door 0.9 m wide, and four robots
      // on both sides, each going to the other side: one at a time.
      box(7, 0.1, 7.2, 3.55); box(7, 4.45, 7.2, H - 0.1);
      people = [person(3.6, 0.8, 3.6, 7.2, 0.9, 0.2), person(10.6, 7.2, 10.6, 0.8, 0.9, 0.6)];
      return {
        shape: "round", start: [1.0, 4.0, 0], goal: [13.0, 4.0, null],
        team: [[13.0, 2.0, Math.PI, 1.0, 6.0], [12.5, 6.5, Math.PI, 1.5, 1.5], [1.5, 1.0, 0, 12.5, 7.0]],
      };
    },
  },
  crawl: {
    floor: "wood",
    label: JA ? "低いテーブルの下（四足ロボット）" : "Under the low tables (quadruped)",
    build() {
      border();
      // Low tables 0.5 m high across the room, one way round them at the
      // far end, where people walk. Standing, the quadruped needs 0.55 m;
      // crouched, 0.35 m: it fits under, crouched.
      for (let k = 0; k < 5; k++) lowTable(6.4, 0.1 + 1.3 * k, 7.6, 1.3 + 1.3 * k, 0.5);
      people = [
        person(3.5, 7.2, 10.5, 7.2, 0.9, 0.0), person(10.5, 7.4, 3.5, 7.4, 0.8, 0.4),
        person(3.0, 0.8, 3.0, 6.4, 0.9, 0.3), person(11.0, 6.4, 11.0, 0.8, 0.9, 0.6),
      ];
      return { shape: "legged", start: [1.0, 3.3, 0], goal: [13.0, 3.3, null], posture: true };
    },
  },
  meet: {
    floor: "tiles",
    label: JA ? "歩いている人に会いに行く" : "Meet someone walking",
    build() {
      border();
      for (const [x, y] of [[4, 4], [10, 4]]) prop("pillar", x - 0.3, y - 0.3, x + 0.3, y + 0.3, TOP);
      // The one to meet (ringed green) walks the length of the room.
      people = [
        person(1.5, 6.6, 12.5, 6.6, 1.0, 0.0),
        person(2.6, 0.8, 2.6, 7.2, 0.8, 0.5), person(11.4, 7.2, 11.4, 0.8, 0.9, 0.2),
        person(12.5, 2.4, 1.5, 2.4, 0.8, 0.6),
      ];
      return { shape: "round", start: [7.0, 1.0, Math.PI / 2], goal: [7.0, 5.8, null], meet: 0 };
    },
  },
  groups: {
    floor: "wood",
    label: JA ? "立ち話の輪" : "People talking in groups",
    build() {
      border();
      // Three in a circle and two face to face, with room to go between
      // them, and people walking round.
      const stand = (x, y) => person(x, y, x, y, 0, 0);
      const ring3 = [90, 210, 330].map((a) => stand(5.2 + 1.2 * Math.cos((a * Math.PI) / 180), 4.0 + 1.2 * Math.sin((a * Math.PI) / 180)));
      people = [
        ...ring3, stand(9.4, 3.2), stand(9.4, 5.1),
        person(2.6, 7.2, 2.6, 0.8, 0.8, 0.2), person(7.2, 0.8, 7.2, 7.2, 0.9, 0.6), person(12.5, 1.4, 1.5, 1.4, 0.8, 0.4),
      ];
      const groups = [[5.2, 4.0, 1.2], [9.4, 4.15, 0.95]];
      // Each faces into their group.
      people.slice(0, 5).forEach((p, n) => { const [gx, gy] = groups[n < 3 ? 0 : 1]; p.face = Math.atan2(gy - p.y, gx - p.x); });
      return { shape: "round", start: [1.0, 4.2, 0], goal: [13.0, 4.2, null], groups };
    },
  },
  talk: {
    floor: "wood",
    label: JA ? "通路をはさんで立ち話" : "A pair talking across the way",
    build() {
      border();
      // Two talking across the robot's way, 2.6 m apart, and three
      // further on, wide apart: room to go between them, as a costmap
      // (and a forecast of where people are) sees it.
      const stand = (x, y) => person(x, y, x, y, 0, 0);
      const ring3 = [30, 150, 270].map((a) => stand(9.6 + 1.4 * Math.cos((a * Math.PI) / 180), 4.0 + 1.4 * Math.sin((a * Math.PI) / 180)));
      people = [
        stand(5.0, 2.9), stand(5.0, 5.5), ...ring3,
        person(2.8, 7.2, 2.8, 0.8, 0.8, 0.3), person(7.3, 0.8, 7.3, 7.2, 0.9, 0.1), person(12.8, 7.2, 12.8, 0.8, 0.8, 0.5),
      ];
      const groups = [[5.0, 4.2, 1.3], [9.6, 4.0, 1.4]];
      people.slice(0, 5).forEach((p, n) => { const [gx, gy] = groups[n < 2 ? 0 : 1]; p.face = Math.atan2(gy - p.y, gx - p.x); });
      return { shape: "round", start: [1.0, 4.2, 0], goal: [13.0, 4.2, null], groups, tellGroups: true };
    },
  },
  queue: {
    floor: "wood",
    label: JA ? "カウンターの行列" : "A queue at a counter",
    build() {
      border();
      // A counter at the top, and four people queuing down from it across
      // the robot's way, 1.3 m apart: room to go between them, as a
      // costmap sees it. The forecast side finds the queue (?untold: not).
      prop("counter", 5.6, 7.2, 8.4, H - 0.1, 1.1);
      const stand = (x, y) => person(x, y, x, y, 0, 0);
      const line = [6.6, 5.3, 4.0, 2.7].map((y) => stand(7.0, y));
      line.forEach((p) => { p.face = Math.PI / 2; });
      const ph = Number(Q.get("qph") || 0);
      people = [
        ...line,
        person(2.8, 7.2, 2.8, 0.8, 0.8, (0.3 + ph) % 1), person(11.2, 0.8, 11.2, 7.2, 0.9, (0.1 + ph) % 1), person(12.8, 6.6, 9.0, 6.6, 0.7, (0.5 + ph) % 1),
      ];
      return { shape: "round", start: [1.0, 4.6, 0], goal: [13.0, 4.6, null], queues: [[7.0, 6.6, 7.0, 2.7]], tellQueues: true };
    },
  },
  autodoor: {
    floor: "tiles",
    label: JA ? "時間で開く自動ドア" : "A door on a timer",
    build() {
      border();
      // A wall across the room: the sliding door in the middle, and the
      // long way round at the top.
      box(6.9, 0.1, 7.1, 3.0); box(6.9, 5.0, 7.1, 6.7);
      people = [person(1.5, 1.5, 5.8, 1.5, 0.8, 0.3), person(12.5, 6.0, 8.2, 6.0, 0.9, 0.6), person(10.5, 0.8, 10.5, 2.6, 0.5, 0.1)];
      return { shape: "round", start: [1.0, 4.0, 0], goal: [13.0, 4.0, null], door: true };
    },
  },
  lift: {
    floor: "tiles",
    label: JA ? "エレベーターから降りる人" : "People getting out of a lift",
    build() {
      border();
      // A lift at the end of a lobby: a car 2.2 m square behind a 1.2 m
      // door. It opens at 5 s, and three people come out, one after the
      // other, and go off to either side.
      box(8.4, 0.1, 8.6, 3.4); box(8.4, 4.6, 8.6, H - 0.1);
      box(8.6, 2.8, 10.9, 2.9); box(8.6, 5.1, 10.9, 5.2); box(10.8, 2.8, 10.9, 5.2);
      const c = [7.0, 4.0], up = [4.0, 7.2], down = [4.0, 0.8];
      const ways = [unit(c, up), unit(c, down)], ph = Number(Q.get("lph") || 0);
      people = [
        passenger([9.2, 3.8], c, down, 0.9, LIFT_S + 1.0 + ph, ways),
        passenger([9.9, 4.4], c, up, 0.9, LIFT_S + 1.8 + ph, ways),
        passenger([10.2, 3.6], c, down, 0.9, LIFT_S + 2.6 + ph, ways),
      ];
      return { shape: "round", start: [1.0, 4.0, 0], goal: [9.8, 4.0, null], door: "lift" };
    },
  },
  turn: {
    eyes: true,
    floor: "tiles",
    label: JA ? "どちらへ曲がるか分からない人" : "Which way will they turn?",
    build() {
      border();
      // A crossroads: corridors 2 m wide across the room and up and down
      // its middle.
      for (const [x0, x1] of [[0.1, 6.0], [8.0, W - 0.1]]) {
        box(x0, 2.9, x1, 3.0); box(x0, 5.0, x1, 5.1);
      }
      box(5.9, 0.1, 6.0, 2.9); box(8.0, 0.1, 8.1, 2.9); box(5.9, 5.1, 6.0, H - 0.1); box(8.0, 5.1, 8.1, H - 0.1);
      // Up from the bottom, then left at the crossroads, towards the robot.
      const ways = [[0, 1], [-1, 0], [1, 0]];
      people = [turner(7.0, 0.6, 7.0, 3.6, 1.2, 3.6, 0.7, ways), person(7.4, 7.6, 7.4, 5.4, 0.6, 0.0), person(12.6, 4.4, 9.0, 4.4, 0.6, 0.5)];
      return { shape: "round", start: [1.0, 4.2, 0], goal: [13.0, 4.2, null] };
    },
  },
  blind: {
    floor: "tiles",
    label: JA ? "見えないドアの陰" : "Blind doorways",
    build() {
      border();
      // A 1.4 m corridor between rooms, with 0.9 m doorways facing each
      // other: who crosses is out of sight till they are nearly in it.
      for (const [y0, y1] of [[3.2, 3.3], [4.7, 4.8]]) { box(0, y0, 5.05, y1); box(5.95, y0, 9.05, y1); box(9.95, y0, W, y1); }
      people = [
        person(5.5, 7.2, 5.5, 0.8, 1.1, PH[0]), person(9.5, 0.8, 9.5, 7.2, 1.1, PH[1]),
        person(2.5, 6.0, 2.5, 7.4, 0.5, 0.2), person(12.0, 1.0, 12.0, 2.6, 0.5, 0.6),
      ];
      return {
        shape: "round", start: [1.0, 4.0, 0], goal: [13.0, 4.0, null],
        blind: [[5.5, 7.2, 5.5, 4.8], [5.5, 0.8, 5.5, 3.2], [9.5, 7.2, 9.5, 4.8], [9.5, 0.8, 9.5, 3.2]],
      };
    },
  },
  corner: {
    floor: "tiles",
    label: JA ? "見えない曲がり角" : "Blind corners",
    build() {
      border();
      // A 2 m corridor along the bottom that turns up at the right, and
      // a 1.4 m one joining it from above (a T): who comes down either is
      // out of sight behind the corner till they are nearly in the way.
      box(0.1, 1.1, 9.9, 1.2); box(9.8, 1.1, 9.9, H - 0.1);
      box(0.1, 3.2, 4.3, 3.3); box(5.7, 3.2, 7.8, 3.3);
      box(4.2, 3.3, 4.3, H - 0.1); box(5.7, 3.3, 5.8, H - 0.1); box(7.7, 3.3, 7.8, H - 0.1);
      // Down the T, then left or right; down the far leg, then along
      // the corridor, the only way it goes. Both keep to their right.
      const ph = (Q.get("cph") || "0.05,0.05").split(",").map(Number);
      const tee = turner(5.0, 7.6, 5.0, 2.7, 0.3, 2.7, 1.0, [[-1, 0], [1, 0]]);
      const far = turner(9.3, 7.6, 9.3, 2.7, 0.3, 2.7, 1.0, [[-1, 0]]);
      tee.s = tee.s0 = ph[0]; far.s = far.s0 = ph[1];
      people = [tee, far];
      return {
        shape: "round", start: [0.8, 1.8, 0], goal: [8.4, 7.0, null],
        blind: [[5.0, 7.6, 5.0, 3.3], [9.3, 7.6, 9.3, 3.3]],
        // Slowing here bought no room in 30 timings, only time: off,
        // unless ?slow.
        noSlow: true,
      };
    },
  },
  flow: {
    eyes: true,
    floor: "tiles",
    label: JA ? "対面通行の廊下" : "Two-way foot traffic",
    build() {
      border();
      // A 3 m corridor with people walking both ways, keeping right: a
      // stream going the robot's way along the bottom and one coming at
      // it along the top, in at a doorway at one end and out at the other.
      box(1.6, 2.4, 12.4, 2.5); box(1.6, 5.5, 12.4, 5.6);
      for (const x of [1.5, 12.4]) { box(x, 0.1, x + 0.1, 2.5); box(x, 5.5, x + 0.1, H - 0.1); }
      box(0, 2.7, 0.1, 5.3, TOP, 0); box(W - 0.1, 2.7, W, 5.3, TOP, 0);
      const n = Number(Q.get("fn") || 4), v = Number(Q.get("fv") || 0.9), ph = Number(Q.get("fph") || 0);
      const lane = (y, x0, x1, k) => walker([[x0, y], [x1, y]], v, (k + ph) / n, true);
      people = [];
      for (let k = 0; k < n; k++) people.push(lane(3.3, -0.6, W + 0.6, k), lane(4.7, W + 0.6, -0.6, k + 0.5));
      return { shape: "round", start: [0.8, 7.0, 0], goal: [13.2, 7.0, null] };
    },
  },
  gap: {
    floor: "tiles",
    label: JA ? "人通りの切れ目で渡る" : "Crossing a busy walkway",
    build() {
      border();
      // A walkway 3 m wide across the robot's way, open to it for 2.4 m.
      // People come along it in bunches, up the left and down the right,
      // with a break after each bunch.
      for (const x of [5.4, 8.5]) { box(x, 0.1, x + 0.1, 2.8); box(x, 5.2, x + 0.1, H - 0.1); }
      for (const y of [0, H - 0.1]) box(5.7, y, 8.3, y + 0.1, TOP, 0);
      const n = Number(Q.get("gn") || 4), v = Number(Q.get("gv") || 1.1), ph = Number(Q.get("gph") || 0);
      const lane = (x, y0, y1, k, off) => walker([[x, y0], [x, y1]], v, (((off + ph - 0.13 * k) % 1) + 1) % 1, true);
      people = [];
      for (let k = 0; k < n; k++) people.push(lane(6.3, -0.6, H + 0.6, k, 0), lane(7.7, H + 0.6, -0.6, k, 0.1));
      return { shape: "round", start: [1.0, 4.0, 0], goal: [13.0, 4.0, null] };
    },
  },
  hurry: {
    floor: "tiles",
    label: JA ? "後ろから急いで来る人" : "Someone in a hurry behind",
    build() {
      border();
      // A corridor the robot goes along, and someone in a hurry along the
      // middle of it the same way, 1.7 m/s to its 1: in at a doorway
      // behind it `late` s after the start, and out at the other end.
      const w = Number(Q.get("hw") || 2.2), v = Number(Q.get("hv") || 1.7), late = Number(Q.get("late") || 0.5);
      box(0.1, 4 - w / 2 - 0.1, 11.5, 4 - w / 2); box(0.1, 4 + w / 2, 11.5, 4 + w / 2 + 0.1);
      for (const x of [0, W - 0.1]) box(x, 3.3, x + 0.1, 4.7, TOP, 0);
      people = [walker([[-0.6, 4], [W + 0.6, 4]], v, (1 - (late * v) / (W + 1.2)) % 1, true)];
      return { shape: "round", start: [2.6, 4.0, 0], goal: [13.0, 6.8, null] };
    },
  },
  wheelchair: {
    floor: "tiles",
    label: JA ? "ドアを通る車いすの人" : "A wheelchair user at a door",
    build() {
      border();
      // A 1 m door, room for one. Someone in a wheelchair comes through
      // it towards the robot at 0.8 m/s, at the door `late` s after 4 s.
      box(6.9, 0.1, 7.1, 3.5); box(6.9, 4.5, 7.1, H - 0.1);
      const late = Number(Q.get("late") || 1.5);
      people = [wheeler(10.4 + 0.8 * late, 4.0, 1.2, 4.0, 0.8)];
      return { shape: "round", start: [1.0, 4.0, 0], goal: [13.0, 4.0, null] };
    },
  },
  carry: {
    floor: "tiles",
    label: JA ? "大きな荷物を運ぶ人" : "Someone carrying a wide load",
    build() {
      border();
      // A corridor 1.6 m wide: too narrow to pass someone carrying a wide
      // box, who comes along it at 0.8 m/s from `cx`. Two alcoves off it
      // have room for the robot.
      const cx = Number(Q.get("cx") || 11.6), y0 = 3.2, y1 = 4.8, deep = y1 + Number(Q.get("cd") || 1.6);
      box(2.6, y0 - 0.1, 11.4, y0);
      let x = 2.6;
      for (const a of [4.8, 8.0]) {
        box(x, y1, a, y1 + 0.1);
        box(a - 0.1, y1, a, deep); box(a - 0.1, deep, a + 1.3, deep + 0.1); box(a + 1.2, y1, a + 1.3, deep);
        x = a + 1.2;
      }
      box(x, y1, 11.4, y1 + 0.1);
      for (const e of [2.6, 11.3]) { box(e, 0.1, e + 0.1, y0); box(e, y1, e + 0.1, H - 0.1); }
      people = [carrier(cx, 4.0, 1.0, 4.0, 0.8)];
      return { shape: "round", start: [1.0, 5.4, 0], goal: [13.0, 5.4, null] };
    },
  },
  child: {
    floor: "tiles",
    label: JA ? "急に走り出す子ども" : "A child who may run",
    build() {
      border();
      // A hall 4 m wide. A child stands at one side with someone, and at
      // `late` s runs across it at 2.2 m/s, `da` degrees off straight.
      const late = Number(Q.get("late") || 5.4), off = 3.2 * Math.tan((Number(Q.get("da") || 0) * Math.PI) / 180);
      box(0.1, 1.9, W - 0.1, 2.0); box(0.1, 6.0, W - 0.1, 6.1);
      const adult = { ...person(6.1, 5.6, 6.1, 5.5, 0, 0), once: true, wait: Infinity, wait0: Infinity, face: -Math.PI / 2 };
      people = [runner(7.0, 5.6, 7.0 + off, 2.4, DASH, late), adult];
      return { shape: "round", start: [1.0, 4.0, 0], goal: [13.0, 4.0, null] };
    },
  },
  bays: {
    floor: "vinyl",
    label: JA ? "長いロボットと狭い区画" : "Long robot, narrow bays",
    build() {
      border();
      // Bays 0.7 m wide, 1.2 m deep: too narrow for the 0.8 m robot to
      // turn in, so to face out it must back in.
      for (let k = 0; k < 10; k++) prop("shelf", 3 + 0.9 * k, 0.1, 3.2 + 0.9 * k, 1.3, 1.0);
      box(0.1, 3.6, 2.5, 3.8); box(11.5, 3.6, W - 0.1, 3.8);
      people = [person(1.5, 2.3, 12.5, 2.3, 0.6, 0.3), person(12.5, 5.5, 1.5, 5.5, 0.9, 0.0)];
      return { shape: "long", start: [1.2, 5.5, 0], goal: [7.15, 0.75, Math.PI / 2] };
    },
  },
};

const LOFT = 1.0;
// Where a foot lands: on a tread (0.1 m each, models.js), not on the slope
// the stairs are walked as.
const treadAt = (x, y) => {
  const z = groundAt(x, y);
  return terrain === loftGround && x >= 6.5 && x < 9 && z > 0 && z < LOFT ? Math.min(LOFT, 0.1 * (1 + Math.floor((x - 6.5) / 0.25))) : z;
};
function loftGround(x, y) {
  if (x >= 9 && y >= 4.4) return LOFT;
  if (x >= 6.5 && x < 9 && y >= 5.0 && y < 6.4) return ((x - 6.5) / 2.5) * LOFT;
  return 0;
}

// The ground as the planner walks it, every 0.2 m: its height, or 10 m
// (no way) where a robot there would touch something (a cell more than
// 0.25 m over the ground of its column, below the robot's top) or stand
// over an edge (the ground within its radius more than 0.35 m apart).
const GROUND_M = 0.2;
let stands = null; // that, as it is
let groundZ = null; // and as the robot has it, but for the holes it has found
// How far it stays from those (m): a hole's near edge is seen last, and was
// some 0.2 m nearer than it took it to be where it fell in.
const CLEAR = SHAPES.legged.radius + 0.2;
function postGround() {
  if (!groundZ) return;
  const nx = Math.round(W / GROUND_M), ny = Math.round(H / GROUND_M), z = groundZ.slice(), n = Math.ceil(CLEAR / GROUND_M);
  for (const [x, y] of holes.seen)
    for (let j = Math.max(0, Math.floor(y / GROUND_M) - n); j <= Math.min(ny - 1, Math.floor(y / GROUND_M) + n); j++)
      for (let i = Math.max(0, Math.floor(x / GROUND_M) - n); i <= Math.min(nx - 1, Math.floor(x / GROUND_M) + n); i++)
        if (Math.hypot((i + 0.5) * GROUND_M - x, (j + 0.5) * GROUND_M - y) < CLEAR) z[j * nx + i] = 10;
  barred = holes.seen.length ? (x, y) => z[Math.floor(y / GROUND_M) * nx + Math.floor(x / GROUND_M)] === 10 : () => false;
  worker.postMessage({ kind: "ground", body: { width: nx, height: ny, cell: GROUND_M, origin: [GROUND_M / 2, GROUND_M / 2], z } });
}
let barred = () => false;
// How near a place is to where it has found no floor.
const toHole = (x, y) => holes.seen.reduce((d, c) => Math.min(d, Math.hypot(c[0] - x, c[1] - y)), Infinity);
// Where a plan comes over a hole it has found since: the index of that point
// (-1: nowhere). Away from one it is by already is no matter.
function overHole(pl) {
  if (!holes.seen.length) return -1;
  const near = Math.min(CLEAR - 0.05, toHole(robot.x, robot.y) - 0.01);
  return pl.pts.findIndex(([s, x, y]) => s > t && toHole(x, y) < near);
}
// With no way past a hole it waits where nobody walks: within 2.5 m, off the
// lines people are on, either way (they come back).
let spot = null;
function outOfTheWay(x, y, who) {
  const room = (u, v) => who.reduce((m, p) => {
    const k = Math.hypot(p.vx, p.vy) > 0.2 ? Math.max(-5, Math.min(5, ((u - p.x) * p.vx + (v - p.y) * p.vy) / (p.vx * p.vx + p.vy * p.vy))) : 0;
    return Math.min(m, Math.hypot(u - p.x - k * p.vx, v - p.y - k * p.vy));
  }, 1.3) - 0.1 * Math.hypot(u - x, v - y);
  const free = (u, v) => stands(u, v) && toHole(u, v) > 0.9 && groundTo(u, v) < groundTo(x, y) + 0.05;
  // Where it meant to wait already, or is, unless elsewhere is a good deal better.
  let best = spot && free(...spot) ? spot : [x, y], most = room(...best) + 0.25;
  for (let v = y - 2.4; v <= y + 2.5; v += 0.4)
    for (let u = x - 2.4; u <= x + 2.5; u += 0.4)
      if (free(u, v) && room(u, v) > most) { most = room(u, v); best = [u, v]; }
  return (spot = best);
}
// It goes as far as it may, and stands there till there is a new one.
function stopShort(pl) {
  const k = pl ? overHole(pl) : -1;
  if (k < 0) return pl;
  const [s, x, y, z] = k ? pl.pts[k - 1] : [t, robot.x, robot.y, robot.z];
  return { ...pl, why: null, pts: [...pl.pts.slice(0, k), [Math.max(s, t) + 60, x, y, z]] };
}
// The robot has found a hole, or more or less of it: a new plan at once.
function noFloor() {
  postGround();
  if (!holes.seen.length) return;
  if (t - sawHole > 4) toast(L.hole.sees);
  sawHole = t;
  const was = plan;
  plan = stopShort(plan); nextPlan = stopShort(nextPlan);
  if (plan !== was) showPlan();
  lastReplan = -1;
}
let sawHole = -9;
function sendGround() {
  groundZ = null; barred = () => false;
  if (!terrain) {
    worker.postMessage({ kind: "ground", body: { width: 0, height: 0, cell: GROUND_M, origin: [0, 0], z: [] } });
    return;
  }
  const r = SHAPES.legged.radius, top = SHAPES.legged.tall + 0.1;
  const nx = Math.round(W / GROUND_M), ny = Math.round(H / GROUND_M), z = [];
  const reach = Math.ceil(r / CELL);
  for (let iy = 0; iy < ny; iy++)
    for (let ix = 0; ix < nx; ix++) {
      const x = (ix + 0.5) * GROUND_M, y = (iy + 0.5) * GROUND_M, g = terrain(x, y);
      let lo = g, hi = g, hit = false;
      const ci = Math.floor(x / CELL), cj = Math.floor(y / CELL);
      for (let dj = -reach; dj <= reach && !hit; dj++)
        for (let di = -reach; di <= reach && !hit; di++) {
          const i = ci + di, j = cj + dj;
          const cx = (i + 0.5) * CELL, cy = (j + 0.5) * CELL;
          if (Math.hypot(cx - x, cy - y) > r + CELL / 2) continue;
          if (i < 0 || j < 0 || i >= GW || j >= GH) { hit = true; break; }
          const gc = terrain(cx, cy);
          lo = Math.min(lo, gc); hi = Math.max(hi, gc);
          for (let k = 0; k < GD; k++) {
            const cz = (k + 0.5) * CELL;
            if (occ[(k * GH + j) * GW + i] && cz > gc + 0.25 && cz > g + 0.05 && cz < g + top) { hit = true; break; }
          }
        }
      z.push(hit || hi - lo > 0.35 ? 10 : g);
    }
  stands = (x, y) => x > 0 && y > 0 && x < W && y < H && z[Math.floor(y / GROUND_M) * nx + Math.floor(x / GROUND_M)] < 10;
  groundZ = onOwn() ? own.map.stand : z;
  postGround();
}

function loadScene(name) {
  $("scene").value = name;
  document.querySelectorAll("[data-pick]").forEach((b) => b.setAttribute("aria-pressed", String(b.dataset.pick === name)));
  occ = new Uint8Array(GW * GH * GD);
  props = [];
  const s = SCENES[name].build();
  floored = setFloor(SCENES[name].floor || "tiles");
  $("shape").value = s.shape;
  $("react").value = String(s.react ?? 0);
  $("knows").disabled = !s.aside;
  start = home = s.start;
  goal = s.goal;
  terrain = s.ground || null;
  holes.clear();
  own?.set(null);
  offerOwn();
  sensed = !!SCENES[name].eyes || Q.has("laser"); // ?laser: in any flat scene
  teamSpec = s.team || [];
  posture = !!s.posture;
  meet = s.meet ?? null;
  groups = s.groups || [];
  tellGroups = !!s.tellGroups && !Q.has("untold");
  queues = s.queues || [];
  tellQueues = !!s.tellQueues && !Q.has("untold");
  foundQ = [];
  found = [];
  drawFound();
  blind = s.blind || [];
  blindSlow = s.noSlow ? Q.has("slow") : !Q.has("noslow");
  door = !!s.door;
  DOOR = DOORS[s.door === "lift" ? "lift" : "auto"];
  buildGroups();
  sendMap();
  sendGround();
  reset();
}

// Offered where there are stairs. `how`: "drive" to make a map, "go" on it
// (`map`: one made before), null: back to the page's own.
const ownPanel = $("own");
const beginOwn = document.createElement("button");
beginOwn.textContent = L.own.begin;
beginOwn.addEventListener("click", () => startOwn("drive"));
function offerOwn() {
  if (!ownPanel) return;
  ownPanel.hidden = !terrain;
  const t = document.querySelector('[data-tool="hole"]');
  if (t) t.hidden = !terrain;
  if (!terrain && tool === "hole") pickTool("goal");
  if (!own?.on) ownPanel.replaceChildren(beginOwn, digAhead);
}
// A hole on the way it means to go, 2.6 m on or a little further, with room
// to go round it if there is any.
const digAhead = document.createElement("button");
digAhead.textContent = L.hole.dig;
digAhead.addEventListener("click", () => {
  const h = onGround() && !fell && plan && wayHole();
  if (h) return void dig(h);
  // None fits on its way: the visitor's own choice.
  pickTool("hole");
  toast(L.hole.pick);
});
function wayHole() {
  let gone = 0;
  for (let k = 1; k < plan.pts.length; k++) {
    const [s, x, y] = plan.pts[k], [, px, py] = plan.pts[k - 1];
    if (s <= t) continue;
    gone += Math.hypot(x - px, y - py);
    const h = holes.between(x, y, x, y);
    if (gone > 2.6 && holes.near(h, robot.x, robot.y) > 1.8 && Math.hypot(goal[0] - x, goal[1] - y) > 1.2 && !holes.at(x, y, 0.8) && holes.fits(h)) return h;
  }
  return null;
}
function dig(h) {
  if (!onGround() || driven()) return void toast(L.hole.who, "bad");
  if (!holes.fits(h)) return void toast(L.hole.where, "bad");
  if (holes.near(h, robot.x, robot.y) < 0.5) return void toast(L.hole.near, "bad");
  holes.dig(h);
  // Only a 3D laser that looks down sees the floor.
  if ($("mode").value === "forecast" && !["mid", "chin"].includes(eyesKind())) {
    eyesWish = "mid";
    const was = [tracks, known];
    openEyes();
    [tracks, known] = was;
    toast(L.hole.eyes);
  } else if (eyeWorker && eyesOpen()) sendTops(true);
}
function fillIn(h) {
  holes.fill(h);
  if (eyeWorker && eyesOpen()) sendTops(true);
}
let fell = null; // since when it lies in a hole
let home = null; // where the scene has it start
async function startOwn(how, map) {
  if (!own) {
    const { makeOwn } = await import("./own.js");
    own = makeOwn({
      stage, panel: ownPanel, W, H, CELL, V, scene, start: startOwn,
      free: (x, y) => stands(x, y), to: () => goal,
      // The way the camera looks, on the floor.
      away() { const x = controls.target.x - camera.position.x, y = camera.position.z - controls.target.z, d = Math.hypot(x, y) || 1; return [x / d, y / d]; },
    }, L.own);
  }
  if (!terrain) return;
  if (how) { $("shape").value = "legged"; $("mode").value = "forecast"; }
  if (how === "drive") holes.clear(); // they are for what the map does not have
  if (map) [own.map, own.from] = [map, map.from];
  start = how === "go" ? own.from : home;
  own.set(how);
  if (map) own.learn(map);
  offerOwn();
  sendGround();
  reset();
}
const leaveOwn = () => { if (own?.on) { own.set(null); start = home; offerOwn(); sendGround(); } };

function flyZ() {
  return Number($("fly").value);
}

function reset() {
  shape = SHAPES[$("shape").value];
  const z = shape.climb ? flyZ() : onGround() ? groundAt(start[0], start[1]) : crawling() ? POSE.stand : shape.z;
  robot = { x: start[0], y: start[1], z, th: start[2] };
  plan = nextPlan = null;
  pending = false;
  planId++; // answers to earlier queries are dropped
  t = 0;
  fell = spot = null; sawHole = -9;
  for (const h of holes.list) if (holes.near(h, start[0], start[1]) < 0.4) holes.fill(h);
  lastReplan = heldAt = -1;
  seen = null;
  lastWhy = null; whyUntil = -1; slowed = false;
  calmUntil = -1;
  buildSeen();
  for (const p of people) {
    if (p.rec) { p.ox = p.oy = p.ovx = p.ovy = 0; recorded(p); continue; }
    p.s = p.s0; p.dir = 1; p.wait = p.wait0 || 0; place(p);
  }
  openEyes();
  // On its own eyes it has looked round for a second; people are as far on
  // their ways without them, for the two to compare (?record: as measured).
  const n0 = Math.round(Math.max(window.__before ?? BEFORE, eyesOpen() || ((onGround() || sensed) && !RECORD) ? 1 : 0) * 30);
  for (let k = 0; k < n0; k++) {
    if (eyesOpen() && n0 - k <= 30 && (n0 - k) % 3 === 0) look((k - n0) / 30);
    if (people.some((p) => p.rec)) t = (k + 1 - n0) / 30; // they go by the time
    stepPeople(1 / 30);
  }
  t = 0;
  for (const m of mates) if (m.line) { scene.remove(m.line); m.line.geometry.dispose(); }
  mates = teamSpec.map(([x, y, th, gx, gy]) => ({ x, y, z, th, goal: [gx, gy], plan: null, nextPlan: null, arrived: null, line: null, shown: null }));
  stats = { contacts: 0, touching: false, closest: Infinity, ms: [], msWay: [], lag: [], arrived: null, cuts: 0, inGroup: false, cutsQ: 0, qSide: [] };
  trail.pts = []; trail.dirty = true;
  buildRobot();
}

function sendMap() {
  if (posture && $("shape").value === "legged") return sendPostureMap();
  const occupied = [];
  for (let i = 0; i < occ.length; i++) if (occ[i]) occupied.push(i);
  worker.postMessage({ kind: "map", body: { width: GW, height: GH, depth: GD, cell: CELL, origin: [0, 0], occupied } });
  mapDirty = true;
}

// The posture map: a cell is blocked for a posture when something is
// between 0.05 m and the robot's top there (plus 5 cm), within its 0.3 m.
function sendPostureMap() {
  const raw = new Uint8Array(GW * GH * 2);
  for (let j = 0; j < GH; j++)
    for (let i = 0; i < GW; i++)
      for (let k = 0; k < GD; k++) {
        if (!occ[(k * GH + j) * GW + i]) continue;
        const z = (k + 0.5) * CELL;
        if (z > 0.05 && z < POSE.crouchTop) raw[j * GW + i] = 1;
        if (z > 0.05 && z < POSE.standTop) raw[GW * GH + j * GW + i] = 1;
      }
  const r = SHAPES.legged.radius, n = Math.ceil(r / CELL), occupied = [];
  for (let l = 0; l < 2; l++)
    for (let j = 0; j < GH; j++)
      for (let i = 0; i < GW; i++) {
        let hit = false;
        for (let dj = -n; dj <= n && !hit; dj++)
          for (let di = -n; di <= n && !hit; di++) {
            const a = i + di, b = j + dj;
            if ((di * di + dj * dj) * CELL * CELL > r * r) continue;
            hit = a < 0 || b < 0 || a >= GW || b >= GH || raw[l * GW * GH + b * GW + a];
          }
        if (hit) occupied.push(l * GW * GH + j * GW + i);
      }
  worker.postMessage({ kind: "map", body: { width: GW, height: GH, depth: 2, cell: CELL, origin: [0, 0], occupied } });
  mapDirty = true;
}

// ---------------------------------------------------------------- people

// Recorded people (www/thor.json, www/crowdbot.json, made by
// tools/scene_from_tracks.py): each track a position every dt seconds from
// sample k, null where they were not tracked or were outside the room.
// Played from recT0, round again at the end.
const REC = {};
let recT0 = 0;
// How the CrowdBot people made room for a robot, as robot-autonomy fitted
// it on these recordings (examples/crowdbot_crossing.rs, crowd_reaction):
// a push away from the robot, weaker from behind, and a spring back to
// where they were recorded.
const ASIDE = { strength: 8.0, range: 0.3, behind: 0.35, spring: 2.0, maxSpeed: 1.0, maxOffset: 2.0 };
function recordedScene(d, o) {
  border();
  people = [];
  if (!d) return { shape: "round", start: [1.0, 4.0, 0], goal: [13.0, 4.0, null], react: 0 };
  // Wall wherever nobody walked in the recordings (the furniture is not
  // in the tracks).
  // In rectangles: a run along a row, as far down as the rows match.
  const c = d.cell, used = new Uint8Array(d.nx * d.ny);
  const wall = (i, j) => d.walls[j * d.nx + i] === "1" && !used[j * d.nx + i];
  for (let j = 0; j < d.ny; j++)
    for (let i = 0; i < d.nx; i++) {
      if (!wall(i, j)) continue;
      let i1 = i;
      while (i1 + 1 < d.nx && wall(i1 + 1, j) && i1 + 1 - i < 6) i1++;
      let j1 = j;
      while (j1 + 1 < d.ny && j1 + 1 - j < 6) {
        let all = true;
        for (let k = i; k <= i1; k++) all = all && wall(k, j1 + 1);
        if (!all) break;
        j1++;
      }
      for (let jj = j; jj <= j1; jj++) for (let ii = i; ii <= i1; ii++) used[jj * d.nx + ii] = 1;
      if (o.stalls) prop("stall", i * c, j * c, (i1 + 1) * c, (j1 + 1) * c, TOP);
      else box(i * c, j * c, (i1 + 1) * c, (j1 + 1) * c);
    }
  // Where people walk in and out of the room.
  for (const [end, y0, y1] of d.doors || []) box(end ? W - 0.1 : 0, y0, end ? W : 0.1, y1, TOP, 0);
  recT0 = (o.t0 || 0) + BEFORE;
  // ?stubborn=0.25: a quarter of them, spread over the recording, walk on
  // regardless; the planner is not told.
  const stubborn = Number(Q.get("stubborn")) || 0;
  people = d.people.map((q, i) => ({
    rec: d, k: q.k, xy: q.xy, aside: o.aside && (i * 0.618034) % 1 >= stubborn, r: 0.25, v: 0, a: [0, 0], b: [0, 0], s: 0, s0: 0, dir: 1, wait: 0,
    x: -100, y: -100, vx: 0, vy: 0, wx: 0, wy: 0, ox: 0, oy: 0, ovx: 0, ovy: 0,
  }));
  // With "clear", from when nobody is that near the robot's start.
  if (o.clear) {
    const near = () => { const t1 = t; t = 0; for (const p of people) recorded(p); t = t1; return people.some((p) => p.on && Math.hypot(p.x - o.start[0], p.y - o.start[1]) < o.clear); };
    for (let k = 0; k < d.n && near(); k++) recT0 += d.dt;
  }
  return { shape: "round", start: o.start || [1.0, 4.0, 0], goal: o.goal || [13.0, 4.0, null], react: 0, aside: !!o.aside };
}
function recorded(p, dt = 0) {
  const d = p.rec, dur = d.n * d.dt;
  const tt = (((recT0 + t) % dur) + dur) % dur;
  const f = tt / d.dt, u = f - Math.floor(f);
  const i = Math.floor(f) - p.k, j = i + 1, m = p.xy.length / 2;
  const ok = i >= 0 && j < m && p.xy[2 * i] != null && p.xy[2 * j] != null;
  if (!ok) {
    p.on = false;
    p.x = p.y = -100;
    p.vx = p.vy = p.wx = p.wy = 0;
    // Someone about to come into the room is there already, out of the
    // recording's sight, and makes room as the others do.
    const u = p.aside && dt > 0 ? upcoming(p, t) : null;
    if (!u) { p.ox = p.oy = p.ovx = p.ovy = 0; return; }
    for (let left = dt; left > 1e-9; ) {
      const h = Math.min(0.05, left);
      left -= h;
      stepAside(p, u[0], u[1], u[2], u[3], h);
    }
    return;
  }
  const ax = p.xy[2 * i], ay = p.xy[2 * i + 1], bx = p.xy[2 * j], by = p.xy[2 * j + 1];
  p.on = true;
  // Their recorded velocity over the sample: what a tracker would give.
  const rvx = (bx - ax) / d.dt, rvy = (by - ay) / d.dt;
  if (p.aside && dt > 0) {
    for (let left = dt; left > 1e-9; ) {
      const h = Math.min(0.05, left);
      left -= h;
      stepAside(p, ax + u * (bx - ax), ay + u * (by - ay), rvx, rvy, h);
    }
  }
  p.x = ax + u * (bx - ax) + p.ox;
  p.y = ay + u * (by - ay) + p.oy;
  p.vx = p.wx = rvx + p.ovx;
  p.vy = p.wy = rvy + p.ovy;
}
// Where a recorded person not yet in the room will be at `tq` if they come
// in within 1.2 s (walking on along their first step), and how fast.
function upcoming(p, tq, ahead = 1.2) {
  const d = p.rec, dur = d.n * d.dt;
  const tt = (((recT0 + tq) % dur) + dur) % dur;
  const i0 = Math.floor(tt / d.dt) - p.k, m = p.xy.length / 2;
  for (let j = Math.max(0, i0 + 1); j + 1 < m && j <= i0 + Math.ceil(ahead / d.dt) + 1; j++) {
    if (p.xy[2 * j] == null || p.xy[2 * j + 2] == null) continue;
    const vx = (p.xy[2 * j + 2] - p.xy[2 * j]) / d.dt, vy = (p.xy[2 * j + 3] - p.xy[2 * j + 1]) / d.dt;
    const until = (p.k + j) * d.dt - tt;
    if (until > ahead) return null;
    return [p.xy[2 * j] - vx * until, p.xy[2 * j + 1] - vy * until, vx, vy];
  }
  return null;
}
// One step of stepping aside (robot-autonomy's Offsets::step).
function stepAside(p, rx, ry, vx, vy, h) {
  const A = ASIDE;
  let ax = rx + p.ox - robot.x, ay = ry + p.oy - robot.y;
  const d = Math.max(Math.hypot(ax, ay), 1e-6);
  ax /= d; ay /= d;
  const sp = Math.hypot(vx, vy);
  // Facing the robot: cos = 1; with it behind: -1.
  const cos = sp > 1e-6 ? -(vx * ax + vy * ay) / sp : 1;
  const w = A.behind + (1 - A.behind) * 0.5 * (1 + cos);
  const push = A.strength * Math.exp((shape.radius + p.r - d) / A.range) * w;
  const damp = 2 * Math.sqrt(A.spring);
  p.ovx += (ax * push - p.ox * A.spring - p.ovx * damp) * h;
  p.ovy += (ay * push - p.oy * A.spring - p.ovy * damp) * h;
  const v = Math.hypot(p.ovx, p.ovy);
  if (v > A.maxSpeed) { p.ovx *= A.maxSpeed / v; p.ovy *= A.maxSpeed / v; }
  p.ox += p.ovx * h; p.oy += p.ovy * h;
  const o = Math.hypot(p.ox, p.oy);
  if (o > A.maxOffset) { p.ox *= A.maxOffset / o; p.oy *= A.maxOffset / o; }
}
// Where to start a recording: the 30 s with people in the room most.
function busiest(d) {
  const span = Math.round(30 / d.dt), c = new Array(d.n).fill(0);
  for (const q of d.people) for (let i = 0; i < q.xy.length / 2; i++) if (q.xy[2 * i] != null) c[q.k + i]++;
  let best = -1, at = 0;
  for (let k = 0; k + span < d.n; k += 5) {
    let sum = 0;
    for (let i = k; i < k + span; i++) sum += c[i];
    if (sum > best) { best = sum; at = k; }
  }
  return at * d.dt;
}

// Someone who walks round and round a closed loop of points (a stream
// of people both ways along a corridor, say).
// An open one (`open`) is walked from its first point to its last, and
// then from the first again (in at one door, out at another).
function ringAt(p, s) {
  const r = p.ring, n = p.open ? r.length - 1 : r.length;
  let d = (((s % 1) + 1) % 1) * p.ringLen;
  for (let i = 0; i < n; i++) {
    const a = r[i], b = r[(i + 1) % r.length], l = Math.hypot(b[0] - a[0], b[1] - a[1]);
    if (d <= l || i === n - 1) { const u = Math.min(1, d / l); return [a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u, (b[0] - a[0]) / l, (b[1] - a[1]) / l]; }
    d -= l;
  }
}
function walker(ring, v, phase, open = false) {
  let len = 0;
  for (let i = 0; i < (open ? ring.length - 1 : ring.length); i++) { const a = ring[i], b = ring[(i + 1) % ring.length]; len += Math.hypot(b[0] - a[0], b[1] - a[1]); }
  return { ...person(ring[0][0], ring[0][1], ring[1][0], ring[1][1], v, phase), ring, ringLen: len, open };
}

function place(p) {
  if (p.ring) {
    const [x, y, ux, uy] = ringAt(p, p.s);
    p.x = x; p.y = y; p.wx = p.v * ux; p.wy = p.v * uy; p.vx = p.wx; p.vy = p.wy;
    return;
  }
  if (p.poly) {
    const [x, y, ux, uy, left] = polyAt(p, p.s);
    const moving = p.wait <= 0 && !p.standing;
    p.x = x; p.y = y; p.wx = p.dir * p.v * ux; p.wy = p.dir * p.v * uy;
    p.vx = moving ? p.wx : 0; p.vy = moving ? p.wy : 0;
    // Short of the junction, on the way to it: the time till they turn.
    p.turnIn = p.dir > 0 && left >= 0 && moving ? left / p.v : null;
    return;
  }
  const dx = p.b[0] - p.a[0], dy = p.b[1] - p.a[1];
  p.x = p.a[0] + dx * p.s;
  p.y = p.a[1] + dy * p.s;
  const len = Math.hypot(dx, dy) || 1;
  const moving = p.wait <= 0 && !p.standing;
  // The way they walk, also while standing for the robot.
  p.wx = (p.dir * p.v * dx) / len;
  p.wy = (p.dir * p.v * dy) / len;
  p.vx = moving ? p.wx : 0;
  p.vy = moving ? p.wy : 0;
}

// Whether a person stands for the robot: it is within `reach` and within
// 70 degrees of the way they walk (the planner's give-way model).
function standsFor(p, reach) {
  if (!reach || p.wait > 0 || !p.v) return false;
  const len = Math.hypot(p.b[0] - p.a[0], p.b[1] - p.a[1]) || 1;
  const wx = (p.dir * (p.b[0] - p.a[0])) / len, wy = (p.dir * (p.b[1] - p.a[1])) / len;
  const rx = robot.x - p.x, ry = robot.y - p.y, d = Math.hypot(rx, ry);
  return d < reach && wx * rx + wy * ry > d * Math.cos((70 * Math.PI) / 180);
}

function stepPeople(dt) {
  const reach = Number($("react").value);
  for (const p of people) {
    if (p.rec) { recorded(p, dt); continue; }
    if (p.ring) { p.s += (p.v * dt) / p.ringLen; place(p); continue; }
    const len = p.poly
      ? Math.hypot(p.poly[1][0] - p.poly[0][0], p.poly[1][1] - p.poly[0][1]) + Math.hypot(p.poly[2][0] - p.poly[1][0], p.poly[2][1] - p.poly[1][1])
      : Math.hypot(p.b[0] - p.a[0], p.b[1] - p.a[1]) || 1;
    p.standing = standsFor(p, reach);
    if (p.wait > 0) p.wait -= dt;
    else if (!p.standing) {
      p.s += (p.dir * p.v * dt) / len;
      if (p.s >= 1 || p.s <= 0) {
        p.s = Math.min(1, Math.max(0, p.s));
        if (p.once) p.wait = Infinity;
        else { p.dir = -p.dir; p.wait = 0.8; }
      }
    }
    const was = [p.x, p.y];
    place(p);
    // They see a hole, and turn round before it.
    const h = holes.list.length && !p.poly && groundAt(p.x, p.y) < 0.1 && holes.at(p.x, p.y, 0.35);
    if (h && holes.near(h, p.x, p.y) < holes.near(h, ...was)) { p.s -= (p.dir * p.v * dt) / len; p.dir = -p.dir; p.wait = 0.5; place(p); }
  }
}

// ---------------------------------------------------------------- robot

// The plan's [x, y, z] at time tt, and the index of the point ending the
// segment then.
function at(pl, tt) {
  const pts = pl.pts;
  if (tt <= pts[0][0]) return [pts[0][1], pts[0][2], pts[0][3], 0];
  for (let i = 1; i < pts.length; i++) {
    if (pts[i][0] >= tt) {
      const a = pts[i - 1], b = pts[i];
      const u = b[0] > a[0] ? (tt - a[0]) / (b[0] - a[0]) : 1;
      return [a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2]), a[3] + u * (b[3] - a[3]), i];
    }
  }
  const e = pts[pts.length - 1];
  return [e[1], e[2], e[3], pts.length - 1];
}

let calmUntil = -1, shortRun = 0;

// Where to meet the person walking, planning from (x, y) at tq: on a
// forecast, the first point 0.8 m to their side of where they will be
// that the robot can reach by then (at 0.77 of its top speed, plus 0.5 s);
// on the costmap side, beside where they are now.
function meetGoal(tq, x, y) {
  const p = people[meet];
  const px = p.x + p.vx * (tq - t), py = p.y + p.vy * (tq - t), v = Math.hypot(p.vx, p.vy);
  const side = (ox, oy) => {
    let nx, ny;
    if (v < 0.05) { const d = Math.hypot(x - ox, y - oy) || 1; nx = (x - ox) / d; ny = (y - oy) / d; }
    else { nx = -p.vy / v; ny = p.vx / v; if ((x - ox) * nx + (y - oy) * ny < 0) { nx = -nx; ny = -ny; } }
    return [ox + nx * 0.8, oy + ny * 0.8, null];
  };
  if ($("mode").value !== "forecast") return side(px, py);
  const speed = Number($("speed").value);
  for (let tau = 0; tau <= 15; tau += 0.1) {
    const fx = px + p.vx * tau, fy = py + p.vy * tau;
    if (fx < 0.6 || fx > W - 0.6 || fy < 0.6 || fy > H - 0.6) break;
    const g = side(fx, fy);
    if (Math.hypot(g[0] - x, g[1] - y) / speed * 1.3 + 0.5 <= tau) return g;
  }
  return side(px, py);
}

// The tracks as people where they are by now. `who` it is, to point at them;
// whoever is there without a track is drawn as unseen.
function tracked(tt) {
  const age = scan ? tt - scan.t : 0;
  const on = tracks.filter((q) => !MIND.hold || !onGround() || q[5] < MIND.lost).map(([id, x, y, vx, vy, sigma]) => ({ id, x: x + vx * age, y: y + vy * age, vx, vy, r: 0.25, sigma }));
  for (const [id, k] of known) {
    const s = tt - k.t;
    if (!scan || k.t >= scan.t) continue;
    const i = on.findIndex((q) => q.id === id), p = { id, x: k.x + k.vx * s, y: k.y + k.vy * s, vx: k.vx, vy: k.vy, r: 0.25, sigma: Math.min(0.3, 0.05 + 0.05 * s) };
    if (i >= 0) on[i] = p; else on.push(p);
  }
  for (const p of people) p.unseen = !on.some((q) => Math.hypot(q.x - p.x, q.y - p.y) < 0.6);
  return on;
}

// Someone who has just stopped may set off again, any way; and someone
// walking at a wall does not walk through it: once there, they may stop or
// turn either way or back. The ways they may go for the planner, as `[share,
// after s, vx, vy]` each; none: on as they are. On its laser on the stairs
// too: there it went close by people who stood, and they walked back into it.
const TURN = { walks: 0.4, slows: 0.6, since: 4, ahead: 3, room: 0.5, on: Q.get("turn") !== "0", short: Q.get("short") !== "0" };
// Where a laser has someone is some centimetres off: so much more room (m).
const SEEN_BERTH = Number(Q.get("berth") ?? 0.05);
// Being out of sight of its way ahead costs more (s a second), for a robot
// that sees no further than its laser: it waits where it sees who comes,
// rather than set off, meet them, and turn back out of sight.
const DEAR = { cell: 0.2, sight: Number(Q.get("sight") ?? 10), near: 4 };
let ahead = null; // the last plan's aim on the way
function dearCells(x, y) {
  const c = DEAR.cell, w = Math.round(W / c), h = Math.round(H / c), n = Math.ceil(DEAR.near / c), cells = [];
  const i = Math.floor(x / c), j = Math.floor(y / c), [ax, ay] = ahead || goal;
  for (let b = Math.max(0, j - n); b <= Math.min(h - 1, j + n); b++)
    for (let a = Math.max(0, i - n); a <= Math.min(w - 1, i + n); a++)
      if (!los((a + 0.5) * c, (b + 0.5) * c, ax, ay)) cells.push([b * w + a, DEAR.sight]);
  return { cell: c, width: w, height: h, cells };
}
// Behind someone who comes on in a stream, one more just out of sight: at
// the laser's reach, behind a wall or outside a doorway. A robot that takes
// what it does not see for empty sets off into it, and turns back each time
// the next one comes into view. Only going along the stream, with it or
// against: someone who crosses one waits for a gap, and would for ever if
// there always were a next one.
const NEXT = { along: 0.5, on: Number(Q.get("next") ?? 1), behind: 2, reach: 8, for: 10, apart: 1 };
let streams = []; // [x, y, vx, vy, when] of those seen walking of late, a line each
function nextOnes(on, x, y) {
  if (!NEXT.on) return [];
  for (const p of on) {
    const v = Math.hypot(p.vx, p.vy);
    if (v < TURN.walks || p.sigma > 0.12) continue;
    // On the line of one before, going the same way: that stream.
    streams = streams.filter(([sx, sy, sx1, sy1]) => {
      const sv = Math.hypot(sx1, sy1);
      return !((sx1 * p.vx + sy1 * p.vy) / (sv * v) > 0.8 && Math.abs((p.x - sx) * p.vy - (p.y - sy) * p.vx) / v < NEXT.apart / 2);
    });
    streams.push([p.x, p.y, p.vx, p.vy, t]);
  }
  streams = streams.filter((q) => t - q[4] < NEXT.for);
  const out = [], k = Math.floor(1 / CELL), [gx, gy] = ahead || goal, gd = Math.hypot(gx - x, gy - y) || 1;
  for (const [px, py, vx, vy] of streams) {
    const v = Math.hypot(vx, vy), ux = vx / v, uy = vy / v;
    if (Math.abs((gx - x) * ux + (gy - y) * uy) < NEXT.along * gd) continue;
    // Along their line, back from beside the robot.
    const along = (px - x) * ux + (py - y) * uy, lx = px - along * ux, ly = py - along * uy;
    if (Math.hypot(lx - x, ly - y) > 3) continue;
    // The last of them seen: the next one is that far behind at least.
    let last = 0;
    for (const p of on) {
      const a = (p.x - lx) * ux + (p.y - ly) * uy, off = Math.abs((p.x - lx) * uy - (p.y - ly) * ux);
      if (off < NEXT.apart / 2) last = Math.max(last, -a);
    }
    for (let s = 0.5; s < 14; s += 0.1) {
      const qx = lx - ux * s, qy = ly - uy * s, i = Math.floor(qx / CELL), j = Math.floor(qy / CELL);
      const outside = i < 0 || j < 0 || i >= GW || j >= GH;
      if (!outside && occ[(k * GH + j) * GW + i]) break; // a wall: nobody comes from there
      if (outside || Math.hypot(qx - x, qy - y) > NEXT.reach || !los(x, y, qx, qy)) {
        const d = Math.max(s, last + NEXT.behind);
        out.push([lx - ux * d, ly - uy * d, vx, vy]);
        break;
      }
    }
  }
  return out;
}
let walkers = new Map(); // by track, or person: their walking velocities of late, [when, vx, vy, speed]
// Someone who walks along a wall may turn where it opens, as the map has it:
// into a corridor or a doorway beside their way. For those its own laser
// finds: when they may, as `[after s, vx, vy]` each side, soon after the
// opening starts, at once in it. Just where nobody knows, so they get that
// much more room (m), too. Not where someone else walked straight on of
// late, going their way: they follow. Not on the stairs. With all that a
// narrow corridor is safe nowhere, and the least risky plan may be to slip
// past the corner before they turn: with them near (m), no plan may gamble so
// much on it, which is less than that they turn one way of three.
const OPENS = { on: Q.get("opens") !== "0", back: 2.5, wall: 2, deeper: 1.5, along: 1, wide: 0.8, first: 0.5, room: 0.3, gamble: Number(Q.get("gamble") ?? 0.25), near: 2.5 };
let went = []; // [x, y, way x, way y, when, who] of those seen walking
const FOLLOWS = { for: 10, near: 0.5, on: 0.8 };
function mayTurnOff(p) {
  const speed = Math.hypot(p.vx, p.vy), ux = p.vx / speed, uy = p.vy / speed, k = Math.floor(1 / CELL), D = 0.05, out = []; // D: walls are a cell thick
  const free = (x, y) => {
    const i = Math.floor(x / CELL), j = Math.floor(y / CELL);
    return i >= 0 && j >= 0 && i < GW && j < GH && !occ[(k * GH + j) * GW + i];
  };
  let from = 0, to = 0; // how far back, and on, their line is free
  while (from > -OPENS.back && free(p.x + ux * (from - D), p.y + uy * (from - D))) from -= D;
  while (to < TURN.ahead * speed + OPENS.wall && free(p.x + ux * (to + D), p.y + uy * (to + D))) to += D;
  for (const side of [-1, 1]) {
    const nx = -uy * side, ny = ux * side;
    // The wall's distance and length so far, how long it has been neither
    // that nor open (at a corner, seen askew), and where it opened.
    let wall = null, along = 0, askew = 0, open = null;
    const add = (end) => {
      if (end - open >= OPENS.wide && end > 0) {
        const s = Math.max(0, open + Math.min(OPENS.first, (end - open) / 2)) / speed;
        const px = p.x + ux * (s * speed + FOLLOWS.on), py = p.y + uy * (s * speed + FOLLOWS.on);
        const follows = went.some((q) => q[5] !== p.id && q[2] * ux + q[3] * uy > 0.9 && Math.hypot(q[0] - px, q[1] - py) < FOLLOWS.near);
        if (s <= TURN.ahead && !follows) out.push([Math.max(0.05, s), nx * speed, ny * speed]);
      }
      open = null;
    };
    for (let s = from; s <= to; s += D) {
      const x = p.x + ux * s, y = p.y + uy * s, far = (wall ?? OPENS.wall) + OPENS.deeper;
      let d = 0;
      while (d < far && free(x + nx * (d + D), y + ny * (d + D))) d += D;
      if (d >= far) {
        if (wall != null && along >= OPENS.along) open ??= s;
        else wall = null;
      } else if (d <= OPENS.wall && (wall == null || Math.abs(d - wall) < 0.3 || askew > 0.5)) {
        if (open != null) add(s);
        along = wall != null && askew <= 0.5 ? along + D : 0;
        wall = d;
      } else {
        askew += D;
        if (askew > 0.5) { if (open != null) add(s); wall = null; along = 0; }
        continue;
      }
      askew = 0;
    }
    if (open != null) add(to);
  }
  return out;
}
function mayTurn(p) {
  const speed = Math.hypot(p.vx, p.vy), key = p.id ?? p;
  const walked = (walkers.get(key) || []).filter((q) => t - q[0] < TURN.since);
  if (speed > TURN.walks) walked.push([t, p.vx, p.vy, speed]);
  walkers.set(key, walked);
  if (p.id != null && speed > TURN.walks) went.push([p.x, p.y, p.vx / speed, p.vy / speed, t, p.id]);
  const off = OPENS.on && !onGround() && p.id != null && speed > TURN.walks ? mayTurnOff(p) : [];
  p.off = off.length > 0; // see OPENS
  const all = (on) => [...on, ...off].map((w) => [1 / (on.length + off.length), ...w]);
  const onward = () => (off.length ? all([[0.05, p.vx, p.vy]]) : []);
  // Their pace: the middle one, as a new track's first speeds can be far
  // off; none until they have walked for most of a second.
  if (!walked.length || walked[walked.length - 1][0] - walked[0][0] < 0.8) return onward();
  const pace = walked.map((q) => q[3]).sort((a, b) => a - b)[walked.length >> 1];
  const [, wx, wy, ws] = walked.findLast((q) => q[3] >= 0.9 * pace), last = [(wx / ws) * pace, (wy / ws) * pace];
  const ways = (after, vx, vy, on = []) => {
    const all = [[after, 0, 0], [after, -vx, -vy], [after, -vy, vx], [after, vy, -vx], ...on];
    return all.map((w) => [1 / all.length, ...w]);
  };
  // A track slows down over half a second when its person stops at once, and
  // picks up as slowly: well below their pace, they may be doing either, or
  // walk on slower.
  if (speed < TURN.slows * pace) return ways(0.05, last[0], last[1], speed > 0.1 ? [[0.05, p.vx, p.vy]] : []);
  if (speed <= TURN.walks) return [];
  const k = Math.floor(1 / CELL);
  for (let s = 0; s <= TURN.ahead; s += CELL / speed) {
    const x = p.x + p.vx * s + (p.vx / speed) * TURN.room, y = p.y + p.vy * s + (p.vy / speed) * TURN.room;
    const i = Math.floor(x / CELL), j = Math.floor(y / CELL);
    // Out of the map: by a doorway, walking on.
    if ((i < 0 || j < 0 || i >= GW || j >= GH) && Q.get("exit") !== "0") break;
    if (i < 0 || j < 0 || i >= GW || j >= GH || occ[(k * GH + j) * GW + i]) {
      // At the wall, or as likely half way there already: people stop and
      // turn back short of it. Not on the stairs.
      const at = Math.max(0.05, s), short = TURN.short && !onGround() && p.id != null;
      return all((short ? [at / 2, at] : [at]).flatMap((q) => ways(q, last[0], last[1]).map((w) => w.slice(1))));
    }
  }
  return onward();
}

// Which plan is followed at tt: one that came may wait for its first moment.
const planAt = (r, tt) => (r.nextPlan && tt >= r.nextPlan.pts[0][0] ? r.nextPlan : r.plan);
let heldAt = -1; // when it last stopped short of someone, off its plan
function requestPlan() {
  if (fell) return;
  if (pending || !goal) return;
  // Plan from where the robot will be once the answer is back, by the
  // sim's clock (slower than the wall's when frames are slow, faster at
  // a higher rate): a plan that starts later than the next one arrives
  // would never be followed.
  const recent = stats.lag.slice(-5);
  const avg = recent.length ? recent.reduce((a, b) => a + b, 0) / recent.length : 0.1;
  const lead = Math.min(1.0, Math.max(0.15, 1.5 * avg));
  askedAt = t;
  const tq = t + lead;
  const from = planAt({ plan, nextPlan }, tq);
  let [x, y, z] = from ? at(from, tq) : [robot.x, robot.y, robot.z];
  if (meet != null && stats.arrived == null) goal = meetGoal(tq, x, y);
  const forecastOn = $("mode").value === "forecast";
  // With people who stand for it, the forecast planner knows they do; a
  // costmap does not.
  const giveWay = forecastOn ? Number($("react").value) : 0;
  const vmax = Number($("speed").value);
  const speed = forecastOn && blind.length && blindSlow ? blindCap(x, y, vmax) : vmax;
  slowed = speed < vmax - 0.01;
  const gz = shape.climb ? goal[3] ?? flyZ() : shape.z;
  // On a scene with stairs the forecast planner walks the ground; the
  // costmap side has the one floor, where they are walls.
  const walk = forecastOn && onGround();
  // Nearer to a hole than it likes: from the nearest place that is not.
  detour = null;
  if (walk && barred(x, y)) {
    let best = 0.7;
    for (let a = 0; a < 2 * Math.PI; a += Math.PI / 12)
      for (let d = 0.05; d < best; d += 0.05) {
        const u = x + d * Math.cos(a), v = y + d * Math.sin(a);
        if (stands(u, v) && !barred(u, v)) { best = d; detour = { from: [tq, x, y, z], d }; [detour.x, detour.y] = [u, v]; }
      }
    if (detour) [x, y, z] = [detour.x, detour.y, groundTo(detour.x, detour.y)];
  }
  // Crouching: a point in posture space (the map grown by its radius),
  // people grown by it too; it may crouch on a forecast, while the
  // costmap side has one height, standing.
  const crawl = crawling();
  // Someone standing for the robot is forecast walking on, and the
  // planner (told they give way) holds them while it is in front.
  // Behind a wall: only those in sight.
  // Nor anyone in a lift with its door shut.
  for (const p of people) p.unseen = (blind.length > 0 && !los(x, y, p.x, p.y)) || (p.aboard && p.s === 0 && doorOpen(t) < 0.3);
  // On its own eyes: the people it tracks, whoever that is of those there.
  const eyes = eyesOpen();
  // People who step aside (CrowdBot's), with the forecast planner told how.
  // On its own eyes it knows no more than that people here do: how far each
  // is off their way it cannot tell, so where they go is their way. What it
  // allows for people who may not make way (that they turn, come out from
  // behind another, or are not where they seem) it then leaves out: with
  // it, it hangs back in a crowd that would let it through.
  const yields = eyes && sensed && forecastOn && $("knows").checked && !$("knows").disabled;
  // Told where they are, it is wary only where nobody makes way.
  const wary = sensed && (eyes ? !yields : $("knows").disabled);
  const on = eyes ? tracked(tq - lead) : people.filter((p) => p.on !== false && !p.unseen);
  const sent = on.map((p) => {
    const [vx, vy] = giveWay && p.standing ? [p.wx, p.wy] : [p.vx, p.vy];
    return [p.x + p.vx * lead, p.y + p.vy * lead, forecastOn ? vx : 0, forecastOn ? vy : 0, p.r + (crawling() ? shape.radius : 0) + (eyes && wary ? SEEN_BERTH : 0), PERSON_TALL];
  });
  // Those who step aside: forecast along their path, from where they are
  // pushed off it.
  const aside = yields || (forecastOn && $("knows").checked && on.some((p) => p.aside));
  // Drawn as they are, not grown by the robot's radius.
  const shown = sent.map((s) => { const c = s.slice(); if (crawl) c[4] -= shape.radius; return c; });
  const offsets = aside ? on.map((p) => eyes ? [0, 0, 0, 0] : [p.ox + p.ovx * lead, p.oy + p.ovy * lead, p.ovx, p.ovy]) : [];
  if (aside) on.forEach((p, i) => {
    const s = sent[i];
    s[0] -= offsets[i][0]; s[1] -= offsets[i][1]; s[2] -= offsets[i][2]; s[3] -= offsets[i][3]; s[4] += AMARGIN;
  });
  // A child standing there may run any moment: a wide berth, so that there
  // is time to get out of the way once they do.
  if (forecastOn && !Q.has("untold")) on.forEach((p, i) => { if (p.kind === "child" && !p.vx && !p.vy) sent[i][4] += BERTH; });
  // Recorded people about to come into the room: a robot's sensors see
  // past the floor shown.
  if (!eyes) for (const p of people) {
    const u = p.on === false && p.rec ? upcoming(p, tq) : null;
    if (!u) continue;
    sent.push([u[0], u[1], forecastOn ? u[2] : 0, forecastOn ? u[3] : 0, p.r, PERSON_TALL]);
    shown.push(sent[sent.length - 1].slice());
    if (aside) offsets.push([0, 0, 0, 0]);
  }
  // People stop and turn round, which walking on at their velocity
  // misses: let the uncertainty grow 0.2 m each second.
  // When no plan keeps that wide a berth (a dense crowd), plan for a
  // while on a narrower forecast rather than freeze in place.
  const sigma = forecastOn ? (t < calmUntil ? 0.05 : 0.2) : 0.0;
  if (forecastOn && eyes && wary && !onGround()) for (const [nx, ny, vx, vy] of nextOnes(on, robot.x, robot.y)) {
    sent.push([nx + vx * lead, ny + vy * lead, vx, vy, 0.25, PERSON_TALL]);
    if (aside) offsets.push([0, 0, 0, 0]);
  }
  // The door: on a forecast, its panel's discs along their timetable for
  // the next 15 s (a building can say when its doors open); on the costmap
  // side, where they are now.
  const tr = t, doorPaths = [];
  if (door && forecastOn) {
    const n = doorDiscs(tr).length;
    for (let k = 0; k < n; k++) {
      const pts = [];
      for (let s = 0; s <= 15; s += 0.25) { const d = doorDiscs(tr + lead + s)[k]; pts.push([tq + s, d[0], d[1], shape.z]); }
      doorPaths.push(pts);
    }
  } else if (door) for (const [dx, dy] of doorDiscs(tr + lead)) {
    sent.push([dx, dy, 0, 0, DOOR.r, TOP]);
    if (aside) offsets.push([0, 0, 0, 0]);
  }
  // Ways people may go, by their place in `sent`: someone short of a
  // junction, each way there. Someone standing in the lift: out of
  // it, any moment.
  went = went.filter((q) => t - q[4] < FOLLOWS.for);
  const modes = on.map((p) => (p.aboard && p.wait > 0 && p.s === 0 ? [[1, 0.05, p.v * p.out[0], p.v * p.out[1]]]
    : p.turnIn != null ? p.ways.map(([ux, uy]) => [1 / p.ways.length, p.turnIn, p.v * ux, p.v * uy]) : (wary || (eyes && walk)) && TURN.on && forecastOn ? mayTurn(p) : []));
  on.forEach((p, i) => { if (p.off) sent[i][4] += OPENS.room; });
  // Where people stand talking, found from those in sight: the space
  // between them, still.
  found = forecastOn && tellGroups ? findGroups(on) : [];
  // A queue found the same way: a strip along it to stay out of as of a
  // wall. Not one the robot is already in: it would have no way out.
  foundQ = forecastOn && tellQueues ? findQueues(on) : [];
  drawFound();
  const keepOut = foundQ.map((q) => [q[0].x, q[0].y, q[q.length - 1].x, q[q.length - 1].y, QUEUE_HALF_M])
    .filter(([x0, y0, x1, y1, r]) => {
      const dx = x1 - x0, dy = y1 - y0;
      const u = Math.max(0, Math.min(1, ((x - x0) * dx + (y - y0) * dy) / (dx * dx + dy * dy)));
      return Math.hypot(x0 + u * dx - x, y0 + u * dy - y) > r + shape.radius + 0.1;
    });
  for (const [gx, gy, gr] of found) {
    sent.push([gx, gy, 0, 0, 0.6 * gr, TOP]);
    if (aside) offsets.push([0, 0, 0, 0]);
  }
  const maxRisk = on.some((p) => p.off && Math.hypot(p.x - robot.x, p.y - robot.y) < OPENS.near) && t >= calmUntil ? OPENS.gamble : 0.5;
  seen = { t: tq, people: shown, maxRisk, sigma, now: !forecastOn, who: [...on, ...(eyes ? [] : people.filter((p) => p.on === false && p.rec && upcoming(p, tq)))] };
  buildSeen();
  pending = true;
  // When there is no plan: on the narrower forecast, and when there is none
  // even then, the least risky move, however risky: someone pushed as far off
  // their way as they go walks back into a robot that waits for them. All in
  // one question: someone in a hurry does not wait for three answers.
  const retry = [];
  if (sigma > 0.05) retry.push({ sigma_growth: 0.05, max_risk: 0.5 });
  if (sigma > 0) retry.push({ sigma_growth: 0.05, max_risk: 1.0 });
  const waits = walk && holes.seen.length > 0;
  if (waits) retry.push({ goal: outOfTheWay(x, y, on), sigma_growth: 0.05 });
  askAside = waits ? retry.length : -1;
  worker.postMessage({
    kind: "plan",
    id: ++planId,
    retry,
    body: {
      start: [x, y, robot.th],
      goal: goal[2] == null || !shape.outline ? [goal[0], goal[1]] : [goal[0], goal[1], goal[2]],
      z: walk ? [0, 0] : crawl ? [z, POSE.stand] : [onGround() ? shape.z : z, gz],
      ground: walk,
      kept: walk && plan && !detour && overHole(plan) < 0 ? [[tq, x, y, z], ...plan.pts.filter((q) => q[0] > tq)] : undefined,
      gain: Number(Q.get("gain") ?? 1), // s; ?gain= to try others
      team: mates.length ? mates.map((m) => {
        const its = planAt(m, tq), [mx, my] = its ? at(its, tq) : [m.x, m.y];
        return { start: [mx, my, m.th], goal: m.goal };
      }) : undefined,
      people_sigma: eyes ? on.map((p) => (yields ? Math.min(p.sigma, 0.1) : p.sigma)) : undefined,
      dear: forecastOn && eyes && wary && !onGround() && DEAR.sight ? dearCells(x, y) : undefined,
      narrow: eyes && (leaner() || domed()) ? EYE.narrow : 0,
      team_static: !forecastOn,
      paths: doorPaths.length ? doorPaths : undefined,
      keep_out: keepOut,
      people_modes: forecastOn && !Q.has("oneway") && modes.some((m) => m.length) ? modes : undefined,
      paths_radius: doorPaths.length ? DOOR.r : undefined,
      paths_sigma: doorPaths.length ? 0 : undefined,
      people_z: walk ? on.map((p) => {
        const g = groundTo(p.x, p.y);
        return [g, (groundTo(p.x + p.vx * 0.1, p.y + p.vy * 0.1) - g) / 0.1];
      }) : undefined,
      climb: crawl ? (forecastOn ? (POSE.stand - POSE.crouch) / 1.0 : 0) : shape.climb || 0,
      t: tq,
      radius: crawl ? 0.01 : shape.radius,
      speed,
      people: sent,
      give_way: giveWay,
      aside: aside ? [ASIDE.strength, ASIDE.range, ASIDE.behind, ASIDE.spring, ASIDE.maxSpeed, ASIDE.maxOffset] : undefined,
      offsets,
      max_risk: maxRisk,
      sigma_growth: sigma,
      footprint: shape.outline || null,
      limits: shape.outline ? [speed, 0, speed, shape.turn] : undefined,
      // A flyer's budget is cut to a quarter (26 neighbours); posture
      // space has two layers, not 26: the full budget.
      expansions: Number($("budget").value) * (crawl && forecastOn ? 4 : 1),
    },
  });
}

worker.onmessage = (e) => {
  if (LAG > 0 && e.data.id === planId && t - askedAt < LAG) { lagged = e; return; }
  const r = e.data;
  stats.ms.push(r.ms);
  if (stats.arrived == null) stats.msWay.push(r.ms);
  // An answer to a query from before a reset: the worker still has the
  // one asked since queued behind it, so do not ask again yet (each such
  // answer asking again kept the queue as long, and every answer stale).
  if (r.id !== planId) return;
  pending = false;
  stats.lag.push(t - askedAt);
  // Asked for from further on, before it stopped: not from where it is.
  if (askedAt < heldAt) { requestPlan(); return; }
  (r.team || []).forEach((a, n) => {
    const m = mates[n];
    if (!m) return;
    if (a.plan) m.nextPlan = { pts: a.plan };
    else { m.nextPlan = null; m.plan = { pts: [[t, m.x, m.y, m.z], [t + 60, m.x, m.y, m.z]] }; }
  });
  if (r.tried && seen.sigma > 0.05) calmUntil = t + 3;
  if (r.error) {
    // No plan that does not go through someone: stop where it is and wait,
    // rather than follow the old plan into them.
    $("status").textContent = onGround() && !walk(seen) ? L.oneFloor : L.noPlan(r.error);
    plan = { pts: [[t, robot.x, robot.y, robot.z], [t + 60, robot.x, robot.y, robot.z]] };
    nextPlan = null;
    showPlan();
    return;
  }
  if (detour) {
    const s = detour.d / 0.4;
    r.plan = [detour.from, ...r.plan.map(([u, ...p]) => [u + s, ...p])];
    if (r.facing) r.facing = [r.facing[0], ...r.facing];
  }
  ahead = r.aim || null;
  const end = r.plan[r.plan.length - 1];
  const waits = r.tried === askAside;
  if (!waits) spot = null;
  const target = r.aim || (waits ? spot : goal);
  const short = target && Math.hypot(end[1] - target[0], end[2] - target[1]) > 0.35;
  // A plan cut short by the search budget now and then is normal (the next
  // one goes on); say so only when it keeps happening.
  shortRun = short ? shortRun + 1 : 0;
  $("status").textContent = waits ? L.hole.waits : shortRun >= 3 ? L.partial : "";
  nextPlan = stopShort({ pts: r.plan, facing: r.facing, aim: r.aim, why: target ? explain(r.plan, target) : null });
};

// Why the plan does what it does, about the person it plans round (only on
// a forecast: on the costmap side people stay where they are, and there is
// nothing to wait for or pass behind). The person: whoever going straight
// for the aim at full speed would touch in the next 3 s, as forecast. If the plan stops for 0.5 s
// or more in that time, it waits for them; else it makes way for them
// (coming the other way), overtakes them, or passes behind them (it is
// where they cross after they have) or ahead of them.
function explain(pts, target) {
  // (A drone may fly over them: not explained.)
  if (!seen || seen.now || shape.climb || pts.length < 2) return null;
  const pl = { pts }, t0 = pts[0][0], t1 = Math.min(t0 + 3, pts[pts.length - 1][0]);
  if (t1 - t0 < 0.5) return null;
  // The straight way: for the aim (or goal) at full speed.
  const [, x0, y0] = pts[0], reach = Math.min(Number($("speed").value) * (t1 - t0), Math.hypot(target[0] - x0, target[1] - y0));
  if (reach < 0.3) return null;
  const k = reach / Math.hypot(target[0] - x0, target[1] - y0), x1 = x0 + (target[0] - x0) * k, y1 = y0 + (target[1] - y0) * k;
  const pos = ([x, y, vx, vy], s) => [x + vx * (s - seen.t), y + vy * (s - seen.t)];
  let who = -1, worst = 0.1;
  seen.people.forEach((q, n) => {
    if (Math.hypot(q[2], q[3]) < 0.2) return;
    for (let s = t0 + 0.5; s <= t1; s += 0.1) {
      const u = (s - t0) / (t1 - t0), [px, py] = pos(q, s);
      if ((px - x0) * (x1 - x0) + (py - y0) * (y1 - y0) <= 0) continue;
      const d = Math.hypot(px - (x0 + (x1 - x0) * u), py - (y0 + (y1 - y0) * u)) - q[4] - shape.radius;
      if (d < worst) { worst = d; who = n; }
    }
  });
  if (who < 0) return null;
  const q = seen.people[who];
  let ta = null, tb = null;
  for (let i = 1; i < pts.length && pts[i - 1][0] < t1; i++) {
    const [s0, a0, b0] = pts[i - 1], [s1, a1, b1] = pts[i];
    if (Math.hypot(a1 - a0, b1 - b0) < 0.08 * (s1 - s0) + 1e-6) { if (ta == null) ta = s0; tb = s1; }
    else if (ta != null) break;
  }
  if (ta != null && tb - ta >= 0.5) return { kind: "wait", ta: t0, tb, who: seen.who[who] };
  // Someone coming the other way: it makes way; going the same way: it
  // overtakes. Else, where the plan comes nearest their way, and when each
  // is there.
  const v = Math.hypot(q[2], q[3]), ux = q[2] / v, uy = q[3] / v;
  const cos = (ux * (x1 - x0) + uy * (y1 - y0)) / Math.hypot(x1 - x0, y1 - y0);
  if (Math.abs(cos) > 0.7) return { kind: cos < 0 ? "way" : "overtake", ta: t0, tb: t0 + 1, who: seen.who[who] };
  let sr = t0, dr = Infinity;
  for (let s = t0; s <= t1; s += 0.05) {
    const [rx, ry] = at(pl, s), d = Math.abs((rx - q[0]) * uy - (ry - q[1]) * ux);
    if (d < dr) { dr = d; sr = s; }
  }
  const [rx, ry] = at(pl, sr);
  const sp = seen.t + ((rx - q[0]) * ux + (ry - q[1]) * uy) / v;
  return { kind: sr > sp ? "behind" : "ahead", ta: t0, tb: Math.max(t0 + 1, Math.min(sr, sp) + 0.3), who: seen.who[who] };
}

const walk = (s) => s && !s.now;

// A foot over the edge: the run ends there. In it goes, where it fits.
function fall() {
  const [x0, y0, x1, y1] = FALLEN(), fit = (v, lo, hi) => (hi - lo < 0.7 ? (lo + hi) / 2 : Math.max(lo + 0.35, Math.min(hi - 0.35, v)));
  const c = Math.cos(robot.th), s = Math.sin(robot.th);
  fell = { t, x: robot.x, y: robot.y, z: robot.z, to: [fit(robot.x + 0.3 * c, x0, x1), fit(robot.y + 0.3 * s, y0, y1)] };
  plan = nextPlan = null; planId++; pending = false;
  showPlan();
  stats.fell = true;
  ring(robot.x, robot.y, 0, css("--contact"), 1.0);
  toast(L.hole.fell, "bad");
  $("status").textContent = $("mode").value === "forecast" && ["mid", "chin"].includes(eyesKind()) && eyesOpen() ? L.hole.blind : L.hole.costmap;
}
const FALLEN = () => holes.list.reduce((a, b) => (holes.near(b, robot.x, robot.y) < holes.near(a, robot.x, robot.y) ? b : a));

function stepMates(dt) {
  for (const m of mates) {
    if (m.nextPlan && t >= m.nextPlan.pts[0][0]) { m.plan = m.nextPlan; m.nextPlan = null; }
    if (!m.plan) continue;
    const [x, y, z] = at(m.plan, t);
    if (Math.hypot(x - m.x, y - m.y) > 0.3 * dt) {
      const err = Math.atan2(y - m.y, x - m.x) - m.th;
      m.th += Math.max(-6 * dt, Math.min(6 * dt, Math.atan2(Math.sin(err), Math.cos(err))));
    }
    m.x = x; m.y = y; m.z = z;
    if (m.arrived == null && Math.hypot(m.goal[0] - x, m.goal[1] - y) <= 0.2) m.arrived = t;
  }
}

let detour = null;
let askAside = -1; // so many questions on, the answer is where to wait
function stepRobot(dt) {
  if (fell) {
    const s = t - fell.t, down = Math.min(DEEP - 0.25, 4.9 * s * s);
    robot.x = fell.x + (fell.to[0] - fell.x) * Math.min(1, s / 0.35);
    robot.y = fell.y + (fell.to[1] - fell.y) * Math.min(1, s / 0.35);
    robot.z = fell.z - down;
    return;
  }
  if (holes.list.length && onGround() && robot.z < 0.1 && holes.under(robot.x, robot.y, robot.th)) return void fall();
  if (driven()) {
    const { x, y } = robot;
    own.step(dt, robot, people, Number($("speed").value));
    robot.z = groundAt(robot.x, robot.y);
    if (robot.x !== x || robot.y !== y) addTrail();
    return;
  }
  if (RECORD && window.__way) {
    // ?record: driven by another navigator's run, [t, x, y, heading, plan].
    const w = window.__way, k = Math.max(1, w.findIndex((q) => q[0] >= t)), b = t >= w[w.length - 1][0] ? w[w.length - 1] : w[k], a = b === w[k] ? w[k - 1] : b;
    const u = b[0] > a[0] ? Math.min(1, Math.max(0, (t - a[0]) / (b[0] - a[0]))) : 1, d = b[3] - a[3];
    robot.x = a[1] + u * (b[1] - a[1]); robot.y = a[2] + u * (b[2] - a[2]);
    robot.th = a[3] + u * Math.atan2(Math.sin(d), Math.cos(d));
    robot.z = onGround() ? groundAt(robot.x, robot.y) : shape.z;
    if (robot.x !== a[1] || robot.y !== a[2]) addTrail();
    if (window.__there != null && t >= window.__there && stats.arrived == null) stats.arrived = t;
    return;
  }
  stepMates(dt);
  if (nextPlan && t >= nextPlan.pts[0][0]) {
    // Come late to a robot still at its start: it sets off now, not from
    // where it would have been by now.
    const [t0, x0, y0] = nextPlan.pts[0], late = t - t0;
    if (late > 0.1 && Math.hypot(x0 - robot.x, y0 - robot.y) < 0.05) nextPlan.pts = nextPlan.pts.map(([s, ...p]) => [s + late, ...p]);
    plan = nextPlan; nextPlan = null; showPlan();
  }
  if (!plan) return;
  const [x, y, z, i] = at(plan, t);
  if (blocked(x, y, z)) {
    // Hold here until a newer plan comes: the old one walks into someone.
    heldAt = t;
    nextPlan = null;
    plan = { pts: [[t, robot.x, robot.y, robot.z], [t + 60, robot.x, robot.y, robot.z]] };
    showPlan();
    return;
  }
  const moved = Math.hypot(x - robot.x, y - robot.y);
  let want = robot.th;
  if (shape.outline && plan.facing && plan.facing[i] != null) want = plan.facing[i];
  else if (moved > 0.3 * dt) want = Math.atan2(y - robot.y, x - robot.x);
  if (chinned()) {
    // Under its chin the laser sees little but ahead: it walks facing
    // whoever is near.
    let near = 3.5;
    for (const p of tracked(t)) {
      const d = Math.hypot(p.x - robot.x, p.y - robot.y);
      if (d < near) { near = d; want = Math.atan2(p.y - robot.y, p.x - robot.x); }
    }
  }
  const err = Math.atan2(Math.sin(want - robot.th), Math.cos(want - robot.th));
  robot.th += Math.max(-6 * dt, Math.min(6 * dt, err));
  robot.x = x; robot.y = y; robot.z = onGround() && (onOwn() || !walk(seen)) ? groundAt(x, y) : z;
  addTrail();
  // With a team, the round ends when all are there.
  // Meeting someone: there once beside them (within 0.6 m, not touching).
  const there = meet != null ? (() => { const g = robotGap(people[meet]); return g >= 0 && g < 0.6; })()
    : goal && Math.hypot(goal[0] - x, goal[1] - y) <= 0.2;
  if (goal && stats.arrived == null && there && mates.every((m) => m.arrived != null)) {
    stats.arrived = t - (stats.from || 0);
    arrived();
  }
}

// When plans come late (over 0.05 s on average: in real time, not ?record),
// a step that would take the robot nearer someone than 5 cm, and nearer
// than it is, is not taken: the robot stops, as Nav2's collision_monitor
// stops a robot, until a newer plan comes. With ?record, where each plan
// is waited for, it never acts.
function blocked(x, y, z) {
  const recent = stats.lag.slice(-5);
  if (!recent.length || recent.reduce((a, b) => a + b, 0) / recent.length <= 0.05) return false;
  const gap = () => (eyesOpen() ? tracked(t) : people).reduce((m, p) => (p.on === false ? m : Math.min(m, robotGap(p))), Infinity);
  const now = gap();
  const [ox, oy, oz] = [robot.x, robot.y, robot.z];
  robot.x = x; robot.y = y; robot.z = z;
  const next = gap();
  robot.x = ox; robot.y = oy; robot.z = oz;
  return next < 0.05 && next < now;
}

// How far the robot is from a person (m; < 0: touching).
function robotGap(p) {
  // On different levels (one on the loft, one under it): apart.
  if (terrain) {
    const rz = onGround() ? robot.z : groundAt(robot.x, robot.y), pz = groundAt(p.x, p.y);
    if (pz > rz + shape.tall + 0.05 || rz > pz + PERSON_TALL) return Infinity;
  }
  let side;
  if (!shape.outline) side = Math.hypot(p.x - robot.x, p.y - robot.y) - shape.radius - p.r;
  else {
    const c = Math.cos(robot.th), s = Math.sin(robot.th);
    const lx = c * (p.x - robot.x) + s * (p.y - robot.y), ly = -s * (p.x - robot.x) + c * (p.y - robot.y);
    const dx = Math.max(-0.4 - lx, 0, lx - 0.4), dy = Math.max(-0.15 - ly, 0, ly - 0.15);
    side = Math.hypot(dx, dy) - p.r;
  }
  if (!shape.climb) return side;
  // A drone (a ball) and a person as the planner has them: a capsule of
  // radius p.r from the floor to PERSON_TALL, around the body and head
  // as drawn.
  const half = PERSON_TALL / 2 - p.r;
  const dz = Math.max(Math.abs(robot.z - PERSON_TALL / 2) - half, 0);
  return Math.hypot(side + shape.radius + p.r, dz) - shape.radius - p.r;
}

function score() {
  if (fell) { stats.touching = false; return; }
  let touching = false;
  const near = (g) => {
    if (stats.arrived == null) stats.closest = Math.min(stats.closest, g);
    if (g < 0) touching = true;
  };
  for (const p of people) near(robotGap(p));
  if (door) {
    const lo = doorLo(t);
    near(Math.hypot(Math.max(0, Math.abs(robot.x - DOOR.x) - 0.03), Math.max(0, lo - robot.y, robot.y - lo - DOOR.len)) - shape.radius);
  }
  // A team: each robot from the people and the other robots.
  const bots = [robot, ...mates];
  mates.forEach((m) => { for (const p of people) if (p.on !== false) near(Math.hypot(p.x - m.x, p.y - m.y) - shape.radius - p.r); });
  for (let a = 0; a < bots.length; a++)
    for (let b = a + 1; b < bots.length; b++) near(Math.hypot(bots[a].x - bots[b].x, bots[a].y - bots[b].y) - 2 * shape.radius);
  if (touching && !stats.touching && stats.arrived == null) {
    stats.contacts++;
    ring(robot.x, robot.y, shape.climb || onGround() ? robot.z : 0, css("--contact"), 1.0);
    toast(L.contact, "bad");
  }
  stats.touching = touching;
  // Through a group: the robot's centre well inside the ring of people.
  const inside = groups.some(([gx, gy, gr]) => Math.hypot(robot.x - gx, robot.y - gy) < 0.6 * gr);
  if (inside && !stats.inGroup && stats.arrived == null) {
    stats.cuts++;
    toast(L.cut, "bad");
  }
  stats.inGroup = inside;
  // Through a queue: from one side of it to the other between its ends.
  queues.forEach(([x0, y0, x1, y1], k) => {
    const dx = x1 - x0, dy = y1 - y0, len2 = dx * dx + dy * dy;
    const u = ((robot.x - x0) * dx + (robot.y - y0) * dy) / len2;
    const side = Math.sign(dx * (robot.y - y0) - dy * (robot.x - x0));
    const was = stats.qSide[k];
    if (u > 0 && u < 1 && was && side && side !== was && stats.arrived == null) {
      stats.cutsQ++;
      toast(L.cutLine, "bad");
    }
    if (side) stats.qSide[k] = side;
  });
}

// ---------------------------------------------------------------- 3D view

const stage = $("stage");
let renderer;
try {
  renderer = new THREE.WebGLRenderer({ antialias: true });
} catch (e) {
  stage.textContent = L.noGL;
  throw e;
}
// Quality steps, highest first. A phone starts one step down; if frames
// stay slow, the view steps down again (sharpness first, then shadows).
// ?q=N fixes the step.
const QUALITY = [
  { ratio: 2, shadow: 2048 },
  { ratio: 1.5, shadow: 1024 },
  { ratio: 1, shadow: 1024 },
  { ratio: 1, shadow: 0 },
  { ratio: 0.75, shadow: 0 },
];
const qFixed = new URLSearchParams(location.search).get("q");
let quality = qFixed !== null ? Math.max(0, Math.min(QUALITY.length - 1, Number(qFixed) || 0))
  : matchMedia("(pointer: coarse)").matches ? 1 : 0;
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, QUALITY[quality].ratio));
renderer.shadowMap.enabled = QUALITY[quality].shadow > 0;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.0;
stage.appendChild(renderer.domElement);
renderer.domElement.setAttribute("aria-label", L.view);

const scene = new THREE.Scene();
// Soft light from all round, as indoors, for the shiny parts.
scene.environment = new THREE.PMREMGenerator(renderer).fromScene(new RoomEnvironment(), 0.04).texture;
scene.environmentIntensity = 0.35;
const lit = Q.has("plain") ? null : roomLight().then((t) => {
  scene.environment = new THREE.PMREMGenerator(renderer).fromEquirectangular(t).texture;
  scene.environmentIntensity = 0.75;
  sky.intensity = 0.4;
  sun.intensity = 2.5;
}).catch((e) => console.warn("light:", e));
const camera = new THREE.PerspectiveCamera(32, 1, 0.1, 100);
const VIEWS = { angle: [[0, 15, 12], [0, 0.4, 0.4]], top: [[0, 24, 0.01], [0, 0, 0]] };
// Side by side the panes are narrower: a little nearer, aimed higher (the
// space-time view rises 2.4 m over the floor).
if (EMBED) VIEWS.angle = [[0, 12.5, 12.5], [0, 0.9, 0.3]];
camera.position.set(...VIEWS.angle[0]);
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(...VIEWS.angle[1]);
controls.maxPolarAngle = Math.PI * 0.49;
controls.minDistance = 3;
controls.maxDistance = 45;
// Left button and one finger are the tools; turn the view with the right
// button (or two fingers), pan with the middle one, zoom with the wheel.
controls.mouseButtons = { LEFT: -1, MIDDLE: THREE.MOUSE.PAN, RIGHT: THREE.MOUSE.ROTATE };
controls.touches = { ONE: -1, TWO: THREE.TOUCH.DOLLY_ROTATE };
controls.update();

// Sim (x, y, z) to the view's (x, up, z).
const V = (x, y, z = 0) => new THREE.Vector3(x - W / 2, z, H / 2 - y);

const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
const mat = (name, extra = {}) => new THREE.MeshStandardMaterial({ color: css(name), roughness: 0.8, ...extra });
const M = {};
function paletteMaterials() {
  scene.background = new THREE.Color(css("--sky"));
  Object.assign(M, {
    floor: mat("--floor"), wall: mat("--wall"), low: mat("--low"),
    person: mat("--person"), ghost: new THREE.MeshBasicMaterial({ color: css("--person"), transparent: true, opacity: 0.09, depthWrite: false }),
    robot: mat("--robot", { roughness: 0.5 }), contact: mat("--contact"), dark: mat("--wall"),
    planGhost: new THREE.MeshBasicMaterial({ color: css("--plan"), transparent: true, opacity: 0.16, depthWrite: false }),
    goal: new THREE.MeshBasicMaterial({ color: css("--goal") }),
    planGlow: new THREE.MeshStandardMaterial({ color: css("--plan"), emissive: css("--plan"), emissiveIntensity: 0.55, roughness: 0.4 }),
    planHalo: new THREE.MeshBasicMaterial({ color: css("--plan"), transparent: true, opacity: 0.16, depthWrite: false }),
    trail: new THREE.LineBasicMaterial({ color: css("--plan"), transparent: true, opacity: 0.45 }),
    blob: new THREE.MeshBasicMaterial({ map: blobTexture(), transparent: true, depthWrite: false }),
    arrow: new THREE.MeshBasicMaterial({ color: css("--person"), transparent: true, opacity: 0.55, depthWrite: false, side: THREE.DoubleSide }),
    head: mat("--head"),
    // The other robots of a team: the robot's colour, turned.
    mate: (() => { const m = mat("--robot", { roughness: 0.5 }); m.color.offsetHSL(0.5, 0, 0); return m; })(),
    mateLine: new THREE.LineBasicMaterial({ color: (() => { const c = new THREE.Color(css("--robot")); c.offsetHSL(0.5, 0, 0); return c; })() }),
    personRing: new THREE.MeshBasicMaterial({ color: css("--person"), transparent: true, opacity: 0.7, depthWrite: false }),
    // People in a few shades of the one colour, so they tell apart.
    shades: [0, -0.07, 0.06, -0.12, 0.1].map((dl) => {
      const m = mat("--person");
      m.color.offsetHSL(0, 0, dl);
      return m;
    }),
  });
}
// A soft dark disc, for under people and the robot.
function blobTexture() {
  const c = document.createElement("canvas");
  c.width = c.height = 64;
  const g = c.getContext("2d");
  const r = g.createRadialGradient(32, 32, 4, 32, 32, 32);
  r.addColorStop(0, "rgba(0,0,0,0.32)");
  r.addColorStop(1, "rgba(0,0,0,0)");
  g.fillStyle = r;
  g.fillRect(0, 0, 64, 64);
  return new THREE.CanvasTexture(c);
}
const blobGeo = new THREE.PlaneGeometry(1, 1).rotateX(-Math.PI / 2);
function blob(size) {
  const b = new THREE.Mesh(blobGeo, M.blob);
  b.scale.set(size, 1, size);
  b.position.y = 0.004;
  return b;
}
paletteMaterials();

const sky = new THREE.HemisphereLight(0xffffff, 0x8a8f99, 1.2);
scene.add(sky);
const sun = new THREE.DirectionalLight(0xfff4e6, 1.9);
sun.position.set(-4, 12, 6);
sun.castShadow = true;
sun.shadow.normalBias = 0.03;
sun.shadow.mapSize.set(QUALITY[quality].shadow || 1024, QUALITY[quality].shadow || 1024);
Object.assign(sun.shadow.camera, { left: -9, right: 9, top: 6, bottom: -6, near: 1, far: 30 });
scene.add(sun);

const floor = new THREE.Mesh(new THREE.PlaneGeometry(W, H), M.floor);
let floorKind = "tiles", floored = null;
function setFloor(kind) {
  floorKind = kind;
  const dark = matchMedia("(prefers-color-scheme: dark)").matches;
  const map = floorTexture(kind, dark);
  map.repeat.set(W / FLOOR_M[kind], H / FLOOR_M[kind]);
  if (floor.material.map && !floor.userData.shared) floor.material.map.dispose();
  floor.userData.shared = false;
  const m = (floor.material = new THREE.MeshStandardMaterial({ map, roughness: kind === "wood" ? 0.55 : 0.8 }));
  holes.cut();
  if (Q.has("plain")) return;
  return surface(kind).then((s) => {
    if (floor.material !== m) return;
    for (const k of ["map", "normalMap", "roughnessMap"]) s[k].repeat.set(W / s.size, H / s.size);
    floor.material = new THREE.MeshStandardMaterial({ map: s.map, normalMap: s.normalMap, ...(kind === "wood" ? { roughness: 0.6 } : { roughnessMap: s.roughnessMap }), color: dark ? "#8a8f96" : "#ffffff" });
    holes.cut();
    floor.userData.shared = true;
    grid.visible = false;
  }).catch((e) => console.warn("floor:", e));
}
floor.rotation.x = -Math.PI / 2;
const holes = makeHoles({
  scene, floor, V, W, H, CELL,
  flat(x, y) {
    if (x < 0 || y < 0 || x > W || y > H || groundAt(x, y) > 0.01) return false;
    for (let k = 0; k < GD; k++) if (occ[(k * GH + Math.floor(y / CELL)) * GW + Math.floor(x / CELL)]) return false;
    return true;
  },
});
floor.receiveShadow = true;
scene.add(floor);
const grid = new THREE.GridHelper(W, W, css("--route"), css("--route"));
grid.material.transparent = true;
grid.material.opacity = 0.35;
grid.scale.z = H / W;
grid.position.y = 0.002;
scene.add(grid);

// Walls that reach the ceiling are drawn by room.js; what is lower and no
// furniture, a box for each column of cells.
let walls = null, glass = null, room = null;
const propGroup = new THREE.Group();
scene.add(propGroup);
let propCrowd = null;
function buildWalls() {
  if (walls) { scene.remove(walls); walls.geometry.dispose(); }
  if (room) for (const o of [room.group, room.panes]) { scene.remove(o); o.traverse((m) => m.geometry?.dispose()); }
  // Furniture as models; its cells are not drawn as blocks.
  propGroup.clear();
  const mask = new Uint8Array(GW * GH);
  props.forEach(([kind, x0, y0, x1, y1, z1], n) => {
    for (let j = Math.round(y0 / CELL); j < Math.round(y1 / CELL); j++)
      for (let i = Math.round(x0 / CELL); i < Math.round(x1 / CELL); i++) if (i >= 0 && j >= 0 && i < GW && j < GH) mask[j * GW + i] = 1;
    const w = x1 - x0, d = y1 - y0;
    const o =
      kind === "table" ? makeTable(w, d, z1)
      : kind === "counter" ? makeCounter(w, d, z1)
      : kind === "pillar" ? makePillar(w, d, z1)
      : kind === "shelf" ? makeShelf(w, d, z1, n)
      : kind === "step" ? makeStep(w, d, z1)
      : kind === "lowtable" ? makeLowTable(w, d, z1)
      : kind === "loft" ? makeLoft(w, d, z1)
      : kind === "rail" ? makeRail(w, d, LOFT, z1)
      : makeStall(w, d, 1.0, Math.floor(x0 * 1.3) + Math.floor(y0 * 0.7));
    // Models are w along x and d along the view's z (the sim's y).
    o.position.copy(V((x0 + x1) / 2, (y0 + y1) / 2));
    // The model says which parts cast shadows; small goods don't.
    o.traverse((m) => { if (m.isMesh) m.receiveShadow = true; });
    propGroup.add(o);
  });
  if (propCrowd) { scene.remove(propCrowd); propCrowd.clearAll(); }
  propCrowd = new Crowd();
  propGroup.children.forEach((o) => propCrowd.take(o));
  propGroup.updateMatrixWorld(true);
  propCrowd.fill(propGroup.children);
  scene.add(propCrowd);
  const runs = [];
  for (let j = 0; j < GH; j++)
    for (let i = 0; i < GW; i++) {
      if (mask[j * GW + i]) continue;
      let k = 0;
      while (k < GD) {
        if (!occ[(k * GH + j) * GW + i]) { k++; continue; }
        const k0 = k;
        while (k < GD && occ[(k * GH + j) * GW + i]) k++;
        runs.push([i, j, k0, k]);
      }
    }
  // Floor to ceiling: walls (room.js). The rest: blocks as they are.
  const solid = [], full = new Uint8Array(GW * GH);
  for (const [i, j, k0, k1] of runs) {
    if (k0 === 0 && k1 === GD) full[j * GW + i] = 1;
    else solid.push([i, j, k0, k1, css("--low")]);
  }
  const cube = new THREE.BoxGeometry(1, 1, 1);
  const m = new THREE.Matrix4(), q = new THREE.Quaternion(), color = new THREE.Color();
  const put = (mesh, [i, j, k0, k1], n) => {
    const h = (k1 - k0) * CELL;
    m.compose(V((i + 0.5) * CELL, (j + 0.5) * CELL, k0 * CELL + h / 2), q, new THREE.Vector3(CELL, h, CELL));
    mesh.setMatrixAt(n, m);
  };
  // White, tinted per box: wall or furniture.
  walls = new THREE.InstancedMesh(cube, new THREE.MeshStandardMaterial({ roughness: 0.85 }), Math.max(1, solid.length));
  solid.forEach((r, n) => { put(walls, r, n); walls.setColorAt(n, color.set(r[4])); });
  walls.count = solid.length;
  walls.castShadow = walls.receiveShadow = true;
  room = makeRoom((i, j) => full[j * GW + i] === 1, GW, GH, CELL, TOP, V, floorKind);
  glass = room.panes;
  scene.add(walls, room.group, glass);
  mapDirty = false;
}

// People: a body and a head, a soft shadow, an arrow on the floor the way
// they walk, a pause sign over someone standing for the robot, and ghosts
// where the forecast has them in 1-3 s.
const peopleGroup = new THREE.Group();
const crowd = new Crowd();
// The finer models come after the page is up; ?plain, and a browser asked to
// save data, do without them. Each is fetched when first needed; for a film,
// all before it starts.
const FINER = !Q.has("plain") && !navigator.connection?.saveData;
let go2 = null;
const getGo2 = () => (go2 ??= loadGo2().then(() => { if (robotObj && shape?.legs) buildRobot(); }).catch((e) => console.warn("Go2:", e)));
const finer = FINER && Promise.all([loadPeople(RECORD).catch((e) => console.warn("people:", e)), RECORD && getGo2()]);
// About to pick another scene: who may be in it.
for (const e of ["pointerenter", "focus"]) for (const o of [$("scene"), ...document.querySelectorAll("[data-pick]")]) o.addEventListener(e, () => FINER && warmPeople(), { once: true });
scene.add(peopleGroup, crowd);
// Called by the renderer once every matrix is up to date.
scene.onBeforeRender = () => crowd.fill(peopleGroup.children
  .filter((g) => g.visible && g.userData.model?.visible).map((g) => g.userData.model));
const personRingGeo = new THREE.RingGeometry(0.26, 0.31, 32).rotateX(-Math.PI / 2).translate(0, 0.006, 0);
const ghostGeo = new THREE.CylinderGeometry(1, 1, PERSON_TALL, 24);
// On the floor: where they may be in 1, 2 and 3 s, each fainter.
const spotGeo = new THREE.PlaneGeometry(2, 2).rotateX(-Math.PI / 2);
const spotTexture = (() => {
  const c = document.createElement("canvas");
  c.width = c.height = 128;
  const g = c.getContext("2d"), r = g.createRadialGradient(64, 64, 0, 64, 64, 63);
  for (const [at, a] of [[0, 0.62], [0.72, 0.42], [0.9, 0.55], [0.95, 1], [0.99, 1], [1, 0]]) r.addColorStop(at, `rgba(255,255,255,${a})`);
  g.fillStyle = r;
  g.fillRect(0, 0, 128, 128);
  return new THREE.CanvasTexture(c);
})();
const spots = [0.62, 0.42, 0.26].map((opacity) => new THREE.MeshBasicMaterial({ color: css("--person"), map: spotTexture, transparent: true, opacity, depthWrite: false }));
const arrowGeo = new THREE.BufferGeometry().setFromPoints([
  new THREE.Vector3(0.5, 0.006, 0), new THREE.Vector3(0.32, 0.006, -0.11), new THREE.Vector3(0.32, 0.006, 0.11),
]);
let waitSprite = null;
function waitSign() {
  if (!waitSprite) {
    const c = document.createElement("canvas");
    c.width = c.height = 64;
    const g = c.getContext("2d");
    g.fillStyle = css("--contact");
    g.beginPath(); g.arc(32, 32, 30, 0, Math.PI * 2); g.fill();
    g.fillStyle = "#fff";
    g.fillRect(20, 16, 9, 32); g.fillRect(35, 16, 9, 32);
    waitSprite = new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(c), depthTest: false });
  }
  const sp = new THREE.Sprite(waitSprite);
  sp.scale.set(0.32, 0.32, 1);
  sp.position.y = PERSON_TALL + 0.3;
  return sp;
}
// What each person does with their hands when they stop (see gesture in
// models.js): 0 nothing, 1 phone, 2 arms crossed, 3 hands in pockets.
const HABITS = [0, 1, 2, 3, 1, 0, 3, 2, 0];
// Following: is this spot between the eye and the robot (within 0.5 m
// of the line of sight), or right at the eye?
function inSight(pos) {
  const ax = camera.position.x, az = camera.position.z;
  const bx = controls.target.x - ax, bz = controls.target.z - az, px = pos.x - ax, pz = pos.z - az;
  const len = bx * bx + bz * bz || 1, u = Math.max(0, Math.min(1, (px * bx + pz * bz) / len));
  return u < 0.85 && Math.hypot(px - u * bx, pz - u * bz) < 0.5;
}
function syncPeople() {
  const forecastOn = $("mode").value === "forecast";
  while (peopleGroup.children.length > people.length) peopleGroup.remove(peopleGroup.children[peopleGroup.children.length - 1]);
  while (peopleGroup.children.length < people.length) {
    const g = new THREE.Group();
    // A ring on the floor in the people's colour: who is a person, at a
    // glance, whatever they wear.
    const ring = new THREE.Mesh(personRingGeo, M.personRing);
    const arrow = new THREE.Mesh(arrowGeo, M.arrow);
    const wait = waitSign();
    const ghosts = [1, 2, 3].map((k) => {
      const ghost = new THREE.Mesh(ghostGeo, M.ghost);
      ghost.userData.k = k;
      return ghost;
    });
    g.add(ring, blob(0.9), arrow, wait, ...ghosts);
    g.userData = { arrow, wait, ghosts, model: null, phase: 0, heading: 0, last: null, amt: 0, yaw: 0, pitch: 0, kind: 0, gw: 0, waveUntil: 0, wasStanding: false, clock: 0 };
    peopleGroup.add(g);
  }
  // From behind the robot, a crowd's ghosts stack into a wall: only the
  // six nearest keep theirs.
  const ghosted = follow && people.length > 6
    ? new Set(people.filter((p) => p.on !== false).sort((a, b) => Math.hypot(a.x - robot.x, a.y - robot.y) - Math.hypot(b.x - robot.x, b.y - robot.y)).slice(0, 6))
    : null;
  people.forEach((p, n) => {
    const g = peopleGroup.children[n];
    const u = g.userData;
    const { arrow, wait, ghosts } = u;
    g.visible = p.on !== false;
    g.children[0].material = n === meet ? M.goal : p.unseen ? M.ghost : M.personRing;
    if (!g.visible) { u.last = null; return; }
    // The body, made when first seen; it walks as far as they moved.
    // MakeHuman's bodies once they are here, if the machine draws them well.
    const real = FINER && quality < 3 && bodyReady(n, p.kind);
    if (u.model && (u.is !== p.kind || u.real !== real)) { g.remove(u.model); u.model.userData.dispose?.(); u.model = null; }
    if (!u.model) {
      const first = u.real === undefined;
      u.model = (real ? makeBody : makePerson)(n, p.kind); u.is = p.kind; u.real = real; g.add(u.model); crowd.take(u.model);
      if (!first) u.model.rotation.y = u.heading;
      // Neither a wheelchair nor a wide load turns on the spot to set off.
      if (p.kind && first) u.heading = p.face ?? Math.atan2(p.vy, p.vx);
    }
    g.children[0].scale.set(p.r / 0.25, 1, p.r / 0.25);
    const moved = u.last ? Math.hypot(p.x - u.last[0], p.y - u.last[1]) : 0;
    u.last = [p.x, p.y];
    g.position.copy(V(p.x, p.y, groundAt(p.x, p.y)));
    const speed = Math.hypot(p.vx, p.vy);
    const walking = speed > 0.05;
    arrow.visible = walking;
    const now = wall() / 1000, dt = Math.min(0.1, u.clock ? now - u.clock : 0);
    u.clock = now;
    const ease = (k) => 1 - Math.exp(-k * dt);
    // Where the robot is: how far, and which way from where they face.
    const rx = robot.x - p.x, ry = robot.y - p.y, near = Math.hypot(rx, ry);
    const toRobot = Math.atan2(ry, rx);
    if (walking) arrow.rotation.y = Math.atan2(p.vy, p.vx);
    // Turn towards the way they walk, smoothly; someone standing for the
    // robot turns half towards it.
    const want = walking ? arrow.rotation.y : p.standing ? toRobot : p.face ?? null;
    if (want !== null) {
      let d = want - u.heading;
      d = Math.atan2(Math.sin(d), Math.cos(d));
      const turn = d * (walking ? 0.2 : ease(2.5) * 0.5);
      u.heading += turn;
      // Small steps on the spot while turning.
      if (!walking) u.phase += Math.abs(turn) * 1.5;
    }
    u.model.rotation.y = u.heading;
    // Following, nobody stands between the eye and the robot.
    u.model.visible = !follow || !inSight(g.position);
    if (moved < 0.5) u.phase += (moved / 0.65) * Math.PI;
    // Speed up and slow down over a few tenths of a second.
    u.amt += (Math.min(1, speed / 1.0) - u.amt) * ease(6);
    const body = u.model.userData;
    body.pose(u.phase, u.amt);
    // What they do with their hands. Some read a phone (also walking
    // slowly), some cross their arms or put hands in pockets when they
    // stop. Someone who stops for the robot waves it through first.
    if (p.standing && !u.wasStanding) u.waveUntil = now + 2.0;
    u.wasStanding = !!p.standing;
    const habit = HABITS[n % HABITS.length];
    const kind = now < u.waveUntil ? 4 : habit === 1 && u.amt < 0.5 ? 1 : u.amt < 0.15 ? habit : 0;
    if (kind !== u.kind) {
      u.gw -= ease(5);
      if (u.gw <= 0) { u.gw = 0; u.kind = kind; }
    } else u.gw = Math.min(1, u.gw + ease(5));
    body.gesture?.(u.kind, u.gw, now + n);
    // They look at a robot that comes near and in front of them, and
    // look up from the phone to do it.
    let yaw = 0, pitch = 0;
    if (near < 3) {
      const rel = Math.atan2(Math.sin(toRobot - u.heading), Math.cos(toRobot - u.heading));
      if (Math.abs(rel) < 2.2) { yaw = Math.max(-1.4, Math.min(1.4, rel)); pitch = Math.max(-0.45, -Math.atan2(1.2, Math.max(0.3, near))); }
    }
    u.yaw += (yaw - u.yaw) * ease(4);
    u.pitch += (pitch - u.pitch) * ease(4);
    body.look?.(u.yaw, u.pitch);
    wait.visible = !!p.standing;
    ghosts.forEach((ghost) => {
      const k = ghost.userData.k, rr = p.r + 0.1 * k;
      const gx = p.x + p.vx * k, gy = p.y + p.vy * k;
      ghost.visible = forecastOn && !layers.st && !p.unseen && (!ghosted || ghosted.has(p)) && (shape.climb || (gx > 0.1 && gy > 0.1 && gx < W - 0.1 && gy < H - 0.1));
      const flat = !shape.climb;
      ghost.geometry = flat ? spotGeo : ghostGeo;
      ghost.material = flat ? spots[k - 1] : M.ghost;
      ghost.renderOrder = flat ? 1 : 0;
      ghost.position.set(p.vx * k, flat ? groundAt(gx, gy) - g.position.y + 0.012 + 0.002 * k : PERSON_TALL / 2, -p.vy * k);
      ghost.scale.set(rr, 1, rr);
    });
  });
}

// The robot, and copies of it where the plan has it in 1-3 s.
function robotMesh(material) {
  const g = new THREE.Group();
  if (shape.climb) {
    g.add(makeDrone(material));
  } else if (shape.legs && go2Ready()) {
    // Unitree's Go2, on its own four legs (robots.js).
    const dog = makeGo2(material);
    dog.position.set(0, 0, 0);
    g.add(dog);
    g.userData.dog = dog;
    dog.getObjectByName("trunk").add(lidar(0.02, 0.075));
  } else if (shape.legs) {
    // Body, four legs and a head, within the planner's 0.3 m. The body
    // leans on its own (?record: `drawScan`).
    const trunk = new THREE.Group();
    trunk.name = "trunk";
    trunk.position.y = 0.36;
    trunk.add(new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.14, 0.26), material), lidar(0.12, 0.07));
    g.add(trunk);
    for (const [dx, dz] of [[0.19, 0.1], [-0.19, 0.1], [0.19, -0.1], [-0.19, -0.1]]) {
      const upper = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.16, 0.05), M.dark);
      upper.position.set(dx, 0.27, dz + Math.sign(dz) * 0.04);
      const lower = new THREE.Mesh(new THREE.CylinderGeometry(0.022, 0.018, 0.2, 8), M.dark);
      lower.position.set(dx - 0.03, 0.1, dz + Math.sign(dz) * 0.04);
      lower.rotation.z = 0.25;
      g.add(upper, lower);
    }
  } else if (shape.outline) {
    g.add(makeCarrier(material), lidar(0.335, 0.278));
  } else {
    g.add(makeRoundRobot(shape.radius, material, M.dark), lidar(0, 0.262));
  }
  if (material !== M.planGhost) g.add(blob(shape.climb ? 0.7 : shape.outline ? 1.2 : 0.9));
  // A nose for the simple quadruped, to see which way it faces.
  if (shape.legs && !g.userData.dog) {
    const nose = new THREE.Mesh(new THREE.BoxGeometry(0.12, 0.04, 0.06), M.dark);
    nose.position.set(0.28, 0.04, 0);
    g.getObjectByName("trunk").add(nose);
  }
  g.traverse((o) => {
    if (o.isMesh && o.material === material) o.userData.paint = true;
    if (o.isMesh) o.castShadow = material !== M.planGhost && o.material !== M.blob;
    if (material === M.planGhost && o.isMesh && o.material !== M.blob) o.material = M.planGhost;
  });
  return g;
}
// A lidar on top: a dark drum with a turning head.
function lidar(x, y) {
  const g = new THREE.Group();
  const drum = new THREE.Mesh(new THREE.CylinderGeometry(0.07, 0.07, 0.05, 20), M.dark);
  const head = new THREE.Mesh(new THREE.BoxGeometry(0.1, 0.03, 0.04), M.goal);
  head.position.y = 0.035;
  head.userData.spin = 8;
  g.add(drum, head);
  g.position.set(x, y + 0.025, 0);
  return g;
}
let robotObj = null;
const mateObjs = [];
const ghosts = [];
function buildRobot() {
  if (shape.legs && FINER) getGo2();
  if (robotObj) scene.remove(robotObj);
  robotObj = robotMesh(M.robot);
  scene.add(robotObj);
  ghosts.splice(0).forEach((g) => scene.remove(g));
  mateObjs.splice(0).forEach((g) => scene.remove(g));
  for (const m of mates) { const g = robotMesh(M.mate); mateObjs.push(g); scene.add(g); }
  for (let k = 0; k < 3; k++) { const g = robotMesh(M.planGhost); g.visible = false; ghosts.push(g); scene.add(g); }
  showPlan();
}
// Its legs, for where the sim now has it.
const stepDog = (o, r) => o.userData.dog?.userData.walk(t, r.x, r.y, onGround() ? r.z : 0, r.th, treadAt, crouchScale(r.z));
function placeObj(o, x, y, z, th) {
  o.position.copy(V(x, y, shape.climb || onGround() ? z : 0));
  o.rotation.y = th;
}

// ?record, with `window.__scan`: another navigator's laser as it was at `t`,
// rows [t, lean (m a metre), [x, y, z, on a person (0 or 1), ...]].
function drawScan() {
  const rows = window.__scan;
  let row = rows[0];
  for (const r of rows) { if (r[0] > t + 1e-6) break; row = r; }
  robotObj.getObjectByName("trunk").rotation.z = Math.atan(row[1]);
  drawFan(row[2]);
}
// Its own laser: the body leans, whichever way it faces.
let fanOf = null, lately = [];
function drawEyes() {
  const open = eyesOpen(), trunk = robotObj.getObjectByName("trunk");
  if (fan) fan.visible = open && !!scan;
  if (!open) return;
  if (trunk) {
    const c = Math.cos(robot.th), s = Math.sin(robot.th);
    trunk.rotation.z = Math.atan(lean[0] * c + lean[1] * s);
    trunk.rotation.x = -Math.atan(lean[1] * c - lean[0] * s);
  }
  if (!scan || fanOf === scan) return;
  fanOf = scan;
  // A half sphere is a few lines a scan: the last ones with it.
  lately = scan.dome ? [...lately, scan.scan].slice(-3) : [];
  drawFan(scan.dome ? lately.flat() : scan.scan, scan.dome);
}
// The plane a laser saw, its rim and the hits on people: [x, y, z, on a
// person (0 or 1), ...].
let fan = null;
function drawFan(q, dome) {
  if (!fan) {
    const color = css("--plan");
    fan = new THREE.Group();
    fan.add(
      new THREE.Mesh(new THREE.BufferGeometry(), new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.1, side: THREE.DoubleSide, depthWrite: false })),
      new THREE.LineLoop(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.9 })),
      new THREE.Points(new THREE.BufferGeometry(), new THREE.PointsMaterial({ color: 0xff2d55, size: 0.16 })),
      new THREE.Points(new THREE.BufferGeometry(), new THREE.PointsMaterial({ color, size: 0.08 })),
    );
    fan.traverse((o) => { o.frustumCulled = false; });
    scene.add(fan);
  }
  const ends = [], hits = [];
  for (let k = 0; k < q.length; k += 4) {
    const v = V(q[k], q[k + 1], q[k + 2] + 0.01);
    if (q[k + 3]) hits.push(v);
    if (!dome || !q[k + 3]) ends.push(v);
  }
  const from = V(robot.x, robot.y, (onGround() ? robot.z : 0) + 0.31), sides = [];
  // Of a half sphere the points themselves: there is no plane.
  if (!dome) ends.forEach((v, k) => sides.push(from, v, ends[(k + 1) % ends.length]));
  fan.children[2].material.size = dome ? 0.11 : 0.16;
  [sides, dome ? [] : ends, hits, dome ? ends : []].forEach((pts, k) => { fan.children[k].geometry.dispose(); fan.children[k].geometry = new THREE.BufferGeometry().setFromPoints(pts); });
}

let planLine = null;
function showPlan() {
  if (planLine) { scene.remove(planLine); planLine.traverse((o) => o.geometry && o.geometry.dispose()); planLine = null; }
  if (!plan || plan.pts.length < 2) return;
  const lift = shape.climb ? 0 : 0.02;
  const pts = plan.pts.map(([, x, y, z]) => V(x, y, (shape.climb || onGround() ? z : 0) + lift));
  const curve = new THREE.CatmullRomCurve3(pts, false, "catmullrom", 0);
  planLine = new THREE.Group();
  planLine.add(
    new THREE.Mesh(new THREE.TubeGeometry(curve, pts.length * 3, 0.03, 8), M.planGlow),
    new THREE.Mesh(new THREE.TubeGeometry(curve, pts.length * 3, 0.08, 8), M.planHalo),
  );
  scene.add(planLine);
  buildStPlan();
}

// ------------------------------------------------- space-time and costmap

// Space-time: height is time, 0.6 m a second, for the next 4 s: each
// person as the planner was told about them (a tube along where they
// will be, widening with the uncertainty; on the costmap side a pillar,
// as they stay put), and the plan, rising as time passes (upright where
// it waits). The picture is drawn at absolute sim time and sinks as time
// goes by, so "now" is always the floor.
const ST_K = 0.6, ST_T = 4;
const layers = {
  get st() { return $("st").checked; },
  get cost() { return $("cost").checked; },
};
const stGroup = new THREE.Group(), stPeople = new THREE.Group(), stPlan = new THREE.Group();
stGroup.add(stPeople, stPlan);
scene.add(stGroup);
const costGroup = new THREE.Group();
scene.add(costGroup);
function clearGroup(g) {
  for (const o of g.children.slice()) { g.remove(o); if (o.geometry) o.geometry.dispose(); }
}
// The sliding door's glass panel.
const doorMesh = new THREE.Mesh(new THREE.BoxGeometry(0.06, 2.2, 1),
  new THREE.MeshStandardMaterial({ color: 0x9fc4d8, transparent: true, opacity: 0.55, roughness: 0.2 }));
doorMesh.castShadow = true;
scene.add(doorMesh);
function syncDoor() {
  doorMesh.visible = door;
  if (!door) return;
  doorMesh.scale.z = DOOR.len;
  doorMesh.position.copy(V(DOOR.x, doorLo(t) + DOOR.len / 2, 1.1));
}
// Groups talking: a faint disc on the floor where they face into.
const groupGroup = new THREE.Group();
scene.add(groupGroup);
function buildGroups() {
  clearGroup(groupGroup);
  for (const [x0, y0, x1, y1] of queues) {
    const len = Math.hypot(x1 - x0, y1 - y0);
    const d = new THREE.Mesh(new THREE.PlaneGeometry(len + 1.0, 1.0).rotateX(-Math.PI / 2),
      new THREE.MeshBasicMaterial({ color: css("--person"), transparent: true, opacity: 0.22, depthWrite: false }));
    d.position.copy(V((x0 + x1) / 2, (y0 + y1) / 2, 0.004));
    d.rotation.y = -Math.atan2(y1 - y0, x1 - x0);
    groupGroup.add(d);
  }
  for (const [x, y, r] of groups) {
    const d = new THREE.Mesh(new THREE.CircleGeometry(r, 40).rotateX(-Math.PI / 2),
      new THREE.MeshBasicMaterial({ color: css("--person"), transparent: true, opacity: 0.22, depthWrite: false }));
    d.position.copy(V(x, y, 0.004));
    groupGroup.add(d);
  }
}
// The conversations the planner found: a ring round each space it keeps
// out of.
const foundGroup = new THREE.Group();
scene.add(foundGroup);
function drawFound() {
  clearGroup(foundGroup);
  // A queue it found: an outline round it, 0.5 m out from its people.
  for (const q of foundQ) {
    const a = q[0], b = q[q.length - 1], len = Math.hypot(b.x - a.x, b.y - a.y) || 1;
    const ux = (b.x - a.x) / len, uy = (b.y - a.y) / len, o = 0.5;
    const c = [[-o, -o], [len + o, -o], [len + o, o], [-o, o]].map(([s, n]) => V(a.x + ux * s - uy * n, a.y + uy * s + ux * n, 0.02));
    foundGroup.add(new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints(c),
      new THREE.LineBasicMaterial({ color: css("--robot"), transparent: true, opacity: 0.9 })));
  }
  for (const [x, y, r] of found) {
    const m = new THREE.Mesh(new THREE.RingGeometry(0.6 * r - 0.03, 0.6 * r, 48).rotateX(-Math.PI / 2),
      new THREE.MeshBasicMaterial({ color: css("--robot"), transparent: true, opacity: 0.8, depthWrite: false }));
    m.position.copy(V(x, y, 0.006));
    foundGroup.add(m);
  }
}
function layerMaterials() {
  Object.assign(M, {
    stPerson: new THREE.MeshBasicMaterial({ color: css("--person"), transparent: true, opacity: 0.18, depthWrite: false, side: THREE.DoubleSide }),
    stLine: new THREE.LineBasicMaterial({ color: css("--person") }),
    lethal: new THREE.MeshBasicMaterial({ color: css("--person"), transparent: true, opacity: 0.45, depthWrite: false }),
    inflated: new THREE.MeshBasicMaterial({ color: css("--person"), transparent: true, opacity: 0.14, depthWrite: false }),
  });
}
layerMaterials();
const discGeo = new THREE.CircleGeometry(1, 40);
function buildSeen() {
  clearGroup(stPeople);
  clearGroup(costGroup);
  if (!seen) return;
  for (const [x, y, vx, vy, r] of seen.people) {
    const axis = new THREE.Vector3(vx * ST_T, ST_K * ST_T, -vy * ST_T);
    const base = V(x, y, seen.t * ST_K);
    // An upright cylinder sheared along the person's way: each level is
    // their disc at that time.
    const tube = new THREE.Mesh(new THREE.CylinderGeometry(r + seen.sigma * ST_T, r, 1, 24, 1, true), M.stPerson);
    tube.matrixAutoUpdate = false;
    tube.matrix.set(1, axis.x, 0, base.x + axis.x / 2, 0, axis.y, 0, base.y + axis.y / 2, 0, axis.z, 1, base.z + axis.z / 2, 0, 0, 0, 1);
    const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints([base, base.clone().add(axis)]), M.stLine);
    stPeople.add(tube, line);
    // A costmap: the cells the robot's centre may not enter (the person
    // grown by the robot's radius), and an inflated band round them.
    if (seen.now) {
      for (const [rr, m, h] of [[r + shape.radius, M.lethal, 0.012], [r + shape.radius + 0.4, M.inflated, 0.008]]) {
        const d = new THREE.Mesh(discGeo, m);
        d.rotation.x = -Math.PI / 2;
        d.scale.set(rr, rr, 1);
        d.position.copy(V(x, y, h));
        costGroup.add(d);
      }
    }
  }
}
function buildStPlan() {
  clearGroup(stPlan);
  if (!plan || plan.pts.length < 1) return;
  const t0 = plan.pts[0][0], end = t0 + ST_T;
  const out = [];
  for (const p of plan.pts) {
    if (p[0] > end) break;
    out.push(p);
  }
  const [x, y] = at(plan, end);
  out.push([end, x, y]);
  const pts = [];
  for (const [tt, px, py] of out) {
    const v = V(px, py, tt * ST_K);
    if (!pts.length || pts[pts.length - 1].distanceTo(v) > 1e-4) pts.push(v);
  }
  if (pts.length < 2) return;
  const path = new THREE.CurvePath();
  for (let i = 1; i < pts.length; i++) path.add(new THREE.LineCurve3(pts[i - 1], pts[i]));
  stPlan.add(new THREE.Mesh(new THREE.TubeGeometry(path, pts.length * 4, 0.035, 8), M.robot));
}
// A time scale in the room's back left corner: now, +1 s ... +4 s.
const stAxis = new THREE.Group();
scene.add(stAxis);
function label(text, color) {
  const c = document.createElement("canvas");
  c.width = 256; c.height = 64;
  const g = c.getContext("2d");
  g.font = "600 36px system-ui, sans-serif";
  g.fillStyle = color;
  g.textBaseline = "middle";
  g.fillText(text, 8, 32);
  const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(c), depthTest: false }));
  sp.scale.set(1.6, 0.4, 1);
  return sp;
}
function buildAxis() {
  stAxis.clear();
  const at0 = V(0.35, H - 0.35);
  const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.015, 0.015, ST_T * ST_K, 8), M.dark);
  pole.position.copy(at0).setY((ST_T * ST_K) / 2);
  stAxis.add(pole);
  for (let k = 0; k <= ST_T; k++) {
    const sp = label(k ? `+${k} s` : L.now, css("--muted"));
    sp.position.copy(at0).add(new THREE.Vector3(0.85, k * ST_K, 0));
    stAxis.add(sp);
  }
}
buildAxis();

const goalMark = new THREE.Group();
scene.add(goalMark);
const aimMark = new THREE.Mesh(new THREE.OctahedronGeometry(0.08), M.goal);
scene.add(aimMark);
let goalKey = "";
function showGoal() {
  const key = JSON.stringify([goal, $("shape").value, $("scene").value]);
  if (key === goalKey) return;
  goalKey = key;
  goalMark.clear();
  if (!goal) return;
  const gz = shape.climb ? goal[3] ?? flyZ() : groundAt(goal[0], goal[1]);
  const ring = new THREE.Mesh(new THREE.TorusGeometry(0.2, 0.025, 8, 32), M.goal);
  ring.rotation.x = Math.PI / 2;
  ring.position.y = gz + 0.02;
  goalMark.add(ring);
  if (shape.climb) {
    const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.01, 0.01, gz, 6), M.goal);
    pole.position.y = gz / 2;
    goalMark.add(pole);
  }
  if (goal[2] != null && shape.outline) {
    const arrow = new THREE.Mesh(new THREE.ConeGeometry(0.06, 0.25, 12), M.goal);
    arrow.rotation.z = -Math.PI / 2;
    const holder = new THREE.Group();
    arrow.position.x = 0.35;
    holder.add(arrow);
    holder.rotation.y = goal[2];
    holder.position.y = 0.05;
    goalMark.add(holder);
  }
  goalMark.position.copy(V(goal[0], goal[1]));
}

// A line for the person being drawn.
const dragLine = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: css("--person") }));
scene.add(dragLine);

// Where the robot has been since the restart.
const trail = { pts: [], dirty: false };
const trailLine = new THREE.Line(new THREE.BufferGeometry(), M.trail);
scene.add(trailLine);
function addTrail() {
  const v = V(robot.x, robot.y, (shape.climb || onGround() ? robot.z : 0) + 0.01);
  const last = trail.pts[trail.pts.length - 1];
  if (last && last.distanceTo(v) < 0.04) return;
  trail.pts.push(v);
  if (trail.pts.length > 1500) trail.pts.shift();
  trail.dirty = true;
}
function syncTrail() {
  if (!trail.dirty) return;
  trail.dirty = false;
  trailLine.geometry.dispose();
  trailLine.geometry = new THREE.BufferGeometry().setFromPoints(trail.pts);
}

// Rings that grow and fade: a contact, an arrival.
const effects = [];
const ringGeo = new THREE.RingGeometry(0.85, 1, 48).rotateX(-Math.PI / 2);
function ring(x, y, z, color, size) {
  const m = new THREE.Mesh(ringGeo, new THREE.MeshBasicMaterial({ color, transparent: true, depthWrite: false, side: THREE.DoubleSide }));
  m.position.copy(V(x, y, z + 0.03));
  scene.add(m);
  effects.push({ m, t0: wall(), size });
}
function stepEffects() {
  const now = wall();
  for (let k = effects.length - 1; k >= 0; k--) {
    const e = effects[k], u = (now - e.t0) / 900;
    if (u >= 1) { scene.remove(e.m); e.m.material.dispose(); effects.splice(k, 1); continue; }
    const r = 0.2 + e.size * u;
    e.m.scale.set(r, 1, r);
    e.m.material.opacity = 1 - u;
  }
}

// On the view: the clock and the counts, and a short message.
const hud = document.createElement("div");
hud.className = "hud";
hud.innerHTML = '<span class="chip" data-h="mode"></span><span class="chip" data-h="t"></span><span class="chip" data-h="contacts"></span><span class="chip bad" data-h="cuts" hidden></span><span class="chip why" data-h="why" hidden></span>';
// From the robot to whom it waits for.
const whyLine = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
  new THREE.LineDashedMaterial({ color: css("--accent") || "#2563eb", dashSize: 0.12, gapSize: 0.08 }));
whyLine.visible = false;
scene.add(whyLine);
const toastEl = document.createElement("div");
toastEl.className = "toast";
stage.append(hud, toastEl);
let toastTimer = 0;
function toast(text, kind) {
  toastEl.textContent = text;
  toastEl.className = "toast show " + (kind || "");
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => { toastEl.className = "toast"; }, 2200);
}
function syncHud() {
  syncDoor();
  const h = (k) => hud.querySelector(`[data-h="${k}"]`);
  h("mode").textContent = $("mode").value === "forecast" ? L.forecast : L.costmap;
  h("t").textContent = (stats.arrived != null ? stats.arrived : t - (stats.from || 0)).toFixed(1) + L.sec;
  h("contacts").textContent = L.contacts(stats.contacts);
  h("contacts").classList.toggle("bad", stats.contacts > 0);
  h("cuts").hidden = !stats.cuts && !stats.cutsQ && !fell;
  h("cuts").textContent = fell ? L.hole.fell : stats.cutsQ ? L.cutsLine(stats.cutsQ) : L.cuts(stats.cuts);
  // An explanation stays up at least 1 s, so as not to flicker between plans.
  const now = plan && plan.why && stats.arrived == null && t < plan.why.tb ? plan.why : null;
  if (now) { lastWhy = now; whyUntil = Math.max(now.tb, t + 1); }
  const w = stats.arrived == null && lastWhy && t < whyUntil ? lastWhy : null;
  // Else, slowing for a doorway it cannot see through.
  const slow = !w && slowed && stats.arrived == null && $("mode").value === "forecast";
  // Or leaning to see where it is going.
  const looks = !w && !slow && stats.arrived == null && eyesOpen() && Math.hypot(...lean) > 0.05;
  h("why").hidden = !w && !slow && !looks;
  if (slow) h("why").textContent = L.slow;
  if (looks) h("why").textContent = L.looks;
  stage.classList.toggle("eyes", eyesOpen());
  whyLine.visible = !!w && w.who.on !== false;
  if (w) {
    h("why").textContent = w.kind === "wait" ? L.why.wait(Math.max(0.1, w.tb - t).toFixed(1)) : L.why[w.kind];
    const p = whyLine.geometry.attributes.position;
    p.setXYZ(0, ...V(robot.x, robot.y, (onGround() || shape.climb ? robot.z : 0) + 0.3).toArray());
    p.setXYZ(1, ...V(w.who.x, w.who.y, (onGround() ? groundAt(w.who.x, w.who.y) : 0) + 1.0).toArray());
    p.needsUpdate = true;
    whyLine.computeLineDistances();
  }
  stage.classList.toggle("touching", stats.touching);
}

// Follow: a camera at eye height behind the robot that turns with it,
// to see the people as someone walking beside the robot would. Drag to
// look round; it swings back behind the robot 3 s after you let go.
let follow = false, held = false, heldUntil = 0, chaseAt = 0, wantR = 3.2, wantY = 1.0;
const _aim = new THREE.Vector3();
function setFollow(on) {
  follow = on;
  if ($("follow")) $("follow").setAttribute("aria-pressed", on);
  controls.minDistance = on ? 1.2 : 3;
  resize();
  if (!on) return;
  controls.target.copy(V(robot.x, robot.y, robot.z + 0.6));
  wantR = 3.2; wantY = 1.0;
  camera.position.copy(controls.target).add(new THREE.Vector3(-Math.cos(robot.th) * wantR, wantY, Math.sin(robot.th) * wantR));
  chaseAt = 0;
}
controls.addEventListener("start", () => { held = true; });
controls.addEventListener("end", () => {
  held = false;
  heldUntil = wall() + 3000;
  // Where you left it is where it stays, nearer or higher.
  if (follow) {
    wantR = Math.hypot(camera.position.x - controls.target.x, camera.position.z - controls.target.z);
    wantY = camera.position.y - controls.target.y;
  }
});
function chase() {
  const now = wall(), dt = chaseAt ? Math.min(0.1, (now - chaseAt) / 1000) : 0;
  chaseAt = now;
  // Carry the camera along with the robot.
  _aim.copy(V(robot.x, robot.y, robot.z + 0.6));
  camera.position.add(_aim).sub(controls.target);
  controls.target.copy(_aim);
  const ox = camera.position.x - _aim.x, oz = camera.position.z - _aim.z;
  let a = Math.atan2(oz, ox);
  if (held) return;
  let r = wantR;
  if (now > heldUntil) {
    // Swing round behind the robot, smoothly.
    const want = Math.atan2(Math.sin(robot.th), -Math.cos(robot.th));
    a += Math.atan2(Math.sin(want - a), Math.cos(want - a)) * (1 - Math.exp(-1.8 * dt));
  }
  // Stay inside the room: by a wall, come nearer but rise, keeping the
  // distance.
  const lim = (v, h) => Math.max(-h + 0.25, Math.min(h - 0.25, v));
  const cx = Math.cos(a), cz = Math.sin(a);
  for (const [c, h, o] of [[cx, W / 2, _aim.x], [cz, H / 2, _aim.z]])
    if (Math.abs(c) > 1e-6) r = Math.min(r, Math.abs((lim(o + c * r, h) - o) / c));
  // Nor through a wall inside it, at eye height: stop short of the first.
  const k = Math.min(GD - 1, Math.floor(1.4 / CELL));
  for (let d = 0.2; d < r; d += 0.05) {
    const i = Math.floor((_aim.x + cx * d + W / 2) / CELL), j = Math.floor((H / 2 - (_aim.z + cz * d)) / CELL);
    if (i >= 0 && j >= 0 && i < GW && j < GH && occ[(k * GH + j) * GW + i]) { r = d - 0.2; break; }
  }
  r = Math.max(0.3, r);
  camera.position.y = _aim.y + Math.sqrt(Math.max(0, wantR * wantR + wantY * wantY - r * r));
  camera.position.x = _aim.x + cx * r;
  camera.position.z = _aim.z + cz * r;
}

function resize() {
  const w = stage.clientWidth;
  // A phone's view is as wide as the room drawn at 3/4, no taller.
  const h = EMBED ? window.innerHeight : w < 700 ? Math.max(250, w * 0.7) : Math.max(320, Math.min(w * 0.62, window.innerHeight * 0.72));
  renderer.setSize(w, h);
  camera.aspect = w / h;
  // Keep the room's width in view on a narrow (portrait) screen.
  const across = 2 * Math.atan(Math.tan((32 * Math.PI) / 360) * 1.6);
  camera.fov = camera.aspect >= 1.6 ? 32 : Math.min(75, (2 * Math.atan(Math.tan(across / 2) / camera.aspect) * 180) / Math.PI);
  // Following, near the people: as wide as the eye takes in.
  if (follow) camera.fov = camera.aspect >= 1 ? 62 : 80;
  camera.updateProjectionMatrix();
}

const crouchScale = (z) => (crawling() ? 0.6 + 0.4 * Math.max(0, Math.min(1, (z - POSE.crouch) / (POSE.stand - POSE.crouch))) : 1);

// Scrolled out of sight, the room goes on but is not drawn.
let inView = true;
new IntersectionObserver((e) => { inView = e[e.length - 1].isIntersecting; }).observe(stage);
function draw() {
  if (mapDirty) buildWalls();
  syncPeople();
  placeObj(robotObj, robot.x, robot.y, robot.z, robot.th);
  stepDog(robotObj, robot);
  // Crouched (0.3 m) to standing (0.5 m).
  robotObj.scale.y = robotObj.userData.dog ? 1 : crouchScale(robot.z);
  if (RECORD && window.__scan) drawScan();
  else drawEyes();
  mates.forEach((m, n) => {
    const g = mateObjs[n];
    if (!g) return;
    placeObj(g, m.x, m.y, m.z, m.th);
    stepDog(g, m);
    g.traverse((o) => { if (o.userData.paint) o.material = stats.touching ? M.contact : M.mate; });
    // Its plan, a thin line on the floor.
    if (m.shown !== m.plan) {
      if (m.line) { scene.remove(m.line); m.line.geometry.dispose(); }
      m.line = m.plan && m.plan.pts.length > 1 ? new THREE.Line(new THREE.BufferGeometry().setFromPoints(m.plan.pts.map(([, x, y]) => V(x, y, 0.03))), M.mateLine) : null;
      if (m.line) scene.add(m.line);
      m.shown = m.plan;
    }
  });
  const spin = paused ? 0 : 1;
  robotObj.traverse((o) => {
    if (o.userData.paint) o.material = stats.touching ? M.contact : M.robot;
    if (o.userData.spin) o.rotation.y += o.userData.spin * 0.016 * spin;
  });
  // The goal breathes; effects grow and fade; the trail follows.
  const pulse = 1 + 0.12 * Math.sin(wall() * 0.005);
  goalMark.scale.set(pulse, 1, pulse);
  stepEffects();
  syncTrail();
  stGroup.visible = stAxis.visible = layers.st;
  // The see-through upper walls would hide the tubes: only the solid
  // 0.6 m of a wall is drawn then.
  if (glass) glass.visible = !layers.st;
  stGroup.position.y = -t * ST_K;
  costGroup.visible = layers.cost;
  ghosts.forEach((g, k) => {
    g.visible = !!plan && !layers.st;
    if (!plan) return;
    const [x, y, z, i] = at(plan, t + k + 1);
    const th = shape.outline && plan.facing ? plan.facing[i] ?? robot.th : robot.th;
    placeObj(g, x, y, z, th);
    g.scale.y = g.userData.dog ? 1 : crouchScale(z);
    g.userData.dog?.userData.walk(-1e3 * k, x, y, onGround() ? z : 0, th, treadAt, crouchScale(z));
  });
  const aim = plan && plan.aim;
  aimMark.visible = !!(aim && goal && Math.hypot(aim[0] - goal[0], aim[1] - goal[1]) > 0.3);
  if (aimMark.visible) aimMark.position.copy(V(aim[0], aim[1], (shape.climb ? robot.z : 0) + 0.5));
  aimMark.rotation.y += 0.03;
  showGoal();
  if (drag && drag.kind === "person") {
    dragLine.visible = true;
    dragLine.geometry.setFromPoints([V(drag.x0, drag.y0, 0.05), V(drag.x, drag.y, 0.05)]);
  } else if (drag && drag.kind === "hole") {
    const [x0, y0, x1, y1] = holes.between(drag.x0, drag.y0, drag.x, drag.y);
    dragLine.visible = true;
    dragLine.geometry.setFromPoints([[x0, y0], [x1, y0], [x1, y1], [x0, y1], [x0, y0]].map(([x, y]) => V(x, y, 0.05)));
  } else dragLine.visible = false;
  if (follow) chase();
  // Near the people, their forecasts would fill the view: fainter.
  M.ghost.opacity = follow ? 0.05 : 0.12;
  controls.update();
  if (inView || RECORD) renderer.render(scene, camera);
  syncHud();

  const ms = stats.msWay.length ? stats.msWay : stats.ms.slice(-20);
  $("contacts").textContent = stats.contacts;
  $("closest").textContent = isFinite(stats.closest) ? Math.max(0, stats.closest).toFixed(2) + " m" : "–";
  $("arrived").textContent = stats.arrived != null ? stats.arrived.toFixed(1) + L.sec : "–";
  $("ms").textContent = ms.length ? (ms.reduce((a, b) => a + b, 0) / ms.length).toFixed(0) + " ms" : "–";
  $("clock").textContent = t.toFixed(1) + L.sec;
  $("height").textContent = shape.climb || (onGround() && robot.z > 0.05) ? robot.z.toFixed(2) + " m" : L.floor;
}

// ---------------------------------------------------------------- loop

let last = performance.now(), busy = last;
// Paused and left alone, the picture need not be drawn 60 times a second.
for (const e of ["pointerdown", "pointermove", "wheel", "keydown", "message", "resize", "change", "click"]) addEventListener(e, () => (busy = performance.now()), { passive: true });
function frame(now) {
  // At most about 60 a second on quicker screens; 4 when paused.
  const still = paused && now - busy > 1500;
  if (!RECORD && now - last < (still ? 240 : 10)) return void requestAnimationFrame(frame);
  const dt = Math.min(0.05, (now - last) / 1000) * Number($("rate").value);
  last = now;
  if (!paused) {
    t += dt;
    stepPeople(dt);
    stepRobot(dt);
    if (!(RECORD && window.__way)) stepEyes(dt);
    score();
    if (t - lastReplan >= REPLAN_S && !pending && !driven() && !(RECORD && window.__way)) {
      lastReplan = t;
      requestPlan();
    }
  }
  draw();
  govern(now);
  if (EMBED && now - lastPost > 200) {
    lastPost = now;
    const ms = stats.msWay.length ? stats.msWay : stats.ms.slice(-20);
    post({
      ev: "stats", t, contacts: stats.contacts, touching: stats.touching,
      closest: isFinite(stats.closest) ? Math.max(0, stats.closest) : null, arrived: stats.arrived,
      ms: ms.length ? ms.reduce((a, b) => a + b, 0) / ms.length : null, status: $("status").textContent,
    });
  }
  if (!RECORD) requestAnimationFrame(frame);
}
let lastPost = 0;
if (RECORD) {
  // A random goal, as a tap on the floor would set (for measuring rounds).
  window.__random = () => randomGoal();
  const idle = () => new Promise((ok) => setTimeout(ok, 5));
  window.__rec = async (n) => {
    await finer; await lit; await floored;
    for (let i = 0; i < n; i++) {
      while (pending && !(LAG > 0 && t - askedAt < LAG)) {
        if (lagged && t - askedAt >= LAG) { const h = lagged; lagged = null; worker.onmessage(h); } else await idle();
      }
      while (sensing) await idle();
      recClock += 1 / 30;
      frame(recClock * 1000);
    }
    return { t, arrived: stats.arrived, contacts: stats.contacts, closest: stats.closest, cuts: stats.cuts + stats.cutsQ, fell: !!fell, robot: [robot.x, robot.y, robot.z], people: people.map((p) => [p.x, p.y]) };
  };
}

// Step quality down when the last 2 s ran under 28 fps. Waits 3 s after
// loading and after each step, so a scene change or a step isn't judged.
let gFrom = performance.now() + 3000, gFrames = 0;
function govern(now) {
  if (qFixed !== null || document.hidden || paused) { gFrom = now + 1000; gFrames = 0; return; }
  if (now < gFrom) return;
  gFrames++;
  if (now - gFrom < 2000) return;
  const fps = (gFrames * 1000) / (now - gFrom);
  gFrom = now; gFrames = 0;
  if (fps >= 28 || quality === QUALITY.length - 1) return;
  quality++;
  const q = QUALITY[quality];
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, q.ratio));
  if (renderer.shadowMap.enabled !== q.shadow > 0) {
    renderer.shadowMap.enabled = q.shadow > 0;
    scene.traverse((o) => { if (o.material) [].concat(o.material).forEach((m) => (m.needsUpdate = true)); });
  }
  if (q.shadow && sun.shadow.mapSize.x !== q.shadow) {
    sun.shadow.mapSize.set(q.shadow, q.shadow);
    sun.shadow.map?.dispose();
    sun.shadow.map = null;
  }
  document.documentElement.dataset.quality = quality;
  resize();
  gFrom = now + 3000;
}

// ---------------------------------------------------------------- input

const ray = new THREE.Raycaster();
const ground = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0);
function world(e) {
  const r = renderer.domElement.getBoundingClientRect();
  const ndc = new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
  ray.setFromCamera(ndc, camera);
  const hit = new THREE.Vector3();
  if (!ray.ray.intersectPlane(ground, hit)) return null;
  const x = hit.x + W / 2, y = H / 2 - hit.z;
  return x >= 0 && y >= 0 && x <= W && y <= H ? [x, y] : null;
}

const el = renderer.domElement;
el.addEventListener("contextmenu", (e) => e.preventDefault());
el.addEventListener("pointerdown", (e) => {
  if (e.button !== 0) return;
  const p = world(e);
  if (!p) return;
  const [x, y] = p;
  if (tool === "remove") {
    // The nearest person, else the wall here.
    let best = -1, bd = 0.6;
    people.forEach((q, k) => { const d = Math.hypot(q.x - x, q.y - y); if (d < bd) { bd = d; best = k; } });
    if (best >= 0) { people.splice(best, 1); post({ ev: "remove", k: best }); return; }
    const h = holes.at(x, y, 0.1);
    if (h) return void fillIn(h);
    el.setPointerCapture(e.pointerId);
    drag = { kind: "wall", x0: x, y0: y, x, y, erase: true };
    paint(x, y, true);
    return;
  }
  if (tool === "person" && e.shiftKey) {
    // Shift-click: remove the nearest person.
    let best = -1, bd = 0.6;
    people.forEach((q, k) => { const d = Math.hypot(q.x - x, q.y - y); if (d < bd) { bd = d; best = k; } });
    if (best >= 0) { people.splice(best, 1); post({ ev: "remove", k: best }); }
    return;
  }
  el.setPointerCapture(e.pointerId);
  drag = { kind: tool, x0: x, y0: y, x, y, erase: e.shiftKey };
  if (tool === "wall") paint(x, y, drag.erase);
});
el.addEventListener("pointermove", (e) => {
  if (!drag) return;
  const p = world(e);
  if (!p) return;
  [drag.x, drag.y] = p;
  if (drag.kind === "wall") paint(drag.x, drag.y, drag.erase);
});
el.addEventListener("pointerup", () => {
  if (!drag) return;
  const { kind, x0, y0, x, y } = drag;
  const far = Math.hypot(x - x0, y - y0) > 0.2;
  if (kind === "goal") {
    setGoal([x0, y0, far ? Math.atan2(y - y0, x - x0) : null, shape.climb ? flyZ() : undefined]);
    post({ ev: "goal", goal });
  } else if (kind === "person" && far) {
    const args = [x0, y0, x, y, Number($("pspeed").value), 0];
    people.push(person(...args));
    post({ ev: "person", args });
  } else if (kind === "robot") {
    start = [x0, y0, far ? Math.atan2(y - y0, x - x0) : 0];
    reset();
  } else if (kind === "wall") sendMap();
  else if (kind === "hole") dig(holes.between(x0, y0, x, y));
  drag = null;
});

// ---------------------------------------------------------------- game

// Stars for a run: three with no contact and 0.3 m to spare, two with no
// contact, one with one or two.
function stars(contacts, closest) {
  return contacts === 0 ? (closest >= 0.3 ? 3 : 2) : contacts <= 2 ? 1 : 0;
}
const store = {
  get(k) { try { return JSON.parse(localStorage.getItem(k)); } catch { return null; } },
  set(k, v) { try { localStorage.setItem(k, JSON.stringify(v)); } catch { /* private window */ } },
};
const runs = [];
let nextGoalTimer = 0;
function arrived() {
  const closest = isFinite(stats.closest) ? Math.max(0, stats.closest) : null;
  const n = stars(stats.contacts, closest ?? 9);
  ring(goal[0], goal[1], shape.climb ? robot.z : 0, css("--goal"), 1.4);
  toast(L.reached(stats.arrived.toFixed(1), stats.contacts, "★".repeat(n) + "☆".repeat(3 - n)), n === 3 ? "good" : n === 0 ? "bad" : "");
  post({ ev: "arrived", time: stats.arrived, contacts: stats.contacts, closest });
  if (EMBED) return;
  const run = { scene: $("scene").value, mode: $("mode").value, time: stats.arrived, contacts: stats.contacts, closest, stars: n, people: people.filter((q) => q.on !== false).length };
  runs.unshift(run);
  const key = `nav-best-${run.scene}-${run.mode}`;
  const best = store.get(key);
  if (!best || run.stars > best.stars || (run.stars === best.stars && run.time < best.time)) {
    store.set(key, run);
    run.best = true;
  }
  showRuns();
  if ($("auto") && $("auto").checked) {
    clearTimeout(nextGoalTimer);
    nextGoalTimer = setTimeout(() => randomGoal(), 1200);
  }
}
function showRuns() {
  const body = $("runs");
  if (!body) return;
  body.textContent = "";
  for (const r of runs.slice(0, 12)) {
    const tr = document.createElement("tr");
    const cells = [
      SCENES[r.scene].label, r.mode === "forecast" ? L.forecast : L.costmap, String(r.people),
      r.time.toFixed(1) + L.sec, String(r.contacts), r.closest == null ? "–" : r.closest.toFixed(2) + " m",
      "★".repeat(r.stars) + "☆".repeat(3 - r.stars) + (r.best ? L.best : ""),
    ];
    for (const c of cells) { const td = document.createElement("td"); td.textContent = c; tr.appendChild(td); }
    body.appendChild(tr);
  }
  const done = runs.length, clean = runs.filter((r) => r.contacts === 0).length;
  $("tally").textContent = done ? L.tally(done, clean) : "";
}
// A goal somewhere free, well away from the robot.
function randomGoal() {
  const z = shape.climb ? flyZ() : shape.z;
  const k = Math.min(GD - 1, Math.floor(z / CELL));
  const room = Math.ceil((shape.radius + 0.15) / CELL);
  const free = (x, y) => {
    const i0 = Math.round(x / CELL), j0 = Math.round(y / CELL);
    for (let j = j0 - room; j <= j0 + room; j++)
      for (let i = i0 - room; i <= i0 + room; i++)
        if (i < 0 || j < 0 || i >= GW || j >= GH || occ[(k * GH + j) * GW + i]) return false;
    return true;
  };
  let best = null;
  for (let n = 0; n < 300; n++) {
    const x = 0.6 + Math.random() * (W - 1.2), y = 0.6 + Math.random() * (H - 1.2);
    if (!free(x, y)) continue;
    const d = Math.hypot(x - robot.x, y - robot.y);
    if (!best || d > best[2]) best = [x, y, d];
    if (d > 6) break;
  }
  if (!best) return;
  setGoal([best[0], best[1], null, shape.climb ? flyZ() : undefined]);
  post({ ev: "goal", goal });
}

function setGoal(g) {
  goal = g; meet = null;
  own?.show();
  stats.arrived = null; stats.contacts = 0; stats.closest = Infinity; stats.msWay = []; stats.from = t;
  plan = nextPlan = null; lastReplan = -1; planId++; pending = false; lagged = null;
  showPlan();
}

function paint(x, y, erase) {
  // Erasing into furniture: it is blocks from then on.
  if (erase) props = props.filter(([, x0, y0, x1, y1]) => x < x0 - 0.15 || x > x1 + 0.15 || y < y0 - 0.15 || y > y1 + 0.15);
  const z1 = erase ? TOP : Number($("wallh").value);
  box(x - 0.15, y - 0.15, x + 0.15, y + 0.15, z1, erase ? 0 : 1);
}

function pickTool(name) {
  tool = name;
  document.querySelectorAll("[data-tool]").forEach((o) => o.setAttribute("aria-pressed", o.dataset.tool === name));
}
document.querySelectorAll("[data-tool]").forEach((b) => b.addEventListener("click", () => pickTool(b.dataset.tool)));
$("scene").addEventListener("change", () => loadScene($("scene").value));
document.querySelectorAll("[data-pick]").forEach((b) => b.addEventListener("click", () => loadScene(b.dataset.pick)));
$("shape").addEventListener("change", () => { leaveOwn(); if (posture) sendMap(); reset(); });
$("mode").addEventListener("change", () => { leaveOwn(); reset(); });
$("react").addEventListener("change", reset);
$("eyes").addEventListener("change", () => { eyesWish = $("eyes").value; reset(); });
$("knows").addEventListener("change", () => { knowsWish = $("knows").checked; reset(); });
$("fly").addEventListener("change", () => { if (goal && shape.climb) goal[3] = flyZ(); if (shape.climb) reset(); });
$("reset").addEventListener("click", () => (driven() ? startOwn("drive") : reset()));
if ($("random")) $("random").addEventListener("click", randomGoal);
$("pause").addEventListener("click", () => {
  paused = !paused;
  $("pause").textContent = paused ? L.play : L.pause;
});
for (const v of ["top", "angle"])
  $(v).addEventListener("click", () => { setFollow(false); camera.position.set(...VIEWS[v][0]); controls.target.set(...VIEWS[v][1]); });
if ($("follow")) $("follow").addEventListener("click", () => setFollow(!follow));
window.addEventListener("resize", resize);
window.matchMedia("(prefers-color-scheme: dark)").addEventListener("change", () => {
  if (fan) { scene.remove(fan); fan = fanOf = null; }
  paletteMaterials(); layerMaterials(); setFloor(floorKind); mapDirty = true; goalKey = ""; buildRobot();
  peopleGroup.clear(); buildSeen(); buildAxis(); trailLine.material = M.trail; waitSprite = null;
});

// From compare.html: the same scene, goal, people and view in both.
let syncing = false;
controls.addEventListener("change", () => {
  // Following, each side keeps its own camera behind its own robot.
  if (!syncing && !follow) post({ ev: "camera", pos: camera.position.toArray(), target: controls.target.toArray() });
});
window.addEventListener("message", (e) => {
  if (!EMBED || e.source !== window.parent || e.origin !== location.origin) return;
  const m = e.data || {};
  if (m.cmd === "scene") {
    $("scene").value = m.name;
    loadScene(m.name);
    if (m.react != null) { $("react").value = String(m.react); reset(); }
  } else if (m.cmd === "reset") reset();
  else if (m.cmd === "pause") paused = !!m.value;
  else if (m.cmd === "react") { $("react").value = String(m.value); reset(); }
  else if (m.cmd === "mode") { $("mode").value = m.value; knowsWish = m.knows ?? null; if (m.eyes) eyesWish = m.eyes; reset(); }
  else if (m.cmd === "layers") { $("st").checked = !!m.st; $("cost").checked = !!m.cost; }
  else if (m.cmd === "tool") tool = m.value;
  else if (m.cmd === "goal") setGoal(m.goal);
  else if (m.cmd === "pickgoal") randomGoal();
  else if (m.cmd === "follow") setFollow(!!m.value);
  else if (m.cmd === "person") people.push(person(...m.args));
  else if (m.cmd === "remove") people.splice(m.k, 1);
  else if (m.cmd === "camera") {
    syncing = true;
    camera.position.fromArray(m.pos);
    controls.target.fromArray(m.target);
    controls.update();
    syncing = false;
  }
});

for (const [k, s] of Object.entries(SCENES)) {
  const o = document.createElement("option");
  o.value = k; o.textContent = s.label;
  $("scene").appendChild(o);
}
if (Q.get("mode")) $("mode").value = Q.get("mode");
eyesWish = ["told", "laser", "look", "dome", "chin", "mid"].includes(Q.get("eyes")) ? Q.get("eyes") : EMBED || RECORD ? "told" : "look";
if (Q.get("st") === "1") $("st").checked = true;
if (Q.get("cost") === "1") $("cost").checked = true;
if (Q.has("aside")) knowsWish = Q.get("aside") !== "0";
// On a phone the second row of settings starts folded away.
if ($("more") && window.innerWidth < 700) $("more").open = false;
resize();
await Promise.all(
  ["thor", "crowdbot"].map((k) =>
    fetch(`${k}.json`)
      .then((r) => r.json())
      .then((d) => { REC[k] = d; })
      // Without its recording, a scene is an empty room.
      .catch(() => {}),
  ),
);
loadScene(SCENES[Q.get("scene")] ? Q.get("scene") : "loft");
if (Q.get("view") === "follow") setFollow(true);
// ?scene=loft&own: straight to making its map.
if (Q.has("own") && !EMBED && terrain) await startOwn("drive");
// ?scene=loft&hole: with one in its way as soon as it knows its way.
if (Q.has("hole") && !EMBED && terrain) {
  const soon = setInterval(() => { if (plan && !RECORD) { clearInterval(soon); digAhead.click(); } }, 100);
}
if (RECORD) { last = 0; draw(); } else requestAnimationFrame(frame);
post({ ev: "ready" });
// For tests: the state, read-only.
window.demo = {
  get people() { return people; }, get robot() { return robot; }, get goal() { return goal; }, get stats() { return stats; },
  get eyes() { return { open: eyesOpen(), tracks, lean, scan }; },
  occ: () => occ,
  holes, dig, tell() { if (eyeWorker && eyesOpen()) sendTops(true); },
  // So far on along its plan (m).
  way(far) {
    for (let k = 1, gone = 0; plan && k < plan.pts.length; k++) {
      gone += Math.hypot(plan.pts[k][1] - plan.pts[k - 1][1], plan.pts[k][2] - plan.pts[k - 1][2]);
      if (gone >= far) return plan.pts[k].slice(1, 3);
    }
    return null;
  },
  own: startOwn, get mine() { return own; },
  // Where the floor point (x, y) is on the screen.
  screen(x, y) {
    const v = V(x, y).project(camera), r = renderer.domElement.getBoundingClientRect();
    return [r.left + ((v.x + 1) / 2) * r.width, r.top + ((1 - v.y) / 2) * r.height];
  },
};
