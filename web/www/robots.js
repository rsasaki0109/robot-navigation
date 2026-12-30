// The demo's Go2: Unitree's own meshes (BSD-3-Clause, robots/LICENSE.unitree),
// thinned by web/tools/go2.py. Its legs step where the sim moves it: a trot,
// each foot planted on the ground, stairs included, until it swings.
import * as THREE from "three";

let links = null; // { base: { paint, light, dark }, hip: ..., ... }
const light = new THREE.MeshStandardMaterial({ color: "#c9ced6", metalness: 0.35, roughness: 0.42 });
const dark = new THREE.MeshStandardMaterial({ color: "#15181d", metalness: 0.2, roughness: 0.5 });

export async function loadGo2(url = "robots/go2.bin") {
  const r = await fetch(url);
  if (!r.ok) throw new Error(r.status);
  const b = await new Response(r.body.pipeThrough(new DecompressionStream("gzip"))).arrayBuffer();
  const n = new DataView(b).getUint32(0, true), head = JSON.parse(new TextDecoder().decode(new Uint8Array(b, 4, n)));
  const all = {};
  let o = 4 + n;
  for (const { link, with: what, v, i } of head) {
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.BufferAttribute(new Float32Array(new Int16Array(b, o, v * 3)).map((x) => x / 50000), 3)); o += v * 6;
    g.setAttribute("normal", new THREE.BufferAttribute(new Int8Array(b, o, v * 3), 3, true)); o += v * 3 + (v % 2);
    g.setIndex(new THREE.BufferAttribute(new Uint16Array(b, o, i), 1)); o += i * 2;
    (all[link] ??= {})[what] = g;
  }
  links = all;
}
export const go2Ready = () => !!links;

const SIZE = 0.86; // so that its 0.70 m fit the 0.3 m radius the demo plans with
const HIP = { x: 0.1934, z: 0.0465, out: 0.0955, leg: 0.213 };
const STAND = 0.31, FOOT = 0.022, STEP = 0.46, DUTY = 0.58, LIFT = 0.075; // m, m, s a cycle, share on the ground, m
const inv = new THREE.Matrix4(), p = new THREE.Vector3();

/// `paint`: the shell's material. `o.userData.walk(sim, x, y, z, th, height)`
/// moves the legs for the pose it is now drawn at; `height(x, y)` is the
/// ground's, `stand` how high it holds itself (1: normal).
export function makeGo2(paint) {
  const g = new THREE.Group(), trunk = new THREE.Group();
  g.scale.setScalar(SIZE);
  trunk.name = "trunk";
  g.add(trunk);
  const of = { paint, light, dark };
  const put = (parent, link) => {
    for (const [what, geo] of Object.entries(links[link])) parent.add(new THREE.Mesh(geo, of[what]));
  };
  const tilt = new THREE.Group(); // with the slope; `trunk` leans on its own
  g.remove(trunk);
  tilt.add(trunk);
  g.add(tilt);
  put(trunk, "base");
  const legs = [[1, -1], [1, 1], [-1, -1], [-1, 1]].map(([front, side], n) => {
    const hip = new THREE.Group(), shell = new THREE.Group(), thigh = new THREE.Group(), calf = new THREE.Group(), foot = new THREE.Group();
    hip.position.set(front * HIP.x, 0, side * HIP.z);
    put(shell, "hip");
    shell.rotation.set(side > 0 ? Math.PI : 0, front < 0 ? Math.PI : 0, 0);
    thigh.position.z = side * HIP.out;
    put(thigh, side > 0 ? "thigh_mirror" : "thigh");
    calf.position.y = -HIP.leg;
    put(calf, side > 0 ? "calf_mirror" : "calf");
    foot.position.y = -HIP.leg;
    put(foot, "foot");
    calf.add(foot); thigh.add(calf); hip.add(shell, thigh); trunk.add(hip);
    // At rest a little behind the hip and out to the thigh.
    return { front, side, hip, thigh, calf, rest: [front * HIP.x - 0.012, side * (HIP.z + HIP.out)], phase: n === 0 || n === 3 ? 0 : 0.5, at: null, from: null };
  });

  // Hip, thigh and calf so that the foot is at (x, y, z) from the hip.
  function bend(l, x, y, z) {
    const L = l.side * HIP.out, d = Math.sqrt(Math.max(0.0025, y * y + z * z - L * L));
    l.hip.rotation.x = Math.atan2(z, -y) * -1 + Math.atan2(L, d);
    const r = Math.min(2 * HIP.leg * 0.995, Math.hypot(x, d)), half = Math.acos(r / (2 * HIP.leg));
    l.thigh.rotation.z = Math.atan2(x, d) - half;
    l.calf.rotation.z = 2 * half;
  }

  let last = null, cycle = 0, up = STAND, pitch = 0, roll = 0, vx = 0, vy = 0, w = 0;
  g.userData.walk = (sim, x, y, z, th, height, stand = 1) => {
    const c = Math.cos(th), s = Math.sin(th);
    const world = ([fx, fz]) => [x + SIZE * (fx * c + fz * s), y + SIZE * (fx * s - fz * c)];
    let dt = last ? sim - last[0] : 0;
    const moved = last ? Math.hypot(x - last[1], y - last[2]) : 9;
    if (dt < 0 || dt > 0.5 || moved > 0.5) { dt = 0; last = null; }
    if (last && dt === 0) return; // paused
    if (last) {
      const k = Math.min(1, dt / 0.08), dth = Math.atan2(Math.sin(th - last[3]), Math.cos(th - last[3]));
      vx += ((x - last[1]) / dt - vx) * k; vy += ((y - last[2]) / dt - vy) * k; w += (dth / dt - w) * k;
    } else {
      vx = vy = w = 0;
      for (const l of legs) { const [fx, fy] = world(l.rest); l.at = [fx, fy, height(fx, fy)]; l.from = null; }
    }
    last = [sim, x, y, th];
    const pace = Math.hypot(vx, vy) + 0.2 * Math.abs(w);
    // Standing: it still sets down a foot that is out of its place.
    const astray = legs.some((l) => { const [fx, fy] = world(l.rest); return Math.hypot(fx - l.at[0], fy - l.at[1]) > 0.03; });
    if (pace > 0.05 || astray || legs.some((l) => l.from)) cycle += dt / STEP;
    for (const l of legs) {
      const u = (cycle + l.phase) % 1, [nx, ny] = world(l.rest);
      if (u < DUTY) { if (l.from) { l.from = null; l.at[2] = height(l.at[0], l.at[1]); } continue; }
      l.from ??= [...l.at];
      // To where it will be right under the hip half way through its stance.
      const q = (u - DUTY) / (1 - DUTY), ahead = (1 - u + DUTY / 2) * STEP;
      const rx = nx - x, ry = ny - y;
      const tx = nx + (vx - w * ry) * ahead, ty = ny + (vy + w * rx) * ahead;
      const e = q * q * (3 - 2 * q), h0 = l.from[2], h1 = height(tx, ty);
      l.at[0] = l.from[0] + (tx - l.from[0]) * e;
      l.at[1] = l.from[1] + (ty - l.from[1]) * e;
      const over = Math.max(h0, h1, height(l.at[0], l.at[1])) - (h0 + (h1 - h0) * e);
      l.at[2] = h0 + (h1 - h0) * e + (LIFT * SIZE + over) * Math.sin(Math.PI * q);
    }
    // The body over its feet, tilted as they stand.
    const ground = (f) => { const b = legs.filter(f).map((l) => { const [fx, fy] = world(l.rest); return height(fx, fy); }); return (b[0] + b[1]) / 2; };
    const front = ground((l) => l.front > 0), rear = ground((l) => l.front < 0), left = ground((l) => l.side < 0), right = ground((l) => l.side > 0);
    const k = dt ? 1 - Math.exp(-dt / 0.12) : 1;
    pitch += (Math.atan2(front - rear, 2 * HIP.x * SIZE) * 0.9 - pitch) * k;
    roll += (Math.atan2(left - right, 2 * (HIP.z + HIP.out) * SIZE) * 0.6 - roll) * k;
    const bob = 0.004 * Math.min(1, pace) * Math.sin(4 * Math.PI * cycle);
    up += (((front + rear) / 2 - z) / SIZE + STAND * stand + bob - up) * k;
    tilt.position.y = up;
    tilt.rotation.set(roll, 0, pitch);
    // Feet into the trunk's own frame.
    g.position.set(0, 0, 0); g.rotation.set(0, 0, 0);
    tilt.updateMatrix(); trunk.updateMatrix();
    inv.multiplyMatrices(tilt.matrix, trunk.matrix).invert();
    for (const l of legs) {
      const dx = (l.at[0] - x) / SIZE, dy = (l.at[1] - y) / SIZE;
      p.set(dx * c + dy * s, (l.at[2] - z) / SIZE + FOOT, dx * s - dy * c).applyMatrix4(inv);
      bend(l, p.x - l.hip.position.x, p.y, p.z - l.hip.position.z);
    }
  };
  // Standing on flat ground, until it is walked.
  g.userData.walk(0, 0, 0, 0, 0, () => 0);
  last = null;
  g.traverse((o) => { if (o.isMesh) o.castShadow = o.receiveShadow = true; });
  return g;
}
