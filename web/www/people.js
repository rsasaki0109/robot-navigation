// The demo's people: MakeHuman's CC0 bodies, dressed, one skinned mesh each
// (built by web/tools/people.py). They load after the page is up; until then
// models.js draws its own. Each faces +x; the sim's heading turns it.
import * as THREE from "three";
import { makeParcel, makeWheelchair } from "./models.js";

const LODS = [350, 140]; // pixels tall: above, all triangles; above, some
const LEG = 0.42, HIP = 0.91; // thigh and shin (m), as built
let kinds = null, folder = "people/"; // who there is: { child, scale, joints, ... }, with geometry and material once fetched

const unzip = (r) => (r.ok ? new Response(r.body.pipeThrough(new DecompressionStream("gzip"))).arrayBuffer() : Promise.reject(new Error(r.status)));
// Reads what people_pack.mjs wrote: numbers as steps from the one before.
function reader(buffer) {
  const b = new Uint8Array(buffer);
  let o = 0;
  const step = (z) => (z & 1 ? -(z + 1) / 2 : z / 2);
  return {
    // `n` of `size` numbers each, one column after another, into `out` from `at`.
    columns(out, at, n, size) {
      const N = n * size, wide = out.BYTES_PER_ELEMENT === 2;
      for (let i = 0, x = 0; i < N; i++) {
        x += step(wide ? b[o + i] | (b[o + N + i] << 8) : b[o + i]);
        out[(at + (i % n)) * size + Math.floor(i / n)] = x;
      }
      o += wide ? 2 * N : N;
    },
    triangles(n) {
      const out = new Uint16Array(n);
      for (let i = 0; i < n; i++) out[i] = step(b[o + i] | (b[o + n + i] << 8)) + (i % 3 ? out[i - 1] : i ? out[i - 3] : 0);
      o += 2 * n;
      return out;
    },
  };
}
const COLUMNS = [["position", Int16Array, 3], ["uv", Uint16Array, 2], ["normal", Int8Array, 3], ["skinIndex", Uint8Array, 4], ["skinWeight", Uint8Array, 4]];
// `lods`: where the triangles for close by, some way off and far off start,
// and how many; the first two alike until those for close by are here.
function build(k, raw, v, parts, lods) {
  const g = new THREE.BufferGeometry();
  for (const [name, , size] of COLUMNS) {
    const a = raw[name].subarray(0, v * size);
    g.setAttribute(name, name === "position" ? new THREE.BufferAttribute(Float32Array.from(a, (x) => x / 16000), 3) : new THREE.BufferAttribute(a, size, name !== "skinIndex"));
  }
  const index = new Uint16Array(parts.reduce((n, p) => n + p.length, 0));
  let o = 0;
  for (const p of parts) { index.set(p, o); o += p.length; }
  g.setIndex(new THREE.BufferAttribute(index, 1));
  g.userData.lods = lods;
  k.geometry = g;
}
async function fetchOne(k) {
  const [b, picture] = await Promise.all([fetch(`${folder}${k.n}a.bin`).then(unzip), new THREE.TextureLoader().loadAsync(`${folder}${k.n}.webp`)]);
  const read = reader(b), raw = {}, [, some, far] = k.i;
  for (const [name, Type, size] of COLUMNS) read.columns((raw[name] = new Type((k.v + k.more) * size)), 0, k.v, size);
  const parts = [read.triangles(some), read.triangles(far)];
  build(k, raw, k.v, parts, [[0, some], [0, some], [some, far]]);
  k.fine = async () => {
    const read = reader(await fetch(`${folder}${k.n}b.bin`).then(unzip)), i = k.i[0];
    for (const [name, , size] of COLUMNS) read.columns(raw[name], k.v, k.more, size);
    build(k, raw, k.v + k.more, [read.triangles(i), ...parts], [[0, i], [i, some], [i + some, far]]);
  };
  picture.colorSpace = THREE.SRGBColorSpace;
  picture.flipY = false;
  picture.anisotropy = 4;
  k.material = new THREE.MeshStandardMaterial({ map: picture, alphaTest: 0.5, side: THREE.DoubleSide, roughness: 0.82 });
}
const failed = (e) => console.warn("people:", e);
const get = (k) => (k.coming ??= fetchOne(k));
// All of someone, once they are first seen close by.
const getFine = (k) => (k.finer ??= get(k).then(() => k.fine()));

/// Who there is. Each is fetched when first wanted; `all`: everyone, now.
export async function loadPeople(all = false) {
  const list = await fetch(`${folder}people.json`).then((r) => (r.ok ? r.json() : Promise.reject(new Error(r.status))));
  kinds = list.people.map((k, n) => ({ ...k, n, names: list.joints }));
  if (all) await Promise.all(kinds.map(getFine));
}
/// Fetches what everyone needs some way off.
export function warmPeople() { kinds?.forEach((k) => get(k).catch(failed)); }
function kindOf(n, kind) {
  const pool = kinds.filter((k) => k.child === (kind === "child"));
  return pool[n % pool.length];
}
/// Whether `makeBody(n, kind)` can be called; asks for what it needs.
export function bodyReady(n, kind = "") {
  if (!kinds) return false;
  const k = kindOf(n, kind);
  if (!k.coming) get(k).catch(failed);
  return !!k.material;
}

const X = new THREE.Vector3(1, 0, 0), DOWN = new THREE.Vector3(0, -1, 0);
const v1 = new THREE.Vector3(), v2 = new THREE.Vector3(), v3 = new THREE.Vector3(), v4 = new THREE.Vector3();
const q1 = new THREE.Quaternion(), q2 = new THREE.Quaternion(), e1 = new THREE.Euler();

const dark = new THREE.MeshStandardMaterial({ color: "#1b2129", roughness: 0.35 });
const glow = new THREE.MeshStandardMaterial({ color: "#9fc6ff", emissive: "#7fb0ff", emissiveIntensity: 0.5, roughness: 0.3 });
const phoneGeo = new THREE.BoxGeometry(0.075, 0.15, 0.009), screenGeo = new THREE.PlaneGeometry(0.067, 0.138);

/// Person `n`. `kind`: "chair" sits in a wheelchair, "load" carries a wide
/// box, "child" is a child.
export function makeBody(n, kind = "") {
  const k = kindOf(n, kind);
  const g = new THREE.Group();
  // Heights: the body's own, and a little either way.
  const size = k.scale * (0.97 + 0.01 * ((7 * n) % 7));
  g.scale.setScalar(size);
  const at = Object.fromEntries(Object.entries(k.joints).map(([j, p]) => [j, new THREE.Vector3(...p)]));
  const body = new THREE.Bone();
  body.position.set(0, HIP, 0);
  const bones = {};
  const parent = (j) => (j === "pelvis" || j === "chest" || j.startsWith("hip") ? null
    : j === "head" || j.startsWith("arm") ? "chest" : { elbow: "arm", hand: "elbow", knee: "hip", foot: "knee" }[j.slice(0, -1)] + j.slice(-1));
  for (const j of k.names) {
    const b = (bones[j] = new THREE.Bone()), up = parent(j);
    b.position.copy(at[j]).sub(up ? at[up] : new THREE.Vector3(0, HIP, 0));
    (up ? bones[up] : body).add(b);
  }
  const mesh = new THREE.SkinnedMesh(k.geometry, k.material);
  mesh.castShadow = mesh.receiveShadow = true;
  // Whatever it holds or does, it is in here; out of view, it is not drawn.
  mesh.boundingSphere = new THREE.Sphere(new THREE.Vector3(0, 0.9, 0), 1.3);
  // As many triangles as its size on the screen needs: at most about a pixel
  // off. Its shadow needs the fewest.
  mesh.onBeforeRender = (renderer, _, camera) => {
    const tall = (renderer.domElement.height * camera.projectionMatrix.elements[5] * 0.85 * size) / Math.max(0.1, v1.setFromMatrixPosition(mesh.matrixWorld).distanceTo(v2.setFromMatrixPosition(camera.matrixWorld)));
    if (tall > LODS[0] && !k.finer) getFine(k).catch(failed);
    mesh.geometry.setDrawRange(...mesh.geometry.userData.lods[tall > LODS[0] ? 0 : tall > LODS[1] ? 1 : 2]);
    mesh.geometry = k.geometry; // from the next frame on
  };
  mesh.onBeforeShadow = () => mesh.geometry.setDrawRange(...mesh.geometry.userData.lods[2]);
  g.add(body, mesh);
  g.updateMatrixWorld(true);
  mesh.bind(new THREE.Skeleton(k.names.map((j) => bones[j])));
  const { pelvis, chest, head } = bones;
  const limbs = [-1, 1].map((side) => {
    const s = side < 0 ? "L" : "R";
    const [arm, elbow, hand, hip, knee, foot] = ["arm", "elbow", "hand", "hip", "knee", "foot"].map((j) => bones[j + s]);
    return { side, arm, elbow, hand, hip, knee, foot, upper: at["elbow" + s].distanceTo(at["arm" + s]), fore: at["hand" + s].distanceTo(at["elbow" + s]), shoulder: arm.position.clone(), wide: Math.abs(at["hip" + s].z) };
  });
  const [left, right] = limbs;
  const phone = new THREE.Mesh(phoneGeo, dark), screen = new THREE.Mesh(screenGeo, glow);
  screen.position.z = 0.005;
  phone.add(screen);
  phone.position.set(0.035, -0.10, -0.02);
  phone.rotation.set(0, -Math.PI / 2, 0);
  phone.visible = false;
  right.hand.add(phone);

  const weight = n % 2 ? 1 : -1;
  const user = g.userData;
  user.pose = (phase, amount) => {
    const c = Math.cos(phase), s = Math.sin(phase), rest = 1 - amount;
    const twist = 0.075 * c * amount + 0.035 * weight * rest;
    const sway = 0.012 * s * amount + 0.018 * weight * rest;
    // The support ankle travels nearly linearly through mid-stance; the
    // pelvis is as high as that leg reaches.
    const stride = amount * c * (0.226 + 0.004 * s * s);
    const supportX = stride - 0.073 * 0.075 * c * amount;
    const loading = Math.max(0, c * s) * Math.abs(c) ** 3;
    const length = 2 * LEG * Math.cos(0.045 + 0.15 * amount * loading);
    const heel = 0.065 * amount * c ** 8;
    const height = 0.08 * Math.cos(heel) + 0.082 * Math.sin(heel);
    body.position.set(-0.024, height + Math.sqrt(length * length - supportX * supportX), sway);
    pelvis.rotation.set(0, twist, 0);
    chest.rotation.set(0, -twist, -0.055 * amount);
    head.quaternion.copy(chest.quaternion).invert();
    phone.visible = false;
    for (const { side, arm, elbow, hand, hip, knee, foot, wide } of limbs) {
      const reach = side * c, swing = Math.max(0, -side * s), drive = -reach * amount;
      elbow.rotation.set(0, 0, 0.16 + 0.24 * amount + 0.14 * drive);
      hand.rotation.set(0, side * 0.25, 0.06);
      arm.rotation.set(side * 0.03 * drive * drive - side * 0.03, 0, -0.05 * rest - 0.16 * amount + 0.36 * drive);
      hip.position.set(0.073 * side * twist, 0, side * (wide - 0.02 * amount) - sway);
      // Let the heel trail the knee through the first half of swing.
      const trail = amount * swing * swing;
      const dx = side * supportX - 0.104 * trail * (1 + 0.45 * reach);
      const roll = (reach > 0 ? heel : -(0.082 / 0.13) * heel) - 0.45 * trail * (1 - reach);
      const sin = Math.sin(roll);
      const ankle = 0.07 * Math.cos(roll) - 0.024 * sin + 0.106 * Math.abs(sin);
      const dy = body.position.y - ankle - 0.052 * amount * trail;
      const half = Math.acos(Math.min(1, Math.hypot(dx, dy) / (2 * LEG)));
      const angle = Math.atan2(dx, dy);
      hip.rotation.set(0, 0, angle + half);
      knee.rotation.set(0, 0, -2 * half);
      foot.rotation.set(0, 0, roll - angle + half);
    }
  };

  // Puts a hand at `to` (in the chest's frame, from the shoulder's middle),
  // the elbow towards `out`, the palm turned by `turn`; `w` of the way there.
  function reachFor(l, to, out, turn, w) {
    if (w <= 0) return;
    const d = v1.copy(to).sub(l.shoulder), far = Math.min(d.length(), 0.985 * (l.upper + l.fore));
    d.normalize();
    const a = Math.acos(THREE.MathUtils.clamp((l.upper ** 2 + far ** 2 - l.fore ** 2) / (2 * l.upper * far), -1, 1));
    const pole = v2.copy(out).addScaledVector(d, -out.dot(d)).normalize();
    const e = v3.copy(d).multiplyScalar(Math.cos(a)).addScaledVector(pole, Math.sin(a)); // to the elbow
    const f = v4.copy(d).multiplyScalar(far).addScaledVector(e, -l.upper).normalize(); // on to the hand
    // The upper arm along e, its front to where the forearm goes.
    const bend = f.clone().addScaledVector(e, -f.dot(e)).normalize();
    const y = e.clone().negate(), z = new THREE.Vector3().crossVectors(bend, y);
    const m = new THREE.Matrix4().makeBasis(bend, y, z);
    q1.setFromRotationMatrix(m);
    q2.setFromEuler(e1.set(0, 0, Math.acos(THREE.MathUtils.clamp(e.dot(f), -1, 1))));
    l.arm.quaternion.slerp(q1, w);
    l.elbow.quaternion.slerp(q2, w);
    q1.setFromAxisAngle(DOWN, turn);
    l.hand.quaternion.slerp(q1, w);
  }
  const target = new THREE.Vector3(), pole = new THREE.Vector3();
  const S = right.shoulder.y, Z = right.shoulder.z, F = n % 3 * 0.01;
  let nod = 0;
  user.gesture = (what, w, now) => {
    nod = 0;
    if (!w || !what) return;
    w = w * w * (3 - 2 * w);
    if (what === 1) { // reading a phone
      reachFor(right, target.set(0.30, S - 0.17 + F, 0.07), pole.set(-0.2, -1, 0.5), 1.2, w);
      phone.visible = w > 0.5;
      nod = -0.38 * w;
      head.rotateZ(nod);
    } else if (what === 2) { // arms crossed
      reachFor(left, target.set(0.20, S - 0.21, 0.10), pole.set(0.1, -1, -0.7), -0.3, w);
      reachFor(right, target.set(0.235, S - 0.185, -0.10), pole.set(0.1, -1, 0.7), 0.3, w);
    } else if (what === 3) { // hands in the pockets
      for (const l of limbs) reachFor(l, target.set(0.07, S - 0.475, l.side * (l.wide + 0.055)), pole.set(-0.8, 0, l.side), l.side * 1.2, w);
    } else if (what === 4) { // waving the robot through
      const s = Math.sin(4.4 * now);
      reachFor(right, target.set(0.20, S + 0.12, Z + 0.17 + 0.07 * s), pole.set(-0.1, -1, 0.6), -1.4, w);
    }
  };

  user.look = (yaw, pitch) => {
    if (!yaw && !pitch) return;
    yaw = THREE.MathUtils.clamp(yaw, -1.4, 1.4);
    pitch = pitch ? THREE.MathUtils.clamp(pitch, -0.5, 0.5) : nod;
    chest.rotation.y += yaw - THREE.MathUtils.clamp(yaw, -0.9, 0.9);
    q1.setFromEuler(e1.set(0, yaw, pitch, "YXZ"));
    head.quaternion.copy(chest.quaternion).invert().multiply(q1);
  };

  if (kind === "child") {
    const walk = user.pose;
    user.pose = (phase, amount) => walk(phase * 1.4, amount);
    user.gesture = null;
  }
  if (kind === "load") {
    const walk = user.pose, box = makeParcel();
    box.scale.setScalar(1 / size);
    box.position.x = 0.27 / size;
    g.add(box);
    user.pose = (phase, amount) => {
      walk(phase, amount);
      chest.rotation.set(0, 0, 0.05);
      head.quaternion.copy(chest.quaternion).invert();
      // Under its lower edge, arms wide.
      for (const l of limbs) reachFor(l, target.set(0.27 / size, 0.81 / size - HIP, l.side * 0.27 / size), pole.set(-0.6, -0.4, l.side), l.side * 1.5, 1);
      box.position.y = 1.12 / size + body.position.y - HIP;
    };
    user.gesture = null;
  }
  if (kind === "chair") {
    const chair = makeWheelchair();
    chair.scale.setScalar(1 / size);
    chair.position.multiplyScalar(1 / size);
    g.add(chair);
    user.pose = (phase, amount) => {
      const push = Math.sin(phase * 1.2);
      chair.userData.roll(phase);
      body.position.set(-0.26 / size, 0.56 / size, 0);
      pelvis.rotation.set(0, 0, 0.05);
      chest.rotation.set(0, 0, -0.03 - 0.07 * amount * (1 + push));
      head.quaternion.copy(chest.quaternion).invert();
      phone.visible = false;
      for (const l of limbs) {
        l.hip.position.set(0, 0, l.side * 0.09);
        l.hip.rotation.set(0, 0, Math.PI / 2 - 0.02);
        l.knee.rotation.set(0, 0, -1.25);
        l.foot.rotation.set(0, 0, -0.3);
        // Hands on the rims, sliding along them while moving.
        reachFor(l, target.set(0.10 + 0.13 * amount * push, 0.09, l.side * 0.31 / size), pole.set(-1, 0.1, l.side * 0.5), l.side * 0.4, 1);
      }
    };
    user.gesture = null;
  }
  user.dispose = () => mesh.skeleton.dispose();
  user.pose(0, 0);
  return g;
}
