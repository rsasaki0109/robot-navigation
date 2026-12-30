// The demo's people: MakeHuman's CC0 bodies, dressed, one skinned mesh each
// (built by web/tools/people.py). They load after the page is up; until then
// models.js draws its own. Each faces +x; the sim's heading turns it.
import * as THREE from "three";
import { makeParcel, makeWheelchair } from "./models.js";

const LODS = [350, 140]; // pixels tall: above, all triangles; above, some
const LEG = 0.42, HIP = 0.91; // thigh and shin (m), as built
let kinds = null; // who is there, once loaded: { v, i, scale, geometry, material, joints }

async function one(base, meta, n, names, coarse) {
  const [packed, picture] = await Promise.all([
    fetch(`${base}${n}.bin`).then((r) => (r.ok ? r : Promise.reject(new Error(r.status)))),
    new THREE.TextureLoader().loadAsync(`${base}${n}.webp`),
  ]);
  const b = await new Response(packed.body.pipeThrough(new DecompressionStream("gzip"))).arrayBuffer();
  const g = new THREE.BufferGeometry(), v = meta.v;
  let o = 0;
  g.setAttribute("position", new THREE.BufferAttribute(new Float32Array(new Int16Array(b, o, v * 3)).map((x) => x / 16000), 3)); o += v * 6;
  g.setAttribute("uv", new THREE.BufferAttribute(new Uint16Array(b, o, v * 2), 2, true)); o += v * 4;
  g.setAttribute("normal", new THREE.BufferAttribute(new Int8Array(b, o, v * 3), 3, true)); o += v * 3;
  g.setAttribute("skinIndex", new THREE.BufferAttribute(new Uint8Array(b, o, v * 4), 4)); o += v * 4;
  g.setAttribute("skinWeight", new THREE.BufferAttribute(new Uint8Array(b, o, v * 4), 4, true)); o += v * 4;
  // One after another: all its triangles, then those for some way off and for
  // far off (people_coarse.mjs). `lods`: where each starts, and how many.
  const index = new Uint16Array(meta.i + coarse.length);
  index.set(new Uint16Array(b, o + (o % 2), meta.i));
  index.set(coarse, meta.i);
  g.setIndex(new THREE.BufferAttribute(index, 1));
  const lods = [[0, meta.i]];
  for (const c of coarse.length ? meta.coarse : []) lods.push([lods.at(-1)[0] + lods.at(-1)[1], c]);
  picture.colorSpace = THREE.SRGBColorSpace;
  picture.flipY = false;
  picture.anisotropy = 4;
  const material = new THREE.MeshStandardMaterial({ map: picture, alphaTest: 0.5, side: THREE.DoubleSide, roughness: 0.82 });
  return { ...meta, geometry: g, material, names, lods };
}

/// Fetches everyone; resolves once they can be drawn.
export async function loadPeople(base = "people/") {
  const all = await fetch(`${base}people.json`).then((r) => r.json());
  const coarse = await fetch(`${base}coarse.bin`).then((r) => (r.ok ? r : Promise.reject(new Error(r.status))))
    .then((r) => new Response(r.body.pipeThrough(new DecompressionStream("gzip"))).arrayBuffer()).then((b) => {
      const c = new Uint8Array(b), n = c.length / 2, out = new Uint16Array(n);
      for (let i = 0; i < n; i++) {
        const z = c[i] | (c[n + i] << 8);
        out[i] = (z & 1 ? -(z + 1) / 2 : z / 2) + (i % 3 ? out[i - 1] : i ? out[i - 3] : 0);
      }
      return out;
    });
  let from = 0;
  const own = all.people.map((m) => coarse.subarray(from, (from += m.coarse[0] + m.coarse[1])));
  kinds = await Promise.all(all.people.map((m, n) => one(base, m, n, all.joints, own[n])));
}
export const peopleReady = () => !!kinds;

const X = new THREE.Vector3(1, 0, 0), DOWN = new THREE.Vector3(0, -1, 0);
const v1 = new THREE.Vector3(), v2 = new THREE.Vector3(), v3 = new THREE.Vector3(), v4 = new THREE.Vector3();
const q1 = new THREE.Quaternion(), q2 = new THREE.Quaternion(), e1 = new THREE.Euler();

const dark = new THREE.MeshStandardMaterial({ color: "#1b2129", roughness: 0.35 });
const glow = new THREE.MeshStandardMaterial({ color: "#9fc6ff", emissive: "#7fb0ff", emissiveIntensity: 0.5, roughness: 0.3 });
const phoneGeo = new THREE.BoxGeometry(0.075, 0.15, 0.009), screenGeo = new THREE.PlaneGeometry(0.067, 0.138);

/// Person `n`. `kind`: "chair" sits in a wheelchair, "load" carries a wide
/// box, "child" is a child.
export function makeBody(n, kind = "") {
  const pool = kinds.filter((k) => k.child === (kind === "child"));
  const k = pool[n % pool.length];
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
    k.geometry.setDrawRange(...k.lods[tall > LODS[0] ? 0 : tall > LODS[1] ? 1 : 2]);
  };
  mesh.onBeforeShadow = () => k.geometry.setDrawRange(...k.lods[2]);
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
