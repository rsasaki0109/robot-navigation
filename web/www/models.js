// The 3D models of the demo, built from primitives (no downloaded assets):
// people who walk, furniture, floors and the robots' bodies. Each model
// faces +x in its own frame; the sim's heading turns it.
import * as THREE from "three";

const std = (color, extra = {}) => new THREE.MeshStandardMaterial({ color, roughness: 0.75, ...extra });

// ---------------------------------------------------------------- people

const CLOTHES = ["#2d3a55", "#5b6472", "#8a7660", "#3f5a44", "#6e2f38", "#2a2a2e", "#46607e", "#9a8f7c", "#704f2f", "#c7c1b4", "#3b4b6b", "#7a4a63"];
const TROUSERS = ["#23262d", "#2e3a52", "#4a4f57", "#5a5146", "#1d1f24", "#3a4250"];
const SKIN = ["#f1c9a5", "#e0ac83", "#c68c62", "#8d5a3b", "#f5d6bd", "#b07650"];
const HAIR = ["#2b211c", "#4a3424", "#7a5a3a", "#151515", "#a9865b", "#8c8c8c"];
const matCache = new Map();
const cached = (color, extra) => {
  const key = color + JSON.stringify(extra || {});
  if (!matCache.has(key)) matCache.set(key, std(color, extra));
  return matCache.get(key);
};
const G = {
  leg: new THREE.CapsuleGeometry(0.068, 0.7, 4, 10).translate(0, -0.42, 0),
  shoe: new THREE.BoxGeometry(0.22, 0.07, 0.1).translate(0.04, -0.81, 0),
  hips: new THREE.CapsuleGeometry(0.15, 0.06, 4, 12).rotateX(Math.PI / 2).scale(0.75, 1, 1),
  torso: new THREE.CapsuleGeometry(0.165, 0.34, 6, 14).scale(0.68, 1, 1),
  arm: new THREE.CapsuleGeometry(0.05, 0.5, 4, 8).translate(0, -0.29, 0),
  hand: new THREE.SphereGeometry(0.05, 10, 8).translate(0, -0.58, 0),
  neck: new THREE.CylinderGeometry(0.05, 0.055, 0.09, 10),
  head: new THREE.SphereGeometry(0.105, 18, 14).scale(1.05, 1.12, 0.95),
  hair: new THREE.SphereGeometry(0.112, 18, 10, 0, Math.PI * 2, 0, Math.PI * 0.55).scale(1.08, 1.1, 1.0).translate(-0.012, 0.012, 0),
  nose: new THREE.ConeGeometry(0.018, 0.04, 6).rotateZ(-Math.PI / 2),
};
// A cheap repeatable "random" for person n.
const pick = (list, n, salt) => list[Math.abs(Math.floor(Math.sin(n * 12.9898 + salt * 78.233) * 43758.5453)) % list.length];

/** A person 1.75 m tall (scaled a little per person), standing at the
 * origin facing +x. `userData.pose(phase, amount)` swings arms and legs. */
export function makePerson(n) {
  const g = new THREE.Group();
  const shirt = cached(pick(CLOTHES, n, 1)), legs = cached(pick(TROUSERS, n, 2));
  const skin = cached(pick(SKIN, n, 3)), hair = cached(pick(HAIR, n, 4), { roughness: 0.9 });
  const shoe = cached("#1b1b1f", { roughness: 0.6 });
  const limb = (geo, m, x, y, z) => {
    const pivot = new THREE.Group();
    pivot.position.set(x, y, z);
    pivot.add(new THREE.Mesh(geo, m));
    return pivot;
  };
  const legL = limb(G.leg, legs, 0, 0.9, 0.095), legR = limb(G.leg, legs, 0, 0.9, -0.095);
  legL.add(new THREE.Mesh(G.shoe, shoe));
  legR.add(new THREE.Mesh(G.shoe, shoe));
  const hips = new THREE.Mesh(G.hips, legs);
  hips.position.y = 0.93;
  const torso = new THREE.Mesh(G.torso, shirt);
  torso.position.y = 1.2;
  const armL = limb(G.arm, shirt, 0, 1.42, 0.215), armR = limb(G.arm, shirt, 0, 1.42, -0.215);
  armL.add(new THREE.Mesh(G.hand, skin));
  armR.add(new THREE.Mesh(G.hand, skin));
  armL.rotation.x = -0.08;
  armR.rotation.x = 0.08;
  const neck = new THREE.Mesh(G.neck, skin);
  neck.position.y = 1.53;
  const head = new THREE.Group();
  head.position.y = 1.63;
  head.add(new THREE.Mesh(G.head, skin), new THREE.Mesh(G.hair, hair));
  const nose = new THREE.Mesh(G.nose, skin);
  nose.position.set(0.11, -0.005, 0);
  head.add(nose);
  g.add(legL, legR, hips, torso, armL, armR, neck, head);
  const s = 0.94 + 0.08 * ((n * 7) % 5) / 4;
  g.scale.setScalar(s);
  // Only the big parts cast shadows: cheaper, and the same to the eye.
  for (const o of [legL.children[0], legR.children[0], torso, head.children[0]]) o.castShadow = true;
  g.userData.pose = (phase, amount) => {
    const a = Math.sin(phase) * amount;
    legL.rotation.z = 0.5 * a;
    legR.rotation.z = -0.5 * a;
    armL.rotation.z = -0.4 * a;
    armR.rotation.z = 0.4 * a;
    // A little bob, twice a stride.
    g.position.y = Math.abs(Math.cos(phase)) * 0.025 * amount;
    torso.rotation.y = 0.08 * a;
  };
  g.userData.pose(0, 0);
  return g;
}

// ---------------------------------------------------------------- furniture

const WOOD = "#9b7651", WOOD_DARK = "#6e5137", METAL = "#a7adb5", STONE = "#d8d4cc";

/** A table, x0..x1 by y0..y1 in the view's plane (already centred), h high. */
export function makeTable(w, d, h) {
  const g = new THREE.Group();
  const top = new THREE.Mesh(new THREE.BoxGeometry(w, 0.05, d), cached(WOOD, { roughness: 0.55 }));
  top.position.y = h - 0.025;
  g.add(top);
  const legGeo = new THREE.CylinderGeometry(0.03, 0.03, h - 0.05, 8);
  for (const sx of [-1, 1])
    for (const sz of [-1, 1]) {
      const leg = new THREE.Mesh(legGeo, cached(METAL, { metalness: 0.6, roughness: 0.35 }));
      leg.position.set(sx * (w / 2 - 0.07), (h - 0.05) / 2, sz * (d / 2 - 0.07));
      g.add(leg);
    }
  return g;
}

/** A counter: a wooden front and a pale top. */
export function makeCounter(w, d, h) {
  const g = new THREE.Group();
  const body = new THREE.Mesh(new THREE.BoxGeometry(w, h - 0.04, d), cached(WOOD_DARK, { roughness: 0.7 }));
  body.position.y = (h - 0.04) / 2;
  const top = new THREE.Mesh(new THREE.BoxGeometry(w + 0.06, 0.04, d + 0.06), cached(STONE, { roughness: 0.35 }));
  top.position.y = h - 0.02;
  g.add(body, top);
  return g;
}

/** A square pillar with a base and a capital, to the ceiling. */
export function makePillar(w, d, h) {
  const g = new THREE.Group();
  const m = cached(STONE, { roughness: 0.6 });
  const shaft = new THREE.Mesh(new THREE.BoxGeometry(w * 0.86, h, d * 0.86), m);
  shaft.position.y = h / 2;
  const base = new THREE.Mesh(new THREE.BoxGeometry(w, 0.12, d), cached("#bdb8ae", { roughness: 0.6 }));
  base.position.y = 0.06;
  const cap = base.clone();
  cap.position.y = h - 0.06;
  g.add(shaft, base, cap);
  return g;
}

/** Shelving: two uprights and three shelves with boxes on them. */
export function makeShelf(w, d, h, n = 0) {
  const g = new THREE.Group();
  const frame = cached("#5f6873", { metalness: 0.4, roughness: 0.45 });
  const along = w >= d;
  const L = along ? w : d, D = along ? d : w;
  const inner = new THREE.Group();
  for (const s of [-1, 1]) {
    const up = new THREE.Mesh(new THREE.BoxGeometry(0.04, h, D), frame);
    up.position.set(s * (L / 2 - 0.02), h / 2, 0);
    inner.add(up);
  }
  const boxes = ["#c49a6c", "#b5885a", "#d2b48c", "#8f6f4e"];
  for (let k = 0; k < 3; k++) {
    const y = 0.08 + k * ((h - 0.12) / 2);
    const shelf = new THREE.Mesh(new THREE.BoxGeometry(L, 0.03, D), frame);
    shelf.position.y = y;
    inner.add(shelf);
    if (k < 2) {
      const bw = Math.min(0.3, L / 3);
      for (let b = 0; b < Math.floor((L - 0.1) / (bw + 0.05)); b++) {
        if ((b + k + n) % 3 === 2) continue;
        const bh = 0.15 + 0.1 * ((b + k + n) % 2);
        const bx = new THREE.Mesh(new THREE.BoxGeometry(bw, bh, D * 0.8), cached(boxes[(b + k + n) % 4], { roughness: 0.9 }));
        bx.position.set(-L / 2 + 0.07 + bw / 2 + b * (bw + 0.05), y + 0.015 + bh / 2, 0);
        inner.add(bx);
      }
    }
  }
  if (!along) inner.rotation.y = Math.PI / 2;
  g.add(inner);
  return g;
}

/** A market stall's block, cut away at counter height so the crowd shows:
 * a wooden booth with a cloth over its counter and goods on it. */
export function makeStall(w, d, h, n = 0) {
  const g = new THREE.Group();
  const body = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), cached(n % 2 ? WOOD : "#86684a", { roughness: 0.85 }));
  body.position.y = h / 2;
  const cloth = new THREE.Mesh(new THREE.BoxGeometry(w + 0.04, 0.03, d + 0.04), cached(["#7d3a35", "#3d5a4c", "#b9a888", "#4b4f6b"][n % 4], { roughness: 0.95 }));
  cloth.position.y = h + 0.015;
  g.add(body, cloth);
  const goods = ["#c8553d", "#e0a458", "#6a994e", "#f2e8cf", "#8d6e63"];
  const k = Math.floor((w * d) / 0.25);
  for (let i = 0; i < Math.min(k, 6); i++) {
    const s = 0.08 + 0.05 * ((n + i) % 3);
    const item = new THREE.Mesh(new THREE.BoxGeometry(s, s * 0.8, s), cached(goods[(n + i) % goods.length], { roughness: 0.8 }));
    item.position.set(-w / 2 + 0.1 + ((i * 0.37 + n * 0.13) % 1) * (w - 0.2), h + 0.03 + s * 0.4, -d / 2 + 0.1 + ((i * 0.61 + n * 0.29) % 1) * (d - 0.2));
    g.add(item);
  }
  return g;
}

// ---------------------------------------------------------------- floors

/** A floor texture, `metres` across one repeat: "tiles", "vinyl",
 * "cobbles", "wood", in light or dark. */
export function floorTexture(kind, dark) {
  const c = document.createElement("canvas");
  c.width = c.height = 512;
  const x = c.getContext("2d");
  const shade = (l, a = 0) => `hsl(${a ? 30 : 220}, ${a ? 25 : 8}%, ${dark ? l * 0.32 : l}%)`;
  let rnd = 1;
  const r = () => ((rnd = (rnd * 16807) % 2147483647) / 2147483647);
  if (kind === "cobbles") {
    x.fillStyle = shade(52, 1);
    x.fillRect(0, 0, 512, 512);
    for (let row = 0; row < 16; row++)
      for (let col = 0; col < 12; col++) {
        const off = row % 2 ? 21 : 0;
        x.fillStyle = shade(66 + r() * 14, 1);
        const px = col * 43 + off + 3, py = row * 32 + 3;
        x.beginPath();
        x.roundRect(px, py, 37, 26, 8);
        x.fill();
        if (px + 37 > 512) { x.beginPath(); x.roundRect(px - 512, py, 37, 26, 8); x.fill(); }
      }
  } else if (kind === "wood") {
    for (let row = 0; row < 8; row++) {
      x.fillStyle = shade(70 + r() * 10, 1);
      x.fillRect(0, row * 64, 512, 64);
      x.fillStyle = shade(55, 1);
      x.fillRect(0, row * 64, 512, 2);
      const cut = r() * 512;
      x.fillRect(cut, row * 64, 2, 64);
    }
  } else {
    // Tiles (0.6 m) or vinyl sheets with speckles.
    x.fillStyle = shade(kind === "vinyl" ? 86 : 90);
    x.fillRect(0, 0, 512, 512);
    for (let k = 0; k < (kind === "vinyl" ? 2500 : 600); k++) {
      x.fillStyle = shade(70 + r() * 25);
      x.fillRect(r() * 512, r() * 512, 2, 2);
    }
    if (kind === "tiles") {
      x.fillStyle = shade(78);
      for (let k = 0; k <= 4; k++) { x.fillRect(k * 128 - 1, 0, 3, 512); x.fillRect(0, k * 128 - 1, 512, 3); }
    }
  }
  const t = new THREE.CanvasTexture(c);
  t.wrapS = t.wrapT = THREE.RepeatWrapping;
  t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = 4;
  return t;
}
// Metres one floor texture covers.
export const FLOOR_M = { tiles: 2.4, vinyl: 3.0, cobbles: 2.0, wood: 2.4 };

// ---------------------------------------------------------------- robots

/** A round robot like a TurtleBot: plates on standoffs, two wheels, a
 * lidar on top. `paint` is the material that shows its state. */
export function makeRoundRobot(radius, paint, dark) {
  const g = new THREE.Group();
  const base = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, 0.06, 40), dark);
  base.position.y = 0.06;
  const deck = new THREE.Mesh(new THREE.CylinderGeometry(radius * 0.98, radius * 0.98, 0.025, 40), paint);
  deck.position.y = 0.2;
  const top = new THREE.Mesh(new THREE.CylinderGeometry(radius * 0.9, radius * 0.9, 0.02, 40), paint);
  top.position.y = 0.29;
  const post = new THREE.CylinderGeometry(0.008, 0.008, 0.23, 6);
  for (let k = 0; k < 6; k++) {
    const a = (k / 6) * Math.PI * 2;
    const p = new THREE.Mesh(post, cached(METAL, { metalness: 0.7, roughness: 0.3 }));
    p.position.set(Math.cos(a) * radius * 0.8, 0.18, Math.sin(a) * radius * 0.8);
    g.add(p);
  }
  // A board between the plates.
  const board = new THREE.Mesh(new THREE.BoxGeometry(0.16, 0.02, 0.12), cached("#2f7d4f", { roughness: 0.6 }));
  board.position.y = 0.235;
  const tire = cached("#1a1a1a", { roughness: 0.9 });
  for (const s of [-1, 1]) {
    const wheel = new THREE.Mesh(new THREE.CylinderGeometry(0.045, 0.045, 0.03, 20).rotateX(Math.PI / 2), tire);
    wheel.position.set(0, 0.045, s * (radius - 0.03));
    g.add(wheel);
  }
  g.add(base, deck, top, board);
  return g;
}
