// The rooms: plastered walls, windows, glass partitions, floors and light.
// Walls round the room face inwards only, so from outside one looks in over
// them; walls within it are cut at 0.5 m, with glass above. Pictures are Poly
// Haven's (CC0, web/tools/room.py) and come after the page is up.
import * as THREE from "three";

const CUT = 0.5, CURB = 0.08, DADO = 0.95; // m
const canvas = (w, h, draw) => {
  const c = document.createElement("canvas");
  c.width = w; c.height = h;
  draw(c.getContext("2d"), w, h);
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = 4;
  return t;
};

// ---------------------------------------------------------------- pictures
let sizes = null;
const base = "room/", kept = new Map();
const image = (name, srgb) => new THREE.TextureLoader().loadAsync(base + name + ".webp").then((t) => {
  t.wrapS = t.wrapT = THREE.RepeatWrapping;
  t.anisotropy = 8;
  if (srgb) t.colorSpace = THREE.SRGBColorSpace;
  return t;
});
/// { map, normalMap, roughnessMap, size } of a floor or the wall.
export function surface(kind) {
  if (!kept.has(kind)) kept.set(kind, (async () => {
    sizes ??= fetch(base + "sizes.json").then((r) => r.json());
    const [map, normalMap, roughnessMap, s] = await Promise.all([image(kind, true), image(kind + "_n"), image(kind + "_r"), sizes]);
    return { map, normalMap, roughnessMap, size: s[kind] };
  })());
  return kept.get(kind);
}
/// The light of a real room, as an equirectangular texture.
export async function roomLight() {
  const r = await fetch(base + "light.bin");
  if (!r.ok) throw new Error(r.status);
  const b = new Uint8Array(await new Response(r.body.pipeThrough(new DecompressionStream("gzip"))).arrayBuffer());
  const f = new Float32Array(b.length);
  for (let i = 0; i < b.length; i += 4) {
    const k = 2 ** (b[i + 3] - 136);
    f[i] = b[i] * k; f[i + 1] = b[i + 1] * k; f[i + 2] = b[i + 2] * k; f[i + 3] = 1;
  }
  const t = new THREE.DataTexture(f, 128, 64, THREE.RGBAFormat, THREE.FloatType);
  t.mapping = THREE.EquirectangularReflectionMapping;
  t.magFilter = t.minFilter = THREE.LinearFilter;
  t.flipY = true;
  t.needsUpdate = true;
  return t;
}

// ---------------------------------------------------------------- materials
const plaster = new THREE.MeshStandardMaterial({ color: "#f1eee8", roughness: 0.92, vertexColors: true });
const cut = new THREE.MeshStandardMaterial({ color: "#56616e", roughness: 0.7 });
const curb = new THREE.MeshStandardMaterial({ color: "#c3cad2", roughness: 0.9 });
const trim = new THREE.MeshStandardMaterial({ color: "#f7f5f1", roughness: 0.55 });
const metal = new THREE.MeshStandardMaterial({ color: "#aab2bb", metalness: 0.75, roughness: 0.35 });
const glass = new THREE.MeshStandardMaterial({ color: "#bcd3df", transparent: true, opacity: 0.1, roughness: 0.05, metalness: 0.1, depthWrite: false, side: THREE.DoubleSide });
const shade = new THREE.MeshBasicMaterial({
  color: "#1a2028", transparent: true, depthWrite: false, opacity: 0.34,
  alphaMap: canvas(4, 64, (g) => { const a = g.createLinearGradient(0, 0, 0, 64); a.addColorStop(0, "#fff"); a.addColorStop(0.35, "#555"); a.addColorStop(1, "#000"); g.fillStyle = a; g.fillRect(0, 0, 4, 64); }),
});
shade.alphaMap.colorSpace = THREE.NoColorSpace;
// Outside the windows: a street, a little out of focus.
const outside = new THREE.MeshBasicMaterial({ color: "#cfe2f0" });
new THREE.TextureLoader().loadAsync(base + "outside.webp").then((t) => {
  t.colorSpace = THREE.SRGBColorSpace;
  t.wrapS = THREE.RepeatWrapping;
  outside.map = t;
  outside.color.set("#ffffff");
  outside.needsUpdate = true;
}).catch(() => {});
const ART = [["#c96f4a", "#e8c9a0", "#31506b"], ["#4b7f79", "#e7ddc8", "#d9a441"], ["#5b4b7a", "#efe3d3", "#c65f5f"]].map((c, n) => new THREE.MeshStandardMaterial({ roughness: 0.6, map: canvas(192, 256, (g, w, h) => {
  g.fillStyle = "#fbfaf6"; g.fillRect(0, 0, w, h);
  g.save(); g.beginPath(); g.rect(20, 20, w - 40, h - 40); g.clip();
  g.fillStyle = c[1]; g.fillRect(0, 0, w, h);
  g.fillStyle = c[0]; g.beginPath(); g.arc(w * (0.36 + 0.14 * n), h * 0.4, 46, 0, 7); g.fill();
  g.fillStyle = c[2]; g.beginPath(); g.moveTo(0, h * 0.72); g.bezierCurveTo(w * 0.3, h * (0.5 + 0.1 * n), w * 0.6, h * 0.86, w, h * 0.62); g.lineTo(w, h); g.lineTo(0, h); g.fill();
  g.restore();
}) }));
surface("wall").then(({ map, normalMap }) => { Object.assign(plaster, { map, normalMap }); plaster.needsUpdate = true; }).catch(() => {});

// ---------------------------------------------------------------- building
// Quads gathered by material: a = first corner, u and v = its sides.
class Quads {
  constructor() { this.p = []; this.n = []; this.t = []; this.c = []; this.i = []; }
  add(a, u, v, uv = [0, 0, 1, 1], colour = null) {
    const n = new THREE.Vector3().crossVectors(u, v).normalize(), b = this.p.length / 3;
    for (const [s, t] of [[0, 0], [1, 0], [1, 1], [0, 1]]) {
      this.p.push(a.x + s * u.x + t * v.x, a.y + s * u.y + t * v.y, a.z + s * u.z + t * v.z);
      this.n.push(n.x, n.y, n.z);
      this.t.push(uv[0] + s * (uv[2] - uv[0]), uv[1] + t * (uv[3] - uv[1]));
      if (colour) this.c.push(...colour);
    }
    this.i.push(b, b + 1, b + 2, b, b + 2, b + 3);
  }
  mesh(material, cast = false, receive = true) {
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.Float32BufferAttribute(this.p, 3));
    g.setAttribute("normal", new THREE.Float32BufferAttribute(this.n, 3));
    g.setAttribute("uv", new THREE.Float32BufferAttribute(this.t, 2));
    if (this.c.length) g.setAttribute("color", new THREE.Float32BufferAttribute(this.c, 3));
    g.setIndex(this.i);
    const m = new THREE.Mesh(g, material);
    m.castShadow = cast; m.receiveShadow = receive;
    return m;
  }
}
const UP = new THREE.Vector3(0, 1, 0), v3 = (x, y, z) => new THREE.Vector3(x, y, z);
const rgb = (h) => { const c = new THREE.Color(h); return [c.r, c.g, c.b]; };
const UPPER = rgb("#ffffff");
const LOWER = { wood: rgb("#8fa3a6"), tiles: rgb("#93a5b8"), vinyl: rgb("#a7b09f"), cobbles: rgb("#cdb99c") };

/// The walls of a map: `full(i, j)` says whether cell (i, j) is wall from
/// floor to ceiling. `at(x, y, z)` is the view's place for the sim's.
/// Returns { group, panes }: the glass on its own, to be hidden at will.
export function makeRoom(full, GW, GH, CELL, TOP, at, floor) {
  const group = new THREE.Group(), panes = new THREE.Group();
  const F = (i, j) => i >= 0 && j >= 0 && i < GW && j < GH && full(i, j);
  // How many cells of wall from here that way; no end at the map's edge.
  const deep = (i, j, di, dj) => {
    let n = 0;
    while (i >= 0 && j >= 0 && i < GW && j < GH) { if (!full(i, j)) return n; i += di; j += dj; n++; }
    return Infinity;
  };
  // The room's own wall: nothing but wall behind it (or, side on, 0.4 m of
  // it), and not the end of a partition.
  const outer = (i, j, di, dj) => {
    const need = di ? 4 : Infinity;
    if (deep(i, j, di, dj) < need) return false;
    let n = 1;
    for (const w of [1, -1]) for (let k = 1; k < 5 && deep(i + w * k * Math.abs(dj), j + w * k * Math.abs(di), di, dj) >= need; k++) n++;
    return n > 4;
  };
  const own = new Uint8Array(GW * GH);
  const wall = new Quads(), low = new Quads(), top = new Quads(), edge = new Quads(), pane = new Quads(), base = new Quads(), rail = new Quads(), sky = new Quads(), dark = new Quads(), dark2 = new Quads();
  const art = ART.map(() => new Quads());
  const lower = LOWER[floor] || LOWER.tiles;
  let pieces = 0;
  // Faces, gathered into runs. (di, dj): from the wall to the open side.
  const inside = (i, j) => i >= 0 && j >= 0 && i < GW && j < GH;
  const WAYS = [[1, 0], [-1, 0], [0, 1], [0, -1]];
  const claim = (i, j, di, dj) => { for (let x = i, y = j; F(x, y); x -= di, y -= dj) own[y * GW + x] = 1; };
  for (const [di, dj] of WAYS) for (let j = 0; j < GH; j++) for (let i = 0; i < GW; i++)
    if (F(i, j) && inside(i + di, j + dj) && !F(i + di, j + dj) && outer(i, j, -di, -dj)) claim(i, j, di, dj);
  // So is what stands on the map's edge, corners too.
  for (let j = 0; j < GH; j++) for (let i = 0; i < GW; i++) if (F(i, j) && (!i || !j || i === GW - 1 || j === GH - 1)) own[j * GW + i] = 1;
  // The room's own wall goes on behind the end of a partition cut lower.
  const partition = (i, j, di, dj) => F(i, j) && !own[j * GW + i] && deep(i, j, dj, di) + deep(i, j, -dj, -di) <= 5;
  for (const [di, dj] of WAYS) {
    const along = di ? GH : GW, across = di ? GW : GH;
    for (let a = 0; a < across; a++) {
      let from = -1, kind = null;
      for (let b = 0; b <= along; b++) {
        const [i, j] = di ? [a, b] : [b, a];
        let now = null;
        if (b < along && F(i, j) && inside(i + di, j + dj)) {
          const mine = outer(i, j, -di, -dj);
          if (!F(i + di, j + dj)) now = mine ? "outer" : "inner";
          else if (mine && partition(i + di, j + dj, di, dj)) { now = "outer"; claim(i, j, di, dj); }
        }
        if (now === kind) continue;
        if (kind) face(a, from, b, di, dj, kind);
        from = b; kind = now;
      }
    }
  }
  function face(a, b0, b1, di, dj, kind) {
    // Short steps of a slanting wall in front would stand up as teeth.
    if (di && b1 - b0 < 12 && b0 + b1 < GH) kind = "inner";
    // Its line on the floor, from the left as one faces it.
    const c = (di ? a + (di > 0 ? 1 : 0) : a + (dj > 0 ? 1 : 0)) * CELL;
    const ends = [b0 * CELL, b1 * CELL].map((b) => (di ? at(c, b, 0) : at(b, c, 0)));
    const out = at(di, dj, 0).sub(at(0, 0, 0));
    let [p, q] = ends;
    if (new THREE.Vector3().crossVectors(q.clone().sub(p), UP).dot(out) < 0) [p, q] = [q, p];
    const u = q.clone().sub(p), L = u.length(), s = p.dot(u.clone().normalize());
    const high = (y0, y1, colour, to = wall) => to.add(p.clone().setY(y0), u, v3(0, y1 - y0, 0), [s / 2, y0 / 2, (s + L) / 2, y1 / 2], colour);
    const strip = (y0, y1, off, to, x0 = 0, x1 = L) => { // a flat bar a little off the wall, low ones with their top
      const w = u.clone().normalize(), o = p.clone().addScaledVector(w, x0).addScaledVector(out, off).setY(y0), l = w.multiplyScalar(x1 - x0);
      to.add(o, l, v3(0, y1 - y0, 0));
      if (y1 < 0.2) to.add(o.clone().setY(y1), l, out.clone().multiplyScalar(-off));
    };
    // Shade where wall meets floor.
    dark.add(q.clone().setY(0.003).addScaledVector(out, 0.001), u.clone().negate(), out.clone().multiplyScalar(0.55), [0, 1, 1, 0]);
    if (kind === "inner") {
      high(0, CUT, lower, low);
      strip(0, 0.07, 0.012, base);
      pane.add(p.clone().setY(CUT), u, v3(0, TOP - CUT, 0));
      strip(TOP - 0.03, TOP, 0.004, rail);
      return;
    }
    high(0, DADO, lower);
    high(DADO, TOP, UPPER);
    strip(0, 0.1, 0.015, base);
    strip(DADO, DADO + 0.045, 0.018, base);
    // Windows, or a picture on a shorter wall.
    const w = u.clone().normalize(), put = (to, x, y, W, H, off) => to.add(p.clone().addScaledVector(w, x).addScaledVector(out, off).setY(y), w.clone().multiplyScalar(W), v3(0, H, 0));
    if (L >= 3.2 && Math.abs(out.z) > 0.5) {
      const n = Math.floor((L - 0.6) / 2.6), gap = (L - n * 1.7) / (n + 1);
      for (let k = 0; k < n; k++) {
        const x = gap + k * (1.7 + gap), y = 1.12, H = 1.18;
        const o = (s + x) / 9; // a wide view, a part of it in each
        sky.add(p.clone().addScaledVector(w, x).addScaledVector(out, 0.006).setY(y), w.clone().multiplyScalar(1.7), v3(0, H, 0), [o, 0, o + 1.7 / 9, 1]);
        for (const [bx, by, bw, bh] of [[-0.06, -0.06, 1.82, 0.06], [-0.06, H, 1.82, 0.06], [-0.06, 0, 0.06, H], [1.7, 0, 0.06, H], [0.83, 0, 0.04, H], [0, 0.78, 1.7, 0.035]]) put(base, x + bx, y + by, bw, bh, 0.012);
        strip(y - 0.1, y - 0.055, 0.07, base, x - 0.1, x + 1.8);
      }
    } else if (L >= 1.6) {
      const n = Math.max(1, Math.floor(L / 3.4));
      for (let k = 0; k < n; k++) {
        const x = (L * (k + 0.5)) / n - 0.36, m = art[pieces++ % 3];
        put(dark2, x - 0.025, 1.2, 0.77, 0.97, 0.01);
        put(m, x, 1.225, 0.72, 0.92, 0.016);
      }
    }
  }
  // Tops: the cut walls', and a low curb where the room's own walls stand.
  for (let j = 0; j < GH; j++) for (let i = 0; i < GW;) {
    if (!F(i, j)) { i++; continue; }
    const o = own[j * GW + i];
    let e = i;
    while (e < GW && F(e, j) && own[j * GW + e] === o) e++;
    const y = o ? CURB : CUT, c = at(i * CELL, j * CELL, y);
    (o ? edge : top).add(c, v3((e - i) * CELL, 0, 0), v3(0, 0, -CELL));
    // The curb's outer sides.
    if (o && j === 0) edge.add(at(i * CELL, 0, -0.12), v3((e - i) * CELL, 0, 0), v3(0, CURB + 0.12, 0));
    if (o && i === 0) edge.add(at(0, (j + 1) * CELL, -0.12), v3(0, 0, CELL), v3(0, CURB + 0.12, 0));
    if (o && e === GW) edge.add(at(GW * CELL, j * CELL, -0.12), v3(0, 0, -CELL), v3(0, CURB + 0.12, 0));
    i = e;
  }
  group.add(wall.mesh(plaster), low.mesh(plaster, true), top.mesh(cut, true), edge.mesh(curb), base.mesh(trim), sky.mesh(outside, false, false), dark.mesh(shade, false, false), dark2.mesh(cut), ...art.map((q, n) => q.mesh(ART[n])));
  panes.add(pane.mesh(glass, false, false), rail.mesh(metal, false, false));
  return { group, panes };
}
