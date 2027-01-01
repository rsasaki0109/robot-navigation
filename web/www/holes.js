// Holes in the floor that are on no map: dug by the visitor (a tool, or one
// on the robot's way), seen only by a 3D laser that looks down
// (web/src/drops.rs, in the worker), and fallen into where they are not.
import * as THREE from "three";

export const DEEP = 0.6;
const SIDE = 0.8; // a hole from a click (m)
// The Go2's feet, from the middle of its body (m), as in robot-autonomy.
const FEET = [[0.17, 0.12], [0.17, -0.12], [-0.17, 0.12], [-0.17, -0.12]];

/// `sim`: { scene, floor, V, W, H, CELL, flat(x, y): level floor with nothing on it }
export function makeHoles(sim) {
  const { V, W, H, CELL } = sim, GW = Math.round(W / CELL), GH = Math.round(H / CELL);
  const holes = { list: [], seen: [] }; // [x0, y0, x1, y1]; the cells [x, y] it has found with no floor
  const snap = (v) => Math.round(v / CELL) * CELL;
  const within = ([x0, y0, x1, y1], x, y, by = 0) => x > x0 - by && x < x1 + by && y > y0 - by && y < y1 + by;

  holes.at = (x, y, by) => holes.list.find((h) => within(h, x, y, by));
  /// From one corner to the other; a click is a square round it.
  holes.between = (xa, ya, xb, yb) => {
    const wide = Math.abs(xa - xb), high = Math.abs(ya - yb);
    if (Math.max(wide, high) < 0.25) return [xa - SIDE / 2, ya - SIDE / 2, xa + SIDE / 2, ya + SIDE / 2].map(snap);
    const side = (a, b) => { const m = (a + b) / 2, d = Math.max(0.4, Math.abs(a - b)) / 2; return [snap(m - d), snap(m + d)]; };
    const [x0, x1] = side(xa, xb), [y0, y1] = side(ya, yb);
    return [x0, y0, x1, y1];
  };
  holes.fits = ([x0, y0, x1, y1]) => {
    for (let y = y0 + CELL / 2; y < y1; y += CELL) for (let x = x0 + CELL / 2; x < x1; x += CELL) if (!sim.flat(x, y)) return false;
    return x1 > x0 && y1 > y0;
  };
  holes.near = (h, x, y) => Math.hypot(Math.max(h[0] - x, 0, x - h[2]), Math.max(h[1] - y, 0, y - h[3]));
  holes.dig = (h) => { holes.list.push(h); draw(); };
  holes.fill = (h) => { holes.list = holes.list.filter((o) => o !== h); draw(); };
  holes.clear = () => { holes.list = []; holes.found([]); draw(); };
  /// Whether one of its feet is over one.
  holes.under = (x, y, th) => {
    const c = Math.cos(th), s = Math.sin(th);
    return FEET.some(([a, b]) => holes.at(x + c * a - s * b, y + s * a + c * b));
  };

  // The floor is cut by a mask; under it a pit, in red what it has found.
  const mask = new THREE.DataTexture(new Uint8Array(GW * GH * 4).fill(255), GW, GH);
  const pits = new THREE.Group();
  const side = new THREE.MeshStandardMaterial({ color: 0x3a342e, roughness: 1, side: THREE.BackSide });
  const tiles = new THREE.InstancedMesh(new THREE.BoxGeometry(CELL, 0.012, CELL), new THREE.MeshBasicMaterial({ color: 0xff2d3f, transparent: true, opacity: 0.55, depthWrite: false }), GW * GH);
  tiles.count = 0;
  tiles.frustumCulled = false;
  sim.scene.add(pits, tiles);
  /// Also after the floor has a new material.
  holes.cut = () => {
    const m = sim.floor.material, on = holes.list.length ? mask : null;
    if (m.alphaMap === on) return;
    m.alphaMap = on;
    m.alphaTest = on ? 0.5 : 0;
    m.needsUpdate = true;
  };
  function draw() {
    mask.image.data.fill(255);
    for (const o of pits.children) o.geometry.dispose();
    pits.clear();
    for (const [x0, y0, x1, y1] of holes.list) {
      for (let j = Math.round(y0 / CELL); j < Math.round(y1 / CELL); j++)
        for (let i = Math.round(x0 / CELL); i < Math.round(x1 / CELL); i++) mask.image.data.fill(0, 4 * (j * GW + i), 4 * (j * GW + i) + 4);
      // Drawn less deep by the near wall: it would show under the room.
      const deep = Math.min(DEEP, 0.1 + 0.5 * y0), pit = new THREE.Mesh(new THREE.BoxGeometry(x1 - x0, deep, y1 - y0), side);
      pit.position.copy(V((x0 + x1) / 2, (y0 + y1) / 2, -deep / 2 - 0.001));
      pit.receiveShadow = true;
      pits.add(pit);
    }
    mask.needsUpdate = true;
    holes.cut();
  }
  const at = new THREE.Matrix4();
  /// Whether that is news.
  holes.found = (cells) => {
    if (cells.length === holes.seen.length && cells.every(([x, y], k) => x === holes.seen[k][0] && y === holes.seen[k][1])) return false;
    holes.seen = cells;
    cells.forEach(([x, y], k) => { at.setPosition(V(x, y, 0.012)); tiles.setMatrixAt(k, at); });
    tiles.count = cells.length;
    tiles.instanceMatrix.needsUpdate = true;
    return true;
  };
  return holes;
}
