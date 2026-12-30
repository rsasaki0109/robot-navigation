// Packs the demo's people for the page. First web/tools/people.py into a
// folder of its own; then, with the npm package meshoptimizer (MIT):
//   node web/tools/people_pack.mjs WHERE/node_modules/meshoptimizer/index.js FOLDER web/www/people
// Of each person: `Na.bin`, enough to draw them some way off (about 4500
// triangles) and far off or as a shadow (about 1800); `Nb.bin`, the vertices
// and triangles missing for close by. All gzip; numbers as steps from the one
// before, first all low bytes, then all high ones.
import fs from "node:fs";
import zlib from "node:zlib";
import path from "node:path";
import { pathToFileURL } from "node:url";

const [lib, from, to] = process.argv.slice(2);
const { MeshoptSimplifier: S } = await import(pathToFileURL(path.resolve(lib)));
await S.ready;
const all = JSON.parse(fs.readFileSync(path.join(from, "people.json")));
const SOME = 4500, FAR = 1800; // triangles, about

// Steps modulo 2^bits, small ones either way as small numbers.
function steps(a, bits, back) {
  const n = a.length, M = 2 ** bits, out = Buffer.alloc((n * bits) / 8);
  for (let i = 0; i < n; i++) {
    let d = (((a[i] - (back(i) >= 0 ? a[back(i)] : 0)) % M) + M) % M;
    if (d >= M / 2) d -= M;
    const z = d < 0 ? -2 * d - 1 : 2 * d;
    out[i] = z & 255;
    if (bits === 16) out[n + i] = z >> 8;
  }
  return out;
}
const column = (a, size, pick) => Array.from({ length: size }, (_, k) => pick.map((i) => a[i * size + k])).flat();
const vertices = (p, pick) => Buffer.concat([[p.pos, 3, 16], [p.uv, 2, 16], [p.nor, 3, 8], [p.joint, 4, 8], [p.weight, 4, 8]]
  .map(([a, size, bits]) => steps(column(a, size, pick), bits, (i) => i - 1)));
// Triangles by their lowest corner, that one first.
function tidy(t) {
  const out = [];
  for (let i = 0; i < t.length; i += 3) {
    const c = [t[i], t[i + 1], t[i + 2]], k = c.indexOf(Math.min(...c));
    out.push([c[k], c[(k + 1) % 3], c[(k + 2) % 3]]);
  }
  return out.sort((a, b) => a[0] - b[0] || a[1] - b[1] || a[2] - b[2]).flat();
}
const triangles = (t) => steps(t, 16, (i) => (i % 3 ? i - 1 : i - 3));

all.people.forEach((m, n) => {
  const b = zlib.gunzipSync(fs.readFileSync(path.join(from, `${n}.bin`))), a = b.buffer.slice(b.byteOffset, b.byteOffset + b.length), v = m.v;
  const p = { pos: new Int16Array(a, 0, v * 3), uv: new Uint16Array(a, v * 6, v * 2), nor: new Int8Array(a, v * 10, v * 3), joint: new Uint8Array(a, v * 13, v * 4), weight: new Uint8Array(a, v * 17, v * 4) };
  const o = v * 21, index = Uint32Array.from(new Uint16Array(a, o + (o % 2), m.i));
  const pos = Float32Array.from(p.pos, (x) => x / 16000), att = new Float32Array(v * 5);
  for (let i = 0; i < v; i++) {
    for (let k = 0; k < 3; k++) att[i * 5 + k] = p.nor[i * 3 + k] / 127;
    att[i * 5 + 3] = p.uv[i * 2] / 65535; att[i * 5 + 4] = p.uv[i * 2 + 1] / 65535;
  }
  const [some] = S.simplifyWithAttributes(index, pos, 3, att, 5, [0.3, 0.3, 0.3, 1, 1], null, SOME * 3, 0.05);
  const [far] = S.simplifyWithAttributes(index, pos, 3, att, 5, [0.15, 0.15, 0.15, 1, 1], null, FAR * 3, 0.1, ["Prune"]);
  // The vertices those need come first.
  const need = new Uint8Array(v);
  for (const i of [...some, ...far]) need[i] = 1;
  const first = [], rest = [], at = new Uint16Array(v);
  for (let i = 0; i < v; i++) (need[i] ? first : rest).push(i);
  [...first, ...rest].forEach((i, k) => (at[i] = k));
  const put = (t) => tidy(Array.from(t, (i) => at[i]));
  const near = zlib.gzipSync(Buffer.concat([vertices(p, first), triangles(put(some)), triangles(put(far))]), { level: 9 });
  const full = zlib.gzipSync(Buffer.concat([vertices(p, rest), triangles(put(index))]), { level: 9 });
  fs.writeFileSync(path.join(to, `${n}a.bin`), near);
  fs.writeFileSync(path.join(to, `${n}b.bin`), full);
  fs.copyFileSync(path.join(from, `${n}.webp`), path.join(to, `${n}.webp`));
  delete m.coarse;
  Object.assign(m, { v: first.length, more: rest.length, i: [index.length, some.length, far.length] });
  console.log(n, "vertices", first.length, "+", rest.length, "triangles", m.i.map((x) => x / 3).join(" "), "KB", near.length >> 10, "+", full.length >> 10);
});
fs.writeFileSync(path.join(to, "people.json"), JSON.stringify(all));
