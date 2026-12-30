// Coarser triangles for the demo's people, over the vertices they have: for
// those some way off, and for those far off and shadows. After web/tools/people.py; needs the npm
// package meshoptimizer (MIT) where it is run:
//   node web/tools/people_coarse.mjs WHERE/node_modules/meshoptimizer/index.js
// Writes web/www/people/coarse.bin (gzip, each person's two after another,
// 16-bit indices as steps from the one before, all low bytes first) and their counts into people.json as `coarse`.
import fs from "node:fs";
import zlib from "node:zlib";
import path from "node:path";
import { pathToFileURL } from "node:url";

const { MeshoptSimplifier: S } = await import(pathToFileURL(path.resolve(process.argv[2])));
await S.ready;
const dir = new URL("../www/people/", import.meta.url), all = JSON.parse(fs.readFileSync(new URL("people.json", dir)));
const SOME = 4500, FAR = 1800; // triangles, about
const out = [];
// Triangles in an order that packs well: by first corner, the lowest.
function tidy(t) {
  const all = [];
  for (let i = 0; i < t.length; i += 3) {
    const c = [t[i], t[i + 1], t[i + 2]], k = c.indexOf(Math.min(...c));
    all.push([c[k], c[(k + 1) % 3], c[(k + 2) % 3]]);
  }
  return all.sort((a, b) => a[0] - b[0] || a[1] - b[1] || a[2] - b[2]).flat();
}
all.people.forEach((p, n) => {
  const b = zlib.gunzipSync(fs.readFileSync(new URL(`${n}.bin`, dir))), a = b.buffer.slice(b.byteOffset, b.byteOffset + b.length), v = p.v;
  const pos = Float32Array.from(new Int16Array(a, 0, v * 3), (x) => x / 16000);
  const uv = new Uint16Array(a, v * 6, v * 2), nor = new Int8Array(a, v * 10, v * 3);
  const o = v * 21, index = Uint32Array.from(new Uint16Array(a, o + (o % 2), p.i));
  const att = new Float32Array(v * 5);
  for (let i = 0; i < v; i++) {
    for (let k = 0; k < 3; k++) att[i * 5 + k] = nor[i * 3 + k] / 127;
    att[i * 5 + 3] = uv[i * 2] / 65535; att[i * 5 + 4] = uv[i * 2 + 1] / 65535;
  }
  const [some, e1] = S.simplifyWithAttributes(index, pos, 3, att, 5, [0.3, 0.3, 0.3, 1, 1], null, SOME * 3, 0.05);
  const [far, e2] = S.simplifyWithAttributes(index, pos, 3, att, 5, [0.15, 0.15, 0.15, 1, 1], null, FAR * 3, 0.1, ["Prune"]);
  p.coarse = [some.length, far.length];
  out.push(...tidy(some), ...tidy(far));
  console.log(n, "triangles", p.i / 3, some.length / 3, far.length / 3, "off by at most (of its size)", e1.toFixed(4), e2.toFixed(4));
});
// Each from the triangle's corner before, the first from the last triangle's.
const N = out.length, packed = Buffer.alloc(2 * N);
out.forEach((x, i) => {
  const d = x - (i % 3 ? out[i - 1] : i ? out[i - 3] : 0), z = d < 0 ? -2 * d - 1 : 2 * d;
  packed[i] = z & 255; packed[N + i] = z >> 8;
});
fs.writeFileSync(new URL("coarse.bin", dir), zlib.gzipSync(packed, { level: 9 }));
fs.writeFileSync(new URL("people.json", dir), JSON.stringify(all));
