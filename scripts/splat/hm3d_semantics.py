"""Split HM3D splats into static and quasi-static by the scene's semantics.

HM3D's semantic annotations (hm3d-*-semantic-annots-v0.2) give every
object in a scan a colour in a second, texture-coded mesh
(`<scene>.semantic.glb`) and a category (`<scene>.semantic.txt`). This
script reads the colour under the splats written by hm3d_to_splats.py
(same box, same --lift), and writes:

- STATIC.ply: the splats of the building and its fixtures (walls, floors,
  stairs, built-in cabinets, ...), which never move;
- OBJECTS.ply: the splats of quasi-static objects (chairs, stools,
  tables, boxes, ...), which stay where they are put but get moved,
  grouped by object;
- OBJECTS.json: for each quasi-static object, its id, category,
  bounding box and the range of its splats in OBJECTS.ply; and, under
  "catalog", every annotated object in the box (static ones too) with its
  id, category, region, permanence and bounding box, for naming rooms and
  goals.

    python3 hm3d_semantics.py data/hm3d/00808-y9hTuugGdiq/y9hTuugGdiq.semantic.glb \\
        data/hm3d/00808-y9hTuugGdiq/y9hTuugGdiq.semantic.txt data/basement.ply \\
        data/basement_static.ply data/basement_objects.ply data/basement_objects.json \\
        --lift 2.79

--also adds categories to the quasi-static ones, e.g. --also door to cut
the doors out as objects that can be opened.

Needs numpy, scipy and Pillow.
"""

import argparse
import io
import json
import struct

import numpy as np
from PIL import Image
from scipy.spatial import cKDTree

# Categories that stay put until someone moves them. Everything else
# (walls, floors, stairs, fixtures, unknown) is static.
QUASI_STATIC = {
    "chair", "stool", "armchair", "table", "coffee table", "side table",
    "desk", "box", "boxes", "bin", "basket", "bag", "cart", "toy",
    "container", "ottoman", "bench", "couch", "sofa", "pouf", "laundry basket",
    "trash can", "suitcase", "fan", "plant", "flower pot", "vacuum cleaner",
}


def read_semantic_glb(path):
    """Yields (positions, uvs, faces, texture) per primitive."""
    b = open(path, "rb").read()
    jl = struct.unpack("<I", b[12:16])[0]
    js = json.loads(b[20:20 + jl])
    bin0 = 20 + jl + 8

    def view(i):
        bv = js["bufferViews"][i]
        o = bin0 + bv.get("byteOffset", 0)
        return b[o:o + bv["byteLength"]]

    def accessor(i):
        a = js["accessors"][i]
        bv = js["bufferViews"][a["bufferView"]]
        off = bin0 + bv.get("byteOffset", 0) + a.get("byteOffset", 0)
        dt = {5126: np.float32, 5125: np.uint32, 5123: np.uint16}[a["componentType"]]
        nc = {"SCALAR": 1, "VEC2": 2, "VEC3": 3}[a["type"]]
        size = np.dtype(dt).itemsize * nc
        stride = bv.get("byteStride", size)
        raw = np.frombuffer(b, np.uint8, count=stride * (a["count"] - 1) + size, offset=off)
        if stride == size:
            return raw.view(dt).reshape(a["count"], nc)
        rows = np.lib.stride_tricks.as_strided(raw, (a["count"], size), (stride, 1))
        return np.ascontiguousarray(rows).view(dt).reshape(a["count"], nc)

    textures = {}
    for mesh in js["meshes"]:
        for p in mesh["primitives"]:
            m = js["materials"][p["material"]]
            t = m["pbrMetallicRoughness"]["baseColorTexture"]["index"]
            if t not in textures:
                img = js["images"][js["textures"][t]["source"]]
                textures[t] = np.asarray(Image.open(io.BytesIO(view(img["bufferView"]))).convert("RGB"))
            yield (accessor(p["attributes"]["POSITION"]).astype(np.float64),
                   accessor(p["attributes"]["TEXCOORD_0"]).astype(np.float64),
                   accessor(p["indices"]).reshape(-1, 3), textures[t])


def read_ply(path):
    data = open(path, "rb").read()
    end = data.index(b"end_header\n") + len(b"end_header\n")
    names = [line.split()[-1] for line in data[:end].decode().splitlines()
             if line.startswith("property")]
    count = int([line for line in data[:end].decode().splitlines()
                 if line.startswith("element vertex")][0].split()[-1])
    rec = np.frombuffer(data[end:], dtype=[(n, "<f4") for n in names], count=count)
    return rec


def write_ply(path, rec):
    header = "ply\nformat binary_little_endian 1.0\nelement vertex %d\n" % len(rec)
    header += "".join(f"property float {n}\n" for n in rec.dtype.names)
    header += "end_header\n"
    with open(path, "wb") as f:
        f.write(header.encode())
        f.write(rec.tobytes())


def main():
    ap = argparse.ArgumentParser()
    for name in ("semantic_glb", "semantic_txt", "splats", "static_out", "objects_out", "json_out"):
        ap.add_argument(name)
    ap.add_argument("--lift", type=float, default=0.0)
    ap.add_argument("--also", default="",
                    help="more quasi-static categories, comma-separated (e.g. door)")
    ap.add_argument("--spacing", type=float, default=0.03)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()

    quasi_static = QUASI_STATIC | {c.strip() for c in args.also.split(",") if c.strip()}
    objects, regions = {}, {}
    for line in open(args.semantic_txt).read().splitlines()[1:]:
        parts = line.split(",")
        if len(parts) < 4:
            continue
        oid, colour, name = int(parts[0]), parts[1], ",".join(parts[2:-1]).strip('"')
        objects[int(colour, 16)] = (oid, name)
        regions[int(colour, 16)] = int(parts[-1])
    palette = np.array(sorted(objects))
    pal_rgb = np.stack([(palette >> 16) & 255, (palette >> 8) & 255, palette & 255], 1)
    pal_tree = cKDTree(pal_rgb)

    rec = read_ply(args.splats)
    pos = np.stack([rec["x"], rec["y"], rec["z"]], 1).astype(np.float64)
    pos[:, 2] -= args.lift
    lo, hi = pos.min(0) - 0.1, pos.max(0) + 0.1

    rng = np.random.default_rng(args.seed)
    sp = args.spacing
    pts, ids = [], []
    for v, uv, faces, tex in read_semantic_glb(args.semantic_glb):
        c = v[faces].mean(1)
        keep = np.all((c > lo) & (c < hi), 1)
        if not keep.any():
            continue
        tri, tuv = v[faces[keep]], uv[faces[keep]]
        area = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1) / 2
        k = np.minimum(np.maximum(1, np.round(area / (sp * sp))), 5000).astype(int)
        idx = np.repeat(np.arange(len(tri)), k)
        r1, r2 = rng.random((len(idx), 1)), rng.random((len(idx), 1))
        s = np.sqrt(r1)
        w = np.concatenate([1 - s, s * (1 - r2), s * r2], 1)
        p = (tri[idx] * w[:, :, None]).sum(1)
        u = (tuv[idx] * w[:, :, None]).sum(1)
        h, wd = tex.shape[:2]
        px = np.clip((np.mod(u[:, 0], 1.0) * wd).astype(int), 0, wd - 1)
        py = np.clip((np.mod(u[:, 1], 1.0) * h).astype(int), 0, h - 1)
        _, nearest = pal_tree.query(tex[py, px].astype(np.float64))
        pts.append(p)
        ids.append(palette[nearest])
    pts, colours = np.concatenate(pts), np.concatenate(ids)
    lifted = pts + np.array([0.0, 0.0, args.lift])
    catalog = []
    for c in np.unique(colours):
        m = colours == c
        if m.sum() < 20:
            continue
        oid, name = objects[c][:2]
        p = lifted[m]
        catalog.append({"id": oid, "category": name, "region": regions[c],
                        "permanence": "quasi_static" if name in quasi_static else "static",
                        "min": p.min(0).round(3).tolist(), "max": p.max(0).round(3).tolist()})
    _, near = cKDTree(pts).query(pos)
    splat_colour = colours[near]

    names = {c: objects[c] for c in np.unique(splat_colour)}
    quasi = np.array([names[c][1] in quasi_static for c in splat_colour])
    write_ply(args.static_out, rec[~quasi])
    order = np.argsort(splat_colour[quasi], kind="stable")
    obj_rec = rec[quasi][order]
    obj_col = splat_colour[quasi][order]
    write_ply(args.objects_out, obj_rec)
    out = []
    start = 0
    for c in np.unique(obj_col):
        n = int((obj_col == c).sum())
        p = np.stack([obj_rec["x"][start:start + n], obj_rec["y"][start:start + n],
                      obj_rec["z"][start:start + n]], 1)
        oid, name = names[c]
        out.append({"id": oid, "category": name, "splats": [start, start + n],
                    "min": p.min(0).round(3).tolist(), "max": p.max(0).round(3).tolist()})
        start += n
    json.dump({"objects": out, "catalog": sorted(catalog, key=lambda o: o["id"])},
              open(args.json_out, "w"), indent=1)
    print(f"{(~quasi).sum()} static splats, {quasi.sum()} in {len(out)} quasi-static objects")


if __name__ == "__main__":
    main()
