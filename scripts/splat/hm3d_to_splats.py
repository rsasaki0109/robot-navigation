"""Turn part of a textured HM3D mesh into flat Gaussian splats.

HM3D scenes (Habitat-Matterport 3D, Ramakrishnan et al., NeurIPS 2021) are
textured triangle meshes of real homes, captured with Matterport cameras,
in metres with z up. This script samples the triangles inside a box every
SPACING metres, colours each sample from the texture, and writes one thin
Gaussian per sample, a disc lying in the surface, in the binary .ply layout
of the 3DGS reference implementation. The examples then use the scan as
they use a trained 3DGS scene: render it with the splat rasterizer and read
obstacles from it with SplatScene::occupancy.

    python3 hm3d_to_splats.py data/hm3d/00808-y9hTuugGdiq/y9hTuugGdiq.glb \\
        data/hm3d_basement.ply --box 3.5 10.3 -6.0 1.3 -2.85 -0.6 \\
        --lift 2.79 --spacing 0.02

--box is x0 x1 y0 y1 z0 z1 in the scene's frame; --lift is added to z (to
put a floor at z = 0). Needs numpy and Pillow.
"""

import argparse
import io
import json
import struct

import numpy as np
from PIL import Image

SH_C0 = 0.28209479177387814


def read_glb(path):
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
        return np.frombuffer(b, dt, count=a["count"] * nc, offset=off).reshape(a["count"], nc)

    textures = {}

    def texture(material):
        if material not in textures:
            m = js["materials"][material]
            t = m["pbrMetallicRoughness"]["baseColorTexture"]["index"]
            img = js["images"][js["textures"][t]["source"]]
            im = Image.open(io.BytesIO(view(img["bufferView"]))).convert("RGB")
            textures[material] = np.asarray(im)
        return textures[material]

    for mesh in js["meshes"]:
        for p in mesh["primitives"]:
            yield (accessor(p["attributes"]["POSITION"]).astype(np.float64),
                   accessor(p["attributes"]["TEXCOORD_0"]).astype(np.float64),
                   accessor(p["indices"]).reshape(-1, 3),
                   lambda m=p["material"]: texture(m))


def disc_quaternions(n):
    """w x y z rotating the local z axis onto each unit normal."""
    z = np.array([0.0, 0.0, 1.0])
    axis = np.cross(np.broadcast_to(z, n.shape), n)
    w = 1.0 + n[:, 2]
    q = np.concatenate([w[:, None], axis], 1)
    flip = w < 1e-6  # normal pointing straight down: half turn about x
    q[flip] = [0.0, 1.0, 0.0, 0.0]
    return q / np.linalg.norm(q, axis=1, keepdims=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("glb")
    ap.add_argument("out")
    ap.add_argument("--box", type=float, nargs=6, required=True)
    ap.add_argument("--lift", type=float, default=0.0)
    ap.add_argument("--spacing", type=float, default=0.02)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()
    x0, x1, y0, y1, z0, z1 = args.box
    sp = args.spacing
    rng = np.random.default_rng(args.seed)
    pos, nrm, col = [], [], []
    for v, uv, faces, texture in read_glb(args.glb):
        c = v[faces].mean(1)
        keep = ((c[:, 0] > x0) & (c[:, 0] < x1) & (c[:, 1] > y0) & (c[:, 1] < y1)
                & (c[:, 2] > z0) & (c[:, 2] < z1))
        if not keep.any():
            continue
        tri, tuv = v[faces[keep]], uv[faces[keep]]
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        area = np.linalg.norm(n, axis=1) / 2
        n = n / np.maximum(2 * area, 1e-12)[:, None]
        k = np.minimum(np.maximum(1, np.round(area / (sp * sp))), 20000).astype(int)
        idx = np.repeat(np.arange(len(tri)), k)
        r1, r2 = rng.random((len(idx), 1)), rng.random((len(idx), 1))
        s = np.sqrt(r1)
        w = np.concatenate([1 - s, s * (1 - r2), s * r2], 1)
        p = (tri[idx] * w[:, :, None]).sum(1)
        u = (tuv[idx] * w[:, :, None]).sum(1)
        img = texture()
        h, wd = img.shape[:2]
        px = np.clip((np.mod(u[:, 0], 1.0) * wd).astype(int), 0, wd - 1)
        py = np.clip((np.mod(u[:, 1], 1.0) * h).astype(int), 0, h - 1)
        pos.append(p)
        nrm.append(n[idx])
        col.append(img[py, px] / 255.0)
    p = np.concatenate(pos)
    n = np.concatenate(nrm)
    c = np.concatenate(col)
    p[:, 2] += args.lift
    count = len(p)
    q = disc_quaternions(n)
    radius = 0.75 * sp
    scale = np.log(np.array([radius, radius, 0.15 * radius]))
    rec = np.zeros(count, dtype=[(k, "<f4") for k in (
        "x", "y", "z", "f_dc_0", "f_dc_1", "f_dc_2", "opacity",
        "scale_0", "scale_1", "scale_2", "rot_0", "rot_1", "rot_2", "rot_3")])
    rec["x"], rec["y"], rec["z"] = p[:, 0], p[:, 1], p[:, 2]
    for i in range(3):
        rec[f"f_dc_{i}"] = (c[:, i] - 0.5) / SH_C0
        rec[f"scale_{i}"] = scale[i]
        rec[f"rot_{i}"] = q[:, i]
    rec["rot_3"] = q[:, 3]
    rec["opacity"] = np.log(0.95 / 0.05)
    header = "ply\nformat binary_little_endian 1.0\nelement vertex %d\n" % count
    header += "".join(f"property float {name}\n" for name in rec.dtype.names)
    header += "end_header\n"
    with open(args.out, "wb") as f:
        f.write(header.encode())
        f.write(rec.tobytes())
    print(f"{count} splats -> {args.out}")


if __name__ == "__main__":
    main()
