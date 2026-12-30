#!/usr/bin/env python3
"""Builds the demo's people (www/people/) from MakeHuman's CC0 human data.

    python3 web/tools/people.py ASSETS web/www/people

ASSETS is `package/assets` of the npm package `ara3d-data` (1.4.0; the body,
clothes, hair and skins are MakeHuman's, all CC0 1.0). Only its data is read.
Needs numpy and Pillow.

Each person: the MakeHuman body put in shape, dressed, its arms brought down
to its sides, on the sixteen joints that `people.js` moves; one mesh, one
picture. Faces +x, y up, metres, right hand at +z.
"""
import gzip, json, struct, sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageFilter

SRC, OUT = Path(sys.argv[1]), Path(sys.argv[2])

# sex, age, build (muscle-weight), origin, skin, clothes, their colours (top,
# trousers; None as they come), shoes, hair, its colour, brows
PEOPLE = [
    ("male", "young", "averagemuscle-averageweight", "caucasian", "young_caucasian_male", "male_casualsuit04", ("#7c8c6a", None), "shoes01", "short02", "#5b3d28", 1),
    ("female", "young", "averagemuscle-averageweight", "asian", "young_asian_female", "female_casualsuit01", ("#c9573f", "#3b3f49"), "shoes04", "toigo_blunt_bob", "#2a211e", 2),
    ("male", "young", "maxmuscle-averageweight", "african", "young_african_male", "male_casualsuit02", ("#d9b24c", None), "shoes02", "short04", "#17130f", 3),
    ("female", "young", "averagemuscle-averageweight", "caucasian", "young_caucasian_female", "female_casualsuit01", ("#e8e4da", None), "shoes05", "ponytail01", "#8a5a34", 5),
    ("male", "old", "averagemuscle-averageweight", "asian", "middleage_asian_male", "male_elegantsuit01", None, "shoes03", "short01", "#26211e", 4),
    ("female", "young", "averagemuscle-minweight", "african", "young_african_female", "female_casualsuit01", ("#4f9088", "#d8cfbd"), "shoes01", "afro01", "#1d1613", 6),
    ("male", "young", "averagemuscle-maxweight", "caucasian", "middleage_caucasian_male", "male_casualsuit03", None, "shoes04", "short03", "#7b5b3e", 7),
    ("female", "old", "averagemuscle-averageweight", "caucasian", "middleage_caucasian_female", "female_elegantsuit01", None, "shoes03", "bob02", "#a79a8c", 8),
    ("male", "young", "minmuscle-averageweight", "asian", "young_asian_male", "male_casualsuit05", None, "shoes05", "short02", "#211b18", 9),
    ("male", "young", "averagemuscle-averageweight", "african", "middleage_african_male", "male_worksuit01", None, "shoes02", "short04", "#191512", 10),
    ("female", "young", "averagemuscle-averageweight", "caucasian", "young_caucasian_female2", "female_casualsuit01", ("#7a5a86", "#2f3138"), "shoes03", "long01", "#b98a4e", 11),
    ("female", "child", "averagemuscle-averageweight", "asian", "young_asian_female", "female_casualsuit02", ("#e9a13b", None), "shoes01", "toigo_blunt_bob_with_bangs", "#33241c", 2),
]
EYES = "eyes_brown.png"
CELL = 512  # px of the skin's and the clothes' part of the picture

TYPES = {"Uint32Array": "<u4", "Uint8Array": "u1", "Float32Array": "<f4", "Uint16Array": "<u2"}


def load(name):
    b = gzip.open(SRC / name).read()
    n = struct.unpack("<I", b[4:8])[0]
    head = json.loads(b[8:8 + n])
    at = (8 + n + 3) // 4 * 4
    return head["meta"], {a["name"]: np.frombuffer(b, TYPES[a["type"]], a["length"], at + a["offset"]) for a in head["arrays"]}


BASE_META, BASE = load("base.pack")
T_META, T = load("targets.pack")
CATALOG = json.loads((SRC / "catalog.json").read_text())


def target(name):
    first, n, unit = T_META["targets"][name]
    s = slice(first, first + n)
    idx = np.cumsum(T["idx"][s].astype(np.int64)) & 0xFFFF
    # Points and moves are each written as the step from the one before.
    d = [np.cumsum(T[a + "lo"][s].astype(np.uint16) | (T[a + "hi"][s].astype(np.uint16) << 8), dtype=np.uint16).astype(np.int16) for a in "xyz"]
    return idx, np.stack(d, 1) * unit


def shape(sex, age, build, origin):
    p = BASE["positions"].reshape(-1, 3).astype(np.float64).copy()
    for name in (f"universal-{sex}-{age}-{build}", f"{origin}-{sex}-{age}"):
        idx, d = target("macrodetails/" + name)
        p[idx] += d
    return p


def joint(p, name):
    return p[BASE_META["joints"][name]].mean(0)


# The full skeleton's bones, by which of the sixteen joints carries them.
JOINTS = ["pelvis", "chest", "head"] + [j + s for s in "LR" for j in ("arm", "elbow", "hand", "hip", "knee", "foot")]


def carried(bone):
    side = bone[-1] if bone[-2:] in (".L", ".R") else ""
    b = bone[:-2] if side else bone
    if b.startswith(("upperarm",)): return [("arm" + side, 1)]
    if b.startswith("lowerarm"): return [("elbow" + side, 1)]
    if b.startswith(("wrist", "finger", "metacarpal")): return [("hand" + side, 1)]
    if b.startswith("upperleg"): return [("hip" + side, 1)]
    if b.startswith("lowerleg"): return [("knee" + side, 1)]
    if b.startswith(("foot", "toe")): return [("foot" + side, 1)]
    if b in ("root", "pelvis"): return [("pelvis", 1)]
    if b == "spine05": return [("pelvis", 0.75), ("chest", 0.25)]
    if b == "spine04": return [("pelvis", 0.35), ("chest", 0.65)]
    if b.startswith(("spine", "clavicle", "shoulder", "breast")): return [("chest", 1)]
    if b == "neck01": return [("chest", 0.7), ("head", 0.3)]
    if b == "neck02": return [("chest", 0.3), ("head", 0.7)]
    return [("head", 1)]


def base_weights():
    w = np.zeros((BASE_META["vertexCount"], len(JOINTS)))
    to = [[(JOINTS.index(j), k) for j, k in carried(b["name"])] for b in BASE_META["bones"]]
    off = BASE["wOff"]
    for v in range(len(w)):
        for k in range(off[v], off[v + 1]):
            for j, f in to[BASE["wBone"][k]]:
                w[v, j] += f * BASE["wVal"][k]
    s = w.sum(1, keepdims=True)
    return w / np.where(s > 0, s, 1)


WEIGHTS = base_weights()


def fit(name, p):
    """A garment, hair or low body on the shaped body: points, weights, faces."""
    meta, a = load(name)
    refs, w = a["refs"].reshape(-1, 3), a["weights"].reshape(-1, 3)
    scale = np.array([abs(p[i, k] - p[j, k]) / den for k, (i, j, den) in enumerate(meta["scale"])])
    # The third is written for y, z in the files' order x, y, z of the pairs.
    q = (p[refs] * w[..., None]).sum(1) + a["offsets"].reshape(-1, 3) * scale
    jw = np.clip((WEIGHTS[refs] * w[..., None]).sum(1), 0, None)
    jw /= jw.sum(1, keepdims=True)
    faces = a["faceVerts"].reshape(-1, 4)
    return q, jw, faces, a["faceUVs"].reshape(-1, 4), a["uvs"].reshape(-1, 2), a, refs


def rot(a, b):
    """The least turn from direction a to b."""
    a, b = a / np.linalg.norm(a), b / np.linalg.norm(b)
    v, c = np.cross(a, b), a @ b
    k = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + k + k @ k / (1 + c)


LEG, HIP_Y, ANKLE = 0.42, 0.91, 0.08  # as `people.js` walks


def rig(p):
    """Where the joints are, and each one's move to standing arms down."""
    turn = lambda q: np.stack([q[..., 2], q[..., 1], -q[..., 0]], -1)
    J = lambda n: turn(joint(p, n))
    src, dst, mat = {}, {}, {}
    hip = [J(f"upperleg01.{s}____head") for s in "LR"]
    knee = [J(f"lowerleg01.{s}____head") for s in "LR"]
    ankle = [J(f"foot.{s}____head") for s in "LR"]
    leg = np.mean([np.linalg.norm(hip[i] - knee[i]) + np.linalg.norm(knee[i] - ankle[i]) for i in (0, 1)])
    k = 2 * LEG / leg  # size: legs of 0.84 m
    mid = (hip[0] + hip[1]) / 2
    up = lambda q: (q - mid) * k + [0, HIP_Y, 0]
    eye = np.eye(3)
    for n, at in (("pelvis", mid), ("chest", mid), ("head", J("neck01____head"))):
        src[n], dst[n], mat[n] = at, up(at), eye * k
    for i, s in enumerate("LR"):
        side = -1 if s == "L" else 1
        sh, el, wr = J(f"upperarm01.{s}____head"), J(f"lowerarm01.{s}____head"), J(f"wrist.{s}____head")
        tip = J(f"finger3-3.{s}____tail")
        a, b, h = el - sh, wr - el, tip - wr
        down = np.array([0.0, -1, 0.07 * side])
        down /= np.linalg.norm(down)
        src["arm" + s], src["elbow" + s], src["hand" + s] = sh, el, wr
        dst["arm" + s] = up(sh)
        dst["elbow" + s] = dst["arm" + s] + down * np.linalg.norm(a) * k
        dst["hand" + s] = dst["elbow" + s] + np.array([0, -1, 0]) * np.linalg.norm(b) * k
        Ra = rot(a, down)
        Rb = rot(Ra @ b, np.array([0, -1.0, 0])) @ Ra
        Rh = rot(Rb @ h, np.array([0.12, -1.0, -0.08 * side])) @ Rb
        mat["arm" + s], mat["elbow" + s], mat["hand" + s] = Ra * k, Rb * k, Rh * k
        # Legs straight down at their own width, thigh and shin 0.42 m each.
        z = up(hip[i])[2]
        src["hip" + s], src["knee" + s], src["foot" + s] = hip[i], knee[i], ankle[i]
        dst["hip" + s] = np.array([0, HIP_Y, z])
        dst["knee" + s] = np.array([0, HIP_Y - LEG, z])
        dst["foot" + s] = np.array([0, HIP_Y - 2 * LEG, z])
        for part, v in (("hip", knee[i] - hip[i]), ("knee", ankle[i] - knee[i])):
            d = np.array([0, -1.0, 0])
            stretch = eye * k + np.outer(d, d) * (LEG / np.linalg.norm(v) - k)
            mat[part + s] = stretch @ rot(v, d)
        mat["foot" + s] = eye * k
    return src, dst, mat, 1 / k * 0.1


def place(q, w, r):
    src, dst, mat, _ = r
    q = np.stack([q[:, 2], q[:, 1], -q[:, 0]], -1)
    out = np.zeros_like(q)
    for j, n in enumerate(JOINTS):
        out += w[:, j:j + 1] * ((q - src[n]) @ mat[n].T + dst[n])
    return out


def picture(name, size):
    im = Image.open(SRC / "textures" / name).convert("RGBA")
    return im.resize((size, size), Image.LANCZOS)


def rgb(c):
    return np.array([int(c[i:i + 2], 16) for i in (1, 3, 5)], float)


def dyed(material, colour, size):
    """A hair's or a garment's picture in one colour, its own light and dark kept."""
    im = np.asarray(picture(material.get("dye", material["diffuse"]), size)).astype(float)
    light = im[..., :3].mean(2) / 255
    solid = im[..., 3] > 128
    light = light / max(light[solid].mean(), 1e-3)
    im[..., :3] = np.clip(light[..., None] ** 0.8 * rgb(colour), 0, 255)
    return Image.fromarray(im.astype(np.uint8), "RGBA")


def clothes(material, colours, size):
    """The garment's picture; its top without the maker's sign, in a colour."""
    im = np.asarray(picture(material["diffuse"], size)).astype(float)
    if not colours: return Image.fromarray(im.astype(np.uint8), "RGBA")
    v, u = np.mgrid[0:size, 0:size] / size
    wide = {"outfit_male_casualsuit02.jpg": 0.73, "outfit_male_casualsuit04.jpg": 0.8}.get(material["diffuse"], 0.735)
    legs = (v > 0.41) & (u < wide)
    plain = np.asarray(picture(material["solid"], size)).astype(float)[..., :3].mean(2)
    plain = np.asarray(Image.fromarray(plain.astype(np.uint8)).filter(ImageFilter.MedianFilter(41)), float)  # the sign goes
    cloth = (plain / np.median(plain)) ** 1.5
    top, trousers = colours
    im[~legs, :3] = np.clip(cloth[~legs][:, None] * rgb(top), 0, 255)
    if trousers:
        g = im[..., :3].mean(2)
        g = (g / np.median(g[legs])) ** 0.35
        im[legs, :3] = np.clip(g[legs][:, None] * rgb(trousers), 0, 255)
    return Image.fromarray(im.astype(np.uint8), "RGBA")


def by_id(kind, i):
    return next(x for x in CATALOG[kind] if x["id"] == i)


def build(n, spec):
    sex, age, muscle, origin, skin, outfit, colours, shoes, hair, hair_colour, brow = spec
    p = shape(sex, age, muscle, origin)
    r = rig(p)
    out, shoe, locks = by_id("outfits", outfit), by_id("shoes", shoes), by_id("hair", hair)
    brows = CATALOG["eyebrows"][brow]
    # Where each picture sits in the person's one: x, y, size (of 1024 x 768).
    H = CELL + 256
    sheet = Image.new("RGBA", (2 * CELL, H), (0, 0, 0, 0))
    skin_file = by_id("skins", skin)["material"]
    parts = [
        ("proxies/body_male1591.pack" if sex == "male" else "proxies/body_female1605.pack", skin_file["diffuse"], (0, 0, CELL), True),
        (out["file"], out["material"]["diffuse"], (CELL, 0, CELL), True),
        (shoe["file"], shoe["material"]["diffuse"], (0, CELL, 256), True),
        ("proxies/eyes_low-poly.pack", EYES, (256, CELL, 128), True),
        (brows["file"], brows["material"]["diffuse"], (256, CELL + 128, 128), False),
        (locks["file"], locks["material"]["diffuse"], (384, CELL, 256), False),
    ]
    hidden = np.zeros(BASE_META["vertexCount"], bool)
    fitted = [fit(f, p) for f, *_ in parts]
    # What the clothes hide; the shoes, only as high as they are.
    hidden[fitted[1][5]["deleteVerts"]] = True
    under = fitted[2][5]["deleteVerts"]
    hidden[under[p[under, 1] < fitted[2][0][:, 1].max() - 0.15]] = True
    pos, wei, uv, idx, base = [], [], [], [], 0
    for (name, tex, (x, y, s), solid), (q, jw, faces, fuv, uvs, a, refs) in zip(parts, fitted):
        im = clothes(out["material"], colours, s) if tex == out["material"]["diffuse"] else \
            dyed(locks["material"], hair_colour, s) if tex == locks["material"]["diffuse"] else picture(tex, s)
        if solid: im.putalpha(255)
        sheet.paste(im, (x, y))
        if name.startswith("proxies/body"):
            # Under the clothes; at their edge, drawn in so as not to show through.
            gone = hidden[refs].all(1)
            keep = ~gone[faces].all(1)
            faces, fuv = faces[keep], fuv[keep]
        if "eyes_" in name:
            jw = np.zeros_like(jw); jw[:, JOINTS.index("head")] = 1
        v = place(q, jw, r)
        if name.startswith("proxies/body"):
            inward = np.zeros_like(v)
            fn = np.cross(v[faces[:, 1]] - v[faces[:, 0]], v[faces[:, 2]] - v[faces[:, 0]])
            for c in range(4): np.add.at(inward, faces[:, c], fn)
            inward /= np.maximum(np.linalg.norm(inward, axis=1, keepdims=True), 1e-9)
            v = v - inward * np.where(hidden[refs].any(1), 0.012, 0.0)[:, None]
        # One vertex for each pair of point and place in the picture.
        pair, at = np.unique(np.stack([faces.ravel(), fuv.ravel()], 1), axis=0, return_inverse=True)
        at = at.reshape(-1, 4)
        u = np.clip(uvs[pair[:, 1]], 0.002, 0.998)
        tri = np.concatenate([at[:, [0, 1, 2]], at[at[:, 2] != at[:, 3]][:, [0, 2, 3]]])
        # Smooth across the picture's seams: normals from the points themselves.
        nv = np.zeros_like(v)
        f3 = pair[tri, 0]
        fn = np.cross(v[f3[:, 1]] - v[f3[:, 0]], v[f3[:, 2]] - v[f3[:, 0]])
        for c in range(3): np.add.at(nv, f3[:, c], fn)
        nv /= np.maximum(np.linalg.norm(nv, axis=1, keepdims=True), 1e-9)
        pos.append(np.concatenate([v[pair[:, 0]], nv[pair[:, 0]]], 1))
        wei.append(jw[pair[:, 0]])
        uv.append(np.stack([(x + u[:, 0] * s) / (2 * CELL), (y + (1 - u[:, 1]) * s) / H], 1))
        idx.append(tri + base)
        base += len(pair)
    pos, wei, uv, idx = map(np.concatenate, (pos, wei, uv, idx))
    # Stand on the floor: the soles at 0, by the feet alone.
    foot = wei[:, JOINTS.index("footL")] + wei[:, JOINTS.index("footR")]
    low = pos[foot > 0.9, 1].min()
    below = (ANKLE - 0) / (HIP_Y - 2 * LEG - low) if low < HIP_Y - 2 * LEG else 1
    ank = HIP_Y - 2 * LEG
    pos[:, 1] = np.where(pos[:, 1] < ank, ank + (pos[:, 1] - ank) * (1 + (below * ank / ANKLE - 1)), pos[:, 1])
    # Four joints a vertex.
    top = np.argsort(-wei, 1)[:, :4]
    tw = np.take_along_axis(wei, top, 1)
    tw = np.round(tw / tw.sum(1, keepdims=True) * 255)
    tw[:, 0] += 255 - tw.sum(1)
    src, dst, mat, natural = r
    blob = (np.round(pos[:, :3] * 16000).astype("<i2").tobytes() + np.round(uv * 65535).astype("<u2").tobytes()
            + np.round(pos[:, 3:] * 127).astype("i1").tobytes() + top.astype("u1").tobytes() + tw.astype("u1").tobytes())
    blob += b"\0" * (-len(blob) % 2) + idx.astype("<u2").tobytes()
    (OUT / f"{n}.bin").write_bytes(gzip.compress(blob, 9, mtime=0))
    sheet.save(OUT / f"{n}.webp", quality=80, method=6, alpha_quality=80)
    print(n, sex, age, outfit, "vertices", len(pos), "triangles", len(idx), "scale %.3f" % natural, "height %.2f" % (pos[:, 1].max() * natural),
          "KB", (OUT / f"{n}.bin").stat().st_size // 1024, (OUT / f"{n}.webp").stat().st_size // 1024)
    return {"v": len(pos), "i": idx.size, "scale": round(natural, 4), "child": age == "child", "female": sex == "female",
            "joints": {j: [round(float(c), 4) for c in dst[j]] for j in JOINTS}}


OUT.mkdir(parents=True, exist_ok=True)
people = [build(n, s) for n, s in enumerate(PEOPLE)]
# Then web/tools/people_coarse.mjs, for the coarser triangles the page needs too.
(OUT / "people.json").write_text(json.dumps({"joints": JOINTS, "people": people}, separators=(",", ":")))
