#!/usr/bin/env python3
"""Fetches the demo's floors, wall and light (www/room/) from Poly Haven (CC0).

    python3 web/tools/room.py web/www/room

Needs numpy, Pillow and the network (api.polyhaven.com, dl.polyhaven.org).
"""
import gzip, io, json, sys, urllib.request
from pathlib import Path

import numpy as np
from PIL import Image, ImageFilter

OUT = Path(sys.argv[1])
# our name: theirs, mean brightness wanted (0-1; None as it is), colour kept
SURFACES = {
    "wood": ("herringbone_parquet", 0.56, 0.75),
    "tiles": ("granite_tile_04", 0.66, 0.35),
    "vinyl": ("concrete_floor_worn_001", 0.62, 0.6),
    "cobbles": ("cobblestone_pavement", 0.5, 0.7),
    "wall": ("painted_plaster_wall", 0.86, 0.3),
}
LIGHT = "lebombo"
OUTSIDE = "altanka"  # its middle, behind the windows


def get(url):
    return urllib.request.urlopen(urllib.request.Request(url, headers={"User-Agent": "room.py"}), timeout=60).read()


def api(path):
    return json.loads(get("https://api.polyhaven.com/" + path))


def picture(files, *names):
    kind = next(n for n in names if n in files)
    return Image.open(io.BytesIO(get(files[kind]["1k"]["jpg"]["url"]))).convert("RGB")


OUT.mkdir(parents=True, exist_ok=True)
sizes = {}
for ours, (theirs, bright, colour) in SURFACES.items():
    files = api("files/" + theirs)
    c = np.asarray(picture(files, "Diffuse", "diffuse", "col_01", "Color")).astype(float) / 255
    grey = c.mean(2, keepdims=True)
    c = grey + (c - grey) * colour
    c = np.clip(c * bright / c.mean(), 0, 1)
    side = 1024 if ours != "wall" else 512
    Image.fromarray((c * 255).astype(np.uint8)).resize((side, side), Image.LANCZOS).save(OUT / f"{ours}.webp", quality=72, method=6)
    picture(files, "nor_gl").resize((512, 512), Image.LANCZOS).save(OUT / f"{ours}_n.webp", quality=80, method=6)
    picture(files, "Rough", "rough", "arm").resize((256, 256), Image.LANCZOS).save(OUT / f"{ours}_r.webp", quality=60, method=6)
    sizes[ours] = round(api("info/" + theirs)["dimensions"][0] / 1000, 2)
    print(ours, theirs, sizes[ours], "m", [(OUT / f"{ours}{s}.webp").stat().st_size // 1024 for s in ("", "_n", "_r")], "KB")

# The light: a Radiance picture, shrunk to 128 x 64, as shared-exponent bytes.
b = get(api("files/" + LIGHT)["hdri"]["1k"]["hdr"]["url"])
at = b.index(b"\n\n") + 2
end = b.index(b"\n", at)
_, h, _, w = b[at:end].split()
h, w, o = int(h), int(w), end + 1
rows = np.zeros((h, w, 4), np.uint8)
for y in range(h):
    assert b[o] == 2 and b[o + 1] == 2
    o += 4
    for ch in range(4):
        x = 0
        while x < w:
            n = b[o]; o += 1
            if n > 128:
                rows[y, x:x + n - 128, ch] = b[o]; x += n - 128; o += 1
            else:
                rows[y, x:x + n, ch] = np.frombuffer(b, np.uint8, n, o); x += n; o += n
f = rows[..., :3] * np.ldexp(1.0, rows[..., 3].astype(int) - 136)[..., None]
f = f[:h // 64 * 64, :w // 128 * 128].reshape(64, h // 64, 128, w // 128, 3).mean((1, 3))
# Towards neutral, so that white walls stay white.
f = f * (f.mean() / f.mean((0, 1))) ** 0.7
e = np.ceil(np.log2(np.maximum(f.max(2), 1e-9)))
out = np.concatenate([np.clip(f / 2.0 ** e[..., None] * 256, 0, 255), e[..., None] + 128], 2).astype(np.uint8)
(OUT / "light.bin").write_bytes(gzip.compress(out.tobytes(), 9, mtime=0))
(OUT / "sizes.json").write_text(json.dumps(sizes))
print("light", (OUT / "light.bin").stat().st_size, "bytes, mean", f.mean())

# What the windows look out on: a band round the horizon, slightly blurred.
im = Image.open(io.BytesIO(get(api("files/" + OUTSIDE)["tonemapped"]["url"]))).convert("RGB")
w, h = im.size
im = im.crop((0, int(h * 0.34), w, int(h * 0.56))).resize((1536, 192), Image.LANCZOS).filter(ImageFilter.GaussianBlur(1.0))
a = np.asarray(im).astype(float) / 255
Image.fromarray((np.clip(a ** 0.55 * 0.8 + 0.2, 0, 1) * 255).astype(np.uint8)).save(OUT / "outside.webp", quality=70, method=6)
print("outside", (OUT / "outside.webp").stat().st_size // 1024, "KB")
