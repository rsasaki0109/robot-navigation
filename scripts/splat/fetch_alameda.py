"""Fetch part of the Zip-NeRF `alameda` scene: the photographs in
alameda_images.txt, around the living room's staircase and dining table.

Zip-NeRF (Barron et al., ICCV 2023, jonbarron.info/zipnerf) captured four
houses with thousands of photographs each. This script reads the copy
mirrored on Hugging Face (nvs-bench/zipnerf: 1,000 of alameda's images and
its COLMAP model), downloads the 334 listed photographs, and writes a COLMAP
model restricted to them and to the points of that part of the house
(in the frame of align_scene.py with a 1.5 m camera height: x -3..13 m,
y -5..8 m). The data are not redistributed by this repository; see the
original authors' terms.

    python3 fetch_alameda.py data/alameda_s
"""

import json
import struct
import subprocess
import sys
import tempfile
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from train_3dgs import read_points

BASE = "https://huggingface.co/datasets/nvs-bench/zipnerf/resolve/main/alameda/"


def get(url, target):
    if target.exists():
        return
    target.parent.mkdir(parents=True, exist_ok=True)
    with urllib.request.urlopen(url, timeout=600) as r:
        target.write_bytes(r.read())


def main():
    out = Path(sys.argv[1] if len(sys.argv) > 1 else "data/alameda_s")
    here = Path(__file__).parent
    names = (here / "alameda_images.txt").read_text().split()
    full = Path(tempfile.mkdtemp()) / "alameda"
    for f in ["cameras.bin", "images.bin", "points3D.bin"]:
        get(BASE + "sparse/0/" + f, full / "sparse/0" / f)
    # The frame the box is given in.
    subprocess.run([sys.executable, str(here / "align_scene.py"), str(full),
                    str(full / "transform.json"), "--camera-height", "1.5"], check=True)
    t = json.loads((full / "transform.json").read_text())
    (out / "sparse/0").mkdir(parents=True, exist_ok=True)
    (out / "sparse/0/cameras.bin").write_bytes((full / "sparse/0/cameras.bin").read_bytes())
    keep, b, off, recs = set(names), (full / "sparse/0/images.bin").read_bytes(), 8, []
    while off < len(b):
        head = b[off:off + 64]
        off += 64
        e = b.index(b"\0", off)
        name = b[off:e].decode()
        off = e + 1
        (npts,) = struct.unpack_from("<Q", b, off)
        off += 8 + 24 * npts
        if name in keep:
            recs.append(head + name.encode() + b"\0" + struct.pack("<Q", 0))
    (out / "sparse/0/images.bin").write_bytes(struct.pack("<Q", len(recs)) + b"".join(recs))
    xyz, rgb = read_points(full / "sparse/0/points3D.bin")
    w, x, y, z = t["rotation_wxyz"]
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                  [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                  [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
    p = t["scale"] * xyz @ R.T + np.array(t["translation"])
    idx = np.where((p[:, 0] > -3) & (p[:, 0] < 13) & (p[:, 1] > -5) & (p[:, 1] < 8))[0]
    if len(idx) > 120_000:
        idx = np.random.default_rng(0).choice(idx, 120_000, replace=False)
    pts = [struct.pack("<Q3d3BdQ", k, *xyz[i], *(rgb[i] * 255).astype(np.uint8), 0.5, 0)
           for k, i in enumerate(idx)]
    (out / "sparse/0/points3D.bin").write_bytes(struct.pack("<Q", len(pts)) + b"".join(pts))
    with ThreadPoolExecutor(6) as pool:
        list(pool.map(lambda n: get(BASE + "images/" + n, out / "images" / n), names))
    print(f"{len(recs)} images, {len(pts)} points in {out}")


if __name__ == "__main__":
    main()
