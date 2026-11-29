"""Fetch part of Mill 19 Rubble: the photographs in rubble_images.txt.

Mill 19 Rubble (Turki et al., "Mega-NeRF", CVPR 2022) is a drone survey of
a demolition site, 1,678 photographs at 4608 x 3456. This script reads the
COLMAP re-reconstruction mirrored on Hugging Face
(HexuZhao/mega_nerf_rubble_colmap) with HTTP range requests, so only what
is needed is downloaded: the COLMAP model and the 226 photographs that look
at the valley around one rubble mound, resized to 800 px wide. It writes a
COLMAP model restricted to those photographs and to the points within
44 m of the middle of their view. The data are not redistributed by this
repository; cite Mega-NeRF if you use them.

    python3 fetch_rubble.py data/rubble
"""

import io
import struct
import sys
import threading
import urllib.request
import zipfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from PIL import Image

from train_3dgs import qvec_to_rot

URL = ("https://huggingface.co/datasets/HexuZhao/mega_nerf_rubble_colmap/"
       "resolve/main/rubble-colmap.zip")


class HttpFile(io.RawIOBase):
    """Seekable read-only file over HTTP range requests."""

    def __init__(self, url):
        with urllib.request.urlopen(urllib.request.Request(url, method="HEAD"), timeout=60) as r:
            self.url, self.size = r.geturl(), int(r.headers["Content-Length"])
        self.pos = 0

    def readable(self):
        return True

    def seekable(self):
        return True

    def tell(self):
        return self.pos

    def seek(self, off, whence=0):
        self.pos = {0: off, 1: self.pos + off, 2: self.size + off}[whence]
        return self.pos

    def readinto(self, b):
        if self.pos >= self.size or len(b) == 0:
            return 0
        end = min(self.size, self.pos + len(b)) - 1
        req = urllib.request.Request(self.url, headers={"Range": f"bytes={self.pos}-{end}"})
        for attempt in range(5):
            try:
                with urllib.request.urlopen(req, timeout=120) as r:
                    data = r.read()
                break
            except OSError:
                if attempt == 4:
                    raise
        b[: len(data)] = data
        self.pos += len(data)
        return len(data)


def open_zip():
    return zipfile.ZipFile(io.BufferedReader(HttpFile(URL), buffer_size=1 << 20))


def main():
    out = Path(sys.argv[1] if len(sys.argv) > 1 else "data/rubble")
    names = [n for n in (Path(__file__).parent / "rubble_images.txt").read_text().split() if n]
    keep = set(names)
    (out / "images").mkdir(parents=True, exist_ok=True)
    (out / "sparse/0").mkdir(parents=True, exist_ok=True)
    z = open_zip()
    model = {n: z.read(f"rubble-colmap/sparse/0/{n}") for n in ["cameras.bin", "images.bin", "points3D.bin"]}
    (out / "sparse/0/cameras.bin").write_bytes(model["cameras.bin"])

    # Images: keep the chosen ones, without their 2D points.
    b, off, recs, centres, fwds, chosen = model["images.bin"], 8, [], [], [], []
    while off < len(b):
        head = b[off:off + 64]
        q, t = struct.unpack_from("<4d", b, off + 4), struct.unpack_from("<3d", b, off + 36)
        off += 64
        e = b.index(b"\0", off)
        name = b[off:e].decode()
        off = e + 1
        (npts,) = struct.unpack_from("<Q", b, off)
        off += 8 + 24 * npts
        R = qvec_to_rot(q)
        centres.append(-R.T @ np.array(t))
        fwds.append(R.T @ np.array([0, 0, 1.0]))
        chosen.append(name in keep)
        if name in keep:
            recs.append(head + name.encode() + b"\0" + struct.pack("<Q", 0))
    (out / "sparse/0/images.bin").write_bytes(struct.pack("<Q", len(recs)) + b"".join(recs))

    # Points near the middle of the chosen views, without tracks.
    centres, fwds, chosen = np.array(centres), np.array(fwds), np.array(chosen)
    c0 = centres.mean(0)
    _, _, vt = np.linalg.svd(centres - c0)
    up = vt[2] if vt[2] @ fwds.mean(0) < 0 else -vt[2]
    b = model["points3D.bin"]
    (n,) = struct.unpack_from("<Q", b, 0)
    off, xyz, rgb, err = 8, np.empty((n, 3)), np.empty((n, 3), np.uint8), np.empty(n)
    for i in range(n):
        _, x, y, zz, r, g, bb, e, tl = struct.unpack_from("<Q3d3BdQ", b, off)
        off += 51 + 8 * tl
        xyz[i], rgb[i], err[i] = (x, y, zz), (r, g, bb), e
    ground = np.median((xyz - c0) @ up)
    s = (ground - (centres[chosen] - c0) @ up) / (fwds[chosen] @ up)
    hits = centres[chosen] + s[:, None] * fwds[chosen]
    middle = np.median(hits, axis=0)
    flat = lambda v: v - np.outer(v @ up, up)
    near = (np.linalg.norm(flat(xyz - middle), axis=1) < 4.0) & (err < 2.0)
    idx = np.where(near)[0]
    if len(idx) > 150_000:
        idx = np.random.default_rng(0).choice(idx, 150_000, replace=False)
    pts = [struct.pack("<Q3d3BdQ", k, *xyz[i], *rgb[i], err[i], 0) for k, i in enumerate(idx)]
    (out / "sparse/0/points3D.bin").write_bytes(struct.pack("<Q", len(pts)) + b"".join(pts))

    local = threading.local()

    def get(name):
        target = out / "images" / name
        if target.exists():
            return
        if not hasattr(local, "z"):
            local.z = open_zip()
        im = Image.open(io.BytesIO(local.z.read(f"rubble-colmap/images/{name}"))).convert("RGB")
        im.resize((800, round(800 * im.height / im.width)), Image.LANCZOS).save(target, quality=92)

    with ThreadPoolExecutor(6) as pool:
        list(pool.map(get, names))
    print(f"{len(recs)} images, {len(pts)} points in {out}")


if __name__ == "__main__":
    main()
