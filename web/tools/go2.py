#!/usr/bin/env python3
"""Makes the demo's Go2 (www/robots/go2.bin) from Unitree's own meshes.

    python3 web/tools/go2.py GO2_DESCRIPTION web/www/robots

GO2_DESCRIPTION is `robots/go2_description` of unitreerobotics/unitree_ros
(BSD-3-Clause; the licence goes with the file). Each link's parts are thinned
to about a twentieth of their triangles and sorted by what they are drawn
with: "paint", "light" or "dark". x forward, y up, z to the right, metres.
Needs numpy and fast-simplification.
"""
import gzip, json, struct, sys
import xml.etree.ElementTree as ET
from pathlib import Path

import fast_simplification
import numpy as np

SRC, OUT = Path(sys.argv[1]), Path(sys.argv[2])
LINKS = {"base": 9000, "hip": 1300, "thigh": 1300, "thigh_mirror": 1300, "calf": 800, "calf_mirror": 800, "foot": 200}


def dae(name):
    root = ET.parse(SRC / "dae" / f"{name}.dae").getroot()
    ns = {"c": root.tag[1:].split("}")[0]}
    colour = {e.get("id").replace("-effect", ""): float(e.find(".//c:diffuse/c:color", ns).text.split()[0]) for e in root.iterfind(".//c:effect", ns)}
    m = np.array(root.find(".//c:visual_scene//c:node/c:matrix", ns).text.split(), float).reshape(4, 4)
    mesh = root.find(".//c:mesh", ns)
    src = mesh.find("c:vertices/c:input[@semantic='POSITION']", ns).get("source")[1:]
    p = np.array(mesh.find(f"c:source[@id='{src}']/c:float_array", ns).text.split(), float).reshape(-1, 3)
    p = p @ m[:3, :3].T + m[:3, 3]
    p = np.stack([p[:, 0], p[:, 2], -p[:, 1]], 1)
    parts = {}
    for t in mesh.iterfind("c:triangles", ns):
        n = 1 + max(int(i.get("offset")) for i in t.iterfind("c:input", ns))
        f = np.array(t.find("c:p", ns).text.split(), np.int64).reshape(-1, 3, n)[:, :, 0]
        c = colour[t.get("material").replace("-material", "")]
        parts.setdefault("dark" if c < 0.3 else "paint" if c < 0.8 else "light", []).append(f)
    return p, {k: np.concatenate(v) for k, v in parts.items()}


def creased(v, f, deg=38):
    """A vertex for each smooth patch round a point, with its normal."""
    n = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
    area = np.linalg.norm(n, axis=1)
    f, n, area = f[area > 1e-12], n[area > 1e-12], area[area > 1e-12]
    u = n / area[:, None]
    at = [[] for _ in v]
    for t, tri in enumerate(f):
        for c in tri: at[c].append(t)
    pos, nor, idx, seen = [], [], np.zeros_like(f), {}
    for t, tri in enumerate(f):
        for k, c in enumerate(tri):
            near = [q for q in at[c] if u[q] @ u[t] > np.cos(np.radians(deg))]
            m = n[near].sum(0)
            m /= np.linalg.norm(m)
            key = (c, *np.round(m * 40).astype(int))
            if key not in seen:
                seen[key] = len(pos)
                pos.append(v[c]); nor.append(m)
            idx[t, k] = seen[key]
    return np.array(pos), np.array(nor), idx


head, blob = [], b""
for name, budget in LINKS.items():
    p, parts = dae(name)
    whole = sum(len(f) for f in parts.values())
    for kind, f in parts.items():
        used, g = np.unique(f, return_inverse=True)
        # Points at one place are one point, or the mesh comes apart.
        q, w = np.unique(np.round(p[used], 5), axis=0, return_inverse=True)
        g = w.ravel()[g.reshape(-1, 3)]
        g = g[(g[:, 0] != g[:, 1]) & (g[:, 1] != g[:, 2]) & (g[:, 0] != g[:, 2])]
        v, h = fast_simplification.simplify(q.astype(np.float32), g.astype(np.int32), target_count=max(60, int(budget * len(f) / whole)), agg=5)
        v, n, i = creased(v.astype(float), h)
        head.append({"link": name, "with": kind, "v": len(v), "i": i.size})
        part = np.round(v * 50000).astype("<i2").tobytes() + np.round(n * 127).astype("i1").tobytes()
        blob += part + b"\0" * (-len(part) % 2) + i.astype("<u2").tobytes()
        print(name, kind, len(f), "->", len(h), "size", np.round(np.ptp(v, axis=0), 3), "from", np.round(v.min(0), 3))
OUT.mkdir(parents=True, exist_ok=True)
text = json.dumps(head).encode()
text += b" " * (-len(text) % 2)
(OUT / "go2.bin").write_bytes(gzip.compress(struct.pack("<I", len(text)) + text + blob, 9, mtime=0))
(OUT / "LICENSE.unitree").write_text((SRC / "LICENSE.unitree_ros").read_text().rstrip() + "\n")
print((OUT / "go2.bin").stat().st_size // 1024, "KB")
