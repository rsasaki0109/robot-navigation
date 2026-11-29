"""Metric, gravity-aligned frame for an aerial (drone) COLMAP reconstruction.

A survey drone flies at a constant altitude, so its camera centres lie on a
horizontal plane: that plane's normal is up. The scale is given in metres
per reconstruction unit (measure something of known size; for Mill 19
Rubble, a 3.35 m road lane is 0.304 units, so 11.0 m/unit). The origin is
the middle of the ground the cameras look at, and z = 0 the 5th percentile
of the ground height there.

    python align_aerial.py DATA_DIR transform.json --metres-per-unit 11.0
"""

import argparse
import json
from pathlib import Path

import numpy as np

from align_scene import quat_wxyz, rot_between
from train_3dgs import qvec_to_rot, read_images, read_points


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("data", type=Path)
    ap.add_argument("out", type=Path)
    ap.add_argument("--metres-per-unit", type=float, required=True)
    ap.add_argument("--radius-m", type=float, default=25.0)
    args = ap.parse_args()
    imgs = read_images(args.data / "sparse/0/images.bin")
    Rs = [qvec_to_rot(q) for _, q, _, _, _ in imgs]
    centres = np.array([-R.T @ np.array(t) for R, (_, _, t, _, _) in zip(Rs, imgs)])
    fwd = np.array([R.T @ np.array([0, 0, 1.0]) for R in Rs])
    c0 = centres.mean(0)
    _, _, vt = np.linalg.svd(centres - c0)
    up = vt[2] if vt[2] @ fwd.mean(0) < 0 else -vt[2]
    R = rot_between(up, np.array([0, 0, 1.0]))
    s = args.metres_per_unit
    xyz, _ = read_points(args.data / "sparse/0/points3D.bin")
    p = s * (xyz - c0) @ R.T
    cam = s * (centres - c0) @ R.T
    f = fwd @ R.T
    ground_z = np.median(p[:, 2])
    # Where the optical axes meet the ground: the middle of the coverage.
    hits = cam[:, :2] + ((ground_z - cam[:, 2]) / f[:, 2])[:, None] * f[:, :2]
    centre = np.median(hits, axis=0)
    near = np.linalg.norm(p[:, :2] - centre, axis=1) < args.radius_m
    z0 = float(np.percentile(p[near, 2], 5))
    # p' = s R (p - c0) - [cx, cy, z0]  ->  s R p + t
    t = -s * (R @ c0) - np.array([centre[0], centre[1], z0])
    out = {
        "scale": float(s),
        "rotation_wxyz": quat_wxyz(R),
        "translation": [float(v) for v in t],
        "camera_altitude_m": float(np.mean(cam[:, 2]) - z0),
    }
    args.out.write_text(json.dumps(out, indent=1) + "\n")
    print(json.dumps(out))


if __name__ == "__main__":
    main()
