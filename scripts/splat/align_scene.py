"""Metric, gravity-aligned frame for a COLMAP reconstruction.

Writes a similarity p' = scale * R p + t (JSON) that puts the ground plane
at z = 0 with z up, the point the cameras look at over the origin, and
scales the scene so the cameras sit `--camera-height` metres above the
ground (handheld capture: about 1.5 m). The splat .ply is not rewritten;
`SplatScene::transformed` applies the similarity when loading.

    python align_scene.py DATA_DIR transform.json --camera-height 1.5
"""

import argparse
import json
from pathlib import Path

import numpy as np

from train_3dgs import qvec_to_rot, read_images, read_points


def rot_between(a, b):
    a, b = a / np.linalg.norm(a), b / np.linalg.norm(b)
    v, c = np.cross(a, b), float(a @ b)
    if np.linalg.norm(v) < 1e-9:
        return np.eye(3) if c > 0 else -np.eye(3)
    k = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + k + k @ k / (1 + c)


def quat_wxyz(R):
    w = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = np.copysign(np.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return [float(w), float(x), float(y), float(z)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("data", type=Path)
    ap.add_argument("out", type=Path)
    ap.add_argument("--camera-height", type=float, default=1.5)
    args = ap.parse_args()
    imgs = read_images(args.data / "sparse/0/images.bin")
    Rs = [qvec_to_rot(q) for _, q, _, _, _ in imgs]
    ts = [np.array(t) for _, _, t, _, _ in imgs]
    centres = np.array([-R.T @ t for R, t in zip(Rs, ts)])
    fwd = np.array([R.T @ np.array([0, 0, 1.0]) for R in Rs])
    down = np.array([R.T @ np.array([0, 1.0, 0]) for R in Rs])
    up = -down.mean(0)
    # Point closest to every optical axis: what the capture orbits.
    A = np.zeros((3, 3))
    b = np.zeros(3)
    for c, f in zip(centres, fwd):
        P = np.eye(3) - np.outer(f, f)
        A += P
        b += P @ c
    focus = np.linalg.solve(A, b)
    xyz, _ = read_points(args.data / "sparse/0/points3D.bin")
    R0 = rot_between(up, np.array([0, 0, 1.0]))
    p = (xyz - focus) @ R0.T
    cz = ((centres - focus) @ R0.T)[:, 2]
    orbit = np.linalg.norm(((centres - focus) @ R0.T)[:, :2], axis=1).mean()
    # Ground: RANSAC plane over points below the cameras near the orbit.
    near = p[(np.linalg.norm(p[:, :2], axis=1) < 1.5 * orbit) & (p[:, 2] < cz.mean())]
    rng = np.random.default_rng(0)
    best, best_n = None, 0
    tol = 0.01 * orbit
    for _ in range(2000):
        s = near[rng.choice(len(near), 3, replace=False)]
        n = np.cross(s[1] - s[0], s[2] - s[0])
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        if abs(n[2]) < 0.9:
            continue
        inl = np.abs((near - s[0]) @ n) < tol
        if inl.sum() > best_n:
            best, best_n = (s[0], n if n[2] > 0 else -n), inl.sum()
    p0, n = best
    R1 = rot_between(n, np.array([0, 0, 1.0]))
    R = R1 @ R0
    ground = float((R1 @ p0)[2])
    cam_h = float(((centres - focus) @ R.T)[:, 2].mean()) - ground
    scale = args.camera_height / cam_h
    # p' = scale * (R (p - focus)) - ground -> scale * R p + t
    t = -scale * (R @ focus) - np.array([0, 0, scale * ground])
    out = {
        "scale": float(scale),
        "rotation_wxyz": quat_wxyz(R),
        "translation": [float(v) for v in t],
        "camera_height_m": args.camera_height,
        "orbit_radius_m": float(scale * orbit),
        "ground_inliers": int(best_n),
        "cameras_m": [[float(v) for v in scale * (R @ c) + t] for c in centres],
    }
    args.out.write_text(json.dumps(out, indent=1) + "\n")
    print(json.dumps({k: v for k, v in out.items() if k != "cameras_m"}))


if __name__ == "__main__":
    main()
