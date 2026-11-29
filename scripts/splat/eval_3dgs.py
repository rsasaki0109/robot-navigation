"""Held-out PSNR of a trained splat .ply (every 8th view, as in training).

    python eval_3dgs.py DATA_DIR SCENE.ply OUT.json --width 320
"""

import argparse
import json
from pathlib import Path

import numpy as np
import torch
from PIL import Image
from plyfile import PlyData

from train_3dgs import Gaussians, load_views, psnr, render


def load_ply(path):
    v = PlyData.read(str(path))["vertex"]
    col = lambda *names: torch.tensor(np.stack([np.asarray(v[n]) for n in names], 1), dtype=torch.float32)
    g = Gaussians.__new__(Gaussians)
    g.p = {
        "means": col("x", "y", "z"),
        "log_scales": col("scale_0", "scale_1", "scale_2"),
        "quats": col("rot_0", "rot_1", "rot_2", "rot_3"),
        "opacity": col("opacity")[:, 0],
        "sh0": col("f_dc_0", "f_dc_1", "f_dc_2"),
        "sh1": col(*[f"f_rest_{i}" for i in range(9)]).reshape(-1, 3, 3).transpose(1, 2),
    }
    return g


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("data", type=Path)
    ap.add_argument("ply", type=Path)
    ap.add_argument("out", type=Path)
    ap.add_argument("--width", type=int, default=320)
    args = ap.parse_args()
    views = load_views(args.data, args.width)
    test = views[::8]
    g = load_ply(args.ply)
    with torch.no_grad():
        scores = [psnr(render(g, v, torch.zeros(3))[0], v["img"]) for v in test]
        im = render(g, test[0], torch.zeros(3))[0]
    report = {"scene": args.data.name, "test_views": len(test), "width": args.width,
              "gaussians": len(g), "test_psnr_db": round(float(np.mean(scores)), 2)}
    print(json.dumps(report))
    args.out.write_text(json.dumps(report, indent=2) + "\n")
    both = torch.cat([test[0]["img"], im.clamp(0, 1)], 1)
    Image.fromarray((both.numpy() * 255).astype(np.uint8)).save(args.out.with_suffix(".png"))


if __name__ == "__main__":
    main()
