"""Fetch the Unitree Go2 URDF and meshes from example-robot-data.

example-robot-data (github.com/Gepetto/example-robot-data, BSD 3-Clause,
LAAS-CNRS / University of Edinburgh / INRIA) curates robot models for
Pinocchio and friends; its go2_description is Unitree's Go2 quadruped. The
files keep their repository layout, so the URDF's package:// paths resolve
against OUT_DIR.

    python3 fetch_go2.py data/example-robot-data
"""

import sys
import urllib.request
from pathlib import Path

BASE = "https://raw.githubusercontent.com/Gepetto/example-robot-data/master/"
PKG = "robots/go2_description/"
FILES = [PKG + "urdf/go2.urdf", "LICENSE"] + [
    PKG + f"visuals/{m}.dae"
    for m in ("base", "hip", "thigh", "thigh_mirror", "calf", "calf_mirror", "foot")
]


def main():
    out = Path(sys.argv[1] if len(sys.argv) > 1 else "data/example-robot-data")
    for f in FILES:
        target = out / f
        target.parent.mkdir(parents=True, exist_ok=True)
        with urllib.request.urlopen(BASE + f, timeout=60) as r:
            target.write_bytes(r.read())
        print(target)


if __name__ == "__main__":
    main()
