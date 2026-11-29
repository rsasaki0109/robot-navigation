"""Fetch the Hector quadrotor URDF and meshes from example-robot-data.

example-robot-data (github.com/Gepetto/example-robot-data, BSD 3-Clause,
LAAS-CNRS / University of Edinburgh / INRIA) curates robot models for
Pinocchio and friends; its hector_description is the Hector quadrotor
(TU Darmstadt). The files keep their repository layout, so the URDF's
package:// paths resolve against OUT_DIR.

    python3 fetch_hector.py data/example-robot-data
"""

import sys
import urllib.request
from pathlib import Path

BASE = "https://raw.githubusercontent.com/Gepetto/example-robot-data/master/"
FILES = [
    "robots/hector_description/robots/quadrotor_base.urdf",
    "robots/hector_description/meshes/quadrotor/quadrotor_base.dae",
    "robots/hector_description/meshes/quadrotor/quadrotor_base.stl",
    "LICENSE",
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
