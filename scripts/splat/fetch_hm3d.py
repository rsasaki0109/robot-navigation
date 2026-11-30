"""Fetch one scene of HM3D's minival split (textured .glb).

HM3D (Habitat-Matterport 3D, Ramakrishnan et al., NeurIPS 2021) is 1,000
Matterport scans of real homes, free for academic, non-commercial research
under Matterport's terms. Request access in Matterport's developer settings,
make an API token, and pass its id and secret as MATTERPORT_TOKEN_ID and
MATTERPORT_TOKEN_SECRET (HTTP basic auth, as habitat-sim's
datasets_download does). Without them the request goes out without
credentials, for a proxy that adds them. The minival .tar is streamed and
only the chosen scene is written; this repository never redistributes it.

    MATTERPORT_TOKEN_ID=... MATTERPORT_TOKEN_SECRET=... \\
        python3 fetch_hm3d.py data/hm3d 00808-y9hTuugGdiq
"""

import base64
import os
import sys
import tarfile
import urllib.request
from pathlib import Path

URL = "https://api.matterport.com/resources/habitat/hm3d-minival-glb-v0.2.tar"


def main():
    out = Path(sys.argv[1] if len(sys.argv) > 1 else "data/hm3d")
    scene = sys.argv[2] if len(sys.argv) > 2 else "00808-y9hTuugGdiq"
    req = urllib.request.Request(URL)
    tid, secret = os.environ.get("MATTERPORT_TOKEN_ID"), os.environ.get("MATTERPORT_TOKEN_SECRET")
    if tid and secret:
        token = base64.b64encode(f"{tid}:{secret}".encode()).decode()
        req.add_header("Authorization", f"Basic {token}")
    with urllib.request.urlopen(req, timeout=120) as r, tarfile.open(fileobj=r, mode="r|") as tar:
        for member in tar:
            parts = Path(member.name).parts
            if scene not in parts or not member.isfile() or ".." in parts:
                continue
            target = out / Path(*parts[parts.index(scene):])
            target.parent.mkdir(parents=True, exist_ok=True)
            with tar.extractfile(member) as src:
                target.write_bytes(src.read())
            print(target)


if __name__ == "__main__":
    main()
