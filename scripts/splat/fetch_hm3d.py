"""Fetch one scene of HM3D (textured .glb): from the minival split, or with
--example from the three public example scenes.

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

The example scenes (00337-CFVBbU9Rsyb, 00770-NBg5UqG3di3,
00861-GLAQ4DNUx5U) come from Matterport's habitat-matterport-3dresearch
repository and need no token:

    python3 fetch_hm3d.py --example data/hm3d 00337-CFVBbU9Rsyb

With --semantics it fetches the scene's semantic annotations instead
(`<scene>.semantic.glb` and `.semantic.txt`, minival, token needed), for
hm3d_semantics.py.
"""

import base64
import os
import sys
import tarfile
import urllib.request
from pathlib import Path

URL = "https://api.matterport.com/resources/habitat/hm3d-minival-glb-v0.2.tar"
SEMANTICS_URL = ("https://api.matterport.com/resources/habitat/"
                 "hm3d-minival-semantic-annots-v0.2.tar")
EXAMPLE_URL = ("https://media.githubusercontent.com/media/matterport/"
               "habitat-matterport-3dresearch/main/example/hm3d-example-glb-v0.2.tar")


def main():
    args = sys.argv[1:]
    example = "--example" in args
    semantics = "--semantics" in args
    args = [a for a in args if a not in ("--example", "--semantics")]
    out = Path(args[0] if args else "data/hm3d")
    scene = args[1] if len(args) > 1 else "00808-y9hTuugGdiq"
    req = urllib.request.Request(
        EXAMPLE_URL if example else SEMANTICS_URL if semantics else URL)
    tid, secret = os.environ.get("MATTERPORT_TOKEN_ID"), os.environ.get("MATTERPORT_TOKEN_SECRET")
    if tid and secret and not example:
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
