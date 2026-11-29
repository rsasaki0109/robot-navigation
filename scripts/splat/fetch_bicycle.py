"""Download the Mip-NeRF 360 `bicycle` scene (images + COLMAP model).

The scene is from Barron et al., "Mip-NeRF 360: Unbounded Anti-Aliased
Neural Radiance Fields" (CVPR 2022), jonbarron.info/mipnerf360. This
script fetches the copy mirrored on Hugging Face (nvs-bench/mipnerf360,
images at 1237x822 with the original COLMAP reconstruction). The data are
not redistributed by this repository; see the original authors' terms.

    python3 fetch_bicycle.py data/bicycle
"""

import json
import sys
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

REPO = "https://huggingface.co/datasets/nvs-bench/mipnerf360"


def main():
    out = Path(sys.argv[1] if len(sys.argv) > 1 else "data/bicycle")
    with urllib.request.urlopen(f"{REPO.replace('/datasets/', '/api/datasets/')}"
                                "/tree/main/bicycle?recursive=true", timeout=60) as r:
        files = [x["path"] for x in json.load(r)
                 if x["type"] == "file" and not x["path"].endswith(".ply")]

    def get(path):
        target = out / Path(path).relative_to("bicycle")
        if target.exists():
            return
        target.parent.mkdir(parents=True, exist_ok=True)
        with urllib.request.urlopen(f"{REPO}/resolve/main/{path}", timeout=300) as r:
            target.write_bytes(r.read())

    with ThreadPoolExecutor(6) as pool:
        list(pool.map(get, files))
    print(f"{len(files)} files in {out}")


if __name__ == "__main__":
    main()
