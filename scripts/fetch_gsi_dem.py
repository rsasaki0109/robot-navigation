"""Fetch a DEM from GSI (Geospatial Information Authority of Japan) tiles.

Downloads an n x n block of DEM10B elevation tiles (`dem`, 256 x 256 heights
per tile, metres) centred on a latitude/longitude and writes it in the text
format `robot_navigation::HeightField::from_text` reads: comment lines, then
`nx ny resolution_m`, then rows of heights, southernmost first. Missing
values (sea, "e") are set to the lowest valid height.

The header records the tile block so map coordinates can be converted back to
latitude/longitude (Web Mercator pixels; x east, y north, origin at the
south-west corner). The resolution is the Mercator pixel size at the block's
central latitude, so distances are accurate to well under 1 % over a few km.

Source: 国土地理院 標高タイル (DEM10B), https://maps.gsi.go.jp/development/ichiran.html
Attribution is required when publishing results ("出典：国土地理院").

Usage: python3 scripts/fetch_gsi_dem.py [lat lon zoom n out]
       (default: Mt. Fuji 35.3606 138.7274, zoom 13, 3 x 3 tiles, data/fuji_dem.txt)
"""

import math
import pathlib
import sys
import urllib.request


def tile_xy(lat: float, lon: float, zoom: int) -> tuple[float, float]:
    n = 2**zoom
    x = (lon + 180.0) / 360.0 * n
    y = (1.0 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2.0 * n
    return x, y


def main() -> None:
    a = sys.argv[1:]
    lat = float(a[0]) if len(a) > 0 else 35.3606
    lon = float(a[1]) if len(a) > 1 else 138.7274
    zoom = int(a[2]) if len(a) > 2 else 13
    n = int(a[3]) if len(a) > 3 else 3
    out = pathlib.Path(a[4] if len(a) > 4 else "data/fuji_dem.txt")
    cx, cy = tile_xy(lat, lon, zoom)
    x0, y0 = int(cx) - n // 2, int(cy) - n // 2
    size = 256 * n
    grid = [[None] * size for _ in range(size)]  # [row from north][col]
    for ty in range(n):
        for tx in range(n):
            url = f"https://cyberjapandata.gsi.go.jp/xyz/dem/{zoom}/{x0 + tx}/{y0 + ty}.txt"
            text = urllib.request.urlopen(url, timeout=60).read().decode()
            for r, line in enumerate(text.strip().split("\n")):
                for c, v in enumerate(line.split(",")):
                    grid[ty * 256 + r][tx * 256 + c] = None if v.strip() in ("e", "") else float(v)
            print(f"tile {zoom}/{x0 + tx}/{y0 + ty}")
    valid = [v for row in grid for v in row if v is not None]
    floor = min(valid)
    centre_lat = math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * (y0 + n / 2) / 2**zoom))))
    res = 40075016.686 * math.cos(math.radians(centre_lat)) / 2**zoom / 256
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w") as f:
        f.write("# 出典：国土地理院 標高タイル (DEM10B)\n")
        f.write(f"# mosaic zoom {zoom} x0 {x0} y0 {y0} tiles {n}\n")
        f.write("# map x = (mercator_px - x0*256) * resolution, y = (y0*256 + nrows - mercator_py) * resolution\n")
        f.write(f"{size} {size} {res:.4f}\n")
        for row in reversed(grid):
            f.write(" ".join(f"{(v if v is not None else floor):.2f}" for v in row) + "\n")
    print(f"{out}: {size} x {size} nodes at {res:.2f} m, {min(valid):.0f}-{max(valid):.0f} m")


if __name__ == "__main__":
    main()
