"""Make the browser demo's THÖR scene (www/thor.json) from recorded tracks.

THÖR (Rudenko et al., "THÖR: Human-Robot Navigation Data Collection and
Accurate Motion Trajectories Dataset", RA-L 2020; CC BY 4.0,
https://zenodo.org/records/3382145) recorded people walking between goals
in a lab, by motion capture. The tracks here are each helmet's mean marker
every 0.4 s, as robot-autonomy's scripts/thor_tracks.py writes them
(t_s,id,name,x_m,y_m):

    python3 scripts/thor_tracks.py data/thor Exp_1_run_1 Exp_1_run_2 Exp_1_run_3 Exp_1_run_4
    python3 web/tools/thor_scene.py data/thor Exp_1_run_3 web/www/thor.json

As in robot-autonomy's THÖR benchmark, the lab's furniture is not in the
tracks, so the free space is where people walked in any run of the same
experiment (0.4 m cells within 0.3 m of a tracked person, the largest
connected part) and the rest is wall. The walked space is a diagonal band;
it is turned to lie along x, and the 14 m x 8 m window of it where people
are most often is kept, the demo's room. People outside it are left out.
The robot's own marker ("Velodyne"; it stood still in Experiment 1) is
left out too.
"""

import csv
import json
import math
import sys
from collections import defaultdict
from pathlib import Path

CELL = 0.4
W, H = 14.0, 8.0
DT = 0.4


def tracks(path):
    people = defaultdict(dict)
    for r in csv.DictReader(open(path)):
        if r["name"] == "Velodyne":
            continue
        people[r["name"]][round(float(r["t_s"]) / DT)] = (float(r["x_m"]), float(r["y_m"]))
    return people


def main():
    src, run, out = Path(sys.argv[1]), sys.argv[2], Path(sys.argv[3])
    exp = run.rsplit("_run_", 1)[0]
    runs = {p.stem: tracks(p) for p in sorted(src.glob(f"{exp}_run_*.csv"))}
    pts = [xy for tr in runs.values() for person in tr.values() for xy in person.values()]
    # The band's long axis.
    mx = sum(p[0] for p in pts) / len(pts)
    my = sum(p[1] for p in pts) / len(pts)
    sxx = sum((p[0] - mx) ** 2 for p in pts)
    syy = sum((p[1] - my) ** 2 for p in pts)
    sxy = sum((p[0] - mx) * (p[1] - my) for p in pts)
    a = 0.5 * math.atan2(2 * sxy, sxx - syy)
    c, s = math.cos(a), math.sin(a)
    turn = lambda p: (c * (p[0] - mx) + s * (p[1] - my), -s * (p[0] - mx) + c * (p[1] - my))
    # Free space, in the turned frame.
    free = set()
    for p in pts:
        u, v = turn(p)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                free.add((math.floor((u + dx * 0.3) / CELL), math.floor((v + dy * 0.3) / CELL)))
    seen, best = set(), set()
    for c0 in free:
        if c0 in seen:
            continue
        part, stack = {c0}, [c0]
        seen.add(c0)
        while stack:
            x, y = stack.pop()
            for n in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
                if n in free and n not in seen:
                    seen.add(n)
                    part.add(n)
                    stack.append(n)
        if len(part) > len(best):
            best = part
    # The window, on the 0.4 m grid, where this run's people are most often.
    mine = [turn(xy) for person in runs[run].values() for xy in person.values()]
    nx, ny = round(W / CELL), round(H / CELL)
    top = None
    for i0 in range(min(x for x, _ in best) - 1, max(x for x, _ in best) - nx + 3):
        for j0 in range(min(y for _, y in best) - 1, max(y for _, y in best) - ny + 3):
            u0, v0 = i0 * CELL, j0 * CELL
            k = sum(1 for u, v in mine if u0 + 0.5 < u < u0 + W - 0.5 and v0 + 0.5 < v < v0 + H - 0.5)
            if top is None or k > top[0]:
                top = (k, i0, j0)
    _, i0, j0 = top
    u0, v0 = i0 * CELL, j0 * CELL
    walls = "".join(
        "0" if (i0 + i, j0 + j) in best else "1" for j in range(ny) for i in range(nx)
    )
    end = max(k for person in runs[run].values() for k in person)
    people = []
    for name, person in sorted(runs[run].items()):
        xy = []
        for k in range(end + 1):
            p = person.get(k)
            if p is None:
                xy += [None, None]
                continue
            u, v = turn(p)
            u, v = u - u0, v - v0
            inside = 0.3 < u < W - 0.3 and 0.3 < v < H - 0.3
            xy += [round(u, 2), round(v, 2)] if inside else [None, None]
        if any(q is not None for q in xy):
            people.append({"name": name, "xy": xy})
    out.write_text(
        json.dumps(
            {
                "source": "THÖR (Rudenko et al., RA-L 2020), CC BY 4.0, https://zenodo.org/records/3382145",
                "run": run,
                "dt": DT,
                "cell": CELL,
                "nx": nx,
                "ny": ny,
                "walls": walls,
                "people": people,
            },
            separators=(",", ":"),
        )
    )
    print(out, f"{len(people)} people, {end * DT:.0f} s, turned {math.degrees(a):.0f} deg, window at {u0:.1f},{v0:.1f}")
    for j in range(ny - 1, -1, -1):
        print("".join("#" if walls[j * nx + i] == "1" else "." for i in range(nx)))


if __name__ == "__main__":
    main()
