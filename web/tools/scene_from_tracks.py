"""Make the browser demo's recorded-people scenes (www/thor.json,
www/crowdbot.json) from 2D tracks of real people.

Both come as robot-autonomy's scripts write them: t_s,id,name,x_m,y_m every
0.4 s (scripts/thor_tracks.py, scripts/crowdbot_tracks.py).

- THÖR (Rudenko et al., "THÖR: Human-Robot Navigation Data Collection and
  Accurate Motion Trajectories Dataset", RA-L 2020; CC BY 4.0,
  https://zenodo.org/records/3382145): people walking between goals in a
  lab, by motion capture. The robot's own marker ("Velodyne"; it stood
  still in Experiment 1) is left out.

      python3 scripts/thor_tracks.py data/thor Exp_1_run_1 Exp_1_run_2 Exp_1_run_3 Exp_1_run_4
      python3 web/tools/scene_from_tracks.py thor data/thor Exp_1_run_3 web/www/thor.json

- CrowdBot_v2 (https://doi.org/10.5281/zenodo.17694140, CC BY 4.0): the
  Qolo robot driven through Lausanne's Christmas market; the people are a
  3D detector's tracks (not hand labels: a track may break, or be a pole),
  stitched where they break. They made room for Qolo; Qolo is not in the
  scene, and the demo's robot starts where and when Qolo entered the room
  and goes where it left.

      python3 scripts/crowdbot_tracks.py processed_1203_manual_defaced data/crowdbot --stitch
      python3 web/tools/scene_from_tracks.py crowdbot data/crowdbot \\
          defaced_2021-12-03-19-27-16_filtered_lidar_odom web/www/crowdbot.json

As in robot-autonomy's benchmarks, the furniture (the lab's, the market's
stalls) is not in the tracks, so the free space is where people walked (and
Qolo drove) in the recordings used (0.4 m cells within 0.3 m of a track, the
largest connected part) and the rest is wall. It is turned to lie along x
(THÖR: the walked space's long axis; CrowdBot: Qolo's way), and the 14 m x
8 m window of it where people are most often is kept, the demo's room.
People outside it are left out.

In THÖR's room nobody may appear out of nothing: they come in at openings in
its ends (where people walked through them) and are kept to 1 m outside. The
capture loses people at the lab's ends, some of them inside the window,
walking: such a walk is carried on straight, at its last velocity, until it
is out, and backwards likewise from where it begins (gaps of up to 2 s are
filled in). Walks under way when the recording starts or ends are left out,
so it can go round again. How much is added is printed.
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
SOURCE = {
    "thor": "THÖR (Rudenko et al., RA-L 2020), CC BY 4.0, https://zenodo.org/records/3382145",
    "crowdbot": "CrowdBot_v2, CC BY 4.0, https://doi.org/10.5281/zenodo.17694140",
}


def tracks(path):
    people = defaultdict(dict)
    for r in csv.DictReader(open(path)):
        if r["name"] == "Velodyne":
            continue
        people[r["id"]][round(float(r["t_s"]) / DT)] = (float(r["x_m"]), float(r["y_m"]))
    return people


def qolo(path):
    return {round(float(r["t_s"]) / DT): (float(r["x_m"]), float(r["y_m"])) for r in csv.DictReader(open(path))}


def largest(free):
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
    return best


OUT = 1.0  # m outside the room that people are kept to
FILL = 5  # samples: a longer gap is someone gone and come back


def whole_walks(person, end):
    """The walks of one person ({k: (x, y)} in the room's frame), from
    outside the room to outside it; and the set of samples added."""
    ks, walks = sorted(person), []
    for k in ks:
        if walks and k - max(walks[-1]) <= FILL + 1:
            w, a = walks[-1], max(walks[-1])
            for m in range(a + 1, k):
                f = (m - a) / (k - a)
                w[m] = tuple(p + f * (q - p) for p, q in zip(person[a], person[k]))
        else:
            walks.append({})
        walks[-1][k] = person[k]

    def out(p):
        return not -OUT < p[0] < W + OUT

    kept, added = [], set()
    for w in walks:
        a, b = min(w), max(w)
        if (a == 0 and 0 < w[a][0] < W) or (b >= end and 0 < w[b][0] < W):
            continue
        for k0, step in ((a, -1), (b, 1)):
            far = min(b, a + 3) if step < 0 else max(a, b - 3)
            n = abs(far - k0)
            if n == 0 or out(w[k0]):
                continue
            v = [(w[k0][i] - w[far][i]) / n for i in (0, 1)]
            if math.hypot(*v) < 0.3 * DT or abs(v[0]) < 0.1 * DT:
                continue  # standing: stays where it was last seen
            k = k0
            while not out(w[k]):
                x, y = w[k][0] + v[0], w[k][1] + v[1]
                w[k + step] = (x, min(max(y, 0.7), H - 0.7))
                k += step
                added.add(k)
        if any(0 < x < W for x, _ in w.values()):
            kept.append(w)
    return kept, added


def doors(walks):
    """Where walks cross the room's ends, with 0.4 m either side: [end, y0, y1]."""
    got = []
    for end, x0 in ((0, 0.0), (1, W)):
        cells = set()
        for w in walks:
            for k in w:
                if k + 1 in w and (w[k][0] - x0) * (w[k + 1][0] - x0) <= 0:
                    for y in (w[k][1], w[k + 1][1]):
                        cells |= {j for j in range(round(H * 10)) if abs((j + 0.5) / 10 - y) < 0.4}
        for j in sorted(cells):
            if got and got[-1][0] == end and round(got[-1][2] * 10) == j:
                got[-1][2] = (j + 1) / 10
            else:
                got.append([end, j / 10, (j + 1) / 10])
    return got


def main():
    kind, src, run, out = sys.argv[1], Path(sys.argv[2]), sys.argv[3], Path(sys.argv[4])
    if kind == "thor":
        exp = run.rsplit("_run_", 1)[0]
        runs = {p.stem: tracks(p) for p in sorted(src.glob(f"{exp}_run_*.csv"))}
        robot = {}
    else:
        runs = {run: tracks(src / f"{run}.csv")}
        robot = qolo(src / f"{run}_qolo.csv")
    pts = [xy for tr in runs.values() for person in tr.values() for xy in person.values()]
    if robot:
        # Along Qolo's way, from where it started to where it ended.
        (ax, ay), (bx, by) = robot[min(robot)], robot[max(robot)]
        a = math.atan2(by - ay, bx - ax)
        mx, my = ax, ay
    else:
        # The walked space's long axis.
        mx = sum(p[0] for p in pts) / len(pts)
        my = sum(p[1] for p in pts) / len(pts)
        sxx = sum((p[0] - mx) ** 2 for p in pts)
        syy = sum((p[1] - my) ** 2 for p in pts)
        sxy = sum((p[0] - mx) * (p[1] - my) for p in pts)
        a = 0.5 * math.atan2(2 * sxy, sxx - syy)
    c, s = math.cos(a), math.sin(a)

    def turn(p):
        return (c * (p[0] - mx) + s * (p[1] - my), -s * (p[0] - mx) + c * (p[1] - my))

    free = set()
    for p in pts + list(robot.values()):
        u, v = turn(p)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                free.add((math.floor((u + dx * 0.3) / CELL), math.floor((v + dy * 0.3) / CELL)))
    best = largest(free)
    # The window, on the 0.4 m grid, where this run's people are most often
    # (for CrowdBot, with Qolo's way through it, along the middle).
    mine = [turn(xy) for person in runs[run].values() for xy in person.values()]
    way = [turn(p) for _, p in sorted(robot.items())]
    nx, ny = round(W / CELL), round(H / CELL)
    top = None
    for i0 in range(min(x for x, _ in best) - 1, max(x for x, _ in best) - nx + 3):
        for j0 in range(min(y for _, y in best) - 1, max(y for _, y in best) - ny + 3):
            u0, v0 = i0 * CELL, j0 * CELL
            if way:
                on = [p for p in way if u0 + 0.8 < p[0] < u0 + W - 0.8]
                if not on or any(abs(p[1] - (v0 + H / 2)) > 1.5 for p in on):
                    continue
            k = sum(1 for u, v in mine if u0 + 0.5 < u < u0 + W - 0.5 and v0 + 0.5 < v < v0 + H - 0.5)
            if top is None or k > top[0]:
                top = (k, i0, j0)
    _, i0, j0 = top
    u0, v0 = i0 * CELL, j0 * CELL
    walls = "".join("0" if (i0 + i, j0 + j) in best else "1" for j in range(ny) for i in range(nx))
    end = max(k for person in runs[run].values() for k in person)
    people, all_walks, inside_added = [], [], 0
    for _, person in sorted(runs[run].items(), key=lambda kv: min(kv[1])) if kind == "thor" else ():
        placed = {k: (turn(p)[0] - u0, turn(p)[1] - v0) for k, p in person.items()}
        walks, added = whole_walks(placed, end)
        all_walks += walks
        # Walks of one person may now overlap outside the room: each its own.
        for w in walks:
            ks = [k for k in sorted(w) if -OUT <= w[k][0] <= W + OUT]
            if ks:
                inside_added += sum(1 for k in ks if k in added and 0 < w[k][0] < W)
                people.append({"k": ks[0], "xy": [round(c, 2) for k in range(ks[0], ks[-1] + 1) for c in w[k]]})
    if kind == "thor":
        for w in all_walks:
            for x, y in w.values():
                for dx in (-0.3, 0, 0.3):
                    for dy in (-0.3, 0, 0.3):
                        i, j = math.floor((x + dx) / CELL), math.floor((y + dy) / CELL)
                        if 0 <= i < nx and 0 < j < ny - 1:
                            walls = walls[: j * nx + i] + "0" + walls[j * nx + i + 1 :]
        first = min(q["k"] for q in people)
        end = max(q["k"] + len(q["xy"]) // 2 for q in people) - first
        for q in people:
            q["k"] -= first
        people.sort(key=lambda q: q["k"])
        total = sum(1 for q in people for x in q["xy"][::2] if 0 < x < W)
        print(f"{len(people)} whole walks; {inside_added} of {total} samples in the room added")
    for _, person in sorted(runs[run].items(), key=lambda kv: min(kv[1])) if kind != "thor" else ():
        xy = []
        for k in range(end + 1):
            p = person.get(k)
            u, v = turn(p) if p else (None, None)
            inside = p is not None and 0.3 < u - u0 < W - 0.3 and 0.3 < v - v0 < H - 0.3
            xy += [round(u - u0, 2), round(v - v0, 2)] if inside else [None, None]
        on = [i for i in range(0, len(xy), 2) if xy[i] is not None]
        if on:
            # From its first sample to its last: "k" is the first's index.
            people.append({"k": on[0] // 2, "xy": xy[on[0] : on[-1] + 2]})
    scene = {"source": SOURCE[kind], "run": run, "dt": DT, "n": end + 1, "cell": CELL, "nx": nx, "ny": ny, "walls": walls}
    if kind == "thor":
        scene["doors"] = doors(all_walks)
    if way:
        # Qolo entering the room and leaving it: the robot's start, and
        # its goal.
        inside = [(k, turn(p)) for k, p in sorted(robot.items()) if u0 + 1.0 < turn(p)[0] < u0 + W - 1.0]
        (k0, p0), (_, p1) = inside[0], inside[-1]
        scene.update(
            t0=round(k0 * DT, 1),
            start=[round(p0[0] - u0, 2), round(p0[1] - v0, 2)],
            goal=[round(p1[0] - u0, 2), round(p1[1] - v0, 2)],
            qolo_s=round((inside[-1][0] - k0) * DT, 1),
        )
    scene["people"] = people
    out.write_text(json.dumps(scene, separators=(",", ":")))
    extra = f", Qolo {scene['start']} -> {scene['goal']} from {scene['t0']} s in {scene['qolo_s']} s" if way else ""
    print(out, f"{len(people)} tracks, {end * DT:.0f} s, turned {math.degrees(a):.0f} deg{extra}")
    for j in range(ny - 1, -1, -1):
        print("".join("#" if walls[j * nx + i] == "1" else "." for i in range(nx)))


if __name__ == "__main__":
    main()
