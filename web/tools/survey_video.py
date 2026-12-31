#!/usr/bin/env python3
"""Driven round by hand once, the robot has the heights of a building with
stairs, and goes up them by itself among people: robot-autonomy's ROS 2 node
in simulation (its results/stairs_mid360_ros2.txt), in 40 s. The drive is a
set route that avoids no one; start 6 is shown for the person on the stairs.

    python3 web/tools/survey_video.py data DIR STACK
        In a shell with ROS 2 (for STACK/scripts/ros2/stairs_nav2.py), from
        DIR/drive.jsonl, the node's BRAIN_FRAMES of STAIRS_DRIVE=74;
        DIR/maps/m.T, copies of --survey's file at T s; DIR/run.jsonl, BRAIN_FRAMES
        of a start on that map, DIR/run.replies, the brain's to them, and
        DIR/run.trace, STAIRS_TRACE's: DIR/{drive,climb}.{0,map}.json.
    VIEW=640x400 BEFORE=73 STEP=8 stairs.js film SITE DIR drive 102
    VIEW=640x400 BEFORE=10.2 STEP=1 stairs.js film SITE DIR climb 18
    survey_film.js SITE DIR drive; survey_film.js SITE DIR climb
    python3 web/tools/survey_video.py OUT.mp4 DIR [--upright] [--still S]
"""

import json
import math
import os
import subprocess
import sys

from PIL import Image, ImageDraw

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pains_video import BG, DIM, FPS, NAV2, OURS, TEXT, font  # noqa: E402

BAD, GOOD = (255, 77, 90), (62, 207, 142)
DRIVE_STEP, CLIMB_STEP = 8, 1  # 1/30 s from picture to picture
LATE, START_K = 73.0, 6


def data(d, stack):
    argv, sys.argv = sys.argv, ["x", "drawn", os.devnull]
    sys.path.insert(0, os.path.join(stack, "scripts/ros2"))
    import stairs_nav2 as sn

    sys.argv = argv
    lines = lambda n: [json.loads(q) for q in open(os.path.join(d, n))]  # noqa: E731

    def tops(name):
        rows = open(name).read().split("\n")
        x0, y0 = (float(v) for v in rows[0].split(":")[1].split())
        z = [[float(v) for v in q.split()] for q in rows[2:] if q]
        high = max(map(max, z)) - 0.01
        return [[round(x0 + 0.1 * i + 0.05, 2), round(y0 + 0.1 * j + 0.05, 2), v] for j, row in enumerate(z) for i, v in enumerate(row) if v < high]

    def start(frames, way):
        """When `way` began on the frames' clock: where they agree best."""
        at = lambda t: way[min(len(way) - 1, max(0, round(t * 30)))]  # noqa: E731
        some = frames[::7]
        return min((sum(math.dist((q["x"], q["y"]), at(q["t"] - t0)[1:3]) for q in some), t0) for t0 in (frames[0]["t"] + 0.05 * k for k in range(240)))[1]

    def pictures(way, frames, t0, step, n, more):
        out, times = [], [q["t"] - t0 for q in frames]
        for i in range(n):
            t = step * (i + 1) / 30
            _, x, y, th = way[min(len(way) - 1, round(t * 30))]
            k = max((k for k, s in enumerate(times) if s <= t), default=0)
            q = frames[k]
            c, s = math.cos(q["yaw"]), math.sin(q["yaw"])
            z = sn.ground(q["x"], q["y"]) + 0.3
            pts = [[round(q["x"] + c * a - s * b, 2), round(q["y"] + s * a + c * b, 2), round(e + z, 2)] for a, b, e in q["points"] if math.hypot(a, b, e) < 6 and e + z < 1.7]
            rise = (sn.ground(x + 0.3, y) - sn.ground(x - 0.3, y)) / 0.6 * math.cos(th)
            out.append({"robot": [x, y, sn.ground(x, y), th, rise if abs(rise) < 0.5 else 0], "points": pts, "plan": [], "people": [], **more(k, t)})
        return out

    # By hand: the drive again, without ROS.
    class Sim:
        t, pose, way = 0.0, None, []

        def step(self, _):
            if self.pose:
                self.way.append([self.t, *self.pose])
            self.t += sn.DT

    os.environ["STAIRS_DRIVE"] = str(LATE + 1)
    sim = Sim()
    sn.drive(sim, sn.people_at())
    way = [[k / 30, *min(sim.way, key=lambda q: abs(q[0] - k / 30))[1:]] for k in range(int(sim.t * 30))]
    frames = [q for q in lines("drive.jsonl") if q.get("points")]
    t0 = start(frames, way)
    cuts = sorted((int(q.split(".")[1]), q) for q in os.listdir(os.path.join(d, "maps")) if "." in q)
    maps = [tops(os.path.join(d, "maps", q)) for _, q in cuts]
    then = lambda k, t: {"map": max((i for i, (at, _) in enumerate(cuts) if at <= t0 + t), default=0)}  # noqa: E731
    n = int(way[-1][0] * 30 / DRIVE_STEP)
    json.dump({"maps": maps, "pictures": pictures(way, frames, t0, DRIVE_STEP, n, then)}, open(os.path.join(d, "drive.map.json"), "w"))
    json.dump({"there": False, "time_s": None, "trace": way[::2]}, open(os.path.join(d, "drive.0.json"), "w"))

    # By itself.
    run = json.load(open(os.path.join(d, "run.trace")))
    tr = run["trace"]

    def between(t):
        k = next((k for k, q in enumerate(tr) if q[0] >= t), len(tr) - 1)
        a, b = tr[max(0, k - 1)], tr[k]
        u = 0 if b[0] <= a[0] else min(1, max(0, (t - a[0]) / (b[0] - a[0])))
        turn = math.remainder(b[3] - a[3], math.tau)
        return [t, a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2]), a[3] + u * turn]

    way = [between(k / 30) for k in range(int(tr[-1][0] * 30))]
    both, replies = [], iter(lines("run.replies"))
    for q in lines("run.jsonl"):
        if "t" in q:
            both.append((q, next(replies)))
    both = [b for b in both if b[0].get("points")]
    frames = [b[0] for b in both]
    # It stands still till it is told where to go.
    t0 = start(frames, way)
    on = lambda x, y, up=0.0: [round(x, 2), round(y, 2), round(sn.ground(x, y) + up, 2)]  # noqa: E731

    def then(k, t):
        plan = next((q[4] for q in reversed(tr) if q[0] <= t), [])
        return {"map": 0, "people": [on(*q[:2]) for q in both[k][1]["tracks"]], "plan": [on(*p, 0.08) for p in plan]}

    n = int(tr[-1][0] * 30 / CLIMB_STEP)
    json.dump({"maps": [maps[-1]], "pictures": pictures(way, frames, t0, CLIMB_STEP, n, then)}, open(os.path.join(d, "climb.map.json"), "w"))
    json.dump({"there": run["there"], "time_s": run["time_s"], "trace": [q[:4] for q in tr]}, open(os.path.join(d, "climb.0.json"), "w"))
    print("drive from", t0, "pictures", n)


# Whose; starts, up at the loft, touching someone (robot-autonomy's
# results/stairs_mid360_ros2.txt and stairs_nav2.txt).
ROWS = [("This, on heights it made itself", OURS, 100, 100, 2), ("This, on the exact heights", TEXT, 100, 100, 4),
        ("Nav2, the map its laser makes", NAV2, 20, 0, 0), ("Nav2, drawn map, laser ignored", NAV2, 20, 20, 20)]
LINES = ["Nav2 had a level laser, this a Mid-360 on its back; Nav2 has no map of heights.",
         "The real ROS 2 nodes, a simulated building and robot. Not tried on a real one."]
LINES_TALL = ["Nav2 had a level laser, this a Mid-360 on", "its back; Nav2 has no map of heights.", "", "The real ROS 2 nodes, a simulated building", "and robot. Not tried on a real one."]
HOLD_S, END_S, CARD_S = 2.0, 1.2, 7.0


def frames(tall, d):
    size = (720, 1280) if tall else (1280, 720)
    w, h = (700, 437) if tall else (632, 395)
    at = [(10, 180), (10, 180 + h + 62)] if tall else [(6, 176), (642, 176)]

    def picture(name, i, title, labels, foot, corner, good=False):
        img = Image.new("RGB", size, BG)
        c = ImageDraw.Draw(img)
        for k, line in enumerate(title if tall else [" ".join(title)]):
            c.text((14, 14 + 48 * k), line, font=font(40 if tall else 46), fill=TEXT)
        for of, words, hue, (x, y) in zip((name, name + ".map"), labels, (DIM, OURS), at):
            img.paste(Image.open(os.path.join(d, of, f"{i:04d}.jpg")).resize((w, h), Image.LANCZOS), (x, y))
            c.text((x + 4, y - 12), words, font=font(26), fill=hue, anchor="ls")
        x, y = at[0]
        c.text((x + w - 4, y - 12), corner, font=font(26), fill=GOOD if good else TEXT, anchor="rs")
        lines = foot if tall else [" ".join(foot)]
        for k, line in enumerate(lines):
            c.text((size[0] / 2, size[1] - (62 if tall else 74) + 36 * k), line, font=font(27, False), fill=DIM, anchor="mm")
        return img

    log = [json.load(open(os.path.join(d, n + ".json"))) for n in ("drive", "climb")]
    n = [len(os.listdir(os.path.join(d, q + ".map"))) for q in ("drive", "climb")]
    title, labels = ["1. Drive it round once,", "by hand"], ["The robot, by hand", "Heights: blue low, yellow high"]
    foot = ["A set route: it does not avoid people here,", "touches some, and leaves them off its map."]
    for i in range(n[0]):
        yield picture("drive", i, title, labels, foot, f"{(i + 1) * DRIVE_STEP / 30:.0f} s   x{DRIVE_STEP}")
    yield from [picture("drive", n[0] - 1, title, labels, ["That is the map it climbs on.", "Nobody drew it."], "done", True)] * int(HOLD_S * FPS)
    title, labels = ["2. Then it goes up", "by itself"], ["Up to the loft", "What it goes by"]
    foot = ["Red: people it sees by its 3D laser;", "green: its plan, renewed every 0.3 s"]
    for i in range(n[1]):
        t, contacts, _ = log[1][min(i, len(log[1]) - 1)]
        yield picture("climb", i, title, labels, foot, f"touched {contacts}x" if contacts else f"{t:.0f} s", False)
    up = "touched someone" if log[1][-1][1] else "up, touched no one"
    yield from [picture("climb", n[1] - 1, title, labels, foot, up, not log[1][-1][1])] * int(END_S * FPS)

    img = Image.new("RGB", size, BG)
    c = ImageDraw.Draw(img)
    c.text((size[0] / 2, 80 if tall else 60), "Up the stairs, among people", font=font(44), fill=TEXT, anchor="mm")
    xs = (470, 560, 650) if tall else (800, 950, 1110)
    for x, words in zip(xs, ("starts", "up", "touched\nsomeone")):
        c.multiline_text((x, 190 if tall else 145), words, font=font(20 if tall else 24), fill=DIM, anchor="mm", align="center")
    for k, (who, colour, *counts) in enumerate(ROWS):
        y = (280 + 120 * k) if tall else (215 + 74 * k)
        lines = who.split(", ", 1) if tall else [who]
        for j, line in enumerate(lines):
            c.text((24 if tall else 110, y + (j - (len(lines) - 1) / 2) * 34), line, font=font(26 if tall else 34), fill=colour, anchor="lm")
        for x, v, hue in zip(xs, counts, (DIM, GOOD if counts[1] == counts[0] else BAD, TEXT)):
            c.text((x, y), str(v), font=font(38 if tall else 46), fill=hue, anchor="mm")
    for k, line in enumerate(LINES_TALL if tall else LINES):
        c.text((size[0] / 2, (800 if tall else 545) + k * 38), line, font=font(28 if tall else 26, False), fill=DIM, anchor="mm")
    c.text((size[0] / 2, size[1] - 50), "rsasaki0109.github.io/robot-navigation", font=font(32), fill=OURS, anchor="mm")
    yield from [img] * int(CARD_S * FPS)


def main(argv):
    if argv[1] == "data":
        return data(argv[2], argv[3])
    out, d, tall = argv[1], argv[2], "--upright" in argv
    if "--still" in argv:
        k = int(float(argv[argv.index("--still") + 1]) * FPS)
        return next(f for i, f in enumerate(frames(tall, d)) if i == k).save(out, quality=88)
    ff = subprocess.Popen(
        ["ffmpeg", "-y", "-v", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "720x1280" if tall else "1280x720", "-r", str(FPS), "-i", "-",
         "-pix_fmt", "yuv420p", "-c:v", "libx264", "-crf", "26", "-preset", "slow", "-movflags", "+faststart", out], stdin=subprocess.PIPE)
    n = 0
    for f in frames(tall, d):
        ff.stdin.write(f.tobytes())
        n += 1
    ff.stdin.close()
    ff.wait()
    print(out, f"{n / FPS:.1f} s")


if __name__ == "__main__":
    main(sys.argv)
