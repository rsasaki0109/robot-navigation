#!/usr/bin/env python3
"""A hole in the floor that is not on the map: looking only from its back, the
robot fell in just over the head of the stairs; now it puts its nose down to
look and goes round, or stops where there is no way round. Three climbs in 3D,
and the counts of all in robot-autonomy's results/stairs_mid360_ros2.txt.

The start, 255 in the house, was picked as one where it falls in without
looking, and had a part in making the looking. Each take is the first recorded of its version.

    python3 web/tools/hole_video.py data DIR STACK WORLD
        In a shell with ROS 2 (for STACK/scripts/ros2/stairs_nav2.py), from
        climbs with STAIRS_WORLD=WORLD: STAIRS_HOLE=open without --nod in
        DIR/before, with --nod 0.35 in DIR/now, and =shut with it in DIR/shut,
        each with run.trace (STAIRS_TRACE's), frames (the node's BRAIN_FRAMES)
        and replies (the brain's to them): DIR/*/lost.json
    lost_film.js SITE DIR/TAKE wide 1280x590; ... tall 720x960, for each take
    python3 web/tools/hole_video.py OUT.mp4 DIR [--upright] [--still S]
"""

import json
import math
import os
import subprocess
import sys

from PIL import Image, ImageDraw

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lost_video import BAD, GOOD, between, walkers  # noqa: E402
from pains_video import BG, DIM, FPS, OURS, TEXT, font  # noqa: E402

TAKES = ("before", "now", "shut")
FALL_S = 0.8


def data(d, stack, world):
    os.environ["STAIRS_WORLD"] = world
    argv, sys.argv = sys.argv, ["x", "drawn", os.devnull]
    sys.path.insert(0, os.path.join(stack, "scripts/ros2"))
    import stairs_nav2 as sn

    sys.argv = argv
    ease = lambda u: (lambda u: u * u * (3 - 2 * u))(min(1, max(0, u)))  # noqa: E731
    w = sn.WORLD
    for take in TAKES:
        here = os.path.join(d, take)
        run = json.load(open(os.path.join(here, "run.trace")))
        tr, hole = run["trace"], run["hole"]
        lines = lambda n: [json.loads(q) for q in open(os.path.join(here, n))]  # noqa: E731
        both = [(q["t"] - run["t0"], r) for q, r in zip([q for q in lines("frames") if "t" in q], lines("replies"))]
        ends = sn.kept_off(w.people, hole)
        ways = sn.people_at(ends)
        end = tr[-1][0]
        off = lambda x, y: math.hypot(max(hole[0] - x, 0, x - hole[2]), max(hole[1] - y, 0, y - hole[3]))  # noqa: E731
        level = sn.ground((hole[0] + hole[2]) / 2, (hole[1] + hole[3]) / 2)
        seen = next((t for t, r in both if r.get("drops")), math.inf)
        past = max((q[0] for q in tr if off(q[1], q[2]) < 0.9), default=math.inf)
        # When it last came near it before seeing it (it may have passed below).
        far = max((q[0] for q in tr if q[0] < min(seen, end) and off(q[1], q[2]) >= 2.2), default=0)
        near = next((q[0] for q in tr if q[0] > far), end - 3)
        # Its nose, as the simulation turns it: to where it is asked, at 1 rad/s.
        noses, nod = [], 0.0
        for k in range(round(end * 100) + 1):
            asked = next((r["nod"] for t, r in reversed(both) if t <= k / 100 and "nod" in r), 0.0) if k % 5 == 0 else asked
            nod += max(-0.01, min(0.01, asked - nod))
            noses.append(nod)

        def picture(t):
            x, y, th = between(tr, t)
            plan = next((q[4] for q in reversed(tr) if q[0] <= t), [])
            if plan:
                k = min(range(len(plan)), key=lambda k: math.dist(plan[k], (x, y)))
                plan = [[x, y], *(q for q in plan[k:] if math.dist(q, (x, y)) > 0.3)]
            nod = noses[min(len(noses) - 1, max(0, round(t * 100)))]
            # How near before it the lowest beam meets the floor there.
            gx = (sn.ground(x + 0.3, y) - sn.ground(x - 0.3, y)) / 0.6
            gx = (gx if abs(gx) < 0.5 else 0.0) * math.cos(th)
            low = sn.NOSE_DOWN + math.radians(7) + nod - math.atan(gx)
            high = sn.ground(x, y) + sn.BODY + sn.MOUNT[2] - sn.ground(x + 0.6 * math.cos(th), y + 0.6 * math.sin(th))
            blind = min(1.8, sn.MOUNT[0] + high / math.tan(low)) if low > 0.05 else 1.8
            return {"robot": [t, x, y, th], "people": walkers(ways, ends, (run["start"] * sn.APART_S + t) * 30), "plan": plan, "nod": nod,
                    "blind": blind if off(x, y) < 2.2 and sn.ground(x, y) > level - 0.2 else 0, "drops": next((r.get("drops", []) for s, r in reversed(both) if s <= t), []), "may": [], "wrong": [], "sure": []}

        # From when, and slowed to half from when to when.
        first = near - 6
        t, a, b = {"before": (first, near, end), "now": (first, near, min(past, seen + 3)), "shut": (near - 3, near, seen + 1.5)}[take]
        pictures = []
        while t < min(end, seen + 5 if take == "shut" else end):
            speed = 0.5 if a <= t < b else 1 if t < past or take == "shut" else 2
            p = picture(t)
            phase = "past" if t > past and take == "now" else "sees" if t >= seen else "looks" if p["nod"] > 0.05 and t >= near else "climbs" if t >= near else "walks"
            p = {**p, "near": ease((t - first) / 4) * (1 - ease((t - past) / 3) if take == "now" else 1), "speed": speed, "phase": phase}
            pictures.append(p)
            t += speed / FPS
        if run["fell"]:
            n = round(FALL_S * FPS)
            pictures += [{**picture(end), "plan": [], "blind": 0, "near": 1, "speed": 0.5, "phase": "falls", "fall": (k + 1) / n} for k in range(n)]
        scene = {"size": w.size, "loft": w.loft, "up": w.up, "flight": w.flight, "boxes": w.boxes, "goal": w.goal, "hole": hole,
                 "near": [(hole[0] + hole[2]) / 2 + (0.6 if w.flight[4] == "-x" else -0.6), (w.flight[1] + w.flight[3]) / 2]}
        json.dump({"world": scene, "pictures": pictures, **{k: run[k] for k in ("there", "fell", "contacts", "closest_m")}}, open(os.path.join(here, "lost.json"), "w"))
        print(take, len(pictures), f"{len(pictures) / FPS:.1f} s", "near", near, "first seen", round(seen, 1), "past", past, "end", end, "contacts", run["contacts"])


# Fell in, of how many climbs (robot-autonomy's
# results/stairs_mid360_ros2.txt): four buildings together.
COLUMNS = ("no notice", "keeps off", "looks down")
ROWS = [("A hole with a way round", "12 of 44", "4 of 100", "0 of 100"), ("A trench from wall to wall", "40 of 44", "5 of 100", "0 of 100")]
NOTES = ["With a way round it got to its goal in 96 of 100. No hole: one false alarm in 200.",
         "With no hole it touched someone in 11 of 200 climbs, and in 6 without looking: that can be chance.",
         "It can still fall in: once in 36 on starts picked as hard. This one was picked to show a fall.",
         "The real ROS 2 node; a simulated building, robot and people. Not tried on a real robot."]
NOTES_TALL = ["With a way round it got to its goal in", "96 of 100. No hole: one false alarm in 200.", "", "With no hole it touched someone in 11 of", "200 climbs, and in 6 without looking:", "that can be chance.", "",
              "It can still fall in: once in 36 on starts", "picked as hard. This one shows a fall.", "", "The real ROS 2 node; a simulated building,", "robot and people. Not tried on a real robot."]
OPEN_S, END_S, CARD_S = 1.5, 1.8, 7.0
SAY = {
    ("before", "walks"): ("A hole that is not on the map", "Green: its plan. It keeps off holes that it sees", TEXT),
    ("before", "climbs"): ("As it climbs, it looks over the floor", "Orange: floor before its feet that its laser does not see", TEXT),
    ("before", "falls"): ("It never saw the hole: it falls in", "", BAD),
    ("now", "walks"): ("Now: the same start, the same hole", "", TEXT),
    ("now", "climbs"): ("Now: the same start, the same hole", "Orange: floor before its feet that its laser does not see", TEXT),
    ("now", "looks"): ("It puts its nose down to look", "Orange: floor before its feet that its laser does not see", OURS),
    ("now", "sees"): ("There is no floor there", "Red: where its laser sees under the floor. It plans round it", BAD),
    ("now", "past"): ("Round it, and on to its goal", "", GOOD),
    ("shut", "walks"): ("And with no way round?", "A trench from wall to wall, not on the map either", TEXT),
    ("shut", "climbs"): ("And with no way round?", "A trench from wall to wall, not on the map either", TEXT),
    ("shut", "looks"): ("It puts its nose down to look", "Orange: floor before its feet that its laser does not see", OURS),
    ("shut", "sees"): ("It sees the trench", "Red: where its laser sees under the floor", BAD),
}


def frames(tall, d):
    size = (720, 1280) if tall else (1280, 720)
    view, top, high = ("tall", 180, 960) if tall else ("wide", 130, 590)

    def picture(take, log, i, last=False):
        q = log["pictures"][i]
        img = Image.new("RGB", size, BG)
        img.paste(Image.open(os.path.join(d, take, view, f"{i:04d}.jpg")).resize((size[0], high), Image.LANCZOS), (0, top))
        c = ImageDraw.Draw(img)
        head, line, hue = SAY[take, q["phase"]]
        touched = f"touched someone {log['contacts']}x" if log["contacts"] else "touched no one"
        if last and take == "now":
            head, line, hue = "At its goal", f"{q['robot'][0]:.0f} s, {touched}", GOOD
        if last and take == "shut":
            head, line, hue = "No way round: it stops before it", "And says so. It touched someone once, before this clip" if log["contacts"] else "And says so", GOOD
        c.text((20, 16), head, font=font(36 if tall else 46), fill=hue)
        for k, part in enumerate(line.split(". ", 1) if tall else [line]):
            c.text((20, (74 if tall else 80) + 38 * k), part, font=font(27 if tall else 28, False), fill=TEXT)
        speed = {0.5: "slowed 2x", 1: "", 2: "x2"}[q["speed"]]
        c.text((size[0] - 20, size[1] - 40 if tall else 26), f"{q['robot'][0]:.1f} s   {speed}".strip(), font=font(28), fill=DIM, anchor="rm" if tall else "ra")
        return img

    for take in TAKES:
        log = json.load(open(os.path.join(d, take, "lost.json")))
        n = len(log["pictures"])
        yield from [picture(take, log, 0)] * int(OPEN_S * FPS)
        for i in range(n):
            yield picture(take, log, i)
        yield from [picture(take, log, n - 1, True)] * int(END_S * FPS)

    img = Image.new("RGB", size, BG)
    c = ImageDraw.Draw(img)
    c.text((size[0] / 2, 80 if tall else 60), "Holes that are not on the map" if tall else "Holes that are not on the map: how often it fell in", font=font(40), fill=TEXT, anchor="mm")
    if tall:
        c.text((size[0] / 2, 135), "how often it fell in", font=font(28, False), fill=DIM, anchor="mm")
    xs = (350, 490, 635) if tall else (690, 890, 1110)
    for x, words in zip(xs, COLUMNS):
        c.text((x, 210 if tall else 145), words, font=font(22 if tall else 26), fill=DIM, anchor="mm")
    for k, (what, *counts) in enumerate(ROWS):
        y = (300 + 110 * k) if tall else (225 + 85 * k)
        words = what.replace(" with ", "\nwith ").replace(" from ", "\nfrom ") if tall else what
        c.multiline_text((24 if tall else 60, y), words, font=font(24 if tall else 32), fill=OURS, anchor="lm")
        for x, v, hue in zip(xs, counts, (BAD, BAD, GOOD)):
            c.text((x, y), v, font=font(26 if tall else 40), fill=hue, anchor="mm")
    for k, line in enumerate(NOTES_TALL if tall else NOTES):
        c.text((size[0] / 2, (560 if tall else 440) + k * 38), line, font=font(28 if tall else 26, False), fill=DIM, anchor="mm")
    c.text((size[0] / 2, size[1] - 45), "rsasaki0109.github.io/robot-navigation", font=font(32), fill=OURS, anchor="mm")
    yield from [img] * int(CARD_S * FPS)


def main(argv):
    if argv[1] == "data":
        return data(*argv[2:5])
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
