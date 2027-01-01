#!/usr/bin/env python3
"""Its odometry jumps in an office of rooms much alike: a robot notices, keeps
every place it may be in, walks to where they look different, and goes on to
its goal: one more run of start 45 of robot-autonomy's
results/stairs_mid360_ros2.txt, in 3D, and the counts of all.

    python3 web/tools/lost_video.py data DIR STACK
        In a shell with ROS 2 (for STACK/scripts/ros2/stairs_nav2.py), from
        a climb with STAIRS_WORLD=office STAIRS_LEAP=1: DIR/run.trace,
        STAIRS_TRACE's, DIR/frames, the node's BRAIN_FRAMES, and DIR/replies,
        the brain's to them: DIR/lost.json
    lost_film.js SITE DIR wide 1280x590; lost_film.js SITE DIR tall 720x960
    python3 web/tools/lost_video.py OUT.mp4 DIR [--upright] [--still S]
"""

import json
import math
import os
import subprocess
import sys

from PIL import Image, ImageDraw

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pains_video import BG, DIM, FPS, OURS, TEXT, font  # noqa: E402

BAD, GOOD, MAYBE = (255, 77, 90), (62, 207, 142), (190, 140, 255)
SLOW, FAST = 1 / 3, 1.5
WRONG = 0.3  # m off its place


def between(rows, t):
    """x, y, heading at t, of rows of (t, x, y, heading)."""
    k = next((k for k, q in enumerate(rows) if q[0] >= t), len(rows) - 1)
    a, b = rows[max(0, k - 1)], rows[k]
    u = 0 if b[0] <= a[0] else min(1, max(0, (t - a[0]) / (b[0] - a[0])))
    return [a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2]), a[3] + u * math.remainder(b[3] - a[3], math.tau)]


def walkers(ways, ends, now):
    """Everyone's x, y, heading and m/s at `now` of their `ways`, in its steps."""
    k, u = int(now), now - int(now)
    at = lambda k: ways[min(len(ways) - 1, max(0, k))]  # noqa: E731
    people = []
    for (ax, ay), (bx, by), end in zip(at(k), at(k + 1), ends):
        v = math.dist((ax, ay), (bx, by)) * 30
        # Which way it walks, also while it stands.
        step = next((q for q in ((at(k - j), at(k + 1 - j)) for j in range(400)) if math.dist(q[0][len(people)], q[1][len(people)]) > 1e-4), None)
        (cx, cy), (ex, ey) = (step[0][len(people)], step[1][len(people)]) if step else end[:2]
        people.append([ax + u * (bx - ax), ay + u * (by - ay), math.atan2(ey - cy, ex - cx), v])
    return people


def data(d, stack):
    os.environ["STAIRS_WORLD"] = "office"
    argv, sys.argv = sys.argv, ["x", "drawn", os.devnull]
    sys.path.insert(0, os.path.join(stack, "scripts/ros2"))
    import numpy as np
    import stairs_nav2 as sn

    sys.argv = argv
    run = json.load(open(os.path.join(d, "run.trace")))
    tr, k0 = run["trace"], run["start"]
    lines = lambda n: [json.loads(q) for q in open(os.path.join(d, n))]  # noqa: E731
    both = [(q["t"] - run["t0"], r) for q, r in zip([q for q in lines("frames") if "t" in q], lines("replies")) if "at" in r]
    leap = float(np.random.default_rng(5000 + k0).uniform(2, 8))
    lost = [t for t, r in both if r.get("lost")]
    ways = sn.people_at()

    # Each place it may be in, followed from reply to reply.
    follow = []
    for t, r in both:
        for x, y, th in r.get("may_be", []) if r.get("lost") else []:
            near = [f for f in follow if f[-1][0] < t and t - f[-1][0] < 0.35 and math.dist(f[-1][1:3], (x, y)) < 0.5 and abs(math.remainder(f[-1][3] - th, math.tau)) < 0.6]
            if near:
                min(near, key=lambda f: math.dist(f[-1][1:3], (x, y))).append((t, x, y, th))
            else:
                follow.append([(t, x, y, th)])
    believed = [(t, *r["at"]) for t, r in both if not r.get("lost")]

    def picture(t):
        x, y, th = between(tr, t)
        people = walkers(ways, sn.WORLD.people, (k0 * sn.APART_S + t) * 30)
        is_lost = lost[0] <= t <= lost[-1]
        shown = {"may": [], "wrong": [], "sure": []}
        if is_lost:
            for f in follow:
                a = min(1, (t - f[0][0]) / 0.15, (f[-1][0] + 0.25 - t) / 0.15)
                if len(f) > 1 and a > 0:
                    shown["may"].append([*between(f, t), a])
        else:
            # The last it said, carried on as the robot has gone since.
            s, *b = [q for q in believed if q[0] <= t][-1]
            if t >= leap > s:  # not yet a reply with the leap in it
                s, *b = next(q for q in believed if q[0] >= leap)
            o = between(tr, s)
            turn, dx, dy = b[2] - o[2], x - o[0], y - o[1]
            c, n = math.cos(turn), math.sin(turn)
            b = [b[0] + c * dx - n * dy, b[1] + n * dx + c * dy, th + turn, 1]
            shown["wrong" if math.dist(b[:2], (x, y)) > WRONG else "sure"].append(b)
        plan = next((q[4] for q in reversed(tr) if q[0] <= t), [])
        # A plan from where it only takes itself to be is not drawn.
        plan = plan if shown["sure"] else []
        if plan:
            k = min(range(len(plan)), key=lambda k: math.dist(plan[k], (x, y)))
            plan = [[x, y], *(q for q in plan[k:] if math.dist(q, (x, y)) > 0.3)]
        return {"robot": [t, x, y, th], "people": people, "plan": plan, **shown}

    end, a, b = tr[-1][0], leap - 0.3, lost[-1] + 0.4
    t, pictures = 0.0, []
    while t < end:
        ease = lambda u: (lambda u: u * u * (3 - 2 * u))(min(1, max(0, u)))  # noqa: E731
        near = ease((t - a + 1.5) / 1.5) * (1 - ease((t - b) / 3))
        speed = SLOW if a <= t < b else 1 if t < a else FAST
        pictures.append({**picture(t), "near": near, "speed": speed, "phase": "before" if t < leap else "after" if t > lost[-1] else "lost" if t >= lost[0] else "unaware"})
        t += speed / FPS
    w = sn.WORLD
    world = {"size": w.size, "loft": w.loft, "up": w.up, "flight": w.flight, "boxes": w.boxes, "goal": w.goal}
    json.dump({"world": world, "pictures": pictures, "there": run["there"], "contacts": run["contacts"], "leap": leap, "lost": [lost[0], lost[-1]]}, open(os.path.join(d, "lost.json"), "w"))
    phases = [q["phase"] for q in pictures]
    print(len(pictures), {p: phases.index(p) for p in dict.fromkeys(phases)}, "leap", round(leap, 2), "lost", lost[0], lost[-1], "most places", max(len(q["may"]) for q in pictures))


# Building; reached the goal and touched someone, of 33 starts with a jump;
# reached it of 33 without (robot-autonomy's results/stairs_mid360_ros2.txt).
ROWS = [("Office, rooms alike", 33, 5, "33"), ("Hall", 33, 1, "33"), ("House", 31, 2, "32"), ("Room with a loft", 33, 3, "-")]
NOTES = ["33 starts each. In the office it is right again after 0.8 s (median),", "17 s at worst. Before this change: 1 of 33 there (other starts).",
         "The real ROS 2 nodes; a simulated building, robot and people. Not tried on a real robot."]
NOTES_TALL = ["33 starts each. In the office it is right", "again after 0.8 s (median), 17 s at worst.", "Before this change: 1 of 33 there (other starts).", "",
              "The real ROS 2 nodes; a simulated building,", "robot and people. Not tried on a real robot."]
OPEN_S, END_S, CARD_S = 2.5, 1.5, 7.0
SAY = {
    "before": (("Eight rooms that look alike", "It knows where it is, and goes to the blue goal"), TEXT),
    "unaware": (("Its odometry jumps", "Red: where it now takes itself to be"), BAD),
    "lost": (("It notices: \"I am lost\"", "Purple: every place it may be in. It walks to where they differ"), MAYBE),
    "after": (("Only one is left: it knows again", "And goes on to its goal, up the steps"), GOOD),
}


def frames(tall, d):
    size = (720, 1280) if tall else (1280, 720)
    log = json.load(open(os.path.join(d, "lost.json")))
    view, top, high = ("tall", 180, 960) if tall else ("wide", 130, 590)

    def picture(i, last=False):
        q = log["pictures"][i]
        img = Image.new("RGB", size, BG)
        img.paste(Image.open(os.path.join(d, view, f"{i:04d}.jpg")).resize((size[0], high), Image.LANCZOS), (0, top))
        c = ImageDraw.Draw(img)
        (head, line), hue = SAY[q["phase"]]
        if last:
            head, line, hue = "At its goal", f"{q['robot'][0]:.0f} s, touched no one" if not log["contacts"] else f"touched someone {log['contacts']}x", GOOD
        c.text((20, 16), head, font=font(40 if tall else 46), fill=hue)
        parts = line.split(". ", 1) if tall else [line]
        for k, part in enumerate(parts):
            c.text((20, (74 if tall else 80) + 38 * k), part, font=font(27 if tall else 28, False), fill=TEXT)
        speed = {SLOW: "slowed 3x", 1: "", FAST: "x1.5"}[q["speed"]]
        words = f"{q['robot'][0]:.1f} s   {speed}".strip()
        c.text((size[0] - 20, size[1] - 40 if tall else 26), words, font=font(28), fill=DIM, anchor="rm" if tall else "ra")
        if q["phase"] == "lost" and not last:
            n = sum(p[3] > 0.5 for p in q["may"])
            words = f"may be in {n} place{'s' if n != 1 else ''}"
            c.text((20, size[1] - 40) if tall else (size[0] - 20, 80), words, font=font(30), fill=MAYBE, anchor="lm" if tall else "ra")
        return img

    n = len(log["pictures"])
    yield from [picture(0)] * int(OPEN_S * FPS)
    for i in range(n):
        yield picture(i)
    yield from [picture(n - 1, True)] * int(END_S * FPS)

    img = Image.new("RGB", size, BG)
    c = ImageDraw.Draw(img)
    c.text((size[0] / 2, 80 if tall else 60), "Its odometry jumps on the way" if tall else "Its odometry jumps on the way: does it still get there?", font=font(40), fill=TEXT, anchor="mm")
    xs = (400, 520, 645) if tall else (680, 880, 1100)
    for x, words in zip(xs, ("got there", "touched\nsomeone", "got there,\nno jump")):
        c.multiline_text((x, 200 if tall else 145), words, font=font(20 if tall else 24), fill=DIM, anchor="mm", align="center")
    for k, (who, there, hit, calm) in enumerate(ROWS):
        y = (290 + 100 * k) if tall else (215 + 70 * k)
        c.text((24 if tall else 130, y), who, font=font(26 if tall else 34), fill=OURS, anchor="lm")
        for x, v, hue in zip(xs, (str(there), str(hit), calm), (GOOD if there == 33 else TEXT, TEXT, DIM)):
            c.text((x, y), v, font=font(38 if tall else 44), fill=hue, anchor="mm")
    for k, line in enumerate(NOTES_TALL if tall else NOTES):
        c.text((size[0] / 2, (760 if tall else 515) + k * 38), line, font=font(28 if tall else 26, False), fill=DIM, anchor="mm")
    c.text((size[0] / 2, size[1] - 45), "rsasaki0109.github.io/robot-navigation", font=font(32), fill=OURS, anchor="mm")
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
