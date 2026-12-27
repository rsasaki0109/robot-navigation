#!/usr/bin/env python3
"""The corridor with two-way traffic, or the crossroads, planning for where people will be (on
the robot's own laser) and round where they are now: one start, from the
pictures of
    export SCENE=flow SCAN=1 BEFORE=523.2
    MODE=forecast EYES=laser stairs.js film SITE DIR laser 26
    MODE=now EYES=told stairs.js film SITE DIR now 26

    python3 web/tools/flow_video.py OUT.mp4 DIR [--turn] [--upright] [--still S]

For --turn, the crossroads: SCENE=turn BEFORE=700, 15 s.
"""

import json
import os
import subprocess
import sys

from PIL import Image, ImageDraw

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pains_video import BG, DIM, FPS, NAV2, OURS, TEXT, font  # noqa: E402

BAD, GOOD = (255, 77, 90), (62, 207, 142)
SIDES = [
    ("now", "Where people are now", "as a costmap holds them, told exactly", NAV2),
    ("laser", "Where people will be", "found with its own laser", OURS),
]
NOW, WILL = "Where people are now", "Where people will be"
# What was measured: robot-autonomy's results/laser_elsewhere.txt.
FLOW = {
    "title": "Through a corridor full of people", "crop": (90, 270, 1830, 740), "of": 60, "dots": False,
    "rows": [(NOW, NAV2, 60, "21.7 s"), (WILL, OURS, 0, "24.9 s")],
    "lines": ["All got there. People walk on and make way for nobody.", "Shown: the start nearest the medians. Same planner twice, in simulation: not Nav2 itself."],
    "tall": ["All got there. People walk on and make", "way for nobody. Shown: the start nearest", "the medians. Same planner twice, in", "simulation: not Nav2 itself."],
}
TURN = {
    "title": "Across, then past someone coming", "crop": (90, 345, 1830, 815), "of": 240, "dots": True,
    "rows": [(NOW, NAV2, 152, "12.8 s"), (WILL, OURS, 8, "13.0 s")],
    "lines": ["All 152 touched the one in the corridor beyond. The 8: that one 5 times, the one who turns 3 times.",
              "Shown: the start at the medians. Same planner twice, in simulation: not Nav2 itself."],
    "tall": ["All 152 touched the one in the corridor", "beyond. The 8: that one 5 times, the one", "who turns 3 times. Shown: the start at the", "medians. Same planner twice, in", "simulation: not Nav2 itself."],
}
CARD_S = 6.0
FLASH = 12  # pictures a touch stays marked


def frames(tall, d, scene):
    size = (720, 1280) if tall else (1280, 720)
    logs = {s[0]: json.load(open(os.path.join(d, s[0] + ".json"))) for s in SIDES}
    x0, y0, x1, y1 = (235, 215, 1675, 960) if tall else scene["crop"]
    w = 708 if tall else 1000
    h = round(w * (y1 - y0) / (x1 - x0))
    x = (size[0] - w) // 2
    ys = (200, 200 + h + 150) if tall else (102, 102 + h + 44)
    n = len(logs["now"])
    ends = max(next((i for i, r in enumerate(log) if r[2] is not None), n - 1) for log in logs.values())
    for k in range(min(n, ends + FPS // 2) * FPS // 15):
        i = k * 15 // FPS
        img = Image.new("RGB", size, BG)
        c = ImageDraw.Draw(img)
        c.text((x + 4, 14), scene["title"], font=font(38 if tall else 40), fill=TEXT)
        for (name, who, how, colour), y in zip(SIDES, ys):
            _, contacts, there = logs[name][i]
            pic = Image.open(os.path.join(d, name, f"{i:04d}.jpg"))
            img.paste(pic.crop((x0, y0, x1, y1)).resize((w, h), Image.LANCZOS), (x, y))
            c.text((x + 4, y - 10 - (30 if tall else 0)), who, font=font(28), fill=colour, anchor="ls")
            at = (x + 4, y - 10) if tall else (x + 14 + c.textlength(who, font=font(28)), y - 10)
            c.text(at, how, font=font(22, False), fill=DIM, anchor="ls")
            touching = contacts > logs[name][max(0, i - FLASH)][1]
            if touching:
                c.rectangle((x - 1, y - 1, x + w, y + h), outline=BAD, width=5)
            if there is not None:
                words = f"{there:.1f} s, touched " + (f"{contacts}×" if contacts else "no one")
            else:
                words = f"touched {contacts}×" if contacts else ""
            c.text((x + w - 4, y - 10 - (30 if tall else 0)), words, font=font(26), fill=BAD if contacts else GOOD, anchor="rs")
        c.text((size[0] / 2, size[1] - (60 if tall else 16)), "Blue: what its laser sees.  Red ring: someone it knows of.", font=font(22, False), fill=DIM, anchor="mm")
        yield img
    img = Image.new("RGB", size, BG)
    c = ImageDraw.Draw(img)
    of = scene["of"]
    head = f"Starts that touched\nsomeone, of {of}" if tall else f"Starts that touched someone, of {of}"
    c.multiline_text((size[0] / 2, 110 if tall else 60), head, font=font(46), fill=TEXT, anchor="mm", align="center")
    dots = scene["dots"]
    for k, (who, colour, m, s) in enumerate(scene["rows"]):
        left, right = (40, 640) if tall else (190, 1040)
        y = (240 if tall else 145) + k * (330 if tall else 210) if dots else (330 if tall else 220) + k * 120
        c.text((left, y), who, font=font(32 if tall else 40), fill=colour, anchor="lm")
        c.text((left, y + 38), f"{s} to get there, the median", font=font(24, False), fill=DIM, anchor="lm")
        c.text((right, y), str(m), font=font(70), fill=colour, anchor="mm")
        if dots:  # one for each start
            across = 30 if tall else 48
            step = 640 / across if tall else 900 / across
            for q in range(of):
                a, b = left + (q % across + 0.5) * step, y + 76 + q // across * step
                c.ellipse((a - step * 0.36, b - step * 0.36, a + step * 0.36, b + step * 0.36), fill=BAD if q < m else (58, 68, 84))
    for k, line in enumerate(scene["tall" if tall else "lines"]):
        y = (930 if tall else 565) + k * (38 if tall else 36) if dots else (700 if tall else 520) + k * 40
        c.text((size[0] / 2, y), line, font=font(28 if tall else 24 if dots else 26, False), fill=DIM, anchor="mm")
    c.text((size[0] / 2, size[1] - 60), "rsasaki0109.github.io/robot-navigation", font=font(32), fill=OURS, anchor="mm")
    yield from [img] * int(CARD_S * FPS)


def main(argv):
    out, d, tall = argv[1], argv[2], "--upright" in argv
    scene = TURN if "--turn" in argv else FLOW
    if "--still" in argv:
        k = int(float(argv[argv.index("--still") + 1]) * FPS)
        next(f for i, f in enumerate(frames(tall, d, scene)) if i == k).save(out)
        return
    ff = subprocess.Popen(
        ["ffmpeg", "-y", "-v", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "720x1280" if tall else "1280x720", "-r", str(FPS), "-i", "-",
         "-pix_fmt", "yuv420p", "-c:v", "libx264", "-crf", "25", "-preset", "slow", "-movflags", "+faststart", out], stdin=subprocess.PIPE)
    n = 0
    for f in frames(tall, d, scene):
        ff.stdin.write(f.tobytes())
        n += 1
    ff.stdin.close()
    ff.wait()
    print(out, f"{n / FPS:.1f} s")


if __name__ == "__main__":
    main(sys.argv)
