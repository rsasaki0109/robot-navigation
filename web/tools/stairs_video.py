#!/usr/bin/env python3
"""The stairs to a loft, the real Nav2 told three ways and this planner, from
the pictures `stairs.js film` made in DIR (seen, drawn, blind, laser).

    python3 web/tools/stairs_video.py OUT.mp4 DIR [--upright] [--still S]
"""

import json
import os
import subprocess
import sys

from PIL import Image, ImageDraw

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pains_video import BG, DIM, FPS, NAV2, OURS, TEXT, font  # noqa: E402

BAD, GOOD = (255, 77, 90), (62, 207, 142)
# Name, who, its colour, when it gave up (s), and of 20 starts: up at the
# loft, touching someone (robot-autonomy's results/stairs_nav2.txt).
SIDES = [("seen", "Nav2, the map its laser makes", NAV2, 15.1, 0, 0), ("drawn", "Nav2, stairs drawn free by hand", NAV2, 34.8, 0, 18),
         ("blind", "Nav2, drawn map, laser ignored", NAV2, None, 20, 20), ("laser", "This planner, the same laser", OURS, None, 20, 1)]
# Not shown, on the card: `stairs.js film ... ours`, or the live demo.
TOLD = ("ours", "This planner, told where people are", OURS, None, 20, 0)
CARD_S = 9.0


def status(name, gave_up, t, contacts, arrived):
    if arrived is not None:
        return f"up in {arrived:.0f} s, " + (f"touched {contacts}×" if contacts else "touched no one"), BAD if contacts else GOOD
    if gave_up and t >= gave_up:
        return "gave up", BAD
    if contacts:
        return f"touched {contacts}×", BAD
    return ("no way there" if name == "seen" and t > 1 else ""), BAD


def frames(tall, d):
    size = (720, 1280) if tall else (1280, 720)
    logs = {s[0]: json.load(open(os.path.join(d, s[0] + ".json"))) for s in SIDES}
    w, h = (590, 268) if tall else (630, 287)
    at = [(65, 92 + k * 298) for k in range(4)] if tall else [(6, 84), (644, 84), (6, 410), (644, 410)]
    n = len(logs["laser"])
    for i in range(n):
        img = Image.new("RGB", size, BG)
        c = ImageDraw.Draw(img)
        c.text((at[0][0] + 4, 8), "Up the stairs, among people", font=font(34), fill=TEXT)
        c.text((size[0] - at[0][0] - 4, 16), f"{logs['laser'][i][0]:.0f} s   x2", font=font(24), fill=DIM, anchor="ra")
        for (name, who, colour, gave_up, _, _), (x, y) in zip(SIDES, at):
            t, contacts, arrived = logs[name][i]
            pic = Image.open(os.path.join(d, name, f"{i:04d}.jpg")).crop((58, 46, 902, 46 + round(844 * h / w))).resize((w, h), Image.LANCZOS)
            img.paste(pic, (x, y))
            c.text((x + 4, y - 10), who, font=font(23), fill=colour, anchor="ls")
            if gave_up and t > gave_up:  # what came after it gave up is not counted
                contacts = max(q[1] for q in logs[name] if q[0] <= gave_up)
            words, hue = status(name, gave_up, t, contacts, arrived)
            c.text((x + w - 4, y - 10), words, font=font(23), fill=hue, anchor="rs")
        yield img
    img = Image.new("RGB", size, BG)
    c = ImageDraw.Draw(img)
    a, b, x0, y = (500, 640, 24, 210) if tall else (870, 1100, 70, 170)
    c.text((size[0] / 2, 60), "Of 20 starts each", font=font(44), fill=TEXT, anchor="mm")
    for x, words in ((a, "up at\nthe loft"), (b, "touched\nsomeone")):
        c.multiline_text((x, y - 50), words, font=font(24), fill=DIM, anchor="mm", align="center")
    step = 100 if tall else 70
    for k, (_, who, colour, _, up, hit) in enumerate([*SIDES, TOLD]):
        yy = y + 40 + k * step
        c.text((x0, yy), who, font=font(25 if tall else 32), fill=colour, anchor="lm")
        c.text((a, yy), str(up), font=font(48), fill=GOOD if up == 20 else BAD, anchor="mm")
        c.text((b, yy), str(hit), font=font(48), fill=TEXT, anchor="mm")
    lines = ["With nobody about, its laser still stops it at the stairs (0 of 3); ignored, it climbs (3 of 3).",
             "100 further starts: this planner touched someone in 12 on its laser, in 1 told where people are.",
             "Simulated. This planner has the ground's height as its map, and can walk sideways."]
    if tall:
        lines = ["With nobody about, its laser still stops it", "at the stairs (0 of 3); ignored, it climbs (3 of 3).", "", "100 further starts: this planner touched someone", "in 12 on its laser, in 1 told where people are.", "",
                 "Simulated. This planner has the ground's height", "as its map, and can walk sideways."]
    for k, line in enumerate(lines):
        c.text((size[0] / 2, (760 if tall else 550) + k * 36), line, font=font(25 if tall else 23, False), fill=DIM, anchor="mm")
    c.text((size[0] / 2, size[1] - 48), "rsasaki0109.github.io/robot-navigation", font=font(30), fill=OURS, anchor="mm")
    yield from [img] * int(CARD_S * FPS)


def main(argv):
    out, d, tall = argv[1], argv[2], "--upright" in argv
    if "--still" in argv:
        k = int(float(argv[argv.index("--still") + 1]) * FPS)
        next(f for i, f in enumerate(frames(tall, d)) if i == k).save(out)
        return
    ff = subprocess.Popen(
        ["ffmpeg", "-y", "-v", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "720x1280" if tall else "1280x720", "-r", str(FPS), "-i", "-",
         "-pix_fmt", "yuv420p", "-c:v", "libx264", "-crf", "25", "-preset", "slow", "-movflags", "+faststart", out], stdin=subprocess.PIPE)
    for f in frames(tall, d):
        ff.stdin.write(f.tobytes())
    ff.stdin.close()
    ff.wait()


if __name__ == "__main__":
    main(sys.argv)
