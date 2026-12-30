#!/usr/bin/env python3
"""Leaning back to look up the stairs, beside the level laser: one start, from
the pictures `SCAN=1 BEFORE=429.7 stairs.js film SITE DIR laser|look 18` made,
of the runs start 82 of the 100 left (`stairs_laser laser|look OUT 100 290.3 DIR`).

    python3 web/tools/look_video.py OUT.mp4 DIR [--dome] [--upright] [--still S]

--dome: a 3D laser beside the level one, from the pictures `MODE=forecast
EYES=laser|dome SCAN=1 BEFORE=5179.6 stairs.js film SITE DIR laser|dome 20` made
(start 99 from 5011.3 s, of the 200 in laser_elsewhere.txt).
"""

import json
import os
import subprocess
import sys

from PIL import Image, ImageDraw

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pains_video import BG, DIM, FPS, NAV2, OURS, TEXT, font  # noqa: E402

BAD, GOOD = (255, 77, 90), (62, 207, 142)
SIDES = [("laser", "Laser level", NAV2), ("look", "Leans back to look", OURS)]
SAW, HIT = 90, 115  # pictures: on the stairs; the touch
# Who comes down, in the picture at SAW.
WHO = (1092, 345)
# Of the 100 starts from 290.3 s on (robot-autonomy's results/stairs_nav2.txt).
ROWS = [("Laser level", NAV2, 12), ("Leans back to look", TEXT, 5), ("and looks twice for a safe way", OURS, 2)]
TITLE, OF = "Who is coming down the stairs?", 100
LINES = ["All reached the loft, on the same 2D laser as Nav2's.", "Simulated; its sense of its own tilt is half a degree off."]
LINES_TALL = ["All reached the loft, on the same", "2D laser as Nav2's. Simulated; its sense", "of its own tilt is half a degree off."]
if "--dome" in sys.argv:
    SIDES = [("laser", "Laser level", NAV2), ("dome", "3D laser on its back", OURS)]
    SAW, HIT, OF = 93, 124, 200
    WHO = (1187, 315)
    ROWS = [("Laser level", NAV2, 24), ("Leans back to look", TEXT, 4), ("3D laser on its back", OURS, 5), ("3D laser under its chin, as a Go2", NAV2, 28), ("A Mid-360 added on its back", OURS, 2)]
    LINES = ["All reached the loft. Simulated: the fields of view", "of Unitree's L1 and Livox's Mid-360. Not tried on a real robot."]
    LINES_TALL = ["All reached the loft. Simulated: the", "fields of view of Unitree's L1 and", "Livox's Mid-360. Not on a real robot."]
SEES = SIDES[1][0]
CARD_S = 6.0


def shown(n):
    """Picture by video frame, and what it stops for: real time, stopping
    twice, then three times as fast."""
    order = [(k // 2, None) for k in range(2 * 40, 2 * SAW)] + [(SAW, "saw")] * int(3 * FPS)
    order += [(k // 2, None) for k in range(2 * SAW, 2 * HIT + 6)] + [(HIT + 3, "hit")] * int(1.5 * FPS)
    return order + [(min(n - 1, k * 3 // 2), None) for k in range((HIT + 3) * 2 // 3, n * 2 // 3)]


def frames(tall, d):
    size = (720, 1280) if tall else (1280, 720)
    logs = {s[0]: json.load(open(os.path.join(d, s[0] + ".json"))) for s in SIDES}
    x0, y0, x1, y1 = 480, 150, 1560, 950
    w = 700 if tall else 632
    h = round(w * (y1 - y0) / (x1 - x0))
    at = [(10, 118), (10, 118 + h + 58)] if tall else [(6, 120), (642, 120)]
    for i, stop in shown(len(logs["laser"])):
        img = Image.new("RGB", size, BG)
        c = ImageDraw.Draw(img)
        c.text((14, 12), TITLE, font=font(38 if tall else 44), fill=TEXT)
        for (name, who, colour), (x, y) in zip(SIDES, at):
            t, contacts, there = logs[name][i]
            pic = Image.open(os.path.join(d, name, f"{i:04d}.jpg"))
            if stop == "saw":
                p = ImageDraw.Draw(pic)
                p.ellipse((WHO[0] - 95, WHO[1] - 105, WHO[0] + 95, WHO[1] + 105), outline=GOOD if name == SEES else BAD, width=8)
            img.paste(pic.crop((x0, y0, x1, y1)).resize((w, h), Image.LANCZOS), (x, y))
            c.text((x + 4, y - 12), who, font=font(28), fill=colour, anchor="ls")
            words, hue = "", TEXT
            if stop == "saw":
                words, hue = ("sees them", GOOD) if name == SEES else ("does not see them", BAD)
            elif there is not None:
                words, hue = (f"up, touched {contacts}×", BAD) if contacts else ("up, touched no one", GOOD)
            elif contacts:
                words, hue = f"touched {contacts}×", BAD
            elif name == SEES and i > SAW:
                words, hue = "lets them by", GOOD
            c.text((x + w - 4, y - 12), words, font=font(28), fill=hue, anchor="rs")
        c.text((size[0] / 2, size[1] - 26), "Blue: what its laser sees" + ("; red: people in it" if SEES == "dome" else "") + ("" if i <= HIT + 3 else "   x3"), font=font(24, False), fill=DIM, anchor="mm")
        yield img
    img = Image.new("RGB", size, BG)
    c = ImageDraw.Draw(img)
    c.multiline_text((size[0] / 2, 150 if tall else 90), f"Starts that touched\nsomeone, of {OF}" if tall else f"Starts that touched someone, of {OF}", font=font(46), fill=TEXT, anchor="mm", align="center")
    for k, (who, colour, n) in enumerate(ROWS):
        y = (330 if tall else 210) + k * ((110 if len(ROWS) < 5 else 88) if tall else 270 // len(ROWS))
        c.text((40 if tall else 190, y), who, font=font(32 if tall else 38), fill=colour, anchor="lm")
        c.text((650 if tall else 1040, y), str(n), font=font(60), fill=colour, anchor="mm")
    lines = LINES_TALL if tall else LINES
    for k, line in enumerate(lines):
        c.text((size[0] / 2, (760 if tall else 530) + k * 40), line, font=font(28 if tall else 26, False), fill=DIM, anchor="mm")
    c.text((size[0] / 2, size[1] - 60), "rsasaki0109.github.io/robot-navigation", font=font(32), fill=OURS, anchor="mm")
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
    n = 0
    for f in frames(tall, d):
        ff.stdin.write(f.tobytes())
        n += 1
    ff.stdin.close()
    ff.wait()
    print(out, f"{n / FPS:.1f} s")


if __name__ == "__main__":
    main(sys.argv)
