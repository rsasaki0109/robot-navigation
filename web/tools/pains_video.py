#!/usr/bin/env python3
"""The page's six pains in a minute, cut from the videos in web/www: Nav2
beside this, and under each the count over all runs, not the one shown.

    python3 web/tools/pains_video.py OUT.mp4 [--upright] [--still S]
"""

import os
import subprocess
import sys

from PIL import Image, ImageDraw, ImageFont

WWW = os.path.join(os.path.dirname(os.path.abspath(__file__)), "../www")
FPS = 30
BG, TEXT, DIM = (16, 20, 24), (230, 235, 240), (154, 165, 177)
NAV2, OURS = (239, 138, 154), (126, 224, 192)
# The pain; what is counted under it, for Nav2 and here; the video, how many
# times faster than there; and for each side its start (s) there and what of
# the picture (x, y, w, h). `length`: s of the source.
PAINS = [
    dict(pain="It runs into people", count="collided, of 197 crossings\nof recorded people", totals=("54", "3"),
         src="real_nav2.mp4", fast=1.15, length=8.6, sides=((0, (0, 60, 320, 298)), (0, (642, 60, 318, 298)))),
    dict(pain="You must show it where it is, every start", count="knew their place after 10 m,\nof 72 starts told nothing", totals=("39", "72"),
         src="located.mp4", fast=1.25, length=9.6, sides=((0.3, (12, 142, 622, 386)), (0.3, (645, 142, 622, 386)))),
    dict(pain="Pushed, it loses its place", count="lost their place, of 32 runs\namong people who walk into them", totals=("16", "0"),
         src="pushed.mp4", fast=1.35, length=10.5, sides=((7.5, (12, 121, 622, 506)), (7.5, (645, 121, 622, 506)))),
    dict(pain="Hundreds of settings per robot", count="driven, of 6 different robots,\ntold only the map and their size", totals=("1", "6"),
         src="six.mp4", fast=1.6, length=11.4, sides=((0, (74, 104, 1132, 570)), (11.8, (74, 104, 1132, 570)))),
    dict(pain="Heavy for a small computer", count="most memory held, 100 m map,\nmedian of 5 runs", totals=("1081 MB", "31 MB"),
         src="heavy.mp4", fast=1.4, length=10.4, sides=((12.5, (22, 100, 608, 560)), (12.5, (650, 100, 608, 560)))),
    dict(pain="One flat map is all it knows", count="up the stairs to the loft,\npeople about", totals=("no way", "17 s"), names=("A costmap's view", "This planner"),
         src="beyond_flat.mp4", fast=2.3, length=17.6, sides=((4.9, (640, 54, 640, 298)), (4.9, (0, 54, 640, 298)))),
]
INTRO_S, END_S = 2.6, 6.5


def font(size, bold=True):
    return ImageFont.truetype(f"/usr/share/fonts/opentype/inter/Inter-{'Bold' if bold else 'Regular'}.otf", size)


def pictures(p, side, box):
    """The frames of one side of `p`, as big as fits in `box` (w, h)."""
    start, (x, y, w, h) = p["sides"][side]
    k = min(box[0] / w, box[1] / h)
    size = int(w * k) // 2 * 2, int(h * k) // 2 * 2
    run = subprocess.Popen(
        ["ffmpeg", "-v", "error", "-ss", str(start), "-t", str(p["length"]), "-i", os.path.join(WWW, p["src"]), "-vf",
         f"crop={w}:{h}:{x}:{y},setpts=PTS/{p['fast']},fps={FPS},scale={size[0]}:{size[1]}:flags=lanczos",
         "-f", "rawvideo", "-pix_fmt", "rgb24", "-"], stdout=subprocess.PIPE)
    n = size[0] * size[1] * 3
    while len(b := run.stdout.read(n)) == n:
        yield Image.frombytes("RGB", size, b)
    run.wait()


def blank(tall):
    img = Image.new("RGB", (720, 1280) if tall else (1280, 720), BG)
    return img, ImageDraw.Draw(img)


def pain(tall, k, p):
    box = (700, 436) if tall else (616, 478)
    at = ((10, 186), (10, 676)) if tall else ((16, 118), (648, 118))
    n = int(p["length"] / p["fast"] * FPS)
    last = None
    for i, pair in enumerate(zip(pictures(p, 0, box), pictures(p, 1, box))):
        img, d = blank(tall)
        w = img.width
        title = p["pain"]
        size = 46 if tall else 44
        if tall and font(size).getlength(title) > w - 110:
            cut = title.rfind(" ", 0, 26)
            title = title[:cut] + "\n" + title[cut + 1:]
        d.text((20, 26 if tall else 20), f"{k + 1}", font=font(size), fill=(240, 190, 80))
        d.multiline_text((70, 26 if tall else 20), title, font=font(size), fill=TEXT, spacing=6)
        for (x, y), pic, name, colour in zip(at, pair, p.get("names", ("Nav2", "This planner")), (NAV2, OURS)):
            d.text((x + box[0] / 2, y - 6), name, font=font(28), fill=colour, anchor="mb")
            img.paste(pic, (x + (box[0] - pic.width) // 2, y + (box[1] - pic.height) // 2))
        if i > n * 0.4:
            y = 1204 if tall else 656
            words = p["count"].replace("\n", " ") if tall else p["count"]
            d.multiline_text((w / 2, 1140 if tall else y), words, font=font(24 if tall else 25, False), fill=TEXT, anchor="mm", align="center", spacing=8)
            for x, total, colour in zip((0.27, 0.73) if tall else (0.17, 0.83), p["totals"], (NAV2, OURS)):
                d.text((w * x, y + (6 if tall else 0)), total, font=font(68), fill=colour, anchor="mm")
        last = img
        yield img
    for _ in range(int(0.5 * FPS)):
        yield last


def intro(tall):
    img, d = blank(tall)
    w, h = img.size
    lines = ["Six pains of", "robot navigation", "with Nav2,"] if tall else ["Six pains of robot navigation", "with Nav2,"]
    y = h / 2 - 40 * len(lines) - 30
    for line in lines:
        d.text((w / 2, y), line, font=font(66), fill=TEXT, anchor="mm")
        y += 84
    d.text((w / 2, y), "and without them", font=font(66), fill=OURS, anchor="mm")
    d.text((w / 2, h - 60), "One run shown of each," + ("\n" if tall else " ") + "the counts are over all runs", font=font(28, False), fill=DIM, anchor="mm", align="center")
    return img


def end(tall):
    img, d = blank(tall)
    w, h = img.size
    a, b = (w * 0.27, w * 0.73) if tall else (w * 0.68, w * 0.88)
    d.text((a, 60), "Nav2", font=font(38), fill=NAV2, anchor="mm")
    d.text((b, 60), "Here", font=font(38), fill=OURS, anchor="mm")
    short = ("crossings with a collision, of 197", "knew their place, of 72", "lost it when pushed, of 32", "robots driven, told map and size, of 6",
             "memory, 100 m map", "up the stairs (a costmap's view)")
    for k, (p, what) in enumerate(zip(PAINS, short)):
        y = 130 + k * 142 if tall else 122 + k * 66
        d.text((w / 2, y) if tall else (50, y), what, font=font(28), fill=TEXT, anchor="mm" if tall else "lm")
        for x, total, colour in zip((a, b), p["totals"], (NAV2, OURS)):
            d.text((x, y + (56 if tall else 0)), total, font=font(46 if tall else 40), fill=colour, anchor="mm")
    lines = ["In simulation and among recorded people, on no real robot yet. Memory: median of 5. Stairs: one run.", "Set up for them, Nav2 drives all six robots too, and it has more in it."]
    if tall:
        lines = ["In simulation and among recorded people;", "on no real robot yet. Set up for them, Nav2", "drives all six robots too, and has more in it.", "Memory: median of 5. Stairs: one run."]
    for k, line in enumerate(lines):
        d.text((w / 2, (1010 if tall else 550) + k * 36), line, font=font(26 if tall else 24, False), fill=DIM, anchor="mm")
    d.text((w / 2, 1190 if tall else 665), "rsasaki0109.github.io/robot-navigation", font=font(34), fill=OURS, anchor="mm")
    return img


def frames(tall):
    yield from [intro(tall)] * int(INTRO_S * FPS)
    for k, p in enumerate(PAINS):
        yield from pain(tall, k, p)
    yield from [end(tall)] * int(END_S * FPS)


def main(argv):
    out, tall = argv[1], "--upright" in argv
    if "--still" in argv:
        at = int(float(argv[argv.index("--still") + 1]) * FPS)
        next(f for i, f in enumerate(frames(tall)) if i == at).save(out)
        return
    ff = subprocess.Popen(
        ["ffmpeg", "-y", "-v", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "720x1280" if tall else "1280x720", "-r", str(FPS), "-i", "-",
         "-pix_fmt", "yuv420p", "-c:v", "libx264", "-crf", "25", "-preset", "slow", "-movflags", "+faststart", out], stdin=subprocess.PIPE)
    n = 0
    for f in frames(tall):
        ff.stdin.write(f.tobytes())
        n += 1
    ff.stdin.close()
    ff.wait()
    print(out, round(n / FPS, 1), "s")


if __name__ == "__main__":
    main(sys.argv)
