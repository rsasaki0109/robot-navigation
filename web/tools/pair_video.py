#!/usr/bin/env python3
"""Two of the page's videos, this planner beside what a costmap knows, from the
pictures and counts of scenes.js:

    SIZE=640x384 scenes.js film SITE DIR lobby forecast 0 26 view=follow
    ... and now; corridor, crowdbot; loft and team (without view=follow), crawl
    scenes.js count SITE COUNTS.jsonl 20 lobby corridor crowdbot crossing door thor loft team crawl

    python3 web/tools/pair_video.py OUT.mp4 DIR COUNTS.jsonl follow|beyond [--upright] [--still S]

Timing 0 is shown of each; under it stand the counts over all timings.
"""

import json
import os
import subprocess
import sys

from PIL import Image, ImageDraw

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from scenes_video import BAD, BG, DIM, FAINT, FPS, GOOD, NAV2, OURS, SITE, TEXT, about, counts, font  # noqa: E402

WWW = os.path.join(os.path.dirname(os.path.abspath(__file__)), "../www")
FILMS = {
    "follow": {
        "nav2": True,
        "clips": [
            ("lobby", "A lobby, six people crossing", ("Where people will be", "Where they are now")),
            ("corridor", "A corridor too narrow to pass", ("Where people will be", "Where they are now")),
            ("crowdbot", "A market crowd, recorded", ("Where people will be", "Where they are now")),
        ],
        "more": [("door", "Narrow door: about even"), ("crossing", "Corridor with side doors"), ("thor", "Lab, recorded people")],
        "title": ["From behind the robot", "Left: plans for where people will be", "Right: the same planner, seeing only where they are now"],
    },
    "beyond": {
        "nav2": False,
        "clips": [
            ("loft", "Stairs to a loft", ("Knows the ground's height", "One flat map: stairs are a wall")),
            ("team", "Four robots, one door", ("Keeps out of the others' plans", "Sees the others where they are now")),
            ("crawl", "Under 0.5 m tables", ("Can crouch", "One height: the tables are a wall")),
        ],
        "more": [("door", "Narrow door: about even"), ("crossing", "Corridor with side doors"), ("thor", "Lab, recorded people")],
        "title": ["What a flat costmap cannot plan", "Left: this planner", "Right: the same planner, given a costmap's view"],
    },
}


def said(a):
    """Of a side's runs: there, touching, median time."""
    there = f"there in {a['there']} of {a['n']}" + (f", {a['time']:.1f} s (median)" if a["time"] else "")
    return there, f"contact in {a['touched']} of {a['n']}"


class Pair:
    def __init__(self, d, runs, film, tall):
        self.d, self.runs, self.film, self.tall = d, runs, film, tall
        self.size = (720, 1280) if tall else (1280, 720)
        self.pane = (700, 420) if tall else (632, 379)
        self.at = [(10, 124), (10, 700)] if tall else [(6, 150), (642, 150)]

    def blank(self):
        img = Image.new("RGB", self.size, BG)
        return img, ImageDraw.Draw(img)

    def card(self, lines, secs):
        img, c = self.blank()
        y = (self.size[1] - sum(s * 1.5 for _, s, _ in lines)) / 2
        for words, s, hue in lines:
            f = font(s, s > 30)
            while f.getlength(words) > self.size[0] - 30:
                s -= 1
                f = font(s, s > 30)
            y += s * 0.75
            c.text((self.size[0] / 2, y), words, font=f, fill=hue, anchor="mm")
            y += s * 0.75
        for _ in range(int(secs * FPS)):
            yield img

    def clip(self, scene, title, sides):
        logs = {m: json.load(open(os.path.join(self.d, f"{scene}-{m}.json"))) for m in ("forecast", "now")}
        ends = [next((i for i, r in enumerate(log) if r[3] is not None), len(log) - 1) for log in logs.values()]
        n = max(ends) + 8
        for i in [*range(n), *[n - 1] * int(3.2 * FPS)]:
            img, c = self.blank()
            c.text((14, 22), title, font=font(40), fill=TEXT)
            c.text((self.size[0] - 14, 40), "x2", font=font(24), fill=FAINT, anchor="rm")
            for (m, log), who, colour, (x, y) in zip(logs.items(), sides, (OURS, NAV2), self.at):
                j = min(i, len(log) - 1)
                t, contacts, _, there = log[j]
                w, h = self.pane
                pic = Image.open(os.path.join(self.d, f"{scene}-{m}", f"{j:04d}.jpg"))
                if scene in ("loft", "team"):  # seen from afar: less of the white round it
                    a, b = pic.size
                    pic = pic.crop((int(a * 0.05), int(b * 0.03), int(a * 0.95), int(b * 0.93)))
                pic = pic.resize((w, h), Image.LANCZOS)
                mask = Image.new("L", (w, h), 0)
                ImageDraw.Draw(mask).rounded_rectangle((0, 0, w - 1, h - 1), 9, fill=255)
                img.paste(pic, (x, y), mask)
                hit = contacts > log[max(0, j - 20)][1]
                c.rounded_rectangle((x - 1, y - 1, x + w, y + h), 9, outline=BAD if hit else colour, width=5 if hit else 2)
                c.text((x + 4, y - 14), who, font=font(26), fill=colour, anchor="ls")
                if there is not None:
                    words = f"{there:.1f} s, arrived"
                else:
                    words = "no way there" if i >= n - 1 and not contacts and scene in ("loft",) else f"{t:.1f} s"
                c.text((x + 4, y + h + 26), words, font=font(25), fill=TEXT, anchor="lm")
                c.text((x + w - 4, y + h + 26), f"{contacts} contact" + ("" if contacts == 1 else "s"), font=font(25), fill=BAD if contacts else GOOD, anchor="rm")
                if i >= n - 1:
                    for q, line in enumerate(said(about(self.runs[scene][m]))):
                        c.text((x + 4, y + h + 62 + q * 32), line, font=font(24, False), fill=DIM, anchor="lm")
            if not self.tall:
                c.text((640, 692), f"Shown: one run. Counts: {about(self.runs[scene]['now'])['n']} timings.", font=font(20, False), fill=FAINT, anchor="mm")
            yield img

    def nav2(self):
        """The real Nav2's crossing, from its own video."""
        w, h = (960, 360)
        run = subprocess.Popen(["ffmpeg", "-v", "error", "-i", os.path.join(WWW, "real_nav2.mp4"), "-vf", f"setpts=PTS/1.25,fps={FPS}", "-f", "rawvideo", "-pix_fmt", "rgb24", "-"], stdout=subprocess.PIPE)
        while len(b := run.stdout.read(w * h * 3)) == w * h * 3:
            pic = Image.frombytes("RGB", (w, h), b)
            img, c = self.blank()
            if self.tall:
                c.multiline_text((20, 40), "Real Nav2 (ROS 2 Jazzy)\namong recorded people", font=font(44), fill=TEXT, spacing=8)
                for (x0, x1), at, size in (((0, 320), (10, 190), (345, 388)), ((320, 640), (365, 190), (345, 388)), ((640, 960), (130, 620), (460, 517))):
                    img.paste(pic.crop((x0, 0, x1, h)).resize(size, Image.LANCZOS), at)
                c.multiline_text((20, 1165), "Of 197 crossings, it hits someone in 54;\nthis planner, on its own laser, in 3.", font=font(28, False), fill=TEXT, spacing=8)
            else:
                c.text((24, 24), "Real Nav2 (ROS 2 Jazzy) among recorded people", font=font(40), fill=TEXT)
                img.paste(pic.resize((1280, 480), Image.LANCZOS), (0, 110))
                c.text((640, 650), "Of 197 crossings, it hits someone in 54; this planner, on its own laser, in 3.", font=font(28, False), fill=TEXT, anchor="mm")
            yield img
        run.wait()
        yield from [img] * FPS

    def more(self):
        lines = [("In other scenes", 44, TEXT), ("", 14, DIM)]
        for s, name in self.film["more"]:
            a, b = (about(self.runs[s][m]) for m in ("forecast", "now"))
            lines += [(name, 32, TEXT)]
            for who, q, hue in (("this", a, OURS), ("where they are now", b, NAV2)):
                lines.append((f"{who}: {q['time']:.1f} s, contact in {q['touched']} of {q['n']}", 27, hue))
            lines.append(("", 10, DIM))
        lines += [("Medians. In simulation; the right side is not Nav2 itself.", 25, DIM), ("", 10, DIM), (SITE, 32, OURS)]
        return self.card(lines, 6)

    def frames(self):
        if self.film["nav2"]:
            yield from self.nav2()
        a, b, d = self.film["title"]
        yield from self.card([(a, 54, TEXT), ("", 14, DIM), (b, 32, OURS), (d, 32, NAV2)], 3)
        for q in self.film["clips"]:
            yield from self.clip(*q)
        yield from self.more()


def main(argv):
    out, d, tall = argv[1], argv[2], "--upright" in argv
    frames = Pair(d, counts(argv[3]), FILMS[argv[4]], tall).frames()
    if "--still" in argv:
        k = int(float(argv[argv.index("--still") + 1]) * FPS)
        next(f for i, f in enumerate(frames) if i == k).save(out)
        return
    ff = subprocess.Popen(
        ["ffmpeg", "-y", "-v", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "720x1280" if tall else "1280x720", "-r", str(FPS), "-i", "-",
         "-pix_fmt", "yuv420p", "-c:v", "libx264", "-crf", "26", "-preset", "slow", "-threads", "2", "-movflags", "+faststart", out], stdin=subprocess.PIPE)
    n = 0
    for f in frames:
        ff.stdin.write(f.tobytes())
        n += 1
    ff.stdin.close()
    ff.wait()
    print(out, f"{n / FPS:.1f} s")


if __name__ == "__main__":
    main(sys.argv)
