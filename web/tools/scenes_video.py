#!/usr/bin/env python3
"""The videos at the top of the page, from the pictures and counts scenes.js
makes: the same planner told where people are, planning for where they will be
(above) and round where they are now (below).

    python3 web/tools/scenes_video.py pick COUNTS.jsonl      # what to film
    python3 web/tools/scenes_video.py OUT.mp4 DIR COUNTS.jsonl [--short] [--upright] [--still S]

The timing shown of a scene is the one nearest to its medians, not the best.
Prints where each scene starts, for the page's chapters.
"""

import json
import os
import subprocess
import sys
from statistics import median

from PIL import Image, ImageDraw, ImageFont

FPS = 30  # of pictures 1/15 s apart: twice the speed
BG, TEXT, DIM, FAINT = (8, 13, 28), (241, 244, 250), (148, 163, 184), (100, 116, 139)
OURS, NAV2, GOOD, BAD, WARN = (96, 165, 250), (251, 146, 60), (52, 211, 153), (239, 68, 68), (251, 191, 36)
SITE = "rsasaki0109.github.io/robot-navigation"
SCENES = {
    "corner": ("Round a blind corner", "Someone comes round, unseen till then"),
    "flow": ("Two-way foot traffic", "People walking both ways, keeping right"),
    "turn": ("Which way will they turn?", "Forecast along each way they may go"),
    "groups": ("Not through a conversation", "People talking in groups"),
    "talk": ("Spots who is talking", "From how people stand and face"),
    "queue": ("Not through a queue", "Found from how people stand and face"),
    "lift": ("Out before in", "A lift opens; people get out both ways"),
    "gap": ("Waits for the gap", "People cross in bunches, both ways"),
    "hurry": ("Lets someone by", "In a hurry, from behind"),
    "wheelchair": ("Keeps the door clear", "A wheelchair user comes through"),
    "carry": ("Pulls in for a wide load", "A wide box, no room to pass"),
    "child": ("Room for a child", "Who may run at any moment"),
    "meet": ("Meet someone walking", "Goal: the person in the green ring"),
    "autodoor": ("A door that shuts on a timer", "Shut from 4.5 s to 14.5 s"),
    "blind": ("Slow where it cannot see", "People step out of doorways unseen"),
}
HOOK = "turn"  # someone turns towards the robot
SHORT = ["flow", "queue", "lift", "wheelchair", "gap"]
SIDES = [("forecast", "Plans for where\npeople will be", OURS), ("now", "Costmap: people\nwhere they are now", NAV2)]


def font(size, bold=True):
    return ImageFont.truetype(f"/usr/share/fonts/opentype/inter/Inter-{'Bold' if bold else 'Medium'}.otf", size)


def counts(path):
    runs = {}
    for line in open(path):
        r = json.loads(line)
        runs.setdefault(r["scene"], {}).setdefault(r["mode"], {})[r["k"]] = r
    return runs


def about(rows):
    """Of a scene's runs one way: how many touched, went through, arrived."""
    rows = list(rows.values())
    times = [r["time_s"] for r in rows if r["time_s"] is not None]
    return {"n": len(rows), "touched": sum(r["contacts"] > 0 for r in rows), "cut": sum(r["cuts"] > 0 for r in rows),
            "there": len(times), "time": median(times) if times else None, "contacts": median(r["contacts"] for r in rows), "cuts": median(r["cuts"] for r in rows)}


def pick(scene):
    """The timing nearest to the medians of both sides."""
    mid = {m: about(scene[m]) for m in scene}

    def off(k):
        d = 0
        for m, a in mid.items():
            r = scene[m][k]
            d += abs((r["time_s"] or 60) - (a["time"] or 60)) + 3 * abs(r["contacts"] - a["contacts"]) + 3 * abs(r["cuts"] - a["cuts"])
            d += 10 * ((r["contacts"] > 0) != (a["touched"] * 2 > a["n"])) + 10 * ((r["cuts"] > 0) != (a["cut"] * 2 > a["n"]))
        return d
    return min(scene["now"], key=off)


class Film:
    def __init__(self, d, runs, tall):
        self.d, self.runs, self.tall = d, runs, tall
        self.size = (720, 1280) if tall else (1280, 720)
        w = 700 if tall else 812
        self.pane = (w, round(w * 346 / 812))
        self.at = [(10, 306), (10, 306 + self.pane[1] + 128)] if tall else [(10, 10), (10, 364)]
        self.logs = {}

    def log(self, scene, mode):
        key = f"{scene}-{mode}"
        if key not in self.logs:
            self.logs[key] = json.load(open(os.path.join(self.d, key + ".json")))
        return self.logs[key]

    def blank(self):
        img = Image.new("RGB", self.size, BG)
        return img, ImageDraw.Draw(img)

    def frame(self, scene, i, head, sub, tag, result=False):
        img, c = self.blank()
        for (mode, who, colour), (x, y) in zip(SIDES, self.at):
            log = self.log(scene, mode)
            j = min(i, len(log) - 1)
            t, contacts, cuts, there = log[j]
            w, h = self.pane
            pic = Image.open(os.path.join(self.d, f"{scene}-{mode}", f"{j:04d}.jpg"))
            a, b = pic.size
            pic = pic.crop((int(a * 0.07), int(b * 0.115), int(a * 0.93), int(b * 0.975))).resize((w, h), Image.LANCZOS)
            mask = Image.new("L", (w, h), 0)
            ImageDraw.Draw(mask).rounded_rectangle((0, 0, w - 1, h - 1), 9, fill=255)
            if result:
                pic = Image.blend(pic, Image.new("RGB", pic.size, (22, 28, 42)), 0.74)
            img.paste(pic, (x, y), mask)
            since = lambda k: next((j - q for q in range(max(0, j - 24), j + 1) if q and log[q][k] > log[q - 1][k]), None)  # noqa: E731
            hit, cut = since(1), since(2)
            edge = BAD if hit is not None and hit < 20 else colour
            c.rounded_rectangle((x - 1, y - 1, x + w, y + h), 9, outline=edge, width=5 if edge == BAD else 2)
            if result:
                a = about(self.runs[scene][mode])
                big, small, hue = self.verdict(scene, mode, a, log[-1])
                c.text((x + w / 2, y + h / 2 - 22), big, font=font(60 if not self.tall else 54), fill=hue, anchor="mm")
                c.text((x + w / 2, y + h / 2 + 36), small, font=font(26, False), fill=TEXT, anchor="mm")
            elif hit is not None or cut is not None:
                words, hue, ink = ("CONTACT", BAD, "white") if hit is not None else ("CUT THROUGH A " + ("QUEUE" if scene == "queue" else "GROUP"), WARN, "white")
                f = font(42)
                b = c.textlength(words, font=f)
                c.rounded_rectangle((x + w / 2 - b / 2 - 20, y + 14, x + w / 2 + b / 2 + 20, y + 76), 10, fill=hue)
                c.text((x + w / 2, y + 45), words, font=f, fill=ink, anchor="mm")
            clock = f"{there if there is not None else t:.1f} s"
            state = "  arrived" if there is not None else ""
            said = f"{contacts} contact" + ("" if contacts == 1 else "s")
            extra = f"{cuts} through a " + ("queue" if scene == "queue" else "group") if cuts else ""
            if self.tall:
                c.text((x + 2, y - 10), who.replace("\n", " "), font=font(27), fill=colour, anchor="ls")
                yy = y + h + 30
                c.text((x + 6, yy), clock + state, font=font(25), fill=TEXT, anchor="lm")
                c.ellipse((x + 236, yy - 8, x + 252, yy + 8), fill=BAD if contacts else GOOD)
                c.text((x + 262, yy), said, font=font(25), fill=BAD if contacts else GOOD, anchor="lm")
                c.text((x + 440, yy), extra, font=font(25), fill=WARN, anchor="lm")
            else:
                top = y + h - 128
                c.rectangle((852, top, 857, y + h - 14), fill=colour)
                c.multiline_text((870, top - 2), who, font=font(24), fill=colour, spacing=5)
                c.text((872, top + 78), clock, font=font(23), fill=TEXT, anchor="lm")
                c.text((872 + c.textlength(clock, font=font(23)), top + 78), state, font=font(23), fill=GOOD, anchor="lm")
                c.ellipse((872, top + 96, 888, top + 112), fill=BAD if contacts else GOOD)
                c.text((896, top + 104), said, font=font(23), fill=BAD if contacts else GOOD, anchor="lm")
                c.text((1030, top + 104), extra, font=font(20), fill=WARN, anchor="lm")
        if self.tall:
            c.text((360, 78), tag, font=font(24), fill=FAINT, anchor="mm")
            size = 48 if font(48).getlength(head) < 690 else 42
            c.text((360, 136), head, font=font(size), fill=TEXT, anchor="mm")
            c.text((360, 194), sub, font=font(27, False), fill=DIM, anchor="mm")
            c.text((710, 1210), "x2", font=font(24), fill=FAINT, anchor="rm")
        else:
            c.text((852, 32), tag, font=font(20), fill=FAINT, anchor="lm")
            c.text((1262, 32), "x2", font=font(20), fill=FAINT, anchor="rm")
            y = self.wrap(c, head, (852, 56), 410, font(37), TEXT, 46)
            self.wrap(c, sub, (852, y + 8), 410, font(22, False), DIM, 29)
        return img

    @staticmethod
    def wrap(c, words, at, wide, f, fill, step):
        x, y = at
        line = ""
        for w in words.split():
            if line and c.textlength(f"{line} {w}", font=f) > wide:
                c.text((x, y), line, font=f, fill=fill)
                y, line = y + step, w
            else:
                line = f"{line} {w}".strip()
        c.text((x, y), line, font=f, fill=fill)
        return y + step

    def verdict(self, scene, mode, a, last):
        n = a["n"]
        if scene in ("meet", "autodoor"):
            how = {"meet": ("goes where they will be", "chases where they are"), "autodoor": ("knows when it opens and shuts", "sees it as it is now")}[scene]
            other = about(self.runs[scene]["now" if mode == "forecast" else "forecast"])
            return f"{last[3]:.1f} s", how[mode == "now"] + f"; median of {n}: {a['time']:.1f} s", GOOD if a["time"] <= other["time"] else BAD
        if scene in ("groups", "talk", "queue"):
            what = "the queue" if scene == "queue" else "a group"
            return (f"{last[2]}× through {what}" if last[2] else f"round {'it' if scene == 'queue' else 'them'}"), f"of {n} timings, {a['cut']} went through, {a['touched']} touched", BAD if last[2] or last[1] else GOOD
        return f"{last[1]} contact" + ("" if last[1] == 1 else "s"), f"of {n} timings, {a['touched']} touched someone", BAD if last[1] else GOOD

    def end(self, scene):
        """The picture both have arrived at."""
        return max(next((i for i, r in enumerate(self.log(scene, m)) if r[3] is not None), len(self.log(scene, m)) - 1) for m in ("forecast", "now"))

    def first(self, scene):
        """The first touch, or way through, of the side below."""
        log = self.log(scene, "now")
        return next((i for i, r in enumerate(log) if r[1] or r[2]), len(log) // 2)

    def card(self, lines, secs):
        """Lines of (words, size, colour), centred."""
        img, c = self.blank()
        w, h = self.size
        total = sum(size * 1.45 for _, size, _ in lines)
        y = (h - total) / 2
        for words, size, colour in lines:
            y += size * 0.72
            bits = words if isinstance(words, list) else [(words, colour)]
            f = font(size, size > 30)
            x = w / 2 - sum(c.textlength(b, font=f) for b, _ in bits) / 2
            for b, hue in bits:
                c.text((x, y), b, font=f, fill=hue, anchor="lm")
                x += c.textlength(b, font=f)
            y += size * 0.73
        for _ in range(int(secs * FPS)):
            yield img

    def title(self):
        """Over the market crowd, from behind the robot:
        SIZE=854x480 scenes.js film SITE DIR crowdbot forecast 0 8 view=follow"""
        w, h = self.size
        s = 58 if self.tall else 72
        lines = ["Robot navigation", "that plans for where", "people will be"]
        for i in range(int(2.6 * FPS)):
            pic = Image.open(os.path.join(self.d, "crowdbot-forecast", f"{30 + i:04d}.jpg"))
            wide = round(pic.height * w / h)
            pic = pic.crop(((pic.width - wide) // 2, 0, (pic.width + wide) // 2, pic.height)).resize((w, h), Image.LANCZOS)
            pic = Image.blend(pic, Image.new("RGB", pic.size, BG), 0.42)
            c = ImageDraw.Draw(pic)
            for k, words in enumerate(lines):
                y = h / 2 + (k - 1) * s * 1.3
                f = font(s)
                if k < 2:
                    c.text((w / 2, y), words, font=f, fill="white", anchor="mm", stroke_width=3, stroke_fill=BG)
                else:
                    x = w / 2 - c.textlength(words, font=f) / 2
                    c.text((x, y), "people ", font=f, fill="white", anchor="lm", stroke_width=3, stroke_fill=BG)
                    c.text((x + c.textlength("people ", font=f), y), "will be", font=f, fill=(125, 190, 255), anchor="lm", stroke_width=3, stroke_fill=BG)
            yield pic

    def hook(self):
        at = self.first(HOOK)
        for i in range(max(0, at - 78), at + 22):
            yield self.frame(HOOK, i, "Same robot. Same people.", "Only what each knows of people differs", "")

    def fair(self):
        r = {s: {m: about(self.runs[s][m]) for m in ("forecast", "now")} for s in SCENES}
        slow = sorted(((v["forecast"]["time"] - v["now"]["time"], s) for s, v in r.items()), reverse=True)
        lines = ["Told where people are, both. The same planner twice: not Nav2 itself.", "The side below has no collision stop.",
                 "Slower above, by the medians: " + ", ".join(f"{NAMES[s]} {d:.1f} s" for d, s in slow if d > 0.25) + "."]
        hits = [f"{NAMES[s]} {v['forecast']['touched']}" for s, v in r.items() if v["forecast"]["touched"]]
        lines.append(f"Above it touched someone too, of {r['flow']['now']['n']}: " + ", ".join(hits) + "." if hits else "Above it touched no one in any timing.")
        lines += ["It is told who is a child, and when the door shuts.", "Each shown at the timing nearest to its medians. Simulation."]
        wide, out = 620 if self.tall else 1100, []
        f = font(27 if self.tall else 26, False)
        for line in lines:
            row = ""
            for w in line.split():
                if row and f.getlength(f"{row} {w}") > wide:
                    out.append(row)
                    row = w
                else:
                    row = f"{row} {w}".strip()
            out += [row, ""]
        return self.card([("To be fair", 46, TEXT), ("", 20, TEXT)] + [(x, (27 if self.tall else 26) if x else 14, DIM) for x in out], 9)

    def outro(self, secs, *more):
        return self.card([("Try it live in your browser", 46 if self.tall else 52, TEXT), (SITE, 32 if self.tall else 36, OURS), ("", 14, DIM)] + [(m, 26, DIM) for m in more], secs)

    def whole(self):
        yield HOOK, self.hook()
        yield "", self.title()
        for k, s in enumerate(SCENES):
            yield s, self.scene(s, f"{k + 1} / {len(SCENES)}", 0, self.end(s) + 6, 2.0)
        yield "fair", self.fair()
        yield "", self.outro(3.5, "Open source · Rust")

    def short(self):
        yield HOOK, self.hook()
        yield "", self.title()
        for k, s in enumerate(SHORT):
            at = self.first(s)
            a = max(0, at - 62)
            yield s, self.scene(s, f"{k + 1} / {len(SHORT)}", a, min(self.end(s) + 1, a + 88), 1.1)
        slower = [about(self.runs[s]["forecast"])["time"] - about(self.runs[s]["now"])["time"] for s in SCENES]
        yield "", self.outro(4.2, "Six scenes, cut short, at twice the speed. Simulation.", f"In {sum(d > 0.25 for d in slower)} of {len(slower)} scenes it is slower, by up to {max(slower):.1f} s.", "All numbers are on the site.")

    def scene(self, s, tag, a, b, card):
        head, sub = SCENES[s]
        for i in range(a, b):
            yield self.frame(s, i, head, sub, tag)
        last = self.frame(s, 10**6, head, sub, tag, result=True)
        for _ in range(int(card * FPS)):
            yield last


NAMES = {"corner": "the corner", "flow": "two-way traffic", "turn": "who turns", "groups": "groups", "talk": "who is talking", "queue": "the queue", "lift": "the lift", "gap": "the gap",
         "hurry": "in a hurry", "wheelchair": "the wheelchair", "carry": "the wide load", "child": "the child", "meet": "meeting someone", "autodoor": "the timed door", "blind": "blind doorways"}


def main(argv):
    if argv[1] == "pick":
        runs = counts(argv[2])
        for s in SCENES:
            k = pick(runs[s])
            print(s, k, *(f"{m}: {json.dumps(about(runs[s][m]))} shown {runs[s][m][k]['time_s']} s {runs[s][m][k]['contacts']}+{runs[s][m][k]['cuts']};" for m in ("forecast", "now")))
        return
    out, d, tall = argv[1], argv[2], "--upright" in argv
    film = Film(d, counts(argv[3]), tall)
    parts = film.short() if "--short" in argv else film.whole()
    still = int(float(argv[argv.index("--still") + 1]) * FPS) if "--still" in argv else None
    # The page's first film also as AV1, 40 % smaller and no worse to look at.
    small = ["-pix_fmt", "yuv420p", "-c:v", "libsvtav1", "-preset", "4", "-g", "300", "-crf", "42", "-svtav1-params", "lp=2:tune=1", "-movflags", "+faststart",
             out.replace(".mp4", "_av1.mp4")] if "--short" in argv and not tall else []
    ff = None if still is not None else subprocess.Popen(
        ["ffmpeg", "-y", "-v", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "720x1280" if tall else "1280x720", "-r", str(FPS), "-i", "-",
         "-pix_fmt", "yuv420p", "-c:v", "libx264", "-crf", "25", "-preset", "slow", "-threads", "2", "-movflags", "+faststart", out, *small], stdin=subprocess.PIPE)
    n = 0
    for name, part in parts:
        print(f"{n / FPS:.2f}", name, flush=True)
        for f in part:
            if n == still:
                return f.save(out)
            if ff:
                ff.stdin.write(f.tobytes())
            n += 1
    ff.stdin.close()
    ff.wait()
    print(out, f"{n / FPS:.1f} s")


if __name__ == "__main__":
    main(sys.argv)
