#!/usr/bin/env python3
"""The table of counts on the side-by-side pages (compare.html, compare.ja.html),
from what scenes.js count wrote:

    python3 web/tools/scenes_table.py COUNTS.jsonl [COUNTS.jsonl ...]
"""

import json
import os
import re
import statistics
import sys

WWW = os.path.join(os.path.dirname(os.path.abspath(__file__)), "../www")
SAYS = {
    "compare.html": {
        "head": "Every scene, counted again",
        "text": "Each scene {n} times on 30 December 2026, the people 0.1 s further on their ways each time, so within 2 s of each other: runs of one scene are much alike. Both sides are the same planner, told where people are, "
                "with plans that arrive 0.1 s late. The counts on the cards above are from when each scene was made, some with other timings, so they differ here and there. "
                "“Through” is a run that went between people talking or queueing. With four robots, touching another robot counts too. Times are medians of the runs that got there. In simulation; the right is not Nav2 itself.",
        "cols": ["Scene", "Touched someone", "Through", "Time"],
        "sides": ["will be", "are now"],
        "s": "{:.1f} s", "never": "never there", "some": "{} (there in {})",
    },
    "compare.ja.html": {
        "head": "全場面の数え直し",
        "text": "2026年12月30日に、人の歩き出しを 0.1 秒ずつずらして各場面を {n} 回ずつ走らせました。ずれは全部で 2 秒以内なので、同じ場面の {n} 回は互いによく似ています。左右とも同じプランナーで、人の位置は教えてあり、計画は 0.1 秒遅れて届きます。"
                "上のカードの数字は各場面を作った時のもので、ずらし方が違うものもあり、ここの数字とは一部異なります。「間を通った」は、立ち話や行列の間を通り抜けた回数です。"
                "4台のロボットの場面では、ほかのロボットとの接触も数えています。時間は、着いた回の中央値です。シミュレーションであり、右側は Nav2 そのものではありません。",
        "cols": ["場面", "人に触れた", "間を通った", "時間"],
        "sides": ["これから", "今"],
        "s": "{:.1f} 秒", "never": "着かず", "some": "{}（{} 回着）",
    },
}


def main(files):
    runs = {}
    for f in files:
        for line in open(f):
            r = json.loads(line)
            runs.setdefault(r["scene"], {}).setdefault(r["mode"], []).append(r)
    n = {len(v) for s in runs.values() for v in s.values()}
    assert len(n) == 1, n
    n = n.pop()
    for page, say in SAYS.items():
        path = os.path.join(WWW, page)
        html = open(path).read()
        names = dict(re.findall(r'<option value="([\w-]+)"(?: selected)?>([^<]+)</option>', html))

        def time(rs):
            t = [r["time_s"] for r in rs if r["time_s"] is not None]
            if not t:
                return say["never"]
            m = say["s"].format(statistics.median(t))
            return m if len(t) == n else say["some"].format(m, len(t))

        rows = []
        for s, name in names.items():
            if s not in runs:
                continue
            a, b = runs[s]["forecast"], runs[s]["now"]
            cells = []
            for key in ("contacts", "cuts"):
                x, y = (sum(1 for r in side if r[key]) for side in (a, b))
                hide = key == "cuts" and s not in ("groups", "talk", "queue")
                cells += ["", ""] if hide else [x, y]
            cells += [time(a), time(b)]
            rows.append(f'      <tr><th scope="row">{name}</th>' + "".join(f"<td>{c}</td>" for c in cells) + "</tr>")
        cols = say["cols"]
        table = "\n".join([
            "<!-- counts: web/tools/scenes_table.py -->",
            f'  <h2 id="counts">{say["head"]}</h2>',
            f'  <p>{say["text"].format(n=n)}</p>',
            '  <div class="counts"><table>',
            f'    <thead><tr><th rowspan="2" scope="col">{cols[0]}</th>' + "".join(f'<th colspan="2" scope="colgroup">{c}</th>' for c in cols[1:]) + "</tr>",
            "      <tr>" + "".join(f'<th scope="col">{s}</th>' for s in say["sides"] * 3) + "</tr></thead>",
            "    <tbody>", *rows, "    </tbody>", "  </table></div>",
            "<!-- /counts -->", ""])
        html = re.sub(r"<!-- counts: .*?<!-- /counts -->\n", "", html, flags=re.S)
        at = html.index('  <h2 id="real-nav2">')
        open(path, "w").write(html[:at].rstrip("\n") + "\n\n" + table + "\n" + html[at:])
        print(page, len(rows), "scenes,", n, "timings")


if __name__ == "__main__":
    main(sys.argv[1:])
