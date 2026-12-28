const $ = (id) => document.getElementById(id);
const frames = { forecast: document.querySelector("#pane-forecast iframe"), now: document.querySelector("#pane-now iframe") };
const panes = { forecast: $("pane-forecast"), now: $("pane-now") };
const REACT = { corridor: "1.2", door: "1.2" };
const WATCH = {
  lobby: "Six people cross a lobby and keep walking. Watch the right side plan round where people are and then meet them, while the left side's plan rises between their tubes. Nobody tells the left where people are: it finds them with its own laser (blue), and whoever has no ring it has not seen; the right is told exactly.",
  corridor: "Someone comes the other way down a corridor too narrow to pass, and stops for a robot in front of them. Told so, the left side waits out of the way and goes after them. The right side meets them face to face, and neither moves.",
  door: "A 0.8 m door, one at a time; people stop for a robot in front of them. Both get through. The left side, told that they stop, does so sooner.",
  passage: "A crowd stands talking across the only way through, and two people walk through it. Both drones fly over heads. The right side brushes the people walking through.",
  loft: "A quadruped to a loft up a flight of stairs, people walking up and down them. The left plans on the ground's height and goes up among them. Nobody tells it where they are: it finds them with the laser on its body (blue), leaning back to look up the stairs; whoever has no ring it has not seen. The right has a costmap's one floor, where the stairs and the loft are walls: there is no way to the goal, and it waits where it is.",
  team: "Four robots cross through one 0.9 m door, two from each side, with people walking about. On the left each plans around the plans of the robots before it, reserving space-time, and waits its turn at the door. On the right each sees the others only where they are now, and they meet in the door.",
  crawl: "A row of low tables (0.5 m) across the room, and the one way round at the far end, where people walk. The left crouches and goes under them. The right has one height, standing, so the tables are a wall: it goes round, through the people.",
  meet: "The goal is a person walking the length of the room (green ring): reach their side. The left goes to where it can meet them as they pass, on their forecast. The right heads for where they are now and re-aims as they move, as following a moving goal does: it ends up chasing them.",
  groups: "Three people talking in a circle and two face to face (the pink discs), with room to go between them, and people walking round. Watch whether each goes through a conversation or round it.",
  talk: "Two people talk across the robot's way, 2.6 m apart, and three further on, wide apart (the pink discs). The left finds who is talking from how they stand and face (blue rings); the right sees people where they are. Watch whether each walks between them.",
  autodoor: "A sliding door in the wall across the room, open now, shuts at 4.5 s for 10 s; the other way is round the top of the wall. The left knows the door's timetable; the right sees it as it is now.",
  turn: "A crossroads of 2 m corridors. Someone comes up from the bottom and, at the crossing, turns left, towards the robot. The left is told the three ways they may go there; the right sees them where they are.",
  blind: "A 1.4 m corridor with doorways on both sides; people cross it from room to room, out of sight till they are nearly in the doorway. Both sides see only who is in sight. The left slows down while it cannot see through a doorway ahead (watch the note); the right goes at full speed.",
  corner: "A 2 m corridor turns a corner, and a T joins it; someone comes down each, out of sight till they turn towards the robot. Both sides see only who is in sight. Watch who makes way as they come round.",
  flow: "A 3 m corridor with two streams of people, one walking the robot's way and one coming at it, keeping right; they do not make way. Watch which side threads between the streams and which walks into them. The left finds people with its own laser (blue), and whoever has no ring it has not seen; the right is told exactly.",
  queue: "Four people queue at a counter across the robot's way, 1.3 m apart (the pink strip). The left finds the queue from how they stand and face (blue outline) and goes round its end; the right sees room between them.",
  lift: "A lift opens at 5 s and three people come out of it. The left expects them out and either way from there, keeps clear and goes in after them; the right goes for the door and meets them in it.",
  gap: "People come along a walkway both ways in bunches. The left works out when both lanes will be clear and crosses in the break; the right sets off whenever there is room now.",
  hurry: "Someone comes up from behind faster than the robot, down the middle of a corridor. The left moves over to the wall before they catch it up; the right keeps to the middle until they are upon it.",
  wheelchair: "A 1 m door, room for one. Someone in a wheelchair comes through it towards the robot. The left waits beside the door till they are through; the right goes for the door and meets them there.",
  carry: "Someone carries a wide box along a corridor with no room to pass. The left pulls into an alcove, or goes back out if it cannot be there in time; the right drives at them.",
  child: "A child stands by someone, then runs across without warning. The left gives a child more room, so it has time to get clear; the right passes close by and is caught.",
  counter: "A drone past a crowd at a counter. Here neither touches anyone and the right side gets there sooner: not every scene shows a difference.",
  crossing: "People cross a corridor at its side doors. Here both get through untouched.",
  crowdbot: "A real market crowd from CrowdBot_v2's tracks (CC BY 4.0), up to 56 people at once. The robot starts where the recorded robot Qolo came in and goes where it left; people step aside for it as fitted on these recordings. The left sees them only with its own laser and does not count on their making way, so it is often the later one; both seldom touch anyone. Tracks come from a detector and break; half of what is shown is filled in.",
  "crowdbot-aside": "The same market crowd, both sides on a forecast. The left is told people step aside for it and how far it has pushed each; the right sees them only where they are, walking on. Neither usually touches anyone; watch the right hang back for room the people would have made.",
  thor: "Real people: a lab recorded by motion capture in THÖR (CC BY 4.0), replayed on their own paths; walls are wherever nobody walked. They do not react to the robots. Try a few rounds: the forecast does not win them all.",
};
const WATCH_JA = {
  loft: "四足ロボットが階段を登って中2階へ行きます。階段は人が上り下りしています。左は地面の高さの上で計画し、人の間を登っていきます。人の位置は教わらず、体に付いたレーザー（青い面）で見つけ、体を傾けて階段の上も見ます。輪のない人は見えていません。右はコストマップと同じ 1 フロアの地図しかなく、階段も中2階も壁です。ゴールへの道がなく、その場で待ちます。",
  team: "4台のロボットが、両側から2台ずつ、幅0.9 m のドア1つを通り抜けます。人も歩いています。左は各ロボットが先に計画したロボットの経路を避けて時空間を予約し、ドアの前で順番を待ちます。右は互いを今の位置でしか見ず、ドアで鉢合わせます。",
  crawl: "高さ0.5 m の低いテーブルが部屋を横切って並び、回り道は奥の1か所だけで、そこを人が歩いています。左はしゃがんでテーブルの下をくぐります。右は立った時の高さしかないので、テーブルは壁です。人の間を回り道します。",
  meet: "ゴールは部屋を端から端へ歩いている人（緑の輪）で、その横に着くことです。左は予測から、相手が通りかかる所へ先回りします。右は相手の今の位置へ向かい、動くたびに向け直します。動くゴールを追いかける方式と同じで、後を追う形になります。",
  groups: "3 人が輪になって、2 人が向かい合って立ち話をしています（ピンクの円）。間を通れる幅はあり、周りを人が歩いています。会話の間を通り抜けるか、回り込むかを見てください。",
  talk: "2 人がロボットの通り道をはさんで 2.6 m 離れて、その先で 3 人が広く離れて立ち話をしています（ピンクの円）。左は立ち位置と向きから立ち話を見つけ（青い輪）、右は人を今の位置で見ます。人の間を通るかどうかを見てください。",
  autodoor: "部屋を仕切る壁に引き戸の自動ドア。今は開いていて、4.5 秒で閉まり 10 秒閉じたままです。もう 1 つの道は壁の上を回る道です。左はドアの時刻表を知っていて、右は今の状態だけを見ます。",
  turn: "幅 2 m の廊下の十字路。下から来た人が交差点で左、つまりロボットの方へ曲がります。左はその人が行きうる 3 つの道を教えられ、右は今の位置だけを見ます。",
  blind: "幅 1.4 m の廊下の両側にドアがあり、人が部屋から部屋へ横切ります。ドアの直前まで姿は見えません。どちらも見えている人しか知りません。左は先のドアの向こうが見えない間は減速します（表示のメモに注目）。右は全速力で進みます。",
  lobby: "6人がロビーを横切り、歩き続けます。右は今人がいる場所を避けて回り込み、そこで人と鉢合わせます。左の経路は人のチューブの間を縫って上っていきます。左は人の位置を教わらず、自分のレーザー（青い面）で見つけます。輪のない人は見えていません。右は正確な位置を教わっています。",
  corridor: "すれ違えない狭い廊下を、向こうから人が来ます。その人は前にロボットがいると立ち止まります。それを知っている左は、脇で待って人が出てから進みます。右は廊下の真ん中で鉢合わせ、どちらも動けなくなります。",
  door: "幅0.8 m のドアは一度に1人しか通れません。人は前にロボットがいると立ち止まります。両方とも通り抜けますが、人が止まると知っている左の方が早く抜けます。",
  passage: "唯一の通り道を、立ち話の人だかりがふさいでいます。その中を2人が歩いて抜けます。どちらのドローンも頭上を飛び越えますが、右は歩いて抜ける人をかすめます。",
  corner: "幅 2 m の廊下が角で曲がり、T 字路も合流しています。どちらからも人が来て、ロボットの方へ曲がるまで見えません。どちらも見えている人しか知りません。角から現れた人をどちらが避けるかを見てください。",
  flow: "幅 3 m の廊下を、右側通行で人が 2 列に歩いています。1 列はロボットと同じ向き、もう 1 列は向かってきます。人は道を譲りません。どちらが 2 つの流れの間を縫い、どちらが流れにぶつかるかを見てください。左は人の位置を教わらず、自分のレーザー（青い面）で見つけます。輪のない人は見えていません。右は正確な位置を教わっています。",
  queue: "カウンターに 4 人が 1.3 m 間隔で並び、ロボットの通り道をふさいでいます（ピンクの帯）。左は立ち位置と向きから行列を見つけ（青い枠）、最後尾を回ります。右には人の間に通れる隙間が見えます。",
  lift: "5 秒でエレベーターが開き、3 人が降りてきます。左は降りてくることと左右どちらへも行きうることを見込み、邪魔にならない所で待ってから乗ります。右は扉へ向かい、出てくる人と鉢合わせします。",
  gap: "通路を両方向から人が固まって歩いてきます。左は両方の列が途切れる時を見積もり、切れ目で渡ります。右は今空いていれば渡り始めます。",
  hurry: "後ろから、ロボットより速い人が通路の真ん中を歩いてきます。左は追いつかれる前に壁際へ寄って先に行かせます。右はすぐ後ろに来られるまで真ん中を進みます。",
  wheelchair: "幅 1 m のドアを、車いすの人がこちらへ通ってきます。左は通り終わるまで脇で待ちます。右はドアへ向かい、鉢合わせします。",
  carry: "すれ違えない廊下を、大きな箱を運ぶ人が来ます。左はくぼみに入って通し、間に合わなければ部屋まで戻ります。右はそのまま向かっていきます。",
  child: "大人のそばに立つ子どもが、前ぶれなく走って横切ります。左は子どもに余分に間を空けて通るので、避ける時間があります。右は近くを通り、よけきれません。",
  counter: "カウンター前の人だかりの横を、ドローンが抜けます。ここではどちらも誰にも触れず、右の方が早く着きます。どの場面でも差が出るわけではありません。",
  crossing: "廊下の横のドアから人が横切ります。ここではどちらも誰にも触れずに通り抜けます。",
  crowdbot: "CrowdBot_v2（CC BY 4.0）の記録から作った本物の市場の人混みで、同時に最大56人います。記録されたロボット Qolo が入ってきた所から出ていった所へ向かいます。人はこの記録から当てはめた避け方で道を譲ります。左は自分のレーザーだけで人を見て、よけてもらうことを当てにしないので、右より遅く着くことが多いです。どちらもめったに人に触れません。検出器による追跡は途切れるので、表示する動きの半分は補ったものです。",
  "crowdbot-aside": "同じ市場の人混みで、左右とも予測で計画します。左は人がよけてくれることと、どれだけ押しのけたかを知っています。右は人を今の位置からそのまま歩き続けるとだけ見ます。どちらもたいてい誰にも触れません。右が、人が空けてくれるはずの道を待ってしまう所を見てください。",
  thor: "本物の人です。THÖR（CC BY 4.0）がモーションキャプチャで記録した実験室を、それぞれの実際の経路で再生します。誰も歩かなかった所は壁です。人はロボットに反応しません。何ラウンドか試してください。予測が毎回勝つわけではありません。",
};
const ready = new Set();
let paused = false;
// Rounds: both sides from the same start to the same goal.
const wins = { forecast: 0, now: 0, tie: 0 };
let round = null, roundNo = 0, roundTimer = 0;
const JA = document.documentElement.lang === "ja";
const W = JA ? WATCH_JA : WATCH;
const NAMES = {
  costmap: JA ? { forecast: "予測", now: "コストマップ" } : { forecast: "forecast", now: "costmap view" },
  aside: JA ? { forecast: "知っている側", now: "知らない側" } : { forecast: "knowing", now: "not knowing" },
};
let NAME = NAMES.costmap;
// What each pane and score says it is, per comparison.
const HEAD = {
  forecast: $("pane-forecast").querySelector("header").innerHTML,
  now: $("pane-now").querySelector("header").innerHTML,
  winsF: $("score-forecast").querySelector("span").textContent,
  winsN: $("score-now").querySelector("span").textContent,
};
const HEAD_ASIDE = JA
  ? {
      forecast: "<b>人がよけると知っている</b><span>探索が、近くの8人をどれだけ押しのけたかを持ち運ぶ</span>",
      now: "<b>知らない</b><span>同じ予測。人は今の位置からそのまま歩き続けると見る</span>",
      winsF: "知っている側の勝ち",
      winsN: "知らない側の勝ち",
    }
  : {
      forecast: "<b>Knows people step aside</b><span>its search carries how far it pushes the nearest eight people off their way</span>",
      now: "<b>Does not know</b><span>the same forecast, people seen where they are, walking on</span>",
      winsF: "rounds won knowing",
      winsN: "rounds won not knowing",
    };
// On the stairs, in the lobby and in the two-way corridor the left has only its own laser.
const HEAD_EYES = JA
  ? "<b>人がこれから居る場所</b><span>自分のレーザーで見つけた人だけの予測。人の位置は教わらない</span>"
  : "<b>Where people will be</b><span>a forecast of those its own laser finds; nobody tells it where people are</span>";
function setPair(aside, eyes) {
  const h = aside ? HEAD_ASIDE : HEAD;
  NAME = aside ? NAMES.aside : NAMES.costmap;
  $("pane-forecast").querySelector("header").innerHTML = eyes ? HEAD_EYES : h.forecast;
  $("pane-now").querySelector("header").innerHTML = h.now;
  $("score-forecast").querySelector("span").textContent = h.winsF;
  $("score-now").querySelector("span").textContent = h.winsN;
}
const L = JA
  ? {
      round: (n) => `第${n}ラウンド`,
      free: "自由プレイ",
      ties: (n) => `引き分け ${n}`,
      tie: "引き分け",
      wins: (w) => `${NAME[w]}の勝ち`,
      say: (r) => (r ? `${r.time.toFixed(1)} 秒・接触 ${r.contacts} 回` : "着かず"),
      line: (n, scene, f, c, res) => `第${n}ラウンド（${scene}）: ${NAME.forecast} ${f}／${NAME.now} ${c} — ${res}`,
      play: "再生",
      pause: "一時停止",
      sec: " 秒",
    }
  : {
      round: (n) => `Round ${n}`,
      free: "Free play",
      ties: (n) => `${n} tie${n === 1 ? "" : "s"}`,
      tie: "tie",
      wins: (w) => NAME[w] + " wins",
      say: (r) => (r ? `${r.time.toFixed(1)} s, ${r.contacts} contact${r.contacts === 1 ? "" : "s"}` : "did not get there"),
      line: (n, scene, f, c, res) => `Round ${n} (${scene}): ${NAME.forecast} ${f}; ${NAME.now} ${c} — ${res}`,
      play: "Play",
      pause: "Pause",
      sec: " s",
    };
function startRound() {
  clearTimeout(roundTimer);
  roundNo++;
  round = { res: { forecast: null, now: null }, t: { forecast: 0, now: 0 }, firstAt: null, expect: false };
  $("round-state").textContent = L.round(roundNo);
  for (const p of Object.values(panes)) p.classList.remove("won");
}
function freePlay() {
  round = null;
  $("round-state").textContent = L.free;
}
function finish() {
  const { forecast: f, now: n } = round.res;
  let w = "tie";
  const score = (r) => (r ? r.contacts : Infinity);
  if (!f && !n) w = "tie";
  else if (score(f) !== score(n)) w = score(f) < score(n) ? "forecast" : "now";
  else if (f && n && Math.abs(f.time - n.time) > 0.5) w = f.time < n.time ? "forecast" : "now";
  wins[w]++;
  $("score-forecast").querySelector("b").textContent = wins.forecast;
  $("score-now").querySelector("b").textContent = wins.now;
  $("ties").textContent = L.ties(wins.tie);
  $("score-forecast").classList.toggle("win", wins.forecast > wins.now);
  $("score-now").classList.toggle("win", wins.now > wins.forecast);
  if (w !== "tie") panes[w].classList.add("won");
  const res = w === "tie" ? L.tie : L.wins(w);
  const li = document.createElement("li");
  li.className = w === "forecast" ? "f" : w === "now" ? "n" : "";
  li.textContent = L.line(roundNo, $("scene").selectedOptions[0].textContent, L.say(f), L.say(n), res);
  $("rounds").prepend(li);
  while ($("rounds").children.length > 8) $("rounds").lastChild.remove();
  $("round-state").textContent = `${L.round(roundNo)}: ${res}`;
  round = null;
  if ($("autoround").checked) roundTimer = setTimeout(nextRound, 2500);
}
function nextRound() {
  both({ cmd: "reset" });
  startRound();
  round.expect = true;
  send("forecast", { cmd: "pickgoal" });
}
// A side that has not arrived 30 s after the other, or 90 s in all, did
// not get there.
function checkRound() {
  if (!round) return;
  const { res, t } = round;
  const done = res.forecast && res.now;
  const late = round.firstAt != null && Math.max(t.forecast, t.now) - round.firstAt > 30;
  const long = Math.min(t.forecast, t.now) > 90;
  if (done || late || long) finish();
}

function send(which, m) { frames[which].contentWindow.postMessage(m, location.origin); }
function both(m) { for (const k of Object.keys(frames)) send(k, m); }
function layers() { both({ cmd: "layers", st: $("st").checked, cost: $("cost").checked }); }
// The scenes as buttons, by kind, from the select's own groups.
const chips = new Map();
for (const g of $("scene").querySelectorAll("optgroup")) {
  const row = document.createElement("div"), kind = document.createElement("b");
  kind.textContent = g.label;
  row.append(kind);
  for (const o of g.querySelectorAll("option")) {
    const b = document.createElement("button");
    b.textContent = o.textContent;
    b.dataset.pick = o.value;
    b.setAttribute("aria-pressed", o.selected);
    b.addEventListener("click", () => { loadScene(o.value); startRound(); });
    chips.set(o.value, b);
    row.append(b);
  }
  $("scenes").append(row);
}
function markScene(name) {
  for (const [v, b] of chips) b.setAttribute("aria-pressed", v === name);
  // On a phone they are one long row: bring the one playing into it.
  const box = $("scenes"), a = chips.get(name)?.getBoundingClientRect(), r = box.getBoundingClientRect();
  if (a) box.scrollLeft += a.left - r.left - (r.width - a.width) / 2;
}
// The scene is in the page's address, so a link opens the one playing; the
// other language opens the same.
function addressScene(name) {
  const set = (href) => { const u = new URL(href, location.href); u.searchParams.set("scene", name); return u.href; };
  history.replaceState(null, "", set(location.href));
  for (const a of document.querySelectorAll("a.lang")) a.href = set(a.href);
}
function loadScene(name) {
  $("scene").value = name;
  markScene(name);
  addressScene(name);
  $("react").value = REACT[name] ?? "0";
  $("watch").textContent = W[name] ?? "";
  // One option compares knowing people step aside with not, both on a
  // forecast; every other, the forecast with a costmap's view.
  const aside = name === "crowdbot-aside";
  both({ cmd: "scene", name: aside ? "crowdbot" : name, react: Number($("react").value) });
  send("now", { cmd: "mode", value: aside ? "forecast" : "now", knows: !aside });
  // Knowing or not is compared with both told where people are.
  send("forecast", { cmd: "mode", value: "forecast", eyes: aside ? "told" : "look" });
  setPair(aside, ["loft", "lobby", "flow", "turn", "thor", "crowdbot"].includes(name));
  layers();
  if (paused) both({ cmd: "pause", value: true });
}

window.addEventListener("message", (e) => {
  if (e.origin !== location.origin) return;
  const which = Object.keys(frames).find((k) => frames[k].contentWindow === e.source);
  if (!which) return;
  const other = which === "forecast" ? "now" : "forecast";
  const m = e.data || {};
  if (m.ev === "ready") {
    ready.add(which);
    if (ready.size === 2) { loadScene($("scene").value); startRound(); }
  } else if (m.ev === "stats") {
    const p = panes[which];
    const set = (k, v) => { p.querySelector(`[data-k="${k}"]`).textContent = v; };
    set("contacts", m.contacts);
    set("closest", m.closest == null ? "–" : m.closest.toFixed(2) + " m");
    set("arrived", m.arrived == null ? "–" : m.arrived.toFixed(1) + L.sec);
    set("t", m.t.toFixed(1) + L.sec);
    set("status", m.status || "");
    p.classList.toggle("touching", !!m.touching);
    if (round) { round.t[which] = m.t; checkRound(); }
  } else if (m.ev === "arrived") {
    if (round && !round.res[which]) {
      round.res[which] = { time: m.time, contacts: m.contacts };
      if (round.firstAt == null) round.firstAt = round.t[which];
      checkRound();
    }
  } else if (m.ev === "camera") {
    if ($("sync").checked) send(other, { cmd: "camera", pos: m.pos, target: m.target });
  } else if (m.ev === "goal") {
    send(other, { cmd: "goal", goal: m.goal });
    // A goal set by hand: free play. (A round's own goal comes from
    // pickgoal, just after the round starts.)
    if (round && round.expect) round.expect = false;
    else if (round) freePlay();
  }
  else if (m.ev === "person") send(other, { cmd: "person", args: m.args });
  else if (m.ev === "remove") send(other, { cmd: "remove", k: m.k });
});

$("next").addEventListener("click", nextRound);
$("autoround").addEventListener("change", () => { if ($("autoround").checked && !round) nextRound(); });
// From behind each robot at eye height; the space-time tubes would only
// get in the way there, so they go.
$("follow").addEventListener("change", () => {
  const on = $("follow").checked;
  if (on && $("st").checked) { $("st").checked = false; layers(); }
  $("sync").disabled = on;
  both({ cmd: "follow", value: on });
});
$("react").addEventListener("change", () => both({ cmd: "react", value: Number($("react").value) }));
$("st").addEventListener("change", layers);
$("cost").addEventListener("change", layers);
$("restart").addEventListener("click", () => { both({ cmd: "reset" }); startRound(); });
$("pause").addEventListener("click", () => {
  paused = !paused;
  $("pause").textContent = paused ? L.play : L.pause;
  both({ cmd: "pause", value: paused });
});
document.querySelectorAll("[data-tool]").forEach((b) =>
  b.addEventListener("click", () => {
    document.querySelectorAll("[data-tool]").forEach((o) => o.setAttribute("aria-pressed", o === b));
    both({ cmd: "tool", value: b.dataset.tool });
  })
);
document.querySelectorAll("[data-scene]").forEach((b) =>
  b.addEventListener("click", () => { loadScene(b.dataset.scene); startRound(); document.querySelector(".panes").scrollIntoView({ behavior: "smooth", block: "center" }); })
);
// The scene asked for in the address; without one, or not one of these, the
// lobby.
const asked = new URLSearchParams(location.search).get("scene");
$("scene").value = chips.has(asked) ? asked : "lobby";
$("watch").textContent = W[$("scene").value];
markScene($("scene").value);
