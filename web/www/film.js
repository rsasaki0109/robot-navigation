// On a phone, the upright cuts of the videos.
if (matchMedia("(max-width: 700px)").matches) {
  for (const [where, name] of [[".clip video", "follow"], ["#pushed video", "pushed"], ["#located video", "located"], ["#six video", "six"], ["#heavy video", "heavy"], ["#minute video", "pains"], ["#stairs video", "stairs"], ["#survey video", "survey"], ["#lost video", "lost"], ["#hole video", "hole"]]) {
    const clip = document.querySelector(where);
    if (!clip) continue;
    clip.dataset.poster = `${name}_vertical.jpg`;
    clip.src = `${name}_vertical.mp4`;
  }
}
// Their stills, large together, as each comes near.
const near = new IntersectionObserver((seen) => {
  for (const { target, isIntersecting } of seen) if (isIntersecting) {
    target.poster = target.dataset.poster;
    near.unobserve(target);
  }
}, { rootMargin: "800px" });
for (const v of document.querySelectorAll("video[data-poster]")) near.observe(v);

// The chapters under the video at the top: each plays the whole film from
// its scene, in the same place. Without this file they are plain links to
// the film at that time.
const video = document.querySelector(".top video");
const links = [...document.querySelectorAll(".chapters a")];
const at = (a) => Number(a.hash.slice(3));
const file = (a) => new URL(a.href).pathname;
// The first film comes smaller, as AV1, where the browser plays that.
const showing = () => new URL(video.currentSrc || video.src, location.href).pathname.replace("_av1.", ".");

// Below them, a link to try the scene on the screen in compare.html; every
// scene, while a title or the end card shows.
const tryIt = document.querySelector(".top .try");
const every = { href: tryIt.getAttribute("href"), text: tryIt.textContent };
const NAMES = new Map(links.filter((a) => a.dataset.scene)
  .map((a) => [a.dataset.scene, a.lastChild.textContent.trim()]));
function sceneOn(a) {
  if (!a?.dataset.scenes) return a?.dataset.scene;
  // The 30 s cut: "scene@from" for each clip.
  let on = "";
  for (const c of a.dataset.scenes.split(" ")) {
    const [name, from] = c.split("@");
    if (video.currentTime >= Number(from)) on = name;
  }
  return on;
}

function mark() {
  let on = null;
  for (const a of links) if (file(a) === showing() && video.currentTime >= at(a) - 0.05) on = a;
  for (const a of links) {
    if (a === on) a.setAttribute("aria-current", "true"); else a.removeAttribute("aria-current");
  }
  const scene = sceneOn(on);
  tryIt.href = scene ? `${every.href}?scene=${scene}` : every.href;
  tryIt.textContent = scene ? tryIt.dataset.one.replace("{}", NAMES.get(scene)) : every.text;
}

for (const a of links) a.addEventListener("click", (e) => {
  if (e.ctrlKey || e.metaKey || e.shiftKey || e.altKey) return;
  e.preventDefault();
  const go = () => {
    video.currentTime = at(a);
    video.play().catch(() => {}); // Refused: the controls are there.
    mark();
  };
  if (showing() === file(a)) go();
  else {
    video.loop = a.dataset.loop !== undefined;
    video.setAttribute("aria-label", a.dataset.label || a.closest(".chapters").getAttribute("aria-label"));
    video.addEventListener("loadedmetadata", go, { once: true });
    if (video.loop) { video.removeAttribute("src"); video.load(); } // Its own two <source>s.
    else video.src = a.getAttribute("href").split("#")[0];
  }
  video.scrollIntoView({ block: "nearest" });
});
video.addEventListener("timeupdate", mark);
video.addEventListener("seeked", mark);
mark();
