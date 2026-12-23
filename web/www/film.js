// The chapters under the video at the top: each plays the whole film from
// its scene, in the same place. Without this file they are plain links to
// the film at that time.
const video = document.querySelector(".top video");
const links = [...document.querySelectorAll(".chapters a")];
const at = (a) => Number(a.hash.slice(3));
const file = (a) => new URL(a.href).pathname;
const showing = () => new URL(video.currentSrc || video.src, location.href).pathname;

function mark() {
  let on = null;
  for (const a of links) if (file(a) === showing() && video.currentTime >= at(a) - 0.05) on = a;
  for (const a of links) {
    if (a === on) a.setAttribute("aria-current", "true"); else a.removeAttribute("aria-current");
  }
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
    video.src = a.getAttribute("href").split("#")[0];
  }
  video.scrollIntoView({ block: "nearest" });
});
video.addEventListener("timeupdate", mark);
video.addEventListener("seeked", mark);
mark();
