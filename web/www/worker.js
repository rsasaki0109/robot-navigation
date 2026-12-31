// Runs the planner (nav.wasm) off the page's thread: {map} sets the map, {ground}
// the ground to walk on,
// {tops} what the laser looks at, {sense} takes a scan and posts back what
// it shows, {survey} one for a map of its own, {plan} plans and posts back {plan, facing, ms} or {error, ms}; when there is
// no plan, again with each of `retry` in turn, `tried` of them.
let ex = null;
const enc = new TextEncoder();
const dec = new TextDecoder();
const ready = WebAssembly.instantiateStreaming(fetch("nav.wasm"), {}).then((m) => {
  ex = m.instance.exports;
});

function call(fn, obj) {
  const bytes = enc.encode(JSON.stringify(obj));
  const p = ex.alloc(bytes.length);
  new Uint8Array(ex.memory.buffer, p, bytes.length).set(bytes);
  const r = ex[fn](p, bytes.length);
  ex.dealloc(p, bytes.length);
  return r;
}

onmessage = async (e) => {
  await ready;
  const { kind, id, looked, body } = e.data;
  if (kind === "map") {
    call("set_map", body);
    return;
  }
  if (kind === "tops" ? !ex.set_tops : kind !== "map" && kind !== "ground" && !ex[kind]) {
    // The browser still has a nav.wasm from before it had eyes.
    if (kind !== "tops") postMessage({ id, blind: true });
    return;
  }
  if (kind === "tops") {
    call("set_tops", body);
    return;
  }
  if (kind === "ground") {
    call("set_ground", body);
    return;
  }
  const t0 = performance.now();
  const ask = (what) => {
    const r = BigInt.asUintN(64, BigInt(call(kind, what)));
    const ptr = Number(r >> 32n);
    const len = Number(r & 0xffffffffn);
    const text = dec.decode(new Uint8Array(ex.memory.buffer, ptr, len).slice());
    ex.dealloc(ptr, len);
    return JSON.parse(text);
  };
  let reply = ask(body), tried = 0;
  while (reply.error && e.data.retry && tried < e.data.retry.length) reply = ask({ ...body, ...e.data.retry[tried++] });
  reply.tried = tried;
  reply.ms = performance.now() - t0;
  reply.id = id;
  reply.looked = looked;
  postMessage(reply);
};
