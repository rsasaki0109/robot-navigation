// The 3D models of the demo, built from primitives (no downloaded assets):
// people who walk, furniture, floors and the robots' bodies. Each model
// faces +x in its own frame; the sim's heading turns it.
import * as THREE from "three";
import { surface as picture } from "./room.js";

const std = (color, extra = {}) => new THREE.MeshStandardMaterial({ color, roughness: 0.75, ...extra });

// ---------------------------------------------------------------- people

const CLOTHES = ["#b55439", "#96734d", "#477775", "#40557b", "#d2a04c", "#744862", "#68849a", "#495e48", "#c18c81", "#893d48", "#558780", "#cbc1a9"];
const TROUSERS = ["#23262d", "#2e3a52", "#4a4f57", "#5a5146", "#1d1f24", "#3a4250"];
const SKIN = ["#f1c9a5", "#e0ac83", "#c68c62", "#8d5a3b", "#f5d6bd", "#b07650"];
const HAIR = ["#2b211c", "#4a3424", "#7a5a3a", "#151515", "#a9865b", "#8c8c8c"];
const matCache = new Map();
const cached = (color, extra) => {
  const key = color + JSON.stringify(extra || {});
  if (!matCache.has(key)) matCache.set(key, std(color, extra));
  return matCache.get(key);
};

const geometries = new Map();
function shared(key, build) {
  if (!geometries.has(key)) geometries.set(key, build());
  return geometries.get(key);
}

function part(parent, geo, material, x, y, z, shadow = false) {
  const mesh = new THREE.Mesh(geo, material);
  mesh.position.set(x, y, z);
  mesh.castShadow = shadow;
  parent.add(mesh);
  return mesh;
}

function joint(parent, x, y, z) {
  const group = new THREE.Group();
  group.position.set(x, y, z);
  parent.add(group);
  return group;
}

// Join horizontal rings, bottom to top. Separate cap vertices keep rims crisp.
function surface(rings, smooth = true) {
  const points = rings.flat(2), indices = [];
  const count = rings[0].length;
  for (let row = 1; row < rings.length; row++) {
    for (let j = 0; j < count; j++) {
      const a = (row - 1) * count + j, b = a + 1 - (j === count - 1 ? count : 0);
      indices.push(a, a + count, b, b, a + count, b + count);
    }
  }
  for (const top of [false, true]) {
    const start = points.length / 3;
    points.push(...rings[top ? rings.length - 1 : 0].flat());
    for (let i = 1; i < count - 1; i++) {
      const a = start + i;
      indices.push(start, top ? a + 1 : a, top ? a : a + 1);
    }
  }
  let geo = new THREE.BufferGeometry();
  geo.setAttribute("position", new THREE.Float32BufferAttribute(points, 3));
  geo.setIndex(indices);
  if (!smooth) geo = geo.toNonIndexed();
  geo.computeVertexNormals();
  return geo;
}

// Each section gives height, fore-aft and lateral radii, forward offset
// and optional slope (e.g. the hairline rises towards the forehead).
function profile(rows, count = 12) {
  return surface(rows.map(([y, rx, rz, offset = 0, slope = 0]) =>
    Array.from({ length: count }, (_, j) => {
      const angle = j * 2 * Math.PI / count;
      return [offset + rx * Math.cos(angle), y + slope * Math.cos(angle), rz * Math.sin(angle)];
    })));
}

const box = new THREE.BoxGeometry();
const ball = new THREE.SphereGeometry(1, 10, 7);
function block(parent, material, x, y, z, w, h, d, shadow = false) {
  const mesh = part(parent, box, material, x, y, z, shadow);
  mesh.scale.set(w, h, d);
  return mesh;
}

const G = {
  thigh: profile([[-.45,.046,.044],[-.41,.061,.058],[-.30,.066,.064],
    [-.13,.089,.078],[0,.092,.077],[.05,.065,.061]]),
  // Only the section from just inside the hem to the knee is visible.
  skirtThigh: profile([[-.45,.046,.044],[-.41,.061,.058],[-.27,.063,.054]]),
  shin: profile([[-.405,.054,.052],[-.38,.059,.055],[-.32,.052,.05],
    [-.16,.068,.059,-.009],[-.05,.057,.055],[0,.06,.058],[.04,.043,.043]]),
  sole: profile([[0,.106,.049,.024],[.008,.112,.052,.024],[.023,.111,.052,.024]],16),
  shoe: profile([[.022,.11,.051,.024],[.044,.108,.051,.024],[.062,.092,.048,.011],
    [.085,.065,.046,-.009],[.112,.052,.044,-.008]],16),
  hips: profile([[-.065,.075,.117],[-.026,.104,.15],[.046,.109,.154],[.095,.099,.142]]),
  belt: profile([[.068,.108,.152],[.102,.106,.15]]),
  torso: profile([[.101,.107,.151],[.12,.115,.16],[.15,.106,.148],
    [.215,.098,.132],[.352,.126,.167,.009],[.441,.112,.192],
    [.487,.091,.177],[.527,.072,.09],[.532,.059,.069]],16),
  collar: profile([[.505,.084,.099],[.523,.081,.091],[.548,.068,.073,0,-.014]]),
  upper: profile([[-.33,.025,.026],[-.30,.044,.041],[-.24,.046,.043],
    [-.13,.057,.048],[-.055,.061,.056],[.01,.062,.057],[.05,.043,.042],[.062,.018,.02]]),
  short: profile([[-.16,.064,.055],[-.15,.065,.056],[-.04,.068,.062],
    [.018,.064,.058],[.057,.043,.04],[.068,.018,.02]]),
  forearm: profile([[-.265,.032,.028],[-.225,.034,.031],[-.11,.047,.042,.005],
    [-.06,.05,.044],[0,.043,.041],[.027,.029,.028]]),
  cuff: profile([[-.27,.036,.032],[-.232,.038,.035]],10),
  hand: profile([[-.406,.015,.011,.004],[-.39,.034,.017,.006],[-.334,.042,.024],
    [-.30,.039,.025],[-.255,.029,.024],[-.24,.026,.023]],10),
  shorts: profile([[-.32,.077,.071],[-.306,.078,.072],[-.12,.094,.08],[.035,.091,.077]]),
  skirt: profile([[-.302,.212,.213,.031],[-.27,.203,.206,.028],[-.09,.145,.175],
    [.025,.123,.165],[.11,.11,.147]],20),
  coat: profile([[-.16,.16,.189],[-.14,.159,.188],[.02,.133,.175],[.17,.113,.146]]),
  hood: profile([[.327,.032,.045,-.112],[.41,.06,.124,-.102],
    [.508,.078,.142,-.082],[.56,.067,.105,-.064]]),
  neck: profile([[.49,.064,.06],[.54,.052,.049],[.636,.054,.05,.016]]),
  head: profile([[-.112,.031,.033,.049],[-.096,.058,.056,.032],
    [-.071,.078,.068,.016],[-.032,.096,.081,.005],[.012,.101,.083],
    [.06,.096,.081,-.005],[.097,.068,.06,-.009],[.114,.029,.029]],16),
  hair: profile([[-.027,.102,.085,-.012,.083],[.021,.111,.092,-.008,.045],
    [.076,.098,.09,-.01,.012],[.113,.072,.066,-.008],[.13,.033,.032]],16),
  locks: profile([[-.212,.046,.082,-.083],[-.158,.074,.105,-.069],
    [-.05,.078,.099,-.053],[.048,.065,.089,-.049]]),
  detail: profile([[-1,.08,.08],[-.81,.59,.59],[-.31,.95,.95],
    [.31,.95,.95],[.81,.59,.59],[1,.08,.08]],10),
  nose: profile([[-.012,.012,.013],[0,.02,.014],[.04,.005,.006,-.012]],8),
};
const pick = (list, n, salt) => list[Math.abs(Math.floor(Math.sin(n * 12.9898 + salt * 78.233) * 43758.5453)) % list.length];

function personHead(chest, skin, hair, style) {
  const head = joint(chest,.026,.698,0);
  const ink = cached("#302324");
  part(head,G.head,skin,0,0,0,true);
  part(head,G.nose,skin,.1,-.029,0);
  part(head,G.detail,cached("#854e45"),.094,-.064,0).scale.set(.005,.004,.024);
  for (const side of [-1,1]) {
    part(head,G.detail,skin,-.008,-.024,side*.081).scale.set(.018,.034,.014);
    part(head,G.detail,ink,.093,.001,side*.034).scale.set(.007,.007,.01);
    part(head,G.detail,hair,.092,.021,side*.036).scale.set(.006,.005,.021);
  }
  if (style !== 5) part(head,G.hair,hair,0,0,0);
  if (style === 1) {
    const fringe = part(head,G.detail,hair,.063,.087,.018);
    fringe.scale.set(.052,.042,.078);
    fringe.rotation.x = .38;
  }
  if (style === 2) part(head,G.locks,hair,0,0,0);
  if (style === 3) part(head,G.detail,hair,-.132,-.06,0).scale.set(.043,.135,.043);
  if (style === 4) part(head,G.detail,hair,-.092,.089,0).scale.set(.062,.06,.062);
  return head;
}

// Shoulder and forearm angles are in radians. Length and reach scale the
// upper arm and forearm to keep the hands close during each gesture.
const phoneArm = { shoulder:.14, spread:.03, length:1, lift:2.55, inward:.49, reach:.84, arc:.14 };
const crossedLeft = { shoulder:.38, spread:.19, length:.94, lift:2.12, inward:1.33, reach:.65, stagger:-.24 };
const crossedRight = { shoulder:.41, spread:.19, length:.79, lift:2.84, inward:.94, reach:.74, stagger:.27 };
const wavingArm = { shoulder:.42, spread:.16, length:.73, lift:3.065, inward:.075, reach:1,
  arc:-.19, stagger:.055, roll:1.4 };

// `kind`: "chair" for someone in a wheelchair, "load" for someone
// carrying a wide box, "child" for a child of about six.
export function makePerson(n, kind = "") {
  const g = new THREE.Group();
  const build = [.91,1,1.07,.97,1.04,.94][n % 6];
  g.scale.y = .94 + .01 * ((7*n) % 13);
  const outfit = n % 6;
  const tee = outfit === 0 || outfit === 4, shorts = outfit === 4;
  const coat = outfit === 1, skirt = outfit === 2, hoodie = outfit === 3;
  const shirt = cached(CLOTHES[n % CLOTHES.length]), pants = cached(TROUSERS[(5*n) % 6]);
  const skin = cached(SKIN[(n*5 + Math.floor(n/4)) % 6]);
  const hair = cached(pick(HAIR,n,4), { roughness: .9 });
  const trim = cached(shirt.color.clone().multiplyScalar(.57).getHex());
  const sneakers = tee || hoodie;
  const shoe = cached(sneakers ? "#364153" : "#392d29");
  const sole = cached(sneakers ? "#e1dccf" : "#211e20");
  const body = joint(g,0,.91,0);
  const pelvis = joint(body,0,0,0);
  part(pelvis,skirt ? G.skirt : G.hips,pants,0,0,0);
  if (coat) part(pelvis,G.coat,shirt,0,0,0);
  else part(pelvis,G.belt,hoodie ? trim : shoe,0,0,0);
  const chest = joint(body,0,0,0);
  part(chest,G.torso,shirt,0,0,0,true).scale.set(build,1,build);
  part(chest,G.collar,trim,0,0,0);
  if (hoodie) {
    part(chest,G.hood,shirt,0,0,0);
    for (const side of [-1,1])
      block(chest,cached("#d9ccb4"),.115,.436,side*.036,.008,.155,.008).rotation.z = .23;
  }
  if (coat) {
    for (let i = 0; i < 4; i++)
      part(chest,G.detail,shoe,[.115,.109,.119,.129][i],.123+.083*i,0).scale.set(.007,.013,.013);
  }
  part(chest,G.neck,skin,0,0,0);
  const head = personHead(chest,skin,hair,(n + Math.floor(n/6)) % 6);
  const shoulderZ = .158+.085*(build-1);
  const limbs = [-1,1].map(side => {
    const arm = joint(chest,0,.436,side*shoulderZ);
    const elbow = joint(arm,0,-.3,0);
    const upper = part(arm,G.upper,tee ? skin : shirt,0,0,0);
    const sleeve = tee && part(arm,G.short,shirt,0,0,0);
    part(elbow,G.forearm,tee ? skin : shirt,0,0,0);
    if (!tee) part(elbow,G.cuff,trim,0,0,0);
    part(elbow,G.hand,skin,0,0,0);
    const thumb = part(elbow,G.detail,skin,.038,-.323,-side*.014);
    thumb.scale.set(.015,.038,.015);
    thumb.rotation.z = .38;
    const hip = joint(body,0,0,side*.073);
    const knee = joint(hip,0,-.42,0);
    const foot = joint(knee,0,-.42,0);
    const fabric = shorts || skirt ? skin : pants;
    part(hip,skirt ? G.skirtThigh : G.thigh,fabric,0,0,0,true).scale.set(shorts || skirt ? .84 : 1,1,.94);
    if (shorts) part(hip,G.shorts,pants,0,0,0);
    part(knee,G.shin,fabric,0,0,0,true).scale.set(shorts || skirt ? .79 : 1,1,.9);
    part(foot,G.shoe,shoe,0,-.08,0);
    part(foot,G.sole,sole,0,-.08,0).name = "sole";
    return { side, arm, upper, sleeve, elbow, thumb, hip, knee, foot };
  });
  const right = limbs[1];
  const phone = block(right.elbow,cached("#19212b"),.019,-.36,-.018,.012,.135,.067);
  let nod = 0;
  const weight = n % 2 ? 1 : -1;
  g.userData.pose = (phase, amount) => {
    const c = Math.cos(phase), s = Math.sin(phase), rest = 1-amount;
    const twist = .075*c*amount + .035*weight*rest;
    const sway = .012*s*amount + .018*weight*rest;
    const lean = .065*amount;
    // The support ankle travels nearly linearly through mid-stance.
    // Set pelvis height from that leg's length and loading response.
    const stride = amount*c*(.226+.004*s*s);
    const supportX = stride-.073*.075*c*amount;
    const loading = Math.max(0,c*s)*Math.abs(c)**3;
    const length = .84*Math.cos(.045+.15*amount*loading);
    const heel = .065*amount*c**8;
    const height = .08*Math.cos(heel)+.082*Math.sin(heel);
    body.position.set(-.024,height+Math.sqrt(length*length-supportX*supportX),sway);
    pelvis.rotation.set(0,twist,0);
    chest.rotation.set(0,-twist,-lean);
    head.quaternion.copy(chest.quaternion).invert();

    nod = 0;
    phone.visible = false;
    right.thumb.position.y = -.323;
    for (const {side,arm,upper,sleeve,elbow,hip,knee,foot} of limbs) {
      arm.position.y = .436;
      arm.position.z = side*shoulderZ;
      upper.scale.y = 1;
      if (sleeve) sleeve.scale.y = 1;
      elbow.position.y = -.3;
      elbow.scale.y = 1;
      elbow.rotation.set(0,0,0,"XYZ");
      const reach = side*c, swing = Math.max(0,-side*s);
      const drive = -reach*amount;
      elbow.rotation.z = .25+.24*amount+.06*drive;
      // Bias the upper arm back to balance the bent forearm.
      arm.rotation.set(side*.035*drive*drive,0,-.065*rest-.20*amount+.185*drive,"XYZ");

      // Keep the feet in separate tracks even as weight transfers.
      hip.position.set(.073*side*twist,0,side*(.086+.023*rest)-sway);
      // Let the heel trail the knee through the first half of swing.
      const trail = amount*swing*swing;
      const dx = side*supportX-.104*trail*(1+.45*reach);
      const roll = (reach > 0 ? heel : -(.082/.130)*heel)-.45*trail*(1-reach);
      // Measure from the lowest rim of the sole, then solve the two
      // equal leg segments using half the knee angle.
      const sin = Math.sin(roll);
      const ankle = .08*Math.cos(roll)-.024*sin+.106*Math.abs(sin);
      const dy = body.position.y-ankle-.052*amount*trail;
      const half = Math.acos(Math.min(1,Math.hypot(dx,dy)/.84));
      const angle = Math.atan2(dx,dy);
      hip.rotation.z = angle+half;
      knee.rotation.z = -2*half;
      foot.rotation.z = roll-angle+half;
    }
  };
  // Aim the forearm in chest space, independently of the shoulder.
  // Fold inward through the middle of the lift to clear the torso.
  const rotation = head.rotation.clone();
  const target = new THREE.Quaternion();
  function bend({side,arm,upper,elbow}, w, pose) {
    const {shoulder,spread,length,lift,inward,reach,arc=0,stagger=0,roll=0} = pose;
    const start = arm.rotation.z + elbow.rotation.z;
    const fold = 4*w*(1-w);
    arm.rotation.set(arm.rotation.x*(1-w)+side*spread*w,0,
      arm.rotation.z*(1-w)+shoulder*w+arc*fold);
    upper.scale.y = 1+(length-1)*w;
    elbow.position.y = -.3*upper.scale.y;
    elbow.scale.y = 1+(reach-1)*w-.29*fold;
    // Undo the shoulder bend while retaining the residual walking sway.
    elbow.rotation.set(-side*spread*w,0,-arm.rotation.z,"ZXY");
    rotation.set(side*(inward*w+(1.08-.5*inward)*fold),roll*w,
      start*(1-w)**3+lift*w+stagger*fold,"ZXY");
    elbow.quaternion.multiply(target.setFromEuler(rotation));
  }

  g.userData.gesture = (kind,w,t) => {
    if (!w || !kind) return;
    if (kind === 1) {
      bend(right,w,phoneArm);
      const scroll = Math.sin(5*t);
      right.thumb.position.y -= .012*w*scroll;
      phone.visible = true;
      phone.scale.set(.012*w,.135*w,.067*w);
      nod = -.4*w;
      head.rotateZ(nod);
    } else if (kind === 2) {
      bend(limbs[0],w,crossedLeft);
      bend(right,w,crossedRight);
    } else if (kind === 3) {
      for (let i=0; i<2; i++) {
        const {arm,elbow,side} = limbs[i];
        arm.rotation.set(arm.rotation.x*(1-w)+side*.05*w,0,arm.rotation.z*(1-w)-.32*w);
        elbow.rotation.set(side*.22*w,0,elbow.rotation.z*(1-w)+1.33*w);
        elbow.scale.y = 1-.38*w;
      }
    } else if (kind === 4) {
      // Fold the forearm first, then lift the elbow beside the head.
      const raise = Math.max(0,2*w-1);
      bend(right,Math.min(1,2*w),wavingArm);
      if (raise) {
        const {arm,upper,elbow} = right;
        const swing = -Math.sin(4*Math.PI*t);
        const fold = 4*raise*(1-raise);
        arm.position.y += .055*raise;
        arm.rotation.set(wavingArm.spread*(1-raise),(.30-.015*swing)*raise+.13*fold,
          wavingArm.shoulder+2.06*raise,"YXZ");
        upper.scale.y -= .09*raise+.34*fold;
        if (right.sleeve) right.sleeve.scale.y = 1-.4*raise-.33*fold;
        elbow.position.y = -.3*upper.scale.y;
        elbow.quaternion.copy(arm.quaternion).invert();
        // Swing on a diagonal around the head, keeping the palm forward.
        rotation.set(wavingArm.inward+(.25*swing+.035)*raise,wavingArm.roll,
          wavingArm.lift+(.155-.245*swing)*raise+.08*fold,"ZXY");
        elbow.quaternion.multiply(target.setFromEuler(rotation));
      }
    }
  };

  g.userData.look = (yaw,pitch) => {
    if (!yaw && !pitch) return;
    yaw = Math.max(-1.4,Math.min(1.4,yaw));
    pitch = pitch ? Math.max(-.5,Math.min(.5,pitch)) : nod;
    const turn = yaw-Math.max(-.9,Math.min(.9,yaw));
    chest.rotation.y += turn;
    // Tuck the shoulders slightly as the torso turns.
    limbs[0].arm.position.z += .01*Math.abs(turn);
    right.arm.position.z -= .01*Math.abs(turn);
    rotation.set(0,yaw,pitch,"YXZ");
    target.setFromEuler(rotation);
    head.quaternion.copy(chest.quaternion).invert().multiply(target);
  };
  if (kind === "chair") seat();
  if (kind === "load") load();
  if (kind === "child") child();
  g.userData.pose(0,0);
  return g;

  // About 1.15 m tall: a bigger head for the body, and quicker steps.
  function child() {
    g.scale.setScalar(.66);
    head.scale.setScalar(1.28);
    const walk = g.userData.pose;
    g.userData.pose = (phase, amount) => walk(phase*1.5, amount);
    g.userData.gesture = null;
  }

  // A flat box 0.84 m wide held in front in both arms.
  function load() {
    g.scale.y = 1;
    const carried = makeParcel();
    g.add(carried);
    const walk = g.userData.pose;
    g.userData.pose = (phase, amount) => {
      walk(phase, amount);
      chest.rotation.set(0,0,.05);
      head.quaternion.copy(chest.quaternion).invert();
      carried.position.y = 1.12+(body.position.y-.91);
      // Hands under its lower edge, arms wide.
      for (const {side,arm,elbow} of limbs) {
        arm.rotation.set(-side*.34,0,-.12);
        elbow.rotation.set(-side*.20,0,1.05);
      }
    };
    g.userData.gesture = null;
  }

  // In a wheelchair, pushing its rims: 0.66 m wide, 1.05 m long.
  function seat() {
    g.scale.y = 1;
    const chair = makeWheelchair();
    g.add(chair);
    const legs = Math.PI/2;
    g.userData.pose = (phase, amount) => {
      const push = Math.sin(phase*1.2);
      chair.userData.roll(phase);
      body.position.set(-.20,.57,0);
      pelvis.rotation.set(0,0,0);
      chest.rotation.set(0,0,-.06-.07*amount*(1+push));
      head.quaternion.copy(chest.quaternion).invert();
      nod = 0;
      phone.visible = false;
      for (const {side,arm,elbow,hip,knee,foot} of limbs) {
        hip.position.set(0,0,side*.09);
        hip.rotation.z = legs-.02; knee.rotation.z = -1.25; foot.rotation.z = -.30;
        arm.position.set(0,.436,side*shoulderZ);
        arm.rotation.set(-side*.22,0,-.42+.42*amount*push);
        elbow.position.y = -.3;
        elbow.rotation.set(side*.10,0,.95-.30*amount*push);
      }
    };
    g.userData.gesture = null;
  }
}

// The box of someone carrying one.
export function makeParcel() {
  const card = cached("#c39a63",{roughness:.9}), tape = cached("#e4d3a8",{roughness:.6});
  const carried = new THREE.Group();
  carried.position.set(.27,1.12,0);
  block(carried,card,0,0,0,.14,.58,.84,true);
  block(carried,tape,0,0,0,.144,.584,.06);
  for (const z of [-.27,.27]) block(carried,cached("#4d5a68"),.071,-.16,z,.004,.10,.14);
  return carried;
}

// `phase` goes up by pi for each 0.65 m; a wheel turns once in 1.88 m.
export function makeWheelchair() {
  const black = cached("#23282f",{roughness:.7}), tube = cached("#7d8893",{metalness:.6,roughness:.35});
  const chair = new THREE.Group();
  chair.position.x = -.12;
  block(chair,black,.02,.47,0,.44,.06,.42,true);
  block(chair,black,-.21,.72,0,.05,.42,.42,true);
  for (const z of [-.23,.23]) {
    block(chair,tube,0,.67,z,.34,.03,.04);
    block(chair,tube,-.21,.72,z,.035,.52,.035);
    block(chair,tube,.24,.44,z,.035,.05,.035);
    block(chair,tube,.36,.28,z*.8,.03,.36,.03).rotation.z = .5;
    block(chair,black,.50,.075,z*.45,.16,.025,.13);
    const caster = part(chair,shared("caster",() => new THREE.CylinderGeometry(.075,.075,.035,16).rotateX(Math.PI/2)),black,.30,.075,z*1.05);
    caster.castShadow = true;
  }
  const wheels = [-.29,.29].map(z => {
    const wheel = joint(chair,-.09,.30,z);
    part(wheel,shared("tyre",() => new THREE.TorusGeometry(.285,.016,8,32)),black,0,0,0,true);
    part(wheel,shared("rim",() => new THREE.TorusGeometry(.245,.008,6,32)),tube,0,0,Math.sign(z)*.03);
    for (let i = 0; i < 6; i++) block(wheel,tube,0,0,0,.55,.008,.008).rotation.z = i*Math.PI/6;
    return wheel;
  });
  chair.userData.roll = (phase) => { for (const w of wheels) w.rotation.z = -phase*.65/Math.PI/.30; };
  return chair;
}

// ---------------------------------------------------------------- furniture

const oak = cached("#ad8055",{roughness:.53}), walnut = cached("#795339");
const steel = cached("#aeb5bc",{metalness:.72,roughness:.32});
const frame = cached("#59616a",{metalness:.46,roughness:.48});
const stone = cached("#dedad1",{roughness:.42});

// Chamfered corners and a narrow bevel on both faces.
function slab(g, mat, w, h, d, y, x = 0, z = 0, shadow = true) {
  const geo = shared(`slab/${w}/${h}/${d}`, () => {
    const bevel = Math.min(.009,h*.22,w*.06,d*.06);
    const ring = (height, inset) => {
      const a = w/2-inset, b = d/2-inset, r = 2*bevel-inset*.6;
      return [[a,-b+r],[a,b-r],[a-r,b],[-a+r,b],[-a,b-r],[-a,-b+r],[-a+r,-b],[a-r,-b]]
        .map(([u,v]) => [u,height,v]);
    };
    return surface([ring(-h/2,bevel),ring(-h/2+bevel,0),ring(h/2-bevel,0),ring(h/2,bevel)], false);
  });
  return part(g,geo,mat,x,y,z,shadow);
}

function drum(g, mat, x, y, z, r, h, shadow = false, segments = 24) {
  const geo = shared("drum"+segments, () => new THREE.CylinderGeometry(1,1,1,segments));
  const mesh = part(g,geo,mat,x,y,z,shadow);
  mesh.scale.set(r,h,r);
  return mesh;
}

export function makeTable(w, d, h) {
  const g = new THREE.Group();
  const t = Math.min(.052,h*.1), r = Math.min(.031,w*.075,d*.075);
  slab(g,oak,w,t,d,h-t/2);
  slab(g,walnut,w-3*r,t*.55,d-3*r,h-1.275*t);
  const height = h-1.55*t;
  for (const x of [3*r-w/2,w/2-3*r]) for (const z of [3*r-d/2,d/2-3*r]) {
    drum(g,steel,x,height*.52,z,r,height*.96,true,12);
    drum(g,frame,x,height*.02,z,r*1.1,height*.04,false,12);
  }
  return g;
}

// Work along the longest edge of a fixture.
function fixture(w,d) {
  const g = new THREE.Group();
  if (w < d) g.rotation.y = Math.PI/2;
  return [g,Math.max(w,d),Math.min(w,d)];
}

export function makeCounter(w, d, h) {
  const [g,L,D] = fixture(w,d);
  slab(g,frame,L*.91,h*.085,D*.79,h*.0425);
  slab(g,walnut,L*.96,h*.865,D*.89,h*.5175);
  const count = Math.min(8,Math.ceil(L/.52)), pitch = L*.94/count;
  for (let i=0; i<count; i++) for (const side of [-1,1]) {
    slab(g,oak,pitch*.975,h*.81,D*.025,h*.51,(i+.5-count/2)*pitch,side*D*.455,false);
  }
  slab(g,stone,L,h*.05,D,h*.975);
  return g;
}

export function makePillar(w, d, h) {
  const g = new THREE.Group();
  slab(g,stone,w*.86,h*.9,d*.86,h*.5);
  for (const side of [-1,1]) {
    slab(g,cached("#bbb6ac"),w,h*.05,d,h*(.5+side*.475));
    slab(g,steel,w*.91,h*.012,d*.91,h*(.5+side*.444),0,0,false);
  }
  return g;
}

export function makeShelf(w, d, h, n = 0) {
  const [g,L,D] = fixture(w,d);
  const post = Math.min(.044,D*.12);
  for (const x of [-1,1]) for (const z of [-1,1])
    block(g,frame,x*(L-post)/2,h/2,z*(D-post)/2,post,h,post,true);
  const pitch = (L-2*post)/Math.max(2,Math.min(6,Math.floor(L/.35)));
  const cartons = ["#c49a6c","#b5885a","#d2b48c","#90745a"];
  for (let k=0; k<4; k++) {
    const y = h*(.07+.31*k);
    slab(g,frame,L,h*.02,D,y-h*.01);
    if (k===3) break;
    for (let i=0; (i+.5)*pitch<L-2*post; i++) {
      const seed = Math.abs(n+i+2*k);
      if (seed%4===2) continue;
      const x = post-L/2+(i+.5)*pitch, bh = Math.min(h*.24,pitch*(.52+.17*(seed%3)));
      block(g,cached(cartons[seed%4]),x,y+bh/2,0,pitch*.89,bh,D*.8,true);
      block(g,cached("#e4c395"),x,y+bh,0,pitch*.15,bh*.016,D*.805);
      block(g,stone,x+pitch*.2,y+bh*.6,D*.4,pitch*.24,bh*.26,D*.01);
    }
  }
  return g;
}

export function makeStall(w, d, h, n = 0) {
  const [g,L,D] = fixture(w,d);
  const cloth = cached(pick(["#91463d","#426652","#bba379","#505678"],n,7),{roughness:.97});
  slab(g,walnut,L*.96,h*.8,D*.92,h*.4);
  for (const s of [-1,1]) {
    for (const y of [.1,.36,.62])
      block(g,oak,0,h*y,s*D*.47,L*.94,h*.19,D*.025);
    block(g,cloth,0,h*.767,s*D*.486,L*.99,h*.12,D*.02);
  }
  slab(g,cloth,L,h*.04,D,h*.82);
  const goods = ["#bc4331","#e5a33e","#89a457","#d8b16d","#784450"];
  const r = Math.min(h*.068,L*.044,D*.115);
  for (let i=0; i<3; i++) {
    const x = (i-1)*L*.31;
    slab(g,oak,L*.295,h*.024,D*.72,h*.852,x,0,false);
    const fruit = new THREE.InstancedMesh(ball,cached(goods[Math.abs(n+i)%goods.length]),9);
    const transform = new THREE.Matrix4().makeScale(r,r*.91,r);
    let index = 0;
    for (const row of [-1,0,1]) for (const col of [-1,0,1])
      fruit.setMatrixAt(index++,transform.setPosition(x+col*r*2,.864*h+r*.91,row*r*2));
    g.add(fruit);
  }
  return g;
}

// ----------------------------------------------------------------- crowd

// Draws the parts of many people, or stalls, together, one draw call for each shape and
// finish rather than one for each part. The parts stay in the scene for
// where they are, on no layer, so that they are not drawn themselves.
export class Crowd extends THREE.Group {
  constructor() {
    super();
    this.batches = new Map();
  }

  // The meshes of a model, and the batch each goes to. See-through and
  // patterned ones stay as they are.
  take(model) {
    model.userData.parts = [];
    model.traverse((mesh) => {
      if (!mesh.isMesh || mesh.isInstancedMesh || mesh.isSkinnedMesh) return;
      const m = mesh.material;
      if (!m.isMeshStandardMaterial || m.transparent || m.map || m === parquet || m.side !== THREE.FrontSide || m.vertexColors || m.flatShading) return;
      const key = [mesh.geometry.uuid, m.roughness, m.metalness, mesh.castShadow, mesh.receiveShadow].join();
      if (!this.batches.has(key)) {
        const material = m.clone();
        material.color.set("#fff");
        this.batches.set(key, { geometry: mesh.geometry, material, castShadow: mesh.castShadow, receiveShadow: mesh.receiveShadow, mesh: null, n: 0 });
      }
      mesh.layers.mask = 0;
      model.userData.parts.push([mesh, this.batches.get(key)]);
    });
  }

  clearAll() {
    for (const b of this.batches.values()) { b.mesh?.dispose(); b.material.dispose(); }
    this.clear();
    this.batches.clear();
  }

  // From the models to draw, once their matrices are up to date.
  fill(models) {
    for (const b of this.batches.values()) b.n = 0;
    for (const model of models) for (const [mesh, b] of model.userData.parts) if (mesh.visible) b.n++;
    for (const b of this.batches.values()) {
      if (!b.mesh || b.mesh.instanceMatrix.count < b.n) {
        if (b.mesh) { this.remove(b.mesh); b.mesh.dispose(); }
        b.mesh = new THREE.InstancedMesh(b.geometry, b.material, Math.max(4, Math.ceil(b.n * 1.5)));
        b.mesh.setColorAt(0, b.material.color);
        b.mesh.castShadow = b.castShadow;
        b.mesh.receiveShadow = b.receiveShadow;
        b.mesh.frustumCulled = false;
        this.add(b.mesh);
      }
      b.mesh.count = b.n;
      b.mesh.visible = b.n > 0;
      b.mesh.instanceMatrix.needsUpdate = b.mesh.instanceColor.needsUpdate = b.n > 0;
      b.n = 0;
    }
    for (const model of models) for (const [mesh, b] of model.userData.parts) if (mesh.visible) {
      b.mesh.setMatrixAt(b.n, mesh.matrixWorld);
      b.mesh.setColorAt(b.n++, mesh.material.color);
    }
  }
}

// ---------------------------------------------------------------- floors

export function floorTexture(kind, dark) {
  const c = document.createElement("canvas");
  c.width = c.height = 512;
  const ctx = c.getContext("2d");
  let seed = 1;
  const random = () => ((seed = seed * 16807 % 2147483647) / 2147483647);
  const shade = (light, hue = 215, saturation = 7) =>
    `hsl(${hue},${saturation}%,${dark ? light*.32 : light}%)`;
  const rect = (color,x,y,w,h) => {
    ctx.fillStyle = color;
    ctx.fillRect(x,y,w,h);
  };
  if (kind === "wood") {
    rect(shade(47,28,26),0,0,512,512);
    for (let y=0; y<512; y+=32) {
      const cut = Math.floor(random()*256);
      for (let i=0; i<2; i++) {
        const x = cut+i*256, light = 68+random()*11, hue = 26+random()*9;
        const knot = random()*256;
        for (const start of [x,x-512]) {
          rect(shade(light,hue,31),start,y,255,31);
          rect(shade(light+6,hue,27),start,y,255,1);
          for (let j=2; j<30; j+=2) {
            ctx.beginPath();
            ctx.moveTo(start,y+j);
            ctx.bezierCurveTo(start+knot,y+j-4*Math.sin(j/5),
              start+knot+18,y+j+3*Math.cos(j/5),start+255,y+j);
            ctx.strokeStyle = shade(light-3+4*Math.sin(j*17),hue,32);
            ctx.lineWidth = .7;
            ctx.stroke();
          }
        }
      }
    }
  } else if (kind === "vinyl") {
    rect(shade(85),0,0,512,512);
    for (let i=0; i<5800; i++)
      rect(shade(65+random()*33,random()<.3 ? 37 : 210,13),random()*512,random()*512,1+random()*2,1+random());
  } else {
    const stone = kind === "cobbles";
    const w = stone ? 512/12 : 128, h = stone ? 32 : 128;
    rect(stone ? shade(47,32,11) : shade(74),0,0,512,512);
    for (let y=0; y<512; y+=h) for (let i=0; i<(stone ? 12 : 4); i++) {
      const x = (i+(stone && y%64 ? .5 : 0))*w;
      const l = stone ? 61+random()*17 : 87+random()*4;
      const hue = stone ? 26+random()*14 : 210;
      const radius = stone ? 5+random()*5 : 1;
      for (const left of [x,x-512]) {
        const gradient = ctx.createLinearGradient(0,y,0,y+h);
        for (const [at,delta] of [[0,10],[.11,2],[.85,-1],[1,-13]])
          gradient.addColorStop(at,shade(l+delta,hue,stone ? 13 : 6));
        ctx.fillStyle = gradient;
        ctx.beginPath();
        ctx.roundRect(left+1,y+1,w-2,h-2,radius);
        ctx.fill();
      }
    }
  }
  // Fine grain over broader periodic patches of wear, continuous at repeats.
  const pixels = ctx.getImageData(0,0,512,512);
  const strength = (kind === "cobbles" ? 24 : 8)*(dark ? .48 : 1);
  for (let y=0; y<512; y++) for (let x=0; x<512; x++) {
    const u = x*Math.PI/256, v = y*Math.PI/256;
    const noise = strength*(random()-.5+.12*Math.sin(3*u+Math.sin(5*v))+.09*Math.cos(7*v-2*u));
    const p = (512*y+x)*4;
    for (let j=0; j<3; j++) pixels.data[p+j] += noise;
  }
  ctx.putImageData(pixels,0,0);
  const t = new THREE.CanvasTexture(c);
  t.wrapS = t.wrapT = THREE.RepeatWrapping;
  t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = 4;
  return t;
}

export const FLOOR_M = { tiles: 2.4, vinyl: 3.0, cobbles: 2.0, wood: 2.4 };

// ---------------------------------------------------------------- robots

// An indoor delivery robot of that radius, 0.26 m to its lid (the lidar goes
// on top): a painted shell on a dark skirt, a screen for a face, lamps.
export function makeRoundRobot(radius, paint, dark) {
  const g = new THREE.Group(), R = radius/.25;
  const lathe = (key, rows, material, shadow) => {
    const geo = shared("round/"+key, () => new THREE.LatheGeometry(rows.map(([r,y]) => new THREE.Vector2(r,y)),48));
    const m = part(g,geo,material,0,0,0,shadow);
    m.scale.set(R,1,R);
    return m;
  };
  const rubber = cached("#17191d",{roughness:.9}), shell = cached("#eef1f4",{roughness:.32});
  const face = cached("#0c1118",{roughness:.12,metalness:.2});
  const eye = cached("#bfeaff",{emissive:"#8fdcff",emissiveIntensity:1.6,roughness:.4});
  const tail = cached("#ff5a4d",{emissive:"#ff3a2e",emissiveIntensity:.9,roughness:.4});
  lathe("skirt",[[0,.022],[.205,.022],[.236,.034],[.246,.058],[.246,.074],[.225,.078],[0,.078]],rubber,true);
  lathe("lower",[[.22,.077],[.243,.079],[.249,.09],[.249,.148],[.247,.152]],paint,true);
  lathe("seam",[[.247,.152],[.241,.154],[.241,.159],[.246,.161]],rubber);
  lathe("upper",[[.246,.161],[.246,.186],[.240,.214],[.224,.236],[.196,.249],[.150,.255],[0,.257]],shell,true);
  lathe("lid",[[.112,.2555],[.118,.262],[.110,.267],[0,.268]],paint);
  // The screen follows the shell, a hair outside it.
  const screen = shared("round/screen", () => new THREE.CylinderGeometry(.2475,.2495,.062,24,1,true,Math.PI/2-.62,1.24));
  part(g,screen,face,0,.193,0).scale.set(R,1,R);
  for (const side of [-1,1]) {
    const a = side*.24;
    const lamp = part(g,shared("round/eye",() => new THREE.CapsuleGeometry(.0085,.016,4,10)),eye,.2495*R*Math.cos(a),.196,.2495*R*Math.sin(a));
    lamp.scale.set(.35,1,1);
    const back = part(g,shared("round/tail",() => new THREE.BoxGeometry(.004,.012,.05)),tail,-.2465*R*Math.cos(side*.5),.178,.2465*R*Math.sin(side*.5));
    back.rotation.y = side*.5;
    drum(g,rubber,0,.046,side*.2*R,.046,.04,true).rotation.x = Math.PI/2;
    drum(g,steel,0,.046,side*(.2*R+.021),.026,.004).rotation.x = Math.PI/2;
  }
  for (const x of [.17,-.17]) part(g,ball,steel,x*R,.018,0).scale.setScalar(.018);
  return g;
}

// A quadrotor with guarded rotors, within a 0.25 m ball: rotor tips
// 0.11 * sqrt(2) + 0.09 out. The blades carry `spin`.
export function makeDrone(paint) {
  const g = new THREE.Group();
  const carbon = cached("#1b1e23",{roughness:.45,metalness:.3}), white = cached("#eef1f4",{roughness:.35});
  const lens = cached("#0a0e14",{roughness:.08,metalness:.4});
  const hull = part(g,shared("drone/hull",() => new THREE.CapsuleGeometry(.034,.085,8,20)),white,0,.012,0,true);
  hull.rotation.z = Math.PI/2; hull.scale.set(.8,1,1.25);
  const top = part(g,shared("drone/hull",() => new THREE.CapsuleGeometry(.034,.085,8,20)),paint,-.006,.026,0,true);
  top.rotation.z = Math.PI/2; top.scale.set(.62,.82,1.02);
  slab(g,carbon,.09,.022,.05,-.022,-.012);
  part(g,ball,carbon,.074,-.012,0,true).scale.setScalar(.018);
  part(g,ball,lens,.086,-.013,0).scale.setScalar(.011);
  for (const x of [1,-1]) for (const z of [1,-1]) {
    const arm = part(g,shared("drone/arm",() => new THREE.BoxGeometry(.125,.011,.017)),carbon,x*.07,.014,z*.07,true);
    arm.rotation.y = -Math.atan2(z,x);
    drum(g,carbon,x*.11,.026,z*.11,.013,.034,true);
    const guard = part(g,shared("drone/guard",() => new THREE.TorusGeometry(.085,.0045,8,40).rotateX(Math.PI/2)),paint,x*.11,.034,z*.11,true);
    guard.scale.y = 1.6;
    const blades = new THREE.Group();
    blades.position.set(x*.11,.045,z*.11);
    for (const a of [.24,-.24]) {
      const blade = part(blades,shared("drone/blade",() => new THREE.BoxGeometry(.074,.0025,.013).translate(.039,0,0)),carbon,0,0,0);
      blade.rotation.set(a,a > 0 ? 0 : Math.PI,0,"YXZ");
    }
    blades.userData.spin = 40*x*z;
    g.add(blades);
    slab(g,carbon,.01,.045,.01,-.022,x*.055,z*.04);
  }
  for (const [z,c] of [[-.03,"#ff4d42"],[.03,"#39d98a"]]) part(g,ball,cached(c,{emissive:c,emissiveIntensity:1}),-.075,.012,z).scale.setScalar(.005);
  return g;
}

// A warehouse carrier 0.8 x 0.3 m with two totes on its deck, 0.3 m high.
export function makeCarrier(paint) {
  const g = new THREE.Group();
  const rubber = cached("#17191d",{roughness:.9}), body = cached("#e9edf1",{roughness:.35}), grey = cached("#4a535e",{roughness:.6});
  const lamp = cached("#e8f7ff",{emissive:"#cdeeff",emissiveIntensity:1.5}), tail = cached("#ff5a4d",{emissive:"#ff3a2e",emissiveIntensity:.9});
  slab(g,rubber,.8,.05,.3,.05);
  slab(g,paint,.79,.05,.29,.1);
  slab(g,body,.78,.03,.286,.139);
  slab(g,grey,.7,.008,.25,.158);
  for (const x of [-.2,.12]) {
    for (const s of [1,-1]) slab(g,paint,.27,.115,.01,.22,x,s*.112);
    for (const s of [1,-1]) slab(g,paint,.01,.115,.214,.22,x+s*.13,0);
    for (const s of [1,-1]) slab(g,paint,.285,.012,.02,.277,x,s*.115);
    slab(g,cached("#c39a68",{roughness:.8}),.2,.07,.16,.205,x-.01,.01);
    slab(g,cached("#efe7d8",{roughness:.7}),.09,.02,.07,.252,x+.02,-.02);
  }
  slab(g,grey,.075,.115,.2,.22,.335);
  for (const x of [.27,-.27]) for (const s of [1,-1]) drum(g,rubber,x,.045,s*.135,.045,.028,true).rotation.x = Math.PI/2;
  for (const s of [1,-1]) { slab(g,lamp,.006,.014,.05,.1,.396,s*.1); slab(g,tail,.006,.014,.05,.1,-.396,s*.1); }
  return g;
}

// ---------------------------------------------------------------- levels

const plaster = cached("#e4e0d8",{roughness:.85});
const glassPane = new THREE.MeshStandardMaterial({color:"#cfe3ea",transparent:true,opacity:.22,roughness:.1,depthWrite:false});

// The floor's own parquet, laid on what is walked on up there.
const parquet = new THREE.MeshStandardMaterial({color:"#c08f5c",roughness:.5});
let laying = null; // its pictures, fetched once some is laid
const lay = () => picture("wood").then((p) => {
  Object.assign(parquet,{map:p.map.clone(),normalMap:p.normalMap.clone(),roughness:.55});
  for (const k of ["map","normalMap"]) { parquet[k].repeat.set(1/p.size,1/p.size); parquet[k].needsUpdate = true; }
  parquet.color.set("#ffffff");
  parquet.needsUpdate = true;
}).catch(() => {});
function laid(g, w, d, y, x = 0) {
  laying ??= lay();
  const geo = shared(`laid/${w}/${d}`, () => {
    const p = new THREE.PlaneGeometry(w,d).rotateX(-Math.PI/2), uv = p.attributes.uv;
    for (let i=0; i<uv.count; i++) uv.setXY(i,uv.getX(i)*w,uv.getY(i)*d);
    return p;
  });
  part(g,geo,parquet,x,y,0).receiveShadow = true;
}

// 0.2 m of stairs, w x d (x along the run), up to h: two treads of 0.1 m, as
// real stairs are finer than the map's; each a board on a plaster riser.
export function makeStep(w, d, h) {
  const g = new THREE.Group();
  for (const [x, top] of [[-w/4,h-.1],[w/4,h]]) {
    if (top > .04) slab(g,plaster,w/2,top-.03,d,(top-.03)/2,x);
    slab(g,oak,w/2+.02,.03,d+.02,top-.0155,x-.01);
    laid(g,w/2+.015,d+.01,top+.0015,x-.01);
  }
  return g;
}

// A loft floor h up: plaster sides, an oak edge and parquet.
export function makeLoft(w, d, h) {
  const g = new THREE.Group();
  slab(g,plaster,w,h-.08,d,(h-.08)/2);
  slab(g,oak,w+.02,.08,d+.02,h-.0405);
  laid(g,w,d,h+.002);
  return g;
}

// A glass railing standing on a floor `base` up, to h: posts, a steel
// handrail and a pane.
export function makeRail(w, d, base, h) {
  const [g,L,D] = fixture(w,d);
  const tall = h-base;
  slab(g,steel,L,.04,Math.max(D,.05),h-.02);
  const pane = new THREE.Mesh(new THREE.BoxGeometry(L,tall-.06,.012),glassPane);
  pane.position.y = base+(tall-.06)/2;
  g.add(pane);
  const posts = Math.max(2,Math.ceil(L/1.2)+1);
  for (let i=0; i<posts; i++) drum(g,steel,-L/2+.03+(L-.06)*i/(posts-1),base+tall/2,0,.018,tall,true,10);
  return g;
}

// A low table with a glass top, so what goes under it shows: steel legs
// and frame, the pane on top.
export function makeLowTable(w, d, h) {
  const g = new THREE.Group();
  const top = new THREE.Mesh(new THREE.BoxGeometry(w - .02, .02, d - .02), glassPane);
  top.position.y = h - .01;
  g.add(top);
  for (const [x, z, a, b] of [[0, -d/2+.02, w, .04], [0, d/2-.02, w, .04], [-w/2+.02, 0, .04, d], [w/2-.02, 0, .04, d]])
    block(g, steel, x, h - .04, z, a, .04, b, true);
  for (const x of [-w/2+.05, w/2-.05]) for (const z of [-d/2+.05, d/2-.05]) drum(g, steel, x, (h-.04)/2, z, .025, h-.04, true, 10);
  return g;
}
