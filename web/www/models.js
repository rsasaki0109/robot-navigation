// The 3D models of the demo, built from primitives (no downloaded assets):
// people who walk, furniture, floors and the robots' bodies. Each model
// faces +x in its own frame; the sim's heading turns it.
import * as THREE from "three";

const std = (color, extra = {}) => new THREE.MeshStandardMaterial({ color, roughness: 0.75, ...extra });

// ---------------------------------------------------------------- people

const CLOTHES = ["#2d3a55", "#5b6472", "#8a7660", "#3f5a44", "#6e2f38", "#2a2a2e", "#46607e", "#9a8f7c", "#704f2f", "#c7c1b4", "#3b4b6b", "#7a4a63"];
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
  shin: profile([[-.405,.054,.052],[-.38,.059,.055],[-.32,.052,.05],
    [-.16,.068,.059,-.009],[-.05,.057,.055],[0,.06,.058],[.04,.043,.043]]),
  sole: profile([[0,.106,.049,.024],[.008,.112,.052,.024],[.023,.111,.052,.024]],16),
  shoe: profile([[.022,.11,.051,.024],[.044,.108,.051,.024],[.062,.092,.048,.011],
    [.085,.065,.046,-.009],[.112,.052,.044,-.008]],16),
  hips: profile([[-.065,.075,.117],[-.026,.104,.15],[.046,.109,.154],[.095,.099,.142]]),
  belt: profile([[.068,.108,.152],[.102,.106,.15]]),
  torso: profile([[.101,.107,.151],[.12,.115,.16],[.15,.106,.148],
    [.23,.109,.147],[.375,.123,.174,.006],[.455,.113,.19],
    [.492,.088,.174],[.527,.072,.09],[.532,.059,.069]],16),
  collar: profile([[.505,.084,.099],[.523,.081,.091],[.548,.068,.073,0,-.014]]),
  sleeve: profile([[-.565,.04,.039,.038],[-.52,.047,.044,.031],
    [-.39,.052,.048,.012],[-.296,.049,.048,-.008],[-.26,.055,.051,-.007],
    [-.09,.062,.055],[.005,.063,.054],[.044,.048,.042],[.06,.018,.018]],10),
  cuff: profile([[-.59,.041,.04,.042],[-.555,.043,.042,.037]],10),
  hand: profile([[-.71,.014,.012,.06],[-.686,.036,.022,.056],
    [-.63,.045,.028,.047],[-.595,.033,.026,.043],[-.578,.032,.026,.042]],10),
  neck: profile([[.50,.058,.055],[.61,.055,.052,.012]]),
  head: profile([[-.117,.036,.041,.048],[-.095,.07,.064,.026],
    [-.041,.094,.083,.009],[.009,.103,.087],[.066,.093,.082,-.006],
    [.103,.064,.058,-.008],[.118,.027,.028]],16),
  hair: [0,1].map(style => {
    const lift = style === 1 ? .023 : 0;
    return profile([[-.038,.099,.085,-.01,.078],[0,.112,.094,-.006,.055],
      [.073,.105,.095,-.008,.014],[.112+lift,.076,.071,lift],
      [.132+lift,.031,.032,lift]],16);
  }),
  nose: profile([[-.008,.013,.013],[0,.018,.012],[.03,.005,.006,-.009]],8),
};
const pick = (list, n, salt) => list[Math.abs(Math.floor(Math.sin(n * 12.9898 + salt * 78.233) * 43758.5453)) % list.length];

export function makePerson(n) {
  const g = new THREE.Group();
  g.scale.y = .97 + .015 * ((n * 7) % 5);
  const shirt = cached(pick(CLOTHES,n,1)), pants = cached(pick(TROUSERS,n,2));
  const skin = cached(pick(SKIN,n,3)), hair = cached(pick(HAIR,n,4), { roughness: .9 });
  const trim = cached(new THREE.Color(shirt.color).multiplyScalar(.66).getHex());
  const leather = cached("#272324", { roughness: .52 });
  const body = joint(g,0,.92,0);
  part(body,G.hips,pants,0,0,0,true);
  part(body,G.belt,leather,0,0,0);
  block(body,cached("#978879",{metalness:.55}),.108,.085,0,.008,.028,.046);
  const chest = joint(body,0,0,0);
  part(chest,G.torso,shirt,0,0,0,true);
  part(chest,G.collar,trim,0,0,0);
  part(chest,G.neck,skin,0,0,0);
  const head = joint(body,.013,.704,0);
  part(head,G.head,skin,0,0,0,true);
  const style = pick([0,1,2],n,5);
  part(head,G.hair[style % 2],hair,0,0,0);
  if (style === 2) part(head,ball,hair,-.105,.043,0).scale.set(.062,.066,.061);
  part(head,G.nose,skin,.102,-.033,0);
  const limbs = [-1,1].map(side => {
    part(head,ball,leather,.098,.001,side*.035).scale.set(.005,.006,.009);
    const arm = joint(chest,0,.446,side*.177);
    part(arm,G.sleeve,shirt,0,0,0,true);
    part(arm,G.cuff,trim,0,0,0);
    part(arm,G.hand,skin,0,0,0);
    const hip = joint(body,-.024,0,side*.078);
    const knee = joint(hip,0,-.42,0);
    const foot = joint(knee,0,-.42,0);
    part(hip,G.thigh,pants,0,0,0,true);
    part(knee,G.shin,pants,0,0,0,true);
    part(foot,G.shoe,leather,0,-.08,0);
    part(foot,G.sole,cached("#464447"),0,-.08,0);
    return { side, arm, hip, knee, foot };
  });
  g.userData.pose = (phase, amount) => {
    const swing = Math.sin(phase) * amount, velocity = Math.cos(phase) * amount;
    const stride = .115 * swing;
    // Equal half-legs let the planted sole stay level at y=0. Flex only
    // the advancing knee, easing in and out at each change of support.
    body.position.y = .08 + .84 * Math.cos(stride);
    chest.rotation.y = .065 * swing;
    for (const { side, arm, hip, knee, foot } of limbs) {
      const bend = .34 * Math.max(0,side * velocity) ** 2;
      hip.rotation.z = side * stride + bend;
      knee.rotation.z = -2 * bend;
      foot.rotation.z = bend - side * stride;
      arm.rotation.z = -.055 - side * .15 * swing;
    }
  };
  g.userData.pose(0,0);
  return g;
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

export function makeRoundRobot(radius, paint, dark) {
  const g = new THREE.Group();
  const rubber = cached("#202125",{roughness:.92});
  const glass = cached("#192c39",{metalness:.32,roughness:.17});
  drum(g,dark,0,.065,0,radius*.74,.052,true,36);
  drum(g,rubber,0,.106,0,radius,.024,true,40);
  for (const [y,size] of [[.124,.99],[.206,.94],[.279,.89]])
    drum(g,paint,0,y,0,radius*size,.012,true,40);
  for (let k=0; k<6; k++) {
    const a = k*Math.PI/3;
    const x = Math.cos(a)*radius*.8, z = Math.sin(a)*radius*.8;
    drum(g,steel,x,.196,z,.007,.204,false,8);
    drum(g,frame,x,.288,z,.011,.006,false,6);
  }
  block(g,dark,0,.165,0,radius*.98,.07,radius*.92,true);
  slab(g,cached("#286956"),radius*.89,.008,radius*.63,.216);
  block(g,frame,0,.236,0,.071,.032,.064);
  block(g,steel,.077,.232,0,.036,.024,.052);
  drum(g,steel,0,.046,0,.011,radius*1.68,false,10).rotation.x = Math.PI/2;
  for (const side of [-1,1]) {
    const axle = side*radius*.84;
    drum(g,rubber,0,.046,axle,.046,.044,true).rotation.x = Math.PI/2;
    drum(g,frame,0,.046,axle+side*.022,.031,.006).rotation.x = Math.PI/2;
    drum(g,steel,0,.046,axle+side*.026,.012,.008,false,8).rotation.x = Math.PI/2;
  }
  const rear = -radius*.65;
  drum(g,steel,rear,.037,0,.026,.022);
  part(g,ball,rubber,rear,.018,0).scale.setScalar(.018);
  // sim.js seats the spinning scanner at y=.30. Surround its drum with
  // a reflective window and a retaining ring below the rotating head.
  drum(g,steel,0,.2925,0,.079,.015);
  drum(g,glass,0,.3195,0,.071,.039);
  drum(g,paint,0,.342,0,.073,.006);
  return g;
}
