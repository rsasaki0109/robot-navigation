//! Several robots sharing one space-time: four legged robots on the real
//! rubble site swap corners of a square, so every route crosses the
//! middle.
//!
//! - **Reserving space-time:** every 0.8 s each robot replans with
//!   `TerrainSpaceTimeAstar` in a fixed priority order, against the plans
//!   the robots before it just made (one certain mode each). Waiting is
//!   part of a plan, so someone waits.
//! - **Each alone (grey):** the same planners, each blind to the others.
//! - **Place:** the 3DGS reconstruction of Mill 19 `Rubble`, as in
//!   `splat_rubble`.
//!
//! ```bash
//! cargo run --release --example splat_team -- data/rubble.ply \
//!     data/rubble_transform.json splat_team.gif
//! ```

use std::sync::Arc;

use glam::{DMat3, DQuat, DVec2, DVec3};
use robot_foresight::{AgentForecast, ForecastSet, TimedState, TrajectoryMode};
use robot_navigation::{
    HeightField, Splat, SplatOccupancy, SplatScene, TerrainSpaceTimeAstar, TerrainVehicle,
    TimedTerrainPath, TimedTerrainProblem,
};

const W: usize = 480;
const H: usize = 270;
const BIAS_M: f64 = 0.05;
const NEAR_CLIP_M: f64 = 2.0;
/// The ground: 56 m x 56 m at 0.25 m around the mound.
const FIELD_ORIGIN: DVec2 = DVec2::new(-32.0, -24.0);
const FIELD_RES_M: f64 = 0.25;
const FIELD_N: usize = 225;
const FRAME_DT_S: f64 = 0.4;
const REPLAN_EVERY: usize = 2;
const SIM_S: f64 = 40.0;
const DOG_RADIUS_M: f64 = 0.35;

fn ground(field: &HeightField, p: DVec2) -> f64 {
    field.height_at(p).unwrap_or(0.0)
}

// ---------------------------------------------------------------- sim

struct Robot {
    start: DVec2,
    goal: DVec2,
    body: [f32; 3],
}

/// The team's state at one instant.
struct Frame {
    t: f64,
    dogs: Vec<(DVec3, DVec2)>,
    plans: Vec<TimedTerrainPath>,
}

struct TeamRun {
    frames: Vec<Frame>,
    /// (time, place) of every new contact between two robots.
    collisions: Vec<(f64, DVec3)>,
    arrived: Vec<Option<f64>>,
}

/// A robot's plan as a forecast for the others: one certain mode.
fn as_agent(id: u64, plan: &TimedTerrainPath, now: f64) -> AgentForecast {
    let states = (0..=60)
        .map(|k| now + 0.2 * f64::from(k))
        .filter_map(|t| {
            plan.position_at(t).map(|p| TimedState {
                t_s: t,
                position_m: p + DVec3::Z * 0.3,
                velocity_mps: DVec3::ZERO,
            })
        })
        .collect();
    AgentForecast {
        agent_id: id,
        radius_m: DOG_RADIUS_M,
        half_height_m: 0.3,
        sigma0_m: 0.05,
        sigma_growth_mps: 0.02,
        modes: vec![TrajectoryMode {
            probability: 1.0,
            states,
        }],
    }
}

/// Every robot replans every 0.8 s, in a fixed priority order. When
/// `coordinated`, each one plans against the plans the robots before it
/// just made (their reservations in space-time); otherwise each plans as
/// if alone.
fn simulate(field: &Arc<HeightField>, robots: &[Robot], coordinated: bool) -> TeamRun {
    let planner = TerrainSpaceTimeAstar {
        wait_s: 0.8,
        time_bucket_s: 0.8,
        heuristic_weight: 1.6,
        max_expansions: 400_000,
        ..TerrainSpaceTimeAstar::default()
    };
    let lift = |p: DVec2| p.extend(ground(field, p));
    let mut dogs: Vec<(DVec3, DVec2)> = robots
        .iter()
        .map(|r| (lift(r.start), (r.goal - r.start).normalize()))
        .collect();
    let mut plans: Vec<TimedTerrainPath> = dogs
        .iter()
        .map(|d| TimedTerrainPath {
            points: vec![d.0],
            times_s: vec![0.0],
        })
        .collect();
    let mut arrived = vec![None; robots.len()];
    let (mut frames, mut collisions) = (Vec::new(), Vec::new());
    let mut touching = vec![false; robots.len() * robots.len()];
    let steps = (SIM_S / FRAME_DT_S).round() as usize;
    for k in 0..=steps {
        let t = k as f64 * FRAME_DT_S;
        for (i, r) in robots.iter().enumerate() {
            if arrived[i].is_none() && dogs[i].0.truncate().distance(r.goal) < 0.5 {
                arrived[i] = Some(t);
            }
        }
        if k % REPLAN_EVERY == 0 {
            for i in 0..robots.len() {
                if arrived[i].is_some() {
                    plans[i] = TimedTerrainPath {
                        points: vec![dogs[i].0, dogs[i].0],
                        times_s: vec![t, t + 1.0],
                    };
                    continue;
                }
                let mut agents = Vec::new();
                if coordinated {
                    // Prioritised planning: robot i keeps out of the space-time
                    // the robots before it have reserved.
                    for (j, plan) in plans.iter().enumerate().take(i) {
                        agents.push(as_agent(j as u64, plan, t));
                    }
                }
                let problem = TimedTerrainProblem {
                    field: field.clone(),
                    forecast: Arc::new(ForecastSet {
                        created_at_s: t,
                        horizon_s: 12.0,
                        agents,
                    }),
                    start_m: dogs[i].0.truncate(),
                    start_t_s: t,
                    goal_m: robots[i].goal,
                    vehicle: TerrainVehicle::legged(),
                    robot_radius_m: DOG_RADIUS_M,
                    risk_threshold: 0.05,
                    max_duration_s: 30.0,
                };
                plans[i] = planner.plan(&problem).unwrap_or_else(|e| {
                    if std::env::var_os("SPLAT_DEBUG").is_some() {
                        eprintln!("robot {i} t={t:.1}: no plan ({e})");
                    }
                    TimedTerrainPath {
                        points: vec![dogs[i].0, dogs[i].0],
                        times_s: vec![t, t + 1.0],
                    }
                });
            }
        }
        for i in 0..robots.len() {
            for j in i + 1..robots.len() {
                let d = dogs[i].0.distance(dogs[j].0);
                let now = d < 2.0 * DOG_RADIUS_M;
                if now && !touching[i * robots.len() + j] {
                    collisions.push((t, dogs[i].0.lerp(dogs[j].0, 0.5)));
                }
                touching[i * robots.len() + j] = now;
            }
        }
        frames.push(Frame {
            t,
            dogs: dogs.clone(),
            plans: plans.clone(),
        });
        for (i, d) in dogs.iter_mut().enumerate() {
            let next = plans[i].position_at(t + FRAME_DT_S).unwrap_or(d.0);
            if next.truncate().distance(d.0.truncate()) > 1e-3 {
                d.1 = (next - d.0).truncate().normalize();
            }
            d.0 = next;
        }
    }
    TeamRun {
        frames,
        collisions,
        arrived,
    }
}

// ---------------------------------------------------------------- the dog

/// A quadruped (about 0.7 m long, 0.4 m tall): body, head and four
/// two-segment legs in a trot (diagonal pairs together), pitched to the
/// ground under it.
#[allow(clippy::too_many_arguments)]
fn draw_dog(
    cv: &mut Canvas,
    cam: &Camera,
    field: &HeightField,
    at: DVec3,
    heading: DVec2,
    walked_m: f64,
    moving: bool,
    body: [f32; 3],
) {
    let fwd2 = if heading.length() > 1e-6 {
        heading.normalize()
    } else {
        DVec2::X
    };
    let side = DVec3::new(-fwd2.y, fwd2.x, 0.0);
    let half = 0.28;
    let front = at.truncate() + fwd2 * half;
    let back = at.truncate() - fwd2 * half;
    let (zf, zb) = (ground(field, front), ground(field, back));
    let hip_h = 0.36;
    let shoulder = front.extend(zf + hip_h);
    let hip = back.extend(zb + hip_h);
    let fwd = (shoulder - hip).normalize();
    let phase = walked_m / 0.55 * std::f64::consts::TAU;
    let amp = if moving { 1.0 } else { 0.0 };
    let dark = [0.12, 0.12, 0.14];
    // Legs first (the body covers their tops).
    for (anchor, lat, pair) in [
        (shoulder, 0.13, 0.0),
        (shoulder, -0.13, 1.0),
        (hip, 0.13, 1.0),
        (hip, -0.13, 0.0),
    ] {
        let swing = amp * 0.4 * (phase + pair * std::f64::consts::PI).sin();
        let lift = amp * 0.06 * (phase + pair * std::f64::consts::PI).cos().max(0.0);
        let top = anchor + side * lat;
        let ground_z = ground(field, top.truncate());
        let foot =
            (top.truncate() + fwd.truncate() * (0.16 * swing)).extend(ground_z + lift + 0.02);
        let knee = top.lerp(foot, 0.5) - fwd * 0.07 + DVec3::Z * 0.02;
        cv.capsule(cam, top, knee, 0.045, dark);
        cv.capsule(cam, knee, foot, 0.035, dark);
    }
    cv.capsule(cam, hip, shoulder, 0.12, body);
    cv.capsule(
        cam,
        shoulder + DVec3::Z * 0.04,
        shoulder + fwd * 0.14 + DVec3::Z * 0.06,
        0.075,
        body,
    );
    cv.solid_ball(
        cam,
        shoulder + fwd * 0.2 + DVec3::Z * 0.05,
        0.035,
        [0.1, 0.7, 0.95],
    );
}
// ---------------------------------------------------------------- render
struct Camera {
    eye: DVec3,
    right: DVec3,
    up: DVec3,
    fwd: DVec3,
    focal: f64,
}

impl Camera {
    fn look(eye: DVec3, target: DVec3, fov_deg: f64) -> Self {
        let fwd = (target - eye).normalize();
        let right = fwd.cross(DVec3::Z).normalize();
        let up = right.cross(fwd);
        Self {
            eye,
            right,
            up,
            fwd,
            focal: (H as f64 / 2.0) / (fov_deg.to_radians() / 2.0).tan(),
        }
    }

    fn project(&self, p: DVec3) -> Option<(f64, f64, f64)> {
        let d = p - self.eye;
        let z = d.dot(self.fwd);
        (z > 0.1).then(|| {
            (
                W as f64 / 2.0 + self.focal * d.dot(self.right) / z,
                H as f64 / 2.0 - self.focal * d.dot(self.up) / z,
                z,
            )
        })
    }
}

struct Canvas {
    rgb: Vec<[f32; 3]>,
    depth: Vec<f64>,
}

impl Canvas {
    fn new(rgb: Vec<[f32; 3]>, depth: Vec<f64>) -> Self {
        Self { rgb, depth }
    }

    fn blend(&mut self, x: i64, y: i64, z: f64, c: [f32; 3], a: f32, write_depth: bool) {
        if x < 0 || y < 0 || x >= W as i64 || y >= H as i64 {
            return;
        }
        let i = y as usize * W + x as usize;
        if z > self.depth[i] {
            return;
        }
        for k in 0..3 {
            self.rgb[i][k] = self.rgb[i][k] * (1.0 - a) + c[k] * a;
        }
        if write_depth {
            self.depth[i] = z;
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn line(
        &mut self,
        cam: &Camera,
        a: DVec3,
        b: DVec3,
        ca: [f32; 3],
        cb: [f32; 3],
        alpha: f32,
        width: i64,
    ) {
        let (Some(p), Some(q)) = (cam.project(a), cam.project(b)) else {
            return;
        };
        let n = ((q.0 - p.0).abs().max((q.1 - p.1).abs()).ceil() as usize).max(1);
        for k in 0..=n {
            let u = k as f64 / n as f64;
            let (x, y, z) = (
                p.0 + (q.0 - p.0) * u,
                p.1 + (q.1 - p.1) * u,
                p.2 + (q.2 - p.2) * u,
            );
            let c = mix(ca, cb, u as f32);
            for dy in 0..width {
                for dx in 0..width {
                    self.blend(
                        x as i64 + dx - width / 2,
                        y as i64 + dy - width / 2,
                        z - BIAS_M,
                        c,
                        alpha,
                        false,
                    );
                }
            }
        }
    }

    /// An opaque, lit sphere with per-pixel depth (for bodies).
    fn solid_ball(&mut self, cam: &Camera, centre: DVec3, radius_m: f64, c: [f32; 3]) {
        let Some((x, y, z)) = cam.project(centre) else {
            return;
        };
        let r = cam.focal * radius_m / z;
        if r < 0.5 {
            return;
        }
        let light = DVec3::new(-0.35, 0.55, 0.75).normalize();
        let ri = r.ceil() as i64;
        for dy in -ri..=ri {
            for dx in -ri..=ri {
                let (nx, ny) = (dx as f64 / r, -(dy as f64) / r);
                let d2 = nx * nx + ny * ny;
                if d2 > 1.0 {
                    continue;
                }
                let nz = (1.0 - d2).sqrt();
                let lam = (nx * light.x + ny * light.y + nz * light.z).max(0.0) as f32;
                let col = c.map(|v| (v * (0.38 + 0.72 * lam)).min(1.0));
                self.blend(
                    x as i64 + dx,
                    y as i64 + dy,
                    z - radius_m * nz,
                    col,
                    1.0,
                    true,
                );
            }
        }
    }

    /// A capsule from `a` to `b` as overlapping solid spheres.
    fn capsule(&mut self, cam: &Camera, a: DVec3, b: DVec3, radius_m: f64, c: [f32; 3]) {
        let n = ((a.distance(b) / (0.4 * radius_m)).ceil() as usize).max(1);
        for k in 0..=n {
            self.solid_ball(cam, a.lerp(b, k as f64 / n as f64), radius_m, c);
        }
    }

    fn panel(&mut self, x: i64, y: i64, w: i64, h: i64) {
        for yy in y..y + h {
            for xx in x..x + w {
                self.blend(xx, yy, 0.0, [0.03, 0.04, 0.07], 0.62, false);
            }
        }
    }

    /// 5x7 bitmap text at 2x scale (upper case, digits, a little punctuation).
    fn text(&mut self, x: i64, y: i64, s: &str, c: [f32; 3]) {
        for (i, ch) in s.chars().enumerate() {
            let rows = glyph(ch.to_ascii_uppercase());
            for (r, bits) in rows.iter().enumerate() {
                for col in 0..5 {
                    if bits >> (4 - col) & 1 == 1 {
                        for (dx, dy) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                            let (px, py) =
                                (x + 12 * i as i64 + 2 * col + dx, y + 2 * r as i64 + dy);
                            self.blend(px, py, 0.0, c, 1.0, false);
                        }
                    }
                }
            }
        }
    }

    fn bytes(&self) -> Vec<u8> {
        self.rgb
            .iter()
            .flat_map(|c| c.map(|v| (v.clamp(0.0, 1.0) * 255.0) as u8))
            .collect()
    }
}

fn mix(a: [f32; 3], b: [f32; 3], u: f32) -> [f32; 3] {
    [
        a[0] + (b[0] - a[0]) * u,
        a[1] + (b[1] - a[1]) * u,
        a[2] + (b[2] - a[2]) * u,
    ]
}

/// Front-to-back alpha compositing of the splats (EWA projection), split
/// into horizontal bands across threads. Returns colour and, per pixel, the
/// camera depth at which accumulated opacity first passes 0.5 (for
/// occluding the overlays).
fn render_splats(splats: &[Splat], cam: &Camera) -> (Vec<[f32; 3]>, Vec<f64>) {
    struct Proj {
        u: f64,
        v: f64,
        z: f64,
        inv: [f64; 3],
        r: f64,
        o: f64,
        c: [f32; 3],
    }
    let rot = DMat3::from_cols(cam.right, cam.up, cam.fwd).transpose();
    let f = cam.focal;
    let mut proj: Vec<Proj> = splats
        .iter()
        .filter_map(|s| {
            let p = rot * (s.mean - cam.eye);
            // Splats right in front of the lens are floaters: the capture
            // never saw that space from up close.
            if p.z < NEAR_CLIP_M {
                return None;
            }
            let u = W as f64 / 2.0 + f * p.x / p.z;
            let v = H as f64 / 2.0 - f * p.y / p.z;
            let j = DMat3::from_cols(
                DVec3::new(f / p.z, 0.0, 0.0),
                DVec3::new(0.0, -f / p.z, 0.0),
                DVec3::new(-f * p.x / (p.z * p.z), f * p.y / (p.z * p.z), 0.0),
            );
            let t = j * rot;
            let c = t * s.covariance() * t.transpose();
            let (a, b, d) = (c.x_axis.x + 0.3, c.y_axis.x, c.y_axis.y + 0.3);
            let det = a * d - b * b;
            if det <= 0.0 {
                return None;
            }
            let mid = 0.5 * (a + d);
            let lam = mid + (mid * mid - det).max(0.1).sqrt();
            let r = (3.0 * lam.sqrt()).ceil().min(160.0);
            if u + r < 0.0 || u - r >= W as f64 || v + r < 0.0 || v - r >= H as f64 {
                return None;
            }
            Some(Proj {
                u,
                v,
                z: p.z,
                inv: [d / det, -b / det, a / det],
                r,
                o: s.opacity,
                c: s.colour,
            })
        })
        .collect();
    proj.sort_by(|a, b| a.z.total_cmp(&b.z));
    let mut rgb = vec![[0.0f32; 3]; W * H];
    let mut depth = vec![f64::INFINITY; W * H];
    let threads = std::thread::available_parallelism().map_or(4, |n| n.get());
    let band = H.div_ceil(threads);
    std::thread::scope(|scope| {
        for (k, (rgb, depth)) in rgb
            .chunks_mut(band * W)
            .zip(depth.chunks_mut(band * W))
            .enumerate()
        {
            let proj = &proj;
            scope.spawn(move || {
                let (y_lo, y_hi) = (k * band, ((k + 1) * band).min(H));
                let mut trans = vec![1.0f64; (y_hi - y_lo) * W];
                for p in proj {
                    let y0 = ((p.v - p.r).floor().max(y_lo as f64)) as usize;
                    let y1 = ((p.v + p.r).ceil().min(y_hi as f64 - 1.0)) as i64;
                    if (y1 as f64) < y0 as f64 {
                        continue;
                    }
                    let x0 = (p.u - p.r).floor().max(0.0) as usize;
                    let x1 = (p.u + p.r).ceil().min(W as f64 - 1.0) as usize;
                    for y in y0..=y1 as usize {
                        let dy = y as f64 + 0.5 - p.v;
                        for x in x0..=x1 {
                            let i = (y - y_lo) * W + x;
                            if trans[i] < 1e-3 {
                                continue;
                            }
                            let dx = x as f64 + 0.5 - p.u;
                            let power = -0.5
                                * (p.inv[0] * dx * dx
                                    + 2.0 * p.inv[1] * dx * dy
                                    + p.inv[2] * dy * dy);
                            if power > 0.0 {
                                continue;
                            }
                            let alpha = (p.o * power.exp()).min(0.99);
                            if alpha < 1.0 / 255.0 {
                                continue;
                            }
                            let w = (trans[i] * alpha) as f32;
                            for ch in 0..3 {
                                rgb[i][ch] += w * p.c[ch];
                            }
                            trans[i] *= 1.0 - alpha;
                            if trans[i] < 0.5 && depth[i].is_infinite() {
                                depth[i] = p.z;
                            }
                        }
                    }
                }
                for (c, t) in rgb.iter_mut().zip(&trans) {
                    let t = *t as f32;
                    for (ch, sky) in c.iter_mut().zip([0.80f32, 0.86, 0.92]) {
                        *ch += t * sky;
                    }
                }
            });
        }
    });
    (rgb, depth)
}

const EGO: [f32; 3] = [0.2, 0.95, 1.0];
const EGO_FAR: [f32; 3] = [0.35, 0.35, 1.0];

const RED: [f32; 3] = [1.0, 0.0, 0.55];

/// Four robots on the corners of a square, each bound for a point just
/// past the opposite corner: every route crosses the middle.
const CENTRE: DVec2 = DVec2::new(6.0, -14.0);
const HALF: f64 = 5.0;
const BODIES: [[f32; 3]; 4] = [
    [0.78, 0.8, 0.82],
    [0.95, 0.6, 0.25],
    [0.45, 0.8, 0.45],
    [0.7, 0.55, 0.95],
];

fn robots() -> Vec<Robot> {
    (0..4)
        .map(|i| {
            let a = (45.0 + 90.0 * i as f64).to_radians();
            let g = a + (180.0 + 35.0_f64).to_radians();
            Robot {
                start: CENTRE + DVec2::from_angle(a) * HALF,
                goal: CENTRE + DVec2::from_angle(g) * (HALF + 1.5),
                body: BODIES[i],
            }
        })
        .collect()
}

fn camera() -> Camera {
    let c = CENTRE.extend(0.0);
    Camera::look(c + DVec3::new(0.0, -5.0, 11.0), c, 58.0)
}

fn draw_frame(
    splats: &[Splat],
    field: &HeightField,
    robots: &[Robot],
    team: &TeamRun,
    alone: &TeamRun,
    k: usize,
) -> Vec<u8> {
    let cam = camera();
    let (rgb, depth) = render_splats(splats, &cam);
    let mut cv = Canvas::new(rgb, depth);
    let lift = |p: DVec3| p + DVec3::Z * 0.06;
    let f = &team.frames[k];
    let g = &alone.frames[k.min(alone.frames.len() - 1)];
    // The robots planning alone, faint, and where they ran into each other.
    for (i, (p, h)) in g.dogs.iter().enumerate() {
        let trail: Vec<DVec3> = alone.frames[..=k.min(alone.frames.len() - 1)]
            .iter()
            .map(|fr| fr.dogs[i].0)
            .collect();
        for w in trail.windows(2) {
            cv.line(&cam, lift(w[0]), lift(w[1]), [0.6; 3], [0.6; 3], 0.4, 1);
        }
        draw_dog(
            &mut cv,
            &cam,
            field,
            *p,
            *h,
            0.0,
            false,
            mix(robots[i].body, [0.35; 3], 0.75),
        );
    }
    for (t, p) in alone.collisions.iter().filter(|(t, _)| *t <= f.t) {
        if let Some((x, y, _)) = cam.project(*p + DVec3::Z * 0.4) {
            let (x, y) = (x as i64, y as i64);
            for d in -6..=6 {
                for w in 0..=1 {
                    cv.blend(x + d + w, y + d, 0.0, RED, 1.0, false);
                    cv.blend(x + d + w, y - d, 0.0, RED, 1.0, false);
                }
            }
            let _ = t;
        }
    }
    // The team: each robot's plan (its reservation in space-time) and trail.
    for (i, plan) in f.plans.iter().enumerate() {
        let c = robots[i].body;
        let end = plan.times_s.last().copied().unwrap_or(f.t);
        let ahead: Vec<DVec3> = (0..=40)
            .map(|j| f.t + 0.2 * f64::from(j))
            .filter(|t| *t <= end + 1e-9)
            .filter_map(|t| plan.position_at(t))
            .collect();
        for w in ahead.windows(2) {
            cv.line(&cam, lift(w[0]), lift(w[1]), c, c, 0.95, 3);
        }
        for s in [1.0, 2.0, 3.0] {
            if f.t + s <= end {
                if let Some(q) = plan.position_at(f.t + s) {
                    cv.solid_ball(&cam, lift(q) + DVec3::Z * 0.1, 0.07, c);
                }
            }
        }
    }
    for (i, (p, h)) in f.dogs.iter().enumerate() {
        let trail: Vec<DVec3> = team.frames[..=k].iter().map(|fr| fr.dogs[i].0).collect();
        let walked: f64 = trail.windows(2).map(|w| w[0].distance(w[1])).sum();
        let moving = trail.len() >= 2 && trail[trail.len() - 2].distance(*p) > 1e-3;
        draw_dog(&mut cv, &cam, field, *p, *h, walked, moving, robots[i].body);
    }
    let hits_alone = alone.collisions.iter().filter(|(t, _)| *t <= f.t).count();
    let hits_team = team.collisions.iter().filter(|(t, _)| *t <= f.t).count();
    cv.panel(6, 6, 468, 28);
    cv.text(
        14,
        13,
        &format!("4 ROBOTS, ONE SPACE-TIME  T={:4.1}S", f.t),
        [1.0; 3],
    );
    let rows = [
        (robots[0].body, format!("RESERVING: {hits_team} COLLISIONS")),
        ([0.45; 3], format!("EACH ALONE: {hits_alone} COLLISIONS")),
    ];
    cv.panel(6, H as i64 - 53, 330, 47);
    for (i, (c, label)) in rows.iter().enumerate() {
        let y = H as i64 - 46 + 21 * i as i64;
        for dy in 3..11 {
            for dx in 0..18 {
                cv.blend(16 + dx, y + dy, 0.0, *c, 1.0, false);
            }
        }
        cv.text(42, y, label, [0.95; 3]);
    }
    cv.bytes()
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.len() < 4 {
        eprintln!("usage: splat_team SCENE.ply TRANSFORM.json OUT.gif");
        std::process::exit(2);
    }
    let raw = SplatScene::from_ply_path(&args[1]).expect("splat ply");
    let al: Alignment =
        serde_json::from_str(&std::fs::read_to_string(&args[2]).expect("transform")).expect("json");
    let [w, x, y, z] = al.rotation_wxyz;
    let scene = raw.transformed(
        al.scale,
        DQuat::from_xyzw(x, y, z, w).normalize(),
        DVec3::from_array(al.translation),
    );
    let render = scene.filtered(|s| s.mean.truncate().length() < 60.0 && s.opacity > 0.02);
    let rule = SplatOccupancy {
        min_opacity: 0.6,
        sigma: 2.0,
        max_axis_m: 0.6,
        min_count: 3,
    };
    let field = Arc::new(
        scene
            .height_field(FIELD_ORIGIN, FIELD_RES_M, FIELD_N, FIELD_N, -3.0, 9.0, rule)
            .expect("height field"),
    );
    let robots = robots();
    // The team plans on a 20 m x 20 m crop of the ground at 0.5 m.
    let local = Arc::new(
        HeightField::from_fn(CENTRE - DVec2::splat(10.0), 0.5, 41, 41, |p| {
            field.height_at(p).unwrap_or(0.0)
        })
        .expect("local ground"),
    );
    let team = simulate(&local, &robots, true);
    let alone = simulate(&local, &robots, false);
    for (name, r) in [("reserving space-time", &team), ("each alone", &alone)] {
        let done: Vec<String> = r
            .arrived
            .iter()
            .map(|a| a.map_or("-".into(), |t| format!("{t:.1}")))
            .collect();
        println!(
            "{name}: {} collisions; arrivals (s) {}",
            r.collisions.len(),
            done.join(" ")
        );
    }
    if std::env::var_os("SPLAT_SIM_ONLY").is_some() {
        return;
    }
    let end = team
        .arrived
        .iter()
        .map(|a| a.unwrap_or(SIM_S))
        .fold(0.0, f64::max);
    let last = ((end / FRAME_DT_S) as usize + 6).min(team.frames.len());
    let images: Vec<Vec<u8>> = (0..last)
        .step_by(2)
        .map(|k| draw_frame(&render.splats, &field, &robots, &team, &alone, k))
        .collect();
    write_gif(&args[3], &images);
    println!("wrote {}: {} frames", args[3], images.len());
}

#[derive(serde::Deserialize)]
struct Alignment {
    scale: f64,
    rotation_wxyz: [f64; 4],
    translation: [f64; 3],
}

fn write_gif(path: &str, images: &[Vec<u8>]) {
    let mut sample: Vec<u8> = images
        .iter()
        .flat_map(|img| {
            img.chunks(3)
                .step_by(53)
                .flat_map(|c| [c[0], c[1], c[2], 255])
        })
        .collect();
    // The overlay colours are a few pixels among many; make sure the
    // palette keeps them.
    for c in [EGO, EGO_FAR, RED, [1.0, 0.6, 0.2], [0.6, 0.85, 1.0]] {
        let px = c.map(|v| (v * 255.0) as u8);
        for _ in 0..4000 {
            sample.extend([px[0], px[1], px[2], 255]);
        }
    }
    let quant = color_quant::NeuQuant::new(10, 256, &sample);
    let palette = quant.color_map_rgb();
    let mut lut = vec![u16::MAX; 1 << 18];
    let file = std::fs::File::create(path).expect("gif file");
    let mut enc = gif::Encoder::new(std::io::BufWriter::new(file), W as u16, H as u16, &palette)
        .expect("gif");
    enc.set_repeat(gif::Repeat::Infinite).expect("repeat");
    for img in images {
        let indices: Vec<u8> = img
            .chunks(3)
            .map(|c| {
                let key = (usize::from(c[0] >> 2) << 12)
                    | (usize::from(c[1] >> 2) << 6)
                    | usize::from(c[2] >> 2);
                if lut[key] == u16::MAX {
                    lut[key] = quant.index_of(&[c[0], c[1], c[2], 255]) as u16;
                }
                lut[key] as u8
            })
            .collect();
        let mut frame = gif::Frame::from_indexed_pixels(W as u16, H as u16, indices, None);
        frame.delay = 20;
        enc.write_frame(&frame).expect("frame");
    }
}

fn glyph(c: char) -> [u8; 7] {
    match c {
        'A' => [
            0b01110, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001,
        ],
        'B' => [
            0b11110, 0b10001, 0b10001, 0b11110, 0b10001, 0b10001, 0b11110,
        ],
        'C' => [
            0b01110, 0b10001, 0b10000, 0b10000, 0b10000, 0b10001, 0b01110,
        ],
        'D' => [
            0b11110, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b11110,
        ],
        'E' => [
            0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b11111,
        ],
        'F' => [
            0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b10000,
        ],
        'G' => [
            0b01110, 0b10001, 0b10000, 0b10111, 0b10001, 0b10001, 0b01111,
        ],
        'H' => [
            0b10001, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001,
        ],
        'I' => [
            0b01110, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110,
        ],
        'J' => [
            0b00111, 0b00010, 0b00010, 0b00010, 0b00010, 0b10010, 0b01100,
        ],
        'K' => [
            0b10001, 0b10010, 0b10100, 0b11000, 0b10100, 0b10010, 0b10001,
        ],
        'L' => [
            0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b11111,
        ],
        'M' => [
            0b10001, 0b11011, 0b10101, 0b10101, 0b10001, 0b10001, 0b10001,
        ],
        'N' => [
            0b10001, 0b10001, 0b11001, 0b10101, 0b10011, 0b10001, 0b10001,
        ],
        'O' => [
            0b01110, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110,
        ],
        'P' => [
            0b11110, 0b10001, 0b10001, 0b11110, 0b10000, 0b10000, 0b10000,
        ],
        'Q' => [
            0b01110, 0b10001, 0b10001, 0b10001, 0b10101, 0b10010, 0b01101,
        ],
        'R' => [
            0b11110, 0b10001, 0b10001, 0b11110, 0b10100, 0b10010, 0b10001,
        ],
        'S' => [
            0b01111, 0b10000, 0b10000, 0b01110, 0b00001, 0b00001, 0b11110,
        ],
        'T' => [
            0b11111, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100,
        ],
        'U' => [
            0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110,
        ],
        'V' => [
            0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01010, 0b00100,
        ],
        'W' => [
            0b10001, 0b10001, 0b10001, 0b10101, 0b10101, 0b10101, 0b01010,
        ],
        'X' => [
            0b10001, 0b10001, 0b01010, 0b00100, 0b01010, 0b10001, 0b10001,
        ],
        'Y' => [
            0b10001, 0b10001, 0b01010, 0b00100, 0b00100, 0b00100, 0b00100,
        ],
        'Z' => [
            0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b10000, 0b11111,
        ],
        '0' => [
            0b01110, 0b10001, 0b10011, 0b10101, 0b11001, 0b10001, 0b01110,
        ],
        '1' => [
            0b00100, 0b01100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110,
        ],
        '2' => [
            0b01110, 0b10001, 0b00001, 0b00010, 0b00100, 0b01000, 0b11111,
        ],
        '3' => [
            0b11111, 0b00010, 0b00100, 0b00010, 0b00001, 0b10001, 0b01110,
        ],
        '4' => [
            0b00010, 0b00110, 0b01010, 0b10010, 0b11111, 0b00010, 0b00010,
        ],
        '5' => [
            0b11111, 0b10000, 0b11110, 0b00001, 0b00001, 0b10001, 0b01110,
        ],
        '6' => [
            0b00110, 0b01000, 0b10000, 0b11110, 0b10001, 0b10001, 0b01110,
        ],
        '7' => [
            0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b01000, 0b01000,
        ],
        '8' => [
            0b01110, 0b10001, 0b10001, 0b01110, 0b10001, 0b10001, 0b01110,
        ],
        '9' => [
            0b01110, 0b10001, 0b10001, 0b01111, 0b00001, 0b00010, 0b01100,
        ],
        '.' => [
            0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b01100, 0b01100,
        ],
        '+' => [
            0b00000, 0b00100, 0b00100, 0b11111, 0b00100, 0b00100, 0b00000,
        ],
        '-' => [
            0b00000, 0b00000, 0b00000, 0b11111, 0b00000, 0b00000, 0b00000,
        ],
        ':' => [
            0b00000, 0b01100, 0b01100, 0b00000, 0b01100, 0b01100, 0b00000,
        ],
        '/' => [
            0b00001, 0b00010, 0b00010, 0b00100, 0b01000, 0b01000, 0b10000,
        ],
        '=' => [
            0b00000, 0b00000, 0b11111, 0b00000, 0b11111, 0b00000, 0b00000,
        ],
        '*' => [
            0b00000, 0b00100, 0b10101, 0b01110, 0b10101, 0b00100, 0b00000,
        ],
        ',' => [
            0b00000, 0b00000, 0b00000, 0b00000, 0b01100, 0b00100, 0b01000,
        ],
        '(' => [
            0b00010, 0b00100, 0b01000, 0b01000, 0b01000, 0b00100, 0b00010,
        ],
        ')' => [
            0b01000, 0b00100, 0b00010, 0b00010, 0b00010, 0b00100, 0b01000,
        ],
        _ => [0; 7],
    }
}
