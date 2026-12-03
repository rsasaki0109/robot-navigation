//! Two futures at once: a worker on the real rubble site walks towards a
//! fork in the site's paths and may go either way.
//!
//! - **Forecast:** `RouteForecaster` knows the site's paths. While the
//!   worker is on the shared trunk it gives one equally likely mode per
//!   branch; once the worker is on a branch, one mode.
//! - **Plan:** the legged robot's `TerrainSpaceTimeAstar` plan keeps clear
//!   of both futures while both are possible, and of the one that is left
//!   once the worker commits (to the left, away from the robot).
//! - **Place:** the 3DGS reconstruction of Mill 19 `Rubble`, as in
//!   `splat_rubble`.
//!
//! ```bash
//! cargo run --release --example splat_fork -- data/rubble.ply \
//!     data/rubble_transform.json splat_fork.gif
//! ```

use std::sync::Arc;

use glam::{DMat3, DQuat, DVec2, DVec3};
use robot_foresight::{AgentTrack, ForecastSet, Forecaster, TimedState};
use robot_navigation::{
    HeightField, RouteForecaster, Splat, SplatOccupancy, SplatScene, TerrainSpaceTimeAstar,
    TerrainVehicle, TimedTerrainPath, TimedTerrainProblem,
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
const PERSON_Z_M: f64 = 0.9;
const PERSON_RADIUS_M: f64 = 0.28;
const PERSON_HALF_HEIGHT_M: f64 = 0.62;
const DOG_RADIUS_M: f64 = 0.35;

// ---------------------------------------------------------------- people

struct Walker {
    id: u64,
    /// (t s, position) every 0.4 s.
    samples: Vec<(f64, DVec2)>,
    facing: DVec2,
}

impl Walker {
    fn at(&self, t: f64) -> Option<DVec2> {
        let (first, last) = (self.samples.first()?, self.samples.last()?);
        if t < first.0 || t > last.0 {
            return None;
        }
        let w = self.samples.windows(2).find(|w| t <= w[1].0)?;
        let u = (t - w[0].0) / (w[1].0 - w[0].0);
        Some(w[0].1.lerp(w[1].1, u))
    }

    fn velocity(&self, t: f64) -> DVec2 {
        match (
            self.at(t - 0.2).or(self.at(t)),
            self.at(t + 0.2).or(self.at(t)),
        ) {
            (Some(a), Some(b)) => (b - a) / 0.4,
            _ => DVec2::ZERO,
        }
    }

    fn walked(&self, t: f64) -> f64 {
        let mut d = 0.0;
        for w in self.samples.windows(2) {
            if t <= w[0].0 {
                break;
            }
            let u = ((t - w[0].0) / (w[1].0 - w[0].0)).min(1.0);
            d += w[0].1.distance(w[1].1) * u;
        }
        d
    }

    fn track(&self, field: &HeightField, now: f64) -> Option<AgentTrack> {
        let history: Vec<TimedState> = (0..8)
            .rev()
            .filter_map(|k| {
                let t = now - 0.4 * f64::from(k);
                self.at(t).map(|p| TimedState {
                    t_s: t,
                    position_m: p.extend(ground(field, p) + PERSON_Z_M),
                    velocity_mps: DVec3::ZERO,
                })
            })
            .collect();
        (history.len() >= 2 && history.last()?.t_s >= now - 1e-9).then_some(AgentTrack {
            agent_id: self.id,
            radius_m: PERSON_RADIUS_M,
            history,
        })
    }
}

fn ground(field: &HeightField, p: DVec2) -> f64 {
    field.height_at(p).unwrap_or(0.0)
}

/// `(t s, x m, y m)` keyframes of a person's route.
type Keyframes = &'static [(f64, f64, f64)];

fn walkers(scripts: &[(u64, Keyframes)]) -> Vec<Walker> {
    scripts
        .iter()
        .map(|&(id, keys)| {
            let pos = |t: f64| {
                let w = keys
                    .windows(2)
                    .find(|w| t <= w[1].0)
                    .unwrap_or(&keys[keys.len() - 2..]);
                let u = ((t - w[0].0) / (w[1].0 - w[0].0)).clamp(0.0, 1.0);
                let e = u * u * (3.0 - 2.0 * u);
                let a = DVec2::new(w[0].1, w[0].2);
                let b = DVec2::new(w[1].1, w[1].2);
                let dir = (b - a).normalize_or_zero();
                a.lerp(b, e) + DVec2::new(-dir.y, dir.x) * 0.03 * (t * 5.5).sin()
            };
            let n = ((SIM_S + 2.0) / 0.4) as usize;
            let first = DVec2::new(keys[0].1, keys[0].2);
            let second = DVec2::new(keys[1].1, keys[1].2);
            Walker {
                id,
                samples: (0..=n)
                    .map(|k| 0.4 * k as f64)
                    .map(|t| (t, pos(t)))
                    .collect(),
                facing: (second - first).normalize_or_zero(),
            }
        })
        .collect()
}

fn as_people(f: &ForecastSet) -> ForecastSet {
    let mut out = f.clone();
    for a in &mut out.agents {
        a.half_height_m = PERSON_HALF_HEIGHT_M;
    }
    out
}

// ---------------------------------------------------------------- sim

struct Frame {
    t: f64,
    dog: DVec3,
    heading: DVec2,
    plan: TimedTerrainPath,
    forecast: ForecastSet,
}

struct Run {
    frames: Vec<Frame>,
    arrived_s: Option<f64>,
    failures: usize,
    closest_m: f64,
}

fn simulate(
    field: &Arc<HeightField>,
    walkers: &[Walker],
    forecaster: &dyn Forecaster,
    start: DVec2,
    goal: DVec2,
    depart_s: f64,
) -> Run {
    let planner = TerrainSpaceTimeAstar {
        wait_s: 0.8,
        time_bucket_s: 0.8,
        heuristic_weight: 1.3,
        max_expansions: 2_000_000,
        ..TerrainSpaceTimeAstar::default()
    };
    let lift = |p: DVec2| p.extend(ground(field, p));
    let mut dog = lift(start);
    let mut heading = (goal - start).normalize();
    let mut plan = TimedTerrainPath {
        points: vec![dog],
        times_s: vec![0.0],
    };
    let mut forecast = ForecastSet::empty(0.0);
    let (mut frames, mut failures, mut arrived_s, mut closest_m) =
        (Vec::new(), 0, None, f64::INFINITY);
    let steps = (SIM_S / FRAME_DT_S).round() as usize;
    for k in 0..=steps {
        let t = k as f64 * FRAME_DT_S;
        if arrived_s.is_none() && dog.truncate().distance(goal) < 0.5 {
            arrived_s = Some(t);
        }
        if k % REPLAN_EVERY == 0 && arrived_s.is_none() && t >= depart_s {
            let tracks: Vec<AgentTrack> =
                walkers.iter().filter_map(|w| w.track(field, t)).collect();
            let f = forecaster.forecast(&tracks, t, 4.8).expect("forecast");
            let problem = TimedTerrainProblem {
                field: field.clone(),
                forecast: Arc::new(as_people(&f)),
                start_m: dog.truncate(),
                start_t_s: t,
                goal_m: goal,
                vehicle: TerrainVehicle::legged(),
                robot_radius_m: DOG_RADIUS_M,
                risk_threshold: 0.05,
                max_duration_s: 120.0,
            };
            match planner.plan(&problem) {
                Ok(p) => plan = p,
                Err(e) => {
                    failures += 1;
                    if std::env::var_os("SPLAT_DEBUG").is_some() {
                        eprintln!("t={t:.1}: no plan ({e}); holding at {dog:.2?}");
                    }
                    plan = TimedTerrainPath {
                        points: vec![dog, dog],
                        times_s: vec![t, t + 1.0],
                    };
                }
            }
            forecast = f;
        }
        for w in walkers {
            if let Some(p) = w.at(t) {
                let foot = p.extend(ground(field, p));
                let z = dog.z.clamp(foot.z, foot.z + 2.0 * PERSON_Z_M);
                closest_m =
                    closest_m.min(dog.distance(p.extend(z)) - PERSON_RADIUS_M - DOG_RADIUS_M);
            }
        }
        frames.push(Frame {
            t,
            dog,
            heading,
            plan: plan.clone(),
            forecast: forecast.clone(),
        });
        let next = plan.position_at(t + FRAME_DT_S).unwrap_or(dog);
        if next.truncate().distance(dog.truncate()) > 1e-3 {
            heading = (next - dog).truncate().normalize();
        }
        dog = next;
    }
    Run {
        frames,
        arrived_s,
        failures,
        closest_m,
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
// ---------------------------------------------------------------- people as people

/// Clothes and skin of one pedestrian.
#[derive(Clone, Copy)]
struct Look {
    shirt: [f32; 3],
    trousers: [f32; 3],
    skin: [f32; 3],
    hair: [f32; 3],
    height_m: f64,
}

const LOOKS: [Look; 6] = [
    Look {
        shirt: [0.75, 0.18, 0.15],
        trousers: [0.15, 0.18, 0.3],
        skin: [0.87, 0.68, 0.55],
        hair: [0.2, 0.13, 0.08],
        height_m: 1.78,
    },
    Look {
        shirt: [0.92, 0.85, 0.75],
        trousers: [0.25, 0.25, 0.28],
        skin: [0.62, 0.43, 0.3],
        hair: [0.08, 0.06, 0.05],
        height_m: 1.70,
    },
    Look {
        shirt: [0.2, 0.45, 0.7],
        trousers: [0.55, 0.5, 0.42],
        skin: [0.92, 0.75, 0.63],
        hair: [0.75, 0.6, 0.35],
        height_m: 1.65,
    },
    Look {
        shirt: [0.2, 0.55, 0.35],
        trousers: [0.12, 0.12, 0.14],
        skin: [0.8, 0.6, 0.45],
        hair: [0.12, 0.08, 0.05],
        height_m: 1.82,
    },
    Look {
        shirt: [0.95, 0.65, 0.2],
        trousers: [0.3, 0.35, 0.5],
        skin: [0.45, 0.3, 0.2],
        hair: [0.05, 0.04, 0.04],
        height_m: 1.74,
    },
    Look {
        shirt: [0.55, 0.3, 0.6],
        trousers: [0.35, 0.3, 0.25],
        skin: [0.9, 0.72, 0.6],
        hair: [0.45, 0.25, 0.12],
        height_m: 1.62,
    },
];

/// A walking person: a shaded capsule skeleton (head, torso, arms, legs)
/// posed by a simple gait cycle driven by the distance walked.
#[allow(clippy::too_many_arguments)]
fn draw_person(
    cv: &mut Canvas,
    cam: &Camera,
    foot: DVec2,
    heading: DVec2,
    walked_m: f64,
    speed_mps: f64,
    look: Look,
    base_z: f64,
) {
    let s = look.height_m / 1.75;
    let fwd = if heading.length() > 1e-6 {
        heading.normalize()
    } else {
        DVec2::Y
    }
    .extend(0.0);
    let side = DVec3::new(-fwd.y, fwd.x, 0.0);
    let base = foot.extend(base_z);
    let phase = walked_m / (1.3 * s) * std::f64::consts::TAU;
    let amp = (speed_mps / 1.2).clamp(0.0, 1.0);
    let at = |lat: f64, up: f64| base + side * lat * s + DVec3::Z * up * s;
    let bob = 0.02 * amp * (2.0 * phase).cos();
    let hip_c = at(0.0, 0.95 + bob);
    let neck = at(0.0, 1.47 + bob);
    // Legs and arms swing in the sagittal plane (fwd, z).
    let limb = |from: DVec3, angle: f64, len: f64| {
        from + (fwd * angle.sin() - DVec3::Z * angle.cos()) * len * s
    };
    let mut parts: Vec<(DVec3, DVec3, f64, [f32; 3])> = Vec::new();
    for (lat, sign) in [(-0.1, 1.0), (0.1, -1.0)] {
        let swing = sign * 0.42 * amp * phase.sin();
        let knee_flex = 0.55 * amp * (sign * phase.cos()).max(0.0);
        let hip = hip_c + side * lat * s;
        let knee = limb(hip, swing, 0.46);
        let ankle = limb(knee, swing - knee_flex, 0.44);
        let toe = ankle + fwd * 0.17 * s - DVec3::Z * 0.03 * s;
        parts.push((hip, knee, 0.075, look.trousers));
        parts.push((knee, ankle, 0.06, look.trousers));
        parts.push((ankle, toe, 0.045, [0.12, 0.1, 0.09]));
    }
    for (lat, sign) in [(-0.2, -1.0), (0.2, 1.0)] {
        let swing = sign * 0.35 * amp * phase.sin();
        let shoulder = neck + side * lat * s - DVec3::Z * 0.05 * s;
        let elbow = limb(shoulder, swing, 0.3);
        let wrist = limb(elbow, swing + 0.35 * amp + 0.1, 0.27);
        parts.push((shoulder, elbow, 0.055, look.shirt));
        parts.push((elbow, wrist, 0.045, look.skin));
    }
    // Torso: pelvis to chest, wide; shoulders bar.
    parts.push((hip_c, neck - DVec3::Z * 0.08 * s, 0.17, look.shirt));
    parts.push((
        neck - DVec3::Z * 0.06 * s + side * 0.14 * s,
        neck - DVec3::Z * 0.06 * s - side * 0.14 * s,
        0.08,
        look.shirt,
    ));
    parts.push((neck, neck + DVec3::Z * 0.06 * s, 0.05, look.skin));
    let head = neck + DVec3::Z * 0.17 * s;
    parts.push((head, head, 0.11, look.skin));
    parts.push((
        head + DVec3::Z * 0.03 * s - fwd * 0.03 * s,
        head + DVec3::Z * 0.03 * s - fwd * 0.03 * s,
        0.105,
        look.hair,
    ));
    // Draw far parts first; the z-buffer sorts the rest.
    for (a, b, r, c) in parts {
        cv.capsule(cam, a, b, r * s, c);
    }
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

    fn ring(&mut self, cam: &Camera, centre: DVec3, radius_m: f64, c: [f32; 3], alpha: f32) {
        let pts: Vec<DVec3> = (0..=24)
            .map(|k| {
                centre
                    + DVec3::new(
                        (k as f64 / 24.0 * std::f64::consts::TAU).cos(),
                        (k as f64 / 24.0 * std::f64::consts::TAU).sin(),
                        0.0,
                    ) * radius_m
            })
            .collect();
        for w in pts.windows(2) {
            self.line(cam, w[0], w[1], c, c, alpha, 1);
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

fn look_of(id: u64) -> Look {
    LOOKS[(id as usize * 2 + 1) % LOOKS.len()]
}

const EGO: [f32; 3] = [0.2, 0.95, 1.0];
const EGO_FAR: [f32; 3] = [0.35, 0.35, 1.0];

const RED: [f32; 3] = [1.0, 0.0, 0.55];

/// The worker's paths: a shared trunk north-north-west to the fork, then
/// straight on (left) or a sharp turn east (right).
const TRUNK: [(f64, f64); 2] = [(12.0, -16.0), (8.0, -4.0)];
const LEFT: (f64, f64) = (3.0, 11.0);
const RIGHT: (f64, f64) = (22.0, 0.0);
/// The worker walks the trunk, then takes the left branch, away from the
/// robot's way.
const WORKER: Keyframes = &[
    (0.0, 12.0, -16.0),
    (9.5, 8.0, -4.0),
    (20.5, 3.0, 11.0),
    (60.0, 3.0, 11.0),
];
const START: DVec2 = DVec2::new(16.0, -9.0);
const GOAL: DVec2 = DVec2::new(10.0, 3.0);
/// The robot sets off when the worker is half-way along the trunk.
const DEPART_S: f64 = 2.0;
const BLUE_BODY: [f32; 3] = [0.78, 0.8, 0.82];

fn routes(field: &HeightField) -> Vec<Vec<DVec3>> {
    let lift = |(x, y): (f64, f64)| {
        let p = DVec2::new(x, y);
        p.extend(ground(field, p) + PERSON_Z_M)
    };
    let trunk: Vec<DVec3> = TRUNK.iter().map(|p| lift(*p)).collect();
    [LEFT, RIGHT]
        .iter()
        .map(|end| {
            let mut r = trunk.clone();
            r.push(lift(*end));
            r
        })
        .collect()
}

/// Above and south of the fork, looking north over it.
fn camera_for(_dog: DVec3) -> Camera {
    Camera::look(
        DVec3::new(12.0, -15.0, 8.5),
        DVec3::new(11.0, -3.5, 0.0),
        52.0,
    )
}

#[allow(clippy::too_many_arguments)]
fn draw_frame(
    splats: &[Splat],
    field: &HeightField,
    walkers: &[Walker],
    paths: &[Vec<DVec3>],
    hedge: &Run,
    k: usize,
    smooth: DVec3,
) -> Vec<u8> {
    let f = &hedge.frames[k];
    let cam = camera_for(smooth);
    let (rgb, depth) = render_splats(splats, &cam);
    let mut cv = Canvas::new(rgb, depth);
    let lift = |p: DVec3| p + DVec3::Z * 0.06;
    // The site paths the route forecaster knows.
    for r in paths {
        for w in r.windows(2) {
            let (a, b) = (
                w[0] - DVec3::Z * (PERSON_Z_M - 0.05),
                w[1] - DVec3::Z * (PERSON_Z_M - 0.05),
            );
            cv.line(&cam, a, b, [0.9, 0.85, 0.7], [0.9, 0.85, 0.7], 0.45, 2);
        }
    }
    // The forecast of the worker: one mode per branch it could take.
    for (forecast, c) in [(&f.forecast, [1.0, 0.6, 0.2])] {
        for a in &forecast.agents {
            let total: f64 = a.modes.iter().map(|m| m.probability).sum();
            for m in &a.modes {
                let p = (m.probability / total) as f32;
                let pts: Vec<DVec3> = (0..=24)
                    .filter_map(|j| m.position_at(f.t + 0.2 * f64::from(j)))
                    .map(|q| q.truncate().extend(ground(field, q.truncate()) + 0.05))
                    .collect();
                for (j, w) in pts.windows(2).enumerate() {
                    let fade = 1.0 - j as f32 / 26.0;
                    cv.line(&cam, w[0], w[1], c, c, (0.35 + 0.65 * p) * fade, 3);
                }
                for s in [1.6, 3.2, 4.8] {
                    if let Some(q) = m.position_at(f.t + s) {
                        let r = a.radius_m + 2.0 * a.sigma_at(forecast.created_at_s, f.t + s);
                        let gq = q.truncate().extend(ground(field, q.truncate()) + 0.05);
                        cv.ring(&cam, gq, r, c, 0.8 * p * (1.0 - s / 6.0) as f32);
                    }
                }
            }
        }
    }
    // Each robot's walked trail and plan.
    {
        let (run, c) = (hedge, EGO);
        let kk = k.min(run.frames.len() - 1);
        for w in run.frames[..=kk].windows(2) {
            cv.line(&cam, lift(w[0].dog), lift(w[1].dog), c, c, 0.5, 2);
        }
        let fr = &run.frames[kk];
        let end = fr.plan.times_s.last().copied().unwrap_or(fr.t);
        let ahead: Vec<DVec3> = (0..=40)
            .map(|j| fr.t + 0.2 * f64::from(j))
            .filter(|t| *t <= end + 1e-9)
            .filter_map(|t| fr.plan.position_at(t))
            .collect();
        for w in ahead.windows(2) {
            cv.line(&cam, lift(w[0]), lift(w[1]), c, c, 0.95, 3);
        }
    }
    for w in walkers {
        if let Some(p) = w.at(f.t) {
            let v = w.velocity(f.t);
            let heading = if v.length() > 0.2 { v } else { w.facing };
            draw_person(
                &mut cv,
                &cam,
                p,
                heading,
                w.walked(f.t),
                v.length(),
                look_of(w.id),
                ground(field, p),
            );
        }
    }
    {
        let (run, body) = (hedge, BLUE_BODY);
        let kk = k.min(run.frames.len() - 1);
        let fr = &run.frames[kk];
        let trail: Vec<DVec3> = run.frames[..=kk].iter().map(|f| f.dog).collect();
        let walked: f64 = trail.windows(2).map(|w| w[0].distance(w[1])).sum();
        let moving = trail.len() >= 2 && trail[trail.len() - 2].distance(fr.dog) > 1e-3;
        draw_dog(
            &mut cv, &cam, field, fr.dog, fr.heading, walked, moving, body,
        );
    }
    let modes = f.forecast.agents.first().map_or(0, |a| a.modes.len());
    cv.panel(6, 6, 468, 28);
    cv.text(
        14,
        13,
        &format!(
            "LEFT OR RIGHT? {modes} MODE{}  T={:4.1}S",
            if modes == 1 { " " } else { "S" },
            f.t
        ),
        [1.0; 3],
    );
    let legend: [([f32; 3], &str); 3] = [
        (EGO, "ROBOT PLAN, X,Y,T"),
        ([1.0, 0.6, 0.2], "WORKER: ONE MODE PER WAY"),
        ([0.9, 0.85, 0.7], "SITE PATHS"),
    ];
    cv.panel(6, H as i64 - 74, 330, 68);
    for (i, (c, label)) in legend.iter().enumerate() {
        let y = H as i64 - 67 + 21 * i as i64;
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
        eprintln!("usage: splat_fork SCENE.ply TRANSFORM.json OUT.gif");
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
    let walkers = walkers(&[(0, WORKER)]);
    let paths = routes(&field);
    let route = RouteForecaster {
        sigma_growth_mps: 0.1,
        tie_m: 0.6,
        ..RouteForecaster::new(paths.clone())
    };
    let hedge = simulate(&field, &walkers, &route, START, GOAL, DEPART_S);
    println!(
        "{}; closest approach to the worker {:.2} m; {} replans without a plan",
        hedge
            .arrived_s
            .map_or("did not arrive".into(), |t| format!("arrived at {t:.1} s")),
        hedge.closest_m,
        hedge.failures
    );
    if std::env::var_os("SPLAT_SIM_ONLY").is_some() {
        return;
    }
    let last = hedge.arrived_s.map_or(hedge.frames.len(), |t| {
        ((t / FRAME_DT_S) as usize + 6).min(hedge.frames.len())
    });
    let mut images = Vec::new();
    let mut smooth = hedge.frames[0].dog;
    for k in 0..last {
        smooth = smooth.lerp(hedge.frames[k].dog, 0.3);
        if k % 2 == 1 {
            continue;
        }
        images.push(draw_frame(
            &render.splats,
            &field,
            &walkers,
            &paths,
            &hedge,
            k,
            smooth,
        ));
    }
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
