//! Learned and classical planners competing behind one certifier, on a
//! real site: every 0.4 s a `HybridPipeline` asks three proposers for
//! trajectories, prices them, and lets only certified ones fly.
//!
//! - **Proposers:** `SpaceTimeAstar` (classical search over x, y, z, t),
//!   `StraightLineProposer` (classical, three speeds), and
//!   `LearnedVelocityProposer` running `models/rubble_velocity_bc_v1.json`,
//!   an MLP trained by `scripts/train_velocity_policy.py` to imitate the
//!   search on this site (`SPLAT_DEMOS=demos.csv` writes its training data).
//!   The policy sees the goal and the nearest forecast agent, not the map.
//! - **Certifier:** `ForecastCertifier` rejects any candidate that hits the
//!   voxels of the 3DGS reconstruction or comes too close to the forecast
//!   survey drone, whoever proposed it; the cheapest certified one flies.
//! - **Place, drone and the other drone:** as in `splat_drone`.
//!
//! ```bash
//! cargo run --release --example splat_pipeline -- data/rubble.ply \
//!     data/rubble_transform.json data/example-robot-data splat_pipeline.gif
//! ```

#[path = "support/urdf.rs"]
mod urdf;

use std::sync::Arc;

use glam::{DMat3, DQuat, DVec2, DVec3};
use robot_foresight::{
    AgentTrack, BlendedForecaster, ConstantVelocityForecaster, FnModel, ForecastSet, Forecaster,
    LearnedForecaster, TimedState,
};
use robot_foresight::{HybridPipeline, MlpModel};
use robot_navigation::{
    learned_velocity_features, DurationCritic, ForecastCertifier, HeightField, KinematicLimits,
    LearnedVelocityProposer, NavProblem, PathLengthCritic, RiskCritic, ShortcutRefiner,
    SpaceTimeAstar, Splat, SplatOccupancy, SplatScene, StraightLineProposer, Trajectory3,
    VoxelGrid, Waypoint3,
};

const W: usize = 480;
const H: usize = 270;
const BIAS_M: f64 = 0.05;
const NEAR_CLIP_M: f64 = 1.5;
const FRAME_DT_S: f64 = 0.2;
const REPLAN_EVERY: usize = 2;
const SIM_S: f64 = 22.0;
const RES_M: f64 = 0.5;
const ORIGIN: DVec3 = DVec3::new(-32.0, -24.0, -3.0);
const DIMS: [usize; 3] = [112, 112, 32];
const DRONE_RADIUS_M: f64 = 0.45;
const SPEED_MPS: f64 = 3.0;
const CRUISE_AGL_M: f64 = 2.5;
/// Ego start and goal (x, y); both at `CRUISE_AGL_M` above the ground.
const START: DVec2 = DVec2::new(14.0, -16.0);
const GOAL: DVec2 = DVec2::new(-26.0, 6.0);

fn ground(field: &HeightField, p: DVec2) -> f64 {
    field.height_at(p).unwrap_or(0.0)
}

// ---------------------------------------------------------------- the other drone

/// Where the survey drone really is at `t`: flying south at cruise height
/// ground, then banking west.
fn survey(field: &HeightField, t: f64, params: [f64; 4]) -> DVec3 {
    let [x0, y0, speed, turn_t] = params;
    let p = if t < turn_t {
        DVec2::new(x0, y0 - speed * t)
    } else {
        let u = t - turn_t;
        DVec2::new(x0 - 0.6 * speed * u, y0 - speed * turn_t - 0.8 * speed * u)
    };
    p.extend(ground(field, p) + CRUISE_AGL_M)
}

fn survey_track(field: &HeightField, now: f64, params: [f64; 4], snapshot: bool) -> AgentTrack {
    AgentTrack {
        agent_id: 1,
        radius_m: 0.45,
        history: (0..=8)
            .map(|k| {
                let t_s = now - 2.0 + 0.25 * f64::from(k);
                let t = if snapshot { now } else { t_s.max(0.0) };
                TimedState {
                    t_s,
                    position_m: survey(field, t, params),
                    velocity_mps: DVec3::ZERO,
                }
            })
            .collect(),
    }
}

/// Stand-in for a trained multimodal intent model (history 2, 3 modes):
/// keep going, or turn 50 degrees left or right, at the current speed.
fn intent() -> FnModel<impl Fn(&[f32]) -> Vec<f32>> {
    FnModel::new("drone_intent_standin_v0", 9, 12, |x| {
        let (vx, vy, vz) = (x[6], x[7], x[8]);
        let rot = |a: f32| (vx * a.cos() - vy * a.sin(), vx * a.sin() + vy * a.cos());
        let (lx, ly) = rot(0.87);
        let (rx, ry) = rot(-0.87);
        vec![0.6, vx, vy, vz, 0.0, lx, ly, vz, -0.3, rx, ry, vz]
    })
}

// ---------------------------------------------------------------- sim

/// One candidate of one decision, for drawing.
#[derive(Clone)]
struct Cand {
    proposer: String,
    traj: Trajectory3,
    selected: bool,
    rejection: Option<String>,
    /// When the rejected trajectory first fails (s).
    rejected_at_s: Option<f64>,
}

struct Frame {
    t: f64,
    ego: DVec3,
    forecast: ForecastSet,
    cands: Vec<Cand>,
}

struct Run {
    frames: Vec<Frame>,
    arrived_s: Option<f64>,
    closest_m: f64,
    /// (proposer, times selected, times rejected) over all decisions.
    tally: Vec<(String, usize, usize)>,
}

fn planner() -> SpaceTimeAstar {
    SpaceTimeAstar {
        wait_s: 0.3,
        time_bucket_s: 0.3,
        max_duration_s: 40.0,
        risk_weight: 4.0,
        heuristic_weight: 1.4,
        max_expansions: 1_500_000,
        fallback_risk_weight_s: 0.0,
        response_s: 0.0,
        body_limits: None,
        max_search_s: 0.0,
        partial_on_budget: false,
        clearance_m: 0.0,
        clearance_weight: 1.0,
        give_way_m: 0.0,
        fallback_max_risk: 1.0,
        step_aside: None,
    }
}

fn blend() -> impl Forecaster {
    BlendedForecaster {
        primary: LearnedForecaster::new(intent(), 2, 3).expect("intent shape"),
        secondary: ConstantVelocityForecaster {
            dt_s: 0.25,
            sigma0_m: 0.2,
            sigma_growth_mps: 0.3,
        },
        secondary_weight: 0.3,
    }
}

fn problem(map: &Arc<VoxelGrid>, f: ForecastSet, ego: DVec3, t: f64, goal: DVec3) -> NavProblem {
    NavProblem {
        map: map.clone(),
        forecast: Arc::new(f),
        start_m: ego,
        start_t_s: t,
        goal_m: goal,
        goal_tolerance_m: 0.5,
        robot_radius_m: DRONE_RADIUS_M,
        limits: KinematicLimits {
            max_speed_mps: SPEED_MPS,
            max_vertical_speed_mps: 1.5,
        },
        risk_threshold: 0.05,
    }
}

fn simulate(map: &Arc<VoxelGrid>, field: &HeightField, params: [f64; 4], policy: MlpModel) -> Run {
    let mut learned = LearnedVelocityProposer::new(policy).expect("12 -> 3 policy");
    learned.samples = 3;
    learned.max_steps = 150;
    let pipeline = HybridPipeline::new(7)
        .with_proposer(StraightLineProposer::default())
        .with_proposer(planner())
        .with_proposer(learned)
        .with_refiner(ShortcutRefiner::default())
        .with_critic(1.0, DurationCritic)
        .with_critic(0.1, PathLengthCritic)
        .with_critic(5.0, RiskCritic::default())
        .with_certifier(ForecastCertifier::default());
    let forecaster = blend();
    let lift = |p: DVec2| p.extend(ground(field, p) + CRUISE_AGL_M);
    let goal = lift(GOAL);
    let mut ego = lift(START);
    let mut plan = Trajectory3::new(vec![Waypoint3 {
        t_s: 0.0,
        position_m: ego,
    }]);
    let mut forecast = ForecastSet::empty(0.0);
    let mut cands = Vec::new();
    let mut tally: Vec<(String, usize, usize)> = Vec::new();
    let (mut frames, mut arrived_s, mut closest_m) = (Vec::new(), None, f64::INFINITY);
    let steps = (SIM_S / FRAME_DT_S).round() as usize;
    for k in 0..=steps {
        let t = k as f64 * FRAME_DT_S;
        closest_m = closest_m.min(ego.distance(survey(field, t, params)) - 2.0 * DRONE_RADIUS_M);
        if arrived_s.is_none() && ego.distance(goal) < 0.6 {
            arrived_s = Some(t);
        }
        if k % REPLAN_EVERY == 0 && arrived_s.is_none() {
            let f = forecaster
                .forecast(&[survey_track(field, t, params, false)], t, 4.0)
                .expect("forecast");
            let decision = pipeline.decide(&problem(map, f.clone(), ego, t, goal));
            if std::env::var_os("SPLAT_DEBUG").is_some() {
                eprintln!("t={t:.1}\n{}", decision.summary());
            }
            cands = decision
                .evaluated
                .iter()
                .enumerate()
                .map(|(i, e)| Cand {
                    proposer: e.candidate.proposer.clone(),
                    traj: e.candidate.solution.clone(),
                    selected: decision.selected == Some(i),
                    rejection: e.rejection().map(str::to_string),
                    rejected_at_s: e.certificates.iter().find_map(|(_, c)| match c {
                        robot_foresight::Certificate::Rejected { at_time_s, .. } => *at_time_s,
                        robot_foresight::Certificate::Certified { .. } => None,
                    }),
                })
                .collect();
            for c in &cands {
                let row = match tally.iter_mut().find(|r| r.0 == c.proposer) {
                    Some(r) => r,
                    None => {
                        tally.push((c.proposer.clone(), 0, 0));
                        tally.last_mut().expect("row")
                    }
                };
                if c.selected {
                    row.1 += 1;
                }
                if c.rejection.is_some() {
                    row.2 += 1;
                }
            }
            plan = match decision.into_solution() {
                Some(p) => p,
                None => Trajectory3::new(vec![
                    Waypoint3 {
                        t_s: t,
                        position_m: ego,
                    },
                    Waypoint3 {
                        t_s: t + 1.0,
                        position_m: ego,
                    },
                ]),
            };
            forecast = f;
        }
        frames.push(Frame {
            t,
            ego,
            forecast: forecast.clone(),
            cands: cands.clone(),
        });
        ego = plan.position_at(t + FRAME_DT_S).unwrap_or(ego);
    }
    Run {
        frames,
        arrived_s,
        closest_m,
        tally,
    }
}

/// Imitation data for the velocity policy: `SpaceTimeAstar` plans between
/// random points of the site with a random crossing drone, sampled every
/// 0.1 s as (features, velocity) rows.
fn write_demos(map: &Arc<VoxelGrid>, field: &HeightField, path: &str, n: usize) {
    use std::io::Write;
    let mut rng = 12_345u64;
    let mut uniform = move |lo: f64, hi: f64| {
        rng = rng
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        lo + (hi - lo) * ((rng >> 11) as f64 / (1u64 << 53) as f64)
    };
    let mut out = std::io::BufWriter::new(std::fs::File::create(path).expect("demos"));
    let forecaster = blend();
    let (mut plans, mut rows) = (0, 0);
    for _ in 0..n {
        let lift = |p: DVec2| p.extend(ground(field, p) + CRUISE_AGL_M);
        let s = lift(DVec2::new(uniform(-28.0, 20.0), uniform(-20.0, 28.0)));
        let g = lift(DVec2::new(uniform(-28.0, 20.0), uniform(-20.0, 28.0)));
        if s.distance(g) < 8.0 {
            continue;
        }
        let params = [
            uniform(-20.0, 10.0),
            uniform(-10.0, 25.0),
            uniform(1.5, 4.0),
            30.0,
        ];
        let t0 = uniform(0.0, 6.0);
        let f = forecaster
            .forecast(&[survey_track(field, t0, params, false)], t0, 4.0)
            .expect("forecast");
        let prob = problem(map, f, s, t0, g);
        let Ok(traj) = planner().plan(&prob) else {
            continue;
        };
        plans += 1;
        let mut v = DVec3::ZERO;
        let mut t = t0;
        while t + 0.1 <= traj.end_t_s() {
            let (Some(a), Some(b)) = (traj.position_at(t), traj.position_at(t + 0.1)) else {
                break;
            };
            let x = learned_velocity_features(&prob, a, v, t);
            let y = (b - a) / 0.1;
            let line: Vec<String> = x
                .iter()
                .map(|v| format!("{v:.4}"))
                .chain([y.x, y.y, y.z].iter().map(|v| format!("{v:.4}")))
                .collect();
            writeln!(out, "{}", line.join(",")).expect("write");
            v = y;
            t += 0.1;
            rows += 1;
        }
    }
    println!("wrote {path}: {rows} rows from {plans} plans");
}

// ---------------------------------------------------------------- the URDF drone

/// The Hector quadrotor's triangles in its own frame, with the rotor
/// triangles (materials named `Rotor*`) grouped by rotor so they can spin.
struct DroneModel {
    body: Vec<urdf::Tri>,
    rotors: Vec<(DVec3, Vec<urdf::Tri>)>,
}

impl DroneModel {
    fn new(robot: &urdf::Robot) -> Self {
        let all = robot.triangles(&|_| 0.0);
        let (rotor, body): (Vec<_>, Vec<_>) =
            all.into_iter().partition(|t| t.material.contains("Rotor"));
        let mut groups: Vec<(DVec3, Vec<urdf::Tri>)> = Vec::new();
        for t in rotor {
            let c = (t.p[0] + t.p[1] + t.p[2]) / 3.0;
            let key = DVec3::new(c.x.signum(), c.y.signum(), 0.0);
            match groups.iter_mut().find(|g| g.0 == key) {
                Some(g) => g.1.push(t),
                None => groups.push((key, vec![t])),
            }
        }
        let rotors = groups
            .into_iter()
            .map(|(_, tris)| {
                let n = (tris.len() * 3) as f64;
                let c = tris
                    .iter()
                    .flat_map(|t| t.p)
                    .fold(DVec3::ZERO, |a, p| a + p)
                    / n;
                (c, tris)
            })
            .collect();
        Self { body, rotors }
    }

    /// Draws the drone at `pos` with attitude `q`, rotors at `spin` rad.
    fn draw(
        &self,
        cv: &mut Canvas,
        cam: &Camera,
        pos: DVec3,
        q: DQuat,
        spin: f64,
        tint: Option<[f32; 3]>,
    ) {
        let light = DVec3::new(-0.4, -0.3, 0.85).normalize();
        let mut put = |p: [DVec3; 3], c: [f32; 3]| {
            let w = p.map(|v| pos + q * v);
            let n = (w[1] - w[0]).cross(w[2] - w[0]).normalize_or_zero();
            let lam = n.dot(light).abs() as f32;
            let base = tint.map_or(c, |t| mix(c, t, 0.6));
            cv.triangle(
                cam,
                w,
                base.map(|v| (v * (0.35 + 0.75 * lam)).min(1.0)),
                1.0,
                false,
            );
        };
        for t in &self.body {
            put(t.p, t.colour);
        }
        for (i, (c, tris)) in self.rotors.iter().enumerate() {
            let r = DQuat::from_rotation_z(spin * if i % 2 == 0 { 1.0 } else { -1.0 });
            for t in tris {
                put(t.p.map(|p| *c + r * (p - *c)), t.colour);
            }
        }
    }
}

/// A quadrotor's attitude: thrust along its acceleration plus gravity,
/// nose along its velocity.
fn attitude(path: &dyn Fn(f64) -> Option<DVec3>, t: f64) -> DQuat {
    let (a, b, c) = (path(t - 0.3), path(t), path(t + 0.3));
    let (Some(a), Some(b), Some(c)) = (a, b, c) else {
        return DQuat::IDENTITY;
    };
    let vel = (c - a) / 0.6;
    let acc = (c - 2.0 * b + a) / 0.09;
    let thrust = (acc.clamp_length_max(4.0) + DVec3::Z * 9.81).normalize();
    let yaw = if vel.truncate().length() > 0.2 {
        vel.y.atan2(vel.x)
    } else {
        0.0
    };
    DQuat::from_rotation_arc(DVec3::Z, thrust) * DQuat::from_rotation_z(yaw)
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

    fn triangle(&mut self, cam: &Camera, p: [DVec3; 3], c: [f32; 3], alpha: f32, contours: bool) {
        let (Some(a), Some(b), Some(d)) = (cam.project(p[0]), cam.project(p[1]), cam.project(p[2]))
        else {
            return;
        };
        let (x0, x1) = (
            a.0.min(b.0).min(d.0).floor().max(0.0) as i64,
            a.0.max(b.0).max(d.0).ceil().min(W as f64 - 1.0) as i64,
        );
        let (y0, y1) = (
            a.1.min(b.1).min(d.1).floor().max(0.0) as i64,
            a.1.max(b.1).max(d.1).ceil().min(H as f64 - 1.0) as i64,
        );
        let area = (b.0 - a.0) * (d.1 - a.1) - (b.1 - a.1) * (d.0 - a.0);
        if area.abs() < 1e-9 {
            return;
        }
        for y in y0..=y1 {
            for x in x0..=x1 {
                let (px, py) = (x as f64 + 0.5, y as f64 + 0.5);
                let w0 = ((b.0 - px) * (d.1 - py) - (b.1 - py) * (d.0 - px)) / area;
                let w1 = ((d.0 - px) * (a.1 - py) - (d.1 - py) * (a.0 - px)) / area;
                let w2 = 1.0 - w0 - w1;
                if w0 < 0.0 || w1 < 0.0 || w2 < 0.0 {
                    continue;
                }
                let zw = w0 * p[0].z + w1 * p[1].z + w2 * p[2].z;
                let contour = (zw / 10.0).rem_euclid(1.0);
                let c = if contours && contour < 0.07 {
                    c.map(|v| v * 0.72)
                } else {
                    c
                };
                let z = w0 * a.2 + w1 * b.2 + w2 * d.2;
                self.blend(x, y, z - BIAS_M, c, alpha, alpha >= 1.0);
            }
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

    fn cube(&mut self, cam: &Camera, centre: DVec3, size: f64, c: [f32; 3], alpha: f32) {
        let h = 0.5 * size * 0.92;
        let v = |i: u8| {
            centre
                + DVec3::new(
                    if i & 1 == 0 { -h } else { h },
                    if i & 2 == 0 { -h } else { h },
                    if i & 4 == 0 { -h } else { h },
                )
        };
        // Translucent faces that face the camera, then the edges.
        for (axis, sign) in [
            (0, -1.0),
            (0, 1.0),
            (1, -1.0),
            (1, 1.0),
            (2, -1.0),
            (2, 1.0),
        ] {
            let mut n = DVec3::ZERO;
            n[axis] = sign;
            if n.dot(cam.eye - centre) <= 0.0 {
                continue;
            }
            let quad: Vec<DVec3> = (0..8u8)
                .map(v)
                .filter(|p| ((p[axis] - centre[axis]) * sign) > 0.0)
                .collect();
            // Order the 4 corners around the face.
            let (a, b, c4, d) = (quad[0], quad[1], quad[3], quad[2]);
            let shade = if axis == 2 { 1.0 } else { 0.75 };
            let fc = c.map(|x| x * shade);
            self.triangle(cam, [a, b, c4], fc, alpha * 0.45, false);
            self.triangle(cam, [a, c4, d], fc, alpha * 0.45, false);
        }
        for (i, j) in [
            (0, 1),
            (2, 3),
            (4, 5),
            (6, 7),
            (0, 2),
            (1, 3),
            (4, 6),
            (5, 7),
            (0, 4),
            (1, 5),
            (2, 6),
            (3, 7),
        ] {
            self.line(cam, v(i), v(j), c, c, alpha, 1);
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

const SURVEY_COLOUR: [f32; 3] = [1.0, 0.55, 0.15];
const RED: [f32; 3] = [1.0, 0.0, 0.55];

/// The voxels the survey drone may occupy (radius + 1 sigma around its
/// likely modes) over the next 4 s.
fn draw_forecast_voxels(cv: &mut Canvas, cam: &Camera, map: &VoxelGrid, f: &Frame) {
    let res = map.resolution_m();
    let mut seen = std::collections::HashSet::new();
    for a in &f.forecast.agents {
        let total: f64 = a.modes.iter().map(|m| m.probability).sum();
        for m in a.modes.iter().filter(|m| m.probability / total > 0.2) {
            for step in 1..=4 {
                let s = f64::from(step);
                let Some(q) = m.position_at(f.t + s) else {
                    continue;
                };
                let r = a.radius_m + a.sigma_at(f.forecast.created_at_s, f.t + s);
                let Some(cell) = map.cell_of(q) else { continue };
                let span = (r / res).ceil() as i64;
                for dz in -span..=span {
                    for dy in -span..=span {
                        for dx in -span..=span {
                            let idx = [
                                cell[0] as i64 + dx,
                                cell[1] as i64 + dy,
                                cell[2] as i64 + dz,
                            ];
                            if idx
                                .iter()
                                .zip(map.dims())
                                .any(|(v, d)| *v < 0 || *v >= d as i64)
                            {
                                continue;
                            }
                            let idx = idx.map(|v| v as usize);
                            let ctr = map.cell_center(idx);
                            if ctr.distance(q) > r + 0.5 * res || !seen.insert(idx) {
                                continue;
                            }
                            let fade = (1.0 - s / 5.0) as f32;
                            cv.cube(
                                cam,
                                ctr,
                                res,
                                mix([1.0; 3], SURVEY_COLOUR, 0.4 + 0.6 * fade),
                                0.06 + 0.3 * fade,
                            );
                        }
                    }
                }
            }
        }
    }
}

const ASTAR: [f32; 3] = [0.2, 0.95, 1.0];
const STRAIGHT: [f32; 3] = [1.0, 0.92, 0.3];
const LEARNED: [f32; 3] = [0.75, 0.45, 1.0];

fn proposer_style(name: &str) -> ([f32; 3], &'static str) {
    match name {
        "spacetime_astar" => (ASTAR, "A* SEARCH"),
        "straight_line" => (STRAIGHT, "STRAIGHT LINE"),
        _ => (LEARNED, "LEARNED POLICY"),
    }
}

fn short_reason(r: &str) -> &'static str {
    match r {
        "static collision" => "HITS THE SITE",
        "predicted collision risk above threshold" => "TOO RISKY",
        "does not reach the goal" => "MISSES GOAL",
        "exceeds speed limits" => "TOO FAST",
        _ => "REJECTED",
    }
}

fn draw_frame(
    splats: &[Splat],
    map: &VoxelGrid,
    model: &DroneModel,
    run: &Run,
    k: usize,
    survey_now: (DVec3, DQuat),
    smooth: DVec3,
) -> Vec<u8> {
    let f = &run.frames[k];
    let along = (GOAL - START).normalize();
    let side = DVec2::new(-along.y, along.x);
    let eye = (smooth.truncate() - along * 6.0 - side * 3.5).extend(smooth.z + 3.5);
    let cam = Camera::look(
        eye,
        (smooth.truncate() + along * 6.0).extend(smooth.z - 0.5),
        60.0,
    );
    let (rgb, depth) = render_splats(splats, &cam);
    let mut cv = Canvas::new(rgb, depth);
    draw_forecast_voxels(&mut cv, &cam, map, f);
    // Every candidate of the last decision: rejected ones up to where they
    // fail, then a cross; certified ones thin; the chosen one thick.
    let mut order: Vec<&Cand> = f.cands.iter().collect();
    order.sort_by_key(|c| c.selected);
    for c in order {
        let (col, _) = proposer_style(&c.proposer);
        let start = c.traj.start_t_s();
        let end = c
            .rejected_at_s
            .unwrap_or_else(|| c.traj.end_t_s())
            .min(start + 12.0);
        let n = (((end - start) / 0.1).ceil() as usize).max(1);
        let pts: Vec<DVec3> = (0..=n)
            .filter_map(|j| {
                c.traj
                    .position_at(start + (end - start) * j as f64 / n as f64)
            })
            .collect();
        let (alpha, width) = if c.selected {
            (1.0, 4)
        } else if c.rejection.is_some() {
            (0.85, 2)
        } else {
            (0.55, 2)
        };
        for w in pts.windows(2) {
            cv.line(&cam, w[0], w[1], col, col, alpha, width);
        }
        if c.rejection.is_some() {
            if let Some((x, y, _)) = pts.last().and_then(|p| cam.project(*p)) {
                let (x, y) = (x as i64, y as i64);
                for d in -5..=5 {
                    for w in 0..=1 {
                        cv.blend(x + d + w, y + d, 0.0, RED, 1.0, false);
                        cv.blend(x + d + w, y - d, 0.0, RED, 1.0, false);
                    }
                }
            }
        }
    }
    for w in run.frames[..=k].windows(2) {
        cv.line(
            &cam,
            w[0].ego,
            w[1].ego,
            [0.6, 0.85, 1.0],
            [0.6, 0.85, 1.0],
            0.5,
            2,
        );
    }
    let spin = f.t * 37.0;
    let (sp, sq) = survey_now;
    model.draw(&mut cv, &cam, sp, sq, spin, Some(SURVEY_COLOUR));
    let q = attitude(
        &|t| {
            run.frames
                .get((t / FRAME_DT_S).round().max(0.0) as usize)
                .map(|f| f.ego)
        },
        f.t,
    );
    model.draw(&mut cv, &cam, f.ego, q, spin, None);

    cv.panel(6, 6, 468, 28);
    cv.text(
        14,
        13,
        &format!("ONE CERTIFIER, THREE PROPOSERS T={:4.1}S", f.t),
        [1.0; 3],
    );
    // Per proposer: chosen, certified or rejected (and why) this decision.
    let mut rows: Vec<([f32; 3], String)> = Vec::new();
    for name in [
        "learned_velocity_policy",
        "spacetime_astar",
        "straight_line",
    ] {
        let cs: Vec<&Cand> = f.cands.iter().filter(|c| c.proposer == name).collect();
        if cs.is_empty() {
            continue;
        }
        let (col, label) = proposer_style(name);
        let verdict = if cs.iter().any(|c| c.selected) {
            "CHOSEN".to_string()
        } else if let Some(r) = cs
            .iter()
            .filter_map(|c| c.rejection.as_deref())
            .next()
            .filter(|_| cs.iter().all(|c| c.rejection.is_some()))
        {
            short_reason(r).to_string()
        } else {
            "OK, DEARER".to_string()
        };
        rows.push((col, format!("{label}: {verdict}")));
    }
    let top = H as i64 - 8 - 21 * rows.len() as i64;
    cv.panel(6, top - 6, 372, 21 * rows.len() as i64 + 8);
    for (i, (c, label)) in rows.iter().enumerate() {
        let y = top + 21 * i as i64;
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
    if args.len() < 5 {
        eprintln!("usage: splat_pipeline SCENE.ply TRANSFORM.json EXAMPLE_ROBOT_DATA_DIR OUT.gif");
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
    let field = scene
        .height_field(
            ORIGIN.truncate(),
            RES_M,
            DIMS[0],
            DIMS[1],
            ORIGIN.z,
            ORIGIN.z + DIMS[2] as f64 * RES_M,
            rule,
        )
        .expect("height field");
    let mut map = scene
        .occupancy(ORIGIN, RES_M, DIMS, rule)
        .expect("occupancy");
    for iy in 0..DIMS[1] {
        for ix in 0..DIMS[0] {
            let top = field.node_height(ix, iy);
            for iz in 0..DIMS[2] {
                if map.cell_center([ix, iy, iz]).z < top {
                    map.set_occupied_cell([ix, iy, iz], true);
                }
            }
        }
    }
    let map = Arc::new(map);
    if let Ok(path) = std::env::var("SPLAT_DEMOS") {
        write_demos(&map, &field, &path, 400);
        return;
    }
    let policy_path =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("models/rubble_velocity_bc_v1.json");
    let policy =
        MlpModel::from_json(&std::fs::read_to_string(policy_path).expect("policy")).expect("mlp");
    let robot = urdf::Robot::load(
        &std::path::Path::new(&args[3])
            .join("robots/hector_description/robots/quadrotor_base.urdf"),
        std::path::Path::new(&args[3]),
    )
    .expect("urdf");
    let model = DroneModel::new(&robot);
    let run = simulate(&map, &field, SURVEY, policy);
    println!(
        "{}, closest approach to the survey drone {:.2} m",
        run.arrived_s
            .map_or("did not arrive".into(), |t| format!("arrived at {t:.1} s")),
        run.closest_m
    );
    for (name, chosen, rejected) in &run.tally {
        println!("  {name}: chosen {chosen} times, {rejected} candidates rejected");
    }
    if std::env::var_os("SPLAT_SIM_ONLY").is_some() {
        return;
    }
    let last = run.arrived_s.map_or(run.frames.len(), |t| {
        ((t / FRAME_DT_S) as usize + 6).min(run.frames.len())
    });
    let mut images = Vec::new();
    let mut smooth = run.frames[0].ego;
    for k in 0..last {
        smooth = smooth.lerp(run.frames[k].ego, 0.3);
        if k % 2 == 1 {
            continue;
        }
        let t = run.frames[k].t;
        let sq = attitude(&|t| Some(survey(&field, t.max(0.0), SURVEY)), t);
        images.push(draw_frame(
            &render.splats,
            &map,
            &model,
            &run,
            k,
            (survey(&field, t, SURVEY), sq),
            smooth,
        ));
    }
    write_gif(&args[4], &images);
    println!("wrote {}: {} frames", args[4], images.len());
}

/// The survey drone: start x, start y, speed (m/s), time it banks (s).
const SURVEY: [f64; 4] = [-2.0, 20.0, 3.0, 30.0];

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
    for c in [
        ASTAR,
        STRAIGHT,
        LEARNED,
        RED,
        SURVEY_COLOUR,
        [0.6, 0.85, 1.0],
    ] {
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
