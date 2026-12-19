//! A drone crossing a real, furnished living room past people: a place
//! where flying at one height is not enough.
//!
//! - **Place:** the `room` scene of Mip-NeRF 360 (Barron et al., CVPR
//!   2022), 311 photographs of a living room (sofa, side tables, piano,
//!   bookshelves, plants). It is reconstructed with 3D Gaussian Splatting by
//!   `scripts/splat/train_3dgs.py` (CPU) and put into a metric, z-up frame
//!   by `scripts/splat/align_scene.py`. [`SplatScene::occupancy`] turns the
//!   Gaussians into a 0.2 m voxel map from the floor to an assumed 2.7 m
//!   ceiling, counting a voxel as solid only where at least three opaque
//!   Gaussians cover it (stray floaters do not).
//! - **People:** three people walking and pausing along the free floor
//!   (scripted routes, sampled every 0.4 s), drawn as articulated, walking
//!   figures. For planning, each person is a stack of three spheres, from
//!   ankles to head.
//! - **Forecast:** the ETH/UCY trajectory model from robot-foresight
//!   (`models/eth_ucy_traj_wo_zara1.json`): three modes over 4.8 s.
//! - **Plan:** `SpaceTimeAstar` every 0.4 s, patrolling between the two
//!   ends of the room. The same planner is flown twice: over (x, y, z, t),
//!   and held at 1.0 m over (x, y, t) as a 2D costmap planner would be
//!   (grey). The floor path between the furniture is as wide as a person,
//!   so at 1.0 m the people block it; the free space is above the
//!   furniture.
//!
//! ```bash
//! python3 scripts/splat/fetch_mipnerf360.py room data/room
//! python3 scripts/splat/train_3dgs.py data/room data/room.ply --iters 2000
//! python3 scripts/splat/align_scene.py data/room data/room_transform.json
//! cargo run --release --example splat_room -- data/room.ply \
//!     data/room_transform.json splat_room.gif
//! ```

use std::sync::Arc;

use glam::{DMat3, DQuat, DVec2, DVec3};
use robot_foresight::{
    AgentTrack, ForecastSet, Forecaster, LearnedTrajectoryForecaster, MlpModel, TimedState,
    WorldForecast,
};
use robot_navigation::{
    KinematicLimits, NavProblem, SpaceTimeAstar, Splat, SplatOccupancy, SplatScene, Trajectory3,
    VoxelGrid, Waypoint3,
};

const W: usize = 480;
const H: usize = 270;
const BIAS_M: f64 = 0.03;
const NEAR_CLIP_M: f64 = 1.0;
/// Which Gaussians count as solid: opaque ones of furniture size. Faint or
/// large ones are mostly floaters in mid-air and blur over walls.
const OCC_MIN_OPACITY: f64 = 0.7;
const OCC_MAX_AXIS_M: f64 = 0.25;
const OCC_MIN_COUNT: usize = 3;
/// The planning volume: the room's floor plan, from the floor up; the
/// ceiling is not in the reconstruction, so it is assumed (`CEILING_M`).
const ROOM_ORIGIN: DVec3 = DVec3::new(-1.6, -2.6, 0.0);
const ROOM_DIMS: [usize; 3] = [16, 27, 14];
/// Assumed ceiling height (m); the grid above it is solid.
const CEILING_M: f64 = 2.7;
const FRAME_DT_S: f64 = 0.4;
const SIM_S: f64 = 24.8;
/// Forecasts are made for a point at mid-height; for planning each person
/// is a capsule of radius 0.28 m from 0 to 1.8 m (`as_people`).
const PERSON_Z_M: f64 = 0.9;
const PERSON_RADIUS_M: f64 = 0.28;
const PERSON_HALF_HEIGHT_M: f64 = 0.62;
const DRONE_RADIUS_M: f64 = 0.2;

// ---------------------------------------------------------------- people

struct Walker {
    id: u64,
    /// Which way the person faces when standing still.
    facing: DVec2,
    /// (t s, position) every 0.4 s.
    samples: Vec<(f64, DVec2)>,
}

impl Walker {
    /// Walking direction and speed at `t`.
    fn velocity(&self, t: f64) -> DVec2 {
        match (
            self.at(t - 0.2).or(self.at(t)),
            self.at(t + 0.2).or(self.at(t)),
        ) {
            (Some(a), Some(b)) => (b - a) / 0.4,
            _ => DVec2::ZERO,
        }
    }

    /// Distance walked since the track began (drives the gait).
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

    fn at(&self, t: f64) -> Option<DVec2> {
        let (first, last) = (self.samples.first()?, self.samples.last()?);
        if t < first.0 || t > last.0 {
            return None;
        }
        let w = self.samples.windows(2).find(|w| t <= w[1].0)?;
        let u = (t - w[0].0) / (w[1].0 - w[0].0);
        Some(w[0].1.lerp(w[1].1, u))
    }

    fn track(&self, now: f64) -> Option<AgentTrack> {
        let history: Vec<TimedState> = (0..8)
            .rev()
            .filter_map(|k| {
                let t = now - 0.4 * f64::from(k);
                self.at(t).map(|p| TimedState {
                    t_s: t,
                    position_m: p.extend(PERSON_Z_M),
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

/// People in the living room, sampled every 0.4 s like the ETH/UCY data
/// the forecaster was trained on. Two stand talking in the middle of the
/// room, which fills its width at body height, until one walks off at 14 s;
/// a third paces the near half, by the sofa.
/// `(t s, x m, y m)` keyframes of a person's route.
type Keyframes = &'static [(f64, f64, f64)];

fn walkers() -> Vec<Walker> {
    // (id, [(t s, x, y)] keyframes, facing when standing)
    let scripts: [(u64, Keyframes, f64); 3] = [
        (0, &[(0.0, -0.5, 0.15), (40.0, -0.45, 0.2)], 0.0),
        (
            1,
            &[
                (0.0, 0.42, 0.25),
                (14.0, 0.45, 0.22),
                (15.6, 0.5, 1.0),
                (18.0, 0.75, 2.1),
                (40.0, 0.75, 2.1),
            ],
            180.0,
        ),
        (
            2,
            &[
                (0.0, -0.65, -2.0),
                (1.0, -0.65, -2.0),
                (2.6, -0.6, -0.8),
                (4.6, -0.6, -0.8),
                (6.2, -0.65, -2.0),
                (8.0, -0.65, -2.0),
                (9.6, -0.6, -0.8),
                (11.6, -0.6, -0.8),
                (13.2, -0.65, -2.0),
                (15.0, -0.65, -2.0),
                (16.6, -0.6, -0.8),
                (18.6, -0.6, -0.8),
                (20.2, -0.65, -2.0),
                (40.0, -0.65, -2.0),
            ],
            90.0,
        ),
    ];
    scripts
        .iter()
        .map(|&(id, keys, facing_deg)| {
            let pos = |t: f64| {
                let w = keys
                    .windows(2)
                    .find(|w| t <= w[1].0)
                    .unwrap_or(&keys[keys.len() - 2..]);
                let u = ((t - w[0].0) / (w[1].0 - w[0].0)).clamp(0.0, 1.0);
                // Ease in and out of each leg; a small sway, even standing.
                let e = u * u * (3.0 - 2.0 * u);
                DVec2::new(w[0].1, w[0].2).lerp(DVec2::new(w[1].1, w[1].2), e)
                    + DVec2::new(
                        (t * 0.9 + id as f64).sin(),
                        (t * 0.7 + 2.0 * id as f64).cos(),
                    ) * 0.02
            };
            let n = ((SIM_S + 2.0) / 0.4) as usize;
            Walker {
                id,
                samples: (0..=n)
                    .map(|k| 0.4 * k as f64)
                    .map(|t| (t, pos(t)))
                    .collect(),
                facing: DVec2::from_angle(facing_deg.to_radians()),
            }
        })
        .collect()
}

// ---------------------------------------------------------------- sim

struct Frame {
    t: f64,
    ego: DVec3,
    plan: Trajectory3,
    forecast: ForecastSet,
}

/// The two ends of the room, at 1.0 m.
fn waypoints() -> [DVec3; 2] {
    [DVec3::new(0.35, -2.05, 1.0), DVec3::new(0.0, 1.6, 1.0)]
}

/// A person's forecast as an upright capsule from the floor to 1.8 m, so
/// the planner knows a person is tall rather than a ball, and that their
/// position is uncertain only horizontally.
fn as_people(f: &ForecastSet) -> ForecastSet {
    let mut out = f.clone();
    for a in &mut out.agents {
        a.half_height_m = PERSON_HALF_HEIGHT_M;
    }
    out
}

/// Gap between the drone and a person's body (a 0.3 m-radius column from
/// 0.25 m to 1.55 m, plus the head), after both radii.
fn person_clearance(ego: DVec3, foot: DVec2) -> f64 {
    // The same capsule the planner uses.
    let z = ego.z.clamp(
        PERSON_Z_M - PERSON_HALF_HEIGHT_M,
        PERSON_Z_M + PERSON_HALF_HEIGHT_M,
    );
    ego.distance(foot.extend(z)) - PERSON_RADIUS_M - DRONE_RADIUS_M
}

/// Last resort when no plan is found at all: the 0.4 s step (of 26
/// directions, or staying) that keeps the most clearance from the forecast
/// over the next 1.2 s without entering the map's obstacles.
fn evade(map: &VoxelGrid, f: &ForecastSet, ego: DVec3, t: f64, speed: f64, planar: bool) -> DVec3 {
    let mut best = (f64::NEG_INFINITY, ego);
    for dz in if planar { 0..=0 } else { -1..=1 } {
        for dy in -1..=1 {
            for dx in -1..=1 {
                let dir =
                    DVec3::new(f64::from(dx), f64::from(dy), f64::from(dz)).normalize_or_zero();
                let to = ego + dir * speed * FRAME_DT_S;
                if map.sphere_collides(to, DRONE_RADIUS_M + map.resolution_m() * 0.87) {
                    continue;
                }
                let gap = (1..=3)
                    .map(|k| f.clearance(to, DRONE_RADIUS_M, t + 0.4 * f64::from(k)))
                    .fold(f64::INFINITY, f64::min);
                if gap > best.0 {
                    best = (gap, to);
                }
            }
        }
    }
    best.1
}

/// One planner variant flown through the scene.
struct Run {
    frames: Vec<Frame>,
    /// Waypoints reached.
    arrivals: usize,
    /// Frame index of each arrival.
    arrived_at: Vec<usize>,
    /// Replans that found no plan within the risk bound.
    failures: usize,
}

/// Flies the patrol with replanning every frame. `planar` keeps the drone
/// at its waypoint altitude, as a 2D costmap planner would (the map slice
/// at that height); otherwise the search is over (x, y, z, t).
fn simulate(map: &Arc<VoxelGrid>, walkers: &[Walker], model: MlpModel, planar: bool) -> Run {
    let mut forecaster = LearnedTrajectoryForecaster::eth_ucy(model).expect("eth/ucy layout");
    // Horizontal uncertainty growth: the model's three modes already cover
    // turns, so the spread around each mode stays small.
    forecaster.sigma_growth_mps = 0.06;
    let planner = SpaceTimeAstar {
        wait_s: 0.4,
        time_bucket_s: 0.4,
        max_duration_s: 20.0,
        risk_weight: 4.0,
        heuristic_weight: 1.5,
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
    };
    let goals = waypoints();
    let mut leg = 1;
    let mut ego = goals[0];
    let (mut arrivals, mut failures) = (0, 0);
    let mut arrived_at = Vec::new();
    let mut plan: Trajectory3;
    let mut forecast: ForecastSet;
    let mut frames = Vec::new();
    let steps = (SIM_S / FRAME_DT_S).round() as usize;
    for k in 0..=steps {
        let t = k as f64 * FRAME_DT_S;
        // Patrol the waypoints in a loop.
        if ego.distance(goals[leg]) < 0.3 {
            leg = (leg + 1) % goals.len();
            arrivals += 1;
            arrived_at.push(k);
        }
        let tracks: Vec<AgentTrack> = walkers.iter().filter_map(|w| w.track(t)).collect();
        let f = forecaster.forecast(&tracks, t, 4.8).expect("forecast");
        let problem = NavProblem {
            map: map.clone(),
            forecast: Arc::new(as_people(&f)),
            start_m: ego,
            start_t_s: t,
            goal_m: goals[leg],
            goal_tolerance_m: 0.25,
            robot_radius_m: DRONE_RADIUS_M,
            limits: KinematicLimits {
                max_speed_mps: 1.0,
                max_vertical_speed_mps: if planar { 0.0 } else { 0.6 },
            },
            risk_threshold: 0.05,
        };
        // With no plan inside the risk bound, take the least risky one the
        // search finds with the bound relaxed, and hover only if even that
        // fails.
        let relaxed = NavProblem {
            risk_threshold: 0.5,
            ..problem.clone()
        };
        match planner.plan(&problem).or_else(|_| {
            failures += 1;
            planner.plan(&relaxed)
        }) {
            Ok(p) => plan = p,
            Err(e) => {
                if std::env::var_os("SPLAT_DEBUG").is_some() {
                    eprintln!(
                        "{} t={t:.1}: no plan ({e}); evading from {ego:.2?}",
                        if planar { "2D" } else { "3D" }
                    );
                }
                let people = as_people(&f);
                let to = evade(map, &people, ego, t, 0.8, planar);
                plan = Trajectory3::new(vec![
                    Waypoint3 {
                        t_s: t,
                        position_m: ego,
                    },
                    Waypoint3 {
                        t_s: t + FRAME_DT_S,
                        position_m: to,
                    },
                ]);
            }
        }
        forecast = f;
        frames.push(Frame {
            t,
            ego,
            plan: plan.clone(),
            forecast: forecast.clone(),
        });
        ego = plan.position_at(t + FRAME_DT_S).unwrap_or(ego);
    }
    Run {
        frames,
        arrivals,
        arrived_at,
        failures,
    }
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
fn draw_person(
    cv: &mut Canvas,
    cam: &Camera,
    foot: DVec2,
    heading: DVec2,
    walked_m: f64,
    speed_mps: f64,
    look: Look,
) {
    let s = look.height_m / 1.75;
    let fwd = if heading.length() > 1e-6 {
        heading.normalize()
    } else {
        DVec2::Y
    }
    .extend(0.0);
    let side = DVec3::new(-fwd.y, fwd.x, 0.0);
    let base = foot.extend(0.0);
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

    fn ball(&mut self, cam: &Camera, centre: DVec3, radius_m: f64, c: [f32; 3], alpha: f32) {
        let Some((x, y, z)) = cam.project(centre) else {
            return;
        };
        let r = (cam.focal * radius_m / z).max(2.0);
        let ri = r.ceil() as i64;
        for dy in -ri..=ri {
            for dx in -ri..=ri {
                let d2 = (dx * dx + dy * dy) as f64 / (r * r);
                if d2 <= 1.0 {
                    // simple sphere shading, lit from the upper left
                    let shade =
                        (1.0 - d2).sqrt() as f32 * 0.6 + 0.4 - 0.15 * (dx + dy) as f32 / ri as f32;
                    let edge = if d2 > 0.75 {
                        1.0
                    } else {
                        shade.clamp(0.3, 1.2)
                    };
                    let col = if d2 > 0.75 {
                        [1.0, 1.0, 1.0]
                    } else {
                        c.map(|v| (v * edge).min(1.0))
                    };
                    self.blend(
                        x as i64 + dx,
                        y as i64 + dy,
                        z - BIAS_M,
                        col,
                        alpha,
                        alpha >= 1.0,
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

fn person_colour(id: u64) -> [f32; 3] {
    look_of(id).shirt
}

const EGO: [f32; 3] = [0.2, 0.95, 1.0];
const FLAT: [f32; 3] = [0.75, 0.75, 0.75];
const EGO_FAR: [f32; 3] = [0.35, 0.35, 1.0];

const CAMERA_FOV_DEG: f64 = 56.0;

/// A slow orbit on the south side of the lawn, outside the action.
fn camera_pose(k: usize, n: usize) -> (DVec3, DVec3) {
    // From the near end of the room, high, drifting across it.
    let u = k as f64 / n as f64;
    let eye = DVec3::new(0.25 - 0.5 * u, -2.6, 1.75);
    (eye, DVec3::new(0.0, 0.8, 1.15))
}

#[allow(clippy::too_many_arguments)]
fn draw_frame(
    splats: &[Splat],
    map: &VoxelGrid,
    walkers: &[Walker],
    f: &Frame,
    history: &[DVec3],
    flat: (&[DVec3], &Frame),
    crossings: (usize, usize),
    k: usize,
    n: usize,
) -> Vec<u8> {
    let (eye, target) = camera_pose(k, n);
    let cam = Camera::look(eye, target, CAMERA_FOV_DEG);
    let (rgb, depth) = render_splats(splats, &cam);
    let mut cv = Canvas::new(rgb, depth);

    // What the planner sees of the scene near its plan: occupied voxels.
    let res = map.resolution_m();
    let near: Vec<DVec3> = (0..=40)
        .filter_map(|j| f.plan.position_at(f.t + 0.25 * f64::from(j)))
        .collect();
    let [nx, ny, nz] = map.dims();
    for iz in 0..nz {
        for iy in 0..ny {
            for ix in 0..nx {
                if !map.is_occupied_cell([ix, iy, iz]) {
                    continue;
                }
                let c = map.cell_center([ix, iy, iz]);
                if c.z < 0.25 {
                    continue;
                }
                let d = near
                    .iter()
                    .map(|p| p.distance(c))
                    .fold(f64::INFINITY, f64::min);
                if d < 0.8 {
                    let a = (0.55 * (1.0 - d / 0.8)) as f32;
                    cv.cube(&cam, c, res, [0.85, 0.95, 1.0], a);
                }
            }
        }
    }

    // Forecasts: each mode on the ground, and the space it may take up
    // (radius + 2 sigma) as rings at waist and head height.
    for a in &f.forecast.agents {
        let c = person_colour(a.agent_id);
        let total: f64 = a.modes.iter().map(|m| m.probability).sum();
        for m in &a.modes {
            let p = (m.probability / total) as f32;
            let pts: Vec<DVec3> = (0..=24)
                .filter_map(|j| m.position_at(f.t + 0.2 * f64::from(j)))
                .map(|q| q.truncate().extend(0.03))
                .collect();
            for (j, w) in pts.windows(2).enumerate() {
                let fade = 1.0 - j as f32 / 26.0;
                cv.line(&cam, w[0], w[1], c, c, (0.3 + 0.7 * p) * fade, 2);
            }
            for s in [1.2, 2.4, 3.6, 4.8] {
                if let Some(q) = m.position_at(f.t + s) {
                    let r = a.radius_m + 2.0 * a.sigma_at(f.forecast.created_at_s, f.t + s);
                    let fade = (1.0 - s / 6.0) as f32;
                    for h in [0.05, PERSON_Z_M] {
                        cv.ring(&cam, q.truncate().extend(h), r, c, 0.75 * p * fade);
                    }
                }
            }
        }
    }

    // Ego: flown path, plan coloured by time ahead, ghosts at +1..+4 s.
    for w in history.windows(2) {
        cv.line(&cam, w[0], w[1], [0.6, 0.85, 1.0], [0.6, 0.85, 1.0], 0.5, 2);
    }
    let ahead: Vec<(f64, DVec3)> = (0..=48)
        .filter_map(|j| {
            let t = f.t + 0.1 * f64::from(j);
            (t <= f.plan.end_t_s() + 1e-9)
                .then(|| (t - f.t, f.plan.position_at(t).unwrap_or(f.ego)))
        })
        .collect();
    for w in ahead.windows(2) {
        let (u0, u1) = ((w[0].0 / 4.8) as f32, (w[1].0 / 4.8) as f32);
        cv.line(
            &cam,
            w[0].1,
            w[1].1,
            mix(EGO, EGO_FAR, u0),
            mix(EGO, EGO_FAR, u1),
            0.95,
            3,
        );
    }
    for s in [4.0, 3.0, 2.0, 1.0] {
        if f.t + s <= f.plan.end_t_s() {
            if let Some(q) = f.plan.position_at(f.t + s) {
                cv.ball(
                    &cam,
                    q,
                    0.07,
                    mix(EGO, EGO_FAR, (s / 4.8) as f32),
                    (0.9 - 0.15 * s) as f32,
                );
            }
        }
    }
    for g in waypoints() {
        cv.ring(&cam, g.truncate().extend(0.03), 0.25, [1.0; 3], 0.6);
    }

    // The same planner held at one height (a 2D costmap planner's view).
    let (flat_hist, flat_now) = flat;
    for w in flat_hist.windows(2) {
        cv.line(&cam, w[0], w[1], FLAT, FLAT, 0.7, 2);
    }
    let fe = flat_now.ego;
    for a in [DVec3::new(0.16, 0.16, 0.0), DVec3::new(0.16, -0.16, 0.0)] {
        cv.line(&cam, fe - a, fe + a, [0.1; 3], [0.1; 3], 1.0, 2);
    }
    cv.ball(&cam, fe, 0.09, FLAT, 1.0);

    // People, with a soft shadow.
    for w in walkers {
        if let Some(p) = w.at(f.t) {
            for i in 0..14 {
                for j in 0..14 {
                    let q = p + DVec2::new(i as f64 - 6.5, j as f64 - 6.5) * 0.04;
                    if q.distance(p) < 0.28 {
                        if let Some((x, y, z)) = cam.project(q.extend(0.01)) {
                            cv.blend(x as i64, y as i64, z - 0.2, [0.0; 3], 0.18, false);
                        }
                    }
                }
            }
            let v = w.velocity(f.t);
            let look = look_of(w.id);
            let heading = if v.length() > 0.2 { v } else { w.facing };
            draw_person(&mut cv, &cam, p, heading, w.walked(f.t), v.length(), look);
        }
    }
    // The drone: body, four arms, a line down to the ground.
    let e = f.ego;
    cv.line(&cam, e, e.truncate().extend(0.0), EGO, EGO, 0.45, 1);
    for a in [DVec3::new(0.16, 0.16, 0.0), DVec3::new(0.16, -0.16, 0.0)] {
        cv.line(&cam, e - a, e + a, [0.1; 3], [0.1; 3], 1.0, 2);
    }
    cv.ball(&cam, e, 0.09, EGO, 1.0);

    let (n3, n2) = crossings;
    cv.panel(6, 6, 468, 28);
    cv.text(
        14,
        13,
        &format!("T={:4.1}S   ROOM CROSSINGS  3D:{n3}  2D:{n2}", f.t),
        [1.0; 3],
    );
    let legend: [([f32; 3], &str); 3] = [
        (EGO, "PLAN IN X,Y,Z,T"),
        (FLAT, "SAME, 2D AT 1.0 M"),
        ([1.0, 0.6, 0.2], "PEOPLE FORECAST 4.8 S"),
    ];
    cv.panel(6, H as i64 - 74, 280, 68);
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

#[derive(serde::Deserialize)]
struct Alignment {
    scale: f64,
    rotation_wxyz: [f64; 4],
    translation: [f64; 3],
}

/// Debug views: `SPLAT_MAP` prints the occupancy slices; `SPLAT_STILL=k`
/// renders frame k's view (with sample people under `SPLAT_PEOPLE`) to
/// OUT.png and returns true.
fn debug_views(render: &SplatScene, map: &VoxelGrid, res: f64, out: &str) -> bool {
    if std::env::var_os("SPLAT_MAP").is_some() {
        for iz in 0..ROOM_DIMS[2] {
            println!(
                "z = {:.1} m (rows: y from {:.1} down; columns: x)",
                (iz as f64 + 0.5) * res,
                ROOM_ORIGIN.y + ROOM_DIMS[1] as f64 * res
            );
            for iy in (0..ROOM_DIMS[1]).rev() {
                let row: String = (0..ROOM_DIMS[0])
                    .map(|ix| {
                        if map.is_occupied_cell([ix, iy, iz]) {
                            '#'
                        } else {
                            '.'
                        }
                    })
                    .collect();
                println!("{:5.1} {row}", ROOM_ORIGIN.y + (iy as f64 + 0.5) * res);
            }
        }
    }
    // SPLAT_STILL=k renders frame k's view of the scene alone to OUT.png.
    if let Some(k) = std::env::var("SPLAT_STILL")
        .ok()
        .and_then(|v| v.parse::<usize>().ok())
    {
        let (eye, target) = camera_pose(k, 125);
        let cam = Camera::look(eye, target, CAMERA_FOV_DEG);
        let (rgb, depth) = render_splats(&render.splats, &cam);
        let mut cv = Canvas::new(rgb, depth);
        if std::env::var_os("SPLAT_PEOPLE").is_some() {
            for (i, look) in LOOKS.iter().enumerate() {
                let foot = target.truncate()
                    + DVec2::new(-1.5 + 0.6 * i as f64, -1.2 + 0.3 * (i % 2) as f64);
                let heading = DVec2::from_angle(0.6 * i as f64);
                draw_person(&mut cv, &cam, foot, heading, 0.33 * i as f64, 1.2, *look);
            }
        }
        let bytes: Vec<u8> = cv
            .rgb
            .iter()
            .flat_map(|c| c.map(|v| (v.clamp(0.0, 1.0) * 255.0) as u8))
            .collect();
        let file = std::fs::File::create(out).expect("png");
        let mut enc = png::Encoder::new(std::io::BufWriter::new(file), W as u32, H as u32);
        enc.set_color(png::ColorType::Rgb);
        enc.write_header()
            .expect("png")
            .write_image_data(&bytes)
            .expect("png");
        return true;
    }
    false
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.len() < 4 {
        eprintln!("usage: splat_room SCENE.ply TRANSFORM.json OUT.gif");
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
    // Render everything within 25 m; plan in a 10 x 10 x 3 m box.
    let render = scene.filtered(|s| s.mean.truncate().length() < 25.0 && s.opacity > 0.02);
    let res = 0.2;
    let mut map = scene
        .occupancy(
            ROOM_ORIGIN,
            res,
            ROOM_DIMS,
            SplatOccupancy {
                min_opacity: OCC_MIN_OPACITY,
                sigma: 2.0,
                max_axis_m: OCC_MAX_AXIS_M,
                min_count: OCC_MIN_COUNT,
            },
        )
        .expect("occupancy");
    let top = ROOM_ORIGIN
        + DVec3::new(
            ROOM_DIMS[0] as f64,
            ROOM_DIMS[1] as f64,
            ROOM_DIMS[2] as f64,
        ) * res;
    map.fill_box(ROOM_ORIGIN.truncate().extend(CEILING_M), top);
    println!(
        "{} splats ({} rendered); {} of {} voxels occupied",
        scene.splats.len(),
        render.splats.len(),
        map.occupied_count(),
        ROOM_DIMS.iter().product::<usize>()
    );
    if debug_views(&render, &map, res, &args[3]) {
        return;
    }
    let map = Arc::new(map);
    let mut walkers = walkers();
    if std::env::var_os("SPLAT_NO_PEOPLE").is_some() {
        walkers.clear();
    }
    if let Ok(only) = std::env::var("SPLAT_ONLY") {
        walkers.retain(|w| only.split(',').any(|i| i.parse() == Ok(w.id)));
    }
    let model_path =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("models/eth_ucy_traj_wo_zara1.json");
    let model =
        MlpModel::from_json(&std::fs::read_to_string(model_path).expect("model")).expect("mlp");
    let run = simulate(&map, &walkers, model.clone(), false);
    let flat = simulate(&map, &walkers, model, true);
    let clearance = |r: &Run| {
        r.frames
            .iter()
            .flat_map(|f| {
                walkers
                    .iter()
                    .filter_map(|w| w.at(f.t))
                    .map(|p| person_clearance(f.ego, p))
            })
            .fold(f64::INFINITY, f64::min)
    };
    let summary = |name: &str, r: &Run| {
        let (lo, hi) = r
            .frames
            .iter()
            .fold((f64::INFINITY, 0.0f64), |(lo, hi), f| {
                (lo.min(f.ego.z), hi.max(f.ego.z))
            });
        println!(
            "{name}: {} waypoints reached, {} replans without a plan, closest approach to a person {:.2} m, altitude {lo:.2}-{hi:.2} m",
            r.arrivals,
            r.failures,
            clearance(r)
        );
    };
    summary("3D (x, y, z, t)", &run);
    summary("2D (x, y, t) at 1.0 m", &flat);
    if std::env::var_os("SPLAT_SIM_ONLY").is_some() {
        if std::env::var_os("SPLAT_DEBUG").is_some() {
            for (a, b) in run.frames.iter().zip(&flat.frames) {
                let c = |e: DVec3| {
                    walkers
                        .iter()
                        .filter_map(|w| w.at(a.t))
                        .map(|p| person_clearance(e, p))
                        .fold(f64::INFINITY, f64::min)
                };
                println!(
                    "t={:4.1} 3D {:.2?} gap {:5.2} | 2D {:.2?} gap {:5.2}",
                    a.t,
                    a.ego,
                    c(a.ego),
                    b.ego,
                    c(b.ego)
                );
            }
        }
        return;
    }
    // Room crossings completed by frame k (arrivals at either end after the
    // start).
    let arrivals_by = |r: &Run, k: usize| r.arrived_at.iter().filter(|&&j| j <= k).count();
    let mut images = Vec::new();
    for (k, f) in run.frames.iter().enumerate() {
        // The last 6 s of each flight.
        let from = k.saturating_sub(15);
        let history: Vec<DVec3> = run.frames[from..=k].iter().map(|f| f.ego).collect();
        let flat_hist: Vec<DVec3> = flat.frames[from..=k].iter().map(|f| f.ego).collect();
        images.push(draw_frame(
            &render.splats,
            &map,
            &walkers,
            f,
            &history,
            (&flat_hist, &flat.frames[k]),
            (arrivals_by(&run, k), arrivals_by(&flat, k)),
            k,
            run.frames.len(),
        ));
    }
    write_gif(&args[3], &images);
    println!(
        "wrote {}: {} frames, {} people",
        args[3],
        run.frames.len(),
        walkers.len()
    );
}

fn write_gif(path: &str, images: &[Vec<u8>]) {
    let sample: Vec<u8> = images
        .iter()
        .flat_map(|img| {
            img.chunks(3)
                .step_by(53)
                .flat_map(|c| [c[0], c[1], c[2], 255])
        })
        .collect();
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
        frame.delay = 16;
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
