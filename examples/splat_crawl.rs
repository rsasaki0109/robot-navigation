//! Under the ping-pong table: a Unitree Go2 crosses a real basement where
//! two people are playing table tennis. The ways round the table are
//! where the players stand; the way through is under it, only if the robot
//! lowers its body.
//!
//! - **Place:** scene 00808-y9hTuugGdiq of HM3D (Habitat-Matterport 3D,
//!   Ramakrishnan et al., NeurIPS 2021), a Matterport scan of a real home.
//!   Its basement games room (table-tennis table, bar, sofa) is turned into
//!   flat Gaussian splats by `scripts/splat/hm3d_to_splats.py`; the scan
//!   itself is not part of this repository (HM3D's terms: academic,
//!   non-commercial use, no redistribution).
//! - **Robot:** the Go2 URDF and meshes from example-robot-data. Standing
//!   (the SRDF's `standing` pose) it is 0.43 m tall, crouched 0.25 m; with
//!   a 5 cm margin it needs 0.48 m and 0.30 m. The table's frame is 0.44 m
//!   above the floor.
//! - **Planner:** posture is the third axis. `SpaceTimeAstar` searches
//!   (x, y, posture, t); a cell is blocked for a posture where the splats put
//!   something between the floor and the robot's back plus the margin.
//! - **2D (grey):** the same planner kept standing, as a 2D planner with one
//!   footprint height is: the table is a wall, and the ways round it are
//!   where the players are.
//!
//! ```bash
//! # HM3D minival (needs a Matterport API token; see scripts/splat/fetch_hm3d.py)
//! python3 scripts/splat/fetch_hm3d.py data/hm3d
//! python3 scripts/splat/hm3d_to_splats.py \
//!     data/hm3d/00808-y9hTuugGdiq/y9hTuugGdiq.glb data/basement.ply \
//!     --box 3.5 10.3 -6.0 1.3 -2.85 -0.6 --lift 2.79 --spacing 0.02
//! python3 scripts/fetch_go2.py data/example-robot-data
//! cargo run --release --example splat_crawl -- data/basement.ply \
//!     data/example-robot-data splat_crawl.gif
//! ```

use std::sync::Arc;

use glam::{DMat3, DMat4, DQuat, DVec2, DVec3};
use robot_foresight::ConstantVelocityForecaster;
use robot_foresight::{AgentTrack, Forecaster, TimedState};
use robot_navigation::{
    KinematicLimits, NavProblem, SpaceTimeAstar, Splat, SplatOccupancy, SplatScene, Trajectory3,
    VoxelGrid, Waypoint3,
};

#[path = "support/urdf.rs"]
mod urdf;

const W: usize = 480;
const H: usize = 270;
const BIAS_M: f64 = 0.02;
const NEAR_CLIP_M: f64 = 0.9;
const SIM_DT_S: f64 = 0.2;
const SIM_STEPS: usize = 150;
const PERSON_Z_M: f64 = 0.9;
const PERSON_RADIUS_M: f64 = 0.4;

/// The planning area in the basement (floor at z = 0).
const AREA_ORIGIN: DVec2 = DVec2::new(4.6, -5.6);
const AREA_SIZE: DVec2 = DVec2::new(5.4, 5.6);
const CELL_M: f64 = 0.1;
/// Heights (m) the robot needs, standing and crouched: its height from the
/// URDF plus a 5 cm margin.
const STAND_TOP_M: f64 = 0.43 + 0.05;
const CROUCH_TOP_M: f64 = 0.25 + 0.05;
/// Things lower than this (the rug, a skirting board) are stepped over.
const STEP_M: f64 = 0.08;
/// Half the robot's width plus a margin: obstacles are grown by this.
const HALF_WIDTH_M: f64 = 0.2;
/// Half its length: added to the people's radius.
const HALF_LENGTH_M: f64 = 0.35;
/// Planner z of the two postures: the centres of the two layers.
const CROUCH_Z: f64 = 0.5 * CELL_M;
const STAND_Z: f64 = 1.5 * CELL_M;
const START: DVec2 = DVec2::new(7.5, -1.5);
const GOAL: DVec2 = DVec2::new(7.5, -4.15);

/// Go2 joint angles (thigh, calf) and the base height above the feet,
/// standing (SRDF `standing`) and crouched.
const STAND_POSE: (f64, f64, f64) = (0.785, -1.44, 0.342);
const CROUCH_POSE: (f64, f64, f64) = (1.25, -2.5, 0.160);

/// The table (from the scan): long axis along x, top 0.79 m high.
const TABLE_Y: f64 = -3.05;
const TABLE_TOP_M: f64 = 0.79;
/// A rally: the ball crosses the table every half period.
const RALLY_S: f64 = 1.6;

// ---------------------------------------------------------------- people

/// A player at one end of the table, shuffling side to side with the ball.
struct Player {
    id: u64,
    x: f64,
    /// +1 for the player at the west end (faces +x), -1 at the east end.
    side: f64,
}

impl Player {
    fn at(&self, t: f64) -> DVec2 {
        let phase = t / RALLY_S * std::f64::consts::TAU + if self.side > 0.0 { 0.0 } else { 1.9 };
        DVec2::new(
            self.x + 0.06 * (2.0 * phase).sin(),
            TABLE_Y + 0.3 * phase.sin() + 0.1 * (0.37 * t + self.id as f64).sin(),
        )
    }

    fn facing(&self) -> DVec2 {
        DVec2::new(self.side, 0.0)
    }

    fn track(&self, now: f64, radius_m: f64) -> AgentTrack {
        let history = (0..8)
            .rev()
            .map(|k| {
                let t = now - 0.4 * f64::from(k);
                TimedState {
                    t_s: t,
                    position_m: self.at(t).extend(PERSON_Z_M),
                    velocity_mps: DVec3::ZERO,
                }
            })
            .collect();
        AgentTrack {
            agent_id: self.id,
            radius_m,
            history,
        }
    }
}

const PLAYERS: [Player; 2] = [
    Player {
        id: 0,
        x: 5.25,
        side: 1.0,
    },
    Player {
        id: 1,
        x: 9.08,
        side: -1.0,
    },
];

/// The ball at time `t`: from one paddle to the other in half a rally,
/// bouncing once on the far half of the table.
fn ball(t: f64) -> DVec3 {
    let half = RALLY_S / 2.0;
    let leg = (t / half).floor();
    let u = t / half - leg;
    let (a, b) = if leg as i64 % 2 == 0 {
        (PLAYERS[0].at(leg * half), PLAYERS[1].at((leg + 1.0) * half))
    } else {
        (PLAYERS[1].at(leg * half), PLAYERS[0].at((leg + 1.0) * half))
    };
    let from = a + DVec2::new((b.x - a.x).signum() * 0.45, 0.0);
    let to = b - DVec2::new((b.x - a.x).signum() * 0.45, 0.0);
    let p = from.lerp(to, u);
    let bounce = 0.68;
    let z = if u < bounce {
        let v = u / bounce;
        let start = 1.0;
        // A parabola from the paddle down to the table.
        start + (TABLE_TOP_M - start) * v + 0.22 * 4.0 * v * (1.0 - v)
    } else {
        let v = (u - bounce) / (1.0 - bounce);
        TABLE_TOP_M + (1.0 - TABLE_TOP_M) * v + 0.25 * 4.0 * v * (1.0 - v)
    };
    p.extend(z.max(TABLE_TOP_M + 0.02))
}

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

/// A table-tennis player in a ready stance: knees bent, leaning in, the
/// paddle arm swinging through when the ball arrives.
fn draw_player(cv: &mut Canvas, cam: &Camera, player: &Player, t: f64, look: Look) {
    let s = look.height_m / 1.75;
    let foot = player.at(t);
    let fwd = player.facing().extend(0.0);
    let side = DVec3::new(-fwd.y, fwd.x, 0.0);
    let base = foot.extend(0.0);
    let at = |fw: f64, lat: f64, up: f64| base + fwd * fw * s + side * lat * s + DVec3::Z * up * s;
    let hip_c = at(-0.05, 0.0, 0.86);
    let neck = at(0.08, 0.0, 1.38);
    let mut parts: Vec<(DVec3, DVec3, f64, [f32; 3])> = Vec::new();
    for lat in [-0.17, 0.17] {
        let hip = hip_c + side * lat * 0.6 * s;
        let knee = at(0.12, lat * 1.1, 0.47);
        let ankle = at(0.0, lat * 1.25, 0.08);
        parts.push((hip, knee, 0.075, look.trousers));
        parts.push((knee, ankle, 0.06, look.trousers));
        parts.push((ankle, ankle + fwd * 0.16 * s, 0.045, [0.92, 0.92, 0.9]));
    }
    // Swing: the ball reaches this player every RALLY_S, half a period
    // after leaving it.
    let since = (t / RALLY_S + if player.side > 0.0 { 0.0 } else { 0.5 }).fract();
    let swing = (-((since - 0.0).min(1.0 - since) / 0.12).powi(2)).exp();
    let bat = 0.22 * player.side;
    let shoulder = neck + side * bat.signum() * 0.2 * s - DVec3::Z * 0.05 * s;
    let elbow = shoulder
        + (fwd * (0.12 + 0.12 * swing) - DVec3::Z * 0.22) * s
        + side * bat.signum() * 0.08 * s;
    let wrist = elbow + (fwd * (0.18 + 0.12 * swing) + DVec3::Z * 0.05) * s
        - side * bat.signum() * (0.1 + 0.25 * swing) * s;
    parts.push((shoulder, elbow, 0.055, look.shirt));
    parts.push((elbow, wrist, 0.045, look.skin));
    let paddle = wrist + (fwd * 0.08 + DVec3::Z * 0.1) * s;
    let other = neck - side * bat.signum() * 0.2 * s - DVec3::Z * 0.05 * s;
    let other_elbow = other + (fwd * 0.1 - DVec3::Z * 0.24) * s;
    parts.push((other, other_elbow, 0.055, look.shirt));
    parts.push((
        other_elbow,
        other_elbow + (fwd * 0.2 + DVec3::Z * 0.05) * s,
        0.045,
        look.skin,
    ));
    parts.push((hip_c, neck - DVec3::Z * 0.08 * s, 0.17, look.shirt));
    parts.push((
        neck - DVec3::Z * 0.06 * s + side * 0.14 * s,
        neck - DVec3::Z * 0.06 * s - side * 0.14 * s,
        0.08,
        look.shirt,
    ));
    parts.push((neck, neck + DVec3::Z * 0.06 * s, 0.05, look.skin));
    let head = neck + DVec3::Z * 0.17 * s + fwd * 0.03 * s;
    parts.push((head, head, 0.11, look.skin));
    parts.push((
        head + DVec3::Z * 0.03 * s - fwd * 0.03 * s,
        head + DVec3::Z * 0.03 * s - fwd * 0.03 * s,
        0.105,
        look.hair,
    ));
    for (a, b, r, c) in parts {
        cv.capsule(cam, a, b, r * s, c);
    }
    cv.capsule(cam, wrist, paddle, 0.015, [0.35, 0.22, 0.12]);
    cv.capsule(
        cam,
        paddle,
        paddle + DVec3::Z * 0.04,
        0.075,
        [0.8, 0.1, 0.1],
    );
}

// ---------------------------------------------------------------- robot

/// Go2 pose for a back height between crouched and standing (`u` from 0
/// to 1), trotting with phase `phase` when `moving`.
fn go2_triangles(robot: &urdf::Robot, u: f64, phase: f64, moving: bool) -> (Vec<urdf::Tri>, f64) {
    let lerp = |a: f64, b: f64| a + (b - a) * u;
    let thigh = lerp(CROUCH_POSE.0, STAND_POSE.0);
    let calf = lerp(CROUCH_POSE.1, STAND_POSE.1);
    let base_h = lerp(CROUCH_POSE.2, STAND_POSE.2);
    let amp = if moving { 1.0 } else { 0.0 };
    let angle = |joint: &str| -> f64 {
        // Trot: FL with RR, FR with RL.
        let pair = if joint.starts_with("FL") || joint.starts_with("RR") {
            0.0
        } else {
            std::f64::consts::PI
        };
        let ph = phase + pair;
        if joint.ends_with("thigh_joint") {
            thigh + amp * 0.22 * ph.sin()
        } else if joint.ends_with("calf_joint") {
            calf - amp * 0.35 * ph.cos().max(0.0)
        } else {
            0.0
        }
    };
    (robot.triangles(&angle), base_h)
}

#[allow(clippy::too_many_arguments)]
fn draw_go2(
    cv: &mut Canvas,
    cam: &Camera,
    robot: &urdf::Robot,
    at: DVec2,
    heading: DVec2,
    u: f64,
    phase: f64,
    moving: bool,
    tint: Option<([f32; 3], f32)>,
) {
    let (tris, base_h) = go2_triangles(robot, u, phase, moving);
    let yaw = heading.y.atan2(heading.x);
    let pose = DMat4::from_rotation_translation(DQuat::from_rotation_z(yaw), at.extend(base_h));
    let light = DVec3::new(-0.4, -0.3, 0.85).normalize();
    for t in &tris {
        let w = t.p.map(|p| pose.transform_point3(p));
        let n = (w[1] - w[0]).cross(w[2] - w[0]).normalize_or_zero();
        let lam = n.dot(light).abs() as f32;
        let (base, alpha) = tint.map_or((t.colour, 1.0), |(c, a)| (mix(t.colour, c, 0.7), a));
        cv.triangle(
            cam,
            w,
            base.map(|v| (v * (0.4 + 0.75 * lam)).min(1.0)),
            alpha,
            false,
        );
    }
}

// ---------------------------------------------------------------- planning

/// The planning space: x and y in 0.1 m cells, and posture as the third
/// axis, one layer each (crouched at z = 0.05, standing at z = 0.15). A cell
/// is blocked for a posture when the splats put something between the
/// floor (plus a step) and the robot's back plus margin there, after
/// growing obstacles by half its width.
fn posture_map(scene: &SplatScene) -> VoxelGrid {
    let fine = 0.05;
    let nx = (AREA_SIZE.x / fine) as usize;
    let ny = (AREA_SIZE.y / fine) as usize;
    let rule = SplatOccupancy {
        min_opacity: 0.5,
        sigma: 2.0,
        max_axis_m: 0.2,
        min_count: 2,
    };
    let occ = scene
        .occupancy(AREA_ORIGIN.extend(0.0), fine, [nx, ny, 12], rule)
        .expect("occupancy");
    let mx = (AREA_SIZE.x / CELL_M) as usize;
    let my = (AREA_SIZE.y / CELL_M) as usize;
    let mut raw = vec![[false; 2]; mx * my];
    for ix in 0..nx {
        for iy in 0..ny {
            for iz in 0..12 {
                if !occ.is_occupied_cell([ix, iy, iz]) {
                    continue;
                }
                let c = occ.cell_center([ix, iy, iz]);
                let cx = (((c.x - AREA_ORIGIN.x) / CELL_M) as usize).min(mx - 1);
                let cy = (((c.y - AREA_ORIGIN.y) / CELL_M) as usize).min(my - 1);
                let cell = cy * mx + cx;
                for (layer, top) in [CROUCH_TOP_M, STAND_TOP_M].iter().enumerate() {
                    if c.z > STEP_M && c.z < *top {
                        raw[cell][layer] = true;
                    }
                }
            }
        }
    }
    let mut grid = VoxelGrid::new(AREA_ORIGIN.extend(0.0), CELL_M, [mx, my, 2]).expect("grid");
    let r = (HALF_WIDTH_M / CELL_M).ceil() as i64;
    for iy in 0..my as i64 {
        for ix in 0..mx as i64 {
            for layer in [0, 1] {
                let blocked = (-r..=r)
                    .flat_map(|dy| (-r..=r).map(move |dx| (dx, dy)))
                    .any(|(dx, dy)| {
                        let (x, y) = (ix + dx, iy + dy);
                        (dx * dx + dy * dy) as f64 * CELL_M * CELL_M <= HALF_WIDTH_M * HALF_WIDTH_M
                            && x >= 0
                            && y >= 0
                            && x < mx as i64
                            && y < my as i64
                            && raw[y as usize * mx + x as usize][layer]
                    });
                grid.set_occupied_cell([ix as usize, iy as usize, layer], blocked);
            }
        }
    }
    grid
}

struct Step {
    t: f64,
    /// Planner position: x, y, and posture (`CROUCH_Z` or `STAND_Z`).
    at: DVec3,
    plan: Trajectory3,
    planned: bool,
}

struct Run {
    steps: Vec<Step>,
    arrived_s: Option<f64>,
    closest_m: f64,
}

/// 0 crouched .. 1 standing.
fn stand_fraction(z: f64) -> f64 {
    ((z - CROUCH_Z) / (STAND_Z - CROUCH_Z)).clamp(0.0, 1.0)
}

/// Replans every 0.4 s around the players (forecast where they are, as
/// tall as any posture). `planar` keeps the robot standing, as a 2D
/// planner with a fixed footprint height would.
fn run(map: &Arc<VoxelGrid>, planar: bool) -> Run {
    let cv = ConstantVelocityForecaster {
        dt_s: 0.25,
        sigma0_m: 0.05,
        sigma_growth_mps: 0.05,
    };
    let planner = SpaceTimeAstar {
        wait_s: 0.4,
        time_bucket_s: 0.4,
        max_duration_s: 30.0,
        risk_weight: 4.0,
        heuristic_weight: 1.3,
        max_expansions: 800_000,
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
    let mut at = START.extend(STAND_Z);
    let goal = GOAL.extend(STAND_Z);
    let hold = |t: f64, at: DVec3| {
        Trajectory3::new(vec![
            Waypoint3 {
                t_s: t,
                position_m: at,
            },
            Waypoint3 {
                t_s: t + 1.0,
                position_m: at,
            },
        ])
    };
    let mut plan = hold(0.0, at);
    let mut planned = false;
    let (mut steps, mut arrived_s, mut closest_m) = (Vec::new(), None, f64::INFINITY);
    for k in 0..=SIM_STEPS {
        let t = SIM_DT_S * k as f64;
        for p in &PLAYERS {
            closest_m =
                closest_m.min(at.truncate().distance(p.at(t)) - PERSON_RADIUS_M - HALF_LENGTH_M);
        }
        if arrived_s.is_none()
            && at.truncate().distance(GOAL) < 0.2
            && at.z > 0.5 * (CROUCH_Z + STAND_Z)
        {
            arrived_s = Some(t);
        }
        if k % 2 == 0 && arrived_s.is_none() {
            let tracks: Vec<AgentTrack> = PLAYERS
                .iter()
                .map(|p| p.track(t, PERSON_RADIUS_M + HALF_LENGTH_M))
                .collect();
            let mut f = cv.forecast(&tracks, t, 4.0).expect("forecast");
            for a in &mut f.agents {
                a.half_height_m = 5.0;
            }
            let problem = NavProblem {
                map: map.clone(),
                forecast: Arc::new(f),
                start_m: at,
                start_t_s: t,
                goal_m: goal,
                goal_tolerance_m: 0.15,
                robot_radius_m: 0.01,
                limits: KinematicLimits {
                    max_speed_mps: 0.6,
                    max_vertical_speed_mps: if planar {
                        0.0
                    } else {
                        (STAND_Z - CROUCH_Z) / 1.2
                    },
                },
                risk_threshold: 0.05,
            };
            match planner.plan(&problem) {
                Ok(p) => {
                    plan = p;
                    planned = true;
                }
                Err(e) => {
                    if std::env::var_os("SPLAT_DEBUG").is_some() {
                        eprintln!(
                            "{} t={t:.1}: no plan ({e})",
                            if planar { "2D" } else { "3D" }
                        );
                    }
                    plan = hold(t, at);
                    planned = false;
                }
            }
        }
        steps.push(Step {
            t,
            at,
            plan: plan.clone(),
            planned,
        });
        at = plan.position_at(t + SIM_DT_S).unwrap_or(at);
    }
    Run {
        steps,
        arrived_s,
        closest_m,
    }
}

// ---------------------------------------------------------------- frames

fn camera() -> Camera {
    let v = |k: &str, d: [f64; 3]| -> DVec3 {
        std::env::var(k)
            .ok()
            .and_then(|s| {
                let p: Vec<f64> = s.split(',').filter_map(|x| x.parse().ok()).collect();
                (p.len() == 3).then(|| DVec3::new(p[0], p[1], p[2]))
            })
            .unwrap_or(DVec3::from_array(d))
    };
    Camera::look(
        v("SPLAT_EYE", [6.85, -5.45, 0.9]),
        v("SPLAT_AT", [7.15, -2.5, 0.38]),
        64.0,
    )
}

const EGO: [f32; 3] = [0.2, 0.95, 1.0];
const RED: [f32; 3] = [1.0, 0.72, 0.0];
const GREY: [f32; 3] = [0.5, 0.52, 0.58];
const BALL: [f32; 3] = [1.0, 0.97, 0.9];

/// At some point so far, less than 0.2 m closer to the goal than 2.4 s
/// before.
fn stuck(run: &Run, k: usize) -> bool {
    let k = k.min(run.steps.len() - 1);
    let to_goal = |j: usize| run.steps[j].at.truncate().distance(GOAL);
    (12..=k).any(|j| to_goal(j - 12) - to_goal(j) < 0.2)
}

fn heading_of(run: &Run, k: usize) -> DVec2 {
    for j in (1..=k).rev() {
        let d = (run.steps[j].at - run.steps[j - 1].at).truncate();
        if d.length() > 1e-3 {
            return d.normalize();
        }
    }
    (GOAL - START).normalize()
}

fn draw_frame(
    splats: &[Splat],
    robot: &urdf::Robot,
    under: &Run,
    flat: &Run,
    k: usize,
    map: &VoxelGrid,
) -> Vec<u8> {
    let cam = camera();
    let (rgb, depth) = render_splats(splats, &cam);
    let mut cv = Canvas::new(rgb, depth);
    let t = under.steps[k].t;
    let floor = |p: DVec3| p.truncate().extend(0.02);
    // Where standing is blocked and crouching is not: under the table.
    for iy in 0..map.dims()[1] {
        for ix in 0..map.dims()[0] {
            if map.is_occupied_cell([ix, iy, 1]) && !map.is_occupied_cell([ix, iy, 0]) {
                let c = map.cell_center([ix, iy, 1]);
                cv.cube(&cam, c.truncate().extend(0.01), CELL_M, RED, 0.1);
            }
        }
    }
    for (run, c) in [(flat, GREY), (under, EGO)] {
        let kk = k.min(run.steps.len() - 1);
        for w in run.steps[..=kk].windows(2) {
            cv.line(&cam, floor(w[0].at), floor(w[1].at), c, c, 0.5, 2);
        }
        let s = &run.steps[kk];
        if s.planned {
            let end = s.plan.end_t_s();
            let ahead: Vec<DVec3> = (0..=60)
                .map(|j| s.t + 0.1 * f64::from(j))
                .filter(|t| *t <= end + 1e-9)
                .filter_map(|t| s.plan.position_at(t))
                .map(floor)
                .collect();
            for w in ahead.windows(2) {
                cv.line(&cam, w[0], w[1], c, c, 0.95, 3);
            }
        }
    }
    for p in &PLAYERS {
        draw_player(
            &mut cv,
            &cam,
            p,
            t,
            LOOKS[(p.id as usize * 3 + 1) % LOOKS.len()],
        );
    }
    cv.solid_ball(&cam, ball(t), 0.03, BALL);
    for (run, tint) in [(flat, Some((GREY, 0.85))), (under, None)] {
        let kk = k.min(run.steps.len() - 1);
        let s = &run.steps[kk];
        let walked: f64 = run.steps[..=kk]
            .windows(2)
            .map(|w| w[0].at.truncate().distance(w[1].at.truncate()))
            .sum();
        let moving = kk > 0 && s.at.truncate().distance(run.steps[kk - 1].at.truncate()) > 1e-3;
        draw_go2(
            &mut cv,
            &cam,
            robot,
            s.at.truncate(),
            heading_of(run, kk),
            stand_fraction(s.at.z),
            walked / 0.32 * std::f64::consts::TAU,
            moving,
            tint,
        );
    }
    let crouched = under.steps[k.min(under.steps.len() - 1)].at.z < 0.5 * (CROUCH_Z + STAND_Z);
    cv.panel(6, 6, 468, 28);
    cv.text(
        14,
        13,
        &format!(
            "HM3D SCAN  T={t:4.1}S  GO2 {}",
            if crouched { "CROUCHED" } else { "STANDING" }
        ),
        [1.0; 3],
    );
    let legend: [([f32; 3], String); 3] = [
        (
            EGO,
            format!(
                "3D: {}",
                under
                    .arrived_s
                    .filter(|a| *a <= t + 1e-9)
                    .map_or("UNDER THE TABLE".into(), |a| format!("ARRIVED {a:.1} S"))
            ),
        ),
        (
            GREY,
            format!(
                "2D: {}",
                if stuck(flat, k) {
                    "STUCK BY A PLAYER"
                } else {
                    "ROUND THE END"
                }
            ),
        ),
        (RED, "TOO LOW TO STAND".into()),
    ];
    cv.panel(6, H as i64 - 74, 262, 68);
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
        eprintln!("usage: splat_crawl BASEMENT.ply EXAMPLE_ROBOT_DATA OUT.gif");
        std::process::exit(2);
    }
    let scene = SplatScene::from_ply_path(&args[1]).expect("splat ply");
    let root = std::path::Path::new(&args[2]);
    let robot = urdf::Robot::load(&root.join("robots/go2_description/urdf/go2.urdf"), root)
        .expect("go2 urdf");
    let map = Arc::new(posture_map(&scene));
    if std::env::var_os("SPLAT_MAP").is_some() {
        for layer in [1, 0] {
            println!("{}", if layer == 1 { "standing" } else { "crouched" });
            for iy in (0..map.dims()[1]).rev() {
                let row: String = (0..map.dims()[0])
                    .map(|ix| {
                        if map.is_occupied_cell([ix, iy, layer]) {
                            '#'
                        } else {
                            '.'
                        }
                    })
                    .collect();
                println!("{row}");
            }
        }
    }
    if let Ok(path) = std::env::var("SPLAT_STILL") {
        let still_at = std::env::var("SPLAT_ROBOT")
            .ok()
            .and_then(|s| {
                let p: Vec<f64> = s.split(',').filter_map(|x| x.parse().ok()).collect();
                (p.len() == 3).then(|| DVec3::new(p[0], p[1], p[2]))
            })
            .unwrap_or(START.extend(STAND_Z));
        let idle = Run {
            steps: vec![Step {
                t: 0.0,
                at: still_at,
                plan: Trajectory3::new(vec![Waypoint3 {
                    t_s: 0.0,
                    position_m: START.extend(STAND_Z),
                }]),
                planned: false,
            }],
            arrived_s: None,
            closest_m: 0.0,
        };
        let img = draw_frame(&scene.splats, &robot, &idle, &idle, 0, &map);
        let file = std::fs::File::create(&path).expect("png");
        let mut enc = png::Encoder::new(std::io::BufWriter::new(file), W as u32, H as u32);
        enc.set_color(png::ColorType::Rgb);
        enc.write_header()
            .expect("png header")
            .write_image_data(&img)
            .expect("png data");
        return;
    }
    let under = run(&map, false);
    let flat = run(&map, true);
    if std::env::var_os("SPLAT_DEBUG").is_some() {
        for s in flat.steps.iter().step_by(5) {
            eprintln!(
                "2D t={:.1} at ({:.2},{:.2}) planned={}",
                s.t, s.at.x, s.at.y, s.planned
            );
        }
    }
    for (name, r) in [("posture as an axis", &under), ("standing only", &flat)] {
        let crouched = r
            .steps
            .iter()
            .filter(|s| s.at.z < 0.5 * (CROUCH_Z + STAND_Z))
            .count() as f64
            * SIM_DT_S;
        println!(
            "{name}: {}; crouched {crouched:.1} s; closest approach to a player {:.2} m",
            r.arrived_s
                .map_or("did not arrive".into(), |t| format!("arrived at {t:.1} s")),
            r.closest_m
        );
    }
    if std::env::var_os("SPLAT_SIM_ONLY").is_some() {
        return;
    }
    let end = under.arrived_s.unwrap_or(25.0).min(25.0);
    let last = ((end / SIM_DT_S) as usize + 15).min(under.steps.len());
    let images: Vec<Vec<u8>> = (0..last)
        .map(|k| draw_frame(&scene.splats, &robot, &under, &flat, k, &map))
        .collect();
    write_gif(&args[3], &images);
    println!("wrote {}: {} frames", args[3], images.len());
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
                    for (ch, sky) in c.iter_mut().zip([0.12f32, 0.12, 0.13]) {
                        *ch += t * sky;
                    }
                }
            });
        }
    });
    (rgb, depth)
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
    for c in [EGO, RED, GREY, BALL, [0.8, 0.1, 0.1]] {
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
        frame.delay = 10;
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
