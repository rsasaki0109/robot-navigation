//! Upstairs, in time: a Unitree Go2 climbs a real staircase to the next
//! floor, and makes way for a person coming down it. The stairs are under
//! a metre wide: they cannot pass on them.
//!
//! - **Place:** the hall and staircase of scene 00337-CFVBbU9Rsyb, one of
//!   the public HM3D example scenes (Habitat-Matterport 3D, Ramakrishnan et
//!   al., NeurIPS 2021; a Matterport scan of a real home). The textured
//!   mesh is turned into flat Gaussian splats by
//!   `scripts/splat/hm3d_to_splats.py`; the scan is not part of this
//!   repository.
//! - **Ground:** `SplatScene::height_field` at 5 cm over the hall, the
//!   stairs and the upper landing: one surface from the ground floor
//!   (z = 0) to the upper floor (2.9 m), the stairs' 17 cm steps smoothed
//!   into a 31 degree ramp (up to 39 degrees between 5 cm voxels). The ground
//!   floor under the upper landing is left out so that each point has one
//!   floor. Walls and banisters, grown by half the robot's width, are raised
//!   out of reach.
//! - **Robot:** the Go2 URDF and meshes from example-robot-data, planned
//!   with `TerrainSpaceTimeAstar` over (x, y, t) on that ground: a legged
//!   vehicle that climbs and descends 40 degrees and slows on stairs to
//!   about 0.3 m/s (`grade_decay` 1.6 in place of a hiker's 3.5).
//! - **Person:** stands at a door on the upper landing for 4.5 s, then comes
//!   down and walks off along the hall. Forecast along the house's way down
//!   (`RouteForecaster`), as an upright capsule from the steps to 1.8 m.
//!   While they stand, nothing says they will come down, so both robots
//!   start up.
//! - **Forecast (cyan):** once the person moves, the forecast puts them on
//!   the stairs, and the Go2 backs down, waits at the foot, then climbs.
//! - **Snapshot (grey):** the same planner, given only where the person is
//!   now, as a costmap planner is: it stops on the stairs and is walked
//!   into.
//!
//! ```bash
//! python3 scripts/splat/fetch_hm3d.py --example data/hm3d 00337-CFVBbU9Rsyb
//! python3 scripts/splat/hm3d_to_splats.py \
//!     data/hm3d/00337-CFVBbU9Rsyb/CFVBbU9Rsyb.glb data/stairs.ply \
//!     --box -2 5 -5 5 -0.4 3.3 --spacing 0.02
//! python3 scripts/fetch_go2.py data/example-robot-data
//! cargo run --release --example splat_stairs -- data/stairs.ply \
//!     data/example-robot-data splat_stairs.gif
//! ```

use std::sync::Arc;

use glam::{DMat3, DMat4, DQuat, DVec2, DVec3};
use robot_foresight::{AgentTrack, ForecastSet, Forecaster, TimedState};
use robot_navigation::{
    HeightField, RouteForecaster, Splat, SplatOccupancy, SplatScene, TerrainSpaceTimeAstar,
    TerrainVehicle, TimedTerrainPath, TimedTerrainProblem,
};

#[path = "support/urdf.rs"]
mod urdf;

const W: usize = 480;
const H: usize = 270;
const BIAS_M: f64 = 0.03;
const NEAR_CLIP_M: f64 = 1.4;
const SIM_DT_S: f64 = 0.2;
const SIM_STEPS: usize = 200;

/// The ground: the hall, the stairs and the upper landing.
const FIELD_ORIGIN: DVec2 = DVec2::new(0.7, -4.3);
const FIELD_RES_M: f64 = 0.05;
const FIELD_NX: usize = 52;
const FIELD_NY: usize = 164;
/// North of this the ground is the upper floor.
const UPPER_FROM_Y: f64 = 2.15;
/// Half the robot's width plus a margin: walls are grown by this.
const HALF_WIDTH_M: f64 = 0.17;
const ROBOT_RADIUS_M: f64 = 0.35;
const PERSON_RADIUS_M: f64 = 0.25;
const PERSON_HALF_HEIGHT_M: f64 = 0.9;

const START: DVec2 = DVec2::new(1.3, -3.05);
const GOAL: DVec2 = DVec2::new(0.85, 2.75);

/// Go2 joint angles (thigh, calf) and base height, SRDF `standing`.
const STAND_POSE: (f64, f64, f64) = (0.785, -1.44, 0.342);

/// The person's way: a pause at a door on the upper landing, then down the
/// stairs and along the hall. `(t s, x m, y m)`.
const PERSON: &[(f64, f64, f64)] = &[
    (0.0, 3.05, 3.65),
    (4.5, 3.05, 3.65),
    (6.5, 2.3, 3.0),
    (8.0, 1.3, 2.6),
    (8.8, 1.28, 2.2),
    (17.8, 1.28, -2.35),
    (19.2, 2.2, -2.45),
    (24.8, 2.45, 1.4),
    (45.0, 2.45, 1.5),
];

// ---------------------------------------------------------------- people

/// The person at time `t` (eased between keyframes).
fn person_at(t: f64) -> DVec2 {
    let w = PERSON
        .windows(2)
        .find(|w| t <= w[1].0)
        .unwrap_or(&PERSON[PERSON.len() - 2..]);
    let u = ((t - w[0].0) / (w[1].0 - w[0].0)).clamp(0.0, 1.0);
    DVec2::new(w[0].1, w[0].2).lerp(DVec2::new(w[1].1, w[1].2), u)
}

fn person_track(field: &HeightField, now: f64, snapshot: bool) -> AgentTrack {
    let history = (0..8)
        .rev()
        .map(|k| {
            let t = if snapshot {
                now
            } else {
                now - 0.4 * f64::from(k)
            };
            let p = person_at(t.max(0.0));
            TimedState {
                t_s: now - 0.4 * f64::from(k),
                position_m: p.extend(ground(field, p) + PERSON_HALF_HEIGHT_M),
                velocity_mps: DVec3::ZERO,
            }
        })
        .collect();
    AgentTrack {
        agent_id: 0,
        radius_m: PERSON_RADIUS_M,
        history,
    }
}

fn ground(field: &HeightField, p: DVec2) -> f64 {
    field.height_at(p).unwrap_or(0.0)
}

fn as_people(f: &ForecastSet) -> ForecastSet {
    let mut out = f.clone();
    for a in &mut out.agents {
        a.half_height_m = PERSON_HALF_HEIGHT_M;
    }
    out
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
    let fwd = heading.normalize_or(DVec2::Y).extend(0.0);
    let side = DVec3::new(-fwd.y, fwd.x, 0.0);
    let base = foot.extend(base_z);
    let phase = walked_m / (1.3 * s) * std::f64::consts::TAU;
    let amp = (speed_mps / 1.2).clamp(0.0, 1.0);
    let at = |lat: f64, up: f64| base + side * lat * s + DVec3::Z * up * s;
    let bob = 0.02 * amp * (2.0 * phase).cos();
    let hip_c = at(0.0, 0.95 + bob);
    let neck = at(0.0, 1.47 + bob);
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
    for (a, b, r, c) in parts {
        cv.capsule(cam, a, b, r * s, c);
    }
}

// ---------------------------------------------------------------- robot

/// The Go2 standing, trotting with phase `phase` when `moving`, its body
/// pitched with the ground under it.
#[allow(clippy::too_many_arguments)]
fn draw_go2(
    cv: &mut Canvas,
    cam: &Camera,
    robot: &urdf::Robot,
    field: &HeightField,
    at: DVec2,
    heading: DVec2,
    phase: f64,
    moving: bool,
    tint: Option<([f32; 3], f32)>,
) {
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
            STAND_POSE.0 + amp * 0.22 * ph.sin()
        } else if joint.ends_with("calf_joint") {
            STAND_POSE.1 - amp * 0.35 * ph.cos().max(0.0)
        } else {
            0.0
        }
    };
    let tris = robot.triangles(&angle);
    let h = heading.normalize_or(DVec2::Y);
    let (front, back) = (ground(field, at + h * 0.25), ground(field, at - h * 0.25));
    let pitch = (front - back).atan2(0.5);
    let z = 0.5 * (front + back) + STAND_POSE.2 * pitch.cos();
    let pose = DMat4::from_translation(at.extend(z))
        * DMat4::from_quat(DQuat::from_rotation_z(h.y.atan2(h.x)) * DQuat::from_rotation_y(-pitch));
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

// ---------------------------------------------------------------- ground

/// The splats' ground over the hall, the stairs and the upper landing: as
/// it is (for drawing and for the person), and with the walls and banisters
/// grown by half the robot's width and raised out of reach (for planning).
fn walkable_ground(scene: &SplatScene) -> (HeightField, HeightField) {
    let one_floor =
        scene.filtered(|s| s.mean.z < 3.25 && (s.mean.y <= UPPER_FROM_Y || s.mean.z > 2.0));
    let rule = SplatOccupancy {
        min_opacity: 0.5,
        sigma: 2.0,
        max_axis_m: 0.2,
        min_count: 2,
    };
    let raw = one_floor
        .height_field(
            FIELD_ORIGIN,
            FIELD_RES_M,
            FIELD_NX,
            FIELD_NY,
            -0.3,
            3.25,
            rule,
        )
        .expect("height field");
    let (nx, ny) = raw.dims();
    // A wall: a node standing more than 0.25 m above a neighbour (a stair
    // riser, smoothed, is a few centimetres per node).
    let mut wall = vec![false; nx * ny];
    for iy in 0..ny {
        for ix in 0..nx {
            let h = raw.node_height(ix, iy);
            wall[iy * nx + ix] = [(1i64, 0i64), (-1, 0), (0, 1), (0, -1)]
                .iter()
                .any(|(dx, dy)| {
                    let (x, y) = (ix as i64 + dx, iy as i64 + dy);
                    x >= 0
                        && y >= 0
                        && x < nx as i64
                        && y < ny as i64
                        && h - raw.node_height(x as usize, y as usize) > 0.25
                });
        }
    }
    let r = (HALF_WIDTH_M / FIELD_RES_M).ceil() as i64;
    let near_wall = |ix: usize, iy: usize| {
        (-r..=r).any(|dy| {
            (-r..=r).any(|dx| {
                let (x, y) = (ix as i64 + dx, iy as i64 + dy);
                (dx * dx + dy * dy) as f64 * FIELD_RES_M * FIELD_RES_M
                    <= HALF_WIDTH_M * HALF_WIDTH_M
                    && x >= 0
                    && y >= 0
                    && x < nx as i64
                    && y < ny as i64
                    && wall[y as usize * nx + x as usize]
            })
        })
    };
    let heights: Vec<f64> = (0..ny)
        .flat_map(|iy| (0..nx).map(move |ix| (ix, iy)))
        .map(|(ix, iy)| {
            let h = raw.node_height(ix, iy);
            if near_wall(ix, iy) {
                h + 3.0
            } else {
                h
            }
        })
        .collect();
    let walls_raised =
        HeightField::new(FIELD_ORIGIN, FIELD_RES_M, nx, ny, heights).expect("ground");
    (raw, walls_raised)
}

// ---------------------------------------------------------------- planning

struct Step {
    t: f64,
    at: DVec2,
    plan: Option<TimedTerrainPath>,
}

struct Run {
    steps: Vec<Step>,
    arrived_s: Option<f64>,
    closest_m: f64,
    /// First time the robot and the person overlapped.
    hit_s: Option<f64>,
}

fn path_at(p: &TimedTerrainPath, t: f64) -> Option<DVec3> {
    let (first, last) = (*p.times_s.first()?, *p.times_s.last()?);
    if t <= first {
        return p.points.first().copied();
    }
    if t >= last {
        return p.points.last().copied();
    }
    let i = p.times_s.windows(2).position(|w| t <= w[1])?;
    let u = (t - p.times_s[i]) / (p.times_s[i + 1] - p.times_s[i]).max(1e-9);
    Some(p.points[i].lerp(p.points[i + 1], u))
}

/// Horizontal gap between the robot and the person (after both radii)
/// when they are on the same stretch of ground, else infinity.
fn gap(field: &HeightField, robot: DVec2, t: f64) -> f64 {
    let p = person_at(t);
    if (ground(field, robot) - ground(field, p)).abs() > 1.0 {
        return f64::INFINITY;
    }
    robot.distance(p) - ROBOT_RADIUS_M - PERSON_RADIUS_M
}

fn vehicle() -> TerrainVehicle {
    TerrainVehicle {
        max_climb_rad: 40f64.to_radians(),
        max_descent_rad: 40f64.to_radians(),
        max_roll_rad: 25f64.to_radians(),
        flat_speed_mps: 0.8,
        // Stairs at 31 degrees at about 0.3 m/s, not a hiker's 0.1.
        grade_decay: 1.6,
        ..TerrainVehicle::legged()
    }
}

/// Replans every 0.4 s. With `snapshot` the person is forecast standing
/// where they are now.
fn run(
    field: &Arc<HeightField>,
    surface: &HeightField,
    forecaster: &RouteForecaster,
    snapshot: bool,
) -> Run {
    let planner = TerrainSpaceTimeAstar {
        wait_s: 0.4,
        time_bucket_s: 0.4,
        heuristic_weight: 1.3,
        max_expansions: 3_000_000,
        ..TerrainSpaceTimeAstar::default()
    };
    let mut at = START;
    let mut plan: Option<TimedTerrainPath> = None;
    let (mut steps, mut arrived_s, mut closest_m, mut hit_s) =
        (Vec::new(), None, f64::INFINITY, None);
    for k in 0..=SIM_STEPS {
        let t = SIM_DT_S * k as f64;
        let g = gap(surface, at, t);
        closest_m = closest_m.min(g);
        if g < 0.0 && hit_s.is_none() {
            hit_s = Some(t);
        }
        if arrived_s.is_none() && at.distance(GOAL) < 0.15 {
            arrived_s = Some(t);
        }
        if k % 2 == 0 && arrived_s.is_none() {
            let track = person_track(surface, t, snapshot);
            let f = forecaster.forecast(&[track], t, 24.0).expect("forecast");
            let problem = TimedTerrainProblem {
                field: field.clone(),
                forecast: Arc::new(as_people(&f)),
                start_m: at,
                start_t_s: t,
                goal_m: GOAL,
                vehicle: vehicle(),
                robot_radius_m: ROBOT_RADIUS_M,
                risk_threshold: 0.05,
                max_duration_s: 40.0,
            };
            plan = match planner.plan(&problem) {
                Ok(p) => Some(p),
                Err(e) => {
                    if std::env::var_os("SPLAT_DEBUG").is_some() {
                        eprintln!(
                            "{} t={t:.1}: no plan ({e})",
                            if snapshot { "snapshot" } else { "forecast" }
                        );
                    }
                    None
                }
            };
        }
        steps.push(Step {
            t,
            at,
            plan: plan.clone(),
        });
        if let Some(p) = plan.as_ref().and_then(|p| path_at(p, t + SIM_DT_S)) {
            at = p.truncate();
        }
    }
    Run {
        steps,
        arrived_s,
        closest_m,
        hit_s,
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
        v("SPLAT_EYE", [1.3, 3.8, 4.8]),
        v("SPLAT_AT", [1.3, -1.6, 0.6]),
        62.0,
    )
}

const EGO: [f32; 3] = [0.2, 0.95, 1.0];
const GREY: [f32; 3] = [0.5, 0.52, 0.58];
const RED: [f32; 3] = [1.0, 0.15, 0.2];

fn heading_of(run: &Run, k: usize) -> DVec2 {
    for j in (1..=k).rev() {
        let d = run.steps[j].at - run.steps[j - 1].at;
        if d.length() > 1e-3 {
            return d.normalize();
        }
    }
    DVec2::Y
}

fn draw_frame(
    splats: &[Splat],
    robot: &urdf::Robot,
    field: &HeightField,
    ego: &Run,
    snap: &Run,
    k: usize,
) -> Vec<u8> {
    let cam = camera();
    let (rgb, depth) = render_splats(splats, &cam);
    let mut cv = Canvas::new(rgb, depth);
    let t = ego.steps[k].t;
    let lift = |p: DVec2| p.extend(ground(field, p) + 0.03);
    for (run, c) in [(snap, GREY), (ego, EGO)] {
        let kk = k.min(run.steps.len() - 1);
        for w in run.steps[..=kk].windows(2) {
            cv.line(&cam, lift(w[0].at), lift(w[1].at), c, c, 0.5, 2);
        }
        let s = &run.steps[kk];
        if let Some(plan) = &s.plan {
            let ahead: Vec<DVec3> = (0..=120)
                .map(|j| s.t + 0.1 * f64::from(j))
                .filter_map(|t| path_at(plan, t))
                .map(|p| lift(p.truncate()))
                .collect();
            for w in ahead.windows(2) {
                cv.line(&cam, w[0], w[1], c, c, 0.95, 3);
            }
        }
    }
    let p = person_at(t);
    let v = (person_at(t + 0.2) - person_at(t - 0.2)) / 0.4;
    let walked: f64 = (0..(t / 0.1) as usize)
        .map(|j| person_at(0.1 * j as f64).distance(person_at(0.1 * (j + 1) as f64)))
        .sum();
    draw_person(
        &mut cv,
        &cam,
        p,
        if v.length() > 1e-3 { v } else { DVec2::NEG_Y },
        walked,
        v.length(),
        LOOKS[3],
        ground(field, p),
    );
    for (run, tint) in [(snap, Some((GREY, 0.85))), (ego, None)] {
        let kk = k.min(run.steps.len() - 1);
        let s = &run.steps[kk];
        let walked: f64 = run.steps[..=kk]
            .windows(2)
            .map(|w| w[0].at.distance(w[1].at))
            .sum();
        let moving = kk > 0 && s.at.distance(run.steps[kk - 1].at) > 1e-3;
        let hit = run.hit_s.is_some_and(|h| h <= t + 1e-9);
        draw_go2(
            &mut cv,
            &cam,
            robot,
            field,
            s.at,
            heading_of(run, kk),
            walked / 0.32 * std::f64::consts::TAU,
            moving,
            if hit && tint.is_some() {
                Some((RED, 0.85))
            } else {
                tint
            },
        );
    }
    let z = ground(field, ego.steps[k.min(ego.steps.len() - 1)].at);
    cv.panel(6, 6, 468, 28);
    cv.text(
        14,
        13,
        &format!("HM3D SCAN  T={t:4.1}S  GO2 AT +{z:.1} M"),
        [1.0; 3],
    );
    let kk = k.min(ego.steps.len() - 1);
    let dz = z - ground(field, ego.steps[kk.saturating_sub(2)].at);
    let moved = ego.steps[kk]
        .at
        .distance(ego.steps[kk.saturating_sub(2)].at);
    let climbed = ego.steps[..=kk].iter().any(|s| ground(field, s.at) > 0.25);
    let ego_label = match ego.arrived_s.filter(|a| *a <= t + 1e-9) {
        Some(a) => format!("FORECAST: UP IN {a:.1} S"),
        None if dz > 0.02 => "FORECAST: CLIMBING".into(),
        None if dz < -0.02 || (climbed && moved >= 0.02) => "FORECAST: MAKES WAY".into(),
        None if moved < 0.02 => "FORECAST: WAITS".into(),
        None => "FORECAST: TO THE STAIRS".into(),
    };
    let snap_label = match snap.hit_s.filter(|h| *h <= t + 1e-9) {
        Some(h) => format!("SNAPSHOT: HIT AT {h:.1} S"),
        None => "SNAPSHOT: GOES NOW".into(),
    };
    let legend = [(EGO, ego_label), (GREY, snap_label)];
    cv.panel(6, H as i64 - 53, 330, 47);
    for (i, (c, label)) in legend.iter().enumerate() {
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
        eprintln!("usage: splat_stairs STAIRS.ply EXAMPLE_ROBOT_DATA OUT.gif");
        std::process::exit(2);
    }
    let scene = SplatScene::from_ply_path(&args[1]).expect("splat ply");
    let root = std::path::Path::new(&args[2]);
    let robot = urdf::Robot::load(&root.join("robots/go2_description/urdf/go2.urdf"), root)
        .expect("go2 urdf");
    let (surface, field) = walkable_ground(&scene);
    let field = Arc::new(field);
    if std::env::var_os("SPLAT_MAP").is_some() {
        let (nx, ny) = field.dims();
        for iy in (0..ny).rev().step_by(2) {
            let row: String = (0..nx)
                .map(|ix| {
                    let h = field.node_height(ix, iy);
                    if h > 3.5 {
                        '#'
                    } else {
                        char::from_digit((h * 3.0).round().clamp(0.0, 9.0) as u32, 10)
                            .unwrap_or('?')
                    }
                })
                .collect();
            println!("{:6.2} {row}", FIELD_ORIGIN.y + iy as f64 * FIELD_RES_M);
        }
    }
    // The way down, at chest height.
    let route: Vec<DVec3> = (0..=260)
        .map(|j| person_at(0.1 * f64::from(j)))
        .map(|p| p.extend(ground(&surface, p) + PERSON_HALF_HEIGHT_M))
        .collect();
    let forecaster = RouteForecaster {
        sigma_growth_mps: 0.02,
        ..RouteForecaster::new(vec![route])
    };
    let ego = run(&field, &surface, &forecaster, false);
    let snap = run(&field, &surface, &forecaster, true);
    for (name, r) in [("forecast", &ego), ("snapshot", &snap)] {
        let top = r
            .steps
            .iter()
            .map(|s| ground(&surface, s.at))
            .fold(0.0, f64::max);
        println!(
            "{name}: {}; {}; closest approach to the person {:.2} m; highest {top:.2} m",
            r.arrived_s
                .map_or("did not arrive".into(), |t| format!("arrived at {t:.1} s")),
            r.hit_s
                .map_or("no contact".into(), |t| format!("contact at {t:.1} s")),
            r.closest_m
        );
    }
    if std::env::var_os("SPLAT_SIM_ONLY").is_some() {
        return;
    }
    if let Ok(list) = std::env::var("SPLAT_FRAMES") {
        for k in list.split(',').filter_map(|x| x.parse::<usize>().ok()) {
            let img = draw_frame(&scene.splats, &robot, &surface, &ego, &snap, k);
            let file = std::fs::File::create(format!("{}.{k}.png", args[3])).expect("png");
            let mut enc = png::Encoder::new(std::io::BufWriter::new(file), W as u32, H as u32);
            enc.set_color(png::ColorType::Rgb);
            enc.write_header()
                .expect("png header")
                .write_image_data(&img)
                .expect("png data");
        }
        return;
    }
    let end = ego.arrived_s.unwrap_or(30.0).min(38.0);
    let last = ((end / SIM_DT_S) as usize + 8).min(ego.steps.len());
    let images: Vec<Vec<u8>> = (0..last)
        .step_by(3)
        .map(|k| draw_frame(&scene.splats, &robot, &surface, &ego, &snap, k))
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
    for c in [EGO, RED, GREY] {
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
        frame.delay = 25;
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
