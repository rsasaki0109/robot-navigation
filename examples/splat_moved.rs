//! Static, quasi-static, dynamic: a Unitree Go2 crosses a real basement
//! with a map made three days ago. The map has a stool standing in the
//! passage by the bar. Since then it has been put back at the bar.
//!
//! - **Place:** the basement games room of HM3D scene 00808-y9hTuugGdiq
//!   (Habitat-Matterport 3D, Ramakrishnan et al., NeurIPS 2021), turned into
//!   flat Gaussian splats by `scripts/splat/hm3d_to_splats.py`, and split by
//!   the scan's semantic annotations (`scripts/splat/hm3d_semantics.py`):
//!   - **static**: the building and its fixtures (walls, floor, bar
//!     counter, the table-tennis table);
//!   - **quasi-static**: 11 objects that stay where they are put (stools,
//!     chairs, sofas, a bin, tables), each a box in a `WorldModel`;
//!   - **dynamic**: a person crossing the room, forecast.
//! - **The map:** made three days before the run. Every object was seen
//!   then; one stool was standing in the passage between the bar and the
//!   table. Belief that an object is still where it was seen fades towards
//!   an even prior with a one-day half-life, so after three days it is a
//!   0.56, not a wall. The scan itself is the world now: the stool is back
//!   at the bar.
//! - **Robot:** the Go2 URDF, with a depth camera that sees objects in
//!   line of sight within 3 m. `SpaceTimeAstar` over (x, y, t), replanned
//!   every 0.4 s around the person.
//! - **With the three layers (cyan):** at each replan, `look_or_detour`
//!   weighs going to look at a doubtful object blocking the short way
//!   against going round now. It goes to look, sees the passage clear,
//!   and goes through.
//! - **Static map (grey):** the same planner on a map that believes every
//!   object where it was seen, as a static costmap layer does: it goes
//!   round the far end of the table.
//!
//! ```bash
//! python3 scripts/splat/fetch_hm3d.py data/hm3d 00808-y9hTuugGdiq
//! python3 scripts/splat/fetch_hm3d.py --semantics data/hm3d 00808-y9hTuugGdiq
//! python3 scripts/splat/hm3d_to_splats.py \
//!     data/hm3d/00808-y9hTuugGdiq/y9hTuugGdiq.glb data/basement.ply \
//!     --box 3.5 10.3 -6.0 1.3 -2.85 -0.6 --lift 2.79 --spacing 0.02
//! python3 scripts/splat/hm3d_semantics.py \
//!     data/hm3d/00808-y9hTuugGdiq/y9hTuugGdiq.semantic.glb \
//!     data/hm3d/00808-y9hTuugGdiq/y9hTuugGdiq.semantic.txt data/basement.ply \
//!     data/basement_static.ply data/basement_objects.ply \
//!     data/basement_objects.json --lift 2.79
//! python3 scripts/fetch_go2.py data/example-robot-data
//! cargo run --release --example splat_moved -- data/basement_static.ply \
//!     data/basement_objects.ply data/basement_objects.json \
//!     data/example-robot-data splat_moved.gif
//! ```

use std::sync::Arc;

use glam::{DMat3, DMat4, DQuat, DVec2, DVec3};
use robot_foresight::{AgentTrack, ConstantVelocityForecaster, Forecaster, TimedState};
use robot_navigation::{
    look_or_detour, KinematicLimits, NavProblem, QuasiStaticObject, SpaceTimeAstar, Splat,
    SplatOccupancy, SplatScene, Trajectory3, VoxelGrid, WorldModel,
};

#[path = "support/urdf.rs"]
mod urdf;

const W: usize = 480;
const H: usize = 270;
const BIAS_M: f64 = 0.02;
const NEAR_CLIP_M: f64 = 0.8;
const SIM_DT_S: f64 = 0.2;
const SIM_STEPS: usize = 150;

/// The basement (floor at z = 0), 0.1 m cells, 1 m tall for sight lines.
const ORIGIN: DVec2 = DVec2::new(3.6, -5.7);
const CELL_M: f64 = 0.1;
const NX: usize = 66;
const NY: usize = 72;
const NZ: usize = 10;
/// The Go2 standing, with a 5 cm margin; lower things are stepped over.
const STEP_M: f64 = 0.08;
const STAND_TOP_M: f64 = 0.48;
const HALF_WIDTH_M: f64 = 0.2;
const ROBOT_RADIUS_M: f64 = 0.35;
const CAMERA_Z_M: f64 = 0.35;
const SIGHT_M: f64 = 3.0;
const SPEED_MPS: f64 = 0.6;
const PERSON_RADIUS_M: f64 = 0.3;

const START: DVec2 = DVec2::new(5.9, 0.1);
const GOAL: DVec2 = DVec2::new(5.5, -4.25);

/// The map's age, and how fast belief in a quasi-static object fades.
const MAP_AGE_S: f64 = 3.0 * 86_400.0;
const HALF_LIFE_S: f64 = 86_400.0;
/// The stool the map has in the passage (scan object 609), and where.
const MOVED_ID: u64 = 609;
const MOVED_MIN: DVec3 = DVec3::new(5.45, -3.75, 0.0);
const MOVED_MAX: DVec3 = DVec3::new(5.88, -3.32, 0.82);

/// A person coming up the far end of the table and crossing the room to
/// the bar.
/// `(t s, x m, y m)`.
const PERSON: &[(f64, f64, f64)] = &[
    (-3.0, 9.0, -3.7),
    (0.0, 9.0, -1.95),
    (6.5, 4.95, -1.75),
    (40.0, 4.95, -1.75),
];

fn person_at(t: f64) -> DVec2 {
    let w = PERSON
        .windows(2)
        .find(|w| t <= w[1].0)
        .unwrap_or(&PERSON[PERSON.len() - 2..]);
    let u = ((t - w[0].0) / (w[1].0 - w[0].0)).clamp(0.0, 1.0);
    DVec2::new(w[0].1, w[0].2).lerp(DVec2::new(w[1].1, w[1].2), u)
}

fn person_track(now: f64) -> AgentTrack {
    AgentTrack {
        agent_id: 0,
        radius_m: PERSON_RADIUS_M + ROBOT_RADIUS_M,
        history: (0..8)
            .rev()
            .map(|k| {
                let t = now - 0.4 * f64::from(k);
                TimedState {
                    t_s: t,
                    position_m: person_at(t).extend(0.05),
                    velocity_mps: DVec3::ZERO,
                }
            })
            .collect(),
    }
}

// ---------------------------------------------------------------- objects

#[derive(serde::Deserialize)]
struct ObjectFile {
    objects: Vec<ObjectEntry>,
}

#[derive(serde::Deserialize)]
struct ObjectEntry {
    id: u64,
    category: String,
    splats: [usize; 2],
    min: [f64; 3],
    max: [f64; 3],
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

/// Go2 joint angles (thigh, calf) and base height, SRDF `standing`.
const STAND_POSE: (f64, f64, f64) = (0.785, -1.44, 0.342);

/// The Go2 standing on the floor, trotting with phase `phase` when `moving`.
#[allow(clippy::too_many_arguments)]
fn draw_go2(
    cv: &mut Canvas,
    cam: &Camera,
    robot: &urdf::Robot,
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
    let h = heading.normalize_or(DVec2::NEG_Y);
    let pose = DMat4::from_rotation_translation(
        DQuat::from_rotation_z(h.y.atan2(h.x)),
        at.extend(STAND_POSE.2),
    );
    let light = DVec3::new(-0.4, -0.3, 0.85).normalize();
    for t in &robot.triangles(&angle) {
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

// ---------------------------------------------------------------- world

/// The robot's world model: the static splats as a 1 m tall grid, and the
/// quasi-static objects as last seen, three days ago (with the stool in
/// the passage).
fn world_model(static_scene: &SplatScene, objects: &ObjectFile) -> WorldModel {
    let rule = SplatOccupancy {
        min_opacity: 0.5,
        sigma: 2.0,
        max_axis_m: 0.2,
        min_count: 2,
    };
    let static_map = static_scene
        .occupancy(ORIGIN.extend(0.0), CELL_M, [NX, NY, NZ], rule)
        .expect("static occupancy");
    let objects = objects
        .objects
        .iter()
        .map(|o| {
            let (min_m, max_m) = if o.id == MOVED_ID {
                (MOVED_MIN, MOVED_MAX)
            } else {
                // Objects stand on the floor.
                (
                    DVec3::new(o.min[0], o.min[1], 0.0),
                    DVec3::from_array(o.max),
                )
            };
            QuasiStaticObject {
                id: o.id,
                label: o.category.clone(),
                min_m,
                max_m,
                seen_s: -MAP_AGE_S,
                seen_present: true,
                prior_present: 0.5,
                half_life_s: HALF_LIFE_S,
            }
        })
        .collect();
    WorldModel {
        static_map,
        objects,
        agents: robot_foresight::ForecastSet::empty(0.0),
    }
}

/// Is the object really where the map has it? All are, but the stool.
fn truth(o: &QuasiStaticObject) -> bool {
    o.id != MOVED_ID
}

/// The plane the Go2 plans in: a cell is blocked when anything between a
/// step and its height (plus margin) is in it, grown by half its width.
fn planning_map(map3d: &VoxelGrid) -> VoxelGrid {
    let mut flat = VoxelGrid::new(ORIGIN.extend(0.0), CELL_M, [NX, NY, 1]).expect("grid");
    for iy in 0..NY {
        for ix in 0..NX {
            let blocked = (0..NZ).any(|iz| {
                let z = map3d.cell_center([ix, iy, iz]).z;
                z > STEP_M && z < STAND_TOP_M && map3d.is_occupied_cell([ix, iy, iz])
            });
            flat.set_occupied_cell([ix, iy, 0], blocked);
        }
    }
    flat.inflated(HALF_WIDTH_M)
}

// ---------------------------------------------------------------- planning

#[derive(Clone)]
struct Step {
    t: f64,
    at: DVec2,
    plan: Option<Trajectory3>,
    /// Belief that the stool is in the passage (the run's own world).
    stool_p: f64,
    /// The look-or-detour decision, if one was taken at this replan.
    decision: Option<(bool, f64, f64)>,
}

struct Run {
    steps: Vec<Step>,
    arrived_s: Option<f64>,
    closest_m: f64,
}

fn plan_on(map: VoxelGrid, from: DVec2, t: f64, now: f64) -> Option<Trajectory3> {
    let cv = ConstantVelocityForecaster {
        dt_s: 0.25,
        sigma0_m: 0.05,
        sigma_growth_mps: 0.05,
    };
    let f = cv.forecast(&[person_track(now)], now, 6.0).ok()?;
    let planner = SpaceTimeAstar {
        wait_s: 0.4,
        time_bucket_s: 0.4,
        max_duration_s: 40.0,
        risk_weight: 4.0,
        heuristic_weight: 1.2,
        max_expansions: 3_000_000,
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
    planner
        .plan(&NavProblem {
            map: Arc::new(map),
            forecast: Arc::new(f),
            start_m: from.extend(0.05),
            start_t_s: t,
            goal_m: GOAL.extend(0.05),
            goal_tolerance_m: 0.15,
            robot_radius_m: 0.01,
            limits: KinematicLimits {
                max_speed_mps: SPEED_MPS,
                max_vertical_speed_mps: 0.0,
            },
            risk_threshold: 0.05,
        })
        .map_err(|e| {
            if std::env::var_os("SPLAT_DEBUG").is_some() {
                eprintln!("  plan from {from:?} at {t:.1}: {e}");
            }
        })
        .ok()
}

/// With `three_layers`, doubtful objects are weighed with `look_or_detour`
/// and looked at; without, every object is believed where it was seen, for
/// ever, as a static map layer is.
fn run(world0: &WorldModel, three_layers: bool) -> Run {
    let mut world = world0.clone();
    let mut at = START;
    let mut plan: Option<Trajectory3> = None;
    let (mut steps, mut arrived_s, mut closest_m) = (Vec::new(), None, f64::INFINITY);
    let stool = |w: &WorldModel, t: f64| {
        w.objects
            .iter()
            .find(|o| o.id == MOVED_ID)
            .map_or(0.0, |o| o.presence(t))
    };
    for k in 0..=SIM_STEPS {
        let t = SIM_DT_S * k as f64;
        closest_m = closest_m.min(at.distance(person_at(t)) - PERSON_RADIUS_M - ROBOT_RADIUS_M);
        if three_layers {
            world.observe(at.extend(CAMERA_Z_M), SIGHT_M, t, truth);
        }
        if arrived_s.is_none() && at.distance(GOAL) < 0.15 {
            arrived_s = Some(t);
        }
        let mut decision = None;
        if k % 2 == 0 && arrived_s.is_none() {
            if three_layers {
                let pess = plan_on(
                    planning_map(&world.occupancy(|o| o.presence(t) > 0.05)),
                    at,
                    t,
                    t,
                );
                let opt_map = planning_map(&world.occupancy(|o| o.presence(t) > 0.95));
                let opt = plan_on(opt_map, at, t, t);
                plan = match (pess, opt) {
                    (Some(p), Some(o)) if o.end_t_s() + 0.5 < p.end_t_s() => {
                        // Doubtful objects the short way passes, and the first
                        // point on it from which all of them are in sight.
                        let doubted: Vec<&QuasiStaticObject> = world
                            .objects
                            .iter()
                            .filter(|ob| {
                                let pr = ob.presence(t);
                                pr > 0.05 && pr < 0.95
                            })
                            .filter(|ob| {
                                (0..=200).any(|j| {
                                    o.position_at(t + 0.2 * f64::from(j)).is_some_and(|q| {
                                        let m = HALF_WIDTH_M + 0.05;
                                        q.x > ob.min_m.x - m
                                            && q.x < ob.max_m.x + m
                                            && q.y > ob.min_m.y - m
                                            && q.y < ob.max_m.y + m
                                    })
                                })
                            })
                            .collect();
                        let view = (0..=200).map(|j| t + 0.2 * f64::from(j)).find(|tv| {
                            o.position_at(*tv).is_some_and(|q| {
                                doubted.iter().all(|ob| {
                                    world.line_of_sight(
                                        q.truncate().extend(CAMERA_Z_M),
                                        ob.centre_m(),
                                        SIGHT_M,
                                    )
                                })
                            })
                        });
                        match view {
                            Some(tv) if !doubted.is_empty() => {
                                let vp = o.position_at(tv).expect("view point").truncate();
                                let round_from_view = plan_on(
                                    planning_map(&world.occupancy(|ob| ob.presence(t) > 0.05)),
                                    vp,
                                    tv,
                                    t,
                                )
                                .map_or(f64::INFINITY, |r| r.end_t_s() - tv);
                                let presence =
                                    doubted.iter().map(|ob| ob.presence(t)).fold(0.0, f64::max);
                                let d = look_or_detour(
                                    presence,
                                    tv - t,
                                    o.end_t_s() - tv,
                                    round_from_view,
                                    p.end_t_s() - t,
                                );
                                decision = Some((d.look, d.look_s, d.detour_s));
                                Some(if d.look { o } else { p })
                            }
                            _ => Some(o),
                        }
                    }
                    (Some(p), _) => Some(p),
                    (None, o) => {
                        if std::env::var_os("SPLAT_DEBUG").is_some() {
                            eprintln!("t={t:.1}: no plan believing doubtful objects");
                        }
                        o
                    }
                };
            } else {
                plan = plan_on(planning_map(&world.occupancy(|_| true)), at, t, t);
            }
        }
        steps.push(Step {
            t,
            at,
            plan: plan.clone(),
            stool_p: stool(&world, t),
            decision,
        });
        if let Some(p) = plan.as_ref().and_then(|p| p.position_at(t + SIM_DT_S)) {
            at = p.truncate();
        }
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
        v("SPLAT_EYE", [9.3, -5.4, 2.9]),
        v("SPLAT_AT", [6.2, -2.4, 0.0]),
        66.0,
    )
}

const EGO: [f32; 3] = [0.2, 0.95, 1.0];
const GREY: [f32; 3] = [0.5, 0.52, 0.58];
const ORANGE: [f32; 3] = [1.0, 0.55, 0.05];

fn heading_of(run: &Run, k: usize) -> DVec2 {
    for j in (1..=k).rev() {
        let d = run.steps[j].at - run.steps[j - 1].at;
        if d.length() > 1e-3 {
            return d.normalize();
        }
    }
    DVec2::NEG_Y
}

fn draw_box(cv: &mut Canvas, cam: &Camera, min: DVec3, max: DVec3, c: [f32; 3], alpha: f32) {
    let corner = |i: usize| {
        DVec3::new(
            if i & 1 == 0 { min.x } else { max.x },
            if i & 2 == 0 { min.y } else { max.y },
            if i & 4 == 0 { min.z } else { max.z },
        )
    };
    for (a, b) in [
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
        cv.line(cam, corner(a), corner(b), c, c, alpha, 2);
    }
}

fn draw_frame(
    splats: &[Splat],
    robot: &urdf::Robot,
    world: &WorldModel,
    ego: &Run,
    flat: &Run,
    k: usize,
) -> Vec<u8> {
    let cam = camera();
    let (rgb, depth) = render_splats(splats, &cam);
    let mut cv = Canvas::new(rgb, depth);
    let t = ego.steps[k].t;
    let kk = k.min(ego.steps.len() - 1);
    let stool_p = ego.steps[kk].stool_p;
    // Quasi-static objects as the map has them; the stool in the passage
    // as the three-layer world now believes it.
    for o in &world.objects {
        if o.id == MOVED_ID {
            let a = (0.25 + 0.75 * stool_p) as f32;
            let c = if stool_p < 0.1 { GREY } else { ORANGE };
            draw_box(&mut cv, &cam, o.min_m, o.max_m, c, a);
            if let Some((x, y, _)) = cam.project(o.centre_m() + DVec3::Z * 0.55) {
                let label = if stool_p < 0.1 {
                    "GONE".to_string()
                } else {
                    format!("P={stool_p:.2}")
                };
                cv.text(x as i64 - 6 * label.len() as i64, y as i64 - 7, &label, c);
            }
        } else {
            draw_box(&mut cv, &cam, o.min_m, o.max_m, ORANGE, 0.35);
        }
    }
    let lift = |p: DVec2| p.extend(0.03);
    for (run, c) in [(flat, GREY), (ego, EGO)] {
        let kk = k.min(run.steps.len() - 1);
        for w in run.steps[..=kk].windows(2) {
            cv.line(&cam, lift(w[0].at), lift(w[1].at), c, c, 0.5, 2);
        }
        let s = &run.steps[kk];
        if let Some(plan) = &s.plan {
            let ahead: Vec<DVec3> = (0..=150)
                .map(|j| s.t + 0.1 * f64::from(j))
                .filter(|tt| *tt <= plan.end_t_s() + 1e-9)
                .filter_map(|tt| plan.position_at(tt))
                .map(|p| lift(p.truncate()))
                .collect();
            for w in ahead.windows(2) {
                cv.line(&cam, w[0], w[1], c, c, 0.95, 3);
            }
        }
    }
    let p = person_at(t);
    let v = (person_at(t + 0.2) - person_at((t - 0.2).max(0.0))) / 0.4;
    let walked: f64 = (0..(t / 0.1) as usize)
        .map(|j| person_at(0.1 * j as f64).distance(person_at(0.1 * (j + 1) as f64)))
        .sum();
    draw_person(
        &mut cv,
        &cam,
        p,
        if v.length() > 1e-3 { v } else { DVec2::NEG_X },
        walked,
        v.length(),
        LOOKS[4],
        0.0,
    );
    for (run, tint) in [(flat, Some((GREY, 0.85))), (ego, None)] {
        let kk = k.min(run.steps.len() - 1);
        let s = &run.steps[kk];
        let walked: f64 = run.steps[..=kk]
            .windows(2)
            .map(|w| w[0].at.distance(w[1].at))
            .sum();
        let moving = kk > 0 && s.at.distance(run.steps[kk - 1].at) > 1e-3;
        draw_go2(
            &mut cv,
            &cam,
            robot,
            s.at,
            heading_of(run, kk),
            walked / 0.32 * std::f64::consts::TAU,
            moving,
            tint,
        );
    }
    cv.panel(6, 6, 468, 28);
    cv.text(14, 13, &format!("MAP 3 DAYS OLD  T={t:4.1}S"), [1.0; 3]);
    let arrived = |r: &Run| r.arrived_s.filter(|a| *a <= t + 1e-9);
    let ego_label = match arrived(ego) {
        Some(a) => format!("3 LAYERS: THERE {a:.1} S"),
        None if stool_p < 0.1 => "3 LAYERS: LOOKED, CLEAR".into(),
        None => "3 LAYERS: GOES TO LOOK".into(),
    };
    let flat_label = match arrived(flat) {
        Some(a) => format!("STATIC MAP: THERE {a:.1} S"),
        None => "STATIC MAP: GOES ROUND".into(),
    };
    let stool_label = if stool_p < 0.1 {
        "QUASI-STATIC STOOL: GONE".to_string()
    } else {
        format!("QUASI-STATIC STOOL: P={stool_p:.2}")
    };
    let legend = [(EGO, ego_label), (GREY, flat_label), (ORANGE, stool_label)];
    cv.panel(6, H as i64 - 74, 348, 68);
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
    if args.len() < 6 {
        eprintln!(
            "usage: splat_moved STATIC.ply OBJECTS.ply OBJECTS.json EXAMPLE_ROBOT_DATA OUT.gif"
        );
        std::process::exit(2);
    }
    let static_scene = SplatScene::from_ply_path(&args[1]).expect("static splats");
    let object_scene = SplatScene::from_ply_path(&args[2]).expect("object splats");
    let objects: ObjectFile =
        serde_json::from_str(&std::fs::read_to_string(&args[3]).expect("objects")).expect("json");
    let root = std::path::Path::new(&args[4]);
    let robot = urdf::Robot::load(&root.join("robots/go2_description/urdf/go2.urdf"), root)
        .expect("go2 urdf");
    for o in &objects.objects {
        debug_assert!(o.splats[1] <= object_scene.splats.len());
    }
    let world = world_model(&static_scene, &objects);
    if std::env::var_os("SPLAT_MAP").is_some() {
        let m = planning_map(&world.occupancy(|_| true));
        for iy in (0..NY).rev() {
            let row: String = (0..NX)
                .map(|ix| {
                    if m.is_occupied_cell([ix, iy, 0]) {
                        '#'
                    } else {
                        '.'
                    }
                })
                .collect();
            println!("{:6.2} {row}", ORIGIN.y + CELL_M * iy as f64);
        }
    }
    println!(
        "{} static splats, {} quasi-static objects; the stool: {:.2} after {} days",
        static_scene.splats.len(),
        world.objects.len(),
        world
            .objects
            .iter()
            .find(|o| o.id == MOVED_ID)
            .map_or(0.0, |o| o.presence(0.0)),
        MAP_AGE_S / 86_400.0
    );
    let ego = run(&world, true);
    let flat = run(&world, false);
    for (name, r) in [("three layers", &ego), ("static map", &flat)] {
        let path: f64 = r.steps.windows(2).map(|w| w[0].at.distance(w[1].at)).sum();
        println!(
            "{name}: {}; {path:.1} m walked; closest approach to the person {:.2} m",
            r.arrived_s
                .map_or("did not arrive".into(), |t| format!("arrived at {t:.1} s")),
            r.closest_m
        );
    }
    for s in ego.steps.iter().filter(|s| s.decision.is_some()) {
        if std::env::var_os("SPLAT_DEBUG").is_none() {
            break;
        }
        let (look, look_s, detour_s) = s.decision.expect("decision");
        eprintln!(
            "t={:.1} p={:.2}: look {look} ({look_s:.1} vs {detour_s:.1})",
            s.t, s.stool_p
        );
    }
    if let Some(s) = ego.steps.iter().find(|s| s.decision.is_some()) {
        let (look, look_s, detour_s) = s.decision.expect("decision");
        println!(
            "first decision at {:.1} s: {} (expected {look_s:.1} s to look vs {detour_s:.1} s round)",
            s.t,
            if look { "look" } else { "go round" }
        );
    }
    if std::env::var_os("SPLAT_SIM_ONLY").is_some() {
        return;
    }
    let mut splats = static_scene.splats.clone();
    splats.extend(object_scene.splats.iter().copied());
    let end = ego
        .arrived_s
        .unwrap_or(25.0)
        .max(flat.arrived_s.unwrap_or(25.0))
        .min(30.0);
    let last = ((end / SIM_DT_S) as usize + 6).min(ego.steps.len());
    if let Ok(list) = std::env::var("SPLAT_FRAMES") {
        for k in list.split(',').filter_map(|x| x.parse::<usize>().ok()) {
            let img = draw_frame(&splats, &robot, &world, &ego, &flat, k.min(last - 1));
            let file = std::fs::File::create(format!("{}.{k}.png", args[5])).expect("png");
            let mut enc = png::Encoder::new(std::io::BufWriter::new(file), W as u32, H as u32);
            enc.set_color(png::ColorType::Rgb);
            enc.write_header()
                .expect("png header")
                .write_image_data(&img)
                .expect("png data");
        }
        return;
    }
    let images: Vec<Vec<u8>> = (0..last)
        .step_by(2)
        .map(|k| draw_frame(&splats, &robot, &world, &ego, &flat, k))
        .collect();
    write_gif(&args[5], &images);
    println!("wrote {}: {} frames", args[5], images.len());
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
    for c in [EGO, ORANGE, GREY] {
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
