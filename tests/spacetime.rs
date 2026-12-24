//! Space-time navigation behaviour against forecast worlds.

use std::sync::Arc;

use glam::DVec3;
use robot_foresight::{
    AgentForecast, Certifier, FnModel, ForecastSet, Provenance, SelectionPolicy, TimedState,
    TrajectoryMode, WorldForecast,
};
use robot_navigation::{
    check_trajectory, default_pipeline, CostField, Footprint, ForecastCertifier, KinematicLimits,
    LearnedVelocityProposer, NavProblem, SpaceTimeAstar, StepAside, VoxelGrid,
};

fn room() -> VoxelGrid {
    // 12 m x 6 m x 4 m at 0.25 m.
    VoxelGrid::new(DVec3::ZERO, 0.25, [48, 24, 16]).unwrap()
}

fn problem(map: VoxelGrid, forecast: ForecastSet) -> NavProblem {
    NavProblem {
        map: Arc::new(map),
        forecast: Arc::new(forecast),
        start_m: DVec3::new(1.0, 3.0, 1.0),
        start_t_s: 0.0,
        goal_m: DVec3::new(11.0, 3.0, 1.0),
        goal_tolerance_m: 0.2,
        robot_radius_m: 0.2,
        limits: KinematicLimits {
            max_speed_mps: 2.0,
            max_vertical_speed_mps: 1.0,
        },
        risk_threshold: 0.05,
    }
}

/// A person walking across the corridor at x = 6 m, reaching the robot's
/// line when a full-speed robot would.
fn crossing() -> ForecastSet {
    ForecastSet {
        created_at_s: 0.0,
        horizon_s: 10.0,
        agents: vec![AgentForecast {
            agent_id: 7,
            radius_m: 0.35,
            half_height_m: 0.0,
            sigma0_m: 0.05,
            sigma_growth_mps: 0.05,
            modes: vec![TrajectoryMode {
                probability: 1.0,
                states: vec![TimedState {
                    t_s: 0.0,
                    position_m: DVec3::new(6.0, -2.0, 1.0),
                    velocity_mps: DVec3::new(0.0, 2.0, 0.0),
                }],
            }],
        }],
    }
}

#[test]
fn astar_flies_over_a_wall_that_blocks_the_floor() {
    let mut map = room();
    // Wall across the room up to 2.5 m; free above.
    map.fill_box(DVec3::new(5.5, 0.0, 0.0), DVec3::new(6.0, 6.0, 2.5));
    let p = problem(map, ForecastSet::empty(0.0));
    let traj = SpaceTimeAstar::default().plan(&p).unwrap();
    let peak = traj
        .waypoints
        .iter()
        .map(|w| w.position_m.z)
        .fold(0.0, f64::max);
    assert!(peak > 2.5, "peak {peak}");
    let check = check_trajectory(&p, &traj, 0.05, 0.0);
    assert!(check.violation.is_none(), "{check:?}");
}

#[test]
fn full_speed_straight_line_meets_the_person_and_the_pipeline_avoids_it() {
    let p = problem(room(), crossing());
    let decision = default_pipeline(3).decide(&p);
    // The full-speed straight line is rejected for predicted risk.
    let first = &decision.evaluated[0];
    assert_eq!(first.candidate.proposer, "straight_line");
    assert!(
        first.rejection().unwrap().contains("risk"),
        "{}",
        decision.summary()
    );
    let chosen = decision.selected().expect("a certified plan");
    // Ground truth: the person follows the forecast exactly.
    let traj = &chosen.candidate.solution;
    for w in traj.sample(0.02) {
        let person = DVec3::new(6.0, -2.0 + 2.0 * w.t_s, 1.0);
        assert!(w.position_m.distance(person) > 0.55, "{w:?}");
    }
    assert!(
        p.forecast
            .collision_probability(traj.end_position_m().unwrap(), 0.2, traj.end_t_s())
            < 0.05
    );
}

#[test]
fn a_static_world_plan_collides_with_the_future() {
    // What a snapshot planner does: plan with nothing moving, then execute.
    let blind = problem(room(), ForecastSet::empty(0.0));
    let traj = SpaceTimeAstar::default().plan(&blind).unwrap();
    let aware = problem(room(), crossing());
    let check = check_trajectory(&aware, &traj, 0.05, 0.0);
    assert!(check.violation.is_some(), "snapshot plan unexpectedly safe");
}

fn goal_seeker() -> FnModel<impl Fn(&[f32]) -> Vec<f32>> {
    // Stand-in for a trained policy: head for the goal at 1.8 m/s.
    FnModel::new("goal_seeker_v0", 12, 3, |x| {
        let g = glam::Vec3::new(x[0], x[1], x[2]);
        let v = g.normalize_or_zero() * 1.8;
        vec![v.x, v.y, v.z]
    })
}

#[test]
fn learned_policy_is_preferred_when_it_certifies() {
    let p = problem(room(), ForecastSet::empty(0.0));
    let pipeline = robot_foresight::HybridPipeline::new(5)
        .with_policy(SelectionPolicy::FirstCertified)
        .with_proposer(LearnedVelocityProposer::new(goal_seeker()).unwrap())
        .with_proposer(SpaceTimeAstar::default())
        .with_certifier(ForecastCertifier::default());
    let d = pipeline.decide(&p);
    let chosen = d.selected().unwrap();
    assert_eq!(
        chosen.candidate.provenance,
        Provenance::learned("goal_seeker_v0")
    );
}

#[test]
fn classical_planner_takes_over_when_the_policy_hits_a_wall() {
    let mut map = room();
    map.fill_box(DVec3::new(5.5, 0.0, 0.0), DVec3::new(6.0, 6.0, 2.5));
    let p = problem(map, ForecastSet::empty(0.0));
    let pipeline = robot_foresight::HybridPipeline::new(5)
        .with_policy(SelectionPolicy::FirstCertified)
        .with_proposer(LearnedVelocityProposer::new(goal_seeker()).unwrap())
        .with_proposer(SpaceTimeAstar::default())
        .with_certifier(ForecastCertifier::default());
    let d = pipeline.decide(&p);
    assert!(d
        .evaluated
        .iter()
        .filter(|e| e.candidate.proposer == "learned_velocity_policy")
        .all(|e| !e.is_selectable()));
    assert_eq!(d.selected().unwrap().candidate.proposer, "spacetime_astar");
    assert!(
        d.evaluated[0].rejection().unwrap().contains("static"),
        "{}",
        d.summary()
    );
}

#[test]
fn decisions_replay_bit_for_bit() {
    let p = problem(room(), crossing());
    let pipeline =
        default_pipeline(11).with_proposer(LearnedVelocityProposer::new(goal_seeker()).unwrap());
    let a = pipeline.decide(&p);
    let b = pipeline.decide(&p);
    assert_eq!(a, b);
}

#[test]
fn certifier_rejects_speeding() {
    let p = problem(room(), ForecastSet::empty(0.0));
    let traj = robot_navigation::Trajectory3::new(vec![
        robot_navigation::Waypoint3 {
            t_s: 0.0,
            position_m: p.start_m,
        },
        robot_navigation::Waypoint3 {
            t_s: 1.0,
            position_m: p.goal_m,
        },
    ]);
    let cert = ForecastCertifier::default().certify(&p, &traj);
    assert!(!cert.is_certified());
}

#[test]
fn detections_to_tracker_to_forecast_to_plan() {
    use robot_foresight::{
        ConstantVelocityForecaster, Detection, Forecaster, ObstacleTracker, ObstacleTrackerConfig,
    };
    // A person observed for 1 s walking +y across x = 6 m at 2 m/s.
    let mut tracker = ObstacleTracker::new(ObstacleTrackerConfig::default(), -1.0).unwrap();
    for k in 1..=10 {
        let t = -1.0 + 0.1 * f64::from(k);
        let y = -2.0 + 2.0 * t;
        tracker
            .update(
                &[Detection {
                    position_m: DVec3::new(6.0, y, 1.0),
                    radius_m: 0.35,
                }],
                0.1,
            )
            .unwrap();
    }
    let forecaster = ConstantVelocityForecaster {
        dt_s: 0.1,
        sigma0_m: 0.05,
        sigma_growth_mps: 0.05,
    };
    let forecast = forecaster
        .forecast(&tracker.agent_tracks(), tracker.time_s(), 10.0)
        .unwrap();
    let p = problem(room(), forecast);
    let traj = default_pipeline(1)
        .decide(&p)
        .into_solution()
        .expect("certified plan");
    for w in traj.sample(0.02) {
        let person = DVec3::new(6.0, -2.0 + 2.0 * w.t_s, 1.0);
        assert!(w.position_m.distance(person) > 0.55, "{w:?}");
    }
}

#[test]
fn a_ground_robot_plans_at_a_height_between_voxel_centres() {
    // 1.0 m is a voxel boundary at 0.25 m resolution; the robot cannot climb.
    let mut p = problem(room(), ForecastSet::empty(0.0));
    p.limits.max_vertical_speed_mps = 0.0;
    let traj = SpaceTimeAstar::default().plan(&p).expect("planar plan");
    assert!(traj
        .waypoints
        .iter()
        .all(|w| (w.position_m.z - 1.0).abs() < 1e-12));
    assert!(check_trajectory(&p, &traj, 0.05, 0.0).violation.is_none());
}

#[test]
fn a_small_robot_on_a_coarse_grid_does_not_cut_corners() {
    // 10 m voxels, a 0.2 m robot: inflation covers no neighbour, so only the
    // corner rule keeps diagonal moves off the obstacle's edge.
    let mut map = VoxelGrid::new(DVec3::ZERO, 10.0, [6, 6, 1]).unwrap();
    map.set_occupied_cell([2, 2, 0], true);
    let p = NavProblem {
        map: Arc::new(map),
        forecast: Arc::new(ForecastSet::empty(0.0)),
        start_m: DVec3::new(15.0, 25.0, 5.0),
        start_t_s: 0.0,
        goal_m: DVec3::new(25.0, 15.0, 5.0),
        goal_tolerance_m: 1.0,
        robot_radius_m: 0.2,
        limits: KinematicLimits {
            max_speed_mps: 5.0,
            max_vertical_speed_mps: 0.0,
        },
        risk_threshold: 0.05,
    };
    let traj = SpaceTimeAstar::default().plan(&p).unwrap();
    let check = check_trajectory(&p, &traj, 0.05, 0.0);
    assert!(check.violation.is_none(), "{check:?} {traj:?}");
}

#[test]
fn least_risk_plan_when_no_safe_one() {
    // Someone standing right next to the start: every first move is over
    // the risk threshold.
    let standing = ForecastSet {
        created_at_s: 0.0,
        horizon_s: 10.0,
        agents: vec![AgentForecast {
            agent_id: 1,
            radius_m: 0.35,
            half_height_m: 0.0,
            sigma0_m: 0.1,
            sigma_growth_mps: 0.05,
            modes: vec![TrajectoryMode {
                probability: 1.0,
                states: vec![TimedState {
                    t_s: 0.0,
                    position_m: DVec3::new(1.4, 3.0, 1.0),
                    velocity_mps: DVec3::ZERO,
                }],
            }],
        }],
    };
    let p = problem(room(), standing);
    let strict = SpaceTimeAstar::default();
    assert!(strict.plan(&p).is_err());
    let fallback = SpaceTimeAstar {
        fallback_risk_weight_s: 20.0,
        ..SpaceTimeAstar::default()
    };
    let traj = fallback.plan(&p).expect("least risky plan");
    assert!(p.at_goal(traj.end_position_m().unwrap()));
    assert_eq!(fallback.plan_least_risk(&p).unwrap(), traj);
}

#[test]
fn a_capped_least_risk_plan_never_goes_through_someone_standing_in_the_way() {
    // A corridor (y 2.5..3.5 m) with someone standing in it at x = 6 m for
    // the whole forecast: the only way to the goal is through them.
    let mut map = room();
    map.fill_box(DVec3::new(0.0, 0.0, 0.0), DVec3::new(12.0, 2.5, 4.0));
    map.fill_box(DVec3::new(0.0, 3.5, 0.0), DVec3::new(12.0, 6.0, 4.0));
    let mut person = walker(3.0, 0.0);
    person.agents[0].radius_m = 0.35;
    let mut p = problem(map, person);
    p.limits.max_vertical_speed_mps = 0.0;
    let uncapped = SpaceTimeAstar {
        fallback_risk_weight_s: 20.0,
        ..SpaceTimeAstar::default()
    };
    let through = uncapped.plan(&p).expect("least risky plan");
    let worst_on = |traj: &robot_navigation::Trajectory3| {
        (0..=(traj.end_t_s() / 0.02).ceil() as usize)
            .map(|k| {
                let t = (k as f64 * 0.02).min(traj.end_t_s());
                let at = traj.position_at(t).unwrap();
                p.forecast.collision_probability(at, p.robot_radius_m, t)
            })
            .fold(0.0, f64::max)
    };
    let worst = worst_on(&through);
    assert!(worst > 0.5, "uncapped worst {worst}");
    let capped = SpaceTimeAstar {
        fallback_max_risk: 0.5,
        ..uncapped
    };
    match capped.plan(&p) {
        Err(_) => {}
        Ok(traj) => {
            let worst = worst_on(&traj);
            assert!(worst <= 0.5, "capped worst {worst}");
        }
    }
    // Where nothing is in the way, the cap changes nothing.
    let mut open = p.clone();
    open.forecast = Arc::new(walker(-5.0, 0.0));
    assert_eq!(capped.plan(&open).unwrap(), uncapped.plan(&open).unwrap());
}

/// The worst collision probability of a body that follows `traj` with a
/// first-order lag of `tau` s on its velocity, starting at rest.
fn lagging_body_risk(p: &NavProblem, traj: &robot_navigation::Trajectory3, tau: f64) -> f64 {
    let w = &traj.waypoints;
    let (t0, t1) = (w[0].t_s, w[w.len() - 1].t_s + 2.0);
    let dt = 0.01;
    let (mut body, mut vel) = (p.start_m, DVec3::ZERO);
    let mut worst: f64 = 0.0;
    let mut t = t0;
    while t < t1 {
        let at = |s: f64| traj.position_at(s.min(t1 - 2.0)).unwrap();
        let u = (at(t + dt) - at(t)) / dt;
        vel += (u - vel) * (dt / tau);
        body += vel * dt;
        t += dt;
        worst = worst.max(p.forecast.collision_probability(body, p.robot_radius_m, t));
    }
    worst
}

#[test]
fn a_plan_for_a_body_slow_to_change_speed_keeps_that_body_clear() {
    // Someone crossing 1.5 m ahead of the start, there in 1.2 s: a robot
    // that sets off at once just gets ahead; one that takes a moment to
    // get going does not.
    let mut ahead = crossing();
    ahead.agents[0].modes[0].states[0].position_m = DVec3::new(2.5, 3.0 - 2.0 * 1.2, 1.0);
    let p = problem(room(), ahead);
    let tau = 0.5;
    let instant = SpaceTimeAstar::default().plan(&p).unwrap();
    let aware = SpaceTimeAstar {
        response_s: tau,
        ..SpaceTimeAstar::default()
    }
    .plan_from(&p, DVec3::ZERO)
    .unwrap();
    let (r_instant, r_aware) = (
        lagging_body_risk(&p, &instant, tau),
        lagging_body_risk(&p, &aware, tau),
    );
    assert!(
        r_instant > p.risk_threshold,
        "instant plan, lagging body: {r_instant}"
    );
    // Risk is checked at each move's middle and end, so between them it
    // can be a little above the threshold.
    assert!(
        r_aware < 2.0 * p.risk_threshold,
        "aware plan, lagging body: {r_aware}"
    );
    assert!(p.at_goal(aware.end_position_m().unwrap()));
    // With no lag it is the plain plan.
    let zero = SpaceTimeAstar::default()
        .plan_from(&p, DVec3::new(1.0, 0.0, 0.0))
        .unwrap();
    assert_eq!(zero, instant);
}

/// [`lagging_body_risk`] for a body that also turns at most `turn` rad/s
/// toward where it is sent and goes at most `fwd` forward, `side` sideways
/// and `back` backward, starting at rest facing `heading`.
fn limited_body_risk(
    p: &NavProblem,
    traj: &robot_navigation::Trajectory3,
    tau: f64,
    lim: robot_navigation::BodyLimits,
    mut heading: f64,
) -> f64 {
    let w = &traj.waypoints;
    let (t0, t1) = (w[0].t_s, w[w.len() - 1].t_s + 2.0);
    let dt = 0.01;
    let (mut body, mut vel) = (p.start_m, DVec3::ZERO);
    let mut worst: f64 = 0.0;
    let mut t = t0;
    while t < t1 {
        let at = |s: f64| traj.position_at(s.min(t1 - 2.0)).unwrap();
        let u = (at(t + dt) - at(t)) / dt;
        if u.truncate().length() > 1e-6 {
            let err = (u.y.atan2(u.x) - heading + std::f64::consts::PI)
                .rem_euclid(std::f64::consts::TAU)
                - std::f64::consts::PI;
            heading += err.clamp(-lim.turn_rate_rps * dt, lim.turn_rate_rps * dt);
        }
        let (sn, cs) = heading.sin_cos();
        let f = (cs * u.x + sn * u.y).clamp(-lim.backward_mps, lim.forward_mps);
        let s = (-sn * u.x + cs * u.y).clamp(-lim.sideways_mps, lim.sideways_mps);
        let target = DVec3::new(cs * f - sn * s, sn * f + cs * s, u.z);
        vel += (target - vel) * (dt / tau);
        body += vel * dt;
        t += dt;
        worst = worst.max(p.forecast.collision_probability(body, p.robot_radius_m, t));
    }
    worst
}

#[test]
fn a_plan_for_a_body_that_must_turn_first_keeps_that_body_clear() {
    // As above, but the robot starts facing away from the goal, turns at
    // 1.5 rad/s and backs up at 0.3 m/s: it cannot get ahead of the person.
    let mut ahead = crossing();
    ahead.agents[0].modes[0].states[0].position_m = DVec3::new(2.5, 3.0 - 2.0 * 1.2, 1.0);
    let mut p = problem(room(), ahead);
    p.limits.max_vertical_speed_mps = 0.0;
    let tau = 0.3;
    let lim = robot_navigation::BodyLimits {
        forward_mps: 2.0,
        sideways_mps: 0.5,
        backward_mps: 0.3,
        turn_rate_rps: 1.5,
    };
    let heading = std::f64::consts::PI;
    let lag_only = SpaceTimeAstar {
        response_s: tau,
        ..SpaceTimeAstar::default()
    }
    .plan_from_pose(&p, DVec3::ZERO, heading)
    .unwrap();
    let aware = SpaceTimeAstar {
        response_s: tau,
        body_limits: Some(lim),
        ..SpaceTimeAstar::default()
    }
    .plan_from_pose(&p, DVec3::ZERO, heading)
    .unwrap();
    let (r_lag, r_aware) = (
        limited_body_risk(&p, &lag_only, tau, lim, heading),
        limited_body_risk(&p, &aware, tau, lim, heading),
    );
    assert!(
        r_lag > p.risk_threshold,
        "lag-only plan, turning body: {r_lag}"
    );
    assert!(
        r_aware < 2.0 * p.risk_threshold,
        "aware plan, turning body: {r_aware}"
    );
    assert!(p.at_goal(aware.end_position_m().unwrap()));
}

#[test]
fn out_of_budget_a_partial_plan_heads_for_the_goal() {
    let p = problem(room(), crossing());
    let tight = SpaceTimeAstar {
        max_expansions: 80,
        ..SpaceTimeAstar::default()
    };
    assert!(tight.plan(&p).is_err());
    let partial = SpaceTimeAstar {
        partial_on_budget: true,
        ..tight
    };
    let traj = partial.plan(&p).expect("a partial plan");
    let w = &traj.waypoints;
    assert!(w.len() >= 2);
    assert_eq!(w[0].position_m, p.start_m);
    let end = w[w.len() - 1].position_m;
    assert!(!p.at_goal(end));
    assert!(end.distance(p.goal_m) < p.start_m.distance(p.goal_m) - 0.5);
    // It is safe as far as it goes: the strict search never takes a risky step.
    assert!(w.iter().all(|s| p.forecast.collision_probability(
        s.position_m,
        p.robot_radius_m,
        s.t_s
    ) <= p.risk_threshold));
}

#[test]
fn a_time_budget_stops_the_search() {
    let p = problem(room(), crossing());
    let hurried = SpaceTimeAstar {
        max_search_s: 1e-9,
        ..SpaceTimeAstar::default()
    };
    let err = hurried.plan(&p).expect_err("no time to finish");
    assert!(err.to_string().contains("time budget"), "{err}");
    let partial = SpaceTimeAstar {
        partial_on_budget: true,
        ..hurried
    };
    let traj = partial.plan(&p).expect("a partial plan");
    assert_eq!(traj.waypoints[0].position_m, p.start_m);
    // Within budget the plan is the same as without one.
    let roomy = SpaceTimeAstar {
        max_search_s: 60.0,
        partial_on_budget: true,
        ..SpaceTimeAstar::default()
    };
    assert_eq!(
        roomy.plan(&p).unwrap(),
        SpaceTimeAstar::default().plan(&p).unwrap()
    );
}

#[test]
fn clearance_keeps_room_from_a_pillar_where_there_is_room() {
    let mut map = room();
    // A pillar 0.3 m to the side of the straight line, floor to ceiling.
    map.fill_box(DVec3::new(5.75, 3.25, 0.0), DVec3::new(6.25, 3.75, 4.0));
    let p = problem(map, ForecastSet::empty(0.0));
    let to_pillar = |q: DVec3| {
        let d = DVec3::new(
            (5.75 - q.x).max(q.x - 6.25).max(0.0),
            (3.25 - q.y).max(q.y - 3.75).max(0.0),
            0.0,
        );
        d.length()
    };
    let nearest = |planner: SpaceTimeAstar| {
        let traj = planner.plan(&p).unwrap();
        let w = &traj.waypoints;
        // Along each leg, not only at the waypoints.
        let mut near = f64::INFINITY;
        for pair in w.windows(2) {
            for k in 0..=10 {
                let q = pair[0]
                    .position_m
                    .lerp(pair[1].position_m, f64::from(k) / 10.0);
                near = near.min(to_pillar(q));
            }
        }
        (near, traj.duration_s())
    };
    let (tight, fast) = nearest(SpaceTimeAstar::default());
    let roomy = SpaceTimeAstar {
        clearance_m: 0.5,
        ..SpaceTimeAstar::default()
    };
    let (wide, slow) = nearest(roomy);
    assert!(tight < 0.45, "without clearance it passes close: {tight}");
    assert!(wide >= 0.2 + 0.5 - 0.1, "with it, it keeps room: {wide}");
    // A small detour, not a long one.
    assert!(slow <= fast + 1.0, "{fast} s against {slow} s");
    // Off by default: the same plan as before.
    let off = SpaceTimeAstar {
        clearance_m: 0.0,
        clearance_weight: 5.0,
        ..SpaceTimeAstar::default()
    };
    assert_eq!(
        off.plan(&p).unwrap(),
        SpaceTimeAstar::default().plan(&p).unwrap()
    );
}

#[test]
fn a_cost_field_keeps_the_plan_out_of_where_people_walk() {
    let mut p = problem(room(), ForecastSet::empty(0.0));
    p.limits.max_vertical_speed_mps = 0.0;
    // Where people walk: across the middle of the room, 4 m long, 2 m wide,
    // on the straight line from the start to the goal.
    let mut field = CostField::zeros([0.0, 0.0], 0.25, 48, 24);
    for v in 8..16 {
        for u in 16..32 {
            field.cost_per_s[v * 48 + u] = 5.0;
        }
    }
    let planner = SpaceTimeAstar::default();
    let off = |t: &robot_navigation::Trajectory3| {
        t.waypoints
            .iter()
            .filter(|w| (5.0..7.0).contains(&w.position_m.x))
            .map(|w| (w.position_m.y - 3.0).abs())
            .fold(f64::INFINITY, f64::min)
    };
    let straight = planner
        .plan_from_pose_with(&p, DVec3::ZERO, 0.0, None)
        .unwrap();
    let round = planner
        .plan_from_pose_with(&p, DVec3::ZERO, 0.0, Some(&field))
        .unwrap();
    assert!(
        off(&straight) < 0.3,
        "without the field: {}",
        off(&straight)
    );
    assert!(off(&round) >= 1.0, "with it: {}", off(&round));
    assert!(field.at(DVec3::new(6.0, 3.0, 1.0)) > 4.0);
    assert!(field.at(DVec3::new(-1.0, 3.0, 1.0)).abs() < 1e-12);
}

#[test]
fn moves_dropped_before_their_risk_is_known_change_no_plan() {
    // With a cost field a move's cost is not bounded by its time, so
    // nothing is dropped early: a field of zeros gives the plan without.
    let zeros = CostField::zeros([0.0, 0.0], 0.25, 48, 24);
    let lag = SpaceTimeAstar {
        response_s: 0.3,
        body_limits: Some(robot_navigation::BodyLimits {
            forward_mps: 2.0,
            sideways_mps: 0.0,
            backward_mps: 2.0,
            turn_rate_rps: 1.9,
        }),
        fallback_risk_weight_s: 50.0,
        ..SpaceTimeAstar::default()
    };
    let round = SpaceTimeAstar {
        response_s: 0.0,
        body_limits: None,
        ..lag
    };
    let yielding = SpaceTimeAstar {
        give_way_m: 0.8,
        ..round
    };
    let (mut plans, mut least_risk) = (0, 0);
    for (y0, speed) in [(-2.0, 1.0), (-1.0, 0.7), (1.0, 0.5), (3.0, 0.0)] {
        let mut p = problem(room(), walker(y0, speed));
        // A narrow corridor the person crosses, or stands in.
        let mut map = room();
        map.fill_box(DVec3::ZERO, DVec3::new(9.0, 2.45, 4.0));
        map.fill_box(DVec3::new(0.0, 3.55, 0.0), DVec3::new(12.0, 6.0, 4.0));
        p.map = Arc::new(map);
        p.limits.max_vertical_speed_mps = 0.0;
        for planner in [lag, round, yielding] {
            let plan = |f| planner.plan_from_pose_with(&p, DVec3::ZERO, 0.0, f);
            let with = plan(None);
            assert_eq!(with, plan(Some(&zeros)), "from {y0} at {speed}");
            plans += usize::from(with.is_ok());
            let strict = SpaceTimeAstar {
                fallback_risk_weight_s: 0.0,
                ..planner
            };
            least_risk += usize::from(strict.plan_from_pose(&p, DVec3::ZERO, 0.0).is_err());
        }
    }
    assert!(plans >= 10 && least_risk >= 1, "{plans}, {least_risk}");
}

/// A person walking +y along x = 6 m at `speed`, from y = `y0`.
fn walker(y0: f64, speed: f64) -> ForecastSet {
    ForecastSet {
        created_at_s: 0.0,
        horizon_s: 20.0,
        agents: vec![AgentForecast {
            agent_id: 3,
            radius_m: 0.2,
            half_height_m: 0.0,
            sigma0_m: 0.05,
            sigma_growth_mps: 0.01,
            modes: vec![TrajectoryMode {
                probability: 1.0,
                states: vec![TimedState {
                    t_s: 0.0,
                    position_m: DVec3::new(6.0, y0, 1.0),
                    velocity_mps: DVec3::new(0.0, speed, 0.0),
                }],
            }],
        }],
    }
}

/// Where a person who gives way (stands while the robot on `traj` is
/// within `reach` and 70 degrees of the way they walk) is, every 0.05 s
/// to the plan's end: (time, robot, person).
fn yielding_walk(
    p: &NavProblem,
    traj: &robot_navigation::Trajectory3,
    reach: f64,
) -> Vec<(f64, DVec3, DVec3)> {
    let mode = &p.forecast.agents[0].modes[0];
    let cos = 70f64.to_radians().cos();
    let (mut t, mut along) = (0.0, 0.0);
    let mut out = Vec::new();
    while t <= traj.end_t_s() {
        let robot = traj.position_at(t).unwrap();
        let at = mode.position_at(along).unwrap();
        let walking = (mode.position_at(along + 0.1).unwrap() - at).truncate();
        let to_robot = (robot - at).truncate();
        let d = to_robot.length();
        out.push((t, robot, at));
        let stands = d < reach && walking.normalize().dot(to_robot) > d * cos;
        t += 0.05;
        if !stands {
            along += 0.05;
        }
    }
    out
}

#[test]
fn a_robot_that_knows_people_give_way_crosses_in_front_of_one() {
    // A corridor (y 2.5..3.5 m) with a crossing at x = 6 m, where the
    // person reaches the robot's line when the robot gets there, and walks
    // on: the robot cannot go round them.
    let mut map = room();
    for (x0, x1) in [(0.0, 5.5), (6.5, 12.0)] {
        map.fill_box(DVec3::new(x0, 0.0, 0.0), DVec3::new(x1, 2.5, 4.0));
        map.fill_box(DVec3::new(x0, 3.5, 0.0), DVec3::new(x1, 6.0, 4.0));
    }
    let mut p = problem(map, walker(-0.5, 0.6));
    p.limits.max_speed_mps = 1.0;
    p.limits.max_vertical_speed_mps = 0.0;
    let plain = SpaceTimeAstar::default().plan(&p).unwrap();
    let aware = SpaceTimeAstar {
        give_way_m: 0.8,
        ..SpaceTimeAstar::default()
    }
    .plan(&p)
    .unwrap();
    let walk = yielding_walk(&p, &aware, 0.8);
    // Among people who do give way, it never comes nearer than the two
    // radii, and goes past in front of the person, who stands for it.
    let nearest = walk
        .iter()
        .map(|(_, r, a)| r.truncate().distance(a.truncate()))
        .fold(f64::INFINITY, f64::min);
    assert!(nearest > 0.4, "nearest {nearest}");
    let crossed = walk.iter().find(|(_, r, _)| r.x > 6.0).unwrap();
    assert!(
        crossed.2.y < crossed.1.y - 0.5,
        "they were at {}",
        crossed.2
    );
    // The plan that takes the person to walk on waits for them instead.
    assert!(
        aware.end_t_s() < plain.end_t_s() - 1.0,
        "{} vs {}",
        aware.end_t_s(),
        plain.end_t_s()
    );
}

#[test]
fn a_long_robot_turns_to_go_through_a_door_a_round_one_as_long_cannot() {
    // 6 m x 4 m at 0.1 m, a wall across at x = 3.0-3.2 m with a 0.7 m door.
    let mut map = VoxelGrid::new(DVec3::ZERO, 0.1, [60, 40, 1]).unwrap();
    map.fill_box(DVec3::new(3.0, 0.0, 0.0), DVec3::new(3.2, 1.65, 0.1));
    map.fill_box(DVec3::new(3.0, 2.35, 0.0), DVec3::new(3.2, 4.0, 0.1));
    let p = NavProblem {
        map: Arc::new(map),
        forecast: Arc::new(ForecastSet::empty(0.0)),
        start_m: DVec3::new(1.0, 1.0, 0.05),
        start_t_s: 0.0,
        goal_m: DVec3::new(5.0, 3.0, 0.05),
        goal_tolerance_m: 0.2,
        robot_radius_m: 0.2,
        limits: KinematicLimits {
            max_speed_mps: 1.0,
            max_vertical_speed_mps: 0.0,
        },
        risk_threshold: 0.05,
    };
    // 0.8 m x 0.3 m, its origin in the middle: 0.15 m to its sides, 0.43 m
    // to its corners.
    let long = Footprint::rectangle(0.8, 0.3, 0.4);
    let planner = SpaceTimeAstar::default();
    let plan = planner
        .plan_with_footprint(&p, (DVec3::ZERO, 0.0), None, Some(&long))
        .expect("through the door");
    // Every move, the outline facing the way it goes, is clear of the wall.
    for w in plan.waypoints.windows(2) {
        let d = w[1].position_m - w[0].position_m;
        if d.truncate().length() < 1e-9 {
            continue;
        }
        let heading = d.y.atan2(d.x);
        for f in [0.0, 0.5, 1.0] {
            let at = w[0].position_m.lerp(w[1].position_m, f);
            assert!(
                !long.hits(&p.map, at, heading, 0.0),
                "hits at {at} facing {heading}"
            );
        }
    }
    // A round robot reaching as far finds no way through.
    let round = NavProblem {
        robot_radius_m: long.circumscribed_m(),
        ..p.clone()
    };
    assert!(planner.plan(&round).is_err());
}

#[test]
fn a_long_robot_does_not_nose_into_a_wall_on_its_last_leg() {
    // A wall across the top at y = 3.0 m (cells from 3.0); the goal 0.38 m
    // below it, straight above the start, within the tolerance of states
    // further down. Driving straight up to it, the robot's 0.4 m nose would
    // be in the wall's first cells: the last leg comes in at a slant.
    let mut map = VoxelGrid::new(DVec3::ZERO, 0.1, [40, 40, 1]).unwrap();
    map.fill_box(DVec3::new(0.0, 3.0, 0.0), DVec3::new(4.0, 3.2, 0.1));
    let p = NavProblem {
        map: Arc::new(map),
        forecast: Arc::new(ForecastSet::empty(0.0)),
        start_m: DVec3::new(2.05, 0.55, 0.05),
        start_t_s: 0.0,
        goal_m: DVec3::new(2.05, 2.62, 0.05),
        goal_tolerance_m: 0.4,
        robot_radius_m: 0.2,
        limits: KinematicLimits {
            max_speed_mps: 1.0,
            max_vertical_speed_mps: 0.0,
        },
        risk_threshold: 0.05,
    };
    let long = Footprint::rectangle(0.8, 0.3, 0.4);
    let plan = SpaceTimeAstar::default()
        .plan_with_footprint(
            &p,
            (DVec3::ZERO, std::f64::consts::FRAC_PI_2),
            None,
            Some(&long),
        )
        .expect("a way in");
    let last = plan.waypoints.last().unwrap().position_m;
    assert!(last.distance(p.goal_m) < 1e-9, "ends at the goal: {last}");
    for w in plan.waypoints.windows(2) {
        let d = w[1].position_m - w[0].position_m;
        if d.truncate().length() < 1e-9 {
            continue;
        }
        let heading = d.y.atan2(d.x);
        assert!(
            !long.hits(&p.map, w[1].position_m, heading, 0.05),
            "hits at {} facing {heading}",
            w[1].position_m
        );
    }
}

#[test]
fn a_long_robot_keeps_its_outline_off_a_wall_where_it_can() {
    // Along a wall at y = 3.0 m, start and goal 0.3 m from it at the
    // outline's side; with 0.4 m of clearance asked for, the plan leaves
    // the wall between them.
    let mut map = VoxelGrid::new(DVec3::ZERO, 0.1, [50, 40, 1]).unwrap();
    map.fill_box(DVec3::new(0.0, 3.0, 0.0), DVec3::new(5.0, 3.2, 0.1));
    let p = NavProblem {
        map: Arc::new(map),
        forecast: Arc::new(ForecastSet::empty(0.0)),
        start_m: DVec3::new(0.55, 2.55, 0.05),
        start_t_s: 0.0,
        goal_m: DVec3::new(4.45, 2.55, 0.05),
        goal_tolerance_m: 0.05,
        robot_radius_m: 0.2,
        limits: KinematicLimits {
            max_speed_mps: 1.0,
            max_vertical_speed_mps: 0.0,
        },
        risk_threshold: 0.05,
    };
    let long = Footprint::rectangle(0.8, 0.3, 0.4);
    // The outline's mean gap to the wall's cell centres along the plan.
    let mean_gap = |planner: SpaceTimeAstar| {
        let plan = planner
            .plan_with_footprint(&p, (DVec3::ZERO, 0.0), None, Some(&long))
            .expect("plan");
        let gaps: Vec<f64> = plan
            .waypoints
            .windows(2)
            .filter(|w| w[0].position_m.distance(w[1].position_m) > 1e-9)
            .map(|w| {
                let d = w[1].position_m - w[0].position_m;
                long.gap_m(&p.map, w[1].position_m, d.y.atan2(d.x), 1.0)
            })
            .collect();
        gaps.iter().sum::<f64>() / gaps.len() as f64
    };
    // An unweighted heuristic: the default 1.5 settles for a plan up to
    // half again the best one's cost, a wall's cost included.
    let exact = SpaceTimeAstar {
        heuristic_weight: 1.0,
        ..SpaceTimeAstar::default()
    };
    let plain = mean_gap(exact);
    let kept = mean_gap(SpaceTimeAstar {
        clearance_m: 0.4,
        clearance_weight: 1.0,
        ..exact
    });
    assert!(kept > plain + 0.05, "kept {kept:.3} vs plain {plain:.3}");
}

#[test]
fn a_long_robot_with_its_nose_in_a_wall_backs_off_it() {
    // A wall from x = 3.0 m; the robot at x = 2.75 facing it, its 0.4 m
    // nose 0.15 m into it (as a localisation error can put it). It still
    // gets a plan away, clear of the wall once out of its own reach.
    let mut map = VoxelGrid::new(DVec3::ZERO, 0.1, [40, 40, 1]).unwrap();
    map.fill_box(DVec3::new(3.0, 0.0, 0.0), DVec3::new(4.0, 4.0, 0.1));
    let p = NavProblem {
        map: Arc::new(map),
        forecast: Arc::new(ForecastSet::empty(0.0)),
        start_m: DVec3::new(2.75, 2.05, 0.05),
        start_t_s: 0.0,
        goal_m: DVec3::new(0.55, 2.05, 0.05),
        goal_tolerance_m: 0.05,
        robot_radius_m: 0.2,
        limits: KinematicLimits {
            max_speed_mps: 1.0,
            max_vertical_speed_mps: 0.0,
        },
        risk_threshold: 0.05,
    };
    let long = Footprint::rectangle(0.8, 0.3, 0.4);
    assert!(long.hits(&p.map, p.start_m, 0.0, 0.0), "starts in the wall");
    let plan = SpaceTimeAstar::default()
        .plan_with_footprint(&p, (DVec3::ZERO, 0.0), None, Some(&long))
        .expect("a way off the wall");
    for w in plan.waypoints.windows(2) {
        let d = w[1].position_m - w[0].position_m;
        let far = w[1].position_m.distance(p.start_m) > long.circumscribed_m() + 0.1;
        if far && d.truncate().length() > 1e-9 {
            let heading = d.y.atan2(d.x);
            assert!(
                !long.hits(&p.map, w[1].position_m, heading, 0.0),
                "hits at {} facing {heading}",
                w[1].position_m
            );
        }
    }
}

#[test]
fn a_long_robot_backs_into_a_bay_it_must_face_out_of() {
    // A 0.7 m wide bay, 1 m deep (x 2.0-3.0), closed at its end; the goal
    // in it facing out (-x). A 0.8 m robot that drives in nose first
    // cannot turn round there: told the heading, it backs in instead.
    let mut map = VoxelGrid::new(DVec3::ZERO, 0.1, [40, 40, 1]).unwrap();
    map.fill_box(DVec3::new(2.0, 1.2, 0.0), DVec3::new(3.0, 1.7, 0.1));
    map.fill_box(DVec3::new(2.0, 2.4, 0.0), DVec3::new(3.0, 2.9, 0.1));
    map.fill_box(DVec3::new(3.0, 1.2, 0.0), DVec3::new(3.2, 2.9, 0.1));
    let p = NavProblem {
        map: Arc::new(map),
        forecast: Arc::new(ForecastSet::empty(0.0)),
        start_m: DVec3::new(0.85, 2.05, 0.05),
        start_t_s: 0.0,
        goal_m: DVec3::new(2.55, 2.05, 0.05),
        goal_tolerance_m: 0.05,
        robot_radius_m: 0.2,
        limits: KinematicLimits {
            max_speed_mps: 0.5,
            max_vertical_speed_mps: 0.0,
        },
        risk_threshold: 0.05,
    };
    let long = Footprint::rectangle(0.8, 0.3, 0.4);
    let planner = SpaceTimeAstar {
        body_limits: Some(robot_navigation::BodyLimits {
            forward_mps: 0.5,
            sideways_mps: 0.0,
            backward_mps: 0.5,
            turn_rate_rps: 1.5,
        }),
        response_s: 0.2,
        max_duration_s: 60.0,
        ..SpaceTimeAstar::default()
    };
    let out = std::f64::consts::PI;
    // Which way the robot faces on its last move (as a differential drive:
    // along it, or against it where it backs).
    let last_way = |plan: &robot_navigation::Trajectory3| {
        let w = &plan.waypoints;
        let d = w[w.len() - 1].position_m - w[w.len() - 2].position_m;
        d.y.atan2(d.x)
    };
    let nose_in = planner
        .plan_with_footprint(&p, (DVec3::ZERO, 0.0), None, Some(&long))
        .expect("a plan without the heading");
    assert!(
        last_way(&nose_in).cos() > 0.7,
        "without the heading it drives in"
    );
    let backed = planner
        .plan_to_pose(&p, (DVec3::ZERO, 0.0), None, Some((&long, Some(out))))
        .expect("a plan that ends facing out");
    // It moves into the bay (+x) on its last move, so to face out it backs.
    assert!(
        last_way(&backed).cos() > 0.7,
        "still enters the bay going +x"
    );
    assert!(
        !long.hits(&p.map, p.goal_m, out, 0.0),
        "the goal holds it facing out"
    );
    assert!(
        long.hits(&p.map, p.goal_m, std::f64::consts::FRAC_PI_2, 0.0),
        "the bay is too narrow to turn round in"
    );
    assert!(
        backed.waypoints.last().unwrap().t_s > nose_in.waypoints.last().unwrap().t_s,
        "turning round before the bay takes longer"
    );
    // And it says so: facing out (backing) on its way in.
    let (_, facing) = planner
        .plan_to_pose_facing(&p, (DVec3::ZERO, 0.0), None, Some((&long, Some(out))))
        .expect("the same plan, with its facing");
    assert_eq!(facing.len(), backed.waypoints.len());
    assert!(facing.last().unwrap().cos() < -0.7, "backs in: {facing:?}");
}

#[test]
fn a_long_robot_that_follows_its_plan_exactly_backs_the_whole_way_in() {
    // The bay above, planned for a body that follows its plan exactly
    // (`response_s` 0): it backs in over every move into the bay, not one.
    let mut map = VoxelGrid::new(DVec3::ZERO, 0.1, [40, 40, 1]).unwrap();
    map.fill_box(DVec3::new(2.0, 1.2, 0.0), DVec3::new(3.0, 1.7, 0.1));
    map.fill_box(DVec3::new(2.0, 2.4, 0.0), DVec3::new(3.0, 2.9, 0.1));
    map.fill_box(DVec3::new(3.0, 1.2, 0.0), DVec3::new(3.2, 2.9, 0.1));
    let p = NavProblem {
        map: Arc::new(map),
        forecast: Arc::new(ForecastSet::empty(0.0)),
        start_m: DVec3::new(0.85, 2.05, 0.05),
        start_t_s: 0.0,
        goal_m: DVec3::new(2.55, 2.05, 0.05),
        goal_tolerance_m: 0.05,
        robot_radius_m: 0.2,
        limits: KinematicLimits {
            max_speed_mps: 0.5,
            max_vertical_speed_mps: 0.0,
        },
        risk_threshold: 0.05,
    };
    let long = Footprint::rectangle(0.8, 0.3, 0.4);
    let planner = SpaceTimeAstar {
        body_limits: Some(robot_navigation::BodyLimits {
            forward_mps: 0.5,
            sideways_mps: 0.0,
            backward_mps: 0.5,
            turn_rate_rps: 1.5,
        }),
        max_duration_s: 60.0,
        ..SpaceTimeAstar::default()
    };
    let out = std::f64::consts::PI;
    let (plan, facing) = planner
        .plan_to_pose_facing(&p, (DVec3::ZERO, 0.0), None, Some((&long, Some(out))))
        .expect("a plan that ends facing out");
    let w = &plan.waypoints;
    // It turns round short of the mouth (x 2.0); every move after that,
    // the 0.8 m into the bay (x > 1.7), goes +x facing -x.
    let mut backed = 0;
    for i in 1..w.len() {
        let d = w[i].position_m - w[i - 1].position_m;
        if w[i].position_m.x > 1.7 && d.truncate().length() > 1e-9 {
            backed += 1;
            assert!(d.x > 0.0 && facing[i].cos() < -0.7, "move {i}: {facing:?}");
        }
    }
    assert!(backed >= 8, "backs {backed} moves");
    for (i, at) in w.iter().enumerate() {
        assert!(
            !long.hits(&p.map, at.position_m, facing[i], 0.0),
            "hits at {} facing {}",
            at.position_m,
            facing[i]
        );
    }
}

/// How the CrowdBot people stepped aside for Qolo, as robot-autonomy fits
/// it.
const ASIDE: StepAside = StepAside {
    strength_mps2: 8.0,
    range_m: 0.3,
    behind: 0.35,
    spring_per_s2: 2.0,
    max_speed_mps: 1.0,
    max_offset_m: 2.0,
};

/// Where a person who steps aside (`ASIDE`) for a robot on `traj` is,
/// every 0.01 s to the plan's end: (robot, person).
fn aside_walk(p: &NavProblem, traj: &robot_navigation::Trajectory3) -> Vec<(DVec3, DVec3)> {
    let a = ASIDE;
    let agent = &p.forecast.agents[0];
    let mode = &agent.modes[0];
    let (mut o, mut v) = (glam::DVec2::ZERO, glam::DVec2::ZERO);
    let (mut t, h) = (0.0, 0.01);
    let mut out = Vec::new();
    while t <= traj.end_t_s() {
        let robot = traj.position_at(t).unwrap();
        let at = mode.position_at(t).unwrap();
        let walk = (mode.position_at(t + 0.1).unwrap() - at).truncate() / 0.1;
        out.push((robot, at + o.extend(0.0)));
        let mut away = at.truncate() + o - robot.truncate();
        let d = away.length().max(1e-6);
        away /= d;
        let cos = if walk.length() > 1e-6 {
            -walk.dot(away) / walk.length()
        } else {
            1.0
        };
        let w = a.behind + (1.0 - a.behind) * 0.5 * (1.0 + cos);
        let push =
            a.strength_mps2 * ((p.robot_radius_m + agent.radius_m - d) / a.range_m).exp() * w;
        v += (away * push - o * a.spring_per_s2 - v * 2.0 * a.spring_per_s2.sqrt()) * h;
        v = v.clamp_length_max(a.max_speed_mps);
        o = (o + v * h).clamp_length_max(a.max_offset_m);
        t += h;
    }
    out
}

#[test]
fn a_robot_that_knows_people_step_aside_swerves_less_and_keeps_clear() {
    // In the open, a person walks head-on down the robot's line.
    let mut f = walker(0.0, 0.0);
    f.agents[0].modes[0].states[0].position_m = DVec3::new(9.0, 3.0, 1.0);
    f.agents[0].modes[0].states[0].velocity_mps = DVec3::new(-1.0, 0.0, 0.0);
    let mut p = problem(room(), f);
    p.limits.max_speed_mps = 1.0;
    p.limits.max_vertical_speed_mps = 0.0;
    let swerve = |traj: &robot_navigation::Trajectory3| {
        traj.waypoints
            .iter()
            .map(|w| (w.position_m.y - 3.0).abs())
            .fold(0.0, f64::max)
    };
    let plain = SpaceTimeAstar::default().plan(&p).unwrap();
    let aware = SpaceTimeAstar {
        step_aside: Some(ASIDE),
        ..SpaceTimeAstar::default()
    }
    .plan(&p)
    .unwrap();
    // Among people who do step aside, it never comes nearer than the two
    // radii.
    let nearest = aside_walk(&p, &aware)
        .iter()
        .map(|(r, a)| r.truncate().distance(a.truncate()))
        .fold(f64::INFINITY, f64::min);
    assert!(nearest > 0.4, "nearest {nearest}");
    // It leaves the person less of the way to make than one that takes
    // them to walk on regardless.
    assert!(
        swerve(&aware) < swerve(&plain) - 0.1,
        "{} vs {}",
        swerve(&aware),
        swerve(&plain)
    );
}
