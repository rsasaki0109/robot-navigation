//! Terrain in space *and* time: slope limits and predicted people together.
//!
//! [`TerrainSpaceTimeAstar`] searches `(height-field node, time)` with the
//! slope limits of [`crate::terrain`], walking time on slopes (Tobler) as the
//! duration of every move, a wait action, and the collision probability of a
//! [`robot_foresight::ForecastSet`] evaluated on the ground surface. On a
//! narrow ridge it waits at the one wide spot for an oncoming hiker instead
//! of meeting them where neither can step aside, something neither a
//! costmap nor a terrain planner without time can express.
//! [`RouteForecaster`] supplies such forecasts from known routes (trails,
//! corridors, lanes), and [`TimedTerrainCertifier`] checks the result.

use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap};
use std::hash::BuildHasherDefault;
use std::sync::Arc;

use glam::{DVec2, DVec3};
use robot_foresight::{
    AgentForecast, AgentTrack, Certificate, Certifier, ForecastSet, Forecaster, ForesightError,
    ProposalContext, Proposer, Provenance, TimedState, TrajectoryMode, WorldForecast,
};
use serde::{Deserialize, Serialize};

use crate::spacetime::CellHasher;
use crate::terrain::{terrain_profile, HeightField, TerrainPath, TerrainVehicle};

/// A terrain query with time and predicted agents.
#[derive(Clone, Debug)]
pub struct TimedTerrainProblem {
    /// The ground.
    pub field: Arc<HeightField>,
    /// Predicted agents on the ground.
    pub forecast: Arc<ForecastSet>,
    /// Start on the map (m).
    pub start_m: DVec2,
    /// Start time (s).
    pub start_t_s: f64,
    /// Goal on the map (m).
    pub goal_m: DVec2,
    /// Vehicle limits; its walking speed sets every move's duration.
    pub vehicle: TerrainVehicle,
    /// Robot bounding-sphere radius (m).
    pub robot_radius_m: f64,
    /// Largest acceptable collision probability at any instant.
    pub risk_threshold: f64,
    /// Longest plan considered (s after the start).
    pub max_duration_s: f64,
}

/// A path on the ground with a time for every point.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct TimedTerrainPath {
    /// Ground points (m).
    pub points: Vec<DVec3>,
    /// Absolute time of every point (s), non-decreasing.
    pub times_s: Vec<f64>,
}

impl TimedTerrainPath {
    /// Position at `t_s` (held before the start and after the end).
    #[must_use]
    pub fn position_at(&self, t_s: f64) -> Option<DVec3> {
        let first = *self.times_s.first()?;
        if t_s <= first {
            return self.points.first().copied();
        }
        let i = self.times_s.partition_point(|t| *t <= t_s);
        if i >= self.points.len() {
            return self.points.last().copied();
        }
        let (ta, tb) = (self.times_s[i - 1], self.times_s[i]);
        let u = if tb > ta { (t_s - ta) / (tb - ta) } else { 1.0 };
        Some(self.points[i - 1].lerp(self.points[i], u))
    }

    /// Arrival time (s).
    #[must_use]
    pub fn end_t_s(&self) -> f64 {
        self.times_s.last().copied().unwrap_or(0.0)
    }

    /// Total time spent waiting in place (s).
    #[must_use]
    pub fn wait_s(&self) -> f64 {
        self.points
            .windows(2)
            .zip(self.times_s.windows(2))
            .filter(|(p, _)| p[0].distance(p[1]) < 1e-9)
            .map(|(_, t)| t[1] - t[0])
            .fold(0.0, |a, b| a + b)
    }

    /// The untimed geometry.
    #[must_use]
    pub fn path(&self) -> TerrainPath {
        TerrainPath {
            points: self.points.clone(),
        }
    }
}

/// Space-time A* over the height field (see the module docs).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct TerrainSpaceTimeAstar {
    /// Duration of the wait action (s).
    pub wait_s: f64,
    /// Width of the time buckets used for duplicate detection (s).
    pub time_bucket_s: f64,
    /// Heuristic inflation (`>= 1`).
    pub heuristic_weight: f64,
    /// Expansion budget.
    pub max_expansions: usize,
    /// When no path keeps the predicted risk below the threshold, plan the
    /// path that exceeds it least instead of failing: every second spent at
    /// a collision probability `r` above the threshold costs
    /// `fallback_risk_weight_s * (r - threshold)` seconds more. 0 (the
    /// default) fails as before.
    #[serde(default)]
    pub fallback_risk_weight_s: f64,
    /// Reckon what is left of the way by the time it takes with nobody
    /// there, worked out from the goal first, not by the straight line at
    /// full speed: far fewer places to look at where the way goes round
    /// something or up a slope, so that a smaller `max_expansions` does.
    /// It takes one pass over the whole field first. `false` (the default):
    /// by the straight line.
    #[serde(default)]
    pub true_distance: bool,
}

impl Default for TerrainSpaceTimeAstar {
    fn default() -> Self {
        Self {
            wait_s: 2.0,
            time_bucket_s: 1.0,
            heuristic_weight: 1.2,
            max_expansions: 3_000_000,
            fallback_risk_weight_s: 0.0,
            true_distance: false,
        }
    }
}

const MOVES: [(i64, i64); 16] = [
    (1, 0),
    (-1, 0),
    (0, 1),
    (0, -1),
    (1, 1),
    (1, -1),
    (-1, 1),
    (-1, -1),
    (2, 1),
    (2, -1),
    (-2, 1),
    (-2, -1),
    (1, 2),
    (1, -2),
    (-1, 2),
    (-1, -2),
];

#[derive(Clone, Copy)]
struct Node {
    ix: usize,
    iy: usize,
    t_s: f64,
    g: f64,
    parent: Option<usize>,
    /// Still at the start itself, which is off the nodes: `ix`, `iy` is the
    /// nearest.
    off: bool,
    /// Predicted risk here, when above the threshold: only while escaping
    /// from a start that is already at risk; 0 otherwise.
    risk: f64,
}

/// A node's place in the order of the search: the cost to the goal, then the
/// most of it behind.
type Rank = (u64, Reverse<u64>);
/// Of one already expanded: before all others.
const CLOSED: Rank = (0, Reverse(u64::MAX));

/// How much the predicted risk may grow on one move while escaping from a
/// start already at risk.
const ESCAPE_TOLERANCE: f64 = 0.02;

/// Duration (s) and feasibility of the ground move `a -> b` for `v`.
fn move_time(field: &HeightField, v: &TerrainVehicle, a: DVec2, b: DVec2) -> Option<f64> {
    let len = a.distance(b);
    let side = {
        let h = (b - a) / len;
        DVec2::new(-h.y, h.x)
    };
    let n = (len / (0.5 * field.resolution_m())).ceil().max(1.0) as usize;
    let mut t = 0.0;
    let mut prev = field.height_at(a)?;
    for k in 1..=n {
        let (p0, p1) = (
            a.lerp(b, (k - 1) as f64 / n as f64),
            a.lerp(b, k as f64 / n as f64),
        );
        let z = field.height_at(p1)?;
        let h = len / n as f64;
        let pitch = ((z - prev) / h).atan();
        let roll = field.gradient_at(p0.lerp(p1, 0.5))?.dot(side).abs().atan();
        if pitch > v.max_climb_rad || -pitch > v.max_descent_rad || roll > v.max_roll_rad {
            return None;
        }
        t += h / v.walking_speed_mps((z - prev) / h);
        prev = z;
    }
    Some(t)
}

/// The time from every node to `goal` with nobody there (infinite: no way),
/// `iy * nx + ix`. Fills `times` with each move's, `16 * node + move`.
fn to_go(
    field: &HeightField,
    v: &TerrainVehicle,
    goal: (usize, usize),
    times: &mut [f64],
) -> Vec<f64> {
    let (nx, ny) = field.dims();
    let mut to_go = vec![f64::INFINITY; nx * ny];
    to_go[goal.1 * nx + goal.0] = 0.0;
    let mut open = BinaryHeap::from([Reverse((0u64, goal.1 * nx + goal.0))]);
    while let Some(Reverse((t, i))) = open.pop() {
        let t = f64::from_bits(t);
        if t > to_go[i] {
            continue;
        }
        let (ix, iy) = (i % nx, i / nx);
        for (m, (dx, dy)) in MOVES.into_iter().enumerate() {
            // Whoever comes here by this move.
            let (fx, fy) = (ix as i64 - dx, iy as i64 - dy);
            if fx < 0 || fy < 0 || fx >= nx as i64 || fy >= ny as i64 {
                continue;
            }
            let from = (fx as usize, fy as usize);
            let f = from.1 * nx + from.0;
            let dt = move_time(
                field,
                v,
                field.node_position(from.0, from.1),
                field.node_position(ix, iy),
            )
            .unwrap_or(f64::INFINITY);
            times[f * MOVES.len() + m] = dt;
            if t + dt < to_go[f] {
                to_go[f] = t + dt;
                open.push(Reverse(((t + dt).to_bits(), f)));
            }
        }
    }
    to_go
}

impl TerrainSpaceTimeAstar {
    /// Plans a timed ground path.
    ///
    /// # Errors
    ///
    /// Returns [`ForesightError::NoSolution`] when the start or goal is off
    /// the field, no safe path exists within `max_duration_s`, or the budget
    /// runs out. A start already at predicted risk is allowed: the path
    /// first escapes, its risk never growing, until it is below the
    /// threshold. With `fallback_risk_weight_s` above 0, when no safe path
    /// is found the least risky one is returned (see
    /// [`Self::plan_least_risk`]).
    pub fn plan(&self, p: &TimedTerrainProblem) -> Result<TimedTerrainPath, ForesightError> {
        match self.search(p, None) {
            Err(_) if self.fallback_risk_weight_s > 0.0 => {
                self.search(p, Some(self.fallback_risk_weight_s))
            }
            r => r,
        }
    }

    /// The path that least exceeds the risk threshold: no move is ruled
    /// out by the forecast, but every second at a collision probability `r`
    /// above the threshold costs `weight_s * (r - threshold)` seconds more.
    /// Its result need not pass [`TimedTerrainCertifier`].
    ///
    /// # Errors
    ///
    /// As [`Self::plan`], but never for risk.
    pub fn plan_least_risk(
        &self,
        p: &TimedTerrainProblem,
        weight_s: f64,
    ) -> Result<TimedTerrainPath, ForesightError> {
        self.search(p, Some(weight_s))
    }

    /// What following `path` costs (s): its time, and `weight_s * (r -
    /// threshold)` for every second at a collision probability `r` above
    /// the threshold, as in [`Self::plan_least_risk`].
    #[must_use]
    pub fn cost_s(p: &TimedTerrainProblem, path: &TimedTerrainPath, weight_s: f64) -> f64 {
        let (Some(&t0), t1) = (path.times_s.first(), path.end_t_s()) else {
            return 0.0;
        };
        let n = ((t1 - t0) / 0.1).ceil().max(1.0) as usize;
        let dt = (t1 - t0) / n as f64;
        let over: f64 = (1..=n)
            .filter_map(|k| {
                let t = t0 + k as f64 * dt;
                let q = path.position_at(t)?;
                let r = p.forecast.collision_probability(q, p.robot_radius_m, t);
                Some((r - p.risk_threshold).max(0.0))
            })
            .sum();
        t1 - t0 + weight_s * over * dt
    }

    /// [`Self::plan`] for a robot on its way: `kept`, the rest of the plan
    /// it follows, unless the new one costs over `gain_s` less
    /// ([`Self::cost_s`], at `weight_s`). Planned from scratch each time, a
    /// robot with someone coming may turn between going back and going on
    /// until there is time for neither. A `kept` that ends elsewhere than
    /// the goal is not kept.
    ///
    /// # Errors
    ///
    /// As [`Self::plan`], when there is nothing to keep either.
    pub fn plan_on(
        &self,
        p: &TimedTerrainProblem,
        kept: TimedTerrainPath,
        weight_s: f64,
        gain_s: f64,
    ) -> Result<TimedTerrainPath, ForesightError> {
        let new = self.plan(p);
        let there = kept
            .points
            .last()
            .is_some_and(|e| e.truncate().distance(p.goal_m) <= p.field.resolution_m());
        if !there {
            return new;
        }
        match new {
            Ok(new)
                if Self::cost_s(p, &new, weight_s) + gain_s < Self::cost_s(p, &kept, weight_s) =>
            {
                Ok(new)
            }
            _ => Ok(kept),
        }
    }

    /// The search: with `soft`, risk is a cost of that weight, not a limit.
    #[allow(clippy::too_many_lines)]
    fn search(
        &self,
        p: &TimedTerrainProblem,
        soft: Option<f64>,
    ) -> Result<TimedTerrainPath, ForesightError> {
        let field = &p.field;
        let (nx, ny) = field.dims();
        let none = |m: &str| ForesightError::NoSolution(m.into());
        let start = field
            .nearest_node(p.start_m)
            .ok_or_else(|| none("start is off the height field"))?;
        let goal = field
            .nearest_node(p.goal_m)
            .ok_or_else(|| none("goal is off the height field"))?;
        let surface = |ix: usize, iy: usize| {
            field
                .node_position(ix, iy)
                .extend(field.node_height(ix, iy))
        };
        // The path begins where the robot is, not at the node nearest to it.
        let begin = field
            .surface_point(p.start_m)
            .filter(|b| b.truncate().distance(field.node_position(start.0, start.1)) > 1e-6);
        let place_of = |n: &Node| match begin {
            Some(b) if n.off => b,
            _ => surface(n.ix, n.iy),
        };
        let risk = |q: DVec3, t: f64| p.forecast.collision_probability(q, p.robot_radius_m, t);
        // A start already at risk (someone is closing in, or the forecast
        // changed under the robot) is not a dead end: the robot may move,
        // or wait, while the risk does not grow, until it is below the
        // threshold again.
        let start_risk = risk(
            begin.unwrap_or_else(|| surface(start.0, start.1)),
            p.start_t_s,
        );
        let start_risk = if soft.is_none() && start_risk > p.risk_threshold {
            start_risk
        } else {
            0.0
        };
        let speed = p.vehicle.peak_walking_speed_mps();
        // Each move's time, once worked out (NaN before; infinite: no way):
        // a search comes to every place at many times.
        let mut times = vec![f64::NAN; nx * ny * MOVES.len()];
        let to_go = if self.true_distance {
            to_go(field, &p.vehicle, goal, &mut times)
        } else {
            Vec::new()
        };
        let h = |ix: usize, iy: usize| {
            if let Some(t) = to_go.get(iy * nx + ix) {
                return self.heuristic_weight.max(1.0) * t;
            }
            self.heuristic_weight.max(1.0)
                * field
                    .node_position(ix, iy)
                    .distance(field.node_position(goal.0, goal.1))
                / speed
        };
        let t_max = p.start_t_s + p.max_duration_s;
        let bucket = |t: f64| ((t - p.start_t_s) / self.time_bucket_s).round() as i64;
        // Waiting at the start, off the nodes, is a place of its own.
        let key = |ix: usize, iy: usize, off: bool, b: i64| (ix + usize::from(off) * nx, iy, b);
        let mut nodes = vec![Node {
            ix: start.0,
            iy: start.1,
            t_s: p.start_t_s,
            g: 0.0,
            parent: None,
            off: begin.is_some(),
            risk: start_risk,
        }];
        let mut open = BinaryHeap::new();
        open.push(Reverse((
            h(start.0, start.1).to_bits(),
            Reverse(0u64),
            0usize,
        )));
        // The rank in `open` of the first to reach each place and time, the
        // first of all once expanded: one that comes later would only be
        // popped after it, and dropped.
        let mut reached: HashMap<(usize, usize, i64), Rank, BuildHasherDefault<CellHasher>> =
            HashMap::default();
        let mut expansions = 0usize;
        while let Some(Reverse((_, _, i))) = open.pop() {
            let n = nodes[i];
            if reached.insert(key(n.ix, n.iy, n.off, bucket(n.t_s)), CLOSED) == Some(CLOSED) {
                continue;
            }
            if (n.ix, n.iy) == goal && !n.off && n.risk == 0.0 {
                return Ok(Self::reconstruct(&nodes, i, place_of));
            }
            expansions += 1;
            if expansions > self.max_expansions {
                return Err(none("expansion budget exhausted"));
            }
            let here = place_of(&n);
            let mut succ = vec![(n.ix, n.iy, n.off, self.wait_s)];
            if n.off {
                // On to the nearest node, however steep the ground under it
                // (it may stand where no move is allowed), or past it.
                let at = here.truncate();
                let to = field.node_position(n.ix, n.iy);
                let dt = move_time(field, &p.vehicle, at, to)
                    .unwrap_or_else(|| at.distance(to) / p.vehicle.flat_speed_mps);
                succ.push((n.ix, n.iy, false, dt));
            }
            for (m, (dx, dy)) in MOVES.into_iter().enumerate() {
                let (cx, cy) = (n.ix as i64 + dx, n.iy as i64 + dy);
                if cx < 0 || cy < 0 || cx >= nx as i64 || cy >= ny as i64 {
                    continue;
                }
                let (cx, cy) = (cx as usize, cy as usize);
                if n.off {
                    let to = field.node_position(cx, cy);
                    if let Some(dt) = move_time(field, &p.vehicle, here.truncate(), to) {
                        succ.push((cx, cy, false, dt));
                    }
                    continue;
                }
                let dt = &mut times[(n.iy * nx + n.ix) * MOVES.len() + m];
                if dt.is_nan() {
                    let to = field.node_position(cx, cy);
                    *dt =
                        move_time(field, &p.vehicle, here.truncate(), to).unwrap_or(f64::INFINITY);
                }
                if dt.is_finite() {
                    succ.push((cx, cy, false, *dt));
                }
            }
            for (cx, cy, off, dt) in succ {
                let t = n.t_s + dt;
                if t > t_max {
                    continue;
                }
                let place = key(cx, cy, off, bucket(t));
                let h = h(cx, cy);
                if h.is_infinite() {
                    continue; // No way on from there.
                }
                let rank = |g: f64| ((g + h).to_bits(), Reverse(g.to_bits()));
                let first = reached.get(&place).copied();
                // A move costs at least its time: some need no look at the risk.
                if first.is_some_and(|r| r <= rank(n.g + dt)) {
                    continue;
                }
                let there = if off { here } else { surface(cx, cy) };
                // Risk along the move every 0.25 s or less (the certifier's
                // rate); while escaping, it may not grow (beyond a 0.02
                // tolerance: near contact it saturates at 1).
                let k = (dt / 0.25).ceil().max(1.0) as usize;
                let along = |j: usize| {
                    let u = j as f64 / k as f64;
                    risk(here.lerp(there, u), n.t_s + u * dt)
                };
                let mut cost = dt;
                if let Some(w) = soft {
                    cost += w
                        * (1..=k)
                            .map(|j| (along(j) - p.risk_threshold).max(0.0))
                            .sum::<f64>()
                        * dt
                        / k as f64;
                } else {
                    let allowed = if n.risk > 0.0 {
                        (n.risk + ESCAPE_TOLERANCE).min(1.0)
                    } else {
                        p.risk_threshold
                    };
                    // The end first: most that are at risk are so there.
                    if (1..=k).rev().any(|j| along(j) > allowed) {
                        continue;
                    }
                }
                let r_end = if n.risk > 0.0 {
                    let r = risk(there, t);
                    if r > p.risk_threshold {
                        r.min(n.risk)
                    } else {
                        0.0
                    }
                } else {
                    0.0
                };
                let g = n.g + cost;
                let rank = rank(g);
                if first.is_some_and(|r| r <= rank) {
                    continue;
                }
                reached.insert(place, rank);
                nodes.push(Node {
                    ix: cx,
                    iy: cy,
                    t_s: t,
                    g,
                    parent: Some(i),
                    off,
                    risk: r_end,
                });
                open.push(Reverse((rank.0, rank.1, nodes.len() - 1)));
            }
        }
        Err(none("no safe path within the time limit"))
    }

    fn reconstruct(
        nodes: &[Node],
        goal: usize,
        place_of: impl Fn(&Node) -> DVec3,
    ) -> TimedTerrainPath {
        let mut rev = Vec::new();
        let mut cur = Some(goal);
        while let Some(i) = cur {
            let n = nodes[i];
            rev.push((place_of(&n), n.t_s));
            cur = n.parent;
        }
        rev.reverse();
        TimedTerrainPath {
            points: rev.iter().map(|r| r.0).collect(),
            times_s: rev.iter().map(|r| r.1).collect(),
        }
    }
}

impl Proposer<TimedTerrainProblem, TimedTerrainPath> for TerrainSpaceTimeAstar {
    fn name(&self) -> &str {
        "terrain_spacetime_astar"
    }

    fn provenance(&self) -> Provenance {
        Provenance::classical("terrain_spacetime_astar")
    }

    fn propose(
        &self,
        problem: &TimedTerrainProblem,
        _ctx: &mut ProposalContext,
    ) -> Result<Vec<TimedTerrainPath>, ForesightError> {
        Ok(vec![self.plan(problem)?])
    }
}

/// `forecast` with everyone who walks (the upright capsules) kept on the
/// ground of `field`: a straight-line forecast made on a loft or a landing
/// goes on level over the stairs, where a planner would see room to pass
/// underneath. Each mode is sampled every `step_s` to the forecast's
/// horizon, as high above the ground as it starts. Ground steeper than
/// 45 degrees from the last (a wall, an edge) is not walked onto: the height
/// stays until there is ground in reach again.
#[must_use]
pub fn forecast_on_ground(forecast: &ForecastSet, field: &HeightField, step_s: f64) -> ForecastSet {
    let mut out = forecast.clone();
    let n = (forecast.horizon_s / step_s).ceil().max(1.0) as usize;
    for agent in out.agents.iter_mut().filter(|a| a.half_height_m > 0.0) {
        for mode in &mut agent.modes {
            let Some(first) = mode.states.first().copied() else {
                continue;
            };
            let Some(ground) = field.height_at(first.position_m.truncate()) else {
                continue;
            };
            let above = first.position_m.z - ground;
            let (mut z, mut since) = (ground, 0.0);
            let mut last = first.position_m.truncate();
            let mut states = vec![first];
            // Finer than the states, not to miss an edge between two.
            for k in 1..=4 * n {
                let t = first.t_s + k as f64 * step_s / 4.0;
                let Some(p) = mode.position_at(t) else { break };
                let p = p.truncate();
                since += p.distance(last);
                last = p;
                if let Some(g) = field.height_at(p) {
                    if (g - z).abs() <= since + 1e-6 {
                        (z, since) = (g, 0.0);
                    }
                }
                if k % 4 == 0 {
                    states.push(TimedState {
                        t_s: t,
                        position_m: p.extend(z + above),
                        velocity_mps: DVec3::ZERO,
                    });
                }
            }
            for k in 0..states.len() - 1 {
                states[k].velocity_mps = (states[k + 1].position_m - states[k].position_m) / step_s;
            }
            if let [.., a, b] = states.as_mut_slice() {
                b.velocity_mps = a.velocity_mps.truncate().extend(0.0);
            }
            mode.states = states;
        }
    }
    out
}

/// Rejects a timed ground path that exceeds the vehicle's slope limits,
/// moves faster than it can walk, or passes a predicted agent above the risk
/// threshold (sampled every `sample_dt_s`). The margin is the smallest
/// clearance to the agents' modal positions (m).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct TimedTerrainCertifier {
    /// Sampling interval (s).
    pub sample_dt_s: f64,
}

impl Default for TimedTerrainCertifier {
    fn default() -> Self {
        Self { sample_dt_s: 0.25 }
    }
}

impl Certifier<TimedTerrainProblem, TimedTerrainPath> for TimedTerrainCertifier {
    fn name(&self) -> &str {
        "timed_terrain_certifier"
    }

    fn certify(&self, p: &TimedTerrainProblem, s: &TimedTerrainPath) -> Certificate {
        let reject = |r: String, t: Option<f64>| Certificate::Rejected {
            reason: r,
            at_time_s: t,
        };
        if s.points.len() != s.times_s.len() || s.points.is_empty() {
            return reject("malformed path".into(), None);
        }
        if !terrain_profile(&p.field, &p.vehicle, &s.path()).within(&p.vehicle) {
            return reject("exceeds slope limits".into(), None);
        }
        for (pt, tt) in s.points.windows(2).zip(s.times_s.windows(2)) {
            let (a, b) = (pt[0].truncate(), pt[1].truncate());
            if a.distance(b) > 1e-9 {
                match move_time(&p.field, &p.vehicle, a, b) {
                    Some(need) if tt[1] - tt[0] + 1e-6 >= need => {}
                    _ => return reject("faster than the vehicle can walk".into(), Some(tt[0])),
                }
            }
        }
        let (t0, t1) = (s.times_s[0], s.end_t_s());
        let n = ((t1 - t0) / self.sample_dt_s).ceil() as usize;
        let mut margin = f64::INFINITY;
        for k in 0..=n {
            let t = (t0 + k as f64 * self.sample_dt_s).min(t1);
            let Some(q) = s.position_at(t) else { break };
            if p.forecast.collision_probability(q, p.robot_radius_m, t) > p.risk_threshold {
                return reject("predicted collision risk above threshold".into(), Some(t));
            }
            margin = margin.min(p.forecast.clearance(q, p.robot_radius_m, t));
        }
        Certificate::Certified { margin }
    }
}

/// Classical forecaster for agents that keep to known routes (trails,
/// corridors, lanes): each track is projected onto the nearest route and
/// rolled along it, in the direction it is moving, at its observed speed.
/// Tracks far from every route fall back to constant velocity. Where
/// several routes are as near as the nearest (within `tie_m`), as on the
/// shared trunk before a fork, there is one equally likely mode per branch.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RouteForecaster {
    /// Routes as polylines (m).
    pub routes: Vec<Vec<DVec3>>,
    /// A track farther than this from every route is not on a route (m).
    pub snap_m: f64,
    /// Spacing of the forecast states (s).
    pub dt_s: f64,
    /// Position standard deviation at the forecast time (m).
    pub sigma0_m: f64,
    /// Standard deviation growth per second of lookahead (m/s).
    pub sigma_growth_mps: f64,
    /// Routes whose nearest point is within this of the nearest route's
    /// are equally likely: where routes share a trunk and then fork, an
    /// agent on the trunk gets one mode per branch (m).
    pub tie_m: f64,
}

impl RouteForecaster {
    /// Routes with default uncertainty (5 cm, growing 5 cm/s) and a 3 m snap.
    #[must_use]
    pub fn new(routes: Vec<Vec<DVec3>>) -> Self {
        Self {
            routes,
            snap_m: 3.0,
            dt_s: 0.5,
            sigma0_m: 0.05,
            sigma_growth_mps: 0.05,
            tie_m: 0.25,
        }
    }

    /// Nearest point on each route: (route, segment, fraction, distance).
    fn project_each(&self, p: DVec3) -> Vec<(usize, usize, f64, f64)> {
        let mut out = Vec::new();
        for (r, route) in self.routes.iter().enumerate() {
            let mut best: Option<(usize, usize, f64, f64)> = None;
            for (s, w) in route.windows(2).enumerate() {
                let d = w[1] - w[0];
                let u = if d.length_squared() > 0.0 {
                    ((p - w[0]).dot(d) / d.length_squared()).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let dist = p.distance(w[0] + d * u);
                if best.is_none_or(|b| dist < b.3) {
                    best = Some((r, s, u, dist));
                }
            }
            out.extend(best);
        }
        out
    }

    /// Positions `speed * tau` further along route `r` from (segment, fraction),
    /// forwards or backwards; held at the route's ends.
    fn walk(&self, r: usize, seg: usize, u: f64, forward: bool, dist: f64) -> DVec3 {
        let route = &self.routes[r];
        let (mut seg, mut u, mut left) = (seg, u, dist);
        loop {
            let (a, b) = (route[seg], route[seg + 1]);
            let len = a.distance(b);
            let room = if forward { (1.0 - u) * len } else { u * len };
            if left <= room {
                let du = if len > 0.0 { left / len } else { 0.0 };
                return a.lerp(b, if forward { u + du } else { u - du });
            }
            left -= room;
            if forward {
                if seg + 2 >= route.len() {
                    return b;
                }
                seg += 1;
                u = 0.0;
            } else {
                if seg == 0 {
                    return a;
                }
                seg -= 1;
                u = 1.0;
            }
        }
    }
}

impl Forecaster for RouteForecaster {
    fn provenance(&self) -> Provenance {
        Provenance::classical("route_following")
    }

    fn forecast(
        &self,
        tracks: &[AgentTrack],
        now_s: f64,
        horizon_s: f64,
    ) -> Result<ForecastSet, ForesightError> {
        if !(now_s.is_finite() && horizon_s.is_finite() && horizon_s >= 0.0 && self.dt_s > 0.0) {
            return Err(ForesightError::InvalidConfig("forecast times".into()));
        }
        let steps = (horizon_s / self.dt_s).ceil() as usize;
        let mut agents = Vec::with_capacity(tracks.len());
        for track in tracks {
            let last = *track
                .history
                .last()
                .ok_or_else(|| ForesightError::InvalidInput(format!("track {}", track.agent_id)))?;
            let v = track.velocity_estimate().unwrap_or(DVec3::ZERO);
            let speed = v.length();
            let near = self.project_each(last.position_m);
            let best = near.iter().map(|n| n.3).fold(f64::INFINITY, f64::min);
            // One mode per route the agent could be on, in route order.
            let mut on: Vec<(usize, usize, f64)> = Vec::new();
            for &(r, s, u, d) in &near {
                if d <= self.snap_m && d <= best + self.tie_m && speed > 1e-6 {
                    on.push((r, s, u));
                }
            }
            let rollout = |route: Option<(usize, usize, f64)>| -> Vec<TimedState> {
                (0..=steps)
                    .map(|k| {
                        let tau = (k as f64 * self.dt_s).min(horizon_s);
                        let ahead = now_s - last.t_s + tau;
                        let position_m = match route {
                            Some((r, s, u)) => {
                                let w = &self.routes[r];
                                let forward = v.dot(w[s + 1] - w[s]) >= 0.0;
                                self.walk(r, s, u, forward, speed * ahead)
                            }
                            None => last.position_m + v * ahead,
                        };
                        TimedState {
                            t_s: now_s + tau,
                            position_m,
                            velocity_mps: DVec3::ZERO,
                        }
                    })
                    .collect()
            };
            let mut modes: Vec<TrajectoryMode> = Vec::new();
            for route in &on {
                let states = rollout(Some(*route));
                // Routes that share this stretch ahead give the same mode.
                if !modes.iter().any(|m| {
                    m.states.last().map(|s| s.position_m) == states.last().map(|s| s.position_m)
                }) {
                    modes.push(TrajectoryMode {
                        probability: 1.0,
                        states,
                    });
                }
            }
            if modes.is_empty() {
                modes.push(TrajectoryMode {
                    probability: 1.0,
                    states: rollout(None),
                });
            }
            let share = 1.0 / modes.len() as f64;
            for m in &mut modes {
                m.probability = share;
            }
            agents.push(AgentForecast {
                agent_id: track.agent_id,
                radius_m: track.radius_m,
                half_height_m: 0.0,
                sigma0_m: self.sigma0_m,
                sigma_growth_mps: self.sigma_growth_mps,
                modes,
            });
        }
        Ok(ForecastSet {
            created_at_s: now_s,
            horizon_s,
            agents,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flat() -> Arc<HeightField> {
        Arc::new(HeightField::from_fn(DVec2::ZERO, 1.0, 41, 11, |_| 0.0).unwrap())
    }

    fn problem(forecast: ForecastSet) -> TimedTerrainProblem {
        TimedTerrainProblem {
            field: flat(),
            forecast: Arc::new(forecast),
            start_m: DVec2::new(2.0, 5.0),
            start_t_s: 0.0,
            goal_m: DVec2::new(38.0, 5.0),
            vehicle: TerrainVehicle::legged(),
            robot_radius_m: 0.3,
            risk_threshold: 0.05,
            max_duration_s: 200.0,
        }
    }

    #[test]
    fn plans_and_certifies_on_empty_ground() {
        let p = problem(ForecastSet::empty(0.0));
        let path = TerrainSpaceTimeAstar::default().plan(&p).unwrap();
        assert!(TimedTerrainCertifier::default()
            .certify(&p, &path)
            .is_certified());
        assert!(path.wait_s() < 1e-9);
        // Flat ground at Tobler's flat speed (1 m/s for the legged preset).
        assert!((path.end_t_s() - 36.0).abs() < 4.0, "{}", path.end_t_s());
    }

    #[test]
    fn begins_where_the_robot_is_and_not_at_the_nearest_node() {
        let mut p = problem(ForecastSet::empty(0.0));
        p.start_m = DVec2::new(2.4, 5.3);
        let path = TerrainSpaceTimeAstar::default().plan(&p).unwrap();
        assert!(path.points[0].distance(DVec3::new(2.4, 5.3, 0.0)) < 1e-9);
        assert!(TimedTerrainCertifier::default()
            .certify(&p, &path)
            .is_certified());
        // Forwards from there, not back to the node at (2, 5) first.
        assert!(path.points[1].x > 2.4);
        assert!(path.wait_s() < 1e-9);
    }

    #[test]
    fn a_forecast_goes_down_the_ramp_and_not_through_the_edge() {
        // A loft 1 m up from x = 6, a ramp to it from x = 3 where y < 2.
        let field = HeightField::from_fn(DVec2::ZERO, 0.1, 101, 41, |p| {
            if p.x >= 6.0 {
                1.0
            } else if p.x > 3.0 && p.y < 2.0 {
                (p.x - 3.0) / 3.0
            } else {
                0.0
            }
        })
        .unwrap();
        let walker = |y: f64| AgentForecast {
            agent_id: 1,
            radius_m: 0.25,
            half_height_m: 0.6,
            sigma0_m: 0.05,
            sigma_growth_mps: 0.0,
            modes: vec![TrajectoryMode {
                probability: 1.0,
                states: vec![TimedState {
                    t_s: 5.0,
                    position_m: DVec3::new(7.0, y, 1.85),
                    velocity_mps: DVec3::new(-1.0, 0.0, 0.0),
                }],
            }],
        };
        let level = ForecastSet {
            created_at_s: 5.0,
            horizon_s: 6.0,
            agents: vec![walker(1.0), walker(3.0)],
        };
        let f = forecast_on_ground(&level, &field, 0.25);
        let at = |i: usize, t: f64| f.agents[i].modes[0].position_at(t).unwrap();
        // Down the ramp with the ground, then level on the floor.
        assert!((at(0, 5.0).z - 1.85).abs() < 1e-9);
        assert!(at(0, 7.5).distance(DVec3::new(4.5, 1.0, 1.35)) < 1e-6);
        assert!((at(0, 10.5).z - 0.85).abs() < 1e-6);
        // Over the edge there is no way down at once.
        assert!((at(1, 6.5).z - 1.85).abs() < 1e-6);
        // Near its foot, there is no room for a robot under them any more.
        let robot = DVec3::new(3.3, 1.0, 0.4);
        assert!(level.agents[0].collision_probability(5.0, robot, 0.3, 8.7) < 1e-6);
        assert!(f.agents[0].collision_probability(5.0, robot, 0.3, 8.7) > 0.99);
    }

    #[test]
    fn keeps_its_plan_unless_a_new_one_is_better() {
        let planner = TerrainSpaceTimeAstar::default();
        let p = problem(ForecastSet::empty(0.0));
        // On its way at half the pace (stood 10 s first), and ending there.
        let at = |x: f64, t: f64| (DVec3::new(x, 5.0, 0.0), t);
        let path = |q: &[(DVec3, f64)]| TimedTerrainPath {
            points: q.iter().map(|q| q.0).collect(),
            times_s: q.iter().map(|q| q.1).collect(),
        };
        let slow = path(&[at(2.0, 0.0), at(2.0, 10.0), at(38.0, 46.0)]);
        let cost = TerrainSpaceTimeAstar::cost_s;
        assert!((cost(&p, &slow, 50.0) - 46.0).abs() < 1e-9);
        // 10 s better is worth it at a gain of 1 s, not at 20 s.
        let on = |gain| planner.plan_on(&p, slow.clone(), 50.0, gain).unwrap();
        assert!(on(1.0).end_t_s() < 40.0);
        assert_eq!(on(20.0), slow);
        // Nothing to keep, or one that ends elsewhere: a new plan.
        let short = path(&[at(2.0, 0.0), at(20.0, 18.0)]);
        for kept in [TimedTerrainPath::default(), short] {
            let new = planner.plan_on(&p, kept, 50.0, 20.0).unwrap();
            assert!((new.points.last().unwrap().x - 38.0).abs() < 1e-9);
        }
    }

    #[test]
    fn escapes_from_a_start_already_at_risk() {
        // Someone 0.4 m ahead, walking straight through the start at 1 m/s.
        let walker = AgentForecast {
            agent_id: 1,
            radius_m: 0.3,
            half_height_m: 0.0,
            sigma0_m: 0.05,
            sigma_growth_mps: 0.0,
            modes: vec![TrajectoryMode {
                probability: 1.0,
                states: (0..=80)
                    .map(|k| {
                        let t = 0.25 * f64::from(k);
                        TimedState {
                            t_s: t,
                            position_m: DVec3::new(2.4 - t, 5.0, 0.0),
                            velocity_mps: DVec3::new(-1.0, 0.0, 0.0),
                        }
                    })
                    .collect(),
            }],
        };
        let p = problem(ForecastSet {
            created_at_s: 0.0,
            horizon_s: 20.0,
            agents: vec![walker],
        });
        let start_risk = p
            .forecast
            .collision_probability(DVec3::new(2.0, 5.0, 0.0), 0.3, 0.0);
        assert!(start_risk > p.risk_threshold, "{start_risk}");
        let path = TerrainSpaceTimeAstar::default().plan(&p).unwrap();
        // It gets there, its risk never growing (within the tolerance)
        // until it is clear, and clear from then on.
        assert!(path.points.last().unwrap().truncate().distance(p.goal_m) < 1.0);
        let mut worst = start_risk;
        let mut clear = false;
        for (q, t) in path.points.iter().zip(&path.times_s) {
            let r = p.forecast.collision_probability(*q, 0.3, *t);
            if clear {
                assert!(r <= p.risk_threshold, "{r} at {t} after clearing");
            } else {
                assert!(
                    r <= (worst + ESCAPE_TOLERANCE).min(1.0) + 1e-9,
                    "{r} at {t}"
                );
                worst = worst.min(r);
                clear = r <= p.risk_threshold;
            }
        }
        assert!(clear);
    }

    #[test]
    fn route_forecaster_splits_at_a_fork() {
        let left = vec![
            DVec3::ZERO,
            DVec3::new(10.0, 0.0, 0.0),
            DVec3::new(10.0, 10.0, 0.0),
        ];
        let right = vec![
            DVec3::ZERO,
            DVec3::new(10.0, 0.0, 0.0),
            DVec3::new(10.0, -10.0, 0.0),
        ];
        let f = RouteForecaster::new(vec![left, right]);
        let track = |x: f64, y: f64, dx: f64, dy: f64| AgentTrack {
            agent_id: 1,
            radius_m: 0.3,
            history: vec![
                TimedState {
                    t_s: -1.0,
                    position_m: DVec3::new(x - dx, y - dy, 0.0),
                    velocity_mps: DVec3::ZERO,
                },
                TimedState {
                    t_s: 0.0,
                    position_m: DVec3::new(x, y, 0.0),
                    velocity_mps: DVec3::ZERO,
                },
            ],
        };
        // On the shared trunk: one mode per branch, equally likely.
        let set = f.forecast(&[track(5.0, 0.0, 1.0, 0.0)], 0.0, 10.0).unwrap();
        let modes = &set.agents[0].modes;
        assert_eq!(modes.len(), 2);
        assert!((modes[0].probability - 0.5).abs() < 1e-12);
        let ends: Vec<DVec3> = modes.iter().map(|m| m.position_at(10.0).unwrap()).collect();
        assert!(ends[0].y > 4.0 && ends[1].y < -4.0, "{ends:?}");
        // Past the fork, on one branch: one mode.
        let set = f.forecast(&[track(10.0, 3.0, 0.0, 1.0)], 0.0, 5.0).unwrap();
        assert_eq!(set.agents[0].modes.len(), 1);
    }

    #[test]
    fn route_forecaster_follows_a_bend() {
        let route = vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(10.0, 0.0, 0.0),
            DVec3::new(10.0, 10.0, 0.0),
        ];
        let f = RouteForecaster::new(vec![route]);
        let track = AgentTrack {
            agent_id: 1,
            radius_m: 0.3,
            history: vec![
                TimedState {
                    t_s: -1.0,
                    position_m: DVec3::new(7.0, 0.0, 0.0),
                    velocity_mps: DVec3::ZERO,
                },
                TimedState {
                    t_s: 0.0,
                    position_m: DVec3::new(8.0, 0.0, 0.0),
                    velocity_mps: DVec3::ZERO,
                },
            ],
        };
        let set = f.forecast(&[track], 0.0, 20.0).unwrap();
        let at = set.agents[0].modes[0].position_at(5.0).unwrap();
        assert!(at.distance(DVec3::new(10.0, 3.0, 0.0)) < 1e-9, "{at}");
        // Held at the end of the route.
        assert!(
            set.agents[0].modes[0]
                .position_at(30.0)
                .unwrap()
                .distance(DVec3::new(10.0, 10.0, 0.0))
                < 1e-9
        );
    }

    #[test]
    fn least_risk_when_no_safe_path() {
        // Someone stands across the only way, wider than the field's
        // detour, for longer than the plan may take: no safe path.
        let forecast = ForecastSet {
            created_at_s: 0.0,
            horizon_s: 1000.0,
            agents: vec![AgentForecast {
                agent_id: 1,
                radius_m: 40.0,
                half_height_m: 0.0,
                sigma0_m: 0.0,
                sigma_growth_mps: 0.0,
                modes: vec![TrajectoryMode {
                    probability: 1.0,
                    states: vec![
                        TimedState {
                            t_s: 0.0,
                            position_m: DVec3::new(20.0, 5.0, 0.0),
                            velocity_mps: DVec3::ZERO,
                        },
                        TimedState {
                            t_s: 1000.0,
                            position_m: DVec3::new(20.0, 5.0, 0.0),
                            velocity_mps: DVec3::ZERO,
                        },
                    ],
                }],
            }],
        };
        let mut p = problem(forecast);
        p.max_duration_s = 60.0;
        let strict = TerrainSpaceTimeAstar::default();
        assert!(strict.plan(&p).is_err());
        let path = TerrainSpaceTimeAstar {
            fallback_risk_weight_s: 100.0,
            ..strict
        }
        .plan(&p)
        .unwrap();
        // It gets there, and does not dawdle in the risk.
        let end = *path.points.last().unwrap();
        assert!(end.truncate().distance(p.goal_m) < 1.0, "{end}");
        assert!(path.end_t_s() < 60.0);
        assert!(!TimedTerrainCertifier::default()
            .certify(&p, &path)
            .is_certified());
    }

    #[test]
    fn the_true_distance_needs_fewer_expansions_round_a_wall() {
        // A wall too steep to climb between start and goal, open at one end.
        let field = Arc::new(
            HeightField::from_fn(DVec2::ZERO, 1.0, 41, 41, |p| {
                if (p.x - 20.0).abs() < 1.5 && p.y < 35.0 {
                    20.0
                } else {
                    0.0
                }
            })
            .unwrap(),
        );
        let p = TimedTerrainProblem {
            field,
            start_m: DVec2::new(5.0, 5.0),
            goal_m: DVec2::new(35.0, 5.0),
            ..problem(ForecastSet::empty(0.0))
        };
        let straight = TerrainSpaceTimeAstar::default();
        let round = TerrainSpaceTimeAstar {
            true_distance: true,
            ..straight
        };
        let (a, b) = (straight.plan(&p).unwrap(), round.plan(&p).unwrap());
        assert!(TimedTerrainCertifier::default()
            .certify(&p, &b)
            .is_certified());
        // Neither is more than the heuristic's weight longer than the best.
        assert!(b.end_t_s() <= 1.2 * a.end_t_s() + 1e-9);
        let few = |s: TerrainSpaceTimeAstar| TerrainSpaceTimeAstar {
            max_expansions: 200,
            ..s
        };
        assert!(few(straight).plan(&p).is_err());
        assert!(few(round).plan(&p).is_ok());
        // And without any way there it says so at once.
        let shut = TimedTerrainProblem {
            field: Arc::new(
                HeightField::from_fn(DVec2::ZERO, 1.0, 41, 41, |p| {
                    if (p.x - 20.0).abs() < 1.5 {
                        20.0
                    } else {
                        0.0
                    }
                })
                .unwrap(),
            ),
            ..p
        };
        assert!(few(round).plan(&shut).is_err());
    }

    #[test]
    fn waits_for_an_agent_crossing_the_path() {
        // Someone stands on the path at x = 20 until t = 30 s, then leaves.
        let still = |t_s, y| TimedState {
            t_s,
            position_m: DVec3::new(20.0, y, 0.0),
            velocity_mps: DVec3::ZERO,
        };
        let forecast = ForecastSet {
            created_at_s: 0.0,
            horizon_s: 60.0,
            agents: vec![AgentForecast {
                agent_id: 1,
                radius_m: 6.0,
                half_height_m: 0.0,
                sigma0_m: 0.0,
                sigma_growth_mps: 0.0,
                modes: vec![TrajectoryMode {
                    probability: 1.0,
                    states: vec![still(0.0, 5.0), still(30.0, 5.0), still(31.0, 30.0)],
                }],
            }],
        };
        let p = problem(forecast);
        let path = TerrainSpaceTimeAstar::default().plan(&p).unwrap();
        assert!(TimedTerrainCertifier::default()
            .certify(&p, &path)
            .is_certified());
        assert!(path.end_t_s() > 30.0, "{}", path.end_t_s());
    }
}
