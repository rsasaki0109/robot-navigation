//! Space-time A*: search over `(voxel, time)` against the forecast.

use std::cell::RefCell;
use std::cmp::Reverse;
use std::collections::{hash_map::Entry, BinaryHeap, HashMap};
use std::hash::{BuildHasherDefault, Hasher};

use glam::DVec3;
use robot_foresight::{
    AgentForecast, ForecastAt, ForecastSet, ForesightError, ProposalContext, Proposer, Provenance,
};
use serde::{Deserialize, Serialize};

use crate::{Footprint, NavProblem, Trajectory3, VoxelGrid, Waypoint3};

/// Classical proposer: A* over 26-connected voxels plus a wait action, in
/// continuous time.
///
/// Diagonal moves may not cut the corner of an occupied cell. Each move
/// takes the shortest time the speed limits allow; a state is
/// rejected when its cell is occupied in the map inflated by the robot
/// radius plus half a cell diagonal or when the forecast collision probability at the move's midpoint
/// or end exceeds the problem threshold. States are deduplicated per cell
/// and time bucket. The cost is arrival time plus `risk_weight` times the
/// summed collision probability; the heuristic is the straight-line travel
/// time times `heuristic_weight`. With `heuristic_weight = 1` and
/// `risk_weight = 0` the plan is time-optimal on the lattice; larger weights
/// bound the arrival time by that factor and expand far fewer of the
/// `(cell, time)` states. Ties go to the deeper state.
///
/// With `fallback_risk_weight_s > 0`, when no plan stays under the risk
/// threshold it returns the least risky one instead of none: the threshold
/// no longer rejects states, and each second spent at a collision
/// probability `r` above it costs `fallback_risk_weight_s * (r - threshold)`
/// seconds more. A robot that finds no safe plan then still moves the least
/// dangerous way, instead of standing where it is. With `fallback_max_risk`
/// below 1 that way never goes where the risk is above it (unless it gets
/// lower than where the move starts, so a robot already in someone's way
/// can leave): through a person who stands in the only way on, say, at
/// a probability near 1. It then has no plan, or with `partial_on_budget`
/// one that goes as far as it can.
///
/// With `response_s > 0` the robot's body is not where the plan is: it
/// reaches each move's velocity with that time constant (a first-order
/// lag, as a legged or heavy base does), from the velocity it has at the
/// start ([`Self::plan_from`]). The search carries the body's position and
/// velocity along each branch, and each state's risk is the larger of the
/// plan's and the body's. A plan then sets off in time for a body that
/// takes a moment to get going, stop or turn.
///
/// With `body_limits` as well, the body also has a heading and cannot go
/// every way equally fast, as a legged robot cannot: it turns toward each
/// move at a limited rate, and goes forward, sideways and backward each up
/// to its own speed (see [`BodyLimits`]).
///
/// With `give_way_m > 0` the people in the forecast give way by waiting,
/// and the search knows it: a person stands while the robot is within
/// `give_way_m` of them and within 70 degrees of the way they walk, and
/// walks on along their forecast once it is not. Each branch carries how
/// long each of the nearest people (up to four) has stood for it so far,
/// and is checked against them where that leaves them. A plan can then
/// make a person wait and cross in front of them, or step out of their
/// way to let them pass, instead of waiting in front of a person who
/// waits for it.
///
/// With `step_aside` the nearest people (up to eight) step aside for the
/// robot instead, and the search knows how: each is pushed away from where
/// the robot is in each state, more from the front than from behind, and
/// pulled back to their forecast by a spring (see [`StepAside`]). Each
/// branch carries their offsets from the forecast, and is checked against
/// them where that leaves them; the people further away keep the offsets
/// they start with ([`Self::plan_to_pose_facing_pushed`]). Branches that
/// pushed people differently are not told apart in the closed set.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SpaceTimeAstar {
    /// Duration (s) of the wait action.
    pub wait_s: f64,
    /// Width (s) of the time buckets used for duplicate detection.
    pub time_bucket_s: f64,
    /// Longest plan considered (s after the start).
    pub max_duration_s: f64,
    /// Weight of collision probability in the cost (s per unit probability).
    pub risk_weight: f64,
    /// Heuristic inflation (`>= 1`); the plan cost is at most this factor
    /// above the lattice optimum.
    pub heuristic_weight: f64,
    /// Expansion budget.
    pub max_expansions: usize,
    /// Weight of the risk above the threshold in the least-risk plan tried
    /// when there is no safe one (s per unit probability per s); 0 turns
    /// the fallback off.
    #[serde(default)]
    pub fallback_risk_weight_s: f64,
    /// Time constant (s) of the body's velocity response; 0 takes the plan
    /// as followed exactly.
    #[serde(default)]
    pub response_s: f64,
    /// How fast the body goes each way and turns, with `response_s > 0`;
    /// `None` goes every way alike. With `response_s` 0 and a footprint,
    /// only whether it can back up counts: a body with `backward_mps > 0`
    /// and no sideways speed may take each move either end first, backing
    /// costing the time it loses against `forward_mps`.
    #[serde(default)]
    pub body_limits: Option<BodyLimits>,
    /// Wall-clock time (s) a plan may take before its search stops as if
    /// out of expansions; 0 for no limit. With the fallback, the search
    /// that rejects risk gets half of it and the least-risk one the rest.
    /// With a limit the result depends on how fast the machine is.
    #[serde(default)]
    pub max_search_s: f64,
    /// When the budget (expansions or `max_search_s`) runs out, return the
    /// plan to the explored state nearest the goal (by the heuristic)
    /// instead of failing: a start toward the goal, to be replanned from.
    /// Its last state need not be the goal. With the fallback, only the
    /// least-risk search does this (its plan keeps the least risk it
    /// found, not none).
    #[serde(default)]
    pub partial_on_budget: bool,
    /// Room (m) the plan keeps from the map's obstacles beyond the robot's
    /// radius, where it can, as Nav2's inflation layer does: a move ending
    /// nearer costs `clearance_weight` times its duration, scaled by how
    /// much of this room is missing (all of it at the radius). 0 turns it
    /// off. The radius itself stays a hard limit. With a footprint
    /// ([`Self::plan_with_footprint`]) the room is the outline's, at the
    /// way it faces.
    #[serde(default)]
    pub clearance_m: f64,
    /// Weight of [`clearance_m`](Self::clearance_m): with 1, a move right
    /// at the radius costs twice its time.
    #[serde(default)]
    pub clearance_weight: f64,
    /// How near (m) in front of a person the robot makes them stand (see
    /// the type docs); 0 takes the forecast as it is.
    #[serde(default)]
    pub give_way_m: f64,
    /// Highest collision probability the least-risk plan may go through
    /// (see the type docs); 1 for no limit.
    #[serde(default = "no_limit")]
    pub fallback_max_risk: f64,
    /// How people step aside for the robot (see the type docs); `None`
    /// takes the forecast as it is.
    #[serde(default)]
    pub step_aside: Option<StepAside>,
}

/// How a person steps aside for a robot: a push away from it that grows
/// as it nears, weaker from behind, and a spring back to their path, as
/// robot-autonomy fits it on recorded crowds (its `Offsets::step`).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct StepAside {
    /// Push (m/s²) where the person touches the robot, facing it.
    pub strength_mps2: f64,
    /// Distance (m) over which the push falls by a factor e.
    pub range_m: f64,
    /// Share of the push with the robot right behind them.
    pub behind: f64,
    /// Stiffness (1/s²) of the spring back to their path (critically
    /// damped).
    pub spring_per_s2: f64,
    /// Fastest (m/s) they move off or back to their path.
    pub max_speed_mps: f64,
    /// Farthest (m) they go off it.
    pub max_offset_m: f64,
}

fn no_limit() -> f64 {
    1.0
}

/// Speeds a body reaches relative to its heading, and how fast it turns
/// (see [`SpaceTimeAstar::body_limits`]).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct BodyLimits {
    /// Fastest forward (m/s).
    pub forward_mps: f64,
    /// Fastest sideways, either side (m/s).
    pub sideways_mps: f64,
    /// Fastest backward (m/s). A body as fast backward as forward (a
    /// differential drive that reverses) turns toward whichever of its ends
    /// is nearer the way it goes, instead of always its front.
    pub backward_mps: f64,
    /// Fastest turn (rad/s).
    pub turn_rate_rps: f64,
}

/// An extra cost per second (s/s) for being in each cell of a horizontal
/// grid, whatever the height: as for where people usually walk, so that a
/// plan neither waits nor goes along there when it can help it (see
/// [`SpaceTimeAstar::plan_from_pose_with`]). Off the grid it is 0.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CostField {
    /// The grid's corner (m): the low x and y of its first cell.
    pub origin_m: [f64; 2],
    /// Cell size (m).
    pub cell_m: f64,
    /// Cells along x and y.
    pub width: usize,
    /// Cells along y.
    pub height: usize,
    /// Cost per second of each cell, row by row (y), `width * height`.
    pub cost_per_s: Vec<f32>,
}

impl CostField {
    /// A field of zeros.
    #[must_use]
    pub fn zeros(origin_m: [f64; 2], cell_m: f64, width: usize, height: usize) -> Self {
        Self {
            origin_m,
            cell_m,
            width,
            height,
            cost_per_s: vec![0.0; width * height],
        }
    }

    /// The cell holding `p`, if on the grid.
    #[must_use]
    pub fn cell_of(&self, p: DVec3) -> Option<usize> {
        let u = ((p.x - self.origin_m[0]) / self.cell_m).floor();
        let v = ((p.y - self.origin_m[1]) / self.cell_m).floor();
        if u < 0.0 || v < 0.0 || u >= self.width as f64 || v >= self.height as f64 {
            return None;
        }
        Some(v as usize * self.width + u as usize)
    }

    /// The cost per second at `p` (0 off the grid or for a negative cost).
    #[must_use]
    pub fn at(&self, p: DVec3) -> f64 {
        self.cell_of(p)
            .map_or(0.0, |k| f64::from(self.cost_per_s[k]).max(0.0))
    }
}

impl Default for SpaceTimeAstar {
    fn default() -> Self {
        Self {
            wait_s: 0.25,
            time_bucket_s: 0.25,
            max_duration_s: 60.0,
            risk_weight: 2.0,
            heuristic_weight: 1.5,
            max_expansions: 400_000,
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
}

/// Time since the search started, for `max_search_s`. In a browser
/// (`wasm32`, where `std::time::Instant` panics) it reads 0: the search is
/// then bounded by `max_expansions` alone.
struct Stopwatch {
    #[cfg(not(target_arch = "wasm32"))]
    at: std::time::Instant,
}

impl Stopwatch {
    fn start() -> Self {
        Self {
            #[cfg(not(target_arch = "wasm32"))]
            at: std::time::Instant::now(),
        }
    }

    fn elapsed_s(&self) -> f64 {
        #[cfg(not(target_arch = "wasm32"))]
        return self.at.elapsed().as_secs_f64();
        #[cfg(target_arch = "wasm32")]
        0.0
    }
}

#[derive(Clone, Copy, Debug)]
struct Node {
    cell: [usize; 3],
    pos: DVec3,
    t_s: f64,
    g: f64,
    parent: Option<usize>,
    /// The body (see `response_s`): where it is and how fast it goes.
    body: DVec3,
    vel: DVec3,
    /// Its heading (rad), with `body_limits`.
    heading: f64,
    /// The way its outline faces (rad), with a footprint: see `facing`.
    facing: f64,
    /// How long (s) each person followed as giving way has stood for the
    /// robot (see `give_way_m`).
    held: Held,
    /// Each such person's offset from their forecast and its velocity
    /// (x, y, vx, vy), with `step_aside`.
    pushed: Pushed,
}

/// Most people a search follows as giving way.
const YIELDERS: usize = 4;
/// How far either side of the way a person walks they still see the robot
/// as in their way.
const CONE_DEG: f64 = 70.0;

/// Most people a search follows as stepping aside.
const PUSHED: usize = 8;

type Held = [f32; YIELDERS];
type Pushed = [[f32; 4]; PUSHED];
/// A body's position, velocity and heading.
type Body = (DVec3, DVec3, f64);
/// A search's cost field, footprint and the people's offsets at the start.
type Extras<'a> = (
    Option<&'a CostField>,
    Option<(&'a Footprint, Option<f64>)>,
    &'a [[f64; 4]],
);

/// The people a search follows as giving way: each stands while the robot
/// is near in front of them, so is where its forecast put it `held`
/// seconds earlier.
struct Yielders<'a> {
    forecast: &'a ForecastSet,
    /// Each agent's slot in `Held`, for the nearest ones.
    slot: Vec<Option<usize>>,
    reach_m: f64,
    cos_cone: f64,
    /// How they step aside, if they do, and each agent's offset from its
    /// forecast at the start (x, y, vx, vy).
    aside: Option<StepAside>,
    offsets: &'a [[f64; 4]],
    robot_radius_m: f64,
    /// The forecast at the times last asked about, by their bits: a move's
    /// neighbours ask about the same ones.
    at: RefCell<Vec<Option<(u64, ForecastAt)>>>,
}

/// How many times [`Yielders`] keeps the forecast at.
const TIMES: usize = 256;

impl<'a> Yielders<'a> {
    fn new(
        problem: &'a NavProblem,
        reach_m: f64,
        aside: Option<StepAside>,
        offsets: &'a [[f64; 4]],
    ) -> Self {
        let forecast: &ForecastSet = &problem.forecast;
        let mut slot = vec![None; forecast.agents.len()];
        if reach_m > 0.0 || aside.is_some() {
            let mut near: Vec<(f64, usize)> = forecast
                .agents
                .iter()
                .enumerate()
                .filter_map(|(i, a)| {
                    let at = likeliest(a)?.position_at(problem.start_t_s)?;
                    Some((at.distance(problem.start_m), i))
                })
                .collect();
            near.sort_by(|a, b| a.0.total_cmp(&b.0));
            let most = if aside.is_some() { PUSHED } else { YIELDERS };
            for (k, (_, i)) in near.into_iter().take(most).enumerate() {
                slot[i] = Some(k);
            }
        }
        Self {
            forecast,
            slot,
            reach_m,
            cos_cone: CONE_DEG.to_radians().cos(),
            aside,
            offsets,
            robot_radius_m: problem.robot_radius_m,
            at: RefCell::new(vec![None; TIMES]),
        }
    }

    /// Each followed person's offset at the start.
    fn pushed_at_start(&self) -> Pushed {
        let mut out = [[0.0; 4]; PUSHED];
        for (i, s) in self.slot.iter().enumerate() {
            if let (Some(k), Some(o)) = (s, self.offsets.get(i)) {
                out[*k] = o.map(|v| v as f32);
            }
        }
        out
    }

    /// An agent's offset: followed, as `pushed` has it; else as it starts.
    fn offset(&self, i: usize, pushed: &Pushed) -> DVec3 {
        match (self.slot[i], self.offsets.get(i)) {
            (Some(k), _) => DVec3::new(f64::from(pushed[k][0]), f64::from(pushed[k][1]), 0.0),
            (None, Some(o)) => DVec3::new(o[0], o[1], 0.0),
            (None, None) => DVec3::ZERO,
        }
    }

    /// `pushed` after `dt` seconds of a robot going from `from_m` to
    /// `to_m`, from `t_s`, with the people `held` as they are.
    fn pushed_after(
        &self,
        pushed: &Pushed,
        (from_m, to_m): (DVec3, DVec3),
        t_s: f64,
        dt: f64,
        held: &Held,
    ) -> Pushed {
        let Some(a) = self.aside else {
            return *pushed;
        };
        let mut out = *pushed;
        let steps = (dt / 0.05).ceil().max(1.0);
        let h = dt / steps;
        let damp = 2.0 * a.spring_per_s2.sqrt();
        for (agent, s) in self.forecast.agents.iter().zip(&self.slot) {
            let (Some(k), Some(mode)) = (*s, likeliest(agent)) else {
                continue;
            };
            let [mut ox, mut oy, mut vx, mut vy] = out[k].map(f64::from);
            for n in 0..steps as usize {
                let u = (n as f64 + 0.5) / steps;
                let t = t_s + u * dt - stood(held, k);
                let (Some(at), Some(ahead)) = (mode.position_at(t), mode.position_at(t + 0.1))
                else {
                    break;
                };
                let robot = from_m.lerp(to_m, u);
                let walk = (ahead - at).truncate() / 0.1;
                let mut away = (at.truncate() + glam::DVec2::new(ox, oy)) - robot.truncate();
                let d = away.length().max(1e-6);
                away /= d;
                let sp = walk.length();
                // Facing the robot: 1; with it behind: -1.
                let cos = if sp > 1e-6 { -walk.dot(away) / sp } else { 1.0 };
                let w = a.behind + (1.0 - a.behind) * 0.5 * (1.0 + cos);
                let push = a.strength_mps2
                    * ((self.robot_radius_m + agent.radius_m - d) / a.range_m).exp()
                    * w;
                vx += (away.x * push - ox * a.spring_per_s2 - vx * damp) * h;
                vy += (away.y * push - oy * a.spring_per_s2 - vy * damp) * h;
                let v = vx.hypot(vy);
                if v > a.max_speed_mps {
                    vx *= a.max_speed_mps / v;
                    vy *= a.max_speed_mps / v;
                }
                ox += vx * h;
                oy += vy * h;
                let o = ox.hypot(oy);
                if o > a.max_offset_m {
                    ox *= a.max_offset_m / o;
                    oy *= a.max_offset_m / o;
                }
            }
            out[k] = [ox, oy, vx, vy].map(|v| v as f32);
        }
        out
    }

    /// Where the people stepping aside are halfway through and at the end
    /// of a `dt`-second move from `node` with the body halfway at `mid_m`
    /// and at the end at `end_m` (`half`: who has stood how long halfway).
    fn through(
        &self,
        node: &Node,
        (mid_m, end_m): (DVec3, DVec3),
        dt: f64,
        half: &Held,
    ) -> (Pushed, Pushed) {
        if self.aside.is_none() {
            return (node.pushed, node.pushed);
        }
        let h = dt * 0.5;
        let a = self.pushed_after(&node.pushed, (node.body, mid_m), node.t_s, h, &node.held);
        let b = self.pushed_after(&a, (mid_m, end_m), node.t_s + h, h, half);
        (a, b)
    }

    /// Collision probability at `t_s` with each person `held` behind
    /// their forecast and `pushed` off it.
    fn risk(
        &self,
        center_m: DVec3,
        radius_m: f64,
        t_s: f64,
        (held, pushed): (&Held, &Pushed),
    ) -> f64 {
        if self.slot.iter().all(Option::is_none) && self.offsets.is_empty() {
            let bits = t_s.to_bits();
            let mut hasher = CellHasher::default();
            hasher.write_u64(bits);
            let slot = &mut self.at.borrow_mut()[(hasher.finish() >> 32) as usize % TIMES];
            let known = slot.take().filter(|(t, _)| *t == bits);
            let (_, at) = slot.insert(known.unwrap_or_else(|| (bits, self.forecast.at(t_s))));
            return at.collision_probability(center_m, radius_m);
        }
        let free: f64 = self
            .forecast
            .agents
            .iter()
            .zip(&self.slot)
            .enumerate()
            .map(|(i, (a, s))| {
                let t = s.map_or(t_s, |k| t_s - stood(held, k));
                // A person pushed by o meets a robot at c where they would
                // meet one at c - o unpushed.
                let c = center_m - self.offset(i, pushed);
                1.0 - a.collision_probability(self.forecast.created_at_s, c, radius_m, t)
            })
            .product();
        (1.0 - free).clamp(0.0, 1.0)
    }

    /// Which people stand for a robot at `robot_m` at `t_s`.
    fn standing(&self, robot_m: DVec3, t_s: f64, held: &Held) -> [bool; YIELDERS] {
        let mut out = [false; YIELDERS];
        if self.slot.iter().all(Option::is_none) {
            return out;
        }
        for (a, s) in self.forecast.agents.iter().zip(&self.slot) {
            let (Some(k), Some(mode)) = (s.filter(|k| *k < YIELDERS), likeliest(a)) else {
                continue;
            };
            let t = t_s - f64::from(held[k]);
            let (Some(at), Some(ahead)) = (mode.position_at(t), mode.position_at(t + 0.1)) else {
                continue;
            };
            let walking = (ahead - at).truncate();
            let to_robot = (robot_m - at).truncate();
            let d = to_robot.length();
            out[k] = walking.length() > 1e-6
                && d < self.reach_m
                && walking.normalize().dot(to_robot) > d * self.cos_cone;
        }
        out
    }
}

/// An agent's most probable mode.
fn likeliest(a: &AgentForecast) -> Option<&robot_foresight::TrajectoryMode> {
    a.modes
        .iter()
        .max_by(|x, y| x.probability.total_cmp(&y.probability))
}

/// How long (s) the person in slot `k` has stood (0 past the ones followed
/// as giving way).
fn stood(held: &Held, k: usize) -> f64 {
    held.get(k).copied().map_or(0.0, f64::from)
}

/// `held` after `dt` seconds of the people in `standing` standing.
fn held_after(held: &Held, standing: &[bool; YIELDERS], dt: f64) -> Held {
    let mut out = *held;
    for (h, s) in out.iter_mut().zip(standing) {
        if *s {
            *h += dt as f32;
        }
    }
    out
}

/// What one search may spend: seconds (0: no limit), and whether running
/// out gives a partial plan.
#[derive(Clone, Copy)]
struct Budget {
    search_s: f64,
    partial: bool,
}

/// The error of a search out of time, or else of expansions.
fn spent_budget(out_of_time: bool) -> ForesightError {
    let spent = if out_of_time {
        "search time"
    } else {
        "expansion"
    };
    ForesightError::NoSolution(format!("{spent} budget exhausted"))
}

/// Total order on non-negative finite costs.
fn key(f: f64) -> u64 {
    f.max(0.0).to_bits()
}

impl SpaceTimeAstar {
    /// Runs the search.
    ///
    /// # Errors
    ///
    /// Returns [`ForesightError::NoSolution`] when the start or goal is
    /// blocked or the budget runs out.
    pub fn plan(&self, problem: &NavProblem) -> Result<Trajectory3, ForesightError> {
        self.plan_from(problem, DVec3::ZERO)
    }

    /// [`Self::plan`] for a robot whose body moves at `velocity_mps` at the
    /// start (used with `response_s > 0`).
    ///
    /// # Errors
    ///
    /// As [`Self::plan`].
    pub fn plan_from(
        &self,
        problem: &NavProblem,
        velocity_mps: DVec3,
    ) -> Result<Trajectory3, ForesightError> {
        // Facing the way it goes, or else the goal.
        let way = if velocity_mps.truncate().length() > 0.05 {
            velocity_mps
        } else {
            problem.goal_m - problem.start_m
        };
        self.plan_from_pose(problem, velocity_mps, way.y.atan2(way.x))
    }

    /// [`Self::plan_from`] for a body facing `heading_rad` (used with
    /// `body_limits`).
    ///
    /// # Errors
    ///
    /// As [`Self::plan`].
    pub fn plan_from_pose(
        &self,
        problem: &NavProblem,
        velocity_mps: DVec3,
        heading_rad: f64,
    ) -> Result<Trajectory3, ForesightError> {
        self.plan_from_pose_with(problem, velocity_mps, heading_rad, None)
    }

    /// [`Self::plan_from_pose`] with an extra cost per second where the
    /// plan is (`field`, at the end of each move): a move of `dt` seconds
    /// ending in a cell of cost `c` costs `(1 + c) * dt` instead of `dt`.
    ///
    /// # Errors
    ///
    /// As [`Self::plan`].
    pub fn plan_from_pose_with(
        &self,
        problem: &NavProblem,
        velocity_mps: DVec3,
        heading_rad: f64,
        field: Option<&CostField>,
    ) -> Result<Trajectory3, ForesightError> {
        self.plan_with_footprint(problem, (velocity_mps, heading_rad), field, None)
    }

    /// [`Self::plan_from_pose_with`] (`start`: the body's velocity and
    /// heading) for a robot of outline `footprint` against the map, where
    /// it is not round: each state is checked with the outline at its
    /// heading (the body's with `body_limits`, else the way it moved)
    /// where the map inflated by the outline's inscribed radius leaves it
    /// free and by its circumscribed one does not. The problem's
    /// `robot_radius_m` stays the robot's radius for the people. `None`
    /// takes the robot as round, of `robot_radius_m`.
    ///
    /// # Errors
    ///
    /// As [`Self::plan`].
    pub fn plan_with_footprint(
        &self,
        problem: &NavProblem,
        start: (DVec3, f64),
        field: Option<&CostField>,
        footprint: Option<&Footprint>,
    ) -> Result<Trajectory3, ForesightError> {
        self.plan_to_pose(problem, start, field, footprint.map(|f| (f, None)))
    }

    /// [`Self::plan_with_footprint`] for a goal with a heading (rad) the
    /// robot turns to there, where it has one (`Some` in `footprint`'s
    /// second place): a plan then ends only where the outline can turn to
    /// it, so a long robot that must face out of a narrow bay backs into it
    /// (if its `body_limits` let it back), or turns before it, instead of
    /// arriving nose first and turning round inside. The search then also
    /// tells states apart by which way they face (in eighths of a turn).
    ///
    /// # Errors
    ///
    /// As [`Self::plan`].
    pub fn plan_to_pose(
        &self,
        problem: &NavProblem,
        start: (DVec3, f64),
        field: Option<&CostField>,
        footprint: Option<(&Footprint, Option<f64>)>,
    ) -> Result<Trajectory3, ForesightError> {
        self.plan_to_pose_facing(problem, start, field, footprint)
            .map(|(plan, _)| plan)
    }

    /// [`Self::plan_to_pose`], with which way the robot faces at each of
    /// the plan's waypoints (rad), as the search checked its outline: a
    /// differential drive faces along each move, or against it where it
    /// backs. A follower that drives each move that way (forward or
    /// backing) keeps the outline where the plan checked it.
    ///
    /// # Errors
    ///
    /// As [`Self::plan`].
    pub fn plan_to_pose_facing(
        &self,
        problem: &NavProblem,
        start: (DVec3, f64),
        field: Option<&CostField>,
        footprint: Option<(&Footprint, Option<f64>)>,
    ) -> Result<(Trajectory3, Vec<f64>), ForesightError> {
        self.plan_to_pose_facing_pushed(problem, start, field, footprint, &[])
    }

    /// [`Self::plan_to_pose_facing`] with each agent of the forecast
    /// already `offsets` off it at the start (x, y, vx, vy; by index, none
    /// for the rest): where people stepping aside (`step_aside`) are.
    ///
    /// # Errors
    ///
    /// As [`Self::plan`].
    pub fn plan_to_pose_facing_pushed(
        &self,
        problem: &NavProblem,
        start: (DVec3, f64),
        field: Option<&CostField>,
        footprint: Option<(&Footprint, Option<f64>)>,
        offsets: &[[f64; 4]],
    ) -> Result<(Trajectory3, Vec<f64>), ForesightError> {
        let fallback = self.fallback_risk_weight_s > 0.0;
        let started = Stopwatch::start();
        // With the fallback, the search that rejects risk gets half the
        // time and gives no partial plan: the least-risk one gets the rest.
        let first = Budget {
            search_s: if fallback {
                self.max_search_s * 0.5
            } else {
                self.max_search_s
            },
            partial: self.partial_on_budget && !fallback,
        };
        match self.search(problem, None, start, first, (field, footprint, offsets)) {
            Err(ForesightError::NoSolution(_)) if fallback => {
                let rest = Budget {
                    search_s: if self.max_search_s > 0.0 {
                        (self.max_search_s - started.elapsed_s()).max(1e-6)
                    } else {
                        0.0
                    },
                    partial: self.partial_on_budget,
                };
                self.search(
                    problem,
                    Some(self.fallback_risk_weight_s),
                    start,
                    rest,
                    (field, footprint, offsets),
                )
            }
            r => r,
        }
    }

    /// The least risky plan, ignoring the threshold (see the type docs).
    ///
    /// # Errors
    ///
    /// As [`Self::plan`].
    pub fn plan_least_risk(&self, problem: &NavProblem) -> Result<Trajectory3, ForesightError> {
        self.search(
            problem,
            Some(self.fallback_risk_weight_s.max(1e-9)),
            (DVec3::ZERO, 0.0),
            Budget {
                search_s: self.max_search_s,
                partial: self.partial_on_budget,
            },
            (None, None, &[]),
        )
        .map(|(plan, _)| plan)
    }

    /// The search; `soft` is the weight of risk above the threshold, or
    /// `None` to reject it.
    fn search(
        &self,
        problem: &NavProblem,
        soft: Option<f64>,
        (velocity_mps, heading_rad): (DVec3, f64),
        budget: Budget,
        (field, footprint, offsets): Extras<'_>,
    ) -> Result<(Trajectory3, Vec<f64>), ForesightError> {
        problem.validate()?;
        // Inflate by the robot radius plus half a cell diagonal: a free cell
        // centre is then at least the robot radius from every occupied
        // cell's box, not only from its centre.
        let res = problem.map.resolution_m();
        let pad = res * 3f64.sqrt() * 0.5;
        // Round: the radius decides. An outline: nearer than its inscribed
        // radius every heading hits, beyond its circumscribed one none does
        // (`clear`), and in between it is checked at the state's heading.
        let map = problem
            .map
            .inflated(footprint.map_or(problem.robot_radius_m, |(f, _)| f.inscribed_m()) + pad);
        let start = (problem.start_m, heading_rad);
        let mut outline = footprint.map(|(f, to)| Outline::new(f, &problem.map, pad, (start, to)));
        let headed = footprint.is_some_and(|(_, to)| to.is_some());
        let start_cell = free_cell(&map, problem.start_m, "start")?;
        let goal_cell = free_cell(&map, problem.goal_m, "goal")?;
        let yielders = Yielders::new(problem, self.give_way_m, self.step_aside, offsets);
        let risk_at = |p: DVec3, t: f64, now: (&Held, &Pushed)| {
            yielders.risk(p, problem.robot_radius_m, t, now)
        };
        let w = self.heuristic_weight.max(1.0);
        let h = |p: DVec3| w * problem.min_travel_time_s(problem.goal_m - p);
        let t_max = problem.start_t_s + self.max_duration_s;
        let state =
            |cell, t, held: &Held, facing| self.state_key(problem, headed, (cell, t, held, facing));

        let mut nodes = vec![Node {
            cell: start_cell,
            pos: problem.start_m,
            t_s: problem.start_t_s,
            g: 0.0,
            parent: None,
            body: problem.start_m,
            vel: if self.response_s > 0.0 {
                velocity_mps
            } else {
                DVec3::ZERO
            },
            heading: heading_rad,
            facing: heading_rad,
            held: [0.0; YIELDERS],
            pushed: yielders.pushed_at_start(),
        }];
        let mut open = BinaryHeap::new();
        open.push(Reverse((key(h(problem.start_m)), Reverse(0u64), 0usize)));
        // The first in `open`'s order that reached each state, `CLOSED` once
        // expanded: a later one would only be popped after it, and dropped.
        let mut reached: HashMap<StateKey, Rank, BuildHasherDefault<CellHasher>> =
            HashMap::default();
        // A move's cost is at least its time, so what it leads to can be
        // dropped before its risk is worked out (a cost field only adds to
        // it); with a goal heading its state is known only after.
        let bounded = !headed && self.risk_weight >= 0.0 && soft.is_none_or(|w| w >= 0.0);
        let mut expansions = 0usize;
        let started = Stopwatch::start();
        let mut room: CellMap<f64> = HashMap::default();
        // The explored state nearest the goal: (heuristic, -g, index).
        let mut nearest: Option<(f64, f64, usize)> = None;

        while let Some(Reverse((_, _, idx))) = open.pop() {
            let node = nodes[idx];
            let popped = state(node.cell, node.t_s, &node.held, node.facing);
            if reached.insert(popped, CLOSED) == Some(CLOSED) {
                continue;
            }
            if self.arrived(problem, outline.as_mut(), &node, goal_cell) {
                return Ok(self.finish(problem, &nodes, idx));
            }
            expansions += 1;
            let out_of_time = budget.search_s > 0.0
                && expansions.is_multiple_of(64)
                && started.elapsed_s() > budget.search_s;
            if expansions > self.max_expansions || out_of_time {
                if let (true, Some((_, _, best))) = (budget.partial, nearest) {
                    if best != 0 {
                        return Ok(self.finish_partial(&nodes, best));
                    }
                }
                return Err(spent_budget(out_of_time));
            }
            let here = (h(node.pos), -node.g, idx);
            if nearest.is_none_or(|n| (here.0, here.1) < (n.0, n.1)) {
                nearest = Some(here);
            }
            // Who stands for the robot where this state has it, through
            // each move from it.
            let standing = yielders.standing(node.body, node.t_s, &node.held);
            let risk_here = if soft.is_some() && self.fallback_max_risk < 1.0 {
                let now = (&node.held, &node.pushed);
                risk_at(node.pos, node.t_s, now).max(risk_at(node.body, node.t_s, now))
            } else {
                0.0
            };
            for (cell, pos, dt) in self.successors(problem, &map, &node) {
                let t = node.t_s + dt;
                let held = held_after(&node.held, &standing, dt);
                if t > t_max {
                    continue;
                }
                // What this state was reached with before, and whether a
                // move of at least cost `g` in all is no use after that.
                let known = bounded
                    .then(|| reached.get(&state(cell, t, &held, 0.0)).copied())
                    .flatten();
                let to_go = h(pos);
                let dear = field.map_or(0.0, |f| f.at(pos) * dt);
                let late =
                    |g: f64| known.is_some_and(|k| k == CLOSED || k.0 < key(g + dear + to_go));
                if late(node.g + dt) {
                    continue;
                }
                let half = held_after(&node.held, &standing, dt * 0.5);
                let Some((base, (body, vel, heading), pushed)) = self.moved(
                    problem,
                    (&yielders, soft, risk_here),
                    (&node, pos, dt),
                    (&half, &held),
                    late,
                ) else {
                    continue;
                };
                let base = base + dear;
                let ends = self.ends(&node, pos, heading, outline.is_some());
                for (heading, facing, slow_s_per_s) in ends.into_iter().flatten() {
                    let state = state(cell, t, &held, facing);
                    if reached.get(&state) == Some(&CLOSED)
                        || outline
                            .as_mut()
                            .is_some_and(|o| o.turns(&problem.map, &node, (cell, pos, facing)))
                    {
                        continue;
                    }
                    let near =
                        self.room_cost(problem, (&mut room, outline.as_mut()), (cell, pos, facing))
                            * dt;
                    let g = base + dt * slow_s_per_s + near;
                    // Ties go to the larger g (deeper), then to insertion order.
                    let rank = (key(g + h(pos)), Reverse(key(g)));
                    match reached.entry(state) {
                        Entry::Occupied(known) if *known.get() <= rank => continue,
                        Entry::Occupied(mut known) => _ = known.insert(rank),
                        Entry::Vacant(new) => _ = new.insert(rank),
                    }
                    nodes.push(Node {
                        cell,
                        pos,
                        t_s: t,
                        g,
                        parent: Some(idx),
                        body,
                        vel,
                        heading,
                        facing,
                        held,
                        pushed,
                    });
                    open.push(Reverse((rank.0, rank.1, nodes.len() - 1)));
                }
            }
        }
        Err(ForesightError::NoSolution("search space exhausted".into()))
    }

    /// A `dt`-second move from `node` to `pos`: its cost so far, the body
    /// and the people pushed at its end, with the people `half`way and at
    /// its end having stood for the robot that long. `None` when its risk is
    /// refused, or when it is `late` whatever is still to be worked out:
    /// the body's part, the costly one, comes last.
    fn moved(
        &self,
        problem: &NavProblem,
        (yielders, soft, risk_here): (&Yielders<'_>, Option<f64>, f64),
        (node, pos, dt): (&Node, DVec3, f64),
        (half, held): (&Held, &Held),
        late: impl Fn(f64) -> bool,
    ) -> Option<(f64, Body, Pushed)> {
        let threshold = problem.risk_threshold;
        let (mid_t, t) = (node.t_s + dt * 0.5, node.t_s + dt);
        let mid_pos = node.pos.lerp(pos, 0.5);
        // The people stepping aside, pushed by the body (the plan's
        // position without one) through each half of the move.
        let bodies = || self.bodies(node, pos, dt);
        let pushing = self.step_aside.and_then(|_| bodies());
        let at = pushing.map_or((mid_pos, pos), |b| (b.0 .0, b.1 .0));
        let (half_pushed, pushed) = yielders.through(node, at, dt, half);
        let mid_risk =
            |p: DVec3| yielders.risk(p, problem.robot_radius_m, mid_t, (half, &half_pushed));
        let end_risk = |p: DVec3| yielders.risk(p, problem.robot_radius_m, t, (held, &pushed));
        let cost = |mid: f64, end: f64| {
            let over = self.over(threshold, soft, (mid, end), risk_here, dt)?;
            Some(node.g + dt + self.risk_weight * (mid + end) * 0.5 * dt + over)
        };
        let refused = |risk: f64| soft.is_none() && risk > threshold;
        let mut mid = mid_risk(mid_pos);
        if refused(mid) {
            return None;
        }
        let mut end = end_risk(pos);
        // The body's risk only adds to that of the plan's positions.
        if refused(end) || cost(mid, end).is_some_and(&late) {
            return None;
        }
        let body = if let Some((mb, eb)) = pushing.or_else(bodies) {
            mid = mid.max(mid_risk(mb.0));
            end = end.max(end_risk(eb.0));
            eb
        } else if pos != node.pos {
            let d = pos - node.pos;
            (pos, DVec3::ZERO, d.y.atan2(d.x))
        } else {
            (pos, DVec3::ZERO, node.heading)
        };
        Some((cost(mid, end)?, body, pushed))
    }

    /// The extra cost of a move whose collision probability is `mid` and
    /// `end` (halfway and at its end) from where it is `here`: 0 under the
    /// threshold, `None` (not taken) over it, or with the fallback weight
    /// `soft` that weight times the risk above it, up to
    /// `fallback_max_risk` unless the move lowers the risk.
    fn over(
        &self,
        threshold: f64,
        soft: Option<f64>,
        (mid, end): (f64, f64),
        here: f64,
        dt: f64,
    ) -> Option<f64> {
        let worst = mid.max(end);
        match soft {
            None if worst > threshold => None,
            None => Some(0.0),
            Some(_) if worst > self.fallback_max_risk && worst >= here => None,
            Some(w) => {
                Some(w * ((mid - threshold).max(0.0) + (end - threshold).max(0.0)) * 0.5 * dt)
            }
        }
    }

    /// A state's key in the closed set: its cell, time bucket, how long
    /// each person has stood for it (in time buckets: a branch that made
    /// someone wait is not one that did not) and, with a goal heading
    /// (`headed`), which way it faces in eighths of a turn.
    fn state_key(
        &self,
        problem: &NavProblem,
        headed: bool,
        (cell, t, held, facing): ([usize; 3], f64, &Held, f64),
    ) -> StateKey {
        let held = held.iter().fold(0u64, |k, h| {
            (k << 16) | ((f64::from(*h) / self.time_bucket_s).round() as u64).min(0xffff)
        });
        let faces = if headed {
            (facing.rem_euclid(std::f64::consts::TAU) / std::f64::consts::FRAC_PI_4) as u8
        } else {
            0
        };
        let bucket = ((t - problem.start_t_s) / self.time_bucket_s).round() as i64;
        (cell, bucket, held, faces)
    }

    /// The clearance cost per second in `cell`, remembered in `room`.
    /// With a footprint (`outline`), how much of the room its outline lacks
    /// there facing `facing`.
    fn room_cost(
        &self,
        problem: &NavProblem,
        (room, outline): (&mut CellMap<f64>, Option<&mut Outline<'_>>),
        (cell, at, facing): ([usize; 3], DVec3, f64),
    ) -> f64 {
        if self.clearance_m <= 0.0 || self.clearance_weight <= 0.0 {
            return 0.0;
        }
        let missing = match outline {
            Some(o) => o.missing_room(&problem.map, (cell, at, facing), self.clearance_m),
            None => *room
                .entry(cell)
                .or_insert_with(|| self.missing_room(problem, cell)),
        };
        self.clearance_weight * missing
    }

    /// How much of [`clearance_m`](Self::clearance_m) a robot centred in
    /// `cell` lacks (0..=1): 1 at the robot's radius from an obstacle's
    /// cell (its box), 0 at the radius plus the clearance or further.
    fn missing_room(&self, problem: &NavProblem, cell: [usize; 3]) -> f64 {
        let map = &problem.map;
        let res = map.resolution_m();
        let reach = problem.robot_radius_m + self.clearance_m;
        let n = (reach / res).ceil() as i64 + 1;
        let dims = map.dims();
        let here = map.cell_center(cell);
        let mut nearest = f64::INFINITY;
        // Only the layers there are (one, for a floor plan).
        let span = |c: usize, d: usize| -(n.min(c as i64))..=n.min((d - 1 - c) as i64);
        for dz in span(cell[2], dims[2]) {
            for dy in span(cell[1], dims[1]) {
                for dx in span(cell[0], dims[0]) {
                    let c = [
                        cell[0] as i64 + dx,
                        cell[1] as i64 + dy,
                        cell[2] as i64 + dz,
                    ];
                    if c.iter().zip(dims).any(|(&v, d)| v < 0 || v >= d as i64) {
                        continue;
                    }
                    let c = [c[0] as usize, c[1] as usize, c[2] as usize];
                    if map.is_occupied_cell(c) {
                        // To the cell's box: per axis, past its half-width.
                        let d = (map.cell_center(c) - here).abs() - DVec3::splat(res * 0.5);
                        nearest = nearest.min(d.max(DVec3::ZERO).length());
                    }
                }
            }
        }
        let extra = nearest - problem.robot_radius_m;
        (1.0 - extra / self.clearance_m).clamp(0.0, 1.0)
    }

    /// The body `s` seconds into a move commanded at velocity `u` from
    /// `node`: (position, velocity, heading). It reaches the velocity it
    /// can with time constant `response_s`; with `body_limits`, that is
    /// `u` clamped to the limits around a heading that turns toward `u`.
    /// The body halfway through and at the end of a `dt`-second move from
    /// `node` to `pos`, with `response_s > 0`.
    fn bodies(&self, node: &Node, pos: DVec3, dt: f64) -> Option<(Body, Body)> {
        (self.response_s > 0.0).then(|| {
            let u = (pos - node.pos) / dt;
            (
                self.body_after(node, u, dt * 0.5),
                self.body_after(node, u, dt),
            )
        })
    }

    fn body_after(&self, node: &Node, u: DVec3, s: f64) -> Body {
        let tau = self.response_s;
        let Some(lim) = self.body_limits else {
            let decay = (-s / tau).exp();
            let vel = u + (node.vel - u) * decay;
            let body = node.body + u * s + (node.vel - u) * tau * (1.0 - decay);
            return (body, vel, node.heading);
        };
        let steps = ((s / 0.05).ceil() as usize).max(1);
        let h = s / steps as f64;
        let follow = 1.0 - (-h / tau).exp();
        let (mut body, mut vel, mut heading) = (node.body, node.vel, node.heading);
        for _ in 0..steps {
            if u.truncate().length() > 1e-6 {
                let want = u.y.atan2(u.x);
                let mut err = (want - heading + std::f64::consts::PI)
                    .rem_euclid(std::f64::consts::TAU)
                    - std::f64::consts::PI;
                if lim.backward_mps >= lim.forward_mps && err.abs() > std::f64::consts::FRAC_PI_2 {
                    err -= std::f64::consts::PI.copysign(err);
                }
                heading += err.clamp(-lim.turn_rate_rps * h, lim.turn_rate_rps * h);
            }
            let (sn, cs) = heading.sin_cos();
            let fwd = (cs * u.x + sn * u.y).clamp(-lim.backward_mps, lim.forward_mps);
            let side = (-sn * u.x + cs * u.y).clamp(-lim.sideways_mps, lim.sideways_mps);
            let target = DVec3::new(cs * fwd - sn * side, sn * fwd + cs * side, u.z);
            vel += (target - vel) * follow;
            body += vel * h;
        }
        (body, vel, heading)
    }

    /// Whether a plan may end at `node`: at the goal or within its
    /// tolerance, with a footprint also clear on the last leg (turning there
    /// and at the goal facing the way it went), the plan's end.
    fn arrived(
        &self,
        problem: &NavProblem,
        outline: Option<&mut Outline<'_>>,
        node: &Node,
        goal_cell: [usize; 3],
    ) -> bool {
        if node.cell != goal_cell && !problem.at_goal(node.pos) {
            return false;
        }
        let facing = self.facing(node, problem.goal_m, node.heading);
        !outline.is_some_and(|o| {
            o.turns(&problem.map, node, (goal_cell, problem.goal_m, facing))
                || o.goal_heading.is_some_and(|to| {
                    o.sweeps(&problem.map, (goal_cell, problem.goal_m), facing, to)
                })
        })
    }

    /// The ways a footprint may take the move from `node` to `pos`, the
    /// body's `heading` then: (heading, facing, extra cost in s per s).
    /// One (see [`Self::facing`]), or, for a body that follows the plan
    /// exactly (`response_s` 0) and can back up but not step sideways,
    /// either end first, backing costing the time it loses.
    fn ends(
        &self,
        node: &Node,
        pos: DVec3,
        heading: f64,
        outline: bool,
    ) -> [Option<(f64, f64, f64)>; 2] {
        let back = self.body_limits.filter(|l| {
            self.response_s <= 0.0
                && outline
                && pos != node.pos
                && l.backward_mps > 0.0
                && l.sideways_mps <= 0.0
        });
        match back {
            None => [Some((heading, self.facing(node, pos, heading), 0.0)), None],
            Some(l) => {
                let turned = heading + std::f64::consts::PI;
                let slow = (l.forward_mps / l.backward_mps - 1.0).max(0.0);
                [Some((heading, heading, 0.0)), Some((turned, turned, slow))]
            }
        }
    }

    /// Which way a footprint faces after the move from `node` to `pos`,
    /// the body's `heading` then: that heading for a body that steps
    /// sideways; else, as a differential drive turns to go, the way it
    /// moves, or away from it where the body backs up.
    fn facing(&self, node: &Node, pos: DVec3, heading: f64) -> f64 {
        use std::f64::consts::{FRAC_PI_2, PI, TAU};
        let d = pos - node.pos;
        if d.truncate().length() < 1e-9 {
            return node.facing;
        }
        if self.body_limits.is_some_and(|l| l.sideways_mps > 0.0) {
            return heading;
        }
        let way = d.y.atan2(d.x);
        let backs = self.body_limits.is_some_and(|l| l.backward_mps > 0.0)
            && ((way - heading + PI).rem_euclid(TAU) - PI).abs() > FRAC_PI_2;
        if backs {
            way + PI
        } else {
            way
        }
    }

    fn successors(
        &self,
        problem: &NavProblem,
        map: &VoxelGrid,
        node: &Node,
    ) -> Vec<([usize; 3], DVec3, f64)> {
        let mut out = Vec::with_capacity(27);
        out.push((node.cell, node.pos, self.wait_s));
        let dims = map.dims();
        // A robot that cannot climb stays in the plane of its start height
        // (which need not be a voxel centre) instead of moving to cell
        // centres it can never reach.
        let planar = problem.limits.max_vertical_speed_mps <= 0.0;
        let dz_range = if planar { 0i64..=0 } else { -1i64..=1 };
        for dz in dz_range {
            for dy in -1i64..=1 {
                for dx in -1i64..=1 {
                    if dx == 0 && dy == 0 && dz == 0 {
                        continue;
                    }
                    let c = [
                        node.cell[0] as i64 + dx,
                        node.cell[1] as i64 + dy,
                        node.cell[2] as i64 + dz,
                    ];
                    if c.iter().zip(dims).any(|(v, d)| *v < 0 || *v >= d as i64) {
                        continue;
                    }
                    let cell = [c[0] as usize, c[1] as usize, c[2] as usize];
                    if map.is_occupied_cell(cell) || cuts_corner(map, node.cell, [dx, dy, dz]) {
                        continue;
                    }
                    let mut pos = map.cell_center(cell);
                    if planar {
                        pos.z = node.pos.z;
                    }
                    let dt = problem.min_travel_time_s(pos - node.pos);
                    if dt.is_finite() {
                        out.push((cell, pos, dt));
                    }
                }
            }
        }
        out
    }

    /// The plan to `idx`, without the last leg to the goal.
    fn finish_partial(&self, nodes: &[Node], idx: usize) -> (Trajectory3, Vec<f64>) {
        let (mut rev, mut facing) = (Vec::new(), Vec::new());
        let mut cur = Some(idx);
        while let Some(i) = cur {
            rev.push(Waypoint3 {
                t_s: nodes[i].t_s,
                position_m: nodes[i].pos,
            });
            facing.push(nodes[i].facing);
            cur = nodes[i].parent;
        }
        rev.reverse();
        facing.reverse();
        (Trajectory3::new(rev), facing)
    }

    fn finish(
        &self,
        problem: &NavProblem,
        nodes: &[Node],
        goal_idx: usize,
    ) -> (Trajectory3, Vec<f64>) {
        let (mut rev, mut facing) = self.finish_partial(nodes, goal_idx);
        let last = rev.waypoints[rev.waypoints.len() - 1];
        let dt = problem.min_travel_time_s(problem.goal_m - last.position_m);
        if last.position_m.distance(problem.goal_m) > 1e-9 && dt.is_finite() {
            let node = &nodes[goal_idx];
            facing.push(self.facing(node, problem.goal_m, node.heading));
            let mut w = rev.waypoints;
            w.push(Waypoint3 {
                t_s: last.t_s + dt,
                position_m: problem.goal_m,
            });
            rev = Trajectory3::new(w);
        }
        (rev, facing)
    }
}

/// A state of the search: see `SpaceTimeAstar::state_key`.
type StateKey = ([usize; 3], i64, u64, u8);
/// Where a node stands in the open list: its estimated total cost and its
/// cost so far, as [`key`]s.
type Rank = (u64, Reverse<u64>);
/// The rank of a state already expanded: before all others.
const CLOSED: Rank = (0, Reverse(u64::MAX));

/// Values by cell, with [`CellHasher`].
type CellMap<V> = HashMap<[usize; 3], V, BuildHasherDefault<CellHasher>>;

/// A multiply-rotate hash for the closed set's small integer keys, much
/// cheaper than the default `SipHash` (which guards against inputs chosen
/// to collide; cell indices are not).
#[derive(Default)]
pub(crate) struct CellHasher(u64);

impl Hasher for CellHasher {
    fn finish(&self) -> u64 {
        self.0
    }
    fn write(&mut self, bytes: &[u8]) {
        // Arrays of integers arrive here as one run of bytes: take them
        // eight at a time.
        let (words, rest) = bytes.as_chunks::<8>();
        for w in words {
            self.write_u64(u64::from_le_bytes(*w));
        }
        for &b in rest {
            self.write_u64(u64::from(b));
        }
    }
    fn write_u64(&mut self, v: u64) {
        self.0 = (self.0.rotate_left(5) ^ v).wrapping_mul(0x51_7c_c1_b7_27_22_0a_95);
    }
    fn write_usize(&mut self, v: usize) {
        self.write_u64(v as u64);
    }
    fn write_i64(&mut self, v: i64) {
        self.write_u64(v as u64);
    }
}

/// Whether a diagonal move from `cell` by `delta` passes an occupied cell:
/// every cell reached by a non-empty proper subset of the move's components
/// must be free. Inflation alone does not prevent this when the robot is
/// much smaller than a voxel.
fn cuts_corner(map: &VoxelGrid, cell: [usize; 3], delta: [i64; 3]) -> bool {
    let axes: Vec<usize> = (0..3).filter(|&a| delta[a] != 0).collect();
    if axes.len() < 2 {
        return false;
    }
    let full = (1u32 << axes.len()) - 1;
    (1..full).any(|mask| {
        let mut c = cell.map(|v| v as i64);
        for (bit, &a) in axes.iter().enumerate() {
            if mask & (1 << bit) != 0 {
                c[a] += delta[a];
            }
        }
        c.iter().any(|v| *v < 0)
            || map.is_occupied_cell([c[0] as usize, c[1] as usize, c[2] as usize])
    })
}

impl Proposer<NavProblem, Trajectory3> for SpaceTimeAstar {
    fn name(&self) -> &str {
        "spacetime_astar"
    }

    fn provenance(&self) -> Provenance {
        Provenance::classical("spacetime_astar")
    }

    fn propose(
        &self,
        problem: &NavProblem,
        _ctx: &mut ProposalContext,
    ) -> Result<Vec<Trajectory3>, ForesightError> {
        Ok(vec![self.plan(problem)?])
    }
}

/// The free cell of `map` at `p`, or why there is none.
fn free_cell(map: &VoxelGrid, p: DVec3, what: &str) -> Result<[usize; 3], ForesightError> {
    map.cell_of(p)
        .filter(|c| !map.is_occupied_cell(*c))
        .ok_or_else(|| ForesightError::NoSolution(format!("{what} is blocked or off the map")))
}

/// A footprint's checks in one search: cells beyond its circumscribed radius
/// from every wall (`clear`) need none, the rest are checked at headings 5
/// degrees apart and remembered. A turn between moves is checked as made on
/// the spot, as a differential drive makes it.
struct Outline<'a> {
    footprint: &'a Footprint,
    clear: VoxelGrid,
    pad: f64,
    hits: HashMap<([usize; 3], i64), bool, BuildHasherDefault<CellHasher>>,
    room: HashMap<([usize; 3], i64), f64, BuildHasherDefault<CellHasher>>,
    /// See [`Outline::escape`]: the map less those cells, the start, and
    /// how near it (m) a state is checked against that map.
    escape: Option<(VoxelGrid, DVec3, f64)>,
    /// The heading to turn to at the goal, if any.
    goal_heading: Option<f64>,
}

impl<'a> Outline<'a> {
    fn new(
        footprint: &'a Footprint,
        map: &VoxelGrid,
        pad: f64,
        (start, goal_heading): ((DVec3, f64), Option<f64>),
    ) -> Self {
        Self {
            goal_heading,
            footprint,
            clear: map.inflated(footprint.circumscribed_m() + pad),
            pad,
            hits: HashMap::default(),
            room: HashMap::default(),
            escape: Self::escape(footprint, map, pad, start),
        }
    }

    /// A robot whose outline already covers occupied cells at the start
    /// (against a wall, or put there by its localisation) could not take a
    /// step. Within the outline's reach of the start, those cells are left
    /// out, so it can turn and back off them; further away they count again.
    fn escape(
        footprint: &Footprint,
        map: &VoxelGrid,
        pad: f64,
        (start, heading): (DVec3, f64),
    ) -> Option<(VoxelGrid, DVec3, f64)> {
        let reach = footprint.circumscribed_m() + pad;
        let n = (reach / map.resolution_m()).ceil() as i64 + 1;
        let at = map.cell_of(start)?;
        let dims = map.dims();
        let mut freed = map.clone();
        let mut any = false;
        for i in (at[0] as i64 - n).max(0)..=(at[0] as i64 + n).min(dims[0] as i64 - 1) {
            for j in (at[1] as i64 - n).max(0)..=(at[1] as i64 + n).min(dims[1] as i64 - 1) {
                let c = [i as usize, j as usize, at[2]];
                if map.is_occupied_cell(c)
                    && footprint.covers(start, heading, map.cell_center(c), pad)
                {
                    freed.set_occupied_cell(c, false);
                    any = true;
                }
            }
        }
        any.then_some((freed, start, reach))
    }

    /// Whether the outline hits turning on the spot at `from` (not at the
    /// start, where the robot already is) to `to`'s facing, then at `to`
    /// (cell, position, facing).
    fn turns(
        &mut self,
        map: &VoxelGrid,
        from: &Node,
        (cell, at, facing): ([usize; 3], DVec3, f64),
    ) -> bool {
        if from.parent.is_some() && self.sweeps(map, (from.cell, from.pos), from.facing, facing) {
            return true;
        }
        self.hits(map, cell, at, facing)
    }

    /// Whether the outline hits anything turning on the spot at `at` from
    /// facing `was` to `to` the short way round (in steps of 5 degrees,
    /// both ends included).
    fn sweeps(
        &mut self,
        map: &VoxelGrid,
        (cell, at): ([usize; 3], DVec3),
        was: f64,
        to: f64,
    ) -> bool {
        use std::f64::consts::{PI, TAU};
        let turn = (to - was + PI).rem_euclid(TAU) - PI;
        let steps = (turn.abs() / (TAU / 72.0)).ceil() as usize;
        (1..=steps).any(|k| self.hits(map, cell, at, was + turn * k as f64 / steps as f64))
    }

    /// How much of `clearance_m` the outline lacks at `at` facing `facing`
    /// (0..=1): 1 touching an obstacle's cell (its box: its centre half a
    /// cell further), 0 with the room or more.
    fn missing_room(
        &mut self,
        map: &VoxelGrid,
        (cell, at, facing): ([usize; 3], DVec3, f64),
        clearance_m: f64,
    ) -> f64 {
        let step = std::f64::consts::TAU / 72.0;
        let bucket = (facing / step).round() as i64;
        let footprint = self.footprint;
        let half = map.resolution_m() * 0.5;
        *self
            .room
            .entry((cell, bucket.rem_euclid(72)))
            .or_insert_with(|| {
                let gap = footprint.gap_m(map, at, bucket as f64 * step, clearance_m + half);
                (1.0 - (gap - half) / clearance_m).clamp(0.0, 1.0)
            })
    }

    fn hits(&mut self, map: &VoxelGrid, cell: [usize; 3], at: DVec3, heading: f64) -> bool {
        if !self.clear.is_occupied_cell(cell) {
            return false;
        }
        let step = std::f64::consts::TAU / 72.0;
        let facing = (heading / step).round() as i64;
        let (footprint, pad) = (self.footprint, self.pad);
        let map = match &self.escape {
            Some((freed, start, near)) if at.truncate().distance(start.truncate()) <= *near => {
                freed
            }
            _ => map,
        };
        *self
            .hits
            .entry((cell, facing.rem_euclid(72)))
            .or_insert_with(|| footprint.hits(map, at, facing as f64 * step, pad))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn node(heading: f64) -> Node {
        Node {
            cell: [0; 3],
            pos: DVec3::ZERO,
            t_s: 0.0,
            g: 0.0,
            parent: None,
            body: DVec3::ZERO,
            vel: DVec3::ZERO,
            heading,
            facing: heading,
            held: [0.0; YIELDERS],
            pushed: [[0.0; 4]; PUSHED],
        }
    }

    #[test]
    fn a_body_that_reverses_backs_up_instead_of_turning_round() {
        let limits = |backward_mps| SpaceTimeAstar {
            response_s: 0.2,
            body_limits: Some(BodyLimits {
                forward_mps: 0.5,
                sideways_mps: 0.0,
                backward_mps,
                turn_rate_rps: 1.0,
            }),
            ..SpaceTimeAstar::default()
        };
        // Facing -x (slightly off), told to go +x for 1 s.
        let u = DVec3::new(0.5, 0.0, 0.0);
        let start = node(std::f64::consts::PI - 0.2);
        let (body, _, heading) = limits(0.5).body_after(&start, u, 1.0);
        assert!(body.x > 0.35, "reversing body: {body}");
        assert!(
            heading.cos() < -0.99,
            "it keeps its back to the way: {heading}"
        );
        let (body, _, heading) = limits(0.3).body_after(&start, u, 1.0);
        assert!(body.x < 0.3, "slower backward, it turns round: {body}");
        assert!(heading.cos() > -0.8, "{heading}");
    }
}
