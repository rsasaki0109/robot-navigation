//! The space-time planner as a WebAssembly module for the browser demo
//! (`www/`). No bindings generator: JSON in and out through linear memory.
//!
//! - `alloc(len)` / `dealloc(ptr, len)`: buffers the page writes into.
//! - `set_map(ptr, len)`: `{"width", "height", "depth", "cell", "origin":
//!   [x, y], "occupied": [cell index, ...]}` (x fastest, then y, then z;
//!   the floor at z = 0), kept until the next call.
//! - `plan(ptr, len)`: `{"start": [x, y, heading], "goal": [x, y] or
//!   [x, y, heading], "z": [start, goal] (m; the robot's centre), "climb"
//!   (m/s; 0 keeps it at its start height), "t": s, "radius", "speed",
//!   "people": [[x, y, vx, vy, radius, height]], "sigma_growth",
//!   "footprint": [[x, y], ...] or null, "limits": [forward, sideways,
//!   backward m/s, turn rad/s] or absent (a body that moves any way),
//!   "expansions", "give_way" (m), "aside": [push m/s², range m, share
//!   from behind, spring 1/s², max speed m/s, max offset m] or absent (people
//!   who step aside for the robot), "offsets": [[x, y, vx, vy]] (each
//!   person's offset off the path they are forecast on, with "aside"),
//!   "max_risk" (the highest collision probability the least-risk plan
//!   may go through when there is no safe one; 0.5 if absent), "keep_out":
//!   [[x0, y0, x1, y1, half width]] (strips to stay out of as of walls: a
//!   queue of people)}`; returns `(ptr << 32) | len` of `{"plan": [[t, x, y,
//!   z]], "facing": [rad], "aim": [x, y]}` or `{"error": "..."}`, which the
//!   page reads and then frees with `dealloc`.
//! - `set_ground(ptr, len)`: `{"width", "height", "cell", "origin": [x, y],
//!   "z": [m, ...]}` (x fastest): the height of the ground a walking robot
//!   stands on, node by node, high where it may not go; an empty `z` clears
//!   it. A plan with `"ground": true` then walks on it
//!   (`TerrainSpaceTimeAstar`: slope limits, stairs and floors), people at
//!   `"people_z": [[ground height m, its rate m/s]]`, and its `z` is the
//!   ground's plus `z[0]`.
//! - `set_tops(ptr, len)`: `{"width", "height", "cell", "z": [m, ...]}`: the
//!   top of what stands in each cell, for the laser; also forgets whom it
//!   has seen. With `"known"` (m, or null where not seen), as the robot has
//!   it from a map of its own: people are what does not fit that. `"holes"`:
//!   `[[x0, y0, x1, y1, depth]]` in the floor, for the laser only; with
//!   `"same": true` it is the same building, and nothing seen is forgotten.
//! - `survey(ptr, len)`: as `sense` with `"dome"`, but into a map of its own
//!   (`survey.rs`), begun by `set_tops`; with `"map"`, the robot's radius,
//!   the answer has that so far: `"map": {"top", "walk"}`, by cell, and
//!   `"stand"`, for `set_ground` with cells of 0.2 m.
//! - `sense(ptr, len)`: a scan of the robot's own laser (`sense.rs`):
//!   `{"t": s, "at": [x, y, ground], "slope" (along x, m a metre), "lean":
//!   [along x, along y], "people": [[x, y, ground, radius, height]] (what
//!   the beams hit; the answer has only what they show), "seed", "ahead":
//!   [[x, y, ground]] (where the plan goes next), "dome": true for a laser
//!   that sees all round and up (`dome.rs`), "chin": the body's heading
//!   (rad), for that laser where a Go2 has it, or "mid": [heading, nose
//!   down (rad)] for a Mid-360 on its back}`; returns `{"t", "tracks":
//!   [[id, x, y, vx, vy, sigma]], "lean": how to lean to see most of
//!   "ahead", "scan": [x, y, z, 1 on a person, ... per beam]}`, and from a
//!   3D laser `"drops"`: `[[x, y]]`, the cells where the floor is not there
//!   (`drops.rs`).
//! - On such tracks, a plan has `"people_sigma"` (m, one each) and
//!   `"narrow"` (m/s): with no safe way on the ground, it looks again with
//!   people's uncertainty growing by no more than this.
//! - A team: `"team": [{"start": [x, y, rad], "goal": [x, y]}]`, other
//!   robots of the same shape, are planned after this one, in that order,
//!   each round the plans before it as one certain mode each (reserving
//!   space-time: the later ones keep out of the earlier ones' way, and wait
//!   for them where they must). With `"team_static": true` instead, each
//!   robot sees the others only where they are now, as a costmap does. The
//!   answer then has `"team": [{plan...} or {"error"}]`.

mod dome;
mod drops;
mod legs;
mod sense;
mod survey;

use std::cell::RefCell;
use std::sync::Arc;

use glam::{DVec2, DVec3};
use robot_foresight::{AgentForecast, ForecastSet, TimedState, TrajectoryMode};
use robot_navigation::{
    forecast_on_ground, BodyLimits, CostField, Footprint, HeightField, KinematicLimits, NavProblem,
    SpaceTimeAstar, StepAside, TerrainSpaceTimeAstar, TerrainVehicle, TimedTerrainPath,
    TimedTerrainProblem, VoxelGrid,
};
use serde::Deserialize;
use serde_json::{json, Value};

/// How far along the route around the walls the planner aims (m), when
/// the goal is further than that.
const AHEAD_M: f64 = 4.0;

/// What a route's distances are for: the map, the goal cell, the clearance
/// in cells, the height that must be clear (bits).
type RouteKey = (usize, usize, i64, u64);

/// The strips filled in, and the map with them.
type Kept = (Vec<[f64; 5]>, Arc<VoxelGrid>);

thread_local! {
    static MAP: RefCell<Option<Arc<VoxelGrid>>> = const { RefCell::new(None) };
    static GROUND: RefCell<Option<Arc<HeightField>>> = const { RefCell::new(None) };
    /// Distances to the goal around the walls: (map, goal cell, clearance
    /// in cells) they are for, and one per cell (infinite: no way).
    static ROUTE: RefCell<Option<(RouteKey, Vec<f64>)>> = const { RefCell::new(None) };
    /// What the laser looks at, and what it has seen.
    static EYES: RefCell<Option<(sense::Tops, sense::Eyes)>> = const { RefCell::new(None) };
    /// The map with the last query's strips to keep out of filled in.
    static KEPT: RefCell<Option<Kept>> = const { RefCell::new(None) };
}

#[derive(Deserialize)]
struct MapIn {
    width: usize,
    height: usize,
    depth: usize,
    cell: f64,
    origin: [f64; 2],
    occupied: Vec<usize>,
}

#[derive(Deserialize)]
struct GroundIn {
    width: usize,
    height: usize,
    cell: f64,
    origin: [f64; 2],
    z: Vec<f64>,
}

#[derive(Clone, Deserialize)]
struct Mate {
    start: [f64; 3],
    goal: Vec<f64>,
}

#[derive(Clone, Deserialize)]
struct PlanIn {
    start: [f64; 3],
    goal: Vec<f64>,
    z: [f64; 2],
    climb: f64,
    t: f64,
    radius: f64,
    speed: f64,
    people: Vec<[f64; 6]>,
    sigma_growth: f64,
    footprint: Option<Vec<[f64; 2]>>,
    #[serde(default)]
    limits: Option<[f64; 4]>,
    expansions: usize,
    /// How near (m) in front of a person the robot makes them stand; 0:
    /// they walk on regardless.
    #[serde(default)]
    give_way: f64,
    /// How people step aside for the robot, if they do; see the module
    /// docs.
    #[serde(default)]
    aside: Option<[f64; 6]>,
    #[serde(default)]
    offsets: Vec<[f64; 4]>,
    #[serde(default = "half")]
    max_risk: f64,
    /// Walk on the ground from `set_ground`.
    #[serde(default)]
    ground: bool,
    #[serde(default)]
    people_z: Vec<[f64; 2]>,
    #[serde(default)]
    team: Vec<Mate>,
    #[serde(default)]
    team_static: bool,
    /// Other robots' plans, `[[t, x, y, z]]` each, to keep out of.
    #[serde(default)]
    paths: Vec<Vec<[f64; 4]>>,
    /// The radius of what moves along `paths` (default: the robot's), and
    /// how fast its uncertainty grows (default 0.05 m/s): a door on a
    /// timer is certain.
    #[serde(default)]
    paths_radius: Option<f64>,
    #[serde(default)]
    paths_sigma: Option<f64>,
    /// Strips to stay out of as of walls, `[x0, y0, x1, y1, half width]`:
    /// a queue of people. In the route to the aim as in the plan.
    #[serde(default)]
    keep_out: Vec<[f64; 5]>,
    /// Ways each person may go, by index (none: on at their velocity):
    /// `[probability, after s, vx, vy]` each, walking on at their velocity
    /// for that long and then at the new one (someone who may turn either
    /// way at a junction).
    #[serde(default)]
    people_modes: Vec<Vec<[f64; 4]>>,
    /// On the ground: the rest of the plan being followed, `[t, x, y, z]`
    /// from `t` on, kept unless a new one is over `gain` s better.
    #[serde(default)]
    kept: Vec<[f64; 4]>,
    #[serde(default)]
    gain: f64,
    /// How far off each person may be now (m; none: 0.05).
    #[serde(default)]
    people_sigma: Vec<f64>,
    /// On the ground, with no safe way: look again with people's
    /// uncertainty growing by no more than this (m/s; 0: do not).
    #[serde(default)]
    narrow: f64,
    /// Where being costs more, as out of sight of the way ahead. Not on the
    /// ground.
    #[serde(default)]
    dear: Option<Dear>,
}

/// Cells of side `cell` (m) from the map's corner, `width` in a row, and the
/// extra cost per second (s/s) in some, `[cell, cost]`.
#[derive(Clone, Deserialize)]
struct Dear {
    cell: f64,
    width: usize,
    height: usize,
    cells: Vec<(usize, f32)>,
}

impl Dear {
    fn field(&self) -> CostField {
        let mut f = CostField::zeros([0.0, 0.0], self.cell, self.width, self.height);
        for &(k, cost) in &self.cells {
            if let Some(c) = f.cost_per_s.get_mut(k) {
                *c = cost;
            }
        }
        f
    }
}

fn half() -> f64 {
    0.5
}

/// A buffer of `len` bytes for the page to fill.
#[no_mangle]
pub extern "C" fn alloc(len: usize) -> *mut u8 {
    let mut buf = Vec::<u8>::with_capacity(len.max(1));
    let ptr = buf.as_mut_ptr();
    std::mem::forget(buf);
    ptr
}

/// Frees a buffer from [`alloc`] or a reply from [`plan`].
///
/// # Safety
///
/// `ptr` and `len` must be a buffer this module handed out, freed once.
#[no_mangle]
pub unsafe extern "C" fn dealloc(ptr: *mut u8, len: usize) {
    drop(Vec::from_raw_parts(ptr, 0, len.max(1)));
}

/// Reads the page's JSON, `len` bytes at `ptr`.
unsafe fn input<'a>(ptr: *const u8, len: usize) -> &'a [u8] {
    std::slice::from_raw_parts(ptr, len)
}

/// Hands `reply` to the page: `(ptr << 32) | len`.
fn output(reply: &Value) -> u64 {
    let mut bytes = reply.to_string().into_bytes();
    bytes.shrink_to_fit();
    let (ptr, len) = (bytes.as_mut_ptr() as u64, bytes.len() as u64);
    // The page frees it with `dealloc(ptr, len)`: capacity == len.
    std::mem::forget(bytes);
    (ptr << 32) | len
}

/// Sets the static map. Returns 0, or 1 if the JSON is not a map.
///
/// # Safety
///
/// `ptr` and `len` must be a buffer from [`alloc`] the page has filled.
#[no_mangle]
pub unsafe extern "C" fn set_map(ptr: *const u8, len: usize) -> u32 {
    let Ok(m) = serde_json::from_slice::<MapIn>(input(ptr, len)) else {
        return 1;
    };
    let origin = DVec3::new(m.origin[0], m.origin[1], 0.0);
    let Ok(mut grid) = VoxelGrid::new(origin, m.cell, [m.width, m.height, m.depth]) else {
        return 1;
    };
    let layer = m.width * m.height;
    for i in m.occupied {
        if i < layer * m.depth {
            grid.set_occupied_cell([i % m.width, (i % layer) / m.width, i / layer], true);
        }
    }
    MAP.with(|map| *map.borrow_mut() = Some(Arc::new(grid)));
    ROUTE.with(|r| *r.borrow_mut() = None);
    KEPT.with(|k| *k.borrow_mut() = None);
    0
}

/// Sets the ground (see the module docs). Returns 0, or 1 if the JSON is
/// not a ground.
///
/// # Safety
///
/// `ptr` and `len` must be a buffer from [`alloc`] the page has filled.
#[no_mangle]
pub unsafe extern "C" fn set_ground(ptr: *const u8, len: usize) -> u32 {
    let Ok(g) = serde_json::from_slice::<GroundIn>(input(ptr, len)) else {
        return 1;
    };
    if g.z.is_empty() {
        GROUND.with(|f| *f.borrow_mut() = None);
        return 0;
    }
    let origin = DVec2::new(g.origin[0], g.origin[1]);
    let Ok(field) = HeightField::new(origin, g.cell, g.width, g.height, g.z) else {
        return 1;
    };
    GROUND.with(|f| *f.borrow_mut() = Some(Arc::new(field)));
    0
}

/// Sets what the laser looks at (see the module docs), and forgets whom it
/// has seen. Returns 0, or 1 if the JSON is not that.
///
/// # Safety
///
/// `ptr` and `len` must be a buffer from [`alloc`] the page has filled.
#[no_mangle]
pub unsafe extern "C" fn set_tops(ptr: *const u8, len: usize) -> u32 {
    let tops = serde_json::from_slice::<sense::Tops>(input(ptr, len));
    let Some(mut tops) = tops.ok().filter(sense::Tops::whole) else {
        return 1;
    };
    EYES.with(|e| {
        let mut e = e.borrow_mut();
        let was = e.take().filter(|_| tops.same).map(|(_, eyes)| eyes);
        let Some(eyes) = was.or_else(|| sense::Eyes::new(&mut tops)) else {
            return 1;
        };
        tops.dig();
        *e = Some((tops, eyes));
        0
    })
}

/// One scan of the robot's own laser; see the module docs.
///
/// # Safety
///
/// `ptr` and `len` must be a buffer from [`alloc`] the page has filled.
#[no_mangle]
pub unsafe extern "C" fn sense(ptr: *const u8, len: usize) -> u64 {
    let look = serde_json::from_slice::<sense::Look>(input(ptr, len));
    let reply = EYES.with(|e| match (look, e.borrow_mut().as_mut()) {
        (Ok(q), Some((tops, eyes))) => eyes.sense(tops, &q),
        (Err(e), _) => json!({ "error": e.to_string() }),
        (_, None) => json!({ "error": "nothing to look at" }),
    });
    output(&reply)
}

/// One scan of its 3D laser into a map of its own; see the module docs.
///
/// # Safety
///
/// `ptr` and `len` must be a buffer from [`alloc`] the page has filled.
#[no_mangle]
pub unsafe extern "C" fn survey(ptr: *const u8, len: usize) -> u64 {
    let look = serde_json::from_slice::<sense::Look>(input(ptr, len));
    let reply = EYES.with(|e| match (look, e.borrow_mut().as_mut()) {
        (Ok(q), Some((tops, eyes))) => eyes.survey(tops, &q),
        (Err(e), _) => json!({ "error": e.to_string() }),
        (_, None) => json!({ "error": "nothing to look at" }),
    });
    output(&reply)
}

/// Plans from the page's query; see the module docs.
///
/// # Safety
///
/// `ptr` and `len` must be a buffer from [`alloc`] the page has filled.
#[no_mangle]
pub unsafe extern "C" fn plan(ptr: *const u8, len: usize) -> u64 {
    let reply = match serde_json::from_slice::<PlanIn>(input(ptr, len)) {
        Ok(q) => answer(&q),
        Err(e) => json!({ "error": e.to_string() }),
    };
    output(&reply)
}

fn answer(q: &PlanIn) -> Value {
    if q.team.is_empty() {
        return answer_one(q);
    }
    // The robots in order: this one, then the team.
    let mut robots = vec![(q.start, q.goal.clone())];
    robots.extend(q.team.iter().map(|m| (m.start, m.goal.clone())));
    let mut plans: Vec<Vec<[f64; 4]>> = Vec::new();
    let mut replies = Vec::with_capacity(robots.len());
    for (k, (start, goal)) in robots.iter().enumerate() {
        let mut one = q.clone();
        one.team = Vec::new();
        one.start = *start;
        one.goal.clone_from(goal);
        if q.team_static {
            // The others where they are, standing: a costmap's view.
            for (j, (other, _)) in robots.iter().enumerate() {
                if j != k {
                    one.people
                        .push([other[0], other[1], 0.0, 0.0, q.radius, 2.0 * q.radius]);
                    one.people_z.push([0.0, 0.0]);
                }
            }
        } else {
            one.paths.clone_from(&plans);
        }
        let reply = answer_one(&one);
        if let Some(pts) = reply
            .get("plan")
            .and_then(|p| serde_json::from_value(p.clone()).ok())
        {
            plans.push(pts);
        } else {
            // No plan: it stays where it is.
            plans.push(vec![[q.t, start[0], start[1], q.z[0]]]);
        }
        replies.push(reply);
    }
    let mut first = replies.remove(0);
    first["team"] = Value::Array(replies);
    first
}

fn answer_one(q: &PlanIn) -> Value {
    if q.ground {
        return match GROUND.with(|f| f.borrow().clone()) {
            Some(field) => walk(q, field),
            None => json!({ "error": "no ground" }),
        };
    }
    let Some(map) = MAP.with(|map| map.borrow().clone()) else {
        return json!({ "error": "no map" });
    };
    if q.goal.len() < 2 {
        return json!({ "error": "goal needs x and y" });
    }
    let map = kept_out(map, &q.keep_out);
    // Clearance for the route: the robot's radius, or its outline's
    // inscribed one (the outline itself is checked by the planner).
    let clear_m = q.footprint.as_ref().map_or(q.radius, |points_m| {
        Footprint {
            points_m: points_m.clone(),
        }
        .inscribed_m()
    });
    // A flyer's route goes over anything lower than the ceiling; a ground
    // robot's around anything it would hit.
    let tall = if q.climb > 0.0 {
        f64::INFINITY
    } else {
        q.z[0] + q.radius
    };
    let aim = waypoint(
        &map,
        [q.start[0], q.start[1]],
        [q.goal[0], q.goal[1]],
        (clear_m, tall),
    );
    let reply = plan_via(q, &map, aim);
    // A waypoint on the route's edge can be a cell the planner, inflating
    // by a little more, calls blocked: then plan to the goal itself.
    match reply.get("error").and_then(Value::as_str) {
        Some(e) if aim.is_some() && e.contains("goal is blocked") => plan_via(q, &map, None),
        _ => reply,
    }
}

/// The map with the strips filled from the floor up, kept until they
/// change. Another map: the route's distances are for the old one.
fn kept_out(map: Arc<VoxelGrid>, strips: &[[f64; 5]]) -> Arc<VoxelGrid> {
    let same = KEPT.with(|k| {
        let k = k.borrow();
        k.as_ref()
            .filter(|(s, _)| s == strips)
            .map(|(_, m)| m.clone())
    });
    if let Some(kept) = same {
        return kept;
    }
    ROUTE.with(|r| *r.borrow_mut() = None);
    let mut grid = map;
    if !strips.is_empty() {
        let g = Arc::make_mut(&mut grid);
        let [w, h, d] = g.dims();
        for j in 0..h {
            for i in 0..w {
                let c = g.cell_center([i, j, 0]).truncate();
                let inside = strips.iter().any(|&[x0, y0, x1, y1, half_m]| {
                    let (a, b) = (DVec2::new(x0, y0), DVec2::new(x1, y1));
                    let u = (c - a).dot(b - a) / (b - a).length_squared().max(1e-9);
                    c.distance(a + (b - a) * u.clamp(0.0, 1.0)) <= half_m
                });
                if inside {
                    for k in 0..d {
                        g.set_occupied_cell([i, j, k], true);
                    }
                }
            }
        }
    }
    KEPT.with(|k| *k.borrow_mut() = Some((strips.to_vec(), grid.clone())));
    grid
}

/// A flyer's height at a waypoint: its own, or, where that is blocked
/// (a crouching robot's standing height under a table), the nearest
/// free one in that column.
fn aim_z(q: &PlanIn, map: &VoxelGrid, aim: [f64; 2]) -> f64 {
    let at = |z: f64| DVec3::new(aim[0], aim[1], z);
    if q.climb <= 0.0 || !map.sphere_collides(at(q.z[0]), q.radius) {
        return q.z[0];
    }
    let Some([i, j, _]) = map.cell_of(at(map.origin_m().z + 0.5 * map.resolution_m())) else {
        return q.z[0];
    };
    (0..map.dims()[2])
        .map(|k| map.cell_center([i, j, k]).z)
        .filter(|&z| !map.sphere_collides(at(z), q.radius))
        .min_by(|a, b| (a - q.z[0]).abs().total_cmp(&(b - q.z[0]).abs()))
        .unwrap_or(q.z[0])
}

/// Plans to `aim` on the way, or to the goal itself.
fn plan_via(q: &PlanIn, map: &Arc<VoxelGrid>, aim: Option<[f64; 2]>) -> Value {
    let goal = aim.unwrap_or([q.goal[0], q.goal[1]]);
    let problem = NavProblem {
        map: map.clone(),
        forecast: Arc::new(forecast(q)),
        start_m: DVec3::new(q.start[0], q.start[1], q.z[0]),
        start_t_s: q.t,
        // On the way, a flyer aims at its start height.
        goal_m: DVec3::new(
            goal[0],
            goal[1],
            if aim.is_some() {
                aim_z(q, map, goal)
            } else {
                q.z[1]
            },
        ),
        // A waypoint on the way needs no precision; the goal does.
        goal_tolerance_m: if aim.is_some() { 0.3 } else { 0.1 },
        robot_radius_m: q.radius,
        limits: KinematicLimits {
            max_speed_mps: q.speed,
            max_vertical_speed_mps: q.climb,
        },
        risk_threshold: 0.05,
    };
    let planner = SpaceTimeAstar {
        max_duration_s: 40.0,
        // A flyer's state has 26 neighbours, not 8: a quarter of the budget
        // takes about as long.
        max_expansions: if q.climb > 0.0 {
            q.expansions / 4
        } else {
            q.expansions
        },
        fallback_risk_weight_s: 50.0,
        // The least-risk plan, when there is no safe one, may get away from
        // someone but not go through them: past this it stops and waits.
        fallback_max_risk: q.max_risk,
        partial_on_budget: true,
        clearance_m: 0.1,
        body_limits: q.limits.map(|[f, s, b, turn]| BodyLimits {
            forward_mps: f,
            sideways_mps: s,
            backward_mps: b,
            turn_rate_rps: turn,
        }),
        // With limits, the body's heading follows its moves with a lag,
        // so a plan turns as the body can.
        response_s: if q.limits.is_some() { 0.2 } else { 0.0 },
        give_way_m: q.give_way,
        step_aside: q
            .aside
            .map(|[push, range, behind, spring, speed, offset]| StepAside {
                strength_mps2: push,
                range_m: range,
                behind,
                spring_per_s2: spring,
                max_speed_mps: speed,
                max_offset_m: offset,
            }),
        ..SpaceTimeAstar::default()
    };
    let outline = q.footprint.clone().map(|points_m| Footprint { points_m });
    // The goal's heading only when planning to the goal itself.
    let heading = q.goal.get(2).copied().filter(|_| aim.is_none());
    let footprint = outline.as_ref().map(|f| (f, heading));
    let start = (DVec3::ZERO, q.start[2]);
    let dear = q.dear.as_ref().map(Dear::field);
    match planner.plan_to_pose_facing_pushed(&problem, start, dear.as_ref(), footprint, &q.offsets)
    {
        Ok((tr, facing)) => json!({
            "plan": tr
                .waypoints
                .iter()
                .map(|w| [w.t_s, w.position_m.x, w.position_m.y, w.position_m.z])
                .collect::<Vec<_>>(),
            "facing": facing,
            "aim": goal,
        }),
        Err(e) => json!({ "error": e.to_string() }),
    }
}

/// How far ahead the stairs planner looks at people when looking at all of
/// the forecast is too much, s.
const SOON_S: f64 = 5.0;

/// Whoever walks `states` is out of the way (far above) after `t_s`.
fn forget_after(states: &mut Vec<TimedState>, t_s: f64) {
    states.retain(|s| s.t_s <= t_s);
    if let Some(last) = states.last().copied() {
        states.push(TimedState {
            t_s,
            position_m: last.position_m + DVec3::Z * 1e6,
            velocity_mps: DVec3::ZERO,
        });
    }
}

/// A legged robot's plan on the ground: up and down stairs as well as
/// round people, in space and time.
fn walk(q: &PlanIn, field: Arc<HeightField>) -> Value {
    let mut people = forecast_on_ground(&forecast(q), &field, 0.25);
    // The search asks about risk at the ground's height, the body's centre is
    // its radius higher: everyone else is that much lower instead.
    for state in people
        .agents
        .iter_mut()
        .flat_map(|a| &mut a.modes)
        .flat_map(|m| &mut m.states)
    {
        state.position_m.z -= q.z[0] + q.radius;
    }
    let mut problem = TimedTerrainProblem {
        field: field.clone(),
        forecast: Arc::new(people),
        start_m: DVec2::new(q.start[0], q.start[1]),
        start_t_s: q.t,
        goal_m: DVec2::new(q.goal[0], q.goal[1]),
        // A quadruped built for stairs: 35 degrees either way, and its
        // speed falls off with the grade less than a hiker's.
        vehicle: TerrainVehicle {
            max_climb_rad: 35f64.to_radians(),
            max_descent_rad: 35f64.to_radians(),
            flat_speed_mps: q.speed,
            grade_decay: 1.0,
            ..TerrainVehicle::legged()
        },
        robot_radius_m: q.radius,
        risk_threshold: 0.05,
        max_duration_s: 40.0,
    };
    let planner = TerrainSpaceTimeAstar {
        wait_s: 0.5,
        time_bucket_s: 0.25,
        heuristic_weight: 1.2,
        // A plan that is late is worse than one a little longer: most ways
        // that are safe are found in this many, and the rest seldom are.
        max_expansions: q.expansions / 3,
        fallback_risk_weight_s: 50.0,
        true_distance: true,
    };
    let strict = TerrainSpaceTimeAstar {
        fallback_risk_weight_s: 0.0,
        max_expansions: q.expansions / 8,
        ..planner
    };
    let weight_s = planner.fallback_risk_weight_s;
    let mut new = strict.plan(&problem);
    if new.is_err() {
        if q.narrow > 0.0 {
            let mut people = (*problem.forecast).clone();
            for a in &mut people.agents {
                a.sigma0_m = a.sigma0_m.min(0.1);
                a.sigma_growth_mps = a.sigma_growth_mps.min(q.narrow);
            }
            problem.forecast = Arc::new(people);
            new = strict.plan(&problem);
        }
        if new.is_err() {
            new = planner.plan_least_risk(&problem, weight_s);
        }
    }
    // Too much to look at in time, and it would keep to its old plan, through
    // whoever is now in the way: once more, with people for the next few
    // seconds only.
    if new.is_err() && !q.people_sigma.is_empty() {
        let mut people = (*problem.forecast).clone();
        for m in people.agents.iter_mut().flat_map(|a| &mut a.modes) {
            forget_after(&mut m.states, q.t + SOON_S);
        }
        problem.forecast = Arc::new(people);
        new = planner.plan(&problem);
    }
    let kept = TimedTerrainPath {
        points: q
            .kept
            .iter()
            .map(|&[_, x, y, z]| DVec3::new(x, y, z - q.z[0]))
            .collect(),
        times_s: q.kept.iter().map(|k| k[0]).collect(),
    };
    // On as before, unless this is quicker by `gain`, as `plan_on` has it.
    let there = kept
        .points
        .last()
        .is_some_and(|e| e.truncate().distance(problem.goal_m) <= field.resolution_m());
    let cost = |path| TerrainSpaceTimeAstar::cost_s(&problem, path, weight_s);
    let plan = match new {
        Ok(new) if !there || cost(&new) + q.gain < cost(&kept) => Ok(new),
        Err(e) if !there => Err(e),
        _ => Ok(kept),
    };
    match plan {
        Ok(path) => json!({
            "plan": path
                .points
                .iter()
                .zip(&path.times_s)
                .map(|(p, t)| [*t, p.x, p.y, p.z + q.z[0]])
                .collect::<Vec<_>>(),
            "aim": [q.goal[0], q.goal[1]],
        }),
        Err(e) => json!({ "error": e.to_string() }),
    }
}

/// Each person walking on at their velocity, the uncertainty growing by
/// `sigma_growth` m/s: an upright capsule from the floor to their height.
fn forecast(q: &PlanIn) -> ForecastSet {
    ForecastSet {
        created_at_s: q.t,
        horizon_s: 20.0,
        agents: q
            .people
            .iter()
            .enumerate()
            .map(|(i, &[x, y, vx, vy, r, tall])| {
                // On the ground: standing on it, rising and falling with it.
                let [z, vz] = q.people_z.get(i).copied().unwrap_or([0.0, 0.0]);
                AgentForecast {
                    agent_id: i as u64,
                    radius_m: r,
                    half_height_m: ((tall - 2.0 * r) * 0.5).max(0.0),
                    sigma0_m: q.people_sigma.get(i).copied().unwrap_or(0.05),
                    sigma_growth_mps: q.sigma_growth,
                    modes: match q.people_modes.get(i) {
                        Some(ways) if !ways.is_empty() => ways
                            .iter()
                            .map(|&[p, after, wx, wy]| {
                                let at = DVec3::new(x + vx * after, y + vy * after, z + tall * 0.5);
                                TrajectoryMode {
                                    probability: p,
                                    states: vec![
                                        TimedState {
                                            t_s: q.t,
                                            position_m: DVec3::new(x, y, z + tall * 0.5),
                                            velocity_mps: DVec3::new(vx, vy, vz),
                                        },
                                        TimedState {
                                            t_s: q.t + after,
                                            position_m: at,
                                            velocity_mps: DVec3::new(wx, wy, 0.0),
                                        },
                                    ],
                                }
                            })
                            .collect(),
                        _ => vec![TrajectoryMode {
                            probability: 1.0,
                            states: vec![TimedState {
                                t_s: q.t,
                                position_m: DVec3::new(x, y, z + tall * 0.5),
                                velocity_mps: DVec3::new(vx, vy, vz),
                            }],
                        }],
                    },
                }
            })
            .chain(q.paths.iter().enumerate().map(|(j, pts)| {
                // Another robot along its plan, then standing where it ends.
                let states = pts
                    .iter()
                    .enumerate()
                    .map(|(n, &[t, x, y, z])| {
                        let v = pts.get(n + 1).map_or(DVec3::ZERO, |&[t1, x1, y1, z1]| {
                            if t1 > t {
                                DVec3::new(x1 - x, y1 - y, z1 - z) / (t1 - t)
                            } else {
                                DVec3::ZERO
                            }
                        });
                        TimedState {
                            t_s: t,
                            position_m: DVec3::new(x, y, z),
                            velocity_mps: if n + 1 == pts.len() { DVec3::ZERO } else { v },
                        }
                    })
                    .collect();
                AgentForecast {
                    agent_id: (q.people.len() + j) as u64,
                    radius_m: q.paths_radius.unwrap_or(q.radius),
                    half_height_m: 0.0,
                    sigma0_m: if q.paths_sigma.is_some() { 0.02 } else { 0.05 },
                    sigma_growth_mps: q.paths_sigma.unwrap_or(0.05),
                    modes: vec![TrajectoryMode {
                        probability: 1.0,
                        states,
                    }],
                }
            }))
            .collect(),
    }
}

/// Where to aim when the goal is more than [`AHEAD_M`] away by the route
/// around the walls (the space-time search, guided by straight-line
/// distance, can spend its budget in a dead end): [`AHEAD_M`] along that
/// route. `None`: aim at the goal (near it, or no route).
fn waypoint(
    map: &VoxelGrid,
    start: [f64; 2],
    goal: [f64; 2],
    (clear_m, tall_m): (f64, f64),
) -> Option<[f64; 2]> {
    let [w, h, _] = map.dims();
    let cell = map.resolution_m();
    let o = map.origin_m();
    let at = |p: [f64; 2]| {
        let (i, j) = (((p[0] - o.x) / cell).floor(), ((p[1] - o.y) / cell).floor());
        (i >= 0.0 && j >= 0.0 && (i as usize) < w && (j as usize) < h)
            .then(|| j as usize * w + i as usize)
    };
    let (s, g) = (at(start)?, at(goal)?);
    let reach = (clear_m / cell).ceil() as i64;
    let key = (std::ptr::from_ref(map) as usize, g, reach, tall_m.to_bits());
    let dist = ROUTE.with(|r| {
        let mut r = r.borrow_mut();
        if r.as_ref().is_none_or(|(k, _)| *k != key) {
            *r = Some((key, distances(map, g, reach, tall_m)));
        }
        r.as_ref().map(|(_, d)| d.clone())
    })?;
    // From the start (or the free cell nearest it), downhill.
    let near = |c: usize| {
        let (ci, cj) = ((c % w) as i64, (c / w) as i64);
        (-reach..=reach)
            .flat_map(|dj| (-reach..=reach).map(move |di| (ci + di, cj + dj)))
            .filter(|&(i, j)| i >= 0 && j >= 0 && (i as usize) < w && (j as usize) < h)
            .map(|(i, j)| j as usize * w + i as usize)
            .min_by(|&a, &b| dist[a].total_cmp(&dist[b]))
    };
    let mut c = if dist[s].is_finite() { s } else { near(s)? };
    if !dist[c].is_finite() || dist[c] * cell <= AHEAD_M {
        return None;
    }
    let mut walked = 0.0;
    while walked < AHEAD_M && dist[c] > 0.0 {
        let (ci, cj) = ((c % w) as i64, (c / w) as i64);
        let next = steps()
            .map(|(di, dj, _)| (ci + di, cj + dj))
            .filter(|&(i, j)| i >= 0 && j >= 0 && (i as usize) < w && (j as usize) < h)
            .map(|(i, j)| j as usize * w + i as usize)
            .min_by(|&a, &b| dist[a].total_cmp(&dist[b]))?;
        if dist[next] >= dist[c] {
            break;
        }
        walked += (dist[c] - dist[next]) * cell;
        c = next;
    }
    let p = map.cell_center([c % w, c / w, 0]);
    Some([p.x, p.y])
}

/// The 8 neighbours and the step's length in cells.
fn steps() -> impl Iterator<Item = (i64, i64, f64)> {
    [
        (-1, -1),
        (0, -1),
        (1, -1),
        (-1, 0),
        (1, 0),
        (-1, 1),
        (0, 1),
        (1, 1),
    ]
    .into_iter()
    .map(|(i, j)| {
        (
            i,
            j,
            if i != 0 && j != 0 {
                std::f64::consts::SQRT_2
            } else {
                1.0
            },
        )
    })
}

/// Each cell's distance (in cells) to `goal` over cells at least `reach`
/// cells from any wall (Dijkstra, 8 neighbours). A wall is a column with
/// something below `tall_m`; with `tall_m` infinite (a flyer), one filled
/// to the ceiling.
fn distances(map: &VoxelGrid, goal: usize, reach: i64, tall_m: f64) -> Vec<f64> {
    use std::cmp::Reverse;
    use std::collections::BinaryHeap;
    let [w, h, d] = map.dims();
    let cell = map.resolution_m();
    let wall = |i: usize, j: usize| {
        if tall_m.is_finite() {
            (0..d).any(|k| (k as f64) * cell < tall_m && map.is_occupied_cell([i, j, k]))
        } else {
            (0..d).all(|k| map.is_occupied_cell([i, j, k]))
        }
    };
    let mut blocked = vec![false; w * h];
    for j in 0..h {
        for i in 0..w {
            if !wall(i, j) {
                continue;
            }
            for dj in -reach..=reach {
                for di in -reach..=reach {
                    let (x, y) = (i as i64 + di, j as i64 + dj);
                    if di * di + dj * dj <= reach * reach
                        && x >= 0
                        && y >= 0
                        && (x as usize) < w
                        && (y as usize) < h
                    {
                        blocked[y as usize * w + x as usize] = true;
                    }
                }
            }
        }
    }
    let mut dist = vec![f64::INFINITY; w * h];
    // A goal near a wall still has a route to it.
    blocked[goal] = false;
    dist[goal] = 0.0;
    let mut open = BinaryHeap::new();
    open.push(Reverse((0u64, goal)));
    while let Some(Reverse((d, c))) = open.pop() {
        let d = f64::from_bits(d);
        if d > dist[c] {
            continue;
        }
        let (ci, cj) = ((c % w) as i64, (c / w) as i64);
        for (di, dj, step) in steps() {
            let (x, y) = (ci + di, cj + dj);
            if x < 0 || y < 0 || x as usize >= w || y as usize >= h {
                continue;
            }
            let n = y as usize * w + x as usize;
            if !blocked[n] && d + step < dist[n] {
                dist[n] = d + step;
                open.push(Reverse(((d + step).to_bits(), n)));
            }
        }
    }
    dist
}
