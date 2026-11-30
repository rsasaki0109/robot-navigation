//! Navigation over terrain: slopes, side slopes, energy and walking time.
//!
//! A 2D costmap cannot say that climbing a 25 degree slope is fine while
//! traversing it sideways tips the robot over, that going up costs energy
//! and going down does not, or that a path is 30 % longer on the surface than
//! on the map. This module plans on a [`HeightField`] instead:
//!
//! - [`TerrainAstar`] searches a 16-connected grid with direction-dependent
//!   edges: separate uphill, downhill and side-slope (roll) limits from a
//!   [`TerrainVehicle`], and a [`TerrainObjective`] of horizontal distance
//!   (what a costmap minimises), surface distance, mechanical energy, or
//!   walking time on slopes (Tobler's hiking function).
//! - [`terrain_profile`] measures what a path really asks of the vehicle;
//!   [`TerrainCertifier`] rejects one that exceeds its limits, so a learned
//!   terrain proposer can be gated exactly like a classical one.
//! - [`airspace_from_heightfield`] turns terrain into a [`crate::VoxelGrid`]
//!   with an above-ground-level band, for terrain-following flight with
//!   [`crate::SpaceTimeAstar`].

use std::cmp::Reverse;
use std::collections::BinaryHeap;

use glam::{DVec2, DVec3};
use robot_foresight::{
    Certificate, Certifier, Critic, ForesightError, ProposalContext, Proposer, Provenance,
    SplitMix64,
};
use serde::{Deserialize, Serialize};

use crate::VoxelGrid;

const G_MPS2: f64 = 9.81;

/// A regular grid of ground heights. Node `(ix, iy)` is at
/// `origin_m + (ix, iy) * resolution_m`; `x` is east, `y` north, heights
/// in metres. Between nodes the surface is bilinear.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct HeightField {
    origin_m: DVec2,
    resolution_m: f64,
    nx: usize,
    ny: usize,
    z_m: Vec<f64>,
}

impl HeightField {
    /// A height field from node heights, row-major from the south-west
    /// corner (`z_m[iy * nx + ix]`).
    ///
    /// # Errors
    ///
    /// Returns [`ForesightError::InvalidConfig`] for fewer than 2 x 2 nodes,
    /// a non-positive resolution, a wrong number of heights or a non-finite
    /// height.
    pub fn new(
        origin_m: DVec2,
        resolution_m: f64,
        nx: usize,
        ny: usize,
        z_m: Vec<f64>,
    ) -> Result<Self, ForesightError> {
        if nx < 2
            || ny < 2
            || !(resolution_m.is_finite() && resolution_m > 0.0)
            || !origin_m.is_finite()
            || z_m.len() != nx * ny
            || z_m.iter().any(|z| !z.is_finite())
        {
            return Err(ForesightError::InvalidConfig(
                "height field geometry or heights".into(),
            ));
        }
        Ok(Self {
            origin_m,
            resolution_m,
            nx,
            ny,
            z_m,
        })
    }

    /// A height field sampled from `f(x, y)` at every node.
    ///
    /// # Errors
    ///
    /// As [`HeightField::new`].
    pub fn from_fn(
        origin_m: DVec2,
        resolution_m: f64,
        nx: usize,
        ny: usize,
        f: impl Fn(DVec2) -> f64,
    ) -> Result<Self, ForesightError> {
        let mut z = Vec::with_capacity(nx * ny);
        for iy in 0..ny {
            for ix in 0..nx {
                z.push(f(origin_m + DVec2::new(ix as f64, iy as f64) * resolution_m));
            }
        }
        Self::new(origin_m, resolution_m, nx, ny, z)
    }

    /// Parses the plain-text format written by `scripts/fetch_gsi_dem.py`:
    /// `#` comment lines, then `nx ny resolution_m`, then `ny` lines of `nx`
    /// whitespace- or comma-separated heights, southernmost row first. The
    /// origin is `(0, 0)`.
    ///
    /// # Errors
    ///
    /// Returns [`ForesightError::Parse`] for malformed text.
    pub fn from_text(text: &str) -> Result<Self, ForesightError> {
        let mut lines = text
            .lines()
            .map(str::trim)
            .filter(|l| !l.is_empty() && !l.starts_with('#'));
        let bad = |m: &str| ForesightError::Parse(format!("height field: {m}"));
        let header: Vec<&str> = lines
            .next()
            .ok_or_else(|| bad("empty"))?
            .split_whitespace()
            .collect();
        if header.len() != 3 {
            return Err(bad("header must be `nx ny resolution_m`"));
        }
        let nx: usize = header[0].parse().map_err(|_| bad("nx"))?;
        let ny: usize = header[1].parse().map_err(|_| bad("ny"))?;
        let res: f64 = header[2].parse().map_err(|_| bad("resolution_m"))?;
        let mut z = Vec::with_capacity(nx * ny);
        for line in lines {
            for v in line
                .split(|c: char| c == ',' || c.is_whitespace())
                .filter(|s| !s.is_empty())
            {
                z.push(v.parse::<f64>().map_err(|_| bad("height"))?);
            }
        }
        Self::new(DVec2::ZERO, res, nx, ny, z).map_err(|e| bad(&e.to_string()))
    }

    /// A deterministic synthetic massif: a few Gaussian peaks and ridges
    /// plus seeded multi-octave value noise, `n x n` nodes.
    ///
    /// # Panics
    ///
    /// Never for `n >= 2` and a positive resolution.
    #[must_use]
    pub fn fractal_mountain(seed: u64, n: usize, resolution_m: f64) -> Self {
        let mut rng = SplitMix64::new(seed);
        let size = (n - 1) as f64 * resolution_m;
        let peaks: Vec<(DVec2, f64, f64)> = (0..5)
            .map(|k| {
                let c = DVec2::new(rng.uniform(0.25, 0.75), rng.uniform(0.25, 0.75)) * size;
                // Heights and widths scale with the field, so slopes stay
                // in the range of real massifs (mostly under 30 degrees).
                let h = if k == 0 {
                    0.12
                } else {
                    rng.uniform(0.03, 0.07)
                } * size;
                (c, h, rng.uniform(0.15, 0.3) * size)
            })
            .collect();
        // Value noise lattices for 4 octaves.
        let octaves: Vec<(usize, Vec<f64>)> = (0..4)
            .map(|o| {
                let cells = 4 << o;
                (
                    cells,
                    (0..(cells + 1) * (cells + 1))
                        .map(|_| rng.uniform(-1.0, 1.0))
                        .collect(),
                )
            })
            .collect();
        Self::from_fn(DVec2::ZERO, resolution_m, n, n, |p| {
            let mut z: f64 = peaks
                .iter()
                .map(|(c, h, s)| h * (-(p - *c).length_squared() / (2.0 * s * s)).exp())
                .sum();
            for (o, (cells, lattice)) in octaves.iter().enumerate() {
                let u = p / size * *cells as f64;
                let (i, j) = (
                    (u.x.floor() as usize).min(cells - 1),
                    (u.y.floor() as usize).min(cells - 1),
                );
                let (fx, fy) = (u.x - i as f64, u.y - j as f64);
                let at = |a: usize, b: usize| lattice[b * (cells + 1) + a];
                let v = at(i, j) * (1.0 - fx) * (1.0 - fy)
                    + at(i + 1, j) * fx * (1.0 - fy)
                    + at(i, j + 1) * (1.0 - fx) * fy
                    + at(i + 1, j + 1) * fx * fy;
                z += v * 0.01 * size / f64::from(1u32 << o);
            }
            z
        })
        .expect("valid synthetic field")
    }

    /// Node spacing (m).
    #[must_use]
    pub fn resolution_m(&self) -> f64 {
        self.resolution_m
    }

    /// Nodes along x and y.
    #[must_use]
    pub fn dims(&self) -> (usize, usize) {
        (self.nx, self.ny)
    }

    /// South-west corner (m).
    #[must_use]
    pub fn origin_m(&self) -> DVec2 {
        self.origin_m
    }

    /// Lowest and highest node heights (m).
    #[must_use]
    pub fn height_range_m(&self) -> (f64, f64) {
        self.z_m
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), z| {
                (lo.min(*z), hi.max(*z))
            })
    }

    /// Position of node `(ix, iy)` (m).
    #[must_use]
    pub fn node_position(&self, ix: usize, iy: usize) -> DVec2 {
        self.origin_m + DVec2::new(ix as f64, iy as f64) * self.resolution_m
    }

    /// Height of node `(ix, iy)` (m).
    #[must_use]
    pub fn node_height(&self, ix: usize, iy: usize) -> f64 {
        self.z_m[iy * self.nx + ix]
    }

    /// Nearest node to `p`, if `p` is inside the field.
    #[must_use]
    pub fn nearest_node(&self, p: DVec2) -> Option<(usize, usize)> {
        let u = (p - self.origin_m) / self.resolution_m;
        let (ix, iy) = (u.x.round(), u.y.round());
        (ix >= 0.0 && iy >= 0.0 && (ix as usize) < self.nx && (iy as usize) < self.ny)
            .then_some((ix as usize, iy as usize))
    }

    fn cell(&self, p: DVec2) -> Option<(usize, usize, f64, f64)> {
        let u = (p - self.origin_m) / self.resolution_m;
        let max = DVec2::new((self.nx - 1) as f64, (self.ny - 1) as f64);
        if !(u.x >= 0.0 && u.y >= 0.0 && u.x <= max.x && u.y <= max.y) {
            return None;
        }
        let ix = (u.x.floor() as usize).min(self.nx - 2);
        let iy = (u.y.floor() as usize).min(self.ny - 2);
        Some((ix, iy, u.x - ix as f64, u.y - iy as f64))
    }

    /// Bilinear ground height at `p` (m), if inside the field.
    #[must_use]
    pub fn height_at(&self, p: DVec2) -> Option<f64> {
        let (ix, iy, fx, fy) = self.cell(p)?;
        let z = |a, b| self.node_height(a, b);
        Some(
            z(ix, iy) * (1.0 - fx) * (1.0 - fy)
                + z(ix + 1, iy) * fx * (1.0 - fy)
                + z(ix, iy + 1) * (1.0 - fx) * fy
                + z(ix + 1, iy + 1) * fx * fy,
        )
    }

    /// Ground gradient `(dz/dx, dz/dy)` at `p`, from the bilinear surface.
    #[must_use]
    pub fn gradient_at(&self, p: DVec2) -> Option<DVec2> {
        let (ix, iy, fx, fy) = self.cell(p)?;
        let z = |a, b| self.node_height(a, b);
        let dzdx = ((z(ix + 1, iy) - z(ix, iy)) * (1.0 - fy)
            + (z(ix + 1, iy + 1) - z(ix, iy + 1)) * fy)
            / self.resolution_m;
        let dzdy = ((z(ix, iy + 1) - z(ix, iy)) * (1.0 - fx)
            + (z(ix + 1, iy + 1) - z(ix + 1, iy)) * fx)
            / self.resolution_m;
        Some(DVec2::new(dzdx, dzdy))
    }

    /// The point on the ground above `p`.
    #[must_use]
    pub fn surface_point(&self, p: DVec2) -> Option<DVec3> {
        self.height_at(p).map(|z| p.extend(z))
    }
}

/// What [`TerrainAstar`] minimises.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TerrainObjective {
    /// Length on the map, ignoring height: what a 2D costmap minimises.
    HorizontalDistance,
    /// Length along the ground surface.
    SurfaceDistance,
    /// Mechanical energy: lifting the mass plus rolling/walking resistance
    /// over the surface length (descending recovers nothing).
    Energy,
    /// Walking time with speed set by slope (Tobler's hiking function,
    /// fastest slightly downhill), scaled to the vehicle's flat speed.
    WalkingTime,
}

/// Slope limits and physical constants of a ground vehicle.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct TerrainVehicle {
    /// Steepest slope it can climb (rad).
    pub max_climb_rad: f64,
    /// Steepest slope it can descend (rad).
    pub max_descent_rad: f64,
    /// Steepest side slope it can traverse without tipping (rad).
    pub max_roll_rad: f64,
    /// Mass (kg).
    pub mass_kg: f64,
    /// Resistance coefficient (rolling, or cost of transport for legs).
    pub resistance: f64,
    /// Speed on flat ground (m/s).
    pub flat_speed_mps: f64,
    /// How fast the speed falls off with grade: `exp(-grade_decay * |grade|)`
    /// (Tobler's hiking function is 3.5). A robot built for stairs slows
    /// down less.
    #[serde(default = "tobler_decay")]
    pub grade_decay: f64,
}

fn tobler_decay() -> f64 {
    3.5
}

impl TerrainVehicle {
    /// A quadruped: climbs and descends 30 degrees, 25 degrees of roll.
    #[must_use]
    pub fn legged() -> Self {
        Self {
            max_climb_rad: 30f64.to_radians(),
            max_descent_rad: 30f64.to_radians(),
            max_roll_rad: 25f64.to_radians(),
            mass_kg: 15.0,
            resistance: 0.3,
            flat_speed_mps: 1.0,
            grade_decay: tobler_decay(),
        }
    }

    /// A wheeled rover: 20 degrees up or down, 15 degrees of roll.
    #[must_use]
    pub fn wheeled() -> Self {
        Self {
            max_climb_rad: 20f64.to_radians(),
            max_descent_rad: 20f64.to_radians(),
            max_roll_rad: 15f64.to_radians(),
            mass_kg: 50.0,
            resistance: 0.05,
            flat_speed_mps: 1.5,
            grade_decay: tobler_decay(),
        }
    }

    /// Tobler-style speed (m/s) on slope `dz/dxy` (positive uphill), with
    /// `grade_decay` in place of Tobler's 3.5.
    #[must_use]
    pub fn walking_speed_mps(&self, slope: f64) -> f64 {
        self.flat_speed_mps * (-self.grade_decay * ((slope + 0.05).abs() - 0.05)).exp()
    }

    /// Fastest speed on any slope (m/s), at a 5 % downhill grade.
    #[must_use]
    pub fn peak_walking_speed_mps(&self) -> f64 {
        self.flat_speed_mps * (self.grade_decay * 0.05).exp()
    }
}

/// A terrain planning query.
#[derive(Clone, Debug)]
pub struct TerrainProblem {
    /// The ground.
    pub field: std::sync::Arc<HeightField>,
    /// Start on the map (m).
    pub start_m: DVec2,
    /// Goal on the map (m).
    pub goal_m: DVec2,
    /// Vehicle limits and constants.
    pub vehicle: TerrainVehicle,
    /// What to minimise.
    pub objective: TerrainObjective,
    /// Whether the slope limits constrain the search. `false` plans like a
    /// costmap that has never heard of slopes.
    pub enforce_limits: bool,
}

/// A path on the ground, start to goal.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct TerrainPath {
    /// Ground points (m).
    pub points: Vec<DVec3>,
}

/// What a path asks of a vehicle, measured on the surface.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct TerrainProfile {
    /// Length on the map (m).
    pub horizontal_m: f64,
    /// Length on the ground (m).
    pub surface_m: f64,
    /// Total climb (m).
    pub ascent_m: f64,
    /// Total descent (m).
    pub descent_m: f64,
    /// Steepest climb along the path (rad).
    pub max_climb_rad: f64,
    /// Steepest descent along the path (rad).
    pub max_descent_rad: f64,
    /// Steepest side slope across the path (rad).
    pub max_roll_rad: f64,
    /// Mechanical energy (J).
    pub energy_j: f64,
    /// Walking time (s).
    pub time_s: f64,
}

impl TerrainProfile {
    /// Whether every slope is within the vehicle's limits.
    #[must_use]
    pub fn within(&self, v: &TerrainVehicle) -> bool {
        self.max_climb_rad <= v.max_climb_rad + 1e-9
            && self.max_descent_rad <= v.max_descent_rad + 1e-9
            && self.max_roll_rad <= v.max_roll_rad + 1e-9
    }
}

/// One sampled step along a segment.
#[derive(Clone, Copy, Debug)]
struct Step {
    horizontal_m: f64,
    dz_m: f64,
    pitch_rad: f64,
    roll_rad: f64,
}

/// Steps of at most half a cell along `a -> b` on the surface.
fn steps(field: &HeightField, a: DVec2, b: DVec2) -> Option<Vec<Step>> {
    let len = a.distance(b);
    if len <= 1e-12 {
        return Some(Vec::new());
    }
    let heading = (b - a) / len;
    let side = DVec2::new(-heading.y, heading.x);
    let n = (len / (0.5 * field.resolution_m)).ceil().max(1.0) as usize;
    let mut out = Vec::with_capacity(n);
    let mut prev = field.height_at(a)?;
    for k in 1..=n {
        let (p0, p1) = (
            a.lerp(b, (k - 1) as f64 / n as f64),
            a.lerp(b, k as f64 / n as f64),
        );
        let z = field.height_at(p1)?;
        let g = field.gradient_at(p0.lerp(p1, 0.5))?;
        let h = len / n as f64;
        out.push(Step {
            horizontal_m: h,
            dz_m: z - prev,
            pitch_rad: ((z - prev) / h).atan(),
            roll_rad: g.dot(side).abs().atan(),
        });
        prev = z;
    }
    Some(out)
}

fn step_cost(s: &Step, v: &TerrainVehicle, objective: TerrainObjective) -> f64 {
    let surface = s.horizontal_m.hypot(s.dz_m);
    match objective {
        TerrainObjective::HorizontalDistance => s.horizontal_m,
        TerrainObjective::SurfaceDistance => surface,
        TerrainObjective::Energy => v.mass_kg * G_MPS2 * (v.resistance * surface + s.dz_m.max(0.0)),
        TerrainObjective::WalkingTime => {
            s.horizontal_m / v.walking_speed_mps(s.dz_m / s.horizontal_m)
        }
    }
}

fn step_ok(s: &Step, v: &TerrainVehicle) -> bool {
    s.pitch_rad <= v.max_climb_rad
        && -s.pitch_rad <= v.max_descent_rad
        && s.roll_rad <= v.max_roll_rad
}

/// Measures a path on the ground (see [`TerrainProfile`]).
#[must_use]
pub fn terrain_profile(
    field: &HeightField,
    vehicle: &TerrainVehicle,
    path: &TerrainPath,
) -> TerrainProfile {
    let mut p = TerrainProfile::default();
    for w in path.points.windows(2) {
        for s in steps(field, w[0].truncate(), w[1].truncate()).unwrap_or_default() {
            p.horizontal_m += s.horizontal_m;
            p.surface_m += s.horizontal_m.hypot(s.dz_m);
            p.ascent_m += s.dz_m.max(0.0);
            p.descent_m += (-s.dz_m).max(0.0);
            p.max_climb_rad = p.max_climb_rad.max(s.pitch_rad);
            p.max_descent_rad = p.max_descent_rad.max(-s.pitch_rad);
            p.max_roll_rad = p.max_roll_rad.max(s.roll_rad);
            p.energy_j += step_cost(&s, vehicle, TerrainObjective::Energy);
            p.time_s += step_cost(&s, vehicle, TerrainObjective::WalkingTime);
        }
    }
    p
}

/// A* over the height field's nodes with 16-connected moves.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct TerrainAstar {
    /// Expansion budget.
    pub max_expansions: usize,
}

impl Default for TerrainAstar {
    fn default() -> Self {
        Self {
            max_expansions: 5_000_000,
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

impl TerrainAstar {
    /// Lower bound on the cost from `p` (height `z`) to the goal.
    fn heuristic(problem: &TerrainProblem, p: DVec2, z: f64, goal_z: f64) -> f64 {
        let d = p.distance(problem.goal_m);
        let v = &problem.vehicle;
        match problem.objective {
            TerrainObjective::HorizontalDistance => d,
            TerrainObjective::SurfaceDistance => d.hypot(goal_z - z),
            TerrainObjective::Energy => {
                v.mass_kg * G_MPS2 * (v.resistance * d + (goal_z - z).max(0.0))
            }
            TerrainObjective::WalkingTime => d / v.peak_walking_speed_mps(),
        }
    }

    /// Plans from the node nearest the start to the node nearest the goal.
    ///
    /// # Errors
    ///
    /// Returns [`ForesightError::NoSolution`] when the start or goal is off
    /// the field, no path satisfies the limits, or the budget runs out.
    pub fn plan(&self, problem: &TerrainProblem) -> Result<TerrainPath, ForesightError> {
        let field = &problem.field;
        let (nx, ny) = field.dims();
        let none = |m: &str| ForesightError::NoSolution(m.into());
        let start = field
            .nearest_node(problem.start_m)
            .ok_or_else(|| none("start is off the height field"))?;
        let goal = field
            .nearest_node(problem.goal_m)
            .ok_or_else(|| none("goal is off the height field"))?;
        let goal_z = field.node_height(goal.0, goal.1);
        let idx = |(x, y): (usize, usize)| y * nx + x;
        let mut g = vec![f64::INFINITY; nx * ny];
        let mut parent = vec![usize::MAX; nx * ny];
        let mut open = BinaryHeap::new();
        g[idx(start)] = 0.0;
        let h0 = Self::heuristic(
            problem,
            field.node_position(start.0, start.1),
            field.node_height(start.0, start.1),
            goal_z,
        );
        open.push(Reverse((h0.to_bits(), idx(start))));
        let mut expansions = 0usize;
        while let Some(Reverse((_, i))) = open.pop() {
            let (x, y) = (i % nx, i / nx);
            if (x, y) == goal {
                return Ok(Self::reconstruct(problem, &parent, i));
            }
            expansions += 1;
            if expansions > self.max_expansions {
                return Err(none("expansion budget exhausted"));
            }
            let (pa, gi) = (field.node_position(x, y), g[i]);
            for (dx, dy) in MOVES {
                let (cx, cy) = (x as i64 + dx, y as i64 + dy);
                if cx < 0 || cy < 0 || cx >= nx as i64 || cy >= ny as i64 {
                    continue;
                }
                let (cx, cy) = (cx as usize, cy as usize);
                let pb = field.node_position(cx, cy);
                let Some(path) = steps(field, pa, pb) else {
                    continue;
                };
                if problem.enforce_limits && !path.iter().all(|s| step_ok(s, &problem.vehicle)) {
                    continue;
                }
                let cost: f64 = path
                    .iter()
                    .map(|s| step_cost(s, &problem.vehicle, problem.objective))
                    .sum();
                let j = idx((cx, cy));
                if gi + cost < g[j] {
                    g[j] = gi + cost;
                    parent[j] = i;
                    let f = g[j] + Self::heuristic(problem, pb, field.node_height(cx, cy), goal_z);
                    open.push(Reverse((f.max(0.0).to_bits(), j)));
                }
            }
        }
        Err(none("no path within the vehicle's slope limits"))
    }

    fn reconstruct(problem: &TerrainProblem, parent: &[usize], goal_index: usize) -> TerrainPath {
        let field = &problem.field;
        let nx = field.dims().0;
        let mut rev = Vec::new();
        let mut cur = goal_index;
        loop {
            let (x, y) = (cur % nx, cur / nx);
            rev.push(field.node_position(x, y).extend(field.node_height(x, y)));
            if parent[cur] == usize::MAX {
                break;
            }
            cur = parent[cur];
        }
        rev.reverse();
        TerrainPath { points: rev }
    }
}

impl Proposer<TerrainProblem, TerrainPath> for TerrainAstar {
    fn name(&self) -> &str {
        "terrain_astar"
    }

    fn provenance(&self) -> Provenance {
        Provenance::classical("terrain_astar")
    }

    fn propose(
        &self,
        problem: &TerrainProblem,
        _ctx: &mut ProposalContext,
    ) -> Result<Vec<TerrainPath>, ForesightError> {
        Ok(vec![self.plan(problem)?])
    }
}

/// Rejects a path whose climb, descent or side slope exceeds the vehicle's
/// limits anywhere; the margin is the smallest remaining slack (rad).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct TerrainCertifier;

impl Certifier<TerrainProblem, TerrainPath> for TerrainCertifier {
    fn name(&self) -> &str {
        "terrain_certifier"
    }

    fn certify(&self, problem: &TerrainProblem, path: &TerrainPath) -> Certificate {
        if path.points.len() < 2 {
            return Certificate::Rejected {
                reason: "empty path".into(),
                at_time_s: None,
            };
        }
        let p = terrain_profile(&problem.field, &problem.vehicle, path);
        let v = &problem.vehicle;
        let slack = (v.max_climb_rad - p.max_climb_rad)
            .min(v.max_descent_rad - p.max_descent_rad)
            .min(v.max_roll_rad - p.max_roll_rad);
        if slack < -1e-9 {
            Certificate::Rejected {
                reason: format!(
                    "exceeds slope limits: climb {:.1} deg, descent {:.1} deg, roll {:.1} deg",
                    p.max_climb_rad.to_degrees(),
                    p.max_descent_rad.to_degrees(),
                    p.max_roll_rad.to_degrees()
                ),
                at_time_s: None,
            }
        } else {
            Certificate::Certified { margin: slack }
        }
    }
}

/// Prices a terrain path by its [`TerrainProfile`] under one objective.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct TerrainCritic(pub TerrainObjective);

impl Critic<TerrainProblem, TerrainPath> for TerrainCritic {
    fn name(&self) -> &str {
        match self.0 {
            TerrainObjective::HorizontalDistance => "horizontal_m",
            TerrainObjective::SurfaceDistance => "surface_m",
            TerrainObjective::Energy => "energy_j",
            TerrainObjective::WalkingTime => "walking_time_s",
        }
    }

    fn provenance(&self) -> Provenance {
        Provenance::classical("terrain_profile")
    }

    fn cost(&self, problem: &TerrainProblem, path: &TerrainPath) -> Result<f64, ForesightError> {
        let p = terrain_profile(&problem.field, &problem.vehicle, path);
        Ok(match self.0 {
            TerrainObjective::HorizontalDistance => p.horizontal_m,
            TerrainObjective::SurfaceDistance => p.surface_m,
            TerrainObjective::Energy => p.energy_j,
            TerrainObjective::WalkingTime => p.time_s,
        })
    }
}

/// Airspace over terrain for flight planning: a [`VoxelGrid`] whose free
/// cells are between `min_agl_m` and `max_agl_m` above the ground everywhere
/// in the cell's footprint (the ground's highest point bounds the floor, its
/// lowest the ceiling). The grid spans the field horizontally and from the
/// lowest floor to the highest ceiling vertically.
///
/// # Errors
///
/// Returns [`ForesightError::InvalidConfig`] for non-positive resolutions or
/// an empty AGL band.
pub fn airspace_from_heightfield(
    field: &HeightField,
    xy_resolution_m: f64,
    z_resolution_m: f64,
    min_agl_m: f64,
    max_agl_m: f64,
) -> Result<VoxelGrid, ForesightError> {
    if !(xy_resolution_m > 0.0 && z_resolution_m > 0.0 && max_agl_m > min_agl_m) {
        return Err(ForesightError::InvalidConfig(
            "airspace resolutions or AGL band".into(),
        ));
    }
    // Voxels are cubes: use the horizontal resolution vertically too when
    // the requested vertical one differs.
    let res = xy_resolution_m.min(z_resolution_m).max(f64::MIN_POSITIVE);
    let (nx, ny) = field.dims();
    let size = DVec2::new((nx - 1) as f64, (ny - 1) as f64) * field.resolution_m();
    let (lo, hi) = field.height_range_m();
    let origin = field.origin_m().extend(lo + min_agl_m - res);
    let dims = [
        (size.x / res).floor() as usize,
        (size.y / res).floor() as usize,
        ((hi + max_agl_m - origin.z) / res).ceil() as usize + 1,
    ];
    let mut grid = VoxelGrid::new(origin, res, dims)?;
    for iy in 0..dims[1] {
        for ix in 0..dims[0] {
            // Ground extremes over the column's footprint (corners and centre).
            let c = grid.cell_center([ix, iy, 0]).truncate();
            let samples: Vec<f64> = [
                (-0.5, -0.5),
                (0.5, -0.5),
                (-0.5, 0.5),
                (0.5, 0.5),
                (0.0, 0.0),
            ]
            .iter()
            .filter_map(|(a, b)| field.height_at(c + DVec2::new(*a, *b) * res))
            .collect();
            let ground_hi = samples.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            let ground_lo = samples.iter().copied().fold(f64::INFINITY, f64::min);
            for iz in 0..dims[2] {
                let cz = grid.cell_center([ix, iy, iz]).z;
                let free = cz - 0.5 * res >= ground_hi + min_agl_m
                    && cz + 0.5 * res <= ground_lo + max_agl_m;
                grid.set_occupied_cell([ix, iy, iz], !free);
            }
        }
    }
    Ok(grid)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;

    /// A ridge along y with 45 % flanks (24 degrees), 225 m high, at x = 500 m.
    /// No heading stays within the wheeled rover's 20 degrees of climb and 15
    /// degrees of roll: crossing diagonally trades climb for roll.
    fn ridge() -> HeightField {
        HeightField::from_fn(DVec2::ZERO, 10.0, 101, 61, |p| {
            (225.0 - 0.45 * (p.x - 500.0).abs()).max(0.0)
        })
        .unwrap()
    }

    fn problem(field: HeightField, objective: TerrainObjective, enforce: bool) -> TerrainProblem {
        TerrainProblem {
            field: Arc::new(field),
            start_m: DVec2::new(100.0, 300.0),
            goal_m: DVec2::new(900.0, 300.0),
            vehicle: TerrainVehicle::wheeled(),
            objective,
            enforce_limits: enforce,
        }
    }

    #[test]
    fn bilinear_height_and_gradient() {
        let f = HeightField::from_fn(DVec2::ZERO, 2.0, 5, 5, |p| 3.0 * p.x + 0.5 * p.y).unwrap();
        assert!((f.height_at(DVec2::new(3.0, 5.0)).unwrap() - 11.5).abs() < 1e-12);
        let g = f.gradient_at(DVec2::new(3.0, 5.0)).unwrap();
        assert!((g - DVec2::new(3.0, 0.5)).length() < 1e-12);
        assert!(f.height_at(DVec2::new(9.0, 1.0)).is_none());
    }

    #[test]
    fn text_roundtrip() {
        let f = HeightField::from_text("# test\n3 2 5.0\n1,2,3\n4 5 6\n").unwrap();
        assert_eq!(f.dims(), (3, 2));
        assert_eq!(f.node_height(2, 1), 6.0);
        assert!(HeightField::from_text("3 2 5.0\n1 2\n").is_err());
    }

    #[test]
    fn a_costmap_path_crosses_a_ridge_the_rover_cannot_climb() {
        // 24 degrees > the wheeled rover's 20 degrees, and no diagonal helps.
        let blind = TerrainAstar::default()
            .plan(&problem(
                ridge(),
                TerrainObjective::HorizontalDistance,
                false,
            ))
            .unwrap();
        let p = terrain_profile(&ridge(), &TerrainVehicle::wheeled(), &blind);
        assert!(p.max_climb_rad > TerrainVehicle::wheeled().max_climb_rad);
        assert!(!TerrainCertifier
            .certify(&problem(ridge(), TerrainObjective::Energy, true), &blind)
            .is_certified());
        assert!(TerrainAstar::default()
            .plan(&problem(ridge(), TerrainObjective::Energy, true))
            .is_err());
    }

    #[test]
    fn a_gentler_ridge_is_climbed_and_energy_counts_the_lift() {
        let gentle = HeightField::from_fn(DVec2::ZERO, 10.0, 101, 61, |p| {
            (100.0 - 0.25 * (p.x - 500.0).abs()).max(0.0)
        })
        .unwrap();
        let path = TerrainAstar::default()
            .plan(&problem(gentle.clone(), TerrainObjective::Energy, true))
            .unwrap();
        let v = TerrainVehicle::wheeled();
        let p = terrain_profile(&gentle, &v, &path);
        assert!(p.within(&v));
        assert!((p.ascent_m - 100.0).abs() < 1.0, "{}", p.ascent_m);
        let lift = v.mass_kg * G_MPS2 * 100.0;
        assert!(p.energy_j > lift && p.energy_j < lift + v.mass_kg * G_MPS2 * v.resistance * 900.0);
    }

    #[test]
    fn side_slope_limits_force_a_switchback_free_route() {
        // A slope tilted across the direct route: rolling 18 degrees along the
        // straight line; the rover (15 deg roll) must go along the fall line.
        let tilted = HeightField::from_fn(DVec2::ZERO, 10.0, 101, 61, |p| 0.325 * p.y).unwrap();
        let mut pr = problem(tilted.clone(), TerrainObjective::SurfaceDistance, true);
        pr.vehicle.max_climb_rad = 25f64.to_radians();
        let path = TerrainAstar::default().plan(&pr).unwrap();
        let p = terrain_profile(&tilted, &pr.vehicle, &path);
        assert!(p.within(&pr.vehicle), "{p:?}");
    }

    #[test]
    fn walking_time_prefers_gentle_slopes() {
        let v = TerrainVehicle::legged();
        assert!(v.walking_speed_mps(-0.05) > v.walking_speed_mps(0.0));
        assert!(v.walking_speed_mps(0.0) > v.walking_speed_mps(0.3));
        assert!(v.walking_speed_mps(-0.3) > v.walking_speed_mps(0.3));
    }

    #[test]
    fn grade_decay_sets_the_slowdown_and_defaults_to_tobler() {
        let hiker = TerrainVehicle::legged();
        approx::assert_relative_eq!(hiker.grade_decay, 3.5);
        let stairs = TerrainVehicle {
            grade_decay: 1.6,
            ..hiker
        };
        // Same on the flat, faster up a 31 degree flight of stairs.
        approx::assert_relative_eq!(stairs.walking_speed_mps(0.0), hiker.walking_speed_mps(0.0));
        assert!(stairs.walking_speed_mps(0.6) > 2.0 * hiker.walking_speed_mps(0.6));
        // Older serialized vehicles without the field read as Tobler's.
        let mut json = serde_json::to_value(stairs).unwrap();
        json.as_object_mut().unwrap().remove("grade_decay");
        let back: TerrainVehicle = serde_json::from_value(json).unwrap();
        approx::assert_relative_eq!(back.grade_decay, 3.5);
    }

    #[test]
    fn airspace_follows_the_ground() {
        let f = ridge();
        let air = airspace_from_heightfield(&f, 20.0, 20.0, 30.0, 150.0).unwrap();
        // Above the crest: free between 30 and 150 m AGL, not below.
        let crest = DVec3::new(500.0, 300.0, 225.0);
        assert!(air.sphere_collides(crest + DVec3::Z * 10.0, 1.0));
        assert!(!air.sphere_collides(crest + DVec3::Z * 90.0, 1.0));
        assert!(air.sphere_collides(crest + DVec3::Z * 400.0, 1.0));
    }

    #[test]
    fn synthetic_mountains_are_deterministic() {
        let a = HeightField::fractal_mountain(3, 65, 20.0);
        assert_eq!(a, HeightField::fractal_mountain(3, 65, 20.0));
        let (lo, hi) = a.height_range_m();
        assert!(hi - lo > 100.0, "{lo} {hi}");
    }
}
