//! People forecast along a floor plan.
//!
//! A constant-velocity forecast runs straight on through walls: someone
//! walking down a corridor that turns, or about to come round a corner, is
//! forecast into the wall, and not where they will be. [`FloorPlanForecaster`]
//! instead expects a walking person to keep walking at their speed along
//! shortest ways over the walkable floor ([`FloorGrid`]): round corners,
//! along corridors, into rooms. It keeps up to `max_modes` ways that start
//! out roughly the way they are heading, weighted by how well they do;
//! someone standing is expected to stay. Off the plan, or with nowhere
//! ahead to go, it falls back to constant velocity.
//!
//! Where the floor is open ahead, walls do not decide the way and people
//! mostly keep walking straight on. So it also keeps the constant-velocity
//! way, weighted `straight_weight` times the square of the share of the
//! lookahead over which that straight line stays on the floor: all of it
//! on open floor, little of it heading into a wall.

use std::cmp::Reverse;
use std::collections::BinaryHeap;

use glam::{DVec2, DVec3};
use robot_foresight::{
    AgentForecast, AgentTrack, ForecastSet, Forecaster, ForesightError, Provenance, TimedState,
    TrajectoryMode,
};
use serde::{Deserialize, Serialize};

/// Where people can walk on one floor: a grid of free cells.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FloorGrid {
    /// Centre of cell (0, 0) (m).
    pub origin_m: DVec2,
    /// Cell size (m).
    pub cell_m: f64,
    /// Cells along x.
    pub nx: usize,
    /// Cells along y.
    pub ny: usize,
    /// Walkable cells, row by row (`y * nx + x`).
    pub free: Vec<bool>,
    /// Height of the floor (m): a track is on the floor nearest its height.
    pub z_m: f64,
}

impl FloorGrid {
    /// A floor plan.
    ///
    /// # Errors
    ///
    /// [`ForesightError::InvalidConfig`] when `free` is not `nx * ny` long or
    /// the cell size is not positive.
    pub fn new(
        origin_m: DVec2,
        cell_m: f64,
        nx: usize,
        ny: usize,
        free: Vec<bool>,
        z_m: f64,
    ) -> Result<Self, ForesightError> {
        if free.len() != nx * ny || cell_m.is_nan() || cell_m <= 0.0 {
            return Err(ForesightError::InvalidConfig("floor grid size".into()));
        }
        Ok(Self {
            origin_m,
            cell_m,
            nx,
            ny,
            free,
            z_m,
        })
    }

    /// Centre of cell `i` (m).
    #[must_use]
    pub fn centre(&self, i: usize) -> DVec2 {
        self.origin_m + DVec2::new((i % self.nx) as f64, (i / self.nx) as f64) * self.cell_m
    }

    /// The free cell nearest `p` within `within_m`, if any.
    #[must_use]
    pub fn nearest_free(&self, p: DVec2, within_m: f64) -> Option<usize> {
        let c = (p - self.origin_m) / self.cell_m;
        let (cx, cy) = (c.x.round() as i64, c.y.round() as i64);
        let r = (within_m / self.cell_m).ceil() as i64;
        let mut best: Option<(f64, usize)> = None;
        for y in cy - r..=cy + r {
            for x in cx - r..=cx + r {
                if x < 0 || y < 0 || x as usize >= self.nx || y as usize >= self.ny {
                    continue;
                }
                let i = y as usize * self.nx + x as usize;
                let d = self.centre(i).distance(p);
                if self.free[i] && d <= within_m && best.is_none_or(|b| d < b.0) {
                    best = Some((d, i));
                }
            }
        }
        best.map(|b| b.1)
    }

    /// Whether the straight line from `a` to `b` stays on free cells.
    #[must_use]
    pub fn sees(&self, a: DVec2, b: DVec2) -> bool {
        let n = (a.distance(b) / (0.5 * self.cell_m)).ceil().max(1.0) as usize;
        (0..=n).all(|k| {
            let q = (a.lerp(b, k as f64 / n as f64) - self.origin_m) / self.cell_m;
            let (x, y) = (q.x.round(), q.y.round());
            x >= 0.0
                && y >= 0.0
                && (x as usize) < self.nx
                && (y as usize) < self.ny
                && self.free[y as usize * self.nx + x as usize]
        })
    }

    /// How far from `a` the straight line along unit `dir` stays on free
    /// cells, up to `max_m`.
    #[must_use]
    pub fn clear_m(&self, a: DVec2, dir: DVec2, max_m: f64) -> f64 {
        let step = 0.5 * self.cell_m;
        let n = (max_m / step).ceil().max(1.0) as usize;
        for k in 1..=n {
            let d = (k as f64 * step).min(max_m);
            let q = (a + dir * d - self.origin_m) / self.cell_m;
            let (x, y) = (q.x.round(), q.y.round());
            let free = x >= 0.0
                && y >= 0.0
                && (x as usize) < self.nx
                && (y as usize) < self.ny
                && self.free[y as usize * self.nx + x as usize];
            if !free {
                return (d - step).max(0.0);
            }
        }
        max_m
    }

    /// `way` with its corners cut wherever the floor allows: from each
    /// point, straight on to the farthest point after it in sight. A way
    /// over open floor becomes a straight line; one round a wall keeps its
    /// bend.
    #[must_use]
    pub fn straighten(&self, way: &[DVec2]) -> Vec<DVec2> {
        let Some(&first) = way.first() else {
            return Vec::new();
        };
        let mut out = vec![first];
        let mut i = 0;
        while i + 1 < way.len() {
            let j = (i + 2..way.len())
                .rev()
                .find(|&j| self.sees(way[i], way[j]))
                .unwrap_or(i + 1);
            out.push(way[j]);
            i = j;
        }
        out
    }

    /// Shortest ways over free cells (8-connected) from `a`, out to
    /// `max_m`: each cell's distance (infinite beyond) and the cell before
    /// it (`usize::MAX` where unreached).
    #[must_use]
    pub fn shortest_ways(&self, a: usize, max_m: f64) -> (Vec<f64>, Vec<usize>) {
        let mut dist = vec![f64::INFINITY; self.free.len()];
        let mut prev = vec![usize::MAX; self.free.len()];
        dist[a] = 0.0;
        prev[a] = a;
        let mut open = BinaryHeap::from([Reverse((0u64, a))]);
        while let Some(Reverse((d, i))) = open.pop() {
            let d = f64::from_bits(d);
            if d > dist[i] {
                continue;
            }
            let (x, y) = ((i % self.nx) as i64, (i / self.nx) as i64);
            for (dx, dy) in [
                (1, 0),
                (-1, 0),
                (0, 1),
                (0, -1),
                (1, 1),
                (1, -1),
                (-1, 1),
                (-1, -1),
            ] {
                let (u, v) = (x + dx, y + dy);
                if u < 0 || v < 0 || u as usize >= self.nx || v as usize >= self.ny {
                    continue;
                }
                let j = v as usize * self.nx + u as usize;
                let step = if dx != 0 && dy != 0 {
                    self.cell_m * std::f64::consts::SQRT_2
                } else {
                    self.cell_m
                };
                let nd = d + step;
                if self.free[j] && nd < dist[j] && nd <= max_m {
                    dist[j] = nd;
                    prev[j] = i;
                    open.push(Reverse((nd.to_bits(), j)));
                }
            }
        }
        (dist, prev)
    }
}

/// Forecasts people along shortest ways over a floor plan (see the module
/// docs).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FloorPlanForecaster {
    /// The floors; each track is on the one nearest its height.
    pub floors: Vec<FloorGrid>,
    /// Spacing of the forecast states (s).
    pub dt_s: f64,
    /// Position standard deviation at the forecast time (m).
    pub sigma0_m: f64,
    /// Standard deviation growth per second of lookahead (m/s).
    pub sigma_growth_mps: f64,
    /// Ways kept per person.
    pub max_modes: usize,
    /// How sharply ways are weighted by how well they start out the way the
    /// person is heading: `exp(concentration * cos)`.
    pub concentration: f64,
    /// Below this speed a person is standing (m/s).
    pub min_speed_mps: f64,
    /// Velocity from the track's last this many seconds (s).
    pub velocity_window_s: f64,
    /// Ways whose ends are closer than this are one way (m).
    pub separation_m: f64,
    /// The direction a way is heading is taken this far along it (m).
    pub heading_m: f64,
    /// A track farther than this from any free cell is off the plan (m).
    pub snap_m: f64,
    /// Probability of the straight (constant-velocity) way when it stays on
    /// the floor over the whole lookahead; scaled by the square of the
    /// share of the lookahead before it leaves it. 0 forecasts only along the floor plan.
    #[serde(default)]
    pub straight_weight: f64,
}

impl FloorPlanForecaster {
    /// The forecaster with defaults: up to three ways, uncertainty 5 cm
    /// growing 15 cm/s, states every 0.2 s.
    #[must_use]
    pub fn new(floors: Vec<FloorGrid>) -> Self {
        Self {
            floors,
            dt_s: 0.2,
            sigma0_m: 0.05,
            sigma_growth_mps: 0.15,
            max_modes: 3,
            concentration: 8.0,
            min_speed_mps: 0.3,
            velocity_window_s: 0.4,
            separation_m: 1.5,
            heading_m: 1.0,
            snap_m: 1.0,
            straight_weight: 0.5,
        }
    }

    /// Velocity over the last `velocity_window_s` of the track.
    fn velocity(&self, track: &AgentTrack) -> DVec3 {
        let h = &track.history;
        let Some(last) = h.last() else {
            return DVec3::ZERO;
        };
        let first = h
            .iter()
            .rev()
            .find(|s| last.t_s - s.t_s >= self.velocity_window_s - 1e-9)
            .unwrap_or(&h[0]);
        let dt = last.t_s - first.t_s;
        if dt > 1e-9 {
            (last.position_m - first.position_m) / dt
        } else {
            last.velocity_mps
        }
    }

    /// The ways someone at `p` walking at `v` (horizontal) may go over
    /// `floor`, out to `reach_m`: (weight, way as points).
    fn ways(
        &self,
        floor: &FloorGrid,
        start: usize,
        p: DVec2,
        v: DVec2,
        reach_m: f64,
    ) -> Vec<(f64, Vec<DVec2>)> {
        let (dist, prev) = floor.shortest_ways(start, reach_m);
        let mut order: Vec<usize> = (0..dist.len()).filter(|i| dist[*i].is_finite()).collect();
        order.sort_by(|a, b| dist[*a].total_cmp(&dist[*b]));
        // Where each way is headed: its cell `heading_m` out.
        let mut first = vec![usize::MAX; dist.len()];
        let mut has_next = vec![false; dist.len()];
        for &i in &order {
            first[i] = if dist[i] <= self.heading_m {
                i
            } else {
                first[prev[i]]
            };
            if i != start {
                has_next[prev[i]] = true;
            }
        }
        // Ends: as far as they get, or where the floor runs out before.
        // Each is weighted by how well its way starts out the way they are
        // heading, and by how far it goes (a corner just ahead is less
        // likely than the way on past it): exp(concentration * cos) *
        // distance / reach.
        let heading = v.normalize_or_zero();
        let mut scored: Vec<(f64, usize)> = order
            .iter()
            .copied()
            .filter(|&i| {
                dist[i] >= reach_m - 2.0 * floor.cell_m
                    || (dist[i] > self.heading_m && !has_next[i])
            })
            .filter_map(|i| {
                let dir = (floor.centre(first[i]) - p).normalize_or_zero();
                let cos = dir.dot(heading);
                (cos > 0.0).then(|| {
                    (
                        (self.concentration * cos).exp() * (dist[i] / reach_m).min(1.0),
                        i,
                    )
                })
            })
            .collect();
        scored.sort_by(|a, b| b.0.total_cmp(&a.0));
        // A few well-separated candidates, then each straightened and
        // weighted again by where its straightened way heads.
        let mut candidates: Vec<usize> = Vec::new();
        for (_, i) in scored {
            if candidates.len() == 4 * self.max_modes {
                break;
            }
            if candidates
                .iter()
                .all(|j| floor.centre(*j).distance(floor.centre(i)) > self.separation_m)
            {
                candidates.push(i);
            }
        }
        let mut ways: Vec<(f64, Vec<DVec2>)> = candidates
            .into_iter()
            .filter_map(|end| {
                let mut way = vec![floor.centre(end)];
                let mut i = end;
                while i != start {
                    i = prev[i];
                    way.push(floor.centre(i));
                }
                way.push(p);
                way.reverse();
                let way = floor.straighten(&way);
                let cos = (along(&way, self.heading_m) - p)
                    .normalize_or_zero()
                    .dot(heading);
                (cos > 0.0).then(|| {
                    (
                        (self.concentration * cos).exp() * (dist[end] / reach_m).min(1.0),
                        way,
                    )
                })
            })
            .collect();
        ways.sort_by(|a, b| b.0.total_cmp(&a.0));
        ways.truncate(self.max_modes);
        ways
    }
}

/// The point `d` along polyline `way` (its end beyond).
fn along(way: &[DVec2], d: f64) -> DVec2 {
    let mut left = d.max(0.0);
    for w in way.windows(2) {
        let len = w[0].distance(w[1]);
        if left <= len {
            return if len > 0.0 {
                w[0].lerp(w[1], left / len)
            } else {
                w[0]
            };
        }
        left -= len;
    }
    *way.last().unwrap_or(&DVec2::ZERO)
}

impl Forecaster for FloorPlanForecaster {
    fn provenance(&self) -> Provenance {
        Provenance::classical("floor_plan")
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
        let taus: Vec<f64> = (0..=steps)
            .map(|k| (k as f64 * self.dt_s).min(horizon_s))
            .collect();
        let mut agents = Vec::with_capacity(tracks.len());
        for track in tracks {
            let last = *track
                .history
                .last()
                .ok_or_else(|| ForesightError::InvalidInput(format!("track {}", track.agent_id)))?;
            let v = self.velocity(track);
            let flat = v.truncate();
            let speed = flat.length();
            let p = last.position_m;
            let lead = now_s - last.t_s;
            let state = |tau: f64, q: DVec3| TimedState {
                t_s: now_s + tau,
                position_m: q,
                velocity_mps: DVec3::ZERO,
            };
            let floor = self
                .floors
                .iter()
                .min_by(|a, b| (a.z_m - p.z).abs().total_cmp(&(b.z_m - p.z).abs()));
            let ways = match floor {
                Some(f) if speed >= self.min_speed_mps => f
                    .nearest_free(p.truncate(), self.snap_m)
                    .map(|start| {
                        let reach = speed * (lead + horizon_s) + f.cell_m;
                        self.ways(f, start, p.truncate(), flat, reach)
                    })
                    .unwrap_or_default(),
                _ => Vec::new(),
            };
            let modes = if speed < self.min_speed_mps {
                // Standing: stays.
                vec![TrajectoryMode {
                    probability: 1.0,
                    states: taus.iter().map(|&tau| state(tau, p)).collect(),
                }]
            } else if ways.is_empty() {
                // Off the plan, or nowhere ahead: constant velocity.
                vec![TrajectoryMode {
                    probability: 1.0,
                    states: taus
                        .iter()
                        .map(|&tau| state(tau, p + v * (lead + tau)))
                        .collect(),
                }]
            } else {
                // The straight way, weighted by how far it stays on the
                // floor; ways that end where it does are folded into it.
                let reach = speed * (lead + horizon_s);
                let straight_end = p.truncate() + flat / speed * reach;
                let w_straight = match floor {
                    Some(f) if self.straight_weight > 0.0 => {
                        let share = f.clear_m(p.truncate(), flat / speed, reach) / reach.max(1e-9);
                        self.straight_weight.min(1.0) * share * share
                    }
                    _ => 0.0,
                };
                let mut folded = 0.0;
                let mut kept: Vec<&(f64, Vec<DVec2>)> = Vec::new();
                let total: f64 = ways.iter().map(|w| w.0).sum();
                for w in &ways {
                    if w_straight > 0.0
                        && along(&w.1, reach).distance(straight_end) <= self.separation_m
                    {
                        folded += w.0 / total;
                    } else {
                        kept.push(w);
                    }
                }
                let rest = 1.0 - w_straight;
                let p_straight = w_straight + rest * folded;
                let mut modes: Vec<TrajectoryMode> = Vec::new();
                if p_straight > 0.0 {
                    modes.push(TrajectoryMode {
                        probability: p_straight,
                        states: taus
                            .iter()
                            .map(|&tau| state(tau, p + v * (lead + tau)))
                            .collect(),
                    });
                }
                let kept_total: f64 = kept.iter().map(|w| w.0).sum();
                modes.extend(
                    kept.iter()
                        .take(
                            self.max_modes
                                .saturating_sub(usize::from(p_straight > 0.0))
                                .max(1),
                        )
                        .map(|(w, way)| TrajectoryMode {
                            probability: rest * (1.0 - folded) * w / kept_total,
                            states: taus
                                .iter()
                                .map(|&tau| {
                                    state(tau, along(way, speed * (lead + tau)).extend(p.z))
                                })
                                .collect(),
                        }),
                );
                let sum: f64 = modes.iter().map(|m| m.probability).sum();
                for m in &mut modes {
                    m.probability /= sum;
                }
                modes
            };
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

    /// An L-shaped corridor 1 m wide: along x from (0, 0) to (10, 0), then
    /// up y to (10, 10); cells of 0.25 m.
    fn corridor() -> FloorGrid {
        let (cell, nx, ny) = (0.25, 45, 45);
        let free = (0..nx * ny)
            .map(|i| {
                let p = DVec2::new((i % nx) as f64, (i / nx) as f64) * cell;
                (p.y <= 1.0 && p.x <= 11.0) || (p.x >= 10.0 && p.x <= 11.0 && p.y <= 11.0)
            })
            .collect();
        FloorGrid::new(DVec2::ZERO, cell, nx, ny, free, 0.0).unwrap()
    }

    fn walking(p0: DVec2, v: DVec2) -> AgentTrack {
        AgentTrack {
            agent_id: 1,
            radius_m: 0.25,
            history: (0..5)
                .map(|k| {
                    let t = -1.0 + 0.25 * f64::from(k);
                    TimedState {
                        t_s: t,
                        position_m: (p0 + v * t).extend(0.0),
                        velocity_mps: DVec3::ZERO,
                    }
                })
                .collect(),
        }
    }

    #[test]
    fn follows_the_corridor_round_the_corner() {
        let f = FloorPlanForecaster::new(vec![corridor()]);
        // Walking along x at 1 m/s, 2 m before the corner.
        let track = walking(DVec2::new(8.0, 0.5), DVec2::X);
        let set = f.forecast(&[track], 0.0, 6.0).unwrap();
        let best = set.agents[0]
            .modes
            .iter()
            .max_by(|a, b| a.probability.total_cmp(&b.probability))
            .unwrap();
        let end = best.states.last().unwrap().position_m;
        // 6 m on: round the corner (cutting it) and 3-5 m up the other leg, not at
        // x = 14 inside the wall.
        assert!((10.0..=11.0).contains(&end.x), "{end}");
        assert!((2.5..=5.0).contains(&end.y), "{end}");
        let cv = robot_foresight::ConstantVelocityForecaster {
            dt_s: 0.2,
            sigma0_m: 0.05,
            sigma_growth_mps: 0.15,
        };
        let straight = cv
            .forecast(&[walking(DVec2::new(8.0, 0.5), DVec2::X)], 0.0, 6.0)
            .unwrap();
        let cv_end = straight.agents[0].modes[0]
            .states
            .last()
            .unwrap()
            .position_m;
        assert!(cv_end.x > 13.0, "{cv_end}");
    }

    #[test]
    fn straight_way_weighed_by_open_floor_ahead() {
        // Open floor: the straight way is the most likely one.
        let open = FloorGrid::new(DVec2::ZERO, 0.25, 80, 80, vec![true; 6400], 0.0).unwrap();
        let f = FloorPlanForecaster::new(vec![open]);
        let set = f
            .forecast(&[walking(DVec2::new(3.0, 10.0), DVec2::X)], 0.0, 4.0)
            .unwrap();
        let best = set.agents[0]
            .modes
            .iter()
            .max_by(|a, b| a.probability.total_cmp(&b.probability))
            .unwrap();
        assert!(best.probability >= 0.5, "{}", best.probability);
        let end = best.states.last().unwrap().position_m;
        assert!((end.y - 10.0).abs() < 0.3 && end.x > 6.5, "{end}");
        // Off: only ways along the floor plan.
        let mut g = f.clone();
        g.straight_weight = 0.0;
        let set = g
            .forecast(&[walking(DVec2::new(8.0, 0.5), DVec2::X)], 0.0, 6.0)
            .unwrap();
        assert!(set.agents[0].modes.len() <= g.max_modes);
    }

    #[test]
    fn straight_on_open_floor() {
        let (nx, ny) = (40, 40);
        let room = FloorGrid::new(DVec2::ZERO, 0.25, nx, ny, vec![true; nx * ny], 0.0).unwrap();
        let f = FloorPlanForecaster::new(vec![room]);
        let set = f
            .forecast(&[walking(DVec2::new(2.0, 5.1), DVec2::X)], 0.0, 3.0)
            .unwrap();
        let best = set.agents[0]
            .modes
            .iter()
            .max_by(|a, b| a.probability.total_cmp(&b.probability))
            .unwrap();
        // As constant velocity would have it, within a cell.
        for s in &best.states {
            let cv = DVec2::new(2.0 + s.t_s, 5.1);
            assert!(
                s.position_m.truncate().distance(cv) < 0.25,
                "{} at {}",
                s.position_m,
                s.t_s
            );
        }
    }

    #[test]
    fn standing_stays_and_off_the_plan_goes_straight() {
        let f = FloorPlanForecaster::new(vec![corridor()]);
        let standing = walking(DVec2::new(5.0, 0.5), DVec2::ZERO);
        let lost = walking(DVec2::new(5.0, 6.0), DVec2::Y);
        let set = f.forecast(&[standing, lost], 0.0, 3.0).unwrap();
        let s = &set.agents[0].modes;
        assert_eq!(s.len(), 1);
        assert!(
            s[0].states
                .last()
                .unwrap()
                .position_m
                .distance(DVec3::new(5.0, 0.5, 0.0))
                < 1e-9
        );
        let l = &set.agents[1].modes;
        assert_eq!(l.len(), 1);
        assert!((l[0].states.last().unwrap().position_m.y - 9.0).abs() < 1e-6);
    }

    #[test]
    fn probabilities_sum_to_one_and_ways_start_ahead() {
        // An open room: every way ahead is possible.
        let (nx, ny) = (40, 40);
        let room = FloorGrid::new(DVec2::ZERO, 0.25, nx, ny, vec![true; nx * ny], 0.0).unwrap();
        let f = FloorPlanForecaster::new(vec![room]);
        let set = f
            .forecast(&[walking(DVec2::new(2.0, 5.0), DVec2::X)], 0.0, 3.0)
            .unwrap();
        let modes = &set.agents[0].modes;
        assert!(!modes.is_empty() && modes.len() <= 3);
        let sum: f64 = modes.iter().map(|m| m.probability).sum();
        assert!((sum - 1.0).abs() < 1e-9);
        for m in modes {
            let e = m.states.last().unwrap().position_m;
            assert!(e.x > 2.5, "{e}");
        }
    }
}
