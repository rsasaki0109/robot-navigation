//! The README's hero GIF: a drone navigating a mountain valley in 3D space
//! and time, against forecasts of everything that moves.
//!
//! Every 0.6 s the drone re-forecasts the world and replans with
//! `SpaceTimeAstar` in a voxel airspace built from the terrain (4-70 m above
//! the ground):
//!
//! - two other drones are forecast by a blend of a learned multimodal model
//!   (a stand-in: keep going, or turn left or right) and constant velocity,
//!   drawn as the airspace voxels each likely future may occupy over the
//!   next 6 s (faded with lookahead, widening with uncertainty) plus fans
//!   of the modes;
//! - hikers on the valley trail are forecast along the trail
//!   (`RouteForecaster`);
//! - the ego drone's own plan is drawn as a time-coloured line with ghosts
//!   of where it will be in 1 to 4 s;
//! - the same planner fed only the present (every agent frozen where it is,
//!   as a costmap sees it) is flown alongside in grey, until it collides.
//!
//! A small z-buffered rasteriser renders each frame; no data or GPU needed.
//!
//! ```bash
//! cargo run --release --example hero_3d -- hero_3d.gif
//! ```

use std::sync::Arc;

use glam::{DVec2, DVec3};
use robot_foresight::{
    AgentTrack, BlendedForecaster, ConstantVelocityForecaster, FnModel, ForecastSet, Forecaster,
    LearnedForecaster, TimedState,
};
use robot_navigation::{
    airspace_from_heightfield, HeightField, KinematicLimits, NavProblem, RouteForecaster,
    SpaceTimeAstar, Trajectory3, VoxelGrid, Waypoint3,
};

const W: usize = 560;
const H: usize = 315;
const FRAME_DT_S: f64 = 0.3;
const REPLAN_EVERY: usize = 2; // frames
const SIM_S: f64 = 34.0;

// ---------------------------------------------------------------- world

fn terrain() -> HeightField {
    HeightField::from_fn(DVec2::ZERO, 5.0, 81, 81, |p| {
        let d = p.y - 205.0;
        let wall = if d > 0.0 {
            (85.0 + 20.0 * (p.x / 55.0).sin()) * (d / 195.0).powf(1.6)
        } else {
            35.0 * (-d / 205.0).powf(1.8)
        };
        let hill =
            26.0 * (-(p - DVec2::new(215.0, 200.0)).length_squared() / (2.0 * 32.0 * 32.0)).exp();
        let rough = 3.0 * (p.x / 13.0 + p.y / 17.0).sin()
            + 2.0 * (p.x / 7.0 - p.y / 11.0).sin()
            + 4.0 * (p.x / 31.0).sin() * (p.y / 23.0).cos();
        12.0 + wall + hill + rough
    })
    .expect("terrain")
}

fn ground(field: &HeightField, p: DVec2) -> f64 {
    field.height_at(p).unwrap_or(0.0)
}

/// The valley trail, west to east, on the ground.
fn trail(field: &HeightField) -> Vec<DVec3> {
    (0..=40)
        .map(|k| {
            let x = 10.0 * f64::from(k);
            let p = DVec2::new(x, 215.0 + 12.0 * (x / 60.0).sin());
            p.extend(ground(field, p) + 0.9)
        })
        .collect()
}

#[derive(Clone)]
struct Agent {
    id: u64,
    radius_m: f64,
    colour: [f32; 3],
    /// True position at time t.
    path: fn(&HeightField, &[DVec3], f64) -> DVec3,
}

fn along(trail: &[DVec3], s: f64) -> DVec3 {
    let mut left = s.max(0.0);
    for w in trail.windows(2) {
        let len = w[0].distance(w[1]);
        if left <= len {
            return w[0].lerp(w[1], left / len);
        }
        left -= len;
    }
    *trail.last().expect("trail")
}

fn drone_a(_: &HeightField, _: &[DVec3], t: f64) -> DVec3 {
    // Head-on down the valley at the ego's cruise altitude, banking north
    // once past x = 140.
    let turn_t = (390.0 - 140.0) / 11.0;
    let p = if t < turn_t {
        DVec2::new(390.0 - 11.0 * t, 216.0)
    } else {
        let u = t - turn_t;
        DVec2::new(140.0 - 6.0 * u, 216.0 + 9.0 * u)
    };
    p.extend(48.0)
}

fn drone_b(_: &HeightField, _: &[DVec3], t: f64) -> DVec3 {
    // Crossing the valley south to north at x = 140, over the valley floor
    // at 13 s.
    DVec2::new(140.0, 201.0 + 12.0 * (t - 13.0)).extend(42.0)
}

fn hiker_east(_: &HeightField, trail: &[DVec3], t: f64) -> DVec3 {
    along(trail, 60.0 + 1.3 * t)
}

fn hiker_west(_: &HeightField, trail: &[DVec3], t: f64) -> DVec3 {
    let total: f64 = trail.windows(2).map(|w| w[0].distance(w[1])).sum();
    along(trail, total - 40.0 - 1.2 * t)
}

fn agents() -> Vec<Agent> {
    vec![
        Agent {
            id: 1,
            radius_m: 2.0,
            colour: [0.95, 0.25, 0.25],
            path: drone_a,
        },
        Agent {
            id: 2,
            radius_m: 2.0,
            colour: [0.95, 0.45, 0.2],
            path: drone_b,
        },
        Agent {
            id: 3,
            radius_m: 0.6,
            colour: [1.0, 0.8, 0.2],
            path: hiker_east,
        },
        Agent {
            id: 4,
            radius_m: 0.6,
            colour: [1.0, 0.8, 0.2],
            path: hiker_west,
        },
    ]
}

/// The last 2 s of an agent's motion. A `snapshot` track has the agent
/// standing where it is now: what a planner that only sees the present
/// (a costmap) knows.
fn track(a: &Agent, field: &HeightField, trail: &[DVec3], now: f64, snapshot: bool) -> AgentTrack {
    AgentTrack {
        agent_id: a.id,
        radius_m: a.radius_m,
        history: (0..=8)
            .map(|k| {
                let t = if snapshot {
                    now
                } else {
                    now - 2.0 + 0.25 * f64::from(k)
                };
                let t_s = now - 2.0 + 0.25 * f64::from(k);
                TimedState {
                    t_s,
                    position_m: (a.path)(field, trail, t),
                    velocity_mps: DVec3::ZERO,
                }
            })
            .collect(),
    }
}

/// Stand-in for a trained multimodal intent model (history 2, 3 modes):
/// keep going, or turn 50 degrees left or right, at the current speed.
fn intent() -> FnModel<impl Fn(&[f32]) -> Vec<f32>> {
    FnModel::new("drone_intent_standin_v0", 9, 12, |x| {
        let (vx, vy, vz) = (x[6], x[7], x[8]);
        let rot = |a: f32| (vx * a.cos() - vy * a.sin(), vx * a.sin() + vy * a.cos());
        let (lx, ly) = rot(0.87);
        let (rx, ry) = rot(-0.87);
        vec![0.6, vx, vy, vz, 0.0, lx, ly, vz, -0.3, rx, ry, vz]
    })
}

struct Frame {
    t: f64,
    ego: DVec3,
    plan: Trajectory3,
    forecast: ForecastSet,
}

fn simulate(
    field: &Arc<HeightField>,
    air: &Arc<VoxelGrid>,
    trail: &[DVec3],
    snapshot: bool,
) -> Vec<Frame> {
    let agents = agents();
    let drones: Vec<&Agent> = agents.iter().filter(|a| a.radius_m > 1.0).collect();
    let hikers: Vec<&Agent> = agents.iter().filter(|a| a.radius_m <= 1.0).collect();
    let learned = LearnedForecaster::new(intent(), 2, 3).expect("intent shape");
    let cv = ConstantVelocityForecaster {
        dt_s: 0.25,
        sigma0_m: 0.3,
        sigma_growth_mps: 0.6,
    };
    let blend = BlendedForecaster {
        primary: learned,
        secondary: cv,
        secondary_weight: 0.3,
    };
    let route = RouteForecaster {
        sigma_growth_mps: 0.15,
        ..RouteForecaster::new(vec![trail.to_vec()])
    };
    let lift = |p: DVec2, agl: f64| p.extend(ground(field, p) + agl);
    let goal = lift(DVec2::new(385.0, 200.0), 18.0);
    let mut ego = lift(DVec2::new(15.0, 200.0), 18.0);
    let planner = SpaceTimeAstar {
        wait_s: 0.5,
        time_bucket_s: 0.5,
        max_duration_s: 60.0,
        risk_weight: 4.0,
        heuristic_weight: 1.3,
        max_expansions: 400_000,
    };
    let mut plan = Trajectory3::new(vec![Waypoint3 {
        t_s: 0.0,
        position_m: ego,
    }]);
    let mut forecast = ForecastSet::empty(0.0);
    let mut frames = Vec::new();
    let steps = (SIM_S / FRAME_DT_S) as usize;
    for k in 0..=steps {
        let t = k as f64 * FRAME_DT_S;
        if k % REPLAN_EVERY == 0 && ego.distance(goal) > 3.0 {
            let dt: Vec<AgentTrack> = drones
                .iter()
                .map(|a| track(a, field, trail, t, snapshot))
                .collect();
            let ht: Vec<AgentTrack> = hikers
                .iter()
                .map(|a| track(a, field, trail, t, snapshot))
                .collect();
            let mut f = blend.forecast(&dt, t, 8.0).expect("drone forecast");
            f.agents
                .extend(route.forecast(&ht, t, 8.0).expect("hiker forecast").agents);
            let problem = NavProblem {
                map: air.clone(),
                forecast: Arc::new(f.clone()),
                start_m: ego,
                start_t_s: t,
                goal_m: goal,
                goal_tolerance_m: 4.0,
                robot_radius_m: 1.5,
                limits: KinematicLimits {
                    max_speed_mps: 13.0,
                    max_vertical_speed_mps: 5.0,
                },
                risk_threshold: 0.05,
            };
            match planner.plan(&problem) {
                Ok(p) => {
                    if std::env::var_os("HERO_DEBUG").is_some() {
                        let gaps: Vec<String> = agents
                            .iter()
                            .map(|a| format!("{:.0}", ego.distance((a.path)(field, trail, t))))
                            .collect();
                        eprintln!(
                            "t={t:.1} ego={ego:.0?} agl={:.0} plan {:.1}s, distances {}",
                            ego.z - ground(field, ego.truncate()),
                            p.duration_s(),
                            gaps.join("/")
                        );
                    }
                    plan = p;
                }
                Err(e) => eprintln!("t={t:.1} replan failed: {e}"),
            }
            forecast = f;
        }
        frames.push(Frame {
            t,
            ego,
            plan: plan.clone(),
            forecast: forecast.clone(),
        });
        ego = plan.position_at(t + FRAME_DT_S).unwrap_or(ego);
    }
    frames
}

// ---------------------------------------------------------------- raster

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
        (z > 1.0).then(|| {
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
    fn new() -> Self {
        let sky: Vec<[f32; 3]> = (0..W * H)
            .map(|i| {
                let v = (i / W) as f32 / H as f32;
                [0.08 + 0.10 * v, 0.10 + 0.14 * v, 0.16 + 0.18 * v]
            })
            .collect();
        Self {
            rgb: sky,
            depth: vec![f64::INFINITY; W * H],
        }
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
                self.blend(x, y, z - 0.5, c, alpha, alpha >= 1.0);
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
                        z - 2.0,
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
        let r = (cam.focal * radius_m / z).max(3.0);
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
                        z - 3.0,
                        col,
                        alpha,
                        alpha >= 1.0,
                    );
                }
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

fn draw_terrain(cv: &mut Canvas, cam: &Camera, field: &HeightField) {
    let (nx, ny) = field.dims();
    let (lo, hi) = field.height_range_m();
    let light = DVec3::new(-0.5, -0.3, 1.0).normalize();
    for iy in 0..ny - 1 {
        for ix in 0..nx - 1 {
            let p = |a: usize, b: usize| field.node_position(a, b).extend(field.node_height(a, b));
            let (a, b, c, d) = (p(ix, iy), p(ix + 1, iy), p(ix + 1, iy + 1), p(ix, iy + 1));
            for tri in [[a, b, c], [a, c, d]] {
                let n = (tri[1] - tri[0]).cross(tri[2] - tri[0]).normalize();
                let lam = n.dot(light).max(0.0) as f32;
                let h = (((tri[0].z + tri[1].z + tri[2].z) / 3.0 - lo) / (hi - lo)) as f32;
                let base = if h < 0.45 {
                    mix([0.20, 0.38, 0.22], [0.45, 0.47, 0.30], h / 0.45)
                } else {
                    mix([0.45, 0.47, 0.30], [0.80, 0.80, 0.82], (h - 0.45) / 0.55)
                };
                let dist = (tri[0] - cam.eye).length() as f32;
                let fog = ((dist - 250.0) / 500.0).clamp(0.0, 0.55);
                let col = mix(
                    base.map(|v| v * (0.35 + 0.75 * lam)),
                    [0.14, 0.18, 0.26],
                    fog,
                );
                cv.triangle(cam, tri, col, 1.0, true);
            }
        }
    }
}

/// The forecast as the planner sees it: airspace voxels each predicted agent
/// may occupy (within radius + 2 sigma of a likely mode) 0.5..6 s ahead.
fn draw_voxels(cv: &mut Canvas, cam: &Camera, air: &VoxelGrid, f: &Frame) {
    let res = air.resolution_m();
    let colour_of = |id: u64| {
        agents()
            .into_iter()
            .find(|a| a.id == id)
            .map_or([1.0; 3], |a| a.colour)
    };
    let mut seen = std::collections::HashSet::new();
    for a in &f.forecast.agents {
        let c = colour_of(a.agent_id);
        let total: f64 = a.modes.iter().map(|m| m.probability).sum();
        for m in a.modes.iter().filter(|m| m.probability / total > 0.2) {
            for step in 1..=12 {
                let s = 0.5 * f64::from(step);
                let Some(q) = m.position_at(f.t + s) else {
                    continue;
                };
                let r = a.radius_m + 2.0 * a.sigma_at(f.forecast.created_at_s, f.t + s);
                let Some(cell) = air.cell_of(q) else { continue };
                let span = (r / res).ceil() as i64;
                for dz in -span..=span {
                    for dy in -span..=span {
                        for dx in -span..=span {
                            let idx = [
                                cell[0] as i64 + dx,
                                cell[1] as i64 + dy,
                                cell[2] as i64 + dz,
                            ];
                            if idx.iter().any(|v| *v < 0) {
                                continue;
                            }
                            let idx = idx.map(|v| v as usize);
                            if idx.iter().zip(air.dims()).any(|(v, d)| *v >= d) {
                                continue;
                            }
                            let ctr = air.cell_center(idx);
                            if ctr.distance(q) > r + 0.5 * res || !seen.insert((a.agent_id, idx)) {
                                continue;
                            }
                            let fade = (1.0 - s / 7.0) as f32;
                            cv.cube(
                                cam,
                                ctr,
                                res,
                                mix([1.0, 1.0, 1.0], c, 0.35 + 0.65 * fade),
                                0.18 + 0.4 * fade,
                            );
                        }
                    }
                }
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_frame(
    field: &HeightField,
    air: &VoxelGrid,
    trail: &[DVec3],
    f: &Frame,
    history: &[DVec3],
    (snap, crashed): (&[DVec3], bool),
    k: usize,
    n: usize,
) -> Vec<u8> {
    // Orbit slowly while following the ego drone part of the way.
    let centre = DVec3::new(0.65 * f.ego.x + 0.35 * 200.0, 208.0, 38.0);
    let az = (-112.0 + 34.0 * k as f64 / n as f64).to_radians();
    let eye = centre + DVec3::new(az.cos() * 200.0, az.sin() * 200.0, 115.0);
    let cam = Camera::look(eye, centre, 48.0);
    let mut cv = Canvas::new();
    draw_terrain(&mut cv, &cam, field);
    for w in trail.windows(2) {
        cv.line(
            &cam,
            w[0],
            w[1],
            [0.85, 0.75, 0.55],
            [0.85, 0.75, 0.55],
            0.6,
            2,
        );
    }
    draw_voxels(&mut cv, &cam, air, f);
    // Forecast fans: every mode of every agent, rings widening with lookahead.
    let colour_of = |id: u64| {
        agents()
            .into_iter()
            .find(|a| a.id == id)
            .map_or([1.0; 3], |a| a.colour)
    };
    for a in &f.forecast.agents {
        let c = colour_of(a.agent_id);
        let total: f64 = a.modes.iter().map(|m| m.probability).sum();
        for m in &a.modes {
            let p = (m.probability / total) as f32;
            let pts: Vec<DVec3> = (0..=24)
                .filter_map(|j| m.position_at(f.t + 0.25 * f64::from(j)))
                .collect();
            for (j, w) in pts.windows(2).enumerate() {
                let fade = 1.0 - j as f32 / 26.0;
                cv.line(&cam, w[0], w[1], c, c, (0.25 + 0.65 * p) * fade, 2);
            }
            for s in [2.0, 4.0, 6.0] {
                if let Some(q) = m.position_at(f.t + s) {
                    let r = a.radius_m + 2.0 * a.sigma_at(f.forecast.created_at_s, f.t + s);
                    cv.ring(&cam, q, r, c, 0.55 * p);
                }
            }
        }
    }
    // The forecast-free planner in grey, and where it hit something.
    for w in snap.windows(2) {
        cv.line(&cam, w[0], w[1], [0.75; 3], [0.75; 3], 0.8, 2);
    }
    if let Some(&p) = snap.last() {
        if crashed {
            if let Some((x, y, _)) = cam.project(p) {
                let (x, y) = (x as i64, y as i64);
                for d in -9..=9 {
                    for w in -1..=1 {
                        cv.blend(x + d + w, y + d, 0.0, [1.0, 0.15, 0.15], 1.0, false);
                        cv.blend(x + d + w, y - d, 0.0, [1.0, 0.15, 0.15], 1.0, false);
                    }
                }
                cv.panel(x + 12, y - 10, 136, 20);
                cv.text(x + 16, y - 7, "COLLISION", [1.0, 0.35, 0.35]);
            }
        } else {
            cv.ball(&cam, p, 3.0, [0.7; 3], 1.0);
        }
    }
    // Ego: past trail, plan coloured by time ahead, ghosts at +1, +2, +3 s.
    for w in history.windows(2) {
        cv.line(&cam, w[0], w[1], [0.4, 0.8, 1.0], [0.4, 0.8, 1.0], 0.35, 2);
    }
    let ahead: Vec<(f64, DVec3)> = (0..=40)
        .filter_map(|j| {
            let t = f.t + 0.2 * f64::from(j);
            (t <= f.plan.end_t_s() + 1e-9)
                .then(|| (t - f.t, f.plan.position_at(t).unwrap_or(f.ego)))
        })
        .collect();
    for w in ahead.windows(2) {
        let u = (w[0].0 / 8.0).min(1.0) as f32;
        cv.line(
            &cam,
            w[0].1,
            w[1].1,
            mix([0.2, 0.95, 1.0], [0.9, 0.3, 1.0], u),
            mix([0.2, 0.95, 1.0], [0.9, 0.3, 1.0], u),
            0.95,
            3,
        );
    }
    for s in [4.0, 3.0, 2.0, 1.0] {
        if let Some(q) = f
            .plan
            .position_at(f.t + s)
            .filter(|_| f.t + s <= f.plan.end_t_s())
        {
            cv.ball(
                &cam,
                q,
                2.6,
                mix([0.2, 0.95, 1.0], [0.9, 0.3, 1.0], (s / 8.0) as f32),
                (0.85 - 0.12 * s) as f32,
            );
        }
    }
    // Agents now, with drop lines showing height above the ground.
    let now_drone = |p: DVec3, c: [f32; 3], r: f64, cv: &mut Canvas| {
        let g = p.truncate().extend(ground(field, p.truncate()));
        cv.line(&cam, p, g, c, c, 0.35, 1);
        cv.ball(&cam, p, r, c, 1.0);
    };
    for a in agents() {
        now_drone(
            (a.path)(field, trail, f.t),
            a.colour,
            if a.radius_m > 1.0 { 3.5 } else { 2.2 },
            &mut cv,
        );
    }
    now_drone(f.ego, [0.2, 0.95, 1.0], 4.0, &mut cv);
    cv.panel(8, 8, 448, 50);
    cv.text(16, 14, "SPACE-TIME A* IN A 3D VOXEL AIRSPACE", [1.0; 3]);
    cv.text(
        16,
        34,
        &format!("T = {:4.1} S, REPLAN EVERY 0.6 S", f.t),
        [0.75, 0.8, 0.9],
    );
    let legend: [([f32; 3], &str); 4] = [
        ([0.2, 0.95, 1.0], "EGO PLAN, +0 TO +8 S"),
        ([0.75; 3], "SAME, WITHOUT FORECASTS"),
        ([0.95, 0.3, 0.25], "DRONE FORECAST VOXELS"),
        ([1.0, 0.8, 0.2], "HIKER TRAIL FORECAST"),
    ];
    cv.panel(8, H as i64 - 98, 336, 90);
    for (i, (c, label)) in legend.iter().enumerate() {
        let y = H as i64 - 90 + 21 * i as i64;
        for dy in 3..11 {
            for dx in 0..18 {
                cv.blend(18 + dx, y + dy, 0.0, *c, 1.0, false);
            }
        }
        cv.text(44, y, label, [0.92; 3]);
    }
    cv.bytes()
}

fn main() {
    let out = std::env::args()
        .nth(1)
        .unwrap_or_else(|| "hero_3d.gif".into());
    let field = Arc::new(terrain());
    let air = Arc::new(airspace_from_heightfield(&field, 6.0, 6.0, 4.0, 70.0).expect("airspace"));
    let trail = trail(&field);
    let frames = simulate(&field, &air, &trail, false);
    // The same scene for a planner without forecasts; it stops at its first
    // contact with anything.
    let snap = simulate(&field, &air, &trail, true);
    let hit = |f: &Frame| {
        agents()
            .iter()
            .any(|a| f.ego.distance((a.path)(&field, &trail, f.t)) < 1.5 + a.radius_m)
    };
    let crash = snap.iter().position(hit);
    if std::env::var_os("HERO_DEBUG").is_some() {
        for a in agents() {
            let (d, t, p) = snap
                .iter()
                .map(|f| (f.ego.distance((a.path)(&field, &trail, f.t)), f.t, f.ego))
                .fold((f64::INFINITY, 0.0, DVec3::ZERO), |m, x| {
                    if x.0 < m.0 {
                        x
                    } else {
                        m
                    }
                });
            eprintln!(
                "snapshot vs agent {}: {d:.1} m at {t:.1} s, ego {p:.0?}",
                a.id
            );
        }
    }
    let mut history = Vec::new();
    let mut closest = f64::INFINITY;
    let mut images = Vec::new();
    for (k, f) in frames.iter().enumerate() {
        history.push(f.ego);
        for a in agents() {
            closest = closest.min(f.ego.distance((a.path)(&field, &trail, f.t)) - 1.5 - a.radius_m);
        }
        let snap_end = crash.map_or(k, |c| c.min(k));
        let snap_hist: Vec<DVec3> = snap[..=snap_end.min(snap.len() - 1)]
            .iter()
            .map(|s| s.ego)
            .collect();
        let crashed = crash.is_some_and(|c| c <= k);
        images.push(draw_frame(
            &field,
            &air,
            &trail,
            f,
            &history,
            (&snap_hist, crashed),
            k,
            frames.len(),
        ));
    }
    // One palette for the whole animation (sampled from every frame) keeps
    // flat areas stable from frame to frame, which GIF compresses far better.
    let sample: Vec<u8> = images
        .iter()
        .flat_map(|img| {
            img.chunks(3)
                .step_by(97)
                .flat_map(|c| [c[0], c[1], c[2], 255])
        })
        .collect();
    let quant = color_quant::NeuQuant::new(10, 256, &sample);
    let palette: Vec<u8> = quant.color_map_rgb();
    let mut lut = vec![u16::MAX; 1 << 18];
    let file = std::fs::File::create(&out).expect("gif file");
    let mut enc = gif::Encoder::new(std::io::BufWriter::new(file), W as u16, H as u16, &palette)
        .expect("gif");
    enc.set_repeat(gif::Repeat::Infinite).expect("repeat");
    for img in &images {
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
        frame.delay = 8;
        enc.write_frame(&frame).expect("frame");
    }
    match crash {
        Some(c) => println!("without forecasts: collision at {:.1} s", snap[c].t),
        None => println!("without forecasts: no collision"),
    }
    let last = frames.last().expect("frames");
    println!("wrote {out}: {} frames; ego {:.1} m from its goal at {:.1} s; closest approach to any agent {closest:.1} m", frames.len(), last.ego.distance(DVec3::new(385.0, 200.0, 0.0).truncate().extend(last.ego.z)), last.t);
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
