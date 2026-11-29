//! A drone in a real place among real people: navigation in a 3D Gaussian
//! Splatting reconstruction, around pedestrians replayed from a real
//! dataset and forecast by a learned model that never saw them.
//!
//! - **Place:** the `bicycle` scene of Mip-NeRF 360 (Barron et al., CVPR
//!   2022), 194 photographs of a park bench and a bicycle on a lawn,
//!   reconstructed with 3D Gaussian Splatting by
//!   `scripts/splat/train_3dgs.py` (CPU) and put into a metric, z-up frame
//!   by `scripts/splat/align_scene.py`. [`SplatScene::occupancy`] turns the
//!   Gaussians into the voxel map the planner uses.
//! - **People:** 25 s of ETH/UCY `zara1` (Lerner et al. 2007), real
//!   pedestrian tracks from a pavement, sampled every 0.4 s, laid along the
//!   park's footpath. Tracks that leave the footpath are left out.
//! - **Forecast:** the ETH/UCY trajectory model from robot-foresight
//!   trained without `zara1` (`models/eth_ucy_traj_wo_zara1.json`):
//!   three modes over 4.8 s for everyone in view.
//! - **Plan:** `SpaceTimeAstar` over (x, y, z, t) every 0.4 s, visiting
//!   three waypoints around the bench at 0.6 to 2.8 m.
//!
//! ```bash
//! python3 scripts/splat/fetch_bicycle.py data/bicycle
//! python3 scripts/splat/train_3dgs.py data/bicycle data/bicycle.ply
//! python3 scripts/splat/align_scene.py data/bicycle data/bicycle_transform.json
//! cargo run --release --example splat_park -- data/bicycle.ply \
//!     data/bicycle_transform.json data/eth_ucy/zara1.txt splat_park.gif
//! ```

use std::sync::Arc;

use glam::{DMat3, DQuat, DVec2, DVec3};
use robot_foresight::{
    AgentTrack, ForecastSet, Forecaster, LearnedTrajectoryForecaster, MlpModel, TimedState,
};
use robot_navigation::{
    KinematicLimits, NavProblem, SpaceTimeAstar, Splat, SplatOccupancy, SplatScene, Trajectory3,
    VoxelGrid, Waypoint3,
};

const W: usize = 560;
const H: usize = 315;
const BIAS_M: f64 = 0.03;
const NEAR_CLIP_M: f64 = 2.0;
const FRAME_DT_S: f64 = 0.2;
const SIM_S: f64 = 24.8;
/// ZARA1 window (frame numbers; 10 frames = 0.4 s) and the tracks used.
const ZARA_START: f64 = 6590.0;
const ZARA_IDS: [u32; 9] = [112, 116, 117, 118, 120, 121, 122, 124, 125];
const PERSON_Z_M: f64 = 1.0;
const PERSON_RADIUS_M: f64 = 0.55;
const DRONE_RADIUS_M: f64 = 0.2;
/// Above everyone's head (and forecast): where the drone climbs when no
/// plan is found.
const SAFE_Z_M: f64 = 2.4;

// ---------------------------------------------------------------- people

struct Walker {
    id: u64,
    /// (t s, position) every 0.4 s.
    samples: Vec<(f64, DVec2)>,
}

impl Walker {
    fn at(&self, t: f64) -> Option<DVec2> {
        let (first, last) = (self.samples.first()?, self.samples.last()?);
        if t < first.0 || t > last.0 {
            return None;
        }
        let w = self.samples.windows(2).find(|w| t <= w[1].0)?;
        let u = (t - w[0].0) / (w[1].0 - w[0].0);
        Some(w[0].1.lerp(w[1].1, u))
    }

    fn track(&self, now: f64) -> Option<AgentTrack> {
        let history: Vec<TimedState> = (0..8)
            .rev()
            .filter_map(|k| {
                let t = now - 0.4 * f64::from(k);
                self.at(t).map(|p| TimedState {
                    t_s: t,
                    position_m: p.extend(PERSON_Z_M),
                    velocity_mps: DVec3::ZERO,
                })
            })
            .collect();
        (history.len() >= 2 && history.last()?.t_s >= now - 1e-9).then_some(AgentTrack {
            agent_id: self.id,
            radius_m: PERSON_RADIUS_M,
            history,
        })
    }
}

/// ZARA1 rows are `frame id x y`. ZARA1 is a pavement; its walking
/// direction (x) becomes the park's footpath, which runs north-south (y)
/// beside the bench. Only tracks that stay on the footpath are used.
fn load_walkers(text: &str) -> Vec<Walker> {
    let mut walkers: Vec<Walker> = ZARA_IDS
        .iter()
        .map(|&id| Walker {
            id: u64::from(id),
            samples: Vec::new(),
        })
        .collect();
    for line in text.lines() {
        let v: Vec<f64> = line
            .split_whitespace()
            .filter_map(|s| s.parse().ok())
            .collect();
        if v.len() < 4 || v[0] < ZARA_START || v[0] > ZARA_START + 10.0 * (SIM_S / 0.4 + 1.0) {
            continue;
        }
        if let Some(w) = walkers.iter_mut().find(|w| w.id == v[1] as u64) {
            let t = (v[0] - ZARA_START) / 10.0 * 0.4;
            w.samples
                .push((t, DVec2::new(-(v[3] - 6.0) - 0.25, v[2] - 7.5)));
        }
    }
    for w in &mut walkers {
        w.samples.sort_by(|a, b| a.0.total_cmp(&b.0));
    }
    walkers.retain(|w| w.samples.len() >= 2);
    walkers
}

// ---------------------------------------------------------------- sim

struct Frame {
    t: f64,
    ego: DVec3,
    plan: Trajectory3,
    forecast: ForecastSet,
}

fn waypoints() -> [DVec3; 3] {
    [
        DVec3::new(-2.6, -1.4, 1.0),
        DVec3::new(1.0, 3.8, 1.2),
        DVec3::new(2.2, -3.6, 1.1),
    ]
}

fn simulate(map: &Arc<VoxelGrid>, walkers: &[Walker], model: MlpModel) -> Vec<Frame> {
    let forecaster = LearnedTrajectoryForecaster::eth_ucy(model).expect("eth/ucy layout");
    let planner = SpaceTimeAstar {
        wait_s: 0.3,
        time_bucket_s: 0.3,
        max_duration_s: 20.0,
        risk_weight: 4.0,
        heuristic_weight: 1.5,
        max_expansions: 2_000_000,
    };
    let goals = waypoints();
    let mut leg = 1;
    let mut ego = goals[0];
    let mut plan = Trajectory3::new(vec![Waypoint3 {
        t_s: 0.0,
        position_m: ego,
    }]);
    let mut forecast = ForecastSet::empty(0.0);
    let mut frames = Vec::new();
    let steps = (SIM_S / FRAME_DT_S).round() as usize;
    for k in 0..=steps {
        let t = k as f64 * FRAME_DT_S;
        // Patrol the waypoints in a loop.
        if ego.distance(goals[leg]) < 0.3 {
            leg = (leg + 1) % goals.len();
        }
        if k % 2 == 0 {
            let tracks: Vec<AgentTrack> = walkers.iter().filter_map(|w| w.track(t)).collect();
            let f = forecaster.forecast(&tracks, t, 4.8).expect("forecast");
            let problem = NavProblem {
                map: map.clone(),
                forecast: Arc::new(f.clone()),
                start_m: ego,
                start_t_s: t,
                goal_m: goals[leg],
                goal_tolerance_m: 0.25,
                robot_radius_m: DRONE_RADIUS_M,
                limits: KinematicLimits {
                    max_speed_mps: 1.1,
                    max_vertical_speed_mps: 0.7,
                },
                risk_threshold: 0.05,
            };
            match planner.plan(&problem) {
                Ok(p) => plan = p,
                Err(e) => {
                    let near = tracks
                        .iter()
                        .map(|tr| {
                            tr.history
                                .last()
                                .map_or(f64::INFINITY, |s| s.position_m.distance(ego))
                        })
                        .fold(f64::INFINITY, f64::min);
                    eprintln!(
                        "t={t:.1}: replan failed ({e}); nearest person {near:.2} m; ego {ego:.2?}; climbing"
                    );
                    // Fallback: climb straight up above head height.
                    let top = ego.truncate().extend(SAFE_Z_M.max(ego.z));
                    plan = Trajectory3::new(vec![
                        Waypoint3 {
                            t_s: t,
                            position_m: ego,
                        },
                        Waypoint3 {
                            t_s: t + (top.z - ego.z) / 0.7 + 0.4,
                            position_m: top,
                        },
                    ]);
                }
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

    fn ball(&mut self, cam: &Camera, centre: DVec3, radius_m: f64, c: [f32; 3], alpha: f32) {
        let Some((x, y, z)) = cam.project(centre) else {
            return;
        };
        let r = (cam.focal * radius_m / z).max(2.0);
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
                        z - BIAS_M,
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
                    for (ch, sky) in c.iter_mut().zip([0.80f32, 0.86, 0.92]) {
                        *ch += t * sky;
                    }
                }
            });
        }
    });
    (rgb, depth)
}

const PERSON_COLOURS: [[f32; 3]; 5] = [
    [1.0, 0.45, 0.25],
    [1.0, 0.8, 0.2],
    [0.95, 0.3, 0.55],
    [1.0, 0.6, 0.1],
    [0.85, 0.35, 0.95],
];

fn person_colour(id: u64) -> [f32; 3] {
    PERSON_COLOURS[id as usize % PERSON_COLOURS.len()]
}

const EGO: [f32; 3] = [0.2, 0.95, 1.0];
const EGO_FAR: [f32; 3] = [0.35, 0.35, 1.0];

const CAMERA_FOV_DEG: f64 = 48.0;

/// A slow orbit on the south side of the lawn, outside the action.
fn camera_pose(k: usize, n: usize) -> (DVec3, DVec3) {
    let target = DVec3::new(0.2, 0.3, 0.6);
    let az = (-125.0 + 50.0 * k as f64 / n as f64).to_radians();
    (
        target + DVec3::new(az.cos() * 5.6, az.sin() * 5.6, 2.6),
        target,
    )
}

#[allow(clippy::too_many_arguments)]
fn draw_frame(
    splats: &[Splat],
    map: &VoxelGrid,
    walkers: &[Walker],
    f: &Frame,
    history: &[DVec3],
    k: usize,
    n: usize,
) -> Vec<u8> {
    let (eye, target) = camera_pose(k, n);
    let cam = Camera::look(eye, target, CAMERA_FOV_DEG);
    let (rgb, depth) = render_splats(splats, &cam);
    let mut cv = Canvas::new(rgb, depth);

    // What the planner sees of the scene near its plan: occupied voxels.
    let res = map.resolution_m();
    let near: Vec<DVec3> = (0..=40)
        .filter_map(|j| f.plan.position_at(f.t + 0.25 * f64::from(j)))
        .collect();
    let [nx, ny, nz] = map.dims();
    for iz in 0..nz {
        for iy in 0..ny {
            for ix in 0..nx {
                if !map.is_occupied_cell([ix, iy, iz]) {
                    continue;
                }
                let c = map.cell_center([ix, iy, iz]);
                if c.z < 0.25 {
                    continue;
                }
                let d = near
                    .iter()
                    .map(|p| p.distance(c))
                    .fold(f64::INFINITY, f64::min);
                if d < 0.8 {
                    let a = (0.55 * (1.0 - d / 0.8)) as f32;
                    cv.cube(&cam, c, res, [0.85, 0.95, 1.0], a);
                }
            }
        }
    }

    // Forecasts: each mode on the ground, and the space it may take up
    // (radius + 2 sigma) as rings at waist and head height.
    for a in &f.forecast.agents {
        let c = person_colour(a.agent_id);
        let total: f64 = a.modes.iter().map(|m| m.probability).sum();
        for m in &a.modes {
            let p = (m.probability / total) as f32;
            let pts: Vec<DVec3> = (0..=24)
                .filter_map(|j| m.position_at(f.t + 0.2 * f64::from(j)))
                .map(|q| q.truncate().extend(0.03))
                .collect();
            for (j, w) in pts.windows(2).enumerate() {
                let fade = 1.0 - j as f32 / 26.0;
                cv.line(&cam, w[0], w[1], c, c, (0.3 + 0.7 * p) * fade, 2);
            }
            for s in [1.2, 2.4, 3.6, 4.8] {
                if let Some(q) = m.position_at(f.t + s) {
                    let r = a.radius_m + 2.0 * a.sigma_at(f.forecast.created_at_s, f.t + s);
                    let fade = (1.0 - s / 6.0) as f32;
                    for h in [0.05, PERSON_Z_M] {
                        cv.ring(&cam, q.truncate().extend(h), r, c, 0.75 * p * fade);
                    }
                }
            }
        }
    }

    // Ego: flown path, plan coloured by time ahead, ghosts at +1..+4 s.
    for w in history.windows(2) {
        cv.line(&cam, w[0], w[1], [0.6, 0.85, 1.0], [0.6, 0.85, 1.0], 0.5, 2);
    }
    let ahead: Vec<(f64, DVec3)> = (0..=48)
        .filter_map(|j| {
            let t = f.t + 0.1 * f64::from(j);
            (t <= f.plan.end_t_s() + 1e-9)
                .then(|| (t - f.t, f.plan.position_at(t).unwrap_or(f.ego)))
        })
        .collect();
    for w in ahead.windows(2) {
        let (u0, u1) = ((w[0].0 / 4.8) as f32, (w[1].0 / 4.8) as f32);
        cv.line(
            &cam,
            w[0].1,
            w[1].1,
            mix(EGO, EGO_FAR, u0),
            mix(EGO, EGO_FAR, u1),
            0.95,
            3,
        );
    }
    for s in [4.0, 3.0, 2.0, 1.0] {
        if f.t + s <= f.plan.end_t_s() {
            if let Some(q) = f.plan.position_at(f.t + s) {
                cv.ball(
                    &cam,
                    q,
                    0.07,
                    mix(EGO, EGO_FAR, (s / 4.8) as f32),
                    (0.9 - 0.15 * s) as f32,
                );
            }
        }
    }
    for g in waypoints() {
        cv.ring(&cam, g.truncate().extend(0.03), 0.25, [1.0; 3], 0.6);
    }

    // People now: a capsule of three balls.
    for w in walkers {
        if let Some(p) = w.at(f.t) {
            let c = person_colour(w.id);
            for (h, r) in [(0.35, 0.2), (0.85, 0.24), (1.35, 0.2), (1.65, 0.12)] {
                cv.ball(&cam, p.extend(h), r, c, 1.0);
            }
        }
    }
    // The drone: body, four arms, a line down to the ground.
    let e = f.ego;
    cv.line(&cam, e, e.truncate().extend(0.0), EGO, EGO, 0.45, 1);
    for a in [DVec3::new(0.16, 0.16, 0.0), DVec3::new(0.16, -0.16, 0.0)] {
        cv.line(&cam, e - a, e + a, [0.1; 3], [0.1; 3], 1.0, 2);
    }
    cv.ball(&cam, e, 0.09, EGO, 1.0);

    cv.panel(6, 6, 548, 50);
    cv.text(
        14,
        12,
        "REAL PARK (MIP-NERF 360), 3D GAUSSIAN SPLATS",
        [1.0; 3],
    );
    cv.text(
        14,
        32,
        &format!("REAL PEOPLE (ETH/UCY ZARA1)   T = {:4.1} S", f.t),
        [0.85, 0.9, 1.0],
    );
    let legend: [([f32; 3], &str); 3] = [
        (EGO, "DRONE PLAN IN X,Y,Z,T"),
        ([1.0, 0.6, 0.2], "LEARNED FORECAST, 4.8 S"),
        ([0.85, 0.95, 1.0], "VOXELS FROM THE SPLATS"),
    ];
    cv.panel(6, H as i64 - 74, 300, 68);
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

#[derive(serde::Deserialize)]
struct Alignment {
    scale: f64,
    rotation_wxyz: [f64; 4],
    translation: [f64; 3],
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.len() < 5 {
        eprintln!("usage: splat_park SCENE.ply TRANSFORM.json ZARA1.txt OUT.gif");
        std::process::exit(2);
    }
    let raw = SplatScene::from_ply_path(&args[1]).expect("splat ply");
    let al: Alignment =
        serde_json::from_str(&std::fs::read_to_string(&args[2]).expect("transform")).expect("json");
    let [w, x, y, z] = al.rotation_wxyz;
    let scene = raw.transformed(
        al.scale,
        DQuat::from_xyzw(x, y, z, w).normalize(),
        DVec3::from_array(al.translation),
    );
    // Render everything within 25 m; plan in a 10 x 10 x 3 m box.
    let render = scene.filtered(|s| s.mean.truncate().length() < 25.0 && s.opacity > 0.02);
    let res = 0.2;
    let map = scene
        .occupancy(
            DVec3::new(-5.0, -5.0, 0.0),
            res,
            [50, 50, 15],
            SplatOccupancy {
                min_opacity: 0.5,
                sigma: 2.0,
                max_axis_m: 0.4,
            },
        )
        .expect("occupancy");
    println!(
        "{} splats ({} rendered); {} of {} voxels occupied",
        scene.splats.len(),
        render.splats.len(),
        map.occupied_count(),
        50 * 50 * 15
    );
    // SPLAT_STILL=k renders frame k's view of the scene alone to OUT.png.
    if let Some(k) = std::env::var("SPLAT_STILL")
        .ok()
        .and_then(|v| v.parse::<usize>().ok())
    {
        let (eye, target) = camera_pose(k, 125);
        let (rgb, _) = render_splats(&render.splats, &Camera::look(eye, target, CAMERA_FOV_DEG));
        let bytes: Vec<u8> = rgb
            .iter()
            .flat_map(|c| c.map(|v| (v.clamp(0.0, 1.0) * 255.0) as u8))
            .collect();
        let file = std::fs::File::create(&args[4]).expect("png");
        let mut enc = png::Encoder::new(std::io::BufWriter::new(file), W as u32, H as u32);
        enc.set_color(png::ColorType::Rgb);
        enc.write_header()
            .expect("png")
            .write_image_data(&bytes)
            .expect("png");
        return;
    }
    let map = Arc::new(map);
    let walkers = load_walkers(&std::fs::read_to_string(&args[3]).expect("zara1"));
    let model_path =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("models/eth_ucy_traj_wo_zara1.json");
    let model =
        MlpModel::from_json(&std::fs::read_to_string(model_path).expect("model")).expect("mlp");
    let frames = simulate(&map, &walkers, model);

    if std::env::var_os("SPLAT_SIM_ONLY").is_some() {
        for f in &frames {
            let d = walkers
                .iter()
                .filter_map(|w| w.at(f.t))
                .map(|p| f.ego.distance(p.extend(PERSON_Z_M)) - PERSON_RADIUS_M - DRONE_RADIUS_M)
                .fold(f64::INFINITY, f64::min);
            println!("t={:.1} ego={:.2?} clearance={d:.2}", f.t, f.ego);
        }
        return;
    }
    let mut closest = f64::INFINITY;
    let mut history = Vec::new();
    let mut images = Vec::new();
    for (k, f) in frames.iter().enumerate() {
        history.push(f.ego);
        for w in &walkers {
            if let Some(p) = w.at(f.t) {
                closest = closest
                    .min(f.ego.distance(p.extend(PERSON_Z_M)) - PERSON_RADIUS_M - DRONE_RADIUS_M);
            }
        }
        images.push(draw_frame(
            &render.splats,
            &map,
            &walkers,
            f,
            &history,
            k,
            frames.len(),
        ));
        if std::env::var_os("SPLAT_FRAMES").is_some() && k % 20 == 0 {
            eprintln!("frame {k}/{}", frames.len());
        }
    }
    write_gif(&args[4], &images);
    let last = frames.last().expect("frames");
    println!(
        "wrote {}: {} frames; {} people; drone ends {:.2} m from its last waypoint; closest approach to a person {closest:.2} m",
        args[4],
        frames.len(),
        walkers.len(),
        last.ego.distance(waypoints()[2])
    );
}

fn write_gif(path: &str, images: &[Vec<u8>]) {
    let sample: Vec<u8> = images
        .iter()
        .flat_map(|img| {
            img.chunks(3)
                .step_by(53)
                .flat_map(|c| [c[0], c[1], c[2], 255])
        })
        .collect();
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
