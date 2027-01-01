//! The robot's own eyes in place of being told where people are: a 2D laser
//! on its body, 360 beams to 8 m, 0.3 m up, 10 times a second, tilting with
//! the ground it stands on and with its lean; people found in it, tracked
//! (`robot-perception`), and handed to the planner as tracks. As
//! `examples/stairs_laser.rs` in robot-autonomy, where it was measured.

use std::f64::consts::PI;

use factor_tracker_core::{
    Cartesian3DTracker, Cartesian3DTrackerConfig, FrameId, ObservationBatch3D,
    Position3DObservation, SensorId, Timestamp, TrackLifecycleState,
};
use glam::{DVec2, DVec3};
use nalgebra::{Matrix3, Vector3};
use serde::Deserialize;
use serde_json::{json, Value};

use crate::dome;
use crate::drops::Drops;
use crate::legs::{self, Kind};
use crate::survey::{Survey, UNSEEN_M};

const BEAMS: usize = 360;
const RANGE_M: f64 = 8.0;
pub(crate) const NOISE_M: f64 = 0.02;
pub(crate) const STEP_M: f64 = 0.02;
const LASER_M: f64 = 0.3;
/// Where it stands there is floor, this far round (m).
const UNDER_FOOT_M: f64 = 0.3;
/// A body as the detector takes it to be, and how far off it may be (m).
pub(crate) const BODY_M: f64 = 0.25;
pub(crate) const SIGMA_M: f64 = 0.1;
/// A leg: its radius, how far to a side it is and how high it goes (m).
pub(crate) const SHIN_M: f64 = 0.06;
const APART_M: f64 = 0.1;
pub(crate) const HIP_M: f64 = 0.8;
/// How far off the robot's sense of its tilt is, a scan (0.5 degrees).
pub(crate) const TILT_SIGMA: f64 = 0.009;
/// The most the body leans to look (m a metre: 22 degrees).
const LEAN: f64 = 0.4;

/// The top of what stands in each cell.
#[derive(Deserialize)]
pub(crate) struct Tops {
    width: usize,
    height: usize,
    cell: f64,
    z: Vec<f64>,
    /// The same as the robot has it, if it made its own map (none: not seen).
    #[serde(default)]
    known: Vec<Option<f64>>,
    /// Holes in the floor, `[x0, y0, x1, y1, how deep]`, that are on no map.
    #[serde(default)]
    holes: Vec<[f64; 5]>,
    /// The same building as before, but for its holes.
    #[serde(default)]
    pub(crate) same: bool,
}

impl Tops {
    /// The building as the robot has it, taken out of what is there.
    pub(crate) fn take_known(&mut self) -> Option<Tops> {
        let z = std::mem::take(&mut self.known);
        (z.len() == self.z.len()).then(|| Tops {
            z: z.iter().map(|z| z.unwrap_or(UNSEEN_M)).collect(),
            known: Vec::new(),
            holes: Vec::new(),
            ..*self
        })
    }

    /// The holes dug, for the laser: the robot is not told.
    pub(crate) fn dig(&mut self) {
        for [x0, y0, x1, y1, deep] in std::mem::take(&mut self.holes) {
            let cells = |lo: f64, hi: f64, n: usize| {
                let at = |v: f64| ((v / self.cell).round().max(0.0) as usize).min(n);
                at(lo)..at(hi)
            };
            let (is, js) = (cells(x0, x1, self.width), cells(y0, y1, self.height));
            for k in js.flat_map(|j| is.clone().map(move |i| (i, j))) {
                self.z[k.1 * self.width + k.0] -= deep;
            }
        }
    }

    /// Where the floor should be, as the robot has it.
    fn drops(&self) -> Drops {
        let seen = |z: &f64| if *z < UNSEEN_M { *z } else { f64::NAN };
        let tops: Vec<f64> = self.z.iter().map(seen).collect();
        Drops::new((DVec2::ZERO, self.cell, [self.width, self.height]), &tops)
    }

    pub(crate) fn whole(&self) -> bool {
        self.cell > 0.0 && self.z.len() == self.width * self.height
    }

    /// The highest thing there is.
    pub(crate) fn highest(&self) -> f64 {
        self.z.iter().copied().fold(0.0, f64::max)
    }

    pub(crate) fn at(&self, p: DVec2) -> Option<f64> {
        let (i, j) = ((p.x / self.cell).floor(), (p.y / self.cell).floor());
        (i >= 0.0 && j >= 0.0 && i < self.width as f64 && j < self.height as f64)
            .then(|| self.z[j as usize * self.width + i as usize])
    }
}

/// One scan to take: see `sense` in the crate's docs.
#[derive(Deserialize)]
pub(crate) struct Look {
    t: f64,
    at: [f64; 3],
    slope: f64,
    lean: [f64; 2],
    people: Vec<Vec<f64>>,
    seed: u64,
    #[serde(default)]
    ahead: Vec<[f64; 3]>,
    /// By a laser that sees all round and up (`dome`), not one plane.
    #[serde(default)]
    dome: bool,
    /// That one under the chin of a body facing this way (rad).
    #[serde(default)]
    chin: Option<f64>,
    /// Not that one but a Mid-360, on the back of a body facing this way,
    /// so far nose down (rad).
    #[serde(default)]
    mid: Option<[f64; 2]>,
    /// For `survey`: how wide the robot is, to have the map so far as well.
    #[serde(default)]
    map: Option<f64>,
}

pub(crate) struct Person {
    at: DVec2,
    /// What it stands on, or how high up it starts.
    ground: f64,
    radius: f64,
    tall: f64,
}

/// What the laser meets of someone, `[x, y, ground, radius, height]`: a round
/// body, or with `[..., heading, swing]` two legs up to the hip, one `swing`
/// before the other (m), and the body above.
fn body(p: &[f64]) -> Vec<Person> {
    let &[x, y, ground, radius, tall, ref walk @ ..] = p else {
        return Vec::new();
    };
    let at = DVec2::new(x, y);
    let whole = |ground: f64, tall: f64| Person {
        at,
        ground,
        radius,
        tall,
    };
    let &[heading, swing] = walk else {
        return vec![whole(ground, tall)];
    };
    let on = DVec2::from_angle(heading);
    let leg = |side: f64| Person {
        at: at + (on * swing + on.perp() * APART_M) * side,
        ground,
        radius: SHIN_M,
        tall: HIP_M,
    };
    vec![leg(1.0), leg(-1.0), whole(ground + HIP_M, tall - HIP_M)]
}

/// Where a beam starts: the robot's place, and the laser's height there.
#[derive(Clone, Copy)]
pub(crate) struct Eye {
    pub(crate) at: DVec2,
    pub(crate) z: f64,
}

/// Uniform noise made normal (Box-Muller), from a counter.
pub(crate) fn noise(n: u64) -> f64 {
    let u = |k: u64| {
        let mut z = (2 * n + k).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    };
    (-2.0 * (1.0 - u(0)).ln()).sqrt() * (2.0 * PI * u(1)).cos()
}

/// Whether the building or the floor is at `p`, `z` up.
pub(crate) fn ends(tops: &Tops, p: DVec2, z: f64) -> bool {
    tops.at(p)
        .is_none_or(|top| top > z || (z <= 0.0 && top >= 0.0))
}

/// How far a beam along `d`, rising by `rise` (m a metre), goes before the
/// building or the floor, up to `max_m`.
pub(crate) fn reach(tops: &Tops, eye: Eye, rise: f64, d: DVec2, max_m: f64) -> f64 {
    let mut r = STEP_M;
    while r < max_m {
        let z = eye.z + rise * r;
        if ends(tops, eye.at + d * r, z) {
            return r;
        }
        r += STEP_M;
    }
    max_m
}

/// Where along that beam someone is, before `max_m`.
pub(crate) fn person(people: &[Person], eye: Eye, rise: f64, d: DVec2, max_m: f64) -> Option<f64> {
    people
        .iter()
        .filter_map(|p| {
            let to = p.at - eye.at;
            let along = to.dot(d);
            let half = (p.radius * p.radius - (to.length_squared() - along * along)).max(-1.0);
            if half < 0.0 {
                return None;
            }
            let half = half.sqrt();
            let mut r = (along - half).max(STEP_M);
            // In at the side, or from above or below further on.
            while r < (along + half).min(max_m) {
                let z = eye.z + rise * r - p.ground;
                if z > 0.0 && z < p.tall {
                    return Some(r);
                }
                r += STEP_M;
            }
            None
        })
        .min_by(f64::total_cmp)
}

/// One beam: its end, where the building was expected to stop it, and
/// whether that is a person.
pub(crate) struct Beam {
    pub(crate) d: DVec2,
    pub(crate) r: f64,
    pub(crate) found: bool,
}

/// People in a scan: neighbouring beams that end short of the building, up
/// to 1.2 m wide.
fn clusters(at: DVec2, beams: &[Beam]) -> Vec<Vec<DVec2>> {
    let Some(first) = beams.iter().position(|b| !b.found) else {
        return Vec::new();
    };
    let mut clusters: Vec<Vec<DVec2>> = Vec::new();
    let mut open = false;
    for i in 0..beams.len() {
        let b = &beams[(first + i) % beams.len()];
        if !b.found {
            open = false;
            continue;
        }
        let p = at + b.d * b.r;
        match clusters.last_mut() {
            Some(c) if open && c[c.len() - 1].distance(p) < 0.3 => c.push(p),
            _ => clusters.push(vec![p]),
        }
        open = true;
    }
    clusters.retain(|c| c[0].distance(c[c.len() - 1]) <= 1.2);
    clusters
}

/// The centre of the body whose near side `points` are, seen from `at`.
pub(crate) fn centre(points: &[DVec2], at: DVec2) -> DVec2 {
    let n = points.len() as f64;
    let mean = points.iter().sum::<DVec2>() / n;
    let away = (mean - at).normalize_or_zero();
    let start = mean + away * BODY_M;
    let mut c = start;
    for _ in 0..10 {
        let next = points
            .iter()
            .map(|p| *p + (c - *p).normalize_or_zero() * BODY_M)
            .sum::<DVec2>()
            / n;
        let done = next.distance(c) < 1e-4;
        c = next;
        if done {
            break;
        }
    }
    if (0.0..=BODY_M).contains(&(c - mean).dot(away)) {
        c
    } else {
        start
    }
}

/// How far to lean to see the most of `ahead`, the places the plan goes to:
/// whether someone stands there. Zero when the level laser sees as much.
fn lean(tops: &Tops, eye: Eye, slope: DVec2, ahead: &[[f64; 3]]) -> DVec2 {
    let sees = |tilt: DVec2| {
        ahead
            .iter()
            .filter(|q| {
                let to = DVec2::new(q[0], q[1]) - eye.at;
                let near = to.length() - BODY_M;
                let z = eye.z + tilt.dot(to) - q[2];
                (0.0..1.7).contains(&z)
                    && reach(tops, eye, tilt.dot(to.normalize()), to.normalize(), near) >= near
            })
            .count()
    };
    let Some(last) = ahead.last() else {
        return DVec2::ZERO;
    };
    let toward = (DVec2::new(last[0], last[1]) - eye.at).normalize_or_zero();
    let mut best = (sees(slope), DVec2::ZERO);
    for k in 1..=4 {
        let by = toward * LEAN * f64::from(k) / 4.0;
        let n = sees(slope + by);
        if n > best.0 {
            best = (n, by);
        }
    }
    best.1
}

/// Someone found is who was nearest. One is not two people for a leg found
/// beside them, unless it is found again and again.
fn tracking() -> Cartesian3DTrackerConfig {
    Cartesian3DTrackerConfig {
        max_association_distance_m: Some(0.8),
        min_birth_distance_m: Some(0.5),
        birth_persistence: Some(5),
        ..Cartesian3DTrackerConfig::default()
    }
}

/// The laser, detector and tracker since the last reset.
pub(crate) struct Eyes {
    tracker: Cartesian3DTracker,
    kind: Kind,
    sequence: u64,
    known: Option<Tops>,
    survey: Survey,
    drops: Drops,
}

impl Eyes {
    /// Before `tops` has its holes dug: the robot has none of them.
    pub(crate) fn new(tops: &mut Tops) -> Option<Self> {
        let known = tops.take_known();
        Some(Self {
            drops: known.as_ref().unwrap_or(tops).drops(),
            tracker: Cartesian3DTracker::new(tracking()).ok()?,
            kind: Kind::default(),
            sequence: 0,
            known,
            survey: Survey::default(),
        })
    }

    pub(crate) fn sense(&mut self, tops: &Tops, q: &Look) -> Value {
        let at = DVec2::new(q.at[0], q.at[1]);
        let eye = Eye {
            at,
            z: q.at[2] + LASER_M,
        };
        let slope = DVec2::new(q.slope, 0.0);
        // The tilt it takes the laser to have, and the one it has.
        let tilt = slope + DVec2::from_array(q.lean);
        let off = |k: u64| TILT_SIGMA * noise((k << 40) + q.seed);
        let really = tilt + DVec2::new(off(1), off(2));
        let people: Vec<Person> = q.people.iter().flat_map(|p| body(p)).collect();
        if q.dome {
            let known = self.known.as_ref();
            let seen = dome::look(
                tops, known, eye, tilt, really, &people, q.chin, q.mid, q.t, q.seed, false,
            );
            let tracks = self.track(&seen.found, q.t);
            // From where it is: it stands there, so there is floor.
            let o = at.extend(eye.z);
            let pts: Vec<DVec3> = seen.cloud.iter().map(|p| o + *p).collect();
            self.drops.found(at, UNDER_FOOT_M);
            self.drops.see(o + seen.lidar, &pts);
            let cm = |v: f64| (v * 100.0).round() / 100.0;
            let gone = self.drops.cells(at);
            let gone: Vec<[f64; 2]> = gone.iter().map(|c| [cm(c.x), cm(c.y)]).collect();
            return json!({ "t": q.t, "tracks": tracks, "lean": [0.0, 0.0], "dome": true, "scan": seen.scan, "drops": gone });
        }
        let beams: Vec<Beam> = (0..BEAMS)
            .map(|k| {
                let d = DVec2::from_angle(-PI + 2.0 * PI * k as f64 / BEAMS as f64);
                let end = reach(tops, eye, really.dot(d), d, RANGE_M);
                let r = person(&people, eye, really.dot(d), d, end).unwrap_or(end);
                let r = if r < RANGE_M {
                    (r + NOISE_M * noise(q.seed * BEAMS as u64 + k as u64)).clamp(0.0, RANGE_M)
                } else {
                    r
                };
                // Where the building has it end, for planes 1.5 degrees
                // steeper and flatter as well; past the first that it
                // passes, the others need not be looked at.
                let short = r + 0.2;
                let found = r < RANGE_M - 0.1
                    && [0.0, 3.0 * TILT_SIGMA, -3.0 * TILT_SIGMA].iter().all(|m| {
                        reach(
                            tops,
                            eye,
                            (tilt + d * *m).dot(d),
                            d,
                            RANGE_M.min(short + STEP_M),
                        ) > short
                    });
                Beam { d, r, found }
            })
            .collect();
        let seen = clusters(at, &beams);
        let found = if self.kind.legs(&seen, at, &beams) {
            legs::people(&seen, at, &beams)
        } else {
            seen.iter().map(|c| (centre(c, at), SIGMA_M)).collect()
        };
        let tracks = self.track(&found, q.t);
        let leans = lean(tops, eye, slope, &q.ahead);
        let cm = |v: f64| (v * 100.0).round() / 100.0;
        json!({
            "t": q.t,
            "tracks": tracks,
            "lean": [leans.x, leans.y],
            "scan": beams
                .iter()
                .flat_map(|b| {
                    let e = at + b.d * b.r;
                    let z = eye.z + really.dot(b.d) * b.r;
                    [cm(e.x), cm(e.y), cm(z), f64::from(u8::from(b.found))]
                })
                .collect::<Vec<_>>(),
        })
    }

    /// A scan of its 3D laser into the map it is making; nobody looked for.
    pub(crate) fn survey(&mut self, tops: &Tops, q: &Look) -> Value {
        let at = DVec2::new(q.at[0], q.at[1]);
        let eye = Eye {
            at,
            z: q.at[2] + LASER_M,
        };
        let slope = DVec2::new(q.slope, 0.0);
        let off = |k: u64| TILT_SIGMA * noise((k << 40) + q.seed);
        let really = slope + DVec2::new(off(1), off(2));
        let people: Vec<Person> = q.people.iter().flat_map(|p| body(p)).collect();
        let seen = dome::look(
            tops, None, eye, slope, really, &people, q.chin, q.mid, q.t, q.seed, true,
        );
        self.survey.see(&seen.cloud, seen.lidar, slope, at, q.t);
        let map = q.map.map(|r| self.survey.map(tops.width, tops.height, r));
        json!({ "t": q.t, "tracks": [], "lean": [0.0, 0.0], "dome": true, "scan": seen.scan, "map": map })
    }

    /// The people of one scan into the tracker; everyone it is sure of, as
    /// `[id, x, y, vx, vy, standard deviation]` at `t`.
    fn track(&mut self, found: &[(DVec2, f64)], t: f64) -> Vec<[f64; 6]> {
        let batch = ObservationBatch3D {
            sensor_id: SensorId::new(0),
            sequence: self.sequence,
            timestamp: Timestamp::from_nanos((t * 1e9).round() as i64),
            frame_id: FrameId::new("world"),
            observations: found
                .iter()
                .map(|(d, sigma)| Position3DObservation {
                    position: Vector3::new(d.x, d.y, 0.0),
                    covariance: Matrix3::from_diagonal(&Vector3::new(
                        sigma * sigma,
                        sigma * sigma,
                        1e-4,
                    )),
                    class_label: None,
                    appearance: None,
                    score: Some(0.9),
                    velocity: None,
                })
                .collect(),
        };
        self.sequence += 1;
        let Ok(tracks) = self.tracker.process_batch(&batch) else {
            return Vec::new();
        };
        tracks
            .iter()
            .filter(|s| {
                matches!(
                    s.lifecycle,
                    TrackLifecycleState::Confirmed | TrackLifecycleState::Lost
                )
            })
            .map(|s| {
                let age = t - s.state_timestamp.as_nanos() as f64 * 1e-9;
                let (p, v, c) = (&s.position, &s.velocity, &s.covariance);
                let sigma = c[(0, 0)].max(c[(1, 1)]).max(c[(2, 2)]).max(0.0).sqrt();
                [
                    s.track_id.value() as f64,
                    p[0] + v[0] * age,
                    p[1] + v[1] * age,
                    v[0],
                    v[1],
                    sigma,
                ]
            })
            .collect()
    }
}
