//! A laser that sees all round and up, in place of one plane: a half sphere
//! of 360 by 90 degrees, as the data sheet of Unitree's L1 has it, 21 600
//! points a second. Its beam goes up and down 180 times a second while it
//! turns 11 times: in a tenth of a second, lines 11 degrees apart, elsewhere
//! each time. Someone 3 m off is about as wide as that: one line on them a
//! scan, most of the time.
//!
//! People are the points short of where the building would end the beam,
//! in heaps as wide as a body.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use glam::{DVec2, DVec3};

use crate::sense::{
    noise, person, reach, Eye, Person, Tops, BODY_M, HIP_M, NOISE_M, SHIN_M, STEP_M, TILT_SIGMA,
};
use crate::survey;

const POINTS_HZ: f64 = 21_600.0;
const TURNS_HZ: f64 = 11.0;
const NODS_HZ: f64 = 180.0;
const SCAN_S: f64 = 0.1;
/// How far it sees something dark (m).
const RANGE_M: f64 = 10.0;
/// The fewest points that are someone, how far apart they may be, and how
/// far off one line across them has them (m).
const LEAST: usize = 4;
const HEAP_M: f64 = 0.45;
const SIGMA_M: f64 = 0.15;

/// Where a Go2 carries its own (its URDF's `radar_joint`): under the chin,
/// facing down and 15 degrees ahead. It sees 15 degrees above the level
/// ahead, up to the level at its sides, and behind not even that; its legs
/// stand in the way.
const CHIN_PITCH: f64 = 2.8782;
const CHIN_M: f64 = 0.289;
/// Its legs, from the laser (m back, m to a side), and how thick.
const LEGS: [[f64; 2]; 4] = [[-0.10, 0.14], [-0.10, -0.14], [-0.48, 0.14], [-0.48, -0.14]];
const LEG_M: f64 = 0.03;

/// A beam of the laser under the chin, `turn` and `up` from its own level,
/// on a body facing `heading`: its way along the ground, and how far up it
/// goes. `None`: into a leg.
fn under(turn: f64, up: f64, heading: DVec2) -> Option<(DVec2, f64)> {
    let (x, y, z) = (up.cos() * turn.cos(), up.cos() * turn.sin(), up.sin());
    let (s, c) = CHIN_PITCH.sin_cos();
    let flat = DVec2::new(c * x + s * z, y);
    let up = (c * z - s * x).atan2(flat.length());
    let d = flat.normalize_or(DVec2::X);
    let leg = LEGS.iter().map(|l| DVec2::from_array(*l)).any(|l| {
        // Down past the feet before it is there: not in the way.
        l.dot(d) > 0.0 && l.perp_dot(d).abs() < LEG_M && up.tan() * l.dot(d) > -0.3
    });
    (!leg).then(|| (heading.rotate(d), up))
}

/// A Livox Mid-360 on a Go2's back: ahead of the middle of the body and above
/// the laser's height there (m), how far down and up it sees (rad).
const MID_M: [f64; 2] = [0.161, 0.123];
const MID_UP: [f64; 2] = [-7.0 * PI / 180.0, 52.0 * PI / 180.0];
/// A tenth of its 200,000 points a second.
const MID_HZ: f64 = 20_000.0;

/// Its `k`th beam, on a body facing `heading`, `pitch` nose down: never the
/// same twice, evenly spread.
fn mid(k: u64, heading: DVec2, pitch: f64) -> (DVec2, f64) {
    let part = |by: f64| (k as f64 * by).fract();
    let turn = TAU * part(0.754_877_666_246_692_7);
    let up = MID_UP[0] + (MID_UP[1] - MID_UP[0]) * part(0.569_840_290_998_053_3);
    let (x, y, z) = (up.cos() * turn.cos(), up.cos() * turn.sin(), up.sin());
    let (s, c) = pitch.sin_cos();
    let flat = DVec2::new(c * x + s * z, y);
    (
        heading.rotate(flat.normalize_or(DVec2::X)),
        (c * z - s * x).atan2(flat.length()),
    )
}

/// Where a beam that `reach` stops at `r` meets what stops it.
fn sharp(tops: &Tops, eye: Eye, rise: f64, d: DVec2, r: f64) -> f64 {
    let (mut free, mut met) = (r - STEP_M, r);
    for _ in 0..5 {
        let mid = (free + met) / 2.0;
        let z = eye.z + rise * mid;
        if z <= 0.0 || tops.at(eye.at + d * mid).is_none_or(|top| top > z) {
            met = mid;
        } else {
            free = mid;
        }
    }
    met
}

/// What a scan shows.
pub(crate) struct Seen {
    /// People, each with how far off they may be.
    pub(crate) found: Vec<(DVec2, f64)>,
    /// Its points: `[x, y, z, on a person (0 or 1), ...]`.
    pub(crate) scan: Vec<f64>,
    /// The points from the body, held level as it takes itself to stand; and
    /// the laser from there.
    /// None unless asked for.
    pub(crate) cloud: Vec<DVec3>,
    pub(crate) lidar: DVec3,
}

/// The people of the scan that ends at `t`, and its points. `known`: the
/// building as the robot has it, if that is not `tops`, what is there. `tilt`
/// is how it takes itself to stand (m a metre), `really` how it does; `chin`: which
/// way the body faces, if the laser is under its chin, not on its back.
#[allow(clippy::too_many_arguments)]
pub(crate) fn look(
    tops: &Tops,
    known: Option<&Tops>,
    eye: Eye,
    tilt: DVec2,
    really: DVec2,
    people: &[Person],
    chin: Option<f64>,
    back: Option<[f64; 2]>,
    t: f64,
    seed: u64,
    survey: bool,
) -> Seen {
    let body = eye;
    let heading = chin.map(DVec2::from_angle);
    // Out in front of the middle of the body, and as much higher uphill.
    let eye = heading.map_or(eye, |h| Eye {
        at: eye.at + h * CHIN_M,
        z: eye.z + really.dot(h) * CHIN_M,
    });
    let back = back.map(|[th, pitch]| (DVec2::from_angle(th), pitch));
    let eye = back.map_or(eye, |(h, _)| Eye {
        at: eye.at + h * MID_M[0],
        z: eye.z + MID_M[1] + really.dot(h) * MID_M[0],
    });
    let hz = if back.is_some() { MID_HZ } else { POINTS_HZ };
    let lidar = match back {
        Some((h, _)) => (h * MID_M[0]).extend(MID_M[1] + tilt.dot(h) * MID_M[0]),
        None => (eye.at - body.at).extend(tilt.dot(eye.at - body.at)),
    };
    let mut cloud = Vec::new();
    let own = known.unwrap_or(tops);
    let (over, own_over) = (tops.highest(), own.highest());
    let n = (hz * SCAN_S) as u64;
    let mut heaps: Vec<Vec<DVec2>> = Vec::new();
    let mut scan = Vec::with_capacity(4 * n as usize);
    for k in 0..n {
        let s = t - SCAN_S + k as f64 / hz;
        let d = DVec2::from_angle((TAU * TURNS_HZ * s) % TAU);
        let nod = (NODS_HZ * s).rem_euclid(1.0);
        let up = FRAC_PI_2 * (1.0 - (2.0 * nod - 1.0).abs());
        let (d, up) = match heading.map(|h| under((TAU * TURNS_HZ * s) % TAU, up, h)) {
            Some(Some(beam)) => beam,
            Some(None) => continue,
            None => (d, up),
        };
        let (d, up) = back.map_or((d, up), |(h, pitch)| mid(seed * n + k, h, pitch));
        // Along the ground: how much it rises, and how far that can be.
        let rise = |lean: DVec2| (up + lean.dot(d).atan()).clamp(-1.55, 1.55).tan();
        let (climbs, thought) = (rise(really), rise(tilt));
        let far = RANGE_M / climbs.hypot(1.0);
        // Over everything there is, nothing more ends it.
        let sky = |rise: f64, over: f64| {
            if rise > 0.0 {
                far.min((over - eye.z).max(0.0) / rise + 0.05)
            } else {
                far
            }
        };
        let end = match reach(tops, eye, climbs, d, sky(climbs, over)) {
            r if r < sky(climbs, over) => r,
            _ => far,
        };
        let r = person(people, eye, climbs, d, end).unwrap_or(end);
        if r >= far {
            continue;
        }
        let met = r;
        let r = r + NOISE_M * noise((1 << 41) + seed * n + k) / climbs.hypot(1.0);
        if survey {
            // Not the step after it met something, but where it did: heights
            // are found from those before, and centimetres would add up.
            let r = r - met + sharp(tops, eye, climbs, d, met);
            cloud.push(lidar + (d * r).extend(thought * r));
        }
        let short = r + 0.2;
        let found = [0.0, 3.0 * TILT_SIGMA, -3.0 * TILT_SIGMA].iter().all(|m| {
            let rise = thought + m * (1.0 + thought * thought);
            let to = short.min(sky(rise, own_over));
            reach(own, eye, rise, d, to) >= to
        });
        let p = eye.at + d * r;
        let cm = |v: f64| (v * 100.0).round() / 100.0;
        let z = eye.z + climbs * r;
        let found = found && known.is_none_or(|k| survey::someone(k, p.extend(z)));
        scan.extend([cm(p.x), cm(p.y), cm(z), f64::from(u8::from(found))]);
        if found {
            // What it met is the near side of a body, or below the hip of a
            // leg: the middle of them is further on.
            let on = if z - tops.at(p).unwrap_or(0.0) < HIP_M {
                SHIN_M
            } else {
                0.8 * BODY_M
            };
            let p = p + d * on;
            match heaps
                .iter_mut()
                .find(|h| (h.iter().sum::<DVec2>() / h.len() as f64).distance(p) < HEAP_M)
            {
                Some(h) => h.push(p),
                None => heaps.push(vec![p]),
            }
        }
    }
    heaps.retain(|h| h.len() >= LEAST);
    let found = heaps
        .iter()
        .map(|h| (h.iter().sum::<DVec2>() / h.len() as f64, SIGMA_M))
        .collect();
    Seen {
        found,
        scan,
        cloud,
        lidar,
    }
}
