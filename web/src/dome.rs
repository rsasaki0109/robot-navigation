//! A laser that sees all round and up, in place of one plane: a half sphere
//! of 360 by 90 degrees, as the data sheet of Unitree's L1 has it, 21 600
//! points a second. Its beam goes up and down 180 times a second while it
//! turns 11 times: in a tenth of a second, lines 11 degrees apart, elsewhere
//! each time. Someone 3 m off is about as wide as that: one line on them a
//! scan, most of the time.
//!
//! People are the points short of where the building would end the beam,
//! in heaps as wide as a body.

use std::f64::consts::{FRAC_PI_2, TAU};

use glam::DVec2;

use crate::sense::{noise, person, reach, Eye, Person, Tops, BODY_M, NOISE_M, TILT_SIGMA};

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

/// The people of the scan that ends at `t`, each with how far off they may
/// be, and its points: `[x, y, z, on a person (0 or 1), ...]`. `tilt` is how
/// it takes itself to stand (m a metre), `really` how it does.
pub(crate) fn look(
    tops: &Tops,
    eye: Eye,
    tilt: DVec2,
    really: DVec2,
    people: &[Person],
    t: f64,
    seed: u64,
) -> (Vec<(DVec2, f64)>, Vec<f64>) {
    let over = tops.highest();
    let n = (POINTS_HZ * SCAN_S) as u64;
    let mut heaps: Vec<Vec<DVec2>> = Vec::new();
    let mut scan = Vec::with_capacity(4 * n as usize);
    for k in 0..n {
        let s = t - SCAN_S + k as f64 / POINTS_HZ;
        let d = DVec2::from_angle((TAU * TURNS_HZ * s) % TAU);
        let nod = (NODS_HZ * s).rem_euclid(1.0);
        let up = FRAC_PI_2 * (1.0 - (2.0 * nod - 1.0).abs());
        // Along the ground: how much it rises, and how far that can be.
        let rise = |lean: DVec2| (up + lean.dot(d).atan()).min(1.55).tan();
        let (climbs, thought) = (rise(really), rise(tilt));
        let far = RANGE_M / climbs.hypot(1.0);
        // Over everything there is, nothing more ends it.
        let sky = |rise: f64| {
            if rise > 0.0 {
                far.min((over - eye.z).max(0.0) / rise + 0.05)
            } else {
                far
            }
        };
        let end = match reach(tops, eye, climbs, d, sky(climbs)) {
            r if r < sky(climbs) => r,
            _ => far,
        };
        let r = person(people, eye, climbs, d, end).unwrap_or(end);
        if r >= far {
            continue;
        }
        let r = r + NOISE_M * noise((1 << 41) + seed * n + k) / climbs.hypot(1.0);
        let short = r + 0.2;
        let found = [0.0, 3.0 * TILT_SIGMA, -3.0 * TILT_SIGMA].iter().all(|m| {
            let rise = thought + m * (1.0 + thought * thought);
            let to = short.min(sky(rise));
            reach(tops, eye, rise, d, to) >= to
        });
        let p = eye.at + d * r;
        let cm = |v: f64| (v * 100.0).round() / 100.0;
        let z = eye.z + climbs * r;
        scan.extend([cm(p.x), cm(p.y), cm(z), f64::from(u8::from(found))]);
        if found {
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
        .map(|h| {
            // The near side of a body: its middle is further on.
            let mean = h.iter().sum::<DVec2>() / h.len() as f64;
            let away = (mean - eye.at).normalize_or_zero();
            (mean + away * 0.8 * BODY_M, SIGMA_M)
        })
        .collect();
    (found, scan)
}
