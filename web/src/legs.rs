//! People whom the laser meets at the shins: two legs each, walking. As
//! `examples/support/legs.rs` in robot-autonomy, where it was measured.
//!
//! A leg is the circle of `LEG_M` through a piece of the scan (cut where the
//! range jumps: one leg before the other) that keeps out of the beams that
//! went by. Two legs within a step of each other are a person, between them;
//! a leg alone hides the other, or something else does: the person is about
//! there, and less surely.

use glam::DVec2;

use crate::sense::{centre, Beam, BODY_M, SIGMA_M};

/// A leg's radius (m).
const LEG_M: f64 = 0.06;
/// Neighbouring beams further apart than this meet different legs (m).
const JUMP_M: f64 = 0.1;
/// Wider than this is both legs side by side (m); than that a body, if it is
/// as round as one, to so much (m).
const WIDE_M: f64 = 0.17;
const BODY_WIDE_M: f64 = 0.28;
const ROUND_M: f64 = 0.03;
/// The furthest apart someone's legs are (m).
const STEP_M: f64 = 0.55;
/// How far off someone of whom one leg shows is taken to be (m).
const ALONE_SIGMA_M: f64 = 0.3;

fn width(c: &[DVec2]) -> f64 {
    c[0].distance(c[c.len() - 1])
}

/// Whether a piece of a scan is a body's near side. Both legs beside each
/// other may be as wide, but not as round.
fn body(piece: &[DVec2], at: DVec2) -> bool {
    let c = centre(piece, at);
    let off = |p: &DVec2| (p.distance(c) - BODY_M).powi(2);
    width(piece) > BODY_WIDE_M
        && piece.iter().map(off).sum::<f64>() < ROUND_M * ROUND_M * piece.len() as f64
}

/// The clusters, cut where the range jumps.
fn pieces(clusters: &[Vec<DVec2>]) -> impl Iterator<Item = &[DVec2]> {
    clusters
        .iter()
        .flat_map(|c| c.chunk_by(|a, b| a.distance(*b) < JUMP_M))
}

/// People, and how far off each is taken to be (m, standard deviation), from
/// a scan's `clusters`, seen from `at`.
pub(crate) fn people(clusters: &[Vec<DVec2>], at: DVec2, beams: &[Beam]) -> Vec<(DVec2, f64)> {
    let mut found = Vec::new();
    let mut legs: Vec<DVec2> = Vec::new();
    for piece in pieces(clusters) {
        let mean = piece.iter().sum::<DVec2>() / piece.len() as f64;
        let away = (mean - at).normalize_or_zero();
        if body(piece, at) {
            found.push((centre(piece, at), SIGMA_M));
        } else if width(piece) > WIDE_M {
            found.push((mean + away * LEG_M, SIGMA_M));
        } else {
            legs.push(leg(piece, mean + away * LEG_M * 0.8, at, beams));
        }
    }
    let mut pairs: Vec<(f64, usize, usize)> = (0..legs.len())
        .flat_map(|i| (i + 1..legs.len()).map(move |j| (i, j)))
        .map(|(i, j)| (legs[i].distance(legs[j]), i, j))
        .filter(|p| p.0 < STEP_M)
        .collect();
    pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut used = vec![false; legs.len()];
    for (_, i, j) in pairs {
        if !used[i] && !used[j] {
            (used[i], used[j]) = (true, true);
            found.push(((legs[i] + legs[j]) * 0.5, SIGMA_M));
        }
    }
    let alone = legs.iter().zip(used).filter(|(_, used)| !used);
    found.extend(alone.map(|(leg, _)| (*leg, ALONE_SIGMA_M)));
    found
}

/// The leg through `points` that keeps out of the beams that went further
/// (Gauss-Newton from `start`, which it is held to loosely, for the few
/// points of a narrow piece leave the side open).
fn leg(points: &[DVec2], start: DVec2, at: DVec2, beams: &[Beam]) -> DVec2 {
    const HELD: f64 = 0.018; // (0.02 m of a point / 0.15 m of the start)^2
    let mut c = start;
    for _ in 0..15 {
        let (mut xx, mut xy, mut yy) = (HELD, 0.0, HELD);
        let mut to = (c - start) * HELD;
        let mut add = |from: DVec2| {
            let d = c - from;
            let (n, off) = (d.normalize_or_zero(), d.length() - LEG_M);
            xx += n.x * n.x;
            xy += n.x * n.y;
            yy += n.y * n.y;
            to += n * off;
        };
        points.iter().for_each(|p| add(*p));
        for b in beams {
            let along = b.d.dot(c - at);
            let nearest = at + b.d * along;
            if along > 0.0 && b.r > along && nearest.distance(c) < LEG_M {
                add(nearest);
            }
        }
        let det = xx * yy - xy * xy;
        let step = DVec2::new(yy * to.x - xy * to.y, xx * to.y - xy * to.x) / det;
        c -= step.clamp_length_max(0.1);
        if step.length() < 1e-4 {
            break;
        }
    }
    if c.distance(start) < 1.5 * LEG_M {
        c
    } else {
        start
    }
}

/// Whether the laser meets legs or bodies, from what it has met: bodies until
/// legs are surely ahead.
#[derive(Default)]
pub(crate) struct Kind {
    /// How many more legs than bodies, of late.
    lead: i32,
    legs: bool,
}

impl Kind {
    /// How far ahead one must be to be taken for it, and may ever be.
    const SURE: i32 = 3;
    const MOST: i32 = 30;

    /// Counts the pieces of a scan that show whole, near enough to tell: a leg
    /// is narrow, a body wide and round. True: legs.
    pub(crate) fn legs(&mut self, clusters: &[Vec<DVec2>], at: DVec2, beams: &[Beam]) -> bool {
        let n = beams.len();
        let beam = |p: DVec2| {
            let a = (p - at).to_angle() - beams[0].d.to_angle();
            (a / std::f64::consts::TAU * n as f64)
                .round()
                .rem_euclid(n as f64) as usize
                % n
        };
        for c in pieces(clusters).filter(|c| c.len() >= 3) {
            let (first, last) = (c[0], c[c.len() - 1]);
            // The beams to either side go on behind it: nothing hides it.
            let past = |k: usize, p: DVec2| beams[k].r > p.distance(at) + JUMP_M;
            if !past((beam(first) + n - 1) % n, first) || !past((beam(last) + 1) % n, last) {
                continue;
            }
            if width(c) < WIDE_M {
                self.lead += 1;
            } else if body(c, at) {
                self.lead -= 1;
            }
        }
        self.lead = self.lead.clamp(-Self::MOST, Self::MOST);
        if self.lead.abs() >= Self::SURE {
            self.legs = self.lead > 0;
        }
        self.legs
    }
}
