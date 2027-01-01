//! Where the map's floor is not there: holes, trenches, steps down that are
//! not on the map. A beam that ends below where the floor should have stopped
//! it says so of each place it went through under it; a point on the floor
//! says it is there. As `examples/support/drops.rs` in robot-autonomy, where
//! it was measured, but for a robot that knows where it is.

use std::collections::{BTreeMap, VecDeque};

use glam::{DVec2, DVec3};

/// How far under the floor a beam has to be (m), and more so far off (m a
/// metre): the body leans half a degree other than it says.
const UNDER_M: f64 = 0.08;
const LEAN: f64 = 0.015;
/// A point no further under the floor than this is on it (m).
const EDGE_M: f64 = 0.03;
/// Where it has not seen the floor so far round a drop, there is none either.
const GOES_ON_M: f64 = 1.0;
/// It sees none nearer than some 1.3 m ahead (m).
const NEAR_M: f64 = 1.3;
/// Floor counts as seen this far round a point on it (m).
const ROUND_M: f64 = 0.15;
/// So many beams more than points on the floor and it is not there; so many
/// are kept in mind.
const BEAMS: i32 = 3;
const MOST: i32 = 12;
pub(crate) struct Drops {
    origin: DVec2,
    res: f64,
    size: [usize; 2],
    /// The lowest the floor is round each cell; `None` where it is no floor.
    floor: Vec<Option<f64>>,
    /// By row and column: beams under it more than points on it.
    under: BTreeMap<[i64; 2], i32>,
    /// Where floor was seen.
    known: Vec<bool>,
}

impl Drops {
    /// On a map of `tops` (NaN: never seen).
    pub(crate) fn new((origin, res, size): (DVec2, f64, [usize; 2]), tops: &[f64]) -> Self {
        let [nx, ny] = size;
        let floor = |k: usize| {
            let (i, j) = (k % nx, k / nx);
            let rows = j.saturating_sub(1)..(j + 2).min(ny);
            let round = rows.flat_map(|j| {
                let row = i.saturating_sub(1)..(i + 2).min(nx);
                row.map(move |i| tops[j * nx + i])
            });
            let (lo, up) = round.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, up), z| {
                if z.is_nan() {
                    (f64::NEG_INFINITY, f64::INFINITY)
                } else {
                    (lo.min(z), up.max(z))
                }
            });
            (up - lo < 0.3).then_some(lo)
        };
        Self {
            origin,
            res,
            size,
            floor: (0..nx * ny).map(floor).collect(),
            under: BTreeMap::new(),
            known: vec![false; nx * ny],
        }
    }

    fn cell(&self, p: DVec2) -> [i64; 2] {
        let q = ((p - self.origin) / self.res).floor();
        [q.y as i64, q.x as i64]
    }

    fn middle(&self, [j, i]: [i64; 2]) -> DVec2 {
        self.origin + (DVec2::new(i as f64, j as f64) + 0.5) * self.res
    }

    fn floor(&self, [j, i]: [i64; 2]) -> Option<f64> {
        let [nx, ny] = self.size;
        let on = i >= 0 && j >= 0 && i < nx as i64 && j < ny as i64;
        on.then(|| self.floor[j as usize * nx + i as usize])?
    }

    /// Beams from `eye` to `pts` on the map.
    pub(crate) fn see(&mut self, eye: DVec3, pts: &[DVec3]) {
        for p in pts {
            let far = p.truncate().distance(eye.truncate());
            let slack = UNDER_M + LEAN * far;
            let end = self.cell(p.truncate());
            if let Some(z) = self.floor(end).filter(|z| (p.z - z).abs() < slack) {
                self.found(p.truncate(), ROUND_M);
                if let Some(under) = self.under.get_mut(&end).filter(|_| p.z > z - EDGE_M) {
                    *under -= 1;
                    if *under <= 0 {
                        self.under.remove(&end);
                    }
                }
            }
            if p.z > eye.z - 0.1 || far < 1e-6 {
                continue;
            }
            // Back from its end for as long as it is under the floor.
            let steps = (far / (0.5 * self.res)).ceil() as i32;
            let (mut last, mut deep) = (None, false);
            for k in 0..steps {
                let q = p.lerp(eye, f64::from(k) / f64::from(steps));
                let c = self.cell(q.truncate());
                let Some(z) = self.floor(c) else {
                    continue;
                };
                // It came through the floor where the hole already was.
                if q.z > z - if deep { 0.0 } else { slack } {
                    break;
                }
                deep = true;
                if last != Some(c) {
                    let under = self.under.entry(c).or_insert(0);
                    *under = (*under + 1).min(MOST);
                    last = Some(c);
                }
            }
        }
    }

    /// There is floor within `r` of `p`.
    pub(crate) fn found(&mut self, p: DVec2, r: f64) {
        let n = (r / self.res).ceil() as i64;
        let [nx, ny] = self.size;
        let [j, i] = self.cell(p);
        for (j, i) in (j - n..=j + n).flat_map(|j| (i - n..=i + n).map(move |i| (j, i))) {
            let on = i >= 0 && j >= 0 && i < nx as i64 && j < ny as i64;
            if on && self.middle([j, i]).distance(p) <= r {
                self.known[j as usize * nx + i as usize] = true;
            }
        }
    }

    /// Whether floor was seen at `p`, or no one said there is any.
    pub(crate) fn known(&self, p: DVec2) -> bool {
        let c = self.cell(p);
        let [nx, _] = self.size;
        self.floor(c).is_none() || self.known[c[0] as usize * nx + c[1] as usize]
    }

    /// Whether it should have seen floor in `c` by now, coming to `o`.
    fn unseen(&self, c: [i64; 2], o: DVec2) -> bool {
        let p = self.middle(c);
        p.distance(o) < NEAR_M && !self.known(p)
    }

    /// The middles of the cells with no floor, and of those next to them, and
    /// so on, where it was not seen though the robot at `o` is near: a hole
    /// is seen a part at a time, and not from close by.
    pub(crate) fn cells(&self, o: DVec2) -> Vec<DVec2> {
        let under = |c: [i64; 2]| self.under.get(&c).is_some_and(|n| *n >= BEAMS);
        // Two by two at least: along an edge the map is off by a cell.
        let wide = |[j, i]: [i64; 2]| {
            [[0, 0], [0, -1], [-1, 0], [-1, -1]].iter().any(|[b, a]| {
                let c = [j + b, i + a];
                under(c)
                    && under([c[0], c[1] + 1])
                    && under([c[0] + 1, c[1]])
                    && under([c[0] + 1, c[1] + 1])
            })
        };
        let gone = self.under.iter().filter(|s| wide(*s.0));
        let mut far: BTreeMap<[i64; 2], i64> = gone.map(|s| (*s.0, 0)).collect();
        let mut todo: VecDeque<[i64; 2]> = far.keys().copied().collect();
        let most = (GOES_ON_M / self.res) as i64;
        while let Some(c) = todo.pop_front() {
            let on = far[&c] + 1;
            for [j, i] in [[0, 1], [1, 0], [0, -1], [-1, 0]] {
                let n = [c[0] + j, c[1] + i];
                if on <= most && !far.contains_key(&n) && self.unseen(n, o) {
                    far.insert(n, on);
                    todo.push_back(n);
                }
            }
        }
        far.into_keys().map(|c| self.middle(c)).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const EYE: DVec3 = DVec3::new(1.0, 1.0, 0.42);

    /// A floor 6 by 2 m, and what beams ahead from [`EYE`] end on: the floor,
    /// but for a hole from 3 to 4 m, if `dug`.
    fn beams(dug: bool) -> Vec<DVec3> {
        (0..4000)
            .map(|k| {
                let x = 2.2 + 0.015 * f64::from(k % 200);
                let floor = DVec3::new(x, 0.05 + 0.1 * f64::from(k / 200), 0.0);
                if !dug || !(3.0..4.0).contains(&x) {
                    return floor;
                }
                // Through it, on its far wall.
                EYE + (floor - EYE) * (3.0 / (x - 1.0))
            })
            .collect()
    }

    #[test]
    fn a_hole_is_seen_and_no_more_once_it_is_filled() {
        let mut d = Drops::new((DVec2::ZERO, 0.1, [60, 20]), &[0.0; 1200]);
        d.see(EYE, &beams(true));
        let xs: Vec<f64> = d.cells(EYE.truncate()).iter().map(|c| c.x).collect();
        assert!(xs.iter().all(|x| (2.9..4.1).contains(x)), "{xs:?}");
        assert!(xs.len() >= 6, "{xs:?}");
        for _ in 0..3 {
            d.see(EYE, &beams(false));
        }
        assert_eq!(d.cells(EYE.truncate()), []);
    }
}
