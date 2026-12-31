//! The robot makes its own map of heights, from its own 3D laser, while it is
//! driven round by hand once; then it plans and looks for people on that,
//! not on the building the page drew. As `examples/support/survey.rs` and
//! `climb.rs` in robot-autonomy, where it was measured with the ROS 2 node;
//! here on the scene's grid. Where it is on the floor it is told; how high,
//! it finds itself.

use std::collections::{HashMap, HashSet};

use glam::{DVec2, DVec3, Mat3, Vec3};
use serde_json::{json, Value};

use crate::sense::Tops;

const RES_M: f64 = 0.1;
const LAYER_M: f64 = 0.05;
/// Points further off say too little of heights: half a degree is 5 cm.
const FAR_M: f64 = 6.0;
/// Room to go under (m).
const UNDER_M: f64 = 1.0;
/// How far the body may rise or sink from a cloud to the next (m).
const RISE_M: f64 = 0.15;
/// Beams stop short of what they hit by this (m).
const SHORT_M: f64 = 0.2;
/// How far off a beam still tells that nothing is there (m).
const CLEAR_M: f64 = 8.0;
/// What stands higher than this over what is lowest there (m) has to have
/// been seen for this long (s): not someone walking by.
const TALL_M: f64 = 0.3;
const STAYS_S: f64 = 1.5;
/// It has room this far round its middle where it walks (m).
const UNDER_BODY_M: f64 = 0.3;

/// The steepest it walks (m a metre), and what may stick out of a slope (m).
const STEEP: f64 = 0.6;
const ROUGH_M: f64 = 0.2;
/// The planner's cells, and how high its ground is where it cannot stand (m).
const STAND_M: f64 = 0.2;
const NOT_THERE_M: f64 = 10.0;
/// What stands higher than this over the ground beside it is a wall (m).
const WALL_M: f64 = 1.2;
/// Not seen: as high as this (m).
pub(crate) const UNSEEN_M: f64 = 9.0;

#[derive(Clone, Copy, Default)]
struct Cell {
    /// The clouds with a point in it, and those only going through.
    hits: u16,
    through: u16,
    /// The heights of its points, summed, and how many.
    sum: f32,
    n: u32,
    /// When it first and last had one (s).
    first: f64,
    last: f64,
}

impl Cell {
    fn stands(self) -> bool {
        self.hits >= 2 && 2 * self.hits > self.through
    }
}

#[derive(Default)]
pub(crate) struct Survey {
    cells: HashMap<[i32; 3], Cell>,
    /// The ground so far, where it is sure enough to stand on.
    ground: HashMap<[i32; 2], f64>,
    /// The body's height, once known.
    body: Option<f64>,
    /// Where it was, and how the ground rose there along x and y.
    last: Option<(DVec2, DVec2)>,
    /// Its body every 5 cm, and how the ground rose there.
    walked: Vec<(DVec3, DVec2)>,
    /// Whether a cloud has been fitted to the ground yet.
    fitted: bool,
}

fn column(p: DVec2) -> [i32; 2] {
    let q = (p / RES_M).floor();
    [q.x as i32, q.y as i32]
}

fn cell(p: DVec3) -> [i32; 3] {
    let [i, j] = column(p.truncate());
    [i, j, (p.z / LAYER_M).floor() as i32]
}

impl Survey {
    /// Takes in a cloud at `t`: `cloud`, from the body, which is at `o` on the
    /// map, held level as it takes itself to stand; `lidar`, from the body;
    /// `slope`, of the ground its body is on (m a metre along x and y).
    pub(crate) fn see(&mut self, cloud: &[DVec3], lidar: DVec3, slope: DVec2, o: DVec2, t: f64) {
        let o = o.extend(0.0);
        let mut pts: Vec<DVec3> = cloud.iter().map(|p| o + *p).collect();
        let mut eye = o + lidar;
        if let (Some(z), Some((at, was))) = (&mut self.body, self.last) {
            *z += (o.truncate() - at).dot(slope + was) / 2.0;
        }
        self.last = Some((o.truncate(), slope));
        let near = |p: &DVec3| p.distance(o) < FAR_M;
        let close: Vec<DVec3> = pts.iter().copied().filter(near).collect();
        let lean = match (self.fit(&close, o.truncate()), self.body) {
            (Some(lean), _) => lean,
            (None, Some(z)) => DVec3::new(0.0, 0.0, z),
            (None, None) => return,
        };
        let raised = |p: DVec3| p + DVec3::Z * lean.dot((p - o).truncate().extend(1.0));
        eye = raised(eye);
        for p in &mut pts {
            *p = raised(*p);
        }
        self.body = Some(lean.z);
        let here = o.truncate().extend(lean.z);
        let last = self.walked.last();
        if last.is_none_or(|w| w.0.truncate().distance(o.truncate()) > 0.05) {
            self.walked.push((here, slope));
        }
        self.add(&pts, eye, t);
        pts.retain(|p| p.distance(eye) < FAR_M);
        self.renew(&pts);
    }

    /// What to raise a cloud's points by: so much a metre along x and y
    /// from the robot, and all of them. `None` if it fits nothing.
    fn fit(&mut self, pts: &[DVec3], o: DVec2) -> Option<DVec3> {
        let start = || first_floor(pts).map(|z| DVec3::new(0.0, 0.0, -z));
        let Some(body) = self.body else {
            return start();
        };
        let known: Vec<(DVec3, f64)> = pts
            .iter()
            .filter_map(|p| Some((*p, self.level(column(p.truncate()), body)?)))
            .collect();
        let steps = (RISE_M / 0.01).round() as i32;
        let on = |z: f64| {
            let near = |q: &&(DVec3, f64)| (q.0.z + z - q.1).abs() < 0.04;
            known.iter().filter(near).count()
        };
        // Of as many, that nearest to the last.
        let (most, _, rise) = (-steps..=steps)
            .map(|k| (on(body + 0.01 * f64::from(k)), -k.abs(), k))
            .max()?;
        if most < 30 {
            // Standing where it began, the ground is not all there yet.
            return start().filter(|_| !self.fitted);
        }
        self.fitted = true;
        let mut lean = DVec3::new(0.0, 0.0, body + 0.01 * f64::from(rise));
        for _ in 0..3 {
            let (mut a, mut b) = (Mat3::ZERO, Vec3::ZERO);
            for (p, z) in &known {
                let q = (p.truncate() - o).extend(1.0);
                let off = z - p.z - lean.dot(q);
                if off.abs() < 0.08 {
                    let q = q.as_vec3();
                    a += Mat3::from_cols(q * q.x, q * q.y, q * q.z);
                    b += q * off as f32;
                }
            }
            // Held to a level as it was told, as if by a few points more.
            a += Mat3::from_diagonal(Vec3::new(20.0, 20.0, 0.01));
            if a.determinant() <= 0.0 {
                break;
            }
            lean += (a.inverse() * b).as_dvec3();
        }
        Some(lean)
    }

    /// The ground at `at` where it is flat and lower than the body: walls'
    /// tops and edges say little of how high that is.
    fn level(&self, [i, j]: [i32; 2], body: f64) -> Option<f64> {
        let z = *self.ground.get(&[i, j]).filter(|z| **z < body)?;
        let round = [[i - 1, j], [i + 1, j], [i, j - 1], [i, j + 1]];
        let flat = round.iter().filter_map(|q| self.ground.get(q));
        (flat.filter(|q| (**q - z).abs() < 0.05).count() >= 3).then_some(z)
    }

    /// The points and the beams to them into the cells.
    fn add(&mut self, pts: &[DVec3], eye: DVec3, t: f64) {
        let mut hit: HashSet<[i32; 3]> = HashSet::new();
        for p in pts.iter().filter(|p| p.distance(eye) < FAR_M) {
            let at = cell(*p);
            let c = self.cells.entry(at).or_default();
            (c.sum, c.n) = (c.sum + p.z as f32, c.n + 1);
            if hit.insert(at) {
                c.hits = c.hits.saturating_add(1);
                if c.hits == 1 {
                    c.first = t;
                }
                c.last = t;
            }
        }
        let mut through: HashSet<[i32; 3]> = HashSet::new();
        for p in pts {
            let (way, far) = ((*p - eye).normalize_or_zero(), p.distance(eye));
            let far = (far - SHORT_M).min(CLEAR_M);
            let n = (far / LAYER_M).max(0.0) as i32;
            through.extend((0..n).map(|k| cell(eye + way * LAYER_M * f64::from(k))));
        }
        for at in through {
            // Not of what other beams of this cloud hit, there or a layer off.
            let [i, j, k] = at;
            if !(k - 1..=k + 1).any(|k| hit.contains(&[i, j, k])) {
                let c = self.cells.entry(at).or_default();
                c.through = c.through.saturating_add(1);
            }
        }
    }

    /// The ground under where points have just come, to fit the next cloud to.
    fn renew(&mut self, pts: &[DVec3]) {
        let places: HashSet<[i32; 2]> = pts.iter().map(|p| column(p.truncate())).collect();
        let low = (pts.iter().map(|p| p.z)).fold(f64::INFINITY, f64::min);
        let high = (pts.iter().map(|p| p.z)).fold(f64::NEG_INFINITY, f64::max);
        for at in places {
            let layers = (low / LAYER_M).floor() as i32 - 1..=(high / LAYER_M) as i32 + 1;
            let stands = layers.filter_map(|k| {
                let c = self.cells.get(&[at[0], at[1], k])?;
                Some((k, *c))
            });
            match top(stands) {
                Some(z) => self.ground.insert(at, z),
                None => self.ground.remove(&at),
            };
        }
    }

    /// The top of what stands in each place seen.
    fn tops(&self) -> Option<HashMap<[i32; 2], f64>> {
        let mut columns: HashMap<[i32; 2], Vec<(i32, Cell)>> = HashMap::new();
        for ([i, j, k], c) in &self.cells {
            columns.entry([*i, *j]).or_default().push((*k, *c));
        }
        let mut tops: HashMap<[i32; 2], f64> = HashMap::new();
        for (at, mut stands) in columns {
            stands.sort_unstable_by_key(|s| s.0);
            tops.extend(top(stands.into_iter()).map(|z| (at, z)));
        }
        self.under_foot(&mut tops);
        self.few_points(&mut tops);
        let xs = || tops.keys().map(|k| k[0]);
        let ys = || tops.keys().map(|k| k[1]);
        let ([x0, y0], [x1, y1]) = ([xs().min()?, ys().min()?], [xs().max()?, ys().max()?]);
        for _ in 0..2 {
            let mut more = Vec::new();
            for at in (y0..=y1).flat_map(|j| (x0..=x1).map(move |i| [i, j])) {
                if tops.contains_key(&at) {
                    continue;
                }
                let round = (-1..=1).flat_map(|b| (-1..=1).map(move |a| [at[0] + a, at[1] + b]));
                let mut round: Vec<f64> = round.filter_map(|q| tops.get(&q).copied()).collect();
                if round.len() >= 4 {
                    round.sort_by(f64::total_cmp);
                    more.push((at, round[round.len() / 2]));
                }
            }
            tops.extend(more);
        }
        Some(tops)
    }

    /// The map of a room of `nx` by `ny` cells from (0, 0), by row: `top` (m;
    /// null: not seen); `walk`, the ground there, steps evened out; and on
    /// the planner's grid of `STAND_M`, `stand`, that under a robot of
    /// `radius`, `NOT_THERE_M` where it cannot stand.
    pub(crate) fn map(&self, nx: usize, ny: usize, radius: f64) -> Value {
        let mut tops = self.tops().unwrap_or_default();
        tops.retain(|c, _| c[0] >= 0 && c[1] >= 0 && c[0] < nx as i32 && c[1] < ny as i32);
        let cm = |z: f64| (z * 100.0).round() / 100.0;
        let cells = || (0..ny as i32).flat_map(|j| (0..nx as i32).map(move |i| [i, j]));
        let top: Vec<Option<f64>> = cells().map(|c| tops.get(&c).copied().map(cm)).collect();
        let walk: Vec<Option<f64>> = cells().map(|c| walk(&tops, c).map(cm)).collect();
        let by = (STAND_M / RES_M).round() as usize;
        let at = |k: usize| (k as f64 + 0.5) * STAND_M;
        let places = (0..ny / by).flat_map(|j| (0..nx / by).map(move |i| DVec2::new(at(i), at(j))));
        let stand: Vec<f64> = places
            .map(|p| stand(&tops, p, radius).map_or(NOT_THERE_M, cm))
            .collect();
        json!({ "top": top, "walk": walk, "stand": stand })
    }

    /// Of a floor seen at a slant, few points and more beams skimming over it
    /// may be all there is: enough where it is as high as what is round it.
    fn few_points(&self, tops: &mut HashMap<[i32; 2], f64>) {
        let mut few: HashMap<[i32; 2], Vec<f64>> = HashMap::new();
        for ([i, j, _], c) in self.cells.iter().filter(|c| c.1.n > 0) {
            if !tops.contains_key(&[*i, *j]) {
                let z = f64::from(c.sum) / f64::from(c.n);
                few.entry([*i, *j]).or_default().push(z);
            }
        }
        loop {
            let mut more = Vec::new();
            for (at, zs) in &few {
                let round = (-3..=3).flat_map(|b| (-3..=3).map(move |a| [at[0] + a, at[1] + b]));
                let mut round: Vec<f64> = round.filter_map(|q| tops.get(&q).copied()).collect();
                if round.len() < 5 {
                    continue;
                }
                round.sort_by(f64::total_cmp);
                let mid = round[round.len() / 2];
                let off = |z: &f64| (z - mid).abs();
                let near = zs.iter().min_by(|a, b| off(a).total_cmp(&off(b)));
                more.extend(near.filter(|z| off(z) < LAYER_M).map(|z| (*at, *z)));
            }
            if more.is_empty() {
                return;
            }
            for (at, z) in more {
                few.remove(&at);
                tops.insert(at, z);
            }
        }
    }

    /// Where it has walked there is ground, whether seen or not (its nose is
    /// up at the top of the stairs), and nobody who walked by there stands.
    fn under_foot(&self, tops: &mut HashMap<[i32; 2], f64>) {
        // How high the body was over it wherever that was seen: on steps not
        // the same as on the floor, so of the last and next metre.
        let over = |w: &(DVec3, DVec2)| {
            let top = tops.get(&column(w.0.truncate()))?;
            Some((w.0.truncate(), w.0.z - top)).filter(|o| (0.0..1.0).contains(&o.1))
        };
        let stood: Vec<(DVec2, f64)> = self.walked.iter().filter_map(over).collect();
        let round = |p: DVec2, r: f64| {
            let near = stood.iter().filter(|o| o.0.distance(p) < r);
            let mut near: Vec<f64> = near.map(|o| o.1).collect();
            near.sort_by(f64::total_cmp);
            near.get(near.len() / 2).copied()
        };
        let mut under: HashMap<[i32; 2], (f64, f64)> = HashMap::new();
        for (p, slope) in &self.walked {
            let at = p.truncate();
            let Some(stood) = round(at, 1.0).or_else(|| round(at, f64::INFINITY)) else {
                return;
            };
            let [i, j] = column(p.truncate());
            for at in (-3..=3).flat_map(|b| (-3..=3).map(move |a| [i + a, j + b])) {
                let mid = DVec2::new(f64::from(at[0]) + 0.5, f64::from(at[1]) + 0.5) * RES_M;
                let d = mid - p.truncate();
                let nearest = under.get(&at).map_or(UNDER_BODY_M, |u| u.0);
                if d.length() < nearest {
                    under.insert(at, (d.length(), p.z - stood + slope.dot(d)));
                }
            }
        }
        for (at, (_, z)) in under {
            let seen = tops.entry(at).or_insert(z);
            if (*seen - z).abs() > TALL_M {
                *seen = z;
            }
        }
    }
}

/// The cells' middles within `r` of `p`, from it, and their tops.
fn round(
    tops: &HashMap<[i32; 2], f64>,
    p: DVec2,
    r: f64,
) -> impl Iterator<Item = (DVec2, Option<f64>)> + '_ {
    let (n, [i, j]) = ((r / RES_M).ceil() as i32 + 1, column(p));
    (-n..=n)
        .flat_map(move |b| (-n..=n).map(move |a| [i + a, j + b]))
        .map(move |c| (middle(c) - p, tops.get(&c).copied()))
        .filter(move |q| q.0.length() <= r)
}

fn middle([i, j]: [i32; 2]) -> DVec2 {
    DVec2::new(f64::from(i) + 0.5, f64::from(j) + 0.5) * RES_M
}

/// The ground at a cell: the tops round it no more than a step off its own.
fn walk(tops: &HashMap<[i32; 2], f64>, c: [i32; 2]) -> Option<f64> {
    let own = *tops.get(&c)?;
    let near = round(tops, middle(c), 0.3).filter_map(|q| q.1);
    let near = near.filter(|z| (z - own).abs() <= 0.35);
    let (sum, n) = near.fold((own, 1.0), |(s, n), z| (s + z, n + 1.0));
    Some(sum / n)
}

/// How high the ground is under a robot at `p`; `None` where it cannot stand.
fn stand(tops: &HashMap<[i32; 2], f64>, p: DVec2, radius: f64) -> Option<f64> {
    let mut under = Vec::new();
    for (d, top) in round(tops, p, radius + RES_M / 2.0) {
        under.push((d, top?));
    }
    // The plane nearest to them (least squares).
    let n = under.len() as f64;
    let mid = under.iter().map(|u| u.0).sum::<DVec2>() / n;
    let z = under.iter().map(|u| u.1).sum::<f64>() / n;
    let (mut xx, mut xy, mut yy, mut dz) = (0.0, 0.0, 0.0, DVec2::ZERO);
    for (d, top) in &under {
        let d = *d - mid;
        (xx, xy, yy) = (xx + d.x * d.x, xy + d.x * d.y, yy + d.y * d.y);
        dz += d * (top - z);
    }
    let det = xx * yy - xy * xy;
    if det <= 0.0 {
        return None;
    }
    let slope = DVec2::new(yy * dz.x - xy * dz.y, xx * dz.y - xy * dz.x) / det;
    let rough = (under.iter()).any(|(d, top)| (top - z - slope.dot(*d - mid)).abs() > ROUGH_M);
    (slope.length() <= STEEP && !rough).then(|| z - slope.dot(mid))
}

/// Whether someone may be at `p` in a building it knows only from such a map:
/// not in a wall or on it, nor over everyone's head.
pub(crate) fn someone(known: &Tops, p: DVec3) -> bool {
    let near = |r: i32| {
        (-r..=r)
            .flat_map(move |b| (-r..=r).map(move |a| DVec2::new(f64::from(a), f64::from(b))))
            .filter_map(move |d| known.at(p.truncate() + d * RES_M))
    };
    let top = near(1).fold(f64::MIN, f64::max);
    let floor = near(5).fold(f64::INFINITY, f64::min);
    top < floor + WALL_M && p.z > top + 0.15 && p.z < top + 2.2
}

/// The floor in the first cloud: the lowest 4 cm with a fair share of the
/// points up to a metre from the lowest.
fn first_floor(pts: &[DVec3]) -> Option<f64> {
    let mut z: Vec<f64> = pts.iter().map(|p| p.z).collect();
    z.sort_by(f64::total_cmp);
    let within = |from: f64, d: f64| {
        let first = z.partition_point(|q| *q < from);
        &z[first..z.partition_point(|q| *q <= from + d)]
    };
    let most = z.iter().map(|q| within(*q, 0.08).len()).max()?;
    let from = z.iter().find(|q| 2 * within(**q, 0.08).len() >= most)?;
    let floor = within(*from, 0.08);
    (floor.len() >= 30).then(|| floor[floor.len() / 2])
}

/// The top of what stands in a place, from its layers, lowest first. Of what
/// is tall, all layers together have to have been hit more than gone through:
/// few beams go through at the height of a head, so there someone who walked
/// by would stay.
fn top(stands: impl Iterator<Item = (i32, Cell)>) -> Option<f64> {
    let mean = |c: &Cell| f64::from(c.sum) / f64::from(c.n);
    let all: Vec<(i32, Cell)> = stands.collect();
    let stands = || all.iter().copied().filter(|l| l.1.stands());
    // From where beams first came by: a head alone is over nothing.
    let low = all.first()?.0;
    let high = stands().next_back()?.0;
    let tall = |k: i32| f64::from(k - low) * LAYER_M > TALL_M;
    let (hits, through) = (all.iter().filter(|l| tall(l.0) && l.0 <= high))
        .fold((0, 0), |(h, t), (_, c)| {
            (h + u32::from(c.hits), t + u32::from(c.through))
        });
    let walks = hits <= through;
    let mut layers: Vec<(i32, Cell)> = Vec::new();
    for (k, c) in stands() {
        if tall(k) && (walks || c.last - c.first < STAYS_S) {
            continue;
        }
        if let Some((last, _)) = layers.last() {
            if f64::from(k - last) * LAYER_M > UNDER_M {
                break;
            }
        }
        layers.push((k, c));
    }
    let (last, _) = *layers.last()?;
    // A flat top is in two layers, or three, with the noise.
    let of = layers.iter().filter(|l| l.0 >= last - 2);
    let highest = mean(&layers.last()?.1);
    let (sum, n) = of
        .filter(|l| highest - mean(&l.1) < 0.08)
        .fold((0.0, 0), |(s, n), (_, c)| (s + f64::from(c.sum), n + c.n));
    Some(sum / f64::from(n))
}
