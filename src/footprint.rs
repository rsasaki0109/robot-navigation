//! A robot's outline on the ground, for robots that are not round.
//!
//! As Nav2's costmap `footprint`: a polygon in the robot's frame (x
//! forward, y left, metres), which may change while the robot runs (a
//! load picked up, an arm held out). [`SpaceTimeAstar`] checks it at each
//! state's heading where the inflated map cannot decide alone (as Nav2's
//! Smac planners do): nearer an obstacle than its inscribed radius every
//! heading hits, farther than its circumscribed radius none does, and in
//! between the polygon at that heading is checked against the map.
//!
//! [`SpaceTimeAstar`]: crate::SpaceTimeAstar

use glam::{DVec2, DVec3};
use serde::{Deserialize, Serialize};

use crate::VoxelGrid;

/// A robot's outline: a simple polygon around the robot's origin, in its
/// own frame (x forward, y left; metres), its vertices in order.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Footprint {
    /// The vertices, in order (either way round).
    pub points_m: Vec<[f64; 2]>,
}

impl Footprint {
    /// A `length` x `width` rectangle with the robot's origin `behind_m`
    /// from its back (a car's or a diff-drive's rear axle).
    #[must_use]
    pub fn rectangle(length_m: f64, width_m: f64, behind_m: f64) -> Self {
        let (b, f, w) = (-behind_m, length_m - behind_m, width_m * 0.5);
        Self {
            points_m: vec![[f, w], [b, w], [b, -w], [f, -w]],
        }
    }

    /// Parses Nav2's `footprint` parameter, `[[x, y], [x, y], ...]`;
    /// `None` with fewer than three points or anything unreadable.
    #[must_use]
    pub fn parse(text: &str) -> Option<Self> {
        let points_m: Vec<[f64; 2]> = serde_json::from_str(text.trim()).ok()?;
        (points_m.len() >= 3 && points_m.iter().flatten().all(|v| v.is_finite()))
            .then_some(Self { points_m })
    }

    fn edges(&self) -> impl Iterator<Item = (DVec2, DVec2)> + '_ {
        let p = |k: usize| DVec2::from(self.points_m[k % self.points_m.len()]);
        (0..self.points_m.len()).map(move |k| (p(k), p(k + 1)))
    }

    /// The radius of the largest circle about the origin inside the
    /// outline (0 when the origin is outside it).
    #[must_use]
    pub fn inscribed_m(&self) -> f64 {
        if !self.contains(DVec2::ZERO) {
            return 0.0;
        }
        self.edges()
            .map(|(a, b)| segment_distance(DVec2::ZERO, a, b))
            .fold(f64::INFINITY, f64::min)
    }

    /// The radius of the smallest circle about the origin around it.
    #[must_use]
    pub fn circumscribed_m(&self) -> f64 {
        self.points_m
            .iter()
            .map(|p| DVec2::from(*p).length())
            .fold(0.0, f64::max)
    }

    /// Whether `p` (robot frame) is inside the outline (even-odd rule).
    fn contains(&self, p: DVec2) -> bool {
        let mut inside = false;
        for (a, b) in self.edges() {
            if (a.y > p.y) != (b.y > p.y) {
                let x = a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x);
                if p.x < x {
                    inside = !inside;
                }
            }
        }
        inside
    }

    /// Whether the outline, grown by `pad_m`, at `at` facing `heading`
    /// (radians from +x) covers an occupied cell's centre of `map` in the
    /// layer of `at`. With `pad_m` half a cell's diagonal it covers every
    /// cell any part of whose box it covers.
    #[must_use]
    pub fn hits(&self, map: &VoxelGrid, at: DVec3, heading: f64, pad_m: f64) -> bool {
        // Looking a cell further, so that nothing within reach is not a hit.
        self.gap_m(map, at, heading, pad_m + map.resolution_m()) <= pad_m
    }

    /// Whether the outline, grown by `pad_m`, at `at` facing `heading`
    /// covers the point `p` (in the plane: heights are ignored).
    #[must_use]
    pub fn covers(&self, at: DVec3, heading: f64, p: DVec3, pad_m: f64) -> bool {
        let (s, c) = heading.sin_cos();
        let d = (p - at).truncate();
        let q = DVec2::new(c * d.x + s * d.y, -s * d.x + c * d.y);
        self.contains(q)
            || self
                .edges()
                .any(|(a, b)| segment_distance(q, a, b) <= pad_m)
    }

    /// How far (m) the outline at `at` facing `heading` is from the nearest
    /// occupied cell's centre of `map` in the layer of `at`: 0 with one
    /// inside it (or `at` off the map), at most `max_m` (none nearer).
    #[must_use]
    pub fn gap_m(&self, map: &VoxelGrid, at: DVec3, heading: f64, max_m: f64) -> f64 {
        let Some(layer) = map.cell_of(at).map(|c| c[2]) else {
            return 0.0;
        };
        let (s, c) = heading.sin_cos();
        let to_robot = |p: DVec3| {
            let d = (p - at).truncate();
            DVec2::new(c * d.x + s * d.y, -s * d.x + c * d.y)
        };
        let reach = self.circumscribed_m() + max_m;
        let res = map.resolution_m();
        let origin = map.origin_m();
        let dims = map.dims();
        let index =
            |v: f64, o: f64, n: usize| ((v - o) / res).floor().clamp(0.0, n as f64 - 1.0) as usize;
        let (i0, i1) = (
            index(at.x - reach, origin.x, dims[0]),
            index(at.x + reach, origin.x, dims[0]),
        );
        let (j0, j1) = (
            index(at.y - reach, origin.y, dims[1]),
            index(at.y + reach, origin.y, dims[1]),
        );
        let mut gap = max_m;
        for i in i0..=i1 {
            for j in j0..=j1 {
                let cell = [i, j, layer];
                if !map.is_occupied_cell(cell) {
                    continue;
                }
                let p = to_robot(map.cell_center(cell));
                if self.contains(p) {
                    return 0.0;
                }
                for (a, b) in self.edges() {
                    gap = gap.min(segment_distance(p, a, b));
                }
            }
        }
        gap
    }
}

/// Distance from `p` to the segment `a`-`b`.
fn segment_distance(p: DVec2, a: DVec2, b: DVec2) -> f64 {
    let ab = b - a;
    let t = if ab.length_squared() > 0.0 {
        ((p - a).dot(ab) / ab.length_squared()).clamp(0.0, 1.0)
    } else {
        0.0
    };
    p.distance(a + ab * t)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn radii_of_a_rectangle() {
        // 0.6 x 0.3 m, origin 0.1 m from the back.
        let f = Footprint::rectangle(0.6, 0.3, 0.1);
        assert!((f.inscribed_m() - 0.1).abs() < 1e-12);
        assert!((f.circumscribed_m() - 0.5f64.hypot(0.15)).abs() < 1e-12);
        let parsed = Footprint::parse("[[0.5, 0.15], [-0.1, 0.15], [-0.1, -0.15], [0.5, -0.15]]");
        assert_eq!(parsed, Some(f));
        assert_eq!(Footprint::parse("[[0, 0], [1, 1]]"), None);
    }

    #[test]
    fn a_long_robot_hits_a_wall_ahead_but_not_alongside() {
        // A wall along x = 1.0-1.1 (cells 0.1 m); a 1.0 x 0.3 m robot at
        // x = 0.55 reaches x = 1.05 facing +x, but only 0.7 facing +y.
        let mut map = VoxelGrid::new(DVec3::ZERO, 0.1, [20, 20, 1]).unwrap();
        map.fill_box(DVec3::new(1.0, 0.0, 0.0), DVec3::new(1.1, 2.0, 0.1));
        let f = Footprint::rectangle(1.0, 0.3, 0.5);
        let at = DVec3::new(0.55, 1.0, 0.05);
        let pad = 0.1 * 2f64.sqrt() * 0.5;
        assert!(f.hits(&map, at, 0.0, pad));
        assert!(!f.hits(&map, at, std::f64::consts::FRAC_PI_2, pad));
        // Facing +y its side is 0.15 m from x = 0.7, the wall's centres at
        // 1.05: 0.35 m off.
        let gap = f.gap_m(&map, at, std::f64::consts::FRAC_PI_2, 1.0);
        assert!((gap - 0.35).abs() < 1e-9, "{gap}");
        assert!(f.gap_m(&map, at, std::f64::consts::FRAC_PI_2, 0.2) == 0.2);
        assert!(f.gap_m(&map, at, 0.0, 1.0) == 0.0);
        assert!(f.covers(at, 0.0, DVec3::new(1.0, 1.1, 0.0), 0.0));
        assert!(!f.covers(at, 0.0, DVec3::new(1.1, 1.1, 0.0), 0.0));
        assert!(f.covers(at, 0.0, DVec3::new(1.1, 1.1, 0.0), 0.06));
    }
}
