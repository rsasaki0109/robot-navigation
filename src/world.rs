//! A world model in three layers, by how long things stay put.
//!
//! A costmap navigator keeps two kinds of obstacle: the static map, believed
//! forever, and what its sensors see now. Furniture, carts and doors are
//! neither: they stay where they were put, for hours or days, and then they
//! are somewhere else. [`WorldModel`] keeps them apart:
//!
//! - **Static** ([`Permanence::Static`]): walls, floors, stairs, fixtures. A
//!   [`VoxelGrid`] that is never doubted.
//! - **Quasi-static** ([`Permanence::QuasiStatic`]): [`QuasiStaticObject`]s,
//!   each a box with when it was last seen and whether it was there. Belief
//!   that it is still there decays from that observation towards a prior,
//!   with a half-life, so a chair seen three days ago is a maybe, not a wall.
//! - **Dynamic** ([`Permanence::Dynamic`]): people and robots, as a
//!   [`ForecastSet`] for the space-time planners.
//!
//! [`WorldModel::occupancy`] builds the map a planner sees under an
//! assumption about each quasi-static object, [`WorldModel::observe`]
//! updates the objects a sensor at a pose can see, and [`look_or_detour`]
//! decides whether an object that may have moved is worth going to look at.

use glam::DVec3;
use robot_foresight::ForecastSet;
use serde::{Deserialize, Serialize};

use crate::VoxelGrid;

/// How long an obstacle stays where it is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Permanence {
    /// Part of the building: never moves.
    Static,
    /// Stays where it is put, until someone moves it (furniture, boxes).
    QuasiStatic,
    /// Moves on its own (people, robots, vehicles).
    Dynamic,
}

impl Permanence {
    /// A default for an object category, as annotated in scans such as
    /// HM3D's: people and robots are dynamic; movable furniture, boxes and
    /// the like are quasi-static; anything else is static.
    #[must_use]
    pub fn of_category(category: &str) -> Self {
        const DYNAMIC: &[&str] = &["person", "people", "robot", "pet", "dog", "cat"];
        const QUASI_STATIC: &[&str] = &[
            "chair",
            "stool",
            "armchair",
            "table",
            "coffee table",
            "side table",
            "desk",
            "box",
            "boxes",
            "bin",
            "basket",
            "bag",
            "cart",
            "toy",
            "container",
            "ottoman",
            "bench",
            "couch",
            "sofa",
            "suitcase",
            "plant",
            "flower pot",
        ];
        let c = category.trim().to_ascii_lowercase();
        if DYNAMIC.contains(&c.as_str()) {
            Self::Dynamic
        } else if QUASI_STATIC.contains(&c.as_str()) {
            Self::QuasiStatic
        } else {
            Self::Static
        }
    }
}

/// How much one sighting is trusted: a sensor that saw an object (or saw
/// the space empty) is right this often.
pub const SIGHTING_TRUST: f64 = 0.98;

/// An object that stays where it is put until it is moved: a box where it
/// was last seen, and what is believed about it since.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct QuasiStaticObject {
    /// Identifier (e.g. the scan's object id).
    pub id: u64,
    /// Category, e.g. "stool".
    pub label: String,
    /// Box corner, minimum (m).
    pub min_m: DVec3,
    /// Box corner, maximum (m).
    pub max_m: DVec3,
    /// When it was last looked at (s).
    pub seen_s: f64,
    /// Whether it was in the box then.
    pub seen_present: bool,
    /// Probability it is in the box when nothing recent is known.
    pub prior_present: f64,
    /// Time for belief to move halfway from the last sighting to the prior (s).
    pub half_life_s: f64,
}

impl QuasiStaticObject {
    /// Probability that the object is in its box at time `t_s`.
    #[must_use]
    pub fn presence(&self, t_s: f64) -> f64 {
        let seen = if self.seen_present {
            SIGHTING_TRUST
        } else {
            1.0 - SIGHTING_TRUST
        };
        let age = (t_s - self.seen_s).max(0.0);
        let keep = 0.5f64.powf(age / self.half_life_s.max(1e-9));
        self.prior_present + (seen - self.prior_present) * keep
    }

    /// Records a sighting at `t_s`: in the box or not.
    pub fn observe(&mut self, present: bool, t_s: f64) {
        self.seen_s = t_s;
        self.seen_present = present;
    }

    /// Centre of the box (m).
    #[must_use]
    pub fn centre_m(&self) -> DVec3 {
        0.5 * (self.min_m + self.max_m)
    }
}

/// Static map, quasi-static objects and dynamic agents.
#[derive(Clone, Debug)]
pub struct WorldModel {
    /// The building: never doubted.
    pub static_map: VoxelGrid,
    /// Furniture and the like, each with its own belief.
    pub objects: Vec<QuasiStaticObject>,
    /// People and robots, forecast.
    pub agents: ForecastSet,
}

impl WorldModel {
    /// The static map plus the box of every object `present` says to
    /// assume there, e.g. `|o| o.presence(t) > 0.5`, or `|_| true` for a
    /// map that believes every object is where it was last seen.
    #[must_use]
    pub fn occupancy(&self, present: impl Fn(&QuasiStaticObject) -> bool) -> VoxelGrid {
        let mut map = self.static_map.clone();
        for o in self.objects.iter().filter(|o| present(o)) {
            map.fill_box(o.min_m, o.max_m);
        }
        map
    }

    /// Whether `target` is within `range_m` of `eye` with nothing static
    /// in between.
    #[must_use]
    pub fn line_of_sight(&self, eye: DVec3, target: DVec3, range_m: f64) -> bool {
        let d = eye.distance(target);
        if d > range_m {
            return false;
        }
        let step = 0.5 * self.static_map.resolution_m();
        let n = (d / step).ceil() as usize;
        (1..n).all(|k| {
            let p = eye.lerp(target, k as f64 / n as f64);
            self.static_map
                .cell_of(p)
                .is_none_or(|c| !self.static_map.is_occupied_cell(c))
        })
    }

    /// Looks from `eye` at time `t_s`: every object whose box centre or a
    /// corner at its centre's height is in sight within `range_m` is
    /// updated with `truth(object)`, whether it is really in its box.
    /// Returns the ids of the objects seen.
    pub fn observe(
        &mut self,
        eye: DVec3,
        range_m: f64,
        t_s: f64,
        truth: impl Fn(&QuasiStaticObject) -> bool,
    ) -> Vec<u64> {
        let mut seen = Vec::new();
        for i in 0..self.objects.len() {
            let o = &self.objects[i];
            let c = o.centre_m();
            let probes = [
                c,
                DVec3::new(o.min_m.x, o.min_m.y, c.z),
                DVec3::new(o.min_m.x, o.max_m.y, c.z),
                DVec3::new(o.max_m.x, o.min_m.y, c.z),
                DVec3::new(o.max_m.x, o.max_m.y, c.z),
            ];
            if probes.iter().any(|p| self.line_of_sight(eye, *p, range_m)) {
                let present = truth(o);
                self.objects[i].observe(present, t_s);
                seen.push(self.objects[i].id);
            }
        }
        seen
    }
}

/// The choice [`look_or_detour`] makes, with the expected times behind it.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct LookOrDetour {
    /// Go to where the object can be seen, rather than round it now.
    pub look: bool,
    /// Expected time to the goal if it goes to look (s).
    pub look_s: f64,
    /// Time to the goal going round now (s).
    pub detour_s: f64,
}

/// Whether to go and look at an object that may have moved, or to go
/// round it now.
///
/// Going to look takes `to_view_s` to the first place the object can be
/// seen from. If it has gone (probability `1 - presence`) the rest of that
/// way takes `on_if_clear_s`; if it is there, going round from the view
/// point takes `round_from_view_s`. Going round now takes `round_now_s`.
/// Looks when its expected time is shorter. A static map that believes the
/// object for ever always goes round.
#[must_use]
pub fn look_or_detour(
    presence: f64,
    to_view_s: f64,
    on_if_clear_s: f64,
    round_from_view_s: f64,
    round_now_s: f64,
) -> LookOrDetour {
    let p = presence.clamp(0.0, 1.0);
    let look_s = to_view_s + p * round_from_view_s + (1.0 - p) * on_if_clear_s;
    LookOrDetour {
        look: look_s < round_now_s,
        look_s,
        detour_s: round_now_s,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    fn stool(seen_s: f64) -> QuasiStaticObject {
        QuasiStaticObject {
            id: 7,
            label: "stool".into(),
            min_m: DVec3::new(1.0, 1.0, 0.0),
            max_m: DVec3::new(1.4, 1.4, 0.8),
            seen_s,
            seen_present: true,
            prior_present: 0.5,
            half_life_s: 86_400.0,
        }
    }

    #[test]
    fn categories_sort_into_three_layers() {
        assert_eq!(Permanence::of_category("wall"), Permanence::Static);
        assert_eq!(Permanence::of_category("stairs"), Permanence::Static);
        assert_eq!(Permanence::of_category("Stool"), Permanence::QuasiStatic);
        assert_eq!(Permanence::of_category("person"), Permanence::Dynamic);
    }

    #[test]
    fn belief_decays_from_a_sighting_to_the_prior() {
        let mut o = stool(0.0);
        assert_relative_eq!(o.presence(0.0), SIGHTING_TRUST);
        // One half-life: halfway to the prior.
        assert_relative_eq!(o.presence(86_400.0), 0.5 + 0.5 * (SIGHTING_TRUST - 0.5));
        assert!(o.presence(10.0 * 86_400.0) < 0.51);
        o.observe(false, 20.0);
        assert!(o.presence(20.0) < 0.05);
    }

    fn room() -> WorldModel {
        // 4 m x 4 m x 1 m, a wall across x = 2 m with no gap.
        let mut map = VoxelGrid::new(DVec3::ZERO, 0.1, [40, 40, 10]).unwrap();
        map.fill_box(DVec3::new(2.0, 0.0, 0.0), DVec3::new(2.1, 4.0, 1.0));
        WorldModel {
            static_map: map,
            objects: vec![stool(0.0)],
            agents: ForecastSet::empty(0.0),
        }
    }

    #[test]
    fn occupancy_adds_the_objects_assumed_present() {
        let w = room();
        let c = w.static_map.cell_of(DVec3::new(1.2, 1.2, 0.05)).unwrap();
        assert!(!w.occupancy(|_| false).is_occupied_cell(c));
        assert!(w.occupancy(|_| true).is_occupied_cell(c));
        assert!(!w.occupancy(|o| o.presence(1e7) > 0.6).is_occupied_cell(c));
    }

    #[test]
    fn walls_hide_objects_and_range_limits_sight() {
        let mut w = room();
        // Behind the wall: not seen, belief unchanged.
        assert!(w
            .observe(DVec3::new(3.0, 1.2, 0.3), 5.0, 100.0, |_| false)
            .is_empty());
        assert_relative_eq!(w.objects[0].seen_s, 0.0);
        // Too far.
        assert!(w
            .observe(DVec3::new(1.2, 3.9, 0.3), 1.0, 100.0, |_| false)
            .is_empty());
        // In sight: seen gone.
        assert_eq!(
            w.observe(DVec3::new(0.3, 3.0, 0.3), 3.0, 100.0, |_| false),
            vec![7]
        );
        assert!(w.objects[0].presence(100.0) < 0.05);
    }

    #[test]
    fn looks_when_a_stale_object_guards_a_long_detour() {
        // Stale (p = 0.5): 2 s to look, 5 s on, 20 s round from there,
        // 15 s round now. Expected 2 + 10 + 2.5 = 14.5 < 15.
        let d = look_or_detour(0.5, 2.0, 5.0, 20.0, 15.0);
        assert!(d.look);
        assert_relative_eq!(d.look_s, 14.5);
        // Just seen there: go round.
        assert!(!look_or_detour(0.98, 2.0, 5.0, 20.0, 15.0).look);
        // A short detour is never worth a look.
        assert!(!look_or_detour(0.5, 2.0, 5.0, 20.0, 6.0).look);
    }
}
