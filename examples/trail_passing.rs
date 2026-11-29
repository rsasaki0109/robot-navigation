//! Passing a hiker on a knife-edge ridge: terrain, time and forecasts
//! together, which neither a 2D costmap nor a terrain planner without time
//! can express.
//!
//! An S-shaped ridge trail 1.5 m wide with 42 degree drops on both sides (too
//! steep for the quadruped to climb, descend or traverse) widens to 12 m only
//! at a saddle at x = 100-120 m. A hiker walks down the trail towards the
//! robot. The robot plans once with `TerrainSpaceTimeAstar` on three
//! forecasts of the hiker, then each plan is executed against the hiker's
//! real walk:
//!
//! - `none`: the hiker is ignored;
//! - `constant velocity`: the hiker keeps its current heading, which leaves
//!   the curving ridge into thin air;
//! - `trail`: `RouteForecaster`, the hiker keeps to the trail.
//!
//! ```bash
//! cargo run --release --example trail_passing
//! ```

use std::sync::Arc;

use glam::{DVec2, DVec3};
use robot_foresight::{
    AgentTrack, Certifier, ConstantVelocityForecaster, ForecastSet, Forecaster, TimedState,
};
use robot_navigation::{
    HeightField, RouteForecaster, TerrainSpaceTimeAstar, TerrainVehicle, TimedTerrainCertifier,
    TimedTerrainPath, TimedTerrainProblem,
};

const ROBOT_RADIUS_M: f64 = 0.35;
const HIKER_RADIUS_M: f64 = 0.35;
const HIKER_SPEED_MPS: f64 = 0.9;

fn centre_y(x: f64) -> f64 {
    60.0 + 25.0 * (std::f64::consts::TAU * x / 300.0).sin()
}

fn smoothstep(e0: f64, e1: f64, x: f64) -> f64 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Half-width of the flat crest: 0.75 m, 6 m at the saddle.
fn half_width(x: f64) -> f64 {
    0.75 + 5.25 * (smoothstep(95.0, 100.0, x) - smoothstep(120.0, 125.0, x))
}

fn ridge() -> HeightField {
    HeightField::from_fn(DVec2::ZERO, 0.5, 601, 241, |p| {
        let off = (p.y - centre_y(p.x)).abs() - half_width(p.x);
        100.0 + 0.04 * p.x - 0.9 * off.max(0.0)
    })
    .expect("ridge")
}

/// The trail along the crest, from x = 300 down to x = 0.
fn trail(field: &HeightField) -> Vec<DVec3> {
    (0..=300)
        .rev()
        .map(|x| {
            let p = DVec2::new(f64::from(x), centre_y(f64::from(x)));
            p.extend(field.height_at(p).unwrap_or(0.0))
        })
        .collect()
}

/// Where the hiker really is at `t` (walking the trail from x = 296 at t = -2 s).
fn hiker(trail: &[DVec3], t: f64) -> DVec3 {
    let mut left = HIKER_SPEED_MPS * (t + 2.0) + trail[0].distance(trail[4]);
    for w in trail.windows(2) {
        let len = w[0].distance(w[1]);
        if left <= len {
            return w[0].lerp(w[1], left / len);
        }
        left -= len;
    }
    *trail.last().expect("trail")
}

fn main() {
    for (name, result) in run() {
        match result {
            Ok((path, clearance)) => println!(
                "{name:18} arrives {:>6.1} s, waits {:>5.1} s{}, closest approach to the real hiker {:>5.2} m -> {}",
                path.end_t_s(),
                path.wait_s(),
                wait_place(&path).map_or(String::new(), |x| format!(" at x = {x:.0} m")),
                clearance,
                if clearance > 0.0 { "passes" } else { "COLLISION" }
            ),
            Err(e) => println!("{name:18} no plan: {e}"),
        }
    }
}

fn wait_place(path: &TimedTerrainPath) -> Option<f64> {
    path.points
        .windows(2)
        .zip(path.times_s.windows(2))
        .filter(|(p, t)| p[0].distance(p[1]) < 1e-9 && t[1] - t[0] > 0.0)
        .map(|(p, _)| p[0].x)
        .next()
}

type Outcome = Result<(TimedTerrainPath, f64), String>;

fn run() -> Vec<(&'static str, Outcome)> {
    let field = Arc::new(ridge());
    let route = trail(&field);
    let track = AgentTrack {
        agent_id: 1,
        radius_m: HIKER_RADIUS_M,
        history: (0..=4)
            .map(|k| {
                let t = -2.0 + 0.5 * f64::from(k);
                TimedState {
                    t_s: t,
                    position_m: hiker(&route, t),
                    velocity_mps: DVec3::ZERO,
                }
            })
            .collect(),
    };
    let cv = ConstantVelocityForecaster {
        dt_s: 0.5,
        sigma0_m: 0.05,
        sigma_growth_mps: 0.05,
    };
    // On a trail the uncertainty is mostly in timing along it; keep the
    // isotropic spread small so a robot standing aside at the saddle is safe.
    let along = RouteForecaster {
        sigma_growth_mps: 0.01,
        ..RouteForecaster::new(vec![route.clone()])
    };
    let forecasts: [(&str, ForecastSet); 3] = [
        ("none", ForecastSet::empty(0.0)),
        (
            "constant velocity",
            cv.forecast(std::slice::from_ref(&track), 0.0, 600.0)
                .expect("cv"),
        ),
        (
            "trail",
            along
                .forecast(std::slice::from_ref(&track), 0.0, 600.0)
                .expect("trail"),
        ),
    ];
    forecasts
        .into_iter()
        .map(|(name, forecast)| {
            let problem = TimedTerrainProblem {
                field: field.clone(),
                forecast: Arc::new(forecast),
                start_m: DVec2::new(10.0, centre_y(10.0)),
                start_t_s: 0.0,
                goal_m: DVec2::new(290.0, centre_y(290.0)),
                vehicle: TerrainVehicle::legged(),
                robot_radius_m: ROBOT_RADIUS_M,
                risk_threshold: 0.05,
                max_duration_s: 800.0,
            };
            let outcome = TerrainSpaceTimeAstar::default()
                .plan(&problem)
                .map_err(|e| e.to_string())
                .map(|path| {
                    assert!(TimedTerrainCertifier::default()
                        .certify(&problem, &path)
                        .is_certified());
                    let n = (path.end_t_s() / 0.1).ceil() as usize;
                    let clearance = (0..=n)
                        .map(|k| {
                            let t = (k as f64 * 0.1).min(path.end_t_s());
                            let robot = path.position_at(t).expect("path");
                            robot.distance(hiker(&route, t)) - ROBOT_RADIUS_M - HIKER_RADIUS_M
                        })
                        .fold(f64::INFINITY, f64::min);
                    (path, clearance)
                });
            (name, outcome)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_the_trail_forecast_passes_the_hiker() {
        let out = run();
        let clearance = |i: usize| out[i].1.as_ref().map(|r| r.1).unwrap_or(f64::NEG_INFINITY);
        assert!(clearance(0) <= 0.0, "ignoring the hiker should collide");
        assert!(clearance(1) <= 0.0, "constant velocity should collide");
        assert!(clearance(2) > 0.0, "the trail forecast should pass");
        // It passes by waiting at the saddle, the only place two fit.
        let path = &out[2].1.as_ref().unwrap().0;
        assert!(path.wait_s() > 10.0, "{}", path.wait_s());
        let x = wait_place(path).expect("waits somewhere");
        assert!((95.0..=125.0).contains(&x), "waits at x = {x}");
    }
}
