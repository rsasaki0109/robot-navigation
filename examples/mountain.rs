//! Mountain navigation that a 2D costmap cannot do: Mt. Fuji from the
//! Fujinomiya 5th station (2,380 m) to the summit (3,776 m).
//!
//! The same start and goal, planned five ways on GSI's 10 m DEM:
//!
//! 1. `costmap`: shortest on the map, slopes ignored (what a 2D costmap
//!    planner does), then measured on the real ground;
//! 2. `legged / time`: a quadruped minimising walking time on slopes;
//! 3. `legged / energy`: the same robot minimising mechanical energy;
//! 4. `rover / energy`: a wheeled rover with tighter slope limits;
//! 5. `drone`: terrain-following flight 30-300 m above the ground.
//!
//! ```bash
//! python3 scripts/fetch_gsi_dem.py                 # data/fuji_dem.txt
//! cargo run --release --example mountain -- data/fuji_dem.txt fuji.png
//! cargo run --example mountain                     # synthetic massif, no data
//! cargo run --example mountain -- "" out.png         # synthetic, chosen output
//! ```
//!
//! Elevation data: 出典：国土地理院 標高タイル (DEM10B).

use std::sync::Arc;

use glam::{DVec2, DVec3};
use robot_foresight::ForecastSet;
use robot_navigation::{
    airspace_from_heightfield, check_trajectory, terrain_profile, HeightField, KinematicLimits,
    NavProblem, SpaceTimeAstar, TerrainAstar, TerrainObjective, TerrainProblem, TerrainVehicle,
    Trajectory3,
};

/// Web Mercator geo-reference of a GSI mosaic (`# mosaic zoom .. x0 .. y0 .. tiles ..`).
struct Geo {
    zoom: i32,
    x0: f64,
    y0: f64,
    rows: f64,
    res_m: f64,
}

impl Geo {
    fn parse(text: &str, field: &HeightField) -> Option<Self> {
        let line = text.lines().find(|l| l.starts_with("# mosaic"))?;
        let v: Vec<&str> = line.split_whitespace().collect();
        let num = |k: &str| {
            v.iter()
                .position(|w| *w == k)
                .and_then(|i| v.get(i + 1)?.parse::<f64>().ok())
        };
        Some(Self {
            zoom: num("zoom")? as i32,
            x0: num("x0")?,
            y0: num("y0")?,
            rows: field.dims().1 as f64,
            res_m: field.resolution_m(),
        })
    }

    fn to_map(&self, lat_deg: f64, lon_deg: f64) -> DVec2 {
        let n = 2f64.powi(self.zoom) * 256.0;
        let px = (lon_deg + 180.0) / 360.0 * n;
        let py = (1.0 - lat_deg.to_radians().tan().asinh() / std::f64::consts::PI) / 2.0 * n;
        DVec2::new(
            (px - self.x0 * 256.0) * self.res_m,
            (self.y0 * 256.0 + self.rows - py) * self.res_m,
        )
    }
}

struct Run {
    name: &'static str,
    colour: [u8; 3],
    points: Vec<DVec3>,
}

fn ground_runs(field: &Arc<HeightField>, start: DVec2, goal: DVec2) -> Vec<Run> {
    let legged = TerrainVehicle::legged();
    let rover = TerrainVehicle::wheeled();
    let cases: [(&str, [u8; 3], TerrainVehicle, TerrainObjective, bool); 4] = [
        (
            "costmap",
            [230, 40, 40],
            legged,
            TerrainObjective::HorizontalDistance,
            false,
        ),
        (
            "legged / time",
            [40, 110, 240],
            legged,
            TerrainObjective::WalkingTime,
            true,
        ),
        (
            "legged / energy",
            [30, 180, 90],
            legged,
            TerrainObjective::Energy,
            true,
        ),
        (
            "rover / energy",
            [240, 160, 20],
            rover,
            TerrainObjective::Energy,
            true,
        ),
    ];
    println!(
        "{:16} {:>9} {:>9} {:>8} {:>8} {:>8} {:>8} {:>9} {:>8}  within legged limits",
        "plan",
        "map km",
        "ground km",
        "climb m",
        "max up",
        "max down",
        "max roll",
        "energy kJ",
        "time h",
    );
    let mut runs = Vec::new();
    for (name, colour, vehicle, objective, enforce) in cases {
        let problem = TerrainProblem {
            field: field.clone(),
            start_m: start,
            goal_m: goal,
            vehicle,
            objective,
            enforce_limits: enforce,
        };
        match TerrainAstar::default().plan(&problem) {
            Ok(path) => {
                let p = terrain_profile(field, &vehicle, &path);
                println!(
                    "{name:16} {:>9.2} {:>9.2} {:>8.0} {:>7.1}° {:>7.1}° {:>7.1}° {:>9.0} {:>8.2}  {}",
                    p.horizontal_m / 1e3,
                    p.surface_m / 1e3,
                    p.ascent_m,
                    p.max_climb_rad.to_degrees(),
                    p.max_descent_rad.to_degrees(),
                    p.max_roll_rad.to_degrees(),
                    p.energy_j / 1e3,
                    p.time_s / 3600.0,
                    if terrain_profile(field, &legged, &path).within(&legged) { "yes" } else { "NO: would slip or tip over" }
                );
                runs.push(Run {
                    name,
                    colour,
                    points: path.points,
                });
            }
            Err(e) => println!("{name:16} no plan: {e}"),
        }
    }
    runs
}

fn drone_run(field: &HeightField, start: DVec2, goal: DVec2) -> Option<Run> {
    let air = airspace_from_heightfield(field, 50.0, 50.0, 30.0, 300.0).ok()?;
    let lift = |p: DVec2| p.extend(field.height_at(p).unwrap_or(0.0) + 150.0);
    let problem = NavProblem {
        map: Arc::new(air),
        forecast: Arc::new(ForecastSet::empty(0.0)),
        start_m: lift(start),
        start_t_s: 0.0,
        goal_m: lift(goal),
        goal_tolerance_m: 40.0,
        robot_radius_m: 1.0,
        limits: KinematicLimits {
            max_speed_mps: 12.0,
            max_vertical_speed_mps: 4.0,
        },
        risk_threshold: 0.05,
    };
    let planner = SpaceTimeAstar {
        wait_s: 10.0,
        time_bucket_s: 10.0,
        max_duration_s: 4000.0,
        risk_weight: 0.0,
        heuristic_weight: 1.5,
        max_expansions: 3_000_000,
        fallback_risk_weight_s: 0.0,
        response_s: 0.0,
        body_limits: None,
        max_search_s: 0.0,
        partial_on_budget: false,
        clearance_m: 0.0,
        clearance_weight: 1.0,
        give_way_m: 0.0,
        fallback_max_risk: 1.0,
        step_aside: None,
    };
    match planner.plan(&problem) {
        Ok(traj) => {
            let agl: Vec<f64> = traj
                .sample(1.0)
                .iter()
                .map(|w| w.position_m.z - field.height_at(w.position_m.truncate()).unwrap_or(0.0))
                .collect();
            let ok = match check_trajectory(&problem, &traj, 0.5, 0.0).violation {
                None => "yes".to_owned(),
                Some((reason, t)) => format!("NO ({reason} at {t:.0} s)"),
            };
            println!(
                "{:16} {:>9.2} {:>9} {:>8} {:>8} {:>8} {:>8} {:>9} {:>8.2}  AGL {:.0}-{:.0} m, certified: {ok}",
                "drone",
                traj.length_m() / 1e3,
                "-",
                "-",
                "-",
                "-",
                "-",
                "-",
                traj.duration_s() / 3600.0,
                agl.iter().copied().fold(f64::INFINITY, f64::min),
                agl.iter().copied().fold(f64::NEG_INFINITY, f64::max)
            );
            Some(Run {
                name: "drone",
                colour: [200, 60, 220],
                points: points_of(&traj),
            })
        }
        Err(e) => {
            println!("{:16} no plan: {e}", "drone");
            None
        }
    }
}

fn points_of(t: &Trajectory3) -> Vec<DVec3> {
    t.waypoints.iter().map(|w| w.position_m).collect()
}

/// Colour relief with hillshade around the routes (600 m margin, about 900
/// px wide), routes on top, written as PNG.
fn render(field: &HeightField, runs: &[Run], start: DVec2, goal: DVec2, path: &str) {
    let pts = runs
        .iter()
        .flat_map(|r| r.points.iter().map(|p| p.truncate()))
        .chain([start, goal]);
    let (mut lo_xy, mut hi_xy) = (DVec2::splat(f64::INFINITY), DVec2::splat(f64::NEG_INFINITY));
    for p in pts {
        lo_xy = lo_xy.min(p);
        hi_xy = hi_xy.max(p);
    }
    let (nx, ny) = field.dims();
    let field_hi =
        field.origin_m() + DVec2::new((nx - 1) as f64, (ny - 1) as f64) * field.resolution_m();
    lo_xy = (lo_xy - DVec2::splat(600.0)).max(field.origin_m());
    hi_xy = (hi_xy + DVec2::splat(600.0)).min(field_hi);
    let span = hi_xy - lo_xy;
    let px_m = span.x.max(span.y) / 900.0;
    let (w, h) = ((span.x / px_m) as usize, (span.y / px_m) as usize);
    let (zlo, zhi) = field.height_range_m();
    let light = DVec3::new(-1.0, 1.0, 1.4).normalize();
    let mut img = vec![0u8; w * h * 3];
    let to_px = |p: DVec2| ((p.x - lo_xy.x) / px_m, (hi_xy.y - p.y) / px_m);
    for row in 0..h {
        for col in 0..w {
            let p = DVec2::new(
                lo_xy.x + (col as f64 + 0.5) * px_m,
                hi_xy.y - (row as f64 + 0.5) * px_m,
            );
            let (Some(z), Some(g)) = (field.height_at(p), field.gradient_at(p)) else {
                continue;
            };
            let shade = DVec3::new(-g.x, -g.y, 1.0)
                .normalize()
                .dot(light)
                .clamp(0.0, 1.0);
            let t = (z - zlo) / (zhi - zlo);
            // green -> ochre -> white, continuous at t = 0.5
            let base = if t < 0.5 {
                [80.0 + 200.0 * t, 140.0 + 40.0 * t, 70.0]
            } else {
                let u = (t - 0.5) * 2.0;
                [180.0 + 75.0 * u, 160.0 + 95.0 * u, 70.0 + 185.0 * u]
            };
            for c in 0..3 {
                img[(row * w + col) * 3 + c] = (base[c] * (0.35 + 0.65 * shade)).min(255.0) as u8;
            }
        }
    }
    let mut dot = |p: DVec2, colour: [u8; 3], r: i64| {
        let (x0, y0) = to_px(p);
        for dy in -r..=r {
            for dx in -r..=r {
                let (x, y) = (x0.round() as i64 + dx, y0.round() as i64 + dy);
                if x >= 0
                    && y >= 0
                    && (x as usize) < w
                    && (y as usize) < h
                    && dx * dx + dy * dy <= r * r
                {
                    img[(y as usize * w + x as usize) * 3..][..3].copy_from_slice(&colour);
                }
            }
        }
    };
    for run in runs {
        for seg in run.points.windows(2) {
            let n = (seg[0].truncate().distance(seg[1].truncate()) / (0.5 * px_m))
                .ceil()
                .max(1.0) as usize;
            for k in 0..=n {
                dot(
                    seg[0]
                        .truncate()
                        .lerp(seg[1].truncate(), k as f64 / n as f64),
                    run.colour,
                    2,
                );
            }
        }
    }
    dot(start, [255, 255, 255], 7);
    dot(goal, [20, 20, 20], 7);
    let file = std::fs::File::create(path).expect("png file");
    let mut enc = png::Encoder::new(std::io::BufWriter::new(file), w as u32, h as u32);
    enc.set_color(png::ColorType::Rgb);
    enc.write_header()
        .and_then(|mut wr| wr.write_image_data(&img))
        .expect("png");
    let legend: Vec<String> = runs
        .iter()
        .map(|r| format!("{} {:?}", r.name, r.colour))
        .collect();
    println!(
        "wrote {path}: {w} x {h} px at {px_m:.1} m/px, north up; start white, goal black; {}",
        legend.join(", ")
    );
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let out = args.get(2).map_or("mountain.png", String::as_str);
    let (field, start, goal) = match args.get(1).filter(|s| !s.is_empty()) {
        Some(dem) => {
            let text =
                std::fs::read_to_string(dem).expect("DEM file (run scripts/fetch_gsi_dem.py)");
            let field = HeightField::from_text(&text).expect("DEM");
            let geo = Geo::parse(&text, &field).expect("GSI mosaic header");
            // Fujinomiya 5th station and Kengamine, the summit.
            (
                field,
                geo.to_map(35.3354, 138.7333),
                geo.to_map(35.3606, 138.7274),
            )
        }
        None => {
            let field = HeightField::fractal_mountain(7, 129, 20.0);
            let size = 128.0 * 20.0;
            let (mut summit, mut top) = (DVec2::ZERO, f64::NEG_INFINITY);
            for iy in 0..129 {
                for ix in 0..129 {
                    if field.node_height(ix, iy) > top {
                        top = field.node_height(ix, iy);
                        summit = field.node_position(ix, iy);
                    }
                }
            }
            (field, DVec2::new(0.1 * size, 0.1 * size), summit)
        }
    };
    let field = Arc::new(field);
    println!(
        "start {:.0} m a.s.l., goal {:.0} m, {:.1} km apart on the map",
        field.height_at(start).unwrap_or(f64::NAN),
        field.height_at(goal).unwrap_or(f64::NAN),
        start.distance(goal) / 1e3
    );
    let mut runs = ground_runs(&field, start, goal);
    runs.extend(drone_run(&field, start, goal));
    render(&field, &runs, start, goal, out);
}
