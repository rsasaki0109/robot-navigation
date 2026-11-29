# robot-navigation

Navigation in space **and** time, over a forecast of the world, with learned
and classical planners competing behind one certifier. Built on
[robot-foresight](https://github.com/rsasaki0109/robot-foresight).

![A drone replanning through a mountain valley in 3D space and time](docs/media/hero_3d.gif)

*A drone crosses a valley in a voxel airspace that follows the terrain,
replanning with `SpaceTimeAstar` every 0.6 s. Red voxels are the airspace
two other drones may occupy over the next 6 s, according to a multimodal
forecast (going straight, turning left, turning right) whose uncertainty
grows with lookahead. Yellow shows hikers forecast along their trail. The
plan line runs from cyan (now) to violet (+8 s), with dots at where the
drone will be. The grey line is the same planner given only the present,
with every agent frozen where it is now, as a costmap would show it. That
drone stalls at first, because a parked drone appears to block its goal,
and then flies into the crossing drone at 13.5 s. With forecasts, the
drone keeps at least 6.8 m of clearance from everything. Render it with
`cargo run --release --example hero_3d -- hero_3d.gif`; the terrain is
synthetic, so no data is needed.*

A 2D costmap navigator plans on a snapshot: moving obstacles are marked where
they are now. `robot_navigation` plans in `(x, y, z, t)` instead:

- **3D static world:** `VoxelGrid` (drones, multi-level buildings, anything
  whose free space is not a plane).
- **Dynamic world as a forecast:** a `robot_foresight::ForecastSet` of
  multimodal predicted agents, from a classical, learned or blended forecaster.
- **Timed plans:** a solution is a `Trajectory3`, so "wait for the person to
  pass, then go" is a plan, not a recovery behaviour.
- **Learned and classical as peers:** `SpaceTimeAstar`, `StraightLineProposer`
  and `LearnedVelocityProposer` are proposers in one
  `robot_foresight::HybridPipeline`; `ShortcutRefiner` refines;
  `DurationCritic`, `PathLengthCritic`, `RiskCritic` and `LearnedCostCritic`
  price; `ForecastCertifier` gates every candidate with the same collision and
  limit checks. `default_pipeline` assembles the classical stages.

`planar` carries a complete classical 2D stack for robots that only need a
plane: occupancy and tiled grids, costmaps with voxel/keepout/speed layers,
elevation and terrain, map merge and JSON map I/O, laser scans and point
clouds, a transform tree, EKF and NavSat fusion, A*, pure pursuit, DWA,
velocity-obstacle avoidance, recovery behaviours, behaviour trees, drive
models, multi-robot traffic coordination, and multi-floor buildings with
elevators.

## Example

```bash
cargo run --example drone_warehouse
```

A drone flies down a warehouse aisle with a forklift coming head-on and a
worker about to cross. Planned on a snapshot it hits the forklift; on a
constant-velocity forecast it hits the worker; on a learned + constant-velocity
blended forecast it passes 0.50 m clear of both. The models are labelled
stand-ins with the shapes a trained network would have.

## Terrain: mountains a costmap cannot see

![Mt. Fuji, Fujinomiya 5th station (white) to the summit (black): red is the costmap's straight shot, blue the legged robot's fastest route, green its lowest-energy route, purple the drone](docs/media/fuji.png)

`terrain` plans over a `HeightField` (a DEM): direction-dependent edges with
separate climb, descent and side-slope (roll) limits per vehicle, and four
objectives: map distance (what a 2D costmap minimises), surface distance,
mechanical energy, and walking time on slopes (Tobler's hiking function).
`TerrainCertifier` rejects a path that exceeds the vehicle's limits, and
`airspace_from_heightfield` turns the terrain into a voxel band 30-300 m above
the ground for terrain-following flight with `SpaceTimeAstar`.

```bash
python3 scripts/fetch_gsi_dem.py      # GSI DEM10B around Mt. Fuji -> data/fuji_dem.txt
cargo run --release --example mountain -- data/fuji_dem.txt fuji.png
cargo run --example mountain          # synthetic massif, no download
```

Fujinomiya 5th station (2,321 m on the DEM) to the summit (3,768 m), 2.9 km apart:

| plan | map km | ground km | climb | steepest up | steepest side slope | energy | walking time | within a quadruped's 30°/25° limits |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| costmap (shortest on the map) | 2.93 | 3.29 | 1,447 m | 39.2° | 36.0° | 358 kJ | 5.00 h | **no**: it would slip or tip over |
| legged, fastest | 4.86 | 5.09 | 1,449 m | 29.9° | 24.9° | 438 kJ | **4.03 h** | yes |
| legged, least energy | 3.33 | 3.66 | 1,449 m | 30.0° | 24.7° | **375 kJ** | 4.71 h | yes |
| wheeled rover (20°/15°) | — | — | — | — | — | — | — | no route exists |
| drone, 30-300 m AGL | 3.80 (flown) | — | — | — | — | — | 8 min | certified, 138-235 m AGL |

The costmap's route is the shortest on paper and impossible on the ground.
The fastest legged route is 66 % longer on the map yet an hour quicker,
because it zig-zags across slopes the robot walks well; the lowest-energy
route goes nearly straight but stays under the slope limits. The rover's
limits are tighter than every way up the upper cone.

### Terrain and time: passing a hiker on a knife-edge ridge

`terrain_time` adds time to terrain: `TerrainSpaceTimeAstar` searches
(height-field node, time) with the vehicle's slope limits, walking time on
slopes for every move, a wait action, and the collision probability of a
forecast on the ground surface; `TimedTerrainCertifier` checks the result.
`RouteForecaster` is a classical forecaster for agents that keep to known
routes (trails, corridors, lanes).

```bash
cargo run --release --example trail_passing
```

An S-shaped ridge trail 1.5 m wide with 42 degree drops on both sides widens
to 12 m only at one saddle; a hiker walks down it towards the robot. Planned
once, executed against the hiker's real walk:

| forecast of the hiker | plan | closest approach |
|---|---|---:|
| none | straight along the crest, 342.6 s | **collision** (-0.62 m) |
| constant velocity (keeps its heading, off the curving ridge) | the same | **collision** (-0.62 m) |
| `RouteForecaster` (keeps to the trail) | waits 68 s at the saddle (x = 122 m), 413.9 s | 3.47 m clear |

Elevation data: 出典：国土地理院 標高タイル (DEM10B). The DEM is downloaded by
the script, not redistributed here; the image above is derived from it.

## Real scenes: 3D Gaussian Splatting

![A drone patrolling a real park among real pedestrians](docs/media/splat_park.gif)

This is a real place with real people in it:

- **Place:** the `bicycle` scene of
  [Mip-NeRF 360](https://jonbarron.info/mipnerf360/) (Barron et al., CVPR
  2022), 194 photographs of a park bench, a bicycle and a footpath. It is
  reconstructed with 3D Gaussian Splatting (Kerbl et al., SIGGRAPH 2023)
  by `scripts/splat/train_3dgs.py`, a minimal CPU-only PyTorch
  implementation: 4,000 iterations at 320x213 on 4 cores, 124 minutes,
  156k Gaussians. On the 25 held-out views it scores **25.1 dB PSNR**
  (`scripts/splat/bicycle_metrics.json`). That is a low-resolution result,
  not comparable with published full-resolution numbers.
- **Environment:** `scripts/splat/align_scene.py` levels the
  reconstruction on its ground plane (RANSAC) and scales it so the
  handheld cameras sit 1.5 m above the ground. `SplatScene` reads the
  `.ply`, and `SplatScene::occupancy` marks a voxel solid when an opaque
  Gaussian's 2-sigma ellipsoid covers it. That gives the bench, the
  bicycle and the bushes as a 0.2 m `VoxelGrid` for the planner.
- **People:** 25 s of real pedestrian tracks from ETH/UCY ZARA1 (Lerner et
  al. 2007), recorded on a pavement and laid along the park's footpath.
  Tracks that leave the footpath are left out. They are forecast by the
  ETH/UCY trajectory model from robot-foresight that was trained *without*
  ZARA1 (`models/eth_ucy_traj_wo_zara1.json`), so the scene is unseen.
- **Drone:** `SpaceTimeAstar` over (x, y, z, t) every 0.4 s, patrolling
  three waypoints at 1.0 to 1.2 m. When the search finds no plan, it climbs
  to 2.4 m, above everyone's head; that happened 3 times in 25 s. Its
  closest approach to a person, after both radii, was 0.19 m.

```bash
python3 scripts/splat/fetch_bicycle.py data/bicycle
python3 scripts/splat/train_3dgs.py data/bicycle data/bicycle.ply
python3 scripts/splat/align_scene.py data/bicycle data/bicycle_transform.json
python3 ../robot-foresight/training/download.py data/eth_ucy
cargo run --release --example splat_park -- data/bicycle.ply \
    data/bicycle_transform.json data/eth_ucy/zara1.txt splat_park.gif
```

The image below compares a held-out photograph (left) with the trained
splats rendered from the same camera (right):

![Held-out view: photograph and render](docs/media/splat_bicycle_test.png)

Neither dataset is redistributed here: the scripts download them, and the
GIF and the comparison image are derived from them. The scale is
approximate, since it rests on the assumed 1.5 m camera height.

## Use

```toml
[dependencies]
robot_navigation = { git = "https://github.com/rsasaki0109/robot-navigation" }
```

```bash
cargo test
```

Dependencies: `robot_foresight`, `glam`, `serde`, `serde_json`, `thiserror`.

## Limits

- Holonomic sphere robot in the 3D planner; no acceleration limits yet.
- The collision-probability model assumes isotropic Gaussian error and
  independent agents.
- Plans are one-shot; receding-horizon replanning is the caller's loop.

## History

Split out of [RobotNativeEngine](https://github.com/rsasaki0109/RobotNativeEngine)
(`modules/robot-navigation`, ADR 037) with its history; `planar` is ported
from RobotNativeEngine's `rne_nav` (everything but its ECS glue).

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or
[MIT license](LICENSE-MIT) at your option.
