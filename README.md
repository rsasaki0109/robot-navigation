# robot-navigation

Navigation in space **and** time, over a forecast of the world, with learned
and classical planners competing behind one certifier. Built on
[robot-foresight](https://github.com/rsasaki0109/robot-foresight).

<p>
<img src="docs/media/splat_rubble.gif" width="49%" alt="A quadruped crossing a real demolition site around a rubble mound, past people">
<img src="docs/media/splat_drone.gif" width="49%" alt="A URDF quadrotor flying over the same site, climbing over a crossing drone">
</p>

*A real demolition site, reconstructed from public drone photographs with
3D Gaussian Splatting. **Left:** a legged robot plans over (x, y, t) on
the ground taken from the splats and walks around a 4 m rubble mound
(cyan, never steeper than 18 degrees), forecasting the workers it passes;
a 2D costmap planner that does not know the ground's shape goes straight
over the top, with 47 degree slopes it cannot walk (magenta). **Right:**
the Hector quadrotor (URDF) plans over (x, y, z, t) in the voxels the
splats occupy and climbs over a crossing drone it forecasts; the same
planner given only the present (grey) collides. See
[Real scenes](#real-scenes-3d-gaussian-splatting).*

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

Two real places, reconstructed from public photographs with 3D Gaussian
Splatting (Kerbl et al., SIGGRAPH 2023) by `scripts/splat/train_3dgs.py`, a
minimal CPU-only PyTorch implementation, and turned into planning
environments by `SplatScene`: a legged robot and a URDF drone on a
demolition site, and a drone in a living room.

### A legged robot on a demolition site

![Held-out view of the rubble site: photograph and render](docs/media/splat_rubble_test.png)

The run is the left-hand GIF at the top of this README. The image shows
a held-out photograph (left) and the trained splats rendered from the
same camera (right).

- **Place:** Mill 19 `Rubble` (Turki et al., Mega-NeRF, CVPR 2022), a
  drone survey of a demolition site.
  - `scripts/splat/fetch_rubble.py` takes the 226 photographs that look at
    the valley around one rubble mound (`scripts/splat/rubble_images.txt`),
    reading only those from the 16 GB archive.
  - Training: 2,000 iterations at 400x299 on 4 cores, 107 minutes, 200k
    Gaussians; **22.6 dB PSNR** on the 29 held-out views
    (`scripts/splat/rubble_metrics.json`).
  - `scripts/splat/align_aerial.py` takes "up" from the plane the drone
    flew in. The scale (11.0 m per unit) is measured on a 3.35 m road lane
    in one photograph, so it is approximate.
- **Ground:** `SplatScene::height_field` turns the Gaussians into a 0.25 m
  `HeightField`: the top of each occupied voxel column, holes bridged, then
  smoothed. The mound between the start and the goal is about 4 m high.
- **Robot:** a quadruped (`TerrainVehicle::legged`: 30 degree climbs and
  descents, 25 degrees of roll, 1 m/s), drawn trotting.
- **People:** two site workers walking the valley (scripted routes on the
  ground), forecast by the ETH/UCY trajectory model and planned around as
  upright capsules.
- **Plans:**
  - `TerrainSpaceTimeAstar` over (x, y, t), replanned every 0.8 s, walks
    around the mound: 31.7 m in 38.4 s, never steeper than 18 degrees up,
    16 down or 23 degrees of roll. It never failed to find a plan, and kept
    at least 0.18 m from the workers (after both radii).
  - A 2D costmap planner that does not know the ground's shape
    (`TerrainAstar` with the slope limits off) goes straight over the top:
    21.0 m, but with 47 degree climbs, 45 degree descents and 49 degrees of
    roll; 33 of its 84 segments are beyond what the robot can walk. They
    are drawn in magenta.

```bash
python3 scripts/splat/fetch_rubble.py data/rubble
python3 scripts/splat/train_3dgs.py data/rubble data/rubble.ply --width 400 --iters 2000
python3 scripts/splat/eval_3dgs.py data/rubble data/rubble.ply rubble_metrics.json --width 400
python3 scripts/splat/align_aerial.py data/rubble data/rubble_transform.json --metres-per-unit 11.0
cargo run --release --example splat_rubble -- data/rubble.ply \
    data/rubble_transform.json splat_rubble.gif
```

### A URDF drone over the same site

The run is the right-hand GIF at the top of this README.

- **Place:** the same reconstruction of Mill 19 `Rubble`. The airspace is
  the voxels the splats occupy (`SplatScene::occupancy`, 0.5 m), with
  everything below the ground of `SplatScene::height_field` solid.
- **Drone:** the Hector quadrotor from
  [example-robot-data](https://github.com/Gepetto/example-robot-data)
  (BSD-3). Its URDF and COLLADA mesh are loaded with their material
  colours (`examples/support/urdf.rs`). The rotors spin, and the airframe
  tilts along its acceleration plus gravity, as a quadrotor's thrust must.
  `scripts/fetch_hector.py` downloads it.
- **Other drone:** a survey drone crossing the site at the same height.
  It is forecast by a blend of a multimodal intent model (a stand-in:
  keep going, or turn 50 degrees either way) and constant velocity, and
  drawn as the voxels it may occupy over the next 4 s.
- **Plans:** `SpaceTimeAstar` over (x, y, z, t) every 0.4 s at 3 m/s.
  - With forecasts, the drone climbs from 2.5 m to 3.8 m over the
    crossing drone and arrives at 16.6 s, never closer than 0.73 m.
  - The same planner given only the present (grey) collides at 7.2 s.
  - The crossing drone's start and speed were chosen so that the
    snapshot planner meets it.

```bash
python3 scripts/fetch_hector.py data/example-robot-data
cargo run --release --example splat_drone -- data/rubble.ply \
    data/rubble_transform.json data/example-robot-data splat_drone.gif
```

### A drone in a living room


![A drone crossing a real living room over people's heads](docs/media/splat_room.gif)

This is a real room, and the drone needs the third dimension to cross it:

- **Place:** the `room` scene of
  [Mip-NeRF 360](https://jonbarron.info/mipnerf360/) (Barron et al., CVPR
  2022), 311 photographs of a living room with a sofa, side tables, a
  piano, bookshelves and plants.
  - Training: 2,000 iterations at 320x213 on 4 cores, 103 minutes,
    179k Gaussians. Training was planned for 3,000 iterations but became
    unstable after 2,000, so the 2,000-iteration checkpoint is used.
  - On the 39 held-out views it scores **24.1 dB PSNR**
    (`scripts/splat/room_metrics.json`). That is a low-resolution result,
    not comparable with published full-resolution numbers.
- **Environment:**
  - `scripts/splat/align_scene.py` levels the reconstruction on its floor
    (RANSAC) and scales it so the handheld cameras sit 1.5 m above it.
  - `SplatScene::occupancy` marks a voxel solid when an opaque Gaussian's
    2-sigma ellipsoid covers it. Only voxels covered by at least three such
    Gaussians count as solid, so stray floaters do not. The result is a
    0.2 m `VoxelGrid` of the furniture, from the floor to an assumed 2.7 m
    ceiling (the ceiling is not in the photographs).
- **People:** two people stand talking in the middle of the room, which
  fills its width at body height, until one walks off at 14 s; a third
  paces beside the sofa. They are drawn as articulated figures whose arms
  and legs swing with their pace.
  - Their routes are scripted, not recorded: replaying outdoor ETH/UCY
    tracks in a living room would not be realistic.
  - They are forecast by the ETH/UCY trajectory model from
    robot-foresight. For planning, each person is an upright capsule from
    the floor to 1.8 m (`AgentForecast::half_height_m`), uncertain only
    horizontally.
- **Drone:** `SpaceTimeAstar` replans every 0.4 s while patrolling between
  the two ends of the room, and the same planner is flown twice:
  - **3D**, over (x, y, z, t), climbs over the two heads, in the space under
    the ceiling while they block the floor. It made 5 crossings in 25 s,
    never failed to find a plan, kept at least 0.12 m from every person
    (after both radii), and climbed only while the pair blocked the floor.
  - **2D** (grey), held at 1.0 m over (x, y, t) as a 2D costmap planner
    would be, waits until the pair breaks up. It made 2 crossings, and 42
    of its 63 replans found no plan.

```bash
python3 scripts/splat/fetch_mipnerf360.py room data/room
python3 scripts/splat/train_3dgs.py data/room data/room.ply --iters 2000
python3 scripts/splat/eval_3dgs.py data/room data/room.ply room_metrics.json
python3 scripts/splat/align_scene.py data/room data/room_transform.json
cargo run --release --example splat_room -- data/room.ply \
    data/room_transform.json splat_room.gif
```

The image below compares a held-out photograph (left) with the trained
splats rendered from the same camera (right):

![Held-out view: photograph and render](docs/media/splat_room_test.png)

The dataset is not redistributed here: the scripts download it, and the
GIF and the comparison image are derived from it. The scale is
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
