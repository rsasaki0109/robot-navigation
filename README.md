# robot-navigation

Navigation in space **and** time, over a forecast of the world, with learned
and classical planners competing behind one certifier. Built on
[robot-foresight](https://github.com/rsasaki0109/robot-foresight).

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
