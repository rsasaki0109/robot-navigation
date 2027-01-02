# robot-navigation

**Robot navigation built around Nav2's pains.** Nav2 plans on a flat map of
where people are now, waits to be told where it is, and takes hundreds of
settings. This planner searches space and time for where people *will be*,
and its ROS 2 node
([robot-autonomy](https://github.com/rsasaki0109/robot-autonomy)) takes
Nav2's place.

<p align="center"><a href="https://rsasaki0109.github.io/robot-navigation/"><img src="docs/media/og.jpg" width="100%" alt="The live browser demo: a robot and someone meet in a corridor; planning for where people will be (0 contacts) above, seeing them only where they are now (contact) below, beside Nav2's pains, Nav2 against this: runs into people in 54 against 3 of 197 recorded crossings, lost once pushed in 16 against 0 of 32 runs, lost from the start in 33 against 0 of 72, 224 against 23 MB of memory"></a></p>

| Nav2's pain | Nav2 | Here | |
|:--|--:|--:|:--|
| It runs into people | 54 | **3** | collisions in 197 recorded crowd crossings |
| You must show it where it is, every start | 39 | **72** | of 72 starts found by itself, after 10 m |
| Pushed, it loses its place | 16 | **0** | of 32 runs among people lost their place |
| Hundreds of settings per robot | 1 | **6** | of 6 differing robots driven, told the map and the size |
| Heavy for a small computer | 224 MB | **23 MB** | at most, on the same drive; 65 % of a core against 4 % |
| One flat map is all it knows | 0 | **20** | of 20 starts up the stairs to a loft, among people |

All in simulation, none on a real robot yet; set up by hand, Nav2 drives all
six robots too. The details, and where this is not ahead, are
[below](#why-not-nav2).

**[▶ Try it live in your browser](https://rsasaki0109.github.io/robot-navigation/)** ([日本語](https://rsasaki0109.github.io/robot-navigation/ja.html))
· [27 s video: the real Nav2 at the stairs](https://rsasaki0109.github.io/robot-navigation/stairs.mp4) ([upright](https://rsasaki0109.github.io/robot-navigation/stairs_vertical.mp4))
· [19 s: leaning back to look up the stairs](https://rsasaki0109.github.io/robot-navigation/look.mp4) ([upright](https://rsasaki0109.github.io/robot-navigation/look_vertical.mp4))
· [20 s: a 3D laser on the back at the stairs, beside a level one](https://rsasaki0109.github.io/robot-navigation/dome.mp4) ([upright](https://rsasaki0109.github.io/robot-navigation/dome_vertical.mp4))
· [40 s: driven round once by hand, then up the stairs by itself on the map it made](https://rsasaki0109.github.io/robot-navigation/survey.mp4) ([upright](https://rsasaki0109.github.io/robot-navigation/survey_vertical.mp4))
· [Drive it yourself: it makes its map in your browser, then climbs on it](https://rsasaki0109.github.io/robot-navigation/?scene=loft&own#live)
· [Dig a hole in its way: nobody tells it, and its laser sees it](https://rsasaki0109.github.io/robot-navigation/?hole#live)
· [32 s: through a corridor of two-way traffic, on its own laser](https://rsasaki0109.github.io/robot-navigation/flow.mp4) ([upright](https://rsasaki0109.github.io/robot-navigation/flow_vertical.mp4))
· [21 s: over a crossroads and past someone coming, on its own laser](https://rsasaki0109.github.io/robot-navigation/turn.mp4) ([upright](https://rsasaki0109.github.io/robot-navigation/turn_vertical.mp4))
· [58 s video: six pains of Nav2, and without them](https://rsasaki0109.github.io/robot-navigation/pains.mp4) ([upright, for phones](https://rsasaki0109.github.io/robot-navigation/pains_vertical.mp4))
· [Side by side with a costmap](https://rsasaki0109.github.io/robot-navigation/compare.html)
· [47 s video: what a flat costmap cannot plan](https://rsasaki0109.github.io/robot-navigation/beyond_flat.mp4)
· [30 s video: pushed by people, Nav2 loses its place](https://rsasaki0109.github.io/robot-navigation/pushed.mp4) ([upright, for phones](https://rsasaki0109.github.io/robot-navigation/pushed_vertical.mp4))
· [32 s video: set down anywhere, does it know where it is?](https://rsasaki0109.github.io/robot-navigation/located.mp4) ([upright, for phones](https://rsasaki0109.github.io/robot-navigation/located_vertical.mp4))
· [47 s: lost among rooms that look alike, it goes to see which one it is in](https://rsasaki0109.github.io/robot-navigation/lost.mp4) ([upright](https://rsasaki0109.github.io/robot-navigation/lost_vertical.mp4))
· [65 s: a hole that is not on the map: it looks down, sees it, and goes round or stops](https://rsasaki0109.github.io/robot-navigation/hole.mp4) ([upright](https://rsasaki0109.github.io/robot-navigation/hole_vertical.mp4))
· [29 s video: six different robots, told only the map and their size](https://rsasaki0109.github.io/robot-navigation/six.mp4) ([upright, for phones](https://rsasaki0109.github.io/robot-navigation/six_vertical.mp4))
· [29 s video: the memory and processor time of the same drive, beside Nav2](https://rsasaki0109.github.io/robot-navigation/heavy.mp4) ([upright, for phones](https://rsasaki0109.github.io/robot-navigation/heavy_vertical.mp4))
· [30 s video](https://rsasaki0109.github.io/robot-navigation/short.mp4)
· [159 s video: fifteen more things a costmap cannot do](https://rsasaki0109.github.io/robot-navigation/seven_more.mp4) ([upright, for phones](https://rsasaki0109.github.io/robot-navigation/seven_more_vertical.mp4))

Under the hood: navigation in space **and** time, over a forecast of the
world, with learned and classical planners competing behind one certifier.
Built on [robot-foresight](https://github.com/rsasaki0109/robot-foresight).

## Why not Nav2?

- **3 collisions where real Nav2 has 54.** Across 197 recorded crowd
  crossings (THÖR), real Nav2 (ROS 2 Jazzy, DWB) hits someone in 54; this
  planner, seeing only through its own laser and tracker, in 3
  ([robot-autonomy](https://github.com/rsasaki0109/robot-autonomy#on-the-robots-own-laser-not-motion-capture)).
- **People where they will be, not where they stand.** Nav2's costmap keeps
  each person as an obstacle where they are now. Given people that way,
  the same planner collides in 26 % of those crossings; given their
  forecast, in 0.5 %, and arrives just as soon (7.6 s on average).
- **Goes first or waits, on purpose.** It can plan on people who stop for
  it (`give_way_m`) or step aside (`step_aside`), and choose to make them
  wait or to wait itself. Every plan also comes with its chance of touching
  someone along the way.
- **A drop-in for Nav2 on ROS 2.** robot-autonomy's brain answers
  `NavigateToPose`, `NavigateThroughPoses`, `ComputePathToPose`,
  `FollowPath`, `Spin` and `BackUp`: `BasicNavigator`, RViz's Nav2 panel
  and behaviour trees drive it unchanged
  ([robot-autonomy](https://github.com/rsasaki0109/robot-autonomy#in-ros-2-in-nav2s-place)).
- **Quicker with nobody around too.** In Nav2's own TurtleBot3 sandbox,
  five goals in 48 s against Nav2's 77 s (medians of five runs), though
  nearer the walls (its centre to 0.17 m, Nav2's to 0.29 m, in earlier runs).
- **Less memory and CPU.** On that drive, navigation and localisation
  together peak at 23 MB against Nav2's 224 MB and take 4 % of one
  core against 65 %; on a 100 m map, 31 MB (26-31) against 1081 MB
  (829-1182), medians of five runs each. As separate processes Nav2 held
  517 MB there (one earlier run). With people about, on an earlier
  machine, 31-52 MB and 7-18 % (Nav2 232-240 MB, 73-86 %). Nav2's default also runs
  docking, route and smoother servers, which this lacks
  ([every process](https://github.com/rsasaki0109/robot-autonomy/blob/main/results/tb3_memory.txt)).
- **Pushed, it still knows where it is.** With people walking into the robot
  in Nav2's own Gazebo world, the ROS 2 node lost its place on the map in none
  of 32 runs; Nav2 (AMCL) lost it in 16
  ([robot-autonomy](https://github.com/rsasaki0109/robot-autonomy#pushed-by-a-person)).
- **Nobody has to tell it where it starts.** Set down anywhere on Nav2's own
  three maps, the ROS 2 node knew where it was after 10 m of driving in 72 of
  72 tries, AMCL searching the whole map in 39 of 72
  ([details](https://github.com/rsasaki0109/robot-autonomy#told-nothing-of-where-it-is)).
- **Two settings: the map and the robot's size.** The ROS 2 node finds out the
  rest. Six differing robots, 6 of 6 across a map; Nav2's shipped parameters
  (333 values) drove 1, and all 6 once 2 to 25 values were changed for each
  and, for 3, an EKF set up ([details](https://github.com/rsasaki0109/robot-autonomy#told-a-map-and-a-size)).
- **Beyond one flat map.** The real Nav2 got up the stairs to a loft in 0 of
  20 starts, also with the stairs drawn free on its map; with its laser
  ignored as well in 20, touching someone in every one. This planner, with
  the ground's height as its map and the same laser: 20, touching someone
  in 1, and in 12 of 100 further starts (told where people are: 0 and 1)
  ([every run](https://github.com/rsasaki0109/robot-autonomy/blob/main/results/stairs_nav2.txt)).
  Leaning its body back to look up the stairs first, and looking twice for a
  safe way, it touched someone in 2 of 100 other starts, not 12. People are
  round bodies to the laser there; in the live demo, in your browser, they are
  two walking legs, harder to see: none of the same 100, 5 of 200 more, and 11 of
  the 100 held level (27 before it kept in mind who had gone out of its sight). With a 3D laser on its back instead, all round
  and up (the field of view and points a second of Unitree's L1), it need not lean: 5 of 200 further starts, looking
  up 4, level 24. Under the chin and facing down, where a Go2 has it, that laser sees too little up the stairs: 65,
  and 28 when it walks facing whoever is near and lifts its front there; its front
  camera as well does not help (34). A Livox Mid-360 added on its back does: 2, on a tenth of its points. It plans the stairs in 34 ms on average,
  148 before; on a machine four times slower, simulated, it touched someone in 3 of
  100 starts, 50 before. In its lobby of six people, on nothing but its laser too, someone was touched in 6 of 300 starts, none of 100 when told
  where they are, and 84 of 100 planning round where they are now, as a costmap does
  ([every run](https://github.com/rsasaki0109/robot-autonomy/blob/main/results/lobby_laser.txt)).
  In five other scenes on its laser, people round, it got there in all of 300
  starts, touching someone in 13, or 5 when told; on two legs again, along a corridor of two-way traffic, live
  too, it touched someone in 3 of 180 starts, and planning round where people
  are now, in all 180; at a crossroads, live too, in none of 240 (3 of 120 timed so
  that someone turns right before it, 22 before it stopped betting that they would not), and
  planning round where people are now, in 155, all of them someone met in the corridor
  beyond; among people recorded in a lab (THÖR), live too, in none of 120, and
  planning round where people are now, in 22
  ([every run](https://github.com/rsasaki0109/robot-autonomy/blob/main/results/laser_elsewhere.txt)).
  A quadruped up stairs to a loft and crouching
  under 0.5 m tables, four robots through one door reserving space-time, a
  drone over heads and furniture, scanned 3D ground and Gaussian splats
  (below); and the planner runs in a browser.

Where it is not ahead: nothing has run on a real robot yet. In CrowdBot's
dense market it is not significantly better than a Nav2-style navigator
(31.5 % against 35.9 % of crossings with a contact, at 0.5 m/s), and it
still touches people who walk on regardless: in Nav2's own Gazebo world on
12 of 160 legs (Nav2 55 of 156), or 22 of 160 when the laser meets two
walking legs a person instead of a round body (Nav2 55 of 160), and in a
corridor one person fills, on 96 of 120. Among the round people five goals take it 54 s (median of 32 runs, all 160 goals
reached; Nav2 59 s in the 19 runs where it reaches all five, 120 goals in
all), but where people give way 57 s against Nav2's 55 s.

**Try it in your browser:** [rsasaki0109.github.io/robot-navigation](https://rsasaki0109.github.io/robot-navigation/) ([日本語](https://rsasaki0109.github.io/robot-navigation/ja.html)).
The space-time planner, compiled to WebAssembly (`web/`), in a 3D room: fly
a drone over people and a counter under the ceiling, set a goal, drag to add
people walking, draw walls, back a long robot into a narrow bay, send four
robots through one door, reserving space-time, walk a
quadruped up the stairs to a loft (on a costmap's one floor, the stairs are a
wall), crouch it under low tables, send it to meet someone walking (it goes to where they will be: 5.4 s, against 11.5 s chasing where they are), read what it is doing about whom ("Waiting 2.9 s for someone to pass"), see it go round people talking in groups (and, finding two people talking across its way from how they stand and face, round them too: 0 cuts in 14.0 s, against 2 cuts in 12.4 s not looking; the pair is found 99.4 % of the time with facing off by 20°, 91.0 % by 30°), take the long way when a door on a timer is about to shut, forecast someone at a crossroads along each way they may turn, slow down where it cannot see through a doorway (round a blind corner slowing bought nothing in 30 timings, while the forecast touched no one, against 18 of 30 for the costmap view), and switch the people to "obstacles where they are now" (what a
costmap holds) to compare in the same scene. The robot follows its plan exactly and the
people react to it only by stopping, where set to; see the page for what it
leaves out.
A 90 s tour of it: [docs/media/demo3d.mp4](docs/media/demo3d.mp4).
One scene replays real people: a lab recorded by motion capture in
[THÖR](https://zenodo.org/records/3382145) (CC BY 4.0), walls wherever nobody
walked (`web/tools/scene_from_tracks.py` makes `web/www/thor.json`). They
walk in and out at its ends. In 120 runs across the room, from 97 moments
of the recording, the forecast touched nobody, told where people are or on the
robot's own laser (medians 9.8 and 10.4 s), and the costmap view touched someone
in 22 (9.2 s). Another replays a market crowd from
[CrowdBot_v2](https://doi.org/10.5281/zenodo.17694140) (CC BY 4.0), up to 56
people at once (36 tracked; half of what is shown is filled in where the
tracks break), who step aside for the robot as fitted on those recordings
(they made room for the robot recorded among them). The forecast planner is
told how (`SpaceTimeAstar::step_aside`: each branch of its search carries
how far it has pushed the nearest eight people off their way). In 40
runs, from 35 moments of the recording, neither it nor the costmap view
touched anyone; it took 13.3 s on average, the costmap view 15.1 s. On the robot's
own laser, as it runs live, it does not count on their making way: 40 other
runs took 22.4 s and touched someone in 1 (the costmap view 15.3 s and the
same 1, where someone appears on the robot); with a quarter of the people
walking on regardless (`?stubborn=0.25`), 21.6 s and 4 (16.5 s and 15).
Counting on it (`?aside=1`) takes 14.7 s, but then touches someone in 15.
Unchecking *Planner knows people step aside* (`?aside=0`) plans on the
same people seen only where they are, walking on: over the same 40 runs it
took 15.4 s on average, longer in 30, and brushed someone in 2, by 2 mm. In the
demo people step aside exactly as the planner assumes; on the recordings
themselves, with a forecast that widens faster, robot-autonomy's
`crowdbot_crossing` (`aside`) found no gain from it.
Plans that come late hurt either way: in an earlier, denser version of the
scene, with every plan held 0.5 s (`?record&lag=0.5`), 10 rounds to random goals touched someone in 8 knowing and 7
not. So when plans come over 0.05 s late on average, the robot does not
take a step that brings it within 5 cm of someone and waits for a newer
plan, as Nav2's `collision_monitor` stops a robot: 0 contacts in both
(15.6 s and 19.8 s on average). With `?record` each plan is waited for and
it never acts.
**Side by side against a costmap:** [compare.html](https://rsasaki0109.github.io/robot-navigation/compare.html) ([日本語](https://rsasaki0109.github.io/robot-navigation/compare.ja.html))
runs the same planner twice in the same room, told where people will be
(left) and given them where they are now, as a costmap holds them (right),
with a space-time view (height is time: people's forecasts as tubes, the
plan rising between them; on the costmap side, upright pillars).
An 84 s video of it: [docs/media/compare.mp4](docs/media/compare.mp4).

<p align="center"><img src="docs/media/compare.jpg" width="100%" alt="Two views of the same lobby at 11.8 s. Left, planning on where people will be: each person's forecast is a red tube leaning along their way and widening, the blue plan rises between them; 0 contacts. Right, planning on where people are now: each person is an upright pillar with costmap discs on the floor, the plan goes past where they stand; 4 contacts."></p>

**From behind the robot, at eye height:** the demo's *Follow robot* button
(or `?view=follow`). A 64 s video, opening with real Nav2 (ROS 2 Jazzy)
hit on one recorded THÖR crossing where this planner on its own laser is
not, then the same comparison from there:
[docs/media/follow.mp4](docs/media/follow.mp4), or upright for
phones: [docs/media/follow_vertical.mp4](docs/media/follow_vertical.mp4). What a flat costmap
cannot plan, in 47 s (stairs to a loft, four robots through one door, crouching
under low tables):
[beyond_flat.mp4](https://rsasaki0109.github.io/robot-navigation/beyond_flat.mp4). Of 20 timings
of the people each, both sides told where they are: in the lobby the forecast
touched no one (16.6 s, median) and the costmap view someone in all 20 (17.4 s);
in the corridor the costmap view meets a person head-on and never got there,
the forecast always (19.1 s). In the market neither touched anyone (13.2 s and
14.4 s), nor in the door scene, where the two are about even (12.7 s and 12.6 s).
[Every scene's counts](https://rsasaki0109.github.io/robot-navigation/compare.html#counts). The video is recorded with `?record`,
which steps the sim 1/30 s at a time and waits
for each plan, so planning time does not show in it.

<p align="center"><img src="docs/media/follow.jpg" width="100%" alt="The lobby from behind each robot at eye height, the same people on both sides. Left, planning on where people will be: 0 contacts. Right, planning on where people are now: 1 contact."></p>

Every scene below is a real place, reconstructed from public photographs
with 3D Gaussian Splatting or scanned (HM3D), and turned into a planning
environment; see [Real scenes](#real-scenes-3d-gaussian-splatting).

<p align="center"><img src="docs/media/splat_crawl.gif" width="100%" alt="A Go2 quadruped crouching under a table-tennis table in a real basement while two people play"></p>

**Posture as an axis.** Two people play table tennis in a scanned basement,
closing both ways round the table. A Go2 (URDF) crouches under it: 0.44 m
of clearance, 0.43 m standing. Kept standing, as a 2D planner is (grey), it
is stuck by a player.

<table>
<tr>
<td width="50%"><img src="docs/media/splat_stairs.gif" width="100%" alt="A Go2 on a real staircase backing down to make way for a person coming down, then climbing to the next floor"></td>
<td width="50%"><img src="docs/media/splat_room.gif" width="100%" alt="A drone crossing a real living room over people's heads"></td>
</tr>
<tr>
<td><b>Upstairs, in time.</b> A costmap has one floor. On a scanned
staircase the Go2 starts up, sees from the forecast that a person is
coming down, backs off and waits at the foot. Given only where they are
now (grey), it stops on the stairs and is walked into.</td>
<td><b>Over people, under the ceiling.</b> In a real living room the drone
climbs over two people blocking the floor. Held at 1 m, as a 2D planner
is (grey), it waits.</td>
</tr>
<tr>
<td><img src="docs/media/splat_rubble.gif" width="100%" alt="A quadruped walking around a rubble mound on a real demolition site"></td>
<td><img src="docs/media/splat_drone.gif" width="100%" alt="A URDF quadrotor climbing over a crossing drone above the same site"></td>
</tr>
<tr>
<td><b>Terrain.</b> A flat costmap sends a legged robot straight over a 4 m
rubble mound (magenta: 47 degree slopes). On the ground from the splats it
walks around, never steeper than 18 degrees.</td>
<td><b>3D and time.</b> A URDF quadrotor plans over (x, y, z, t) in the
voxels of the site and climbs over a crossing drone it forecasts. Given
only the present (grey), it collides.</td>
</tr>
<tr>
<td><img src="docs/media/splat_pipeline.gif" width="100%" alt="Learned and classical planners proposing trajectories, a certifier rejecting unsafe ones"></td>
<td><img src="docs/media/splat_team.gif" width="100%" alt="Four legged robots crossing paths by reserving space-time"></td>
</tr>
<tr>
<td><b>Learned and classical, one certifier.</b> A policy trained to imitate
the search (violet), the search (cyan) and straight lines (yellow) all
propose; the certifier rejects what hits the site or risks the other
drone (crosses), and the cheapest safe plan flies.</td>
<td><b>Many robots, one space-time.</b> Four robots swap sides of a square
by reserving space-time in turn: no collisions. Planning each alone
(grey), they collide.</td>
</tr>
<tr>
<td><img src="docs/media/splat_fork.gif" width="100%" alt="A worker's forecast splitting into two modes at a fork, then one"></td>
<td><img src="docs/media/splat_moved.gif" width="100%" alt="A Go2 with a three-day-old map going to look at a stool the map has in a passage, finding it gone"></td>
</tr>
<tr>
<td><b>Two futures at once.</b> At a fork in the site's paths a worker may
go either way: one forecast mode per branch until they commit, and the
robot's plan keeps clear of both.</td>
<td><b>Static, quasi-static, dynamic.</b> The map is three days old and has
a stool in the passage (orange: furniture, from the scan's semantics). A
stool seen days ago is a maybe, not a wall: the Go2 goes to look, finds it
gone and goes through. A static map (grey) goes round.</td>
</tr>
</table>

**Above this crate:** [robot-mission](https://github.com/rsasaki0109/robot-mission)
turns words into these plans in scanned buildings: "go to the bedroom
upstairs" finds the floors, rooms and stairs from the scan's semantics,
waits for people on the stairs, opens a shut door with an arm, and
coordinates two robots on one staircase.

<p align="center"><img src="https://raw.githubusercontent.com/rsasaki0109/robot-mission/main/docs/media/door_upstairs.gif" width="70%" alt="robot-mission: a Go2 told to go to the bedroom upstairs waits for a person on the stairs and opens a shut door"></p>

A 2D costmap navigator plans on a snapshot: moving obstacles are marked where
they are now. `robot_navigation` plans in `(x, y, z, t)` instead:

- **3D static world:** `VoxelGrid` (drones, multi-level buildings, anything
  whose free space is not a plane).
- **Dynamic world as a forecast:** a `robot_foresight::ForecastSet` of
  multimodal predicted agents, from a classical, learned or blended forecaster.
- **Timed plans:** a solution is a `Trajectory3`, so "wait for the person to
  pass, then go" is a plan, not a recovery behaviour.
- **Three kinds of obstacle:** `WorldModel` keeps the static building, the
  quasi-static objects (furniture: where they were last seen, believed less
  as that ages) and dynamic agents (forecast) apart, and `look_or_detour`
  decides when a doubtful object is worth going to look at.
- **Robots that are not round:** `Footprint` is a Nav2-style polygon
  (`[[x, y], ...]`, `Footprint::parse`). `SpaceTimeAstar::plan_with_footprint`
  checks it against the map at each move's heading, like Smac's SE2 checks,
  and can be given a new outline on any call. A body that cannot step
  sideways is checked facing the way it moves, through each turn on the
  spot, and on the last leg into the goal. `clearance_m` keeps the outline,
  not just a circle, off walls where there is room, as Nav2's inflation
  cost does for its footprint. A start whose outline already touches a
  wall (a swinging load, a pose that jumped) is not a dead end: near the
  start, the walls under that outline are ignored so the plan can back
  out, and further on the full check applies. `plan_to_pose` also takes
  the heading to end at: the plan then ends only where the outline can
  turn to it, so a long robot that must face out of a narrow bay backs
  into it rather than turning round inside. `plan_to_pose_facing` returns,
  with the plan, the heading the outline was checked at for each waypoint,
  so a follower can drive forward or back as the plan does. In a test, a 0.8 m x 0.3 m robot
  drives through a 0.7 m door, which a round robot of the same reach cannot fit.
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

Two real places reconstructed from public photographs with 3D Gaussian
Splatting (Kerbl et al., SIGGRAPH 2023) by `scripts/splat/train_3dgs.py`, a
minimal CPU-only PyTorch implementation: a demolition site (a legged robot
and a URDF drone) and a living room (a drone). Two more, a basement games
room and a hall with a staircase, are Matterport scans from HM3D turned
into flat Gaussians. All of them become planning environments through
`SplatScene`.

### A legged robot on a demolition site

![Held-out view of the rubble site: photograph and render](docs/media/splat_rubble_test.png)

The run is the rubble GIF in the grid at the top of this README. The image shows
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

The run is the drone GIF in the grid at the top of this README.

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

### Learned and classical planners behind one certifier

The certifier GIF at the top (`examples/splat_pipeline.rs`). Every
0.4 s a `HybridPipeline` asks three proposers for trajectories on the
rubble site:

- `SpaceTimeAstar`, the classical search over (x, y, z, t);
- `StraightLineProposer`, classical, at three speeds;
- `LearnedVelocityProposer` running `models/rubble_velocity_bc_v1.json`.
  This is an MLP (12 -> 64 -> 64 -> 3) trained by
  `scripts/train_velocity_policy.py` to imitate the search on this site:
  36,890 samples from 373 plans between random points with a random
  crossing drone, which `SPLAT_DEMOS=demos.csv` writes. It sees the goal
  and the nearest forecast agent, not the map.

`ForecastCertifier` rejects any candidate that hits the site's voxels or
risks the forecast survey drone, whoever proposed it, and the cheapest
certified one flies. Over the flight the learned policy was chosen 7
times and had 72 candidates rejected; the search was chosen 20 times and
the straight line 11.

### Two futures at once

The fork GIF at the top (`examples/splat_fork.rs`). A worker on
the site walks towards a fork in its paths.

- `RouteForecaster` gives one equally likely mode per branch while the
  worker is on the shared trunk (`tie_m`), and one mode once they are on
  a branch.
- The legged robot's `TerrainSpaceTimeAstar` plan keeps clear of both
  futures, then of the one left. The worker goes left, away from it.

### Many robots, one space-time

The four-robot GIF at the top (`examples/splat_team.rs`). Four legged
robots swap sides of a square on the site, so every route crosses the
middle.

- **Reserving space-time:** every 0.8 s each robot replans in a fixed
  priority order, against the plans the robots before it just made (as
  certain forecasts). No collisions; all four arrive in 13.2 to 14.8 s.
- **Each alone (grey):** the same planners, each blind to the others,
  collide once.

### A drone in a living room

The living-room GIF at the top (`examples/splat_room.rs`). The drone needs
the third dimension to cross this room:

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

### A quadruped under a table-tennis table

The large GIF at the top of this README (`examples/splat_crawl.rs`).
Posture is the third axis the robot needs here:

- **Place:** the basement games room of scene `00808-y9hTuugGdiq` in HM3D
  (Habitat-Matterport 3D, Ramakrishnan et al., NeurIPS 2021), a Matterport
  scan of a real home, with a table-tennis table, a bar and a sofa.
  - `scripts/splat/fetch_hm3d.py` streams the minival split and keeps that
    one scene (HM3D needs a Matterport API token).
  - `scripts/splat/hm3d_to_splats.py` samples the textured mesh every 2 cm
    into 342k thin Gaussians, discs lying in the surface and coloured from
    the texture, with the floor at z = 0.
- **The table:** its top is 0.79 m high, and its frame hangs down to
  0.44 m above the floor (read from the scan). The legs leave about
  1.5 m between them.
- **Robot:** the Unitree Go2 URDF and meshes from
  [example-robot-data](https://github.com/Gepetto/example-robot-data),
  drawn with their own material colours and trotting.
  - Measured on the meshes, it is 0.43 m tall in the SRDF's `standing`
    pose and 0.25 m crouched. With a 5 cm margin it needs 0.48 m standing
    and 0.30 m crouched.
- **Planning space:** `SpaceTimeAstar` over (x, y, posture, t). There is
  one 0.1 m layer per posture, and a cell is blocked for a posture when
  the splats put something between 8 cm above the floor and that
  posture's height. Changing posture is a move along z and takes 1.2 s.
- **People:** two players at the ends of the table, moving with the
  rally. Each is planned around as an upright capsule of 0.4 m radius,
  to cover the paddle arm, under a constant-velocity forecast (the same
  for both runs).
- **Results:** the same planner, replanning every 0.4 s, runs twice:
  - **With posture**, the Go2 crouches at the table, crosses under it and
    stands up on the other side: it arrives in 5.8 s, after 3.8 s
    crouched, and stays at least 0.85 m outside the players' circles.
  - **Standing only** (grey), as a 2D planner with one footprint height
    would be, the table is a wall. It heads round the east end and is
    boxed in next to the player there, inside the paddle's reach. It has
    not arrived after 30 s.

```bash
MATTERPORT_TOKEN_ID=... MATTERPORT_TOKEN_SECRET=... \
    python3 scripts/splat/fetch_hm3d.py data/hm3d 00808-y9hTuugGdiq
python3 scripts/splat/hm3d_to_splats.py \
    data/hm3d/00808-y9hTuugGdiq/y9hTuugGdiq.glb data/basement.ply \
    --box 3.5 10.3 -6.0 1.3 -2.85 -0.6 --lift 2.79 --spacing 0.02
python3 scripts/fetch_go2.py data/example-robot-data
cargo run --release --example splat_crawl -- data/basement.ply \
    data/example-robot-data splat_crawl.gif
```

HM3D is free for academic, non-commercial research under Matterport's
terms. The scan is not redistributed here: the scripts download it, and
the GIF is derived from it.

### A quadruped up a staircase, making way

The staircase GIF at the top (`examples/splat_stairs.rs`). A costmap
navigator's map has one floor; this one has the stairs and the floor
above, and time:

- **Place:** the hall and staircase of `00337-CFVBbU9Rsyb`, one of HM3D's
  three public example scenes (no token needed:
  `scripts/splat/fetch_hm3d.py --example`), turned into 962k flat
  Gaussians at 2 cm.
- **Ground:** `SplatScene::height_field` at 5 cm, one surface from the hall
  (z = 0) up the stairs (17 cm steps, a 31 degree ramp once smoothed) to
  the upper floor (2.9 m). The ground floor under the upper landing is
  left out, so each point has one floor; walls and banisters, grown by
  half the robot's width, are raised out of reach.
- **Robot:** the Go2 URDF, planned with `TerrainSpaceTimeAstar` over
  (x, y, t) as a legged vehicle that climbs 40 degrees (the steps on 5 cm
  voxels are locally 39) and slows to about 0.3 m/s on stairs.
  `TerrainVehicle::grade_decay` sets how fast speed falls with grade
  (1.6 here; Tobler's hiking value, 3.5, the default, would crawl).
- **Person:** stands at a door on the upper landing for 4.5 s, then comes
  down the stairs, which are under a metre wide, and walks off along the
  hall. Forecast along the house's way down (`RouteForecaster`), as an
  upright capsule.
- **Results:** both robots start up while the person stands, since
  nothing yet says they will come down.
  - **With the forecast**, once they move the Go2 backs down, waits at
    the foot and climbs after them: on the upper floor in 36.0 s, without
    touching them (closest 0.05 m after both radii).
  - **With a snapshot** of where they are (grey), as a costmap planner
    has, it stops on the stairs, and the person walks into it at 13.4 s.

```bash
python3 scripts/splat/fetch_hm3d.py --example data/hm3d 00337-CFVBbU9Rsyb
python3 scripts/splat/hm3d_to_splats.py \
    data/hm3d/00337-CFVBbU9Rsyb/CFVBbU9Rsyb.glb data/stairs.ply \
    --box -2 5 -5 5 -0.4 3.3 --spacing 0.02
python3 scripts/fetch_go2.py data/example-robot-data
cargo run --release --example splat_stairs -- data/stairs.ply \
    data/example-robot-data splat_stairs.gif
```

### Static, quasi-static, dynamic

The quasi-static GIF at the top (`examples/splat_moved.rs`). A costmap
navigator has a static map, believed for ever, and what its sensors see
now. Furniture is neither, so `WorldModel` keeps obstacles in three
layers:

- **Static:** the building, a `VoxelGrid`, never doubted.
- **Quasi-static:** `QuasiStaticObject`s, each a box with when it was last
  seen and whether it was there. Belief that it is still there fades
  towards a prior with a half-life (`QuasiStaticObject::presence`), and
  `WorldModel::observe` updates the objects a sensor has in line of sight.
- **Dynamic:** people and robots, as a forecast.

`look_or_detour` decides whether a doubtful object on the short way is
worth going to look at: the time to where it can be seen, then, weighted
by belief, the way on if it has gone or round from there if it has not,
against going round now.

- **Place:** the basement of HM3D scene `00808-y9hTuugGdiq` again.
  `scripts/splat/hm3d_semantics.py` reads the scan's semantic annotations
  (`fetch_hm3d.py --semantics`) and splits the splats into the static
  building (walls, floor, the bar, the table-tennis table) and 11
  quasi-static objects (four bar stools, two chairs, two sofas, two tables
  and a bin), each with its box.
- **The map:** made three days before the run, with every object seen
  then, and one stool standing in the passage between the bar and the
  table. With an even prior and a one-day half-life, that stool is at
  0.56 now. The scan is the world now: the stool is back at the bar.
- **Robot:** the Go2 URDF, planned with `SpaceTimeAstar` over (x, y, t)
  around a person crossing the room, with a depth camera that sees
  objects in line of sight within 3 m.
- **Results:**
  - **Three layers**: at the start, looking is expected to take 11.5 s
    and going round 14.6 s, so it goes to look. It sees the passage clear
    after about a second and arrives in 10.8 s (6.0 m).
  - **Static map** (grey), believing every object where it was seen, as
    a static costmap layer does: it goes round the far end of the table
    and arrives in 17.4 s (10.0 m).

```bash
python3 scripts/splat/fetch_hm3d.py data/hm3d 00808-y9hTuugGdiq
python3 scripts/splat/fetch_hm3d.py --semantics data/hm3d 00808-y9hTuugGdiq
python3 scripts/splat/hm3d_to_splats.py \
    data/hm3d/00808-y9hTuugGdiq/y9hTuugGdiq.glb data/basement.ply \
    --box 3.5 10.3 -6.0 1.3 -2.85 -0.6 --lift 2.79 --spacing 0.02
python3 scripts/splat/hm3d_semantics.py \
    data/hm3d/00808-y9hTuugGdiq/y9hTuugGdiq.semantic.glb \
    data/hm3d/00808-y9hTuugGdiq/y9hTuugGdiq.semantic.txt data/basement.ply \
    data/basement_static.ply data/basement_objects.ply \
    data/basement_objects.json --lift 2.79
python3 scripts/fetch_go2.py data/example-robot-data
cargo run --release --example splat_moved -- data/basement_static.ply \
    data/basement_objects.ply data/basement_objects.json \
    data/example-robot-data splat_moved.gif
```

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

The browser demo's models are other people's: the people are built from
[MakeHuman](https://static.makehumancommunity.org/)'s data (CC0), the quadruped
is Unitree's Go2 (BSD 3-Clause, [licence](web/www/robots/LICENSE.unitree)), and
the floors, walls, light and window view are from
[Poly Haven](https://polyhaven.com/) (CC0). `web/tools/people.py`, `go2.py` and
`room.py` build them.
