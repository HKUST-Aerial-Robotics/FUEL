---
venue: RAL
year: 2021
repo: HKUST-Aerial-Robotics__FUEL
url: https://github.com/HKUST-Aerial-Robotics/FUEL
commit: 662dd23
paper: "FUEL: Fast UAV Exploration Using Incremental Frontier Structure and Hierarchical Planning"
languages: C++, C
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/monitor.py, docker/launch/explore.launch, docker/launch/simulator.xml
base_image: osrf/ros:noetic-desktop-full
gpu_required: "no"
data: bundled (office, office2, office3, pillar .pcd maps in uav_simulator/map_generator/resource)
demo: headless README Quick Start - CPU quadrotor + depth-camera simulator, FUEL exploration triggered by a /move_base_simple/goal message, run until the FSM reports FINISH (no frontier left); time, distance, known volume and clearance to the ground-truth map reported
run_command: docker build --progress=plain -t osrr/hkust-aerial-robotics__fuel:demo . && docker run --rm --name osrr_fuel -e ROS_DOMAIN_ID=4 -e NVIDIA_VISIBLE_DEVICES=void [-e MAPS="office office2 office3 pillar"] osrr/hkust-aerial-robotics__fuel:demo
result: success
result_detail: "office explored to completion twice (163.3 s / 200 m, 154.6 s / 208 m, 905 m3 known, min clearance 0.42 / 0.18 m); 4-map run all PASS: office2 151 s / 188 m, office3 179 s / 231 m, pillar 228 s / 296 m; planning 20-55 ms per replan; [demo] RESULT: PASS (4/4)"
fixes: none to the code; NLopt 2.7.1 built from source; RViz 2D Nav Goal trigger replaced by rostopic goal publisher; headless launch copies with a map arg; hard-coded author path for curve1.txt created in the image so the known-volume curve is recorded; stdbuf -oL so FSM transitions reach the log
image_size: 4.7 GB
build_minutes: 2
work_minutes: 35
date: "2026-12-11"
---

## Summary

FUEL builds cleanly on ROS Noetic (one of the two upstream-tested platforms) with NLopt 2.7.1 and libarmadillo,
with no source changes, and runs CPU-only: the bundled simulator renders depth with the CPU `pcl_render_node`
(`ENABLE_CUDA false` upstream). A headless script replaces the README's RViz workflow: it launches
`exploration.launch` (without RViz), sends the `2D Nav Goal` trigger as a `/move_base_simple/goal` message, follows
the exploration FSM in the log until `PLAN_TRAJ -> FINISH` (no frontier left), and reports exploration time, flight
distance, known volume in the exploration box and the minimum clearance of the flown path to the ground-truth
point cloud. All four bundled environments were explored to completion without collision in 2.5-4 minutes.

## Repository

- `fuel_planner/`: `exploration_manager` (FSM + hierarchical planner: global ATSP tour with LKH over frontier
  viewpoints, local viewpoint refinement, minimum-time B-spline trajectory), `active_perception` (incremental
  frontier information structure), `plan_env` (occupancy/ESDF map), `plan_manage` (B-spline optimisation, traj
  server), `path_searching`, `bspline*`, `utils/lkh_tsp_solver`.
- `uav_simulator/`: SO(3) quadrotor simulator + controller, CPU depth renderer, `.pcd` map publisher.
- No tests, no Dockerfile. The paper's simulation benchmark scenes (bridge 10x20x5 m, large maze 20x80x3 m, per the
  arXiv version) are not in the repo; the repo ships office/office2/office3/pillar scenes instead.

## Steps

1. Read README and launch files. Dependencies: NLopt v2.7.1 (from source), libarmadillo. Exploration box in
   `exploration.launch`: -10..10 x -15..15 x 0..2 m (1200 m3). Bounds of the 4 .pcd maps computed: all fit in
   this box, so the same box is used for all (as upstream does when one only switches the .pcd).
2. `Dockerfile` on `osrf/ros:noetic-desktop-full`: apt `libarmadillo-dev`, NLopt 2.7.1 cmake build,
   `catkin_make -DCMAKE_BUILD_TYPE=Release -j6`. First build succeeded (catkin step ~78 s), no errors.
3. Found that `map_ros.cpp` appends `time:..,vol:..` (known volume inside the box) to the author's hard-coded path
   `/home/boboyu/workspaces/plan_ws/src/fast_planner/exploration_manager/resource/curve1.txt`; creating this
   directory in the image gives the exploration curve without touching code.
4. `docker/launch/explore.launch` + `simulator.xml`: copies of the upstream launch files with a `map` arg and no
   RViz. `docker/monitor.py`: waits for `to WAIT_TRIGGER` in the roslaunch log, publishes the goal every second until
   `Triggered!`, records `/state_ukf/odom` and `/planning/bspline`, stops at `from PLAN_TRAJ to FINISH` or the
   timeout, computes distance, min distance of the path (every 5 cm) to the .pcd points, reads the last known
   volume and the mean `Total time:` of the planner. `docker/run_demo.sh` loops over `MAPS`.
   `stdbuf -oL` on roslaunch so the `cout` FSM transitions are flushed to the log.
5. Run 1 (office): PASS at the first attempt. Run 2: all four maps.

## Result

Run 1 (default, office):
```
[trial] office PASS: finished=True time=163.3 s distance=200.1 m known_volume=905.6 m3 (75% of 1200 m3 box) min_clearance=0.42 m trajs=205 mean_plan=25 ms; traj_server: flight 164.4 s, path 200.8 m, mean vel 1.22 m/s
[demo] RESULT: PASS (1/1 maps fully explored)
```
Run 2 (`MAPS="office office2 office3 pillar"`):
```
[trial] office PASS: finished=True time=154.6 s distance=207.7 m known_volume=905.2 m3 (75% of 1200 m3 box) min_clearance=0.18 m trajs=193 mean_plan=25 ms; traj_server: flight 155.7 s, path 209.2 m, mean vel 1.34 m/s
[trial] office2 PASS: finished=True time=151.1 s distance=187.5 m known_volume=764.3 m3 (64% of 1200 m3 box) min_clearance=0.36 m trajs=185 mean_plan=20 ms; traj_server: flight 152.3 s, path 187.2 m, mean vel 1.23 m/s
[trial] office3 PASS: finished=True time=179.2 s distance=231.3 m known_volume=1083.4 m3 (90% of 1200 m3 box) min_clearance=0.46 m trajs=232 mean_plan=23 ms; traj_server: flight 180.2 s, path 231.9 m, mean vel 1.29 m/s
[trial] pillar PASS: finished=True time=228.2 s distance=296.2 m known_volume=1143.0 m3 (95% of 1200 m3 box) min_clearance=0.29 m trajs=303 mean_plan=55 ms; traj_server: flight 229.3 s, path 294.6 m, mean vel 1.28 m/s
[demo] RESULT: PASS (4/4 maps fully explored)
```
The known volume is relative to the whole 20x30x2 m box; office (map footprint about 15.6x30.3 m, ~946 m3) and
office2 (20x20 m, ~800 m3) do not fill the box, so their coverage of the actual environment is ~95%. The
exploration speed (1.2-1.3 m/s mean with v_max 2 m/s), replanning time (tens of ms) and complete, collision-free
exploration match the paper's qualitative claims; the paper's numeric benchmark (bridge 104 s / 165 m, large maze
168 s / 280 m, per the arXiv version) uses scenes not shipped in the repo, so the numbers cannot be compared
directly.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/HKUST-Aerial-Robotics__FUEL.git
cd HKUST-Aerial-Robotics__FUEL
docker build --progress=plain -t osrr/hkust-aerial-robotics__fuel:demo .
docker run --rm --name osrr_fuel -e ROS_DOMAIN_ID=4 osrr/hkust-aerial-robotics__fuel:demo        # office, ~3.5 min
docker run --rm -e MAPS="office office2 office3 pillar" -v <out>:/tmp/fuel_demo osrr/hkust-aerial-robotics__fuel:demo
```
`<out>` receives the roslaunch logs, flown trajectories (`<map>.traj.csv`) and known-volume curves
(`<map>.curve.txt`). On a host whose default Docker runtime is nvidia, add `-e NVIDIA_VISIBLE_DEVICES=void`
(no GPU is needed).

## Limitations / notes

- The simulation runs in real time; results vary between runs (office: 163 s / 200 m vs 155 s / 208 m; min
  clearance 0.42 vs 0.18 m, the map inflation is 0.2 m). Only single runs per map, no statistics.
- The paper's benchmark scenes and baselines (NBVP, Aeplanner, classic frontier) are not in the repo; the
  `classicFrontier`/`rapidFrontier` alternatives in the FSM are commented out and were not run.
- Image 4.7 GB (desktop-full base). The RViz visualisation is not exercised (headless).
