# KABOAT2026-VRX — Full-mission autonomy for a WAM-V in the Haeyangnuri VRX world

Course project for *Autonomous Navigation Capstone Design 2* (2026 Fall).

A three-thruster WAM-V runs the seven-segment KABOAT composite mission from the start line to the exit gate in one continuous, unattended run in Gazebo/VRX.
Decision, guidance, control and thrust allocation live in **one Simulink model with a single Stateflow chart**; ROS 2 Python nodes only do perception and publish commands.
Obstacle avoidance uses our KABOAT2026 competition arc-bank node (unmodified copy) and is given **only the final goal point** — no pre-planned path.

> **TL;DR**
> A pre-planned serpentine path finished the obstacle field in **486 s** with heading RMS **5.1°**, but it knew the path in advance, which the task forbids.
> Swapping in the goal-only arc-bank node first deadlocked (the 0.07 m geofence rope is invisible to the lidar height cut) and then breached the fence (**80.1 %** inside).
> Injecting virtual fence points and adding a Bug-2 style `ObsDetour` state gave three clean full runs (one from a fresh clone): **517–536 s**, **100 %** inside the fence, correct dock bay, both station-keeping holds passed.
> Cost: heading RMS rose from **5.1° to 14.3–23.2°**, and the run is 67–86 s slower than the 450 s full-score target.

![Track of the final run](docs/results/run_20261203_221808_track.png)

*Run `221808`. Color = active Stateflow state id. Yellow bars = 22 m barriers, red box = geofence, star = exit-gate goal. Axis labels are Korean (동 = East, 북 = North).*

---

## 1. Problem

| Item | Setting |
|---|---|
| Simulator | Gazebo Garden + VRX (humble branch), world `haeyangnuri` (course-provided) |
| Vehicle | WAM-V, 2 stern thrusters + 1 bow (lateral) thruster, 3D lidar, front camera, GPS, IMU |
| Start | (N −32, E 0) heading North, held in place until Simulink sends the first thrust |
| Mission | 7 segments in order, one run, no human input |
| Disqualification | Leaving the obstacle-field geofence |
| Architecture rule | One Stateflow chart; guidance/control/allocation in Simulink; Python = perception and commands only |
| Deliverables | `setup.m`, `run_all.sh`, `stop.sh`, GCS with satellite map + 4 live plots with RMS |

| # | Segment | Pass criterion (course spec) |
|---|---|---|
| 1 | Gate channel (6 red/green pairs) | Pass all gates |
| 2 | WP1 station keeping | Within 5 m, speed ≤ 0.1 m/s, for 5 s |
| 3 | Sideways docking | Pick the bay whose placard matches the given color + shape; enter sideways (heading error ≤ 5°, \|u\| ≤ 0.25 m/s, \|v\| > 0.3 m/s for ≥ 2 s) |
| 4 | Buoy search | Circle 3 colored buoys (red/green clockwise, yellow counter-clockwise) |
| 5 | WP2 station keeping | Same as WP1 |
| 6 | Obstacle field | Reach the exit gate without leaving the geofence; path not known in advance |
| 7 | Exit gate | Pass through |

## 2. Environment

| Element | Definition |
|---|---|
| Frames | World x = East, y = North; control in NED (x = North, y = East, ψ clockwise from North) |
| Simulink inputs | GPS → N/E [m], odometry → ψ, u, v; perception topics (below) |
| Simulink outputs | `/wamv/thrusters/{left,right,bow}/thrust` [N]; `/tp/mission/state`, `/tp/mission/target` for Rviz |
| Perception topics | `/tp/gate`, `/tp/search`, `/tp/obstacle` (Vector3), `/tp/placard` (Twist), `/tp/vfh` (arc-bank command) |
| Obstacle field | Geofence N −46..−8, E −70..−30; four 22 m barriers form a serpentine; small buoys scattered |
| Middleware | ROS 2 Humble, `ROS_DOMAIN_ID=7`, `GZ_PARTITION=hy1`; Windows MATLAB ↔ WSL2 over the default NAT network |

The WAM-V model is generated from the VRX xacro plus our bow-thruster and sensor xacros (`sim/make_wamv.sh`). The world file is the course copy, unmodified.

## 3. Method

![Stateflow chart](docs/simulink/Mission_MissionChart.png)

| Block | Where | What it does |
|---|---|---|
| `cloud_node.py` | WSL | Level the cloud with IMU roll/pitch, drop water surface (≤ 0.3 m) and own hull, nearest point ahead |
| `camera_node.py` | WSL | Gate-pair center bearing, search-buoy color, dock placard color + shape (40-frame majority vote, circularity for shape) |
| `arc_avoidance.py` | WSL | Adapter around the competition arc-bank node (see below) |
| `viz_node.py`, `release_node.py` | WSL | Rviz markers (view only); release the boat on first thrust |
| `Navigation` | Simulink | GPS → N/E, ENU → NED |
| `Perception` | Simulink | Subscribe and mark each topic stale after 0.6 s |
| `Mission` | Simulink | **One Stateflow chart, 23 states**; bay selection (`pick_bay`) and detour point (`detour_pt`) are chart functions |
| `Guidance` | Simulink | LOS (gates), approach, station keeping, sideways docking, loiter vector field (buoys), arc-command following + geofence guard (obstacles) |
| `Control` | Simulink | Heading PD, surge PI, sway PI (structure from our KABOAT2026 model) |
| `Allocation` | Simulink | Heading-priority allocation to 3 thrusters |
| GCS | MATLAB | Satellite map + ψ/u/v/thrust plots with live RMS (`gcs_auto.m`) |

### Obstacle segment: goal-only arc-bank avoidance

Why the competition arc-bank node:
- It needs only the goal and the lidar cloud; it plans nothing ahead.
- It is our own tested code, so the adapter can wrap it without modifying it.
- Its output (speed + absolute heading) matches the Simulink mode-3 interface we already had.

Every cycle the node rolls out 21 constant-turn-rate arcs for 5 s, rejects arcs that hit lidar clusters, and picks the arc that makes the most goal progress with clearance. Simulink tracks the commanded heading and speed.

Two additions make it work in this world:

| Addition | Where | Why |
|---|---|---|
| Virtual fence points | `arc_avoidance.py` | The rope is 0.07 m thick and 0.3 m above water, so the node's height cut removes it. The adapter adds points along the known rope line (0.3 m spacing, within 20 m) to the cloud. The fence is competition information, not a path. |
| `ObsDetour` state (Bug-2 style) | Stateflow | A 22 m barrier next to the fence forms a concave pocket (local minimum). Entered when the goal is blocked within 4 m of the fence, or after 20 s without 1 m of progress. Gives a temporary goal perpendicular to the goal direction, on the side with more room inside the fence, computed online from position, goal and fence. Exits when the goal direction is clear and closer than at detour start. |
| Fence guard | Simulink `Guidance` | Within 1 m of the fence or outside it, steer back toward the interior at ≤ 0.4 m/s. |

| Arc-node parameter | Value | Note |
|---|---|---|
| `robot.max_speed_m_s` | 0.9 | = `U_OBS` in `setup.m` |
| `robot.max_yaw_rate_deg_s` | 20 | WAM-V turn rate |
| `robot.safety_radius_m` | 2.0 | half beam 1.23 m + 0.77 m margin; narrowest neck half-width 4.05 m |
| `plan.sim_time_sec` / `sim_steps` | 5.0 / 25 | longer horizon for a large hull |
| `lidar.min_height_m` / `max_height_m` | −1.45 / 1.0 | lidar is 1.78 m above water |
| `lidar.ignore_radius_m` | 2.2 | own hull |
| others | competition defaults | not tuned |

All other mission constants (course points, speeds, gains) are in [`setup.m`](setup.m).

### GCS

The GCS window ([`simulink/gcs_auto.m`](simulink/gcs_auto.m)) opens with the model. Left: satellite map with the course, track (yellow), hull and heading line (cyan/red), current target (magenta ×), and a header with the active Stateflow state, segment, time, heading, speed and thrust. Right: four live plots (D4 heading, D5 surge, D6 sway, D7 position; command dashed, actual solid), each titled with the running RMS against the course limit.

![GCS during the obstacle detour](docs/gcs/gcs_obstacle.png)

*Run E8 at t = 455 s, state `ObsDetour`: the magenta × is the temporary detour goal computed online. Rendered from the saved log with `tools/gcs_replay.m`; the live window looks the same. Labels are Korean (선수각 = heading, 속력 = speed, 추력 = thrust, 기준 = limit).*

## 4. Baselines

| Method | Type | Source |
|---|---|---|
| Pre-planned waypoints through the barrier necks | Path following (LOS) | Ours, first version; **violates** "path not known in advance" |
| Arc-bank node alone (goal only) | Reactive local planner | Our KABOAT2026 code, unmodified copy in `ros2/tp_perception/kaboat2026/` |
| **Arc-bank + fence points + `ObsDetour`** | Reactive + Bug-2 supervisor | This repo |

## 5. Experiments and results

All runs: full mission from the start line, `run_trial(900, 0)`, real-time factor ≈ 1, target placard red triangle (east bay = bay 3). Metrics come from `tp_summary.m` on the saved logs.

### Experiment path

| # | Run log | Change | Outcome |
|---|---|---|---|
| E1 | `191143` | Pre-planned waypoints, first heading gains | Done in 572.1 s, heading RMS 19.9° → doubled heading P/D |
| E2 | `192341` | Same, new gains | Done in 481.7 s, but picked **bay 1 (wrong)**; every later run picked bay 3 |
| E3 | `193827` | Waypoint baseline, final | Done in **486.2 s**, heading RMS **5.06°**, fence 100 % → rejected: path known in advance |
| E4 | `200735` | Arc node, Simulink subscribes `/vfh/command` (Twist) | Aborted at start: Simulink bus field-count error → adapter relays it as Vector3 `/tp/vfh` |
| E5 | (no log) | Arc node via relay | Deadlock in front of the third barrier: rope not in cloud → **virtual fence points** |
| E6 | `203122` | + fence points | Done, but fence inside **80.1 %** (oscillated in a pocket, guard disabled outside) → **`ObsDetour` + stronger guard** |
| **E7** | **`204741`** | **+ `ObsDetour`, guard** | **Done in 521.8 s, fence 100 %** |
| **E8** | **`221808`** | **Repeat of E7** | **Done in 517.3 s, fence 100 %** |
| **E9** | **`20261207_170018`** | **Fresh `git clone` of this repo, stack and model started from the clone** | **Done in 536.2 s, fence 100 %** |

### Final results

| Metric | E3 waypoints (baseline) | E6 arc + fence pts | **E7 final** | **E8 final** | **E9 final (clone)** |
|---|---|---|---|---|---|
| Path known in advance | yes | no | **no** | **no** | **no** |
| Run time [s] ↓ | 486.2 | 504.3 | **521.8** | **517.3** | **536.2** |
| Inside geofence [%] ↑ | 100 | 80.1 | **100** | **100** | **100** |
| Dock bay | 3 (correct) | 3 | **3** | **3** | **3** |
| WP1 / WP2 hold (≤ 0.1 m/s in 5 m) [s] ↑ | 17.2 / 6.6 | 20.5 / 6.5 | **27.5 / 6.5** | **27.8 / 6.7** | **9.5 / 6.6** |
| Sideways docking: max heading error / max \|u\| / time \|v\| > 0.3 | 0.7° / 0.07 / 17.8 s | 0.7° / 0.06 / 16.0 s | **0.7° / 0.06 / 16.8 s** | **0.7° / 0.07 / 16.3 s** | **0.8° / 0.06 / 18.2 s** |
| Heading RMS [deg] ↓ | 5.06 | 35.77 | **15.94** | **14.28** | **23.19** |
| Surge RMS [m/s] ↓ | 0.036 | 0.090 | **0.054** | **0.053** | **0.068** |
| Sway RMS, docking [m/s] ↓ | 0.028 | 0.028 | **0.027** | **0.032** | **0.029** |
| Position RMS, holding [m] ↓ | 0.41 | 0.38 | **0.42** | **0.40** | **0.42** |

State sequence of E8 (`docs/results/run_20261203_221808_transitions.csv`): … `WP2Hold` 362.1 s → `ObsEntry` 375.3 → `Obstacle` 385.4 → `ObsDetour` 440.0 → `Obstacle` 471.8 → `Goal` 516.2 → `Done` 520.3.

![GCS at mission end, E8](docs/gcs/gcs_done.png)

*GCS at the end of E8 (state `Done`, t = 530 s) with the full track and final RMS values.*

![Commands vs. actual, E8](docs/results/run_20261203_221808_plots.png)

| Failure (E6, fence breach) | Final (E7) |
|---|---|
| ![E6](docs/results/run_20261203_203122_track.png) | ![E7](docs/results/run_20261203_204741_track.png) |

### Takeaways
- A purely reactive planner is not enough when long walls meet the fence: the pocket is a local minimum. One supervisory state (`ObsDetour`) fixed it without giving the planner any path.
- Thin boundary objects must reach the planner. Here the fence was known but invisible to the lidar filter, and that alone caused the deadlock.
- Segments 1–5 behaved the same across the arc runs (holds, docking metrics within run-to-run noise), so the arc changes did not disturb the rest of the mission.

### Limitations
- Heading RMS is 14–23° vs. 5° for the waypoint version, and it varies between runs. Most of it comes from step changes in the arc-bank heading command and the detour; the command is not smoothed in Simulink yet.
- Run time 517–536 s is above the 450 s full-score target.
- Only three runs of the final configuration. No randomized obstacle layouts were tested.
- The Twist subscriber error in Simulink (E4) is worked around with a Vector3 relay; the root cause is not identified.
- Fence points use the known fence coordinates from the course spec, not perception.

## 6. Usage

Tested on Windows 11 + WSL2 Ubuntu 22.04, ROS 2 Humble, Gazebo Garden, VRX humble branch (2.4.1), MATLAB R2024b. Windows and WSL use the **same repo folder** (`C:\...\KABOAT2026-VRX` = `/mnt/c/.../KABOAT2026-VRX`). Run every command from the repo root.

### Setup

WSL (once):
```bash
# ROS 2 Humble, Gazebo Garden and VRX: build osrf/vrx (humble branch) in ~/vrx_ws
sudo apt install ros-humble-cv-bridge ros-humble-sensor-msgs-py ros-humble-xacro python3-opencv python3-numpy
git clone https://github.com/junesummer01/KABOAT2026-VRX.git   # e.g. under /mnt/c/Users/<you>/
```
If VRX is elsewhere: `VRX_WS=/path/to/vrx_ws bash run_all.sh`.

Windows MATLAB R2024b with Simulink, Stateflow and ROS Toolbox. No build step: `simulink/TP_auto.slx` is included, and `simulink/build_tp_auto.m` regenerates it from scratch.

### Demo (with GCS)

1. WSL — world, boat, perception nodes, Rviz2:
   ```bash
   bash run_all.sh            # options: norviz | headless
   ```
   Wait for `준비 완료` ("ready").
2. Windows MATLAB:
   ```matlab
   cd 'C:\path\to\KABOAT2026-VRX'
   setup
   open_system('simulink/TP_auto')    % press Run
   ```
   The model checks topics, measures the real-time factor for 4 s, opens the GCS, and stops itself 10 s after `Done` (thrust 0, log saved, summary printed).
3. Stop everything (WSL): `Ctrl+C`, or `bash stop.sh` from another terminal. Always do this; a leftover `gz sim` keeps eating memory.

### Evaluate (headless repeat runs)

```matlab
S = run_trial(900, 0);   % max 900 s, no GCS window
plot_run;                % newest log -> logs/run_<time>_track.png, _plots.png
load docs/results/run_20261203_221808.mat; tp_summary(S);   % re-print a saved run
gcs_replay('docs/results/run_20261203_221808.mat', 455, 'docs/gcs/gcs_obstacle.png')   % GCS screenshot at t = 455 s
```

Change the target placard in `setup.m`: `DOCK_TARGET_COLOR` (1 red, 2 green, 3 blue, 4 orange, 5 yellow), `DOCK_TARGET_SHAPE` (1 triangle, 2 circle, 3 square).

Common problems:
- MATLAB sees no topics → `ROS_DOMAIN_ID` in WSL and `ros_domain_id` in `setup.m` must match (both 7). `tp_auto_init` sets MATLAB's global ROS 2 profile DomainID to this value.
- `cv_bridge` crashes with NumPy 2 from `~/.local` → `run_all.sh` already sets `PYTHONNOUSERSITE=1`.
- `.sh` fails with `$'\r'` → the files must keep LF endings (`.gitattributes` enforces this).

## 7. Repository layout

```
run_all.sh / stop.sh        WSL: start / stop world, boat, perception nodes, Rviz2
setup.m                     All constants: course points, speeds, gains, ROS domain
simulink/
  build_tp_auto.m           Builds TP_auto.slx from scratch (the model is never edited by hand)
  TP_auto.slx               The autonomy model (one Stateflow chart)
  tp_auto_init.m / _stop.m  InitFcn (domain, topic check, RTF pacing, GCS) / StopFcn (thrust 0, log, summary)
  gcs_auto.m                GCS: satellite map + 4 live plots with RMS
  tp_summary.m, gcs_tags.m  Run summary / log column order
ros2/tp_perception/         Perception nodes (single Python files, no colcon build)
  arc_avoidance.py          Adapter: topic mapping, virtual fence points, /tp/vfh relay
  kaboat2026/               Competition arc-bank node, unmodified copy
sim/                        Launch file, WAM-V xacros, Rviz config, world (course copy)
tools/                      run_trial.m (headless run), plot_run.m (figures), gcs_replay.m (GCS screenshot from a log), export_screens.m
docs/results/               Logs and figures of the runs cited above (E3, E6–E9)
docs/gcs/                   GCS screenshots (rendered with gcs_replay.m)
docs/simulink/              Screenshots of every subsystem and the Stateflow chart
docs/notes/README_ko.md     Original Korean notes (segment-by-segment details)
```

Left out: other run logs, the full-mission screen recording (906 MB, over GitHub's file limit), and MATLAB build artifacts (`slprj/`, `*.slxc`, `+bus_conv_fcns/`). These are regenerated on the first run.

## 8. Simplifications / Notes

- Simulation only; perception thresholds were tuned in this world's lighting and buoy models.
- Course points (gates, waypoints, dock, buoys, geofence, exit gate) come from the course spec and are stored in `setup.m`. Inside the obstacle field only the exit-gate center is used as a goal.
- Buoy search uses the known buoy positions for the approach and the camera only for color.
- The WAM-V is held in place until the first thrust (`release_node.py`) so the start is repeatable.
- Code comments, console output and figure labels are in Korean.
