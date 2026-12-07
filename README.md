# KABOAT2026-VRX — Full-mission autonomy for a WAM-V in the Haeyangnuri VRX world

Course project for *Autonomous Navigation Capstone Design 2* (2026 Fall). · [한국어](#빠른-실행)

A three-thruster WAM-V runs the seven-segment KABOAT composite mission from the start line to the exit gate in one continuous, unattended run in Gazebo/VRX.
Decision, guidance, control and thrust allocation live in **one Simulink model with a single Stateflow chart**; ROS 2 Python nodes only do perception and publish commands.
Obstacle avoidance uses our KABOAT2026 competition arc-bank node (unmodified copy) and is given **only the final goal point** — no pre-planned path.

## Quick start

Requires WSL2 Ubuntu 22.04 with ROS 2 Humble, Gazebo Garden and VRX built in `~/vrx_ws`, and Windows MATLAB R2024b with Simulink, Stateflow and ROS Toolbox. Both sides use the same repo folder. Full setup: [6. Usage](#6-usage).

**1. WSL terminal** — start the world, boat, perception nodes and Rviz2:
```bash
cd /mnt/c/path/to/KABOAT2026-VRX
bash run_all.sh            # wait for "준비 완료" (ready). Options: norviz | headless
```

**2. Windows MATLAB** — run the mission:
```matlab
cd 'C:\path\to\KABOAT2026-VRX'
setup
open_system('simulink/TP_auto')    % press Run; the GCS opens and the model stops itself 10 s after Done
```
Headless instead: `S = run_trial(900, 0); plot_run;`

**3. Stop** (WSL): `Ctrl+C` in the `run_all.sh` terminal, or `bash stop.sh`.

> **TL;DR**
> A pre-planned serpentine path finished the obstacle field in **486 s** with heading RMS **5.1°**, but it knew the path in advance, which the task forbids.
> Swapping in the goal-only arc-bank node first deadlocked (the 0.07 m geofence rope is invisible to the lidar height cut) and then breached the fence (**80.1 %** inside).
> Injecting virtual fence points and adding a Bug-2 style `ObsDetour` state (a temporary goal when stuck) gave three clean runs: **517–536 s**, **100 %** inside the fence.
> Lengthening the arc look-ahead from 4.5 m to **10.8 m** (5 → 12 s) made the detour unnecessary: three runs crossed the obstacle field with **only the entry and exit points** (86–91 s, 30 % faster than with the detour), **100 %** inside the fence. The two clean full runs took **461.3 s and 485.9 s** with heading RMS **9.9–11.1°**.
> Open issues: heading RMS is still about 2× the 5° limit, 461 s is still above the 450 s full-score target, and one of the three runs (E10) failed docking for a reason not yet found.

![Track of the final run](docs/results/run_20261208_002109_track.png)

*Run E12 (`20261208_002109`), no detour. Color = active Stateflow state id. Yellow bars = 22 m barriers, red box = geofence, star = exit-gate goal. Axis labels are Korean (동 = East, 북 = North).*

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
| `Mission` | Simulink | **One Stateflow chart, 23 states**; bay selection (`pick_bay`) and detour point (`detour_pt`, used only with `OBS_DETOUR = 1`) are chart functions |
| `Guidance` | Simulink | LOS (gates), approach, station keeping, sideways docking, loiter vector field (buoys), arc-command following + geofence guard (obstacles) |
| `Control` | Simulink | Heading PD, surge PI, sway PI (structure from our KABOAT2026 model) |
| `Allocation` | Simulink | Heading-priority allocation to 3 thrusters |
| GCS | MATLAB | Satellite map + ψ/u/v/thrust plots with live RMS (`gcs_auto.m`) |

### Obstacle segment: goal-only arc-bank avoidance

Why the competition arc-bank node:
- It needs only the goal and the lidar cloud; it plans nothing ahead.
- It is our own tested code, so the adapter can wrap it without modifying it.
- Its output (speed + absolute heading) matches the Simulink mode-3 interface we already had.

Every cycle the node rolls out 21 constant-turn-rate arcs for 12 s (10.8 m at 0.9 m/s), rejects arcs that hit lidar clusters, and picks the arc that makes the most goal progress with clearance. Simulink tracks the commanded heading and speed.

Additions for this world:

| Addition | Where | Why |
|---|---|---|
| Virtual fence points | `arc_avoidance.py` | The rope is 0.07 m thick and 0.3 m above water, so the node's height cut removes it. The adapter adds points along the known rope line (0.3 m spacing, within 20 m) to the cloud. The fence is competition information, not a path. |
| Longer look-ahead | `arc_avoidance.py` | A 22 m barrier next to the fence forms a concave pocket (local minimum). With 4.5 m arcs, the path into the pocket looked safe and pointed at the goal, so the boat entered, got blocked, backed out and re-entered. With 10.8 m arcs (about half a barrier), arcs into the pocket already hit the barrier or fence and are rejected before the boat commits. A straight run to the goal is likewise only taken when 10.8 m ahead is clear. |
| `ObsDetour` state (Bug-2 style), **off by default** | Stateflow | Used in E7–E9 with 5 s arcs; `OBS_DETOUR = 1` in `setup.m` turns it back on. Entered when the goal is blocked within 4 m of the fence, or after 20 s without 1 m of progress. Gives a temporary goal perpendicular to the goal direction, on the side with more room inside the fence, computed online. Exits when the goal direction is clear and closer than at detour start. |
| Fence guard | Simulink `Guidance` | Within 1 m of the fence or outside it, steer back toward the interior at ≤ 0.4 m/s. |

| Arc-node parameter | Value | Note |
|---|---|---|
| `robot.max_speed_m_s` | 0.9 | = `U_OBS` in `setup.m` |
| `robot.max_yaw_rate_deg_s` | 12 (was 20) | keeps rate × horizon = 144°, below the node's 150° guard and the 180° wrap in its scoring |
| `robot.safety_radius_m` | 2.0 | half beam 1.23 m + 0.77 m margin; narrowest neck half-width 4.05 m |
| `plan.sim_time_sec` / `sim_steps` | 12.0 / 60 (was 5.0 / 25) | arc length 10.8 m |
| `plan.cmd_horizon_sec` | 5.0 | commanded heading uses rate × 5 s (≤ 60°), so commands stay small |
| `plan.clearance_weight` | 1.0 (was 0.5) | prefer arcs with more room: stays mid-channel, away from corners |
| `lidar.min_height_m` / `max_height_m` | −1.45 / 1.0 | lidar is 1.78 m above water |
| `lidar.ignore_radius_m` | 2.2 | own hull |
| others | competition defaults | not tuned |

All other mission constants (course points, speeds, gains) are in [`setup.m`](setup.m).

### GCS

The GCS window ([`simulink/gcs_auto.m`](simulink/gcs_auto.m)) opens with the model. Left: satellite map with the course, track (yellow), hull and heading line (cyan/red), current target (magenta ×), and a header with the active Stateflow state, segment, time, heading, speed and thrust. Right: four live plots (D4 heading, D5 surge, D6 sway, D7 position; command dashed, actual solid), each titled with the running RMS against the course limit.

![GCS in the obstacle field, E12](docs/gcs/gcs_obstacle_e12.png)

*Run E12 at t = 420 s, state `Obstacle`, no detour: the magenta × is the exit-gate goal, the only point given. Rendered from the saved log with `tools/gcs_replay.m`; the live window looks the same. Labels are Korean (선수각 = heading, 속력 = speed, 추력 = thrust, 기준 = limit).*

![GCS during the obstacle detour, E8](docs/gcs/gcs_obstacle.png)

*Earlier configuration, run E8 at t = 455 s, state `ObsDetour`: here the magenta × is a temporary detour goal computed online.*

## 4. Baselines

| Method | Type | Source |
|---|---|---|
| Pre-planned waypoints through the barrier necks | Path following (LOS) | Ours, first version; **violates** "path not known in advance" |
| Arc-bank node alone (goal only) | Reactive local planner | Our KABOAT2026 code, unmodified copy in `ros2/tp_perception/kaboat2026/` |
| Arc-bank (5 s arcs) + fence points + `ObsDetour` | Reactive + Bug-2 supervisor | This repo, `OBS_DETOUR = 1` and the old arc parameters |
| **Arc-bank (12 s arcs) + fence points** | Reactive, goal only | This repo, default |

## 5. Experiments and results

All runs: full mission from the start line, `run_trial(900, 0)` (E10–E12: `run_trial(900, 1)` with GCS, screen-recorded), real-time factor ≈ 1, target placard red triangle (east bay = bay 3). Metrics come from `tp_summary.m` on the saved logs.

### Experiment path

| # | Run log | Change | Outcome |
|---|---|---|---|
| E1 | `191143` | Pre-planned waypoints, first heading gains | Done in 572.1 s, heading RMS 19.9° → doubled heading P/D |
| E2 | `192341` | Same, new gains | Done in 481.7 s, but picked **bay 1 (wrong)**; every later run picked bay 3 |
| E3 | `193827` | Waypoint baseline, final | Done in **486.2 s**, heading RMS **5.06°**, fence 100 % → rejected: path known in advance |
| E4 | `200735` | Arc node, Simulink subscribes `/vfh/command` (Twist) | Aborted at start: Simulink bus field-count error → adapter relays it as Vector3 `/tp/vfh` |
| E5 | (no log) | Arc node via relay | Deadlock in front of the third barrier: rope not in cloud → **virtual fence points** |
| E6 | `203122` | + fence points | Done, but fence inside **80.1 %** (oscillated in a pocket, guard disabled outside) → **`ObsDetour` + stronger guard** |
| E7 | `204741` | + `ObsDetour`, guard | Done in 521.8 s, fence 100 % |
| E8 | `221808` | Repeat of E7 | Done in 517.3 s, fence 100 % |
| E9 | `20261207_170018` | Fresh `git clone` of this repo, stack and model started from the clone | Done in 536.2 s, fence 100 % |
| E10 | `20261207_234156` | `ObsDetour` off; arcs 12 s / 12°/s, command horizon 5 s, clearance weight 1.0 | Obstacle field crossed with **no detour** (91.1 s), fence 100 %; but **docking failed**: `DockAlign` and `DockIn` each ran into their 60 s timeout and the boat never reached the bay. Only obstacle-segment settings changed; cause not found |
| **E11** | **`20261208_000251`** | **Repeat of E10** | **Done in 485.9 s, no detour, fence 100 %, docking correct** |
| **E12** | **`20261208_002109`** | **Repeat of E10** | **Done in 461.3 s, no detour, fence 100 %, docking correct** |

### Final results

| Metric | E3 waypoints (baseline) | E6 arc + fence pts | E8 detour | E9 detour (clone) | E10 long arcs | **E11 final** | **E12 final** |
|---|---|---|---|---|---|---|---|
| Path known in advance | yes | no | no | no | no | **no** | **no** |
| Points given in the obstacle field | full path | entry + exit | entry + exit + 1 temporary | entry + exit + 1 temporary | entry + exit | **entry + exit** | **entry + exit** |
| Run time [s] ↓ | 486.2 | 504.3 | 517.3 | 536.2 | 627.1 | **485.9** | **461.3** |
| Obstacle segment (`Obstacle` → `Goal`) [s] ↓ | 115.9 | 123.2 | 130.8 | 137.2 | 91.1 | **89.4** | **86.5** |
| Inside geofence [%] ↑ | 100 | 80.1 | 100 | 100 | 100 | **100** | **100** |
| Dock bay | 3 (correct) | 3 | 3 | 3 | not reached | **3** | **3** |
| WP1 / WP2 hold (≤ 0.1 m/s in 5 m) [s] ↑ | 17.2 / 6.6 | 20.5 / 6.5 | 27.8 / 6.7 | 9.5 / 6.6 | 20.7 / 7.0 | **23.2 / 6.6** | **17.0 / 6.8** |
| Sideways docking: max heading error / max \|u\| / time \|v\| > 0.3 | 0.7° / 0.07 / 17.8 s | 0.7° / 0.06 / 16.0 s | 0.7° / 0.07 / 16.3 s | 0.8° / 0.06 / 18.2 s | 62.4° / 0.08 / 0.0 s | **0.7° / 0.07 / 17.6 s** | **0.7° / 0.06 / 16.1 s** |
| Heading RMS [deg] ↓ | 5.06 | 35.77 | 14.28 | 23.19 | 29.27 | **9.93** | **11.08** |
| Surge RMS [m/s] ↓ | 0.036 | 0.090 | 0.053 | 0.068 | 0.255 | **0.046** | **0.053** |
| Sway RMS, docking [m/s] ↓ | 0.028 | 0.028 | 0.032 | 0.029 | 0.461 | **0.028** | **0.029** |
| Position RMS, holding [m] ↓ | 0.41 | 0.38 | 0.40 | 0.42 | 4.52 | **0.42** | **0.38** |

E10's surge, sway and position RMS are inflated by the failed docking, not by the obstacle segment.

State sequence of E12 (`docs/results/run_20261208_002109_transitions.csv`): … `WP2Hold` 352.1 s → `ObsEntry` 365.0 → `Obstacle` 374.1 → `Goal` 460.6 → `Done` 464.4. For comparison, E8: … `Obstacle` 385.4 → `ObsDetour` 440.0 → `Obstacle` 471.8 → `Goal` 516.2.

![GCS at mission end, E12](docs/gcs/gcs_done_e12.png)

*GCS at the end of E12 (state `Done`, t = 474 s) with the full track and final RMS values.*

![Commands vs. actual, E12](docs/results/run_20261208_002109_plots.png)

| Failure (E6, fence breach) | With detour (E8) | Longer arcs, no detour (E12) |
|---|---|---|
| ![E6](docs/results/run_20261203_203122_track.png) | ![E8](docs/results/run_20261203_221808_track.png) | ![E12](docs/results/run_20261208_002109_track.png) |

### Takeaways
- The pocket where a long wall meets the fence is a local minimum for a reactive planner, but how deep it is depends on the look-ahead. With arcs about half a barrier long (10.8 m vs. 22 m), arcs into the pocket are rejected before the boat enters, and the goal-only planner needed no supervisor in this layout.
- The longer look-ahead was also faster: 86–91 s through the obstacle field vs. 131–137 s with the detour and 116 s for the pre-planned path.
- Thin boundary objects must reach the planner. Here the fence was known but invisible to the lidar filter, and that alone caused the deadlock.
- Segments 1–5 behaved the same across the arc runs, except E10's docking failure (see Limitations).

### Limitations
- Heading RMS is 9.9–11.1° with the longer arcs (14–23° with the detour) vs. 5° for the waypoint version. It comes from step changes in the arc-bank heading command; the command is not smoothed in Simulink yet.
- Best run time 461.3 s, still above the 450 s full-score target.
- E10 failed docking (`DockAlign`/`DockIn` timeouts). Only obstacle-segment parameters differ from E11/E12, and docking succeeded in those two runs, so it looks like a separate intermittent issue, but it was not investigated.
- The arc node has no memory. The longer look-ahead is enough for this layout; longer walls or a deeper U-shaped dead end could trap it again (then `OBS_DETOUR = 1` is the fallback).
- Three runs of the long-arc configuration (two clean full runs). No randomized obstacle layouts were tested.
- After rebuilding the model with `build_tp_auto`, delete `slprj/`, `TP_auto.slxc` and `+bus_conv_fcns/` before the next run; stale caches caused the same bus field-count error as E4.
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
load docs/results/run_20261208_002109.mat; tp_summary(S);   % re-print a saved run
gcs_replay('docs/results/run_20261208_002109.mat', 420, 'docs/gcs/gcs_obstacle_e12.png')   % GCS screenshot at t = 420 s
gcs_video('docs/results/run_20261208_002109.mat', 'gcs_e12.mp4', 5)   % replay a log as a real-time GCS video
```

Obstacle-field options in `setup.m`: `OBS_DETOUR = 0` (default, goal only) or `1` (turn the `ObsDetour` state back on). The arc-node parameters are in `PARAMS` of `ros2/tp_perception/arc_avoidance.py`.

Change the target placard in `setup.m`: `DOCK_TARGET_COLOR` (1 red, 2 green, 3 blue, 4 orange, 5 yellow), `DOCK_TARGET_SHAPE` (1 triangle, 2 circle, 3 square).

Common problems:
- MATLAB sees no topics → `ROS_DOMAIN_ID` in WSL and `ros_domain_id` in `setup.m` must match (both 7). `tp_auto_init` sets MATLAB's global ROS 2 profile DomainID to this value.
- `cv_bridge` crashes with NumPy 2 from `~/.local` → `run_all.sh` already sets `PYTHONNOUSERSITE=1`.
- Bus field-count error at start after running `build_tp_auto` → delete `slprj/`, `TP_auto.slxc`, `+bus_conv_fcns/` and run again.
- Required GPS topic not visible after Rviz crashed → `bash stop.sh`, then `bash run_all.sh` again.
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
tools/                      run_trial.m (headless run), plot_run.m (figures), gcs_replay.m (GCS screenshot from a log), gcs_video.m (GCS video from a log), export_screens.m
docs/results/               Logs and figures of the runs cited above (E3, E6–E12)
docs/gcs/                   GCS screenshots (rendered with gcs_replay.m)
docs/simulink/              Screenshots of every subsystem and the Stateflow chart
docs/notes/README_ko.md     Original Korean notes (segment-by-segment details)
```

Left out: other run logs, the screen recordings of the full mission (Gazebo, Rviz, GCS; too large for GitHub), and MATLAB build artifacts (`slprj/`, `*.slxc`, `+bus_conv_fcns/`). These are regenerated on the first run.

## 8. Simplifications / Notes

- Simulation only; perception thresholds were tuned in this world's lighting and buoy models.
- Course points (gates, waypoints, dock, buoys, geofence, exit gate) come from the course spec and are stored in `setup.m`. Inside the obstacle field only the exit-gate center is used as a goal.
- Buoy search uses the known buoy positions for the approach and the camera only for color.
- The WAM-V is held in place until the first thrust (`release_node.py`) so the start is repeatable.
- Code comments, console output and figure labels are in Korean.

---
# 한국어

## KABOAT2026-VRX — 해양누리공원 VRX 월드에서 WAM-V 종합임무 자율운항

*자율운항 캡스톤디자인 2* (2026 가을) 텀프로젝트.

추진기 3개(선미 2 + 선수 1)를 단 WAM-V가 Gazebo/VRX에서 KABOAT 종합임무 일곱 구간을 출발선부터 종료 게이트까지 사람 손 없이 한 번에 돈다.
판단·유도·제어·추력배분은 **Simulink 모델 하나와 Stateflow 차트 하나**에 있고, ROS 2 파이썬 노드는 인지와 지령 발행만 한다.
장애물 회피는 KABOAT2026 대회용 아크뱅크 노드(원본 사본, 수정 없음)를 쓰며, **최종점 하나만** 준다. 미리 짠 경로는 없다.

### 빠른 실행

필요한 것: WSL2 Ubuntu 22.04 + ROS 2 Humble + Gazebo Garden + `~/vrx_ws`에 빌드한 VRX, Windows MATLAB R2024b + Simulink·Stateflow·ROS Toolbox. 두 쪽이 같은 레포 폴더를 쓴다. 자세한 설치는 아래 [6. 사용법](#6-사용법).

**1. WSL 터미널** — 월드, 배, 인지 노드, Rviz2 띄우기:
```bash
cd /mnt/c/경로/KABOAT2026-VRX
bash run_all.sh            # "준비 완료"가 찍힐 때까지 기다림. 옵션: norviz | headless
```

**2. Windows MATLAB** — 임무 실행:
```matlab
cd 'C:\경로\KABOAT2026-VRX'
setup
open_system('simulink/TP_auto')    % Run 버튼. GCS가 뜨고, Done 10초 뒤 스스로 멈춤
```
GCS 없이 돌릴 때: `S = run_trial(900, 0); plot_run;`

**3. 끄기** (WSL): `run_all.sh` 터미널에서 `Ctrl+C`, 또는 `bash stop.sh`.

> **요약**
> 지그재그 경로를 미리 짜 둔 방식은 장애물 구간을 포함해 **486 s**, 선수각 RMS **5.1°**로 완주했지만, 경로를 미리 알아 과제 조건에 어긋난다.
> 최종점만 주는 아크뱅크 노드로 바꾸자 처음에는 교착했고(0.07 m 경계 로프가 라이다 높이 컷에 걸러져 안 보임), 다음에는 경계를 벗어났다(경계 안 **80.1 %**).
> 가상 경계 점을 점군에 넣고 Bug-2 식 `ObsDetour` 상태(막히면 임시 목표)를 더하자 세 번 모두 완주했다: **517–536 s**, 경계 안 **100 %**.
> 아크 예측 길이를 4.5 m에서 **10.8 m**로 늘리자(5 → 12 s) 우회가 필요 없어졌다. 세 번 모두 **진입점과 종료점만으로** 장애물 구간을 지났고(86–91 s, 우회 때보다 30 % 빠름) 경계 안 **100 %**였다. 문제없이 끝난 두 번은 **461.3 s, 485.9 s**, 선수각 RMS **9.9–11.1°**.
> 남은 문제: 선수각 RMS가 기준 5°의 약 두 배이고, 461 s도 만점 기준 450 s를 넘으며, 세 번 중 한 번(E10)은 원인을 아직 못 찾은 도킹 실패가 있었다.

![최종 시행 항적](docs/results/run_20261208_002109_track.png)

*E12 시행(`20261208_002109`), 우회 없음. 색 = Stateflow 상태 번호, 노란 막대 = 22 m 차단벽, 빨간 사각형 = 가상경계선, 별 = 종료 게이트(최종점).*

### 1. 문제

| 항목 | 설정 |
|---|---|
| 시뮬레이터 | Gazebo Garden + VRX(humble 브랜치), 월드 `haeyangnuri`(강의 제공) |
| 배 | WAM-V, 선미 추진기 2 + 선수(횡) 추진기 1, 3D 라이다, 전방 카메라, GPS, IMU |
| 출발 | (북 −32, 동 0) 북향, Simulink가 처음 추력을 낼 때까지 묶어 둠 |
| 임무 | 일곱 구간을 순서대로, 한 번에, 사람 개입 없이 |
| 실격 | 장애물 구간 가상경계선 이탈 |
| 구조 규칙 | Stateflow 차트 하나, 유도·제어·배분은 Simulink, 파이썬은 인지·지령만 |
| 제출물 | `setup.m`, `run_all.sh`, `stop.sh`, 위성지도 + RMS가 붙은 실시간 플롯 넷의 GCS |

| # | 구간 | 통과 기준 (강의 요구조건) |
|---|---|---|
| 1 | 항로 게이트 (적·녹 6쌍) | 모든 게이트 통과 |
| 2 | WP1 위치유지 | 5 m 안, 0.1 m/s 이하, 5 s |
| 3 | 옆걸음 도킹 | 지정 색 + 모양 표식의 베이 선택, 옆걸음 진입 (선수각 오차 ≤ 5°, \|u\| ≤ 0.25 m/s, \|v\| > 0.3 m/s 2 s 이상) |
| 4 | 부표 탐색 | 색 부표 3개 선회 (빨강·초록 시계, 노랑 반시계) |
| 5 | WP2 위치유지 | WP1과 같음 |
| 6 | 장애물 구간 | 경계를 벗어나지 않고 종료 게이트 도달, 경로는 미리 모름 |
| 7 | 종료 게이트 | 통과 |

### 2. 환경

| 요소 | 정의 |
|---|---|
| 좌표 | 월드 x = 동, y = 북. 제어는 NED (x = 북, y = 동, ψ = 북에서 시계 방향) |
| Simulink 입력 | GPS → 북·동 [m], 오도메트리 → ψ, u, v, 인지 토픽 (아래) |
| Simulink 출력 | `/wamv/thrusters/{left,right,bow}/thrust` [N], Rviz용 `/tp/mission/state`, `/tp/mission/target` |
| 인지 토픽 | `/tp/gate`, `/tp/search`, `/tp/obstacle` (Vector3), `/tp/placard` (Twist), `/tp/vfh` (아크뱅크 지령) |
| 장애물 구간 | 경계 북 −46..−8, 동 −70..−30. 22 m 차단벽 넷이 지그재그 길을 만들고 작은 부표가 흩어져 있음 |
| 통신 | ROS 2 Humble, `ROS_DOMAIN_ID=7`, `GZ_PARTITION=hy1`. Windows MATLAB ↔ WSL2 기본 NAT 네트워크 |

WAM-V 모델은 VRX xacro에 선수 추진기·센서 xacro를 더해 만든다(`sim/make_wamv.sh`). 월드 파일은 강의 사본 그대로다.

### 3. 방법

| 블록 | 위치 | 하는 일 |
|---|---|---|
| `cloud_node.py` | WSL | IMU 롤·피치로 점군 수평 보정, 수면(0.3 m 이하)·자기 선체 제거, 앞쪽 최근접 점 |
| `camera_node.py` | WSL | 게이트 쌍 중심 방위, 탐색 부표 색, 도크 표식 색·모양 (40장 다수결, 모양은 원형도) |
| `arc_avoidance.py` | WSL | 대회 아크뱅크 노드를 감싼 어댑터 (아래) |
| `viz_node.py`, `release_node.py` | WSL | Rviz 마커(보기 전용), 첫 추력 때 배 풀기 |
| `Navigation` | Simulink | GPS → 북·동, ENU → NED |
| `Perception` | Simulink | 토픽 구독, 0.6 s 넘게 끊기면 "못 봄" |
| `Mission` | Simulink | **Stateflow 차트 하나, 23 상태**. 베이 선택(`pick_bay`)·우회점(`detour_pt`, `OBS_DETOUR = 1`일 때만)은 차트 함수 |
| `Guidance` | Simulink | LOS(게이트), 접근, 위치유지, 옆걸음 도킹, 선회 벡터장(부표), 아크 지령 추종 + 경계 가드(장애물) |
| `Control` | Simulink | 선수각 PD, 전후속도 PI, 횡속도 PI (KABOAT2026 모델 구조) |
| `Allocation` | Simulink | 선수각 우선 3 추진기 배분 |
| GCS | MATLAB | 위성지도 + ψ/u/v/위치 플롯, 실시간 RMS (`gcs_auto.m`) |

#### 장애물 구간: 최종점만 주는 아크뱅크 회피

아크뱅크 노드를 쓴 까닭:
- 최종점과 라이다 점군만 있으면 되고, 경로를 미리 짜지 않는다.
- 직접 만들어 검증한 코드라 수정 없이 어댑터로 감쌀 수 있다.
- 출력(속도 + 절대 선수각)이 기존 Simulink mode-3 이음새와 맞는다.

노드는 매 주기 선회율이 다른 원호 21개를 12 s 앞까지(0.9 m/s에서 10.8 m) 굴려 보고, 라이다 덩어리와 부딪히는 원호를 버린 뒤 여유를 두고 최종점에 가장 가까워지는 원호를 고른다. Simulink는 그 선수각·속도를 따라간다.

이 월드에서 돌게 하려고 더한 것:

| 추가 | 위치 | 까닭 |
|---|---|---|
| 가상 경계 점 | `arc_avoidance.py` | 로프가 굵기 0.07 m, 수면 위 0.3 m라 노드의 높이 컷에 걸러진다. 어댑터가 알려진 로프 선 위에 점(0.3 m 간격, 20 m 안)을 점군에 덧붙인다. 경계선은 대회 정보이지 경로가 아니다. |
| 긴 예측 길이 | `arc_avoidance.py` | 경계 옆 22 m 벽이 오목한 구석(국소 최소)을 만든다. 원호가 4.5 m면 구석으로 들어가는 길이 안전하고 최종점 쪽이라 들어갔다가 막히고, 돌아 나왔다 다시 들어가기를 되풀이했다. 원호가 10.8 m(벽 길이의 절반쯤)면 구석으로 향하는 원호는 이미 벽이나 경계에 닿아 들어가기 전에 버려진다. 최종점으로 곧장 가는 것도 10.8 m 앞이 비어 있을 때만 한다. |
| `ObsDetour` 상태 (Bug-2 식), **기본은 끔** | Stateflow | 5 s 원호를 쓴 E7–E9에서 사용. `setup.m`의 `OBS_DETOUR = 1`로 다시 켠다. 최종점 쪽이 막힌 채 경계 4 m 안에 몰리거나 20 s 동안 1 m도 못 가까워지면 들어가, 최종점 방향에 수직인 쪽 중 경계 안에서 더 넓은 쪽으로 임시 목표를 그 자리에서 계산해 준다. 최종점 쪽이 열리고 우회 시작 때보다 가까워지면 나온다. |
| 경계 가드 | Simulink `Guidance` | 경계 1 m 안이거나 밖이면 0.4 m/s 이하로 안쪽을 향하게 돌린다. |

| 아크 노드 파라미터 | 값 | 비고 |
|---|---|---|
| `robot.max_speed_m_s` | 0.9 | `setup.m`의 `U_OBS`와 같음 |
| `robot.max_yaw_rate_deg_s` | 12 (전 20) | 선회율 × 지평 = 144°로 노드 가드 150°와 점수 계산의 180° 넘김 아래로 |
| `robot.safety_radius_m` | 2.0 | 반폭 1.23 m + 여유 0.77 m, 가장 좁은 목의 반폭 4.05 m |
| `plan.sim_time_sec` / `sim_steps` | 12.0 / 60 (전 5.0 / 25) | 원호 길이 10.8 m |
| `plan.cmd_horizon_sec` | 5.0 | 지령 선수각은 선회율 × 5 s(60° 이하)라 지령이 크게 튀지 않음 |
| `plan.clearance_weight` | 1.0 (전 0.5) | 여유가 큰 원호 선호: 통로 가운데로, 구석에서 멀리 |
| `lidar.min_height_m` / `max_height_m` | −1.45 / 1.0 | 라이다가 수면 위 1.78 m |
| `lidar.ignore_radius_m` | 2.2 | 자기 선체 |
| 나머지 | 대회 기본값 | 튜닝 안 함 |

나머지 임무 상수(코스 지점, 속도, 게인)는 모두 [`setup.m`](setup.m)에 있다.

#### GCS

GCS 창([`simulink/gcs_auto.m`](simulink/gcs_auto.m))은 모델과 함께 뜬다. 왼쪽은 위성지도 위에 코스, 항적(노랑), 선체·선수 방향선(하늘·빨강), 현재 목표(분홍 ×)를 그리고, 위에 현재 Stateflow 상태·구간·시간·선수각·속력·추력을 보인다. 오른쪽은 실시간 플롯 넷(D4 선수각, D5 전후속도, D6 횡속도, D7 위치. 점선 = 명령, 실선 = 실제)이고, 각 제목에 요구조건 기준과 함께 RMS를 갱신한다.

![장애물 구간 GCS, E12](docs/gcs/gcs_obstacle_e12.png)

*E12 시행 t = 420 s, 상태 `Obstacle`, 우회 없음. 분홍 ×는 주어진 유일한 점인 종료 게이트 목표다. 저장된 기록을 `tools/gcs_replay.m`으로 다시 그린 화면이며, 실제 창과 같다.*

![장애물 우회 중 GCS, E8](docs/gcs/gcs_obstacle.png)

*이전 구성, E8 시행 t = 455 s, 상태 `ObsDetour`. 여기서 분홍 ×는 그 자리에서 계산한 임시 우회 목표다.*

### 4. 비교 방법

| 방법 | 종류 | 출처 |
|---|---|---|
| 차단벽 목을 잇는 경로점 미리 지정 | 경로 추종 (LOS) | 첫 버전. "경로를 미리 모름" 조건 **위반** |
| 아크뱅크 노드만 (최종점만) | 반응형 지역 계획 | KABOAT2026 코드, `ros2/tp_perception/kaboat2026/`의 원본 사본 |
| 아크뱅크(5 s 원호) + 경계 점 + `ObsDetour` | 반응형 + Bug-2 상위 판단 | 이 레포, `OBS_DETOUR = 1` + 이전 아크 설정 |
| **아크뱅크(12 s 원호) + 경계 점** | 반응형, 최종점만 | 이 레포, 기본 |

### 5. 실험과 결과

모든 시행: 출발선부터 전 구간, `run_trial(900, 0)`(E10–E12는 GCS를 띄운 `run_trial(900, 1)`, 화면 녹화), 실시간 비율 ≈ 1, 지정 표식 빨강 삼각형(동쪽 베이 = 베이 3). 수치는 저장된 기록에 `tp_summary.m`을 돌린 값이다.

#### 실험 흐름

| # | 기록 | 바꾼 것 | 결과 |
|---|---|---|---|
| E1 | `191143` | 경로점 미리 지정, 처음 선수각 게인 | 572.1 s 완주, 선수각 RMS 19.9° → 선수각 P/D 두 배 |
| E2 | `192341` | 같은 방식, 새 게인 | 481.7 s 완주, 그러나 **베이 1(오답)** 선택. 이후 모든 시행은 베이 3 |
| E3 | `193827` | 경로점 방식 최종 | **486.2 s** 완주, 선수각 RMS **5.06°**, 경계 100 % → 경로를 미리 알아 기각 |
| E4 | `200735` | 아크 노드, Simulink가 `/vfh/command`(Twist) 구독 | 출발 직후 중단: Simulink 버스 필드 수 오류 → 어댑터가 Vector3 `/tp/vfh`로 중계 |
| E5 | (기록 없음) | 중계로 아크 노드 연결 | 세 번째 벽 앞에서 교착: 로프가 점군에 없음 → **가상 경계 점** |
| E6 | `203122` | + 경계 점 | 완주했지만 경계 안 **80.1 %** (구석에서 출렁이다 경계 밖에서 가드가 꺼짐) → **`ObsDetour` + 강한 가드** |
| E7 | `204741` | + `ObsDetour`, 가드 | 521.8 s 완주, 경계 100 % |
| E8 | `221808` | E7 반복 | 517.3 s 완주, 경계 100 % |
| E9 | `20261207_170018` | 이 레포를 새로 `git clone` 해 사본에서 시뮬레이터·모델 실행 | 536.2 s 완주, 경계 100 % |
| E10 | `20261207_234156` | `ObsDetour` 끔, 원호 12 s / 12°/s, 지령 지평 5 s, 여유 가중치 1.0 | 장애물 구간을 **우회 없이** 통과(91.1 s), 경계 100 %. 그러나 **도킹 실패**: `DockAlign`·`DockIn`이 각각 60 s 제한 시간까지 가서 배가 베이에 닿지 못함. 바꾼 것은 장애물 구간 설정뿐이고 원인은 못 찾음 |
| **E11** | **`20261208_000251`** | **E10 반복** | **485.9 s 완주, 우회 없음, 경계 100 %, 도킹 정답** |
| **E12** | **`20261208_002109`** | **E10 반복** | **461.3 s 완주, 우회 없음, 경계 100 %, 도킹 정답** |

#### 최종 결과

| 지표 | E3 경로점 (기준) | E6 아크 + 경계 점 | E8 우회 | E9 우회 (사본) | E10 긴 원호 | **E11 최종** | **E12 최종** |
|---|---|---|---|---|---|---|---|
| 경로를 미리 앎 | 예 | 아니오 | 아니오 | 아니오 | 아니오 | **아니오** | **아니오** |
| 장애물 구간에서 준 점 | 경로 전체 | 진입 + 종료 | 진입 + 종료 + 임시 1 | 진입 + 종료 + 임시 1 | 진입 + 종료 | **진입 + 종료** | **진입 + 종료** |
| 주행 시간 [s] ↓ | 486.2 | 504.3 | 517.3 | 536.2 | 627.1 | **485.9** | **461.3** |
| 장애물 구간 (`Obstacle` → `Goal`) [s] ↓ | 115.9 | 123.2 | 130.8 | 137.2 | 91.1 | **89.4** | **86.5** |
| 경계 안 [%] ↑ | 100 | 80.1 | 100 | 100 | 100 | **100** | **100** |
| 도킹 베이 | 3 (정답) | 3 | 3 | 3 | 못 닿음 | **3** | **3** |
| WP1 / WP2 유지 (5 m 안 0.1 m/s 이하) [s] ↑ | 17.2 / 6.6 | 20.5 / 6.5 | 27.8 / 6.7 | 9.5 / 6.6 | 20.7 / 7.0 | **23.2 / 6.6** | **17.0 / 6.8** |
| 옆걸음 도킹: 최대 선수각 오차 / 최대 \|u\| / \|v\| > 0.3 시간 | 0.7° / 0.07 / 17.8 s | 0.7° / 0.06 / 16.0 s | 0.7° / 0.07 / 16.3 s | 0.8° / 0.06 / 18.2 s | 62.4° / 0.08 / 0.0 s | **0.7° / 0.07 / 17.6 s** | **0.7° / 0.06 / 16.1 s** |
| 선수각 RMS [deg] ↓ | 5.06 | 35.77 | 14.28 | 23.19 | 29.27 | **9.93** | **11.08** |
| 전후속도 RMS [m/s] ↓ | 0.036 | 0.090 | 0.053 | 0.068 | 0.255 | **0.046** | **0.053** |
| 횡속도 RMS, 도킹 [m/s] ↓ | 0.028 | 0.028 | 0.032 | 0.029 | 0.461 | **0.028** | **0.029** |
| 위치 RMS, 유지 [m] ↓ | 0.41 | 0.38 | 0.40 | 0.42 | 4.52 | **0.42** | **0.38** |

E10의 전후속도·횡속도·위치 RMS가 큰 것은 장애물 구간이 아니라 도킹 실패 때문이다.

E12 상태 전이 (`docs/results/run_20261208_002109_transitions.csv`): … `WP2Hold` 352.1 s → `ObsEntry` 365.0 → `Obstacle` 374.1 → `Goal` 460.6 → `Done` 464.4. 비교용 E8: … `Obstacle` 385.4 → `ObsDetour` 440.0 → `Obstacle` 471.8 → `Goal` 516.2.

![완주 시점 GCS, E12](docs/gcs/gcs_done_e12.png)

*E12 완주 시점 GCS (상태 `Done`, t = 474 s). 전체 항적과 최종 RMS.*

| 실패 (E6, 경계 이탈) | 우회 사용 (E8) | 긴 원호, 우회 없음 (E12) |
|---|---|---|
| ![E6](docs/results/run_20261203_203122_track.png) | ![E8](docs/results/run_20261203_221808_track.png) | ![E12](docs/results/run_20261208_002109_track.png) |

#### 배운 점
- 긴 벽이 경계와 만나는 구석은 반응형 계획기의 국소 최소지만, 얼마나 깊은지는 예측 길이에 달렸다. 원호를 벽 길이의 절반쯤(22 m 중 10.8 m)으로 늘리자 구석으로 가는 원호가 들어가기 전에 버려져, 이 배치에서는 상위 판단 없이 최종점만으로 통과했다.
- 긴 예측은 더 빠르기도 했다: 장애물 구간 86–91 s, 우회를 쓸 때 131–137 s, 미리 짠 경로 116 s.
- 가는 경계 물체는 계획기에 보여야 한다. 경계는 알고 있었지만 라이다 필터에 걸러져 안 보였고, 그것만으로 교착이 났다.
- 아크 시행들에서 구간 1–5는 같게 동작했다. 예외는 E10의 도킹 실패다(한계 참고).

#### 한계
- 선수각 RMS가 긴 원호에서 9.9–11.1°(우회 때 14–23°)로, 경로점 방식 5°보다 크다. 아크뱅크 선수각 지령의 계단 변화에서 나오며, Simulink에서 지령을 아직 다듬지 않았다.
- 가장 빠른 주행 461.3 s도 만점 기준 450 s를 넘는다.
- E10은 도킹에 실패했다(`DockAlign`/`DockIn` 제한 시간). E11·E12와 다른 것은 장애물 구간 설정뿐이고 두 시행에서는 도킹이 됐으므로 별개의 간헐적 문제로 보이지만, 조사하지 않았다.
- 아크 노드에는 기억이 없다. 이 배치에서는 긴 예측으로 충분했지만, 벽이 더 길거나 U자로 깊은 막다른 곳이면 다시 갇힐 수 있다(그때는 `OBS_DETOUR = 1`).
- 긴 원호 구성은 세 번 돌렸다(문제없이 완주 두 번). 장애물 배치를 바꿔 본 시험은 없다.
- `build_tp_auto`로 모델을 다시 만든 뒤에는 다음 실행 전에 `slprj/`, `TP_auto.slxc`, `+bus_conv_fcns/`를 지운다. 남은 캐시가 E4와 같은 버스 필드 수 오류를 냈다.
- Simulink Twist 구독 오류(E4)는 Vector3 중계로 우회했고 근본 원인은 못 찾았다.
- 경계 점은 인지가 아니라 요구조건의 경계 좌표를 쓴다.

### 6. 사용법

시험 환경: Windows 11 + WSL2 Ubuntu 22.04, ROS 2 Humble, Gazebo Garden, VRX humble 브랜치(2.4.1), MATLAB R2024b. Windows와 WSL이 **같은 레포 폴더**를 쓴다(`C:\...\KABOAT2026-VRX` = `/mnt/c/.../KABOAT2026-VRX`). 모든 명령은 레포 루트에서 실행한다.

#### 설치

WSL (한 번):
```bash
# ROS 2 Humble, Gazebo Garden, VRX: osrf/vrx(humble 브랜치)를 ~/vrx_ws 에 빌드
sudo apt install ros-humble-cv-bridge ros-humble-sensor-msgs-py ros-humble-xacro python3-opencv python3-numpy
git clone https://github.com/junesummer01/KABOAT2026-VRX.git   # 예: /mnt/c/Users/<사용자>/ 아래
```
VRX가 다른 자리에 있으면 `VRX_WS=/경로/vrx_ws bash run_all.sh`.

Windows MATLAB R2024b + Simulink, Stateflow, ROS Toolbox. 빌드 단계는 없다. `simulink/TP_auto.slx`가 들어 있고, `simulink/build_tp_auto.m`이 처음부터 다시 만든다.

#### 실행 (GCS 포함)

1. WSL — 월드, 배, 인지 노드, Rviz2:
   ```bash
   bash run_all.sh            # 옵션: norviz | headless
   ```
   `준비 완료`가 찍힐 때까지 기다린다.
2. Windows MATLAB:
   ```matlab
   cd 'C:\경로\KABOAT2026-VRX'
   setup
   open_system('simulink/TP_auto')    % Run 버튼
   ```
   모델이 토픽을 확인하고 4 s 동안 실시간 비율을 잰 뒤 GCS를 띄운다. `Done` 10 s 뒤 스스로 멈춘다(추력 0, 기록 저장, 요약 출력).
3. 끝내기 (WSL): `Ctrl+C` 또는 다른 터미널에서 `bash stop.sh`. 꼭 끈다. `gz sim`이 남으면 메모리를 계속 먹는다.

#### 평가 (GCS 없이 반복 시행)

```matlab
S = run_trial(900, 0);   % 최대 900 s, GCS 창 없이
plot_run;                % 가장 최근 기록 -> logs/run_<시각>_track.png, _plots.png
load docs/results/run_20261208_002109.mat; tp_summary(S);   % 저장된 시행 요약 다시 보기
gcs_replay('docs/results/run_20261208_002109.mat', 420, 'docs/gcs/gcs_obstacle_e12.png')   % t = 420 s GCS 화면
gcs_video('docs/results/run_20261208_002109.mat', 'gcs_e12.mp4', 5)   % 기록을 실시간 속도 GCS 영상으로
```

장애물 구간 선택은 `setup.m`에서: `OBS_DETOUR = 0`(기본, 최종점만) 또는 `1`(`ObsDetour` 상태 다시 켜기). 아크 노드 파라미터는 `ros2/tp_perception/arc_avoidance.py`의 `PARAMS`에 있다.

지정 표식은 `setup.m`에서 바꾼다: `DOCK_TARGET_COLOR` (1 빨강, 2 초록, 3 파랑, 4 주황, 5 노랑), `DOCK_TARGET_SHAPE` (1 삼각형, 2 원, 3 네모).

자주 나는 문제:
- MATLAB에서 토픽이 안 보임 → WSL의 `ROS_DOMAIN_ID`와 `setup.m`의 `ros_domain_id`가 같아야 한다(둘 다 7). `tp_auto_init`이 MATLAB 전체 ROS 2 프로필 DomainID를 이 값으로 바꾼다.
- `~/.local`의 NumPy 2 때문에 `cv_bridge`가 죽음 → `run_all.sh`가 이미 `PYTHONNOUSERSITE=1`을 건다.
- `build_tp_auto` 뒤 시작하자마자 버스 필드 수 오류 → `slprj/`, `TP_auto.slxc`, `+bus_conv_fcns/`를 지우고 다시 실행.
- Rviz가 죽은 뒤 필수 GPS 토픽이 안 보임 → `bash stop.sh` 후 `bash run_all.sh` 다시.
- `.sh`가 `$'\r'` 오류 → 줄끝이 LF여야 한다(`.gitattributes`가 고정).

### 7. 레포 구성

```
run_all.sh / stop.sh        WSL: 월드·배·인지 노드·Rviz2 띄우기 / 끄기
setup.m                     모든 상수: 코스 지점, 속도, 게인, ROS 도메인
simulink/
  build_tp_auto.m           TP_auto.slx 를 처음부터 만든다 (모델은 손으로 고치지 않는다)
  TP_auto.slx               자율운항 모델 (Stateflow 차트 하나)
  tp_auto_init.m / _stop.m  InitFcn(도메인·토픽 확인·RTF 페이싱·GCS) / StopFcn(추력 0·기록·요약)
  gcs_auto.m                GCS: 위성지도 + RMS 실시간 플롯 넷
  tp_summary.m, gcs_tags.m  주행 요약 / 기록 열 순서
ros2/tp_perception/         인지 노드 (단일 파이썬 파일, colcon 빌드 불필요)
  arc_avoidance.py          어댑터: 토픽 이음, 가상 경계 점, /tp/vfh 중계
  kaboat2026/               대회 아크뱅크 노드, 원본 사본
sim/                        런치 파일, WAM-V xacro, Rviz 설정, 월드 (강의 사본)
tools/                      run_trial.m(자동 시행), plot_run.m(그림), gcs_replay.m(기록으로 GCS 화면), gcs_video.m(기록으로 GCS 영상), export_screens.m
docs/results/               위에 인용한 시행의 기록·그림 (E3, E6–E12)
docs/gcs/                   GCS 화면 (gcs_replay.m 으로 생성)
docs/simulink/              서브시스템 전부와 Stateflow 차트 캡처
docs/notes/README_ko.md     처음 쓴 한국어 노트 (구간별 상세)
```

뺀 것: 다른 시행 기록, 전 구간 화면 녹화(Gazebo·Rviz·GCS, GitHub에 올리기엔 큼), MATLAB 빌드 산출물(`slprj/`, `*.slxc`, `+bus_conv_fcns/`). 빌드 산출물은 첫 실행 때 다시 생긴다.

### 8. 단순화 / 참고

- 시뮬레이션만 했다. 인지 문턱값은 이 월드의 조명과 부표 모델에 맞춰 정했다.
- 코스 지점(게이트, WP, 도크, 부표, 경계, 종료 게이트)은 강의 요구조건에서 가져와 `setup.m`에 둔다. 장애물 구간 안에서는 종료 게이트 중심만 목표로 쓴다.
- 부표 탐색은 접근에 알려진 부표 위치를 쓰고, 카메라는 색 확인에만 쓴다.
- 출발을 매번 같게 하려고 첫 추력 때까지 WAM-V를 묶어 둔다(`release_node.py`).
- 코드 주석, 콘솔 출력, 그림 라벨은 한국어다.
