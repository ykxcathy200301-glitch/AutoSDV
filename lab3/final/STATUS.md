# Final project (corridor) - status 2026-12-18

Branch `final-project`. Previous version: `git checkout before-uturn-fix`.
Tested in the simulator only, **not on the car**.

| Challenge | Sim | Notes (sim, 2026-12-18) |
|---|---|---|
| Parking (35) | PASS | `segment_run.sh 1`: stops at (-7.88, 1.14), waits 5 s, leaves to 21 |
| U-turn | PASS | `segment_run.sh 2`: round the loop (y down to -12.1), ends on 310 |
| Speed (310 -> 405) | PASS | `segment_run.sh 4`: max 2.62 m/s, >= 2.4 m/s for 2.1 s |
| Obstacle (317) | PASS | `segment_run.sh 3` + `sim_obstacle.py`: stops 5.6 m before the box, goes on 0.2 s after it is removed |
| Full round | PASS | `full_run.sh`: 175 s, max 2.64 m/s on 405 |

## Changes
- **Map:** U-turn area rebuilt with one-way lanes 610 (south) / 630 (north) and a smooth loop 615 + 620-623. 310 split into 310 (slow, speed bump) + 405 (fast). Parking lanelets at 2 km/h.
- `planning_rc/velocity_smoother.param.yaml`: `post_sparse_min_interval_distance` 1.0 -> 0.5
- `planning_rc/trajectory_checker.param.yaml`: curvature threshold 1.2 -> 1.5 (**please confirm**)
- `autosdv_speed_limit/config/speed_limit.yaml`: `max_speed_kmh` 3 -> 10

## Test scripts (`lab3/final/`)
```bash
# terminal 1 (sim). --parser python: with the default (Rust) parser the trajectory follower
# runs on wall time, the actuator drops every command and the car never moves (see Troubleshooting)
play_launch launch --parser python autosdv_lab3 lab3_planning_sim.launch.xml map_path:=$PWD/lab3/map rviz:=false
lab3/final/full_run.sh                         # terminal 2: full round (sim only)
lab3/final/segment_run.sh 2                    # terminal 2: one segment (sim or car)
lab3/final/sim_obstacle.py                     # obstacle in the sim: start it, then segment_run.sh 3
```
The sim needs a fast machine: on 2 or 8 vCPUs (e2-standard) the perception rate check fails and
autonomous mode is never available. It ran on 16 vCPUs.
- `full_run.sh`: parking -> U-turn -> speed -> end of 317, prints `PASS` / `FAILED: <reason>`.
- `segment_run.sh N`: 1 parking, 2 U-turn, 3 obstacle, 4 speed. Add `--no-init` if the start pose was set in RViz.
  **On the car, place it on the segment's start marker first.** Obstacle: place it after starting, remove it once the car stops; it continues by itself.
- `sim_obstacle.py` (sim only): the sim has no perceived objects, and `obstacle_stop` ignores bare point clouds,
  so a dummy box is invisible to the planner. The script publishes the box as an UNKNOWN object (as the car's
  perception would), removes it after the car has stood in front of it for 5 s, and restores the sim.

## Goal points
Autoware drives to one goal at a time; the scripts send the next one on arrival.
Goals are **our choice** (a point inside the right lanelet), set in a table at the top of each script.

| Segment | Start | Goal(s) |
|---|---|---|
| 1 parking | 7: (0.0, 0.28) west | 35: (-8.25, 1.1), wait 5 s, 21: (-16.0, -0.8) |
| 2 U-turn | 610: (-21.8, -5.0) south | 310: (-21.66, -1.0) north (not on 630: see below) |
| 3 obstacle | 317: (-20.0, 24.0) east | 317: (-3.0, 25.62) |
| 4 speed | 310: (-21.66, -1.0) north | 317: (-18.0, 24.2) |

- **To match the real markers:** put the car on the marker and copy x, y (and z, w) from
  `ros2 topic echo /api/vehicle/kinematics --once --field pose.pose.pose`.
- A goal must be inside a lanelet and face along it. Heading θ: `qz = sin(θ/2)`, `qw = cos(θ/2)`.
- Changing goals doesn't change the map. The map only changes if a marker is outside its lanelets.
- A goal must not be within ~1 m of the path's start: the planner then cuts the path at the goal.
  610 and 630 lie side by side, so the U-turn goal is on 310, after the loop.

## Map editing rules
Run `full_run.sh` after every map change.
- One-way lanelets only (`one_way=no` makes route requests hang).
- Radius >= 1.0 m on every curve, including joins between lanelets.
- Split long curves into ~60-90 deg lanelets (otherwise the centerline cuts inside).
- Lane width >= 0.7 m.

## Troubleshooting
| Symptom | Fix |
|---|---|
| Car doesn't move, `mrm state 3` | `ros2 topic echo /planning/planning_validator/validation_status --once \| grep false`; restart after fixing |
| Change has no effect / stuck at 0.83 m/s | restart the sim / stack; `max_speed_kmh` must be <= 10 |
| Sim: car never moves, `routing=2`, gear PARK; actuator log `Ignoring control commands: header stamp is more than 10 s from this node's clock` | start the sim with `--parser python` (see Test scripts) |
| Sim: `The target mode is not available`; `/autoware/perception/topic_rate_check/objects` WARN | the machine is too slow (objects < 5 Hz); use more cores |
| Car weaves or can't hold the loop (real car) | calibrate steering: `just lab2 steer-hold` / `steer-fit` |

## Our decisions
| Decision | Why |
|---|---|
| Parking = stop in side lanelet 35, wait 5 s | simpler than Autoware's pull-over; the bay was already in the map |
| Speed on 310 + 405, obstacle on 317 | the two long straights |
| Max 10 km/h (2.78 m/s), not 3 m/s | hard cap in the speed-limit node |
| 2-3.6 km/h elsewhere | under the 1 m/s limit; >= 2 so the car doesn't stall |
| Curvature 1.5, resampling 0.5 m | needed for the U-turn |

## Open questions
1. TA: is 2.6 m/s enough, or must it be 3 m/s?
2. OK to raise the curvature threshold to 1.5?
3. Where are the speed bump and the parking marker?
4. `stop_margin` is 5.0 m (`planning_rc/obstacle_stop.param.yaml`): the car stops 5.6 m before the obstacle,
   a quarter of 317. Place the obstacle >= 7 m past the start, or lower the margin (then re-test).

## To do
- [x] Test `segment_run.sh` 1-4 in the sim
- [x] Obstacle on 317 in the sim
- [ ] Obstacle on 317 on the car
- [ ] Car: localization in the U-turn room, parking corners (R 0.65-0.77 m)
- [ ] Recording, videos, presentation, submission files
