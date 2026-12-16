# Final project (corridor) - status 2026-12-16

Branch `final-project`. Previous version: `git checkout before-uturn-fix`.
Tested in the simulator only, **not on the car**.

| Challenge | Sim | Notes |
|---|---|---|
| Parking (35) | PASS | stops ~0.45 m before the goal |
| U-turn | PASS | area rebuilt in the map |
| Speed (310 -> 405) | PASS | 1.0 m/s, then up to 2.6 m/s |
| Obstacle (317) | not tested | |
| Full round | PASS | ~3.5 min |

## Changes
- **Map:** U-turn area rebuilt with one-way lanes 610 (south) / 630 (north) and a smooth loop 615 + 620-623. 310 split into 310 (slow, speed bump) + 405 (fast). Parking lanelets at 2 km/h.
- `planning_rc/velocity_smoother.param.yaml`: `post_sparse_min_interval_distance` 1.0 -> 0.5
- `planning_rc/trajectory_checker.param.yaml`: curvature threshold 1.2 -> 1.5 (**please confirm**)
- `autosdv_speed_limit/config/speed_limit.yaml`: `max_speed_kmh` 3 -> 10

## Test scripts (`lab3/final/`)
```bash
just lab3 planning-sim lab3/map rviz:=false   # terminal 1 (sim; rviz:=false if no display)
lab3/final/full_run.sh                         # terminal 2: full round (sim only)
lab3/final/segment_run.sh 2                    # terminal 2: one segment (sim or car)
```
- `full_run.sh`: parking -> U-turn -> speed -> end of 317, prints `PASS` / `FAILED: <reason>`.
- `segment_run.sh N`: 1 parking, 2 U-turn, 3 obstacle, 4 speed. Add `--no-init` if the start pose was set in RViz.
  **On the car, place it on the segment's start marker first.** Obstacle: place it after starting, remove it once the car stops; it continues by itself.

## Goal points
Autoware drives to one goal at a time; the scripts send the next one on arrival.
Goals are **our choice** (a point inside the right lanelet), set in a table at the top of each script.

| Segment | Start | Goal(s) |
|---|---|---|
| 1 parking | 7: (0.0, 0.28) west | 35: (-8.25, 1.1), wait 5 s, 21: (-16.0, -0.8) |
| 2 U-turn | 610: (-21.8, -5.0) south | 630: (-21.0, -5.0) north |
| 3 obstacle | 317: (-20.0, 24.0) east | 317: (-3.0, 25.62) |
| 4 speed | 310: (-21.66, -1.0) north | 317: (-18.0, 24.2) |

- **To match the real markers:** put the car on the marker and copy x, y (and z, w) from
  `ros2 topic echo /api/vehicle/kinematics --once --field pose.pose.pose`.
- A goal must be inside a lanelet and face along it. Heading θ: `qz = sin(θ/2)`, `qw = cos(θ/2)`.
- Changing goals doesn't change the map. The map only changes if a marker is outside its lanelets.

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

## To do
- [ ] Test `segment_run.sh` 1-4 in the sim
- [ ] Obstacle on 317 (sim, then car)
- [ ] Car: localization in the U-turn room, parking corners (R 0.65-0.77 m)
- [ ] Recording, videos, presentation, submission files
