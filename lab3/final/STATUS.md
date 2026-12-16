# Final project (corridor) - status 2026-12-16

Branch `final-project`. To go back to the version before today's changes: `git checkout before-uturn-fix`.
Tested in the RC planning simulator only, **not on the car**.

| Challenge | Sim | Notes |
|---|---|---|
| Parking (35) | PASS | stops ~0.45 m before the goal |
| U-turn | PASS | area rebuilt in the map |
| Speed (310 -> 405) | PASS | 1.0 m/s, then peak 2.6 m/s (>= 2.4 for 2.5 s) |
| Obstacle (317) | not tested | |
| Full round | PASS | ~3.5 min, no emergency stop |

## Changes
- **Map:** bidirectional 52 and the sharp U-turn loop replaced by one-way lanes 610 (south) / 630 (north) and a smooth loop 615 + 620-623 (R >= 1.0 m). 310 split into 310 (3.6 km/h, speed bump) + 405 (fast). Parking lanelets 35/38/45 at 2 km/h.
- `planning_rc/velocity_smoother.param.yaml`: `post_sparse_min_interval_distance` 1.0 -> 0.5
- `planning_rc/trajectory_checker.param.yaml`: curvature threshold 1.2 -> 1.5 (**please confirm**)
- `autosdv_speed_limit/config/speed_limit.yaml`: `max_speed_kmh` 3 -> 10

## Full-round sim test: `lab3/final/full_run.sh`
Drives one full round in the planning simulator and checks it:
1. Puts the car at the start of 7 (sim only: it sets the pose directly, not for the real car).
2. Sends three routes in order and waits for arrival after each:
   parking in 35 -> wait 5 s -> U-turn -> 310 -> speed segment -> end of 317.
3. Logs position and speed the whole time, then prints a summary per segment
   (max speed, where it parked, time at >= 2.4 m/s).
4. Stops with `FAILED: <reason>` if a route is refused, the car triggers an emergency stop,
   or it does not arrive within 2 min. Prints `PASS` if everything worked (~3.5 min).

```bash
cd ~/lab3/team6/AutoSDV
just lab3 planning-sim lab3/map rviz:=false   # terminal 1, leave it running (rviz:=false when there is no display)
lab3/final/full_run.sh                         # terminal 2, after ~1 min
```
### Goal points
Autoware drives to **one goal at a time** and stops there. A goal is a pose in the map frame:
a position (x, y in meters) and a heading, written as a quaternion (`qz`, `qw`).
The script sends the goals below in order. When the car arrives, it sends the next one.

| Step in `full_run.sh` | Lanelet | x | y | qz | qw | Facing |
|---|---|---|---|---|---|---|
| Start pose (sim only, teleports the car) | 7 | 0.0 | 0.28 | 0.999 | -0.033 | west |
| Goal 1: parking (then waits 5 s) | 35 | -8.25 | 1.1 | 0.999 | -0.044 | west |
| Goal 2: after the U-turn | 310 | -21.66 | -1.0 | 0.735 | 0.678 | north |
| Goal 3: end of the round | 317 | -3.0 | 25.62 | 0.047 | 0.999 | east |

These goals are **our own choice**, not given by the course. Each one is a point inside the right
lanelet, facing along the lane. The PDF only says each segment has start/stop markers and that we
define the parking coordinates. The car stops about 0.45 m **before** a goal.

**Changing a goal** only means editing the numbers in the `go ...` lines of `full_run.sh`.
The map does not change. Rules:
- the point must be inside a lanelet, or the route is refused (`success=False`);
- the heading must match the lane's driving direction. Moving a point along the same lane keeps the same `qz`/`qw`;
  for a new heading θ (radians, 0 = east, counterclockwise): `qz = sin(θ/2)`, `qw = cos(θ/2)`;
- the parking goal must stay inside lanelet 35.

**To match the real markers:** put the car on each marker, read its pose with
`ros2 topic echo /api/vehicle/kinematics --once`, and copy x, y (and the orientation z, w) into the script.

The map itself only needs changes if a marker falls outside the lanelets that host its challenge
(e.g. the speed bump outside the first 10 m of 310). The point cloud only needs rebuilding if the
room itself changes.

## Map editing rules
Breaking any of these brings back problems we fixed today. Run `full_run.sh` after every map change.
- **One-way lanelets only.** A `one_way=no` lanelet makes route requests hang; the sim then needs a restart.
- **Radius >= 1.0 m on every curve**, including where two lanelets join (the car's minimum is ~0.88 m,
  and the validator rejects anything tighter than 0.67 m).
- **Split long curves** into lanelets of ~60-90 deg each. A single strongly bent lanelet gets a wrong
  centerline that cuts inside the curve.
- **Lane width >= 0.7 m.**

## Troubleshooting
| Symptom | Fix |
|---|---|
| Car doesn't move, `mrm state 3` (emergency stop) | `ros2 topic echo /planning/planning_validator/validation_status --once \| grep false` shows which check failed; restart after fixing |
| Speed or config change has no effect / car stuck at 0.83 m/s | settings are read only at startup: restart the sim / stack. `max_speed_kmh` must be <= 10, or it falls back to 3 |
| Car weaves on straights or can't hold the U-turn loop (real car) | steering ratio `-1000` is uncalibrated (`docs/known-config-defects.md` section 8): `just lab2 steer-hold` / `steer-fit` |

## Our decisions (not given by the PDF)
| Decision | Why / note |
|---|---|
| Parking = stop in a side lanelet (35), not Autoware's pull-over (`goal_planner`) | simpler; Guilhem's map already had the bay. Wait 5 s ("few seconds") |
| Speed segment on 310 (slow, first 10 m) + 405 (fast); obstacle on 317 | the two long straights. Order in a round: parking, U-turn, speed, obstacle (PDF lists obstacle before speed) |
| Max speed 10 km/h (2.78 m/s), not 3 m/s | hard cap in the speed-limit node |
| Lanelet speeds: 2-3.6 km/h outside 405 | under the PDF's 1 m/s; 2 km/h minimum so the real car does not stall |
| Curvature threshold 1.5, resampling 0.5 m | needed for the U-turn loop |

## Open questions
1. TA: is 2.6 m/s enough, or must it be 3 m/s? (the node caps at 10 km/h = 2.78 m/s)
2. OK to raise the curvature threshold to 1.5?
3. Where are the speed bump and the parking marker?
## To do
- [ ] Obstacle on 317 (sim, then car)
- [ ] Car tests: localization in the U-turn room, parking corners (R 0.65-0.77 m)
- [ ] Demo mission script, recording, videos, presentation, submission files
