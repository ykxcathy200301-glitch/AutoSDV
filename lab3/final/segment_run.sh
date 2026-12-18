#!/bin/bash
# Run ONE challenge segment, in the simulator or on the real car.
#   lab3/final/segment_run.sh 1           # 1 parking | 2 U-turn | 3 obstacle | 4 speed
#   lab3/final/segment_run.sh 2 --no-init # skip setting the start pose (you set it in RViz)
#
# Sim:  the start pose teleports the car to the segment start.
# Car:  PUT THE CAR ON THE SEGMENT START FIRST (facing the driving direction). The start pose is then
#       only the initial guess for NDT. Check in RViz that the scan sits on the walls before driving.
#
# Stops with FAILED if a route is refused, an emergency stop happens, or the car does not arrive.
# Obstacle segment: the car stops in front of the obstacle and continues by itself once it is removed.

# ---------------------------------------------------------------------------------------------
# GOAL POINTS: edit here.   name="x y qz qw"   (map frame; qz/qw = heading, see STATUS.md)
# Measure real markers with:  ros2 topic echo /api/vehicle/kinematics --once --field pose.pose.pose
# ---------------------------------------------------------------------------------------------
S1_START="0.0 0.28 0.999 -0.033"      # 1 parking:  lanelet 7, facing west
S1_PARK="-8.25 1.1 0.999 -0.044"      #             parking bay (lanelet 35); car stops ~0.45 m before it
S1_END="-16.0 -0.8 0.999 -0.035"      #             lanelet 21, after leaving the bay
PARK_WAIT=5                           #             seconds to wait in the bay

S2_START="-21.8 -5.0 -0.707 0.707"    # 2 U-turn:   lanelet 610, corridor, facing south
S2_END="-21.66 -1.0 0.735 0.678"     #             lanelet 310, facing north (= the speed start). Not on 630:
                                      #             610 and 630 lie side by side, so a goal there is <1 m
                                      #             from the start lane and the planner cuts the path before the loop

S3_START="-20.0 24.0 0.047 0.999"     # 3 obstacle: lanelet 317, facing east
S3_END="-3.0 25.62 0.047 0.999"       #             end of 317 (put the obstacle in between)

S4_START="-21.66 -1.0 0.735 0.678"    # 4 speed:    lanelet 310, facing north
S4_END="-18.0 24.2 0.047 0.999"       #             lanelet 317, just after the corner
# ---------------------------------------------------------------------------------------------

SEG=$1; INIT=1; [ "$2" = "--no-init" ] && INIT=0
case "$SEG" in 1|2|3|4) ;; *) echo "usage: $0 <1|2|3|4> [--no-init]   (1 parking, 2 U-turn, 3 obstacle, 4 speed)"; exit 1;; esac
ARRIVE_TIMEOUT=120; [ "$SEG" = "3" ] && ARRIVE_TIMEOUT=600   # obstacle: time to remove it

API=autoware_adapi_v1_msgs/srv
st(){ ros2 topic echo /api/routing/state --once 2>/dev/null | grep state | awk '{print $2}'; }
mrm(){ ros2 topic echo /api/fail_safe/mrm_state --once 2>/dev/null | grep -m1 state | awk '{print $2}'; }
fail(){ echo "!! FAILED: $1 (routing=$(st) mrm=$(mrm))"
        echo "   check: ros2 topic echo /planning/planning_validator/validation_status --once | grep false"
        echo "   check: ros2 topic echo /api/planning/velocity_factors --once"
        kill -INT $LOG 2>/dev/null; exit 1; }
stop_clear(){ ros2 service call /api/operation_mode/change_to_stop $API/ChangeOperationMode >/dev/null
              ros2 service call /api/routing/clear_route $API/ClearRoute >/dev/null; }
init(){ read x y qz qw <<< "$1"
  ros2 service call /api/localization/initialize $API/InitializeLocalization \
   "{pose: [{header: {frame_id: map}, pose: {pose: {position: {x: $x, y: $y, z: 0.0}, orientation: {z: $qz, w: $qw}}}}]}" \
   | grep "success=True" >/dev/null || fail "initialize"; }
go(){ read x y qz qw <<< "$2"
  echo "== $(date +%T) $1"
  stop_clear
  timeout 20 ros2 service call /api/routing/set_route_points $API/SetRoutePoints \
   "{header: {frame_id: map}, goal: {position: {x: $x, y: $y, z: 0.0}, orientation: {z: $qz, w: $qw}}}" \
   | grep "success=True" >/dev/null || fail "route to $1"
  sleep 2
  ros2 service call /api/operation_mode/change_to_autonomous $API/ChangeOperationMode \
   | grep "success=True" >/dev/null || fail "autonomous for $1"
  local end=$((SECONDS + ARRIVE_TIMEOUT))   # wall seconds: each ros2 echo call takes a few s
  while [ $SECONDS -lt $end ]; do
    [ "$(st)" = "3" ] && { echo "   $(date +%T) arrived"; return; }
    [ "$(mrm)" != "1" ] && fail "emergency stop during $1"
    sleep 1
  done
  fail "no arrival within $ARRIVE_TIMEOUT s for $1"
}

cat > /tmp/seg_log.py <<'PY'
import rclpy, time
from rclpy.qos import qos_profile_sensor_data
from autoware_adapi_v1_msgs.msg import VehicleKinematics
rclpy.init(); n=rclpy.create_node('seg_log'); f=open('/tmp/seg_log.csv','w')
def cb(m):
    p=m.pose.pose.pose.position
    f.write(f"{time.time():.2f},{p.x:.2f},{p.y:.2f},{m.twist.twist.twist.linear.x:.2f}\n"); f.flush()
n.create_subscription(VehicleKinematics,'/api/vehicle/kinematics',cb,qos_profile_sensor_data)
try:
    rclpy.spin(n)
except BaseException:
    pass
PY
cat > /tmp/seg_sum.py <<'PY'
import sys
rows=[tuple(map(float,l.split(','))) for l in open('/tmp/seg_log.csv') if l.count(',')==3]
if not rows: print("no data"); sys.exit()
v=[r[3] for r in rows]
print("max v %.2f m/s | y range %.2f .. %.2f | total %.0f s"%(max(v),min(r[2] for r in rows),max(r[2] for r in rows),rows[-1][0]-rows[0][0]))
stops=[r for i,r in enumerate(rows[1:-1],1) if r[3]<0.01 and rows[i-1][3]>=0.01]
for r in stops: print("stopped at (%.2f, %.2f)"%(r[1],r[2]))
fast=[r[0] for r in rows if r[3]>=2.4]
if fast: print("time at >= 2.4 m/s: %.1f s"%(fast[-1]-fast[0]))
print("end: (%.2f, %.2f)"%(rows[-1][1],rows[-1][2]))
PY
python3 /tmp/seg_log.py & LOG=$!

stop_clear; sleep 2
if [ $INIT = 1 ]; then
  eval "START=\$S${SEG}_START"; init "$START"; sleep 3
fi
case $SEG in
  1) go "parking bay" "$S1_PARK"; echo "   waiting $PARK_WAIT s"; sleep $PARK_WAIT; go "leave the bay" "$S1_END";;
  2) go "U-turn" "$S2_END";;
  3) echo "   place the obstacle on 317 now; remove it once the car has stopped in front of it"
     go "obstacle" "$S3_END";;
  4) go "speed" "$S4_END";;
esac
kill -INT $LOG 2>/dev/null; wait $LOG 2>/dev/null
python3 /tmp/seg_sum.py
echo "== PASS (segment $SEG)"
