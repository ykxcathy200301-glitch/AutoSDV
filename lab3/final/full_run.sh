#!/bin/bash
# Full-round test in the RC planning simulator:
#   start of 7 -> parking (35) -> wait 5 s -> U-turn -> 310 -> speed (405) -> end of 317
# Run in terminal 2, about 1 min after:  just lab3 planning-sim lab3/map rviz:=false
# SIM ONLY: it teleports the car to the start with /api/localization/initialize.
API=autoware_adapi_v1_msgs/srv
st(){ ros2 topic echo /api/routing/state --once 2>/dev/null | grep state | awk '{print $2}'; }
mrm(){ ros2 topic echo /api/fail_safe/mrm_state --once 2>/dev/null | grep -m1 state | awk '{print $2}'; }
fail(){ echo "!! FAILED: $1 (routing=$(st) mrm=$(mrm))"; echo "   check: ros2 topic echo /planning/planning_validator/validation_status --once | grep false"; kill $LOG 2>/dev/null; exit 1; }
go(){ # name x y qz qw
  echo "== $(date +%T) $1"
  ros2 service call /api/operation_mode/change_to_stop $API/ChangeOperationMode >/dev/null
  ros2 service call /api/routing/clear_route $API/ClearRoute >/dev/null
  timeout 20 ros2 service call /api/routing/set_route_points $API/SetRoutePoints \
   "{header: {frame_id: map}, goal: {position: {x: $2, y: $3, z: 0.0}, orientation: {z: $4, w: $5}}}" | grep "success=True" >/dev/null || fail "route to $1"
  sleep 2
  ros2 service call /api/operation_mode/change_to_autonomous $API/ChangeOperationMode | grep "success=True" >/dev/null || fail "autonomous for $1"
  local end=$((SECONDS + 120))   # wall seconds: each ros2 echo call takes a few s
  while [ $SECONDS -lt $end ]; do
    [ "$(st)" = "3" ] && { echo "   $(date +%T) arrived"; return; }
    [ "$(mrm)" != "1" ] && fail "emergency stop during $1"
    sleep 1
  done
  fail "no arrival within 120 s for $1"
}
cat > /tmp/full_log.py <<'PY'
# Logs /api/vehicle/kinematics (x, y, speed) to /tmp/full_log.csv until killed.
import rclpy, time
from rclpy.qos import qos_profile_sensor_data
from autoware_adapi_v1_msgs.msg import VehicleKinematics
rclpy.init(); n=rclpy.create_node('full_log'); f=open('/tmp/full_log.csv','w')
def cb(m):
    p=m.pose.pose.pose.position
    f.write(f"{time.time():.2f},{p.x:.2f},{p.y:.2f},{m.twist.twist.twist.linear.x:.2f}\n"); f.flush()
n.create_subscription(VehicleKinematics,'/api/vehicle/kinematics',cb,qos_profile_sensor_data)
try:
    rclpy.spin(n)
except BaseException:
    pass
PY
cat > /tmp/full_sum.py <<'PY'
# Per-segment summary of /tmp/full_log.csv (written by full_log.py).
rows=[tuple(map(float,l.split(','))) for l in open('/tmp/full_log.csv') if l.count(',')==3]
t0=rows[0][0]
def seg(name,cond):
    s=[r for r in rows if cond(r[1],r[2])]
    if not s: print(f"{name:14s} no samples"); return
    v=[r[3] for r in s]
    print(f"{name:14s} max v {max(v):.2f} m/s   y range {min(r[2] for r in s):6.2f} .. {max(r[2] for r in s):6.2f}")
seg("parking bay",  lambda x,y: -9.4<x<-7.1 and 0.5<y<2)          # lanelet 35
seg("U-turn room",  lambda x,y: x<-19 and y<-8.6)
seg("310 slow",     lambda x,y: x<-21 and -2<y<7)
seg("405 fast",     lambda x,y: x<-21 and 7<y<22)
stop=[r for r in rows if -9.4<r[1]<-7.1 and 0.5<r[2]<2 and r[3]<0.01]
print("parked at: (%.2f, %.2f)"%(stop[0][1],stop[0][2]) if stop else "parked at: never stopped in 35")
fast=[r[0] for r in rows if r[3]>=2.4]
print("time at >= 2.4 m/s: %.1f s"%((fast[-1]-fast[0]) if fast else 0))
print("end: (%.2f, %.2f), total %.0f s"%(rows[-1][1],rows[-1][2],rows[-1][0]-t0))
PY
python3 /tmp/full_log.py & LOG=$!
ros2 service call /api/operation_mode/change_to_stop $API/ChangeOperationMode >/dev/null
ros2 service call /api/routing/clear_route $API/ClearRoute >/dev/null
sleep 2
ros2 service call /api/localization/initialize $API/InitializeLocalization \
 "{pose: [{header: {frame_id: map}, pose: {pose: {position: {x: 0.0, y: 0.28, z: 0.0}, orientation: {z: 0.999, w: -0.033}}}}]}" | grep "success=True" >/dev/null || fail "initialize"
sleep 3
go "1 parking (35)"        -8.25  1.1   0.999 -0.044
sleep 5
go "2 U-turn -> 310"      -21.66 -1.0   0.735  0.678
go "3 speed -> end of 317" -3.0  25.62  0.047  0.999
kill -INT $LOG 2>/dev/null; wait $LOG 2>/dev/null
python3 /tmp/full_sum.py
echo "== PASS"