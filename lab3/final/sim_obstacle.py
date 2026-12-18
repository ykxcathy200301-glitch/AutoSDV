#!/usr/bin/env python3
"""Obstacle test for segment 3, SIMULATOR ONLY.

In the RC planning sim, /perception/object_recognition/objects comes from
empty_objects_publisher (always empty), and obstacle_stop in planning_rc ignores bare
point clouds (check_inside: pointcloud: false). So a dummy box never stops the car in the
sim. On the car, perception turns the box into an UNKNOWN object.

This script plays that part: it pauses empty_objects_publisher, publishes the objects
topic itself at 20 Hz, adds a 0.3 m UNKNOWN box on 317 once the car moves, removes it
after the car has stood in front of it for 5 s, and resumes empty_objects_publisher.

  terminal 2:  lab3/final/sim_obstacle.py          # start this first
  terminal 3:  lab3/final/segment_run.sh 3
"""
import math
import os
import signal
import subprocess
import time
import uuid

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from autoware_perception_msgs.msg import ObjectClassification, PredictedObject, PredictedObjects, Shape

OX, OY, YAW, SIZE = -12.0, 24.76, 0.0925, 0.3   # box on lanelet 317 (map frame), along the lane
HOLD = 5.0                                      # s the car must stand still before the box goes

pids = [int(p) for p in subprocess.run(
    ['pgrep', '-f', 'lib/autoware_dummy_perception_publisher/empty_objects_publisher'],
    capture_output=True, text=True).stdout.split()]


def resume(*_):
    for p in pids:
        try:
            os.kill(p, signal.SIGCONT)
        except ProcessLookupError:
            pass


rclpy.init()
n = rclpy.create_node('sim_obstacle')
pub = n.create_publisher(PredictedObjects, '/perception/object_recognition/objects', 10)
st = {'x': None, 'y': None, 'v': 0.0}
on = [False]
oid = list(uuid.uuid4().bytes)


def on_odom(m):
    st['x'], st['y'], st['v'] = m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x


def tick():
    m = PredictedObjects()
    m.header.frame_id = 'map'
    m.header.stamp = n.get_clock().now().to_msg()
    if on[0]:
        o = PredictedObject()
        o.object_id.uuid = oid
        o.existence_probability = 1.0
        c = ObjectClassification()
        c.label, c.probability = ObjectClassification.UNKNOWN, 1.0
        o.classification = [c]
        p = o.kinematics.initial_pose_with_covariance.pose
        p.position.x, p.position.y, p.position.z = OX, OY, SIZE / 2
        p.orientation.z, p.orientation.w = math.sin(YAW / 2), math.cos(YAW / 2)
        o.shape.type = Shape.BOUNDING_BOX
        o.shape.dimensions.x = o.shape.dimensions.y = o.shape.dimensions.z = SIZE
        m.objects = [o]
    pub.publish(m)


def spin(sec):
    end = time.time() + sec
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.02)


n.create_subscription(Odometry, '/localization/kinematic_state', on_odom, qos_profile_sensor_data)
n.create_timer(0.05, tick)
spin(1.0)                       # our publisher runs before the other one pauses: no rate gap
for p in pids:
    os.kill(p, signal.SIGSTOP)
signal.signal(signal.SIGTERM, lambda *a: (resume(), exit(1)))
try:
    print(f'empty_objects_publisher paused; waiting for the car to move (start segment_run.sh 3)', flush=True)
    while st['v'] < 0.1:
        spin(0.2)
    on[0] = True
    print(f'car moving at ({st["x"]:.2f}, {st["y"]:.2f}); box placed at ({OX:.2f}, {OY:.2f})', flush=True)
    still = None
    t0 = time.time()
    while time.time() - t0 < 120:
        spin(0.1)
        if abs(st['v']) < 0.01:
            still = still or time.time()
            if time.time() - still > HOLD:
                break
        else:
            still = None
    if still:
        gap = OX - st['x']
        print(f'STOPPED at ({st["x"]:.2f}, {st["y"]:.2f}): {gap - SIZE / 2:.2f} m from the box face '
              f'(base_link); held {HOLD:.0f} s', flush=True)
    else:
        print(f'FAILED: the car never stopped for the box (x={st["x"]:.2f})', flush=True)
    on[0] = False
    print('box removed', flush=True)
    t0 = time.time()
    while time.time() - t0 < 30 and abs(st['v']) < 0.05:
        spin(0.1)
    print(f'moving again after {time.time() - t0:.1f} s' if abs(st['v']) >= 0.05
          else 'FAILED: the car did not move again within 30 s', flush=True)
finally:
    resume()
    print('empty_objects_publisher resumed', flush=True)
