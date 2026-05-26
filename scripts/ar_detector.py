#!/usr/bin/env python3
"""
Simulated AR-tag detector.

Uses Gazebo ground-truth robot pose to compute which of the 8 wall tags
are within the camera field-of-view, then publishes a noisy range+bearing
observation. Because all tags share the same ID, it does NOT disclose
which physical tag was seen — the particle filter must sum over all 8.
"""

import math
import random

import rospy
import yaml
import numpy as np
from gazebo_msgs.msg import ModelStates
from particle_filter_localization.msg import ARDetection


def angle_diff(a, b):
    """Signed angular difference a - b, result in (-pi, pi]."""
    d = a - b
    while d > math.pi:
        d -= 2 * math.pi
    while d <= -math.pi:
        d += 2 * math.pi
    return d


class ARDetectorNode:
    def __init__(self):
        rospy.init_node("ar_detector")

        # Load tag map
        map_file = rospy.get_param("~tag_map_file")
        with open(map_file) as f:
            cfg = yaml.safe_load(f)
        self.tags = [(t["x"], t["y"], t["facing"]) for t in cfg["tags"]]

        # Parameters
        self.fov_half = rospy.get_param("~camera_fov_half", 0.698)   # ~40 deg
        self.max_range = rospy.get_param("~max_range", 6.0)
        self.det_prob = rospy.get_param("~detection_prob", 0.85)
        self.sigma_d = rospy.get_param("~sigma_distance", 0.25)
        self.sigma_b = rospy.get_param("~sigma_bearing", 0.12)
        self.rate_hz = rospy.get_param("~rate", 5.0)

        self.robot_x = None
        self.robot_y = None
        self.robot_yaw = None

        self.pub = rospy.Publisher("ar_detection", ARDetection, queue_size=5)
        rospy.Subscriber("/gazebo/model_states", ModelStates, self._model_cb, queue_size=1)

        rospy.Timer(rospy.Duration(1.0 / self.rate_hz), self._timer_cb)
        rospy.loginfo("AR detector ready (simulated, %d tags)", len(self.tags))

    def _model_cb(self, msg):
        try:
            idx = msg.name.index("pf_robot")
        except ValueError:
            return
        pos = msg.pose[idx].position
        ori = msg.pose[idx].orientation
        # quaternion to yaw
        siny = 2.0 * (ori.w * ori.z + ori.x * ori.y)
        cosy = 1.0 - 2.0 * (ori.y * ori.y + ori.z * ori.z)
        self.robot_x = pos.x
        self.robot_y = pos.y
        self.robot_yaw = math.atan2(siny, cosy)

    def _timer_cb(self, _event):
        if self.robot_x is None:
            return

        rx, ry, ryaw = self.robot_x, self.robot_y, self.robot_yaw

        visible = []
        for tx, ty, t_facing in self.tags:
            dx = tx - rx
            dy = ty - ry
            dist = math.hypot(dx, dy)
            if dist > self.max_range or dist < 0.05:
                continue

            # Bearing from robot heading to the tag
            abs_bearing = math.atan2(dy, dx)
            bearing = angle_diff(abs_bearing, ryaw)
            if abs(bearing) > self.fov_half:
                continue

            # Tag must face the robot: dot product of tag-normal and (robot - tag) > 0
            tag_nx = math.cos(t_facing)
            tag_ny = math.sin(t_facing)
            dot = tag_nx * (-dx) + tag_ny * (-dy)
            if dot <= 0:
                continue

            visible.append((dist, bearing))

        if not visible:
            return

        if random.random() > self.det_prob:
            return

        # Pick one visible tag uniformly (robot doesn't know which one)
        true_d, true_b = random.choice(visible)

        noisy_d = true_d + np.random.normal(0, self.sigma_d)
        noisy_b = true_b + np.random.normal(0, self.sigma_b)
        noisy_d = max(0.01, noisy_d)

        msg = ARDetection()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "base_link"
        msg.distance = noisy_d
        msg.bearing = noisy_b
        msg.tag_id = 0
        self.pub.publish(msg)


if __name__ == "__main__":
    node = ARDetectorNode()
    rospy.spin()
