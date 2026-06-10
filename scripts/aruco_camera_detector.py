#!/usr/bin/env python3
"""
OpenCV ArUco camera detector  ->  ARDetection.

Self-contained REAL-camera sensor for the particle filter. Subscribes to the
robot camera image + camera_info, detects the wall ArUco markers (all the same
ID), estimates each marker's pose, and publishes the SAME ARDetection message
the simulated detector produces -- horizontal range + bearing, tag_id forced to
0. particle_filter.py is therefore completely unchanged; only the sensor source
differs.

Dependencies: only cv2 (OpenCV 4.2 ships with ROS Noetic) and cv_bridge -- no
extra ROS packages, no ar_track_alvar. Works across OpenCV API versions (the
legacy 4.2 functions and the 4.7+ class API).

Because every wall tag carries the same marker ID, a detection still does not
reveal WHICH tag was seen -- the multi-hypothesis sensor model in the filter is
exactly as required.

Geometry (camera optical frame: x right, y down, z forward):
    distance = hypot(tvec_x, tvec_z)     # horizontal range (vertical y dropped;
                                         #   markers sit at z = 1.2 m, filter is 2D)
    bearing  = atan2(-tvec_x, tvec_z)    # 0 = ahead, +left / CCW  (matches filter)
"""

import math

import numpy as np
import cv2

import rospy
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
from particle_filter_localization.msg import ARDetection


def _get_dictionary(name):
    dict_id = getattr(cv2.aruco, name)
    if hasattr(cv2.aruco, "getPredefinedDictionary"):      # OpenCV >= 4.7
        return cv2.aruco.getPredefinedDictionary(dict_id)
    return cv2.aruco.Dictionary_get(dict_id)               # OpenCV 4.2 (Noetic)


class _DetectorCompat:
    """detectMarkers() wrapper that works on OpenCV 4.2 and 4.7+."""

    def __init__(self, dictionary):
        if hasattr(cv2.aruco, "ArucoDetector"):            # OpenCV >= 4.7
            detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
            self._detect = detector.detectMarkers
        else:                                              # OpenCV 4.2 (Noetic)
            params = cv2.aruco.DetectorParameters_create()
            self._detect = lambda gray: cv2.aruco.detectMarkers(gray, dictionary, parameters=params)

    def detect(self, gray):
        corners, ids, _ = self._detect(gray)
        return corners, ids


def _estimate_tvecs(corners, marker_length, K, D):
    """List of marker-center translations (camera optical frame), one per marker."""
    if hasattr(cv2.aruco, "estimatePoseSingleMarkers"):    # OpenCV 4.2 (Noetic)
        _, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(corners, marker_length, K, D)
        return [t.reshape(3) for t in tvecs]
    # OpenCV >= 4.7 removed estimatePoseSingleMarkers -> solve per marker.
    s = marker_length / 2.0
    obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], dtype=np.float32)
    out = []
    for c in corners:
        ok, _rvec, tvec = cv2.solvePnP(obj, c.reshape(-1, 2), K, D,
                                       flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if ok:
            out.append(tvec.reshape(3))
    return out


class ArucoCameraDetector:
    def __init__(self):
        rospy.init_node("aruco_camera_detector")

        # marker_length is the side of the BLACK marker square in meters. The
        # generated texture pads the marker to 80% of a 0.30 m plaque -> 0.24 m.
        self.marker_length = rospy.get_param("~marker_length", 0.24)
        dict_name = rospy.get_param("~dictionary", "DICT_4X4_50")
        self.max_range = rospy.get_param("~max_range", 6.0)
        self.min_range = rospy.get_param("~min_range", 0.05)
        self.fov_half = rospy.get_param("~camera_fov_half", 0.698)
        image_topic = rospy.get_param("~image_topic", "/camera/image_raw")
        info_topic = rospy.get_param("~camera_info_topic", "/camera/camera_info")

        self.K = None
        self.D = None
        self.bridge = CvBridge()
        self.detector = _DetectorCompat(_get_dictionary(dict_name))

        self.pub = rospy.Publisher("ar_detection", ARDetection, queue_size=10)
        rospy.Subscriber(info_topic, CameraInfo, self._info_cb, queue_size=1)
        rospy.Subscriber(image_topic, Image, self._image_cb,
                         queue_size=1, buff_size=2 ** 24)

        rospy.loginfo("aruco_camera_detector ready (dict=%s, marker=%.3f m)",
                      dict_name, self.marker_length)

    def _info_cb(self, msg):
        self.K = np.array(msg.K, dtype=np.float64).reshape(3, 3)
        self.D = np.array(msg.D, dtype=np.float64)

    def _image_cb(self, msg):
        if self.K is None:           # wait for intrinsics
            return
        try:
            gray = self.bridge.imgmsg_to_cv2(msg, desired_encoding="mono8")
        except Exception as exc:
            rospy.logwarn_throttle(5.0, "cv_bridge conversion failed: %s" % exc)
            return

        corners, ids = self.detector.detect(gray)
        if ids is None or len(corners) == 0:
            return

        for tvec in _estimate_tvecs(corners, self.marker_length, self.K, self.D):
            x, _y, z = float(tvec[0]), float(tvec[1]), float(tvec[2])
            if z <= 0.0:
                continue
            distance = math.hypot(x, z)
            if distance < self.min_range or distance > self.max_range:
                continue
            bearing = math.atan2(-x, z)
            if abs(bearing) > self.fov_half:
                continue

            out = ARDetection()
            out.header.stamp = msg.header.stamp
            out.header.frame_id = "camera_optical_link"
            out.distance = distance
            out.bearing = bearing
            out.tag_id = 0
            self.pub.publish(out)


if __name__ == "__main__":
    ArucoCameraDetector()
    rospy.spin()
