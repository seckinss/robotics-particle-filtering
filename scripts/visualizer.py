#!/usr/bin/env python3
"""
Static RViz environment visualizer.

The particle filter publishes the moving particle cloud and paths. This node
keeps the map context simple: a flat floor, room outline, and AR tag dots.
"""

import rospy
import yaml
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray


FRAME_ID = "map"
DEFAULT_TAG_Z = 1.2


def rgba(r, g, b, a=1.0):
    color = Marker().color
    color.r = r
    color.g = g
    color.b = b
    color.a = a
    return color


def point(x, y, z=0.0):
    return Point(x=float(x), y=float(y), z=float(z))


class EnvironmentVisualizer:
    def __init__(self):
        rospy.init_node("visualizer")

        map_file = rospy.get_param("~tag_map_file")
        with open(map_file) as f:
            cfg = yaml.safe_load(f)

        self.room = cfg["room"]
        self.tags = cfg["tags"]
        self.pub = rospy.Publisher(
            "environment_markers", MarkerArray, queue_size=1, latch=True
        )

        rospy.sleep(0.5)
        self.publish()
        rospy.loginfo("Visualizer: published simplified room and tag markers")

    def _marker(self, namespace, marker_id, marker_type, stamp):
        marker = Marker()
        marker.header.frame_id = FRAME_ID
        marker.header.stamp = stamp
        marker.ns = namespace
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        return marker

    def publish(self):
        stamp = rospy.Time.now()
        markers = MarkerArray()

        clear = self._marker("environment", 0, Marker.CUBE, stamp)
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        markers.markers.extend(self._room_markers(stamp))
        markers.markers.extend(self._tag_markers(stamp))
        self.pub.publish(markers)

    def _room_markers(self, stamp):
        r = self.room
        x_min, x_max = r["x_min"], r["x_max"]
        y_min, y_max = r["y_min"], r["y_max"]
        width = x_max - x_min
        depth = y_max - y_min
        cx = (x_min + x_max) / 2.0
        cy = (y_min + y_max) / 2.0

        markers = []

        floor = self._marker("floor", 0, Marker.CUBE, stamp)
        floor.pose.position.x = cx
        floor.pose.position.y = cy
        floor.pose.position.z = -0.015
        floor.scale.x = width
        floor.scale.y = depth
        floor.scale.z = 0.02
        floor.color = rgba(0.05, 0.06, 0.07, 0.25)
        markers.append(floor)

        outline = self._marker("room_outline", 0, Marker.LINE_STRIP, stamp)
        outline.scale.x = 0.06
        outline.color = rgba(0.95, 0.95, 0.95, 1.0)
        outline.points = [
            point(x_min, y_min, 0.03),
            point(x_max, y_min, 0.03),
            point(x_max, y_max, 0.03),
            point(x_min, y_max, 0.03),
            point(x_min, y_min, 0.03),
        ]
        markers.append(outline)

        return markers

    def _tag_markers(self, stamp):
        markers = []

        for idx, tag in enumerate(self.tags):
            tx = tag["x"]
            ty = tag["y"]
            tz = tag.get("z", DEFAULT_TAG_Z)

            tag_dot = self._marker("ar_tags", idx, Marker.SPHERE, stamp)
            tag_dot.pose.position.x = tx
            tag_dot.pose.position.y = ty
            tag_dot.pose.position.z = tz
            tag_dot.scale.x = 0.22
            tag_dot.scale.y = 0.22
            tag_dot.scale.z = 0.22
            tag_dot.color = rgba(1.0, 0.45, 0.05, 1.0)
            markers.append(tag_dot)

            label = self._marker("tag_labels", idx, Marker.TEXT_VIEW_FACING, stamp)
            label.pose.position.x = tx
            label.pose.position.y = ty
            label.pose.position.z = tz + 0.35
            label.scale.z = 0.22
            label.color = rgba(1.0, 1.0, 1.0, 1.0)
            label.text = "T{}".format(idx)
            markers.append(label)

        return markers


if __name__ == "__main__":
    node = EnvironmentVisualizer()
    rospy.spin()
