#!/usr/bin/env python3
"""
Small WASD teleop node for the simulated robot.

Keep this terminal focused while driving:
  W/S: forward/backward
  A/D: turn left/right
  Space or X: stop
  Q/E: increase/decrease linear speed
  Z/C: increase/decrease angular speed
"""

import select
import sys
import termios
import tty

import rospy
from geometry_msgs.msg import Twist


HELP_TEXT = """
WASD teleop for particle_filter_localization

  W/S     forward / backward
  A/D     turn left / turn right
  Space   stop
  X       stop
  Q/E     linear speed up / down
  Z/C     angular speed up / down
  Ctrl-C  quit
"""


def read_key(timeout=0.1):
    ready, _, _ = select.select([sys.stdin], [], [], timeout)
    if not ready:
        return None
    return sys.stdin.read(1).lower()


def clamp(value, minimum, maximum):
    return max(minimum, min(maximum, value))


def main():
    rospy.init_node("wasd_teleop")

    pub = rospy.Publisher("cmd_vel", Twist, queue_size=1)
    rate = rospy.Rate(20)

    linear_speed = rospy.get_param("~linear_speed", 0.35)
    angular_speed = rospy.get_param("~angular_speed", 0.9)
    max_linear = rospy.get_param("~max_linear_speed", 1.0)
    max_angular = rospy.get_param("~max_angular_speed", 2.5)

    twist = Twist()
    settings = termios.tcgetattr(sys.stdin)

    print(HELP_TEXT)
    print_status(linear_speed, angular_speed)

    try:
        tty.setcbreak(sys.stdin.fileno())
        while not rospy.is_shutdown():
            key = read_key()

            if key == "w":
                twist.linear.x = linear_speed
                twist.angular.z = 0.0
            elif key == "s":
                twist.linear.x = -linear_speed
                twist.angular.z = 0.0
            elif key == "a":
                twist.linear.x = 0.0
                twist.angular.z = angular_speed
            elif key == "d":
                twist.linear.x = 0.0
                twist.angular.z = -angular_speed
            elif key in (" ", "x"):
                twist = Twist()
            elif key == "q":
                linear_speed = clamp(linear_speed + 0.05, 0.05, max_linear)
                print_status(linear_speed, angular_speed)
            elif key == "e":
                linear_speed = clamp(linear_speed - 0.05, 0.05, max_linear)
                print_status(linear_speed, angular_speed)
            elif key == "z":
                angular_speed = clamp(angular_speed + 0.1, 0.1, max_angular)
                print_status(linear_speed, angular_speed)
            elif key == "c":
                angular_speed = clamp(angular_speed - 0.1, 0.1, max_angular)
                print_status(linear_speed, angular_speed)

            pub.publish(twist)
            rate.sleep()
    finally:
        pub.publish(Twist())
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)


def print_status(linear_speed, angular_speed):
    print("linear: {:.2f} m/s | angular: {:.2f} rad/s".format(linear_speed, angular_speed))


if __name__ == "__main__":
    main()
