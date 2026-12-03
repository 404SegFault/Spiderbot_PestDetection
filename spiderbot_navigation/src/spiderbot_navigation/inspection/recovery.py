"""Recovery: backing away from obstacles when move_base gives up."""
from __future__ import absolute_import, division

import math

import numpy as np
import rospy
from geometry_msgs.msg import Twist, Vector3
from sensor_msgs.msg import LaserScan


class Recovery(object):
    """Walks the robot away from the lidar hits closest to it.

    move_base gives up when the robot is so close to something (a pier, a wall, or
    something the lidar only glimpsed while the body tilted on a bump) that it can neither
    plan a way out nor turn on the spot. The hexapod can walk in any direction, so it steps
    straight away without turning first. Its commands go out on /nav/cmd_vel like
    move_base's, so manual driving still wins."""

    def __init__(self, control, localizer, keep_out_x, clearance, distance):
        self.control, self.localizer, self.keep_out_x = control, localizer, keep_out_x
        # Back away until the nearest lidar hit is `clearance` from the robot's centre
        # (turning on the spot needs ~0.31 m), moving at most ~`distance`
        self.clearance, self.distance = clearance, distance
        self.scan, self.scan_time, self.laser = None, -1e9, None
        self.pub = rospy.Publisher("nav/cmd_vel", Twist, queue_size=1)
        rospy.Subscriber("scan", LaserScan, self.on_scan, queue_size=1)

    def on_scan(self, msg):
        self.scan, self.scan_time = msg, rospy.get_time()

    def back_away(self, speed=0.05, near=0.8):
        """Walk away from the lidar hits within `near` metres of the robot, closer ones
        pushing harder, until the nearest is `clearance` away. Stops sooner if it's hemmed
        in (the pushes cancel out, or it stops getting further from them), has moved
        `distance`, or would head out through the access opening. Leaves the robot stopped."""
        try:
            self._back_away(speed, near)
        finally:
            self.pub.publish(Twist())

    def _back_away(self, speed, near):
        x0, y0, _ = self.localizer.pose()
        best, best_time = 0.0, rospy.get_time()
        end = rospy.get_time() + 3 * self.distance / speed
        while rospy.get_time() < end and not rospy.is_shutdown():
            self.control.check_pause()
            points = self.scan_points(near)
            if points is None or not len(points):
                return
            dist = np.hypot(points[:, 0], points[:, 1])
            if dist.min() >= self.clearance:
                return
            if dist.min() > best + 0.02:
                best, best_time = dist.min(), rospy.get_time()
            elif rospy.get_time() - best_time > 3.0:
                return  # not getting any further away
            weight = (near - dist) / near
            push = -(points / dist[:, None] * weight[:, None]).sum(axis=0)
            if np.hypot(*push) < 0.1 * weight.sum():
                return  # hemmed in about equally all round: this is as good as it gets
            vx, vy = (float(v) for v in push / np.hypot(*push) * speed)
            x, y, yaw = self.localizer.pose()
            if math.hypot(x - x0, y - y0) > self.distance:
                return
            if x < self.keep_out_x + 0.3 and math.cos(yaw) * vx - math.sin(yaw) * vy < 0:
                return  # don't back out through the access opening
            self.pub.publish(Twist(linear=Vector3(vx, vy, 0.0)))
            rospy.sleep(0.1)

    def scan_points(self, within):
        """Lidar hits within `within` metres of the robot's centre, as rows of (x, y) in the
        base frame (x forward, y left), or None without a recent scan."""
        scan = self.scan
        if scan is None or rospy.get_time() - self.scan_time > 1.0:
            return None
        if self.laser is None:
            self.laser = self.localizer.mount(scan.header.frame_id)
            if self.laser is None:
                return None
        lx, ly, lyaw = self.laser
        ranges = np.asarray(scan.ranges, dtype=float)
        angles = scan.angle_min + scan.angle_increment * np.arange(len(ranges)) + lyaw
        ok = np.isfinite(ranges) & (ranges > scan.range_min) & (ranges < within + 0.1)
        x, y = lx + ranges[ok] * np.cos(angles[ok]), ly + ranges[ok] * np.sin(angles[ok])
        close = np.hypot(x, y) < within
        return np.column_stack((x[close], y[close]))
