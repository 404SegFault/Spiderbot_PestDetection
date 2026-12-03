"""Localizer: where the robot, and things its sensors see, are on the map."""
from __future__ import absolute_import, division

import rospy
import tf2_ros

from spiderbot_navigation.inspection.geometry import transform_xy, yaw_of

TF_ERRORS = (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException)


class Localizer(object):
    """Looks poses up in TF: the robot's on the map (SLAM's map -> odom -> base), points a
    sensor saw, and where a sensor is mounted on the robot."""

    def __init__(self, map_frame, base_frame):
        self.map_frame, self.base_frame = map_frame, base_frame
        self.located = False  # TF has placed the robot on the map at least once
        self.tf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.tf)

    def pose(self):
        """The robot's map pose (x, y, yaw). Raises one of TF_ERRORS if TF can't say."""
        t = self.tf.lookup_transform(self.map_frame, self.base_frame, rospy.Time(0), rospy.Duration(1.0))
        self.located = True
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    def to_map(self, frame, stamp, points):
        """Map (x, y) of points (x, y, z) given in frame at time stamp, or None if TF can't say."""
        try:
            t = self.tf.lookup_transform(self.map_frame, frame, stamp, rospy.Duration(0.2))
        except TF_ERRORS:
            return None
        return [transform_xy(t.transform, p) for p in points]

    def mount(self, frame):
        """Where frame (a sensor) sits on the robot, as (x, y, yaw) in the base frame, or None."""
        try:
            t = self.tf.lookup_transform(self.base_frame, frame, rospy.Time(0), rospy.Duration(1.0))
        except TF_ERRORS:
            return None
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)
