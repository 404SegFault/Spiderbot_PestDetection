"""AnswerKey: simulation only, scoring the report against the world's answer key."""
from __future__ import absolute_import, division

import rospy
import tf2_ros
import yaml
from nav_msgs.msg import Odometry

from pest_detector.geometry import apply
from pest_detector.signs import Scorer


class AnswerKey(object):
    """Connects a Scorer to the simulation: loads the world's answer key, follows the
    robot's true position (ground_truth/odom), and moves reported signs from the map
    frame into the answer key's frame (TF) to score them."""

    def __init__(self, path, tf, map_frame, truth_frame):
        with open(path) as f:
            self.scorer = Scorer(yaml.safe_load(f)["signs"])
        self.tf, self.map_frame, self.truth_frame = tf, map_frame, truth_frame
        rospy.Subscriber("ground_truth/odom", Odometry, self.on_pose, queue_size=1)

    def on_pose(self, msg):
        p = msg.pose.pose.position
        self.scorer.add_position(p.x, p.y)

    def lines(self, findings):
        """The report's scoring section for the rated signs."""
        try:
            to_world = self.tf.lookup_transform(self.truth_frame, self.map_frame, rospy.Time(0), rospy.Duration(1.0))
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            return ["## Scoring", "", "Couldn't score: no transform from %s to %s." % (self.map_frame, self.truth_frame)]
        return self.scorer.lines([(s.label, apply(to_world, s.pos)) for s in findings])
