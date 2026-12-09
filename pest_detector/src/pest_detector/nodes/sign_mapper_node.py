"""SignMapperNode: the sign_mapper ROS node, which confirms, rates and reports signs."""
from __future__ import absolute_import, division

import json
import os
import time

import numpy as np
import rospy
import tf2_ros
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse
from vision_msgs.msg import Detection2DArray
from visualization_msgs.msg import MarkerArray

from pest_detector.geometry import apply
from pest_detector.labels import LABELS
from pest_detector.nodes.answer_key import AnswerKey
from pest_detector.nodes.sign_markers import SignMarkers
from pest_detector.signs import MoistureMap, Report, SignList, rate


class SignMapperNode(object):
    """Turns per-frame detections into confirmed signs on the map, rates them, and reports.

    Each detection from /pest_detection/detections is placed on the SLAM map and merged with
    earlier sightings (SignList), which confirms a sign once it's been seen ~confirm times.
    Confirmed signs are rated with the soil moisture measured near them (/moisture_map;
    signs.risk). Publishes, once a second:

      /pest_detection/signs     visualization_msgs/MarkerArray, map frame (SignMarkers)
      /pest_detection/findings  std_msgs/String: the confirmed signs as a JSON list of
                                {type, risk, x, y, z (map frame), moisture (null if not
                                measured), sightings, first (time first seen, s)}

    Service /pest_detection/save_report (std_srvs/Trigger): saves the maps (via /save_maps)
    and writes report.md + signs.json beside them (Report). In simulation, if
    ~ground_truth (the world's answer key) is set, the report also scores the run against
    it (AnswerKey)."""

    def __init__(self):
        p = rospy.get_param
        self.frame = p("~map_frame", "map")
        self.report_dir = os.path.expanduser(p("~report_dir", "~/spiderbot_maps"))
        self.signs = SignList(confirm=p("~confirm", 3))
        self.moisture = MoistureMap()
        self.markers = SignMarkers(self.frame)
        self.tf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf)
        truth_path = p("~ground_truth", "")
        self.answer_key = AnswerKey(truth_path, self.tf, self.frame, p("~truth_frame", "world")) if truth_path else None

        self.markers_pub = rospy.Publisher("pest_detection/signs", MarkerArray, queue_size=1, latch=True)
        self.findings_pub = rospy.Publisher("pest_detection/findings", String, queue_size=1, latch=True)
        rospy.Subscriber("pest_detection/detections", Detection2DArray, self.on_detections, queue_size=10)
        rospy.Subscriber("moisture_map", OccupancyGrid, self.moisture.update, queue_size=1)
        rospy.Service("pest_detection/save_report", Trigger, self.save_report)
        rospy.Timer(rospy.Duration(1.0), self.publish)

    def on_detections(self, msg):
        try:
            to_map = self.tf.lookup_transform(self.frame, msg.header.frame_id, msg.header.stamp, rospy.Duration(0.2))
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            return
        stamp = msg.header.stamp.to_sec()
        for d in msg.detections:
            r = d.results[0]
            p = r.pose.pose.position
            self.signs.add(LABELS[r.id - 1], apply(to_map, np.array([p.x, p.y, p.z])), r.score, stamp)

    def findings(self):
        """The confirmed signs, rated: HIGH risk first, then in the order first seen."""
        return rate(self.signs.confirmed(), self.moisture)

    def publish(self, _event):
        findings = self.findings()
        self.findings_pub.publish(String(data=json.dumps([{
            "type": s.label, "risk": s.risk, "x": round(s.pos[0], 3), "y": round(s.pos[1], 3),
            "z": round(s.pos[2], 3), "moisture": None if s.moisture is None else round(s.moisture),
            "sightings": s.n, "first": round(s.first, 1)} for s in findings])))
        self.markers_pub.publish(self.markers.markers(findings))

    def save_report(self, _request):
        folder = self.save_maps()
        if folder is None:  # mapping isn't running: report on its own
            folder = os.path.join(self.report_dir, time.strftime("%Y-%m-%d_%H-%M-%S"))
            os.makedirs(folder)
        findings = self.findings()
        scoring = self.answer_key.lines(findings) if self.answer_key is not None else None
        Report(findings, self.moisture, scoring).write(folder)
        message = "Saved report (%d signs) to %s" % (len(findings), folder)
        rospy.loginfo(message)
        return TriggerResponse(success=True, message=message)

    @staticmethod
    def save_maps():
        """Save the maps (spiderbot_mapping's /save_maps); returns the folder they went to,
        or None if mapping isn't running."""
        try:
            rospy.wait_for_service("save_maps", timeout=2.0)
            message = rospy.ServiceProxy("save_maps", Trigger)().message
        except (rospy.ROSException, rospy.ServiceException):
            return None
        folder = message.rsplit(" to ", 1)[-1] if " to " in message else None
        return folder if folder and os.path.isdir(folder) else None
