"""SignWatcher: pest signs the camera has just seen, and the confirmed ones."""
from __future__ import absolute_import, division

import json
import math
import threading

import rospy
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray

LABELS = ("termite_mud_tube", "rodent_droppings", "rodent_burrow")  # pest_detector's class ids 1-3
NAMES = {"termite_mud_tube": "termite mud tube", "rodent_droppings": "rodent droppings",
         "rodent_burrow": "rodent burrow"}
SAME_SIGN = 0.6  # a detection this close to a confirmed sign of the same kind is that sign (m)
SAME_DISMISSED = 0.5  # ... or to a dismissed one (m)


class SignWatcher(object):
    """Watches the pest detector.

    Possible signs are single detections (pest_detection/detections), placed on the map.
    While looking() says so, the first one that isn't already confirmed or dismissed is
    kept for the inspection to stop and check (take()).

    Confirmed signs are the sign mapper's findings (pest_detection/findings): dicts with
    type, x, y, risk, and moisture (None until measured)."""

    def __init__(self, localizer, keep_out_x, looking):
        self.localizer, self.keep_out_x, self.looking = localizer, keep_out_x, looking
        self.findings = []
        self.suspect = None  # (label, x, y) of the possible sign waiting to be checked
        self.dismissed = []  # (label, x, y) checked and not confirmed: one-offs
        self.lock = threading.Lock()
        rospy.Subscriber("pest_detection/detections", Detection2DArray, self.on_detections, queue_size=5)
        rospy.Subscriber("pest_detection/findings", String, self.on_findings, queue_size=1)

    def on_findings(self, msg):
        self.findings = json.loads(msg.data)

    def on_detections(self, msg):
        if not msg.detections or not self.looking():
            return
        positions = [d.results[0].pose.pose.position for d in msg.detections]
        on_map = self.localizer.to_map(msg.header.frame_id, msg.header.stamp, [(p.x, p.y, p.z) for p in positions])
        if on_map is None:
            return
        for d, (x, y) in zip(msg.detections, on_map):
            label = LABELS[d.results[0].id - 1]
            if x < self.keep_out_x or self.confirmed(label, x, y) or self.was_dismissed(label, x, y):
                continue
            with self.lock:
                if self.suspect is None:
                    self.suspect = (label, x, y)

    def pending(self):
        """There's a possible sign to check."""
        return self.suspect is not None

    def take(self):
        """The possible sign to check, (label, x, y), or None; it's no longer pending."""
        with self.lock:
            suspect, self.suspect = self.suspect, None
        return suspect

    def confirmed(self, label, x, y, radius=SAME_SIGN):
        """The confirmed sign of this kind nearest (x, y) within radius, or None."""
        near = [f for f in self.findings if f["type"] == label and math.hypot(f["x"] - x, f["y"] - y) <= radius]
        return min(near, key=lambda f: math.hypot(f["x"] - x, f["y"] - y)) if near else None

    def dismiss(self, label, x, y):
        """A possible sign that wasn't confirmed: don't stop for it again."""
        self.dismissed.append((label, x, y))

    def was_dismissed(self, label, x, y):
        return any(l == label and math.hypot(x - dx, y - dy) < SAME_DISMISSED for l, dx, dy in self.dismissed)

    def unmeasured_tubes(self):
        """Confirmed termite tubes whose soil moisture hasn't been measured yet."""
        return [f for f in list(self.findings) if f["type"] == "termite_mud_tube" and f["moisture"] is None]

    def reset(self):
        """Forget the dismissed signs, for a new inspection."""
        self.dismissed = []
