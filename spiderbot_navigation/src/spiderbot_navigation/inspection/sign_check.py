"""SignCheck: stopping to confirm a possible pest sign."""
from __future__ import absolute_import, division

import rospy

from spiderbot_navigation.inspection.sign_watcher import NAMES


class SignCheck(object):
    """What the robot does about a possible pest sign: stands still until the detector
    confirms it (or `timeout` seconds pass and it's dismissed as a one-off), and for a
    confirmed termite tube whose soil moisture hasn't been measured, walks the probe up to
    it. This is the stop_for the inspection gives Navigator.go() and Control.sleep()."""

    def __init__(self, control, signs, prober, timeout):
        self.control, self.signs, self.prober, self.timeout = control, signs, prober, timeout

    def pending(self):
        return self.signs.pending()

    def handle(self):
        suspect = self.signs.take()
        if suspect is None:
            return
        label, x, y = suspect
        with self.control.doing("checking", "Auto: checking a possible %s" % NAMES[label]):
            end = rospy.get_time() + self.timeout
            while rospy.get_time() < end:
                self.control.check_pause()
                found = self.signs.confirmed(label, x, y)
                if found:
                    self.control.set_state("found", "Auto: found a %s (%s risk)" % (NAMES[label], found["risk"]))
                    rospy.sleep(1.0)
                    if label == "termite_mud_tube" and found["moisture"] is None:
                        self.prober.probe(found)
                    break
                rospy.sleep(0.1)
            else:
                self.signs.dismiss(label, x, y)
