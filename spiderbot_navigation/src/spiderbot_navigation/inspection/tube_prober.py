"""TubeProber: measuring the soil moisture beside termite tubes."""
from __future__ import absolute_import, division

import math

import rospy


class TubeProber(object):
    """Walks the moisture probe up to termite tubes: a tube's risk rating depends on the
    soil moisture beside it. The robot stands `distance` from the tube (centre to tube),
    facing it, for `dwell` seconds."""

    def __init__(self, control, navigator, localizer, tracker, distance, dwell):
        self.control, self.navigator, self.localizer, self.tracker = control, navigator, localizer, tracker
        self.distance, self.dwell = distance, dwell
        self.probed = []  # (x, y) of tubes already tried

    def probe(self, finding):
        """Probe beside one tube (a finding), approaching from the side the robot is on."""
        tx, ty = finding["x"], finding["y"]
        # Tubes can be under half a metre apart, so only skip this very tube if tried already
        if any(math.hypot(tx - px, ty - py) < 0.2 for px, py in self.probed):
            return
        self.probed.append((tx, ty))
        rx, ry, _ = self.localizer.pose()
        approach = math.atan2(ry - ty, rx - tx)
        grid = self.tracker.grid
        for turn in (0.0, 0.4, -0.4, 0.8, -0.8):
            a = approach + turn
            gx, gy = tx + self.distance * math.cos(a), ty + self.distance * math.sin(a)
            i, j = grid.cell(gx, gy)
            if 0 <= i < grid.nx and 0 <= j < grid.ny and grid.traversable[j, i]:
                break
        else:
            rospy.logwarn("Inspection: no room to probe beside the termite tube at (%.2f, %.2f)", tx, ty)
            return
        with self.control.doing("probing", "Auto: measuring the soil moisture beside the termite tube"):
            if self.navigator.go(gx, gy, a + math.pi, timeout=90.0):
                self.control.sleep(self.dwell)

    def probe_all(self, findings):
        for f in findings:
            self.control.check_pause()
            self.probe(f)

    def reset(self):
        """Forget which tubes were tried, for a new inspection."""
        self.probed = []
