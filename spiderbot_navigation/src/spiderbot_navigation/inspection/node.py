"""InspectorNode: the inspector ROS node, which builds the parts and connects them up."""
from __future__ import absolute_import, division

import json
import math

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse

from spiderbot_navigation.inspection.control import Control
from spiderbot_navigation.inspection.coverage_tracker import CoverageTracker
from spiderbot_navigation.inspection.inspection_run import InspectionRun
from spiderbot_navigation.inspection.localizer import Localizer
from spiderbot_navigation.inspection.navigator import Navigator
from spiderbot_navigation.inspection.recovery import Recovery
from spiderbot_navigation.inspection.route_display import RouteDisplay
from spiderbot_navigation.inspection.sign_check import SignCheck
from spiderbot_navigation.inspection.sign_watcher import SignWatcher
from spiderbot_navigation.inspection.tube_prober import TubeProber
from spiderbot_navigation.planning import Params


class InspectorNode(object):
    """Builds the inspection's parts from the node's parameters, and connects them to:

      the operator   /inspection/start and /inspection/pause (the phone's Start inspection
                     and Take over), and manual driving on /teleop/cmd_vel, which always
                     pauses the inspection;
      the phone      /inspection/status, JSON: state, auto (the inspection is driving),
                     ready (it could set off straight away), text, walls/floor seen 0-1,
                     spot/spots.

    Until it's started it stands by: the robot doesn't move, but what the camera sees still
    counts as covered, and the status says what it's still waiting for."""

    def __init__(self):
        p = rospy.get_param
        params = Params(keep_out_x=-p("~keep_out_behind_start", 0.8), **p("~planner", {}))
        home = (p("~home_x", 0.0), p("~home_y", 0.0), p("~home_yaw", math.pi))
        self.status_pub = rospy.Publisher("inspection/status", String, queue_size=2, latch=True)
        self.was_ready, self.last_cancel = False, 0.0

        self.control = Control(on_change=self.publish_status, on_pause=lambda: self.navigator.cancel())
        self.localizer = Localizer(p("~map_frame", "map"), p("~base_frame", "base_footprint"))
        self.tracker = CoverageTracker(self.localizer, params)
        recovery = Recovery(self.control, self.localizer, params.keep_out_x,
                            clearance=p("~escape_clearance", 0.45), distance=p("~escape_distance", 0.35))
        self.navigator = Navigator(self.control, self.localizer, recovery)
        self.signs = SignWatcher(self.localizer, params.keep_out_x,
                                 looking=lambda: self.control.state in ("inspecting", "returning"))
        self.prober = TubeProber(self.control, self.navigator, self.localizer, self.tracker,
                                 distance=p("~probe_distance", 0.42), dwell=p("~probe_dwell", 3.0))
        sign_check = SignCheck(self.control, self.signs, self.prober, timeout=p("~check_timeout", 4.0))
        self.run = InspectionRun(self.control, self.localizer, self.navigator, self.tracker, self.signs,
                                 sign_check, self.prober, RouteDisplay(self.localizer.map_frame), params, home,
                                 dwell=p("~dwell", 1.0), max_rounds=p("~max_rounds", 5),
                                 max_failures=p("~max_failures", 4))

        rospy.Subscriber("teleop/cmd_vel", Twist, self.on_teleop, queue_size=1)
        rospy.Service("inspection/start", Trigger, self.on_start)
        rospy.Service("inspection/pause", Trigger, self.on_pause)
        rospy.Timer(rospy.Duration(1.0), self.publish_status)
        self.publish_status()

    # ------------------------------------------------------------------ the operator

    def on_start(self, _request):
        success, message = self.control.start(self.run.run, self.reset)
        return TriggerResponse(success=success, message=message)

    def on_pause(self, _request):
        if not self.control.running():
            return TriggerResponse(success=False, message="Not inspecting")
        self.navigator.cancel()
        self.control.request_pause("Paused. Tap Resume inspection to carry on.")
        return TriggerResponse(success=True, message="Paused")

    def on_teleop(self, msg):
        """Manual driving (or the phone's STOP, all zeros) always pauses the inspection."""
        if msg.linear.x or msg.linear.y or msg.angular.z:
            self.control.request_pause("Paused: you took over. Tap Resume inspection to carry on.")
        else:
            self.control.request_pause("Stopped. Tap Resume inspection to carry on.")
        now = rospy.get_time()
        if now - self.last_cancel > 1.0:  # also stops goals sent from Foxglove
            self.last_cancel = now
            self.navigator.cancel()

    def reset(self):
        """Forget the last inspection, to start a new one."""
        self.tracker.reset()
        self.signs.reset()
        self.prober.reset()
        self.run.reset()

    # ------------------------------------------------------------------ the phone

    def waiting_for(self):
        """What the inspection would have to wait for before it could set off; empty when ready."""
        return [what for what, ok in (("navigation", self.navigator.up), ("the floor plan", self.tracker.grid is not None),
                                      ("its position", self.localizer.located)) if not ok]

    @staticmethod
    def standby_text(missing):
        if not missing:
            return "Standing by, scanning. Tap Start inspection to begin."
        names = missing[0] if len(missing) == 1 else ", ".join(missing[:-1]) + " and " + missing[-1]
        return "Standing by: waiting for %s" % names

    def publish_status(self, _event=None):
        missing = self.waiting_for()
        control = self.control
        state, text, step = control.state, control.text, control.step
        if state == "standby":
            text = self.standby_text(missing)
            if not missing and not self.was_ready:
                self.was_ready = True
                rospy.loginfo("Inspection: ready. Standing by until it's started "
                              "(Start inspection on the phone, or /inspection/start)")
        status = {"state": state, "auto": control.auto(), "ready": not missing, "text": text,
                  "spot": step[0], "spots": step[1]}
        status.update(self.tracker.stats())
        self.status_pub.publish(String(data=json.dumps(status)))
