"""InspectionRun: one inspection, from Start inspection to the saved report."""
from __future__ import absolute_import, division

import rospy
from std_srvs.srv import Trigger

from spiderbot_navigation.inspection.control import Paused
from spiderbot_navigation.planning import Plan


class InspectionRun(object):
    """The inspection itself, run in the worker thread (Control.start(run)):

      1. plan a route on the floor plan so far (planning.Plan);
      2. walk it, looking for `dwell` seconds at each spot and skipping spots whose view
         was already seen on the way; stop for possible signs on the way (SignCheck);
         a spot that can't be reached, even after backing away, is skipped and avoided
         after that (`max_failures` in a row stop the inspection);
      3. plan again for whatever's still unseen (the map fills in behind piers as it goes),
         up to `max_rounds` times;
      4. probe any confirmed termite tube not measured yet, walk back to `home` and save
         the report.

    A pause ends run() early (Paused); starting again calls run() afresh, which plans for
    whatever's still unseen from wherever the robot is."""

    def __init__(self, control, localizer, navigator, tracker, signs, sign_check, prober, route,
                 params, home, dwell, max_rounds, max_failures):
        self.control, self.localizer, self.navigator, self.tracker = control, localizer, navigator, tracker
        self.signs, self.sign_check, self.prober, self.route = signs, sign_check, prober, route
        self.params, self.home, self.dwell = params, home, dwell
        self.max_rounds, self.max_failures = max_rounds, max_failures
        self.failed = []  # (x, y) of spots that couldn't be reached

    def reset(self):
        """Forget the unreachable spots, for a new inspection."""
        self.failed = []

    def run(self):
        try:
            self.inspect()
        except Paused:
            if self.control.state != "paused":
                self.control.set_state("paused", "Paused. Tap Resume inspection to carry on.")
        except Exception as e:  # report anything unexpected on the phone rather than dying silently
            rospy.logerr("Inspection stopped: %s", e)
            self.navigator.cancel()
            self.control.set_state("stopped", "Auto stopped: %s" % e)

    def inspect(self):
        control = self.control
        control.set_state("starting", "Auto: waiting for navigation and the map")
        if not self.navigator.wait_until_up(30):
            raise RuntimeError("move_base isn't running")
        for _ in range(60):
            if self.tracker.grid is not None:
                break
            control.sleep(0.5)
        else:
            raise RuntimeError("no floor plan yet (is mapping running?)")

        failures = 0
        for round_ in range(self.max_rounds):
            control.check_pause()
            control.set_state("planning", "Auto: planning the route")
            plan = Plan.make(self.tracker.grid, self.localizer.pose(), self.home, self.tracker.seen(), self.failed)
            if "error" in plan.stats:
                raise RuntimeError(plan.stats["error"])
            rospy.loginfo("Inspection: round %d plan has %d spots, %.1f m; %s", round_ + 1, len(plan.spots),
                          plan.length, ", ".join("%s %.0f%%" % (k, 100 * v) for k, v in sorted(plan.stats.items())))
            if not plan.spots:
                break
            for k, spot in enumerate(plan.spots):
                self.route.show(plan.spots, k)
                control.check_pause()
                if spot.gain(self.tracker.seen()) < self.params.min_gain:
                    continue  # seen on the way here
                control.set_state("inspecting", "Auto: spot %d of %d" % (k + 1, len(plan.spots)), (k + 1, len(plan.spots)))
                if self.navigator.go(spot.x, spot.y, spot.yaw, stop_for=self.sign_check):
                    failures = 0
                    control.sleep(self.dwell, stop_for=self.sign_check)
                else:
                    failures += 1
                    self.failed.append((spot.x, spot.y))
                    if failures >= self.max_failures:
                        raise RuntimeError("navigation keeps failing; is the robot stuck?")
            self.route.clear()

        self.prober.probe_all(self.signs.unmeasured_tubes())
        control.set_state("returning", "Auto: walking back to the entrance", (0, 0))
        self.navigator.go(*self.home, stop_for=self.sign_check)
        control.set_state("saving", "Auto: saving the report")
        control.finish("Done. " + self.save_report())

    def save_report(self):
        """Save the inspection report (or just the maps without detection); says where."""
        for service, what in (("pest_detection/save_report", "Report saved"), ("save_maps", "Maps saved")):
            try:
                rospy.wait_for_service(service, timeout=3.0)
                message = rospy.ServiceProxy(service, Trigger)().message
                return "%s: %s" % (what, message.rsplit("/", 1)[-1])
            except (rospy.ROSException, rospy.ServiceException):
                continue
        return "Couldn't save a report (are mapping and detection running?)"
