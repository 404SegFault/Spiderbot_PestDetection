#!/usr/bin/env python
"""Autonomous inspection: the Spiderbot walks the crawlspace by itself.

Until it's told to start, it stands by: it never moves on its own, while mapping, the
pest detector and the moisture probe keep working (signs it sees are still confirmed and
reported, and what the camera sees counts as covered). /inspection/status says what it's
still waiting for (navigation, the floor plan, its position on it) or that it's ready.

Switch the phone page to Auto (or call /inspection/start) and it:

  1. plans, from the SLAM floor plan, where to stand and which way to look so the
     camera sees every wall, pier and the floor (spiderbot_navigation.coverage), and
     orders those spots into a short route ending back at the entrance;
  2. walks the route with move_base, skipping spots whose view it has already seen on
     the way. Meanwhile:
       - a possible pest sign in the camera stops it until the detector confirms the
         sign (or ~check_timeout passes and it's dropped as a one-off);
       - for a confirmed termite tube whose soil moisture hasn't been measured, it walks
         the probe up to the tube (the tube's risk rating depends on the moisture);
       - if move_base gives up (usually because the robot is so close to something that
         it can neither plan a way out nor turn on the spot), it backs away from whatever
         the lidar sees closest, clears move_base's costmaps and tries once more, then
         skips the spot if that fails too;
  3. plans again for whatever's still unseen (the map fills in behind piers as it
     moves), until nothing worthwhile is left;
  4. walks back to the entrance and saves the inspection report.

The phone always wins: any command on /teleop/cmd_vel (driving, or STOP) pauses the
inspection and cancels move_base goals (including ones set from Foxglove); so does
switching the phone to Manual (/inspection/pause). Switching back to Auto carries on,
skipping what was seen in the meantime: what the camera has seen is tracked from the
robot's pose all the time, manual driving included. Auto after a finished inspection
starts a new one.

The map frame is where the robot started, facing into the crawlspace through the access
opening. Anything more than ~keep_out_behind_start metres behind that is treated as
outside, so the lidar's view out through the opening doesn't send it outdoors.

Publishes /inspection/status (std_msgs/String, JSON: state, auto, ready, text, walls/floor
coverage 0-1, spot, spots), /inspection/route (visualization_msgs/MarkerArray) and
/inspection/coverage (nav_msgs/OccupancyGrid: 30 = floor seen, 90 = wall seen).
Services /inspection/start and /inspection/pause (std_srvs/Trigger).
"""
import json
import math
import threading

import actionlib
import numpy as np
import rospy
import tf2_ros
from actionlib_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import Point, Quaternion, Twist, Vector3
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty, Trigger, TriggerResponse
from vision_msgs.msg import Detection2DArray
from visualization_msgs.msg import Marker, MarkerArray

from spiderbot_navigation.coverage import Coverage, Grid, Params, Plan, grid_stats

LABELS = ("termite_mud_tube", "rodent_droppings", "rodent_burrow")  # pest_detector's class ids 1-3
NAMES = {"termite_mud_tube": "termite mud tube", "rodent_droppings": "rodent droppings",
         "rodent_burrow": "rodent burrow"}
SAME_SIGN = 0.6  # a detection this close to a confirmed sign of the same kind is that sign (m)
FAILED_STATES = (GoalStatus.ABORTED, GoalStatus.REJECTED, GoalStatus.LOST, GoalStatus.PREEMPTED, GoalStatus.RECALLED)


class Paused(Exception):
    """The operator took over, or asked to pause."""


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def quaternion(yaw):
    return Quaternion(0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


class Inspector(object):
    def __init__(self):
        p = rospy.get_param
        self.map_frame, self.base_frame = p("~map_frame", "map"), p("~base_frame", "base_footprint")
        self.params = Params(keep_out_x=-p("~keep_out_behind_start", 0.8), **p("~planner", {}))
        self.home = (p("~home_x", 0.0), p("~home_y", 0.0), p("~home_yaw", math.pi))
        self.dwell = p("~dwell", 1.0)  # seconds to look at each spot
        self.check_timeout = p("~check_timeout", 4.0)
        self.probe_distance, self.probe_dwell = p("~probe_distance", 0.42), p("~probe_dwell", 3.0)
        self.max_rounds, self.max_failures = p("~max_rounds", 5), p("~max_failures", 4)
        # Backing away when move_base gives up: until the nearest lidar hit is this far from
        # the robot's centre (turning on the spot needs ~0.31 m), at most ~escape_distance
        self.escape_clearance, self.escape_distance = p("~escape_clearance", 0.45), p("~escape_distance", 0.35)

        self.lock = threading.Lock()
        self.state_lock = threading.Lock()  # orders the operator's pause against the worker's state updates
        self.map_msg, self.map_used, self.grid = None, None, None
        self.coverage = Coverage()
        self.findings = []
        self.suspect = None
        self.ignored, self.failed, self.probed = [], [], []
        self.worker, self.pause_requested, self.finished, self.started = None, False, False, False
        self.state, self.text, self.step = "standby", "", (0, 0)  # standby's text comes from standby_text()
        self.nav_up, self.located, self.was_ready = False, False, False
        self.last_cancel = 0.0
        self.scan, self.scan_time, self.laser = None, -1e9, None

        self.tf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf)
        self.client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        # Backing away goes out like move_base's commands, so manual driving still wins
        self.nav_pub = rospy.Publisher("nav/cmd_vel", Twist, queue_size=1)
        self.clear_costmaps = rospy.ServiceProxy("move_base/clear_costmaps", Empty)
        self.status_pub = rospy.Publisher("inspection/status", String, queue_size=2, latch=True)
        self.route_pub = rospy.Publisher("inspection/route", MarkerArray, queue_size=1, latch=True)
        self.coverage_pub = rospy.Publisher("inspection/coverage", OccupancyGrid, queue_size=1, latch=True)
        rospy.Subscriber("move_base/status", GoalStatusArray, self.on_nav_status, queue_size=1)
        rospy.Subscriber("map", OccupancyGrid, self.on_map, queue_size=1)
        rospy.Subscriber("scan", LaserScan, self.on_scan, queue_size=1)
        rospy.Subscriber("teleop/cmd_vel", Twist, self.on_teleop, queue_size=1)
        rospy.Subscriber("pest_detection/detections", Detection2DArray, self.on_detections, queue_size=5)
        rospy.Subscriber("pest_detection/findings", String, self.on_findings, queue_size=1)
        rospy.Service("inspection/start", Trigger, self.on_start)
        rospy.Service("inspection/pause", Trigger, self.on_pause)
        rospy.Timer(rospy.Duration(0.5), self.track)
        rospy.Timer(rospy.Duration(1.0), self.publish_status)
        rospy.Timer(rospy.Duration(2.0), self.publish_coverage)
        self.publish_status()

    # ------------------------------------------------------------------ inputs

    def on_nav_status(self, _msg):
        self.nav_up = True  # move_base publishes its goals' status a few times a second once it's up

    def on_map(self, msg):
        self.map_msg = msg

    def on_scan(self, msg):
        self.scan, self.scan_time = msg, rospy.get_time()

    def on_findings(self, msg):
        self.findings = json.loads(msg.data)

    def on_teleop(self, msg):
        if msg.linear.x or msg.linear.y or msg.angular.z:
            self.request_pause("Paused: manual driving took over. Switch to Auto to carry on.")
        else:  # the phone's STOP
            self.request_pause("Stopped. Switch to Auto to carry on.")
        now = rospy.get_time()
        if now - self.last_cancel > 1.0:  # also stops goals sent from Foxglove
            self.last_cancel = now
            self.client.cancel_all_goals()

    def on_detections(self, msg):
        if self.state not in ("inspecting", "returning") or not msg.detections:
            return
        try:
            to_map = self.tf.lookup_transform(self.map_frame, msg.header.frame_id, msg.header.stamp,
                                              rospy.Duration(0.2))
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            return
        t, q = to_map.transform.translation, to_map.transform.rotation
        for d in msg.detections:
            r = d.results[0]
            label = LABELS[r.id - 1]
            px, py, pz = r.pose.pose.position.x, r.pose.pose.position.y, r.pose.pose.position.z
            # rotate the camera-frame point into the map frame (only x, y are needed)
            x = t.x + (1 - 2 * (q.y * q.y + q.z * q.z)) * px + 2 * (q.x * q.y - q.z * q.w) * py + 2 * (q.x * q.z + q.y * q.w) * pz
            y = t.y + 2 * (q.x * q.y + q.z * q.w) * px + (1 - 2 * (q.x * q.x + q.z * q.z)) * py + 2 * (q.y * q.z - q.x * q.w) * pz
            if x < self.params.keep_out_x or self.finding_near(label, x, y) or any(
                    l == label and math.hypot(x - ix, y - iy) < 0.5 for l, ix, iy in self.ignored):
                continue
            with self.lock:
                if self.suspect is None:
                    self.suspect = (label, x, y)

    def on_start(self, _request):
        worker = self.worker
        if worker is not None and worker.is_alive() and self.pause_requested:
            worker.join(5.0)  # paused a moment ago and still winding down: let it, then resume
        with self.lock:
            if self.running():
                if self.pause_requested:
                    return TriggerResponse(success=False, message="Still pausing, try again")
                return TriggerResponse(success=True, message="Already inspecting")
            resume = self.started and not self.finished
            if self.finished:  # the last inspection finished: start a new one from scratch
                self.coverage = Coverage()
                self.ignored, self.failed, self.probed = [], [], []
                self.finished = False
            self.started, self.pause_requested = True, False
            self.worker = threading.Thread(target=self.run)
            self.worker.daemon = True
            self.worker.start()
        return TriggerResponse(success=True, message="Inspection resumed" if resume else "Inspection started")

    def on_pause(self, _request):
        if not self.running():
            return TriggerResponse(success=False, message="Not inspecting")
        self.client.cancel_all_goals()
        self.request_pause("Paused. Switch to Auto to carry on.")
        return TriggerResponse(success=True, message="Paused")

    def request_pause(self, text):
        """The operator paused the inspection or took over; the worker stops at its next check."""
        with self.state_lock:
            if not self.running() or self.pause_requested:
                return
            self.pause_requested = True
        self.set_state("paused", text)

    # ------------------------------------------------------------------ helpers

    def running(self):
        return self.worker is not None and self.worker.is_alive()

    def waiting_for(self):
        """What Auto would have to wait for before it could set off; empty when it's ready."""
        return [what for what, ok in (("navigation", self.nav_up), ("the floor plan", self.grid is not None),
                                      ("its position", self.located)) if not ok]

    def standby_text(self, missing):
        if not missing:
            return "Standing by, scanning. Switch to Auto to start the inspection."
        names = missing[0] if len(missing) == 1 else ", ".join(missing[:-1]) + " and " + missing[-1]
        return "Standing by: waiting for %s" % names

    def pose(self):
        t = self.tf.lookup_transform(self.map_frame, self.base_frame, rospy.Time(0), rospy.Duration(1.0))
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    def finding_near(self, label, x, y, radius=SAME_SIGN):
        near = [f for f in self.findings if f["type"] == label and math.hypot(f["x"] - x, f["y"] - y) <= radius]
        return min(near, key=lambda f: math.hypot(f["x"] - x, f["y"] - y)) if near else None

    def seen(self):
        with self.lock:
            return set(self.coverage.seen)

    def set_state(self, state, text, step=None):
        with self.state_lock:
            if self.pause_requested and state not in ("paused", "stopped", "done"):
                return  # paused: keep saying why (e.g. not "checking" again after a sign check)
            self.state, self.text = state, text
            if step is not None:
                self.step = step
        rospy.loginfo("Inspection: %s", text)
        self.publish_status()

    def check_pause(self):
        if self.pause_requested:
            self.client.cancel_all_goals()
            raise Paused()

    def sleep(self, seconds, look=True):
        """Wait, staying responsive to the operator and (if look) to possible signs."""
        end = rospy.get_time() + seconds
        while rospy.get_time() < end and not rospy.is_shutdown():
            self.check_pause()
            if look:
                self.handle_suspect()
            rospy.sleep(0.1)

    # ------------------------------------------------------------------ the inspection

    def run(self):
        try:
            self.inspect()
        except Paused:
            if self.state != "paused":
                self.set_state("paused", "Paused. Switch to Auto to carry on.")
        except Exception as e:  # report anything unexpected on the phone rather than dying silently
            rospy.logerr("Inspection stopped: %s", e)
            self.client.cancel_all_goals()
            self.set_state("stopped", "Auto stopped: %s" % e)

    def inspect(self):
        self.set_state("starting", "Auto: waiting for navigation and the map")
        if not self.client.wait_for_server(rospy.Duration(30)):
            raise RuntimeError("move_base isn't running")
        for _ in range(60):
            if self.grid is not None:
                break
            self.sleep(0.5, look=False)
        else:
            raise RuntimeError("no floor plan yet (is mapping running?)")

        failures = 0
        for round_ in range(self.max_rounds):
            self.check_pause()
            self.set_state("planning", "Auto: planning the route")
            plan = Plan.make(self.grid, self.pose(), self.home, self.seen(), self.failed)
            if "error" in plan.stats:
                raise RuntimeError(plan.stats["error"])
            rospy.loginfo("Inspection: round %d plan has %d spots, %.1f m; %s", round_ + 1, len(plan.spots),
                          plan.length, ", ".join("%s %.0f%%" % (k, 100 * v) for k, v in sorted(plan.stats.items())))
            if not plan.spots:
                break
            for k, spot in enumerate(plan.spots):
                self.publish_route(plan.spots, k)
                self.check_pause()
                if spot.gain(self.seen()) < self.params.min_gain:
                    continue  # seen on the way here
                self.set_state("inspecting", "Auto: spot %d of %d" % (k + 1, len(plan.spots)), (k + 1, len(plan.spots)))
                if self.go(spot.x, spot.y, spot.yaw):
                    failures = 0
                    self.sleep(self.dwell)
                else:
                    failures += 1
                    self.failed.append((spot.x, spot.y))
                    if failures >= self.max_failures:
                        raise RuntimeError("navigation keeps failing; is the robot stuck?")
            self.publish_route([], 0)

        self.probe_unmeasured()
        self.set_state("returning", "Auto: walking back to the entrance", (0, 0))
        self.go(*self.home)
        self.set_state("saving", "Auto: saving the report")
        self.finished = True
        self.set_state("done", "Done. " + self.save_report())

    def go(self, x, y, yaw, look=True, timeout=None):
        """Walk to a map pose with move_base. If look, stop for possible pest signs on the
        way. If move_base gives up, back away from whatever's closest and try once more.
        True if it got there."""
        result = self.walk(x, y, yaw, look, timeout)
        if result == GoalStatus.ABORTED:
            self.recover()
            result = self.walk(x, y, yaw, look, timeout)
        return result == GoalStatus.SUCCEEDED

    def walk(self, x, y, yaw, look, timeout):
        """One attempt at a map pose with move_base. Returns the goal's final state
        (GoalStatus), or None if it took longer than timeout."""
        if timeout is None:
            rx, ry, _ = self.pose()
            timeout = 60.0 + 3 * math.hypot(x - rx, y - ry) / 0.1
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = self.map_frame
        goal.target_pose.pose.position = Point(x, y, 0.0)
        goal.target_pose.pose.orientation = quaternion(yaw)
        while not rospy.is_shutdown():
            start = rospy.get_time()  # (re)started after stopping for a sign
            goal.target_pose.header.stamp = rospy.Time.now()
            self.client.send_goal(goal)
            while True:
                rospy.sleep(0.1)
                self.check_pause()
                if look and self.suspect is not None:
                    self.client.cancel_goal()
                    self.handle_suspect()
                    break  # then send the goal again
                state = self.client.get_state()
                if state == GoalStatus.SUCCEEDED or state in FAILED_STATES:
                    return state
                if rospy.get_time() - start > timeout:
                    self.client.cancel_goal()
                    return None
        return None

    def recover(self):
        """move_base gave up. Usually the robot is so close to something (a pier, a wall, or
        something the lidar only glimpsed while the body tilted on a bump) that it can
        neither plan a way out nor turn on the spot. Back away from whatever the lidar sees
        closest, then clear move_base's costmaps, so anything that isn't really there goes;
        the next lidar scans put back whatever is."""
        previous = (self.state, self.text)
        self.set_state("recovering", "Auto: stuck, backing away from an obstacle")
        rospy.logwarn("Inspection: move_base gave up; backing away and trying again")
        try:
            self.back_away()
        finally:
            self.nav_pub.publish(Twist())
        try:
            self.clear_costmaps()
        except (rospy.ServiceException, rospy.ROSException) as e:
            rospy.logwarn("Inspection: couldn't clear move_base's costmaps: %s", e)
        self.sleep(1.5, look=False)  # the costmaps fill in again from the lidar
        self.set_state(*previous)

    def back_away(self, speed=0.05, near=0.8):
        """Walk away from the lidar hits within `near` metres of the robot, closer ones
        pushing harder, until the nearest is ~escape_clearance away. Stops sooner if it's
        hemmed in (the pushes cancel out, or it stops getting further from them), has moved
        ~escape_distance, or would head out through the access opening. The hexapod can
        walk in any direction, so it doesn't need to turn first."""
        x0, y0, _ = self.pose()
        best, best_time = 0.0, rospy.get_time()
        end = rospy.get_time() + 3 * self.escape_distance / speed
        while rospy.get_time() < end and not rospy.is_shutdown():
            self.check_pause()
            points = self.scan_points(near)
            if points is None or not len(points):
                break
            dist = np.hypot(points[:, 0], points[:, 1])
            if dist.min() >= self.escape_clearance:
                break
            if dist.min() > best + 0.02:
                best, best_time = dist.min(), rospy.get_time()
            elif rospy.get_time() - best_time > 3.0:
                break  # not getting any further away
            weight = (near - dist) / near
            push = -(points / dist[:, None] * weight[:, None]).sum(axis=0)
            if np.hypot(*push) < 0.1 * weight.sum():
                break  # hemmed in about equally all round: this is as good as it gets
            vx, vy = (float(v) for v in push / np.hypot(*push) * speed)
            x, y, yaw = self.pose()
            if math.hypot(x - x0, y - y0) > self.escape_distance:
                break
            if x < self.params.keep_out_x + 0.3 and math.cos(yaw) * vx - math.sin(yaw) * vy < 0:
                break  # don't back out through the access opening
            self.nav_pub.publish(Twist(linear=Vector3(vx, vy, 0.0)))
            rospy.sleep(0.1)
        self.nav_pub.publish(Twist())

    def scan_points(self, within):
        """Lidar hits within `within` metres of the robot's centre, as rows of (x, y) in the
        base frame (x forward, y left), or None without a recent scan."""
        scan = self.scan
        if scan is None or rospy.get_time() - self.scan_time > 1.0:
            return None
        if self.laser is None:
            try:
                t = self.tf.lookup_transform(self.base_frame, scan.header.frame_id, rospy.Time(0),
                                             rospy.Duration(1.0))
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
                return None
            self.laser = (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))
        lx, ly, lyaw = self.laser
        ranges = np.asarray(scan.ranges, dtype=float)
        angles = scan.angle_min + scan.angle_increment * np.arange(len(ranges)) + lyaw
        ok = np.isfinite(ranges) & (ranges > scan.range_min) & (ranges < within + 0.1)
        x, y = lx + ranges[ok] * np.cos(angles[ok]), ly + ranges[ok] * np.sin(angles[ok])
        close = np.hypot(x, y) < within
        return np.column_stack((x[close], y[close]))

    def handle_suspect(self):
        """Stop and watch a possible pest sign until the detector confirms it or gives up."""
        with self.lock:
            suspect, self.suspect = self.suspect, None
        if suspect is None:
            return
        label, x, y = suspect
        previous = (self.state, self.text)
        self.set_state("checking", "Auto: checking a possible %s" % NAMES[label])
        end = rospy.get_time() + self.check_timeout
        while rospy.get_time() < end:
            self.check_pause()
            found = self.finding_near(label, x, y)
            if found:
                self.set_state("found", "Auto: found a %s (%s risk)" % (NAMES[label], found["risk"]))
                rospy.sleep(1.0)
                if label == "termite_mud_tube" and found["moisture"] is None:
                    self.probe(found)
                break
            rospy.sleep(0.1)
        else:
            self.ignored.append((label, x, y))  # a one-off: don't stop for it again
        self.set_state(*previous)

    def probe(self, finding):
        """Walk the moisture probe up to a termite tube, facing it."""
        tx, ty = finding["x"], finding["y"]
        # Tubes can be under half a metre apart, so only skip this very tube if tried already
        if any(math.hypot(tx - px, ty - py) < 0.2 for px, py in self.probed):
            return
        self.probed.append((tx, ty))
        rx, ry, _ = self.pose()
        approach = math.atan2(ry - ty, rx - tx)  # from the side the robot saw it from
        grid = self.grid
        for turn in (0.0, 0.4, -0.4, 0.8, -0.8):
            a = approach + turn
            gx, gy = tx + self.probe_distance * math.cos(a), ty + self.probe_distance * math.sin(a)
            i, j = grid.cell(gx, gy)
            if 0 <= i < grid.nx and 0 <= j < grid.ny and grid.traversable[j, i]:
                break
        else:
            rospy.logwarn("Inspection: no room to probe beside the termite tube at (%.2f, %.2f)", tx, ty)
            return
        previous = (self.state, self.text)
        self.set_state("probing", "Auto: measuring the soil moisture beside the termite tube")
        if self.go(gx, gy, a + math.pi, look=False, timeout=90.0):
            self.sleep(self.probe_dwell, look=False)
        self.set_state(*previous)

    def probe_unmeasured(self):
        for f in list(self.findings):
            if f["type"] == "termite_mud_tube" and f["moisture"] is None:
                self.check_pause()
                self.probe(f)

    def save_report(self):
        for service, what in (("pest_detection/save_report", "Report saved"), ("save_maps", "Maps saved")):
            try:
                rospy.wait_for_service(service, timeout=3.0)
                message = rospy.ServiceProxy(service, Trigger)().message
                return "%s: %s" % (what, message.rsplit("/", 1)[-1])
            except (rospy.ROSException, rospy.ServiceException):
                continue
        return "Couldn't save a report (are mapping and detection running?)"

    # ------------------------------------------------------------------ outputs

    def track(self, _event):
        """Rebuild the planning grid when the map changes, and record what the camera sees."""
        msg = self.map_msg
        if msg is not None and msg is not self.map_used:
            info = msg.info
            try:
                self.grid = Grid(msg.data, info.width, info.height, info.resolution,
                                 info.origin.position.x, info.origin.position.y, self.params)
                self.map_used = msg
            except ValueError:
                pass
        if self.grid is None:
            return
        try:
            x, y, yaw = self.pose()
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            return
        self.located = True
        with self.lock:
            self.coverage.mark(self.grid, x, y, yaw)

    def publish_status(self, _event=None):
        missing = self.waiting_for()
        state, text = self.state, self.text
        if state == "standby":
            text = self.standby_text(missing)
            if not missing and not self.was_ready:
                self.was_ready = True
                rospy.loginfo("Inspection: ready. Standing by until it's started (phone Auto or /inspection/start)")
        status = {"state": state, "auto": self.running() and not self.pause_requested, "ready": not missing,
                  "text": text, "spot": self.step[0], "spots": self.step[1]}
        grid = self.grid
        if grid is not None:
            with self.lock:
                seen = self.coverage.mask(grid)
            status.update(grid_stats(grid, seen))
        self.status_pub.publish(String(data=json.dumps(status)))

    def publish_coverage(self, _event):
        grid = self.grid
        if grid is None or self.coverage_pub.get_num_connections() == 0:
            return
        with self.lock:
            seen = self.coverage.mask(grid)
        msg = OccupancyGrid()
        msg.header.stamp, msg.header.frame_id = rospy.Time.now(), self.map_frame
        msg.info.resolution, msg.info.width, msg.info.height = grid.p.res, grid.nx, grid.ny
        msg.info.origin.position.x, msg.info.origin.position.y = grid.i0 * grid.p.res, grid.j0 * grid.p.res
        msg.info.origin.position.z = 0.05
        msg.info.origin.orientation.w = 1.0
        values = (seen & grid.wall_target.ravel()) * 90 + (seen & grid.floor_target.ravel()) * 30
        msg.data = values.astype(int).tolist()
        self.coverage_pub.publish(msg)

    def publish_route(self, spots, done):
        """Spots still to visit as arrows (with the route between them as a line)."""
        markers = [Marker(action=Marker.DELETEALL)]
        line = Marker(type=Marker.LINE_STRIP, ns="route", id=0, action=Marker.ADD)
        line.header.frame_id = self.map_frame
        line.pose.orientation.w = 1.0
        line.scale.x = 0.02
        line.color.r, line.color.g, line.color.b, line.color.a = 0.2, 0.8, 1.0, 0.8
        for k, s in enumerate(spots[done:]):
            arrow = Marker(type=Marker.ARROW, ns="spots", id=k, action=Marker.ADD)
            arrow.header.frame_id = self.map_frame
            arrow.pose.position = Point(s.x, s.y, 0.05)
            arrow.pose.orientation = quaternion(s.yaw)
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.25, 0.04, 0.04
            arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = 0.2, 0.8, 1.0, 1.0
            markers.append(arrow)
            line.points.append(Point(s.x, s.y, 0.05))
        if len(line.points) > 1:
            markers.append(line)
        self.route_pub.publish(MarkerArray(markers=markers))


if __name__ == "__main__":
    rospy.init_node("inspector")
    Inspector()
    rospy.spin()
