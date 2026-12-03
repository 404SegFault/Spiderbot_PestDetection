"""Navigator: walking the robot to map poses with move_base."""
from __future__ import absolute_import, division

import math

import actionlib
import rospy
from actionlib_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import Point
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from std_srvs.srv import Empty

from spiderbot_navigation.inspection.geometry import quaternion

FAILED_STATES = (GoalStatus.ABORTED, GoalStatus.REJECTED, GoalStatus.LOST, GoalStatus.PREEMPTED, GoalStatus.RECALLED)


class Navigator(object):
    """Walks the robot to map poses with move_base, stopping on the way when asked to, and
    gets it unstuck (Recovery) when move_base gives up.

    stop_for, where a method takes it, is any object with two methods (an interface, in
    C++ terms; the inspection passes its SignCheck):
      pending()  True when something needs the robot to stop, e.g. a possible pest sign;
      handle()   deals with it while the robot stands still."""

    def __init__(self, control, localizer, recovery):
        self.control, self.localizer, self.recovery = control, localizer, recovery
        self.up = False  # move_base is running
        self.client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        self.clear_costmaps = rospy.ServiceProxy("move_base/clear_costmaps", Empty)
        rospy.Subscriber("move_base/status", GoalStatusArray, self.on_status, queue_size=1)

    def on_status(self, _msg):
        self.up = True  # move_base publishes its goals' status a few times a second once it's up

    def wait_until_up(self, timeout):
        return self.client.wait_for_server(rospy.Duration(timeout))

    def cancel(self):
        """Stop whatever move_base is doing, including goals sent from Foxglove."""
        self.client.cancel_all_goals()

    def go(self, x, y, yaw, stop_for=None, timeout=None):
        """Walk to a map pose. If move_base gives up, back away from whatever's closest and
        try once more. True if it got there."""
        result = self.walk(x, y, yaw, stop_for, timeout)
        if result == GoalStatus.ABORTED:
            self.recover()
            result = self.walk(x, y, yaw, stop_for, timeout)
        return result == GoalStatus.SUCCEEDED

    def walk(self, x, y, yaw, stop_for, timeout):
        """One attempt at a map pose with move_base. Returns the goal's final state
        (GoalStatus), or None if it took longer than timeout (default: generous for the
        distance at 0.1 m/s)."""
        if timeout is None:
            rx, ry, _ = self.localizer.pose()
            timeout = 60.0 + 3 * math.hypot(x - rx, y - ry) / 0.1
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = self.localizer.map_frame
        goal.target_pose.pose.position = Point(x, y, 0.0)
        goal.target_pose.pose.orientation = quaternion(yaw)
        while not rospy.is_shutdown():
            start = rospy.get_time()  # (re)started after stopping on the way
            goal.target_pose.header.stamp = rospy.Time.now()
            self.client.send_goal(goal)
            while True:
                rospy.sleep(0.1)
                self.control.check_pause()
                if stop_for is not None and stop_for.pending():
                    self.client.cancel_goal()
                    stop_for.handle()
                    break  # then send the goal again
                state = self.client.get_state()
                if state == GoalStatus.SUCCEEDED or state in FAILED_STATES:
                    return state
                if rospy.get_time() - start > timeout:
                    self.client.cancel_goal()
                    return None
        return None

    def recover(self):
        """move_base gave up: back away from whatever the lidar sees closest, then clear
        move_base's costmaps, so anything that isn't really there goes (the next lidar
        scans put back whatever is)."""
        with self.control.doing("recovering", "Auto: stuck, backing away from an obstacle"):
            rospy.logwarn("Inspection: move_base gave up; backing away and trying again")
            self.recovery.back_away()
            try:
                self.clear_costmaps()
            except (rospy.ServiceException, rospy.ROSException) as e:
                rospy.logwarn("Inspection: couldn't clear move_base's costmaps: %s", e)
            self.control.sleep(1.5)  # the costmaps fill in again from the lidar
