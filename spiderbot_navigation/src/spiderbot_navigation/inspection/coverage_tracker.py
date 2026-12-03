"""CoverageTracker: the planning grid, kept up to date from SLAM, and what the camera has seen."""
from __future__ import absolute_import, division

import threading

import rospy
from nav_msgs.msg import OccupancyGrid

from spiderbot_navigation.inspection.localizer import TF_ERRORS
from spiderbot_navigation.planning import Coverage, Grid


class CoverageTracker(object):
    """Rebuilds the planning grid whenever SLAM's /map changes, and records what the camera
    sees from the robot's pose twice a second, whoever is driving: Auto skips whatever was
    seen while standing by or driving by hand. Publishes it on /inspection/coverage for
    Foxglove (30 = floor seen, 90 = wall seen)."""

    def __init__(self, localizer, params):
        self.localizer, self.params = localizer, params
        self.grid = None  # the planning Grid, None until SLAM has a map
        self.coverage = Coverage()
        self.lock = threading.Lock()
        self.map_msg, self.map_used = None, None
        self.pub = rospy.Publisher("inspection/coverage", OccupancyGrid, queue_size=1, latch=True)
        rospy.Subscriber("map", OccupancyGrid, self.on_map, queue_size=1)
        rospy.Timer(rospy.Duration(0.5), self.track)
        rospy.Timer(rospy.Duration(2.0), self.publish)

    def on_map(self, msg):
        self.map_msg = msg

    def seen(self):
        """Keys of the cells seen so far (a copy)."""
        with self.lock:
            return set(self.coverage.seen)

    def stats(self):
        """{"walls": 0-1, "floor": 0-1} seen so far, or {} before there's a map."""
        grid = self.grid
        if grid is None:
            return {}
        with self.lock:
            seen = self.coverage.mask(grid)
        return grid.stats(seen)

    def reset(self):
        """Forget what's been seen, for a new inspection."""
        with self.lock:
            self.coverage = Coverage()

    def track(self, _event):
        """Rebuild the grid if the map changed, and record what the camera sees now."""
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
            x, y, yaw = self.localizer.pose()
        except TF_ERRORS:
            return
        with self.lock:
            self.coverage.mark(self.grid, x, y, yaw)

    def publish(self, _event):
        grid = self.grid
        if grid is None or self.pub.get_num_connections() == 0:
            return
        with self.lock:
            seen = self.coverage.mask(grid)
        msg = OccupancyGrid()
        msg.header.stamp, msg.header.frame_id = rospy.Time.now(), self.localizer.map_frame
        msg.info.resolution, msg.info.width, msg.info.height = grid.p.res, grid.nx, grid.ny
        msg.info.origin.position.x, msg.info.origin.position.y = grid.i0 * grid.p.res, grid.j0 * grid.p.res
        msg.info.origin.position.z = 0.05
        msg.info.origin.orientation.w = 1.0
        values = (seen & grid.wall_target.ravel()) * 90 + (seen & grid.floor_target.ravel()) * 30
        msg.data = values.astype(int).tolist()
        self.pub.publish(msg)
