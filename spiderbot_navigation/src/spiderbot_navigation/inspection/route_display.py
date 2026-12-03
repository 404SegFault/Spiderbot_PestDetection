"""RouteDisplay: the inspection route, for Foxglove."""
from __future__ import absolute_import, division

import rospy
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

from spiderbot_navigation.inspection.geometry import quaternion


class RouteDisplay(object):
    """Publishes the spots still to visit on /inspection/route: arrows for where to stand
    and which way to look, and a line through them in order."""

    def __init__(self, map_frame):
        self.map_frame = map_frame
        self.pub = rospy.Publisher("inspection/route", MarkerArray, queue_size=1, latch=True)

    def show(self, spots, done=0):
        """Show spots[done:], the ones not visited yet."""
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
        self.pub.publish(MarkerArray(markers=markers))

    def clear(self):
        self.show([])
