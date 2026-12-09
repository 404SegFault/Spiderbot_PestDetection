"""SignMarkers: the confirmed signs as markers for Foxglove."""
from __future__ import absolute_import, division

from visualization_msgs.msg import Marker, MarkerArray

RISK_COLORS = {"HIGH": (0.9, 0.15, 0.15), "MEDIUM": (1.0, 0.6, 0.1)}


class SignMarkers(object):
    """/pest_detection/signs: a disc per rated sign, coloured by risk (red HIGH, orange
    MEDIUM), with a label above it giving its kind, risk and soil moisture."""

    def __init__(self, frame):
        self.frame = frame  # the map frame

    def markers(self, findings):
        """A MarkerArray for the rated signs (signs.risk.rate), replacing the last one."""
        markers = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
        for k, s in enumerate(findings):
            x, y, z = s.pos
            color = RISK_COLORS[s.risk]
            disc = Marker(type=Marker.CYLINDER, ns="sign", id=k, frame_locked=True)
            disc.header.frame_id = self.frame
            disc.pose.position.x, disc.pose.position.y, disc.pose.position.z = x, y, z
            disc.pose.orientation.w = 1.0
            disc.scale.x, disc.scale.y, disc.scale.z = 0.22, 0.22, 0.02
            disc.color.r, disc.color.g, disc.color.b, disc.color.a = color + (0.9,)
            label = Marker(type=Marker.TEXT_VIEW_FACING, ns="label", id=k, frame_locked=True)
            label.header.frame_id = self.frame
            label.pose.position.x, label.pose.position.y, label.pose.position.z = x, y, z + 0.25
            label.pose.orientation.w = 1.0
            label.scale.z = 0.09
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            moisture = "moisture %d" % s.moisture if s.moisture is not None else "moisture ?"
            label.text = "%s | %s | %s" % (s.name, s.risk, moisture)
            markers.markers += [disc, label]
        return markers
