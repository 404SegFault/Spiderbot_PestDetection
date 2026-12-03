"""Small geometry helpers for the inspector: map poses are (x, y, yaw)."""
from __future__ import absolute_import, division

import math

from geometry_msgs.msg import Quaternion


def yaw_of(q):
    """Heading (rad) of a quaternion, for a body that stays roughly upright."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def quaternion(yaw):
    return Quaternion(0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


def transform_xy(transform, point):
    """(x, y) of point (x, y, z) after a geometry_msgs/Transform; z is dropped."""
    t, q = transform.translation, transform.rotation
    px, py, pz = point
    x = t.x + (1 - 2 * (q.y * q.y + q.z * q.z)) * px + 2 * (q.x * q.y - q.z * q.w) * py + 2 * (q.x * q.z + q.y * q.w) * pz
    y = t.y + 2 * (q.x * q.y + q.z * q.w) * px + (1 - 2 * (q.x * q.x + q.z * q.z)) * py + 2 * (q.y * q.z - q.x * q.w) * pz
    return x, y
