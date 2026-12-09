"""Geometry helpers for transforms from TF.

They only read the fields of geometry_msgs/Quaternion and TransformStamped, so they import
nothing from ROS and work the same with ROS 2's messages.
"""
from __future__ import absolute_import, division

import numpy as np


def quat_matrix(q):
    """3x3 rotation matrix of a quaternion (anything with x, y, z, w)."""
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def apply(transform, point):
    """A point (numpy x, y, z) moved by a geometry_msgs/TransformStamped, e.g. from the
    camera frame into the map frame."""
    t = transform.transform
    return quat_matrix(t.rotation).dot(point) + np.array([t.translation.x, t.translation.y, t.translation.z])
