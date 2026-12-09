"""Viewpoint: where the camera was for one frame, relative to the ground and to level."""
from __future__ import absolute_import, division

import numpy as np

from pest_detector.geometry import quat_matrix


class Viewpoint(object):
    """Where the camera was when a frame was taken. Points and directions passed in are in
    the camera's optical frame. Two references:

      ground  the plane under the robot's feet (base_footprint), which tilts with the
              local slope: for "is this sign on the ground?"
      level   gravity-aligned (odom), with heights measured from the ground under the
              robot, so the body tilting on bumps doesn't skew heights at a distance"""

    def __init__(self, ground_rotation, ground_origin, level_rotation, camera_height):
        self.ground_rotation = ground_rotation  # camera to ground frame (3x3)
        self.ground_origin = ground_origin      # the camera's position in the ground frame
        self.level_rotation = level_rotation    # camera to level frame (3x3)
        self.camera_height = camera_height      # the camera's height above the feet, level (m)

    @classmethod
    def from_transforms(cls, camera_to_ground, camera_to_level, ground_to_level):
        """From TF at the frame's time (geometry_msgs/TransformStamped): the camera in the
        ground frame, the camera in the level frame, and the ground frame in the level frame."""
        g, c = camera_to_ground.transform, camera_to_level.transform
        return cls(quat_matrix(g.rotation), np.array([g.translation.x, g.translation.y, g.translation.z]),
                   quat_matrix(c.rotation), c.translation.z - ground_to_level.transform.translation.z)

    def above_ground(self, point):
        """Height (m) of a point above the plane under the robot's feet."""
        return self.ground_rotation.dot(point)[2] + self.ground_origin[2]

    def to_ground(self, ray):
        """How far along `ray` the ground plane is, in multiples of the ray, or None if the
        ray doesn't point down at it."""
        direction = self.ground_rotation.dot(ray)
        if direction[2] >= -1e-3:
            return None  # looking at or above the horizon
        return -self.ground_origin[2] / direction[2]

    def height(self, point):
        """Height (m) of a point above the ground under the robot, measured level."""
        return self.level_rotation.dot(point)[2] + self.camera_height

    def level(self, vector):
        """The horizontal (x, y) part of a point or direction, in the level frame."""
        return self.level_rotation.dot(vector)[:2]
