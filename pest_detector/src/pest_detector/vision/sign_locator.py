"""SignLocator: where a detection is in 3D, dropping signs that are in the wrong place."""
from __future__ import absolute_import, division

import math

GROUND_SIGNS = ("rodent_droppings", "rodent_burrow")


class SignLocator(object):
    """Works out where each detection is in 3D from the depth image.

    The depth camera can't measure closer than ~0.6 m, so a ground sign nearer than that is
    placed where the pixel's ray meets the ground instead. Signs in the wrong place are
    dropped: ground signs must be on the ground (the plane under the robot's feet), and
    termite tubes must pass TubeCheck."""

    def __init__(self, camera, tube_check):
        self.camera = camera          # DepthCamera
        self.tube_check = tube_check  # TubeCheck

    def locate(self, det, depth, view):
        """3D position (x, y, z) of the detection's point in the camera frame, or None.
        depth: the depth image (m); view: Viewpoint for this frame."""
        u, v = det.point
        point = self.camera.point(u, v, depth)
        if point is None:
            if det.label not in GROUND_SIGNS:
                return None  # only ground signs can be placed without depth
            # Too close for the depth camera: use where the ray meets the ground
            ray = self.camera.ray(u, v)
            t = view.to_ground(ray)
            if t is None:
                return None
            if t * math.sqrt(ray.dot(ray)) > self.camera.min_depth + 0.1:
                return None  # depth should have seen something this far away: it's beyond range or the sky
            point = ray * t
        if det.label in GROUND_SIGNS and abs(view.above_ground(point)) > 0.1:
            return None  # a "ground" sign that isn't on the ground
        if det.label == "termite_mud_tube" and not self.tube_check.is_tube(det, depth, point, view):
            return None
        return tuple(float(c) for c in point)
