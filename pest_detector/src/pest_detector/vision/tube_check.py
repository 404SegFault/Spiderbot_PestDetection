"""TubeCheck: is a tube-like line in the image really a termite tube?"""
from __future__ import absolute_import, division

import math


class TubeCheck(object):
    """Termite tubes are built up from the soil on walls and piers. A thin brown vertical
    line in the image passes as a tube only if, in 3D:

      - its centre is between 0.08 and 0.65 m up, and its bottom end within 0.2 m of the
        ground;
      - its top and bottom ends are about the same distance away (within 0.2 m), i.e.
        it's on an upright surface. That rules out overhead pipes, which look like
        vertical lines when seen along their length but are high up and recede, and
        straight lines lying on the ground;
      - it's at least min_width across (real tubes are pencil-width or more): the edge of
        a flat mud smear seen at an angle makes a line only a few mm wide;
      - it's seen within max_angle of face-on, because at a grazing angle any mark on a
        wall looks thin.

    Heights are measured level (Viewpoint.height), so the body tilting on bumps doesn't
    skew them at a distance."""

    def __init__(self, camera, min_width, max_angle=math.radians(60)):
        self.camera = camera        # DepthCamera
        self.min_width = min_width  # m
        self.max_angle = max_angle

    def is_tube(self, det, depth, centre, view):
        """Does the detection pass? centre: its 3D point (camera frame); view: Viewpoint."""
        if not 0.08 < view.height(centre) < 0.65:
            return False
        x, y, w, h = det.box
        if self.camera.size(w, centre[2]) < self.min_width:
            return False  # too thin to be a tube, e.g. the edge of a mud smear seen at an angle
        top, bottom = self.camera.point(x + w // 2, y + 2, depth), self.camera.point(x + w // 2, y + h - 3, depth)
        if top is None or bottom is None:
            return False
        reach = [math.hypot(*view.level(p)) for p in (top, bottom)]  # level distance from the camera
        return view.height(bottom) < 0.2 and abs(reach[0] - reach[1]) < 0.2 and \
            self.face_on(det, depth, centre, view)

    def face_on(self, det, depth, centre, view):
        """Is the surface behind a detection seen within max_angle of face-on? Its direction
        comes from the depth a little either side; True if that can't be measured."""
        x, y, w, h = det.box
        v = y + h // 2
        left, right = self.camera.point(x - 12, v, depth), self.camera.point(x + w + 12, v, depth)
        if left is None or right is None:
            return True
        along, toward = view.level(right - left), view.level(centre)
        n_along, n_toward = math.hypot(*along), math.hypot(*toward)
        if n_along < 1e-3 or n_toward < 1e-3:
            return True
        # Face-on means looking across the surface: the view is perpendicular to its direction
        return abs(along.dot(toward)) / (n_along * n_toward) < math.sin(self.max_angle)
