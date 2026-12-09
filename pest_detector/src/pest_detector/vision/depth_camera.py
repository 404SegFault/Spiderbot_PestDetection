"""DepthCamera: pixel rays and depth readings."""
from __future__ import absolute_import, division

import numpy as np


class DepthCamera(object):
    """The colour camera as a pinhole camera, with the depth image registered to it (one
    depth reading in metres per colour pixel). Pixels are (u, v) = (column, row). Points
    are in the camera's optical frame: z forward, x right, y down, in metres."""

    def __init__(self, min_depth, max_depth):
        # The depth camera's working range (m). It can't measure closer than min_depth
        # (~0.6 m on the Astra), so it reads nothing for anything nearer.
        self.min_depth, self.max_depth = min_depth, max_depth
        self.intrinsics = None  # fx, fy, cx, cy (pixels), from camera_info

    def set_intrinsics(self, fx, fy, cx, cy):
        self.intrinsics = (fx, fy, cx, cy)

    @property
    def ready(self):
        """Have the intrinsics arrived yet?"""
        return self.intrinsics is not None

    def ray(self, u, v):
        """The direction through pixel (u, v), scaled so it reaches 1 m straight ahead."""
        fx, fy, cx, cy = self.intrinsics
        return np.array([(u - cx) / fx, (v - cy) / fy, 1.0])

    def point(self, u, v, depth):
        """3D point at pixel (u, v) from the depth image (the median of the valid readings
        in the 5x5 pixels around it), or None if there's no valid depth or the pixel is
        outside the image."""
        if not (0 <= u < depth.shape[1] and 0 <= v < depth.shape[0]):
            return None
        patch = depth[max(v - 2, 0):v + 3, max(u - 2, 0):u + 3]
        valid = patch[np.isfinite(patch) & (patch >= self.min_depth) & (patch <= self.max_depth)]
        return self.ray(u, v) * float(np.median(valid)) if valid.size else None

    def size(self, pixels, distance):
        """How big (m) something `pixels` across in the image is, `distance` m ahead."""
        return pixels * distance / self.intrinsics[0]
