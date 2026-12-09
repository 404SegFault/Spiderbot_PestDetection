"""The detector interface: what every pest-sign detector takes and returns."""
from __future__ import absolute_import, division

from collections import namedtuple

# One sign found in a frame. label: one of labels.LABELS; score: confidence 0-1;
# box: (x, y, w, h) pixels; point: (u, v) pixel to locate the sign in 3D (on its surface)
Detection = namedtuple("Detection", "label score box point")


class Detector(object):
    """A pest-sign detector. Subclasses implement detect(); the rest of the pipeline uses
    nothing else, so a trained model can replace RuleBasedDetector without changing it."""

    def detect(self, bgr):
        """The pest signs in a camera frame (an OpenCV BGR image), as a list of Detection."""
        raise NotImplementedError
