"""Drawing detections on the camera image (/pest_detection/image/compressed)."""
from __future__ import absolute_import, division

import cv2

COLORS = {"termite_mud_tube": (0, 140, 255), "rodent_droppings": (255, 0, 255), "rodent_burrow": (0, 230, 255)}  # BGR
SHORT_NAMES = {"termite_mud_tube": "termite tube", "rodent_droppings": "droppings", "rodent_burrow": "burrow"}


def draw(bgr, det):
    """Draw a box and a label for the detection onto the image, in place."""
    x, y, w, h = det.box
    color = COLORS[det.label]
    cv2.rectangle(bgr, (x - 2, y - 2), (x + w + 2, y + h + 2), color, 2)
    text = "%s %.0f%%" % (SHORT_NAMES[det.label], det.score * 100)
    cv2.putText(bgr, text, (x, max(14, y - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(bgr, text, (x, max(14, y - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)
