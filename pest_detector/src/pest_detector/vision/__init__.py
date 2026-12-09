"""Finding pest signs in one camera frame and placing them in 3D. No ROS: OpenCV and numpy
only, so it can be tested off the robot. PestDetectorNode (nodes/) runs it on the camera.
One class per module:

  detector.py             Detector, Detection  the detector interface: detect(bgr) -> [Detection]
  rule_based_detector.py  RuleBasedDetector    colour and shape rules, tuned on the simulation
  depth_camera.py         DepthCamera          pixel rays and depth readings
  viewpoint.py            Viewpoint            where the camera was for a frame, relative to
                                               the ground and to level
  sign_locator.py         SignLocator          a detection's 3D position; drops signs that
                                               are in the wrong place
  tube_check.py           TubeCheck            is a tube-like line really a termite tube?
  annotate.py             (functions)          drawing detections on the camera image

Who uses whom (each part gets the ones it needs in its constructor):

  PestDetectorNode -> RuleBasedDetector, SignLocator, DepthCamera, Viewpoint (one per frame)
  SignLocator      -> DepthCamera, TubeCheck
  TubeCheck        -> DepthCamera

Use them from here: from pest_detector.vision import RuleBasedDetector, SignLocator
"""
from pest_detector.vision.depth_camera import DepthCamera
from pest_detector.vision.detector import Detection, Detector
from pest_detector.vision.rule_based_detector import RuleBasedDetector
from pest_detector.vision.sign_locator import SignLocator
from pest_detector.vision.tube_check import TubeCheck
from pest_detector.vision.viewpoint import Viewpoint

__all__ = ["DepthCamera", "Detection", "Detector", "RuleBasedDetector", "SignLocator", "TubeCheck", "Viewpoint"]
