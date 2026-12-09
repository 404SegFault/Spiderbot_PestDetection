"""pest_detector: finding pest signs in the camera, confirming and rating them on the map,
and writing inspection reports.

  labels.py    LABELS, NAMES  the kinds of pest sign
  geometry.py  (functions)    rotation matrices and transforms from TF
  vision/      finding signs in one camera frame and placing them in 3D (no ROS: OpenCV, numpy)
  signs/       confirmed signs on the map, risk ratings and the report (no ROS: numpy)
  nodes/       the two ROS nodes, which build the parts above and connect them to topics (rospy)

vision/ and signs/ have no ROS in them, so they can be tested off the robot and carry over
to ROS 2 unchanged; only nodes/ is ROS-specific. Each subpackage's __init__.py lists its
classes, one per module.
"""
