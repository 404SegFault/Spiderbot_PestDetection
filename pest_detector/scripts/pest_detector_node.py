#!/usr/bin/env python
"""The pest_detector node: finds pest signs in the camera and locates them in 3D (see the
package README).

The node is PestDetectorNode in pest_detector.nodes; the detection itself is in
pest_detector.vision (one class per module, listed in its __init__.py).
"""
import rospy

from pest_detector.nodes.pest_detector_node import PestDetectorNode

if __name__ == "__main__":
    rospy.init_node("pest_detector")
    PestDetectorNode()
    rospy.spin()
