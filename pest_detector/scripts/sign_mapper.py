#!/usr/bin/env python
"""The sign_mapper node: confirms pest signs on the map, rates them and writes reports
(see the package README).

The node is SignMapperNode in pest_detector.nodes; the logic is in pest_detector.signs
(one class per module, listed in its __init__.py).
"""
import rospy

from pest_detector.nodes.sign_mapper_node import SignMapperNode

if __name__ == "__main__":
    rospy.init_node("sign_mapper")
    SignMapperNode()
    rospy.spin()
