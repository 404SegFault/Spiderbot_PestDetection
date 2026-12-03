#!/usr/bin/env python
"""The inspector node: autonomous inspection (see the package README).

The code is in spiderbot_navigation.inspection (one class per module, listed in its
__init__.py) and the route planning in spiderbot_navigation.planning.
"""
import rospy

from spiderbot_navigation.inspection import InspectorNode

if __name__ == "__main__":
    rospy.init_node("inspector")
    InspectorNode()
    rospy.spin()
