"""The inspector node's parts (rospy). What the inspection does is in the package README;
this is how the code is laid out. One class per module:

  node.py              InspectorNode    builds the parts; the start/pause services, manual
                                        driving taking over, and /inspection/status
  control.py           Control          the operator's start and pause, and what the
                                        inspection is doing (its state); runs it in a thread
  inspection_run.py    InspectionRun    one inspection: plan, walk the route, probe tubes,
                                        walk back, save the report
  navigator.py         Navigator        walking to map poses with move_base
  recovery.py          Recovery         backing away when move_base gives up
  sign_watcher.py      SignWatcher      possible and confirmed pest signs from the detector
  sign_check.py        SignCheck        stopping to confirm a possible sign
  tube_prober.py       TubeProber       walking the moisture probe up to termite tubes
  coverage_tracker.py  CoverageTracker  the planning grid from SLAM's map, and what the
                                        camera has seen
  localizer.py         Localizer        poses from TF
  route_display.py     RouteDisplay     the route as markers for Foxglove
  geometry.py          (functions)      yaw and quaternion helpers

Who uses whom (each part gets the ones it needs in its constructor):

  InspectorNode -> Control, InspectionRun (and builds everything else)
  InspectionRun -> Navigator, SignCheck, TubeProber, CoverageTracker, RouteDisplay
  SignCheck     -> SignWatcher, TubeProber
  TubeProber    -> Navigator
  Navigator     -> Recovery
  most parts    -> Control (pause checks, state), Localizer (poses)

The route planning itself is in spiderbot_navigation.planning, which has no ROS in it.
"""
from spiderbot_navigation.inspection.node import InspectorNode

__all__ = ["InspectorNode"]
