"""The two ROS nodes (rospy). Each builds its parts from vision/ or signs/ and connects
them to topics, TF and services. One class per module:

  pest_detector_node.py  PestDetectorNode  camera in, located detections out
                                           (started by scripts/pest_detector_node.py)
  sign_mapper_node.py    SignMapperNode    detections in, confirmed and rated signs out;
                                           saves the report (scripts/sign_mapper.py)
  sign_markers.py        SignMarkers       the signs as markers for Foxglove
  answer_key.py          AnswerKey         simulation only: the answer key, the robot's
                                           true path, and scoring the report (Scorer)

Who uses whom:

  PestDetectorNode -> vision: RuleBasedDetector, SignLocator, TubeCheck, DepthCamera, Viewpoint
  SignMapperNode   -> signs: SignList, MoistureMap, rate(), Report; SignMarkers, AnswerKey
  AnswerKey        -> signs: Scorer

Nothing is imported here, so each node loads only what it uses (the sign mapper doesn't
need OpenCV): import from the module, e.g.
from pest_detector.nodes.sign_mapper_node import SignMapperNode
"""
