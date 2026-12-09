"""Confirmed pest signs on the map, their risk ratings, and the inspection report. No ROS:
numpy only, so it can be tested off the robot. SignMapperNode (nodes/) feeds it the
detector's sightings and the moisture map. One class per module:

  sign.py          Sign         one sign: its kind, position on the map and sightings
  sign_list.py     SignList     merging sightings into signs; confirming them
  moisture_map.py  MoistureMap  the soil moisture measured so far, near a point and overall
  risk.py          (functions)  risk ratings from the kind of sign and the soil moisture
  report.py        Report       report.md and signs.json
  scorer.py        Scorer       simulation only: scoring a run against the answer key

Who uses whom:

  SignMapperNode -> SignList, MoistureMap, rate(), Report, and AnswerKey -> Scorer
  SignList       -> Sign
  rate()         -> MoistureMap
  Report         -> MoistureMap (summary), and the rated signs and scoring it's given

Use them from here: from pest_detector.signs import SignList, MoistureMap, rate
"""
from pest_detector.signs.moisture_map import MoistureMap
from pest_detector.signs.report import Report
from pest_detector.signs.risk import rate, risk
from pest_detector.signs.scorer import Scorer
from pest_detector.signs.sign import Sign
from pest_detector.signs.sign_list import SignList

__all__ = ["MoistureMap", "Report", "Scorer", "Sign", "SignList", "rate", "risk"]
