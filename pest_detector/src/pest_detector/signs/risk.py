"""Risk ratings for confirmed signs, using the measured soil moisture:

  termite mud tube   HIGH in damp soil (termites need moisture), otherwise MEDIUM
  rodent burrow      HIGH (an active entry point)
  rodent droppings   MEDIUM
"""
from __future__ import absolute_import, division

DAMP = 45  # moisture (1-98) at which soil counts as damp


def risk(label, moisture):
    """"HIGH" or "MEDIUM" for a sign of kind `label` in soil of this moisture (None if
    not measured)."""
    if label == "termite_mud_tube":
        return "HIGH" if moisture is not None and moisture >= DAMP else "MEDIUM"
    return "HIGH" if label == "rodent_burrow" else "MEDIUM"


def rate(signs, moisture_map):
    """Rate confirmed signs (from SignList.confirmed()): sets each one's moisture (from
    the MoistureMap) and risk. Returns them HIGH first, then in the order first seen."""
    for s in signs:
        s.moisture = moisture_map.near(s.pos[0], s.pos[1])
        s.risk = risk(s.label, s.moisture)
    return sorted(signs, key=lambda s: (s.risk != "HIGH", s.first))
