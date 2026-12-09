"""Report: the inspection report, report.md and signs.json."""
from __future__ import absolute_import, division

import json
import os
import time

import numpy as np

from pest_detector.signs.moisture_map import RADIUS as MOISTURE_RADIUS
from pest_detector.signs.risk import DAMP


class Report(object):
    """The inspection report, written into a folder (usually beside the saved maps):

      report.md   for people: every confirmed sign with its risk, position, nearby soil
                  moisture and sightings; a soil moisture summary; in simulation, the
                  score against the world's answer key
      signs.json  for software: the same signs

    findings: rated signs (signs.risk.rate); moisture: MoistureMap; scoring: the answer
    key section's lines (AnswerKey.lines), or None outside the simulation."""

    def __init__(self, findings, moisture, scoring=None):
        self.findings, self.moisture, self.scoring = findings, moisture, scoring

    def write(self, folder):
        with open(os.path.join(folder, "report.md"), "w") as f:
            f.write("\n".join(self.lines()) + "\n")
        with open(os.path.join(folder, "signs.json"), "w") as f:
            json.dump(self.signs_json(), f, indent=1)

    def lines(self):
        """report.md, line by line."""
        lines = ["# Spiderbot inspection report", "",
                 "Saved %s. Positions are metres in the map frame (origin = where the robot started)." %
                 time.strftime("%Y-%m-%d %H:%M"), "", "## Findings", ""]
        if self.findings:
            lines += ["| # | Sign | Risk | Position (x, y) | Soil moisture within %.1f m | Seen |" % MOISTURE_RADIUS,
                      "|---|---|---|---|---|---|"]
            for k, s in enumerate(self.findings):
                lines.append("| %d | %s | %s | %.2f, %.2f | %s | %d times |" % (
                    k + 1, s.name, s.risk, s.pos[0], s.pos[1],
                    "%.0f" % s.moisture if s.moisture is not None else "not measured: walk the probe closer",
                    s.n))
        else:
            lines.append("No pest signs confirmed.")
        lines += ["", "Risk: termite tubes are HIGH in damp soil (moisture %d+ on the 1-98 scale), otherwise MEDIUM;"
                  " burrows are HIGH; droppings are MEDIUM." % DAMP, ""]
        lines += self.moisture_summary()
        if self.scoring is not None:
            lines += self.scoring
        return lines

    def moisture_summary(self):
        measured = self.moisture.measured()
        if measured is None:
            return []
        values, cell = measured
        return ["## Soil moisture", "",
                "Measured %.1f m2 along the robot's path: mean %.0f, wettest %d; %.1f m2 damp (%d+)." % (
                    values.size * cell, values.mean(), values.max(), np.sum(values >= DAMP) * cell, DAMP),
                ""]

    def signs_json(self):
        return [{"type": s.label, "risk": s.risk, "x": round(s.pos[0], 3), "y": round(s.pos[1], 3),
                 "z": round(s.pos[2], 3), "moisture": s.moisture, "sightings": s.n,
                 "confidence": round(s.score, 2)} for s in self.findings]
