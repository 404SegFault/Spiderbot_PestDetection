"""Params: the planner's settings."""
from __future__ import absolute_import, division

import math


class Params(object):
    """Planner settings. Distances in metres, angles in radians. Override any of them by
    keyword, e.g. Params(min_gain=30): the inspector passes its ~planner parameter here."""
    res = 0.1                    # planning grid
    camera_offset = 0.11         # the camera is this far ahead of the robot's centre
    fov = math.radians(48)       # part of the camera's 58 deg view that counts as "seen"
    ray_step = math.radians(3)
    floor_range = (0.35, 1.0)    # distance from the camera
    wall_range = (0.7, 1.6)
    wall_weight = 3.0            # walls and piers: termite tubes
    base_weight = 2.0            # floor along their base: rodents run along walls, so
    base_width = 0.35            #   droppings and burrows collect there
    floor_weight = 0.15          # open floor: mostly seen while walking between spots
    travel_clearance = 0.25      # robot centre to the nearest obstacle when walking
    view_clearance = 0.35        # ... when standing at a spot
    unknown_clearance = 0.15     # spots stay this far from unmapped space
    lattice = 3                  # candidate spots every 3 cells
    headings = 16
    min_gain = 20.0              # a spot must newly see at least this much (weighted cells)
    max_spots = 80
    turn_cost = 0.15             # metres of walking that cost the same as turning 1 rad
    keep_out_x = None            # map x below this is outside the crawlspace (None: no limit)
    avoid_radius = 0.3           # no spots this close to ones that couldn't be reached

    def __init__(self, **overrides):
        for name, value in overrides.items():
            if not hasattr(Params, name):
                raise TypeError("unknown planner parameter %r" % name)
            setattr(self, name, value)
