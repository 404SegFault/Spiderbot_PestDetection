"""Inspection route planning on a SLAM floor plan. Pure numpy, no ROS, Python 2 or 3, so
it can be tested off the robot.

The robot inspects with a forward-facing camera, so covering the crawlspace means
getting every wall and every patch of floor into the camera's view, close enough for
the detector:

  walls (occupied cells next to free space)  from 0.7-1.6 m: termite tubes need real
                                             depth, and the depth camera starts at 0.6 m
  floor (free cells)                         from 0.35-1.0 m: droppings are small

within the middle of the camera's field of view, with a clear line of sight on the map.

Plan.make() picks standing spots and headings that see what hasn't been seen yet
(greedy weighted set cover; spots that end up adding little are dropped), then orders
them into a short route from the robot to the entrance (nearest neighbour, improved with
2-opt, on walking distances over the map). Walls and the floor along their base weigh
most: that's where termite tubes, droppings and burrows are. Open floor weighs little,
because the camera sees most of it while walking between spots; whatever it misses is
picked up when the inspector plans again.

Everything works on a coarse grid (default 0.1 m) aligned to whole multiples of its
resolution in the map frame, so a cell keeps its key while SLAM's map grows.

One class per module:

  params.py    Params    the planner's settings
  grid.py      Grid      the floor plan on the planning grid: walls, floor, where the robot
                         can walk and stand, and what the camera sees from a pose
  spot.py      Spot      a place to stand and a direction to look
  plan.py      Plan      choosing spots and ordering them into a route
  coverage.py  Coverage  what the camera has seen so far

Use them from here: from spiderbot_navigation.planning import Grid, Params, Plan
"""
from spiderbot_navigation.planning.coverage import Coverage
from spiderbot_navigation.planning.grid import Grid
from spiderbot_navigation.planning.params import Params
from spiderbot_navigation.planning.plan import Plan
from spiderbot_navigation.planning.spot import Spot

__all__ = ["Coverage", "Grid", "Params", "Plan", "Spot"]
