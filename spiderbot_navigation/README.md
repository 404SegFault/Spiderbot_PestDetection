# spiderbot_navigation

Autonomous inspection: tap **Start inspection** on the phone page and the Spiderbot
inspects the crawlspace by itself, then walks back to the entrance and saves the report.
Manual driving always overrides it (**Take over** on the phone). `crawlspace.launch` in `spiderbot_gazebo` starts all of this
by default (`navigation:=false` turns it off; manual driving still works).

```bash
rosservice call /inspection/start    # same as Start inspection / Resume inspection on the phone
rosservice call /inspection/pause    # same as Take over
```

## Before it starts: standing by

The robot never starts an inspection by itself. From launch until Start inspection it
stands still while mapping, the detector and the moisture probe keep working:

- pest signs the camera sees are still confirmed and announced on the phone;
- what the camera sees counts as covered, so the first route leaves it out;
- you can drive it by hand meanwhile; that doesn't start the inspection either.

The phone's header says **"Standing by: waiting for ..."** (navigation, the floor plan,
its position) until the inspection could set off straight away. Then it says **"Standing
by, scanning. Tap Start inspection to begin."** and the button says "ready". Starting
before then is fine: the inspection waits for whatever is missing.

## What the inspection does

1. **Plans a route from the live floor plan.** The robot doesn't know the crawlspace in
   advance; it uses gmapping's `/map` as it is when the inspection starts. The planner
   (`spiderbot_navigation.planning`) works out what the camera has to see:
   - every wall, pier and post (termite tubes), from 0.7-1.6 m away, because tubes need
     real depth and the depth camera starts at 0.6 m;
   - the floor along their base (rodents run along walls, so droppings and burrows
     collect there), from 1 m or closer;
   - the open floor, which it mostly sees while walking between spots.

   It chooses spots to stand and headings to face that see the most of what hasn't been
   seen yet (greedy set cover), and drops any spot that ends up adding little. It then
   orders them into a short walk from the robot to the entrance (nearest neighbour,
   then 2-opt, on walking distances over the map).
2. **Walks the route with move_base**, looking for a second at each spot. It skips spots
   whose view was already seen on the way. Meanwhile:
   - **a possible pest sign stops it.** It waits until the detector confirms the sign (3
     sightings) and announces it on the phone. A one-off false detection gets dropped after
     4 s, and it won't stop for that one again;
   - **termite tubes get the probe.** Once a tube is confirmed, the robot walks up to it
     (probe tip about 0.35 m from the tube) to measure the soil moisture. The tube's risk
     (HIGH in damp soil) depends on that moisture;
   - **if move_base gives up, it backs away and tries again.** This usually happens when the
     robot is so close to something that move_base can neither plan a path out nor turn on
     the spot ("Failed to get a plan", "Rotation cmd in collision"). The robot sidesteps
     or backs away from whatever the lidar sees closest, all round, until it's 0.45 m clear
     or has moved 0.35 m. It then clears move_base's costmaps, which drops anything the lidar
     only glimpsed while the body tilted on a bump, and tries the spot once more. If that
     fails too, it skips the spot. Only four unreachable spots in a row stop the inspection.
3. **Plans again** for whatever is still unseen. The map fills in behind piers as the
   robot moves. It repeats until no spot would add enough.
4. **Walks back to the entrance** and saves the report (`/pest_detection/save_report`).

What the camera has seen is tracked from the robot's actual pose the whole time, manual
driving included. If you drive somewhere first, the inspection skips it.

### Manual override

Velocity commands from the phone page and Foxglove's Teleop panel go on `/teleop/cmd_vel`;
move_base's (and the inspector's own, when it backs away from an obstacle) go on `/nav/cmd_vel`. `twist_mux` (`launch/cmd_mux.launch`) forwards the
manual ones to `/cmd_vel` whenever there are any, and navigation's otherwise.
The phone page's **Take over** calls `/inspection/pause` and shows its drive buttons;
**Resume inspection** calls `/inspection/start`. As a backstop the inspector also watches
`/teleop/cmd_vel`: any manual command, including the phone's STOP, pauses the inspection
and cancels move_base goals, including goals set from Foxglove. Resuming replans from
where the robot is now. Starting after a finished inspection starts a new one.

### Staying inside

Through the access opening, the lidar sees out to its full range, which looks like open
floor on the map. The robot must start just inside the opening, facing in (as the
simulation spawns it), because the map frame is its start pose. Anything more than
`~keep_out_behind_start` (0.8 m) behind the start is treated as outside.

## Topics and services

| Name | Type | |
|---|---|---|
| `/inspection/start`, `/inspection/pause` | `std_srvs/Trigger` | Start or resume / pause (the phone's Start inspection and Take over) |
| `/inspection/status` | `std_msgs/String` | JSON: `state` (standby, starting, planning, inspecting, checking, found, probing, recovering, returning, saving, done, paused, stopped), `auto` (running), `ready` (navigation, the floor plan and the robot's position are all there, so the inspection can set off at once), `text` (what the phone shows), `walls`/`floor` (fraction seen, 0-1), `spot`/`spots` |
| `/inspection/route` | `visualization_msgs/MarkerArray` | Spots still to visit (arrows: where to stand, which way to look) and the order (line), map frame |
| `/inspection/coverage` | `nav_msgs/OccupancyGrid` | What the camera has seen: 30 = floor, 90 = wall (Foxglove Color mode **Costmap**) |
| `/teleop/cmd_vel` | `geometry_msgs/Twist` | Manual driving in (always wins) |
| `/nav/cmd_vel` | `geometry_msgs/Twist` | move_base's commands in (and the inspector's while it backs away) |
| `/cmd_vel` | `geometry_msgs/Twist` | What the robot is told (twist_mux output) |
| `/move_base_simple/goal` | `geometry_msgs/PoseStamped` | Send the robot somewhere (Foxglove's **Publish → Pose** tool) without the inspection |

move_base also publishes its plan (`/move_base/GlobalPlanner/plan`) and costmaps
(`/move_base/global_costmap/costmap`, `/move_base/local_costmap/costmap`) for Foxglove.

## The code

Python has no header files, so the package is laid out the way C++ code splits into
classes: one class per file, grouped into two subpackages, each with an `__init__.py`
that lists its classes and says what each is for. The node script itself is a few lines.

```
scripts/inspector.py                the node: starts InspectorNode
src/spiderbot_navigation/
  planning/                         route planning; no ROS, numpy only (testable off the robot)
    params.py        Params           the planner's settings
    grid.py          Grid             the floor plan on the planning grid; what the camera sees from where
    spot.py          Spot             a place to stand and a direction to look
    plan.py          Plan             choosing spots (set cover) and ordering them (route)
    coverage.py      Coverage         what the camera has seen
  inspection/                       the node's parts (rospy)
    node.py          InspectorNode    builds the parts; start/pause services, manual override, status
    control.py       Control          start and pause, and what the inspection is doing
    inspection_run.py InspectionRun   one inspection: plan, walk, probe, return, save
    navigator.py     Navigator        walking to map poses with move_base
    recovery.py      Recovery         backing away when move_base gives up
    sign_watcher.py  SignWatcher      possible and confirmed pest signs
    sign_check.py    SignCheck        stopping to confirm a possible sign
    tube_prober.py   TubeProber       probing beside termite tubes
    coverage_tracker.py CoverageTracker the planning grid from /map; what the camera has seen
    localizer.py     Localizer        poses from TF
    route_display.py RouteDisplay     the route for Foxglove
    geometry.py      (functions)      yaw and quaternion helpers
```

Each part gets the parts it uses passed into its constructor (`InspectorNode` builds them
all), so nothing reaches into another class's insides. The inspection runs in its own
thread; the operator's pause reaches it through `Control`, which it checks at least every
0.1 s.

## Settings

`config/` holds move_base's settings. The robot footprint is 0.39 x 0.36 m (legs out),
speed is limited to the walker's 0.15 m/s and 0.5 rad/s, and lidar hits below 10 cm are
ignored because the scan plane clips the dirt when the body tilts on bumps. Inspector
parameters (private, e.g. `<param name="dwell" value="2.0"/>` inside the node in
`launch/navigation.launch`):

| Parameter | Default | |
|---|---|---|
| `~dwell` | 1.0 | Seconds to look at each spot |
| `~check_timeout` | 4.0 | Seconds to wait for a possible sign to be confirmed |
| `~probe_distance` | 0.42 | Robot centre to a termite tube when probing (m) |
| `~probe_dwell` | 3.0 | Seconds to hold the probe there |
| `~keep_out_behind_start` | 0.8 | Map x below minus this is outside (m) |
| `~home_x`, `~home_y`, `~home_yaw` | 0, 0, pi | Where to finish (map frame): the start, facing out |
| `~max_rounds` | 5 | Planning rounds before giving up on what's left |
| `~max_failures` | 4 | Unreachable spots in a row (after backing away) before stopping |
| `~escape_clearance` | 0.45 | Backing away stops once the nearest lidar hit is this far from the robot's centre (m) |
| `~escape_distance` | 0.35 | ... or once it has moved this far (m) |
| `~planner` | | Overrides for `coverage.Params`, e.g. `{min_gain: 30, wall_range: [0.7, 1.8]}` |

The planner's view model (`coverage.Params`): the camera counts as seeing a cell within
+-24 deg of straight ahead (the camera's field of view is 58 deg), with a clear line of
sight on the map. Spots are on a 0.3 m grid, 16 headings, at least 0.35 m from obstacles.
`min_gain` sets the trade-off between thoroughness and time. Lower it to cover more open
floor (more stops); raise it for a quicker pass.

## How well it works (simulation test)

Tested in a Melodic container limited to the VM's 4 CPUs and 3.6 GB, Gazebo at real-time
speed. One Auto press, from the spawn point, with nothing mapped beforehand:

- **12.8 minutes, 63 m walked**, two planning rounds, then back to the entrance and the
  report saved. The camera saw 98% of the walls and 96% of the floor.
- The report scored **10 of 10** detectable pest signs found, **no false alarms**, and all 3
  decoys ignored. The robot stopped 8 times for possible signs and probed beside 2 tubes.

Earlier runs took 14-15 minutes. Those runs found that the copper supply pipes, seen
along their length, and the edge of the mud-smear decoy, seen at an angle, could pass
for termite tubes. Neither had come up in manual driving. The detector now rules both
out (see `pest_detector`).

With the backing-away recovery and two rosbridge clients streaming (2026-11-24): **12.2
minutes**, three planning rounds, 93% of walls and 96% of floor seen when planning ended.
move_base gave up twice (both times while walking the probe up to a termite tube); each time
the robot backed away, retried and carried on. Detection found 10 of 10 but reported the
mud-smear decoy as a tube (see the plan's known issues). A run of the committed code from
before the recovery also finished, but move_base gave up on the final turn at the
entrance and the report was saved without it.

After the code was split into one class per file (2026-12-03), the planner gave identical
routes to the old one on the saved 2026-11-24 map, and a full run finished with **10 of
10** signs and **no false alarms**. The phone page drove that run in a headless browser:
Drive manually while standing by, Start inspection, Take over, driving by hand, STOP,
Resume, Space as STOP, Resume, and a page reload mid-run. move_base gave up twice and the
robot backed away both times. It took about 30 minutes, but the Mac was overloaded (load
average about 28 on 8 cores), so that time isn't comparable with the runs above.

## On the real robot

Nothing here is simulation-specific. It needs `/scan`, gmapping's `/map` and TF, the
detector, and a base that walks at `/cmd_vel`. If the JetHexa driver listens elsewhere,
remap `cmd_vel` on `twist_mux` (`cmd_mux.launch`) to it. Check the footprint and speed
limits against the real robot, and the 10 cm `min_obstacle_height` against how much the
real body tilts.
