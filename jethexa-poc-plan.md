# Spiderbot Pest Detection: Proof-of-Concept Plan

*Updated 2026-11-16. This replaces the original plan of 2026-09-26, whose phases 0-3 are
done (section 3). How to run everything: [COMMANDS.md](COMMANDS.md).*

## 1. Context

**What we're building.** A small walking robot that inspects the crawlspace under a house.
It looks for termite mud tubes, rodent droppings and burrows, and measures soil moisture.

**How it will be used (product vision):**
1. The operator puts the robot at the crawlspace access opening, picks the building on
   their phone and presses **Start inspection**. From then on the robot works by itself.
2. **First visit to a building:** it maps the crawlspace and inspects it in the same pass,
   then stores the map and the results.
3. **Later visits:** it uses the stored map, walks the same route, and **flags anything new**
   since the last inspection.
4. Manual driving is only a fallback, for when the automation gets stuck.
5. Later, results go to a database or cloud service (AWS or similar).

**Hardware.** The robot is a Hiwonder JetHexa hexapod. The PoC simulates the original
JetHexa Ultimate kit:
- YDLIDAR G4 lidar;
- Astra-class depth camera;
- Jetson Nano computer;
- ROS 1 Melodic on Ubuntu 18.04.

The robot we'll actually buy is the newer ROS 2 version (section 8). **Decision
(2026-11-16): finish the whole PoC on ROS 1 with the older specs, then port.** The ROS 1
pieces we use correspond one-for-one to the ones in the vendor's ROS 2 stack, so the
port is a translation, not a redesign.

**Development setup.**
- Code is edited on a Mac and pushed to GitHub.
- A headless Ubuntu 18.04 VM (UTM, arm64, 4 CPUs, 3.8 GB) pulls it and runs the
  simulation over SSH.
- Visualisation is Foxglove on the Mac, through rosbridge. The robot is driven from a web
  page on a phone.

The whole PoC runs in simulation.

## 2. Success criteria

### Original criteria (September 2026): all met

| # | Criterion | How it's met |
|---|---|---|
| 1 | Gazebo 9 world with the robot and pest objects | Crawlspace world, 8 x 6 m. It has 10 detectable pest signs, 3 decoys and an answer key. |
| 2 | A detector node publishing detections | `pest_detector` on `/pest_detection/detections` (`vision_msgs`). Its rules sit behind a swappable `detect()` interface. |
| 3 | A visible robot reaction to a detection | In Auto, the robot stops to confirm a sign and walks its moisture probe up to termite tubes. The phone announces each sign. |
| 4 | Everything visible live in Foxglove | Over rosbridge: camera, detections, floor plan, moisture map, signs, the inspection route and what the camera has seen. |
| 5 | Reproducible from a clean VM | [COMMANDS.md](COMMANDS.md) |

### Added criteria (November 2026): the product flow, in simulation

| # | Criterion |
|---|---|
| 6 | **One button.** **Start inspection** runs a full inspection with no driving. Manual driving is only needed to recover. |
| 7 | **First visit.** The robot maps and inspects in one pass, then stores the building's map, entrance and inspection record. |
| 8 | **Repeat visit.** It loads the building's map, works out where it is starting from the entrance, and inspects. |
| 9 | **Flags changes** since the previous inspection: new and vanished signs, wetter areas, and layout changes such as new obstacles. These are shown on the phone and in the report. |
| 10 | **Runs unattended.** It recovers from navigation trouble, finishes and saves even if the phone disconnects, and asks for help only when it's truly stuck. |
| 11 | **Measured.** Every run is scored against the simulation's answer key and is reproducible on the VM. |

## 3. Where we are

| Package | What it does | Tested result (simulation) |
|---|---|---|
| `spiderbot_description` | Stand-in 18-joint robot model with lidar and depth camera. Dimensions are estimates. | |
| `spiderbot_gazebo` | The crawlspace world, simulated walking, sensors, a simulated moisture probe, odometry with realistic drift, and the answer key | |
| `spiderbot_teleop` | Phone page: live camera, Manual / Auto switch, inspection progress, sign announcements, Save report | All page controls checked in a browser |
| `spiderbot_mapping` | gmapping floor plan, moisture map, saving maps | SLAM ended 0.06 m from the true position (odometry alone: 0.36 m). 98% of mapped wall cells within 5 cm of a real wall. Moisture within 1.8 points. |
| `pest_detector` | Finds tubes, droppings and burrows. Confirms a sign after 3 sightings, rates its risk using moisture, and writes a report scored against the answer key. | 10 of 10 detectable signs found, no false alarms, all 3 decoys ignored |
| `spiderbot_navigation` | Autonomous inspection: plans where the camera must look, drives there with move_base, stops for signs, probes tubes, returns and saves the report. Manual driving always overrides it. | One button press, nothing mapped beforehand: 12.8 min, 63 m walked, 98% of walls and 96% of floor seen, 10 of 10 signs |

**Known issues:**
- **move_base sometimes gives up** when the robot is very close to something, or remembers
  an obstacle the lidar only glimpsed ("Failed to get a plan", "Rotation cmd in
  collision"). Since 2026-11-24 the inspector backs away, clears the costmaps and tries
  again; in a full Docker run that happened twice and the inspection carried on both times.
  "Navigation keeps failing" now needs four unreachable spots in a row.
- **Some tube risk ratings are understated.** A tube can be rated MEDIUM where the answer
  key says HIGH, because the rating averages soil moisture over 0.6 m and that takes in
  drier soil.
- **One full run on the VM so far** (2026-11-24). It got stuck beside a pier, which led to the
  recovery above, and Gazebo ran at about 0.7-0.8 of real time with Foxglove connected.
- **Detection isn't consistent between runs.** The two full Docker runs on 2026-11-24 each
  had one false alarm (a dark patch of floor taken for a burrow; the mud-smear decoy taken
  for a tube), and one missed a droppings cluster. The run on 2026-11-14 had none. Autonomous
  runs see things from more angles than the rules were tuned on.
- **The detection rules only fit the simulation.** They're tuned to the simulated props;
  real images will need a trained model.
- **Damaged wood on the joists is never seen.** It's outside the camera's view by design.

## 4. Architecture (current)

```
Gazebo 9 crawlspace (headless, under Xvfb)
 ├─ /scan (lidar) ──────────▶ gmapping ── /map ──▶ move_base, inspector, pest_detector
 ├─ camera colour + depth ──▶ pest_detector ── detections ──▶ sign_mapper ── signs, findings ──▶ inspector, phone, report
 ├─ /moisture (sim probe) ──▶ moisture_mapper ── /moisture_map ──▶ sign_mapper (risk ratings)
 └─ /odom, TF ◀── sim_walker ◀── /cmd_vel ◀── twist_mux ◀── /teleop/cmd_vel  (phone, always wins)
                                                         ◀── /nav/cmd_vel    (move_base ◀── inspector)

Foxglove ◀──▶ rosbridge (port 9090); phone page ◀──▶ its own rosbridge (9091), page served on port 8080
```

The behaviour lives in plain Python modules with no ROS dependency, which makes it
easier to port: `coverage.py` (route planning) and `rules.py` (detection). The ROS nodes
around them are thin.

## 5. Remaining PoC work

### Phase 5: Auto first, and reliable
- **Phone.** **Start inspection** becomes the main control. Manual driving moves behind a
  "Take over" control, and STOP stays visible at all times.
- **Fix "navigation keeps failing".** Started 2026-11-24: when move_base gives up, the
  robot backs away from the nearest obstacle, clears the costmaps, retries once, and skips
  the spot if that fails too. Still to do: if it's still stuck, tell the phone and wait for
  help rather than stopping.
- **Keep going without the phone.** The inspection carries on and saves if the connection
  drops (Wi-Fi under a house will be patchy).
- **Verify on the VM.** Commit, push and run the autonomous inspection there.

*Done when:* three full simulated inspections in a row finish from one button press, with
no help.

### Phase 6: Buildings
- **Choose a building.** On the phone, the operator chooses a building or creates a new one
  before starting.
- **Store records per building,** locally on the robot:
  - the reference map (floor plan and moisture map);
  - the entrance pose;
  - every inspection (report, signs, maps).

  Plain files and JSON, laid out so that a database or AWS upload can be added later
  without changing them.
- **First visit.** Today's autonomous inspection, then save the result as the building's
  reference.

*Done when:* a first-visit inspection leaves a complete building record.

### Phase 7: Repeat inspections
- **Load the map.** Load the building's stored map (map_server) instead of mapping from
  scratch.
- **Find its position.** Locate the robot with AMCL, starting from the stored entrance pose.
  Allow for the robot being put down slightly differently from last time.
- **Plan up front.** Plan the camera coverage route on the full known map before setting
  off.

*Done when:* a repeat inspection of an unchanged crawlspace finds the same signs with no
help, after starting from a slightly different spot.

### Phase 8: Flag changes
- **Compare with the previous inspection:**
  - new signs;
  - signs that have gone;
  - changed risk ratings;
  - areas wetter than before;
  - layout changes (obstacles that weren't there before, or are now missing).
- **Show what's new.** The report and the phone show "new since last inspection".
- **Test with a changed crawlspace.** Make a second version of the simulated crawlspace
  with planted changes: an extra tube, a new burrow, a wetter patch, moved clutter. The
  world generator script makes this straightforward. Its answer key lists the expected
  changes.

*Done when:* every planted change is flagged, and nothing unchanged is.

### Phase 9 (optional): Detection improvements
- **Rate tubes from the nearest moisture reading.** Use the reading closest to the tube
  instead of the 0.6 m average, which fixes the understated risk ratings.
- **Stretch goal from the original plan:** a trained detection model, behind the same
  `detect()` interface.

## 6. Decisions

**Decided:**

| Decision | Why |
|---|---|
| ROS 1 Melodic and the older specs for the whole PoC (2026-11-16) | Get the full flow working in simulation first. Hardware details will only be known once the robot arrives. |
| Our own stand-in robot model and simulation | No vendor packages or hardware were available. They'll be replaced by the vendor's after the PoC. |
| rosbridge for Foxglove and the phone page | foxglove_bridge isn't available for Melodic. The phone page also talks to rosbridge directly. |
| Foxglove, not RViz | The VM is headless. Foxglove runs on the Mac. |
| move_base plus our own coverage planner | No standard planner covers "the camera must see every wall from the right distance". |
| A web page, not a phone app | Nothing to install, and it works on any phone. |

**PoC defaults for open product questions.** These will be revisited when the robot arrives.

| Question | PoC default |
|---|---|
| How does the robot know which building it's in? | The operator picks or creates it on the phone |
| What counts as "new"? | Pest signs, soil moisture and layout changes |
| Should the stored map update each visit? | No. The reference map stays fixed and every visit's map is stored alongside it. The reference is replaced only when the operator approves. |
| Where are results stored? | Local files on the robot now; database or AWS after the PoC |

## 7. Constraints

- **Platform.** ROS 1 Melodic, Python 2.7, catkin and Gazebo 9 on Ubuntu 18.04. Melodic is
  end-of-life, so use `rosdep update --include-eol-distros`.
- **Headless VM.** Anything that needs a display runs under Xvfb. Foxglove can't read ROS
  parameters over rosbridge, so anything it needs is published as a topic.
- **Fit the VM's resources.** Test with the VM's limits: 4 CPUs and about 3.6 GB in Docker.
- **Keep it portable to ROS 2:**
  - standard message types;
  - behaviour in plain Python modules, separate from the ROS wrappers;
  - the topic names a real robot uses (`/cmd_vel`, `/scan`, `/odom`).
- **Build alongside the vendor's packages.** Once we use them, add our own packages next
  to them and never edit theirs in place, so vendor updates don't clobber our changes.

## 8. After the PoC: moving to the ROS 2 JetHexa

These are notes from Hiwonder's
[JetHexa wiki](https://wiki.hiwonder.com/projects/JetHexa/en/latest/docs/1.%20JetHexa%20User%20Manual.html)
(read 2026-11-16, chapters 1, 2, 5 and 10). Check them against the real robot.

**The robot:**
- Ubuntu 22.04 with ROS 2 Humble. Humble's support ends in May 2027, so check Hiwonder's
  plans for Jazzy.
- A Jetson Orin Nano (Super) or Orin NX, plus an STM32 board that runs the servos and gaits.
- The Ultimate kit has an RPLIDAR C1 lidar, an Aurora930 Pro depth camera (said to work
  from 0.3 m, which is closer than the Astra's 0.6 m), an IMU and a wireless controller.
- **There's no moisture sensor.** We have to choose one, mount it and connect it to ROS.

**Their software:**
- Mapping with slam_toolbox; maps saved with `map_saver`.
- AMCL to locate the robot on a saved map.
- Nav2 for navigation (DWA or TEB), including waypoint following.
- Frames: `map`, `odom`, `base_footprint`, `base_link`, `laser_link`.

**How our pieces carry over:**

| Ours (ROS 1) | Theirs (ROS 2) |
|---|---|
| gmapping | slam_toolbox |
| map_server + AMCL | Nav2's map server + AMCL |
| move_base | Nav2 |
| Coverage planner | Unchanged |
| Inspector, detector, moisture mapping, phone page | Reworked for rclpy and Nav2; the logic is unchanged |
| Our robot model and simulated robot | Replaced by theirs |
| Crawlspace world | Moves into their Gazebo setup |

**Driving.** Their Python gait controller sets the gait (ripple or tripod), stride (up to
65 mm), body height, direction and turn rate. The velocity topic that Nav2 drives isn't
documented. Walking speed isn't stated either: the app's modes use up to 0.1 m/s, where our
simulation assumes 0.15 m/s.

**Their simulation:**
- **It won't run on the Mac.** It comes as an x86 VMware image, which won't run on the
  Apple Silicon Mac. The `simulations` source package could be built in an arm64 Ubuntu
  22.04 VM instead.
- **The model may not be the JetHexa.** It's named `rospider` and includes an arm, so it
  may come from a related product.
- **It's only a model viewer with keyboard driving.** Our crawlspace world stays the test
  setup.

**To find out once the robot arrives:**
- the drive topic and message type;
- the odometry, lidar and camera topics;
- their Gazebo version;
- whether their app's startup service has to be stopped to run our stack;
- the real walking speed;
- the Wi-Fi range under a house.

**Other work after the PoC:**
- tests in a real crawlspace;
- moisture sensor hardware;
- a detection model trained on real images;
- database or cloud storage;
- the report format for customers.
