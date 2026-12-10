# Spiderbot Pest Detection: Proof-of-Concept Plan

*Updated 2026-12-09. This replaces the original plan of 2026-09-26, whose phases 0-3 are
done (section 3). What to do next, in order: [section 9](#9-next-steps). How to run
everything: [COMMANDS.md](COMMANDS.md).*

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

The robot we've ordered is the newer **ROS 2 version** of the JetHexa (section 8).
**Decision: finish the whole PoC on ROS 1 with the older specs (2026-11-16), then migrate
the stack to ROS 2 (section 9).** The ROS 1 pieces we use correspond one-for-one to the
ones in the vendor's ROS 2 stack, so the migration is a translation, not a redesign.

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
| `spiderbot_teleop` | Phone page: live camera, **Start inspection** as the main control with **Take over** for manual driving, inspection progress, sign announcements, Save report | All page controls checked in a browser against the simulation |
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
easier to port: `spiderbot_navigation.planning` (route planning), and
`pest_detector.vision` and `pest_detector.signs` (detection, confirming signs, risk
ratings and the report). The ROS nodes around them are thin. The inspector, the phone page
(2026-12-03) and the detector (2026-12-09) keep one class per file; each package's README
lists them.

## 5. Remaining PoC work

### Phase 5: Auto first, and reliable
- **Stand by until started.** Done 2026-12-01: after launch the robot stands still and
  scans (mapping, detection and the moisture probe run) until it's started from the phone
  or the same page on a computer. The phone says what it's waiting for, then "Standing by,
  scanning".
- **Phone.** Done 2026-12-03: **Start inspection** is the main control (**Resume
  inspection** after a pause, **Start new inspection** after one finishes). While it
  inspects, the drive buttons are hidden and the main control is **Take over**, which
  pauses it and brings them up. STOP is always visible.
- **Fix "navigation keeps failing".** Started 2026-11-24: when move_base gives up, the
  robot backs away from the nearest obstacle, clears the costmaps, retries once, and skips
  the spot if that fails too. Still to do: if it's still stuck, tell the phone and wait for
  help rather than stopping.
- **Keep going without the phone.** The inspection carries on and saves if the connection
  drops (Wi-Fi under a house will be patchy).
- **Verify on the VM.** One full run so far (2026-11-24); the "done when" test below is
  on the VM.

*Done when:* three full simulated inspections in a row finish from one button press, with
no help.

### Phase 6: Buildings
- **Choose a building.** On the phone, the operator chooses a building or creates a new one
  before starting.
- **Store records per building,** locally on the robot:
  - the reference map (floor plan and moisture map);
  - the entrance pose;
  - every inspection (report, signs, maps, photos).

  Plain files and JSON, laid out so that a database or AWS upload can be added later
  without changing them.
- **A photo at every spot.** When the robot reaches each spot on its route, it saves a
  still photo tagged with its position and heading on the map. It also saves a photo of
  each confirmed pest sign. The robot saves no images yet. These photos are:
  - what the customer sees, pinned to the floor plan;
  - what reports use;
  - what repeat visits compare side by side, since the robot stands at the same spots
    each time.
- **Record the camera during each inspection.** Keep a recording (a rosbag) of the
  compressed camera stream and the robot's pose on the robot, as a flight recorder. At
  the simulated camera's settings that's about 200 MB per inspection, so it isn't uploaded
  by default. Only these are uploaded:
  - clips around findings;
  - stretches a technician asks to see;
  - footage for training the detection model.
- **IDs for billing later.** Every record carries an account ID and a robot ID, and each
  inspection gets a unique ID and a finish time. Subscriptions and credits will be counted
  from these; billing itself isn't part of the PoC.
- **First visit.** Today's autonomous inspection, then save the result as the building's
  reference.

*Done when:* a first-visit inspection leaves a complete building record, including a photo
from every spot.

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

### Phase 9: Detection improvements
- **Consistent detection across runs.** The 2026-11-24 autonomous runs each had a false
  alarm (a dark floor patch taken for a burrow; the mud smear taken for a tube), and one
  missed a droppings cluster (section 3). This must be fixed before Phase 8, which
  compares inspections: a false alarm would show up as a "new" sign.
- **Rate tubes from the nearest moisture reading.** Use the reading closest to the tube
  instead of the 0.6 m average, which fixes the understated risk ratings.
- **Stretch goal (optional), from the original plan:** a trained detection model, behind
  the same `detect()` interface.

*Done when:* three full autonomous runs each find all 10 detectable signs, with no false
alarms.

## 6. Decisions

**Decided:**

| Decision | Why |
|---|---|
| ROS 1 Melodic and the older specs for the whole PoC (2026-11-16) | Get the full flow working in simulation first. Hardware details will only be known once the robot arrives. |
| Migrate the stack to ROS 2 once the PoC is complete (2026-11-24) | The robot we've ordered is the ROS 2 (Humble) version of the JetHexa. |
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

## 8. The ROS 2 JetHexa: notes for the migration

The robot we've ordered runs ROS 2, so after the PoC the stack moves to ROS 2
(section 9). These are notes from Hiwonder's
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

## 9. Next steps

In this order: complete the proof of concept on ROS 1 first, then migrate the stack to
ROS 2.

### Complete the proof of concept (ROS 1, simulation)

1. **Finish Phase 5: Auto first, and reliable.**
   - [x] Stand still and scan after launch until the phone starts the inspection
     (2026-12-01). Check it on the VM.
   - [x] Find out why gmapping fell behind in the 2026-11-24 VM run (2026-12-09). Our
     settings: every map redraw goes through every scan gmapping has used, blocking new
     scans, and it used a scan every 10 cm / 6 deg / 2 s even when still and redrew every
     2 s. In Docker, redraws reached 2 s by the end of an inspection (a full core, up to 60
     deg skipped between scans). Now 20 cm / 11 deg / never when still / every 5 s: redraws
     under 1.2 s, at most 36% of a core, idle when parked. Check it on the VM (Foxglove
     closed, `top -d 5` in a spare session).
   - [ ] When the robot is still stuck after its recovery attempt, tell the phone and wait
     for help instead of stopping the inspection.
   - [ ] Keep inspecting, and save the report, if the phone disconnects. Nothing on the
     robot depends on the phone once Auto is on, so this may already work: test it by
     closing the page mid-run.
   - [x] Make **Start inspection** the phone's main control, with manual driving behind
     **Take over** and STOP always visible (2026-12-03).
   - [ ] Three full inspections in a row on the VM from one button press, with no help.
2. **Tidy the code: one class per file,** so it stays easy to work on through Phases 6-8.
   - [x] `spiderbot_navigation` (the inspector and the route planner) and the phone page
     (2026-12-03).
   - [x] `pest_detector`: the detector and the sign mapper (2026-12-09).
   - [ ] `spiderbot_gazebo`: `generate_crawlspace.py` (570), `sim_walker.py` (306) and
     `world_markers.py` (169).
3. **Make detection consistent (Phase 9).** Do this before building on top of it: Phase 8
   compares inspections, so a false alarm would show up as a "new" sign.
   - [ ] Three full autonomous runs, each with all 10 signs found and no false alarms.
   - [ ] Rate termite tubes from the nearest moisture reading.
4. **Phase 6: Buildings.**
   - [ ] Choose or create a building on the phone before starting.
   - [ ] Store each building's reference map, entrance pose and inspections locally.
   - [ ] Save a photo at every spot and of every confirmed sign, tagged with position and
     heading.
   - [ ] Record the camera stream and the robot's pose during each inspection, kept on the
     robot.
   - [ ] Put an account ID and robot ID in every record, and give each inspection a unique
     ID and a finish time.
   - [ ] A first visit saves its result as the building's reference.
5. **Phase 7: Repeat inspections.**
   - [ ] Load the stored map, and locate the robot with AMCL from the stored entrance.
   - [ ] Plan the coverage route on the full known map before setting off.
   - [ ] An unchanged crawlspace gives the same signs, starting from a slightly different
     spot.
6. **Phase 8: Flag changes.**
   - [ ] Compare with the previous inspection: new and vanished signs, risk changes,
     wetter areas, layout changes.
   - [ ] Show what's new on the phone and in the report.
   - [ ] Build a changed version of the simulated crawlspace, and check that every planted
     change is flagged and nothing else is.
7. **Final PoC check.**
   - [ ] Run the whole flow on the VM: a first visit to a new building, then change the
     crawlspace, then a repeat visit that flags every change.
   - [ ] Record measured results against success criteria 6-11 (section 2), and update
     sections 2 and 3.
   - [ ] Tag the finished ROS 1 version in git (for example `poc-ros1`). Its results become
     the target the ROS 2 version must match.

The trained detection model (Phase 9's stretch goal) is optional for the PoC.

### Then: migrate the stack to ROS 2

The robot we've ordered is the new ROS 2 version of the JetHexa: Ubuntu 22.04 and ROS 2
Humble (section 8). Once the PoC is complete, the whole stack moves from ROS 1 Melodic to
ROS 2. The design carries over; the ROS plumbing is rewritten.

1. **Set up a ROS 2 development environment.** An Ubuntu 22.04 arm64 VM (or Docker) on
   the Mac with ROS 2 Humble, with more memory than today's VM, because Gazebo, Nav2 and
   slam_toolbox together need more.
2. **Get to know the real robot** when it arrives. Answer the "to find out" list in
   section 8: drive and sensor topics, Gazebo version, walking speed, the startup service,
   Wi-Fi range.
3. **Simulation.** Build Hiwonder's simulation packages in the new VM, and move our
   crawlspace world and its answer key into it. Match the simulated sensors to the RPLIDAR
   C1 and the Aurora930 Pro.
4. **Port our packages,** next to the vendor's rather than editing them (section 7):
   - mapping and navigation: switch to their slam_toolbox, AMCL and Nav2 setup, tuned for
     crawlspaces;
   - the detector and sign mapper;
   - moisture mapping;
   - the coverage planner (unchanged) and the inspector (reworked for Nav2);
   - the phone page.
5. **Match the ROS 1 results.** Run the same tests in the ROS 2 simulation, scored against
   the same answer key, until they match the tagged ROS 1 version.
6. **Move to the real robot:**
   - choose, mount and connect a moisture sensor;
   - test in a real crawlspace;
   - train a detection model on real images;
   - database or cloud storage, and the report format for customers.
