# pest_detector

Finds pest signs in the robot's camera, places them on the SLAM map, rates their risk
using the measured soil moisture, and writes inspection reports. `crawlspace.launch` in
`spiderbot_gazebo` starts it by default (`detection:=false` turns it off). On its own:

```bash
roslaunch pest_detector detection.launch
```

It needs the colour and depth camera, TF to the `map` frame (so mapping must be running),
and `/moisture_map` for risk ratings.

## What it detects

| Sign | How it's recognised |
|---|---|
| Termite mud tube | Thin, vertical, mud-brown line darker than the wall or pier around it, built up from the soil on an upright surface: its bottom end within 0.2 m of the ground, its top and bottom the same distance away, its middle 0.08-0.65 m up |
| Rodent droppings | Cluster of 4+ small near-black specks, each clearly darker than the dirt around it |
| Rodent burrow | Near-black ellipse on the ground, 2-7 times wider than tall |

The camera is tilted down for the ground, so **damaged wood on the joists overhead isn't in
view** and isn't detected; the report lists it as "not detectable".

The rules are deliberately simple and tuned on the simulated crawlspace
(`RuleBasedDetector`, in `src/pest_detector/vision/rule_based_detector.py`). They tell the decoys apart by shape and colour:
- a mud smear is a blob, not a thin line;
- pebbles are pale, not dark;
- an old water stain is on the joists, out of view.

The tube's 3D checks (`TubeCheck`, in `vision/tube_check.py`) rule out the copper supply lines and other
overhead pipes. Seen along their length, they look like thin brown vertical lines, but
they're high up and recede from the camera. Heights are measured level, so the body tilting
on bumps doesn't skew them. A tube must also measure at least 7 mm across (real tubes are
pencil-width or more), because the edge of the mud smear seen at an angle makes a line only
a few millimetres wide. And tubes are only judged when seen within 60 degrees of face-on,
since at a grazing angle any mark on a wall looks thin.

On real crawlspace images, a trained model would replace them. Anything that implements
the `Detector` interface (`vision/detector.py`: `detect(bgr_image) -> [Detection(label,
score, box, point)]`) plugs in unchanged; `PestDetectorNode` is the only place that picks
the detector.

## Pipeline

1. **`pest_detector_node.py`** runs the detector about 3 times a second and locates each
   sign in 3D from the depth image. The depth camera can't measure closer than 0.6 m, so
   for nearer signs on the ground it uses where the pixel's ray meets the ground. Signs at
   the wrong height are dropped.
2. **`sign_mapper.py`** places detections on the map and merges repeat sightings of the same
   sign. It **confirms** a sign once it's been seen 3 times, which filters out one-off false
   detections, then rates it:

| Sign | Risk |
|---|---|
| Termite mud tube | **HIGH** if the soil within 0.6 m is damp (moisture 45+), otherwise MEDIUM. Termites need moisture. |
| Rodent burrow | **HIGH**: an active entry point |
| Rodent droppings | MEDIUM |

Soil moisture comes from the probe, so it's only known where the robot has walked. Walk the
probe up to a sign to rate it properly; until then the report says "not measured".

## Topics and services

| Name | Type | |
|---|---|---|
| `/pest_detection/image/compressed` | `sensor_msgs/CompressedImage` | Camera view with detections drawn on it (Foxglove Image panel or the phone page) |
| `/pest_detection/detections` | `vision_msgs/Detection2DArray` | Per-frame detections. `results[0].id` = 1 termite_mud_tube, 2 rodent_droppings, 3 rodent_burrow; `.pose` = 3D position in the camera frame |
| `/pest_detection/signs` | `visualization_msgs/MarkerArray` | Confirmed signs on the map: a disc (red HIGH, orange MEDIUM) and a label each |
| `/pest_detection/findings` | `std_msgs/String` | Confirmed signs as JSON, once a second: type, risk, x, y, z (map frame), moisture, sightings, first seen. The inspector and the phone page read this |
| `/pest_detection/save_report` | `std_srvs/Trigger` | Save the maps and the report (also the phone page's **Save report** button) |

## The report

`rosservice call /pest_detection/save_report` (or **Save report** on the phone) saves a folder
`~/spiderbot_maps/<date>_<time>/` with the floor plan, moisture map, `signs.json` and
`report.md`:

- every confirmed sign, with its risk, position, nearby soil moisture and number of sightings;
- a soil moisture summary;
- in simulation, a **score against the world's answer key**: signs found and missed, false
  alarms, decoys ignored, and how close the robot got to each sign.

In the simulation test (a 12-stop inspection drive), it found all 10 detectable signs, with
no false alarms and all 3 decoys ignored. In a full autonomous inspection
(`spiderbot_navigation`), which looks at everything from many more angles, the result was
the same: 10 of 10, no false alarms, all decoys ignored. Two later autonomous runs
(2026-11-24) were less clean: each had one false alarm (a dark patch of floor taken for a
burrow; the mud-smear decoy taken for a tube), and one missed a droppings cluster.

## The code

Laid out like `spiderbot_navigation`: one class per file, grouped into subpackages whose
`__init__.py` lists the classes and says what each is for. The node scripts are a few
lines each. `vision/` and `signs/` have no ROS in them, so they can be tested off the
robot and carry over to ROS 2 unchanged; only `nodes/` is ROS-specific.

```
scripts/pest_detector_node.py     the pest_detector node: starts PestDetectorNode
scripts/sign_mapper.py            the sign_mapper node: starts SignMapperNode
src/pest_detector/
  labels.py          LABELS, NAMES     the kinds of pest sign (class ids on the topic)
  geometry.py        (functions)       rotation matrices and transforms from TF
  vision/                              finding signs in a frame; no ROS (OpenCV, numpy)
    detector.py      Detector, Detection   the detector interface
    rule_based_detector.py RuleBasedDetector colour and shape rules
    depth_camera.py  DepthCamera       pixel rays and depth readings
    viewpoint.py     Viewpoint         where the camera was, relative to the ground and level
    sign_locator.py  SignLocator       a detection's 3D position; drops signs in the wrong place
    tube_check.py    TubeCheck         is a tube-like line really a termite tube?
    annotate.py      (functions)       drawing detections on the camera image
  signs/                               confirmed signs, risk and the report; no ROS (numpy)
    sign.py          Sign              one sign: kind, position on the map, sightings
    sign_list.py     SignList          merging sightings into signs; confirming them
    moisture_map.py  MoistureMap       the soil moisture measured so far
    risk.py          (functions)       risk ratings
    report.py        Report            report.md and signs.json
    scorer.py        Scorer            simulation only: scoring against the answer key
  nodes/                               the ROS nodes (rospy)
    pest_detector_node.py PestDetectorNode camera in, located detections out
    sign_mapper_node.py   SignMapperNode   detections in, rated signs out; saves the report
    sign_markers.py  SignMarkers       the signs as markers for Foxglove
    answer_key.py    AnswerKey         simulation only: answer key, true path, scoring
```

Each node builds its parts and passes them the parts they use in their constructors (for
example `SignLocator(camera, TubeCheck(camera, min_width))`), so nothing reaches into
another class's insides.
