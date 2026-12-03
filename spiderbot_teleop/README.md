# spiderbot_teleop

Run the Spiderbot from a phone (or any browser): a web page with the robot's live camera
and **Start inspection** as its main control, which runs the autonomous inspection
(`spiderbot_navigation`). **Take over** pauses it and brings up the drive buttons, so
manual driving is there when it's needed. Manual driving publishes
`geometry_msgs/Twist` on `/teleop/cmd_vel`, which `twist_mux` passes to `/cmd_vel` ahead of
navigation's commands, so it drives the simulated robot now and the real one later.

```bash
roslaunch spiderbot_teleop web_teleop.launch     # rosbridges (ports 9090, 9091) + the page (port 8080)
```

Then open `http://<vm-ip>:8080/` on the phone. This launch also starts rosbridge, so
Foxglove connects to the same `ws://<vm-ip>:9090` as before; don't run rosbridge
separately as well.

It starts two rosbridges: 9090 for Foxglove and 9091 for the phone page. Melodic's rosbridge
(0.11) serves each topic one way only, set by whichever client subscribes first. Foxglove
asks for raw messages and the page for JSON, so on a shared bridge whichever came second got
nothing on a topic both use (the camera, say). Foxglove's bridge also hides `/clock`: rosbridge
listens to `/clock` itself for sim time, so Foxglove's raw subscription to it could never work
and logged `'Clock' object has no attribute '_buff'` 100 times a second.

## Controls

| Control | Does |
|---|---|
| **Start inspection** | The main control: the robot inspects the crawlspace by itself (`/inspection/start`). Says "ready" underneath once the robot could set off straight away. It's **Resume inspection** after a pause and **Start new inspection** after one has finished |
| **Take over** | Replaces Start inspection while the robot is inspecting: pauses it (`/inspection/pause`) and shows the drive buttons. **Resume inspection** carries on from where the robot is |
| Drive manually | Shows the drive buttons without starting anything (when it isn't inspecting) |
| ▲ / ▼ | Walk forward / back (hold) |
| ⟲ / ⟳ | Turn left / right on the spot (hold) |
| ◀ side / side ▶ | Sidestep left / right (hold) |
| Speed | Slow (0.06 m/s, 0.3 rad/s) or fast (0.15 m/s, 0.6 rad/s) |
| Save report | Save the inspection report and maps on the VM (`/pest_detection/save_report`; just the maps via `/save_maps` if detection isn't running) |
| Tap the picture | Switch between the detection view (signs boxed) and the plain camera |
| STOP | Always there, always works: stops the robot. During an inspection it also pauses it and brings up the drive buttons |

The drive buttons are hidden while the robot inspects, so the camera gets the room. The
page follows the inspection: it shows **Start new inspection** when one finishes, and the
drive buttons when it gives up and needs help or something else pauses it (a Foxglove
Teleop panel, `rosservice`).

The robot only starts inspecting when you tap Start inspection. Until then it stands still
and scans, and the header says **"Standing by: waiting for ..."** (navigation, the floor
plan, its position) and then **"Standing by, scanning"**.

The header shows the connection, the live moisture probe reading, the number of confirmed
pest signs (and how many are high risk), the inspection's progress (standing by, or what
it's doing, and how much of the walls and floor the camera has seen), and notices: each newly confirmed
sign is announced, and save confirmations. The readout on the right shows what the robot
is being told to do, whether you or the inspection is driving.

Buttons can be combined (forward + turn walks an arc). On a computer the keyboard works
too: arrows or WASD to drive, Q/E to sidestep, F for speed, Space to stop. A drive key
brings up the drive buttons when the robot isn't inspecting; while it is, tap Take over
first.

The page sends commands 10 times a second while a button is held, and stop commands when
it's released. The robot also stops by itself if commands stop arriving for 0.4 s, for
example if the phone locks or the Wi-Fi drops. Locking the phone or switching apps during
an inspection doesn't pause it: the page only sends stop commands then if you were holding
a drive button.

## How it works

The page uses no libraries, so it works on a network without internet. It talks to
rosbridge directly using rosbridge's JSON protocol over a WebSocket. `scripts/web_server.py`
only serves the files (and tells the browser to check for newer copies each time, so a
`git pull` never leaves the phone mixing old and new files).

`www/` holds the markup (`index.html`), the styles (`style.css`) and the code in `js/`,
one class per file:

| File | |
|---|---|
| `js/app.js` | Starts everything and wires it up; the rest of the header (connection, moisture, signs), Save, STOP and the keyboard |
| `js/rosbridge.js` | `Rosbridge`: the WebSocket link to ROS (subscribe, publish, call services, reconnect) |
| `js/inspection.js` | `InspectionPanel`: Start inspection / Take over / Resume, following `/inspection/status` |
| `js/driver.js` | `Driver`: the drive buttons and keys, publishing on `/teleop/cmd_vel`, the speed and the readout |
| `js/camera.js` | `CameraView`: the camera picture and its two views |
| `js/notices.js` | `notify()`: short messages in the header |

The camera view is `/camera/rgb/image_raw/compressed`, cut to about 6 frames per second
to save phone data. Rosbridge is assumed to be on the same host as the page, port 9091;
add `?bridge=ws://host:port` to the page URL to point it elsewhere.
