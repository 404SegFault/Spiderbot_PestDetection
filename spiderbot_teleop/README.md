# spiderbot_teleop

Drive the Spiderbot from a phone (or any browser): a web page with the robot's live
camera and a **Manual | Auto** switch. In Manual you drive; in Auto the robot runs the
autonomous inspection (`spiderbot_navigation`) by itself. Manual driving publishes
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
| Manual \| Auto | **Manual**: you drive with the buttons below. **Auto**: start or resume the autonomous inspection (`/inspection/start`); the drive buttons are greyed out. Switching back to Manual pauses it (`/inspection/pause`) |
| ▲ / ▼ | Walk forward / back (hold) |
| ⟲ / ⟳ | Turn left / right on the spot (hold) |
| ◀ side / side ▶ | Sidestep left / right (hold) |
| Speed | Slow (0.06 m/s, 0.3 rad/s) or fast (0.15 m/s, 0.6 rad/s) |
| Save report | Save the inspection report and maps on the VM (`/pest_detection/save_report`; just the maps via `/save_maps` if detection isn't running) |
| Tap the picture | Switch between the detection view (signs boxed) and the plain camera |
| STOP | Stop immediately. Always works; in Auto it pauses the inspection and switches to Manual |

The switch follows the inspection: it goes back to Manual by itself when the inspection
finishes or stops on an error, or if something else drives the robot (a Foxglove Teleop
panel pauses it too). Switching to Auto again carries on from where it left off.

The robot only starts inspecting when you switch to Auto. Until then it stands still and
scans, and the header says **"Standing by: waiting for ..."** (navigation, the floor plan,
its position) and then **"Standing by, scanning"**, with Auto outlined in green once it
can set off straight away.

The header shows the connection, the live moisture probe reading, the number of confirmed
pest signs (and how many are high risk), the inspection's progress (standing by, or what
it's doing, and how much of the walls and floor the camera has seen), and notices: each newly confirmed
sign is announced, and save confirmations. The readout on the right shows what the robot
is being told to do, whether you or Auto is driving.

Buttons can be combined (forward + turn walks an arc). On a computer the keyboard works
too: arrows or WASD to drive, Q/E to sidestep, F for speed, Space to stop.

The page sends commands 10 times a second while a button is held, and stop commands when
it's released. The robot also stops by itself if commands stop arriving for 0.4 s, for
example if the phone locks or the Wi-Fi drops. Locking the phone or switching apps in Auto
doesn't pause the inspection: the page only sends stop commands then if you were holding
a drive button.

## How it works

`www/index.html` is a single self-contained page with no libraries, so it works on a
network without internet. It talks to rosbridge directly using rosbridge's JSON protocol
over a WebSocket. `scripts/web_server.py` only serves the page. The camera view is
`/camera/rgb/image_raw/compressed`, cut to about 6 frames per second to save phone data.
Rosbridge is assumed to be on the same host as the page, port 9091; add
`?bridge=ws://host:port` to the page URL to point it elsewhere.
