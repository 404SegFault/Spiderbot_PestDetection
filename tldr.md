# TL;DR

Commands only. Details and troubleshooting: [COMMANDS.md](COMMANDS.md).

## Once (VM)

```bash
sudo apt install xvfb ros-melodic-rosbridge-server
rosdep update --include-eol-distros
echo "source ~/spiderbot_ws/devel/setup.bash" >> ~/.bashrc
```

## After every push

Mac:

```bash
git push
```

VM:

```bash
cd ~/spiderbot_ws/src/Spiderbot_PestDetection && git pull
cd ~/spiderbot_ws
rosdep install --from-paths src --ignore-src -y
catkin_make
source devel/setup.bash
```

## Session 1: simulation (VM)

```bash
ssh <user>@<vm-ip>
killall -9 gzserver gzclient 2>/dev/null
xvfb-run -a -s "-screen 0 1280x1024x24" roslaunch spiderbot_gazebo crawlspace.launch
```

## Session 2: bridges and phone page (VM)

```bash
ssh <user>@<vm-ip>
roslaunch spiderbot_teleop web_teleop.launch
```

## Phone

Mac, separate terminal, keep open:

```bash
ssh -g -L 8080:localhost:8080 -L 9091:localhost:9091 <user>@<vm-ip>
```

Mac (prints `<mac-ip>`, then `<mac-name>`):

```bash
ipconfig getifaddr en0
scutil --get LocalHostName
```

Phone:

```
http://<mac-ip>:8080/
http://<mac-name>.local:8080/
```

Won't load on the phone (work/campus Wi-Fi): phone hotspot on, Mac joins it, then on the phone `http://<mac-name>.local:8080/`. If that won't open, Mac (prints `<mac-ipv6>`):

```bash
ifconfig en0 | awk '/inet6 2/ && /secured/ && !/temporary/ {print $2; exit}'
```

Phone:

```
http://[<mac-ipv6>]:8080/
```

## Foxglove (Mac)

```
ws://<vm-ip>:9090
```

If that won't connect:

```bash
ssh -L 9090:localhost:9090 <user>@<vm-ip>
```

```
ws://localhost:9090
```

## Start the inspection (phone)

The robot stands still and scans until you start it. Wait for the button to say "ready",
then tap **Start inspection**. **Take over** or **STOP** pauses it and brings up the drive
buttons; **Resume inspection** carries on.

## Session 3: terminal instead of the phone (VM, optional)

```bash
ssh <user>@<vm-ip>
rostopic echo /inspection/status
rosservice call /inspection/start
rosservice call /inspection/pause
rosservice call /pest_detection/save_report
rosservice call /save_maps
```

## Reports to the Mac

```bash
scp -r <user>@<vm-ip>:spiderbot_maps ~/Desktop/
```

## Check

```bash
rosnode list
rostopic list
rostopic hz /scan
rostopic hz /camera/rgb/image_raw
gz stats
```

## Launch options (session 1)

```bash
xvfb-run -a -s "-screen 0 1280x1024x24" roslaunch spiderbot_gazebo crawlspace.launch navigation:=false
xvfb-run -a -s "-screen 0 1280x1024x24" roslaunch spiderbot_gazebo crawlspace.launch detection:=false
xvfb-run -a -s "-screen 0 1280x1024x24" roslaunch spiderbot_gazebo crawlspace.launch spawn_x:=-3.3 spawn_y:=0 spawn_yaw:=0
roslaunch spiderbot_gazebo crawlspace.launch gazebo:=false
roslaunch spiderbot_description display.launch
```

## Shut down

Ctrl-C in each session, then:

```bash
killall -9 gzserver gzclient 2>/dev/null
rosclean purge -y
```

## Regenerate the crawlspace

```bash
cd ~/spiderbot_ws/src/Spiderbot_PestDetection/spiderbot_gazebo
python scripts/generate_crawlspace.py
```
