// Driver: manual driving with the drive buttons (or keys). While any is held it publishes
// geometry_msgs/Twist on /teleop/cmd_vel 10 times a second, then a few stop commands when
// released. The robot also stops by itself if commands stop arriving for 0.4 s (lost
// connection, phone locked). twist_mux puts these ahead of navigation's commands, and any
// of them pauses the inspection.
const CMD_TOPIC = "/teleop/cmd_vel";
const ROBOT_CMD_TOPIC = "/cmd_vel";  // what the robot is actually told (manual or auto), for the readout
const SPEEDS = { slow: { linear: 0.06, angular: 0.3 }, fast: { linear: 0.15, angular: 0.6 } };

export class Driver {
  constructor(bridge) {
    this.bridge = bridge;
    this.held = new Set();
    this.speed = "slow";
    this.stopRepeats = 0;
    this.lastSent = 0;
    this.robotCmd = null;
    this.robotCmdTime = 0;
    this.mayDrive = () => true;  // asked before driving starts (app.js lets the inspection panel decide)
    this.readout = document.getElementById("readout");
    this.speedButton = document.getElementById("speed");

    bridge.advertise(CMD_TOPIC, "geometry_msgs/Twist");
    bridge.subscribe(ROBOT_CMD_TOPIC, "geometry_msgs/Twist", { throttle_rate: 200, queue_length: 1 }, (msg) => {
      this.robotCmd = msg;
      this.robotCmdTime = Date.now();
    });
    document.querySelectorAll("button[data-key]").forEach((button) => {
      const key = button.dataset.key;
      button.addEventListener("pointerdown", (e) => {
        e.preventDefault();
        button.setPointerCapture(e.pointerId);
        this.press(key, button);
      });
      ["pointerup", "pointercancel", "lostpointercapture"].forEach((type) =>
        button.addEventListener(type, () => this.release(key, button)));
    });
    this.speedButton.addEventListener("click", () => this.toggleSpeed());
    setInterval(() => this.tick(), 100);
  }

  press(key, button) {
    if (!this.mayDrive()) return;
    this.held.add(key);
    if (button) button.classList.add("held");
  }

  release(key, button) {
    this.held.delete(key);
    if (button) button.classList.remove("held");
  }

  // Let go of everything. explicit (STOP, Space): always send stop commands, which also
  // pauses the inspection. Otherwise (the page losing focus, the phone locking) only if a
  // drive button was held, so glancing away while the inspection runs doesn't pause it.
  stop(explicit) {
    const wasDriving = this.held.size > 0;
    this.clear();
    if (explicit || wasDriving) this.stopRepeats = 3;
  }

  // Let go of everything without sending stop commands (they would pause the inspection
  // that's about to start); the robot stops by itself 0.4 s later.
  clear() {
    this.held.clear();
    this.stopRepeats = 0;
    document.querySelectorAll("button.held").forEach((b) => b.classList.remove("held"));
  }

  toggleSpeed() {
    this.speed = this.speed === "slow" ? "fast" : "slow";
    this.speedButton.firstChild.nodeValue = this.speed === "slow" ? "Slow" : "Fast";
  }

  twist() {
    const s = SPEEDS[this.speed];
    const axis = (plus, minus) => (this.held.has(plus) ? 1 : 0) - (this.held.has(minus) ? 1 : 0);
    return {
      linear: { x: axis("fwd", "back") * s.linear, y: axis("sideleft", "sideright") * s.linear, z: 0 },
      angular: { x: 0, y: 0, z: axis("left", "right") * s.angular },
    };
  }

  tick() {
    const t = this.twist();
    if (this.held.size > 0 || this.stopRepeats > 0) {
      this.bridge.publish(CMD_TOPIC, t);
      this.lastSent = Date.now();
      this.stopRepeats = this.held.size > 0 ? 3 : this.stopRepeats - 1;
    }
    // Show what the robot is being told, whoever is driving; fall back to the buttons held
    const c = Date.now() - this.robotCmdTime < 600 ? this.robotCmd : t;
    const moving = c.linear.x || c.linear.y || c.angular.z;
    this.readout.textContent = moving
      ? `fwd ${c.linear.x.toFixed(2)}  side ${c.linear.y.toFixed(2)} m/s  turn ${c.angular.z.toFixed(2)} rad/s`
      : "stopped";
  }
}
