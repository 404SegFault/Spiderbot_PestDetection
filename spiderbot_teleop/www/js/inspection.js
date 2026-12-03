import { notify } from "./notices.js";

const STATUS_TOPIC = "/inspection/status";
const START_SERVICE = "/inspection/start";
const PAUSE_SERVICE = "/inspection/pause";

// InspectionPanel: the main control and the inspection's progress in the header.
//   Start inspection   the robot inspects by itself (/inspection/start); the drive buttons
//                      are hidden. "Resume inspection" after a pause, "Start new inspection"
//                      after one has finished.
//   Take over          while it's inspecting: pauses it (/inspection/pause) and shows the
//                      drive buttons.
//   Drive manually     while it isn't: shows the drive buttons; nothing starts.
// It follows /inspection/status, so it also notices when the inspection finishes, stops on
// an error, or is paused from elsewhere (Foxglove, rosservice).
export class InspectionPanel {
  constructor(bridge, driver) {
    this.bridge = bridge;
    this.driver = driver;
    this.status = { state: "standby", ready: false };
    this.heard = false;    // any status yet (there's none without navigation)
    this.running = false;  // the inspection is driving (status.auto, or expected after a tap)
    this.driving = false;  // the drive buttons are shown
    this.holdUntil = 0;    // after a tap, ignore status updates sent before it took effect
    this.el = { primary: document.getElementById("primary"), drive: document.getElementById("drive"),
                pill: document.getElementById("inspection") };
    this.el.primary.addEventListener("click", () => (this.running ? this.takeOver() : this.start()));
    this.el.drive.addEventListener("click", () => this.setDriving(true));
    bridge.subscribe(STATUS_TOPIC, "std_msgs/String", { throttle_rate: 500, queue_length: 1 },
                     (msg) => this.update(JSON.parse(msg.data)));
    this.render();
  }

  update(status) {
    this.status = status;
    this.heard = true;
    if (Date.now() > this.holdUntil) {
      const wasRunning = this.running;
      this.running = !!status.auto;
      if (this.running) this.driving = false;
      // Paused from elsewhere, or it gave up and needs help: hand over the drive buttons
      else if (wasRunning && (status.state === "paused" || status.state === "stopped")) this.driving = true;
    }
    this.render();
  }

  start() {
    if (!this.bridge.connected) { notify("Not connected to the robot", false); return; }
    this.driver.clear();
    this.running = true;
    this.driving = false;
    this.holdUntil = Date.now() + 2500;
    this.render();
    // The inspection pauses on any manual command, so let the last ones from driving land first
    setTimeout(() => {
      if (!this.running) return;  // Take over or STOP in the meantime
      this.holdUntil = Date.now() + 10000;  // until the reply (resuming can wait for a pause to finish)
      this.bridge.callService(START_SERVICE, (r) => {
        this.holdUntil = Date.now() + 2000;  // updates sent before it started may still be on the way
        if (!r.ok) { this.running = false; this.render(); }
        notify(r.reached ? r.message : "Can't start: is navigation running?", r.ok);
      });
    }, Math.max(0, this.driver.lastSent + 600 - Date.now()));
  }

  takeOver() {
    if (!this.bridge.connected) { notify("Not connected to the robot", false); return; }
    this.running = false;
    this.driving = true;
    this.holdUntil = Date.now() + 2500;
    this.bridge.callService(PAUSE_SERVICE, (r) => { if (r.ok) notify(r.message, true); });
    this.render();
  }

  // STOP was pressed: its stop commands pause the inspection, so hand over the drive buttons
  stopPressed() {
    if (!this.running) return;
    this.running = false;
    this.driving = true;
    this.holdUntil = Date.now() + 2500;
    this.render();
  }

  // Asked before manual driving starts (a key on a computer; the buttons are hidden otherwise)
  allowDriving() {
    if (this.driving) return true;
    if (this.running) { notify("Tap Take over to drive", false); return false; }
    this.setDriving(true);
    return true;
  }

  setDriving(on) {
    this.driving = on;
    this.render();
  }

  primaryLabel() {
    if (this.running) return ["Take over", "pause and drive"];
    const { state, ready } = this.status;
    if (state === "done") return ["Start new inspection", ""];
    if (state === "standby") return ["Start inspection", !this.heard ? "" : ready ? "ready" : "getting ready…"];
    return ["Resume inspection", ""];
  }

  render() {
    document.body.classList.toggle("running", this.running);
    document.body.classList.toggle("driving", this.driving);
    const [label, note] = this.primaryLabel();
    this.el.primary.firstChild.nodeValue = label;
    this.el.primary.lastChild.textContent = note;

    const s = this.status;
    let text = s.text || "";
    if (text && s.walls !== undefined) {
      text += ` · walls ${Math.round(s.walls * 100)}% floor ${Math.round(s.floor * 100)}%`;
    }
    this.el.pill.textContent = text;
    this.el.pill.className = "pill" + (s.auto || (s.state === "standby" && s.ready) ? " ok"
      : s.state === "paused" || s.state === "stopped" ? " warn" : "");
    this.el.pill.hidden = !text;
  }
}
