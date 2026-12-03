import { notify } from "./notices.js";

// The two views: the detector's annotated frames (signs boxed), or the plain camera
const VIEWS = { detections: "/pest_detection/image/compressed", camera: "/camera/rgb/image_raw/compressed" };

// CameraView: the robot's camera in the middle of the page. Tap the picture to switch views.
// Falls back to the plain camera if the detector sends nothing for 8 s.
export class CameraView {
  constructor(bridge) {
    this.bridge = bridge;
    this.view = null;
    this.since = 0;      // when the current view (or connection) started
    this.lastFrame = 0;
    this.el = { cam: document.getElementById("cam"), frame: document.getElementById("frame"),
                none: document.getElementById("nocam"), label: document.getElementById("viewlabel") };
    this.el.cam.addEventListener("click", () => this.show(this.view === "detections" ? "camera" : "detections"));
    bridge.on("open", () => { this.since = Date.now(); });
    setInterval(() => this.checkDetector(), 1000);
    this.show("detections");
  }

  show(name) {
    if (this.view) this.bridge.unsubscribe(VIEWS[this.view]);
    this.view = name;
    this.since = Date.now();
    this.bridge.subscribe(VIEWS[name], "sensor_msgs/CompressedImage", { throttle_rate: 150, queue_length: 1 },
                          (msg) => this.onFrame(msg));
    this.el.label.textContent = name === "detections" ? "detections · tap for plain camera" : "camera · tap for detections";
  }

  onFrame(msg) {
    this.lastFrame = Date.now();
    this.el.frame.src = "data:image/jpeg;base64," + msg.data;
    this.el.frame.style.display = "block";
    this.el.none.style.display = "none";
  }

  checkDetector() {
    if (this.view === "detections" && this.bridge.connected && Date.now() - this.since > 8000 && this.lastFrame < this.since) {
      this.show("camera");
      notify("No detector frames: showing the plain camera", false);
    }
  }
}
