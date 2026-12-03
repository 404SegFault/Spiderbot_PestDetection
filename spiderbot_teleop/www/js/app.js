// The Spiderbot phone page. This file wires up the parts, one class per file:
//   rosbridge.js   Rosbridge        the WebSocket link to ROS
//   inspection.js  InspectionPanel  Start inspection / Take over / Resume, and progress
//   driver.js      Driver           manual driving: drive buttons, keys, speed, readout
//   camera.js      CameraView       the camera picture
//   notices.js     notify()         short messages in the header
// and looks after the rest of the header (connection, moisture, pest signs), Save, STOP
// and the keyboard.
//
// Rosbridge is assumed to be on this page's host, port 9091 (the phone's own bridge;
// Foxglove uses 9090, see web_teleop.launch); override with ?bridge=ws://host:port.
import { CameraView } from "./camera.js";
import { Driver } from "./driver.js";
import { InspectionPanel } from "./inspection.js";
import { notify } from "./notices.js";
import { Rosbridge } from "./rosbridge.js";

const MOISTURE_TOPIC = "/moisture";
const FINDINGS_TOPIC = "/pest_detection/findings";
const REPORT_SERVICE = "/pest_detection/save_report";  // saves the maps too
const SAVE_MAPS_SERVICE = "/save_maps";  // fallback when detection isn't running
const NAMES = { termite_mud_tube: "termite mud tube", rodent_droppings: "rodent droppings", rodent_burrow: "rodent burrow" };
const KEYS = { ArrowUp: "fwd", w: "fwd", ArrowDown: "back", s: "back", ArrowLeft: "left", a: "left",
               ArrowRight: "right", d: "right", q: "sideleft", e: "sideright" };

const $ = (id) => document.getElementById(id);
const bridgeUrl = new URLSearchParams(location.search).get("bridge") || `ws://${location.hostname || "localhost"}:9091`;
const bridge = new Rosbridge(bridgeUrl);
const driver = new Driver(bridge);
const inspection = new InspectionPanel(bridge, driver);
driver.mayDrive = () => inspection.allowDriving();
new CameraView(bridge);

// ---------------------------------------------------------------- header

function setStatus(text, kind) {
  $("status").textContent = text;
  $("status").className = "pill " + kind;
}
bridge.on("open", () => setStatus("connected", "ok"));
bridge.on("close", () => setStatus(`no connection to ${bridgeUrl}, retrying`, "warn"));

bridge.subscribe(MOISTURE_TOPIC, "sensor_msgs/RelativeHumidity", { throttle_rate: 500, queue_length: 1 }, (msg) => {
  $("moisture").textContent = "moisture " + Math.round(msg.relative_humidity * 100);
});

// Confirmed pest signs: count them, and announce each new one
let knownSigns = null;  // keys of the signs already announced (null until the first update)
bridge.subscribe(FINDINGS_TOPIC, "std_msgs/String", { throttle_rate: 1000, queue_length: 1 }, (msg) => {
  const findings = JSON.parse(msg.data);
  const high = findings.filter((f) => f.risk === "HIGH").length;
  $("signs").textContent = `signs ${findings.length}` + (high ? ` (${high} high)` : "");
  const keys = findings.map((f) => `${f.type}@${f.first}`);
  if (knownSigns !== null) {
    findings.filter((f, k) => !knownSigns.has(keys[k])).forEach((f) =>
      notify(`New sign: ${NAMES[f.type] || f.type}, ${f.risk} risk`, f.risk !== "HIGH"));
  }
  knownSigns = new Set(keys);
});

// ---------------------------------------------------------------- buttons

// STOP always works: it stops the robot, and its stop commands pause the inspection
function emergencyStop() {
  driver.stop(true);
  inspection.stopPressed();
}
$("stop").addEventListener("pointerdown", (e) => { e.preventDefault(); emergencyStop(); });

// The report, or just the maps if detection isn't running. The reply names the folder on
// the VM; the phone shows just the folder's name.
function save(service) {
  bridge.callService(service, (r) => {
    if (service === REPORT_SERVICE && !r.ok) { save(SAVE_MAPS_SERVICE); return; }
    const what = service === REPORT_SERVICE ? "report + maps" : "maps";
    notify(r.ok ? `Saved ${what}: ` + r.message.split("/").pop() : "Save failed (is mapping running?)", r.ok);
  });
}
$("save").addEventListener("click", () => { save(REPORT_SERVICE); notify("Saving…", true); });

// ---------------------------------------------------------------- keyboard (on a computer)

// Space is STOP. preventDefault stops it also "clicking" whichever button has focus (after
// clicking Start inspection, that would take over again).
const keyOf = (e) => KEYS[e.key.length === 1 ? e.key.toLowerCase() : e.key];
document.addEventListener("keydown", (e) => {
  if (e.key === " ") { e.preventDefault(); emergencyStop(); return; }
  if (e.key === "f") { if (inspection.driving) driver.toggleSpeed(); return; }
  const key = keyOf(e);
  if (key) { e.preventDefault(); driver.press(key, document.querySelector(`[data-key="${key}"]`)); }
});
document.addEventListener("keyup", (e) => {
  if (e.key === " ") { e.preventDefault(); return; }
  const key = keyOf(e);
  if (key) driver.release(key, document.querySelector(`[data-key="${key}"]`));
});
document.addEventListener("contextmenu", (e) => e.preventDefault());
document.addEventListener("visibilitychange", () => { if (document.hidden) driver.stop(false); });
window.addEventListener("blur", () => driver.stop(false));

bridge.connect();
