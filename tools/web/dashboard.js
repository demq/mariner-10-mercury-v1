"use strict";

const $ = (id) => document.getElementById(id);
const pose = $("pose");
const plotDialog = $("plot-dialog");
const windowMs = 20_000;
const gyroZeroSamples = 20;
const degrees = 180 / Math.PI;
const axisColors = ["#f29ca0", "#91d5a3", "#95bfff"];
const metrics = {
  altitude: { unit: "m", extent: 0.5, colors: ["#73dfc3"], values: (frame) => [relativeAltitude(frame)] },
  rotation: { unit: "°/s", extent: 4, colors: [axisColors[2]], values: (frame) => [frame.verticalRate] },
  acceleration: { unit: "g", extent: 1.25, references: [-1, 1], colors: axisColors, values: (frame) => boardVector(frame.accel_g) },
};

let source;
let cursor = 0;
let history = [];
let altitudeZero = 0;
let manualAltitudeZero = false;
let gyroZero = [0, 0, 0];
let gyroCalibrated = false;
let calibration = null;
let startupZeroWindow = [];
let attitude = null;
let poseStart = null;
let poseTime = null;
let gravityCorrection = false;
let poseGap = false;
let forwardAxis = $("forward-axis").value;
let upAxis = $("up-axis").value;
let pending = false;
let servoPending = false;
let servoMessage = "";
let maximized = null;
const camera = { azimuth: -0.45, elevation: 0.63 };
const vertical = [0, 0, 1];
const identity = [1, 0, 0, 0];

const magnitude = (v) => v ? Math.hypot(...v) : null;
const clamp = (n, low, high) => Math.min(high, Math.max(low, n));
const number = (n, places = 2) => Number.isFinite(n) ? n.toFixed(places) : "—";
const latest = () => history.at(-1);
const correctedGyro = (sample) => sample?.gyro_dps?.map((v, i) => v - gyroZero[i]);
const relativeAltitude = (sample) => sample?.relative_altitude_m == null
  ? null : sample.relative_altitude_m - altitudeZero;

function boardVector(vector, forward = forwardAxis, up = upAxis) {
  if (!vector) return null;
  const [x, y, z] = vector;
  const f = forward[0] === "+" ? 1 : -1;
  const u = up === "+Z" ? 1 : -1;
  // Board +X = forward × up, which keeps the transformed axes right-handed.
  return forward[1] === "X" ? [-f * u * y, f * x, u * z] : [f * u * x, f * y, u * z];
}

const dot = (a, b) => a.reduce((sum, value, i) => sum + value * b[i], 0);
const cross = ([ax, ay, az], [bx, by, bz]) => [ay*bz - az*by, az*bx - ax*bz, ax*by - ay*bx];
const scale = (v, factor) => v.map((value) => value * factor);
const plus = (a, b) => a.map((value, i) => value + b[i]);
const inverse = ([w, x, y, z]) => [w, -x, -y, -z];

function multiply([w, ...v], [s, ...u]) {
  return [w * s - dot(v, u), ...plus(plus(scale(u, w), scale(v, s)), cross(v, u))];
}

function rotate(q, v) {
  return multiply(multiply(q, [0, ...v]), inverse(q)).slice(1);
}

function rotationStep(angularRate, seconds) {
  const speed = magnitude(angularRate);
  if (speed < 1e-8) return identity;
  const halfAngle = speed * seconds / 2;
  return [Math.cos(halfAngle), ...scale(angularRate, Math.sin(halfAngle) / speed)];
}

function orientationAngles(q) {
  if (!q) return {};
  const right = rotate(q, [1, 0, 0]);
  const forward = rotate(q, [0, 1, 0]);
  const up = rotate(q, vertical);
  const nearVertical = Math.hypot(forward[0], forward[1]) < 0.07;
  return {
    pitch: Math.asin(clamp(forward[2], -1, 1)) * degrees,
    roll: nearVertical ? null : Math.atan2(-right[2], up[2]) * degrees,
    yaw: nearVertical ? null : Math.atan2(-forward[0], forward[1]) * degrees,
  };
}

function levelAttitude([x, y, z]) {
  const tilt = z > -0.9999 ? scale([1 + z, y, -x, 0], 1 / Math.sqrt(2 * (1 + z))) : [0, 1, 0, 0];
  const heading = orientationAngles(tilt).yaw ?? 0;
  return multiply(rotationStep(vertical, -heading / degrees), tilt);
}

function updatePose(sample) {
  const accel = boardVector(sample.accel_g);
  const gyro = boardVector(correctedGyro(sample));
  const acceleration = magnitude(accel);
  gravityCorrection = acceleration !== null && Math.abs(acceleration - 1) < 0.15;
  const measuredUp = gravityCorrection ? scale(accel, 1 / acceleration) : null;
  const elapsed = poseTime == null ? 0 : (sample.t_ms - poseTime) / 1000;
  poseTime = sample.t_ms;
  if (!attitude && measuredUp && gyro && magnitude(gyro) < 18) {
    attitude = levelAttitude(measuredUp);
  } else if (attitude && gyro && elapsed > 0 && elapsed <= 0.35) {
    const predictedUp = rotate(inverse(attitude), vertical);
    const correction = measuredUp ? scale(cross(measuredUp, predictedUp), 2.2) : [0, 0, 0];
    const resting = gyroCalibrated && measuredUp && dot(measuredUp, predictedUp) > 0.999 && magnitude(gyro) < 0.2;
    const rate = resting ? correction : plus(scale(gyro, 1 / degrees), correction);
    attitude = multiply(attitude, rotationStep(rate, elapsed));
    attitude = scale(attitude, 1 / magnitude(attitude));
  } else if (attitude && (!gyro || elapsed > 0.35)) {
    poseGap = true;
  }
  return attitude && gyro ? dot(gyro, rotate(inverse(attitude), vertical)) : null;
}

function resetPose() {
  attitude = null;
  poseStart = null;
  poseTime = null;
  gravityCorrection = false;
  poseGap = false;
  $("pose-frame").value = "gravity";
  $("pose-frame").options[1].disabled = true;
}

function resetStream() {
  stopCapture("Capture ended when the stream changed.");
  history = [];
  altitudeZero = 0;
  manualAltitudeZero = false;
  gyroZero = [0, 0, 0];
  gyroCalibrated = false;
  calibration = null;
  startupZeroWindow = [];
  servoMessage = "";
  resetPose();
  $("action-status").textContent = "";
}

function estimateGyroZero(readings, maxRate, maxVariation) {
  const mean = [0, 1, 2].map((axis) => readings.reduce((sum, v) => sum + v.gyro[axis], 0) / readings.length);
  const motion = readings.some(({ accel, gyro }) => (
    Math.abs(magnitude(accel) - 1) > 0.15 || magnitude(gyro) > maxRate ||
    Math.hypot(...accel.map((v, i) => v - readings[0].accel[i])) > 0.06 ||
    Math.hypot(...gyro.map((v, i) => v - mean[i])) > maxVariation
  ));
  return motion ? null : mean;
}

function applyGyroZero(mean, automatic) {
  gyroZero = mean;
  gyroCalibrated = true;
  startupZeroWindow = [];
  if (!poseStart) resetPose();
  $("action-status").textContent = automatic ? "Resting gyro offset measured automatically." : "Gyro offset set for this stream.";
}

function collectGyroZero(sample) {
  if (gyroCalibrated && !calibration) return;
  const window = calibration ?? startupZeroWindow;
  const { accel_g: accel, gyro_dps: gyro, t_ms: time } = sample;
  const previousTime = window.at(-1)?.time;
  if (!accel || !gyro || (previousTime !== undefined && time - previousTime > 250)) window.length = 0;
  if (!accel || !gyro) return;
  window.push({ accel, gyro, time });
  if (window.length < gyroZeroSamples) return;

  if (calibration) {
    const mean = estimateGyroZero(window, 12, 2);
    calibration = null;
    if (mean) applyGyroZero(mean, false);
    else $("action-status").textContent = "Motion detected. Rest the board and retry gyro zero.";
  } else {
    const mean = estimateGyroZero(window, 6, 0.8);
    if (mean) applyGyroZero(mean, true);
    else window.shift();
  }
}

function ingest(sample, current) {
  if (current) collectGyroZero(sample);
  history.push({ ...sample, verticalRate: updatePose(sample) });
  if (history.length > 320) history.shift();
  captureFrame(sample);
}

function displayAxes(id, vector) {
  const axes = $(id);
  axes.replaceChildren(...["X", "Y", "Z"].map((label, i) => {
    const axis = document.createElement("span");
    const name = document.createElement("b");
    name.textContent = label;
    if (id === "accel-axes") name.className = `axis-${label.toLowerCase()}`;
    axis.append(name, number(vector?.[i]));
    return axis;
  }));
}

function displayedPose() {
  if (!attitude) return null;
  return poseStart && $("pose-frame").value === "start" ? multiply(inverse(poseStart), attitude) : attitude;
}

function render() {
  const frame = latest();
  const altitude = relativeAltitude(frame);
  const g = magnitude(frame?.accel_g);
  const gyro = correctedGyro(frame);
  const spinning = magnitude(gyro);
  const live = source?.state === "streaming";
  const ready = source?.state === "stopped";
  const labels = {
    connecting: "Opening stream", streaming: "Streaming", waiting: "Waiting for device",
    finishing: "Closing stream", stopped: frame ? "Stream finished" : "Ready", offline: "Dashboard offline",
  };
  const connection = $("connection-label");
  const label = labels[source?.state] ?? "Connecting to dashboard";
  if (connection.textContent !== label) connection.textContent = label;
  connection.parentElement.dataset.state = source?.state ?? "connecting";
  $("start-stream").disabled = pending || !ready;
  $("finish-stream").disabled = pending || !["connecting", "streaming", "waiting"].includes(source?.state);
  $("source-label").textContent = source?.mode === "simulation" ? "Simulated sensor data"
    : source?.port ? `USB · ${source.port}` : "Waiting for the dashboard server";
  const recent = history.slice(-24);
  const elapsed = recent.at(-1)?.t_ms - recent[0]?.t_ms;
  $("sample-rate").textContent = live && elapsed > 0 ? `${number(1000 * (recent.length - 1) / elapsed, 1)} Hz` : "";
  const detail = source?.detail ?? "";
  $("connection-error").hidden = !detail;
  $("connection-error").textContent = detail.includes("exclusively lock port")
    ? "Another program is reading the USB port. Close that connection to let the dashboard start."
    : detail;
  $("altitude").textContent = number(altitude);
  $("acceleration").textContent = number(g);
  $("rotation").textContent = number(spinning, 1);
  $("pressure").textContent = number(frame?.pressure_hpa);
  $("temperature").textContent = number(frame?.temperature_c, 1);
  $("altitude-context").textContent = altitude === null ? "Waiting for the pressure baseline."
    : `${Math.abs(altitude) < 0.15 ? "Near the reference level" : altitude > 0 ? "Above the reference level" : "Below the reference level"} · ${manualAltitudeZero ? "manual zero" : "start-up zero"}`;
  $("acceleration-context").textContent = g === null ? "A resting board typically measures about 1 g."
    : Math.abs(g - 1) < 0.12 ? "Near 1 g, consistent with rest. Includes gravity."
      : g > 1 ? "Above 1 g. Includes gravity and motion." : "Below 1 g. Includes gravity and motion.";
  $("gyro-context").textContent = gyroCalibrated ? "Angular speed with the resting offset removed."
    : live ? "Hold still for two seconds to zero the gyro." : "Angular speed in degrees per second.";
  $("zero-altitude").disabled = !live || altitude === null;
  $("zero-gyro").disabled = !live || !gyro || !!calibration;
  $("zero-gyro").textContent = calibration ? `Sampling ${calibration.length}/${gyroZeroSamples}` : "Zero gyro at rest";
  const angles = orientationAngles(displayedPose());
  for (const axis of ["pitch", "roll", "yaw"]) $(axis).textContent = number(angles[axis], 1);
  $("pose-state").textContent = !attitude ? "Hold steady to initialize orientation"
    : !live ? "Last estimated pose" : poseGap ? "Sample gap · re-center the start pose"
      : gravityCorrection ? "Gyro + gravity" : "Gyro tracking · motion detected";
  $("set-pose-start").disabled = !attitude || !live;
  displayAxes("accel-axes", boardVector(frame?.accel_g));
  displayAxes("gyro-axes", frame?.gyro_dps);
  for (const name of Object.keys(metrics)) renderChart(name);
  renderPose();
  renderFlightControls();
  renderServoControls();
}

function servoReady() {
  return source?.state === "streaming" && source.mode === "usb" && latest()?.servo_gp6 === true;
}

function renderServoControls() {
  const enabled = servoReady() && !servoPending && !pending;
  $("servo-pulse").disabled = !enabled;
  $("servo-send").disabled = !enabled;
  const message = source?.mode === "simulation" ? "Servo control requires a USB device."
    : servoPending ? "Waiting for the board to complete the test…"
      : servoMessage || (servoReady() ? "GP6 ready for an unloaded bench test."
        : source?.state === "streaming" ? "This firmware streams telemetry. GP6 needs the updated bench firmware."
          : "Start a USB stream to check for servo support.");
  if ($("servo-status").textContent !== message) $("servo-status").textContent = message;
}

function prepareCanvas(canvas) {
  const { width, height } = canvas.getBoundingClientRect();
  const ratio = window.devicePixelRatio || 1;
  const pixels = [Math.round(width * ratio), Math.round(height * ratio)];
  if (canvas.width !== pixels[0] || canvas.height !== pixels[1]) {
    [canvas.width, canvas.height] = pixels;
  }
  const context = canvas.getContext("2d");
  context.setTransform(ratio, 0, 0, ratio, 0, 0);
  context.clearRect(0, 0, width, height);
  return { context, width, height };
}

function renderChart(name) {
  const { context: ctx, width, height } = prepareCanvas($(`chart-${name}`));
  const metric = metrics[name];
  const end = latest()?.t_ms ?? 0;
  const data = history.filter((sample) => sample.t_ms >= end - windowMs).map((sample) => ({
    t: sample.t_ms, values: metric.values(sample),
  }));
  const values = data.flatMap((point) => point.values ?? []).filter(Number.isFinite);
  const extent = Math.max(metric.extent, ...values.map(Math.abs));
  const unitStep = 10 ** Math.floor(Math.log10(extent / 2));
  const step = Math.ceil(extent / (2 * unitStep)) * unitStep;
  const min = -2 * step, max = 2 * step;
  const left = 55, right = width - 13, top = 17, bottom = height - 29;
  const x = (time) => right + (right - left) * (time - end) / windowMs;
  const y = (value) => bottom - (bottom - top) * (value - min) / (max - min);
  ctx.font = "11px ui-monospace, monospace";
  ctx.strokeStyle = "#2a3946";
  ctx.fillStyle = "#a6b5c3";
  for (let i = 0; i <= 4; i++) {
    const posX = left + (right - left) * i / 4;
    ctx.beginPath();
    ctx.moveTo(posX, top); ctx.lineTo(posX, bottom);
    ctx.stroke();
    ctx.textAlign = i === 4 ? "right" : "center";
    ctx.fillText(i === 4 ? "Now" : `${(i - 4) * 5}s`, posX, bottom + 17);
  }
  const references = metric.references ?? [];
  const ticks = [-2, -1, 0, 1, 2].map((i) => i * step)
    .filter((level) => references.every((reference) => Math.abs(y(reference) - y(level)) >= 16));
  ctx.textAlign = "right";
  for (const level of [...ticks, ...references]) {
    const fixed = references.includes(level);
    const posY = y(level);
    ctx.strokeStyle = fixed ? "#8295a6" : level === 0 ? "#647986" : "#2a3946";
    ctx.fillStyle = fixed ? "#d7e2ec" : "#a6b5c3";
    ctx.setLineDash(fixed || level === 0 ? [4, 4] : []);
    ctx.beginPath(); ctx.moveTo(left, posY); ctx.lineTo(right, posY); ctx.stroke();
    const label = fixed ? (level > 0 ? "+1" : "−1") : number(level, step < 1 ? 1 : 0);
    ctx.fillText(`${label} ${metric.unit}`, left - 7, posY + 4);
  }
  ctx.setLineDash([]);
  if (!values.length) {
    ctx.textAlign = "center";
    ctx.fillText("Waiting for samples", (left + right) / 2, (top + bottom) / 2);
    return;
  }
  for (const [axis, color] of metric.colors.entries()) {
    ctx.beginPath();
    ctx.strokeStyle = color;
    ctx.lineWidth = 2;
    ctx.setLineDash(axis === 1 ? [6, 3] : axis === 2 ? [2, 3] : []);
    let previous = null;
    for (const { t, values: readings } of data) {
      const value = readings?.[axis];
      if (!Number.isFinite(value)) {
        previous = null;
        continue;
      }
      if (previous === null || t - previous > 500) ctx.moveTo(x(t), y(value));
      else ctx.lineTo(x(t), y(value));
      previous = t;
    }
    ctx.stroke();
    const lastValue = data.at(-1)?.values?.[axis];
    if (Number.isFinite(lastValue)) {
      ctx.beginPath();
      ctx.arc(right, y(lastValue), 3, 0, 2 * Math.PI);
      ctx.fillStyle = color;
      ctx.fill();
    }
  }
  ctx.setLineDash([]);
}

function renderPose() {
  const { context: ctx, width, height } = prepareCanvas(pose);
  const board = displayedPose();
  const orient = (vector) => board ? rotate(board, vector) : vector;
  const az = camera.azimuth, el = camera.elevation;
  const expanded = plotDialog.open && plotDialog.contains(pose);
  const scale = Math.min(width / (expanded ? 4.7 : 7), height / (expanded ? 4.2 : 5));
  const project = ([x, y, z]) => {
    const side = x * Math.cos(az) - y * Math.sin(az);
    const away = x * Math.sin(az) + y * Math.cos(az);
    return [width / 2 + scale * side, height * 0.48 - scale * (away * Math.sin(el) + z * Math.cos(el)),
      z * Math.sin(el) - away * Math.cos(el)];
  };
  function polygon(points, fill, stroke) {
    ctx.beginPath();
    points.forEach(([x, y], i) => i ? ctx.lineTo(x, y) : ctx.moveTo(x, y));
    if (fill) { ctx.closePath(); ctx.fillStyle = fill; ctx.fill(); }
    if (stroke) { ctx.strokeStyle = stroke; ctx.stroke(); }
  }
  for (let i = -3; i <= 3; i++) {
    polygon([[i, -3, -1.1], [i, 3, -1.1]].map(project), null, "#213541");
    polygon([[-3, i, -1.1], [3, i, -1.1]].map(project), null, "#213541");
  }
  function box(x, y, z, w, h, depth, color) {
    const verts = [[x, y, z], [x+w, y, z], [x+w, y+h, z], [x, y+h, z],
      [x, y, z+depth], [x+w, y, z+depth], [x+w, y+h, z+depth], [x, y+h, z+depth]].map(orient).map(project);
    return [[0,1,2,3], [0,1,5,4], [1,2,6,5], [2,3,7,6], [3,0,4,7], [4,5,6,7]].map((face) => ({
      points: face.map((i) => verts[i]), color,
      distance: face.reduce((sum, i) => sum + verts[i][2], 0) / face.length,
    }));
  }
  const faces = [
    ...box(-0.77, -1.45, -0.07, 1.54, 2.9, 0.14, board ? "#216d63" : "#234451"),
    ...box(-0.43, -1.58, 0.07, 0.86, 0.44, 0.22, "#a2b6c4"),
    ...box(-0.33, -0.36, 0.07, 0.66, 0.70, 0.12, "#0e202b"),
    ...box(-0.34, 0.58, 0.07, 0.47, 0.35, 0.09, "#a6b2a2"),
    ...box(0.30, 0.64, 0.07, 0.24, 0.24, 0.09, "#112732"),
  ];
  for (const face of faces.sort((a, b) => a.distance - b.distance)) {
    polygon(face.points, face.color, "#79a8a5");
  }
  function arrow(start, end, color, label) {
    const direction = Math.atan2(end[1] - start[1], end[0] - start[0]);
    const back = (offset) => [end[0] - 6 * Math.cos(direction + offset), end[1] - 6 * Math.sin(direction + offset)];
    ctx.lineWidth = 2;
    polygon([start, end], null, color);
    polygon([end, back(0.46), back(-0.46)], color);
    ctx.fillStyle = color;
    ctx.font = "600 11px ui-monospace, monospace";
    const labelX = end[0] + 6 * Math.cos(direction);
    ctx.textAlign = Math.cos(direction) < -0.15 ? "right" : "left";
    ctx.fillText(label, labelX, end[1] + 8 * Math.sin(direction) + 4);
  }
  const origin = project([0, 0, 0]);
  for (const [i, endpoint] of [[1.28, 0, 0], [0, 1.85, 0], [0, 0, 1.20]].entries()) {
    arrow(origin, project(orient(endpoint)), axisColors[i], "XYZ"[i]);
  }
  const reference = [33, height - 35];
  for (const [i, endpoint] of [[0.52, 0, 0], [0, 0.52, 0], [0, 0, 0.52]].entries()) {
    const [x, y] = project(endpoint);
    arrow(reference, [reference[0] + x - origin[0], reference[1] + y - origin[1]], "#b4c4cf", `${"XYZ"[i]}₀`);
  }
}

async function poll() {
  try {
    const response = await fetch(`/api/telemetry?after=${cursor}`, { signal: AbortSignal.timeout(3000) });
    if (!response.ok) throw new Error(`Telemetry returned ${response.status}`);
    const snapshot = await response.json();
    if (source?.instance !== snapshot.instance) cursor = 0;
    const newStream = source?.instance !== snapshot.instance || source?.stream !== snapshot.stream;
    if (newStream) resetStream();
    source = snapshot;
    const current = !newStream && source.state === "streaming";
    snapshot.frames.forEach((frame) => { ingest(frame, current); cursor = frame.sequence; });
    if (source.state !== "streaming") stopCapture("Capture ended when the stream stopped.");
    if (calibration && source.state !== "streaming") {
      calibration = null;
      $("action-status").textContent = "Gyro zero interrupted by the end of the stream.";
    }
  } catch (_error) {
    source = { ...source, state: "offline", detail: "The localhost dashboard server is unreachable." };
  }
  render();
  window.setTimeout(poll, 250);
}

async function command(action) {
  pending = true;
  render();
  try {
    const response = await fetch("/api/stream", {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ action }), signal: AbortSignal.timeout(3000),
    });
    if (!response.ok) throw new Error(`Server returned ${response.status}`);
  } catch (error) {
    $("action-status").textContent = `Stream control failed. ${error.message}`;
  } finally {
    pending = false;
    render();
  }
}

$("servo-form").addEventListener("submit", async (event) => {
  event.preventDefault();
  if (!servoReady() || servoPending || pending) return;
  const pulseUs = $("servo-pulse").valueAsNumber;
  if (!$("servo-pulse").checkValidity() || !Number.isInteger(pulseUs)) return;
  servoPending = true;
  renderServoControls();
  try {
    const response = await fetch("/api/servo", {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ pulse_us: pulseUs }), signal: AbortSignal.timeout(3000),
    });
    const reply = await response.json();
    const messages = {
      unavailable: "GP6 is unavailable. Check the USB stream and firmware.",
      busy: "Another servo test is already running.",
      interrupted: "The stream ended before the board confirmed the test.",
      device_error: "The board reported an error on GP6.",
      timeout: "The board did not confirm the test. Check the connection before retrying.",
    };
    servoMessage = response.ok && reply.status === "ok" ? `Board confirmed a ${pulseUs} µs test on GP6.`
      : messages[reply.status] ?? `Servo test returned HTTP ${response.status}.`;
  } catch (_error) {
    servoMessage = "Could not confirm the servo test. Check the connection before retrying.";
  } finally {
    servoPending = false;
    renderServoControls();
  }
});

$("start-stream").addEventListener("click", () => command("start"));
$("finish-stream").addEventListener("click", () => command("finish"));
$("zero-altitude").addEventListener("click", () => {
  altitudeZero = latest().relative_altitude_m;
  manualAltitudeZero = true;
  $("action-status").textContent = "Current height set as the display reference.";
  render();
});
$("zero-gyro").addEventListener("click", () => {
  calibration = [];
  startupZeroWindow = [];
  $("action-status").textContent = "Keep the board still for about two seconds.";
  render();
});

$("set-pose-start").addEventListener("click", () => {
  poseStart = attitude;
  poseGap = false;
  $("pose-frame").options[1].disabled = false;
  $("pose-frame").value = "start";
  $("action-status").textContent = "Current orientation set as the start pose.";
  render();
});
$("pose-frame").addEventListener("change", render);
function remapBoard() {
  forwardAxis = $("forward-axis").value;
  upAxis = $("up-axis").value;
  resetPose();
  $("action-status").textContent = "Board axes updated. Hold steady to initialize the new view.";
  render();
}
$("forward-axis").addEventListener("change", remapBoard);
$("up-axis").addEventListener("change", remapBoard);

for (const button of document.querySelectorAll(".maximize")) {
  button.addEventListener("click", () => {
    if (plotDialog.open) {
      plotDialog.close();
      return;
    }
    const panel = button.closest("article");
    const title = panel.querySelector("h2");
    const placeholder = document.createComment("Plot panel position");
    maximized = { panel, button, placeholder, label: button.getAttribute("aria-label") };
    panel.before(placeholder);
    plotDialog.append(panel);
    plotDialog.setAttribute("aria-labelledby", title.id);
    button.textContent = "Restore";
    button.setAttribute("aria-label", `Restore ${title.textContent} plot`);
    plotDialog.showModal();
    button.focus({ preventScroll: true });
  });
}
plotDialog.addEventListener("close", () => {
  const { panel, button, placeholder, label } = maximized;
  placeholder.replaceWith(panel);
  button.textContent = "Maximize";
  button.setAttribute("aria-label", label);
  button.focus({ preventScroll: true });
  maximized = null;
});

function enableOrbit(canvas, view, draw) {
  let drag = null;
  function orbit(dx, dy) {
    view.azimuth += dx;
    view.elevation = clamp(view.elevation + dy, 0.22, 1.33);
    draw();
  }
  canvas.addEventListener("pointerdown", (event) => {
    if (!event.isPrimary || event.button !== 0) return;
    drag = { x: event.clientX, y: event.clientY, id: event.pointerId };
    canvas.setPointerCapture(event.pointerId);
  });
  canvas.addEventListener("pointermove", (event) => {
    if (drag?.id !== event.pointerId) return;
    orbit((event.clientX - drag.x) * 0.012, (event.clientY - drag.y) * 0.009);
    drag = { x: event.clientX, y: event.clientY, id: event.pointerId };
  });
  canvas.addEventListener("lostpointercapture", () => { drag = null; });
  canvas.addEventListener("keydown", (event) => {
    const moves = { ArrowLeft: [-0.12, 0], ArrowRight: [0.12, 0], ArrowUp: [0, -0.09], ArrowDown: [0, 0.09] };
    if (moves[event.key]) { event.preventDefault(); orbit(...moves[event.key]); }
  });
}

enableOrbit(pose, camera, renderPose);
enableOrbit($("trajectory"), flightCamera, renderTrajectory);
initFlightCapture();

const resize = new ResizeObserver(() => {
  for (const name of Object.keys(metrics)) renderChart(name);
  renderPose();
  renderTrajectory();
});
for (const name of Object.keys(metrics)) resize.observe($(`chart-${name}`));
resize.observe(pose);
resize.observe($("trajectory"));
render();
poll();
