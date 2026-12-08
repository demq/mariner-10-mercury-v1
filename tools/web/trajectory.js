"use strict";

const flightStorage = "mercury-flight-session:";
const restSamples = 12;
const metresPerSecondSquared = 9.80665;
const coastThresholdG = 0.04;
const liftOffHeightM = 0.15;
const flightDate = new Intl.DateTimeFormat(undefined, { dateStyle: "medium", timeStyle: "medium" });
const flightCamera = { azimuth: -0.58, elevation: 0.46 };
const savedFlights = new Map();
let capture = null;
let shownFlight = null;
let simulationPending = false;
let playback = null;
let playbackTime = 0;
let flightMessage = "";
let flightBaseline = null;
let lastFlightFrame = null;

function stationaryWindow(frames) {
  if (frames.length !== restSamples) return null;
  const readings = [];
  for (const [index, sample] of frames.entries()) {
    const previous = frames[index - 1];
    if (!sample.accel_g || !sample.gyro_dps ||
        (previous && (sample.t_ms <= previous.t_ms || sample.t_ms - previous.t_ms > 250))) return null;
    readings.push({ accel: sample.accel_g, gyro: sample.gyro_dps });
  }
  const gyroBias = estimateGyroZero(readings, 12, 0.8);
  if (!gyroBias) return null;
  const restAccel = scale(readings.reduce((sum, reading) => plus(sum, reading.accel), [0, 0, 0]), 1 / restSamples);
  return { gyroBias, restAccel };
}

function restAttitude({ restAccel, forward, up }) {
  return levelAttitude(scale(boardVector(restAccel, forward, up), 1 / magnitude(restAccel)));
}

function resetFlightReference() {
  flightBaseline = null;
  lastFlightFrame = null;
}

function captureReady() {
  return source?.state === "streaming" && attitude && flightBaseline && lastFlightFrame &&
    latest().t_ms - lastFlightFrame.t_ms <= 350;
}

function flightAttitude(previous, last, frame, { forward, up, gyroBias }, dt) {
  const meanGyro = scale(plus(last.gyro_dps, frame.gyro_dps), 0.5);
  const rate = scale(boardVector(plus(meanGyro, scale(gyroBias, -1)), forward, up), 1 / degrees);
  const next = multiply(previous, rotationStep(rate, dt));
  return scale(next, 1 / magnitude(next));
}

function beginTrajectory(first, baseline, forward, up, startAttitude) {
  const calibration = { ...baseline, forward, up };
  const attitude = startAttitude ?? restAttitude(calibration);
  const session = {
    schema: 1, id: crypto.randomUUID(), source: first.source, started_at: new Date().toISOString(),
    calibration, gaps: 0, clipped: 0,
    samples: [{ ...first, position_m: [0, 0, 0], velocity_m_s: [0, 0, 0], attitude_q: attitude }],
    minimum_m: [0, 0, 0], maximum_m: [0, 0, 0],
  };
  const threshold = first.source === "simulation" ? 0 : coastThresholdG;
  return { session, restG: magnitude(baseline.restAccel), threshold, acceleration: [0, 0, 0], airborne: false };
}

const lerp = (a, b, fraction) => plus(scale(a, 1 - fraction), scale(b, fraction));

function interpolateAttitude(from, to, fraction) {
  if (!from || !to) return from;
  const blend = lerp(from, dot(from, to) < 0 ? scale(to, -1) : to, fraction);
  return scale(blend, 1 / magnitude(blend));
}

const trajectoryTime = (sample) => sample.trajectory_t_ms ?? sample.t_ms;

function addTrajectorySample(track, frame) {
  const { session, restG, threshold } = track;
  const { forward, up } = session.calibration;
  const last = session.samples.at(-1);
  const dt = (frame.t_ms - last.t_ms) / 1000;
  if (dt <= 0 || session.landed) return false;
  const gap = dt > 0.35 || (frame.sequence !== undefined && frame.sequence !== last.sequence + 1) ||
    !last.gyro_dps || !frame.gyro_dps || !frame.accel_g;
  const clipped = frame.accel_g?.some((value) => Math.abs(value) >= 3.995) ||
    frame.gyro_dps?.some((value) => Math.abs(value) >= 249.5);
  let orientation = last.attitude_q;
  let acceleration = [0, 0, 0];
  let velocity = last.velocity_m_s;
  if (gap) {
    session.gaps++;
  } else {
    // During motion the gyro tracks tilt. The accelerometer is reserved for translation.
    orientation = flightAttitude(orientation, last, frame, session.calibration, dt);
    const force = rotate(orientation, boardVector(frame.accel_g, forward, up));
    const linearG = plus(force, scale(vertical, -restG));
    if (magnitude(linearG) >= threshold) acceleration = scale(linearG, metresPerSecondSquared);
    velocity = plus(velocity, scale(plus(track.acceleration, acceleration), dt / 2));
  }
  if (clipped) session.clipped++;
  let position = plus(last.position_m, scale(plus(last.velocity_m_s, velocity), dt / 2));
  let crossingTime;
  if (track.airborne && position[2] <= 0) {
    const fraction = last.position_m[2] / (last.position_m[2] - position[2]);
    position = lerp(last.position_m, position, fraction);
    velocity = lerp(last.velocity_m_s, velocity, fraction);
    orientation = interpolateAttitude(last.attitude_q, orientation, fraction);
    crossingTime = Math.max(last.t_ms + 1, Math.round(last.t_ms + (frame.t_ms - last.t_ms) * fraction));
    session.landed = true;
    position[2] = 0;
  } else if (position[2] < 0) {
    // Before lift-off the ground supports the rocket and cancels downward motion.
    position[2] = 0;
    velocity = [velocity[0], velocity[1], 0];
    acceleration[2] = Math.max(0, acceleration[2]);
  }
  if (position[2] >= liftOffHeightM) track.airborne = true;
  track.acceleration = acceleration;
  session.samples.push({
    ...frame, position_m: position, velocity_m_s: velocity, attitude_q: orientation,
    ...(crossingTime === undefined ? {} : { trajectory_t_ms: crossingTime }),
    ...(gap ? { imu_gap: true } : {}), ...(clipped ? { imu_clipped: true } : {}),
  });
  session.minimum_m = position.map((value, axis) => Math.min(value, session.minimum_m[axis]));
  session.maximum_m = position.map((value, axis) => Math.max(value, session.maximum_m[axis]));
  return session.landed === true;
}

function flightDuration() {
  const samples = shownFlight?.samples;
  return samples ? trajectoryTime(samples.at(-1)) - samples[0].t_ms : 0;
}

function selectFlight(session) {
  stopPlayback();
  if (session?.calibration && !session.samples[0].attitude_q) {
    // Sessions saved before the rocket view can recover their pose from their raw gyroscope samples.
    let orientation = restAttitude(session.calibration);
    for (const [index, frame] of session.samples.entries()) {
      const previous = session.samples[index - 1];
      const dt = previous ? (frame.t_ms - previous.t_ms) / 1000 : 0;
      if (dt > 0 && dt <= 0.35 && previous.gyro_dps && frame.gyro_dps) {
        orientation = flightAttitude(orientation, previous, frame, session.calibration, dt);
      }
      frame.attitude_q = orientation;
    }
  }
  shownFlight = session;
  playbackTime = flightDuration();
}

function storeFlight(session, note = "") {
  session.ended_at = new Date().toISOString();
  session.note = session.landed ? "Landed at the starting ground level." : note;
  selectFlight(session);
  savedFlights.set(session.id, session);
  flightMessage = session.note || "Session saved in this browser.";
  try {
    localStorage.setItem(flightStorage + session.id, JSON.stringify(session));
  } catch {
    flightMessage = `${session.note ? session.note + " " : ""}Browser storage is unavailable or full. Export this session before closing the page.`;
  }
  updateFlightOptions();
}

function stopCapture(note = "") {
  if (!capture) return;
  const { session, previousFlight } = capture;
  capture = null;
  if (session.samples.length > 1) {
    storeFlight(session, note);
  } else {
    selectFlight(previousFlight);
    flightMessage = note || "Capture ended before another IMU sample arrived.";
  }
}

function captureFrame(frame) {
  if (frame.accel_g && frame.gyro_dps) lastFlightFrame = frame;
  if (!flightBaseline) flightBaseline = stationaryWindow(history.slice(-restSamples));
  if (!capture) return;
  if (addTrajectorySample(capture, frame)) stopCapture();
  else playbackTime = flightDuration();
}

function updateFlightOptions() {
  const select = $("flight-sessions");
  const sessions = [...savedFlights.values()].sort((a, b) => b.started_at.localeCompare(a.started_at));
  select.replaceChildren(new Option(sessions.length ? "Choose a session" : "No saved sessions", ""));
  for (const session of sessions) {
    const kind = session.source === "simulation" ? "Simulation" : "USB";
    select.add(new Option(`${flightDate.format(new Date(session.started_at))} · ${kind}`, session.id));
  }
  select.value = shownFlight?.id ?? "";
}

function renderFlightControls() {
  if ($("flight-panel").hidden) return;
  const live = source?.state === "streaming";
  const ready = captureReady();
  $("start-capture").disabled = !ready || !!capture || simulationPending;
  $("stop-capture").disabled = !capture;
  $("simulate-flight").disabled = !!capture || simulationPending;
  $("flight-sessions").disabled = !!capture || simulationPending || !savedFlights.size;
  $("export-flight").disabled = !shownFlight || !!capture;
  $("replay-flight").disabled = !shownFlight || !!capture;
  $("replay-flight").textContent = playback === null ? "Replay" : "Pause";
  const scrub = $("flight-time");
  scrub.max = flightDuration();
  scrub.disabled = !shownFlight || !!capture;
  const message = capture ? (capture.airborne ? "Airborne. Recording ends on return to ground."
    : "Recording from ground level. Waiting for lift-off.") : simulationPending ? "Loading synthetic IMU data…"
    : playback !== null ? "Replaying flight."
    : live && !ready ? "Hold the board still for about a second to initialise."
      : flightMessage || (ready ? "Ready to capture. The starting position and velocity are zero."
        : "Start a stream or run a simulated flight.");
  if ($("flight-status").textContent !== message) $("flight-status").textContent = message;
  const quality = [
    shownFlight?.gaps ? `Coasted through ${shownFlight.gaps} missing or delayed IMU intervals.` : "",
    shownFlight?.clipped ? `IMU range reached in ${shownFlight.clipped} samples.` : "",
  ].filter(Boolean).join(" ");
  $("flight-quality").hidden = !quality;
  $("flight-quality").textContent = quality;
  renderTrajectory();
}

function pathIndex(samples, time) {
  let low = 0;
  let high = samples.length - 1;
  while (low < high) {
    const middle = Math.ceil((low + high) / 2);
    if (trajectoryTime(samples[middle]) - samples[0].t_ms <= time) low = middle;
    else high = middle - 1;
  }
  return low;
}

function flightAtTime(samples, index, time) {
  const frame = samples[index];
  const next = samples[index + 1];
  if (!next) return frame;
  const from = trajectoryTime(frame);
  const fraction = clamp((samples[0].t_ms + time - from) / (trajectoryTime(next) - from), 0, 1);
  return {
    position_m: lerp(frame.position_m, next.position_m, fraction),
    velocity_m_s: frame.velocity_m_s && next.velocity_m_s && lerp(frame.velocity_m_s, next.velocity_m_s, fraction),
    attitude_q: interpolateAttitude(frame.attitude_q, next.attitude_q, fraction),
  };
}

function rocketFaces() {
  const segments = 8;
  const ring = (radius, length) => Array.from({ length: segments }, (_, i) => {
    const angle = i * 2 * Math.PI / segments;
    return [radius * Math.cos(angle), length, radius * Math.sin(angle)];
  });
  const base = ring(0.15, -0.47);
  const body = ring(0.15, 0.23);
  const faces = [{ vertices: base, color: "#536b7b" }];
  for (let i = 0; i < segments; i++) {
    const j = (i + 1) % segments;
    faces.push({ vertices: [base[i], base[j], body[j], body[i]], color: i < 4 ? "#d7e8ed" : "#94b2bf" });
    faces.push({ vertices: [body[i], body[j], [0, 0.59, 0]], color: i < 4 ? "#ffb86f" : "#cb7e4f" });
  }
  for (const [x, z] of [[1, 0], [0, 1], [-1, 0], [0, -1]]) {
    faces.push({
      vertices: [[0.13*x, -0.14, 0.13*z], [0.33*x, -0.47, 0.33*z], [0.33*x, -0.52, 0.33*z], [0.13*x, -0.47, 0.13*z]],
      color: "#73dfc3",
    });
  }
  return faces;
}

const rocketMesh = rocketFaces();

function drawFlightRocket(ctx, project, position, orientation, size) {
  const faces = rocketMesh.map(({ vertices, color }) => {
    const screen = vertices.map((vertex) => project(plus(position, scale(rotate(orientation, vertex), size))));
    const depth = screen.reduce((total, point) => total + point[2], 0) / screen.length;
    return { screen, color, depth };
  });
  ctx.lineWidth = 0.85;
  ctx.strokeStyle = "#273944";
  for (const { screen, color } of faces.sort((a, b) => a.depth - b.depth)) {
    ctx.beginPath();
    ctx.moveTo(screen[0][0], screen[0][1]);
    for (const [x, y] of screen.slice(1)) ctx.lineTo(x, y);
    ctx.closePath();
    ctx.fillStyle = color;
    ctx.fill();
    ctx.stroke();
  }
}

function renderTrajectory() {
  if ($("flight-panel").hidden) return;
  const { context: ctx, width, height } = prepareCanvas($("trajectory"));
  const samples = shownFlight?.samples;
  const index = samples ? pathIndex(samples, playbackTime) : 0;
  const current = samples ? flightAtTime(samples, index, playbackTime) : null;
  const point = current?.position_m;
  $("flight-time").value = playbackTime;
  $("flight-elapsed").textContent = `${number(playbackTime / 1000, 1)} / ${number(flightDuration() / 1000, 1)} s`;
  ["x", "y", "z"].forEach((axis, i) => { $("flight-" + axis).textContent = number(point?.[i], 2); });
  $("flight-speed").textContent = number(magnitude(current?.velocity_m_s), 2);

  const minimum = shownFlight?.minimum_m ?? [0, 0, 0];
  const maximum = shownFlight?.maximum_m ?? [0, 0, 0];
  const center = scale(plus(minimum, maximum), 0.5);
  const span = Math.max(0.2, ...maximum.map((value, axis) => value - minimum[axis]));
  const gridStep = 10 ** Math.floor(Math.log10(span));
  const halfGrid = span * 0.54;
  const az = flightCamera.azimuth;
  const el = flightCamera.elevation;
  const zoom = 0.62 * Math.min(width, height) / span;
  const project = ([x, y, z]) => {
    x -= center[0];
    y -= center[1];
    z -= center[2];
    const side = x * Math.cos(az) - y * Math.sin(az);
    const depth = x * Math.sin(az) + y * Math.cos(az);
    return [width / 2 + zoom * side, height / 2 - zoom * (depth * Math.sin(el) + z * Math.cos(el)),
      z * Math.sin(el) - depth * Math.cos(el)];
  };
  const projectPoint = (position) => project(position).slice(0, 2);
  function line(from, to, color) {
    ctx.strokeStyle = color;
    ctx.beginPath();
    ctx.moveTo(...projectPoint(from));
    ctx.lineTo(...projectPoint(to));
    ctx.stroke();
  }
  ctx.lineWidth = 1;
  const [cx, cy] = center;
  for (let i = -4; i <= 4; i++) {
    const tick = i * halfGrid / 4;
    line([cx + tick, cy - halfGrid, 0], [cx + tick, cy + halfGrid, 0], "#263845");
    line([cx - halfGrid, cy + tick, 0], [cx + halfGrid, cy + tick, 0], "#263845");
  }
  const axisLength = Math.min(gridStep, span * 0.42);
  ctx.font = "11px ui-monospace, monospace";
  for (const [axis, label] of ["X", "Y", "Up"].entries()) {
    const end = [0, 0, 0];
    end[axis] = axisLength;
    line([0, 0, 0], end, axisColors[axis]);
    ctx.fillStyle = axisColors[axis];
    const [x, y] = project(end);
    ctx.fillText(label, x + 4, y - 5);
  }
  if (!samples) return;

  function path(last, endpoint, color, width) {
    const stride = Math.max(1, Math.ceil(last / 1000));
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.lineJoin = "round";
    ctx.beginPath();
    ctx.moveTo(...projectPoint(samples[0].position_m));
    for (let i = stride; i < last; i += stride) ctx.lineTo(...projectPoint(samples[i].position_m));
    ctx.lineTo(...projectPoint(samples[last].position_m));
    ctx.lineTo(...projectPoint(endpoint));
    ctx.stroke();
  }
  path(samples.length - 1, samples.at(-1).position_m, "#536b7b", 1.5);
  path(index, point, "#73dfc3", 2.5);
  for (const [position, color, radius] of [[[0, 0, 0], "#ecf2f7", 3], [point, "#73dfc3", 4]]) {
    ctx.beginPath();
    ctx.fillStyle = color;
    ctx.arc(...projectPoint(position), radius, 0, 2 * Math.PI);
    ctx.fill();
  }
  if (current.attitude_q && zoom > 0) {
    const rocketPixels = clamp(Math.min(width, height) * 0.16, 30, 58);
    drawFlightRocket(ctx, project, point, current.attitude_q, rocketPixels / zoom);
  }
}

function stopPlayback() {
  if (playback !== null) cancelAnimationFrame(playback);
  playback = null;
}

function replayFlight() {
  if (playbackTime >= flightDuration()) playbackTime = 0;
  const start = performance.now() - playbackTime;
  function tick(now) {
    playbackTime = Math.min(flightDuration(), now - start);
    playback = playbackTime < flightDuration() ? requestAnimationFrame(tick) : null;
    if (playback === null) renderFlightControls();
    else renderTrajectory();
  }
  playback = requestAnimationFrame(tick);
  renderFlightControls();
}

async function simulateFlight() {
  simulationPending = true;
  renderFlightControls();
  try {
    const response = await fetch("/api/simulated-flight", { signal: AbortSignal.timeout(3000) });
    if (!response.ok) throw new Error(`Simulator returned ${response.status}`);
    const samples = await response.json();
    const baseline = stationaryWindow(samples.slice(0, restSamples));
    if (!baseline) throw new Error("No stationary start in simulated telemetry");
    const track = beginTrajectory(samples[0], baseline, "-X", "-Z");
    for (const sample of samples.slice(1)) {
      if (addTrajectorySample(track, sample)) break;
    }
    storeFlight(track.session);
    replayFlight();
  } catch (error) {
    flightMessage = error.message;
  } finally {
    simulationPending = false;
    renderFlightControls();
  }
}

function initFlightCapture() {
  try {
    for (const key of Object.keys(localStorage).filter((key) => key.startsWith(flightStorage))) {
      try {
        const session = JSON.parse(localStorage.getItem(key));
        if (session.schema === 1 && session.samples.length > 1) savedFlights.set(session.id, session);
      } catch {
        // An unreadable session should not prevent loading other sessions.
      }
    }
  } catch {
    flightMessage = "Browser storage is unavailable. Export sessions to keep them.";
  }
  updateFlightOptions();
  $("start-capture").addEventListener("click", () => {
    if (!captureReady()) return;
    capture = beginTrajectory(lastFlightFrame, flightBaseline, forwardAxis, upAxis, attitude);
    capture.previousFlight = shownFlight;
    selectFlight(capture.session);
    renderFlightControls();
  });
  $("stop-capture").addEventListener("click", () => {
    stopCapture();
    renderFlightControls();
  });
  $("simulate-flight").addEventListener("click", simulateFlight);
  $("flight-sessions").addEventListener("change", (event) => {
    selectFlight(savedFlights.get(event.target.value) ?? null);
    flightMessage = shownFlight?.note || "";
    renderFlightControls();
  });
  $("replay-flight").addEventListener("click", () => {
    if (playback === null) replayFlight();
    else { stopPlayback(); renderFlightControls(); }
  });
  $("flight-time").addEventListener("input", (event) => {
    stopPlayback();
    playbackTime = Number(event.target.value);
    renderFlightControls();
  });
  $("export-flight").addEventListener("click", () => {
    if (!shownFlight) return;
    const url = URL.createObjectURL(new Blob([JSON.stringify(shownFlight)], { type: "application/json" }));
    const link = document.createElement("a");
    link.href = url;
    link.download = `mercury-${shownFlight.source}-${shownFlight.started_at.replaceAll(":", "-")}.json`;
    link.hidden = true;
    document.body.append(link);
    link.click();
    link.remove();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  });
}
