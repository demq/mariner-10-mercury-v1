"use strict";

const flightStorage = "mercury-flight-session:";
const restSamples = 12;
const metresPerSecondSquared = 9.80665;
const flightDate = new Intl.DateTimeFormat(undefined, { dateStyle: "medium", timeStyle: "medium" });
const flightCamera = { azimuth: -0.58, elevation: 0.46 };
const savedFlights = new Map();
let capture = null;
let shownFlight = null;
let simulationPending = false;
let playback = null;
let playbackTime = 0;
let flightMessage = "";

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

function beginTrajectory(first, baseline, forward, up) {
  const { restAccel, gyroBias } = baseline;
  const restG = magnitude(restAccel);
  const startAttitude = levelAttitude(scale(boardVector(restAccel, forward, up), 1 / restG));
  const format = { forward, up, restAccel, gyroBias };
  const session = {
    schema: 1, id: crypto.randomUUID(), source: first.source, started_at: new Date().toISOString(),
    calibration: format, samples: [{ ...first, position_m: [0, 0, 0] }],
    minimum_m: [0, 0, 0], maximum_m: [0, 0, 0],
  };
  return { session, restG, attitude: startAttitude, velocity: [0, 0, 0], acceleration: [0, 0, 0] };
}

function addTrajectorySample(track, frame) {
  const { session, restG } = track;
  const { forward, up, gyroBias } = session.calibration;
  const last = session.samples.at(-1);
  const dt = (frame.t_ms - last.t_ms) / 1000;
  if (dt <= 0 || dt > 0.35 || (frame.sequence !== undefined && frame.sequence !== last.sequence + 1) ||
      !frame.accel_g || !frame.gyro_dps) return "Capture stopped at a gap in IMU data.";
  if (frame.accel_g.some((value) => Math.abs(value) >= 3.995) ||
      frame.gyro_dps.some((value) => Math.abs(value) >= 249.5)) return "Capture stopped at the IMU measurement limit.";

  // Integrate gyro rates during motion. Accelerometer tilt correction would absorb real acceleration.
  const meanGyro = scale(plus(last.gyro_dps, frame.gyro_dps), 0.5);
  const rate = scale(boardVector(plus(meanGyro, scale(gyroBias, -1)), forward, up), 1 / degrees);
  const nextAttitude = multiply(track.attitude, rotationStep(rate, dt));
  track.attitude = scale(nextAttitude, 1 / magnitude(nextAttitude));
  const force = rotate(track.attitude, boardVector(frame.accel_g, forward, up));
  const acceleration = scale(plus(force, scale(vertical, -restG)), metresPerSecondSquared);
  const velocity = plus(track.velocity, scale(plus(track.acceleration, acceleration), dt / 2));
  const position = plus(last.position_m, scale(plus(track.velocity, velocity), dt / 2));
  track.velocity = velocity;
  track.acceleration = acceleration;
  session.samples.push({ ...frame, position_m: position });
  session.minimum_m = position.map((value, axis) => Math.min(value, session.minimum_m[axis]));
  session.maximum_m = position.map((value, axis) => Math.max(value, session.maximum_m[axis]));
  return "";
}

function flightDuration() {
  const samples = shownFlight?.samples;
  return samples ? samples.at(-1).t_ms - samples[0].t_ms : 0;
}

function selectFlight(session) {
  stopPlayback();
  shownFlight = session;
  playbackTime = flightDuration();
}

function storeFlight(session, note = "") {
  session.ended_at = new Date().toISOString();
  session.note = note;
  selectFlight(session);
  savedFlights.set(session.id, session);
  flightMessage = note || "Session saved in this browser.";
  try {
    localStorage.setItem(flightStorage + session.id, JSON.stringify(session));
  } catch {
    flightMessage = `${note ? note + " " : ""}Browser storage is unavailable or full. Export this session before closing the page.`;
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
  if (!capture) return;
  const error = addTrajectorySample(capture, frame);
  if (error) stopCapture(error);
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
  const live = source?.state === "streaming";
  const ready = live && stationaryWindow(history.slice(-restSamples));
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
  const message = capture ? "Recording IMU trajectory…" : simulationPending ? "Loading synthetic IMU data…"
    : flightMessage || (ready ? "Board steady. Start capture before moving."
      : live ? "Hold the board still for about a second." : "Start a stream or run a simulated flight.");
  if ($("flight-status").textContent !== message) $("flight-status").textContent = message;
  renderTrajectory();
}

function pathIndex(samples, time) {
  let low = 0;
  let high = samples.length - 1;
  while (low < high) {
    const middle = Math.ceil((low + high) / 2);
    if (samples[middle].t_ms - samples[0].t_ms <= time) low = middle;
    else high = middle - 1;
  }
  return low;
}

function renderTrajectory() {
  const { context: ctx, width, height } = prepareCanvas($("trajectory"));
  const samples = shownFlight?.samples;
  const index = samples ? pathIndex(samples, playbackTime) : 0;
  const point = samples?.[index].position_m;
  $("flight-time").value = playbackTime;
  $("flight-elapsed").textContent = `${number(playbackTime / 1000, 1)} / ${number(flightDuration() / 1000, 1)} s`;
  ["x", "y", "z"].forEach((axis, i) => { $("flight-" + axis).textContent = number(point?.[i], 2); });

  const minimum = shownFlight?.minimum_m ?? [0, 0, 0];
  const maximum = shownFlight?.maximum_m ?? [0, 0, 0];
  const center = scale(plus(minimum, maximum), 0.5);
  const span = Math.max(0.2, ...maximum.map((value, axis) => value - minimum[axis]));
  const gridStep = 10 ** Math.floor(Math.log10(span));
  const halfGrid = span * 0.54;
  const az = flightCamera.azimuth;
  const el = flightCamera.elevation;
  const zoom = 0.62 * Math.min(width, height) / span;
  const project = (position) => {
    const [x, y, z] = plus(position, scale(center, -1));
    const side = x * Math.cos(az) - y * Math.sin(az);
    const depth = x * Math.sin(az) + y * Math.cos(az);
    return [width / 2 + zoom * side, height / 2 - zoom * (depth * Math.sin(el) + z * Math.cos(el))];
  };
  function line(from, to, color) {
    ctx.strokeStyle = color;
    ctx.beginPath();
    ctx.moveTo(...project(from));
    ctx.lineTo(...project(to));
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

  function path(last, color, width) {
    const stride = Math.max(1, Math.ceil(last / 1000));
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.lineJoin = "round";
    ctx.beginPath();
    ctx.moveTo(...project(samples[0].position_m));
    for (let i = stride; i < last; i += stride) ctx.lineTo(...project(samples[i].position_m));
    ctx.lineTo(...project(samples[last].position_m));
    ctx.stroke();
  }
  path(samples.length - 1, "#536b7b", 1.5);
  path(index, "#73dfc3", 2.5);
  for (const [position, color, radius] of [[[0, 0, 0], "#ecf2f7", 3], [point, "#73dfc3", 4]]) {
    ctx.beginPath();
    ctx.fillStyle = color;
    ctx.arc(...project(position), radius, 0, 2 * Math.PI);
    ctx.fill();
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
      const error = addTrajectorySample(track, sample);
      if (error) throw new Error(error);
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
    const baseline = stationaryWindow(history.slice(-restSamples));
    if (!baseline || source?.state !== "streaming") return;
    capture = beginTrajectory(latest(), baseline, forwardAxis, upAxis);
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
