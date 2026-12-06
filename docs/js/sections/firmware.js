// Firmware section. Tick timeline, state machine with the real LCD screens, controller charts and an odometry widget.
// The simulation below is exported so the System section can reuse it.

// Firmware simulation. A line by line port of the control code in firmware/src/main.c,
// firmware/src/constants.h and firmware/src/sensors/motor/motor.c, run at the real 100 Hz tick.
// Wheels are ideal: each wheel moves exactly at the speed its 8 bit PWM duty asks for.

export const FW = Object.freeze({
  F_CPU: 4000000,
  CONTROL_RATE_HZ: 100,
  WHEEL_DIAMETER_CM: 6.5,
  WHEEL_CENTER_SPACING_CM: 20.0,
  WHEEL_TOP_SPEED_CM_S: 20,
  INTERRUPTS_PER_WHEEL_ROTATION: 1220,
  LOCATION_TOLERANCE_CM: 0.5,
  HEADING_TOLERANCE_RADS: 0.1,
  SEEK_MIN_WHEEL_SPEED_CM_S: 2.0,
  ALIGN_ENTER_RAD: 0.26,
  STEERING_DEADBAND_RAD: 0.035,
  STEERING_MAX_OMEGA_RAD_S: 0.08,
  SEEK_Kp: 0.4,
  HEADING_KP: 0.8,
  SEEK_MAX_SPEED_CM_S: 4.0,
  SEEK_NAV_TOLERANCE_CM: 1.0,
  SEEK_TIMEOUT_CS: 4500,
  SEEK_STALL_WINDOW_CS: 150,
  SEEK_STALL_MIN_TICKS: 20,
  PUSH_Kp: 0.5,
  PUSH_MAX_SPEED_CM_S: 7.0,
  PUSH_MAX_TURN_SPEED_CM_S: 3.0,
  START: { x: 30, y: 32, heading: 0 },
});

export const OPS = ['WAITING', 'SEEKING', 'PUSHING'];
export const EVENT_NAMES = ['NONE', 'CAPTURE', 'RELEASE'];

// The GO_TO list the real app planner (docs/js/vendor/planner.js) returns for the example board
// in the site contract: push a 12 x 8 cm box from (60, 45) to (90, 70), starting at (30, 32).
export const EXAMPLE_ROUTE = [
  [42.5, 29.5, 0], [42.2, 30.17, 0], [46.81, 34.01, 1], [50.56, 37.13, 0], [54.31, 40.26, 0],
  [58.06, 43.38, 0], [61.81, 46.51, 0], [65.56, 49.63, 0], [69.31, 52.76, 0], [73.06, 55.88, 0],
  [76.81, 59.01, 2],
].map(([xCm, yCm, eventType]) => ({ xCm, yCm, eventType }));

const PI = Math.PI;
const HALF_TRACK = FW.WHEEL_CENTER_SPACING_CM / 2;
const CM_PER_COUNT = (PI * FW.WHEEL_DIAMETER_CM) / FW.INTERRUPTS_PER_WHEEL_ROTATION;
const PUSH_MIN_OMEGA = (2 * FW.SEEK_MIN_WHEEL_SPEED_CM_S) / FW.WHEEL_CENTER_SPACING_CM;
const PUSH_MAX_OMEGA = (2 * FW.PUSH_MAX_TURN_SPEED_CM_S) / FW.WHEEL_CENTER_SPACING_CM;

export const f32 = (v) => Math.fround(v);
export function wrapAngle(a) {
  let w = a % (2 * PI);
  if (w > PI) w -= 2 * PI;
  if (w < -PI) w += 2 * PI;
  return w;
}
const clamp = (v, lo, hi) => (v < lo ? lo : v > hi ? hi : v);
const copysign = (m, s) => (s < 0 || Object.is(s, -0) ? -Math.abs(m) : Math.abs(m));
const wheelSpeeds = (v, omega) => ({ l: v + omega * HALF_TRACK, r: v - omega * HALF_TRACK });

export const countsToCm = (n) => (n / FW.INTERRUPTS_PER_WHEEL_ROTATION) * (2 * PI * (FW.WHEEL_DIAMETER_CM / 2));
export function dutyFor(speed) {
  let duty = (Math.abs(speed) / FW.WHEEL_TOP_SPEED_CM_S) * 255;
  if (duty > 255) duty = 255;
  return Math.trunc(duty);
}

// update_state() in main.c. Positive heading is clockwise in the X right, Y down board frame.
export function odometryStep(pose, dL, dR) {
  const dC = (dL + dR) / 2;
  const dH = (dL - dR) / FW.WHEEL_CENTER_SPACING_CM;
  const mid = pose.heading + dH / 2;
  pose.x = f32(pose.x + dC * Math.cos(mid));
  pose.y = f32(pose.y + dC * Math.sin(mid));
  pose.heading = f32(wrapAngle(pose.heading + dH));
  return { dC, dH };
}

export function seekToTarget(pose, t, reverse, ctx) {
  const dx = t.xCm - pose.x;
  const dy = t.yCm - pose.y;
  const distance = Math.sqrt(dx * dx + dy * dy);
  const tolerance = t.eventType === 1 ? FW.LOCATION_TOLERANCE_CM : FW.SEEK_NAV_TOLERANCE_CM;
  if (distance <= tolerance) return wheelSpeeds(0, 0);
  const heading = Math.atan2(dy, dx) + (reverse ? PI : 0);
  const error = wrapAngle(heading - pose.heading);
  const abs = Math.abs(error);
  const minSpeed = Math.min(FW.SEEK_MAX_SPEED_CM_S, FW.SEEK_MIN_WHEEL_SPEED_CM_S + FW.STEERING_MAX_OMEGA_RAD_S * HALF_TRACK);
  if (ctx.aligning) {
    if (abs <= FW.HEADING_TOLERANCE_RADS) ctx.aligning = false;
  } else if (abs >= FW.ALIGN_ENTER_RAD) {
    ctx.aligning = true;
  }
  if (ctx.aligning) {
    const turn = clamp(FW.HEADING_KP * abs * HALF_TRACK, minSpeed, FW.SEEK_MAX_SPEED_CM_S);
    return wheelSpeeds(0, copysign(turn / HALF_TRACK, error));
  }
  const speed = clamp(FW.SEEK_Kp * distance, minSpeed, FW.SEEK_MAX_SPEED_CM_S);
  const v = reverse ? -speed : speed;
  const maxDelta = Math.max(0, Math.min(FW.STEERING_MAX_OMEGA_RAD_S * HALF_TRACK, Math.min(0.35 * speed, speed - FW.SEEK_MIN_WHEEL_SPEED_CM_S)));
  const steer = copysign(Math.max(0, abs - FW.STEERING_DEADBAND_RAD), error);
  const delta = clamp(FW.HEADING_KP * steer * HALF_TRACK, -maxDelta, maxDelta);
  const out = wheelSpeeds(v, delta / HALF_TRACK);
  const peak = Math.max(Math.abs(out.l), Math.abs(out.r));
  if (peak > FW.SEEK_MAX_SPEED_CM_S) {
    const s = FW.SEEK_MAX_SPEED_CM_S / peak;
    out.l *= s;
    out.r *= s;
  }
  return out;
}

export function pushToTarget(pose, t, ctx) {
  const dx = t.xCm - pose.x;
  const dy = t.yCm - pose.y;
  const distance = Math.sqrt(dx * dx + dy * dy);
  if (distance <= FW.LOCATION_TOLERANCE_CM) return wheelSpeeds(0, 0);
  const error = wrapAngle(Math.atan2(dy, dx) - pose.heading);
  const abs = Math.abs(error);
  const minSpeed = Math.min(FW.PUSH_MAX_SPEED_CM_S, FW.SEEK_MIN_WHEEL_SPEED_CM_S + FW.STEERING_MAX_OMEGA_RAD_S * HALF_TRACK);
  if (ctx.aligning) {
    if (abs <= FW.HEADING_TOLERANCE_RADS) ctx.aligning = false;
  } else if (abs >= FW.ALIGN_ENTER_RAD) {
    ctx.aligning = true;
  }
  if (ctx.aligning) {
    return wheelSpeeds(0, copysign(clamp(FW.PUSH_Kp * abs, PUSH_MIN_OMEGA, PUSH_MAX_OMEGA), error));
  }
  const speed = clamp(FW.PUSH_Kp * distance, minSpeed, FW.PUSH_MAX_SPEED_CM_S);
  const maxDelta = Math.max(0, Math.min(FW.STEERING_MAX_OMEGA_RAD_S * HALF_TRACK, Math.min(0.35 * speed, speed - FW.SEEK_MIN_WHEEL_SPEED_CM_S)));
  const steer = copysign(Math.max(0, abs - FW.STEERING_DEADBAND_RAD), error);
  const delta = clamp(FW.HEADING_KP * steer * HALF_TRACK, -maxDelta, maxDelta);
  const out = wheelSpeeds(speed, delta / HALF_TRACK);
  const peak = Math.max(out.l, out.r);
  if (peak > FW.PUSH_MAX_SPEED_CM_S) {
    const s = FW.PUSH_MAX_SPEED_CM_S / peak;
    out.l *= s;
    out.r *= s;
  }
  return out;
}

function chooseReverse(pose, op, t) {
  if (op === 2 || t.eventType === 1) return false;
  const dx = t.xCm - pose.x;
  const dy = t.yCm - pose.y;
  if (Math.sqrt(dx * dx + dy * dy) <= FW.LOCATION_TOLERANCE_CM) return false;
  const bearing = Math.atan2(dy, dx);
  return Math.abs(wrapAngle(bearing + PI - pose.heading)) < Math.abs(wrapAngle(bearing - pose.heading));
}

function telemetryGoal(pose, t, reverse) {
  const dx = t.xCm - pose.x;
  const dy = t.yCm - pose.y;
  const h = Math.sqrt(dx * dx + dy * dy) > FW.LOCATION_TOLERANCE_CM ? wrapAngle(Math.atan2(dy, dx) + (reverse ? PI : 0)) : pose.heading;
  return { xCm: t.xCm, yCm: t.yCm, headingRad: h };
}

// uart_publish_pose() in firmware/src/uart/uart.c: version 2, 34 bytes, XOR checksum over bytes 4 to 32.
export function encodePose({ sequence, x, y, heading, goal, goalIndex, op }) {
  const buf = new Uint8Array(34);
  const dv = new DataView(buf.buffer);
  buf.set([0xd6, 0x6d, 0x54, 0x02], 0);
  dv.setUint16(4, sequence & 0xffff, true);
  dv.setFloat32(6, x, true);
  dv.setFloat32(10, y, true);
  dv.setFloat32(14, heading, true);
  dv.setUint16(18, goal ? goalIndex : 0xffff, true);
  dv.setFloat32(20, goal ? goal.xCm : 0, true);
  dv.setFloat32(24, goal ? goal.yCm : 0, true);
  dv.setFloat32(28, goal ? goal.headingRad : 0, true);
  buf[32] = op;
  let c = 0;
  for (let i = 4; i < 33; i++) c ^= buf[i];
  buf[33] = c;
  return buf;
}

export function decodePose(buf) {
  const dv = new DataView(buf.buffer, buf.byteOffset, buf.byteLength);
  let c = 0;
  for (let i = 4; i < 33; i++) c ^= buf[i];
  const goalIndex = dv.getUint16(18, true);
  return {
    sequence: dv.getUint16(4, true),
    x: dv.getFloat32(6, true),
    y: dv.getFloat32(10, true),
    heading: dv.getFloat32(14, true),
    goalIndex,
    goal: goalIndex === 0xffff ? null : { xCm: dv.getFloat32(20, true), yCm: dv.getFloat32(24, true), headingRad: dv.getFloat32(28, true) },
    op: buf[32],
    checksumOk: c === buf[33],
  };
}

// The route packet the ESP32 writes to Serial1 (WebServer.ino handleCommands): A5 5A C3 3D, uint16 count, 9 bytes per command.
export function encodeRoute(commands) {
  const buf = new Uint8Array(6 + 9 * commands.length);
  const dv = new DataView(buf.buffer);
  buf.set([0xa5, 0x5a, 0xc3, 0x3d], 0);
  dv.setUint16(4, commands.length, true);
  commands.forEach((c, i) => {
    const o = 6 + 9 * i;
    dv.setFloat32(o, c.xCm, true);
    dv.setFloat32(o + 4, c.yCm, true);
    buf[o + 8] = c.eventType;
  });
  return buf;
}

/**
 * createFirmwareSim({ route, idleMs, onEvent })
 * Runs the main.c loop one 10 ms tick at a time. Call advance(ms) from a frame loop.
 * Events: { type: 'route' }, { type: 'state', op, prev }, { type: 'telemetry', bytes, packet }, { type: 'done' }.
 */
export function createFirmwareSim({ route = EXAMPLE_ROUTE, idleTicks = 150, endTicks = 300, onEvent = () => {} } = {}) {
  const s = {};
  function reset() {
    s.pose = { x: f32(FW.START.x), y: f32(FW.START.y), heading: f32(FW.START.heading) };
    s.op = 0;
    s.timeCs = 0;
    s.seq = 0;
    s.path = [];
    s.next = 0;
    s.cmd = null;
    s.acc = [0, 0];
    s.vel = [0, 0];
    s.duty = [0, 0];
    s.counts = [0, 0];
    s.idle = idleTicks;
    s.ended = false;
    s.trail = [{ x: s.pose.x, y: s.pose.y }];
    s.lastSpeeds = { l: 0, r: 0 };
    s.error = 0;
    s.aligning = false;
    s.shown = 0;
  }
  reset();

  const emit = (e) => onEvent(e, s);
  function publish(goal, index) {
    const packet = { sequence: s.seq, x: s.pose.x, y: s.pose.y, heading: s.pose.heading, goal, goalIndex: index, op: s.op };
    s.seq = (s.seq + 1) & 0xffff;
    emit({ type: 'telemetry', bytes: encodePose(packet), packet });
  }
  function setOp(op) {
    s.op = op;
  }
  // lcd_show_state() at the top of the main loop: the screen, and this event, change only between commands.
  function lcdShow() {
    if (s.op === s.shown) return;
    const prev = s.shown;
    s.shown = s.op;
    emit({ type: 'state', op: s.op, prev });
  }
  function setMotors(l, r) {
    s.lastSpeeds = { l, r };
    s.duty = [dutyFor(l), dutyFor(r)];
    s.vel = [Math.sign(l) * (s.duty[0] / 255) * FW.WHEEL_TOP_SPEED_CM_S, Math.sign(r) * (s.duty[1] / 255) * FW.WHEEL_TOP_SPEED_CM_S];
  }

  // The top of the while (1) loop in main(), run between commands.
  function dispatch() {
    lcdShow();
    if (s.op === 0) {
      if (s.ended) return false;
      if (s.idle > 0) return false;
      s.path = route.slice();
      s.next = 0;
      emit({ type: 'route' });
      setOp(s.path.length ? 1 : 0);
      publish(null, 0);
      return true;
    }
    const command = s.path[s.next];
    if (!command) {
      setOp(0);
      return true;
    }
    const reverse = s.op === 1 ? chooseReverse(s.pose, s.op, command) : false;
    s.cmd = { command, index: s.next, reverse, aligning: true, started: s.timeCs, stallStart: s.timeCs, lastTel: s.timeCs, movement: 0, push: s.op === 2 };
    publish(telemetryGoal(s.pose, command, reverse), s.next);
    return true;
  }

  function finishCommand(reached) {
    const c = s.cmd;
    setMotors(0, 0);
    publish(telemetryGoal(s.pose, c.command, c.reverse), c.index);
    s.cmd = null;
    if (!c.push && !reached) {
      s.next = s.path.length;
      setOp(0);
      publish(null, 0);
      lcdShow();
      return;
    }
    s.next++;
    if (!c.push && c.command.eventType === 1) setOp(2);
    if (c.push && c.command.eventType === 2) setOp(1);
    if (s.next >= s.path.length) setOp(0);
    lcdShow();
    if (s.op === 0) {
      publish(null, 0);
      s.ended = true;
      s.idle = endTicks;
      emit({ type: 'done' });
    }
  }

  function tick() {
    s.timeCs = (s.timeCs + 1) & 0xffff;
    // Wheels turn for one tick and the encoder ISRs count edges.
    for (let w = 0; w < 2; w++) {
      s.acc[w] += (s.vel[w] / FW.CONTROL_RATE_HZ) / CM_PER_COUNT;
      const n = Math.trunc(s.acc[w]);
      s.acc[w] -= n;
      s.counts[w] = n;
    }
    if (!s.cmd) {
      if (s.idle > 0) s.idle--;
      if (s.op === 0 && s.ended && s.idle === 0) {
        reset();
        emit({ type: 'reset' });
        return;
      }
      if (s.op === 0 && s.idle > 0) return;
      let guard = 0;
      while (!s.cmd && guard++ < 4 && dispatch()) { /* run the loop until a command starts */ }
      return;
    }
    const c = s.cmd;
    const [left, right] = s.counts;
    odometryStep(s.pose, countsToCm(left), countsToCm(right));
    c.movement += Math.abs(left) + Math.abs(right);
    if (s.timeCs % 2 === 0) s.trail.push({ x: s.pose.x, y: s.pose.y });
    if (s.trail.length > 1600) s.trail.shift();
    const speeds = c.push ? pushToTarget(s.pose, c.command, c) : seekToTarget(s.pose, c.command, c.reverse, c);
    s.aligning = c.aligning;
    if (!c.push) {
      if (speeds.l === 0 && speeds.r === 0) return finishCommand(true);
      if (((s.timeCs - c.started) & 0xffff) >= FW.SEEK_TIMEOUT_CS) return finishCommand(false);
      if (((s.timeCs - c.stallStart) & 0xffff) >= FW.SEEK_STALL_WINDOW_CS) {
        if (c.movement < FW.SEEK_STALL_MIN_TICKS) return finishCommand(false);
        c.movement = 0;
        c.stallStart = s.timeCs;
      }
      setMotors(speeds.l, speeds.r);
      if (((s.timeCs - c.lastTel) & 0xffff) >= 20) {
        c.lastTel = s.timeCs;
        publish(telemetryGoal(s.pose, c.command, c.reverse), c.index);
      }
    } else {
      setMotors(speeds.l, speeds.r);
      if (s.timeCs % 20 === 0) publish(telemetryGoal(s.pose, c.command, false), c.index);
      if (speeds.l === 0 && speeds.r === 0) return finishCommand(true);
    }
  }

  let carry = 0;
  return {
    state: s,
    reset() {
      reset();
      carry = 0;
      emit({ type: 'reset' });
    },
    tick,
    advance(ms) {
      carry += Math.min(ms, 250);
      let n = 0;
      while (carry >= 10) {
        carry -= 10;
        tick();
        n++;
      }
      return n;
    },
  };
}

// == section mount ==

const STATE_KEYS = ['waiting', 'seeking', 'pushing'];
const STATE_RGB = ['79, 195, 255', '255, 79, 154', '107, 227, 138'];
const STATE_HEX = ['#4fc3ff', '#ff4f9a', '#6be38a'];

function whenVisible(el, cb, margin = '10% 0px') {
  const io = new IntersectionObserver((entries) => cb(entries.some((e) => e.isIntersecting)), { rootMargin: margin });
  io.observe(el);
  return () => io.disconnect();
}

function fitCanvas(canvas) {
  const dpr = Math.min(2, window.devicePixelRatio || 1);
  const r = canvas.getBoundingClientRect();
  const w = Math.max(1, Math.round(r.width * dpr));
  const h = Math.max(1, Math.round(r.height * dpr));
  if (canvas.width !== w || canvas.height !== h) {
    canvas.width = w;
    canvas.height = h;
  }
  return { w, h, dpr, cssW: r.width, cssH: r.height };
}

// Draws the 120 x 100 cm board. view = { x0, y0, x1, y1 } in cm, returns the cm to px transform.
function drawBoard(ctx2d, size, view) {
  const s = Math.min(size.w / (view.x1 - view.x0), size.h / (view.y1 - view.y0));
  const ox = (size.w - s * (view.x1 - view.x0)) / 2 - view.x0 * s;
  const oy = (size.h - s * (view.y1 - view.y0)) / 2 - view.y0 * s;
  const c = ctx2d;
  c.setTransform(1, 0, 0, 1, 0, 0);
  c.clearRect(0, 0, size.w, size.h);
  c.setTransform(s, 0, 0, s, ox, oy);
  c.fillStyle = 'rgba(255,255,255,0.025)';
  c.fillRect(0, 0, 120, 100);
  c.lineWidth = 1 / s;
  c.strokeStyle = 'rgba(255,255,255,0.05)';
  c.beginPath();
  for (let x = 10; x < 120; x += 10) { c.moveTo(x, 0); c.lineTo(x, 100); }
  for (let y = 10; y < 100; y += 10) { c.moveTo(0, y); c.lineTo(120, y); }
  c.stroke();
  c.strokeStyle = 'rgba(255,255,255,0.18)';
  c.strokeRect(0, 0, 120, 100);
  // Corner tape: blue on three corners, red at (120, 100)
  const tape = (x, y, dx, dy, color) => {
    c.fillStyle = color;
    c.fillRect(x, y, 6 * dx, 1.6 * dy);
    c.fillRect(x, y, 1.6 * dx, 6 * dy);
  };
  tape(0, 0, 1, 1, 'rgba(79,195,255,0.8)');
  tape(120, 0, -1, 1, 'rgba(79,195,255,0.8)');
  tape(0, 100, 1, -1, 'rgba(79,195,255,0.8)');
  tape(120, 100, -1, -1, 'rgba(255,79,154,0.9)');
  return { s, ox, oy };
}

// The same top view glyph as the How section (partials/how.html, .how-bot): the white printed shell, the round cap,
// the grille and the LCD window at the front right, the two wheel covers and the plow with its angled wings.
// The glyph is drawn in half cm units (24 cm across the covers is 48 units), around the axle midpoint, with +x
// forward and +y to the robot's right, like the planner footprint. accent colors the LCD for the current state.
const GRILLE = [[3.4, 6.6], [4.6, 6.6], [2.8, 7.6], [4, 7.6], [5.2, 7.6], [3.4, 8.6], [4.6, 8.6]];

function drawRobot(c, x, y, heading, s, accent = '#4fc3ff') {
  const k = 0.5;
  const px = 1 / (s * k); // one CSS pixel in glyph units
  c.save();
  c.translate(x, y);
  c.rotate(heading);
  c.scale(k, k);

  const shadow = c.createRadialGradient(1, 0, 0, 1, 0, 30);
  shadow.addColorStop(0, 'rgba(0,0,0,0.55)');
  shadow.addColorStop(1, 'rgba(0,0,0,0)');
  c.fillStyle = shadow;
  c.beginPath();
  c.ellipse(1, 0, 30, 29, 0, 0, Math.PI * 2);
  c.fill();

  // Wheel covers
  c.fillStyle = '#c9cbc8';
  c.strokeStyle = 'rgba(255,255,255,0.55)';
  c.lineWidth = Math.max(0.6, 0.8 * px);
  for (const cy of [-24, 17.4]) {
    c.beginPath();
    c.roundRect(-7.7, cy, 15.4, 6.6, 2.6);
    c.fill();
    c.stroke();
  }

  // Plow: flat center plate with the two wings angled forward, in the team gradient
  const blade = c.createLinearGradient(0, -21, 0, 21);
  blade.addColorStop(0, '#ff4f9a');
  blade.addColorStop(0.5, '#4fc3ff');
  blade.addColorStop(1, '#6be38a');
  c.strokeStyle = blade;
  c.lineWidth = Math.max(2.6, 2.2 * px);
  c.lineCap = 'round';
  c.lineJoin = 'round';
  c.beginPath();
  c.moveTo(23, -21);
  c.lineTo(20.5, -15);
  c.lineTo(20.5, 15);
  c.lineTo(23, 21);
  c.stroke();

  // Shell
  c.fillStyle = '#dcddda';
  c.strokeStyle = '#f5f5f2';
  c.lineWidth = Math.max(0.8, px);
  c.beginPath();
  c.roundRect(-17.1, -17.8, 35.6, 35.6, 2.2);
  c.fill();
  c.stroke();

  // Round cap in the middle
  c.fillStyle = '#e6e7e4';
  c.strokeStyle = 'rgba(7,8,11,0.28)';
  c.lineWidth = Math.max(0.6, 0.8 * px);
  c.beginPath();
  c.arc(0, 0, 2.4, 0, Math.PI * 2);
  c.fill();
  c.stroke();

  // Grille
  c.fillStyle = 'rgba(7,8,11,0.5)';
  for (const [gx, gy] of GRILLE) {
    c.beginPath();
    c.arc(gx, gy, 0.45, 0, Math.PI * 2);
    c.fill();
  }

  // LCD window, lit in the state color
  c.fillStyle = '#eeeeeb';
  c.strokeStyle = 'rgba(7,8,11,0.2)';
  c.lineWidth = Math.max(0.6, 0.8 * px);
  c.beginPath();
  c.roundRect(5.1, 8.6, 10.2, 8.2, 1.2);
  c.fill();
  c.stroke();
  c.shadowColor = accent;
  c.shadowBlur = 6;
  c.fillStyle = accent;
  c.beginPath();
  c.roundRect(6.5, 9.6, 7.4, 6, 0.5);
  c.fill();
  c.restore();
}

function drawTrail(c, trail, s, color) {
  if (trail.length < 2) return;
  c.strokeStyle = color;
  c.lineWidth = 1.6 / s;
  c.lineJoin = 'round';
  c.lineCap = 'round';
  c.beginPath();
  let pen = false;
  for (const p of trail) {
    if (!p) { pen = false; continue; }
    if (!pen) c.moveTo(p.x, p.y);
    else c.lineTo(p.x, p.y);
    pen = true;
  }
  c.stroke();
}

function setupTick(root, ctx, cleanups) {
  const panel = root.querySelector('[data-fw-tick]');
  if (!panel) return;
  const lane = panel.querySelector('.fw-lane');
  const head = panel.querySelector('[data-fw-playhead]');
  const blocks = [...panel.querySelectorAll('.fw-block')].map((el) => ({
    el,
    step: +el.dataset.step,
    x: parseFloat(el.style.getPropertyValue('--x')) / 100,
    w: parseFloat(el.style.getPropertyValue('--w')) / 100,
  }));
  const steps = Object.fromEntries([...panel.querySelectorAll('.fw-step')].map((el) => [el.dataset.step, el]));
  const dots = [...panel.querySelectorAll('.fw-dot')];
  const tickN = panel.querySelector('[data-fw-tickn]');
  const btn = panel.querySelector('[data-fw-tick-play]');
  const slow = panel.querySelector('[data-fw-slow]');
  const TICK_MS = 250;
  let playing = !ctx.reducedMotion;
  let visible = false;
  let raf = 0;
  let t = 0;
  let last = 0;
  let shownTick = -1;

  function render() {
    const tick = Math.floor(t / TICK_MS);
    const n = (tick % 20) + 1;
    const frac = (t % TICK_MS) / TICK_MS;
    const due = n === 20;
    head.style.transform = `translateX(${(frac * lane.clientWidth).toFixed(1)}px)`;
    for (const b of blocks) {
      if (b.step === 5) b.el.classList.toggle('is-due', due);
      const lit = frac >= b.x && frac <= b.x + b.w + 0.01 && (b.step !== 5 || due);
      b.el.classList.toggle('is-lit', lit);
      steps[b.step]?.classList.toggle('is-lit', lit);
    }
    if (n !== shownTick) {
      shownTick = n;
      tickN.textContent = String(n);
      dots.forEach((d, i) => d.classList.toggle('is-on', i < n));
    }
  }
  function frame(now) {
    raf = 0;
    t += Math.min(64, now - last);
    last = now;
    render();
    if (playing && visible) raf = requestAnimationFrame(frame);
  }
  function kick() {
    if (playing && visible && !raf) {
      last = performance.now();
      raf = requestAnimationFrame(frame);
    }
  }
  function setPlaying(p) {
    playing = p;
    panel.classList.toggle('is-anim', true);
    btn.dataset.state = p ? 'playing' : 'paused';
    btn.querySelector('[data-label]').textContent = p ? 'Pause' : 'Play';
    btn.setAttribute('aria-label', p ? 'Pause the tick animation' : 'Play the tick animation');
    kick();
  }
  btn.hidden = false;
  slow.hidden = false;
  btn.addEventListener('click', () => setPlaying(!playing));
  cleanups.push(whenVisible(panel, (v) => { visible = v; kick(); }));
  cleanups.push(() => cancelAnimationFrame(raf));
  if (ctx.reducedMotion) {
    // A still frame on the 20th tick, with the pose step showing.
    t = 19 * TICK_MS + TICK_MS * 0.45;
    panel.classList.add('is-anim');
    render();
    setPlaying(false);
  } else {
    setPlaying(true);
  }
}

function setupStates(root, ctx, cleanups) {
  const panel = root.querySelector('[data-fw-states]');
  if (!panel) return;
  const buttons = [...panel.querySelectorAll('.fw-state')];
  const edges = [...panel.querySelectorAll('.fw-edge')];
  const infos = [...panel.querySelectorAll('.fw-info')];
  const lcd = panel.querySelector('[data-fw-lcd]');
  const glass = lcd.querySelector('.fw-lcd__glass');
  const imgA = lcd.querySelector('[data-fw-lcd-img]');
  const run = panel.querySelector('[data-fw-run]');
  const statusEl = panel.querySelector('[data-fw-status]');
  const followBtn = panel.querySelector('[data-fw-follow]');
  const mapCanvas = panel.querySelector('[data-fw-map]');
  const alts = infos.map((_, i) => (i === 0 ? imgA.alt : ''));
  const altFor = (op) => [imgA.alt, 'Pixel art of Blossom searching the grass with a magnifying glass on a pink background, with the word SEEKING above her.', 'Pixel art of Buttercup on a cliff pushing Mojo Jojo off the edge on a green background, with the word PUSHING above them.'][op] || alts[op];
  const srcFor = (op) => new URL(`assets/lcd/${STATE_KEYS[op]}.png`, ctx.base).href;
  // Preload the three screens and make a second image for the crossfade.
  STATE_KEYS.forEach((_, i) => { const im = new Image(); im.src = srcFor(i); });
  const imgB = imgA.cloneNode(false);
  imgB.classList.remove('is-on');
  imgB.removeAttribute('data-fw-lcd-img');
  imgB.alt = '';
  glass.appendChild(imgB);
  let front = imgA;
  let shown = 0;
  let follow = !ctx.reducedMotion;
  let simOp = 0;
  let pinned = null;
  let edgeTimer = 0;

  function show(op) {
    if (op === shown) return;
    shown = op;
    const back = front === imgA ? imgB : imgA;
    back.src = srcFor(op);
    back.alt = altFor(op);
    front.alt = '';
    back.classList.add('is-on');
    front.classList.remove('is-on');
    front = back;
    lcd.style.setProperty('--state-rgb', STATE_RGB[op]);
    infos.forEach((el) => { el.hidden = +el.dataset.info !== op; });
    buttons.forEach((b) => b.setAttribute('aria-pressed', String(+b.dataset.state === op)));
  }
  function markCurrent() {
    buttons.forEach((b) => b.classList.toggle('is-current', follow && +b.dataset.state === simOp));
  }
  function lightEdge(from, to) {
    edges.forEach((e) => e.classList.toggle('is-on', e.dataset.edge === `${from}-${to}`));
    clearTimeout(edgeTimer);
    edgeTimer = setTimeout(() => edges.forEach((e) => e.classList.remove('is-on')), 2400);
  }

  buttons.forEach((b) => {
    const op = +b.dataset.state;
    b.addEventListener('click', () => {
      pinned = op;
      follow = false;
      followBtn.hidden = !simRunning;
      show(op);
      markCurrent();
    });
    b.addEventListener('pointerenter', (e) => { if (e.pointerType === 'mouse') show(op); });
    b.addEventListener('pointerleave', (e) => { if (e.pointerType === 'mouse') show(follow ? simOp : (pinned ?? op)); });
  });

  // == simulated run ==
  let simRunning = false;
  const route = EXAMPLE_ROUTE;
  const box = { x: 60, y: 45, w: 12, h: 8, rot: 0, offset: null };
  function resetBox() {
    box.x = 60;
    box.y = 45;
    box.rot = 0;
    box.offset = null;
  }
  const sim = createFirmwareSim({
    onEvent: (e, s) => {
      if (e.type === 'state') {
        simOp = e.op;
        if (e.op === 2) {
          const dx = box.x - s.pose.x;
          const dy = box.y - s.pose.y;
          box.offset = { r: Math.hypot(dx, dy), a: Math.atan2(dy, dx) - s.pose.heading, h0: s.pose.heading, rot0: box.rot };
        } else {
          box.offset = null;
        }
        lightEdge(e.prev, e.op);
        if (follow) show(e.op);
        markCurrent();
      } else if (e.type === 'reset') {
        simOp = 0;
        resetBox();
        if (follow) show(0);
        markCurrent();
      }
    },
  });

  function drawMap() {
    const size = fitCanvas(mapCanvas);
    const c = mapCanvas.getContext('2d');
    const { s } = drawBoard(c, size, { x0: -2, y0: -2, x1: 122, y1: 102 });
    const st = sim.state;
    // Planned targets
    c.strokeStyle = 'rgba(255,255,255,0.16)';
    c.setLineDash([1.2, 1.6]);
    c.lineWidth = 1 / s;
    c.beginPath();
    c.moveTo(FW.START.x, FW.START.y);
    route.forEach((p) => c.lineTo(p.xCm, p.yCm));
    c.stroke();
    c.setLineDash([]);
    route.forEach((p, i) => {
      c.fillStyle = p.eventType === 1 ? '#ff4f9a' : p.eventType === 2 ? '#6be38a' : i < st.next ? 'rgba(255,255,255,0.55)' : 'rgba(255,255,255,0.3)';
      c.beginPath();
      c.arc(p.xCm, p.yCm, p.eventType ? 1.3 : 0.8, 0, Math.PI * 2);
      c.fill();
    });
    // Box goal outline
    c.strokeStyle = 'rgba(107,227,138,0.35)';
    c.setLineDash([1.5, 1.5]);
    c.strokeRect(90 - 6, 70 - 4, 12, 8);
    c.setLineDash([]);
    drawTrail(c, st.trail, s, `rgba(${STATE_RGB[st.op]},0.75)`);
    // The pushed box rides with the robot while PUSHING
    if (box.offset) {
      const h = st.pose.heading;
      box.x = st.pose.x + box.offset.r * Math.cos(box.offset.a + h);
      box.y = st.pose.y + box.offset.r * Math.sin(box.offset.a + h);
      box.rot = box.offset.rot0 + (h - box.offset.h0);
    }
    c.save();
    c.translate(box.x, box.y);
    c.rotate(box.rot);
    c.fillStyle = 'rgba(10,132,255,0.35)';
    c.strokeStyle = '#0A84FF';
    c.lineWidth = 1.2 / s;
    c.fillRect(-box.w / 2, -box.h / 2, box.w, box.h);
    c.strokeRect(-box.w / 2, -box.h / 2, box.w, box.h);
    c.restore();
    drawRobot(c, st.pose.x, st.pose.y, st.pose.heading, s, STATE_HEX[st.op]);
  }

  let lastStatus = 0;
  function updateStatus(force) {
    const now = performance.now();
    if (!force && now - lastStatus < 120) return;
    lastStatus = now;
    const st = sim.state;
    const cmd = st.cmd ? st.cmd.index + 1 : Math.min(st.next, route.length);
    const v = (st.vel[0] + st.vel[1]) / 2;
    const what = st.op === 0 ? (st.ended ? 'route done' : 'waiting for a route') : `command ${cmd} of ${route.length}${st.cmd && st.cmd.aligning ? ', turning' : ''}`;
    statusEl.textContent = `t ${(st.timeCs / 100).toFixed(1)} s  ${OPS[st.op]}  ${what}\nx ${st.pose.x.toFixed(1)}  y ${st.pose.y.toFixed(1)}  hdg ${st.pose.heading.toFixed(2)}  v ${v.toFixed(1)} cm/s`;
  }

  run.hidden = false;
  const runHead = run.querySelector('.fw-run__head');
  const playBtn = document.createElement('button');
  playBtn.type = 'button';
  playBtn.className = 'btn btn--ghost btn--sm';
  runHead.querySelector('.tag').after(playBtn);
  let playing = !ctx.reducedMotion;
  let visible = false;
  let raf = 0;
  let last = 0;
  function frame(now) {
    raf = 0;
    sim.advance(now - last);
    last = now;
    drawMap();
    updateStatus();
    if (playing && visible) raf = requestAnimationFrame(frame);
  }
  function kick() {
    if (playing && visible && !raf) {
      last = performance.now();
      raf = requestAnimationFrame(frame);
    }
  }
  function setPlaying(p) {
    playing = p;
    simRunning = p;
    playBtn.textContent = p ? 'Pause' : 'Play';
    playBtn.setAttribute('aria-label', p ? 'Pause the simulated run' : 'Play the simulated run');
    if (p) {
      kick();
      if (!follow) followBtn.hidden = false;
    }
  }
  playBtn.addEventListener('click', () => setPlaying(!playing));
  followBtn.addEventListener('click', () => {
    follow = true;
    pinned = null;
    followBtn.hidden = true;
    show(simOp);
    markCurrent();
    buttons[simOp]?.focus({ preventScroll: true });
  });
  cleanups.push(whenVisible(panel, (v) => {
    visible = v;
    if (v) drawMap();
    kick();
  }));
  const ro = new ResizeObserver(() => drawMap());
  ro.observe(mapCanvas);
  cleanups.push(() => ro.disconnect(), () => cancelAnimationFrame(raf), () => clearTimeout(edgeTimer));

  if (ctx.reducedMotion) {
    // Still frame: the moment the robot reaches the CAPTURE target.
    for (let i = 0; i < 6000 && sim.state.op !== 2; i++) sim.tick();
    follow = false;
    show(0);
    clearTimeout(edgeTimer);
    edges.forEach((e) => e.classList.remove('is-on'));
    drawMap();
    updateStatus(true);
    setPlaying(false);
  } else {
    sim.reset();
    drawMap();
    updateStatus(true);
    setPlaying(true);
  }
}

function setupSpeedChart(root) {
  const svgEl = root.querySelector('[data-fw-speed]');
  if (!svgEl) return;
  const hit = svgEl.querySelector('[data-hit]');
  const cursor = svgEl.querySelector('[data-cursor]');
  const line = cursor.querySelector('line');
  const dots = { seek: cursor.querySelector('[data-dot="seek"]'), push: cursor.querySelector('[data-dot="push"]') };
  const read = root.querySelector('[data-fw-speed-read]');
  const x0 = +hit.getAttribute('x');
  const w = +hit.getAttribute('width');
  const y0 = +hit.getAttribute('y');
  const h = +hit.getAttribute('height');
  const minSpeed = Math.min(FW.SEEK_MAX_SPEED_CM_S, FW.SEEK_MIN_WHEEL_SPEED_CM_S + FW.STEERING_MAX_OMEGA_RAD_S * FW.WHEEL_CENTER_SPACING_CM / 2);
  const seek = (d) => Math.min(FW.SEEK_MAX_SPEED_CM_S, Math.max(minSpeed, FW.SEEK_Kp * d));
  const push = (d) => Math.min(FW.PUSH_MAX_SPEED_CM_S, Math.max(minSpeed, FW.PUSH_Kp * d));
  const yOf = (v) => y0 + h - (v / 8) * h;
  function move(e) {
    const pt = svgEl.createSVGPoint();
    pt.x = e.clientX;
    pt.y = e.clientY;
    const p = pt.matrixTransform(svgEl.getScreenCTM().inverse());
    const d = Math.max(0, Math.min(16, ((p.x - x0) / w) * 16));
    const x = x0 + (d / 16) * w;
    line.setAttribute('x1', x);
    line.setAttribute('x2', x);
    dots.seek.setAttribute('cx', x);
    dots.seek.setAttribute('cy', yOf(seek(d)));
    dots.push.setAttribute('cx', x);
    dots.push.setAttribute('cy', yOf(push(d)));
    cursor.setAttribute('opacity', '1');
    read.textContent = `${d.toFixed(1)} cm away: seek ${seek(d).toFixed(2)} cm/s, push ${push(d).toFixed(2)} cm/s`;
  }
  hit.addEventListener('pointermove', move);
  hit.addEventListener('pointerdown', move);
  hit.addEventListener('pointerleave', () => cursor.setAttribute('opacity', '0'));
}

function setupDrive(root, ctx, cleanups) {
  const panel = root.querySelector('[data-fw-drive]');
  if (!panel) return;
  const canvas = panel.querySelector('[data-fw-drive-canvas]');
  const inputs = { l: panel.querySelector('[data-fw-wheel="l"]'), r: panel.querySelector('[data-fw-wheel="r"]') };
  const outs = { l: panel.querySelector('[data-fw-out="l"]'), r: panel.querySelector('[data-fw-out="r"]') };
  const reads = Object.fromEntries([...panel.querySelectorAll('[data-fw-r]')].map((el) => [el.dataset.fwR, el]));
  const presets = [...panel.querySelectorAll('[data-preset]')];
  const CM_PER_COUNT = (Math.PI * FW.WHEEL_DIAMETER_CM) / FW.INTERRUPTS_PER_WHEEL_ROTATION;
  const PRESETS = { straight: [4, 4], arc: [4, 2], spin: [3, -3], stop: [0, 0] };
  const st = {};
  function reset() {
    st.pose = { x: f32(FW.START.x), y: f32(FW.START.y), heading: f32(FW.START.heading) };
    st.acc = [0, 0];
    st.counts = [0, 0];
    st.duty = [0, 0];
    st.dh = 0;
    st.trail = [{ x: st.pose.x, y: st.pose.y }];
    st.carry = 0;
    st.ticks = 0;
  }
  reset();
  const speeds = () => [+inputs.l.value, +inputs.r.value];
  function tick() {
    const sp = speeds();
    for (let w = 0; w < 2; w++) {
      const duty = dutyFor(sp[w]);
      st.duty[w] = duty;
      const v = Math.sign(sp[w]) * (duty / 255) * FW.WHEEL_TOP_SPEED_CM_S;
      st.acc[w] += v / FW.CONTROL_RATE_HZ / CM_PER_COUNT;
      const n = Math.trunc(st.acc[w]);
      st.acc[w] -= n;
      st.counts[w] = n;
    }
    const { dH } = odometryStep(st.pose, countsToCm(st.counts[0]), countsToCm(st.counts[1]));
    st.dh = dH;
    // Wrap at the edge of the view so the robot never gets lost.
    let wrapped = false;
    if (st.pose.x < -12) { st.pose.x += 144; wrapped = true; }
    if (st.pose.x > 132) { st.pose.x -= 144; wrapped = true; }
    if (st.pose.y < -12) { st.pose.y += 124; wrapped = true; }
    if (st.pose.y > 112) { st.pose.y -= 124; wrapped = true; }
    if (wrapped) st.trail.push(null);
    st.ticks++;
    if (st.ticks % 3 === 0) st.trail.push({ x: st.pose.x, y: st.pose.y });
    if (st.trail.length > 1400) st.trail.shift();
  }
  function draw() {
    const size = fitCanvas(canvas);
    const c = canvas.getContext('2d');
    const { s } = drawBoard(c, size, { x0: -10, y0: -10, x1: 130, y1: 110 });
    drawTrail(c, st.trail, s, 'rgba(255,79,154,0.7)');
    c.fillStyle = 'rgba(255,255,255,0.5)';
    c.beginPath();
    c.arc(FW.START.x, FW.START.y, 0.9, 0, Math.PI * 2);
    c.fill();
    drawRobot(c, st.pose.x, st.pose.y, st.pose.heading, s, '#ff4f9a');
  }
  let lastRead = 0;
  function readouts(force) {
    const now = performance.now();
    if (!force && now - lastRead < 110) return;
    lastRead = now;
    reads.n.textContent = `${st.counts[0]} / ${st.counts[1]}`;
    reads.duty.textContent = `${st.duty[0]} / ${st.duty[1]}`;
    reads.dh.textContent = `${(st.dh * 1000).toFixed(1)} mrad`;
    reads.pose.textContent = `${st.pose.x.toFixed(1)}, ${st.pose.y.toFixed(1)}, ${st.pose.heading.toFixed(2)}`;
  }
  function syncOutputs() {
    for (const k of ['l', 'r']) {
      const t = `${(+inputs[k].value).toFixed(1)} cm/s`;
      outs[k].textContent = t;
      inputs[k].setAttribute('aria-valuetext', t);
    }
    const sp = speeds();
    presets.forEach((b) => {
      const [l, r] = PRESETS[b.dataset.preset];
      b.setAttribute('aria-pressed', String(l === sp[0] && r === sp[1]));
    });
  }
  let visible = false;
  let raf = 0;
  let last = 0;
  const moving = () => speeds().some((v) => dutyFor(v) > 0);
  function frame(now) {
    raf = 0;
    st.carry += Math.min(100, now - last);
    last = now;
    while (st.carry >= 10) {
      st.carry -= 10;
      tick();
    }
    draw();
    readouts();
    if (visible && moving()) raf = requestAnimationFrame(frame);
    else readouts(true);
  }
  function kick() {
    if (visible && moving() && !raf) {
      last = performance.now();
      raf = requestAnimationFrame(frame);
    }
  }
  for (const k of ['l', 'r']) {
    inputs[k].addEventListener('input', () => {
      syncOutputs();
      kick();
    });
  }
  presets.forEach((b) => b.addEventListener('click', () => {
    const [l, r] = PRESETS[b.dataset.preset];
    inputs.l.value = l;
    inputs.r.value = r;
    syncOutputs();
    if (b.dataset.preset === 'stop') { st.counts = [0, 0]; st.duty = [0, 0]; st.dh = 0; readouts(true); }
    kick();
  }));
  panel.querySelector('[data-fw-reset]').addEventListener('click', () => {
    reset();
    draw();
    readouts(true);
    kick();
  });
  cleanups.push(whenVisible(panel, (v) => {
    visible = v;
    if (v) draw();
    kick();
  }));
  const ro = new ResizeObserver(() => draw());
  ro.observe(canvas);
  cleanups.push(() => ro.disconnect(), () => cancelAnimationFrame(raf));
  if (!ctx.reducedMotion) {
    inputs.l.value = PRESETS.arc[0];
    inputs.r.value = PRESETS.arc[1];
  }
  syncOutputs();
  draw();
  readouts(true);
}

export function mount(section, ctx) {
  const cleanups = [];
  setupTick(section, ctx, cleanups);
  setupStates(section, ctx, cleanups);
  setupSpeedChart(section);
  setupDrive(section, ctx, cleanups);
  return () => cleanups.forEach((fn) => fn());
}
