// How it works: plays the three step illustrations while they are on screen.
// The partial already draws every illustration in its final state, so the page reads fine without JS
// and with reduced motion. Board coordinates: px = 30 + 2 * xCm, py = 25 + 2 * yCm.

import { clamp, easeInOutCubic, easeOutCubic, prefersReducedMotion } from '../lib/scroll.js';

const X = (x) => 30 + 2 * x;
const Y = (y) => 25 + 2 * y;
const seg = (t, a, b) => clamp((t - a) / (b - a), 0, 1);
const ease = easeInOutCubic;
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
const DEG = 180 / Math.PI;

const COLORS = { blue: '#4fc3ff', pink: '#ff4f9a', green: '#6be38a', red: '#ff5a5f', amber: '#ffc14f' };

// GO_TO commands from the app planner (commandsForRoute) for the board drawn in the partial:
// a 14 x 10 cm box at (70, 56) going to (40, 66), a cup at (96, 28) and a ruler at (60, 12).
// Event 1 is CAPTURE, 2 is RELEASE. The robot starts at (30, 32) facing +x, like the firmware.
const START = { x: 30, y: 32, h: 0 };
const COMMANDS = [
  [50.5, 71.5, 0], [57.5, 76.5, 0], [78.5, 77.5, 0], [87.5, 73.5, 0], [92.5, 66.5, 0], [93.5, 49.5, 0],
  [92.5, 48.5, 0], [92.5, 48.5, 0], [87.29, 50.24, 1], [82.6, 51.8, 0], [77.91, 53.36, 0], [73.22, 54.93, 0],
  [68.54, 56.49, 0], [63.85, 58.05, 0], [59.16, 59.61, 0], [57.29, 60.24, 2],
];
const BOX = { x: 70, y: 56 };
const TARGET = { x: 40, y: 66 };

const STATE_STYLE = {
  WAITING: { color: COLORS.blue, lcd: 'waiting' },
  SEEKING: { color: COLORS.pink, lcd: 'seeking' },
  PUSHING: { color: COLORS.green, lcd: 'pushing' },
};

// == small helpers ==
function setDash(el, visible) {
  if (el) el.style.strokeDashoffset = String(1 - clamp(visible));
}

function setHud(art, text, color) {
  const hud = art.querySelector('[data-hud]');
  if (hud && hud.textContent !== text) hud.textContent = text;
  const box = art.querySelector('.how-step__hud');
  if (box && color && box.dataset.color !== color) {
    box.dataset.color = color;
    box.style.setProperty('--hud', color);
  }
}

function fadeArt(svg, t, duration, fadeIn = 0.35, fadeOut = 0.5) {
  const o = Math.min(seg(t, 0, fadeIn), 1 - seg(t, duration - fadeOut, duration));
  svg.style.opacity = o.toFixed(3);
}

// == step 1: photograph, find tape, straighten, outline ==
function photoScene(art) {
  const svg = art.querySelector('svg');
  const photo = svg.querySelector('.h1-photo');
  const desk = svg.querySelector('.h1-desk');
  const finder = svg.querySelector('.h1-finder');
  const scan = svg.querySelector('.h1-scan');
  const bound = svg.querySelector('.h1-bound');
  const pings = [...svg.querySelectorAll('.how-marker__ping')];
  const outlines = [...svg.querySelectorAll('.how-outline')];
  const labels = [...svg.querySelectorAll('.h1-labels > g')];
  const duration = 9.2;

  function render(t) {
    fadeArt(svg, t, duration);
    const k = ease(seg(t, 3.1, 4.3));
    const angle = -6 * (1 - k);
    const s = 0.86 + 0.14 * k;
    photo.setAttribute('transform', `translate(150 125) rotate(${angle.toFixed(3)}) scale(${s.toFixed(4)}) translate(-150 -125)`);
    desk.style.opacity = String(1 - k);
    finder.style.opacity = String(Math.min(seg(t, 0.1, 0.6), 1 - k) * 0.9);

    const sp = seg(t, 0.3, 1.7);
    scan.setAttribute('y', String(4 + 214 * easeInOutCubic(sp)));
    scan.style.opacity = String(Math.sin(Math.PI * sp) * 0.95);

    pings.forEach((ring, i) => {
      const p = seg(t, 1.35 + i * 0.22, 2.05 + i * 0.22);
      ring.setAttribute('r', String(5 + 13 * easeOutCubic(p)));
      ring.style.opacity = p > 0 && p < 1 ? String(0.95 * (1 - p)) : '0';
    });

    setDash(bound, ease(seg(t, 2.3, 3.05)));
    bound.style.opacity = String(0.55 * (1 - 0.4 * seg(t, 4.3, 5)));
    outlines.forEach((o, i) => setDash(o, ease(seg(t, 4.35 + i * 0.4, 5.15 + i * 0.4))));
    labels.forEach((l, i) => (l.style.opacity = String(easeOutCubic(seg(t, 4.95 + i * 0.4, 5.3 + i * 0.4)))));

    let hud = '3 objects found';
    if (t < 1.35) hud = 'Scanning';
    else if (t < 2.3) hud = 'Finding tape';
    else if (t < 3.1) hud = '4 corners found';
    else if (t < 4.35) hud = 'Rotate and crop';
    else if (t < 6.1) hud = 'Outlining objects';
    setHud(art, hud, t >= 1.35 && t < 2.3 ? COLORS.red : COLORS.blue);
  }
  return { render, duration, finalT: 7.5 };
}

// == step 2: drag to arrange, bounce back on overlap, plan, preview ==
function arrangeScene(art) {
  const svg = art.querySelector('svg');
  const box = svg.querySelector('.h2-box');
  const cup = svg.querySelector('.h2-cup');
  const cupPath = cup.querySelector('path');
  const ghostFrom = svg.querySelector('.h2-ghost-origin');
  const ghostTo = svg.querySelector('.h2-ghost-target');
  const arrow = svg.querySelector('.h2-arrow');
  const approach = svg.querySelector('.h2-route--approach');
  const push = svg.querySelector('.h2-route--push');
  const touch = svg.querySelector('.h2-touch');
  const ring = svg.querySelector('.h2-touch__ring');
  const start = svg.querySelector('.h2-start');
  const duration = 11;

  const b0 = { x: X(BOX.x), y: Y(BOX.y) };
  const b1 = { x: X(TARGET.x), y: Y(TARGET.y) };
  const bc = { x: 150, y: 176 };
  const c0 = { x: X(96), y: Y(28) };
  const c1 = { x: 177, y: 58 };
  const cc = { x: 205, y: 50 };
  const quad = (a, c, b, u) => ({
    x: (1 - u) * (1 - u) * a.x + 2 * (1 - u) * u * c.x + u * u * b.x,
    y: (1 - u) * (1 - u) * a.y + 2 * (1 - u) * u * c.y + u * u * b.y,
  });
  // A soft overshoot for the snap back
  const back = (u) => 1 + 2.2 * Math.pow(u - 1, 3) + 1.2 * Math.pow(u - 1, 2);

  function render(t) {
    fadeArt(svg, t, duration);

    // first drag: the box to its new spot. After Start the preview puts it back where it really is.
    const d1 = ease(seg(t, 1.0, 2.6));
    const home = ease(seg(t, 6.5, 7.1));
    let bp = quad(b0, bc, b1, d1);
    if (home > 0) bp = { x: b1.x + (b0.x - b1.x) * home, y: b1.y + (b0.y - b1.y) * home };
    box.setAttribute('transform', `translate(${(bp.x - b0.x).toFixed(2)} ${(bp.y - b0.y).toFixed(2)})`);
    ghostFrom.style.opacity = String(Math.min(seg(t, 1.0, 1.35), 1 - home));
    ghostTo.style.opacity = String(seg(t, 6.6, 7.1));
    setDash(arrow, ease(seg(t, 2.7, 3.3)));
    arrow.style.opacity = String(0.85 * Math.min(seg(t, 2.7, 2.8), 1 - seg(t, 6.4, 6.8)));

    // second drag: the cup onto the ruler, which the app refuses
    const d2 = ease(seg(t, 4.0, 4.8));
    const snap = seg(t, 5.25, 5.85);
    let cp = quad(c0, cc, c1, d2);
    if (snap > 0) {
      const u = back(snap);
      cp = { x: c1.x + (c0.x - c1.x) * u, y: c1.y + (c0.y - c1.y) * u };
    }
    cup.setAttribute('transform', `translate(${(cp.x - c0.x).toFixed(2)} ${(cp.y - c0.y).toFixed(2)})`);
    const overlap = t >= 4.8 && t < 5.5;
    cupPath.style.stroke = overlap ? COLORS.red : '';
    cupPath.style.fill = overlap ? 'rgba(255, 90, 95, 0.22)' : '';

    // the finger
    let tp = null;
    let tOpacity = 0;
    let r = 13;
    if (t >= 0.5 && t < 3.0) {
      tOpacity = Math.min(seg(t, 0.5, 0.8), 1 - seg(t, 2.6, 3.0));
      tp = t < 1.0 ? b0 : quad(b0, bc, b1, d1);
      r = t < 2.6 ? 13 - 4 * ease(seg(t, 0.8, 1.0)) : 9 + 10 * easeOutCubic(seg(t, 2.6, 3.0));
    } else if (t >= 3.5 && t < 5.2) {
      tOpacity = Math.min(seg(t, 3.5, 3.8), 1 - seg(t, 4.8, 5.2));
      tp = t < 4.0 ? c0 : quad(c0, cc, c1, d2);
      r = t < 4.8 ? 13 - 4 * ease(seg(t, 3.8, 4.0)) : 9 + 10 * easeOutCubic(seg(t, 4.8, 5.2));
    } else if (t >= 5.8 && t < 6.7) {
      tOpacity = Math.min(seg(t, 5.8, 6.05), 1 - seg(t, 6.4, 6.7));
      tp = { x: 236, y: 206 };
      r = t < 6.25 ? 13 - 4 * ease(seg(t, 6.05, 6.25)) : 9 + 10 * easeOutCubic(seg(t, 6.25, 6.7));
    }
    touch.style.opacity = String(tOpacity);
    if (tp) touch.setAttribute('transform', `translate(${tp.x.toFixed(2)} ${tp.y.toFixed(2)})`);
    ring.setAttribute('r', r.toFixed(2));

    // Start, then the route
    const pressed = t >= 6.05 && t < 6.4;
    start.classList.toggle('is-pressed', pressed);
    start.setAttribute('transform', `translate(236 206) scale(${pressed ? 0.94 : 1})`);
    setDash(approach, ease(seg(t, 7.0, 8.3)));
    setDash(push, ease(seg(t, 8.2, 8.8)));

    let hud = 'Route found';
    let color = COLORS.pink;
    if (t < 1.0) hud = 'Drag to arrange';
    else if (t < 2.9) hud = 'Moving object 1';
    else if (t < 4.8) hud = 'Target set';
    else if (t < 5.85) { hud = 'Overlap, snapped back'; color = COLORS.red; }
    else if (t < 6.4) hud = 'Press Start';
    else if (t < 8.8) hud = 'Planning';
    setHud(art, hud, color);
  }
  return { render, duration, finalT: 9.6 };
}

// == step 3: the robot runs the GO_TO list like the firmware does ==
// Turn in place to face each target, then drive straight. In SEEKING it may back up when that needs
// less turning, a CAPTURE target is approached forward, and PUSHING only moves forward.
function buildDrive() {
  const SEEK_SPEED = 30; // cm/s on screen, the robot caps itself at 4
  const PUSH_SPEED = 17; // cm/s on screen, the robot caps itself at 7
  const TURN_RATE = 2.6; // rad/s on screen
  const segs = [];
  let t = 1.3; // time spent WAITING while the route arrives
  let pose = { ...START };
  let mode = 'SEEKING';
  let seekLen = 0;
  let pushLen = 0;
  let captureT = null;
  let releaseT = null;

  for (const [tx, ty, ev] of COMMANDS) {
    const dx = tx - pose.x;
    const dy = ty - pose.y;
    const d = Math.hypot(dx, dy);
    if (d < 0.3) continue;
    const bearing = Math.atan2(dy, dx);
    let err = wrap(bearing - pose.h);
    let reverse = false;
    if (mode === 'SEEKING' && ev !== 1) {
      const errBack = wrap(bearing + Math.PI - pose.h);
      if (Math.abs(errBack) < Math.abs(err)) { err = errBack; reverse = true; }
    }
    const h1 = pose.h + err;
    const last = segs[segs.length - 1];
    const straightOn = Math.abs(err) < 0.03 && last && last.kind === 'drive' && last.mode === mode && last.reverse === reverse;
    if (straightOn) {
      // keep rolling through collinear push targets instead of stopping at each one
      last.pts.push({ x: tx, y: ty });
      last.len += d;
      const add = d / (mode === 'PUSHING' ? PUSH_SPEED : SEEK_SPEED);
      last.t1 += add;
      t += add;
    } else {
      if (Math.abs(err) > 0.02) {
        const dur = Math.max(0.28, Math.abs(err) / TURN_RATE);
        segs.push({ kind: 'turn', t0: t, t1: t + dur, x: pose.x, y: pose.y, h0: pose.h, h1, mode });
        t += dur + 0.08;
      }
      const dur = Math.max(0.3, d / (mode === 'PUSHING' ? PUSH_SPEED : SEEK_SPEED));
      segs.push({
        kind: 'drive', t0: t, t1: t + dur, h: h1, mode, reverse, len: d,
        pts: [{ x: pose.x, y: pose.y }, { x: tx, y: ty }],
        dist0: mode === 'PUSHING' ? pushLen : seekLen,
      });
      t += dur;
    }
    if (mode === 'PUSHING') pushLen += d;
    else seekLen += d;
    pose = { x: tx, y: ty, h: h1 };
    const end = segs[segs.length - 1];
    if (ev === 1) {
      t = end.t1 + 0.35;
      captureT = end.t1;
      mode = 'PUSHING';
    } else if (ev === 2) {
      releaseT = end.t1;
      t = end.t1 + 0.3;
      mode = 'SEEKING';
    } else {
      t = end.t1 + 0.06;
    }
  }
  return { segs, seekLen, pushLen, captureT, releaseT, endT: t, finalPose: pose };
}

function pointAlong(pts, dist) {
  let left = dist;
  for (let i = 1; i < pts.length; i++) {
    const a = pts[i - 1];
    const b = pts[i];
    const l = Math.hypot(b.x - a.x, b.y - a.y);
    if (left <= l || i === pts.length - 1) {
      const u = l > 0 ? clamp(left / l) : 1;
      return { x: a.x + (b.x - a.x) * u, y: a.y + (b.y - a.y) * u };
    }
    left -= l;
  }
  return pts[pts.length - 1];
}

function driveScene(art, base) {
  const svg = art.querySelector('svg');
  const bot = svg.querySelector('.h3-bot');
  const box = svg.querySelector('.h3-box');
  const seekTrail = svg.querySelector('.h3-trail--seek');
  const pushTrail = svg.querySelector('.h3-trail--push');
  const target = svg.querySelector('.how-ghost--target');
  const lcd = art.querySelector('.how-step__lcd');
  const plan = buildDrive();
  const duration = plan.endT + 2.2;

  // Preload the three LCD screens so swaps never flash
  const lcdSrc = {};
  for (const key of ['waiting', 'seeking', 'pushing']) {
    lcdSrc[key] = new URL(`assets/lcd/${key}.png`, base).href;
    const img = new Image();
    img.src = lcdSrc[key];
  }

  // Robot pose at the moment of CAPTURE, so the box can ride along in front of the blade
  const capSeg = plan.segs.find((s) => s.kind === 'drive' && s.mode === 'PUSHING');
  const capPose = capSeg ? capSeg.pts[0] : { x: 87.29, y: 50.24 };

  function poseAt(t) {
    let pose = { ...START };
    let seek = 0;
    let push = 0;
    for (const s of plan.segs) {
      if (t < s.t0) break;
      const u = ease(seg(t, s.t0, s.t1));
      if (s.kind === 'turn') {
        pose = { x: s.x, y: s.y, h: s.h0 + (s.h1 - s.h0) * u };
      } else {
        const p = pointAlong(s.pts, s.len * u);
        pose = { x: p.x, y: p.y, h: s.h };
        if (s.mode === 'PUSHING') push = s.dist0 + s.len * u;
        else seek = s.dist0 + s.len * u;
      }
    }
    return { pose, seek, push };
  }

  function render(t) {
    fadeArt(svg, t, duration);
    const { pose, seek, push } = poseAt(t);
    bot.setAttribute('transform', `translate(${X(pose.x).toFixed(2)} ${Y(pose.y).toFixed(2)}) rotate(${(pose.h * DEG).toFixed(2)})`);
    setDash(seekTrail, plan.seekLen ? seek / plan.seekLen : 1);
    setDash(pushTrail, plan.pushLen ? push / plan.pushLen : 1);

    let ox = 0;
    let oy = 0;
    if (plan.captureT !== null && t >= plan.captureT) {
      ox = 2 * (pose.x - capPose.x);
      oy = 2 * (pose.y - capPose.y);
    }
    box.setAttribute('transform', `translate(${ox.toFixed(2)} ${oy.toFixed(2)})`);

    let state = 'WAITING';
    if (t >= 1.3 && (plan.captureT === null || t < plan.captureT)) state = 'SEEKING';
    else if (plan.captureT !== null && t >= plan.captureT && t < plan.releaseT) state = 'PUSHING';
    else if (t >= plan.releaseT && t < plan.endT) state = 'SEEKING';
    const style = STATE_STYLE[state];
    let hud = state;
    if (t >= 0.45 && t < 1.3) hud = 'Route in, 16 GO_TO';
    else if (t >= plan.endT) hud = 'Done, WAITING';
    setHud(art, hud, style.color);
    svg.style.setProperty('--bot-lcd', style.color);
    if (lcd && lcd.dataset.state !== style.lcd) {
      lcd.dataset.state = style.lcd;
      lcd.src = lcdSrc[style.lcd];
      lcd.style.setProperty('--lcd-glow', `${style.color}99`);
    }
    const arrived = plan.releaseT !== null && t >= plan.releaseT;
    target.style.opacity = arrived ? String(1 - 0.6 * seg(t, plan.releaseT, plan.releaseT + 0.6)) : '1';
  }
  return { render, duration, finalT: plan.endT + 0.5 };
}

// == player: one shared animation frame loop for every visible illustration ==
export function mount(section, ctx) {
  const arts = [...section.querySelectorAll('.how-step__art')];
  const makers = { photo: photoScene, arrange: arrangeScene, drive: driveScene };
  const players = arts
    .map((art, i) => {
      const make = makers[art.dataset.art];
      if (!make) return null;
      const scene = make(art, ctx.base);
      return { art, scene, t: -0.5 * i, visible: false };
    })
    .filter(Boolean);

  let reduced = ctx.reducedMotion || prefersReducedMotion();
  let raf = 0;
  let last = 0;

  const renderFinal = () => players.forEach((p) => p.scene.render(p.scene.finalT));

  function frame(now) {
    raf = 0;
    const dt = last ? Math.min(0.05, (now - last) / 1000) : 0;
    last = now;
    let any = false;
    for (const p of players) {
      if (!p.visible) continue;
      any = true;
      p.t += dt;
      if (p.t >= p.scene.duration) p.t -= p.scene.duration;
      p.scene.render(Math.max(0, p.t));
    }
    if (any && !reduced && !document.hidden) raf = requestAnimationFrame(frame);
    else last = 0;
  }

  const kick = () => {
    if (!raf && !reduced && !document.hidden && players.some((p) => p.visible)) {
      last = 0;
      raf = requestAnimationFrame(frame);
    }
  };

  // Start each illustration from its first frame the first time it shows up
  players.forEach((p) => p.scene.render(0));
  if (reduced) renderFinal();

  const io = new IntersectionObserver(
    (entries) => {
      for (const e of entries) {
        const p = players.find((q) => q.art === e.target);
        if (p) p.visible = e.isIntersecting;
      }
      kick();
    },
    { rootMargin: '0px 0px -5% 0px', threshold: 0.2 },
  );
  players.forEach((p) => io.observe(p.art));

  const onVis = () => kick();
  document.addEventListener('visibilitychange', onVis);
  const mq = window.matchMedia('(prefers-reduced-motion: reduce)');
  const onMq = () => {
    reduced = mq.matches;
    if (reduced) {
      cancelAnimationFrame(raf);
      raf = 0;
      renderFinal();
    } else {
      kick();
    }
  };
  mq.addEventListener('change', onMq);

  return () => {
    io.disconnect();
    cancelAnimationFrame(raf);
    document.removeEventListener('visibilitychange', onVis);
    mq.removeEventListener('change', onMq);
  };
}
