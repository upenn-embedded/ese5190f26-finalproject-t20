// Hardware section: a scroll driven tour of the DeskDozer model, from the finished robot to its parts.
// Wide screens get a pinned stage: as the visitor scrolls, the robot starts closed in its printed shell, the shell
// lifts and hovers as part 01, then fades away over the open build, the open build comes apart, each part is
// highlighted in turn with a tracking callout, then it all goes back together and the shell closes again.
// The camera frames fixed boxes per state (closed, shell lifted, apart), so it only ever pulls back on the way in.
// Small screens and reduced motion get a short stage with Closed, Open and Exploded views and part buttons.
// Part names, numbers and roles are read from the parts list in the partial, so the text lives in one place.

import { THREE, mountScene, createStage, addStudioLights, createContactShadows, isCoarsePointer } from '../lib/three-kit.js';
import { clamp, damp, smoothstep, sectionProgress, onScroll, prefersReducedMotion } from '../lib/scroll.js';
import { createDeskDozer } from '../lib/robot.js';

const PIN_QUERY = '(min-width: 960px) and (min-height: 600px) and (prefers-reduced-motion: no-preference)';

const ACCENTS = {
  pink: { css: 'var(--pink)', rgb: 'var(--pink-rgb)', hex: 0xff4f9a },
  blue: { css: 'var(--blue)', rgb: 'var(--blue-rgb)', hex: 0x4fc3ff },
  green: { css: 'var(--green)', rgb: 'var(--green-rgb)', hex: 0x6be38a },
};

// Scroll timeline of the pinned stage, in units of scroll. Each part gets one unit. The shell step and the open
// build hold longer, since they match the photos. buildTimeline turns this into fractions of the pin, and the pin
// height follows from the total: UNIT_VH of scroll per unit (less on touch screens), plus one screen of stage.
const UNITS = { intro: 0.9, shell: 1.7, open: 2.0, explode: 1.0, outro: 1.3 };
const UNIT_VH = 16;
const UNIT_VH_COARSE = 13;
// Shell state while part 01 is active: lifted about 8.6 cm and still opaque, so the open build shows below it.
const HOVER_SHELL = 0.46;
// The shell never rises past this height (cm). Past it, it fades out in place, so it stays inside the frame.
const SHELL_Y_MAX = 9;

// Camera framing per view. az is measured from the robot's forward axis toward its right side,
// el is the elevation, both in radians. The views stay near the 3/4 front right angle and look at the
// active part from the open side, so nothing sits in front of it.
// pull moves the look target from the middle of the model toward the active part.
const VIEWS = {
  intro: { az: 0.6, el: 0.5, pull: 0 },
  shell: { az: 0.62, el: 0.56, pull: 0 },
  open: { az: 0.68, el: 0.54, pull: 0 },
  overview: { az: 0.7, el: 0.5, pull: 0 },
  lcd: { az: 0.42, el: 0.55, pull: 0.3 },
  avr: { az: 0.5, el: 0.7, pull: 0.3 },
  wifi: { az: 0.85, el: 0.66, pull: 0.3 },
  driver: { az: 0.4, el: 0.66, pull: 0.3 },
  supply: { az: 1.05, el: 0.62, pull: 0.3 },
  power: { az: 0.72, el: 0.7, pull: 0.25 },
  chassis: { az: 0.6, el: 0.58, pull: 0.2 },
  blade: { az: 0.3, el: 0.3, pull: 0.3 },
  sensor: { az: 0.2, el: 0.24, pull: 0.35 },
  motors: { az: 0.98, el: 0.32, pull: 0.35 },
  wheels: { az: 0.98, el: 0.3, pull: 0.3 },
  outro: { az: 0.62, el: 0.42, pull: 0 },
};

// How much of the free area the model fills, per layout
const FILL = { pin: 0.86, wide: 0.92, small: 0.94 };
// Inactive parts stay solid and step back: their color moves toward this dark gray and reflections drop
const DIM_COLOR = 0x1a1c22;
const DIM_MIX = 0.5;
const DIM_ROUGHNESS = 0.72;
const DIM_ENV = 0.4;
const DIM_EMISSIVE = 0.35;
// Parts used for screen space framing and callout collision, the encoders as their two halves.
// Hidden parts (inside the closed shell, or the shell once it is off) are skipped each frame.
const BOX_PARTS = ['shell', 'chassis', 'blade', 'sensor', 'wheelL', 'wheelR', 'motorL', 'motorR', 'encoderL', 'encoderR', 'breadboard', 'avr', 'esp32', 'driver', 'perfboard', 'supply', 'lcd', 'batteries'];
// The white shell washes out under the light that suits the colored boards, so the closed robot gets less
// environment light. The pink and blue rims drop too, so the shell reads as white PLA, not pink putty.
// Values blend with how closed the robot is.
const OPEN_LOOK = { env: 0.55, exposure: 1.0 };
const SHELL_LOOK = { env: 0.32, exposure: 1.16, key: 1.35, fill: 0.8, rim: 0.12 };
// Rim spotlight strength for the whole tour. Low enough that no glossy part (the AA cells) blooms pink.
const RIM_INTENSITY = 0.32;
// Bloom only for real emitters (the LEDs). The LCD and studio highlights stay under it.
const BLOOM = { strength: 0.25, radius: 0.4, threshold: 2.2 };
// Highlight rim per part. White printed parts get a thin edge only, a broad tint reads as a pink part.
const RIM_DEFAULT = { power: 3.5, base: 0.015, gain: 0.85, intensity: 1 };
const RIM_WHITE = { power: 6, base: 0, gain: 0.7, intensity: 0.55 };
const WHITE_PARTS = new Set(['shell', 'chassis', 'blade']);
const LABEL_PAD = 24;
// Leader lines keep this far from other parts, in px
const LINE_CLEAR = 14;

const LCD_STATES = [
  { url: 'assets/lcd/waiting.png', name: 'WAITING' },
  { url: 'assets/lcd/seeking.png', name: 'SEEKING' },
  { url: 'assets/lcd/pushing.png', name: 'PUSHING' },
];

// The opening states show the part count, the closing state a check mark, in the counter slot.
const CHECK_SVG = '<svg class="hw-readout__check" viewBox="0 0 48 48" aria-hidden="true"><path d="M11 25.5l8.5 8.5L37 15" /></svg>';
const LEAD_ROLE = 'The parts of the final build, rendered to match photos of the robot.';
const INTRO = {
  count: true,
  name: 'DeskDozer, finished',
  part: 'Printed shell over the open build',
  role: `${LEAD_ROLE} Keep scrolling and the shell comes off.`,
  accent: 'pink',
};
const INTRO_STATIC = { ...INTRO, role: `${LEAD_ROLE} Pick a part, or switch views.` };
const OPEN = {
  inside: true,
  name: 'Open build',
  part: 'Shell off, as in the photos',
  role: 'A white base plate, a breadboard with both boards, the batteries, and the display on the 9\u00a0V battery. Next, it comes apart.',
  accent: 'blue',
};
const OPEN_STATIC = { ...OPEN, role: 'A white base plate, a breadboard with both boards, the batteries, and the display on the 9\u00a0V battery, as in the photos.' };
const APART = {
  inside: true,
  name: 'Taken apart',
  part: 'True scale, 1 unit = 1 cm',
  role: 'Each part lifts off along its own path. Next, one at a time, with the part numbers from the repo.',
  accent: 'pink',
};
const OUTRO = {
  badge: CHECK_SVG,
  badgeLabel: 'Done',
  name: 'Back together',
  part: '24 × 20 cm, width by length',
  role: 'The app planner checks this rectangle, and the circle around it, against the table edges and every object on each route.',
  accent: 'blue',
};

const pad2 = (n) => String(n).padStart(2, '0');

function readSteps(section) {
  return [...section.querySelectorAll('[data-hw-step]')].map((el, i) => ({
    id: el.dataset.hwStep,
    el,
    index: pad2(i + 1),
    closed: el.dataset.hwState === 'closed',
    anchor: el.dataset.hwAnchor,
    // optional anchor point in the part's own space (cm), for parts whose default anchor sits in a crowded spot
    at: el.dataset.hwAt ? el.dataset.hwAt.split(/\s+/).map(Number) : null,
    highlight: el.dataset.hwHighlight,
    focus: (el.dataset.hwFocus || el.dataset.hwHighlight || '').split(/\s+/).filter(Boolean),
    short: el.dataset.hwShort,
    accent: el.dataset.hwAccent || 'pink',
    name: el.querySelector('[data-f="name"]')?.textContent.trim() ?? '',
    part: el.querySelector('[data-f="part"]')?.textContent.trim() ?? '',
    role: el.querySelector('[data-f="role"]')?.textContent.trim() ?? '',
    // static markup from the partial, it may hold a tag
    meta: el.querySelector('[data-f="meta"]')?.innerHTML.trim() ?? '',
  }));
}

// Pinned timeline: segments with the robot state at their start and end, as fractions of the pin.
// shape maps the position inside a segment to how far the state has moved, so a change can play early in its
// segment and then hold. lift is the camera framing: 0 frames the closed robot, 1 leaves room for the lifted shell.
// Order: finished robot, part 01 (the shell lifts and hovers), open build, taken apart, parts 02 to 12, back together.
const early = (a, b) => (f) => smoothstep(a, b, f);
function buildTimeline(steps) {
  const segs = [];
  const add = (kind, units, from, to, extra = {}) => segs.push({ kind, units, from, to, shape: (f) => f, ...extra });
  const CLOSED = { shell: 1, explode: 0, lift: 0 };
  const HOVER = { shell: HOVER_SHELL, explode: 0, lift: 1 };
  const OPENED = { shell: 0, explode: 0, lift: 1 };
  const APARTED = { shell: 0, explode: 1, lift: 1 };
  add('intro', UNITS.intro, CLOSED, CLOSED);
  const closedSteps = steps.map((s, i) => (s.closed ? i : -1)).filter((i) => i >= 0);
  closedSteps.forEach((i, n) => {
    if (n < closedSteps.length - 1) {
      add('step', UNITS.shell, CLOSED, CLOSED, { step: i });
      return;
    }
    // The last closed part (the shell) lifts and hovers while its card is up, then fades away, so the open build
    // card only comes up once the shell is gone
    add('step', UNITS.shell * 0.72, CLOSED, HOVER, { step: i, shape: early(0.06, 0.6) });
    add('step', UNITS.shell * 0.28, HOVER, OPENED, { step: i, shape: early(0, 0.95) });
  });
  add('open', UNITS.open, closedSteps.length ? OPENED : CLOSED, OPENED, { shape: early(0, 0.4) });
  add('apart', UNITS.explode, OPENED, APARTED, { shape: early(0, 0.85) });
  steps.forEach((s, i) => {
    if (!s.closed) add('step', 1, APARTED, APARTED, { step: i });
  });
  add('outro', UNITS.outro * 0.45, APARTED, OPENED, { shape: early(0, 0.9) });
  add('outro', UNITS.outro * 0.4, OPENED, CLOSED, { shape: early(0, 0.9) });
  add('outro', UNITS.outro * 0.15, CLOSED, CLOSED);
  const total = segs.reduce((t, g) => t + g.units, 0);
  let at = 0;
  for (const g of segs) {
    g.p0 = at / total;
    at += g.units;
    g.p1 = at / total;
  }
  segs.totalUnits = total;
  return segs;
}

export async function mount(section, ctx) {
  const steps = readSteps(section);
  const N = steps.length;
  const timeline = buildTimeline(steps);
  const pin = section.querySelector('[data-hw-pin]');
  const sceneEl = section.querySelector('[data-hw-scene]');
  const overlay = section.querySelector('[data-hw-overlay]');
  const svg = section.querySelector('[data-hw-lines]');
  const hud = section.querySelector('[data-hw-hud]');
  const readout = section.querySelector('[data-hw-readout]');
  const stepsList = section.querySelector('[data-hw-steps]');
  const progressBar = section.querySelector('[data-hw-progress]');
  const hint = section.querySelector('.hw-hint');
  const viewButtons = [...section.querySelectorAll('[data-hw-view]')];
  const out = {
    index: section.querySelector('[data-hw-index]'),
    name: section.querySelector('[data-hw-name]'),
    part: section.querySelector('[data-hw-part]'),
    role: section.querySelector('[data-hw-role]'),
    meta: section.querySelector('[data-hw-meta]'),
  };
  const totalEl = section.querySelector('.hw-readout__total');
  totalEl.textContent = `/ ${pad2(N)}`;
  const leadEl = section.querySelector('[data-hw-lead]');
  // Pin height from the timeline, so the scroll per part stays the same when parts are added or removed
  const unitVh = isCoarsePointer() ? UNIT_VH_COARSE : UNIT_VH;
  section.style.setProperty('--hw-pin-height', `${Math.round(100 + timeline.totalUnits * unitVh)}vh`);
  const insideCount = steps.filter((s) => !s.closed).length;
  const firstApart = Math.max(0, steps.findIndex((s) => !s.closed));

  // ---- state shared by the HUD and the scene
  const mq = window.matchMedia(PIN_QUERY);
  let pinned = false;
  let active = -1; // -1 one of the overview states, 0..N-1 a part, N the outro
  let phase = 'intro'; // which overview state shows while active is -1: intro, open or apart
  let lcdIndex = 0;
  let view = 'closed'; // static mode: closed, open or exploded
  let userTouched = false; // static mode: stop the autoplay after the first interaction
  let pinProgress = 0;
  const listeners = [];
  const scene3d = { ready: false, onActive: null, onLcd: null };

  // ---- step buttons
  const stepButtons = steps.map((s, i) => {
    const li = document.createElement('li');
    const b = document.createElement('button');
    b.type = 'button';
    b.innerHTML = `<span class="hw-steps__i">${s.index}</span><span></span>`;
    b.lastChild.textContent = s.short;
    b.addEventListener('click', () => goToStep(i));
    li.append(b);
    stepsList.append(li);
    return b;
  });

  // ---- overlay nodes: one dot per part, one active label, one leader line
  const dots = steps.map((s) => {
    const d = document.createElement('div');
    d.className = 'hw-dot';
    d.innerHTML = `<span class="hw-dot__num">${s.index}</span>`;
    overlay.append(d);
    return d;
  });
  const label = document.createElement('div');
  label.className = 'hw-label';
  label.innerHTML = '<span class="hw-label__num"></span><span class="hw-label__name"></span><span class="hw-label__part"></span>';
  overlay.append(label);
  const SVGNS = 'http://www.w3.org/2000/svg';
  // The leader line has a dark casing under it, so it stays readable where it passes over parts
  const casing = document.createElementNS(SVGNS, 'path');
  casing.setAttribute('class', 'hw-lines__casing');
  const path = document.createElementNS(SVGNS, 'path');
  for (const el of [casing, path]) {
    el.setAttribute('pathLength', '1');
    el.style.strokeDasharray = '1';
    el.style.strokeDashoffset = '1';
    svg.append(el);
  }

  function setAccent(name) {
    const a = ACCENTS[name] ?? ACCENTS.pink;
    section.style.setProperty('--hw-accent', a.css);
    section.style.setProperty('--hw-accent-rgb', a.rgb);
    return a;
  }

  function contentFor(i) {
    if (i < 0) {
      if (phase === 'apart') return APART;
      if (phase === 'open') return pinned ? OPEN : OPEN_STATIC;
      return pinned ? INTRO : INTRO_STATIC;
    }
    if (i >= N) return OUTRO;
    const s = steps[i];
    if (s.id === 'lcd') {
      return { ...s, part: `${s.part}, showing ${LCD_STATES[lcdIndex].name}` };
    }
    return s;
  }

  // The card follows its content. When the text swaps on screen, the height eases from the old size to the new one.
  let heightAnim = null;
  function renderReadout(i, animate = true) {
    const c = contentFor(i);
    const r = readout.getBoundingClientRect();
    const onScreen = r.height > 0 && r.bottom > 0 && r.top < window.innerHeight;
    const motion = animate && onScreen && !prefersReducedMotion();
    const h0 = motion ? r.height : 0;
    heightAnim?.cancel();
    heightAnim = null;
    if (c.index) {
      out.index.textContent = c.index;
      out.index.classList.remove('is-badge');
      out.index.removeAttribute('aria-label');
      totalEl.textContent = `/ ${pad2(N)}`;
      totalEl.hidden = false;
    } else if (c.count || c.inside) {
      // The finished robot counts all its parts, the open build only the ones left under the shell
      out.index.textContent = pad2(c.inside ? insideCount : N);
      out.index.classList.remove('is-badge');
      out.index.removeAttribute('aria-label');
      totalEl.textContent = c.inside ? 'parts inside' : 'parts';
      totalEl.hidden = false;
    } else {
      out.index.innerHTML = c.badge;
      out.index.classList.add('is-badge');
      if (c.badgeLabel) out.index.setAttribute('aria-label', c.badgeLabel);
      else out.index.removeAttribute('aria-label');
      totalEl.hidden = true;
    }
    out.name.textContent = c.name;
    out.part.textContent = c.part;
    out.role.textContent = c.role;
    if (out.meta) {
      // meta is static markup copied from the parts list in the partial
      out.meta.innerHTML = c.meta || '';
      out.meta.hidden = !c.meta;
    }
    readout.classList.remove('is-swap');
    if (!motion) return;
    void readout.offsetWidth;
    readout.classList.add('is-swap');
    const h1 = readout.offsetHeight;
    if (Math.abs(h1 - h0) > 1) {
      heightAnim = readout.animate([{ height: `${h0}px` }, { height: `${h1}px` }], { duration: 620, easing: 'cubic-bezier(0.16, 1, 0.3, 1)' });
    }
  }

  function renderLabel(i) {
    const s = steps[i];
    if (!s) return;
    label.children[0].textContent = s.index;
    label.children[1].textContent = s.name;
    label.children[2].textContent = s.part;
  }

  function setActive(i, { force = false, nextPhase = phase } = {}) {
    if (i === active && nextPhase === phase && !force) return;
    active = i;
    phase = nextPhase;
    const c = contentFor(i);
    setAccent(c.accent);
    renderReadout(i);
    // Between the shell and the first inside part (open build, taken apart) the shell chip stays done
    const doneBefore = i >= 0 ? i : phase === 'open' || phase === 'apart' ? firstApart : 0;
    stepButtons.forEach((b, k) => {
      if (k === i) b.setAttribute('aria-current', 'step');
      else b.removeAttribute('aria-current');
      b.classList.toggle('is-done', k < doneBefore);
    });
    dots.forEach((d, k) => d.classList.toggle('is-active', k === i));
    renderLabel(i);
    scene3d.onActive?.(i);
  }

  function setLcd(k) {
    if (k === lcdIndex) return;
    lcdIndex = k;
    scene3d.onLcd?.(k);
    if (steps[active]?.id === 'lcd') {
      out.part.textContent = contentFor(active).part;
    }
  }

  // Scroll position of a step inside the pin, for the step buttons in pinned mode.
  function scrollYForStep(i) {
    const rect = pin.getBoundingClientRect();
    const top = window.scrollY + rect.top;
    const travel = pin.offsetHeight - window.innerHeight;
    const seg = timeline.find((g) => g.kind === 'step' && g.step === i);
    const p = seg ? (seg.p0 + seg.p1) / 2 : 0;
    return top + p * travel;
  }

  function goToStep(i) {
    if (pinned) {
      window.scrollTo({ top: scrollYForStep(i), behavior: prefersReducedMotion() ? 'auto' : 'smooth' });
      return;
    }
    userTouched = true;
    setView(steps[i].closed ? 'closed' : 'exploded', { keepActive: true });
    setActive(i);
  }

  // Static mode views. Picking a view clears the part unless the part belongs to that view.
  function setView(v, { keepActive = false } = {}) {
    view = v;
    viewButtons.forEach((b) => b.setAttribute('aria-pressed', String(b.dataset.hwView === v)));
    if (!pinned && !keepActive) {
      if (v === 'exploded') setActive(Math.max(firstApart, active), { nextPhase: 'intro' });
      else setActive(-1, { nextPhase: v === 'open' ? 'open' : 'intro' });
    }
    scene3d.invalidate?.();
  }

  viewButtons.forEach((b) =>
    b.addEventListener('click', () => {
      userTouched = true;
      setView(b.dataset.hwView);
    }),
  );

  // ---- pinned mode scroll mapping: the segment under the scroll position and the robot state there
  function phaseFromProgress(p) {
    const seg = timeline.find((g) => p < g.p1) ?? timeline[timeline.length - 1];
    const f = clamp((p - seg.p0) / Math.max(1e-6, seg.p1 - seg.p0));
    const u = seg.shape(f);
    const mix = (k) => seg.from[k] + (seg.to[k] - seg.from[k]) * u;
    const st = { local: f, shell: mix('shell'), explode: mix('explode'), lift: mix('lift') };
    if (seg.kind === 'step') return { step: seg.step, phase: 'intro', ...st };
    if (seg.kind === 'outro') return { step: N, phase: 'intro', ...st };
    return { step: -1, phase: seg.kind, ...st };
  }

  function onPinScroll() {
    if (!pinned) return;
    pinProgress = sectionProgress(pin, 'pin');
    const ph = phaseFromProgress(pinProgress);
    setActive(ph.step, { nextPhase: ph.phase });
    setLcd(steps[ph.step]?.id === 'lcd' ? Math.min(2, Math.floor(ph.local * 3)) : 0);
    progressBar.style.transform = `scaleX(${pinProgress.toFixed(4)})`;
    hint.classList.toggle('is-hidden', pinProgress > 0.02);
    scene3d.invalidate?.();
  }
  listeners.push(onScroll(onPinScroll));

  // The second sentence of the lead tells visitors how to drive the stage. Without the live scene
  // (no JS, no WebGL) there are no controls, so it stays empty.
  function updateLead() {
    if (!leadEl) return;
    const live = ctx.webgl !== false && !sceneEl.classList.contains('is-fallback');
    leadEl.textContent = !live ? '' : pinned ? 'Scroll to take the shell off, then the parts, one at a time.' : 'Tap a part to find it, or switch views.';
  }

  function applyMode() {
    const want = mq.matches && ctx.webgl !== false;
    if (want === pinned && section.dataset.hwMode) return;
    pinned = want;
    section.dataset.hwMode = pinned ? 'pin' : 'static';
    section.classList.toggle('hw-is-pinned', pinned);
    updateLead();
    if (pinned) onPinScroll();
    else {
      // Coming from the pinned stage: keep the part on screen and press the view it belongs to
      const s = steps[active];
      setView(s ? (s.closed ? 'closed' : 'exploded') : active >= N ? 'closed' : view, { keepActive: Boolean(s) });
    }
    setActive(active, { force: true });
    scene3d.onMode?.();
  }
  mq.addEventListener('change', applyMode);
  listeners.push(() => mq.removeEventListener('change', applyMode));
  applyMode();
  setActive(active, { force: true });

  // ---- static mode autoplay: once the stage is well in view, show the shell, take it off, then step through parts
  let autoTimer = 0;
  let stageInView = false;
  const io = new IntersectionObserver(
    (entries) => {
      stageInView = entries[0].isIntersecting;
      if (stageInView) scheduleAuto(900);
      else clearTimeout(autoTimer);
    },
    { threshold: 0.6 },
  );
  io.observe(sceneEl);
  listeners.push(() => io.disconnect());

  function autoStep() {
    if (view === 'closed' && active < 0) {
      const shellStep = steps.findIndex((s) => s.closed);
      if (shellStep >= 0) setActive(shellStep);
      else setView('open');
    } else if (view === 'closed') setView('open');
    else if (view === 'open') setView('exploded');
    else if (active >= N - 1) setView('closed');
    else setActive(active + 1);
  }

  function scheduleAuto(ms) {
    clearTimeout(autoTimer);
    if (pinned || userTouched || prefersReducedMotion() || !stageInView) return;
    if (sceneEl.classList.contains('is-fallback')) return;
    autoTimer = setTimeout(() => {
      if (pinned || userTouched || !stageInView) return;
      autoStep();
      scheduleAuto(3200);
    }, ms);
  }
  listeners.push(() => clearTimeout(autoTimer));

  // ---- 3D scene
  const disposeScene = await mountScene(sceneEl, async () => {
    const coarse = isCoarsePointer();
    const small = window.innerWidth < 700;
    const camera = new THREE.PerspectiveCamera(30, 1.6, 1, 600);
    // Draws on demand: every frame while something moves, nothing once the view is still.
    // With reduced motion there is no idle sway, so a settled stage draws no frames at all.
    const stage = await createStage(sceneEl, {
      camera,
      bloom: BLOOM,
      envIntensity: 0.55,
      exposure: 1.0,
      maxDpr: small ? 1.75 : 2,
      frameloop: 'demand',
    });
    scene3d.invalidate = () => stage.invalidate();

    const lights = addStudioLights(stage.scene, { shadowExtent: 34, shadowMapSize: small ? 1024 : 2048, rimIntensity: RIM_INTENSITY });
    lights.group.scale.setScalar(14);
    Object.assign(lights.key.shadow.camera, { near: 10, far: 220 });
    lights.key.shadow.camera.updateProjectionMatrix();
    const baseKey = lights.key.intensity;
    const baseFill = lights.fill.intensity;
    const baseRims = [lights.rimPink, lights.rimBlue].filter(Boolean).map((l) => [l, l.intensity]);
    let appliedLook = -1;
    // 0 open build, 1 closed shell
    function applyLook(c) {
      if (Math.abs(c - appliedLook) < 1e-3) return;
      appliedLook = c;
      stage.scene.environmentIntensity = OPEN_LOOK.env + (SHELL_LOOK.env - OPEN_LOOK.env) * c;
      stage.renderer.toneMappingExposure = OPEN_LOOK.exposure + (SHELL_LOOK.exposure - OPEN_LOOK.exposure) * c;
      lights.key.intensity = baseKey * (1 + (SHELL_LOOK.key - 1) * c);
      lights.fill.intensity = baseFill * (1 + (SHELL_LOOK.fill - 1) * c);
      for (const [l, v] of baseRims) l.intensity = v * (1 + (SHELL_LOOK.rim - 1) * c);
    }

    // The robot starts closed in its printed shell, like the finished robot in the photos
    const robot = createDeskDozer({
      detail: small || coarse ? 'low' : 'high',
      shell: 1,
      wires: true,
      highlightColor: '#FF4F9A',
    });
    stage.add(robot.group);

    const shadows = createContactShadows(stage, { width: 80, depth: 80, height: 34, blur: 2.6, opacity: 0.75, resolution: small ? 256 : 512 });
    stage.add(shadows.group);
    shadows.update();

    // LCD textures, loaded once and swapped while the display step is active
    const loader = new THREE.TextureLoader();
    const lcdTextures = LCD_STATES.map(() => null);
    LCD_STATES.forEach((st, k) => {
      loader.load(new URL(st.url, ctx.base).href, (tex) => {
        tex.colorSpace = THREE.SRGBColorSpace;
        tex.magFilter = THREE.NearestFilter;
        tex.minFilter = THREE.LinearMipmapLinearFilter;
        lcdTextures[k] = tex;
        if (k === lcdIndex) robot.setLcdTexture(tex);
        stage.invalidate();
      });
    });
    scene3d.onLcd = (k) => {
      if (lcdTextures[k]) robot.setLcdTexture(lcdTextures[k]);
      stage.invalidate();
    };

    // Highlight: the active part keeps its own material and gets a fresnel rim in the step accent.
    // The other parts stay solid and step back: their color darkens and their reflections drop.
    // Nothing turns transparent, so there is no see through clutter and no sorting artifacts.
    const RIM_FRAGMENT = `
      uniform vec3 color;
      uniform float intensity;
      uniform float rimPower;
      uniform float rimBase;
      uniform float rimGain;
      varying vec3 vN;
      varying vec3 vV;
      void main() {
        float f = pow(1.0 - abs(dot(normalize(vN), normalize(vV))), rimPower);
        gl_FragColor = vec4(color * (rimBase + f * rimGain) * intensity, 1.0);
      }`;
    let rimStyle = RIM_DEFAULT;
    let rimMat = null;
    let rimLevel = 0;
    function findRim() {
      if (rimMat) return rimMat;
      robot.group.traverse((o) => {
        if (!rimMat && o.isMesh && o.userData.isOverlay) rimMat = o.material;
      });
      if (rimMat) {
        rimMat.uniforms.rimPower = { value: rimStyle.power };
        rimMat.uniforms.rimBase = { value: rimStyle.base };
        rimMat.uniforms.rimGain = { value: rimStyle.gain };
        rimMat.fragmentShader = RIM_FRAGMENT;
        rimMat.needsUpdate = true;
      }
      return rimMat;
    }

    // robot.js shares most materials across the page, so this robot gets its own copies before any are dimmed.
    // The screen and its glow already belong to this robot and get new textures, so those are dimmed in place.
    const GROUPS = { wheels: ['wheelL', 'wheelR'], motors: ['motorL', 'motorR'], encoders: ['encoderL', 'encoderR'] };
    const dimColor = new THREE.Color(DIM_COLOR);
    const fadeEntries = new Map();
    const ownMaterials = [];
    for (const [name, obj] of Object.entries(robot.parts)) {
      if (name === 'wires' || name === 'encoders') continue; // wires hide on their own, encoders is a group of the two encoder parts
      const list = [];
      obj.traverse((o) => {
        if (!o.isMesh || o.userData.isOverlay || o.name === 'contactShadow') return;
        const src = o.material;
        if (!src || Array.isArray(src)) return;
        const additive = src.blending === THREE.AdditiveBlending;
        const ownedScreen = src.userData?.noShadow && (src.emissiveMap || additive);
        let m = src;
        if (!ownedScreen) {
          m = src.clone();
          o.material = m;
          ownMaterials.push(m);
          // The cell wraps and the tape on the AA pack are glossy. Seen low from the side (parts 11 and 12) the
          // clearcoat caught the key and rim lights as a hot pink streak, so this robot's copies drop the clearcoat.
          if (name === 'batteries' && m.clearcoat > 0) {
            m.clearcoat = 0;
            m.roughness = Math.max(m.roughness ?? 0.5, 0.55);
            if ('metalness' in m) m.metalness = Math.min(m.metalness, 0.15);
          }
        }
        list.push({
          m,
          color: m.color && !m.emissiveMap && !additive ? m.color.clone() : null,
          env: m.envMapIntensity ?? 1,
          roughness: m.roughness,
          emissive: m.emissiveIntensity ?? 1,
          opacity: m.opacity,
          additive,
        });
      });
      fadeEntries.set(name, list);
    }
    let focusNames = new Set();
    let focusLevel = 0; // 0 all parts at full strength, 1 everything but the active part dimmed
    let appliedLevel = -1;
    function applyDim(level) {
      for (const [name, list] of fadeEntries) {
        const t = focusNames.size && !focusNames.has(name) ? level : 0;
        for (const it of list) {
          if (it.color) it.m.color.copy(it.color).lerp(dimColor, DIM_MIX * t);
          if ('envMapIntensity' in it.m) it.m.envMapIntensity = it.env * (1 - (1 - DIM_ENV) * t);
          // Dimmed parts also go matte, so studio highlights do not catch on them
          if (it.roughness !== undefined && it.roughness < DIM_ROUGHNESS) it.m.roughness = it.roughness + (DIM_ROUGHNESS - it.roughness) * t;
          if ('emissiveIntensity' in it.m) it.m.emissiveIntensity = it.emissive * (1 - (1 - DIM_EMISSIVE) * t);
          if (it.additive) it.m.opacity = it.opacity * (1 - 0.75 * t);
        }
      }
      appliedLevel = level;
    }

    scene3d.onActive = (i) => {
      const s = steps[i];
      robot.setHighlight(s ? s.highlight : null);
      // The display glow is a large flat halo plane, keep the rim off it so only the hardware lights up
      robot.parts.lcd.traverse((o) => {
        if (o.userData.isOverlay && o.parent?.material?.blending === THREE.AdditiveBlending) o.visible = false;
      });
      focusNames = new Set(s ? s.focus.flatMap((n) => GROUPS[n] ?? [n]) : []);
      appliedLevel = -1;
      rimLevel = 0;
      labelSnap = true;
      rimStyle = s && WHITE_PARTS.has(s.highlight) ? RIM_WHITE : RIM_DEFAULT;
      const m = findRim();
      if (m) {
        if (s) m.uniforms.color.value.setHex((ACCENTS[s.accent] ?? ACCENTS.pink).hex);
        m.uniforms.rimPower.value = rimStyle.power;
        m.uniforms.rimBase.value = rimStyle.base;
        m.uniforms.rimGain.value = rimStyle.gain;
      }
      stage.invalidate();
    };

    // Part boxes in each part's own space, measured once with the robot assembled.
    // Each frame their corners give the model's center in world space, its outline on screen
    // for framing, and one rectangle per part that the callout card avoids.
    robot.setExplode(0);
    robot.group.updateMatrixWorld(true);
    const boxes = [];
    {
      const inv = new THREE.Matrix4();
      const rel = new THREE.Matrix4();
      const b = new THREE.Box3();
      // Pieces that move apart on their own (the AA pack, the 9 V battery and its tape block) get their own boxes
      const pieces = [];
      for (const name of BOX_PARTS) {
        const part = robot.parts[name];
        if (!part) continue;
        const subs = part.children.filter((c) => c.userData.explode);
        if (subs.length) subs.forEach((c) => pieces.push([name, c]));
        else pieces.push([name, part]);
      }
      for (const [name, obj] of pieces) {
        inv.copy(obj.matrixWorld).invert();
        const box = new THREE.Box3();
        const meshes = [];
        obj.traverse((o) => {
          if (!o.isMesh || o.userData.isOverlay || o.name === 'contactShadow') return;
          if (o.material?.blending === THREE.AdditiveBlending) return;
          if (!o.geometry.boundingBox) o.geometry.computeBoundingBox();
          box.union(b.copy(o.geometry.boundingBox).applyMatrix4(rel.multiplyMatrices(inv, o.matrixWorld)));
          meshes.push(o);
        });
        if (box.isEmpty()) continue;
        const corners = [];
        for (let k = 0; k < 8; k++) {
          corners.push(new THREE.Vector3(k & 1 ? box.max.x : box.min.x, k & 2 ? box.max.y : box.min.y, k & 4 ? box.max.z : box.min.z));
        }
        boxes.push({ name, obj, meshes, corners, rect: { l: 0, t: 0, r: 0, b: 0, ok: false } });
      }
    }
    const worldBox = new THREE.Box3();
    const modelRect = { l: 0, t: 0, r: 0, b: 0 };
    const _w = new THREE.Vector3();
    // A part counts only while some of it is drawn: the shell once it has lifted away, and the parts inside it while
    // it is closed, do not. The batteries hide piece by piece, so their meshes are checked, not just the part. The
    // shell fades as it lifts, so it counts only while it is mostly opaque, and the framing does not wait on a ghost.
    const shown = (obj) => {
      for (let o = obj; o && o !== robot.group; o = o.parent) if (!o.visible) return false;
      return true;
    };
    const solid = (m) => shown(m) && (m.material?.opacity ?? 1) > 0.6;
    function measureWorld() {
      worldBox.makeEmpty();
      for (const box of boxes) {
        box.shown = shown(box.obj) && box.meshes.some(solid);
        if (!box.shown) continue;
        for (const c of box.corners) worldBox.expandByPoint(_w.copy(c).applyMatrix4(box.obj.matrixWorld));
      }
    }
    // Shell height cap, see SHELL_Y_MAX. Call it after every setShell or setExplode.
    const capShell = () => {
      const sp = robot.parts.shell;
      if (sp && sp.position.y > SHELL_Y_MAX) sp.position.y = SHELL_Y_MAX;
    };
    // Framing boxes, measured once in robot space (the robot stays at the origin). The camera frames a blend of
    // these instead of whatever is drawn, so a part fading away never makes the camera push in.
    // lift is the closed robot plus the room the shell needs above it while it hovers and fades.
    // Each state keeps the corners of every part box drawn in it (tighter on screen than one box around all),
    // and the box around them for the look target. Each frame the states are projected and their screen
    // rectangles blended with the same weights as the robot state.
    const stateFrame = (shellT, explodeT, shellRise = 0) => {
      robot.setShell(shellT);
      robot.setExplode(explodeT);
      capShell();
      robot.group.updateMatrixWorld(true);
      measureWorld();
      const pts = [];
      for (const box of boxes) {
        if (!box.shown) continue;
        for (const c of box.corners) pts.push(c.clone().applyMatrix4(box.obj.matrixWorld));
        if (shellRise && box.name === 'shell') for (const c of box.corners) pts.push(c.clone().applyMatrix4(box.obj.matrixWorld).setY(c.y + shellRise));
      }
      return { pts, box: new THREE.Box3().setFromPoints(pts), rect: { l: 0, t: 0, r: 0, b: 0 } };
    };
    const FRAMES = { closed: stateFrame(1, 0), open: stateFrame(0, 0), apart: stateFrame(0, 1), lift: stateFrame(1, 0, SHELL_Y_MAX) };
    FRAMES.lift.pts.push(...FRAMES.open.pts);
    FRAMES.lift.box.union(FRAMES.open.box);
    robot.setShell(1);
    robot.setExplode(0);
    robot.group.updateMatrixWorld(true);
    const frameBox = new THREE.Box3();
    const frameRect = { l: 0, t: 0, r: 0, b: 0 };
    // Blend weights of the four states: [closed, lift, open, apart]
    const frameW = [1, 0, 0, 0];
    const FRAME_KEYS = ['closed', 'lift', 'open', 'apart'];
    function updateFrame(e, sh, lift) {
      const a = smoothstep(0, 1, e);
      if (pinned) frameW.splice(0, 4, (1 - lift) * (1 - a), lift * (1 - a), 0, a);
      else frameW.splice(0, 4, sh * (1 - a), 0, (1 - sh) * (1 - a), a);
      frameBox.makeEmpty();
      frameBox.min.set(0, 0, 0);
      frameBox.max.set(0, 0, 0);
      FRAME_KEYS.forEach((key, i) => {
        if (!frameW[i]) return;
        frameBox.min.addScaledVector(FRAMES[key].box.min, frameW[i]);
        frameBox.max.addScaledVector(FRAMES[key].box.max, frameW[i]);
      });
    }
    function projectFrame() {
      frameRect.l = frameRect.t = frameRect.r = frameRect.b = 0;
      FRAME_KEYS.forEach((key, i) => {
        const wgt = frameW[i];
        if (!wgt) return;
        const r = FRAMES[key].rect;
        r.l = r.t = Infinity;
        r.r = r.b = -Infinity;
        for (const pnt of FRAMES[key].pts) {
          _w.copy(pnt).project(camera);
          const x = (_w.x * 0.5 + 0.5) * stageW;
          const y = (-_w.y * 0.5 + 0.5) * stageH;
          if (x < r.l) r.l = x;
          if (x > r.r) r.r = x;
          if (y < r.t) r.t = y;
          if (y > r.b) r.b = y;
        }
        frameRect.l += r.l * wgt;
        frameRect.r += r.r * wgt;
        frameRect.t += r.t * wgt;
        frameRect.b += r.b * wgt;
      });
    }

    function projectParts() {
      modelRect.l = modelRect.t = Infinity;
      modelRect.r = modelRect.b = -Infinity;
      for (const { obj, corners, rect, shown: isShown } of boxes) {
        rect.l = rect.t = Infinity;
        rect.r = rect.b = -Infinity;
        rect.ok = isShown !== false;
        if (!rect.ok) continue;
        for (const c of corners) {
          _w.copy(c).applyMatrix4(obj.matrixWorld).project(camera);
          if (_w.z > 1) {
            rect.ok = false;
            break;
          }
          const x = (_w.x * 0.5 + 0.5) * stageW;
          const y = (-_w.y * 0.5 + 0.5) * stageH;
          if (x < rect.l) rect.l = x;
          if (x > rect.r) rect.r = x;
          if (y < rect.t) rect.t = y;
          if (y > rect.b) rect.b = y;
        }
        if (!rect.ok) continue;
        modelRect.l = Math.min(modelRect.l, rect.l);
        modelRect.r = Math.max(modelRect.r, rect.r);
        modelRect.t = Math.min(modelRect.t, rect.t);
        modelRect.b = Math.max(modelRect.b, rect.b);
      }
    }

    // Damped view state
    const cam = { az: VIEWS.intro.az, el: VIEWS.intro.el, dist: 80, tx: 0, ty: 6, tz: 0, explode: 0, shell: 1, lift: 0, spin: 0 };
    const target = new THREE.Vector3();
    const anchors = steps.map((s) => s.anchor);
    let lastShadowExplode = -1;
    let lastShadowShell = -1;
    let stageW = 1;
    let stageH = 1;
    let navH = 64;
    let hudRight = 0;
    let layout = 'wide'; // pin, wide (callout over the canvas) or small (no callout, the readout under the canvas says it all)
    const free = { l: 0, r: 1, t: 0, b: 1 }; // area of the canvas the model may fill, in px
    let snapView = true;
    let labelSnap = true;

    // Screen shift of the projection, in px. base puts the look target in the middle of the free area,
    // shift then moves the image so the model's outline is centered there too.
    const offset = { shiftX: 0, shiftY: 0 };
    function applyOffset() {
      const x = (free.l + free.r) / 2 - stageW / 2 + offset.shiftX;
      const y = (free.t + free.b) / 2 - stageH / 2 + offset.shiftY;
      if (Math.abs(x) > 0.05 || Math.abs(y) > 0.05) camera.setViewOffset(stageW, stageH, -x, -y, stageW, stageH);
      else camera.clearViewOffset();
    }

    function measure() {
      stageW = stage.size.width;
      stageH = stage.size.height;
      navH = parseFloat(getComputedStyle(document.documentElement).getPropertyValue('--nav-h')) || 64;
      layout = pinned ? 'pin' : stageW < 700 ? 'small' : 'wide';
      if (pinned) {
        const sr = sceneEl.getBoundingClientRect();
        const hr = hud.getBoundingClientRect();
        hudRight = hr.right - sr.left;
        Object.assign(free, { l: hudRight + 40, r: stageW - 48, t: navH + stageH * 0.05, b: stageH * 0.9 });
      } else {
        hudRight = 0;
        // The tag sits in the top left corner and the view buttons in the bottom right one. The model is narrower at
        // its top and bottom, so on wide stages it may reach past them in height.
        if (layout === 'small') Object.assign(free, { l: 12, r: stageW - 12, t: 50, b: stageH - 72 });
        else Object.assign(free, { l: 24, r: stageW - 24, t: 36, b: stageH - 52 });
      }
      // The projection is shifted so the model's outline sits in the middle of the free area (see recenter)
      applyOffset();
      snapView = true;
      labelSnap = true;
      stage.invalidate();
    }
    stage.onResize(measure);
    scene3d.onMode = () => requestAnimationFrame(measure);
    measure();
    scene3d.onActive(active);

    // Robot state and camera view the stage is heading for
    function currentGoal() {
      let explodeGoal;
      let shellGoal;
      let liftGoal = 0;
      let key;
      if (pinned) {
        const ph = phaseFromProgress(pinProgress);
        explodeGoal = ph.explode;
        shellGoal = ph.shell;
        liftGoal = ph.lift;
        if (ph.step < 0) key = ph.phase === 'apart' ? (explodeGoal > 0.5 ? 'overview' : 'open') : ph.phase === 'open' ? 'open' : 'intro';
        else if (ph.step >= N) key = explodeGoal > 0.5 ? 'overview' : shellGoal > 0.5 ? 'outro' : 'open';
        else key = steps[ph.step].id;
      } else {
        const s = active >= 0 && active < N ? steps[active] : null;
        const v = s ? (s.closed ? 'closed' : 'exploded') : view;
        explodeGoal = v === 'exploded' ? 1 : 0;
        shellGoal = v === 'closed' ? 1 : 0;
        key = s ? s.id : v === 'exploded' ? 'overview' : v === 'open' ? 'open' : 'intro';
      }
      return { explodeGoal, shellGoal, liftGoal, v: VIEWS[key] ?? VIEWS.overview };
    }

    const _p = new THREE.Vector3();
    function toScreen(v) {
      _p.copy(v).project(camera);
      return { x: (_p.x * 0.5 + 0.5) * stageW, y: (-_p.y * 0.5 + 0.5) * stageH, ok: _p.z < 1 };
    }

    function placeCamera() {
      const ce = Math.cos(cam.el);
      camera.position.set(
        target.x + cam.dist * ce * Math.cos(cam.az),
        target.y + cam.dist * Math.sin(cam.el),
        target.z + cam.dist * ce * Math.sin(cam.az),
      );
      camera.lookAt(target);
      camera.updateMatrixWorld();
    }

    // Distance at which the model's outline fits the free area, scaled by the fill factor, plus the screen
    // shift that centers the outline. The outline shrinks about in proportion to distance and moves one to one
    // with the shift, so a damped correction each frame settles smoothly.
    function fitDist() {
      projectFrame();
      const s = Math.max((frameRect.r - frameRect.l) / Math.max(1, free.r - free.l), (frameRect.b - frameRect.t) / Math.max(1, free.b - free.t), 0.05);
      return clamp((cam.dist * s) / (FILL[layout] * fillScale), 25, 400);
    }
    function centerShift() {
      return {
        x: offset.shiftX + (free.l + free.r) / 2 - (frameRect.l + frameRect.r) / 2,
        y: offset.shiftY + (free.t + free.b) / 2 - (frameRect.t + frameRect.b) / 2,
      };
    }

    // Callout card placement. Candidates sit beside, above and below the part, and outside the model's outline.
    // Each is clamped inside the canvas and scored by how much model it covers (the active part counts most),
    // how far it is from the part, how close its leader line runs to other parts, and whether it sits on the
    // side facing away from the model's middle.
    const labelPos = { x: 0, y: 0, slot: -1 };
    function overlapArea(x, y, w, h, r) {
      const ox = Math.min(x + w, r.r) - Math.max(x, r.l);
      const oy = Math.min(y + h, r.b) - Math.max(y, r.t);
      return ox > 0 && oy > 0 ? ox * oy : 0;
    }
    // The leader line runs from the part to the card edge, with an elbow when the card sits to the side. Same
    // geometry as the drawing code below, so the score sees the line that will be drawn.
    function leaderPoints(p, x, y, lw, lh) {
      if (p.x >= x + 12 && p.x <= x + lw - 12) return [p, { x: p.x, y: p.y < y ? y : y + lh }];
      const side = p.x < x ? 1 : -1;
      const endX = side > 0 ? x : x + lw;
      const endY = clamp(p.y, y + 14, y + lh - 14);
      const elbowX = p.x + side * Math.min(32, Math.abs(endX - p.x) * 0.4);
      return [p, { x: elbowX, y: endY }, { x: endX, y: endY }];
    }
    function placeLabel(p, lw, lh) {
      const minX = (pinned ? hudRight : 0) + LABEL_PAD;
      const maxX = Math.max(minX, stageW - LABEL_PAD - lw);
      const minY = (pinned ? navH : 0) + LABEL_PAD;
      const maxY = Math.max(minY, stageH - LABEL_PAD - lh - (pinned ? 48 : 56));
      const mx = (modelRect.l + modelRect.r) / 2;
      const away = p.x >= mx ? 1 : -1;
      const reach = 56;
      const cands = [];
      for (const dir of [away, -away]) {
        const bx = dir > 0 ? p.x + reach : p.x - reach - lw;
        cands.push([bx, p.y - lh / 2, dir]);
        cands.push([bx, p.y - lh - reach * 0.7, dir]);
        cands.push([bx, p.y + reach * 0.7, dir]);
        cands.push([dir > 0 ? modelRect.r + 24 : modelRect.l - 24 - lw, p.y - lh / 2, dir]);
        cands.push([dir > 0 ? modelRect.r + 24 : modelRect.l - 24 - lw, p.y - lh - reach, dir]);
        cands.push([dir > 0 ? modelRect.r + 24 : modelRect.l - 24 - lw, p.y + reach, dir]);
      }
      cands.push([p.x - lw / 2, modelRect.t - 24 - lh, 0]);
      cands.push([p.x - lw / 2, modelRect.b + 24, 0]);
      cands.push([p.x - lw / 2, p.y - reach - lh, 0]);
      cands.push([p.x - lw / 2, p.y + reach, 0]);
      const focus = focusNames;
      let best = -1;
      let bestScore = Infinity;
      const scored = cands.map(([x0, y0, dir], k) => {
        const x = clamp(x0, minX, maxX);
        const y = clamp(y0, minY, maxY);
        let score = 0;
        for (const { name, rect } of boxes) {
          if (!rect.ok) continue;
          score += overlapArea(x, y, lw, lh, rect) * (focus.has(name) ? 5 : 1.5);
        }
        // a small keep out square around the part's own dot
        score += overlapArea(x, y, lw, lh, { l: p.x - 18, r: p.x + 18, t: p.y - 18, b: p.y + 18 }) * 20;
        const dx = Math.max(x - p.x, 0, p.x - (x + lw));
        const dy = Math.max(y - p.y, 0, p.y - (y + lh));
        score += Math.hypot(dx, dy) * 30;
        // A leader line drawn across or along other parts reads as clutter, so sample it against their boxes,
        // grown by a margin. The first stretch next to the anchor is free, it starts on the part itself.
        const pts = leaderPoints(p, x, y, lw, lh);
        for (let seg = 0; seg < pts.length - 1; seg++) {
          const a = pts[seg];
          const b = pts[seg + 1];
          const len = Math.hypot(b.x - a.x, b.y - a.y);
          const n = Math.max(2, Math.ceil(len / 10));
          for (let m = seg === 0 ? 1 : 0; m <= n; m++) {
            const qx = a.x + ((b.x - a.x) * m) / n;
            const qy = a.y + ((b.y - a.y) * m) / n;
            const nearAnchor = Math.hypot(qx - p.x, qy - p.y);
            if (seg === 0 && nearAnchor < 16) continue;
            for (const { name, rect } of boxes) {
              if (!rect.ok) continue;
              // a line may leave its own part, but should not run a long way across it
              if (focus.has(name)) {
                if (nearAnchor > 48 && qx > rect.l && qx < rect.r && qy > rect.t && qy < rect.b) score += 40;
                continue;
              }
              if (qx > rect.l - LINE_CLEAR && qx < rect.r + LINE_CLEAR && qy > rect.t - LINE_CLEAR && qy < rect.b + LINE_CLEAR) {
                score += qx > rect.l && qx < rect.r && qy > rect.t && qy < rect.b ? 700 : 160;
                break;
              }
            }
          }
        }
        if (dir === -away) score += 1500;
        if (score < bestScore) {
          bestScore = score;
          best = k;
        }
        return { x, y, score };
      });
      // Keep the current spot unless another is clearly better, so the card does not hop between frames
      let pick = best;
      if (!labelSnap && labelPos.slot >= 0 && labelPos.slot < scored.length && scored[labelPos.slot].score <= bestScore + 2500) pick = labelPos.slot;
      labelPos.slot = pick;
      return scored[pick];
    }

    let lineT = 0;
    let lastActive = active;
    // The closed robot is one big box on screen, so while one of its parts has the callout the model steps back a
    // little to leave the card room above or beside it
    let fillScale = 1;
    const prev = { az: 0, el: 0, dist: 0, tx: 0, ty: 0, tz: 0 };

    stage.onFrame(({ dt, time, reducedMotion }) => {
      const { explodeGoal, shellGoal, liftGoal, v } = currentGoal();
      const rm = reducedMotion;
      const snap = snapView || rm;
      const k = rm ? 60 : 1;
      Object.assign(prev, { az: cam.az, el: cam.el, dist: cam.dist, tx: cam.tx, ty: cam.ty, tz: cam.tz });
      const prevExplode = cam.explode;
      const prevShell = cam.shell;
      cam.explode = snapView ? explodeGoal : damp(cam.explode, explodeGoal, 3.2 * k, dt);
      cam.shell = snapView ? shellGoal : damp(cam.shell, shellGoal, 3.2 * k, dt);
      if (Math.abs(cam.shell - shellGoal) < 5e-4) cam.shell = shellGoal;
      if (Math.abs(cam.explode - explodeGoal) < 5e-4) cam.explode = explodeGoal;
      const prevLift = cam.lift;
      cam.lift = snapView ? liftGoal : damp(cam.lift, liftGoal, 3.2 * k, dt);
      if (Math.abs(cam.lift - liftGoal) < 5e-4) cam.lift = liftGoal;
      const e = cam.explode;
      const sh = cam.shell;
      robot.setShell(sh);
      robot.setExplode(e);
      capShell();
      robot.group.updateMatrixWorld(true);
      updateFrame(e, sh, cam.lift);
      applyLook(sh * (1 - smoothstep(0, 0.3, e)));

      // In the pinned stage the lifted shell framing already leaves the card room
      const closedStep = layout === 'wide' && steps[active]?.closed;
      fillScale = closedStep ? 1 - 0.15 * sh * (1 - e) : 1;

      const idle = rm ? 0 : Math.sin(time * 0.25) * 0.05;
      cam.az = damp(cam.az, v.az + idle, 2.2 * k, dt);
      cam.el = damp(cam.el, v.el, 2.2 * k, dt);

      // Static mode: the display step cycles through the three state pictures
      if (!pinned) {
        const onLcd = steps[active]?.id === 'lcd';
        setLcd(onLcd && !rm ? Math.floor(time / 1.1) % 3 : 0);
      }
      // Wheels roll a little as the visitor scrolls through the pinned stage
      const spinGoal = pinned ? pinProgress * 14 : 0;
      const prevSpin = cam.spin;
      cam.spin = damp(cam.spin, spinGoal, 4 * k, dt);
      robot.setWheelSpin(cam.spin, cam.spin);

      // Look at the middle of the model, pulled toward the active part once it is apart
      measureWorld();
      const call = robot.getCallouts(anchors);
      steps.forEach((st, i) => {
        if (st.at && call[i]) robot.parts[st.anchor]?.localToWorld(call[i].anchor.fromArray(st.at));
      });
      frameBox.getCenter(_w);
      let fx = _w.x;
      let fy = _w.y;
      let fz = _w.z;
      if (active >= 0 && active < N && call[active]) {
        const a = call[active].anchor;
        const pull = (v.pull ?? 0) * smoothstep(0.3, 0.9, e);
        fx += (a.x - fx) * pull;
        fy += (a.y - fy) * pull;
        fz += (a.z - fz) * pull;
      }
      if (snap) {
        cam.tx = fx;
        cam.ty = fy;
        cam.tz = fz;
        cam.az = v.az + idle;
        cam.el = v.el;
      } else {
        cam.tx = damp(cam.tx, fx, 2.4, dt);
        cam.ty = damp(cam.ty, fy, 2.4, dt);
        cam.tz = damp(cam.tz, fz, 2.4, dt);
      }
      target.set(cam.tx, cam.ty, cam.tz);
      placeCamera();
      const prevShift = offset.shiftX + offset.shiftY;
      if (snap) {
        // Converge the framing at once on the first frame, after a resize and with reduced motion
        for (let n = 0; n < 8; n++) {
          cam.dist = fitDist();
          placeCamera();
          projectParts();
          const c = centerShift();
          offset.shiftX = c.x;
          offset.shiftY = c.y;
          applyOffset();
        }
        snapView = false;
      } else {
        cam.dist = damp(cam.dist, fitDist(), 2.4, dt);
        placeCamera();
        projectParts();
        const c = centerShift();
        offset.shiftX = damp(offset.shiftX, c.x, 2.4, dt);
        offset.shiftY = damp(offset.shiftY, c.y, 2.4, dt);
        applyOffset();
      }
      projectParts();

      if (Math.abs(e - lastShadowExplode) > 0.002 || Math.abs(sh - lastShadowShell) > 0.002) {
        shadows.update();
        lastShadowExplode = e;
        lastShadowShell = sh;
      }

      // Highlight rim fades in after each change, and the other parts step back once the robot is apart
      const prevRim = rimLevel;
      rimLevel = damp(rimLevel, 1, 5 * k, dt);
      if (1 - rimLevel < 0.002) rimLevel = 1;
      const m = findRim();
      if (m) m.uniforms.intensity.value = rimLevel * rimStyle.intensity;
      const focusGoal = focusNames.size ? smoothstep(0.6, 1, e) : 0;
      focusLevel = damp(focusLevel, focusGoal, 4 * k, dt);
      if (Math.abs(focusGoal - focusLevel) < 0.002) focusLevel = focusGoal;
      if (focusLevel !== appliedLevel) applyDim(focusLevel);

      // Overlay: dots for the parts of the current state, a card and a leader line for the active one.
      // Parts apart get their dots once the robot is apart, a part of the closed robot only while it is active.
      const apartOn = smoothstep(0.55, 0.95, e) * (1 - sh);
      // The shell part keeps its card from closed down to its hover height
      const closedOn = smoothstep(HOVER_SHELL - 0.16, HOVER_SHELL - 0.04, sh) * (1 - smoothstep(0, 0.1, e));
      const pts = call.map((c) => toScreen(c.anchor));
      for (let i = 0; i < N; i++) {
        const p = pts[i];
        const d = dots[i];
        const on = steps[i].closed ? (i === active ? closedOn : 0) : apartOn;
        d.style.transform = `translate3d(${p.x.toFixed(1)}px, ${p.y.toFixed(1)}px, 0)`;
        d.style.opacity = p.ok && call[i]?.visible !== false ? (i === active ? on : on * 0.75).toFixed(3) : '0';
      }

      if (active !== lastActive) {
        lineT = 0;
        lastActive = active;
      }
      const s = active >= 0 && active < N ? steps[active] : null;
      const reached = s ? (s.closed ? closedOn > 0.9 : e > 0.75 && sh < 0.1) : false;
      const showLabel = layout !== 'small' && reached && call[active]?.visible !== false;
      label.classList.toggle('is-on', showLabel);
      let labelMoving = false;
      if (showLabel) {
        lineT = rm ? 1 : damp(lineT, 1, 4.5, dt);
        const p = pts[active];
        const lw = label.offsetWidth;
        const lh = label.offsetHeight;
        const goal = placeLabel(p, lw, lh);
        if (labelSnap || rm) {
          labelPos.x = goal.x;
          labelPos.y = goal.y;
          labelSnap = false;
        } else {
          const ox = labelPos.x;
          const oy = labelPos.y;
          labelPos.x = damp(labelPos.x, goal.x, 7, dt);
          labelPos.y = damp(labelPos.y, goal.y, 7, dt);
          labelMoving = Math.abs(labelPos.x - ox) + Math.abs(labelPos.y - oy) > 0.05;
        }
        const lx = labelPos.x;
        const ly = labelPos.y;
        label.style.transform = `translate3d(${lx.toFixed(1)}px, ${ly.toFixed(1)}px, 0)`;
        // Leader line: to the near side of the card, or to its top or bottom edge when the card sits above or below
        const lp = leaderPoints(p, lx, ly, lw, lh);
        const d = lp.map((q, n) => `${n ? 'L' : 'M'}${q.x.toFixed(1)} ${q.y.toFixed(1)}`).join(' ');
        for (const el of [casing, path]) {
          el.setAttribute('d', d);
          el.style.strokeDashoffset = (1 - lineT).toFixed(3);
          el.style.opacity = '1';
        }
      } else {
        lineT = 0;
        labelSnap = true;
        casing.style.opacity = '0';
        path.style.opacity = '0';
      }

      // Keep drawing while anything is still easing. Without reduced motion the idle sway keeps it going anyway.
      const settling =
        Math.abs(cam.explode - prevExplode) > 1e-4 ||
        Math.abs(cam.explode - explodeGoal) > 1e-3 ||
        Math.abs(cam.shell - prevShell) > 1e-4 ||
        Math.abs(cam.shell - shellGoal) > 1e-3 ||
        Math.abs(cam.lift - prevLift) > 1e-4 ||
        Math.abs(cam.lift - liftGoal) > 1e-3 ||
        Math.abs(cam.az - prev.az) > 1e-4 ||
        Math.abs(cam.el - prev.el) > 1e-4 ||
        Math.abs(cam.dist - prev.dist) > 1e-3 ||
        Math.abs(cam.tx - prev.tx) + Math.abs(cam.ty - prev.ty) + Math.abs(cam.tz - prev.tz) > 1e-3 ||
        Math.abs(cam.spin - prevSpin) > 1e-4 ||
        Math.abs(offset.shiftX + offset.shiftY - prevShift) > 0.02 ||
        rimLevel !== prevRim ||
        focusLevel !== focusGoal ||
        (showLabel && lineT < 0.999) ||
        labelMoving;
      return !rm || settling;
    });

    return () => {
      robot.dispose();
      shadows.dispose();
      lcdTextures.forEach((t) => t?.dispose());
      ownMaterials.forEach((mat) => mat.dispose());
      stage.dispose();
    };
  });

  updateLead();

  return () => {
    listeners.forEach((off) => off());
    disposeScene?.();
  };
}
