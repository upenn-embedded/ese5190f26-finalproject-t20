// Hero: a real time render of the finished DeskDozer, closed in its printed shell, nudging a block across the desk mat.
//
// The robot stays at the origin and the mat slides under it, so the loop never needs a reset: the mat grid is a
// repeating texture. One loop is five beats that follow the firmware
// state machine: PUSHING (push the block 20 cm), release, SEEKING (back off), WAITING, SEEKING (drive back to the
// block). The robot screen shows the matching Powerpuff sprite from assets/lcd. The scene runs at real speed. Route
// dots sit 5 cm apart, the largest push waypoint spacing the planner uses (app/src/planning/pathPlanning.ts). With targets that
// close the firmware pushes at its floor speed of 2.8 cm/s (push_to_target in firmware/src/main.c: 2.0 cm/s plus
// 0.08 rad/s steering over the 10 cm half track), so the push cruises at exactly that. Seek moves peak near 3.9 cm/s,
// under the 4 cm/s seek cap (firmware/src/constants.h).
//
// The camera drifts slowly, follows the cursor or device tilt a little, eases in on load and pulls back as the hero
// scrolls away. On wide screens the framing measures the wordmark and keeps the robot clear of it. With reduced
// motion, or after the visitor presses Pause, the scene holds one still frame.

import { THREE, mountScene, createStage, createBlobShadow, createPointer, isCoarsePointer, prefersReducedMotion, onReducedMotionChange } from '../lib/three-kit.js';
import { createDeskDozer, createPushBlock, DIMS } from '../lib/robot.js';
import { clamp, damp, easeInOutSine, easeOutCubic } from '../lib/scroll.js';

const STATES = {
  WAITING: { file: 'assets/lcd/waiting.png', accent: '#4FC3FF', label: 'Waiting' },
  SEEKING: { file: 'assets/lcd/seeking.png', accent: '#FF4F9A', label: 'Seeking' },
  PUSHING: { file: 'assets/lcd/pushing.png', accent: '#6BE38A', label: 'Pushing' },
};

// One loop. `from` and `to` are robot travel in cm inside the loop. The push ramps up over PUSH_RAMP seconds, cruises
// at PUSH_SPEED and ramps down again. The other moves use a sine ease.
const PUSH_CM = 20;
const PUSH_SPEED = 2.8;
const PUSH_RAMP = 0.9;
const BACK_CM = 7;
const BEATS = [
  { id: 'push', dur: PUSH_CM / PUSH_SPEED + PUSH_RAMP, from: 0, to: PUSH_CM, state: 'PUSHING', cruise: true },
  { id: 'release', dur: 0.9, from: PUSH_CM, to: PUSH_CM, state: 'SEEKING' },
  { id: 'reverse', dur: 2.8, from: PUSH_CM, to: PUSH_CM - BACK_CM, state: 'SEEKING' },
  { id: 'wait', dur: 2.4, from: PUSH_CM - BACK_CM, to: PUSH_CM - BACK_CM, state: 'WAITING' },
  { id: 'approach', dur: 2.8, from: PUSH_CM - BACK_CM, to: PUSH_CM, state: 'SEEKING' },
];
const LOOP = BEATS.reduce((t, b) => t + b.dur, 0);
const START_AT = 1.6; // start a little into the push so the first frame already shows motion

// Screen brightness. The window screen is small, so it runs a little brighter than the open build LCD would, and
// still under the bloom threshold so the sprite keeps its pixels.
const LCD_INTENSITY = 1.35;
// Camera rest pose: front right and high enough that the top of the shell reads, with the lettering, the round cap
// and the screen in its window. The window sits on the corner nearest the camera.
const REST = { az: -0.62, el: 0.5, dist: 76, target: [4.5, 4.6, 0] };

const BLOCK = { w: 7, d: 7, h: 6.5 };
const CONTACT_X = DIMS.bladeFace + BLOCK.w / 2 + 0.05;
const TILE_CM = 50;
const GROUND_CM = 640;

// Fraction of a cruise move done after `local` seconds: constant acceleration for PUSH_RAMP, then PUSH_SPEED, then
// constant deceleration.
function cruiseFraction(local, dur, dist) {
  const r = PUSH_RAMP;
  const v = PUSH_SPEED;
  let d;
  if (local < r) d = (v * local * local) / (2 * r);
  else if (local > dur - r) d = dist - (v * (dur - local) ** 2) / (2 * r);
  else d = v * (local - r / 2);
  return clamp(d / dist);
}

// Where the loop is at time t: robot travel, beat, progress inside the beat, and the loop index.
function sampleLoop(t) {
  const k = Math.floor(t / LOOP);
  let local = t - k * LOOP;
  for (const b of BEATS) {
    if (local <= b.dur) {
      const u = b.dur ? local / b.dur : 1;
      const f = b.cruise ? cruiseFraction(local, b.dur, Math.abs(b.to - b.from)) : easeInOutSine(u);
      const travel = b.from + (b.to - b.from) * f;
      return { k, beat: b, u, s: k * PUSH_CM + travel };
    }
    local -= b.dur;
  }
  const last = BEATS[BEATS.length - 1];
  return { k, beat: last, u: 1, s: k * PUSH_CM + last.to };
}

// Tileable mat texture: one 50 cm tile with a 10 cm grid, a stronger line every 50 cm, and fine speckle.
function matTexture(renderer) {
  const px = 1024;
  const c = document.createElement('canvas');
  c.width = c.height = px;
  const g = c.getContext('2d');
  g.fillStyle = '#111319';
  g.fillRect(0, 0, px, px);
  let seed = 7;
  const rnd = () => ((seed = (seed * 16807) % 2147483647) / 2147483647);
  for (let i = 0; i < 14000; i++) {
    g.fillStyle = `rgba(255,255,255,${rnd() * 0.03})`;
    g.fillRect(rnd() * px, rnd() * px, 1.6, 1.6);
  }
  const step = px / 5;
  for (let i = 0; i < 5; i++) {
    const strong = i === 0;
    g.fillStyle = strong ? 'rgba(255,255,255,0.2)' : 'rgba(255,255,255,0.1)';
    const w = strong ? 3 : 2;
    g.fillRect(i * step - w / 2, 0, w, px);
    g.fillRect(0, i * step - w / 2, px, w);
  }
  // keep the strong line visible on both tile edges
  g.fillStyle = 'rgba(255,255,255,0.2)';
  g.fillRect(px - 1.5, 0, 1.5, px);
  g.fillRect(0, px - 1.5, px, 1.5);
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(GROUND_CM / TILE_CM, GROUND_CM / TILE_CM);
  tex.anisotropy = renderer.capabilities.getMaxAnisotropy();
  return tex;
}

// Radial alpha so the mat dissolves into the page instead of ending in an edge.
function fadeTexture() {
  const px = 512;
  const c = document.createElement('canvas');
  c.width = c.height = px;
  const g = c.getContext('2d');
  const grad = g.createRadialGradient(px / 2, px / 2, 0, px / 2, px / 2, px / 2);
  grad.addColorStop(0, '#fff');
  grad.addColorStop(0.18, '#fff');
  grad.addColorStop(0.42, '#555');
  grad.addColorStop(0.7, '#000');
  g.fillStyle = grad;
  g.fillRect(0, 0, px, px);
  const tex = new THREE.CanvasTexture(c);
  return tex;
}

function ringTexture() {
  const px = 256;
  const c = document.createElement('canvas');
  c.width = c.height = px;
  const g = c.getContext('2d');
  const r = px / 2;
  const grad = g.createRadialGradient(r, r, 0, r, r, r);
  grad.addColorStop(0, 'rgba(255,255,255,0)');
  grad.addColorStop(0.52, 'rgba(255,255,255,0)');
  grad.addColorStop(0.62, 'rgba(255,255,255,0.10)');
  grad.addColorStop(0.8, 'rgba(255,255,255,1)');
  grad.addColorStop(0.86, 'rgba(255,255,255,1)');
  grad.addColorStop(0.92, 'rgba(255,255,255,0.18)');
  grad.addColorStop(1, 'rgba(255,255,255,0)');
  g.fillStyle = grad;
  g.fillRect(0, 0, px, px);
  return new THREE.CanvasTexture(c);
}

function lineTexture() {
  const c = document.createElement('canvas');
  c.width = 256;
  c.height = 8;
  const g = c.getContext('2d');
  const grad = g.createLinearGradient(0, 0, 256, 0);
  grad.addColorStop(0, 'rgba(255,255,255,0)');
  grad.addColorStop(0.2, 'rgba(255,255,255,0.9)');
  grad.addColorStop(0.85, 'rgba(255,255,255,0.9)');
  grad.addColorStop(1, 'rgba(255,255,255,0)');
  g.fillStyle = grad;
  g.fillRect(0, 0, 256, 8);
  return new THREE.CanvasTexture(c);
}

function dotSprite() {
  const px = 64;
  const c = document.createElement('canvas');
  c.width = c.height = px;
  const g = c.getContext('2d');
  const grad = g.createRadialGradient(px / 2, px / 2, 0, px / 2, px / 2, px / 2);
  grad.addColorStop(0, 'rgba(255,255,255,1)');
  grad.addColorStop(0.35, 'rgba(255,255,255,0.45)');
  grad.addColorStop(1, 'rgba(255,255,255,0)');
  g.fillStyle = grad;
  g.fillRect(0, 0, px, px);
  return new THREE.CanvasTexture(c);
}

function loadPixelTexture(url) {
  return new THREE.TextureLoader().loadAsync(url).then((tex) => {
    tex.colorSpace = THREE.SRGBColorSpace;
    tex.magFilter = THREE.NearestFilter;
    tex.minFilter = THREE.LinearMipmapLinearFilter;
    tex.anisotropy = 4;
    return tex;
  });
}

const wrap = (v, period) => ((((v + period / 2) % period) + period) % period) - period / 2;

export async function mount(section, ctx) {
  const stageEl = section.querySelector('[data-hero-stage]');
  const stateEl = section.querySelector('[data-hero-state]');
  const stateNameEl = section.querySelector('[data-hero-state-name]');
  const pauseBtn = section.querySelector('[data-hero-pause]');
  const pauseLabel = section.querySelector('[data-hero-pause-label]');
  const wordEl = section.querySelector('.hero__word');
  const titleEl = section.querySelector('.hero__title');
  if (!stageEl) return;

  const result = await mountScene(stageEl, async () => {
    const coarse = isCoarsePointer();
    const small = Math.min(window.innerWidth, window.innerHeight) < 700;
    const lite = coarse || small;
    let reduced = prefersReducedMotion();

    const stage = await createStage(stageEl, {
      camera: { fov: 24, near: 1, far: 1200, position: [60, 30, -60], target: [3, 5, 0] },
      exposure: 1.02,
      // A low environment keeps the white shell from going flat: the key light shapes it, the walls fall off.
      envIntensity: 0.1,
      bloom: { strength: 0.4, radius: 0.55, threshold: 2.2 },
      maxDpr: lite ? 1.6 : 2,
      // demand: the frame callback asks for the next frame while the scene animates, so a paused or reduced
      // motion scene costs nothing
      frameloop: 'demand',
      offscreenMargin: '0%',
    });
    const { scene, camera, renderer } = stage;
    scene.fog = new THREE.Fog(0x07080b, 140, 330);

    // == lights, tuned for the cm scale of robot.js ==
    // Key: a soft spot overhead and a little behind, so the shell top reads brightest, the walls step down, and the
    // mat gets a pool of light that falls off into the dark.
    const key = new THREE.SpotLight(0xfff1e4, 2.4, 0, 0.44, 1, 0);
    key.position.set(-25, 150, 20);
    key.castShadow = true;
    key.shadow.mapSize.set(lite ? 1024 : 2048, lite ? 1024 : 2048);
    key.shadow.radius = 5;
    key.shadow.bias = -0.0002;
    key.shadow.normalBias = 0.04;
    key.shadow.camera.near = 60;
    key.shadow.camera.far = 320;
    key.target.position.set(8, 0, 0);
    scene.add(key, key.target);

    const fill = new THREE.DirectionalLight(0xd6e4ff, 0.3);
    fill.position.set(-20, 40, 90);
    scene.add(fill);

    const rim = (color, pos, intensity) => {
      const s = new THREE.SpotLight(color, intensity, 0, 0.42, 0.9, 0);
      s.position.set(...pos);
      s.target.position.set(4, 4, 0);
      scene.add(s, s.target);
      return s;
    };
    rim(0xff4f9a, [-80, 24, -10], 2.4);
    rim(0x4fc3ff, [-5, 26, -90], 2.6);
    rim(0x6be38a, [90, 22, -60], 0.2);

    // == ground ==
    const fadeTex = fadeTexture();
    const matTex = matTexture(renderer);
    const ground = new THREE.Mesh(
      new THREE.PlaneGeometry(GROUND_CM, GROUND_CM).rotateX(-Math.PI / 2),
      new THREE.MeshStandardMaterial({ map: matTex, alphaMap: fadeTex, transparent: true, roughness: 0.74, metalness: 0, color: 0xc4c6cc }),
    );
    ground.receiveShadow = true;
    ground.renderOrder = -2;
    ground.position.set(10, 0, 0);
    scene.add(ground);

    // == robot ==
    // The finished robot with its shell closed, as in the owner's photo. The shell hides the wiring, so none is built.
    // The screen stays under the bloom threshold and the halo stays faint, so the sprite reads instead of glowing out.
    const robot = createDeskDozer({ detail: lite ? 'low' : 'high', shell: true, wires: false, lcdIntensity: LCD_INTENSITY, lcdGlow: 0.22 });
    scene.add(robot.group);

    const textures = {};
    await Promise.all(
      Object.entries(STATES).map(([name, s]) =>
        loadPixelTexture(new URL(s.file, ctx.base).href).then((t) => {
          textures[name] = t;
        }),
      ),
    );
    let shownState = null;
    const showState = (name) => {
      if (name === shownState) return;
      shownState = name;
      const s = STATES[name];
      if (textures[name]) robot.setLcdTexture(textures[name], s.accent);
      if (stateEl) {
        stateEl.hidden = false;
        stateEl.style.setProperty('--state-color', s.accent);
        if (stateNameEl) stateNameEl.textContent = s.label;
      }
    };

    // == pushed block ==
    // A blue block, like object 1 in the app, so it never blends into the white shell
    const block = createPushBlock({ ...BLOCK, color: '#3E5F86' });
    block.material.clearcoat = 0.25;
    const blockShadow = createBlobShadow({ width: BLOCK.w * 2, depth: BLOCK.d * 2, opacity: 0.7, softness: 0.7 });
    blockShadow.position.y = 0.03;
    block.group.add(blockShadow);
    scene.add(block.group);

    // == a little dust just above the mat, drifting with the air as the mat slides by ==
    const MOTES = lite ? 24 : 48;
    const moteBox = { x: 90, y: 5, z: 46 };
    const moteSeed = new Float32Array(MOTES * 4);
    for (let i = 0; i < moteSeed.length; i++) moteSeed[i] = Math.random();
    const motePos = new Float32Array(MOTES * 3);
    const motesGeo = new THREE.BufferGeometry();
    motesGeo.setAttribute('position', new THREE.BufferAttribute(motePos, 3));
    const motes = new THREE.Points(
      motesGeo,
      new THREE.PointsMaterial({ map: dotSprite(), color: new THREE.Color('#ffe9d6'), size: 0.3, sizeAttenuation: true, transparent: true, opacity: 0.22, depthWrite: false, blending: THREE.AdditiveBlending }),
    );
    motes.frustumCulled = false;
    motes.renderOrder = 3;
    scene.add(motes);
    const placeMotes = (t, s) => {
      for (let i = 0; i < MOTES; i++) {
        const a = moteSeed[i * 4];
        const b = moteSeed[i * 4 + 1];
        const c = moteSeed[i * 4 + 2];
        const d = moteSeed[i * 4 + 3];
        motePos[i * 3] = wrap(a * moteBox.x - s + Math.sin(t * 0.13 + d * 9) * 3, moteBox.x) + 12;
        motePos[i * 3 + 1] = 0.4 + ((b * moteBox.y + t * (0.12 + d * 0.18)) % moteBox.y);
        motePos[i * 3 + 2] = (c - 0.5) * moteBox.z + Math.cos(t * 0.11 + a * 7) * 2.5;
      }
      motesGeo.attributes.position.needsUpdate = true;
    };

    // == route: target ring, guide line and waypoint dots 5 cm apart ==
    const routeColor = new THREE.Color('#7fd3ff').multiplyScalar(1.5);
    const ring = new THREE.Mesh(
      new THREE.PlaneGeometry(17, 17).rotateX(-Math.PI / 2),
      new THREE.MeshBasicMaterial({ map: ringTexture(), color: new THREE.Color('#8ef0a8').multiplyScalar(1.7), transparent: true, depthWrite: false, blending: THREE.AdditiveBlending, fog: true }),
    );
    ring.position.y = 0.05;
    ring.renderOrder = 2;
    scene.add(ring);

    const guide = new THREE.Mesh(
      new THREE.PlaneGeometry(1, 0.22).rotateX(-Math.PI / 2),
      new THREE.MeshBasicMaterial({ map: lineTexture(), color: routeColor, transparent: true, opacity: 0.55, depthWrite: false, blending: THREE.AdditiveBlending }),
    );
    guide.position.y = 0.04;
    guide.renderOrder = 2;
    scene.add(guide);

    const DOTS = PUSH_CM / 5 + 1;
    const dots = new THREE.InstancedMesh(
      new THREE.CircleGeometry(0.55, 20).rotateX(-Math.PI / 2),
      new THREE.MeshBasicMaterial({ color: routeColor, transparent: true, depthWrite: false, blending: THREE.AdditiveBlending }),
      DOTS,
    );
    dots.renderOrder = 2;
    dots.frustumCulled = false;
    scene.add(dots);
    const _m = new THREE.Matrix4();
    const _p = new THREE.Vector3();
    const _q = new THREE.Quaternion();
    const _s = new THREE.Vector3();

    // == camera rig ==
    const target = new THREE.Vector3(...REST.target);
    const rig = { az: REST.az, el: REST.el, dist: REST.dist };
    const look = { x: 0, y: 0 };
    const pointer = createPointer(window, { lambda: 2.2 });
    let tilt = null;
    const onTilt = (e) => {
      if (e.gamma == null || e.beta == null) return;
      tilt = { x: clamp(e.gamma / 28, -1, 1), y: clamp((e.beta - 50) / 30, -1, 1) };
    };
    if (coarse) window.addEventListener('deviceorientation', onTilt, { passive: true });

    let framing = { shiftX: 0, shiftY: 0, distMul: 1 };
    // Extra shift and pull back from measuring the wordmark (fit) and the eased values in use (cur)
    const fit = { shift: 0, dist: 1 };
    const cur = { shift: 0, dist: 1 };
    const setView = () => {
      const { width: w, height: h } = stage.size;
      camera.setViewOffset(w, h, -(framing.shiftX + cur.shift) * w, -framing.shiftY * h, w, h);
      camera.updateProjectionMatrix();
    };

    // Robot and block at the blade, as a box to project. Only what is drawn counts: the parts hidden inside the
    // closed shell and the flat helper quads (baked shadow, glows) are left out. The target ring counts where it
    // rests under the block at the end of a push, out to the edge of its soft glow (the 8.5 cm plane radius), so it
    // stays inside the frame. On its way in from the right it may still start past the edge.
    const fitBox = new THREE.Box3();
    const _box = new THREE.Box3();
    robot.group.updateMatrixWorld(true);
    robot.group.traverseVisible((o) => {
      if (!o.isMesh || o.name === 'contactShadow' || o.material?.blending === THREE.AdditiveBlending) return;
      if (!o.geometry.boundingBox) o.geometry.computeBoundingBox();
      fitBox.union(_box.copy(o.geometry.boundingBox).applyMatrix4(o.matrixWorld));
    });
    fitBox.max.x = Math.max(fitBox.max.x, CONTACT_X + BLOCK.w / 2);
    const fitCorners = [];
    for (let i = 0; i < 8; i++) {
      fitCorners.push(new THREE.Vector3(i & 1 ? fitBox.max.x : fitBox.min.x, i & 2 ? fitBox.max.y : fitBox.min.y, i & 4 ? fitBox.max.z : fitBox.min.z));
    }
    // The ring lies flat on the mat, so it is sampled as a circle rather than grown into the box
    const RING_FIT = 8.5;
    for (let i = 0; i < 24; i++) {
      const a = (i / 24) * Math.PI * 2;
      fitCorners.push(new THREE.Vector3(CONTACT_X + Math.cos(a) * RING_FIT, 0, Math.sin(a) * RING_FIT));
    }
    const probe = camera.clone();
    const _v = new THREE.Vector3();
    // Screen x extent of the robot in px for one camera azimuth and distance factor, with no extra shift
    const extentAt = (az, distK) => {
      const { width: w, height: h } = stage.size;
      const d = rig.dist * framing.distMul * distK;
      probe.aspect = w / h;
      probe.position.set(target.x + Math.cos(rig.el) * Math.cos(az) * d, target.y + Math.sin(rig.el) * d, target.z - Math.cos(rig.el) * Math.sin(az) * d);
      probe.lookAt(target);
      probe.setViewOffset(w, h, -framing.shiftX * w, -framing.shiftY * h, w, h);
      probe.updateProjectionMatrix();
      probe.updateMatrixWorld();
      let lo = Infinity;
      let hi = -Infinity;
      for (const c of fitCorners) {
        const x = (_v.copy(c).project(probe).x * 0.5 + 0.5) * w;
        lo = Math.min(lo, x);
        hi = Math.max(hi, x);
      }
      return { lo, hi };
    };
    // Right edge of the wordmark at its resting tracking, in stage px. The intro animates letter spacing, so the
    // difference to the resting value is taken off.
    const wordRight = () => {
      const r = wordEl.getBoundingClientRect();
      if (!r.width) return null;
      const cs = getComputedStyle(titleEl);
      const size = parseFloat(cs.fontSize) || 0;
      const rest = (parseFloat(cs.getPropertyValue('--title-track')) || 0) * size;
      const now = parseFloat(cs.letterSpacing);
      const extra = Number.isFinite(now) ? (now - rest) * wordEl.textContent.trim().length : 0;
      return r.right - extra - stageEl.getBoundingClientRect().left;
    };
    const GAP = 48;
    const measureFit = () => {
      fit.shift = 0;
      fit.dist = 1;
      const { width: w, height: h } = stage.size;
      if (!wordEl || !titleEl || w / h <= 0.8 || !w) return;
      const right = wordRight();
      if (right == null) return;
      // Allow for most of the slow drift of the camera around its rest azimuth (up to 0.16 rad, see placeCamera).
      // At the far end of the drift the ring may graze the margin, never the edge.
      const swing = 0.1;
      for (let distK = 1; distK <= 1.9; distK += 0.05) {
        const a = extentAt(rig.az - swing, distK);
        const b = extentAt(rig.az, distK);
        const c = extentAt(rig.az + swing, distK);
        const lo = Math.min(a.lo, b.lo, c.lo);
        const hi = Math.max(a.hi, b.hi, c.hi);
        const need = Math.max(0, right + GAP - lo);
        fit.shift = need / w;
        fit.dist = distK;
        if (hi + need <= w - Math.max(40, w * 0.045)) break;
      }
    };

    const applyFraming = (size) => {
      const { width: w, height: h } = size;
      const aspect = w / h;
      if (aspect > 0.8) {
        // Wide: the robot sits in the right part of the frame, the copy owns the left.
        framing = { shiftX: clamp(0.24 - (1.6 - aspect) * 0.08, 0.19, 0.24), shiftY: 0.03, distMul: 1 + Math.max(0, 1.6 - aspect) * 1.2 };
      } else {
        // Tall screens: the copy sits on top and the robot fills the space between it and the numbers.
        // Keep it in sync with the stacked layout media query in hero.css.
        framing = { shiftX: 0.03, shiftY: 0.08, distMul: 1.02 / Math.max(0.42, aspect) };
      }
      measureFit();
      setView();
      stage.invalidate();
    };
    stage.onResize(applyFraming);

    // == scroll progress through the hero ==
    let scrollP = 0;
    let scrollTarget = 0;
    const readScroll = () => {
      const r = section.getBoundingClientRect();
      scrollTarget = clamp(-r.top / Math.max(1, r.height));
    };
    window.addEventListener('scroll', readScroll, { passive: true });
    readScroll();
    scrollP = scrollTarget;

    let loopTime = START_AT;
    let intro = reduced ? 1 : 0;

    function placeScene(t) {
      const { beat, u, s, k } = sampleLoop(t);
      showState(beat.state);

      robot.setWheelSpin(s / DIMS.wheelRadius, s / DIMS.wheelRadius);

      // the mat slides backward by the robot travel
      matTex.offset.x = (s / TILE_CM) % 1;
      placeMotes(t, s);

      // the block is held at the blade while pushing and rests on the mat otherwise
      const pushEnd = k * PUSH_CM + PUSH_CM;
      const onBlade = beat.id === 'push';
      const blockX = onBlade ? CONTACT_X : CONTACT_X + (pushEnd - s);
      block.group.position.set(blockX, 0, 0);

      // target for the current push, then the next target fades in while the robot waits and approaches
      let targetX;
      let ringAlpha;
      let pulse = 0;
      if (beat.id === 'push') {
        targetX = CONTACT_X + (pushEnd - s);
        ringAlpha = 1;
      } else if (beat.id === 'release' || beat.id === 'reverse') {
        targetX = CONTACT_X + (pushEnd - s);
        const fadeU = beat.id === 'release' ? u * 0.25 : 0.25 + u * 0.75;
        ringAlpha = 1 - easeInOutSine(fadeU);
        if (beat.id === 'release') pulse = Math.sin(Math.PI * u);
      } else {
        targetX = CONTACT_X + (pushEnd + PUSH_CM - s);
        const fadeU = beat.id === 'wait' ? u * 0.6 : 0.6 + u * 0.4;
        ringAlpha = easeInOutSine(fadeU);
      }
      ring.position.x = targetX;
      ring.material.opacity = ringAlpha;
      ring.scale.setScalar(1 + pulse * 0.18);

      // guide line from the blade to the target
      const lineStart = DIMS.bladeFace + 1;
      const len = Math.max(0.01, targetX - lineStart);
      guide.scale.x = len;
      guide.position.x = lineStart + len / 2;
      guide.material.opacity = 0.5 * ringAlpha;

      // waypoints every 5 cm back from the target, hidden once they pass under the blade or block
      const hideBefore = (onBlade || beat.id === 'approach' || beat.id === 'wait') ? blockX + BLOCK.w / 2 - 0.5 : DIMS.bladeFace;
      for (let i = 0; i < DOTS; i++) {
        const x = targetX - i * 5;
        const vis = clamp((x - hideBefore) / 2.5) * ringAlpha;
        _p.set(x, 0.045, 0);
        _s.setScalar(Math.max(0.0001, vis * (i === 0 ? 0 : 1)));
        _m.compose(_p, _q, _s);
        dots.setMatrixAt(i, _m);
      }
      dots.instanceMatrix.needsUpdate = true;
    }

    function placeCamera(dt, time) {
      const drift = reduced ? 0 : 1;
      const p = pointer;
      pointer.update(dt);
      const tx = tilt ? tilt.x : p.x;
      const ty = tilt ? tilt.y : p.y;
      look.x = damp(look.x, tx * drift, 2.4, dt);
      look.y = damp(look.y, ty * drift, 2.4, dt);
      scrollP = damp(scrollP, scrollTarget, 6, dt);

      const ie = easeOutCubic(intro);
      const az = rig.az + drift * 0.16 * Math.sin((time * Math.PI * 2) / 46) + look.x * 0.13 - (1 - ie) * 0.32 + scrollP * 0.18;
      const el = rig.el + drift * 0.035 * Math.sin((time * Math.PI * 2) / 31 + 1.3) + look.y * 0.045 + (1 - ie) * 0.12 + scrollP * 0.3;
      const dist = rig.dist * framing.distMul * cur.dist * (1 + drift * 0.035 * Math.sin((time * Math.PI * 2) / 37) + (1 - ie) * 0.38 + scrollP * 0.35);
      camera.position.set(
        target.x + Math.cos(el) * Math.cos(az) * dist,
        target.y + Math.sin(el) * dist,
        target.z - Math.cos(el) * Math.sin(az) * dist,
      );
      camera.lookAt(target);
    }

    // The first fit starts the eased values there, later fits (fonts, resize) ease toward the new value
    applyFraming(stage.size);
    cur.shift = fit.shift;
    cur.dist = fit.dist;
    setView();
    if (document.fonts?.ready) document.fonts.ready.then(() => applyFraming(stage.size));

    let paused = false;
    let resumed = false;
    let driftTime = 0;
    const still = () => reduced || paused;

    placeScene(loopTime);
    placeCamera(0, 0);

    const offFrame = stage.onFrame(({ dt: rawDt }) => {
      const dt = resumed ? 0 : rawDt;
      resumed = false;
      if (still()) {
        cur.shift = fit.shift;
        cur.dist = fit.dist;
        setView();
        placeCamera(0, driftTime);
        return false;
      }
      if (Math.abs(cur.shift - fit.shift) > 1e-5 || Math.abs(cur.dist - fit.dist) > 1e-5) {
        cur.shift = damp(cur.shift, fit.shift, 3, dt);
        cur.dist = damp(cur.dist, fit.dist, 3, dt);
        setView();
      }
      driftTime += dt;
      loopTime += dt;
      intro = Math.min(1, intro + dt / 2.8);
      placeScene(loopTime);
      placeCamera(dt, driftTime);
      return true;
    });

    const syncPause = () => {
      section.classList.toggle('is-paused', paused);
      if (!pauseBtn) return;
      pauseBtn.hidden = reduced;
      pauseBtn.dataset.state = paused ? 'paused' : 'playing';
      if (pauseLabel) pauseLabel.textContent = paused ? 'Play' : 'Pause';
      pauseBtn.setAttribute('aria-label', paused ? 'Play the animation' : 'Pause the animation');
    };
    const onPause = () => {
      paused = !paused;
      if (!paused) resumed = true;
      syncPause();
      stage.invalidate();
    };
    pauseBtn?.addEventListener('click', onPause);
    syncPause();

    const offReduced = onReducedMotionChange((value) => {
      reduced = value;
      if (!reduced) resumed = true;
      syncPause();
      stage.invalidate();
    });
    stage.invalidate();

    return () => {
      offFrame();
      offReduced();
      pauseBtn?.removeEventListener('click', onPause);
      if (pauseBtn) pauseBtn.hidden = true;
      section.classList.remove('is-paused');
      pointer.dispose();
      window.removeEventListener('deviceorientation', onTilt);
      window.removeEventListener('scroll', readScroll);
      Object.values(textures).forEach((t) => t.dispose());
      robot.dispose();
      stage.dispose();
    };
  });

  return result || undefined;
}
