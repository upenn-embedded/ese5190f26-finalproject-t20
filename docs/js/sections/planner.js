// Planner section. A live simulation that runs the real app planner (js/vendor/planner.js) in the browser.
// The user drags block targets on a true scale desk mat, the planner runs in a module worker, and the result is
// drawn as glowing paths, turned into GO_TO commands, framed into the exact UART packet bytes, and played back
// with the robot model driving and pushing.

import * as P from 'planner';

// three.js, the robot model and the line addons load only when WebGL works (see loadSceneLibs),
// so a browser without WebGL never downloads them. The status, command list and packet still run.
const motionQuery = window.matchMedia('(prefers-reduced-motion: reduce)');
const prefersReducedMotion = () => motionQuery.matches;
const isCoarsePointer = () => window.matchMedia('(pointer: coarse)').matches;

async function loadSceneLibs() {
  const [kit, robotLib, l2, lg, lm, ls2, lsg] = await Promise.all([
    import('../lib/three-kit.js'),
    import('../lib/robot.js'),
    import('three/addons/lines/Line2.js'),
    import('three/addons/lines/LineGeometry.js'),
    import('three/addons/lines/LineMaterial.js'),
    import('three/addons/lines/LineSegments2.js'),
    import('three/addons/lines/LineSegmentsGeometry.js'),
  ]);
  return { ...kit, ...robotLib, ...l2, ...lg, ...lm, ...ls2, ...lsg };
}

const L = P.TABLE_LENGTH; // 120 cm along x
const W = P.TABLE_WIDTH; // 100 cm along y
const BLOCK_H = 6;
const SYNC = [0xa5, 0x5a, 0xc3, 0x3d]; // firmware/src/uart/PROTOCOL.md and WebServer.ino writePacketHeader
const PLAN_BUDGET_MS = 4000;

const COLOR_HEX = { seek: '#ff4f9a', push: '#6be38a', target: '#4fc3ff', warn: '#ffc14f', bad: '#ff6b6b', white: '#ffffff' };
// A finger hides what it drags, so on touch the target floats this many CSS px above the fingertip.
const TOUCH_LIFT = 44;
const BLOCK_COLORS = ['#f4efe6', '#e9eef6', '#f1ebe0'];
const OP_STYLE = {
  WAITING: { color: '#4fc3ff', file: 'waiting.png', alt: 'Robot screen showing WAITING with Bubbles' },
  SEEKING: { color: '#ff4f9a', file: 'seeking.png', alt: 'Robot screen showing SEEKING with Blossom' },
  PUSHING: { color: '#6be38a', file: 'pushing.png', alt: 'Robot screen showing PUSHING with Buttercup' },
};

// Scenarios. The first is the documented example board. The rest were found offline by sampling layouts and
// keeping only boards the real planner solves. The planner still runs live on each one.
const RECT = (w, h) => [[-w / 2, -h / 2], [w / 2, -h / 2], [w / 2, h / 2], [-w / 2, h / 2]];
const DEFAULT_SCENARIO = {
  blocks: [
    { pts: RECT(12, 8), c: [60, 45], t: [90, 70] },
    { pts: RECT(8, 8), c: [45, 78], t: [62, 82] },
    { pts: RECT(6, 10), c: [95, 25], t: [95, 25] },
  ],
};

// ---------------------------------------------------------------------------------------------
// Planning core. These functions are also stringified into the worker, so they must not use module scope.

function planAll(P, objects, positions, budgetMs) {
  const moved = positions.filter((p) => Math.abs(p.dx) > 1e-9 || Math.abs(p.dy) > 1e-9).map((p) => p.id).sort();
  if (!moved.length) return { status: 'nothing', attempts: 0, orders: 0, ms: 0 };
  const perms = (list) => (list.length <= 1 ? [list] : list.flatMap((item, i) => perms([...list.slice(0, i), ...list.slice(i + 1)]).map((rest) => [item, ...rest])));
  const orders = perms(moved);
  const t0 = performance.now();
  let best = null;
  let attempts = 0;
  for (const order of orders) {
    attempts++;
    const cycles = [];
    const done = [];
    let robotStart = P.INITIAL_ROBOT_POSE;
    let failure = null;
    for (const id of order) {
      const board = P.objectsAfterMoves(objects, positions, done);
      const route = P.planObjectMove(board, id, positions, robotStart, done[done.length - 1]);
      if (route.status !== 'found') {
        failure = { id, status: route.status, index: cycles.length, route };
        break;
      }
      cycles.push({ selectedObjectId: id, robotStart, route });
      robotStart = route.waypoints[route.waypoints.length - 1];
      done.push(id);
    }
    if (!failure) return { status: 'found', order, cycles, attempts, orders: orders.length, ms: performance.now() - t0 };
    if (!best || failure.index > best.failure.index) best = { order, cycles, failure };
    if (performance.now() - t0 > budgetMs) break;
  }
  return {
    status: best.failure.status,
    failedId: best.failure.id,
    order: best.order,
    cycles: best.cycles,
    attempts,
    orders: orders.length,
    ms: performance.now() - t0,
  };
}

// Tries each variant of the target positions in order (nearest first) and stops at the first board that gets a
// full route. Used by "Find a spot that works" after a failed plan.
function planNearby(P, objects, variants, budgetMs) {
  const t0 = performance.now();
  let tried = 0;
  for (let i = 0; i < variants.length; i++) {
    const left = budgetMs - (performance.now() - t0);
    if (left <= 0) break;
    tried++;
    const result = planAll(P, objects, variants[i], left);
    if (result.status === 'found') return { status: 'found', index: i, result, tried, ms: performance.now() - t0 };
  }
  return { status: 'none', tried, ms: performance.now() - t0 };
}

// Workers ignore the page import map, so the worker gets the same versioned URL the page resolved
// for 'planner' (assemble.mjs adds ?v=<hash>), and never a stale cached bundle.
function plannerModuleUrl() {
  try {
    if (typeof import.meta.resolve === 'function') return import.meta.resolve('planner');
  } catch {
    // fall through to the import map
  }
  try {
    const map = JSON.parse(document.querySelector('script[type="importmap"]')?.textContent || '{}');
    if (map.imports && map.imports.planner) return new URL(map.imports.planner, document.baseURI).href;
  } catch {
    // fall through to the plain path
  }
  return new URL('../vendor/planner.js', import.meta.url).href;
}
function workerSource() {
  return `import * as P from ${JSON.stringify(plannerModuleUrl())};\n${planAll.toString()}\n${planNearby.toString()}\nself.onmessage = (e) => {\n  const { id, kind, objects, positions, variants, budgetMs } = e.data;\n  let result;\n  try { result = kind === 'nearby' ? planNearby(P, objects, variants, budgetMs) : planAll(P, objects, positions, budgetMs); } catch (err) { result = { status: 'error', message: String((err && err.message) || err) }; }\n  self.postMessage({ id, result });\n};\nself.postMessage({ ready: true });`;
}

// Probes many candidate boards at once for "Find a spot that works". Boards that get a route plan in a few ms,
// while some that fail search for seconds, so each probe gets its own worker and a short time limit, and a few
// run side by side. The nearest candidate that gets a route wins. Resolves to null when workers are unavailable.
function probeNearby(objects, variants, { perProbeMs = 300, totalMs = 6000, poolSize = 3 } = {}) {
  if (typeof Worker === 'undefined') return Promise.resolve(null);
  return new Promise((resolve) => {
    const t0 = performance.now();
    const state = variants.map(() => 'queued');
    const results = [];
    const live = new Set();
    let next = 0;
    let done = false;
    let failedSpawn = false;
    const finish = (value) => {
      if (done) return;
      done = true;
      for (const slot of live) {
        clearTimeout(slot.timer);
        slot.worker.terminate();
      }
      live.clear();
      resolve(value);
    };
    const settle = () => {
      // The nearest found candidate wins once every nearer one has failed or timed out.
      for (let i = 0; i < state.length; i++) {
        if (state[i] === 'found') return finish({ status: 'found', index: i, result: results[i], tried: i + 1, ms: performance.now() - t0 });
        if (state[i] === 'queued' || state[i] === 'running') break;
      }
      if (state.every((v) => v !== 'queued' && v !== 'running')) finish({ status: 'none', tried: state.length, ms: performance.now() - t0 });
      else if (performance.now() - t0 > totalMs && !live.size) finish({ status: 'none', tried: state.filter((v) => v !== 'queued').length, ms: performance.now() - t0 });
    };
    const launch = () => {
      if (done) return;
      while (live.size < poolSize && next < variants.length && performance.now() - t0 < totalMs) {
        const i = next++;
        let worker;
        try {
          const url = URL.createObjectURL(new Blob([workerSource()], { type: 'text/javascript' }));
          worker = new Worker(url, { type: 'module' });
          setTimeout(() => URL.revokeObjectURL(url), 4000);
        } catch {
          failedSpawn = true;
          return finish(null);
        }
        state[i] = 'running';
        const slot = { worker, timer: 0 };
        live.add(slot);
        const stop = (outcome, result) => {
          if (!live.has(slot)) return;
          clearTimeout(slot.timer);
          live.delete(slot);
          worker.terminate();
          state[i] = outcome;
          results[i] = result;
          settle();
          launch();
        };
        worker.onmessage = (e) => {
          if (e.data && e.data.ready) {
            // The clock starts once the planner module has loaded, so a slow spawn does not count against it.
            clearTimeout(slot.timer);
            slot.timer = setTimeout(() => stop('timeout'), perProbeMs);
            worker.postMessage({ id: i, kind: 'plan', objects, positions: variants[i], budgetMs: perProbeMs });
            return;
          }
          const r = e.data.result;
          stop(r && r.status === 'found' ? 'found' : 'failed', r);
        };
        worker.onerror = (e) => {
          e.preventDefault?.();
          stop('failed');
        };
        // Spawn guard: a worker that never reports ready also gives up its slot.
        slot.timer = setTimeout(() => stop('timeout'), perProbeMs + 3000);
      }
      if (!live.size) settle();
    };
    launch();
    if (failedSpawn) finish(null);
  });
}

// Runs planAll in a module worker built from a Blob, so the page never freezes during a long search.
// Falls back to the main thread when module workers are not available.
function createRunner() {
  let worker = null;
  let broken = typeof Worker === 'undefined';
  let seq = 0;
  let pending = null;

  function spawn() {
    const url = URL.createObjectURL(new Blob([workerSource()], { type: 'text/javascript' }));
    const w = new Worker(url, { type: 'module' });
    w.onmessage = (e) => {
      if (e.data && e.data.ready) {
        URL.revokeObjectURL(url);
        return;
      }
      if (pending && e.data.id === pending.id) {
        const { resolve } = pending;
        pending = null;
        resolve(e.data.result);
      }
    };
    w.onerror = (e) => {
      e.preventDefault?.();
      broken = true;
      w.terminate();
      if (worker === w) worker = null;
      if (pending) {
        const job = pending;
        pending = null;
        runLocal(job);
      }
    };
    return w;
  }

  function runLocal(job) {
    setTimeout(() => {
      try {
        job.resolve(job.kind === 'nearby' ? planNearby(P, job.objects, job.variants, job.budgetMs) : planAll(P, job.objects, job.positions, job.budgetMs));
      } catch (err) {
        job.resolve({ status: 'error', message: String(err?.message || err) });
      }
    }, 30);
  }

  function plan(objects, positions, budgetMs = PLAN_BUDGET_MS) {
    return run({ kind: 'plan', objects, positions, budgetMs });
  }

  function nearby(objects, variants, budgetMs = PLAN_BUDGET_MS) {
    return run({ kind: 'nearby', objects, variants, budgetMs });
  }

  function run(message) {
    // A newer request replaces an older one that is still searching.
    if (pending) {
      pending.resolve({ status: 'cancelled' });
      pending = null;
      if (worker) {
        worker.terminate();
        worker = null;
      }
    }
    return new Promise((resolve) => {
      const job = { ...message, id: ++seq, resolve };
      pending = job;
      if (broken) {
        pending = null;
        runLocal(job);
        return;
      }
      try {
        worker = worker || spawn();
        worker.postMessage({ ...message, id: job.id });
      } catch (err) {
        broken = true;
        pending = null;
        runLocal(job);
      }
    });
  }

  return {
    plan,
    nearby,
    dispose() {
      worker?.terminate();
      worker = null;
      if (pending) pending.resolve({ status: 'cancelled' });
      pending = null;
    },
  };
}

// ---------------------------------------------------------------------------------------------
// Board helpers, all in cm in the planner frame (x right, y down, origin at the top left corner).

function buildBlocks(scenario) {
  return scenario.blocks.map((b, i) => {
    const rel = b.pts.map(([x, y]) => ({ x, y }));
    let span = 0;
    for (const p of rel) for (const q of rel) span = Math.max(span, Math.hypot(p.x - q.x, p.y - q.y));
    return { id: `object-${i + 1}`, n: i + 1, rel, home: { x: b.c[0], y: b.c[1] }, target: { x: b.t[0], y: b.t[1] }, span, color: BLOCK_COLORS[i % BLOCK_COLORS.length] };
  });
}

const polyAt = (block, c) => block.rel.map((p) => ({ x: p.x + c.x, y: p.y + c.y }));
const norm = (pts) => pts.map((p) => ({ x: p.x / L, y: p.y / W }));
const isMoved = (b) => Math.hypot(b.target.x - b.home.x, b.target.y - b.home.y) > 1e-6;

function objectsOf(blocks) {
  return blocks.map((b) => ({
    id: b.id,
    polygon: norm(polyAt(b, b.home)),
    centroid: { x: b.home.x / L, y: b.home.y / W },
    color: '#0A84FF',
    fillColor: 'rgb(40,40,44)',
  }));
}

const positionsOf = (blocks) => blocks.map((b) => ({ id: b.id, dx: (b.target.x - b.home.x) / L, dy: (b.target.y - b.home.y) / W }));

// Same rule as the app's ObjectEditor: a target must stay on the table and must not overlap another object.
function targetCheck(blocks, block, c) {
  const poly = polyAt(block, c);
  const m = 0.2;
  if (poly.some((p) => p.x < m || p.x > L - m || p.y < m || p.y > W - m)) return 'bad';
  const others = blocks.filter((o) => o !== block);
  if (others.some((o) => P.polygonsOverlap(norm(poly), norm(polyAt(o, o.target))))) return 'bad';
  // Same warning as the app: the planner keeps the pushed center this far from every edge.
  if (Math.hypot(c.x - block.home.x, c.y - block.home.y) > 1e-6 && P.configurationBoundaryBlocked(c, P.configurationClearance(block.span))) return 'warn';
  return 'ok';
}

function clampTarget(block, c) {
  const xs = block.rel.map((p) => p.x);
  const ys = block.rel.map((p) => p.y);
  return {
    x: Math.min(L - 0.3 - Math.max(...xs), Math.max(0.3 - Math.min(...xs), c.x)),
    y: Math.min(W - 0.3 - Math.max(...ys), Math.max(0.3 - Math.min(...ys), c.y)),
  };
}

// Like clampTarget, but also keeps the center out of the edge band the planner keeps clear for the push
// (configurationBoundaryBlocked), with a 1 cm margin so a cell center never lands on the boundary.
function clampSafe(block, c) {
  const m = P.configurationClearance(block.span) + 1;
  return clampTarget(block, { x: Math.min(L - m, Math.max(m, c.x)), y: Math.min(W - m, Math.max(m, c.y)) });
}

function framePacket(commands) {
  const bytes = new Uint8Array(6 + commands.length * 9);
  const view = new DataView(bytes.buffer);
  SYNC.forEach((b, i) => view.setUint8(i, b));
  view.setUint16(4, commands.length, true);
  commands.forEach((c, i) => {
    const o = 6 + i * 9;
    view.setFloat32(o, c.xCm, true);
    view.setFloat32(o + 4, c.yCm, true);
    view.setUint8(o + 8, c.eventType);
  });
  return bytes;
}

const hex = (b) => b.toString(16).toUpperCase().padStart(2, '0');
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
const fmt = (v) => (Math.round(v * 10) / 10).toFixed(1);

// ---------------------------------------------------------------------------------------------
// 3D view

// Dresses the desk mat like the hero mat: the same dark albedo with fine speckle and a 10 cm grid (stronger every
// 50 cm), the same roughness, soft roughness smudges, a fine woven bump, and a faint vignette toward the edges.
function dressMat(THREE, mat, small) {
  let seed = 11;
  const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647;
  const canvas = (w, h, draw) => {
    const c = document.createElement('canvas');
    c.width = w;
    c.height = h;
    draw(c.getContext('2d'), w, h);
    return c;
  };

  // Albedo in the hero palette. Grid lines are about 2.5 mm wide so they survive mipmapping at full mat view.
  const AW = small ? 1024 : 2048;
  const AH = Math.round((AW * W) / L);
  const albedo = new THREE.CanvasTexture(
    canvas(AW, AH, (g, w, h) => {
      g.fillStyle = '#111319';
      g.fillRect(0, 0, w, h);
      const dots = small ? 9000 : 26000;
      for (let i = 0; i < dots; i++) {
        g.fillStyle = `rgba(255,255,255,${rnd() * 0.03})`;
        g.fillRect(rnd() * w, rnd() * h, 1.6, 1.6);
      }
      const sx = w / L;
      const sy = h / W;
      const lw = Math.max(2, sx * 0.25);
      for (let x = 10; x < L; x += 10) {
        g.fillStyle = x % 50 === 0 ? 'rgba(255,255,255,0.15)' : 'rgba(255,255,255,0.075)';
        g.fillRect(x * sx - lw / 2, 0, lw, h);
      }
      for (let y = 10; y < W; y += 10) {
        g.fillStyle = y % 50 === 0 ? 'rgba(255,255,255,0.15)' : 'rgba(255,255,255,0.075)';
        g.fillRect(0, y * sy - lw / 2, w, lw);
      }
      g.strokeStyle = 'rgba(255,255,255,0.2)';
      g.lineWidth = lw * 1.6;
      g.strokeRect(lw, lw, w - lw * 2, h - lw * 2);
    }),
  );
  albedo.colorSpace = THREE.SRGBColorSpace;
  albedo.anisotropy = 8;

  // Roughness: mid grey base with light and dark smudges. The material multiplies roughness by the green channel.
  const RW = small ? 256 : 512;
  const RH = Math.round((RW * W) / L);
  const rough = new THREE.CanvasTexture(
    canvas(RW, RH, (g, w, h) => {
      g.fillStyle = 'rgb(214,214,214)';
      g.fillRect(0, 0, w, h);
      for (let i = 0; i < 70; i++) {
        const x = rnd() * w;
        const y = rnd() * h;
        const r = (0.04 + rnd() * 0.16) * w;
        const v = rnd() < 0.55 ? 170 : 250;
        const grad = g.createRadialGradient(x, y, 0, x, y, r);
        grad.addColorStop(0, `rgba(${v},${v},${v},${0.14 + rnd() * 0.18})`);
        grad.addColorStop(1, `rgba(${v},${v},${v},0)`);
        g.fillStyle = grad;
        g.fillRect(x - r, y - r, r * 2, r * 2);
      }
    }),
  );
  rough.anisotropy = 4;

  // Bump: a small woven tile, repeated so one tile spans about 2 cm of mat.
  const TS = 64;
  const weave = new THREE.CanvasTexture(
    canvas(TS, TS, (g, w, h) => {
      const img = g.createImageData(w, h);
      for (let y = 0; y < h; y++) {
        for (let x = 0; x < w; x++) {
          const warp = Math.sin((x / w) * Math.PI * 16) * 0.5 + 0.5;
          const weft = Math.sin((y / h) * Math.PI * 16) * 0.5 + 0.5;
          const v = 110 + 70 * ((x >> 3) % 2 === (y >> 3) % 2 ? warp : weft) + rnd() * 40;
          const k = (y * w + x) * 4;
          img.data[k] = img.data[k + 1] = img.data[k + 2] = v;
          img.data[k + 3] = 255;
        }
      }
      g.putImageData(img, 0, 0);
    }),
  );
  weave.wrapS = weave.wrapT = THREE.RepeatWrapping;
  weave.repeat.set(L / 2, W / 2);
  weave.anisotropy = 8;

  // Same surface as the hero mat: roughness about 0.74 and a cool grey tint over the dark albedo.
  const m = mat.material;
  m.map?.dispose();
  m.map = albedo;
  m.color.set(0xc4c6cc);
  m.roughness = 0.88;
  m.roughnessMap = rough;
  m.bumpMap = weave;
  m.bumpScale = 0.2;
  m.needsUpdate = true;

  // Vignette: a transparent plane just above the mat top, darker toward the edges.
  const vig = new THREE.CanvasTexture(
    canvas(512, Math.round((512 * W) / L), (g, w, h) => {
      g.save();
      g.translate(w / 2, h / 2);
      g.scale(1, h / w);
      const grad = g.createRadialGradient(0, 0, w * 0.18, 0, 0, w * 0.72);
      grad.addColorStop(0, 'rgba(0,0,0,0)');
      grad.addColorStop(0.55, 'rgba(0,0,0,0.12)');
      grad.addColorStop(1, 'rgba(0,0,0,0.42)');
      g.fillStyle = grad;
      g.fillRect(-w, -w, w * 2, w * 2);
      g.restore();
    }),
  );
  vig.colorSpace = THREE.SRGBColorSpace;
  const vigMesh = new THREE.Mesh(new THREE.PlaneGeometry(L, W).rotateX(-Math.PI / 2), new THREE.MeshBasicMaterial({ map: vig, transparent: true, depthWrite: false, toneMapped: false }));
  vigMesh.position.y = 0.012;
  vigMesh.renderOrder = 0;
  mat.group.add(vigMesh);

  return {
    dispose() {
      albedo.dispose();
      rough.dispose();
      weave.dispose();
      vig.dispose();
      vigMesh.geometry.dispose();
      vigMesh.material.dispose();
    },
  };
}

async function createView(el, hooks, lib) {
  const { THREE, createStage, addStudioLights, createContactShadows, createDeskDozer, createDeskMat, createPushPrism, Line2, LineGeometry, LineMaterial, LineSegments2, LineSegmentsGeometry } = lib;
  const COLORS = Object.fromEntries(Object.entries(COLOR_HEX).map(([k, v]) => [k, new THREE.Color(v)]));
  const small = Math.min(window.innerWidth, window.innerHeight) < 700 || isCoarsePointer();
  const stage = await createStage(el, {
    camera: { fov: 30, near: 5, far: 3000, position: [0, 160, 160], target: [0, 0, 0] },
    bloom: { strength: 0.3, radius: 0.45, threshold: 1.6 },
    frameloop: 'demand',
    envIntensity: 0.5,
    exposure: 1.02,
  });
  const { scene, camera } = stage;

  const lights = addStudioLights(scene, { shadowExtent: 78, shadowRadius: 5, shadowMapSize: small ? 1024 : 2048, rimIntensity: 0.7, intensity: 1.3 });
  lights.group.scale.setScalar(48);
  // Key light from about 35 degrees above the mat, front right, so the robot and blocks get modeled sides
  // and short soft shadows instead of flat top light.
  lights.key.position.set(3.0, 2.6, 2.2);
  const sc = lights.key.shadow.camera;
  sc.near = 20;
  sc.far = 900;
  sc.updateProjectionMatrix();
  lights.key.shadow.bias = -0.0006;
  lights.key.shadow.normalBias = 0.25;

  const mat = createDeskMat();
  stage.add(mat.group);
  const matDetail = dressMat(THREE, mat, small);
  // Soft contact shadows under the robot and blocks. Only those cast, see updateContact.
  const contact = createContactShadows(stage, { width: L + 6, depth: W + 6, resolution: small ? 512 : 1024, blur: 2.6, darkness: 1.5, opacity: 0.8, height: 14, y: 0.03 });
  mat.group.add(contact.group);
  let contactDirty = true;
  const world = (x, y, h = 0) => new THREE.Vector3(x - L / 2, h, y - W / 2);

  const lineMats = new Set();
  const resolution = new THREE.Vector2(1, 1);
  function lineMaterial({ color, intensity = 1, width = 2, opacity = 1, dashed = false, dashSize = 1.6, gapSize = 1.2 }) {
    const m = new LineMaterial({ linewidth: width, transparent: true, opacity, dashed, dashSize, gapSize, depthWrite: false, worldUnits: false });
    m.color.copy(color).multiplyScalar(intensity);
    m.resolution.copy(resolution);
    lineMats.add(m);
    return m;
  }
  function polyline(points, opts, y = 0.3) {
    if (points.length < 2) return null;
    const geo = new LineGeometry();
    geo.setPositions(points.flatMap((p) => [p.x - L / 2, y, p.y - W / 2]));
    const line = new Line2(geo, lineMaterial(opts));
    if (opts.dashed) line.computeLineDistances();
    line.renderOrder = 3;
    line.userData.segments = points.length - 1;
    return line;
  }
  const disposeLine = (line) => {
    if (!line) return;
    line.geometry.dispose();
    lineMats.delete(line.material);
    line.material.dispose();
  };

  // Start footprint, dashed, so the start pose reads at a glance.
  const startFoot = P.robotFootprint(P.INITIAL_ROBOT_POSE);
  const startLine = polyline([...startFoot, startFoot[0]], { color: COLORS.white, intensity: 0.7, width: 1.2, opacity: 0.4, dashed: true, dashSize: 1.4, gapSize: 1.1 }, 0.08);
  mat.group.add(startLine);

  // Robot: the finished robot with its shell closed, as in the photos. The shell hides the wiring, so
  // the wires are not built. Pose, scale and the blade face at x = +10 cm match the planner footprint.
  const robot = createDeskDozer({ shell: true, detail: small ? 'low' : 'high', wires: false, lcdGlow: 0.7 });
  mat.group.add(robot.group);
  robot.setPose(P.INITIAL_ROBOT_POSE, mat);
  const lcdLoader = new THREE.TextureLoader();
  const lcdTextures = {};
  await Promise.all(
    Object.entries(OP_STYLE).map(async ([op, s]) => {
      try {
        const tex = await lcdLoader.loadAsync(new URL(`assets/lcd/${s.file}`, hooks.base).href);
        tex.colorSpace = THREE.SRGBColorSpace;
        tex.magFilter = THREE.NearestFilter;
        tex.minFilter = THREE.LinearMipmapLinearFilter;
        tex.anisotropy = 4;
        lcdTextures[op] = tex;
      } catch (err) {
        console.warn('[planner] LCD sprite failed to load', err);
      }
    }),
  );
  let lcdOp = null;
  function setOp(op) {
    if (op === lcdOp || !lcdTextures[op]) return;
    lcdOp = op;
    robot.setLcdTexture(lcdTextures[op], OP_STYLE[op].color);
    stage.invalidate();
  }
  setOp('WAITING');

  // Blocks, target ghosts and connectors
  let blockViews = [];
  function clearBlocks() {
    for (const v of blockViews) {
      mat.group.remove(v.prism.group, v.ghost, v.connector);
      v.prism.mesh.geometry.dispose();
      v.prism.material.dispose();
      v.ghostGeo.dispose();
      v.ghostFill.material.dispose();
      v.edges.geometry.dispose();
      lineMats.delete(v.edges.material);
      v.edges.material.dispose();
      v.outline.geometry.dispose();
      v.outline.material.dispose();
      disposeLine(v.connector);
    }
    blockViews = [];
  }
  function setBlocks(blocks) {
    clearBlocks();
    for (const b of blocks) {
      const prism = createPushPrism({ points: b.rel, h: BLOCK_H, color: b.color });
      prism.material.roughness = 0.5;
      mat.group.add(prism.group);
      const shape = new THREE.Shape(b.rel.map((p) => new THREE.Vector2(p.x, -p.y)));
      const ghostGeo = new THREE.ExtrudeGeometry(shape, { depth: BLOCK_H, bevelEnabled: false });
      ghostGeo.rotateX(-Math.PI / 2);
      const ghost = new THREE.Group();
      const ghostFill = new THREE.Mesh(ghostGeo, new THREE.MeshBasicMaterial({ color: COLORS.target.clone().multiplyScalar(1.4), transparent: true, opacity: 0.09, depthWrite: false, side: THREE.DoubleSide }));
      ghostFill.renderOrder = 4;
      const edgeGeo = new LineSegmentsGeometry().fromEdgesGeometry(new THREE.EdgesGeometry(ghostGeo, 20));
      const edges = new LineSegments2(edgeGeo, lineMaterial({ color: COLORS.target, intensity: 1.4, width: 1.3, opacity: 0.85 }));
      edges.renderOrder = 5;
      const floor = new THREE.ShapeGeometry(shape);
      floor.rotateX(-Math.PI / 2);
      const outline = new THREE.Mesh(floor, new THREE.MeshBasicMaterial({ color: COLORS.target.clone().multiplyScalar(2.2), transparent: true, opacity: 0.22, depthWrite: false }));
      outline.position.y = 0.06;
      outline.renderOrder = 2;
      ghost.add(ghostFill, edges, outline);
      mat.group.add(ghost);
      const v = { block: b, prism, ghost, ghostGeo, ghostFill, edges, outline, connector: null, state: 'ok' };
      blockViews.push(v);
      placeBlock(v, b.home);
      updateTarget(b, 'ok');
    }
    stage.invalidate();
  }
  function placeBlock(v, c) {
    mat.planToLocal(c.x, c.y, v.prism.group.position);
    v.current = { x: c.x, y: c.y };
    contactDirty = true;
  }

  // Renders the contact shadow map with only the robot and the blocks visible.
  function updateContact() {
    contactDirty = false;
    const casters = new Set([robot.group, ...blockViews.map((v) => v.prism.group)]);
    const hidden = [];
    for (const child of mat.group.children) {
      if (casters.has(child) || child === contact.group || !child.visible) continue;
      child.visible = false;
      hidden.push(child);
    }
    contact.update();
    for (const child of hidden) child.visible = true;
  }
  function updateTarget(b, state = 'ok') {
    const v = blockViews.find((x) => x.block === b);
    if (!v) return;
    v.state = state;
    const moved = isMoved(b);
    v.ghost.visible = moved;
    mat.planToLocal(b.target.x, b.target.y, v.ghost.position);
    const col = state === 'bad' ? COLORS.bad : state === 'warn' ? COLORS.warn : COLORS.target;
    v.edges.material.color.copy(col).multiplyScalar(1.4);
    v.ghostFill.material.color.copy(col).multiplyScalar(1.4);
    v.outline.material.color.copy(col).multiplyScalar(2.2);
    disposeLine(v.connector);
    mat.group.remove(v.connector);
    v.connector = moved ? polyline([b.home, b.target], { color: col, intensity: 1.6, width: 1.3, opacity: 0.7, dashed: true, dashSize: 1.2, gapSize: 1.4 }, 0.1) : null;
    if (v.connector) mat.group.add(v.connector);
    stage.invalidate();
  }
  function setBlockPositions(blocks, positions) {
    for (const v of blockViews) {
      const p = positions?.find((q) => q.id === v.block.id);
      placeBlock(v, p ? { x: v.block.home.x + p.dx * L, y: v.block.home.y + p.dy * W } : v.block.home);
    }
  }

  // Route visuals
  const routeGroup = new THREE.Group();
  mat.group.add(routeGroup);
  let routeLines = [];
  let markers = [];
  let draw = { t: 1, dur: 1 };
  const dotGeo = new THREE.CircleGeometry(0.7, 20).rotateX(-Math.PI / 2);
  const ringGeo = new THREE.RingGeometry(1.1, 1.6, 36).rotateX(-Math.PI / 2);
  const markerMats = {
    0: new THREE.MeshBasicMaterial({ color: COLORS.white.clone().multiplyScalar(0.8), transparent: true, opacity: 0.55, depthWrite: false }),
    1: new THREE.MeshBasicMaterial({ color: COLORS.push.clone().multiplyScalar(1.8), transparent: true, depthWrite: false }),
    2: new THREE.MeshBasicMaterial({ color: COLORS.target.clone().multiplyScalar(1.8), transparent: true, depthWrite: false }),
  };
  const active = new THREE.Mesh(new THREE.RingGeometry(1.7, 2.05, 40).rotateX(-Math.PI / 2), new THREE.MeshBasicMaterial({ color: COLORS.white.clone().multiplyScalar(1.6), transparent: true, depthWrite: false }));
  active.renderOrder = 6;
  active.visible = false;
  mat.group.add(active);

  function clearRoute() {
    for (const l of routeLines) {
      routeGroup.remove(l.line);
      disposeLine(l.line);
    }
    for (const m of markers) routeGroup.remove(m);
    routeLines = [];
    markers = [];
    active.visible = false;
    stage.invalidate();
  }

  function setRoute(result, commands, animate) {
    clearRoute();
    const order = [];
    // A failed plan draws no partial route, only the push that could not be planned.
    const cycles = result.status === 'found' ? result.cycles || [] : [];
    for (const cycle of cycles) {
      const r = cycle.route;
      order.push({ line: polyline(r.approach, { color: COLORS.seek, intensity: 1.9, width: 2.1 }, 0.32) });
      order.push({ line: polyline(r.object, { color: COLORS.push, intensity: 1.1, width: 1.1, opacity: 0.7, dashed: true, dashSize: 1, gapSize: 1 }, 0.22) });
      order.push({ line: polyline(r.robot, { color: COLORS.push, intensity: 1.35, width: 2.4 }, 0.36) });
    }
    if (result.status !== 'found' && result.failedId) {
      const b = hooks.blocks().find((x) => x.id === result.failedId);
      if (b) order.push({ line: polyline([b.home, b.target], { color: COLORS.bad, intensity: 1.6, width: 1.8, dashed: true, dashSize: 1.6, gapSize: 1.2 }, 0.34) });
    }
    let total = 0;
    for (const o of order) {
      if (!o.line) continue;
      o.start = total;
      total += o.line.userData.segments;
      o.end = total;
      routeGroup.add(o.line);
      routeLines.push(o);
    }
    for (const o of routeLines) {
      o.start /= total || 1;
      o.end /= total || 1;
    }
    for (const c of commands || []) {
      const m = new THREE.Mesh(c.eventType ? ringGeo : dotGeo, markerMats[c.eventType]);
      m.position.copy(world(c.xCm, c.yCm, 0.4));
      m.renderOrder = 5;
      routeGroup.add(m);
      markers.push(m);
    }
    draw = { t: animate ? 0 : 1, dur: Math.min(1.6, 0.6 + total * 0.004) };
    applyDraw();
    stage.invalidate();
  }

  function applyDraw() {
    const t = draw.t;
    for (const o of routeLines) {
      const k = Math.min(1, Math.max(0, (t - o.start) / Math.max(1e-6, o.end - o.start)));
      o.line.geometry.instanceCount = Math.ceil(o.line.userData.segments * k);
      o.line.visible = k > 0;
    }
    const mk = Math.min(1, Math.max(0, (t - 0.85) / 0.15));
    for (const m of markers) m.visible = mk > 0;
    markerMats[0].opacity = 0.55 * mk;
    markerMats[1].opacity = mk;
    markerMats[2].opacity = mk;
  }

  function setActive(cmd) {
    active.visible = !!cmd;
    if (cmd) active.position.copy(world(cmd.xCm, cmd.yCm, 0.45));
    stage.invalidate();
  }

  // Keep out zone overlay, one texel per planner grid cell, hatched.
  const zoneCanvas = document.createElement('canvas');
  const ZS = 6;
  zoneCanvas.width = L * ZS;
  zoneCanvas.height = W * ZS;
  const zoneTex = new THREE.CanvasTexture(zoneCanvas);
  zoneTex.colorSpace = THREE.SRGBColorSpace;
  zoneTex.anisotropy = 4;
  const zoneMat = new THREE.MeshBasicMaterial({ map: zoneTex, transparent: true, opacity: 0, depthWrite: false });
  const zone = new THREE.Mesh(new THREE.PlaneGeometry(L, W).rotateX(-Math.PI / 2), zoneMat);
  zone.position.y = 0.05;
  zone.renderOrder = 1;
  zone.visible = false;
  mat.group.add(zone);
  let zoneTarget = 0;
  let zoneKey = '';
  function setZone(runs, key) {
    if (!runs) {
      zoneTarget = 0;
      stage.invalidate();
      return;
    }
    if (key !== zoneKey) {
      zoneKey = key;
      const g = zoneCanvas.getContext('2d');
      g.clearRect(0, 0, zoneCanvas.width, zoneCanvas.height);
      g.fillStyle = '#fff';
      for (const r of runs) g.fillRect(r.firstColumn * ZS, r.row * ZS, (r.lastColumn - r.firstColumn + 1) * ZS, ZS);
      g.globalCompositeOperation = 'source-in';
      g.fillStyle = 'rgba(255, 193, 79, 0.16)';
      g.fillRect(0, 0, zoneCanvas.width, zoneCanvas.height);
      g.strokeStyle = 'rgba(255, 193, 79, 0.42)';
      g.lineWidth = 1.6;
      g.beginPath();
      for (let d = -zoneCanvas.height; d < zoneCanvas.width; d += 9) {
        g.moveTo(d, zoneCanvas.height);
        g.lineTo(d + zoneCanvas.height, 0);
      }
      g.stroke();
      g.globalCompositeOperation = 'source-over';
      zoneTex.needsUpdate = true;
    }
    zoneTarget = 1;
    zone.visible = true;
    stage.invalidate();
  }

  // Camera: two framings that fit the mat to the canvas, blended smoothly.
  const views = { angle: { dir: new THREE.Vector3(0, 0.86, 0.66).normalize(), target: new THREE.Vector3(0, -1, 2) }, top: { dir: new THREE.Vector3(0, 1, 0.06).normalize(), target: new THREE.Vector3(0, 0, 0) } };
  const corners = [];
  for (const sx of [-1, 1]) for (const sz of [-1, 1]) for (const h of [0, 4]) corners.push(new THREE.Vector3((sx * L) / 2, h, (sz * W) / 2));
  const tmpCam = camera.clone();
  function fitDistance(view) {
    tmpCam.aspect = camera.aspect;
    tmpCam.fov = camera.fov;
    tmpCam.updateProjectionMatrix();
    const narrow = stage.size.width < 600;
    const mx = 0.94;
    const myTop = narrow ? 0.84 : 0.8;
    const myBot = narrow ? 0.7 : 0.86;
    let lo = 50;
    let hi = 2000;
    for (let i = 0; i < 26; i++) {
      const d = (lo + hi) / 2;
      tmpCam.position.copy(view.target).addScaledVector(view.dir, d);
      tmpCam.lookAt(view.target);
      tmpCam.updateMatrixWorld();
      let fits = true;
      for (const c of corners) {
        const p = c.clone().project(tmpCam);
        if (Math.abs(p.x) > mx || p.y > myTop || p.y < -myBot) {
          fits = false;
          break;
        }
      }
      if (fits) hi = d;
      else lo = d;
    }
    return hi;
  }
  let viewName = 'angle';
  let blend = 0;
  let blendTarget = 0;
  const camPos = { angle: new THREE.Vector3(), top: new THREE.Vector3() };
  // On tall, narrow canvases (phones) the angled view sits higher, so the mat keeps more of its depth on screen.
  const angleWide = views.angle.dir.clone();
  const angleTall = new THREE.Vector3(0, 1, 0.42).normalize();
  function refit() {
    views.angle.dir.copy(stage.size.width / stage.size.height < 0.95 ? angleTall : angleWide);
    for (const k of Object.keys(views)) camPos[k].copy(views[k].target).addScaledVector(views[k].dir, fitDistance(views[k]));
    applyCamera();
  }
  const lookTmp = new THREE.Vector3();
  function applyCamera() {
    const e = blend * blend * (3 - 2 * blend);
    camera.position.lerpVectors(camPos.angle, camPos.top, e);
    lookTmp.lerpVectors(views.angle.target, views.top.target, e);
    camera.lookAt(lookTmp);
    camera.updateMatrixWorld();
  }
  function setView(name, instant) {
    viewName = name;
    blendTarget = name === 'top' ? 1 : 0;
    if (instant) blend = blendTarget;
    applyCamera();
    stage.invalidate();
  }

  // Projection helpers for the HTML overlay
  const v3 = new THREE.Vector3();
  function project(x, y, h = 0) {
    v3.set(x - L / 2, h, y - W / 2).project(camera);
    return { x: ((v3.x + 1) / 2) * stage.size.width, y: ((1 - v3.y) / 2) * stage.size.height, behind: v3.z > 1 };
  }
  const raycaster = new THREE.Raycaster();
  const ground = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0);
  const hit = new THREE.Vector3();
  function unproject(px, py, h = 0) {
    ground.constant = -h;
    raycaster.setFromCamera(new THREE.Vector2((px / stage.size.width) * 2 - 1, 1 - (py / stage.size.height) * 2), camera);
    if (!raycaster.ray.intersectPlane(ground, hit)) return null;
    return { x: hit.x + L / 2, y: hit.z + W / 2 };
  }

  // Robot pose with wheel spin from the motion between frames
  let lastPose = { ...P.INITIAL_ROBOT_POSE };
  let wheelL = 0;
  let wheelR = 0;
  function setRobotPose(pose, jump = false) {
    if (!jump) {
      const dx = pose.xCm - lastPose.xCm;
      const dy = pose.yCm - lastPose.yCm;
      const fwd = dx * Math.cos(lastPose.headingRad) + dy * Math.sin(lastPose.headingRad);
      const turn = wrap(pose.headingRad - lastPose.headingRad);
      const half = P.ROBOT_LENGTH / 2; // half of the 20 cm wheel spacing in firmware/src/constants.h
      wheelL += (fwd + turn * half) / 3.25;
      wheelR += (fwd - turn * half) / 3.25;
      robot.setWheelSpin(wheelL, wheelR);
    }
    lastPose = { ...pose };
    robot.setPose(pose, mat);
    contactDirty = true;
    stage.invalidate();
  }

  stage.onResize((size) => {
    resolution.set(size.width, size.height);
    for (const m of lineMats) m.resolution.copy(resolution);
    refit();
  });
  resolution.set(stage.size.width, stage.size.height);
  for (const m of lineMats) m.resolution.copy(resolution);
  refit();

  let pulse = 0;
  stage.onFrame(({ dt, reducedMotion }) => {
    let more = false;
    if (Math.abs(blend - blendTarget) > 1e-4) {
      blend = reducedMotion ? blendTarget : blend + (blendTarget - blend) * (1 - Math.exp(-6 * dt));
      if (Math.abs(blend - blendTarget) < 1e-3) blend = blendTarget;
      applyCamera();
      more = true;
    }
    if (draw.t < 1) {
      draw.t = reducedMotion ? 1 : Math.min(1, draw.t + dt / draw.dur);
      applyDraw();
      more = true;
      if (draw.t >= 1) hooks.onDrawn?.();
    }
    const zo = zoneMat.opacity;
    if (Math.abs(zo - zoneTarget) > 1e-3) {
      zoneMat.opacity = reducedMotion ? zoneTarget : zo + (zoneTarget - zo) * (1 - Math.exp(-10 * dt));
      if (Math.abs(zoneMat.opacity - zoneTarget) < 0.01) zoneMat.opacity = zoneTarget;
      zone.visible = zoneMat.opacity > 0.001;
      more = true;
    }
    if (hooks.tick(dt)) more = true;
    if (active.visible && hooks.isPlaying() && !reducedMotion) {
      pulse += dt;
      const s = 1 + 0.25 * Math.sin(pulse * 6);
      active.scale.set(s, 1, s);
      more = true;
    }
    hooks.onProject();
    if (contactDirty) updateContact();
    return more;
  });

  stage.invalidate();

  return {
    stage,
    setBlocks,
    updateTarget,
    setBlockPositions,
    setRoute,
    clearRoute,
    setActive,
    setZone,
    setView,
    get viewName() {
      return viewName;
    },
    setRobotPose,
    setOp,
    project,
    unproject,
    finishDraw() {
      draw.t = 1;
      applyDraw();
      stage.invalidate();
    },
    get drawing() {
      return draw.t < 1;
    },
    invalidate: () => stage.invalidate(),
    dispose() {
      clearBlocks();
      clearRoute();
      robot.dispose();
      Object.values(lcdTextures).forEach((t) => t.dispose());
      zoneTex.dispose();
      dotGeo.dispose();
      ringGeo.dispose();
      Object.values(markerMats).forEach((m) => m.dispose());
      matDetail.dispose();
      contact.dispose();
      stage.dispose();
    },
  };
}

// ---------------------------------------------------------------------------------------------
// Flat view for browsers without WebGL. Same interface as createView, drawn top down on a 2D canvas, so dragging,
// playback, the scrubber and Try another layout all keep working and always match the lists beside it.

function create2DView(el, hooks) {
  const canvas = document.createElement('canvas');
  canvas.className = 'pl-canvas2d';
  canvas.setAttribute('aria-hidden', 'true');
  el.insertBefore(canvas, el.querySelector('.pl-tags'));
  const g = canvas.getContext('2d');
  if (!g) throw new Error('2D canvas is not available');
  const size = { width: 1, height: 1 };
  const box = { x: 0, y: 0, s: 1 };
  let blocks = [];
  const states = new Map();
  let positions = null;
  let route = null;
  let commands = [];
  let active = null;
  let zone = null;
  let pose = { ...P.INITIAL_ROBOT_POSE };
  let raf = 0;
  let last = 0;

  function fit() {
    const r = el.getBoundingClientRect();
    size.width = Math.max(1, r.width);
    size.height = Math.max(1, r.height);
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    canvas.width = Math.round(size.width * dpr);
    canvas.height = Math.round(size.height * dpr);
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    const narrow = size.width < 600;
    const top = narrow ? 52 : 64;
    const bottom = narrow ? 76 : 64;
    const side = Math.max(16, size.width * 0.05);
    box.s = Math.min((size.width - side * 2) / L, (size.height - top - bottom) / W);
    box.x = (size.width - L * box.s) / 2;
    box.y = top + (size.height - top - bottom - W * box.s) / 2;
  }

  const X = (x) => box.x + x * box.s;
  const Y = (y) => box.y + y * box.s;
  function path(points, close = true) {
    g.beginPath();
    points.forEach((p, i) => (i ? g.lineTo(X(p.x), Y(p.y)) : g.moveTo(X(p.x), Y(p.y))));
    if (close) g.closePath();
  }
  function stroke(points, color, width, dash = null, close = false) {
    if (!points || points.length < 2) return;
    path(points, close);
    g.setLineDash(dash || []);
    g.strokeStyle = color;
    g.lineWidth = width;
    g.lineJoin = 'round';
    g.lineCap = 'round';
    g.stroke();
    g.setLineDash([]);
  }
  const at = (b) => {
    const q = positions?.find((o) => o.id === b.id);
    return q ? { x: b.home.x + q.dx * L, y: b.home.y + q.dy * W } : b.home;
  };

  function draw() {
    g.clearRect(0, 0, size.width, size.height);
    const s = box.s;
    // Mat with a 10 cm grid and the tape corners: blue on three, red on the one at the far corner.
    g.fillStyle = '#16181f';
    g.fillRect(X(0), Y(0), L * s, W * s);
    g.lineWidth = 1;
    for (let x = 10; x < L; x += 10) {
      g.strokeStyle = x % 50 === 0 ? 'rgba(255,255,255,0.14)' : 'rgba(255,255,255,0.06)';
      g.beginPath();
      g.moveTo(X(x), Y(0));
      g.lineTo(X(x), Y(W));
      g.stroke();
    }
    for (let y = 10; y < W; y += 10) {
      g.strokeStyle = y % 50 === 0 ? 'rgba(255,255,255,0.14)' : 'rgba(255,255,255,0.06)';
      g.beginPath();
      g.moveTo(X(0), Y(y));
      g.lineTo(X(L), Y(y));
      g.stroke();
    }
    g.strokeStyle = 'rgba(255,255,255,0.2)';
    g.strokeRect(X(0), Y(0), L * s, W * s);
    for (const [cx, cy] of [[0, 0], [L - 5, 0], [0, W - 5], [L - 5, W - 5]]) {
      g.fillStyle = cx && cy ? '#c8232b' : '#1b64c8';
      g.fillRect(X(cx), Y(cy), 5 * s, 5 * s);
    }
    if (zone) {
      g.fillStyle = 'rgba(255, 193, 79, 0.18)';
      for (const r of zone) g.fillRect(X(r.firstColumn), Y(r.row), (r.lastColumn - r.firstColumn + 1) * s, s);
    }
    const start = P.robotFootprint(P.INITIAL_ROBOT_POSE);
    stroke(start, 'rgba(255,255,255,0.35)', 1, [4, 4], true);
    // Targets and connectors
    for (const b of blocks) {
      if (!isMoved(b)) continue;
      const st = states.get(b) || 'ok';
      const col = st === 'bad' ? COLOR_HEX.bad : st === 'warn' ? COLOR_HEX.warn : COLOR_HEX.target;
      stroke([b.home, b.target], col, 1.2, [3, 4]);
      path(polyAt(b, b.target));
      g.fillStyle = `${col}22`;
      g.fill();
      g.strokeStyle = col;
      g.lineWidth = 1.4;
      g.stroke();
    }
    // Route
    if (route) {
      for (const cycle of route.status === 'found' ? route.cycles || [] : []) {
        const r = cycle.route;
        stroke(r.approach, COLOR_HEX.seek, 2.2);
        stroke(r.object, 'rgba(107,227,138,0.7)', 1.2, [3, 3]);
        stroke(r.robot, COLOR_HEX.push, 2.6);
      }
      if (route.status !== 'found' && route.failedId) {
        const b = blocks.find((x) => x.id === route.failedId);
        if (b) stroke([b.home, b.target], COLOR_HEX.bad, 2, [5, 4]);
      }
    }
    for (const c of commands) {
      g.beginPath();
      g.arc(X(c.xCm), Y(c.yCm), c.eventType ? 4.5 : 2, 0, Math.PI * 2);
      if (c.eventType) {
        g.strokeStyle = c.eventType === 1 ? COLOR_HEX.push : COLOR_HEX.target;
        g.lineWidth = 1.8;
        g.stroke();
      } else {
        g.fillStyle = 'rgba(255,255,255,0.55)';
        g.fill();
      }
    }
    // Blocks
    for (const b of blocks) {
      path(polyAt(b, at(b)));
      g.fillStyle = b.color;
      g.fill();
      g.strokeStyle = 'rgba(0,0,0,0.35)';
      g.lineWidth = 1;
      g.stroke();
    }
    // Robot: footprint, blade on the front edge, heading tick
    const foot = P.robotFootprint(pose);
    path(foot);
    g.fillStyle = 'rgba(236, 236, 233, 0.22)';
    g.fill();
    g.strokeStyle = 'rgba(236, 236, 233, 0.75)';
    g.lineWidth = 1.2;
    g.stroke();
    const cos = Math.cos(pose.headingRad);
    const sin = Math.sin(pose.headingRad);
    const half = P.ROBOT_LENGTH / 2;
    const side = P.ROBOT_WIDTH / 2;
    const fx = pose.xCm + cos * (half + 0.8);
    const fy = pose.yCm + sin * (half + 0.8);
    stroke([{ x: fx - sin * side, y: fy + cos * side }, { x: fx + sin * side, y: fy - cos * side }], '#e8ecf2', 3);
    stroke([{ x: pose.xCm, y: pose.yCm }, { x: pose.xCm + cos * (half - 2), y: pose.yCm + sin * (half - 2) }], 'rgba(255,255,255,0.8)', 1.6);
    if (active) {
      g.beginPath();
      g.arc(X(active.xCm), Y(active.yCm), 7, 0, Math.PI * 2);
      g.strokeStyle = '#ffffff';
      g.lineWidth = 1.6;
      g.stroke();
    }
  }

  function frame(now) {
    raf = 0;
    const dt = last ? Math.min(0.1, (now - last) / 1000) : 1 / 60;
    last = now;
    const more = hooks.tick(dt);
    hooks.onProject();
    draw();
    if (more) invalidate();
    else last = 0;
  }
  function invalidate() {
    if (!raf) raf = requestAnimationFrame(frame);
  }

  const ro = new ResizeObserver(() => {
    fit();
    invalidate();
  });
  ro.observe(el);
  fit();
  el.classList.add('is-2d');

  return {
    setBlocks(list) {
      blocks = list;
      states.clear();
      invalidate();
    },
    updateTarget(b, state = 'ok') {
      states.set(b, state);
      invalidate();
    },
    setBlockPositions(_list, next) {
      positions = next;
      invalidate();
    },
    setRoute(result, list) {
      route = result;
      commands = list || [];
      invalidate();
    },
    clearRoute() {
      route = null;
      commands = [];
      active = null;
      invalidate();
    },
    setActive(cmd) {
      active = cmd || null;
      invalidate();
    },
    setZone(runs) {
      zone = runs || null;
      invalidate();
    },
    setView() {},
    get viewName() {
      return 'top';
    },
    setRobotPose(next) {
      pose = { ...next };
      invalidate();
    },
    setOp() {},
    project(x, y) {
      return { x: X(x), y: Y(y), behind: false };
    },
    unproject(px, py) {
      return { x: (px - box.x) / box.s, y: (py - box.y) / box.s };
    },
    finishDraw() {},
    get drawing() {
      return false;
    },
    invalidate,
    dispose() {
      cancelAnimationFrame(raf);
      ro.disconnect();
      canvas.remove();
      el.classList.remove('is-2d');
    },
  };
}

// ---------------------------------------------------------------------------------------------
// Section

export async function mount(section, ctx) {
  const $ = (s) => section.querySelector(s);
  const f = (name) => section.querySelector(`[data-f="${name}"]`);
  const sceneEl = $('.pl-scene');
  const overlay = $('.pl-overlay');
  const handlesEl = $('.pl-handles');
  const labelsEl = $('.pl-labels');
  const hintEl = $('.pl-hint');
  const hintText = $('.pl-hint__text');
  const sceneStatus = $('.pl-scenestatus');
  const sceneStatusText = $('.pl-scenestatus__text');
  const statusEl = $('.pl-status');
  const planBtn = $('[data-action="plan"]');
  const playBtn = $('[data-action="play"]');
  const resetBtn = $('[data-action="reset"]');
  const randomBtn = $('[data-action="randomize"]');
  const zoneBtn = $('[data-action="clearance"]');
  const snapBtn = $('[data-action="snap"]');
  const viewBtns = [...section.querySelectorAll('[data-view]')];
  const scrubber = $('#pl-scrubber');
  const phaseEls = [...section.querySelectorAll('.pl-phases li')];
  const cmdList = f('cmdlist');
  const hexView = f('hex');
  const lcdImg = f('lcd');

  const runner = createRunner();
  let view = null;
  const reduced = () => prefersReducedMotion();
  let disposed = false;

  const st = {
    scenarioIndex: 0,
    blocks: buildBlocks(DEFAULT_SCENARIO),
    result: null,
    plannedKey: '',
    commands: [],
    cmdTimes: [],
    timeline: null,
    t: 0,
    playing: false,
    autoplayAfterDraw: false,
    activeCmd: -2,
    phase: null,
    op: 'WAITING',
    planning: false,
    zone: false,
    dragging: null,
    focusBlock: null,
    interacted: false,
    lastPlan: null,
    snapTried: '',
  };
  const layoutKey = () => st.blocks.map((b) => `${b.target.x.toFixed(3)},${b.target.y.toFixed(3)}`).join('|');

  // Handles and labels
  let handles = [];
  let labels = [];
  function buildHandles() {
    handlesEl.textContent = '';
    labelsEl.textContent = '';
    handles = st.blocks.map((b) => {
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = 'pl-handle';
      btn.innerHTML = `<span class="pl-handle__disc">${b.n}</span>`;
      btn.addEventListener('pointerdown', (e) => startDrag(e, b, btn));
      btn.addEventListener('keydown', (e) => keyMove(e, b));
      // Once a touch drag is armed, stop the page from scrolling under the finger. The listener must exist
      // before the touch starts, or the browser treats the whole gesture as one it may scroll.
      btn.addEventListener(
        'touchmove',
        (te) => {
          if (st.dragging?.armed && te.cancelable) te.preventDefault();
        },
        { passive: false },
      );
      // A tap is a click, a scroll is not, so only a real tap on a phone in Angle shows the tip.
      btn.addEventListener('click', () => {
        if (dragBlockedHere()) flashHint('Switch to Top to move targets');
      });
      btn.addEventListener('focus', () => {
        st.focusBlock = b;
        refreshZone();
      });
      handlesEl.appendChild(btn);
      return { b, btn };
    });
    labels = st.blocks.map((b) => {
      const s = document.createElement('span');
      s.className = 'pl-label';
      s.textContent = b.n;
      labelsEl.appendChild(s);
      return { b, el: s };
    });
    handlesEl.classList.toggle('is-inviting', !st.interacted);
    updateHandleStates();
  }

  function updateHandleStates() {
    for (const h of handles) {
      const state = h.b.check || 'ok';
      h.btn.classList.toggle('is-warn', state === 'warn');
      h.btn.classList.toggle('is-bad', state === 'bad');
      h.btn.classList.toggle('is-home', !isMoved(h.b));
      const where = isMoved(h.b) ? `target at ${fmt(h.b.target.x)} by ${fmt(h.b.target.y)} cm` : 'stays where it is';
      h.btn.setAttribute('aria-label', `Block ${h.b.n}, ${where}. Drag, or use the arrow keys to move the target. Home puts it back.`);
    }
  }

  let blockPositions = null;
  function projectOverlay() {
    if (!view) return;
    for (const h of handles) {
      const p = view.project(h.b.target.x, h.b.target.y, BLOCK_H + 0.5);
      h.btn.style.transform = `translate3d(${p.x.toFixed(1)}px, ${p.y.toFixed(1)}px, 0)`;
    }
    for (const l of labels) {
      const pos = blockPositions?.find((q) => q.id === l.b.id);
      const c = pos ? { x: l.b.home.x + pos.dx * L, y: l.b.home.y + pos.dy * W } : l.b.home;
      const p = view.project(c.x, c.y, BLOCK_H + 0.5);
      l.el.style.transform = `translate3d(${p.x.toFixed(1)}px, ${p.y.toFixed(1)}px, 0)`;
      const atTarget = Math.hypot(c.x - l.b.target.x, c.y - l.b.target.y) < 0.6;
      l.el.style.opacity = atTarget ? '0' : '1';
    }
  }

  // Dragging a target with mouse, pen or touch. A mouse or pen drag starts at once. A touch drag starts only after
  // a short press and hold or a clear sideways move, so a vertical swipe that lands on a handle still scrolls the
  // page. On touch the target rises above the fingertip, stays clear of the edge band the planner keeps free, and
  // a drop the planner would reject snaps back. The current route is dropped only once the target really moves,
  // and it comes back if the target ends where it was planned.
  const HOLD_MS = 200;
  const TOUCH_SLOP = 8;
  function startDrag(e, b, btn) {
    if (st.planning || st.dragging || (e.pointerType === 'mouse' && e.button !== 0) || !view) return;
    if (dragBlockedHere()) return;
    const touch = e.pointerType === 'touch';
    if (!touch) {
      e.preventDefault();
      btn.focus({ preventScroll: true });
    }
    const rect = sceneEl.getBoundingClientRect();
    const hit = view.unproject(e.clientX - rect.left, e.clientY - rect.top, BLOCK_H + 0.5);
    const d = {
      b,
      btn,
      id: e.pointerId,
      touch,
      x0: e.clientX,
      y0: e.clientY,
      offset: hit ? { x: b.target.x - hit.x, y: b.target.y - hit.y } : { x: 0, y: 0 },
      from: { ...b.target },
      armed: false,
      moved: false,
      timer: 0,
    };
    st.dragging = d;

    const arm = () => {
      if (d.armed || st.dragging !== d) return;
      d.armed = true;
      clearTimeout(d.timer);
      if (touch) btn.focus({ preventScroll: true });
      try {
        btn.setPointerCapture?.(d.id);
      } catch {
        /* the pointer is already gone */
      }
      st.focusBlock = b;
      btn.classList.add('is-dragging');
      btn.classList.toggle('is-lifted', touch);
      markInteracted();
      refreshZone(true);
    };
    const cleanup = () => {
      clearTimeout(d.timer);
      btn.removeEventListener('pointermove', move);
      btn.removeEventListener('pointerup', end);
      btn.removeEventListener('pointercancel', end);
      btn.classList.remove('is-dragging', 'is-lifted');
      if (st.dragging === d) st.dragging = null;
    };
    const move = (ev) => {
      if (ev.pointerId !== d.id || st.dragging !== d) return;
      const dx = ev.clientX - d.x0;
      const dy = ev.clientY - d.y0;
      if (!d.armed) {
        if (Math.abs(dx) >= TOUCH_SLOP && Math.abs(dx) > Math.abs(dy) * 1.2) arm();
        else if (Math.abs(dy) >= TOUCH_SLOP) {
          // A vertical swipe: leave it to the page and change nothing.
          cleanup();
          refreshZone();
          return;
        } else return;
      }
      ev.preventDefault();
      if (!d.moved) {
        if (!touch && Math.hypot(dx, dy) < 3) return;
        d.moved = true;
        invalidatePlan();
      }
      const lift = touch ? TOUCH_LIFT * Math.min(1, Math.hypot(dx, dy) / 28) : 0;
      const r = sceneEl.getBoundingClientRect();
      const p = view.unproject(ev.clientX - r.left, ev.clientY - r.top - lift, BLOCK_H + 0.5);
      if (!p) return;
      const c = { x: p.x + d.offset.x, y: p.y + d.offset.y };
      setTarget(b, touch ? clampSafe(b, c) : clampTarget(b, c));
    };
    const end = (ev) => {
      if (ev.pointerId !== d.id || st.dragging !== d) return;
      cleanup();
      if (!d.moved) {
        // A tap, a hold without a move, or a scroll the browser took over: nothing changed.
        refreshZone();
        return;
      }
      if (ev.type === 'pointercancel' || b.check === 'bad' || (touch && b.check === 'warn')) setTarget(b, d.from);
      // A tiny drag near home snaps back to home, so a block can be left in place.
      if (Math.hypot(b.target.x - b.home.x, b.target.y - b.home.y) < 1.5) setTarget(b, { ...b.home });
      refreshZone();
      afterTargetEdit();
    };
    btn.addEventListener('pointermove', move);
    btn.addEventListener('pointerup', end);
    btn.addEventListener('pointercancel', end);
    if (touch) d.timer = setTimeout(arm, HOLD_MS);
    else arm();
  }

  // On phones the angled view packs the handles too close together for a finger, so drags happen in Top.
  function dragBlockedHere() {
    return !!view && view.viewName === 'angle' && sceneEl.clientWidth < 480;
  }

  function keyMove(e, b) {
    if (e.key === 'Home') {
      e.preventDefault();
      if (st.planning || !isMoved(b)) return;
      invalidatePlan();
      setTarget(b, { ...b.home });
      afterTargetEdit();
      return;
    }
    const step = e.shiftKey ? 5 : 1;
    const d = { ArrowLeft: [-step, 0], ArrowRight: [step, 0], ArrowUp: [0, -step], ArrowDown: [0, step] }[e.key];
    if (!d || st.planning) return;
    e.preventDefault();
    markInteracted();
    // Keep the route when the move would change nothing: at the table edge, or onto another block.
    const next = clampTarget(b, { x: b.target.x + d[0], y: b.target.y + d[1] });
    if (Math.hypot(next.x - b.target.x, next.y - b.target.y) < 1e-6) return;
    if (targetCheck(st.blocks, b, next) === 'bad') return;
    invalidatePlan();
    setTarget(b, next);
    afterTargetEdit();
  }

  function setTarget(b, c) {
    b.target = { x: c.x, y: c.y };
    for (const o of st.blocks) o.check = targetCheck(st.blocks, o, o.target);
    for (const o of st.blocks) view?.updateTarget(o, o.check);
    updateHandleStates();
    view?.invalidate();
  }

  function afterTargetEdit() {
    updateHandleStates();
    // Back on the board that was last planned: bring its route back instead of asking for a new plan.
    if (!st.result && st.lastPlan && layoutKey() === st.lastPlan.plannedKey) {
      restorePlan(st.lastPlan);
      return;
    }
    const warn = st.blocks.find((b) => b.check === 'warn');
    if (layoutKey() !== st.plannedKey) {
      setStatus('idle', 'Ready to plan', warn ? `Block ${warn.n} sits in the edge band the planner keeps clear, so it will likely fail. Press Plan route to check.` : 'Targets changed. Press Plan route to search for a new route.');
      updateMetrics();
    }
  }

  function markInteracted() {
    if (st.interacted) return;
    st.interacted = true;
    handlesEl.classList.remove('is-inviting');
  }

  // Keep out zone for one block: the cells its center may not enter during the push.
  function zoneFor(b, board) {
    const runs = P.buildConfigurationGrid(board || objectsOf(st.blocks), b.id, P.configurationClearance(b.span));
    return runs;
  }
  function refreshZone(forceDrag = false) {
    if (!view) return;
    let b = null;
    let board = null;
    if (st.dragging || forceDrag) b = st.dragging?.b || st.focusBlock;
    else if (st.zone) {
      const cyc = currentCycle();
      if (cyc) {
        b = st.blocks.find((x) => x.id === cyc.cycle.selectedObjectId);
        board = P.objectsAfterMoves(objectsOf(st.blocks), positionsOf(st.blocks), cyc.done);
      } else b = st.focusBlock || st.blocks.find(isMoved) || st.blocks[0];
    }
    if (b && (st.zone || st.dragging || forceDrag)) {
      const key = `${b.id}|${board ? board.map((o) => o.centroid.x.toFixed(4) + o.centroid.y.toFixed(4)).join() : 'home'}`;
      view.setZone(zoneFor(b, board), key);
      setHint(`Keep out zone for block ${b.n}: its center stays out of the shaded cells`);
    } else {
      view.setZone(null);
      setHint(st.interacted ? null : 'Drag a number to set where that block goes');
    }
  }
  let hintTimer = 0;
  function setHint(text) {
    clearTimeout(hintTimer);
    hintEl.classList.remove('is-urgent');
    if (text) hintText.textContent = text;
    hintEl.classList.toggle('is-hidden', !text);
  }
  // A short tip that also shows on phones, where the regular hint is hidden.
  function flashHint(text) {
    setHint(text);
    hintEl.classList.add('is-urgent');
    hintTimer = setTimeout(() => {
      hintEl.classList.remove('is-urgent');
      refreshZone();
    }, 2600);
  }

  // Status and metrics
  // The status card sits below the controls on phones, so the scene also shows the title in a small pill.
  function setStatus(kind, title, text) {
    statusEl.dataset.state = kind;
    f('title').textContent = title;
    f('text').textContent = text;
    sceneStatus.dataset.state = kind;
    sceneStatusText.textContent = title;
    sceneStatus.classList.toggle('is-shown', kind !== 'idle');
    planBtn.classList.toggle('is-failed', kind === 'bad');
  }
  function updateMetrics() {
    const fresh = st.result && layoutKey() === st.plannedKey;
    f('blocks').textContent = String(st.blocks.filter(isMoved).length);
    f('cmds').textContent = fresh ? String(st.commands.length) : '0';
    f('bytes').textContent = fresh && st.commands.length ? String(6 + st.commands.length * 9) : '0';
    f('ms').textContent = fresh && st.result.ms != null ? String(Math.max(1, Math.round(st.result.ms))) : '0';
  }

  function setOp(op) {
    if (op === st.op) return;
    st.op = op;
    const s = OP_STYLE[op];
    f('op').textContent = op;
    statusEl.style.setProperty('--op-color', s.color);
    lcdImg.style.setProperty('--lcd-glow', `${s.color}99`);
    lcdImg.src = new URL(`assets/lcd/${s.file}`, ctx.base).href;
    lcdImg.alt = s.alt;
    view?.setOp(op);
  }

  // Plan
  function restorePlan(snap) {
    applyResult(snap.result, snap.plannedKey, objectsOf(st.blocks), false, false);
    if (st.timeline && snap.t > 0) seek(snap.t, true);
  }

  function invalidatePlan() {
    if (!st.result && !st.timeline) return;
    if (st.lastPlan && st.lastPlan.plannedKey === st.plannedKey) st.lastPlan.t = st.t;
    pause();
    st.result = null;
    st.timeline = null;
    st.commands = [];
    st.cmdTimes = [];
    st.plannedKey = '';
    view?.clearRoute();
    renderOutputs();
    seek(0, true);
    setStatus('idle', 'Ready to plan', 'Targets changed. Press Plan route to search for a new route.');
    updateMetrics();
    updateControls();
  }

  async function plan({ autoplay = !reduced(), quiet = false } = {}) {
    if (st.planning) return;
    if (st.blocks.some((b) => b.check === 'bad')) return;
    pause();
    st.planning = true;
    overlay.classList.add('is-busy');
    planBtn.classList.add('is-busy');
    updateControls();
    if (!quiet) setStatus('planning', 'Searching', 'Running the app planner on this board.');
    const key = layoutKey();
    const objects = objectsOf(st.blocks);
    const positions = positionsOf(st.blocks);
    const result = await runner.plan(objects, positions);
    if (disposed || result.status === 'cancelled') return;
    st.planning = false;
    overlay.classList.remove('is-busy');
    planBtn.classList.remove('is-busy');
    applyResult(result, key, objects, autoplay);
  }

  function applyResult(result, key, objects, autoplay, animate = !reduced()) {
    st.result = result;
    st.plannedKey = key;
    st.lastPlan = { result, plannedKey: key, t: 0 };
    st.commands = [];
    st.cmdTimes = [];
    st.cmdCycle = [];
    st.timeline = null;
    const nameOf = (id) => `block ${st.blocks.find((b) => b.id === id)?.n ?? '?'}`;
    if (result.status === 'found') {
      try {
        for (const [ci, cycle] of result.cycles.entries()) {
          const list = P.commandsForRoute(cycle.route, cycle.robotStart);
          st.commands.push(...list);
          st.cmdCycle.push(...list.map(() => ci));
        }
        P.buildRobotUpload(result.cycles, result.cycles.length);
        st.timeline = P.buildPreviewTimeline(objects, result.cycles);
      } catch (err) {
        result = st.result = { ...result, status: 'error', message: err.message };
      }
    }
    if (result.status === 'found' && st.timeline) {
      st.cmdTimes = commandTimes(st.timeline, st.commands);
      const n = result.cycles.length;
      const order = result.order.map((id) => st.blocks.find((b) => b.id === id).n).join(', ');
      const orderNote = n > 1 ? ` Order: block ${order}.` : '';
      const tries = result.attempts > 1 ? ` Found on order ${result.attempts} of ${result.orders}.` : '';
      setStatus('found', 'Route found', `${n} ${n === 1 ? 'block' : 'blocks'}, ${st.commands.length} GO_TO commands, planned in ${Math.max(1, Math.round(result.ms))} ms in this browser.${orderNote}${tries}`);
    } else if (result.status === 'nothing') {
      setStatus('warn', 'Nothing to move', 'Drag a numbered target away from its block, then plan again.');
    } else if (result.status === 'no-path') {
      setStatus('bad', `No route for ${nameOf(result.failedId)}`, `The planner could not fit a clear approach and one straight push for that block. The robot needs about 15.6 cm of clear room around its approach route, and the push must stay clear of other blocks and the table edge, so targets near an edge or another block often fail. Try Find a spot that works, or pick a spot with more open space.`);
    } else if (result.status === 'search-limit') {
      setStatus('bad', 'Search limit reached', `The push search for ${nameOf(result.failedId)} hit its step limit without finding a route. Try Find a spot that works, or a target with a more open path.`);
    } else {
      setStatus('bad', 'Planner error', 'The planner stopped unexpectedly. Reset the targets and try again.');
      if (result.message) console.warn('[planner]', result.message);
    }
    if (result.failedId) {
      const fb = st.blocks.find((b) => b.id === result.failedId);
      if (fb) view?.updateTarget(fb, 'bad');
    }
    view?.setRoute(result, st.commands, animate);
    updateSnapButton();
    renderOutputs();
    seek(0, true);
    updateMetrics();
    updateControls();
    st.autoplayAfterDraw = autoplay && !!st.timeline;
    if (st.autoplayAfterDraw && (!view || !view.drawing)) {
      st.autoplayAfterDraw = false;
      play();
    }
  }

  // Arrival time of each command along the preview timeline. Commands are exact waypoints, so each one
  // matches the end of a timeline segment, in order.
  function commandTimes(timeline, commands) {
    const times = [];
    let k = 0;
    for (const s of timeline.segments) {
      const p = s.to.robotPose;
      while (k < commands.length && Math.hypot(p.xCm - commands[k].xCm, p.yCm - commands[k].yCm) < 0.02) {
        times.push(s.startMs + s.durationMs);
        k++;
      }
    }
    const end = timeline.durationMs;
    while (times.length < commands.length) times.push(end);
    return times;
  }

  // Outputs: command list and hex dump
  let cmdRows = [];
  let hexRows = [];
  function renderOutputs() {
    cmdRows = [];
    hexRows = [];
    st.activeCmd = -2;
    const fresh = st.result?.status === 'found' && st.commands.length;
    if (!fresh) {
      const msg = st.result && st.result.status !== 'found' ? 'No commands. The robot only gets a route when every moved block has one.' : 'Plan a route to see the commands.';
      cmdList.innerHTML = `<li class="pl-empty">${msg}</li>`;
      hexView.innerHTML = '<p class="pl-empty">The framed bytes appear here.</p>';
      return;
    }
    const frag = document.createDocumentFragment();
    let lastCycle = -1;
    st.commands.forEach((c, i) => {
      const ci = st.cmdCycle[i];
      if (ci !== lastCycle) {
        lastCycle = ci;
        const g = document.createElement('li');
        g.className = 'pl-cmdgroup';
        const b = st.blocks.find((x) => x.id === st.result.cycles[ci].selectedObjectId);
        g.innerHTML = `<b>${b.n}</b>Block ${b.n}, approach and push`;
        frag.appendChild(g);
      }
      const li = document.createElement('li');
      li.className = 'pl-cmd';
      const ev = c.eventType === 1 ? '<span class="pl-ev pl-ev--1">CAPTURE</span>' : c.eventType === 2 ? '<span class="pl-ev pl-ev--2">RELEASE</span>' : '<span></span>';
      li.innerHTML = `<span class="pl-cmd__i">${String(i + 1).padStart(2, '0')}</span><span class="pl-cmd__op">GO_TO</span><span class="pl-cmd__xy">${fmt(c.xCm)}, ${fmt(c.yCm)}</span>${ev}`;
      frag.appendChild(li);
      cmdRows.push(li);
    });
    cmdList.textContent = '';
    cmdList.appendChild(frag);

    const bytes = framePacket(st.commands);
    const hf = document.createDocumentFragment();
    const head = document.createElement('div');
    head.className = 'pl-hexrow pl-hexrow--head';
    head.innerHTML = `<span class="pl-hexrow__off">0000</span><span class="pl-hexrow__bytes">${[0, 1, 2, 3].map((i) => `<i class="pl-b-sync">${hex(bytes[i])}</i>`).join('')}<i class="pl-b-len g">${hex(bytes[4])}</i><i class="pl-b-len">${hex(bytes[5])}</i></span><span class="pl-hexrow__tag">count ${st.commands.length}</span>`;
    hf.appendChild(head);
    st.commands.forEach((c, i) => {
      const o = 6 + i * 9;
      const row = document.createElement('div');
      row.className = 'pl-hexrow';
      const xs = [0, 1, 2, 3].map((k) => `<i class="pl-b-x">${hex(bytes[o + k])}</i>`).join('');
      const ys = [4, 5, 6, 7].map((k) => `<i class="pl-b-y${k === 4 ? ' g' : ''}">${hex(bytes[o + k])}</i>`).join('');
      const evb = bytes[o + 8];
      row.innerHTML = `<span class="pl-hexrow__off">${o.toString(16).toUpperCase().padStart(4, '0')}</span><span class="pl-hexrow__bytes">${xs}${ys}<i class="${evb ? 'pl-b-ev' : 'pl-b-ev0'} g">${hex(evb)}</i></span><span class="pl-hexrow__tag">#${String(i + 1).padStart(2, '0')}</span>`;
      hf.appendChild(row);
      hexRows.push(row);
    });
    hexView.textContent = '';
    hexView.appendChild(hf);
    hexView.setAttribute('aria-label', `Packet bytes in hexadecimal, little endian, ${bytes.length} bytes in total`);
    cmdList.scrollTop = 0;
    hexView.scrollTop = 0;
  }

  function scrollInto(container, row) {
    if (!row) return;
    const top = row.offsetTop - container.clientHeight / 2 + row.offsetHeight / 2;
    if (Math.abs(container.scrollTop - top) < 4) return;
    container.scrollTo({ top: Math.max(0, top), behavior: reduced() ? 'auto' : 'smooth' });
  }

  function setActiveCmd(i) {
    if (i === st.activeCmd) return;
    st.activeCmd = i;
    cmdRows.forEach((r, k) => {
      r.classList.toggle('is-active', k === i);
      r.classList.toggle('is-done', i >= 0 ? k < i : i === -1);
    });
    hexRows.forEach((r, k) => {
      r.classList.toggle('is-active', k === i);
      r.classList.toggle('is-done', i >= 0 ? k < i : i === -1);
    });
    if (i >= 0) {
      scrollInto(cmdList, cmdRows[i]);
      scrollInto(hexView, hexRows[i]);
    }
    view?.setActive(i >= 0 ? st.commands[i] : null);
  }

  function currentCycle() {
    if (!st.timeline || !st.result?.cycles) return null;
    const s = P.samplePreview(st.timeline, Math.min(st.t, st.timeline.durationMs - 1));
    const ci = Math.min(st.result.cycles.length - 1, Math.max(0, s.objectNumber - 1));
    return { cycle: st.result.cycles[ci], done: st.result.cycles.slice(0, ci).map((c) => c.selectedObjectId) };
  }

  // Playback
  function seek(t, jump = false) {
    const tl = st.timeline;
    st.t = tl ? Math.max(0, Math.min(t, tl.durationMs)) : 0;
    if (!tl) {
      blockPositions = null;
      view?.setBlockPositions(st.blocks, null);
      view?.setRobotPose(P.INITIAL_ROBOT_POSE, true);
      setActiveCmd(-2);
      setPhase(null);
      setOp('WAITING');
      updateTime();
      view?.invalidate();
      return;
    }
    const s = P.samplePreview(tl, Math.min(st.t, tl.durationMs - 1));
    blockPositions = s.positions;
    view?.setBlockPositions(st.blocks, s.positions);
    view?.setRobotPose(s.robotPose, jump);
    const ended = st.t >= tl.durationMs - 1;
    const started = st.t > 0;
    let idx = st.cmdTimes.findIndex((at) => at > st.t + 0.5);
    if (!started) idx = -2;
    else if (idx < 0) idx = -1;
    setActiveCmd(idx);
    setPhase(started && !ended && s.phase !== 'Complete' ? s.phase : null);
    const last = s.objectNumber === st.result.cycles.length;
    let op = 'SEEKING';
    if (!started || ended || s.phase === 'Complete' || (s.phase === 'Release' && last)) op = 'WAITING';
    else if (s.phase === 'Push' || s.phase === 'Capture') op = 'PUSHING';
    setOp(op);
    updateTime();
    if (st.zone) refreshZone();
  }

  function setPhase(phase) {
    if (phase === st.phase) return;
    st.phase = phase;
    phaseEls.forEach((li) => li.classList.toggle('is-active', li.dataset.phase === phase));
  }

  function updateTime() {
    const dur = st.timeline?.durationMs ?? 0;
    f('t').textContent = (st.t / 1000).toFixed(1);
    f('dur').textContent = (dur / 1000).toFixed(1);
    const v = dur ? Math.round((st.t / dur) * 1000) : 0;
    if (document.activeElement !== scrubber || st.playing) scrubber.value = String(v);
    scrubber.style.setProperty('--p', `${v / 10}%`);
    scrubber.setAttribute('aria-valuetext', `${(st.t / 1000).toFixed(1)} of ${(dur / 1000).toFixed(1)} seconds`);
  }

  function play() {
    if (!st.timeline) return;
    if (st.t >= st.timeline.durationMs - 1) seek(0, true);
    st.playing = true;
    updateControls();
    if (view) view.invalidate();
    else startFallbackClock();
  }
  function pause() {
    st.playing = false;
    st.autoplayAfterDraw = false;
    updateControls();
  }

  // Without WebGL there is no frame loop, so a small clock drives the list and hex highlight.
  let fallbackRaf = 0;
  function startFallbackClock() {
    cancelAnimationFrame(fallbackRaf);
    let last = performance.now();
    const step = (now) => {
      const dt = Math.min(0.1, (now - last) / 1000);
      last = now;
      if (tick(dt)) fallbackRaf = requestAnimationFrame(step);
    };
    fallbackRaf = requestAnimationFrame(step);
  }

  function tick(dt) {
    if (!st.playing || !st.timeline) return false;
    const next = st.t + dt * 1000;
    if (next >= st.timeline.durationMs) {
      seek(st.timeline.durationMs);
      pause();
      return false;
    }
    seek(next);
    return true;
  }

  function updateControls() {
    const fresh = !!st.timeline && layoutKey() === st.plannedKey;
    const bad = st.blocks.some((b) => b.check === 'bad');
    planBtn.disabled = st.planning || bad;
    randomBtn.disabled = st.planning;
    playBtn.classList.toggle('is-playing', st.playing);
    playBtn.setAttribute('aria-label', st.playing ? 'Pause' : 'Play');
    playBtn.disabled = st.planning;
    resetBtn.disabled = !fresh;
    scrubber.disabled = !fresh;
    updateSnapButton();
  }

  // After a failed plan, offer to move the failed block's target to the nearest spot that gets a route.
  function updateSnapButton() {
    if (!snapBtn) return;
    const r = st.result;
    const b = r?.failedId && st.blocks.find((x) => x.id === r.failedId);
    const show = !!b && !st.planning && !st.dragging && layoutKey() === st.plannedKey && st.snapTried !== st.plannedKey && (r.status === 'no-path' || r.status === 'search-limit');
    snapBtn.hidden = !show;
    if (show) snapBtn.querySelector('span').textContent = `Find a spot that works for block ${b.n}`;
  }

  const SNAP_RINGS_CM = [4, 8, 12, 16];
  async function findNearby() {
    const r = st.result;
    const b = r?.failedId && st.blocks.find((x) => x.id === r.failedId);
    if (st.planning || !b) return;
    markInteracted();
    st.snapTried = st.plannedKey;
    const from = { ...b.target };
    const spots = [];
    for (const [ring, rad] of SNAP_RINGS_CM.entries()) {
      for (let k = 0; k < 8; k++) {
        const a = ((k + (ring % 2) * 0.5) / 8) * Math.PI * 2;
        const c = clampTarget(b, { x: from.x + rad * Math.cos(a), y: from.y + rad * Math.sin(a) });
        if (spots.some((q) => Math.hypot(q.x - c.x, q.y - c.y) < 1.5)) continue;
        if (Math.hypot(c.x - b.home.x, c.y - b.home.y) < 3) continue;
        if (targetCheck(st.blocks, b, c) !== 'ok') continue;
        spots.push(c);
      }
    }
    spots.sort((p, q) => Math.hypot(p.x - from.x, p.y - from.y) - Math.hypot(q.x - from.x, q.y - from.y));
    const far = SNAP_RINGS_CM[SNAP_RINGS_CM.length - 1];
    if (!spots.length) {
      updateControls();
      setStatus('bad', 'No open spot nearby', `Every spot within ${far} cm of the block ${b.n} target is off the table, in the edge band, or on another block. Drag it somewhere more open.`);
      return;
    }
    const base = positionsOf(st.blocks);
    const variants = spots.map((c) => base.map((q) => (q.id === b.id ? { id: b.id, dx: (c.x - b.home.x) / L, dy: (c.y - b.home.y) / W } : q)));
    pause();
    st.planning = true;
    overlay.classList.add('is-busy');
    planBtn.classList.add('is-busy');
    updateControls();
    setStatus('planning', 'Searching nearby', `Trying up to ${spots.length} spots within ${far} cm of the block ${b.n} target, nearest first.`);
    const objects = objectsOf(st.blocks);
    // Several short lived workers when possible, else one sequential search in the planner worker.
    const res = (await probeNearby(objects, variants)) || (await runner.nearby(objects, variants));
    if (disposed || res.status === 'cancelled') return;
    st.planning = false;
    overlay.classList.remove('is-busy');
    planBtn.classList.remove('is-busy');
    if (res.status === 'found') {
      const c = spots[res.index];
      invalidatePlan();
      setTarget(b, c);
      updateHandleStates();
      applyResult(res.result, layoutKey(), objects, !reduced());
      const moved = Math.max(1, Math.round(Math.hypot(c.x - from.x, c.y - from.y)));
      f('text').textContent = `Moved the block ${b.n} target ${moved} cm. ${f('text').textContent}`;
    } else {
      updateControls();
      setStatus('bad', 'No nearby spot found', `None of the ${res.tried} open spots within ${far} cm of the block ${b.n} target got a route. Drag it somewhere more open, or press Try another layout.`);
    }
  }

  // Scenarios
  function loadScenario(scn) {
    pause();
    st.blocks = buildBlocks(scn);
    for (const o of st.blocks) o.check = targetCheck(st.blocks, o, o.target);
    st.result = null;
    st.timeline = null;
    st.commands = [];
    st.plannedKey = '';
    st.lastPlan = null;
    st.snapTried = '';
    st.focusBlock = null;
    view?.clearRoute();
    view?.setBlocks(st.blocks);
    buildHandles();
    renderOutputs();
    seek(0, true);
    updateMetrics();
    updateControls();
  }

  // Wire up controls
  planBtn.addEventListener('click', () => {
    markInteracted();
    plan();
  });
  playBtn.addEventListener('click', async () => {
    markInteracted();
    if (st.playing) return pause();
    if (!st.timeline || layoutKey() !== st.plannedKey) {
      await plan({ autoplay: true });
      return;
    }
    if (view?.drawing) view.finishDraw();
    play();
  });
  resetBtn.addEventListener('click', () => {
    pause();
    seek(0, true);
  });
  randomBtn.addEventListener('click', () => {
    markInteracted();
    const pool = PRESETS.length ? PRESETS : [DEFAULT_SCENARIO];
    let i = st.scenarioIndex;
    if (pool.length > 1) while (i === st.scenarioIndex) i = Math.floor(Math.random() * pool.length);
    st.scenarioIndex = i;
    loadScenario(pool[i]);
    plan();
  });
  snapBtn?.addEventListener('click', () => findNearby());
  zoneBtn.addEventListener('click', () => {
    st.zone = !st.zone;
    zoneBtn.setAttribute('aria-pressed', String(st.zone));
    refreshZone();
  });
  viewBtns.forEach((btn) =>
    btn.addEventListener('click', () => {
      viewBtns.forEach((b) => b.setAttribute('aria-pressed', String(b === btn)));
      view?.setView(btn.dataset.view);
    }),
  );
  scrubber.addEventListener('input', () => {
    if (!st.timeline) return;
    pause();
    view?.finishDraw();
    seek((Number(scrubber.value) / 1000) * st.timeline.durationMs, true);
  });

  // The 3D view. Without WebGL the poster stays and the panels still work.
  const hooks = {
    base: ctx.base,
    blocks: () => st.blocks,
    tick: (dt) => tick(dt),
    isPlaying: () => st.playing,
    onProject: () => projectOverlay(),
    onDrawn: () => {
      if (st.autoplayAfterDraw) {
        st.autoplayAfterDraw = false;
        setTimeout(() => !disposed && play(), 250);
      }
    },
  };
  if (ctx.webgl) {
    try {
      const lib = await loadSceneLibs();
      view = await lib.mountScene(sceneEl, () => createView(sceneEl, hooks, lib));
    } catch (err) {
      console.error('[planner] 3D view failed, using the flat view instead', err);
      view = null;
    }
  }
  // No WebGL, or the 3D scene failed: draw the same board top down on a 2D canvas.
  if (!view && !disposed) {
    sceneEl.classList.remove('is-fallback');
    try {
      view = create2DView(sceneEl, hooks);
      const chip = document.createElement('span');
      chip.className = 'pl-codechip';
      chip.textContent = 'Flat view, WebGL is off';
      $('.pl-tags')?.appendChild(chip);
    } catch (err) {
      console.error('[planner] flat view failed, showing poster instead', err);
      sceneEl.classList.add('is-fallback');
      view = null;
    }
  }
  if (disposed) {
    view?.dispose();
    return;
  }

  // On narrow screens start in the top view, which makes small targets easier to drag.
  if (view && sceneEl.clientWidth < 600) {
    view.setView('top', true);
    viewBtns.forEach((b) => b.setAttribute('aria-pressed', String(b.dataset.view === 'top')));
  }

  loadScenario(DEFAULT_SCENARIO);
  setHint('Drag a number to set where that block goes');
  await plan({ autoplay: false, quiet: true });

  // Play once the first time the scene is well in view.
  let io = null;
  if (!reduced() && view) {
    io = new IntersectionObserver(
      (entries) => {
        if (entries[0].isIntersecting) {
          io.disconnect();
          io = null;
          if (st.timeline && !st.playing && st.t === 0 && !st.interacted) setTimeout(() => !disposed && play(), 500);
        }
      },
      { threshold: 0.55 },
    );
    io.observe(sceneEl);
  }

  return () => {
    disposed = true;
    io?.disconnect();
    cancelAnimationFrame(fallbackRaf);
    runner.dispose();
    view?.dispose();
  };
}

// Layouts the real planner solves, checked again after rounding to 0.1 cm. Every block and target stays at least
// 15.6 cm (the robot clearance radius) from the robot start pose, so no target ghost cuts through the robot at t = 0.
// PRESETS:start
const PRESETS = [
  DEFAULT_SCENARIO,
  { blocks: [{ pts: [[-3.9,-5],[5.1,-3.9],[3.9,5.1],[-5,3.9]], c: [71.7,48.7], t: [64,69.8] }, { pts: [[-4.3,-2.4],[2.4,-4.3],[4.3,2.4],[-2.4,4.3]], c: [40.6,62.9], t: [58.2,35.1] }, { pts: [[-3.5,-5.3],[5.3,-3.5],[3.5,5.3],[-5.3,3.5]], c: [92.5,75.8], t: [92.5,75.8] }] },
  { blocks: [{ pts: [[-3.6,-4.4],[4.4,-3.6],[3.6,4.4],[-4.4,3.6]], c: [24.6,75.7], t: [24.6,75.7] }, { pts: [[-4.2,-4.8],[4.8,-4.2],[4.2,4.8],[-4.8,4.2]], c: [60,56.5], t: [78.6,69.7] }, { pts: [[-4,-2.9],[2.9,-4],[4,2.9],[-2.9,4]], c: [79.5,27.8], t: [61,32.2] }] },
  { blocks: [{ pts: [[-5.4,-3.3],[3.3,-5.4],[5.4,3.3],[-3.3,5.4]], c: [59,41.8], t: [77.9,52.6] }, { pts: [[-4.6,-5.5],[6.9,-2.2],[4.6,5.5],[-6.9,2.2]], c: [76.5,74.9], t: [57.2,71.2] }, { pts: [[-1.9,-5.5],[4,-4.3],[1.9,5.5],[-4,4.3]], c: [36.5,73.1], t: [36.5,73.1] }] },
  { blocks: [{ pts: [[-5.4,-2.3],[4.6,-3.6],[5.4,2.3],[-4.5,3.6]], c: [88.4,54.7], t: [87.6,28.6] }, { pts: [[-5.9,-4.2],[6.1,-3.8],[5.9,4.2],[-6.1,3.8]], c: [42.4,68.5], t: [62.7,54.3] }, { pts: [[-2.8,-5.7],[5.7,-2.8],[2.8,5.7],[-5.7,2.8]], c: [66.4,25.7], t: [66.4,25.7] }] },
  { blocks: [{ pts: [[-5.9,-3.6],[6.1,-3.3],[5.9,3.7],[-6.1,3.4]], c: [76.8,32.5], t: [97.4,44.4] }, { pts: [[-4.6,-4.4],[4.4,-4.6],[4.6,4.4],[-4.4,4.6]], c: [44,64.1], t: [24.2,65.7] }, { pts: [[-2,-5.5],[3.9,-4.4],[2.1,5.5],[-3.8,4.4]], c: [91.8,65.6], t: [91.8,65.6] }] },
  { blocks: [{ pts: [[-4.5,-5.6],[6.9,-2],[4.5,5.6],[-6.9,2]], c: [74.1,34.6], t: [92.1,46.5] }, { pts: [[-3.6,-5.2],[5.2,-3.6],[3.6,5.2],[-5.2,3.6]], c: [37.4,64.9], t: [56.8,68] }, { pts: [[-4.2,-4.8],[4.8,-4.2],[4.2,4.8],[-4.8,4.2]], c: [91.3,73.8], t: [91.3,73.8] }] },
  { blocks: [{ pts: [[-2.8,-4.9],[4.9,-2.8],[2.8,4.9],[-4.9,2.8]], c: [72.9,28], t: [92.9,35] }, { pts: [[-5.5,-4.7],[6.4,-3.3],[5.5,4.7],[-6.4,3.3]], c: [56,73], t: [74.9,70] }, { pts: [[-4.5,-5.3],[6.8,-1.3],[4.5,5.3],[-6.8,1.3]], c: [95.1,61.2], t: [95.1,61.2] }] },
  { blocks: [{ pts: [[-2.1,-4.5],[4.5,-2.1],[2.1,4.5],[-4.5,2.1]], c: [61.1,27.8], t: [87,22.4] }, { pts: [[-2.2,-4.4],[4.4,-2.2],[2.2,4.4],[-4.4,2.2]], c: [35.9,67.6], t: [69.8,74.5] }, { pts: [[-3.8,-4.4],[2.1,-5.4],[3.8,4.4],[-2.1,5.4]], c: [88,51], t: [88,51] }] },
  { blocks: [{ pts: [[-6.2,-3.1],[5.8,-3.9],[6.2,3.1],[-5.8,3.9]], c: [80.3,66.6], t: [59.9,53.7] }, { pts: [[-6.6,-2.1],[5.1,-4.7],[6.6,2.1],[-5.1,4.7]], c: [46.5,74], t: [24,63.2] }, { pts: [[-3.9,-3],[3,-3.9],[3.9,3],[-3,3.9]], c: [79.5,27.1], t: [79.5,27.1] }] },
  { blocks: [{ pts: [[-5.7,-1.3],[3.8,-4.4],[5.7,1.3],[-3.8,4.4]], c: [74,40.3], t: [66.5,74.3] }, { pts: [[-3.9,-3],[3.1,-3.9],[3.9,3.1],[-3,3.9]], c: [44.6,59.7], t: [72.4,44.7] }, { pts: [[-5.1,-4.7],[6.6,-2.1],[5.1,4.7],[-6.6,2.1]], c: [90.7,74.7], t: [90.7,74.7] }] },
  { blocks: [{ pts: [[-5.3,-2.3],[4.6,-3.6],[5.3,2.4],[-4.6,3.6]], c: [53.7,61.4], t: [67.2,48.9] }, { pts: [[-5.2,-2.7],[4.8,-3.3],[5.2,2.7],[-4.8,3.3]], c: [88.5,55.8], t: [89.8,36.7] }, { pts: [[-5.3,-4.5],[6.5,-2.4],[5.3,4.5],[-6.5,2.4]], c: [69.3,27.1], t: [69.3,27.1] }] },
  { blocks: [{ pts: [[-3.7,-4.3],[4.3,-3.7],[3.7,4.3],[-4.3,3.7]], c: [73.6,35.9], t: [96.7,23] }, { pts: [[-5.2,-3.6],[3.6,-5.2],[5.2,3.6],[-3.6,5.2]], c: [41.8,71.5], t: [24,76.4] }, { pts: [[-5.7,-3.9],[6.2,-3],[5.7,3.9],[-6.2,3]], c: [86.5,72.8], t: [86.5,72.8] }] },
  { blocks: [{ pts: [[-2.9,-4],[4,-2.9],[2.9,4],[-4,2.9]], c: [74.5,33.6], t: [85.2,51.2] }, { pts: [[-5.6,-1.6],[4,-4.2],[5.6,1.6],[-4,4.2]], c: [55.2,64], t: [70.7,74.2] }, { pts: [[-5.6,-1.5],[4,-4.3],[5.6,1.5],[-3.9,4.3]], c: [95.4,74.4], t: [95.4,74.4] }] },
  { blocks: [{ pts: [[-3,-5.6],[5.6,-3],[3,5.6],[-5.6,3]], c: [69.2,67.7], t: [93.8,48.4] }, { pts: [[-5.9,-4.1],[6.1,-3.9],[5.9,4.1],[-6.1,3.9]], c: [24.2,66.3], t: [24.2,66.3] }, { pts: [[-5.3,-3.4],[3.5,-5.3],[5.4,3.5],[-3.4,5.4]], c: [64.5,29], t: [96.2,25.8] }] },
{ blocks: [{ pts: [[1.2,-5],[4.5,2.5],[-1.2,5],[-4.5,-2.5]], c: [61.9,29.7], t: [94.2,50.6] }, { pts: [[5.2,-1.6],[3.1,4.5],[-5.2,1.6],[-3.1,-4.5]], c: [73.1,71.5], t: [73.1,71.5] }, { pts: [[-4.5,-4.5],[5.6,-2.9],[4.5,4.5],[-5.6,2.9]], c: [51.2,65.5], t: [66.8,29.2] }] },
  { blocks: [{ pts: [[7.7,0.6],[-1,7.6],[-7.7,-0.6],[1,-7.6]], c: [68.8,58], t: [94,69.9] }, { pts: [[-1.9,-6],[6.2,1.2],[1.9,6],[-6.2,-1.2]], c: [25.8,65.6], t: [25.8,65.6] }, { pts: [[1.7,-6.4],[6.4,1.3],[-1.7,6.4],[-6.4,-1.3]], c: [68.9,28], t: [94.3,43.7] }] },
  { blocks: [{ pts: [[3.1,-6.4],[5,5.1],[-3.1,6.4],[-5,-5.1]], c: [41.8,59.7], t: [24.9,57.9] }, { pts: [[5.4,-4.5],[2.4,6.6],[-5.4,4.5],[-2.4,-6.6]], c: [66.2,54.1], t: [66.6,32] }, { pts: [[4,-4.9],[4.4,4.5],[-4,4.9],[-4.4,-4.5]], c: [87,48.1], t: [87,48.1] }] },
  { blocks: [{ pts: [[4.1,2.5],[-3.1,3.7],[-4.1,-2.5],[3.1,-3.7]], c: [52.6,30.9], t: [82.1,35.9] }, { pts: [[5.3,2.9],[-2.7,5.4],[-5.3,-2.9],[2.7,-5.4]], c: [38,74], t: [60.4,61.9] }, { pts: [[-3.8,-5.2],[6.4,-1.1],[3.8,5.2],[-6.4,1.1]], c: [90.1,62.8], t: [90.1,62.8] }] },
  { blocks: [{ pts: [[4.7,-2.2],[1.6,4.9],[-4.7,2.2],[-1.6,-4.9]], c: [49.8,47.6], t: [78.6,33.7] }, { pts: [[5.5,-2.9],[2.5,5.7],[-5.5,2.9],[-2.5,-5.7]], c: [95.9,46.4], t: [95.9,46.4] }, { pts: [[-1,-6.7],[6.7,0.9],[1,6.7],[-6.7,-0.9]], c: [56,67.7], t: [79.9,60.8] }] },
  { blocks: [{ pts: [[-4.8,-4.4],[5,-4.1],[4.8,4.4],[-5,4.1]], c: [35.3,70.7], t: [35.3,70.7] }, { pts: [[3.2,-3.7],[2.9,3.9],[-3.2,3.7],[-2.9,-3.9]], c: [76,54.6], t: [76.8,73] }, { pts: [[4.2,2.5],[-2.5,4.2],[-4.2,-2.5],[2.5,-4.2]], c: [76.6,28.2], t: [51.4,43.8] }] },
  { blocks: [{ pts: [[5.9,-1.7],[2.4,5.7],[-5.9,1.7],[-2.4,-5.7]], c: [25.8,56.1], t: [28.4,74.8] }, { pts: [[5.1,-3.6],[4.8,4],[-5.1,3.6],[-4.8,-4]], c: [59.7,41.3], t: [42.1,59] }, { pts: [[-0.3,-5.2],[5.2,-0.8],[0.3,5.2],[-5.2,0.8]], c: [93,65.8], t: [93,65.8] }] },
  { blocks: [{ pts: [[5.2,-2.7],[1,5.7],[-5.2,2.7],[-1,-5.7]], c: [34.8,56.1], t: [36.6,72.9] }, { pts: [[-2.9,-5.5],[4.3,-4.5],[2.9,5.5],[-4.3,4.5]], c: [83.4,28.9], t: [83.4,28.9] }, { pts: [[-3.1,-4.4],[4.3,-3.2],[3.1,4.4],[-4.3,3.2]], c: [52.7,44.7], t: [69.5,67] }] },
  { blocks: [{ pts: [[5.2,3.4],[-4.9,3.7],[-5.2,-3.4],[4.9,-3.7]], c: [87.8,32.9], t: [87.8,32.9] }, { pts: [[6.2,1.5],[-3.6,5.4],[-6.2,-1.5],[3.6,-5.4]], c: [57,41.9], t: [54.8,25.5] }, { pts: [[1.7,-4.3],[4.4,1.4],[-1.7,4.3],[-4.4,-1.4]], c: [81.1,61.4], t: [33.9,65.5] }] },
  { blocks: [{ pts: [[-3.9,-5.9],[5.2,-4.8],[3.9,5.9],[-5.2,4.8]], c: [61.3,49], t: [93.2,73.7] }, { pts: [[-3.7,-5.1],[4.2,-4.7],[3.7,5.1],[-4.2,4.7]], c: [39.9,62.9], t: [61.4,74.7] }, { pts: [[5.7,-5.2],[5.1,5.8],[-5.7,5.2],[-5.1,-5.8]], c: [81.2,24.5], t: [81.2,24.5] }] },
  { blocks: [{ pts: [[-5.4,-4.5],[5.7,-4.1],[5.4,4.5],[-5.7,4.1]], c: [70.8,40.5], t: [55,45.3] }, { pts: [[5.3,-2.6],[4.3,4.1],[-5.3,2.6],[-4.3,-4.1]], c: [27.9,63.6], t: [27.9,63.6] }, { pts: [[6.8,0.6],[-1,6.7],[-6.8,-0.6],[1,-6.7]], c: [50.9,56.4], t: [63.2,67.6] }] },
];
// PRESETS:end
