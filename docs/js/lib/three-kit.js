// Shared three.js setup for every scene on the page.
// createStage gives a renderer with ACES tone mapping, sRGB output, a capped pixel ratio, a studio environment
// (RoomEnvironment through PMREM), a resize observer, optional bloom, and a render loop that pauses offscreen
// and while the tab is hidden. See contract.md for the full API.

import * as THREE from 'three';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';

export { THREE };

// One image request per URL for the whole page.
// THREE.Cache lets every TextureLoader share an image, including one still in flight, so the hero, the planner,
// the hardware scene and robot.js never fetch the same LCD sprite twice. Same origin images also load without
// CORS mode, which matches plain <img> tags and new Image() preloads, so the browser can reuse those requests too.
// Same origin images never taint WebGL, so nothing is lost.
THREE.Cache.enabled = true;
if (typeof location !== 'undefined') {
  const baseImageLoad = THREE.ImageLoader.prototype.load;
  THREE.ImageLoader.prototype.load = function load(url, ...rest) {
    try {
      const full = new URL((this.path || '') + url, location.href);
      if (full.origin === location.origin) this.crossOrigin = undefined;
    } catch {
      // Leave unusual URLs to three.js as they are.
    }
    return baseImageLoad.call(this, url, ...rest);
  };
}

const COLORS = { pink: 0xff4f9a, blue: 0x4fc3ff, green: 0x6be38a, bg: 0x07080b };
export const TEAM_COLORS = COLORS;

let webglSupport = null;

// True when the browser can create a WebGL2 or WebGL context. The result is cached.
export function supportsWebGL() {
  if (webglSupport !== null) return webglSupport;
  // main.js already probed once at boot. Reuse that answer instead of creating another throwaway context.
  if (typeof window !== 'undefined' && typeof window.deskdozer?.webgl === 'boolean') return (webglSupport = window.deskdozer.webgl);
  try {
    const canvas = document.createElement('canvas');
    const gl = canvas.getContext('webgl2') || canvas.getContext('webgl');
    webglSupport = !!gl;
    gl?.getExtension('WEBGL_lose_context')?.loseContext();
  } catch {
    webglSupport = false;
  }
  return webglSupport;
}

const motionQuery = typeof window !== 'undefined' ? window.matchMedia('(prefers-reduced-motion: reduce)') : null;

// Live reduced motion flag. Read prefersReducedMotion() each time you need it, or listen with onReducedMotionChange.
export const prefersReducedMotion = () => !!motionQuery?.matches;
export function onReducedMotionChange(fn) {
  const handler = () => fn(prefersReducedMotion());
  motionQuery?.addEventListener('change', handler);
  return () => motionQuery?.removeEventListener('change', handler);
}

export const isCoarsePointer = () => window.matchMedia('(pointer: coarse)').matches;

// Runs init only when WebGL works. Otherwise the container keeps its .scene__poster image and gets .is-fallback.
// init may be async. Errors are caught and logged so one scene can never break the page.
export async function mountScene(container, init) {
  if (!supportsWebGL()) {
    document.documentElement.classList.add('no-webgl');
    container.classList.add('is-fallback');
    return null;
  }
  try {
    return await init();
  } catch (err) {
    console.error('[three-kit] scene failed, showing poster instead', err);
    container.classList.remove('is-ready');
    container.classList.add('is-fallback');
    return null;
  }
}

// == WebGL context budget ==
// Every stage pauses offscreen. On top of that, at most MAX_LIVE_CONTEXTS stages keep their WebGL context.
// When another stage needs one, the stage that left the viewport longest ago releases its context
// (forceContextLoss) and gets it back (forceContextRestore) once it comes within WAKE_MARGIN of the viewport again.
// This keeps GPU memory low on phones, where a few full screen contexts can get a tab reloaded.
// The page has three stages, so a budget of 3 keeps every context live. A forced loss and restore on the same
// renderer leaves old program and uniform objects reachable, so the heap grew on every pass through the page.
const MAX_LIVE_CONTEXTS = 3;
const WAKE_MARGIN = '100%';
const liveStages = new Set();

function enforceContextBudget() {
  const live = [...liveStages].filter((r) => !r.suspended || r.restoring);
  if (live.length <= MAX_LIVE_CONTEXTS) return;
  const idle = live.filter((r) => !r.near && !r.restoring).sort((a, b) => a.lastNear - b.lastNear);
  let count = live.length;
  for (const r of idle) {
    if (count <= MAX_LIVE_CONTEXTS) break;
    r.suspend();
    count--;
  }
}

// Debug handle for tests: how many stages exist and how many hold a live context.
if (typeof window !== 'undefined') {
  window.__threeKitStages = () =>
    [...liveStages].map((r) => ({
      id: r.container.closest('section')?.id ?? null,
      suspended: r.suspended,
      near: r.near,
      buffer: r.canvas ? `${r.canvas.width}x${r.canvas.height}` : null,
    }));
}

const TONE_MAPPINGS = {
  aces: THREE.ACESFilmicToneMapping,
  agx: THREE.AgXToneMapping,
  neutral: THREE.NeutralToneMapping,
  none: THREE.NoToneMapping,
};

// Creates a stage inside container (usually a .scene element). Returns a Promise for the stage object.
export async function createStage(container, options = {}) {
  const opts = {
    camera: {},
    clearColor: null,
    clearAlpha: 0,
    exposure: 1,
    toneMapping: 'aces',
    environment: true,
    envIntensity: 0.55,
    envBlur: 0.04,
    shadows: true,
    bloom: false,
    antialias: true,
    maxDpr: 2,
    frameloop: 'always',
    pauseOffscreen: true,
    offscreenMargin: '15%',
    controls: false,
    onFrame: null,
    autoStart: true,
    ...options,
  };

  const renderer = new THREE.WebGLRenderer({
    antialias: opts.antialias && !opts.bloom,
    alpha: opts.clearColor === null,
    powerPreference: 'high-performance',
    preserveDrawingBuffer: false,
  });
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.toneMapping = TONE_MAPPINGS[opts.toneMapping] ?? THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = opts.exposure;
  if (opts.clearColor === null) renderer.setClearColor(0x000000, 0);
  else renderer.setClearColor(opts.clearColor, opts.clearAlpha ?? 1);
  if (opts.shadows) {
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFShadowMap;
  }
  const dpr = () => Math.min(window.devicePixelRatio || 1, opts.maxDpr);
  renderer.setPixelRatio(dpr());

  const canvas = renderer.domElement;
  canvas.setAttribute('aria-hidden', 'true');
  canvas.tabIndex = -1;
  container.appendChild(canvas);

  const scene = new THREE.Scene();
  let pmrem = null;
  let envTexture = null;
  // Builds the studio environment. Runs again after a context restore, because a PMREM map lives only on the GPU.
  function buildEnvironment() {
    if (!opts.environment) return;
    const previous = envTexture;
    pmrem?.dispose();
    pmrem = new THREE.PMREMGenerator(renderer);
    const room = new RoomEnvironment();
    envTexture = pmrem.fromScene(room, opts.envBlur).texture;
    if (typeof room.dispose === 'function') room.dispose();
    else room.traverse((o) => o.geometry?.dispose());
    scene.environment = envTexture;
    scene.environmentIntensity = opts.envIntensity;
    if (previous) {
      scene.traverse((o) => {
        for (const m of [].concat(o.material ?? [])) {
          if (m.envMap === previous) m.envMap = envTexture;
        }
      });
      previous.dispose();
    }
  }
  buildEnvironment();
  // Render target content that has to be redrawn after a context restore, such as contact shadows.
  const restoreFns = new Set();

  let camera = opts.camera instanceof THREE.Camera ? opts.camera : null;
  if (!camera) {
    const c = { fov: 35, near: 0.05, far: 200, position: [0, 1.2, 3.2], target: [0, 0, 0], ...opts.camera };
    camera = new THREE.PerspectiveCamera(c.fov, 1, c.near, c.far);
    camera.position.set(...c.position);
    camera.lookAt(new THREE.Vector3(...c.target));
    camera.userData.target = new THREE.Vector3(...c.target);
  }

  const size = { width: 1, height: 1, dpr: dpr() };
  let started = false;
  let visible = !opts.pauseOffscreen;
  let rafId = 0;
  let needsRender = true;
  let readyMarked = false;
  let disposed = false;
  let elapsed = 0;
  let last = performance.now();
  // Budget record. suspend and resume trade the context away and back while the stage is far offscreen.
  const budget = {
    container,
    canvas: renderer.domElement,
    near: true,
    lastNear: performance.now(),
    suspended: false,
    restoring: false,
    suspend() {
      if (budget.suspended || disposed) return;
      budget.suspended = true;
      if (rafId) cancelAnimationFrame(rafId);
      rafId = 0;
      renderer.forceContextLoss();
    },
    resume() {
      if (!budget.suspended || budget.restoring || disposed) return;
      budget.restoring = true;
      renderer.forceContextRestore();
    },
  };

  const frameFns = new Set();
  const resizeFns = new Set();
  if (typeof opts.onFrame === 'function') frameFns.add(opts.onFrame);

  let composer = null;
  let bloomPass = null;
  if (opts.bloom) {
    const [{ EffectComposer }, { RenderPass }, { UnrealBloomPass }, { OutputPass }] = await Promise.all([
      import('three/addons/postprocessing/EffectComposer.js'),
      import('three/addons/postprocessing/RenderPass.js'),
      import('three/addons/postprocessing/UnrealBloomPass.js'),
      import('three/addons/postprocessing/OutputPass.js'),
    ]);
    const b = { strength: 0.25, radius: 0.4, threshold: 1.6, ...(typeof opts.bloom === 'object' ? opts.bloom : {}) };
    const target = new THREE.WebGLRenderTarget(1, 1, { type: THREE.HalfFloatType, samples: opts.antialias ? 4 : 0 });
    composer = new EffectComposer(renderer, target);
    composer.addPass(new RenderPass(scene, camera));
    bloomPass = new UnrealBloomPass(new THREE.Vector2(1, 1), b.strength, b.radius, b.threshold);
    composer.addPass(bloomPass);
    composer.addPass(new OutputPass());
  }

  let controls = null;
  if (opts.controls) {
    const { OrbitControls } = await import('three/addons/controls/OrbitControls.js');
    const c = {
      enableDamping: true,
      dampingFactor: 0.08,
      enableZoom: false,
      enablePan: false,
      rotateSpeed: 0.7,
      touch: false,
      ...(typeof opts.controls === 'object' ? opts.controls : {}),
    };
    controls = new OrbitControls(camera, canvas);
    const { touch, target, ...rest } = c;
    Object.assign(controls, rest);
    controls.target.copy(target ? new THREE.Vector3(...target) : camera.userData.target ?? new THREE.Vector3());
    // On phones the canvas should not trap vertical page scrolling, so drag to orbit stays off unless touch is true.
    if (isCoarsePointer() && !touch) controls.enabled = false;
    else canvas.style.touchAction = touch ? 'none' : 'pan-y';
    controls.addEventListener('change', () => invalidate());
    controls.update();
  }


  // Parking: while the stage is more than WAKE_MARGIN away from the viewport, the drawing buffer (and the bloom
  // targets) shrink to 1 x 1 pixel, so a parked full screen stage holds almost no GPU memory. The context, the
  // programs and the scene stay as they are, so coming back costs one resize and one frame, not a context restore.
  let parked = false;
  function park() {
    if (parked || disposed) return;
    parked = true;
    renderer.setSize(1, 1, false);
    composer?.setPixelRatio(1);
    composer?.setSize(1, 1);
  }
  function unpark() {
    if (!parked || disposed) return;
    parked = false;
    resize();
  }

  function resize() {
    if (parked) return;
    const rect = container.getBoundingClientRect();
    const w = Math.max(1, Math.round(rect.width));
    const h = Math.max(1, Math.round(rect.height));
    size.width = w;
    size.height = h;
    size.dpr = dpr();
    renderer.setPixelRatio(size.dpr);
    renderer.setSize(w, h, false);
    if (camera.isPerspectiveCamera) {
      camera.aspect = w / h;
    } else if (camera.isOrthographicCamera && camera.userData.frustumHeight) {
      const fh = camera.userData.frustumHeight;
      camera.left = (-fh * w) / h / 2;
      camera.right = (fh * w) / h / 2;
      camera.top = fh / 2;
      camera.bottom = -fh / 2;
    }
    camera.updateProjectionMatrix();
    composer?.setPixelRatio(size.dpr);
    composer?.setSize(w, h);
    for (const fn of resizeFns) fn(size, stage);
    invalidate();
  }

  function renderNow() {
    if (composer) composer.render();
    else renderer.render(scene, camera);
    if (!readyMarked) {
      readyMarked = true;
      container.classList.add('is-ready');
    }
  }

  function tick(now) {
    rafId = 0;
    if (disposed) return;
    const dt = Math.min(0.1, (now - last) / 1000);
    last = now;
    elapsed += dt;
    const state = { dt, time: elapsed, stage, reducedMotion: prefersReducedMotion() };
    let wantsMore = false;
    for (const fn of frameFns) {
      if (fn(state) === true) wantsMore = true;
    }
    if (controls?.enableDamping && controls.enabled) {
      if (controls.update(dt)) wantsMore = true;
    }
    if (opts.frameloop === 'always' || needsRender || wantsMore) {
      needsRender = false;
      renderNow();
    }
    schedule(wantsMore);
  }

  function shouldRun() {
    return started && !disposed && !budget.suspended && visible && !document.hidden;
  }

  function schedule(force = false) {
    if (rafId || !shouldRun()) return;
    if (opts.frameloop === 'demand' && !needsRender && !force) return;
    rafId = requestAnimationFrame(tick);
  }

  function invalidate() {
    needsRender = true;
    schedule();
  }

  function start() {
    if (started) return;
    started = true;
    last = performance.now();
    schedule(true);
  }

  function stop() {
    started = false;
    if (rafId) cancelAnimationFrame(rafId);
    rafId = 0;
  }

  const ro = new ResizeObserver(() => resize());
  ro.observe(container);

  let io = null;
  if (opts.pauseOffscreen) {
    io = new IntersectionObserver(
      (entries) => {
        visible = entries[0].isIntersecting;
        if (visible) {
          last = performance.now();
          needsRender = true;
          schedule(true);
        }
      },
      { rootMargin: `${opts.offscreenMargin} 0px ${opts.offscreenMargin} 0px` },
    );
    io.observe(container);
  }

  const onVisibility = () => {
    if (!document.hidden) {
      last = performance.now();
      schedule(true);
    }
  };
  document.addEventListener('visibilitychange', onVisibility);


  // A loss the budget did not ask for (a GPU reset, a driver crash, another tab taking the GPU) shows the poster
  // and remembers whether the loop was running, so a later restore can bring the scene back.
  let lostUnplanned = false;
  let runningBeforeLoss = false;
  const onContextLost = (event) => {
    event.preventDefault();
    if (budget.suspended) return; // released on purpose, the canvas is far offscreen
    lostUnplanned = true;
    runningBeforeLoss = runningBeforeLoss || started;
    stop();
    readyMarked = false;
    container.classList.remove('is-ready');
    container.classList.add('is-fallback');
  };
  canvas.addEventListener('webglcontextlost', onContextLost);

  const onContextRestored = () => {
    if (disposed) return;
    if (budget.suspended) {
      buildEnvironment();
      budget.suspended = false;
      budget.restoring = false;
      for (const fn of restoreFns) fn();
      last = performance.now();
      needsRender = true;
      schedule(true);
      return;
    }
    if (!lostUnplanned) return;
    // Same rebuild as the budget path, then the poster fades out again after the first new frame.
    lostUnplanned = false;
    buildEnvironment();
    for (const fn of restoreFns) fn();
    container.classList.remove('is-fallback');
    needsRender = true;
    if (runningBeforeLoss) start();
    runningBeforeLoss = false;
    schedule(true);
  };
  canvas.addEventListener('webglcontextrestored', onContextRestored);

  // Wake zone: wider than the pause zone, so a released context is back before the canvas scrolls into view.
  const wakeIo = new IntersectionObserver(
    (entries) => {
      budget.near = entries[0].isIntersecting;
      budget.lastNear = performance.now();
      if (budget.near) {
        unpark();
        budget.resume();
      } else {
        park();
      }
      enforceContextBudget();
    },
    { rootMargin: `${WAKE_MARGIN} 0px ${WAKE_MARGIN} 0px` },
  );
  wakeIo.observe(container);
  liveStages.add(budget);

  function dispose() {
    disposed = true;
    stop();
    ro.disconnect();
    io?.disconnect();
    wakeIo.disconnect();
    liveStages.delete(budget);
    document.removeEventListener('visibilitychange', onVisibility);
    canvas.removeEventListener('webglcontextlost', onContextLost);
    canvas.removeEventListener('webglcontextrestored', onContextRestored);
    controls?.dispose();
    disposeObject(scene);
    envTexture?.dispose();
    pmrem?.dispose();
    composer?.dispose?.();
    renderer.dispose();
    canvas.remove();
  }

  const stage = {
    THREE,
    renderer,
    scene,
    camera,
    canvas,
    container,
    composer,
    bloomPass,
    controls,
    size,
    get running() {
      return shouldRun();
    },
    get visible() {
      return visible;
    },
    get time() {
      return elapsed;
    },
    get parked() {
      return parked;
    },
    add: (...objects) => {
      scene.add(...objects);
      invalidate();
      return stage;
    },
    onFrame: (fn) => {
      frameFns.add(fn);
      schedule(true);
      return () => frameFns.delete(fn);
    },
    onResize: (fn) => {
      resizeFns.add(fn);
      return () => resizeFns.delete(fn);
    },
    // fn runs after the stage gets its WebGL context back (see the context budget above).
    // Use it to redraw render targets that were filled once, such as a static contact shadow.
    onRestore: (fn) => {
      restoreFns.add(fn);
      return () => restoreFns.delete(fn);
    },
    setBloom: (params = {}) => {
      if (!bloomPass) return;
      if (params.strength !== undefined) bloomPass.strength = params.strength;
      if (params.radius !== undefined) bloomPass.radius = params.radius;
      if (params.threshold !== undefined) bloomPass.threshold = params.threshold;
      invalidate();
    },
    invalidate,
    renderOnce: () => renderNow(),
    start,
    stop,
    dispose,
    resize,
  };

  resize();
  if (opts.autoStart) start();
  enforceContextBudget();
  return stage;
}

// Key, fill and two rim lights tuned for the RoomEnvironment. Rims use the team colors.
// Returns a group you can move, plus each light by name.
export function addStudioLights(scene, options = {}) {
  const o = {
    intensity: 1,
    shadow: true,
    shadowMapSize: 2048,
    shadowRadius: 6,
    shadowExtent: 1.2,
    rims: true,
    rimIntensity: 1,
    scale: 1,
    ...options,
  };
  // scale: subject size in scene units. Use 14 for a robot.js scene in cm. It scales the rig and the
  // key light's shadow camera range together, so shadows are not clipped. shadowExtent stays in scene units.
  const group = new THREE.Group();
  group.name = 'studio-lights';
  group.scale.setScalar(o.scale);

  const key = new THREE.DirectionalLight(0xfff4ea, 1.5 * o.intensity);
  key.position.set(2.2, 4.0, 2.6);
  key.name = 'key';
  if (o.shadow) {
    key.castShadow = true;
    key.shadow.mapSize.set(o.shadowMapSize, o.shadowMapSize);
    key.shadow.radius = o.shadowRadius;
    key.shadow.bias = -0.0004;
    key.shadow.normalBias = 0.02;
    const e = o.shadowExtent;
    Object.assign(key.shadow.camera, { left: -e, right: e, top: e, bottom: -e, near: 0.1 * o.scale, far: 20 * o.scale });
  }
  group.add(key, key.target);

  const fill = new THREE.DirectionalLight(0xdfe8ff, 0.25 * o.intensity);
  fill.position.set(-3, 1.6, 2);
  fill.name = 'fill';
  group.add(fill);

  const lights = { group, key, fill, rimPink: null, rimBlue: null };
  if (o.rims) {
    // Spot rims behind the subject. They leave soft colored pools on the floor instead of tinting all of it.
    const makeRim = (color, x, z, intensity, name) => {
      const spot = new THREE.SpotLight(color, intensity * o.rimIntensity, 0, 0.34, 1, 0);
      spot.position.set(x, 1.6, z);
      spot.target.position.copy(o.target ?? new THREE.Vector3(0, 0, 0));
      spot.name = name;
      group.add(spot, spot.target);
      return spot;
    };
    lights.rimPink = makeRim(COLORS.pink, -2.2, -2.4, 2.4, 'rim-pink');
    lights.rimBlue = makeRim(COLORS.blue, 2.4, -2.2, 2.6, 'rim-blue');
  }
  scene.add(group);
  return lights;
}

// Soft contact shadows, adapted from the three.js webgl_shadow_contact example.
// Renders the scene depth from below into a small texture, blurs it, and shows it on a ground plane.
// Call update() each frame for moving objects, or once for a static model. width and depth are in scene units.
export function createContactShadows(stage, options = {}) {
  const o = { width: 2, depth: 2, resolution: 512, blur: 2.4, darkness: 1.4, opacity: 0.7, height: 0.5, y: 0, ...options };
  const { renderer, scene } = stage;
  const group = new THREE.Group();
  group.name = 'contact-shadows';
  group.position.y = o.y;

  const rt = new THREE.WebGLRenderTarget(o.resolution, o.resolution);
  rt.texture.generateMipmaps = false;
  const rtBlur = new THREE.WebGLRenderTarget(o.resolution, o.resolution);
  rtBlur.texture.generateMipmaps = false;

  const planeGeo = new THREE.PlaneGeometry(o.width, o.depth).rotateX(Math.PI / 2);
  const plane = new THREE.Mesh(
    planeGeo,
    new THREE.MeshBasicMaterial({ map: rt.texture, opacity: o.opacity, transparent: true, depthWrite: false, toneMapped: false }),
  );
  plane.renderOrder = 1;
  plane.scale.y = -1;
  group.add(plane);

  const blurPlane = new THREE.Mesh(planeGeo);
  blurPlane.visible = false;
  group.add(blurPlane);

  const cam = new THREE.OrthographicCamera(-o.width / 2, o.width / 2, o.depth / 2, -o.depth / 2, 0, o.height);
  cam.rotation.x = Math.PI / 2;
  group.add(cam);

  const depthMaterial = new THREE.MeshDepthMaterial();
  depthMaterial.userData.darkness = { value: o.darkness };
  depthMaterial.onBeforeCompile = (shader) => {
    shader.uniforms.darkness = depthMaterial.userData.darkness;
    shader.fragmentShader = `uniform float darkness;\n${shader.fragmentShader.replace(
      'gl_FragColor = vec4( vec3( 1.0 - fragCoordZ ), opacity );',
      'gl_FragColor = vec4( vec3( 0.0 ), ( 1.0 - fragCoordZ ) * darkness );',
    )}`;
  };
  depthMaterial.depthTest = false;
  depthMaterial.depthWrite = false;

  const blurShader = (axis) =>
    new THREE.ShaderMaterial({
      uniforms: { tDiffuse: { value: null }, amount: { value: 1 / 256 } },
      vertexShader: 'varying vec2 vUv;\nvoid main() { vUv = uv; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }',
      fragmentShader: `uniform sampler2D tDiffuse;
uniform float amount;
varying vec2 vUv;
void main() {
  vec2 d = vec2(${axis === 'x' ? 'amount, 0.0' : '0.0, amount'});
  vec4 s = vec4(0.0);
  s += texture2D(tDiffuse, vUv - 4.0 * d) * 0.051;
  s += texture2D(tDiffuse, vUv - 3.0 * d) * 0.0918;
  s += texture2D(tDiffuse, vUv - 2.0 * d) * 0.12245;
  s += texture2D(tDiffuse, vUv - 1.0 * d) * 0.1531;
  s += texture2D(tDiffuse, vUv) * 0.1633;
  s += texture2D(tDiffuse, vUv + 1.0 * d) * 0.1531;
  s += texture2D(tDiffuse, vUv + 2.0 * d) * 0.12245;
  s += texture2D(tDiffuse, vUv + 3.0 * d) * 0.0918;
  s += texture2D(tDiffuse, vUv + 4.0 * d) * 0.051;
  gl_FragColor = s;
}`,
      depthTest: false,
    });
  const blurX = blurShader('x');
  const blurY = blurShader('y');

  function blur(amount) {
    blurPlane.visible = true;
    blurPlane.material = blurX;
    blurX.uniforms.tDiffuse.value = rt.texture;
    blurX.uniforms.amount.value = amount / 256;
    renderer.setRenderTarget(rtBlur);
    renderer.render(blurPlane, cam);
    blurPlane.material = blurY;
    blurY.uniforms.tDiffuse.value = rtBlur.texture;
    blurY.uniforms.amount.value = amount / 256;
    renderer.setRenderTarget(rt);
    renderer.render(blurPlane, cam);
    blurPlane.visible = false;
  }

  const clearColor = new THREE.Color();
  function update() {
    const prevBg = scene.background;
    const prevTarget = renderer.getRenderTarget();
    const prevAlpha = renderer.getClearAlpha();
    renderer.getClearColor(clearColor);
    const prevShadowAuto = renderer.shadowMap.autoUpdate;
    scene.background = null;
    plane.visible = false;
    renderer.shadowMap.autoUpdate = false;
    scene.overrideMaterial = depthMaterial;
    renderer.setClearColor(0x000000, 0);
    renderer.setRenderTarget(rt);
    renderer.clear();
    renderer.render(scene, cam);
    scene.overrideMaterial = null;
    blur(o.blur);
    blur(o.blur * 0.4);
    renderer.setRenderTarget(prevTarget);
    renderer.setClearColor(clearColor, prevAlpha);
    renderer.shadowMap.autoUpdate = prevShadowAuto;
    plane.visible = true;
    scene.background = prevBg;
  }

  const offRestore = stage.onRestore?.(() => update());

  function dispose() {
    offRestore?.();
    rt.dispose();
    rtBlur.dispose();
    planeGeo.dispose();
    plane.material.dispose();
    depthMaterial.dispose();
    blurX.dispose();
    blurY.dispose();
    group.removeFromParent();
  }

  return {
    group,
    plane,
    update,
    dispose,
    setOpacity: (v) => {
      plane.material.opacity = v;
    },
    setDarkness: (v) => {
      depthMaterial.userData.darkness.value = v;
    },
  };
}

// Cheap soft elliptical shadow, a radial gradient on a plane. Good for small props and phones.
export function createBlobShadow({ width = 1, depth = 1, opacity = 0.55, softness = 0.5, color = '#000000' } = {}) {
  const c = document.createElement('canvas');
  c.width = c.height = 128;
  const g = c.getContext('2d');
  const grad = g.createRadialGradient(64, 64, 0, 64, 64, 64);
  grad.addColorStop(0, color);
  grad.addColorStop(Math.max(0.05, 1 - softness), color);
  grad.addColorStop(1, 'rgba(0,0,0,0)');
  g.fillStyle = grad;
  g.fillRect(0, 0, 128, 128);
  const tex = new THREE.CanvasTexture(c);
  const mesh = new THREE.Mesh(
    new THREE.PlaneGeometry(width, depth).rotateX(-Math.PI / 2),
    new THREE.MeshBasicMaterial({ map: tex, transparent: true, opacity, depthWrite: false, toneMapped: false }),
  );
  mesh.renderOrder = 1;
  mesh.name = 'blob-shadow';
  return mesh;
}

// Smoothed pointer position in the range -1..1 for gentle parallax. Read .x and .y each frame after calling update(dt).
export function createPointer(target = window, { lambda = 4 } = {}) {
  const state = { x: 0, y: 0, tx: 0, ty: 0, active: false };
  const onMove = (e) => {
    const p = e.touches ? e.touches[0] : e;
    if (!p) return;
    state.tx = (p.clientX / window.innerWidth) * 2 - 1;
    state.ty = (p.clientY / window.innerHeight) * 2 - 1;
    state.active = true;
  };
  const onLeave = () => {
    state.tx = 0;
    state.ty = 0;
    state.active = false;
  };
  target.addEventListener('pointermove', onMove, { passive: true });
  target.addEventListener('pointerleave', onLeave, { passive: true });
  return {
    get x() {
      return state.x;
    },
    get y() {
      return state.y;
    },
    update(dt) {
      const k = 1 - Math.exp(-lambda * dt);
      state.x += (state.tx - state.x) * k;
      state.y += (state.ty - state.y) * k;
      return Math.abs(state.tx - state.x) + Math.abs(state.ty - state.y) > 0.0005;
    },
    dispose() {
      target.removeEventListener('pointermove', onMove);
      target.removeEventListener('pointerleave', onLeave);
    },
  };
}

// Loads a texture. Color textures should keep srgb true, data textures (normal, roughness) should pass false.
export function loadTexture(url, { srgb = true, anisotropy = 8, repeat = null } = {}) {
  return new Promise((resolve, reject) => {
    new THREE.TextureLoader().load(
      url,
      (tex) => {
        if (srgb) tex.colorSpace = THREE.SRGBColorSpace;
        tex.anisotropy = anisotropy;
        if (repeat) {
          tex.wrapS = tex.wrapT = THREE.RepeatWrapping;
          tex.repeat.set(...repeat);
        }
        resolve(tex);
      },
      undefined,
      reject,
    );
  });
}

// Moves a perspective camera so the object fits the view. offset above 1 adds margin.
export function fitCameraToObject(camera, object, { offset = 1.25, direction = null } = {}) {
  const box = new THREE.Box3().setFromObject(object);
  const center = box.getCenter(new THREE.Vector3());
  const sphere = box.getBoundingSphere(new THREE.Sphere());
  const fov = THREE.MathUtils.degToRad(camera.fov);
  const fitFov = camera.aspect < 1 ? 2 * Math.atan(Math.tan(fov / 2) * camera.aspect) : fov;
  const distance = (sphere.radius * offset) / Math.sin(fitFov / 2);
  const dir = (direction ? direction.clone() : camera.position.clone().sub(center)).normalize();
  camera.position.copy(center).addScaledVector(dir, distance);
  camera.near = Math.max(0.01, distance / 100);
  camera.far = distance * 100;
  camera.updateProjectionMatrix();
  camera.lookAt(center);
  camera.userData.target = center;
  return { center, distance, radius: sphere.radius };
}

// Disposes geometries, materials and textures under an object.
export function disposeObject(root) {
  root.traverse((obj) => {
    obj.geometry?.dispose();
    const mats = Array.isArray(obj.material) ? obj.material : obj.material ? [obj.material] : [];
    for (const m of mats) {
      for (const key of Object.keys(m)) {
        const v = m[key];
        if (v && v.isTexture) v.dispose();
      }
      m.dispose();
    }
  });
}
