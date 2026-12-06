// Scroll helpers shared by all sections.
// One passive scroll and resize listener drives every subscriber through a single requestAnimationFrame.

export const clamp = (v, min = 0, max = 1) => Math.min(max, Math.max(min, v));
export const lerp = (a, b, t) => a + (b - a) * t;
export const invLerp = (a, b, v) => (b === a ? 0 : (v - a) / (b - a));
export const mapRange = (v, inMin, inMax, outMin, outMax, clamped = true) => {
  const t = invLerp(inMin, inMax, v);
  return lerp(outMin, outMax, clamped ? clamp(t) : t);
};
export const smoothstep = (e0, e1, x) => {
  const t = clamp((x - e0) / (e1 - e0));
  return t * t * (3 - 2 * t);
};

// Easing curves, all map 0..1 to 0..1.
export const easeOutCubic = (t) => 1 - Math.pow(1 - t, 3);
export const easeInOutCubic = (t) => (t < 0.5 ? 4 * t * t * t : 1 - Math.pow(-2 * t + 2, 3) / 2);
export const easeOutExpo = (t) => (t >= 1 ? 1 : 1 - Math.pow(2, -10 * t));
export const easeInOutSine = (t) => -(Math.cos(Math.PI * t) - 1) / 2;

// Frame rate independent smoothing. Moves current toward target, lambda around 4 is soft and 12 is snappy. dt is in seconds.
export const damp = (current, target, lambda, dt) => lerp(current, target, 1 - Math.exp(-lambda * dt));

// Same as damp for angles in radians, takes the short way around.
export const dampAngle = (current, target, lambda, dt) => {
  const delta = Math.atan2(Math.sin(target - current), Math.cos(target - current));
  return current + delta * (1 - Math.exp(-lambda * dt));
};

export const prefersReducedMotion = () => window.matchMedia('(prefers-reduced-motion: reduce)').matches;

// Progress of an element through the viewport, from 0 to 1.
// mode 'through': 0 when the element top reaches the viewport bottom, 1 when its bottom leaves the viewport top.
// mode 'pin': 0 when the element top reaches the viewport top, 1 when its bottom reaches the viewport bottom.
//   Use it for a tall section with a position sticky child (scrollytelling).
// mode 'enter': 0 when the element top reaches the viewport bottom, 1 when its top reaches the viewport top.
// mode 'center': 0 when the element center is at the viewport bottom, 1 when it is at the viewport top.
export function sectionProgress(el, mode = 'through') {
  const r = el.getBoundingClientRect();
  const vh = window.innerHeight || document.documentElement.clientHeight;
  let p;
  if (mode === 'pin') p = -r.top / Math.max(1, r.height - vh);
  else if (mode === 'enter') p = (vh - r.top) / vh;
  else if (mode === 'center') p = (vh - (r.top + r.height / 2)) / vh;
  else p = (vh - r.top) / (vh + r.height);
  return clamp(p);
}

const subscribers = new Set();
let ticking = false;
let listening = false;

function flush() {
  ticking = false;
  for (const fn of subscribers) {
    try {
      fn();
    } catch (err) {
      console.error('[scroll] subscriber failed', err);
    }
  }
}

function request() {
  if (!ticking) {
    ticking = true;
    requestAnimationFrame(flush);
  }
}

// Call fn on every scroll or resize, at most once per frame. Returns an unsubscribe function.
export function onScroll(fn, { immediate = true } = {}) {
  subscribers.add(fn);
  if (!listening) {
    listening = true;
    window.addEventListener('scroll', request, { passive: true });
    window.addEventListener('resize', request, { passive: true });
  }
  if (immediate) request();
  return () => subscribers.delete(fn);
}

// Calls cb(progress, el) whenever the element's progress changes. Only works while the element is near the viewport.
// Returns a stop function.
export function trackProgress(el, cb, { mode = 'through', margin = '25%' } = {}) {
  let last = -1;
  let near = false;
  const io = new IntersectionObserver(
    (entries) => {
      near = entries[0].isIntersecting;
      if (near) update();
    },
    { rootMargin: `${margin} 0px ${margin} 0px` },
  );
  io.observe(el);
  const update = () => {
    if (!near) return;
    const p = sectionProgress(el, mode);
    if (Math.abs(p - last) > 0.0005) {
      last = p;
      cb(p, el);
    }
  };
  const off = onScroll(update);
  return () => {
    off();
    io.disconnect();
  };
}
