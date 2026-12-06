// Page boot: nav state and section progress, reveal on scroll, config driven links and video,
// and a lazy loader that imports js/sections/<id>.js when its section comes within about 1.5 viewports.
// A section module exports mount(sectionEl, ctx). It may return a cleanup function. Errors stay inside the section.

import config from './site.config.js';
import { onScroll, prefersReducedMotion } from './lib/scroll.js';

const root = document.documentElement;
root.classList.add('js');

const mounted = new Map();
const failed = new Map();
// Debug handle for reviewers and tests: window.deskdozer.mounted lists sections whose module ran.
window.deskdozer = { config, mounted, failed };

function supportsWebGL() {
  try {
    const c = document.createElement('canvas');
    const gl = c.getContext('webgl2') || c.getContext('webgl');
    gl?.getExtension('WEBGL_lose_context')?.loseContext();
    return !!gl;
  } catch {
    return false;
  }
}
const webgl = supportsWebGL();
window.deskdozer.webgl = webgl;
if (!webgl) root.classList.add('no-webgl');

// == config driven content ==
function applyConfig() {
  for (const a of document.querySelectorAll('[data-repo-link]')) {
    const path = a.getAttribute('data-repo-link');
    a.href = path ? `${config.repoUrl.replace(/\/$/, '')}/${path.replace(/^\//, '')}` : config.repoUrl;
  }
  for (const el of document.querySelectorAll('[data-year]')) el.textContent = String(new Date().getFullYear());
}

// Fills every [data-demo-video] block and unhides it, only when config.demoVideo is set.
function applyDemoVideo() {
  const blocks = document.querySelectorAll('[data-demo-video]');
  const src = config.demoVideo;
  if (!src || !blocks.length) return;
  const isYouTube = /^[\w-]{11}$/.test(src);
  for (const block of blocks) {
    const frame = block.querySelector('.demo-video__frame') || block;
    frame.textContent = '';
    if (isYouTube) {
      // Click to load, so the page makes no third party request until the visitor asks for the video.
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = 'demo-video__play';
      btn.setAttribute('aria-label', 'Play the DeskDozer demo video from YouTube');
      if (config.demoPoster) {
        const img = document.createElement('img');
        img.src = config.demoPoster;
        img.alt = '';
        img.className = 'scene__poster';
        frame.appendChild(img);
      }
      btn.innerHTML = '<span><svg width="28" height="28" viewBox="0 0 24 24" aria-hidden="true"><path d="M8 5v14l11-7z" fill="currentColor"/></svg></span>';
      btn.addEventListener('click', () => {
        const iframe = document.createElement('iframe');
        iframe.src = `https://www.youtube-nocookie.com/embed/${src}?autoplay=1&rel=0`;
        iframe.title = 'DeskDozer demo video';
        iframe.allow = 'autoplay; encrypted-media; picture-in-picture; fullscreen';
        iframe.allowFullscreen = true;
        frame.textContent = '';
        frame.appendChild(iframe);
        iframe.focus();
      });
      frame.appendChild(btn);
    } else {
      const video = document.createElement('video');
      video.src = src;
      video.controls = true;
      video.playsInline = true;
      video.preload = 'metadata';
      if (config.demoPoster) video.poster = config.demoPoster;
      video.setAttribute('aria-label', 'DeskDozer demo video');
      frame.appendChild(video);
    }
    block.hidden = false;
  }
}

// == nav ==
function initNav() {
  const nav = document.querySelector('.nav');
  if (!nav) return;
  const toggle = nav.querySelector('.nav__toggle');
  const sheet = nav.querySelector('.nav__sheet');
  const links = [...nav.querySelectorAll('a[href^="#"]')];
  const ids = [...new Set(links.map((a) => a.getAttribute('href').slice(1)).filter(Boolean))];
  const sections = ids.map((id) => document.getElementById(id)).filter(Boolean);

  // While the sheet is open it covers the page, so everything behind it leaves the tab order.
  const behind = [document.getElementById('main'), document.querySelector('.site-footer'), document.querySelector('.skip-link')].filter(Boolean);
  const setOpen = (open) => {
    nav.classList.toggle('is-open', open);
    toggle?.setAttribute('aria-expanded', String(open));
    toggle?.setAttribute('aria-label', open ? 'Close menu' : 'Open menu');
    if (sheet) sheet.inert = !open;
    for (const el of behind) el.inert = open;
    document.body.style.overflow = open ? 'hidden' : '';
  };
  if (sheet) sheet.inert = true;
  toggle?.addEventListener('click', () => setOpen(!nav.classList.contains('is-open')));
  sheet?.addEventListener('click', (e) => {
    if (e.target.closest('a')) setOpen(false);
  });
  document.addEventListener('keydown', (e) => {
    if (!nav.classList.contains('is-open')) return;
    if (e.key === 'Escape') {
      setOpen(false);
      toggle?.focus();
      return;
    }
    // Keep Tab inside the open menu: from the last link back to the top of the nav bar, and the reverse.
    if (e.key === 'Tab') {
      const stops = [...nav.querySelectorAll('a[href], button')].filter((el) => el.offsetParent !== null && !el.closest('[inert]'));
      if (!stops.length) return;
      const first = stops[0];
      const last = stops[stops.length - 1];
      if (!e.shiftKey && document.activeElement === last) {
        e.preventDefault();
        first.focus();
      } else if (e.shiftKey && document.activeElement === first) {
        e.preventDefault();
        last.focus();
      }
    }
  });
  window.matchMedia('(min-width: 1100px)').addEventListener('change', (e) => e.matches && setOpen(false));

  let activeId = null;
  onScroll(() => {
    const y = window.scrollY;
    nav.classList.toggle('is-scrolled', y > 8);
    const max = Math.max(1, document.documentElement.scrollHeight - window.innerHeight);
    nav.style.setProperty('--page-p', (y / max).toFixed(4));

    // Active section: the last one whose top has passed 40 percent of the viewport.
    const line = window.innerHeight * 0.4;
    let current = null;
    for (const s of sections) {
      if (s.getBoundingClientRect().top <= line) current = s;
    }
    const id = current?.id ?? null;
    if (id !== activeId) {
      activeId = id;
      for (const a of links) {
        const on = a.getAttribute('href') === `#${id}`;
        a.classList.toggle('is-active', on);
        if (on) a.setAttribute('aria-current', 'location');
        else a.removeAttribute('aria-current');
      }
    }
    if (current) {
      // Link progress runs from the section top crossing the 40 percent line to its bottom crossing it.
      const r = current.getBoundingClientRect();
      const p = Math.min(1, Math.max(0, (line - r.top) / Math.max(1, r.height))).toFixed(4);
      for (const a of links) if (a.classList.contains('is-active')) a.style.setProperty('--p', p);
    }
  });
}

// == mobile folds ==
// <details class="fold" data-fold="mobile"> stays open from 700px up and starts closed below it.
function initFolds() {
  const folds = document.querySelectorAll('details[data-fold="mobile"]');
  if (!folds.length) return;
  const wide = window.matchMedia('(min-width: 700px)');
  const apply = () => {
    for (const d of folds) d.open = wide.matches;
  };
  apply();
  wide.addEventListener('change', apply);
}

// == reveal on scroll ==
function initReveal() {
  for (const parent of document.querySelectorAll('[data-reveal-stagger]')) {
    const kids = parent.querySelectorAll(':scope [data-reveal]');
    kids.forEach((el, i) => el.style.setProperty('--i', String(i)));
    const step = parent.getAttribute('data-reveal-stagger');
    if (step) parent.style.setProperty('--stagger', /ms$|s$/.test(step) ? step : `${step}ms`);
  }
  for (const el of document.querySelectorAll('.reveal-lines')) {
    el.querySelectorAll('.line > span').forEach((span, i) => span.style.setProperty('--line', String(i)));
  }

  const targets = document.querySelectorAll('[data-reveal], .reveal-lines');
  if (prefersReducedMotion() || !('IntersectionObserver' in window)) {
    targets.forEach((el) => el.classList.add('is-in'));
    return;
  }
  const io = new IntersectionObserver(
    (entries) => {
      for (const entry of entries) {
        if (entry.isIntersecting) {
          entry.target.classList.add('is-in');
          io.unobserve(entry.target);
        }
      }
    },
    { rootMargin: '0px 0px -8% 0px', threshold: 0.12 },
  );
  targets.forEach((el) => io.observe(el));
  // Sections that inject content after mount can call window.deskdozer.reveal(el) to observe new nodes.
  window.deskdozer.reveal = (scope = document) => {
    scope.querySelectorAll('[data-reveal]:not(.is-in), .reveal-lines:not(.is-in)').forEach((el) => io.observe(el));
  };
}

// == lazy section modules ==
// One promise per section, so callers can wait for a mount that is already under way.
const mounting = new Map();
function mountSection(section) {
  if (!mounting.has(section.id)) mounting.set(section.id, runMount(section));
  return mounting.get(section.id);
}

async function runMount(section) {
  const id = section.id;
  if (mounted.has(id) || failed.has(id)) return;
  const modulePath = section.getAttribute('data-module');
  if (!modulePath) return;
  mounted.set(id, 'loading');
  section.classList.add('is-mounting');
  try {
    const mod = await import(new URL(modulePath, document.baseURI).href);
    if (typeof mod.mount !== 'function') throw new Error(`${modulePath} has no exported mount function`);
    const ctx = {
      id,
      config,
      webgl,
      reducedMotion: prefersReducedMotion(),
      base: new URL('.', document.baseURI).href,
    };
    const cleanup = await mod.mount(section, ctx);
    mounted.set(id, cleanup ?? true);
    section.classList.add('is-mounted');
    window.deskdozer.reveal?.(section);
  } catch (err) {
    mounted.delete(id);
    failed.set(id, err);
    section.classList.add('is-mount-failed');
    console.error(`[main] section "${id}" failed to mount`, err);
  } finally {
    section.classList.remove('is-mounting');
  }
}

function initSections() {
  const sections = [...document.querySelectorAll('main section[id][data-module]')];
  if (!('IntersectionObserver' in window)) {
    sections.forEach(mountSection);
    return;
  }
  const io = new IntersectionObserver(
    (entries) => {
      for (const entry of entries) {
        if (entry.isIntersecting) {
          io.unobserve(entry.target);
          mountSection(entry.target);
        }
      }
    },
    { rootMargin: '150% 0px 150% 0px' },
  );
  sections.forEach((s) => io.observe(s));
}

// == in page links ==
// Sections above a link target can grow when their module mounts (the hardware section adds a tall
// scroll pinned stage, for example). A plain hash jump would then land in the wrong place. So a jump
// mounts every section up to the target first, keeps steering toward the target while they settle,
// and does a last exact correction once the page stops changing height.
let pendingJump = null;

function sectionsUpTo(target) {
  const all = [...document.querySelectorAll('main section[id][data-module]')];
  const own = target.closest('main section[id]');
  const out = [];
  for (const s of all) {
    out.push(s);
    if (s === own) break;
  }
  return own ? out : [];
}

function jumpTo(target, { smooth = true } = {}) {
  const jump = { target, smooth: smooth && !prefersReducedMotion() };
  pendingJump = jump;
  const steer = (instant = false) => {
    if (pendingJump !== jump) return;
    target.scrollIntoView({ block: 'start', behavior: instant || !jump.smooth ? 'instant' : 'smooth' });
  };
  steer();
  const mounts = sectionsUpTo(target).map((s) => mountSection(s).then(() => steer()));
  // Final correction: wait until all mounts are done and the page height holds still for a moment.
  Promise.allSettled(mounts).then(() => {
    let lastHeight = -1;
    let stable = 0;
    let tries = 0;
    const check = () => {
      if (pendingJump !== jump) return;
      const h = document.documentElement.scrollHeight;
      stable = h === lastHeight ? stable + 1 : 0;
      lastHeight = h;
      if (stable >= 3 || ++tries > 40) {
        const off = target.getBoundingClientRect().top - (parseFloat(getComputedStyle(root).scrollPaddingTop) || 0);
        if (Math.abs(off) > 4) steer(true);
        pendingJump = null;
        return;
      }
      setTimeout(check, jump.smooth ? 250 : 80);
    };
    setTimeout(check, jump.smooth ? 700 : 50);
  });
  // A wheel, touch or key scroll by the visitor cancels the steering.
  const cancel = () => {
    if (pendingJump === jump) pendingJump = null;
  };
  for (const type of ['wheel', 'touchstart', 'keydown']) window.addEventListener(type, cancel, { once: true, passive: true });
}

function initHashLinks() {
  document.addEventListener('click', (e) => {
    if (e.defaultPrevented || e.button !== 0 || e.metaKey || e.ctrlKey || e.shiftKey || e.altKey) return;
    const a = e.target.closest('a[href^="#"]');
    if (!a) return;
    const id = decodeURIComponent(a.getAttribute('href').slice(1));
    // data-jump-target narrows the jump to one element inside the linked section, such as a single photo.
    // The href stays a plain section link, so it still works without JavaScript.
    let narrowed = null;
    try {
      narrowed = a.dataset.jumpTarget ? document.querySelector(a.dataset.jumpTarget) : null;
    } catch {
      narrowed = null;
    }
    const target = narrowed || (id ? document.getElementById(id) : null);
    if (!target) return;
    e.preventDefault();
    history.pushState(null, '', `#${id}`);
    jumpTo(target);
    // Move keyboard focus along with the view, so the next Tab continues from the target.
    if (!target.hasAttribute('tabindex')) target.setAttribute('tabindex', '-1');
    target.focus({ preventScroll: true });
  });
  window.addEventListener('popstate', () => {
    const target = location.hash ? document.getElementById(decodeURIComponent(location.hash.slice(1))) : null;
    if (target) jumpTo(target, { smooth: false });
  });
  // Opening the page on a deep link.
  if (location.hash) {
    const target = document.getElementById(decodeURIComponent(location.hash.slice(1)));
    if (target) jumpTo(target, { smooth: false });
  }
}

applyConfig();
applyDemoVideo();
initNav();
initFolds();
initReveal();
initSections();
initHashLinks();
