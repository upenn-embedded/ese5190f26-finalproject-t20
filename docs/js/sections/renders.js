// Renders: builds the curated gallery from assets/media/manifest.json, plays render loops only while
// they are on screen, and runs a keyboard friendly lightbox for the gallery and the lab figures.
// Without a manifest the gallery stays hidden and the lab group still works.

import { prefersReducedMotion } from '../lib/scroll.js';

const MANIFEST = 'assets/media/manifest.json';

// The gallery shows a short, curated set. The turntable and the push loop lead, then the open build, the low front
// view and the LCD detail. The hero, the exploded view and the top view already play elsewhere on the page
// (the hero scene and the two loops), so they stay out of the grid. Every tile keeps the 16 by 10 frame of its
// source and the caption sits below it, so nothing is cropped or covered.
const ORDER = ['loop-turn', 'loop-push', 'render-rear', 'render-low', 'render-lcd'];
// With fewer than this many of the listed files present, the gallery falls back to everything in the manifest.
const MIN_LISTED = 3;

// Sets the layout classes. Desktop: two wide tiles, then rows of three. Tablet: one full width tile, then pairs.
// Phones scroll one row sideways and ignore them (see renders.css).
function layout(grid) {
  const items = [...grid.children];
  items.forEach((li, i) => li.classList.toggle('is-wide', i < 2));
}

// The CSS width of a tile at each breakpoint, for the browser to pick a still from srcset.
function sizesFor(index) {
  const desktop = index < 2 ? 'min(46vw, 664px)' : 'min(31vw, 440px)';
  const tablet = index === 0 ? '92vw' : '46vw';
  return `(min-width: 900px) ${desktop}, (min-width: 600px) ${tablet}, 86vw`;
}

const keyOf = (src) => (src || '').split('/').pop().replace(/\.[a-z0-9]+(\?.*)?$/i, '');

function curate(videos, stills) {
  const all = [...videos, ...stills];
  const rank = (item) => ORDER.indexOf(keyOf(item.src));
  const listed = all.filter((item) => rank(item) >= 0).sort((a, b) => rank(a) - rank(b));
  return listed.length >= MIN_LISTED ? listed : interleave(videos, stills);
}

const ICON_PLAY = '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="M8 5v14l11-7z" fill="currentColor"/></svg>';
const ICON_ZOOM = '<svg viewBox="0 0 16 16"><path d="M7 3H3v4M9 13h4V9M3 3l4 4M13 13 9 9" fill="none" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round"/></svg>';

const TAGS = {
  render: { text: 'Render', cls: 'tag--render' },
  video: { text: 'Render', cls: 'tag--render' },
  sim: { text: 'Simulation', cls: 'tag--sim' },
  real: { text: 'Photo', cls: 'tag--real' },
  future: { text: 'Proposal figure', cls: 'tag--future' },
};

function el(tag, attrs = {}, html = '') {
  const node = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (v === null || v === undefined || v === false) continue;
    if (k === 'class') node.className = v;
    else if (k === 'text') node.textContent = v;
    else node.setAttribute(k, v === true ? '' : String(v));
  }
  if (html) node.innerHTML = html;
  return node;
}

// Paths in the manifest may be relative to docs/ (assets/...) or to the manifest file itself.
function resolver(base) {
  const manifestUrl = new URL(MANIFEST, base);
  return (src) => {
    if (!src || typeof src !== 'string') return null;
    if (/^(https?:)?\/\//.test(src)) return null; // never load anything from another site
    if (src.startsWith('/')) return new URL(src.replace(/^\//, ''), base).href;
    if (src.startsWith('assets/')) return new URL(src, base).href;
    return new URL(src, manifestUrl).href;
  };
}

// Builds a srcset from the manifest entry when it lists smaller variants. Accepted forms: srcset as a string, or
// as a list of { src, w } or { src, width }, variants as such a list, or a single src1200 or small path (1200 px).
// The main file counts as width (default 2400). Without variants the tile uses the main file alone.
function srcsetFor(entry, resolve) {
  if (typeof entry.srcset === 'string') return entry.srcset;
  const list = [];
  const add = (src, w) => {
    const url = resolve(src);
    if (url && w > 0 && !list.some((x) => x.w === w)) list.push({ url, w });
  };
  for (const v of [].concat(Array.isArray(entry.srcset) ? entry.srcset : [], Array.isArray(entry.variants) ? entry.variants : [])) {
    if (v && typeof v === 'object') add(v.src, Number(v.w || v.width));
  }
  if (typeof entry.src1200 === 'string') add(entry.src1200, 1200);
  if (typeof entry.small === 'string') add(entry.small, 1200);
  if (!list.length) return null;
  add(entry.src, Number(entry.width) || 2400);
  return list.sort((a, b) => a.w - b.w).map((x) => `${x.url} ${x.w}w`).join(', ');
}

async function loadManifest(base) {
  try {
    const res = await fetch(new URL(MANIFEST, base), { cache: 'no-cache' });
    if (!res.ok) return null;
    const data = await res.json();
    const resolve = resolver(base);
    const stills = (Array.isArray(data.stills) ? data.stills : [])
      .map((s) => ({ kind: 'image', src: resolve(s.src), srcset: srcsetFor(s, resolve), alt: s.alt || s.caption || '', caption: s.caption || '', tag: s.kind === 'sim' ? 'sim' : 'render' }))
      .filter((s) => s.src);
    const videos = (Array.isArray(data.videos) ? data.videos : [])
      .map((v) => ({ kind: 'video', src: resolve(v.src), full: resolve(v.full), poster: resolve(v.poster), alt: v.alt || v.caption || '', caption: v.caption || '', tag: v.kind === 'sim' ? 'sim' : 'video' }))
      .filter((v) => v.src);
    return { stills, videos };
  } catch {
    return null;
  }
}

// Videos lead, then stills, with one video every few tiles so the grid keeps moving.
function interleave(videos, stills) {
  const out = [];
  const v = [...videos];
  const s = [...stills];
  let i = 0;
  while (v.length || s.length) {
    const wantVideo = i % 4 === 0 || i % 8 === 3;
    if (wantVideo && v.length) out.push(v.shift());
    else if (s.length) out.push(s.shift());
    else out.push(v.shift());
    i++;
  }
  return out;
}

// Tiles play a 960 x 600 loop. A tile wider than HD_PX in device pixels, and the lightbox on a big
// screen, get the full 1600 x 1000 file instead. Touch screens keep the light file in tiles, so a tablet
// with a full width first tile does not pull the large one while scrolling past.
const HD_PX = 1400;
const dpr = () => Math.min(window.devicePixelRatio || 1, 2);
const coarse = () => window.matchMedia('(pointer: coarse)').matches;

function tileVideoSrc(video) {
  const tile = video.closest('.rd-tile');
  const hd = tile && tile.dataset.fullHd;
  return hd && !coarse() && tile.clientWidth * dpr() > HD_PX ? hd : video.dataset.src;
}

function lightboxVideoSrc(btn) {
  const full = btn.dataset.fullHd;
  const px = Math.min(window.innerWidth, window.innerHeight * 1.6) * dpr();
  return full && px > HD_PX ? full : btn.dataset.full;
}

function buildTile(item, index, reduced) {
  const li = el('li', { class: 'rd-grid__item', 'data-reveal': 'scale', style: `--reveal-delay: ${(index % 5) * 70}ms` });
  const fig = el('figure', { class: 'rd-fig' });
  const tag = TAGS[item.tag] || TAGS.render;
  const btn = el('button', {
    class: 'rd-tile',
    type: 'button',
    'data-lightbox': 'gallery',
    'data-kind': item.kind,
    'data-full': item.src,
    'data-full-hd': item.full || null,
    'data-poster': item.poster || null,
    'data-tag': tag.text,
    'data-tag-kind': item.tag,
    'data-caption': item.caption,
    'aria-label': `Open ${item.kind === 'video' ? 'video' : 'image'}: ${item.caption || item.alt || 'render'}`,
  });
  if (item.kind === 'video') {
    const video = el('video', { muted: true, loop: true, playsinline: true, preload: 'none', poster: item.poster || null, 'aria-hidden': 'true', tabindex: '-1' });
    video.muted = true;
    video.dataset.src = item.src;
    btn.append(video);
    if (reduced) btn.append(el('span', { class: 'rd-tile__play', 'aria-hidden': 'true' }, ICON_PLAY));
  } else {
    btn.append(el('img', { src: item.src, srcset: item.srcset || null, sizes: item.srcset ? sizesFor(index) : null, alt: item.alt, width: 1600, height: 1000, loading: 'lazy', decoding: 'async' }));
  }
  btn.append(el('span', { class: `rd-tile__tag tag ${tag.cls}`, text: tag.text }));
  btn.append(el('span', { class: 'rd-tile__zoom', 'aria-hidden': 'true' }, ICON_ZOOM));
  fig.append(btn);
  if (item.caption) fig.append(el('figcaption', { class: 'rd-fig__cap', 'aria-hidden': 'true', text: item.caption }));
  li.append(fig);
  return li;
}

// Plays muted loops only while they are on screen, and loads them only when they get close.
// A loop never restarts on its own once it is paused by the visitor, by the Pause loops toggle, or by
// a reduced motion setting. Returns { setPaused, isPaused, stop }.
function watchVideos(videos, startPaused) {
  let paused = startPaused;
  const onScreen = new Set();
  if (!videos.length) return { setPaused() {}, isPaused: () => paused, stop() {} };

  // Pauses from this code are marked, so any other pause (a media key, the browser's own controls)
  // counts as the visitor's choice for that tile.
  const quietPause = (v) => {
    if (v.paused) return;
    v._rdQuiet = true;
    v.pause();
  };
  const start = (v) => {
    if (paused || v._rdUserPaused || document.hidden) return;
    if (!v.src && v.dataset.src) v.src = tileVideoSrc(v);
    v._rdStarting = true;
    v.play().catch(() => {}).finally(() => { v._rdStarting = false; });
  };
  const onPause = (e) => {
    const v = e.target;
    if (v._rdQuiet) v._rdQuiet = false;
    else if (!paused) v._rdUserPaused = true;
  };
  const onPlay = (e) => {
    if (!e.target._rdStarting) e.target._rdUserPaused = false;
  };

  const loader = new IntersectionObserver(
    (entries) => {
      for (const e of entries) {
        if (!e.isIntersecting) continue;
        const v = e.target;
        if (!v.src && v.dataset.src) {
          v.src = tileVideoSrc(v);
          v.preload = 'metadata';
        }
        loader.unobserve(v);
      }
    },
    { rootMargin: '400px 0px' },
  );
  const player = new IntersectionObserver(
    (entries) => {
      for (const e of entries) {
        const v = e.target;
        if (e.isIntersecting) {
          onScreen.add(v);
          start(v);
        } else {
          onScreen.delete(v);
          quietPause(v);
        }
      }
    },
    // On touch screens a loop plays only once its tile is almost fully in view, so a quick swipe past the
    // gallery does not start (and download) every loop.
    { threshold: coarse() ? 0.9 : 0.35 },
  );
  videos.forEach((v) => {
    v.addEventListener('pause', onPause);
    v.addEventListener('play', onPlay);
    loader.observe(v);
    player.observe(v);
  });
  const onVis = () => {
    if (document.hidden) videos.forEach(quietPause);
    else onScreen.forEach(start);
  };
  document.addEventListener('visibilitychange', onVis);
  return {
    isPaused: () => paused,
    setPaused(p) {
      paused = p;
      if (p) videos.forEach(quietPause);
      else {
        videos.forEach((v) => { v._rdUserPaused = false; });
        onScreen.forEach(start);
      }
    },
    stop() {
      loader.disconnect();
      player.disconnect();
      document.removeEventListener('visibilitychange', onVis);
      videos.forEach((v) => {
        v.removeEventListener('pause', onPause);
        v.removeEventListener('play', onPlay);
        v.pause();
      });
    },
  };
}

// The Pause loops toggle in the gallery head. With reduced motion the loops start paused and the
// button offers to play them. A change of the system setting pauses them again.
function loopToggle(section, loops, reducedRef) {
  const btn = section.querySelector('[data-rd-pause]');
  if (!btn) return () => {};
  const sync = () => {
    const p = loops.isPaused();
    btn.textContent = p ? 'Play loops' : 'Pause loops';
    btn.classList.toggle('is-paused', p);
    section.classList.toggle('rd-loops-paused', p);
    btn.setAttribute('aria-label', p ? 'Play the render loops' : 'Pause the render loops');
  };
  const onClick = () => {
    loops.setPaused(!loops.isPaused());
    sync();
  };
  const mq = window.matchMedia('(prefers-reduced-motion: reduce)');
  const onMotion = () => {
    if (reducedRef()) {
      loops.setPaused(true);
      sync();
    }
  };
  btn.addEventListener('click', onClick);
  mq.addEventListener?.('change', onMotion);
  btn.hidden = false;
  sync();
  return () => {
    btn.removeEventListener('click', onClick);
    mq.removeEventListener?.('change', onMotion);
  };
}

function lightbox(section, reducedRef) {
  const dialog = section.querySelector('.rd-lightbox');
  if (!dialog || typeof dialog.showModal !== 'function') return { destroy() {} };
  const media = dialog.querySelector('[data-lb-media]');
  const tagEl = dialog.querySelector('[data-lb-tag]');
  const textEl = dialog.querySelector('[data-lb-text]');
  const countEl = dialog.querySelector('[data-lb-count]');
  const prev = dialog.querySelector('[data-lb-prev]');
  const next = dialog.querySelector('[data-lb-next]');
  const close = dialog.querySelector('[data-lb-close]');
  let items = [];
  let index = 0;
  let opener = null;

  const itemsFor = (group) => [...section.querySelectorAll(`[data-lightbox="${group}"]`)];

  function captionFor(btn) {
    if (btn.dataset.caption) return btn.dataset.caption;
    const fig = btn.closest('figure');
    const cap = fig && fig.querySelector('figcaption');
    return cap ? cap.textContent.trim() : '';
  }

  function show(i) {
    index = (i + items.length) % items.length;
    const btn = items[index];
    media.textContent = '';
    const kind = btn.dataset.kind || 'image';
    if (kind === 'video') {
      const v = el('video', { controls: true, loop: true, playsinline: true, muted: true, poster: btn.dataset.poster || null, 'aria-label': captionFor(btn) || 'Render video' });
      v.muted = true;
      v.src = lightboxVideoSrc(btn);
      if (!reducedRef()) v.autoplay = true;
      media.append(v);
    } else {
      const thumb = btn.querySelector('img');
      const img = el('img', { src: btn.dataset.full || (thumb && thumb.currentSrc) || '', alt: thumb ? thumb.alt : '' });
      if (btn.classList.contains('rd-tile--figure')) img.classList.add('is-figure');
      media.append(img);
    }
    const kindKey = btn.dataset.tagKind || 'render';
    const tag = TAGS[kindKey] || TAGS.render;
    tagEl.className = `tag ${tag.cls}`;
    tagEl.textContent = btn.dataset.tag || tag.text;
    textEl.textContent = captionFor(btn);
    countEl.textContent = items.length > 1 ? `${index + 1} / ${items.length}` : '';
    prev.hidden = next.hidden = items.length < 2;
  }

  function open(btn) {
    items = itemsFor(btn.dataset.lightbox);
    opener = btn;
    show(items.indexOf(btn));
    document.documentElement.style.overflow = 'hidden';
    dialog.showModal();
    close.focus();
  }

  function onClose() {
    media.querySelectorAll('video').forEach((v) => v.pause());
    media.textContent = '';
    document.documentElement.style.overflow = '';
    if (opener && document.contains(opener)) opener.focus();
  }

  const onClick = (e) => {
    const btn = e.target.closest('[data-lightbox]');
    if (btn && section.contains(btn)) {
      e.preventDefault();
      open(btn);
    }
  };
  const onKey = (e) => {
    if (e.key === 'ArrowRight') { e.preventDefault(); show(index + 1); }
    else if (e.key === 'ArrowLeft') { e.preventDefault(); show(index - 1); }
  };
  // A click on the dark area around the picture closes it
  const onBackdrop = (e) => {
    if (e.target === dialog || e.target.classList.contains('rd-lightbox__stage')) dialog.close();
  };

  // Touch swipe between items
  let sx = null;
  const onTouchStart = (e) => { sx = e.touches.length === 1 ? e.touches[0].clientX : null; };
  const onTouchEnd = (e) => {
    if (sx === null) return;
    const dx = e.changedTouches[0].clientX - sx;
    if (Math.abs(dx) > 50 && items.length > 1) show(index + (dx < 0 ? 1 : -1));
    sx = null;
  };

  section.addEventListener('click', onClick);
  dialog.addEventListener('keydown', onKey);
  dialog.addEventListener('click', onBackdrop);
  dialog.addEventListener('close', onClose);
  dialog.addEventListener('touchstart', onTouchStart, { passive: true });
  dialog.addEventListener('touchend', onTouchEnd);
  prev.addEventListener('click', () => show(index - 1));
  next.addEventListener('click', () => show(index + 1));
  close.addEventListener('click', () => dialog.close());

  return {
    destroy() {
      section.removeEventListener('click', onClick);
      if (dialog.open) dialog.close();
    },
  };
}

export async function mount(section, ctx) {
  const reducedRef = () => ctx.reducedMotion || prefersReducedMotion();
  const box = lightbox(section, reducedRef);
  let stopVideos = () => {};

  const gallery = section.querySelector('[data-rd-gallery]');
  const grid = section.querySelector('[data-rd-grid]');
  const manifest = gallery && grid ? await loadManifest(ctx.base) : null;
  if (manifest && (manifest.stills.length || manifest.videos.length)) {
    const items = curate(manifest.videos, manifest.stills);
    const frag = document.createDocumentFragment();
    items.forEach((item, i) => frag.append(buildTile(item, i, reducedRef())));
    grid.append(frag);
    layout(grid);
    gallery.hidden = false;
    // Drop any tile whose file is missing instead of showing a broken image, then close the gap
    const drop = (node) => {
      node.closest('li')?.remove();
      if (grid.children.length) layout(grid);
      else gallery.hidden = true;
    };
    grid.querySelectorAll('img').forEach((img) => img.addEventListener('error', () => drop(img), { once: true }));
    grid.querySelectorAll('video').forEach((v) => v.addEventListener('error', () => drop(v), { once: true }));
    const tileVideos = [...grid.querySelectorAll('video')];
    const loops = watchVideos(tileVideos, reducedRef());
    const stopToggle = tileVideos.length ? loopToggle(section, loops, reducedRef) : () => {};
    stopVideos = () => {
      stopToggle();
      loops.stop();
    };
  }

  return () => {
    stopVideos();
    box.destroy();
  };
}
