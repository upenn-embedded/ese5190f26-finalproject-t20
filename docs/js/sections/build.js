// The real robot. Two click to load YouTube players for the real demo videos, and a photo viewer for the four photos
// with keyboard, swipe, zoom and a focus trap.
// The static partial already reads well without this module: every poster and photo shows, every caption is there,
// and each video has a plain link to youtube.com.

import config from '../site.config.js';
import { prefersReducedMotion } from '../lib/scroll.js';

export function mount(section, ctx) {
  const reduced = () => ctx.reducedMotion || prefersReducedMotion();
  const cleanups = [initVideos(section), initViewer(section, reduced)];
  return () => cleanups.forEach((fn) => fn && fn());
}

// == demo videos ==
// No request goes to YouTube until the visitor presses play. Then the poster is swapped for a youtube-nocookie player
// and focus moves into it, so keyboard users land on the player controls.
function initVideos(section) {
  const known = new Map((config.demoVideos || []).map((v) => [v.id, v]));
  const offs = [];
  for (const fig of section.querySelectorAll('[data-bd-video]')) {
    const id = fig.dataset.bdVideo;
    const info = known.get(id);
    const btn = fig.querySelector('[data-bd-play]');
    const frame = fig.querySelector('.bd-video__frame');
    if (!info || !btn || !frame || !/^[\w-]{11}$/.test(id)) continue;
    btn.hidden = false;
    fig.classList.add('is-ready');
    const onPlay = () => {
      const iframe = document.createElement('iframe');
      iframe.src = `https://www.youtube-nocookie.com/embed/${id}?autoplay=1&rel=0&modestbranding=1&playsinline=1`;
      iframe.title = info.title || 'DeskDozer video';
      iframe.allow = 'autoplay; encrypted-media; picture-in-picture; fullscreen';
      iframe.allowFullscreen = true;
      iframe.referrerPolicy = 'strict-origin-when-cross-origin';
      iframe.className = 'bd-video__player';
      iframe.tabIndex = 0;
      fig.classList.add('is-playing');
      frame.replaceChildren(iframe);
      iframe.focus({ preventScroll: true });
      iframe.addEventListener('load', () => {
        if (fig.contains(document.activeElement) || document.activeElement === document.body) iframe.focus({ preventScroll: true });
      }, { once: true });
    };
    btn.addEventListener('click', onPlay, { once: true });
    offs.push(() => btn.removeEventListener('click', onPlay));
  }
  return () => offs.forEach((fn) => fn());
}

// == photo viewer ==
function initViewer(section, reduced) {
  const dialog = section.querySelector('.bd-lightbox');
  if (!dialog || typeof dialog.showModal !== 'function') return null;
  const media = dialog.querySelector('[data-bd-media]');
  const textEl = dialog.querySelector('[data-bd-text]');
  const countEl = dialog.querySelector('[data-bd-count]');
  const prev = dialog.querySelector('[data-bd-prev]');
  const next = dialog.querySelector('[data-bd-next]');
  const close = dialog.querySelector('[data-bd-close]');
  const zoomBtn = dialog.querySelector('[data-bd-zoom]');

  // One entry per photo, in data-bd-open order. The viewer reuses the page's picture sources.
  const items = [];
  for (const btn of section.querySelectorAll('[data-bd-open]')) {
    const i = Number(btn.dataset.bdOpen);
    const pic = btn.querySelector('picture');
    if (pic && !items[i]) items[i] = { pic, caption: btn.dataset.caption || '' };
  }
  const list = items.filter(Boolean);
  let index = 0;
  let opener = null;
  let zoomed = false;

  // Zoom shows the photo at about twice the fitted size inside a scroll box. Drag or scroll to look around.
  function setZoom(on, at) {
    const img = media.querySelector('img');
    if (!img) return;
    if (on && !zoomed) {
      const r = img.getBoundingClientRect();
      const fx = at ? (at.x - r.left) / r.width : 0.5;
      const fy = at ? (at.y - r.top) / r.height : 0.5;
      media.style.width = `${Math.round(r.width)}px`;
      media.style.height = `${Math.round(r.height)}px`;
      img.style.width = `${Math.round(r.width * 2.2)}px`;
      media.classList.add('is-zoomed');
      media.scrollLeft = fx * r.width * 2.2 - r.width / 2;
      media.scrollTop = fy * img.offsetHeight - r.height / 2;
    } else if (!on && zoomed) {
      media.classList.remove('is-zoomed');
      media.style.width = '';
      media.style.height = '';
      img.style.width = '';
    }
    zoomed = !!on && !!img;
    zoomBtn.setAttribute('aria-pressed', String(zoomed));
    zoomBtn.setAttribute('aria-label', zoomed ? 'Zoom out' : 'Zoom in');
    dialog.classList.toggle('is-zoomed', zoomed);
  }

  function show(i, dir = 0) {
    setZoom(false);
    index = (i + list.length) % list.length;
    const item = list[index];
    const pic = item.pic.cloneNode(true);
    const img = pic.querySelector('img');
    for (const s of pic.querySelectorAll('source')) s.sizes = '(min-width: 1200px) 1600px, 100vw';
    img.removeAttribute('class');
    img.loading = 'eager';
    img.draggable = false;
    if (!reduced()) {
      img.classList.add('is-in');
      img.style.setProperty('--dir', String(dir));
    }
    media.replaceChildren(pic);
    textEl.textContent = item.caption;
    countEl.textContent = `${index + 1} / ${list.length}`;
  }

  function open(i, btn) {
    opener = btn;
    show(i);
    document.documentElement.style.overflow = 'hidden';
    dialog.showModal();
    close.focus();
  }

  const onClose = () => {
    setZoom(false);
    media.replaceChildren();
    document.documentElement.style.overflow = '';
    if (opener && document.contains(opener)) opener.focus();
  };

  const onClick = (e) => {
    const btn = e.target.closest('[data-bd-open]');
    if (!btn || !section.contains(btn)) return;
    e.preventDefault();
    const at = list.indexOf(items[Number(btn.dataset.bdOpen)]);
    open(Math.max(0, at), btn);
  };

  let skipCancel = false;
  const onCancel = (e) => {
    if (skipCancel) e.preventDefault();
    skipCancel = false;
  };

  const onKey = (e) => {
    skipCancel = e.key === 'Escape' && zoomed;
    if (e.key === 'ArrowRight' && !zoomed) {
      e.preventDefault();
      show(index + 1, 1);
    } else if (e.key === 'ArrowLeft' && !zoomed) {
      e.preventDefault();
      show(index - 1, -1);
    } else if (e.key === 'Escape' && zoomed) {
      // The first Escape only zooms out. The dialog's own cancel is skipped for that press.
      e.preventDefault();
      setZoom(false);
    } else if (e.key === 'Tab') {
      // The modal dialog already makes the page inert. This also keeps Tab from leaving for the browser bar.
      const stops = [...dialog.querySelectorAll('button')].filter((b) => !b.hidden && b.offsetParent !== null);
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
  };

  // A click on the dark area around the photo closes the viewer. A click or double tap on the photo zooms.
  const onDialogClick = (e) => {
    if (e.target === dialog || e.target.classList.contains('bd-lightbox__stage')) return dialog.close();
    if (e.target.tagName === 'IMG' && media.contains(e.target)) {
      if (zoomed && dragMoved) return;
      setZoom(!zoomed, { x: e.clientX, y: e.clientY });
    }
  };

  // Mouse drag pans a zoomed photo. Touch pans it natively because the zoomed box scrolls.
  let drag = null;
  let dragMoved = false;
  const onPointerDown = (e) => {
    dragMoved = false;
    if (!zoomed || e.pointerType !== 'mouse' || e.button !== 0) return;
    drag = { x: e.clientX, y: e.clientY, l: media.scrollLeft, t: media.scrollTop };
    media.classList.add('is-panning');
    e.preventDefault();
  };
  const onPointerMove = (e) => {
    if (!drag) return;
    const dx = e.clientX - drag.x;
    const dy = e.clientY - drag.y;
    if (Math.abs(dx) + Math.abs(dy) > 4) dragMoved = true;
    media.scrollLeft = drag.l - dx;
    media.scrollTop = drag.t - dy;
  };
  const onPointerUp = () => {
    drag = null;
    media.classList.remove('is-panning');
  };

  // Swipe sideways to move between photos, unless the photo is zoomed.
  let sx = null;
  let sy = null;
  const onTouchStart = (e) => {
    if (e.touches.length !== 1 || zoomed) return (sx = null);
    sx = e.touches[0].clientX;
    sy = e.touches[0].clientY;
  };
  const onTouchEnd = (e) => {
    if (sx === null || zoomed) return (sx = null);
    const dx = e.changedTouches[0].clientX - sx;
    const dy = e.changedTouches[0].clientY - sy;
    sx = null;
    if (Math.abs(dx) > 48 && Math.abs(dx) > Math.abs(dy) * 1.2) show(index + (dx < 0 ? 1 : -1), dx < 0 ? 1 : -1);
  };

  const onPrev = () => show(index - 1, -1);
  const onNext = () => show(index + 1, 1);
  const onZoom = () => setZoom(!zoomed);
  const onCloseBtn = () => dialog.close();

  section.addEventListener('click', onClick);
  dialog.addEventListener('keydown', onKey);
  dialog.addEventListener('click', onDialogClick);
  dialog.addEventListener('close', onClose);
  dialog.addEventListener('cancel', onCancel);
  dialog.addEventListener('touchstart', onTouchStart, { passive: true });
  dialog.addEventListener('touchend', onTouchEnd, { passive: true });
  media.addEventListener('pointerdown', onPointerDown);
  window.addEventListener('pointermove', onPointerMove);
  window.addEventListener('pointerup', onPointerUp);
  prev.addEventListener('click', onPrev);
  next.addEventListener('click', onNext);
  zoomBtn.addEventListener('click', onZoom);
  close.addEventListener('click', onCloseBtn);

  return () => {
    if (dialog.open) dialog.close();
    section.removeEventListener('click', onClick);
    dialog.removeEventListener('keydown', onKey);
    dialog.removeEventListener('click', onDialogClick);
    dialog.removeEventListener('close', onClose);
    dialog.removeEventListener('cancel', onCancel);
    dialog.removeEventListener('touchstart', onTouchStart);
    dialog.removeEventListener('touchend', onTouchEnd);
    media.removeEventListener('pointerdown', onPointerDown);
    window.removeEventListener('pointermove', onPointerMove);
    window.removeEventListener('pointerup', onPointerUp);
    prev.removeEventListener('click', onPrev);
    next.removeEventListener('click', onNext);
    zoomBtn.removeEventListener('click', onZoom);
    close.removeEventListener('click', onCloseBtn);
  };
}
