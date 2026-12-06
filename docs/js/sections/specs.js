// Specs: counts each big number up once when its cell comes into view, and moves a soft glow with the pointer.
// The partial already holds the final values, so nothing changes without JS, with reduced motion
// or on touch screens, where a fast flick could stop on a half counted number.

import { easeOutExpo, prefersReducedMotion } from '../lib/scroll.js';

// Short, so the values settle before anyone reads them
const DURATION = 900;

function format(v, decimals, group = true) {
  return v.toLocaleString('en-US', { minimumFractionDigits: decimals, maximumFractionDigits: decimals, useGrouping: group });
}

// Lock each number to its final width so the row never shifts while it counts
function lockWidth(nums) {
  nums.forEach((n) => {
    n.style.display = 'inline-block';
    n.style.minWidth = `${n.getBoundingClientRect().width}px`;
    n.style.textAlign = 'right';
  });
}

function countUp(nums) {
  const start = performance.now();
  const step = (now) => {
    const u = Math.min(1, (now - start) / DURATION);
    const k = easeOutExpo(u);
    for (const n of nums) {
      const target = Number(n.dataset.count);
      const d = Number(n.dataset.decimals || 0);
      n.textContent = format(u >= 1 ? target : target * k, d, n.dataset.group !== '0');
    }
    if (u < 1) requestAnimationFrame(step);
  };
  requestAnimationFrame(step);
}

export function mount(section, ctx) {
  const cells = [...section.querySelectorAll('.sp-cell')];
  const cleanups = [];

  const coarse = window.matchMedia('(pointer: coarse)').matches;
  if (!(ctx.reducedMotion || prefersReducedMotion()) && !coarse && 'IntersectionObserver' in window) {
    const io = new IntersectionObserver(
      (entries) => {
        for (const e of entries) {
          if (!e.isIntersecting) continue;
          io.unobserve(e.target);
          const nums = [...e.target.querySelectorAll('.sp-num[data-count]')];
          const delay = parseFloat(getComputedStyle(e.target).getPropertyValue('--reveal-delay')) || 0;
          lockWidth(nums);
          nums.forEach((n) => (n.textContent = format(0, Number(n.dataset.decimals || 0), n.dataset.group !== '0')));
          setTimeout(() => countUp(nums), 120 + delay);
        }
      },
      { threshold: 0.4 },
    );
    // Only count cells that are still below the fold, so nothing visible ever resets to zero
    const fold = window.innerHeight;
    cells.forEach((c) => {
      if (c.getBoundingClientRect().top > fold * 0.9) io.observe(c);
    });
    cleanups.push(() => io.disconnect());
  }

  const onMove = (e) => {
    const cell = e.target.closest('.sp-cell');
    if (!cell) return;
    const r = cell.getBoundingClientRect();
    cell.style.setProperty('--mx', `${e.clientX - r.left}px`);
    cell.style.setProperty('--my', `${e.clientY - r.top}px`);
  };
  section.addEventListener('pointermove', onMove, { passive: true });
  cleanups.push(() => section.removeEventListener('pointermove', onMove));

  return () => cleanups.forEach((fn) => fn());
}
