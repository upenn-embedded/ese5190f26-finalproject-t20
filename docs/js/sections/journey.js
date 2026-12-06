// Journey: lights the timeline as it scrolls past the reading line, and filters the comparison.

import { clamp, damp, onScroll, prefersReducedMotion } from '../lib/scroll.js';

// Rows shown before Show all: eight on wide screens, where a row is one line, five on narrow ones.
const collapsedRows = () => (window.matchMedia('(max-width: 899px)').matches ? 5 : 8);

function timeline(section, reduced) {
  const wrap = section.querySelector('.jr-timeline-wrap');
  const fill = section.querySelector('.jr-rail__fill');
  const items = [...section.querySelectorAll('.jr-item')];
  if (!wrap || !fill || !items.length) return () => {};

  if (reduced) {
    wrap.style.setProperty('--jr-progress', '1');
    items.forEach((it) => it.classList.add('is-lit'));
    return () => {};
  }

  let target = 0;
  let shown = 0;
  let raf = 0;
  let last = 0;

  const measure = () => {
    const line = window.innerHeight * 0.62;
    const r = wrap.getBoundingClientRect();
    target = clamp((line - r.top) / Math.max(1, r.height));
    for (const it of items) {
      const node = it.querySelector('.jr-node');
      const nr = node.getBoundingClientRect();
      it.classList.toggle('is-lit', nr.top + nr.height / 2 < line);
    }
    if (!raf) raf = requestAnimationFrame(tick);
  };

  // Ease the fill toward the scroll position so it glides instead of jumping
  function tick(now) {
    const dt = last ? Math.min(0.05, (now - last) / 1000) : 0.016;
    last = now;
    shown = damp(shown, target, 9, dt);
    if (Math.abs(shown - target) < 0.0005) shown = target;
    wrap.style.setProperty('--jr-progress', shown.toFixed(4));
    if (shown !== target) raf = requestAnimationFrame(tick);
    else {
      raf = 0;
      last = 0;
    }
  }

  wrap.style.setProperty('--jr-progress', '0');
  const off = onScroll(measure);
  return () => {
    off();
    cancelAnimationFrame(raf);
  };
}

function comparison(section) {
  const summary = section.querySelector('.jr-summary');
  const buttons = [...section.querySelectorAll('.jr-filters [data-filter]')];
  const rows = [...section.querySelectorAll('.jr-rows .jr-row')];
  const more = section.querySelector('.jr-more');
  if (!buttons.length || !rows.length) return;

  let filter = 'all';
  let expanded = false;

  function apply() {
    let visible = 0;
    let matching = 0;
    for (const row of rows) {
      const match = filter === 'all' || row.dataset.status === filter;
      if (match) matching++;
      const show = match && (filter !== 'all' || expanded || visible < collapsedRows());
      row.hidden = !show;
      if (show) visible++;
    }
    buttons.forEach((b) => b.setAttribute('aria-pressed', String(b.dataset.filter === filter)));
    if (summary) summary.dataset.filter = filter;
    if (more) {
      const collapsible = filter === 'all' && matching > collapsedRows();
      more.hidden = !collapsible;
      more.setAttribute('aria-expanded', String(expanded));
      more.textContent = expanded ? 'Show fewer' : `Show all ${matching}`;
    }
  }

  buttons.forEach((b) =>
    b.addEventListener('click', () => {
      filter = b.dataset.filter;
      apply();
    }),
  );
  if (more) {
    more.addEventListener('click', () => {
      expanded = !expanded;
      apply();
      if (!expanded) section.querySelector('.jr-table')?.scrollIntoView({ block: 'nearest', behavior: prefersReducedMotion() ? 'auto' : 'smooth' });
    });
  }
  apply();
}

export function mount(section, ctx) {
  const stop = timeline(section, ctx.reducedMotion || prefersReducedMotion());
  comparison(section);
  return stop;
}
