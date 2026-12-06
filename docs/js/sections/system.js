// System section: live architecture diagram, link table and packet anatomy.
// Wires are routed in JS from the card positions, so the same markup works as a row on desktop and a grid on phones.
// Pulses are driven by the firmware simulation exported from firmware.js, which ports firmware/src/main.c.

const SVG_NS = 'http://www.w3.org/2000/svg';
const OP_COLORS = ['#4fc3ff', '#ff4f9a', '#6be38a'];
const OPS = ['WAITING', 'SEEKING', 'PUSHING'];
const LCD_NAMES = ['Bubbles', 'Blossom', 'Buttercup'];

// lane: where the wire crosses the shared edge (0..1). under: route below the row. ax and bx: exit and entry fractions.
const LINKS = [
  { id: 'wifi', kind: 'route', from: 'phone', to: 'esp', lane: 0.3 },
  { id: 'uart-tx', kind: 'route', from: 'esp', to: 'avr', lane: 0.3, label: 0.5 },
  { id: 'uart-rx', kind: 'pose', from: 'avr', to: 'esp', lane: 0.64, label: 0.5, below: true },
  { id: 'poll', kind: 'drive', from: 'esp', to: 'web', lane: 0.5, flow: true },
  { id: 'pwm', kind: 'drive', from: 'avr', to: 'drv', lane: 0.3, flow: true },
  { id: 'power', kind: 'drive', from: 'drv', to: 'mot', lane: 0.3, flow: true },
  { id: 'enc', kind: 'pose', from: 'mot', to: 'avr', under: true, ax: 0.5, bx: 0.8, flow: true },
  { id: 'spi', kind: 'route', from: 'avr', to: 'lcd', lane: 0.3 },
];

const pad = (n, w) => String(n).padStart(w, '0');
const hex = (b) => b.toString(16).toUpperCase().padStart(2, '0');
const svg = (tag, attrs = {}, parent) => {
  const el = document.createElementNS(SVG_NS, tag);
  for (const [k, v] of Object.entries(attrs)) el.setAttribute(k, v);
  if (parent) parent.appendChild(el);
  return el;
};

// Orthogonal router between two card rects (board local px).
function routeLink(link, a, b) {
  const vOverlap = Math.min(a.bottom, b.bottom) - Math.max(a.top, b.top);
  const hOverlap = Math.min(a.right, b.right) - Math.max(a.left, b.left);
  const sameRow = vOverlap > 0.4 * Math.min(a.height, b.height);
  const sameCol = hOverlap > 0.3 * Math.min(a.width, b.width);
  const lane = link.lane ?? 0.5;
  if (link.under && sameRow) {
    const y = Math.max(a.bottom, b.bottom) + 40;
    const x1 = a.left + a.width * (link.ax ?? 0.5);
    const x2 = b.left + b.width * (link.bx ?? 0.5);
    return { pts: [[x1, a.bottom], [x1, y], [x2, y], [x2, b.bottom]], labelSeg: 1 };
  }
  if (sameRow) {
    const top = Math.max(a.top, b.top);
    const y = top + vOverlap * lane;
    const ltr = a.left < b.left;
    return { pts: [[ltr ? a.right : a.left, y], [ltr ? b.left : b.right, y]], labelSeg: 0 };
  }
  if (sameCol) {
    const left = Math.max(a.left, b.left);
    const x = left + hOverlap * lane;
    const down = a.top < b.top;
    return { pts: [[x, down ? a.bottom : a.top], [x, down ? b.top : b.bottom]], labelSeg: 0 };
  }
  const x1 = a.left + a.width * (link.ax ?? 0.5);
  const x2 = b.left + b.width * (link.bx ?? 0.5);
  if (b.bottom <= a.top) {
    const y = (a.top + b.bottom) / 2;
    return { pts: [[x1, a.top], [x1, y], [x2, y], [x2, b.bottom]], labelSeg: 1 };
  }
  const y = (a.bottom + b.top) / 2;
  return { pts: [[x1, a.bottom], [x1, y], [x2, y], [x2, b.top]], labelSeg: 1 };
}

function roundedPath(pts, r = 12) {
  let d = `M${pts[0][0].toFixed(1)} ${pts[0][1].toFixed(1)}`;
  for (let i = 1; i < pts.length; i++) {
    const [x, y] = pts[i];
    if (i < pts.length - 1) {
      const [px, py] = pts[i - 1];
      const [nx, ny] = pts[i + 1];
      const l1 = Math.hypot(x - px, y - py);
      const l2 = Math.hypot(nx - x, ny - y);
      const rr = Math.min(r, l1 / 2, l2 / 2);
      const ax = x - ((x - px) / (l1 || 1)) * rr;
      const ay = y - ((y - py) / (l1 || 1)) * rr;
      const bx = x + ((nx - x) / (l2 || 1)) * rr;
      const by = y + ((ny - y) / (l2 || 1)) * rr;
      d += ` L${ax.toFixed(1)} ${ay.toFixed(1)} Q${x.toFixed(1)} ${y.toFixed(1)} ${bx.toFixed(1)} ${by.toFixed(1)}`;
    } else {
      d += ` L${x.toFixed(1)} ${y.toFixed(1)}`;
    }
  }
  return d;
}

async function loadFirmwareSim(ctx) {
  const fw = document.getElementById('firmware');
  const spec = fw?.dataset.module;
  try {
    return await import(spec ? new URL(spec, ctx.base).href : './firmware.js');
  } catch (err) {
    console.warn('[system] firmware simulation unavailable', err);
    return null;
  }
}

export async function mount(section, ctx) {
  const board = section.querySelector('[data-sys-board]');
  const wiresSvg = section.querySelector('[data-sys-wires]');
  const figure = section.querySelector('.sys-diagram');
  const statusEl = section.querySelector('[data-sys-status]');
  const playBtn = section.querySelector('[data-sys-play]');
  const playLabel = section.querySelector('[data-sys-play-label]');
  const consoleEl = section.querySelector('[data-sys-console]');
  const okEl = section.querySelector('[data-sys-ok]');
  const nodes = Object.fromEntries([...board.querySelectorAll('.sys-node')].map((n) => [n.dataset.node, n]));
  const liveText = Object.fromEntries(Object.entries(nodes).map(([k, n]) => [k, n.querySelector('[data-live-text]')]));
  const labels = Object.fromEntries([...board.querySelectorAll('[data-label]')].map((l) => [l.dataset.label, l]));
  const cleanups = [];

  // == wires ==
  const defs = svg('defs', {}, wiresSvg);
  // User space region: a horizontal wire has a zero height box, which would void a bounding box filter.
  const filter = svg('filter', { id: 'sys-glow', filterUnits: 'userSpaceOnUse', x: '-200', y: '-200', width: '6000', height: '6000' }, defs);
  svg('feGaussianBlur', { stdDeviation: '3.2', result: 'b' }, filter);
  const merge = svg('feMerge', {}, filter);
  svg('feMergeNode', { in: 'b' }, merge);
  svg('feMergeNode', { in: 'SourceGraphic' }, merge);

  const wires = {};
  for (const link of LINKS) {
    const g = svg('g', { class: 'sys-link-g', 'data-link': link.id }, wiresSvg);
    const base = svg('path', { class: 'sys-w sys-w--base' }, g);
    const tint = svg('path', { class: `sys-w sys-w--tint sys-w--${link.kind}` }, g);
    const flow = link.flow ? svg('path', { class: `sys-w sys-w--flow sys-w--${link.kind}` }, g) : null;
    const portA = svg('circle', { class: `sys-port sys-port--${link.kind}`, r: 2.6 }, g);
    const portB = svg('circle', { class: `sys-port sys-port--${link.kind}`, r: 2.6 }, g);
    const pulses = svg('g', { filter: 'url(#sys-glow)' }, g);
    wires[link.id] = { link, g, base, tint, flow, portA, portB, pulses, len: 0, pool: [], active: [], offset: 0, flowRate: 0, flowTarget: 0, flowOpacity: 0 };
  }

  function layout() {
    const br = board.getBoundingClientRect();
    wiresSvg.setAttribute('viewBox', `0 0 ${br.width.toFixed(1)} ${br.height.toFixed(1)}`);
    const rect = (id) => {
      const r = nodes[id].getBoundingClientRect();
      return { left: r.left - br.left, top: r.top - br.top, right: r.right - br.left, bottom: r.bottom - br.top, width: r.width, height: r.height };
    };
    for (const w of Object.values(wires)) {
      const { pts, labelSeg } = routeLink(w.link, rect(w.link.from), rect(w.link.to));
      const d = roundedPath(pts);
      for (const p of [w.base, w.tint, w.flow]) p?.setAttribute('d', d);
      for (const p of w.pool) p.path.setAttribute('d', d);
      w.len = w.base.getTotalLength();
      w.portA.setAttribute('cx', pts[0][0]);
      w.portA.setAttribute('cy', pts[0][1]);
      w.portB.setAttribute('cx', pts.at(-1)[0]);
      w.portB.setAttribute('cy', pts.at(-1)[1]);
      const label = labels[w.link.id];
      if (label) {
        label.dataset.full ??= label.textContent;
        const narrow = pts.length === 2 && pts[0][1] === pts[1][1] && Math.abs(pts[1][0] - pts[0][0]) < 64;
        const text = narrow && label.dataset.compact ? label.dataset.compact : label.dataset.full;
        if (label.textContent !== text) label.textContent = text;
        const [p0, p1] = [pts[labelSeg], pts[labelSeg + 1]];
        const t = w.link.label ?? 0.5;
        const lx = p0[0] + (p1[0] - p0[0]) * t;
        const ly = p0[1] + (p1[1] - p0[1]) * t;
        const horiz = Math.abs(p1[1] - p0[1]) < 0.5;
        const segLen = Math.hypot(p1[0] - p0[0], p1[1] - p0[1]);
        // Short wires keep the label beside the line, so the pulse stays visible.
        let shift = 'translate(-50%, -50%)';
        if (segLen < 140 && horiz) shift = w.link.below ? 'translate(-50%, 7px)' : 'translate(-50%, calc(-100% - 7px))';
        else if (segLen < 140) shift = 'translate(8px, -50%)';
        label.style.transform = `translate(${lx.toFixed(1)}px, ${ly.toFixed(1)}px) ${shift}`;
        label.classList.add('is-placed');
      }
    }
  }
  layout();
  const ro = new ResizeObserver(() => layout());
  ro.observe(board);
  cleanups.push(() => ro.disconnect());
  document.fonts?.ready.then(layout);

  // == pulses ==
  function getPulse(w) {
    let p = w.pool.find((q) => !q.busy);
    if (!p) {
      const path = svg('path', { class: `sys-w sys-w--pulse sys-w--${w.link.kind}`, d: w.base.getAttribute('d') }, w.pulses);
      const head = svg('circle', { class: `sys-head sys-port--${w.link.kind}`, r: 3.4 }, w.pulses);
      p = { path, head, busy: false };
      w.pool.push(p);
    }
    p.busy = true;
    return p;
  }
  function sendPulse(id, onArrive) {
    const w = wires[id];
    if (!w || !w.len) {
      onArrive?.();
      return;
    }
    const p = getPulse(w);
    const seg = Math.min(90, w.len * 0.8);
    p.path.style.strokeDasharray = `${seg} ${w.len + seg}`;
    w.active.push({ p, t: 0, dur: Math.max(560, (w.len / 420) * 1000), seg, onArrive });
  }
  function hot(id, ms = 700) {
    const n = nodes[id];
    if (!n) return;
    n.classList.add('is-hot');
    clearTimeout(n._hot);
    n._hot = setTimeout(() => n.classList.remove('is-hot'), ms);
  }
  function setLive(id, text) {
    if (liveText[id] && liveText[id].textContent !== text) liveText[id].textContent = text;
  }
  const active = (id, on) => nodes[id]?.classList.toggle('is-active', on);

  // == packet anatomy ==
  const pkts = [...section.querySelectorAll('.pkt')].map((pkt) => {
    const strip = pkt.querySelector('.pkt__strip');
    // The partial holds the detail box already, so the layout does not move when the section mounts
    let detail = pkt.querySelector('.pkt__detail');
    if (!detail) {
      detail = document.createElement('p');
      detail.className = 'pkt__detail';
      detail.setAttribute('aria-live', 'polite');
      strip.after(detail);
    }
    const items = [...pkt.querySelectorAll('.pkt__item')];
    const descOf = Object.fromEntries(items.map((li) => [li.dataset.field, {
      name: `${li.querySelector('.pkt__name').textContent} · bytes ${li.querySelector('.pkt__type').textContent}`,
      desc: li.querySelector('.pkt__desc').textContent,
    }]));
    const hint = 'Hover or tap a field to see what it carries. With a keyboard, Tab to the list and use the arrow keys.';
    detail.textContent = hint;
    const setField = (field) => {
      pkt.classList.toggle('has-focus', !!field);
      for (const el of pkt.querySelectorAll('[data-field]')) el.classList.toggle('is-on', el.dataset.field === field);
      if (field && descOf[field]) {
        detail.innerHTML = '';
        const s = document.createElement('strong');
        s.textContent = descOf[field].name;
        detail.append(s, descOf[field].desc);
      } else {
        detail.textContent = hint;
      }
    };
    let pinned = null;
    pkt.addEventListener('pointerover', (e) => {
      const f = e.target.closest('[data-field]')?.dataset.field;
      if (f) setField(f);
    });
    pkt.addEventListener('pointerleave', () => setField(pinned));
    pkt.addEventListener('click', (e) => {
      const f = e.target.closest('[data-field]')?.dataset.field;
      if (!f) return;
      pinned = pinned === f ? null : f;
      setField(pinned ?? f);
    });
    pkt.addEventListener('focusin', (e) => {
      const f = e.target.closest('[data-field]')?.dataset.field;
      if (f) setField(f);
    });
    pkt.addEventListener('focusout', () => setField(pinned));
    return { pkt, kind: pkt.dataset.pkt, cells: [...pkt.querySelectorAll('.pkt__byte')], vals: Object.fromEntries([...pkt.querySelectorAll('[data-val]')].map((v) => [v.dataset.val, v])) };
  });
  const posePkt = pkts.find((p) => p.kind === 'pose');

  function showPosePacket(bytes, d) {
    if (!posePkt) return;
    for (const cell of posePkt.cells) {
      const i = +cell.dataset.i;
      const h = hex(bytes[i]);
      if (cell.textContent !== h) {
        cell.textContent = h;
        if (!ctx.reducedMotion) {
          cell.classList.remove('is-flip');
          void cell.offsetWidth;
          cell.classList.add('is-flip');
        }
      }
    }
    const v = posePkt.vals;
    const set = (k, t) => { if (v[k] && v[k].textContent !== t) v[k].textContent = t; };
    set('seq', String(d.sequence));
    set('x', `${d.x.toFixed(2)} cm`);
    set('y', `${d.y.toFixed(2)} cm`);
    set('h', `${d.heading.toFixed(3)} rad`);
    set('gi', String(d.goalIndex));
    set('gx', d.goal ? `${d.goal.xCm.toFixed(2)} cm` : '0.00 cm');
    set('gy', d.goal ? `${d.goal.yCm.toFixed(2)} cm` : '0.00 cm');
    set('gh', d.goal ? `${d.goal.headingRad.toFixed(3)} rad` : '0.000 rad');
    set('op', OPS[d.op]);
    set('ck', hex(bytes[33]));
  }

  // == highlight from the link table and node hover ==
  const linkItems = [...section.querySelectorAll('.sys-link')];
  function focusLinks(ids, nodeIds) {
    const on = ids && ids.length;
    board.classList.toggle('has-focus', !!on);
    wiresSvg.classList.toggle('has-focus', !!on);
    for (const w of Object.values(wires)) w.g.classList.toggle('is-on', !!on && ids.includes(w.link.id));
    for (const [id, l] of Object.entries(labels)) l.classList.toggle('is-on', !!on && ids.includes(id));
    for (const li of linkItems) li.classList.toggle('is-on', !!on && ids.includes(li.dataset.link));
    for (const [id, n] of Object.entries(nodes)) n.classList.toggle('is-related', !!on && nodeIds.includes(id));
  }
  const linkFocus = (id) => {
    const l = LINKS.find((k) => k.id === id);
    if (l) focusLinks([id], [l.from, l.to]);
  };
  const nodeFocus = (id) => {
    const ls = LINKS.filter((l) => l.from === id || l.to === id);
    focusLinks(ls.map((l) => l.id), [id, ...ls.flatMap((l) => [l.from, l.to])]);
  };
  for (const li of linkItems) {
    li.addEventListener('pointerenter', () => linkFocus(li.dataset.link));
    li.addEventListener('pointerleave', () => focusLinks(null, []));
    li.addEventListener('focus', () => linkFocus(li.dataset.link));
    li.addEventListener('blur', () => focusLinks(null, []));
  }
  // One Tab stop per list. Arrow keys, Home and End move between rows.
  function roving(items) {
    if (!items.length) return;
    items.forEach((el, i) => { el.tabIndex = i === 0 ? 0 : -1; });
    const move = (to) => {
      items.forEach((el) => { el.tabIndex = el === to ? 0 : -1; });
      to.focus();
    };
    for (const [i, el] of items.entries()) {
      el.addEventListener('keydown', (e) => {
        const n = items.length;
        const k = e.key;
        let j = -1;
        if (k === 'ArrowDown' || k === 'ArrowRight') j = (i + 1) % n;
        else if (k === 'ArrowUp' || k === 'ArrowLeft') j = (i - 1 + n) % n;
        else if (k === 'Home') j = 0;
        else if (k === 'End') j = n - 1;
        if (j < 0) return;
        e.preventDefault();
        move(items[j]);
      });
      el.addEventListener('focus', () => { items.forEach((o) => { o.tabIndex = o === el ? 0 : -1; }); });
    }
  }
  roving(linkItems);
  for (const p of pkts) roving([...p.pkt.querySelectorAll('.pkt__item')]);
  // The rows are focusable in the markup, so focus can land here before mount. Replay it so the highlight shows.
  const early = document.activeElement;
  if (early && section.contains(early) && early.matches('.sys-link, .pkt__item')) {
    early.dispatchEvent(new FocusEvent('focus'));
    early.dispatchEvent(new FocusEvent('focusin', { bubbles: true }));
  }

  for (const [id, n] of Object.entries(nodes)) {
    n.addEventListener('pointerenter', (e) => { if (e.pointerType === 'mouse') nodeFocus(id); });
    n.addEventListener('pointerleave', () => focusLinks(null, []));
  }

  // == simulation ==
  const fw = await loadFirmwareSim(ctx);
  if (!fw?.createFirmwareSim) return () => cleanups.forEach((f) => f());

  const routeLen = fw.EXAMPLE_ROUTE.length;
  const routeBytes = 6 + 9 * routeLen;
  const lines = [];
  let sentRoute = false;
  let lastPose = null;
  let lastText = 0;

  function onEvent(e, s) {
    if (e.type === 'reset') {
      sentRoute = false;
      setLive('phone', `Route ready, ${routeLen} commands`);
      setLive('esp', lastPose ? `Pose #${pad(lastPose.sequence, 5)} ok` : 'Listening');
      active('phone', true);
      // The app posts the route, the ESP32 forwards it, then the AVR leaves WAITING.
      sendPulse('wifi', () => {
        hot('esp');
        setLive('phone', `Sent ${routeLen} commands`);
        setLive('esp', `Forwarded ${routeBytes} B`);
        sendPulse('uart-tx', () => hot('avr'));
      });
    } else if (e.type === 'route') {
      sentRoute = true;
      active('phone', false);
    } else if (e.type === 'state') {
      sendPulse('spi', () => {
        hot('lcd');
        setLive('lcd', nodes.lcd.clientWidth < 190 ? LCD_NAMES[e.op] : `Showing ${LCD_NAMES[e.op]}`);
      });
    } else if (e.type === 'telemetry') {
      const bytes = e.bytes;
      const d = fw.decodePose(bytes);
      sendPulse('uart-rx', () => {
        lastPose = d;
        if (sentRoute) setLive('esp', `Pose #${pad(d.sequence, 5)} ok`);
        active('esp', true);
        active('web', true);
        setLive('web', nodes.web.clientWidth < 240 ? `x ${d.x.toFixed(1)}  y ${d.y.toFixed(1)}` : `x ${d.x.toFixed(1)}  y ${d.y.toFixed(1)}  hdg ${d.heading.toFixed(2)}`);
        okEl.textContent = d.checksumOk ? `XOR ${hex(bytes[33])} ok` : 'XOR bad';
        pushLine(d);
        showPosePacket(bytes, d);
      });
    }
  }

  function pushLine(d) {
    const g = d.goal ? `g${String(d.goalIndex).padEnd(2)}` : 'g--';
    const narrow = consoleEl.clientWidth < 420;
    const hdg = narrow ? '' : `hdg ${d.heading.toFixed(3).padStart(6)}  `;
    const txt = `#${pad(d.sequence, 5)}  x ${d.x.toFixed(2).padStart(6)}  y ${d.y.toFixed(2).padStart(6)}  ${hdg}${g}  `;
    const li = document.createElement('li');
    li.textContent = txt;
    const op = document.createElement('span');
    op.className = 'sys-op';
    op.style.setProperty('--op-color', OP_COLORS[d.op]);
    op.textContent = OPS[d.op];
    li.append(op);
    placeholder.remove();
    consoleEl.prepend(li);
    lines.unshift(li);
    while (lines.length > 9) lines.pop().remove();
  }

  const sim = fw.createFirmwareSim({ onEvent });
  consoleEl.textContent = '';
  const placeholder = document.createElement('li');
  placeholder.className = 'sys-console__wait';
  placeholder.textContent = 'Waiting for the first pose packet';
  consoleEl.append(placeholder);

  function updateText(force) {
    const s = sim.state;
    const now = performance.now();
    if (!force && now - lastText < 120) return;
    lastText = now;
    const cmd = s.cmd ? s.cmd.index + 1 : Math.min(s.next, routeLen);
    const t = (s.timeCs / 100).toFixed(1).padStart(4);
    const what = s.op === 0 ? (s.ended ? 'route done' : 'waiting for a route') : `command ${cmd} of ${routeLen}`;
    statusEl.textContent = `t ${t} s · ${OPS[s.op]} · ${what}`;
    const compact = nodes.avr.clientWidth < 190;
    setLive('avr', s.op === 0 ? 'WAITING' : `${OPS[s.op]} · ${compact ? '' : 'cmd '}${cmd}/${routeLen}`);
    active('avr', true);
    active('lcd', true);
    setLive('drv', compact ? `Duty ${s.duty[0]} / ${s.duty[1]}` : `Duty ${s.duty[0]} / ${s.duty[1]} of 255`);
    const motW = nodes.mot.clientWidth;
    setLive('mot', motW < 175 ? `${s.counts[0]} / ${s.counts[1]} counts` : compact ? `${s.counts[0]} / ${s.counts[1]} per tick` : `${s.counts[0]} / ${s.counts[1]} counts per tick`);
    active('drv', s.duty[0] + s.duty[1] > 0);
    active('mot', s.counts[0] !== 0 || s.counts[1] !== 0);
  }

  function updateFlows(dt) {
    const s = sim.state;
    const duty = (s.duty[0] + s.duty[1]) / 2;
    const counts = (Math.abs(s.counts[0]) + Math.abs(s.counts[1])) / 2;
    const targets = { pwm: duty, power: duty, enc: counts * 12, poll: lastPose ? 30 : 0 };
    for (const [id, v] of Object.entries(targets)) {
      const w = wires[id];
      w.flowTarget = v;
      w.flowRate += (v - w.flowRate) * Math.min(1, dt * 4);
      w.offset -= (8 + w.flowRate * 1.1) * dt * (v > 0 ? 1 : 0.15);
      w.flow.style.strokeDashoffset = w.offset.toFixed(1);
      const o = v > 0 ? 0.95 : 0.18;
      if (w.flowOpacity !== o) {
        w.flowOpacity = o;
        w.flow.style.opacity = o;
      }
    }
  }

  function updatePulses(dt) {
    for (const w of Object.values(wires)) {
      // Oldest first, so pulses that land in the same frame arrive in the order they were sent.
      for (let i = 0; i < w.active.length; i++) {
        const a = w.active[i];
        a.t += (dt * 1000) / a.dur;
        const t = Math.min(1, a.t);
        const e = t < 0.5 ? 2 * t * t : 1 - Math.pow(-2 * t + 2, 2) / 2;
        const travel = e * (w.len + a.seg);
        a.p.path.style.strokeDashoffset = (a.seg - travel).toFixed(1);
        a.p.path.style.opacity = 1;
        const headAt = Math.min(w.len, travel);
        const pt = w.base.getPointAtLength(headAt);
        a.p.head.setAttribute('cx', pt.x.toFixed(1));
        a.p.head.setAttribute('cy', pt.y.toFixed(1));
        a.p.head.style.opacity = travel > w.len ? Math.max(0, 1 - (travel - w.len) / a.seg) : 1;
        if (!a.arrived && travel >= w.len) {
          a.arrived = true;
          a.onArrive?.();
        }
        if (a.t >= 1) {
          a.p.busy = false;
          a.p.path.style.opacity = 0;
          a.p.head.style.opacity = 0;
          w.active.splice(i, 1);
          i--;
        }
      }
    }
  }

  // Reduced motion: jump to the same moment as the static packet and draw one still frame.
  function stillFrame() {
    sim.reset();
    for (let i = 0; i < 6000; i++) {
      sim.tick();
      const s = sim.state;
      if (s.op === 2 && s.cmd && s.cmd.index === 5 && lastPose && lastPose.goalIndex === 5) break;
      for (const w of Object.values(wires)) for (const a of w.active.splice(0)) { a.p.busy = false; a.onArrive?.(); }
    }
    for (const w of Object.values(wires)) for (const a of w.active.splice(0)) { a.p.busy = false; a.onArrive?.(); a.p.path.style.opacity = 0; a.p.head.style.opacity = 0; }
    updateFlows(0.016);
    updateText(true);
  }

  let playing = !ctx.reducedMotion;
  let visible = false;
  let raf = 0;
  let last = 0;
  function frame(now) {
    raf = 0;
    const dt = Math.min(0.05, (now - last) / 1000 || 0.016);
    last = now;
    sim.advance(dt * 1000);
    updatePulses(dt);
    updateFlows(dt);
    updateText();
    if (playing && visible) raf = requestAnimationFrame(frame);
  }
  function kick() {
    if (playing && visible && !raf) {
      last = performance.now();
      raf = requestAnimationFrame(frame);
    }
  }
  function setPlaying(p) {
    playing = p;
    playBtn.dataset.state = p ? 'playing' : 'paused';
    playLabel.textContent = p ? 'Pause' : 'Play';
    playBtn.setAttribute('aria-label', p ? 'Pause the simulation' : 'Play the simulation');
    if (p) kick();
  }
  playBtn.hidden = false;
  playBtn.addEventListener('click', () => setPlaying(!playing));

  const io = new IntersectionObserver((entries) => {
    for (const en of entries) en.target._sysVisible = en.isIntersecting;
    visible = [...observed].some((el) => el._sysVisible);
    kick();
  }, { rootMargin: '10% 0px' });
  const observed = new Set([figure, posePkt?.pkt].filter(Boolean));
  observed.forEach((el) => io.observe(el));
  cleanups.push(() => io.disconnect());

  section.classList.add('is-sim');
  section.querySelectorAll('[data-pkt-live]').forEach((el) => { el.hidden = false; el.classList.remove('is-reserved'); });
  if (ctx.reducedMotion) {
    stillFrame();
    setPlaying(false);
  } else {
    sim.reset();
    updateText(true);
    setPlaying(true);
  }

  return () => {
    cancelAnimationFrame(raf);
    cleanups.forEach((f) => f());
  };
}
