// "Solar system" inset: entities with frame "solar" on a top-down view of the ecliptic
// plane, linear scale in AU, with the links between them listed with their delay.
// @ts-check
import { store, on, select, isSolar } from './store.js';
import { $, h, clear, kindColor, STATUS_COLOR, normStatus, fmtDelay, fmtNum, throttle } from './util.js';

export function initSolar() {
  const box = $('solar'), canvas = /** @type {HTMLCanvasElement} */ ($('solar-canvas')), list = $('solar-links');
  const toggle = $('solar-toggle'), body = $('solar-body');
  /** @type {{id: string, x: number, y: number}[]} */ let hit = [];
  let linkSig = '';

  toggle.addEventListener('click', () => {
    const open = body.hidden;
    body.hidden = !open;
    toggle.setAttribute('aria-expanded', String(open));
    toggle.textContent = open ? '–' : '+';
    toggle.title = open ? 'Collapse' : 'Expand';
    if (open) draw();
  });
  canvas.addEventListener('click', (e) => {
    const r = canvas.getBoundingClientRect(), x = e.clientX - r.left, y = e.clientY - r.top;
    let best = null, bd = 16;
    for (const p of hit) { const d = Math.hypot(p.x - x, p.y - y); if (d < bd) { bd = d; best = p; } }
    if (best) select({ type: 'entity', id: best.id });
  });

  function draw() {
    const ents = [...store.entities.values()].filter((e) => isSolar(e) && Array.isArray(e.pos_au));
    box.hidden = ents.length === 0;
    if (!ents.length || body.hidden) return;
    const css = getComputedStyle(document.documentElement);
    const text = css.getPropertyValue('--text').trim() || '#ddd', dim = css.getPropertyValue('--text-dim').trim() || '#888', border = css.getPropertyValue('--border').trim() || '#333';
    const dpr = window.devicePixelRatio || 1, w = canvas.clientWidth || 320, hgt = canvas.clientHeight || 220;
    if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(hgt * dpr)) { canvas.width = Math.round(w * dpr); canvas.height = Math.round(hgt * dpr); }
    const c = /** @type {CanvasRenderingContext2D} */ (canvas.getContext('2d'));
    c.setTransform(dpr, 0, 0, dpr, 0, 0);
    c.clearRect(0, 0, w, hgt);
    let rmax = 0.5;
    for (const e of ents) rmax = Math.max(rmax, Math.hypot(e.pos_au[0], e.pos_au[1]));
    const cx = w / 2, cy = hgt / 2, scale = (Math.min(w, hgt) / 2 - 22) / rmax;
    const px = (/** @type {number[]} */ p) => [cx + p[0] * scale, cy - p[1] * scale]; // +Y of the ecliptic frame is up

    // Orbit rings through each body, to scale.
    c.lineWidth = 1; c.strokeStyle = border;
    const rings = new Set();
    for (const e of ents) {
      const r = Math.hypot(e.pos_au[0], e.pos_au[1]);
      if (r < 0.02 || rings.has(r.toFixed(2))) continue;
      rings.add(r.toFixed(2));
      c.beginPath(); c.arc(cx, cy, r * scale, 0, 2 * Math.PI); c.stroke();
    }
    // Scale bar.
    const bar = rmax > 8 ? 5 : rmax > 1.2 ? 1 : 0.25;
    c.strokeStyle = dim; c.beginPath(); c.moveTo(10, hgt - 12); c.lineTo(10 + bar * scale, hgt - 12); c.stroke();
    c.fillStyle = dim; c.font = '10px system-ui, sans-serif'; c.textBaseline = 'bottom'; c.fillText(`${bar} AU`, 10, hgt - 15);

    const pos = new Map(ents.map((e) => [e.id, px(e.pos_au)]));
    for (const l of store.links.values()) {
      const a = pos.get(l.from), b = pos.get(l.to);
      if (!a || !b) continue;
      const sel = store.selected && store.selected.type === 'link' && store.selected.id === l.id;
      c.strokeStyle = STATUS_COLOR[normStatus(l.status)]; c.lineWidth = sel ? 3 : 1.5; c.globalAlpha = l.status === 'off' ? 0.45 : 0.9;
      c.setLineDash(l.status === 'off' ? [4, 4] : []);
      c.beginPath(); c.moveTo(a[0], a[1]); c.lineTo(b[0], b[1]); c.stroke();
    }
    c.setLineDash([]); c.globalAlpha = 1;
    hit = [];
    c.textBaseline = 'middle'; c.font = '11px system-ui, sans-serif';
    for (const e of ents) {
      const p = /** @type {number[]} */ (pos.get(e.id));
      const sel = store.selected && store.selected.type === 'entity' && store.selected.id === e.id;
      const star = e.kind === 'star', r = star ? 6 : 4.5;
      c.beginPath(); c.arc(p[0], p[1], r, 0, 2 * Math.PI);
      c.fillStyle = kindColor(e.kind || 'other'); c.fill();
      if (!star) { c.lineWidth = 2; c.strokeStyle = STATUS_COLOR[normStatus(e.status)]; c.stroke(); }
      if (sel) { c.beginPath(); c.arc(p[0], p[1], r + 5, 0, 2 * Math.PI); c.strokeStyle = '#4cc9f0'; c.lineWidth = 1.5; c.stroke(); }
      c.fillStyle = text;
      const label = e.label || e.id, tw = c.measureText(label).width;
      c.fillText(label, p[0] + r + 5 + tw > w ? p[0] - r - 5 - tw : p[0] + r + 5, p[1]);
      hit.push({ id: e.id, x: p[0], y: p[1] });
    }

    // Links that touch the solar frame, with their delay. Rebuilt only when the set changes.
    const rows = [...store.links.values()].filter((l) => { const a = store.entities.get(l.from), b = store.entities.get(l.to); return (a && isSolar(a)) || (b && isSolar(b)); });
    const sig = rows.map((l) => l.id).join('|');
    if (sig !== linkSig) {
      linkSig = sig;
      clear(list);
      for (const l of rows) {
        list.append(h('li', { dataset: { id: l.id } }, h('i', { class: 'dot' }),
          h('button', { type: 'button', title: l.id, onclick: () => select({ type: 'link', id: l.id }) }), h('span', { class: 'num' })));
      }
      list.hidden = rows.length === 0;
    }
    for (const li of /** @type {HTMLElement[]} */ ([...list.children])) {
      const l = store.links.get(li.dataset.id || '');
      if (!l) continue;
      const a = store.entities.get(l.from), b = store.entities.get(l.to);
      /** @type {HTMLElement} */ (li.children[0]).className = `dot s-${normStatus(l.status)}`;
      li.children[1].textContent = `${(a && a.label) || l.from} → ${(b && b.label) || l.to}: ${l.label || l.kind || l.id}`;
      const m = l.metrics || {};
      const d = typeof m.delay_s === 'number' ? fmtDelay(m.delay_s) : typeof m.light_time_s === 'number' ? fmtDelay(m.light_time_s) : '';
      li.children[2].textContent = [d, typeof m.range_au === 'number' ? `${fmtNum(m.range_au)} AU` : ''].filter(Boolean).join(' · ');
    }
  }

  const drawSoon = throttle(draw, 250);
  on('frame', drawSoon); on('select', draw); on('reset', drawSoon);
  return { draw };
}
