// Small time charts drawn by hand on canvas. No chart library.
// @ts-check
import { store, on } from './store.js';
import { $, h, clear, fmtNum, fmtClock, unitOf, throttle } from './util.js';

const COLORS = ['#4cc9f0', '#f2a93b', '#b197fc', '#2fbf71', '#ff7b72', '#5eead4'];
const WINDOW_MS_DEFAULT = 120000;

function themeColors() {
  const css = getComputedStyle(document.documentElement);
  return { text: css.getPropertyValue('--text').trim() || '#ddd', dim: css.getPropertyValue('--text-dim').trim() || '#888', grid: css.getPropertyValue('--border').trim() || '#333' };
}

/** Sizes a canvas for the device pixel ratio and returns a context in CSS pixels. @param {HTMLCanvasElement} canvas */
export function prep(canvas) {
  const dpr = window.devicePixelRatio || 1, w = canvas.clientWidth, hgt = canvas.clientHeight;
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(hgt * dpr)) { canvas.width = Math.round(w * dpr); canvas.height = Math.round(hgt * dpr); }
  const c = /** @type {CanvasRenderingContext2D} */ (canvas.getContext('2d'));
  c.setTransform(dpr, 0, 0, dpr, 0, 0);
  c.clearRect(0, 0, w, hgt);
  return { c, w, h: hgt };
}

/** "Nice" axis bounds around the data. */
function bounds(min, max) {
  if (!Number.isFinite(min) || !Number.isFinite(max)) return [0, 1];
  if (min === max) { const pad = Math.abs(min) * 0.1 || 1; return [min - pad, max + pad]; }
  const pad = (max - min) * 0.08;
  return [min - pad, max + pad];
}

/**
 * Line chart of one or more series. X is a number (time in ms or any quantity).
 * @param {HTMLCanvasElement} canvas
 * @param {{x: number[], y: number[], color?: string, label?: string}[]} lines
 * @param {{xFmt?: (v: number) => string, x0?: number, x1?: number, hover?: number|null, yZero?: boolean}} [o]
 */
export function drawLines(canvas, lines, o = {}) {
  const { c, w, h: hgt } = prep(canvas);
  if (!w || !hgt) return;
  const th = themeColors(), L = 40, R = 8, T = 6, B = 16;
  let x0 = o.x0 ?? Infinity, x1 = o.x1 ?? -Infinity, y0 = Infinity, y1 = -Infinity;
  for (const s of lines) for (let i = 0; i < s.x.length; i++) {
    if (o.x0 === undefined && s.x[i] < x0) x0 = s.x[i];
    if (o.x1 === undefined && s.x[i] > x1) x1 = s.x[i];
    if (s.x[i] < (o.x0 ?? -Infinity)) continue;
    if (s.y[i] < y0) y0 = s.y[i]; if (s.y[i] > y1) y1 = s.y[i];
  }
  if (o.yZero) y0 = Math.min(0, y0);
  [y0, y1] = bounds(y0, y1);
  if (!(x1 > x0)) x1 = x0 + 1;
  const X = (/** @type {number} */ v) => L + (v - x0) / (x1 - x0) * (w - L - R), Y = (/** @type {number} */ v) => T + (1 - (v - y0) / (y1 - y0)) * (hgt - T - B);
  c.font = '10px ui-monospace, Menlo, Consolas, monospace'; c.fillStyle = th.dim; c.strokeStyle = th.grid; c.lineWidth = 1;
  c.textAlign = 'right'; c.textBaseline = 'middle';
  for (let i = 0; i <= 2; i++) {
    const v = y0 + (y1 - y0) * i / 2, y = Math.round(Y(v)) + 0.5;
    c.beginPath(); c.moveTo(L, y); c.lineTo(w - R, y); c.stroke();
    c.fillText(fmtNum(Math.abs(v) >= 100 ? Math.round(v) : Math.round(v * 10) / 10), L - 4, y);
  }
  c.textBaseline = 'bottom'; c.textAlign = 'left';
  const xf = o.xFmt || fmtNum;
  c.fillText(xf(x0), L, hgt); c.textAlign = 'right'; c.fillText(xf(x1), w - R, hgt);
  c.save(); c.beginPath(); c.rect(L, 0, w - L - R, hgt - B + 1); c.clip();
  lines.forEach((s, k) => {
    c.strokeStyle = s.color || COLORS[k % COLORS.length]; c.lineWidth = 1.6; c.lineJoin = 'round';
    c.beginPath();
    let started = false;
    for (let i = 0; i < s.x.length; i++) {
      if (s.x[i] < x0 && i + 1 < s.x.length && s.x[i + 1] < x0) continue;
      const px = X(s.x[i]), py = Y(s.y[i]);
      if (started) c.lineTo(px, py); else { c.moveTo(px, py); started = true; }
    }
    c.stroke();
  });
  if (typeof o.hover === 'number' && lines[0] && lines[0].x.length) {
    const s = lines[0];
    let bi = 0, bd = Infinity;
    for (let i = 0; i < s.x.length; i++) { const d = Math.abs(X(s.x[i]) - o.hover); if (d < bd) { bd = d; bi = i; } }
    const px = X(s.x[bi]), py = Y(s.y[bi]);
    c.strokeStyle = th.dim; c.lineWidth = 1; c.beginPath(); c.moveTo(px + 0.5, T); c.lineTo(px + 0.5, hgt - B); c.stroke();
    c.fillStyle = s.color || COLORS[0]; c.beginPath(); c.arc(px, py, 3, 0, 7); c.fill();
    c.restore();
    c.fillStyle = th.text; c.textBaseline = 'top'; c.textAlign = px > w / 2 ? 'right' : 'left';
    c.fillText(`${fmtNum(s.y[bi])} @ ${xf(s.x[bi])}`, px + (px > w / 2 ? -6 : 6), T);
    return;
  }
  c.restore();
}

/**
 * Horizontal bar chart. @param {HTMLCanvasElement} canvas @param {{label: string, value: number}[]} bars
 */
export function drawBars(canvas, bars) {
  const { c, w, h: hgt } = prep(canvas);
  if (!w || !hgt || !bars.length) return;
  const th = themeColors();
  c.font = '11px system-ui, sans-serif';
  const labelW = Math.min(w * 0.42, Math.max(...bars.map((b) => c.measureText(b.label).width)) + 8);
  const max = Math.max(...bars.map((b) => Math.abs(b.value)), 1e-9), rowH = Math.min(22, (hgt - 4) / bars.length);
  c.textBaseline = 'middle';
  bars.forEach((b, i) => {
    const y = 2 + i * rowH;
    c.fillStyle = th.dim; c.textAlign = 'right';
    let label = b.label; while (label.length > 3 && c.measureText(label).width > labelW - 6) label = label.slice(0, -2);
    c.fillText(label === b.label ? label : label + '…', labelW - 4, y + rowH / 2);
    const bw = Math.max(1, Math.abs(b.value) / max * (w - labelW - 56));
    c.fillStyle = COLORS[0]; c.fillRect(labelW, y + 3, bw, rowH - 6);
    c.fillStyle = th.text; c.textAlign = 'left'; c.fillText(fmtNum(b.value), labelW + bw + 5, y + rowH / 2);
  });
}

export function initCharts() {
  const host = $('charts'), input = /** @type {HTMLInputElement} */ ($('chart-key')), datalist = $('chart-keys');
  /** @type {Map<string, {el: HTMLElement, canvas: HTMLCanvasElement, val: HTMLElement, hover: number|null}>} */
  const charts = new Map();
  let userTouched = false;
  let knownKeys = 0;

  function add(key) {
    if (charts.has(key) || !key) return;
    const canvas = /** @type {HTMLCanvasElement} */ (h('canvas', { role: 'img', 'aria-label': `Chart of ${key}` }));
    const val = h('span', { class: 'val' });
    const el = h('div', { class: 'card chart' },
      h('header', null, h('span', { class: 'key', title: key, text: key }), val,
        h('button', { type: 'button', 'aria-label': `Remove chart ${key}`, title: 'Remove', onclick: () => { userTouched = true; charts.delete(key); el.remove(); } }, '✕')),
      canvas);
    const entry = { el, canvas, val, hover: /** @type {number|null} */ (null) };
    canvas.addEventListener('mousemove', (e) => { entry.hover = e.offsetX; draw(); });
    canvas.addEventListener('mouseleave', () => { entry.hover = null; draw(); });
    charts.set(key, entry);
    host.append(el);
  }

  function defaults() {
    if (userTouched || charts.size >= 4) return;
    const keys = [...store.series.keys()];
    // Link scores first, then SNR, then whatever exists.
    const pick = [...keys.filter((k) => /\/score$/.test(k)), ...keys.filter((k) => /snr_db$/.test(k)), ...keys];
    for (const k of pick) { if (charts.size >= 4) break; add(k); }
  }

  function draw() {
    if (host.closest('[hidden]')) return;
    const now = store.frame ? store.frame.t_ms : 0;
    for (const [key, ch] of charts) {
      const s = store.series.get(key);
      if (!s || !s.t.length) { ch.val.textContent = '–'; drawLines(ch.canvas, [], { x0: 0, x1: 1 }); continue; }
      const last = s.v[s.v.length - 1], u = unitOf(key);
      ch.val.textContent = `${fmtNum(last)}${u ? ' ' + u : ''}`;
      const x1 = Math.max(now, s.t[s.t.length - 1]), x0 = Math.max(s.t[0], x1 - WINDOW_MS_DEFAULT);
      drawLines(ch.canvas, [{ x: s.t, y: s.v }], { x0, x1: Math.max(x1, x0 + 1000), xFmt: fmtClock, hover: ch.hover });
    }
  }

  function syncKeys() {
    if (store.series.size === knownKeys) return;
    knownKeys = store.series.size;
    clear(datalist);
    for (const k of [...store.series.keys()].sort()) datalist.append(h('option', { value: k }));
    defaults();
  }

  const addFromInput = () => {
    const k = input.value.trim();
    if (!k) return;
    if (!store.series.has(k)) { input.setCustomValidity('No series with that key yet'); input.reportValidity(); return; }
    input.setCustomValidity(''); userTouched = true; add(k); input.value = ''; draw();
  };
  $('chart-add').addEventListener('click', addFromInput);
  input.addEventListener('keydown', (e) => { if (e.key === 'Enter') addFromInput(); });
  input.addEventListener('input', () => input.setCustomValidity(''));

  const drawSoon = throttle(draw, 200);
  on('frame', () => { syncKeys(); drawSoon(); });
  on('reset', () => { knownKeys = -1; });
  // Another scenario has other series: its charts start again from the defaults.
  let scenario = store.meta.scenario;
  on('meta', (/** @type {{scenario?: string}} */ meta) => {
    if (meta.scenario === scenario) return;
    scenario = meta.scenario;
    for (const ch of charts.values()) ch.el.remove();
    charts.clear(); userTouched = false; knownKeys = -1;
  });
  return { draw, add: (/** @type {string} */ k) => { userTouched = true; add(k); draw(); } };
}
