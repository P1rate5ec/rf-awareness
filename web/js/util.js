// Small shared helpers: DOM building, formatting, colours, geodesy.
// @ts-check

/**
 * Create an element. No innerHTML anywhere in the dashboard: text always goes in as text.
 * @param {string} tag
 * @param {Record<string, any>|null} [attrs] `class`, `text`, `on<event>` handlers, `dataset`, or attributes
 * @param {...(Node|string|null|undefined|false)} kids
 * @returns {HTMLElement}
 */
export function h(tag, attrs, ...kids) {
  const el = document.createElement(tag);
  if (attrs) {
    for (const [k, v] of Object.entries(attrs)) {
      if (v === null || v === undefined || v === false) continue;
      if (k === 'class') el.className = v;
      else if (k === 'text') el.textContent = String(v);
      else if (k === 'dataset') Object.assign(el.dataset, v);
      else if (k.startsWith('on') && typeof v === 'function') el.addEventListener(k.slice(2), v);
      else if (v === true) el.setAttribute(k, '');
      else el.setAttribute(k, String(v));
    }
  }
  for (const kid of kids) {
    if (kid === null || kid === undefined || kid === false) continue;
    el.append(kid);
  }
  return el;
}

/** @param {string} id @returns {any} */
export const $ = (id) => document.getElementById(id);

/** @param {HTMLElement} el */
export function clear(el) { while (el.firstChild) el.removeChild(el.firstChild); }

export const STATUSES = ['good', 'warn', 'bad', 'unknown', 'off'];
/** @param {any} s */
export const normStatus = (s) => (STATUSES.includes(s) ? s : 'unknown');

/** Status colours used on the map and canvases (theme independent, checked on both basemaps). */
export const STATUS_COLOR = { good: '#2fbf71', warn: '#f2a93b', bad: '#ef5350', unknown: '#9aa5b5', off: '#5d6878' };

const KIND_COLOR = {
  drone: '#4cc9f0', node: '#b197fc', interferer: '#ff7b72', track: '#ffd166', station: '#7bd389',
  satellite: '#f4a261', planet: '#e9c46a', gateway: '#5eead4', star: '#ffe08a', vehicle: '#4cc9f0',
};
const EXTRA = ['#f78fb3', '#9ad0f5', '#c3e88d', '#d4a5ff', '#ffb86b', '#80cbc4'];
/** Stable colour for any kind or module name, known or not. @param {string} kind */
export function kindColor(kind) {
  if (KIND_COLOR[kind]) return KIND_COLOR[kind];
  let x = 0;
  for (let i = 0; i < kind.length; i++) x = (x * 31 + kind.charCodeAt(i)) >>> 0;
  return EXTRA[x % EXTRA.length];
}

/** "snr_db" -> "Snr db"; keeps ids readable without a dictionary. @param {string} k */
export function human(k) {
  const s = String(k).replace(/[_-]+/g, ' ').trim();
  return s.charAt(0).toUpperCase() + s.slice(1);
}

/** Unit guessed from a snake_case suffix, e.g. rssi_dbm -> dBm. @param {string} key */
export function unitOf(key) {
  const m = /_(dbm|dbhz|dbi|db|pct|ms|s|m|km|mps|hz|khz|mhz|ghz|bps|kbps|au|deg|g|kg|w|v|a|mah|wh|c|n|min|rpm|mm|in|ohm|mohm|cad)$/i.exec(key);
  if (!m) return '';
  const u = m[1].toLowerCase();
  return { dbm: 'dBm', dbhz: 'dB-Hz', dbi: 'dBi', db: 'dB', pct: '%', mps: 'm/s', hz: 'Hz', khz: 'kHz', mhz: 'MHz', ghz: 'GHz',
    bps: 'bit/s', kbps: 'kbit/s', au: 'AU', deg: '°', w: 'W', v: 'V', a: 'A', mah: 'mAh', wh: 'Wh', c: '°C', n: 'N',
    ohm: 'Ω', mohm: 'mΩ', cad: 'CAD' }[u] || u;
}

/**
 * Display name and unit for a snake_case key: "hover_power_w" -> { name: "Hover power", unit: "W" }.
 * @param {string} key
 */
export function splitUnit(key) {
  const unit = unitOf(key);
  return { name: human(unit ? key.replace(/_[a-z0-9]+$/i, '') : key), unit };
}

/** @param {any} v */
export function fmtNum(v) {
  if (typeof v !== 'number' || !Number.isFinite(v)) return String(v);
  const a = Math.abs(v);
  if (Number.isInteger(v) && a < 1e9) return v.toLocaleString('en-CA');
  if (a >= 1e6 || (a > 0 && a < 1e-3)) return v.toExponential(2);
  if (a >= 1000) return v.toLocaleString('en-CA', { maximumFractionDigits: 0 });
  if (a >= 100) return v.toFixed(1);
  if (a >= 1) return v.toFixed(2).replace(/\.?0+$/, '');
  return v.toFixed(3).replace(/\.?0+$/, '');
}

/** Any JSON value as short display text. @param {any} v */
export function fmtVal(v) {
  if (v === null || v === undefined) return '–';
  if (typeof v === 'number') return fmtNum(v);
  if (typeof v === 'boolean') return v ? 'yes' : 'no';
  if (typeof v === 'string') return v;
  if (Array.isArray(v) && v.every((x) => typeof x !== 'object')) return v.map(fmtVal).join(', ');
  try { return JSON.stringify(v); } catch { return String(v); }
}

/** @param {number} ms */
export function fmtClock(ms) {
  if (!Number.isFinite(ms)) return '–';
  const s = Math.max(0, Math.floor(ms / 1000));
  const hh = Math.floor(s / 3600), mm = Math.floor((s % 3600) / 60), ss = s % 60;
  const p = (/** @type {number} */ n) => String(n).padStart(2, '0');
  return hh > 0 ? `${hh}:${p(mm)}:${p(ss)}` : `${mm}:${p(ss)}`;
}

/** @param {number} s seconds */
export function fmtDelay(s) {
  if (!Number.isFinite(s)) return '–';
  if (s < 1e-3) return `${(s * 1e6).toFixed(0)} µs`;
  if (s < 1) return `${(s * 1e3).toFixed(1)} ms`;
  if (s < 120) return `${s.toFixed(1)} s`;
  if (s < 7200) return `${(s / 60).toFixed(1)} min`;
  return `${(s / 3600).toFixed(2)} h`;
}

/** The one number that best summarises a link, by a fixed preference order. @param {Record<string, any>|undefined} metrics */
export function mainMetric(metrics) {
  if (!metrics) return null;
  const pref = ['score', 'snr_db', 'cn0_dbhz', 'margin_db', 'rssi_dbm', 'lq_pct', 'loss_pct', 'delay_s', 'rtt_s'];
  for (const k of pref) if (typeof metrics[k] === 'number') return { key: k, value: metrics[k] };
  for (const [k, v] of Object.entries(metrics)) if (typeof v === 'number') return { key: k, value: v };
  return null;
}

/** @param {{key: string, value: number}|null} m */
export function metricLabel(m) {
  if (!m) return '';
  if (m.key === 'delay_s' || m.key === 'rtt_s') return fmtDelay(m.value);
  if (m.key === 'score') return `score ${Math.round(m.value)}`;
  const u = unitOf(m.key);
  return `${fmtNum(Math.round(m.value * 10) / 10)}${u ? ' ' + u : ''}`;
}

const RAD = Math.PI / 180;
/** Great-circle distance in metres (spherical Earth, enough for drawing decisions). */
export function haversine(lat1, lon1, lat2, lon2) {
  const dLat = (lat2 - lat1) * RAD, dLon = (lon2 - lon1) * RAD;
  const a = Math.sin(dLat / 2) ** 2 + Math.cos(lat1 * RAD) * Math.cos(lat2 * RAD) * Math.sin(dLon / 2) ** 2;
  return 2 * 6371008.8 * Math.asin(Math.min(1, Math.sqrt(a)));
}

/**
 * Points along the great circle between two positions as [lon, lat]. Longitudes are
 * unwrapped (may pass ±180) so the line never jumps across the map.
 * @returns {number[][]}
 */
export function greatCircle(lat1, lon1, lat2, lon2, n) {
  const p1 = lat1 * RAD, l1 = lon1 * RAD, p2 = lat2 * RAD, l2 = lon2 * RAD;
  const d = 2 * Math.asin(Math.min(1, Math.sqrt(Math.sin((p2 - p1) / 2) ** 2 + Math.cos(p1) * Math.cos(p2) * Math.sin((l2 - l1) / 2) ** 2)));
  if (d < 1e-9 || Math.abs(d - Math.PI) < 1e-6) return [[lon1, lat1], [lon2, lat2]];
  const out = [];
  let prev = lon1;
  for (let i = 0; i <= n; i++) {
    const f = i / n;
    const A = Math.sin((1 - f) * d) / Math.sin(d), B = Math.sin(f * d) / Math.sin(d);
    const x = A * Math.cos(p1) * Math.cos(l1) + B * Math.cos(p2) * Math.cos(l2);
    const y = A * Math.cos(p1) * Math.sin(l1) + B * Math.cos(p2) * Math.sin(l2);
    const z = A * Math.sin(p1) + B * Math.sin(p2);
    let lon = Math.atan2(y, x) / RAD;
    const lat = Math.atan2(z, Math.sqrt(x * x + y * y)) / RAD;
    while (lon - prev > 180) lon -= 360;
    while (lon - prev < -180) lon += 360;
    prev = lon;
    out.push([lon, lat]);
  }
  return out;
}

/** Run `fn` at most once per `ms`, always with the latest call (trailing edge kept). */
export function throttle(fn, ms) {
  let last = 0, timer = 0;
  return () => {
    const now = performance.now();
    if (now - last >= ms) { last = now; fn(); return; }
    if (!timer) timer = window.setTimeout(() => { timer = 0; last = performance.now(); fn(); }, ms - (now - last));
  };
}

/** Wire a WAI-ARIA tablist: click and arrow keys. @param {HTMLElement} list @param {(id: string) => void} [onChange] */
export function tablist(list, onChange) {
  const tabs = /** @type {HTMLElement[]} */ ([...list.querySelectorAll('[role="tab"]')]);
  const select = (/** @type {HTMLElement} */ tab, focus = false) => {
    for (const t of tabs) {
      const on = t === tab;
      t.setAttribute('aria-selected', String(on));
      t.tabIndex = on ? 0 : -1;
      const panel = document.getElementById(t.getAttribute('aria-controls') || '');
      if (panel) panel.hidden = !on;
    }
    if (focus) tab.focus();
    if (onChange) onChange(tab.id);
  };
  for (const t of tabs) t.addEventListener('click', () => select(t));
  list.addEventListener('keydown', (e) => {
    const i = tabs.indexOf(/** @type {HTMLElement} */ (document.activeElement));
    if (i < 0) return;
    const k = /** @type {KeyboardEvent} */ (e).key;
    const j = k === 'ArrowRight' ? (i + 1) % tabs.length : k === 'ArrowLeft' ? (i + tabs.length - 1) % tabs.length : k === 'Home' ? 0 : k === 'End' ? tabs.length - 1 : -1;
    if (j >= 0) { e.preventDefault(); select(tabs[j], true); }
  });
  return { select: (/** @type {string} */ id) => { const t = tabs.find((x) => x.id === id); if (t) select(t); } };
}
