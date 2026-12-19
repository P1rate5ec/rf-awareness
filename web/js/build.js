// "Build" tab: drone build configurator on top of GET /api/build/catalog and
// POST /api/build/evaluate. The exact JSON comes from the drone-build crate, so this code
// assumes little: any top-level array of parts is a class, and the answer is rendered by
// shape (numbers become cards, number maps become bars, tables of numbers become lines).
// Without the server the tab says so. It never shows made-up numbers.
// @ts-check
import { h, clear, fmtVal, fmtNum, human, splitUnit } from './util.js';
import { drawLines, drawBars } from './charts.js';

const REQUIRED = new Set(['frame', 'motor', 'propeller', 'esc', 'battery', 'flight_controller']);
const LINE_COLORS = ['#4cc9f0', '#f2a93b', '#b197fc', '#2fbf71'];

const singular = (/** @type {string} */ k) => k.replace(/ies$/, 'y').replace(/(s|x|ch|sh)es$/, '$1').replace(/s$/, '');
const partId = (/** @type {any} */ p) => String(p.id ?? p.sku ?? p.key ?? p.name ?? '');
const partName = (/** @type {any} */ p) => String(p.name ?? p.title ?? p.label ?? partId(p));
const withUnit = (/** @type {string} */ k) => { const su = splitUnit(k); return su.unit ? `${su.name} (${su.unit})` : su.name; };
const isObj = (/** @type {any} */ v) => v !== null && typeof v === 'object' && !Array.isArray(v);

/** Catalogue in any of three shapes -> [{key, parts}]. @param {any} cat */
function classesOf(cat) {
  /** @type {{key: string, parts: any[]}[]} */ const out = [];
  if (!isObj(cat)) return out;
  if (Array.isArray(cat.classes)) {
    for (const c of cat.classes) { const parts = c.parts || c.items || c.options; if (Array.isArray(parts)) out.push({ key: String(c.id ?? c.class ?? c.name ?? 'part'), parts }); }
  } else if (Array.isArray(cat.parts)) {
    /** @type {Map<string, any[]>} */ const by = new Map();
    for (const p of cat.parts) { const k = String(p.class ?? p.category ?? p.kind ?? p.type ?? 'part'); if (!by.has(k)) by.set(k, []); /** @type {any[]} */ (by.get(k)).push(p); }
    for (const [key, parts] of by) out.push({ key, parts });
  } else {
    for (const [key, v] of Object.entries(cat)) if (Array.isArray(v) && v.length && v.every(isObj)) out.push({ key, parts: v });
  }
  return out;
}

/** @param {HTMLElement} host */
export function initBuild(host) {
  let started = false;
  /** @type {AbortController|null} */ let pending = null;
  let timer = 0;

  function needsServer(detail) {
    clear(host);
    host.append(h('div', { class: 'state' },
      h('h2', { text: 'The build configurator needs the server' }),
      h('p', { text: 'Parts, weights and the flight calculations live in the simulation server, so nothing is shown here without it. No placeholder numbers are made up.' }),
      h('p', null, 'Start it with ', h('code', { text: 'sim serve' }), ' and open this page from the address it prints.'),
      h('p', { class: 'hint', text: detail }),
      h('button', { type: 'button', class: 'btn', onclick: () => { started = false; show(); } }, 'Try again')));
  }

  async function show() {
    if (started) return;
    started = true;
    clear(host);
    host.append(h('p', { class: 'empty', text: 'Loading the parts catalogue…' }));
    if (!/^https?:$/.test(location.protocol)) { needsServer('This page was opened as a file, so there is no server to ask.'); return; }
    let cat;
    try {
      const r = await fetch('/api/build/catalog', { headers: { accept: 'application/json' } });
      if (!r.ok) throw new Error(`GET /api/build/catalog answered HTTP ${r.status}`);
      cat = await r.json();
    } catch (err) { needsServer(String(err && /** @type {any} */ (err).message || err)); return; }
    const classes = classesOf(cat);
    if (!classes.length) { needsServer('The catalogue came back, but no part lists were found in it.'); return; }
    form(cat, classes);
  }

  function form(cat, classes) {
    clear(host);
    const defaults = cat.default_selection || cat.defaults || cat.example || {};
    const byKey = new Map(classes.map((c) => [c.key, c]));
    const hasRadioSet = byKey.has('radios') && byKey.has('antennas');
    /** @type {(() => void)[]} writers that put their value into the selection */
    const writers = [];
    /** @type {Record<string, any>} */ let selection = {};
    const formEl = h('form', { class: 'build-form', novalidate: true, onsubmit: (/** @type {Event} */ e) => e.preventDefault() });
    const out = h('div', { class: 'build-out', 'aria-live': 'polite' });

    const optionList = (/** @type {any[]} */ parts, /** @type {boolean} */ none) => {
      const opts = [];
      if (none) opts.push(h('option', { value: '', text: 'None' }));
      for (const p of parts) opts.push(h('option', { value: partId(p), text: partName(p) }));
      return opts;
    };
    const note = (/** @type {any} */ p) => {
      if (!p) return '';
      const bits = [];
      for (const [k, v] of Object.entries(p)) {
        if (['id', 'name', 'source', 'as_of', 'note', 'verified'].includes(k) || v === null || typeof v === 'object') continue;
        const su = splitUnit(k);
        bits.push(`${su.name.toLowerCase()} ${fmtVal(v)}${typeof v === 'number' && su.unit ? ' ' + su.unit : ''}`);
        if (bits.length >= 5) break;
      }
      if (p.verified === false) bits.push('not verified');
      return bits.join(' · ');
    };

    formEl.append(h('h2', { text: 'Parts' }));
    for (const c of classes) {
      if (hasRadioSet && (c.key === 'radios' || c.key === 'antennas')) continue;
      const field = singular(c.key);
      if (c.key === 'payloads') {
        const boxes = c.parts.map((p) => /** @type {HTMLInputElement} */ (h('input', { type: 'checkbox', value: partId(p) })));
        const wrap = h('fieldset', { class: 'field-block' }, h('legend', { text: 'Payloads' }));
        boxes.forEach((b, i) => { if (Array.isArray(defaults.payloads) && defaults.payloads.includes(b.value)) b.checked = true; wrap.append(h('label', { class: 'check' }, b, h('span', { text: partName(c.parts[i]) }))); });
        formEl.append(wrap);
        writers.push(() => { selection.payloads = boxes.filter((b) => b.checked).map((b) => b.value); });
        continue;
      }
      const sel = /** @type {HTMLSelectElement} */ (h('select', null, ...optionList(c.parts, !REQUIRED.has(field))));
      if (typeof defaults[field] === 'string') sel.value = defaults[field];
      const n = h('div', { class: 'part-note' });
      const upd = () => { n.textContent = note(c.parts.find((p) => partId(p) === sel.value)); };
      sel.addEventListener('change', upd); upd();
      formEl.append(h('label', null, human(field), sel, n));
      writers.push(() => { if (sel.value) selection[field] = sel.value; else if (!REQUIRED.has(field)) selection[field] = null; });
      if (c.key === 'batteries') {
        const cnt = /** @type {HTMLInputElement} */ (h('input', { type: 'number', min: 1, max: 8, step: 1, value: defaults.battery_count || 1 }));
        formEl.append(h('label', null, 'Battery count', cnt));
        writers.push(() => { selection.battery_count = Math.max(1, Math.round(Number(cnt.value) || 1)); });
      }
    }
    if (hasRadioSet) {
      const radios = /** @type {any} */ (byKey.get('radios')).parts, ants = /** @type {any} */ (byKey.get('antennas')).parts;
      formEl.append(h('h2', { text: 'Radios' }));
      /** @type {(() => any|null)[]} */ const slots = [];
      for (let s = 0; s < 2; s++) {
        const d = (Array.isArray(defaults.radios) && defaults.radios[s]) || {};
        const radio = /** @type {HTMLSelectElement} */ (h('select', null, ...optionList(radios, true)));
        const mode = /** @type {HTMLSelectElement} */ (h('select'));
        const va = /** @type {HTMLSelectElement} */ (h('select', null, ...optionList(ants, false)));
        const ga = /** @type {HTMLSelectElement} */ (h('select', null, ...optionList(ants, false)));
        if (d.radio) radio.value = d.radio; else if (s === 0 && radios[0]) radio.value = partId(radios[0]);
        if (d.vehicle_antenna) va.value = d.vehicle_antenna;
        if (d.ground_antenna) ga.value = d.ground_antenna;
        const fillModes = () => {
          const r = radios.find((/** @type {any} */ p) => partId(p) === radio.value);
          clear(mode);
          mode.append(h('option', { value: '', text: 'Default mode' }));
          for (const m of (r && Array.isArray(r.modes) ? r.modes : [])) mode.append(h('option', { value: String(m.name ?? m.id ?? m), text: String(m.name ?? m.id ?? m) }));
          if (d.mode) mode.value = d.mode;
        };
        radio.addEventListener('change', fillModes); fillModes();
        formEl.append(h('label', null, `Radio ${s + 1}`, radio), h('label', null, 'Mode', mode), h('label', null, 'Vehicle antenna', va), h('label', null, 'Ground antenna', ga));
        slots.push(() => (radio.value ? { radio: radio.value, mode: mode.value || null, vehicle_antenna: va.value, ground_antenna: ga.value } : null));
      }
      writers.push(() => { selection.radios = slots.map((f) => f()).filter(Boolean); });
    }

    formEl.append(h('h2', { text: 'Conditions' }));
    const cond = [
      { key: 'temperature_c', label: 'Air temperature', unit: '°C', min: -40, max: 40, step: 1, value: 20 },
      { key: 'payload_g', label: 'Extra payload', unit: 'g', min: 0, max: 5000, step: 50, value: typeof defaults.extra_mass_g === 'number' ? defaults.extra_mass_g : 0 },
      { key: 'wind_mps', label: 'Wind', unit: 'm/s', min: 0, max: 25, step: 0.5, value: 0 },
    ].map((cdef) => {
      const input = /** @type {HTMLInputElement} */ (h('input', { type: 'range', min: cdef.min, max: cdef.max, step: cdef.step, value: cdef.value }));
      const outEl = h('output');
      const upd = () => { outEl.textContent = `${input.value} ${cdef.unit}`; };
      input.addEventListener('input', upd); upd();
      formEl.append(h('label', null, cdef.label, outEl, input));
      return { key: cdef.key, input };
    });
    if (typeof cat.price_note === 'string') formEl.append(h('p', { class: 'hint', text: cat.price_note }));

    const evaluate = () => {
      selection = { name: 'dashboard build' };
      for (const w of writers) w();
      /** @type {Record<string, number>} */ const conditions = {};
      for (const c of cond) conditions[c.key] = Number(c.input.value);
      if (pending) pending.abort();
      pending = new AbortController();
      const mine = pending;
      fetch('/api/build/evaluate', { method: 'POST', headers: { 'content-type': 'application/json', accept: 'application/json' }, body: JSON.stringify({ selection, conditions }), signal: mine.signal })
        .then(async (r) => {
          const text = await r.text();
          let data; try { data = JSON.parse(text); } catch { data = null; }
          if (!r.ok) { renderError(out, `The server could not evaluate this build (HTTP ${r.status}).`, data && (data.error || data.message) ? String(data.error || data.message) : text.slice(0, 600)); return; }
          renderResult(out, data);
        })
        .catch((err) => { if (err && err.name === 'AbortError') return; renderError(out, 'The server did not answer.', String(err && err.message || err)); });
    };
    formEl.addEventListener('input', () => { clearTimeout(timer); timer = window.setTimeout(evaluate, 180); });
    host.append(h('div', { class: 'build' }, formEl, out));
    evaluate();
  }

  return { show };
}

function renderError(out, title, detail) {
  clear(out);
  out.append(h('div', { class: 'state' }, h('h2', { text: title }), h('p', { text: detail })));
}

/** @param {HTMLElement} out @param {any} data */
function renderResult(out, data) {
  clear(out);
  if (!isObj(data)) { renderError(out, 'The answer was not a JSON object.', fmtVal(data)); return; }
  /** @type {{name: string, value: any, unit: string, key?: string}[]} */ const cards = [];
  /** @type {{title: string, draw: (c: HTMLCanvasElement) => void, legend?: string[]}[]} */ const charts = [];
  /** @type {any[]} */ let warnings = [];
  /** @type {[string, any][]} */ const raw = [];

  /** Sort one value into cards, charts or raw output by its shape. */
  const place = (/** @type {string} */ name, /** @type {any} */ v, depth = 0) => {
    if (v === null || v === undefined) return;
    if (typeof v !== 'object') { const su = typeof v === 'number' ? splitUnit(name) : { name: human(name), unit: '' }; cards.push({ name: su.name, value: v, unit: su.unit, key: name }); return; }
    if (Array.isArray(v)) {
      if (!v.length) return;
      if (v.every((x) => typeof x === 'number')) { charts.push({ title: human(name), draw: (c) => drawLines(c, [{ x: v.map((_x, i) => i), y: v }]) }); return; }
      if (v.every(isObj)) {
        const labelKey = Object.keys(v[0]).find((k) => typeof v[0][k] === 'string' && ['label', 'name', 'title', 'key'].includes(k));
        const numKeys = Object.keys(v[0]).filter((k) => v.every((r) => typeof r[k] === 'number'));
        if (labelKey && numKeys.includes('value') && 'value' in v[0] && v.length <= 12 && numKeys.length <= 2 && !('x' in v[0])) {
          // A list of {label, value, unit}: metric cards.
          for (const r of v) cards.push({ name: String(r[labelKey]), value: r.value, unit: String(r.unit || '') });
          return;
        }
        if (labelKey && numKeys.length === 1) { charts.push({ title: `${human(name)} (${human(numKeys[0])})`, draw: (c) => drawBars(c, v.map((r) => ({ label: String(r[labelKey]), value: r[numKeys[0]] }))) }); return; }
        if (numKeys.length >= 2 && v.length >= 3) {
          const xKey = numKeys.find((k) => /speed|temp|time|throttle|distance|payload|wind|range|^x$|_s$|_m$/.test(k)) || numKeys[0];
          const ys = numKeys.filter((k) => k !== xKey).slice(0, 4);
          charts.push({ title: `${human(name)} vs ${withUnit(xKey).toLowerCase()}`, legend: ys.map(withUnit),
            draw: (c) => drawLines(c, ys.map((k, i) => ({ x: v.map((r) => r[xKey]), y: v.map((r) => r[k]), color: LINE_COLORS[i] }))) });
          return;
        }
      }
      raw.push([name, v]);
      return;
    }
    const entries = Object.entries(v);
    const nums = entries.filter(([, x]) => typeof x === 'number');
    if (nums.length >= 3 && nums.length === entries.length && /breakdown|budget|by_|mass|weight|share|split/.test(name)) {
      charts.push({ title: withUnit(name), draw: (c) => drawBars(c, nums.map(([k, x]) => ({ label: human(k), value: /** @type {number} */ (x) }))) });
      return;
    }
    if (depth >= 2) { raw.push([name, v]); return; }
    for (const [k, x] of entries) place(depth === 0 && name === 'metrics' ? k : `${name === 'metrics' ? '' : name + ' '}${k}`.trim(), x, depth + 1);
  };

  for (const [k, v] of Object.entries(data)) {
    if (/^warnings?$|^notes$|^issues$|^errors$/.test(k) && Array.isArray(v)) warnings = warnings.concat(v);
    else if (k === 'metric_order') continue; // the order the server wants the metric cards in, used below
    else if (/vehicle|definition|selection|echo|report/.test(k)) raw.push([k, v]);
    else place(k, v, k === 'metrics' ? 0 : 1);
  }

  if (Array.isArray(data.metric_order)) {
    // JSON objects carry no order worth trusting, so the server may list the metric keys in reading order.
    const rank = (/** @type {{key?: string}} */ c) => { const i = data.metric_order.indexOf(c.key); return i < 0 ? data.metric_order.length : i; };
    cards.sort((a, b) => rank(a) - rank(b));
  }

  out.append(h('h2', { text: 'Warnings' }));
  const wl = h('ul', { class: 'warnings' });
  if (!warnings.length) wl.append(h('li', { class: 'ok', text: 'No warnings for this build.' }));
  for (const w of warnings) {
    const sev = isObj(w) ? String(w.severity || w.level || 'warn') : 'warn';
    const text = isObj(w) ? String(w.text || w.message || w.detail || JSON.stringify(w)) : String(w);
    wl.append(h('li', { class: /bad|error|alert|critical/.test(sev) ? 'sev-bad' : /info|note/.test(sev) ? 'sev-info' : '' , text }));
  }
  out.append(wl);

  if (cards.length) {
    out.append(h('h2', { text: 'Metrics' }));
    const grid = h('div', { class: 'metric-grid' });
    for (const c of cards) {
      grid.append(h('div', { class: 'metric' }, h('div', { class: 'name', text: c.name }),
        h('div', { class: 'value' }, typeof c.value === 'number' ? fmtNum(c.value) : fmtVal(c.value), c.unit ? h('small', { text: c.unit }) : null)));
    }
    out.append(grid);
  }
  if (charts.length) {
    out.append(h('h2', { text: 'Charts' }));
    const grid = h('div', { class: 'chart-grid' });
    out.append(grid);
    for (const ch of charts) {
      const canvas = /** @type {HTMLCanvasElement} */ (h('canvas', { role: 'img', 'aria-label': ch.title }));
      const card = h('div', { class: 'chart-card' }, h('h4', { text: ch.title }), canvas);
      if (ch.legend) {
        const lg = h('div', { class: 'hint' });
        ch.legend.forEach((name, i) => { const sw = h('i', { class: 'dot' }); sw.style.background = LINE_COLORS[i]; lg.append(sw, name + '   '); });
        card.append(lg);
      }
      grid.append(card);
      ch.draw(canvas);
    }
  }
  for (const [k, v] of raw) {
    out.append(h('details', { class: 'raw' }, h('summary', { text: human(k) }), h('pre', { text: JSON.stringify(v, null, 2) })));
  }
}
