// DOM views fed by frames: counters, module panels, event log and the inspector.
// All of them are throttled: the map moves every frame, text a few times a second.
// @ts-check
import { store, on, select, emit, isSolar } from './store.js';
import { $, h, clear, fmtVal, fmtNum, fmtClock, human, splitUnit, normStatus, mainMetric, metricLabel, throttle } from './util.js';

function moduleTitle(name) {
  const m = (store.meta.modules || []).find((x) => x.name === name);
  return (m && m.title) || name || 'Other';
}

/** Label and value text for a free-form key: the unit moves from the name to the value. @returns {[string, string]} */
function kv(key, v) {
  if (typeof v !== 'number') return [human(key), fmtVal(v)];
  const { name, unit } = splitUnit(key);
  return [name, fmtVal(v) + (unit ? ' ' + unit : '')];
}

// ---- Counters ----------------------------------------------------------------------
export function initCounters() {
  const host = $('counters');
  /** @type {Map<string, HTMLElement>} */ const cells = new Map();
  const render = () => {
    const c = (store.frame && store.frame.counters) || {};
    const keys = Object.keys(c);
    if (keys.length !== cells.size || keys.some((k) => !cells.has(k))) {
      clear(host); cells.clear();
      for (const k of keys) { const b = h('b'); cells.set(k, b); host.append(h('div', { class: 'counter', title: k }, b, h('span', { text: human(k) }))); }
    }
    for (const k of keys) /** @type {HTMLElement} */ (cells.get(k)).textContent = fmtVal(c[k]);
  };
  on('frame', throttle(render, 300));
}

// ---- Panels --------------------------------------------------------------------------
export function initPanels() {
  const host = $('pane-panels');
  let sig = '';
  /** @type {HTMLElement[][]} value cells by panel and row */ let cells = [];
  const render = () => {
    if (host.hidden) return;
    const panels = (store.frame && store.frame.panels) || [];
    const order = panels.map((p, i) => ({ p, i })).sort((a, b) => String(a.p.module).localeCompare(String(b.p.module)) || a.i - b.i);
    const s = order.map(({ p }) => `${p.module}|${p.title}|${(p.rows || []).map((r) => r.label).join(',')}`).join(';');
    if (s !== sig) {
      // Structure changed: rebuild. Otherwise only the value cells are touched.
      sig = s; clear(host); cells = [];
      if (!panels.length) host.append(h('p', { class: 'empty', text: 'No panels in this run yet.' }));
      let lastModule = null;
      for (const { p } of order) {
        if (p.module !== lastModule) {
          lastModule = p.module;
          host.append(h('div', { class: 'group-title', text: moduleTitle(p.module || '') }));
        }
        const row = [];
        const table = h('table', { class: 'kv' });
        for (const r of p.rows || []) {
          const td = h('td');
          row.push(td);
          table.append(h('tr', null, h('th', { scope: 'row', text: r.label }), td));
        }
        cells.push(row);
        host.append(h('div', { class: 'card' }, h('h4', { text: p.title || 'Panel' }), table));
      }
    }
    order.forEach(({ p }, i) => (p.rows || []).forEach((r, j) => {
      const td = cells[i] && cells[i][j];
      if (!td) return;
      const text = fmtVal(r.value), cls = `t-${normStatus(r.status)}`;
      if (td.dataset.v !== text + '|' + cls) {
        td.dataset.v = text + '|' + cls;
        clear(td);
        td.append(h('span', { class: cls, text }));
        if (r.unit) td.append(h('span', { class: 'unit', text: r.unit }));
      }
    }));
  };
  on('frame', throttle(render, 300));
  on('reset', () => { sig = ''; });
  return { render };
}

// ---- Events ----------------------------------------------------------------------------
/** @param {{flyTo: (lat: number, lon: number) => void}} hooks */
export function initEvents(hooks) {
  const list = $('events-list'), count = $('events-count');
  const sevOn = { info: true, warn: true, alert: true };
  let drawn = 0; // how many of store.events are in the DOM
  let pinnedTop = true;
  const MAX_ROWS = 300;

  const row = (/** @type {import('./store.js').SimEvent} */ ev) => {
    const sev = ev.severity === 'warn' || ev.severity === 'alert' ? ev.severity : 'info';
    const located = typeof ev.lat === 'number' && typeof ev.lon === 'number';
    const ent = ev.entity ? store.entities.get(ev.entity) : null;
    return h('li', { dataset: { sev }, hidden: !sevOn[sev] },
      h('button', { type: 'button', title: located || ent ? 'Show on the map' : ev.text || '', onclick: () => {
        const e = ev.entity ? store.entities.get(ev.entity) : null;
        if (e) select({ type: 'entity', id: e.id });
        if (located) hooks.flyTo(/** @type {number} */ (ev.lat), /** @type {number} */ (ev.lon));
        else if (e && typeof e.lat === 'number' && typeof e.lon === 'number' && !isSolar(e)) hooks.flyTo(e.lat, e.lon);
      } },
      h('span', { class: 't', text: fmtClock(ev.t_ms) }), h('span', { class: `sev sev-${sev}`, text: sev }),
      h('span', { class: 'm', text: moduleTitle(ev.module || ''), title: ev.module || '' }), h('span', { text: `${ev.text || ev.kind || ''}${located ? ' ⌖' : ''}` })));
  };

  const render = () => {
    const evs = store.events;
    if (drawn > evs.length) { clear(list); drawn = 0; }
    // Newest first: prepend what arrived since the last render.
    const frag = document.createDocumentFragment();
    for (let i = evs.length - 1; i >= drawn && i >= evs.length - MAX_ROWS; i--) frag.append(row(evs[i]));
    drawn = evs.length;
    if (frag.childNodes.length) {
      list.prepend(frag);
      while (list.children.length > MAX_ROWS) list.lastElementChild.remove();
      if (pinnedTop) list.scrollTop = 0;
    }
    count.textContent = `${evs.length} total`;
  };
  list.addEventListener('scroll', () => { pinnedTop = list.scrollTop < 8; });
  for (const b of /** @type {HTMLElement[]} */ ([...document.querySelectorAll('[data-sev]')].filter((x) => x.tagName === 'BUTTON'))) {
    b.addEventListener('click', () => {
      const sev = /** @type {'info'|'warn'|'alert'} */ (b.dataset.sev);
      sevOn[sev] = !sevOn[sev];
      b.setAttribute('aria-pressed', String(sevOn[sev]));
      for (const li of /** @type {HTMLElement[]} */ ([...list.children])) if (li.dataset.sev === sev) li.hidden = !sevOn[sev];
    });
  }
  on('frame', throttle(render, 250));
  on('reset', () => { clear(list); drawn = 0; });
}

// ---- Inspector -------------------------------------------------------------------------
/** @param {{flyTo: (lat: number, lon: number) => void, showPane: () => void, addChart: (key: string) => void}} hooks */
export function initInspector(hooks) {
  const host = $('pane-inspect');
  let builtFor = '';
  /** @type {Map<string, HTMLElement>} */ let cells = new Map();

  /** Rows shown for the selection, as [section, key, text, class]. */
  function rowsFor() {
    const sel = store.selected;
    /** @type {[string, string, string, string][]} */ const rows = [];
    if (!sel) return { rows, obj: null };
    if (sel.type === 'entity') {
      const e = store.entities.get(sel.id);
      if (!e) return { rows, obj: null };
      rows.push(['', 'Id', e.id, ''], ['', 'Module', moduleTitle(e.module || ''), ''], ['', 'Kind', e.kind || 'other', ''], ['', 'Status', normStatus(e.status), `t-${normStatus(e.status)}`]);
      if (isSolar(e)) {
        const p = e.pos_au || [];
        rows.push(['Position', 'Frame', 'solar (heliocentric ecliptic)', ''], ['Position', 'X, Y, Z', p.map((v) => fmtNum(Math.round(v * 1e4) / 1e4)).join(', ') + ' AU', ''], ['Position', 'Distance from Sun', fmtNum(Math.hypot(...p)) + ' AU', '']);
      } else {
        rows.push(['Position', 'Latitude', typeof e.lat === 'number' ? e.lat.toFixed(5) + '°' : '–', ''], ['Position', 'Longitude', typeof e.lon === 'number' ? e.lon.toFixed(5) + '°' : '–', ''],
          ['Position', 'Altitude (MSL)', typeof e.alt_m === 'number' ? (e.alt_m >= 100000 ? fmtNum(Math.round(e.alt_m / 1000)) + ' km' : fmtNum(Math.round(e.alt_m * 10) / 10) + ' m') : '–', '']);
        if (typeof e.heading_deg === 'number') rows.push(['Position', 'Heading', fmtNum(Math.round(e.heading_deg)) + '°', '']);
      }
      for (const [k, v] of Object.entries(e.props || {})) rows.push(['Properties', ...kv(k, v), '']);
      return { rows, obj: e };
    }
    const l = store.links.get(sel.id);
    if (!l) return { rows, obj: null };
    const a = store.entities.get(l.from), b = store.entities.get(l.to);
    rows.push(['', 'Id', l.id, ''], ['', 'Module', moduleTitle(l.module || ''), ''], ['', 'Kind', l.kind || 'other', ''], ['', 'Status', normStatus(l.status), `t-${normStatus(l.status)}`],
      ['', 'From', (a && a.label) || l.from, ''], ['', 'To', (b && b.label) || l.to, '']);
    for (const [k, v] of Object.entries(l.metrics || {})) rows.push(['Metrics', ...kv(k, v), '']);
    for (const [k, v] of Object.entries(l.props || {})) {
      // Wording rule: a cause is always a "likely cause"; the scenario's ground truth is labelled as such.
      const label = k === 'cause' ? 'Likely cause' : k === 'truth_cause' ? 'Scenario truth (cause)' : human(k);
      rows.push(['Properties', label, k === 'confidence' && typeof v === 'number' ? `${Math.round(v * 100)} %` : fmtVal(v).replace(/_/g, ' '), '']);
    }
    return { rows, obj: l };
  }

  function render() {
    const sel = store.selected;
    if (host.hidden && builtFor) return;
    const { rows, obj } = rowsFor();
    const sig = sel ? `${sel.type}:${sel.id}:${!!obj}:${rows.map((r) => r[0] + r[1]).join(',')}` : '';
    if (sig !== builtFor) {
      builtFor = sig; clear(host); cells = new Map();
      if (!sel) { host.append(h('p', { class: 'empty', text: 'Click an entity or a link on the map to inspect it.' })); return; }
      if (!obj) { host.append(h('p', { class: 'empty', text: `"${sel.id}" is not in the current frame.` }), h('button', { type: 'button', class: 'btn', onclick: () => select(null) }, 'Clear selection')); return; }
      const isEnt = sel.type === 'entity';
      const dot = h('i', { class: 'dot', id: 'insp-dot' });
      host.append(h('div', { class: 'insp-head' }, dot, h('h3', { text: /** @type {any} */ (obj).label || obj.id }),
        h('button', { type: 'button', class: 'btn icon', 'aria-label': 'Close inspector', title: 'Clear selection', onclick: () => select(null) }, '✕')));
      const actions = h('div', { class: 'insp-actions' });
      if (isEnt && !isSolar(/** @type {any} */ (obj))) {
        actions.append(h('button', { type: 'button', class: 'btn', onclick: () => { const e = store.entities.get(sel.id); if (e && typeof e.lat === 'number' && typeof e.lon === 'number') hooks.flyTo(e.lat, e.lon); } }, 'Go to'),
          h('button', { type: 'button', class: 'btn', onclick: () => { store.follow = store.follow === sel.id ? '' : sel.id; emit('follow'); builtFor = ''; render(); } }, store.follow === sel.id ? 'Stop following' : 'Follow'));
      }
      const seriesKeys = [...store.series.keys()].filter((k) => k.startsWith(sel.id + '/'));
      if (seriesKeys.length) actions.append(h('button', { type: 'button', class: 'btn', onclick: () => seriesKeys.slice(0, 3).forEach(hooks.addChart) }, 'Chart its series'));
      if (actions.children.length) host.append(actions);
      let section = null, table = null;
      for (const [sec, key, , ] of rows) {
        if (sec !== section || !table) {
          section = sec;
          if (sec) host.append(h('div', { class: 'group-title', text: sec }));
          table = h('table', { class: 'kv' });
          host.append(h('div', { class: 'card' }, table));
        }
        const td = h('td');
        cells.set(sec + key, td);
        table.append(h('tr', null, h('th', { scope: 'row', text: key }), td));
      }
      if (isEnt) {
        const ls = [...store.links.values()].filter((l) => l.from === sel.id || l.to === sel.id);
        if (ls.length) {
          host.append(h('div', { class: 'group-title', text: `Links (${ls.length})` }));
          const ul = h('ul', { class: 'linklist', id: 'insp-links' });
          for (const l of ls) ul.append(h('li', { dataset: { id: l.id } }, h('button', { type: 'button', onclick: () => select({ type: 'link', id: l.id }) }, h('i', { class: 'dot' }), h('span', { text: l.label || l.id }), h('span', { class: 'num' }))));
          host.append(h('div', { class: 'card' }, ul));
        }
      } else {
        const l = /** @type {import('./store.js').Link} */ (obj);
        host.append(h('div', { class: 'insp-actions' }, h('button', { type: 'button', class: 'btn', onclick: () => select({ type: 'entity', id: l.from }) }, 'Inspect "from"'),
          h('button', { type: 'button', class: 'btn', onclick: () => select({ type: 'entity', id: l.to }) }, 'Inspect "to"')));
      }
    }
    if (!obj) return;
    const dot = document.getElementById('insp-dot');
    if (dot) dot.className = `dot s-${normStatus(/** @type {any} */ (obj).status)}`;
    for (const [sec, key, text, cls] of rows) {
      const td = cells.get(sec + key);
      if (td && td.textContent !== text) td.textContent = text;
      if (td && td.className !== cls) td.className = cls;
    }
    const ul = document.getElementById('insp-links');
    if (ul) for (const li of /** @type {HTMLElement[]} */ ([...ul.children])) {
      const l = store.links.get(li.dataset.id || '');
      const btn = li.firstElementChild;
      if (!btn) continue;
      btn.children[0].className = `dot s-${normStatus(l && l.status)}`;
      btn.children[2].textContent = l ? metricLabel(mainMetric(l.metrics)) : 'gone';
    }
  }

  on('select', (sel) => { if (sel) hooks.showPane(); builtFor = ''; render(); });
  on('frame', throttle(render, 250));
  return { render };
}
