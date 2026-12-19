// Dashboard start-up and wiring of the controls. See ../README.md for the layout.
// @ts-check
import { store, on, emit, ingest, setMeta, resetAccumulated, select, isSolar } from './store.js';
import { detectSource, playerFromFile } from './sources.js';
import { $, h, clear, fmtClock, kindColor, tablist, throttle } from './util.js';
import * as mapView from './map.js';
import { initFields } from './fields.js';
import { initSolar } from './solar.js';
import { initCharts } from './charts.js';
import { initCounters, initPanels, initEvents, initInspector } from './panels.js';
import { initBuild } from './build.js';

/** @type {import('./sources.js').Source|null} */
let source = null;
let scrubbing = false;
let mapOk = false;
let framedOnce = false;

function setBadge(text, level) {
  const b = $('source-badge');
  b.textContent = text;
  b.className = `badge ${level || ''}`;
}

function applyMeta(/** @type {import('./store.js').Meta} */ meta) {
  $('run-title').textContent = meta.title || meta.scenario || 'Simulation';
  $('run-sub').textContent = meta.description || '';
  $('run-sub').title = meta.description || '';
  document.title = `${meta.title || meta.scenario || 'Simulation'} · simulation dashboard`;
  const notice = $('notice');
  notice.className = 'notice';
  notice.hidden = !meta.notice;
  notice.textContent = meta.notice || '';
  const sel = /** @type {HTMLSelectElement} */ ($('scenario'));
  const list = meta.scenarios || [];
  $('scenario-wrap').hidden = list.length === 0;
  clear(sel);
  for (const s of list) sel.append(h('option', { value: s.id, text: s.title || s.id }));
  if (meta.scenario) sel.value = meta.scenario;
  const scrub = /** @type {HTMLInputElement} */ ($('scrub'));
  scrub.max = String(Math.max(1, meta.duration_ms || 0));
  scrub.step = String(Math.max(1, meta.frame_ms || 100));
  $('clock-end').textContent = meta.duration_ms ? `/ ${fmtClock(meta.duration_ms)}` : '';
  framedOnce = false;
  mapView.resize();
}

function startSource(/** @type {import('./sources.js').Source} */ next) {
  if (source) source.stop();
  source = next;
  store.mode = next.mode;
  store.maxT = 0;
  store.follow = '';
  select(null);
  resetAccumulated();
  setMeta(next.meta);
  next.start(
    (frames, reset) => { if (reset) resetAccumulated(); ingest(frames); },
    setBadge,
    (meta) => { resetAccumulated(); store.maxT = 0; setMeta(meta); },
  );
}

function control(action, value) {
  if (!source) return;
  source.control(action, value).catch((err) => {
    console.warn('[dashboard] control failed', err);
    setBadge('Control failed', 'warn');
  });
}

// ---- Transport -------------------------------------------------------------------------
function initTransport() {
  const play = $('btn-play'), scrub = /** @type {HTMLInputElement} */ ($('scrub')), speed = /** @type {HTMLSelectElement} */ ($('speed'));
  for (const s of [0.25, 0.5, 1, 2, 4, 8, 16, 60]) speed.append(h('option', { value: s, text: `${s}×` }));
  speed.value = '1';
  const toggle = () => { const f = store.frame; control(f && f.state === 'running' ? 'pause' : 'play'); };
  play.addEventListener('click', toggle);
  $('btn-restart').addEventListener('click', () => control('restart'));
  speed.addEventListener('change', () => control('speed', Number(speed.value)));
  scrub.addEventListener('pointerdown', () => { scrubbing = true; });
  scrub.addEventListener('input', () => {
    scrubbing = true;
    $('clock').textContent = fmtClock(Number(scrub.value));
    // Local sources seek while dragging; a live server gets one seek when the drag ends.
    if (source && source.local) control('seek', Number(scrub.value));
  });
  scrub.addEventListener('change', () => { scrubbing = false; control('seek', Number(scrub.value)); });
  document.addEventListener('keydown', (e) => {
    const t = /** @type {HTMLElement} */ (e.target);
    if (e.key !== ' ' || e.ctrlKey || e.metaKey || e.altKey) return;
    if (t && (/^(INPUT|SELECT|TEXTAREA|BUTTON)$/.test(t.tagName) || t.closest('.maplibregl-canvas-container') === null && t !== document.body && !t.classList.contains('maplibregl-canvas'))) return;
    if ($('tab-map').hidden) return;
    e.preventDefault(); toggle();
  });
  $('scenario').addEventListener('change', (e) => control('load', /** @type {HTMLSelectElement} */ (e.target).value));

  const render = () => {
    const f = store.frame;
    if (!f) return;
    const state = f.state || 'running';
    play.textContent = state === 'running' ? 'Pause' : state === 'finished' ? 'Replay' : 'Play';
    const rs = $('run-state');
    rs.textContent = state; rs.className = `badge ${state === 'running' ? 'live' : ''}`;
    if (typeof f.speed === 'number' && document.activeElement !== speed) {
      if (![...speed.options].some((o) => Number(o.value) === f.speed)) speed.append(h('option', { value: f.speed, text: `${f.speed}×` }));
      speed.value = String(f.speed);
    }
    const dur = store.meta.duration_ms || 0;
    if (store.maxT > Number(scrub.max)) scrub.max = String(store.maxT);
    if (!scrubbing) { scrub.value = String(f.t_ms); $('clock').textContent = fmtClock(f.t_ms); }
    scrub.setAttribute('aria-valuetext', `${fmtClock(f.t_ms)} of ${fmtClock(dur || store.maxT)}`);
    $('utc').textContent = f.utc ? f.utc.replace('T', ' ').replace('Z', ' UTC') : '';
  };
  on('frame', throttle(render, 100));
}

// ---- Layer toggles and follow -------------------------------------------------------------
function initToggles() {
  const mods = $('toggle-modules'), kinds = $('toggle-kinds'), follow = /** @type {HTMLSelectElement} */ ($('follow'));
  let sig = '', followSig = '';
  const build = (/** @type {HTMLElement} */ host, /** @type {string[]} */ names, /** @type {Set<string>} */ hidden, /** @type {(n: string) => string} */ title, swatch = true) => {
    clear(host);
    for (const n of names) {
      const box = /** @type {HTMLInputElement} */ (h('input', { type: 'checkbox', checked: !hidden.has(n) }));
      box.checked = !hidden.has(n);
      box.addEventListener('change', () => { if (box.checked) hidden.delete(n); else hidden.add(n); emit('visibility'); });
      const sw = swatch ? h('i', { class: 'swatch' }) : null;
      if (sw) sw.style.background = kindColor(n);
      host.append(h('label', { class: 'check', title: n }, box, sw, h('span', { text: title(n) })));
    }
  };
  const render = () => {
    const m = [...store.modulesSeen].sort(), k = [...store.kindsSeen].sort();
    const s = m.join('|') + '#' + k.join('|');
    if (s !== sig) {
      sig = s;
      build(mods, m, store.hidden.modules, (n) => { const x = (store.meta.modules || []).find((y) => y.name === n); return (x && x.title) || n; }, false);
      build(kinds, k, store.hidden.kinds, (n) => n);
    }
  };
  const renderFollow = () => {
    const list = [...store.entities.values()].filter((e) => !isSolar(e) && typeof e.lat === 'number' && (e.alt_m || 0) < 100000);
    const s = list.length > 400 ? `${list.length}` : list.map((e) => e.id).join('|');
    if (s === followSig) { if (follow.value !== store.follow) follow.value = store.follow; return; }
    followSig = s;
    clear(follow);
    follow.append(h('option', { value: '', text: 'Nothing' }));
    for (const e of list.slice(0, 400)) follow.append(h('option', { value: e.id, text: e.label || e.id }));
    follow.value = store.follow;
  };
  follow.addEventListener('change', () => { store.follow = follow.value; emit('visibility'); });
  on('catalog', render);
  on('frame', throttle(renderFollow, 1000));
  on('follow', renderFollow);
  on('reset', () => { followSig = ''; });

  $('show-labels').addEventListener('change', (e) => mapView.setShow('labels', /** @type {HTMLInputElement} */ (e.target).checked));
  $('show-trails').addEventListener('change', (e) => { mapView.setShow('trails', /** @type {HTMLInputElement} */ (e.target).checked); emit('visibility'); });
  $('show-links').addEventListener('change', (e) => { mapView.setShow('links', /** @type {HTMLInputElement} */ (e.target).checked); emit('visibility'); });
  $('fit').addEventListener('click', () => mapView.fit(true));
  $('fit-all').addEventListener('click', () => mapView.fit(false));
}

// ---- Base map controls --------------------------------------------------------------------
function initBase() {
  const globe = $('proj-globe'), flat = $('proj-flat'), status = $('base-status');
  const proj = (/** @type {'globe'|'mercator'} */ type) => {
    mapView.setProjection(type);
    globe.setAttribute('aria-pressed', String(type === 'globe'));
    flat.setAttribute('aria-pressed', String(type === 'mercator'));
  };
  globe.addEventListener('click', () => proj('globe'));
  flat.addEventListener('click', () => proj('mercator'));
  const osm = /** @type {HTMLInputElement} */ ($('base-osm')), hs = /** @type {HTMLInputElement} */ ($('base-hillshade')), terrain = /** @type {HTMLInputElement} */ ($('base-terrain'));
  osm.addEventListener('change', () => mapView.setBase('osm', osm.checked));
  hs.addEventListener('change', () => mapView.setBase('hillshade', hs.checked));
  terrain.addEventListener('change', () => mapView.setBase('terrain', terrain.checked));
  $('base-graticule').addEventListener('change', (e) => mapView.setBase('graticule', /** @type {HTMLInputElement} */ (e.target).checked));
  return {
    proj,
    /** Online layers are switched on only after a tile host answered. */
    async probe() {
      if (new URLSearchParams(location.search).has('offline')) { status.textContent = 'Offline base map (requested).'; return; }
      status.textContent = 'Checking for map tiles…';
      const ok = await mapView.probeOnline();
      if (ok) { osm.checked = true; mapView.setBase('osm', true); status.textContent = 'Tiles: OpenStreetMap, AWS Terrain Tiles.'; }
      else status.textContent = 'Tile servers not reachable: using the built-in offline map. The online layers can still be tried.';
    },
    note(/** @type {string} */ text) { status.textContent = text; },
  };
}

function initTheme() {
  const root = document.documentElement;
  let saved = null;
  try { saved = localStorage.getItem('sim-theme'); } catch { /* storage may be blocked */ }
  const q = new URLSearchParams(location.search).get('theme');
  const pick = q === 'dark' || q === 'light' ? q : saved;
  if (pick === 'dark' || pick === 'light') root.dataset.theme = pick;
  const label = () => {
    const cur = root.dataset.theme || (matchMedia('(prefers-color-scheme: light)').matches ? 'light' : 'dark');
    $('theme-toggle').textContent = cur === 'dark' ? 'Light mode' : 'Dark mode';
  };
  const changed = () => { label(); mapView.applyTheme(); emit('theme'); };
  label();
  $('theme-toggle').addEventListener('click', () => {
    const cur = root.dataset.theme || (matchMedia('(prefers-color-scheme: light)').matches ? 'light' : 'dark');
    root.dataset.theme = cur === 'dark' ? 'light' : 'dark';
    try { localStorage.setItem('sim-theme', root.dataset.theme); } catch { /* ignore */ }
    changed();
  });
  matchMedia('(prefers-color-scheme: light)').addEventListener('change', changed);
}

// ---- Report tab ---------------------------------------------------------------------------
function initReport() {
  const host = $('tab-report');
  let loaded = false;
  return async () => {
    if (loaded) return;
    clear(host);
    const embed = /** @type {any} */ (window).__SIM_EMBED__;
    const frame = /** @type {HTMLIFrameElement} */ (h('iframe', { title: 'Link-health report', sandbox: '', referrerpolicy: 'no-referrer' }));
    if (embed && typeof embed.report_html === 'string') { frame.srcdoc = embed.report_html; host.append(frame); loaded = true; return; }
    if (embed && embed.frames) {
      host.append(h('div', { class: 'state' }, h('h2', { text: 'No report in this recording' }),
        h('p', { text: 'No module of the recorded scenario wrote a report, so none was embedded in this file.' })));
      loaded = true; return;
    }
    // Live: the report describes the run so far, so it is asked for again each time the tab opens.
    let ok = false, served = false, why = '';
    if (/^https?:$/.test(location.protocol)) {
      try {
        const r = await fetch('/api/sim/report', { method: 'GET' });
        const ct = r.headers.get('content-type') || '';
        ok = r.ok && ct.includes('html');
        served = ok || ct.includes('json');
        if (!ok && ct.includes('json')) { const j = await r.json(); why = String((j && (j.error || j.message)) || ''); }
      } catch { ok = false; }
    }
    if (ok) { frame.src = '/api/sim/report'; host.append(frame); return; }
    if (served) {
      host.append(h('div', { class: 'state' },
        h('h2', { text: 'No report for this scenario' }),
        h('p', { text: why || 'No module in this scenario provides a report.' }),
        h('p', { class: 'hint', text: 'A report appears here when a module of the running scenario writes one, for example the link-health report.' }),
        h('button', { type: 'button', class: 'btn', onclick: () => { $('tabbtn-report').click(); } }, 'Try again')));
      return;
    }
    host.append(h('div', { class: 'state' },
      h('h2', { text: 'The report needs the server' }),
      h('p', null, 'The link-health report is written by the simulation server at ', h('code', { text: '/api/sim/report' }), '. It is not available in this mode.'),
      h('button', { type: 'button', class: 'btn', onclick: () => { loaded = false; $('tabbtn-report').click(); } }, 'Try again')));
  };
}

// ---- Start --------------------------------------------------------------------------------
async function main() {
  initTheme();
  initCounters();
  const panels = initPanels();
  const charts = initCharts();
  const subtabs = tablist(/** @type {HTMLElement} */ (document.querySelector('.subtabs')), (id) => { if (id === 'sub-charts') charts.draw(); if (id === 'sub-panels') panels.render(); if (id === 'sub-inspect') inspector.render(); });
  const flyTo = (/** @type {number} */ lat, /** @type {number} */ lon) => mapView.flyTo(lat, lon);
  const inspector = initInspector({ flyTo, showPane: () => subtabs.select('sub-inspect'), addChart: (k) => { charts.add(k); subtabs.select('sub-charts'); } });
  initEvents({ flyTo });
  const solar = initSolar();
  const fields = initFields(() => source);
  initTransport();
  initToggles();
  const base = initBase();
  const build = initBuild($('tab-build'));
  const report = initReport();
  tablist(/** @type {HTMLElement} */ (document.querySelector('.tabs')), (id) => {
    if (id === 'tabbtn-build') build.show();
    if (id === 'tabbtn-report') report();
    if (id === 'tabbtn-map') { mapView.resize(); emit('visibility'); }
  });
  on('theme', () => { solar.draw(); charts.draw(); });
  on('meta', applyMeta);

  $('open-replay').addEventListener('click', () => $('replay-file').click());
  $('replay-file').addEventListener('change', async (e) => {
    const file = /** @type {HTMLInputElement} */ (e.target).files?.[0];
    if (!file) return;
    try { startSource(await playerFromFile(file)); }
    catch (err) { const n = $('notice'); n.hidden = false; n.className = 'notice notice-error'; n.textContent = String(/** @type {any} */ (err).message || err); }
    /** @type {HTMLInputElement} */ (e.target).value = '';
  });

  // First frame of a run: move the camera to the scenario.
  on('frame', () => {
    if (framedOnce || !mapOk) return;
    framedOnce = true;
    const o = store.meta.origin;
    if (o && typeof o.lat === 'number') mapView.flyTo(o.lat, o.lon, new URLSearchParams(location.search).has('globe') ? 1.6 : (o.zoom ?? 11));
    else mapView.fit(false);
  });

  const mapReady = mapView.initMap($('map'), { onStatus: base.note }).then((ok) => {
    mapOk = ok;
    if (!ok) {
      const fb = $('map-fallback');
      fb.hidden = false;
      fb.textContent = 'The map needs WebGL, which this browser did not provide. Panels, charts, events and the inspector still work.';
    } else {
      base.probe();
    }
  });
  const src = await detectSource();
  await mapReady;
  startSource(src);
  /** @type {any} */ (window).__sim = { store, select, fields, control }; // for the console and for tests
}

main().catch((err) => {
  console.error(err);
  const n = $('notice');
  n.hidden = false; n.className = 'notice notice-error';
  n.textContent = `The dashboard failed to start: ${err && err.message || err}`;
});
