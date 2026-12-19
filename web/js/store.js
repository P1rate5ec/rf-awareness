// Run state shared by every view: the current frame plus what the dashboard accumulates
// from frames (series history, event log, position trails). Views subscribe to changes.
// @ts-check

/**
 * @typedef {'good'|'warn'|'bad'|'unknown'|'off'} Status
 * @typedef {{id: string, module?: string, kind?: string, label?: string, frame?: 'earth'|'solar', lat?: number, lon?: number,
 *   alt_m?: number, pos_au?: number[], status?: Status, heading_deg?: number, props?: Record<string, any>}} Entity
 * @typedef {{id: string, module?: string, kind?: string, from: string, to: string, status?: Status, label?: string,
 *   metrics?: Record<string, any>, props?: Record<string, any>}} Link
 * @typedef {{module?: string, title?: string, rows?: {label: string, value: any, unit?: string, status?: Status}[]}} Panel
 * @typedef {{id: string, module?: string, title?: string, unit?: string, updated_t_ms?: number}} FieldInfo
 * @typedef {{t_ms: number, module?: string, severity?: 'info'|'warn'|'alert', kind?: string, text?: string, lat?: number, lon?: number, entity?: string}} SimEvent
 * @typedef {{type?: 'frame', t_ms: number, utc?: string, state?: 'running'|'paused'|'finished', speed?: number, entities?: Entity[],
 *   links?: Link[], panels?: Panel[], series?: {key: string, value: number}[], fields?: FieldInfo[], events?: SimEvent[],
 *   counters?: Record<string, number>}} Frame
 * @typedef {{scenario?: string, title?: string, description?: string, duration_ms?: number, frame_ms?: number, start_utc?: string,
 *   origin?: {lat: number, lon: number, zoom?: number}, modules?: {name: string, kind?: string, title?: string}[],
 *   scenarios?: {id: string, title?: string}[], notice?: string}} Meta
 * @typedef {{id: string, unit?: string, title?: string, sw: {lat: number, lon: number}, ne: {lat: number, lon: number}, rows: number,
 *   cols: number, min?: number, max?: number, values: number[], nodata?: number|null, updated_t_ms?: number}} FieldGrid
 */

const SERIES_CAP = 2400;
const EVENTS_CAP = 1000;
const TRAIL_CAP = 48;

export const store = {
  /** @type {Meta} */ meta: {},
  /** @type {'embed'|'live'|'replay'|'mock'|''} */ mode: '',
  /** @type {Frame|null} */ frame: null,
  /** @type {Map<string, Entity>} */ entities: new Map(),
  /** @type {Map<string, Link>} */ links: new Map(),
  /** @type {Map<string, {t: number[], v: number[]}>} */ series: new Map(),
  /** @type {SimEvent[]} newest last */ events: [],
  /** @type {Map<string, number[][]>} entity id -> [lon, lat] history */ trails: new Map(),
  /** @type {Set<string>} */ modulesSeen: new Set(),
  /** @type {Set<string>} */ kindsSeen: new Set(),
  /** @type {{type: 'entity'|'link', id: string}|null} */ selected: null,
  /** @type {string} */ follow: '',
  hidden: { modules: /** @type {Set<string>} */ (new Set()), kinds: /** @type {Set<string>} */ (new Set()) },
  maxT: 0,
};

const eventKeys = new Set();
/** @type {Record<string, Set<Function>>} */
const listeners = {};

/** Topics: frame, reset, select, meta, visibility, catalog (new module/kind/series key seen). */
export function on(topic, fn) { (listeners[topic] ||= new Set()).add(fn); }
export function emit(topic, arg) {
  for (const fn of listeners[topic] || []) {
    try { fn(arg); } catch (err) { console.error(`[dashboard] ${topic} listener failed`, err); }
  }
}

/** @param {Meta} meta */
export function setMeta(meta) {
  const before = store.meta.scenario;
  store.meta = meta || {};
  // Another scenario: its modules and kinds replace the layer list, they are not added to the old one.
  if (store.meta.scenario !== before) { store.modulesSeen.clear(); store.kindsSeen.clear(); store.hidden.modules.clear(); store.hidden.kinds.clear(); }
  for (const m of store.meta.modules || []) if (m && m.name) store.modulesSeen.add(m.name);
  emit('meta', store.meta);
  emit('catalog');
}

/** Forget everything accumulated from frames (restart, seek backwards, new scenario). */
export function resetAccumulated() {
  store.series.clear();
  store.events.length = 0;
  store.trails.clear();
  eventKeys.clear();
  store.frame = null;
  store.entities.clear();
  store.links.clear();
  emit('reset');
}

/**
 * Take frames in time order. Every frame feeds the history; only the last becomes current.
 * A frame older than the current one means the run went back, so history restarts.
 * @param {Frame[]} frames
 */
export function ingest(frames) {
  let catalogChanged = false;
  for (const f of frames) {
    if (!f || typeof f.t_ms !== 'number') continue;
    if (store.frame && f.t_ms < store.frame.t_ms) resetAccumulated();
    store.frame = f;
    if (f.t_ms > store.maxT) store.maxT = f.t_ms;
    for (const s of f.series || []) {
      if (!s || typeof s.value !== 'number' || !Number.isFinite(s.value)) continue;
      let h = store.series.get(s.key);
      if (!h) { h = { t: [], v: [] }; store.series.set(s.key, h); catalogChanged = true; }
      // The same time again (a live server re-sends the current frame on pause, play and speed): replace, do not repeat.
      if (h.t.length && h.t[h.t.length - 1] === f.t_ms) { h.v[h.v.length - 1] = s.value; continue; }
      h.t.push(f.t_ms); h.v.push(s.value);
      if (h.t.length > SERIES_CAP) { h.t.splice(0, SERIES_CAP / 4); h.v.splice(0, SERIES_CAP / 4); }
    }
    for (const ev of f.events || []) {
      // The contract does not say if `events` are new-this-tick or a rolling window; this accepts both.
      const key = `${ev.t_ms}|${ev.module}|${ev.kind}|${ev.entity}|${ev.text}`;
      if (eventKeys.has(key)) continue;
      eventKeys.add(key);
      store.events.push(ev);
      if (store.events.length > EVENTS_CAP) {
        for (const old of store.events.splice(0, EVENTS_CAP / 4)) eventKeys.delete(`${old.t_ms}|${old.module}|${old.kind}|${old.entity}|${old.text}`);
      }
    }
    for (const e of f.entities || []) {
      if (e.module && !store.modulesSeen.has(e.module)) { store.modulesSeen.add(e.module); catalogChanged = true; }
      const kind = e.kind || 'other';
      if (!store.kindsSeen.has(kind)) { store.kindsSeen.add(kind); catalogChanged = true; }
      if (e.frame === 'solar' || typeof e.lat !== 'number' || typeof e.lon !== 'number') continue;
      let tr = store.trails.get(e.id);
      if (!tr) { tr = []; store.trails.set(e.id, tr); }
      const last = tr[tr.length - 1];
      if (!last || Math.abs(last[0] - e.lon) > 1e-6 || Math.abs(last[1] - e.lat) > 1e-6) {
        tr.push([e.lon, e.lat]);
        if (tr.length > TRAIL_CAP) tr.shift();
      }
    }
    for (const l of f.links || []) {
      if (l.module && !store.modulesSeen.has(l.module)) { store.modulesSeen.add(l.module); catalogChanged = true; }
    }
  }
  const cur = store.frame;
  if (!cur) return;
  store.entities.clear();
  for (const e of cur.entities || []) store.entities.set(e.id, e);
  store.links.clear();
  for (const l of cur.links || []) store.links.set(l.id, l);
  if (store.trails.size > store.entities.size * 2 + 50) {
    for (const id of store.trails.keys()) if (!store.entities.has(id)) store.trails.delete(id);
  }
  if (catalogChanged) emit('catalog');
  emit('frame', cur);
}

/** @param {{type: 'entity'|'link', id: string}|null} sel */
export function select(sel) { store.selected = sel; emit('select', sel); }

/** True when the entity or link should be drawn, given the layer toggles. @param {{module?: string, kind?: string}} x */
export function visible(x) {
  return !(x.module && store.hidden.modules.has(x.module)) && !store.hidden.kinds.has(x.kind || 'other');
}

/** Solar-frame test used everywhere: explicit frame, or heliocentric coordinates and no lat/lon. @param {Entity} e */
export function isSolar(e) {
  return e.frame === 'solar' || (e.frame !== 'earth' && Array.isArray(e.pos_au) && typeof e.lat !== 'number');
}
