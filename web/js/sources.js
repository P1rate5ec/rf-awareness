// Where frames come from. Four sources share one interface so the rest of the dashboard
// does not care which is in use:
//   embed  window.__SIM_EMBED__ (single-file export)      -> LocalPlayer
//   live   /api/sim/meta + WebSocket /ws/sim               -> LiveSource
//   replay a frames.jsonl the user picked, or ?replay=URL  -> LocalPlayer
//   mock   ../mock.js                                      -> LocalPlayer
// @ts-check
import { createMock } from '../mock.js';

/**
 * @typedef {import('./store.js').Frame} Frame
 * @typedef {import('./store.js').Meta} Meta
 * @typedef {import('./store.js').FieldGrid} FieldGrid
 * @typedef {Object} Source
 * @property {'embed'|'live'|'replay'|'mock'} mode
 * @property {string} label            short text for the header badge
 * @property {Meta} meta
 * @property {boolean} local           true when seeking happens in the browser
 * @property {(onFrames: (frames: Frame[], reset?: boolean) => void, onStatus: (text: string, level?: string) => void, onMeta: (meta: Meta) => void) => void} start
 * @property {(action: 'play'|'pause'|'restart'|'speed'|'seek'|'load', value?: any) => Promise<void>} control
 * @property {(id: string, tMs: number) => Promise<FieldGrid|null>} getField
 * @property {() => void} stop
 */

/**
 * Plays frames held in the browser on a local clock. Seeking is instant: the player
 * hands back the frames leading up to the target so history (charts, trails, events)
 * is rebuilt.
 * @implements {Source}
 */
export class LocalPlayer {
  /**
   * @param {{mode: 'embed'|'replay'|'mock', label: string, meta: Meta, count: number, get: (i: number) => Frame,
   *   field?: (id: string, tMs: number) => FieldGrid|null|Promise<FieldGrid|null>, load?: (id: string) => LocalPlayer|null}} o
   */
  constructor(o) {
    this.mode = o.mode; this.label = o.label; this.meta = o.meta; this.local = true;
    this.count = o.count; this.get = o.get; this.field = o.field; this.loader = o.load;
    this.index = -1; this.speed = 1; this.playing = true; this.simT = 0; this.raf = 0; this.lastWall = 0;
    this.onFrames = (/** @type {Frame[]} */ _f, /** @type {boolean} */ _reset = false) => {};
    this.onMeta = (/** @type {Meta} */ _m) => {};
    /** @type {number[]|null} */ this.times = null;
  }

  /** Frame time by index, cached (the mock computes it, arrays read it). */
  t(i) {
    if (this.meta.frame_ms && this.mode === 'mock') return i * this.meta.frame_ms;
    if (!this.times) { this.times = []; for (let k = 0; k < this.count; k++) this.times.push(this.get(k).t_ms); }
    return this.times[i];
  }

  /** Index of the last frame at or before simulated time `t`. */
  indexAt(t) {
    let lo = 0, hi = this.count - 1;
    while (lo < hi) { const mid = (lo + hi + 1) >> 1; if (this.t(mid) <= t) lo = mid; else hi = mid - 1; }
    return lo;
  }

  /** The stored frame with the player's own transport state written over the recorded one. */
  stamp(i) {
    const f = this.get(i);
    const state = this.index >= this.count - 1 && i >= this.count - 1 ? 'finished' : this.playing ? 'running' : 'paused';
    return { ...f, state, speed: this.speed };
  }

  start(onFrames, onStatus, onMeta) {
    this.onFrames = onFrames; this.onMeta = onMeta;
    onStatus(this.label, this.mode === 'mock' ? 'warn' : '');
    if (this.count === 0) return;
    this.jump(0);
    const tick = (/** @type {number} */ now) => {
      this.raf = requestAnimationFrame(tick);
      const dt = Math.min(250, now - (this.lastWall || now));
      this.lastWall = now;
      if (!this.playing || this.index >= this.count - 1) return;
      this.simT += dt * this.speed;
      const target = this.indexAt(this.simT);
      if (target <= this.index) return;
      // At high speed several frames fall in one tick: all feed history, the last is drawn.
      const from = Math.max(this.index + 1, target - 400);
      this.index = target;
      const out = [];
      for (let i = from; i < target; i++) out.push(this.get(i));
      if (target >= this.count - 1) this.playing = false;
      out.push(this.stamp(target));
      this.onFrames(out);
    };
    this.raf = requestAnimationFrame(tick);
  }

  /** Go to frame i and replay up to 600 frames before it so history is rebuilt. */
  jump(i) {
    i = Math.max(0, Math.min(this.count - 1, i));
    const out = [];
    const from = Math.max(0, i - 600);
    for (let k = from; k < i; k++) out.push(this.get(k));
    this.index = i; this.simT = this.t(i);
    out.push(this.stamp(i));
    this.onFrames(out, true);
  }

  async control(action, value) {
    if (action === 'play') { if (this.index >= this.count - 1) { this.playing = true; this.jump(0); } this.playing = true; this.emitCurrent(); }
    else if (action === 'pause') { this.playing = false; this.emitCurrent(); }
    else if (action === 'restart') { this.playing = true; this.jump(0); }
    else if (action === 'speed') { const s = Number(value); if (s > 0) this.speed = s; this.emitCurrent(); }
    else if (action === 'seek') { this.jump(this.indexAt(Number(value) || 0)); }
    else if (action === 'load' && this.loader) {
      const next = this.loader(String(value));
      if (next) {
        this.meta = next.meta; this.count = next.count; this.get = next.get; this.field = next.field; this.times = null;
        this.onMeta(this.meta); this.playing = true; this.index = 0; this.jump(0);
      }
    }
  }

  emitCurrent() { if (this.index >= 0) this.onFrames([this.stamp(this.index)]); }

  async getField(id, tMs) { return this.field ? this.field(id, tMs) : null; }
  stop() { cancelAnimationFrame(this.raf); }
}

/** @implements {Source} */
export class LiveSource {
  /** @param {Meta} meta */
  constructor(meta) {
    this.mode = /** @type {'live'} */ ('live'); this.label = 'Live'; this.meta = meta; this.local = false;
    /** @type {WebSocket|null} */ this.ws = null; this.closed = false; this.retry = 500;
    this.onMeta = (/** @type {Meta} */ _m) => {};
  }

  start(onFrames, onStatus, onMeta) {
    this.onMeta = onMeta;
    const connect = () => {
      if (this.closed) return;
      const proto = location.protocol === 'https:' ? 'wss:' : 'ws:';
      let ws;
      try { ws = new WebSocket(`${proto}//${location.host}/ws/sim`); } catch { onStatus('Live (cannot connect)', 'warn'); return; }
      this.ws = ws;
      ws.addEventListener('open', () => { this.retry = 500; onStatus('Live', 'live'); });
      ws.addEventListener('message', (ev) => {
        if (typeof ev.data !== 'string') return;
        try {
          const msg = JSON.parse(ev.data);
          if (msg && msg.type === 'meta') { this.meta = msg; onMeta(msg); }
          else if (msg && typeof msg.t_ms === 'number') onFrames([msg]);
        } catch (err) { console.warn('[dashboard] bad frame ignored', err); }
      });
      ws.addEventListener('close', () => {
        if (this.closed) return;
        onStatus('Live (reconnecting…)', 'warn');
        setTimeout(connect, this.retry);
        this.retry = Math.min(8000, this.retry * 2);
      });
      ws.addEventListener('error', () => { /* close follows */ });
    };
    connect();
  }

  async control(action, value) {
    const body = value === undefined ? { action } : { action, value };
    const r = await fetch('/api/sim/control', { method: 'POST', headers: { 'content-type': 'application/json' }, body: JSON.stringify(body) });
    if (!r.ok) throw new Error(`control ${action}: HTTP ${r.status}`);
    if (action === 'load') {
      const m = await fetchJson('/api/sim/meta', 4000);
      // The server also sends the new meta on the WebSocket. Applying the same meta twice would
      // clear the frame that arrived in between, so it is applied here only when it differs.
      if (m && JSON.stringify(m) !== JSON.stringify(this.meta)) { this.meta = m; this.onMeta(m); }
    }
  }

  async getField(id) {
    // Field ids contain "/", kept as path separators: GET /api/sim/field/interference/ism2400
    const path = String(id).split('/').map(encodeURIComponent).join('/');
    return fetchJson(`/api/sim/field/${path}`, 8000);
  }

  stop() { this.closed = true; if (this.ws) this.ws.close(); }
}

async function fetchJson(url, timeoutMs) {
  const ctl = new AbortController();
  const timer = setTimeout(() => ctl.abort(), timeoutMs);
  try {
    const r = await fetch(url, { signal: ctl.signal, headers: { accept: 'application/json' } });
    if (!r.ok) return null;
    const ct = r.headers.get('content-type') || '';
    if (!ct.includes('json')) return null;
    return await r.json();
  } catch { return null; } finally { clearTimeout(timer); }
}

/**
 * Parse recorded frames: a JSON array, or JSON lines. A line `{"type":"meta",...}` (or an
 * object without `t_ms` that has `scenario`) is taken as the run's meta.
 * @param {string|any[]} input
 * @returns {{frames: Frame[], meta: Meta|null}}
 */
export function parseFrames(input) {
  /** @type {any[]} */ let items = [];
  if (Array.isArray(input)) items = input;
  else {
    const text = String(input).trim();
    if (text.startsWith('[')) { try { items = JSON.parse(text); } catch { items = []; } }
    else {
      for (const line of text.split('\n')) {
        const s = line.trim();
        if (!s) continue;
        try { items.push(JSON.parse(s)); } catch { /* skip a damaged line, e.g. a truncated last one */ }
      }
    }
  }
  let meta = null;
  const frames = [];
  for (const it of items) {
    if (!it || typeof it !== 'object') continue;
    if (typeof it.t_ms === 'number' && it.type !== 'meta') frames.push(it);
    else if (it.type === 'meta' || it.scenario) meta = it;
  }
  frames.sort((a, b) => a.t_ms - b.t_ms);
  return { frames, meta };
}

/** Meta for a recording that came without one. @param {Frame[]} frames @param {string} name @returns {Meta} */
function inferMeta(frames, name) {
  const first = frames[0], last = frames[frames.length - 1];
  let lat = 0, lon = 0, n = 0;
  for (const e of (first && first.entities) || []) {
    if (typeof e.lat === 'number' && typeof e.lon === 'number' && (e.alt_m || 0) < 100000) { lat += e.lat; lon += e.lon; n++; }
  }
  const mods = new Set();
  for (const e of (first && first.entities) || []) if (e.module) mods.add(e.module);
  return {
    scenario: name, title: name, description: 'Recorded run', duration_ms: last ? last.t_ms : 0,
    frame_ms: frames.length > 1 ? frames[1].t_ms - frames[0].t_ms : 1000, start_utc: first && first.utc,
    origin: n ? { lat: lat / n, lon: lon / n, zoom: 11 } : undefined,
    modules: [...mods].map((name) => ({ name })), notice: 'Simulation only. Nothing is transmitted. Replay of a recorded run.',
  };
}

/**
 * @param {'embed'|'replay'} mode @param {string} label @param {Frame[]} frames @param {Meta|null} meta
 * @param {Record<string, FieldGrid|FieldGrid[]>} [fields]
 */
export function playerFromFrames(mode, label, frames, meta, fields) {
  const m = { ...inferMeta(frames, label), ...(meta || {}) };
  if (frames.length) m.duration_ms = frames[frames.length - 1].t_ms; // the recording decides how far the scrubber goes
  delete m.scenarios; // a recording cannot load another scenario
  return new LocalPlayer({
    mode, label: mode === 'embed' ? 'Embedded replay' : `Replay: ${label}`, meta: m, count: frames.length, get: (i) => frames[i],
    field: (id, tMs) => {
      const g = fields && fields[id];
      if (!g) return null;
      if (!Array.isArray(g)) return g;
      // Several snapshots of one field: the latest at or before the current time.
      let best = g[0] || null;
      for (const s of g) if ((s.updated_t_ms || 0) <= tMs && (!best || (s.updated_t_ms || 0) >= (best.updated_t_ms || 0))) best = s;
      return best;
    },
  });
}

export function mockPlayer(scenario) {
  const q = new URLSearchParams(location.search);
  const fps = Number(q.get('fps')), extra = q.get('entities');
  const make = (/** @type {string|undefined} */ id) => createMock({ scenario: id, frameMs: fps > 0 ? Math.round(1000 / fps) : undefined, extra: extra !== null ? Number(extra) : undefined });
  const m = make(scenario);
  return new LocalPlayer({
    mode: 'mock', label: 'Demo data (no server)', meta: m.meta, count: m.count, get: m.frame, field: m.field,
    load: (id) => { const n = make(id); return new LocalPlayer({ mode: 'mock', label: '', meta: n.meta, count: n.count, get: n.frame, field: n.field }); },
  });
}

/** @param {File} file */
export async function playerFromFile(file) {
  const { frames, meta } = parseFrames(await file.text());
  if (!frames.length) throw new Error('No frames found in that file. Expected JSON lines with a "t_ms" field.');
  return playerFromFrames('replay', file.name, frames, meta);
}

/**
 * Pick the data source. Order: embedded frames, live server, ?replay=URL, mock.
 * `?source=mock` or `?source=live` forces one (useful when testing next to a server).
 * @returns {Promise<Source>}
 */
export async function detectSource() {
  const q = new URLSearchParams(location.search);
  const force = q.get('source');
  const embed = /** @type {any} */ (window).__SIM_EMBED__;
  if (embed && embed.frames && force !== 'mock') {
    const { frames, meta } = parseFrames(embed.frames);
    if (frames.length) return playerFromFrames('embed', (embed.meta && embed.meta.title) || 'Embedded run', frames, embed.meta || meta, embed.fields);
  }
  if (force !== 'mock' && !q.get('replay') && /^https?:$/.test(location.protocol)) {
    const meta = await fetchJson('/api/sim/meta', 1500);
    if (meta && typeof meta === 'object') return new LiveSource(meta);
  }
  const url = q.get('replay');
  if (url && force !== 'mock') {
    try {
      const r = await fetch(url);
      if (r.ok) {
        const { frames, meta } = parseFrames(await r.text());
        if (frames.length) return playerFromFrames('replay', url.split('/').pop() || 'replay', frames, meta);
      }
      console.warn('[dashboard] replay URL had no frames, using demo data');
    } catch (err) { console.warn('[dashboard] replay URL failed, using demo data', err); }
  }
  return mockPlayer(q.get('scenario') || undefined);
}
