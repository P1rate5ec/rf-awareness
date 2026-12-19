// Field overlay: a grid from GET /api/sim/field/{id} drawn to a canvas with a colour ramp
// and handed to the map as an image.
// @ts-check
import { store, on } from './store.js';
import { $, h, clear, fmtNum } from './util.js';
import { setFieldImage, setFieldOpacity } from './map.js';

// Perceptually ordered ramp, dark to bright (magma-like), readable on both base maps.
const RAMP = [[0, 12, 8, 38], [0.2, 66, 15, 110], [0.4, 140, 41, 129], [0.6, 205, 64, 113], [0.8, 251, 135, 97], [1, 252, 230, 160]];
function rampColor(f) {
  f = Math.min(1, Math.max(0, f));
  for (let i = 1; i < RAMP.length; i++) {
    if (f <= RAMP[i][0]) {
      const a = RAMP[i - 1], b = RAMP[i], u = (f - a[0]) / (b[0] - a[0]);
      return [a[1] + (b[1] - a[1]) * u, a[2] + (b[2] - a[2]) * u, a[3] + (b[3] - a[3]) * u];
    }
  }
  return RAMP[RAMP.length - 1].slice(1);
}

const mercY = (/** @type {number} */ lat) => Math.log(Math.tan(Math.PI / 4 + lat * Math.PI / 360));
const invMercY = (/** @type {number} */ y) => (2 * Math.atan(Math.exp(y)) - Math.PI / 2) * 180 / Math.PI;

/**
 * Paint a grid to a canvas. The image is stretched linearly in Web Mercator by the
 * map, so rows are resampled from latitude to Mercator spacing (matters for tall grids).
 * @param {import('./store.js').FieldGrid} g
 */
/** @type {HTMLCanvasElement|null} */ let shared = null;

function render(g) {
  const { rows, cols, values } = g;
  let min = g.min, max = g.max;
  const nodata = g.nodata;
  if (typeof min !== 'number' || typeof max !== 'number' || !(max > min)) {
    min = Infinity; max = -Infinity;
    for (const v of values) if (v !== nodata && Number.isFinite(v)) { if (v < min) min = v; if (v > max) max = v; }
    if (!(max > min)) max = min + 1;
  }
  const span = Math.abs(g.ne.lat - g.sw.lat);
  const outRows = span > 2 ? Math.min(1024, rows * 2) : rows;
  // One canvas is reused while the grid size stays the same; the map reads it directly.
  if (!shared || shared.width !== cols || shared.height !== outRows) { shared = document.createElement('canvas'); shared.width = cols; shared.height = outRows; }
  const cv = shared;
  const ctx = /** @type {CanvasRenderingContext2D} */ (cv.getContext('2d'));
  const img = ctx.createImageData(cols, outRows);
  const south = Math.max(-85, g.sw.lat), north = Math.min(85, g.ne.lat);
  const y0 = mercY(south), y1 = mercY(north);
  for (let y = 0; y < outRows; y++) {
    // Canvas row 0 is the north edge; grid row 0 is the south edge.
    const lat = invMercY(y1 - (y + 0.5) / outRows * (y1 - y0));
    const r = Math.min(rows - 1, Math.max(0, Math.floor((lat - g.sw.lat) / (g.ne.lat - g.sw.lat) * rows)));
    for (let c = 0; c < cols; c++) {
      const v = values[r * cols + c], o = (y * cols + c) * 4;
      if (v === nodata || v === null || !Number.isFinite(v)) { img.data[o + 3] = 0; continue; }
      const f = (v - min) / (max - min), rgb = rampColor(f);
      img.data[o] = rgb[0]; img.data[o + 1] = rgb[1]; img.data[o + 2] = rgb[2];
      // The lowest tenth fades out so quiet areas leave the base map readable.
      img.data[o + 3] = Math.round(255 * Math.min(1, 0.25 + f * 7.5));
    }
  }
  ctx.putImageData(img, 0, 0);
  return { canvas: cv, min, max, corners: [[g.sw.lon, north], [g.ne.lon, north], [g.ne.lon, south], [g.sw.lon, south]] };
}

/** @param {() => import('./sources.js').Source|null} getSource */
export function initFields(getSource) {
  const selectEl = /** @type {HTMLSelectElement} */ ($('field-select'));
  const legend = $('field-legend');
  let current = '';
  let shownStamp = -1;
  let busy = false;
  let known = '';

  const ramp = /** @type {HTMLCanvasElement} */ ($('field-ramp'));
  const rc = /** @type {CanvasRenderingContext2D} */ (ramp.getContext('2d'));
  for (let x = 0; x < ramp.width; x++) { const c = rampColor(x / (ramp.width - 1)); rc.fillStyle = `rgb(${c[0] | 0},${c[1] | 0},${c[2] | 0})`; rc.fillRect(x, 0, 1, ramp.height); }

  async function load(force) {
    const src = getSource(), frame = store.frame;
    if (!current || !src || !frame) { setFieldImage(null); legend.hidden = true; return; }
    const info = (frame.fields || []).find((f) => f.id === current);
    const stamp = info && typeof info.updated_t_ms === 'number' ? info.updated_t_ms : 0;
    if (busy || (!force && stamp === shownStamp)) return;
    busy = true;
    const wanted = current;
    try {
      const g = await src.getField(wanted, frame.t_ms);
      if (wanted !== current) return;
      if (!g || !Array.isArray(g.values) || !g.rows || !g.cols || !g.sw || !g.ne || g.values.length < g.rows * g.cols) {
        setFieldImage(null); legend.hidden = false;
        $('field-title').textContent = 'No grid available for this field in this mode.';
        $('field-min').textContent = ''; $('field-max').textContent = ''; $('field-unit').textContent = '';
        shownStamp = stamp;
        return;
      }
      const out = render(g);
      setFieldImage(out.canvas, out.corners);
      shownStamp = stamp;
      legend.hidden = false;
      $('field-title').textContent = g.title || (info && info.title) || wanted;
      $('field-min').textContent = fmtNum(out.min); $('field-max').textContent = fmtNum(out.max);
      $('field-unit').textContent = g.unit || (info && info.unit) || '';
    } catch (err) { console.warn('[dashboard] field load failed', err); }
    finally { busy = false; }
  }

  selectEl.addEventListener('change', () => { current = selectEl.value; shownStamp = -1; load(true); });
  $('field-opacity').addEventListener('input', (e) => setFieldOpacity(Number(/** @type {HTMLInputElement} */ (e.target).value) / 100));

  on('frame', (/** @type {import('./store.js').Frame} */ frame) => {
    const list = frame.fields || [];
    const sig = list.map((f) => f.id).join('|');
    if (sig !== known) {
      known = sig;
      clear(selectEl);
      selectEl.append(h('option', { value: '', text: 'None' }));
      for (const f of list) selectEl.append(h('option', { value: f.id, text: f.title ? `${f.title}${f.unit ? ` (${f.unit})` : ''}` : f.id }));
      if (!list.some((f) => f.id === current)) current = '';
      selectEl.value = current;
      if (!current) { setFieldImage(null); legend.hidden = true; }
    }
    if (current) load(false);
  });
  on('reset', () => { shownStamp = -1; });

  return { choose: (/** @type {string} */ id) => { selectEl.value = id; current = selectEl.value; shownStamp = -1; load(true); } };
}
