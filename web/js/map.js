// The Earth map: MapLibre GL JS with an offline base (background, Natural Earth land,
// graticule), optional online layers (OpenStreetMap raster, AWS terrain tiles), and the
// simulation layers, all fed from GeoJSON sources that are updated in place.
// @ts-check
import { Map as MlMap, NavigationControl, ScaleControl, AttributionControl, setWorkerUrl } from '../vendor/maplibre-gl.mjs';
import { store, on, select, visible, isSolar } from './store.js';
import { STATUS_COLOR, kindColor, normStatus, haversine, greatCircle, mainMetric, metricLabel } from './util.js';

const OSM_TILES = 'https://tile.openstreetmap.org/{z}/{x}/{y}.png';
const DEM_TILES = 'https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{z}/{x}/{y}.png';
const asset = /** @type {any} */ (window).__SIM_ASSET__;

const THEME = {
  dark: { bg: '#0a121c', land: '#1b2a3a', coast: '#3b556f', grat: '#22364a', halo: '#0b1017', text: '#e6ebf2', disc: '#0f1722' },
  light: { bg: '#cfe0ee', land: '#f4f1ea', coast: '#8aa0b4', grat: '#b4c6d6', halo: '#ffffff', text: '#17202b', disc: '#17202b' },
};

/** @type {MlMap|null} */ let map = null;
let ready = false;
let theme = 'dark';
let online = false;
let dirty = false;
const show = { labels: true, trails: true, links: true };
const empty = () => ({ type: 'FeatureCollection', features: [] });

function graticule() {
  const features = [];
  for (let lon = -180; lon <= 180; lon += 15) {
    const c = []; for (let lat = -85; lat <= 85; lat += 5) c.push([lon, lat]);
    features.push({ type: 'Feature', properties: { major: lon % 90 === 0 }, geometry: { type: 'LineString', coordinates: c } });
  }
  for (let lat = -75; lat <= 75; lat += 15) {
    const c = []; for (let lon = -180; lon <= 180; lon += 5) c.push([lon, lat]);
    features.push({ type: 'Feature', properties: { major: lat === 0 }, geometry: { type: 'LineString', coordinates: c } });
  }
  return { type: 'FeatureCollection', features };
}

// ---- Icons: one white-on-transparent glyph per kind, tinted by drawing in the kind colour.
const SHAPES = {
  drone(c) { for (const [x, y] of [[-7, -7], [7, -7], [-7, 7], [7, 7]]) { c.moveTo(0, 0); c.lineTo(x, y); c.moveTo(x + 3.6, y); c.arc(x, y, 3.6, 0, 7); } },
  node(c) { c.moveTo(0, -8); c.lineTo(8, 7); c.lineTo(-8, 7); c.closePath(); },
  interferer(c) { for (let i = 0; i < 8; i++) { const a = i * Math.PI / 4, r = i % 2 ? 4 : 10; c[i ? 'lineTo' : 'moveTo'](r * Math.sin(a), -r * Math.cos(a)); } c.closePath(); },
  track(c) { c.moveTo(0, -9); c.lineTo(8, 0); c.lineTo(0, 9); c.lineTo(-8, 0); c.closePath(); },
  station(c) { c.rect(-7, -7, 14, 14); },
  gateway(c) { for (let i = 0; i < 6; i++) { const a = i * Math.PI / 3; c[i ? 'lineTo' : 'moveTo'](9 * Math.sin(a), -9 * Math.cos(a)); } c.closePath(); },
  satellite(c) { c.rect(-3.5, -3.5, 7, 7); c.rect(-11, -2.5, 6, 5); c.rect(5, -2.5, 6, 5); },
  planet(c) { c.arc(0, 0, 7, 0, 7); },
  other(c) { c.arc(0, 0, 5, 0, 7); },
};
const FILLED = new Set(['node', 'interferer', 'track', 'station', 'gateway', 'satellite', 'planet', 'other']);

function makeIcon(kind) {
  const px = 2, size = 28 * px;
  const cv = document.createElement('canvas'); cv.width = cv.height = size;
  const c = /** @type {CanvasRenderingContext2D} */ (cv.getContext('2d'));
  c.translate(size / 2, size / 2); c.scale(px * 0.82, px * 0.82);
  c.beginPath(); (SHAPES[kind] || SHAPES.other)(c);
  c.lineJoin = 'round'; c.lineCap = 'round';
  const col = kindColor(kind);
  if (FILLED.has(SHAPES[kind] ? kind : 'other')) { c.fillStyle = col; c.fill(); }
  else { c.strokeStyle = col; c.lineWidth = 2.2; c.stroke(); }
  return { data: c.getImageData(0, 0, size, size), pixelRatio: px };
}
function makeArrow() {
  const px = 2, size = 44 * px;
  const cv = document.createElement('canvas'); cv.width = cv.height = size;
  const c = /** @type {CanvasRenderingContext2D} */ (cv.getContext('2d'));
  c.translate(size / 2, size / 2); c.scale(px, px);
  c.beginPath(); c.moveTo(0, -21); c.lineTo(5, -14); c.lineTo(-5, -14); c.closePath();
  c.fillStyle = '#ffffff'; c.strokeStyle = 'rgba(0,0,0,.6)'; c.lineWidth = 1; c.fill(); c.stroke();
  return { data: c.getImageData(0, 0, size, size), pixelRatio: px };
}

const statusExpr = (/** @type {string} */ prop) => ['match', ['get', prop], 'good', STATUS_COLOR.good, 'warn', STATUS_COLOR.warn, 'bad', STATUS_COLOR.bad, 'off', STATUS_COLOR.off, STATUS_COLOR.unknown];

function baseStyle(land) {
  const t = THEME[theme];
  return {
    version: 8,
    projection: { type: 'globe' },
    sky: { 'atmosphere-blend': ['interpolate', ['linear'], ['zoom'], 0, 0.6, 5, 0.2, 7, 0] },
    sources: {
      land: { type: 'geojson', data: land || empty(), attribution: land ? 'Land: Natural Earth (public domain)' : '' },
      graticule: { type: 'geojson', data: graticule() },
      trails: { type: 'geojson', data: empty() }, links: { type: 'geojson', data: empty() },
      poles: { type: 'geojson', data: empty() }, entities: { type: 'geojson', data: empty() },
      pings: { type: 'geojson', data: empty() }, sel: { type: 'geojson', data: empty() },
    },
    layers: [
      { id: 'bg', type: 'background', paint: { 'background-color': t.bg } },
      { id: 'land', type: 'fill', source: 'land', paint: { 'fill-color': t.land } },
      { id: 'coast', type: 'line', source: 'land', paint: { 'line-color': t.coast, 'line-width': 0.8 } },
      { id: 'graticule', type: 'line', source: 'graticule', paint: { 'line-color': t.grat, 'line-width': ['case', ['get', 'major'], 1, 0.5] } },
      { id: 'trails', type: 'line', source: 'trails', layout: { 'line-cap': 'round', 'line-join': 'round' }, paint: { 'line-color': ['get', 'color'], 'line-width': 1.6, 'line-opacity': 0.55 } },
      { id: 'links-hit', type: 'line', source: 'links', paint: { 'line-color': '#000', 'line-opacity': 0, 'line-width': 14 } },
      { id: 'links', type: 'line', source: 'links', layout: { 'line-cap': 'round' },
        paint: { 'line-color': statusExpr('status'), 'line-width': ['case', ['get', 'selected'], 4, ['get', 'far'], 1.2, 2], 'line-opacity': ['case', ['get', 'selected'], 1, ['==', ['get', 'status'], 'off'], 0.35, ['get', 'far'], 0.5, 0.85] } },
      { id: 'poles', type: 'fill-extrusion', source: 'poles', minzoom: 9, paint: { 'fill-extrusion-color': ['get', 'color'], 'fill-extrusion-height': ['get', 'h'], 'fill-extrusion-base': 0, 'fill-extrusion-opacity': 0.7 } },
      { id: 'pings', type: 'circle', source: 'pings', paint: { 'circle-radius': ['get', 'r'], 'circle-color': 'rgba(0,0,0,0)', 'circle-stroke-width': 2, 'circle-stroke-color': ['get', 'color'], 'circle-stroke-opacity': ['get', 'o'] } },
      { id: 'sel', type: 'circle', source: 'sel', paint: { 'circle-radius': 18, 'circle-color': 'rgba(76,201,240,.18)', 'circle-stroke-width': 2, 'circle-stroke-color': '#4cc9f0' } },
      { id: 'ent-heading', type: 'symbol', source: 'entities', filter: ['has', 'heading'],
        layout: { 'icon-image': 'heading-arrow', 'icon-rotate': ['get', 'heading'], 'icon-rotation-alignment': 'map', 'icon-allow-overlap': true, 'icon-ignore-placement': true } },
      { id: 'ent-disc', type: 'circle', source: 'entities',
        paint: { 'circle-radius': 11, 'circle-color': t.disc, 'circle-opacity': 0.92, 'circle-stroke-width': 2.5, 'circle-stroke-color': statusExpr('status') } },
      { id: 'ent-icon', type: 'symbol', source: 'entities',
        layout: { 'icon-image': ['concat', 'kind-', ['get', 'kind']], 'icon-allow-overlap': true, 'icon-ignore-placement': true } },
      { id: 'link-labels', type: 'symbol', source: 'links', filter: ['!=', ['get', 'text'], ''],
        layout: { 'symbol-placement': 'line-center', 'text-field': ['get', 'text'], 'text-size': 11, 'text-padding': 4, 'text-rotation-alignment': 'viewport', 'text-allow-overlap': false },
        paint: { 'text-color': t.text, 'text-halo-color': t.halo, 'text-halo-width': 1.6 } },
      { id: 'ent-labels', type: 'symbol', source: 'entities',
        layout: { 'text-field': ['get', 'label'], 'text-size': 11.5, 'text-anchor': 'top', 'text-offset': [0, 1.25], 'text-max-width': 12, 'text-optional': true, 'symbol-sort-key': ['get', 'rank'] },
        paint: { 'text-color': t.text, 'text-halo-color': t.halo, 'text-halo-width': 1.6 } },
    ],
  };
}

/**
 * @param {HTMLElement} container
 * @param {{onStatus: (text: string) => void}} hooks
 * @returns {Promise<boolean>} false when WebGL is not available
 */
export async function initMap(container, hooks) {
  theme = currentTheme();
  let land = null;
  try { land = JSON.parse(await asset.text('vendor/ne_110m_land.geojson')); } catch (err) { console.warn('[dashboard] land outline not loaded', err); }
  try {
    if (asset.embedded) setWorkerUrl(asset.url('vendor/maplibre-gl-worker.mjs'));
    map = new MlMap({
      container, style: /** @type {any} */ (baseStyle(land)), center: [-79.03, 30], zoom: 1.6, maxPitch: 80,
      attributionControl: false, fadeDuration: 0, canvasContextAttributes: { antialias: true },
    });
  } catch (err) {
    console.warn('[dashboard] map could not start', err);
    return false;
  }
  const m = map;
  m.addControl(new NavigationControl({ visualizePitch: true }), 'top-right');
  m.addControl(new ScaleControl({ unit: 'metric' }), 'bottom-right');
  m.addControl(new AttributionControl({ compact: true }), 'bottom-right');
  // Tile and network errors must never break the page: note them and carry on.
  let tileErrors = 0;
  m.on('error', (e) => {
    const src = /** @type {any} */ (e).sourceId;
    if (src === 'osm' || src === 'dem' || src === 'dem-hs') { if (++tileErrors === 1) hooks.onStatus('Some map tiles could not be loaded. The offline base map stays in place.'); return; }
    console.warn('[dashboard] map:', e.error && e.error.message ? e.error.message : e);
  });
  m.on('click', (e) => {
    const pad = 6, box = /** @type {any} */ ([[e.point.x - pad, e.point.y - pad], [e.point.x + pad, e.point.y + pad]]);
    const ents = m.queryRenderedFeatures(box, { layers: ['ent-disc'] });
    if (ents.length) { select({ type: 'entity', id: String(ents[0].properties.id) }); return; }
    const ls = m.queryRenderedFeatures(box, { layers: ['links-hit'] });
    if (ls.length) { select({ type: 'link', id: String(ls[0].properties.id) }); return; }
    select(null);
  });
  for (const layer of ['ent-disc', 'links-hit']) {
    m.on('mouseenter', layer, () => { m.getCanvas().style.cursor = 'pointer'; });
    m.on('mouseleave', layer, () => { m.getCanvas().style.cursor = ''; });
  }
  m.on('zoomend', () => { dirty = true; });
  await new Promise((res) => { m.once('load', res); setTimeout(res, 6000); });
  ready = true;
  m.addImage('heading-arrow', makeArrow().data, { pixelRatio: 2 });
  for (const kind of Object.keys(SHAPES)) ensureIcon(kind);
  // In-map redraw loop: at most one source update per animation frame, however fast frames arrive.
  const loop = () => { requestAnimationFrame(loop); if (dirty && ready && !container.closest('[hidden]')) { dirty = false; redraw(); } };
  requestAnimationFrame(loop);
  on('frame', () => { dirty = true; });
  on('select', () => { dirty = true; });
  on('visibility', () => { dirty = true; });
  on('reset', () => { dirty = true; });
  /** @type {any} */ (window).__simMap = m; // handy in the browser console and in tests
  return true;
}

function currentTheme() {
  const forced = document.documentElement.dataset.theme;
  if (forced === 'dark' || forced === 'light') return forced;
  return matchMedia('(prefers-color-scheme: light)').matches ? 'light' : 'dark';
}

export function applyTheme() {
  theme = currentTheme();
  if (!map || !ready) return;
  const t = THEME[theme];
  map.setPaintProperty('bg', 'background-color', t.bg);
  map.setPaintProperty('land', 'fill-color', t.land);
  map.setPaintProperty('coast', 'line-color', t.coast);
  map.setPaintProperty('graticule', 'line-color', t.grat);
  map.setPaintProperty('ent-disc', 'circle-color', t.disc);
  const osmOn = !!map.getLayer('osm') && map.getLayoutProperty('osm', 'visibility') !== 'none';
  for (const id of ['ent-labels', 'link-labels']) {
    map.setPaintProperty(id, 'text-color', osmOn ? '#17202b' : t.text);
    map.setPaintProperty(id, 'text-halo-color', osmOn ? '#ffffff' : t.halo);
  }
}

/** Icons are added the first time a kind is seen, so unknown kinds get one too. @param {string} kind */
function ensureIcon(kind) {
  if (!map || iconsAdded.has(kind)) return;
  iconsAdded.add(kind);
  const ic = makeIcon(kind);
  map.addImage(`kind-${kind}`, ic.data, { pixelRatio: ic.pixelRatio });
}
/** @type {Set<string>} */ const iconsAdded = new Set();

// ---- Base layers -------------------------------------------------------------------

/** Ask one tile host if it is reachable, without failing loudly. @returns {Promise<boolean>} */
export function probeOnline() {
  return new Promise((resolve) => {
    const img = new Image();
    const timer = setTimeout(() => { img.src = ''; resolve(false); }, 3000);
    img.onload = () => { clearTimeout(timer); online = true; resolve(true); };
    img.onerror = () => { clearTimeout(timer); resolve(false); };
    img.referrerPolicy = 'origin';
    img.src = 'https://tile.openstreetmap.org/0/0/0.png';
  });
}
export const isOnline = () => online;

function ensureOnlineSources() {
  if (!map) return;
  if (!map.getSource('osm')) {
    map.addSource('osm', { type: 'raster', tiles: [OSM_TILES], tileSize: 256, maxzoom: 19, attribution: '© <a href="https://www.openstreetmap.org/copyright" target="_blank" rel="noopener">OpenStreetMap</a> contributors' });
    map.addLayer({ id: 'osm', type: 'raster', source: 'osm', layout: { visibility: 'none' } }, 'graticule');
  }
  if (!map.getSource('dem')) {
    const dem = { type: 'raster-dem', tiles: [DEM_TILES], encoding: 'terrarium', tileSize: 256, maxzoom: 14, attribution: 'Terrain: <a href="https://registry.opendata.aws/terrain-tiles/" target="_blank" rel="noopener">AWS Terrain Tiles</a> (Mapzen and others)' };
    map.addSource('dem', /** @type {any} */ (dem));
    map.addSource('dem-hs', /** @type {any} */ (dem));
    map.addLayer({ id: 'hillshade', type: 'hillshade', source: 'dem-hs', layout: { visibility: 'none' }, paint: { 'hillshade-exaggeration': 0.45, 'hillshade-shadow-color': '#1d2733' } }, 'graticule');
  }
}

/** @param {'osm'|'hillshade'|'terrain'|'graticule'} which @param {boolean} onOff */
export function setBase(which, onOff) {
  if (!map || !ready) return;
  try {
    if (which === 'graticule') { map.setLayoutProperty('graticule', 'visibility', onOff ? 'visible' : 'none'); return; }
    if (onOff) ensureOnlineSources();
    if (which === 'osm' && map.getLayer('osm')) {
      map.setLayoutProperty('osm', 'visibility', onOff ? 'visible' : 'none');
      for (const id of ['land', 'coast']) map.setLayoutProperty(id, 'visibility', onOff ? 'none' : 'visible');
      applyTheme();
    } else if (which === 'hillshade' && map.getLayer('hillshade')) {
      map.setLayoutProperty('hillshade', 'visibility', onOff ? 'visible' : 'none');
    } else if (which === 'terrain') {
      if (onOff && map.getSource('dem')) { map.setTerrain({ source: 'dem', exaggeration: 1.4 }); if (map.getPitch() < 30) map.easeTo({ pitch: 60, duration: 600 }); }
      else { map.setTerrain(null); }
    }
  } catch (err) { console.warn('[dashboard] base layer change failed', err); }
}

/** @param {'globe'|'mercator'} type */
export function setProjection(type) { if (map && ready) map.setProjection({ type }); }

/** @param {'labels'|'trails'|'links'} what @param {boolean} onOff */
export function setShow(what, onOff) {
  show[what] = onOff;
  if (!map || !ready) return;
  const vis = onOff ? 'visible' : 'none';
  if (what === 'labels') for (const id of ['ent-labels', 'link-labels']) map.setLayoutProperty(id, 'visibility', vis);
  if (what === 'trails') map.setLayoutProperty('trails', 'visibility', vis);
  if (what === 'links') for (const id of ['links', 'links-hit', 'link-labels']) map.setLayoutProperty(id, 'visibility', id === 'link-labels' && !show.labels ? 'none' : vis);
}

// ---- Camera ------------------------------------------------------------------------

export function flyTo(lat, lon, zoom) {
  if (!map) return;
  map.flyTo({ center: [lon, lat], zoom: zoom ?? Math.max(map.getZoom(), 11), duration: 900, essential: false });
}

/** Fit entities. `localOnly` leaves out satellites and anything far from the scenario origin. */
export function fit(localOnly) {
  if (!map) return;
  const o = store.meta.origin;
  let w = Infinity, s = Infinity, e = -Infinity, n = -Infinity, count = 0;
  for (const en of store.entities.values()) {
    if (isSolar(en) || typeof en.lat !== 'number' || typeof en.lon !== 'number') continue;
    if (localOnly && ((en.alt_m || 0) > 100000 || (o && haversine(o.lat, o.lon, en.lat, en.lon) > 150000))) continue;
    w = Math.min(w, en.lon); e = Math.max(e, en.lon); s = Math.min(s, en.lat); n = Math.max(n, en.lat); count++;
  }
  if (!count) { if (o) flyTo(o.lat, o.lon, o.zoom ?? 11); return; }
  if (!localOnly && (e - w > 120 || n - s > 80)) { map.flyTo({ center: [(w + e) / 2, Math.max(-60, Math.min(60, (s + n) / 2))], zoom: 1.4, pitch: 0, bearing: 0, duration: 900 }); return; }
  map.fitBounds([[w, s], [e, n]], { padding: { top: 70, bottom: 70, left: 70, right: 70 }, maxZoom: 14.5, duration: 900 });
}

export function resize() { if (map) map.resize(); }

// ---- Field overlay -----------------------------------------------------------------

/**
 * Show a rendered field grid. A MapLibre "canvas" source is used rather than an image
 * source with a data: URL, because MapLibre fetches image URLs and a strict
 * Content-Security-Policy (connect-src) would block that.
 * @param {HTMLCanvasElement|null} canvas @param {number[][]} [corners] TL, TR, BR, BL as [lon, lat]
 */
export function setFieldImage(canvas, corners) {
  if (!map || !ready) return;
  if (!canvas || !corners) { if (map.getLayer('field')) map.setLayoutProperty('field', 'visibility', 'none'); return; }
  let src = /** @type {any} */ (map.getSource('field'));
  if (src && fieldCanvas !== canvas) { map.removeLayer('field'); map.removeSource('field'); src = null; }
  if (!src) {
    fieldCanvas = canvas;
    map.addSource('field', /** @type {any} */ ({ type: 'canvas', canvas, coordinates: corners, animate: false }));
    map.addLayer({ id: 'field', type: 'raster', source: 'field', paint: { 'raster-opacity': fieldOpacity, 'raster-fade-duration': 0, 'raster-resampling': 'linear' } }, 'trails');
    src = map.getSource('field');
  } else {
    src.setCoordinates(corners);
  }
  // The canvas was repainted: let the source upload it, then stop re-reading it every frame.
  src.play();
  clearTimeout(fieldTimer);
  fieldTimer = window.setTimeout(() => { try { src.pause(); } catch { /* source was replaced */ } }, 300);
  map.setLayoutProperty('field', 'visibility', 'visible');
  map.triggerRepaint();
}
/** @type {HTMLCanvasElement|null} */ let fieldCanvas = null;
let fieldTimer = 0;
let fieldOpacity = 0.65;
export function setFieldOpacity(v) {
  fieldOpacity = v;
  if (map && ready && map.getLayer('field')) map.setPaintProperty('field', 'raster-opacity', v);
}

// ---- Per-frame redraw ----------------------------------------------------------------

function setData(id, data) {
  const src = /** @type {any} */ (map && map.getSource(id));
  if (src) src.setData(data);
}

function redraw() {
  if (!map) return;
  const ents = [], poles = [], sel = [];
  const selected = store.selected;
  const zoom = map.getZoom();
  // Ground reference for altitude poles when the frame gives no height above ground:
  // the lowest entity in the same half-degree cell.
  /** @type {Map<string, number>} */ const ground = new Map();
  const cell = (/** @type {any} */ e) => `${Math.floor(e.lat * 2)}/${Math.floor(e.lon * 2)}`;
  for (const e of store.entities.values()) {
    if (isSolar(e) || typeof e.lat !== 'number' || typeof e.alt_m !== 'number' || e.alt_m > 50000) continue;
    const k = cell(e), g = ground.get(k);
    if (g === undefined || e.alt_m < g) ground.set(k, e.alt_m);
  }
  const many = store.entities.size > 120;
  for (const e of store.entities.values()) {
    if (isSolar(e) || typeof e.lat !== 'number' || typeof e.lon !== 'number' || !visible(e)) continue;
    const kind = e.kind || 'other', status = normStatus(e.status);
    ensureIcon(kind);
    const isSel = !!selected && selected.type === 'entity' && selected.id === e.id;
    /** @type {Record<string, any>} */
    const props = { id: e.id, kind, status, label: e.label || e.id, rank: isSel ? 0 : status === 'bad' ? 1 : status === 'warn' ? 2 : many && e.props && e.props.extra ? 9 : 3 };
    if (typeof e.heading_deg === 'number') props.heading = e.heading_deg;
    ents.push({ type: 'Feature', properties: props, geometry: { type: 'Point', coordinates: [e.lon, e.lat] } });
    if (isSel) sel.push({ type: 'Feature', properties: {}, geometry: { type: 'Point', coordinates: [e.lon, e.lat] } });
    if (zoom >= 9 && typeof e.alt_m === 'number' && e.alt_m < 50000) {
      const agl = e.props && typeof e.props.agl_m === 'number' ? e.props.agl_m : e.alt_m - (ground.get(cell(e)) ?? e.alt_m);
      if (agl > 5) {
        // A thin column from the ground to the entity's height; width follows zoom so it stays about 3 px.
        const mPerPx = 156543 * Math.cos(e.lat * Math.PI / 180) / 2 ** (zoom + 1);
        const dLat = 1.5 * mPerPx / 111190, dLon = dLat / Math.cos(e.lat * Math.PI / 180);
        poles.push({ type: 'Feature', properties: { h: agl, color: STATUS_COLOR[status] }, geometry: { type: 'Polygon', coordinates: [[[e.lon - dLon, e.lat - dLat], [e.lon + dLon, e.lat - dLat], [e.lon + dLon, e.lat + dLat], [e.lon - dLon, e.lat + dLat], [e.lon - dLon, e.lat - dLat]]] } });
      }
    }
  }
  setData('entities', { type: 'FeatureCollection', features: ents });
  setData('poles', { type: 'FeatureCollection', features: poles });

  const links = [];
  if (show.links) {
    for (const l of store.links.values()) {
      const a = store.entities.get(l.from), b = store.entities.get(l.to);
      if (!a || !b || isSolar(a) || isSolar(b) || !visible(l) || !visible(a) || !visible(b)) continue;
      if (typeof a.lat !== 'number' || typeof b.lat !== 'number' || typeof a.lon !== 'number' || typeof b.lon !== 'number') continue;
      const d = haversine(a.lat, a.lon, b.lat, b.lon);
      const far = d > 50000;
      const coords = far ? greatCircle(a.lat, a.lon, b.lat, b.lon, Math.min(96, 8 + Math.round(d / 120000))) : [[a.lon, a.lat], [b.lon, b.lat]];
      const isSel = !!selected && selected.type === 'link' && selected.id === l.id;
      // Links to anything in orbit (GNSS, GEO) are many and long: keep their labels for selection only.
      const orbital = (a.alt_m || 0) > 100000 || (b.alt_m || 0) > 100000;
      const text = isSel || !orbital || (l.kind !== 'gnss' && !many) ? metricLabel(mainMetric(l.metrics)) : '';
      links.push({ type: 'Feature', properties: { id: l.id, status: normStatus(l.status), far: far && orbital, selected: isSel, text }, geometry: { type: 'LineString', coordinates: coords } });
    }
  }
  setData('links', { type: 'FeatureCollection', features: links });

  const trails = [];
  if (show.trails) {
    for (const [id, pts] of store.trails) {
      const e = store.entities.get(id);
      if (!e || pts.length < 2 || !visible(e)) continue;
      trails.push({ type: 'Feature', properties: { color: kindColor(e.kind || 'other') }, geometry: { type: 'LineString', coordinates: pts } });
    }
  }
  setData('trails', { type: 'FeatureCollection', features: trails });

  // Recent located events pulse for 20 simulated seconds.
  const pings = [], now = store.frame ? store.frame.t_ms : 0;
  for (let i = store.events.length - 1; i >= 0 && pings.length < 24; i--) {
    const ev = store.events[i], age = now - ev.t_ms;
    if (age > 20000) break;
    if (age < 0 || typeof ev.lat !== 'number' || typeof ev.lon !== 'number') continue;
    const f = age / 20000;
    pings.push({ type: 'Feature', properties: { r: 14 + 22 * f, o: 0.9 * (1 - f), color: ev.severity === 'alert' ? STATUS_COLOR.bad : ev.severity === 'warn' ? STATUS_COLOR.warn : '#5aa9e6' }, geometry: { type: 'Point', coordinates: [ev.lon, ev.lat] } });
  }
  setData('pings', { type: 'FeatureCollection', features: pings });
  setData('sel', { type: 'FeatureCollection', features: sel });

  if (store.follow) {
    const f = store.entities.get(store.follow);
    if (f && typeof f.lat === 'number' && typeof f.lon === 'number' && !map.isMoving()) map.jumpTo({ center: [f.lon, f.lat] });
  }
}
