// Built-in demo data so the dashboard can be used with no server.
//
// Written only from the frame contract in docs/sim-platform.md. The numbers here are
// plausible placeholders made by simple formulas, NOT the platform's models: they exist
// to exercise every dashboard feature. Nothing is transmitted; the "interference source"
// is a number in this file.
//
// Every frame is a pure function of its index (noise is hashed from the index), so the
// player can seek anywhere and the same index always gives the same frame.
// @ts-check

const AJAX = { lat: 43.85, lon: -79.03 };
const KM_PER_DEG_LAT = 111.19;
const AU_LIGHT_S = 499.004784;

/** Deterministic noise in [-1, 1] from two integers. */
function noise(i, salt) {
  let x = (Math.imul(i | 0, 0x9e3779b1) ^ Math.imul(salt | 0, 0x85ebca6b)) >>> 0;
  x ^= x >>> 16; x = Math.imul(x, 0x7feb352d); x ^= x >>> 15; x = Math.imul(x, 0x846ca68b); x ^= x >>> 16;
  return (x >>> 0) / 2147483648 - 1;
}
/** Smooth noise: interpolates hashed values every `period` frames. */
function smooth(i, salt, period) {
  const a = Math.floor(i / period), f = i / period - a, s = f * f * (3 - 2 * f);
  return noise(a, salt) * (1 - s) + noise(a + 1, salt) * s;
}
const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
const r1 = (v) => Math.round(v * 10) / 10;
const r2 = (v) => Math.round(v * 100) / 100;
function distKm(aLat, aLon, bLat, bLon) {
  const dy = (aLat - bLat) * KM_PER_DEG_LAT, dx = (aLon - bLon) * KM_PER_DEG_LAT * Math.cos(aLat * Math.PI / 180);
  return Math.hypot(dx, dy);
}
function offset(lat, lon, eastKm, northKm) {
  return { lat: lat + northKm / KM_PER_DEG_LAT, lon: lon + eastKm / (KM_PER_DEG_LAT * Math.cos(lat * Math.PI / 180)) };
}
const scoreStatus = (s) => (s >= 70 ? 'good' : s >= 40 ? 'warn' : 'bad');
const CAUSE_TEXT = { wideband_noise: 'wideband noise', gnss_interference: 'GNSS-band interference', range: 'range', none: 'none' };

export const MOCK_SCENARIOS = [
  { id: 'ajax-demo', title: 'Ajax demo (mock)' },
  { id: 'ajax-busy', title: 'Ajax demo, 300 extra entities (mock)' },
];

/**
 * @param {{scenario?: string, frameMs?: number, extra?: number}} [opts]
 */
export function createMock(opts = {}) {
  const scenario = opts.scenario === 'ajax-busy' ? 'ajax-busy' : 'ajax-demo';
  const frameMs = opts.frameMs || (scenario === 'ajax-busy' ? 50 : 250);
  const extra = opts.extra ?? (scenario === 'ajax-busy' ? 300 : 0);
  const durationMs = 600000;
  const count = Math.floor(durationMs / frameMs) + 1;
  const startUtc = Date.UTC(2027, 0, 15, 14, 0, 0);

  const meta = {
    scenario, title: scenario === 'ajax-busy' ? 'Ajax demo, busy (mock data)' : 'Ajax demo (mock data)',
    description: 'Built-in demo: two drones, sensor nodes, a simulated interference source, LoRa, HF, GEO and deep-space links.',
    duration_ms: durationMs, frame_ms: frameMs, start_utc: new Date(startUtc).toISOString().replace('.000Z', 'Z'),
    origin: { lat: AJAX.lat, lon: AJAX.lon, zoom: 12.4 },
    modules: [
      { name: 'rf-world', kind: 'world', title: 'RF world' }, { name: 'link-health', kind: 'analysis', title: 'Link health' },
      { name: 'fusion', kind: 'analysis', title: 'Fusion' }, { name: 'sig-gnss', kind: 'signal', title: 'GNSS' },
      { name: 'sig-lora', kind: 'signal', title: 'LoRa' }, { name: 'sig-hf', kind: 'signal', title: 'HF' },
      { name: 'sig-sat', kind: 'signal', title: 'Satellite' }, { name: 'sig-deepspace', kind: 'signal', title: 'Deep space' },
      { name: 'netsim', kind: 'network', title: 'Network' },
    ],
    scenarios: MOCK_SCENARIOS,
    notice: 'Simulation only. Nothing is transmitted. Demo data from the built-in mock generator, not from the models.',
  };

  const gcs = { lat: 43.8505, lon: -79.0305, alt: 92 };
  const int1 = { ...offset(AJAX.lat, AJAX.lon, 1.6, 1.3), on: [90, 240] };   // 2.4 GHz, seconds
  const int2 = { ...offset(AJAX.lat, AJAX.lon, -1.1, -0.6), on: [330, 400] }; // L1
  const nodes = [[-2.2, 1.6], [2.4, 2.1], [2.9, -0.9], [-0.4, -2.0], [-2.8, -0.8]].map(([e, n], k) => ({ id: `n${k + 1}`, ...offset(AJAX.lat, AJAX.lon, e, n) }));
  const gw = offset(AJAX.lat, AJAX.lon, -3.4, 2.6);
  const loraNodes = [[-5.5, 4.0], [0.8, 4.6], [-4.6, -2.4]].map(([e, n], k) => ({ id: `lora${k + 1}`, ...offset(AJAX.lat, AJAX.lon, e, n) }));
  const tor = { lat: 43.6532, lon: -79.3832 }, van = { lat: 49.2827, lon: -123.1207 };
  const geo = { lat: 0, lon: -107.3, alt: 35786000 };
  const gnssSats = [[55, -40, 1], [20, -110, 2], [62, -95, 3], [5, -65, 4], [38, -150, 5]];

  const active = (src, t) => t >= src.on[0] && t < src.on[1];

  function dronePos(k, t) {
    if (k === 0) { // racetrack around the origin
      const a = t / 95 * 2 * Math.PI;
      const p = offset(AJAX.lat, AJAX.lon, 1.9 * Math.cos(a), 1.3 * Math.sin(a));
      const hdg = (Math.atan2(-1.9 * Math.sin(a), 1.3 * Math.cos(a)) * 180 / Math.PI + 360) % 360;
      return { ...p, alt: 170 + 25 * Math.sin(t / 40), hdg, speed: 9.5 + Math.sin(t / 17) };
    }
    const u = Math.sin(t / 70 * Math.PI); // out and back toward the lake
    const p = offset(AJAX.lat, AJAX.lon, -0.4 + 2.6 * u, -0.5 - 2.0 * Math.abs(u));
    const du = Math.cos(t / 70 * Math.PI);
    const hdg = (Math.atan2(2.6 * du, -2.0 * Math.sign(u || 1) * du) * 180 / Math.PI + 360) % 360;
    return { ...p, alt: 140 + 20 * Math.cos(t / 33), hdg, speed: 7.5 + Math.cos(t / 23) };
  }

  /** Control link numbers for drone k at frame i. */
  function control(k, i) {
    const t = i * frameMs / 1000, p = dronePos(k, t);
    const dG = distKm(p.lat, p.lon, gcs.lat, gcs.lon), dI = distKm(p.lat, p.lon, int1.lat, int1.lon);
    const rssi = -58 - 20 * Math.log10(dG + 0.25) + 0.8 * smooth(i, 11 + k, 40);
    const pen = active(int1, t) ? 26 / (1 + (dI / 1.3) ** 2) : 0;
    const snr = rssi + 92 - pen + 0.4 * smooth(i, 21 + k, 24);
    const lq = clamp(Math.round((snr - 2) * 5.5), 0, 100);
    const score = clamp(Math.round((snr - 1) * 3.6), 0, 100);
    const degraded = score < 70;
    const cause = !degraded ? 'none' : pen > 6 ? 'wideband_noise' : 'range';
    const confidence = !degraded ? 0 : cause === 'wideband_noise' ? r2(clamp(0.55 + pen / 60, 0, 0.95)) : 0.6;
    return { p, rssi: r1(rssi), snr: r1(snr), lq, score, status: scoreStatus(score), cause, confidence, truth: pen > 6 ? 'wideband_noise' : 'none' };
  }

  function gnss(k, i) {
    const t = i * frameMs / 1000, p = dronePos(k, t), on = active(int2, t);
    const dI = distKm(p.lat, p.lon, int2.lat, int2.lon);
    const drop = on ? 16 / (1 + (dI / 1.8) ** 2) : 0;
    const cn0 = 44 - drop + 0.8 * smooth(i, 31 + k, 6);
    const sats = Math.round(clamp(11 - drop / 2.2 + smooth(i, 41 + k, 30), 3, 14));
    const hdop = r2(clamp(0.8 + drop / 9 + 0.1 * smooth(i, 51 + k, 20), 0.6, 9));
    const score = clamp(Math.round((cn0 - 22) * 4.6), 0, 100);
    return { cn0: r1(cn0), sats, hdop, score, status: scoreStatus(score), drop };
  }

  function planets(t) {
    const days = t / 86400 + 5493; // days since J2000 for the mock start date, good enough for a demo
    const e = 1.7535 + 2 * Math.PI * days / 365.256, m = 6.2038 + 2 * Math.PI * days / 686.98;
    return { earth: [Math.cos(e), Math.sin(e), 0], mars: [1.5237 * Math.cos(m), 1.5237 * Math.sin(m), 0.02] };
  }

  /** @param {number} i frame index */
  function frame(i) {
    i = clamp(Math.round(i), 0, count - 1);
    const tMs = i * frameMs, t = tMs / 1000;
    const on1 = active(int1, t), on2 = active(int2, t);
    /** @type {any[]} */ const entities = [];
    /** @type {any[]} */ const links = [];
    /** @type {any[]} */ const series = [];
    /** @type {any[]} */ const events = [];

    entities.push({ id: 'gcs1', module: 'rf-world', kind: 'station', label: 'gcs1 (ground station)', frame: 'earth', lat: gcs.lat, lon: gcs.lon, alt_m: gcs.alt, status: 'good', props: { role: 'ground control', antenna_gain_dbi: 8 } });

    const worst = { score: 100, id: '' };
    for (let k = 0; k < 2; k++) {
      const id = `d${k + 1}`, c = control(k, i), g = gnss(k, i);
      const st = c.status === 'bad' || g.status === 'bad' ? 'bad' : c.status === 'warn' || g.status === 'warn' ? 'warn' : 'good';
      entities.push({ id, module: 'rf-world', kind: 'drone', label: `${id} (friendly)`, frame: 'earth', lat: c.p.lat, lon: c.p.lon, alt_m: r1(c.p.alt), status: st, heading_deg: r1(c.p.hdg),
        props: { friendly: true, speed_mps: r1(c.p.speed), agl_m: r1(c.p.alt - 90), gnss_sats: g.sats, hdop: g.hdop } });
      links.push({ id: `${id}/control`, module: 'link-health', kind: 'control', from: 'gcs1', to: id, status: c.status, label: '2.4 GHz control',
        metrics: { rssi_dbm: c.rssi, snr_db: c.snr, lq_pct: c.lq, score: c.score, delay_s: 0.004 },
        props: { cause: c.cause, confidence: c.confidence, truth_cause: c.truth } });
      const vsnr = r1(c.snr - 6), vscore = clamp(Math.round((vsnr - 3) * 3.4), 0, 100);
      links.push({ id: `${id}/video`, module: 'link-health', kind: 'video', from: id, to: 'gcs1', status: scoreStatus(vscore), label: '5.8 GHz video',
        metrics: { snr_db: vsnr, bitrate_bps: Math.round(clamp(vsnr * 0.5e6, 0.2e6, 8e6)), score: vscore, delay_s: 0.045 }, props: { cause: vscore < 70 ? 'range' : 'none', confidence: vscore < 70 ? 0.5 : 0 } });
      series.push({ key: `${id}/control/snr_db`, value: c.snr }, { key: `${id}/control/rssi_dbm`, value: c.rssi }, { key: `${id}/control/score`, value: c.score },
        { key: `${id}/gnss/cn0_dbhz`, value: g.cn0 }, { key: `${id}/gnss/score`, value: g.score }, { key: `${id}/alt_m`, value: r1(c.p.alt) });
      if (c.score < worst.score) { worst.score = c.score; worst.id = id; }
      if (i > 0) {
        const prev = control(k, i - 1), gp = gnss(k, i - 1);
        if (prev.status !== c.status) {
          if (c.status === 'good') events.push({ t_ms: tMs, module: 'link-health', severity: 'info', kind: 'link_recovered', text: `${id} control link recovered (score ${c.score})`, lat: c.p.lat, lon: c.p.lon, entity: id });
          else events.push({ t_ms: tMs, module: 'link-health', severity: c.status === 'bad' ? 'alert' : 'warn', kind: 'link_degraded',
            text: `${id} control link ${c.status === 'bad' ? 'badly degraded' : 'degraded'} (score ${c.score}). Likely cause: ${CAUSE_TEXT[c.cause]} (confidence ${Math.round(c.confidence * 100)}%)`, lat: c.p.lat, lon: c.p.lon, entity: id });
        }
        if (gp.status !== g.status) {
          events.push({ t_ms: tMs, module: 'sig-gnss', severity: g.status === 'good' ? 'info' : g.status === 'bad' ? 'alert' : 'warn', kind: 'gnss_status',
            text: g.status === 'good' ? `${id} GNSS back to normal (C/N0 ${g.cn0} dB-Hz)` : `${id} GNSS degraded: C/N0 ${g.cn0} dB-Hz, ${g.sats} satellites. Likely cause: ${CAUSE_TEXT.gnss_interference}`, lat: c.p.lat, lon: c.p.lon, entity: id });
        }
      }
    }

    nodes.forEach((n, k) => {
      const hears = (on1 && distKm(n.lat, n.lon, int1.lat, int1.lon) < 3.2) || (on2 && distKm(n.lat, n.lon, int2.lat, int2.lon) < 2.6);
      entities.push({ id: n.id, module: 'rf-world', kind: 'node', label: `${n.id} sensor`, frame: 'earth', lat: n.lat, lon: n.lon, alt_m: 95 + k * 3, status: k === 4 && t > 450 ? 'off' : hears ? 'warn' : 'good',
        props: { receive_only: true, noise_floor_dbm: r1(-101 + (hears ? 14 : 0) + smooth(i, 60 + k, 10)), battery_pct: Math.round(96 - k * 4 - t / 60) } });
    });

    entities.push({ id: 'int1', module: 'rf-world', kind: 'interferer', label: 'Interference source, 2.4 GHz (simulated)', frame: 'earth', lat: int1.lat, lon: int1.lon, alt_m: 96, status: on1 ? 'bad' : 'off',
      props: { active: on1, band: '2.4 GHz', bandwidth_hz: 20e6, eirp_dbm: 30, simulated: true } });
    entities.push({ id: 'int2', module: 'rf-world', kind: 'interferer', label: 'Interference source, L1 (simulated)', frame: 'earth', lat: int2.lat, lon: int2.lon, alt_m: 94, status: on2 ? 'bad' : 'off',
      props: { active: on2, band: 'L1 1575.42 MHz', eirp_dbm: 10, simulated: true } });

    const trackOn = t >= int1.on[0] + 6 && t < int1.on[1] + 5;
    if (trackOn) {
      const age = t - int1.on[0] - 6, spread = 0.5 / (1 + age / 12);
      const tp = offset(int1.lat, int1.lon, spread * smooth(i, 71, 12), spread * smooth(i, 72, 12));
      entities.push({ id: 'trk-7', module: 'fusion', kind: 'track', label: 'trk-7 unknown emitter', frame: 'earth', lat: tp.lat, lon: tp.lon, alt_m: 96, status: 'warn',
        props: { band: '2.4 GHz', classification: 'wideband noise', confidence: r2(clamp(0.5 + age / 60, 0, 0.93)), position_error_m: Math.round(600 * spread + 60), nodes_hearing: 3 } });
    }
    const tStart = Math.ceil((int1.on[0] + 6) * 1000 / frameMs), tEnd = Math.ceil((int1.on[1] + 5) * 1000 / frameMs);
    if (i === tStart) events.push({ t_ms: tMs, module: 'fusion', severity: 'warn', kind: 'detection', text: 'Detection: unknown emitter, 2.4 GHz wideband, heard by 3 nodes', lat: int1.lat, lon: int1.lon, entity: 'trk-7' });
    if (i === tEnd) events.push({ t_ms: tMs, module: 'fusion', severity: 'info', kind: 'track_lost', text: 'Track trk-7 ended: emitter no longer heard', lat: int1.lat, lon: int1.lon });
    if (i === 0) events.push({ t_ms: 0, module: 'simkit', severity: 'info', kind: 'scenario', text: `Scenario "${scenario}" started (mock data)` });
    if (i === Math.ceil(450000 / frameMs)) events.push({ t_ms: tMs, module: 'rf-world', severity: 'warn', kind: 'node_offline', text: 'n5 stopped reporting', lat: nodes[4].lat, lon: nodes[4].lon, entity: 'n5' });

    // GNSS satellites (sub-satellite points drift slowly) and their links to d1.
    const g0 = gnss(0, i);
    gnssSats.forEach(([lat, lon, n]) => {
      const id = `G${String(n).padStart(2, '0')}`;
      entities.push({ id, module: 'sig-gnss', kind: 'satellite', label: `GPS ${id}`, frame: 'earth', lat: clamp(lat + 3 * Math.sin(t / 300 + n), -55, 55 + 10), lon: lon + t / 120 * (n % 2 ? 1 : -1), alt_m: 20200000, status: 'good', props: { constellation: 'GPS', prn: n } });
      const cn0 = r1(g0.cn0 - (n * 1.3) % 5 + 0.6 * noise(i, 80 + n));
      links.push({ id: `d1/gnss/${id}`, module: 'sig-gnss', kind: 'gnss', from: id, to: 'd1', status: cn0 > 37 ? 'good' : cn0 > 30 ? 'warn' : 'bad', label: `${id} L1 C/A`, metrics: { cn0_dbhz: cn0, elevation_deg: 20 + n * 11 }, props: {} });
    });

    // LoRa.
    entities.push({ id: 'gw1', module: 'sig-lora', kind: 'gateway', label: 'gw1 LoRa gateway', frame: 'earth', lat: gw.lat, lon: gw.lon, alt_m: 118, status: 'good', props: { band: '915 MHz', antenna_height_m: 22 } });
    loraNodes.forEach((n, k) => {
      const d = distKm(n.lat, n.lon, gw.lat, gw.lon);
      const rssi = r1(-74 - 32 * Math.log10(d + 0.3) + 2 * smooth(i, 90 + k, 14)), snr = r1(clamp(rssi + 124, -20, 12) - 4);
      const sf = snr > 0 ? 7 : snr > -7.5 ? 9 : 12, score = clamp(Math.round((snr + 20) * 4), 0, 100);
      entities.push({ id: n.id, module: 'sig-lora', kind: 'node', label: `${n.id} LoRa node`, frame: 'earth', lat: n.lat, lon: n.lon, alt_m: 100, status: scoreStatus(score), props: { spreading_factor: sf, uplink_interval_s: 60 } });
      links.push({ id: `${n.id}/lora`, module: 'sig-lora', kind: 'lora', from: n.id, to: 'gw1', status: scoreStatus(score), label: `LoRa SF${sf}`, metrics: { rssi_dbm: rssi, snr_db: snr, sf, airtime_s: sf === 7 ? 0.062 : sf === 9 ? 0.206 : 1.483, loss_pct: clamp(Math.round(40 - score / 2.2), 0, 100), score }, props: {} });
      if (k === 0) series.push({ key: `${n.id}/lora/snr_db`, value: snr });
    });

    // HF Toronto to Vancouver.
    const muf = r1(17.5 + 5 * Math.sin(t / 190) + 0.4 * smooth(i, 101, 30)), freq = 14.1;
    const hfSnr = r1(freq < muf ? 16 - 0.9 * Math.abs(muf * 0.85 - freq) + 2 * smooth(i, 102, 9) : -4 + 2 * smooth(i, 102, 9));
    const hfScore = clamp(Math.round((hfSnr + 2) * 5), 0, 100);
    entities.push({ id: 'hf-tor', module: 'sig-hf', kind: 'station', label: 'HF Toronto', frame: 'earth', lat: tor.lat, lon: tor.lon, alt_m: 105, status: 'good', props: { antenna: 'dipole', power_w: 100, simulated: true } });
    entities.push({ id: 'hf-van', module: 'sig-hf', kind: 'station', label: 'HF Vancouver', frame: 'earth', lat: van.lat, lon: van.lon, alt_m: 40, status: scoreStatus(hfScore), props: { antenna: 'dipole', noise_dbm_hz: -128 } });
    links.push({ id: 'hf/tor-van', module: 'sig-hf', kind: 'hf', from: 'hf-tor', to: 'hf-van', status: scoreStatus(hfScore), label: 'HF 14.1 MHz, 2 hops F2',
      metrics: { snr_db: hfSnr, muf_mhz: muf, freq_mhz: freq, hops: 2, delay_s: 0.0125, score: hfScore }, props: { cause: freq < muf ? 'none' : 'above_muf', path_km: 3360 } });
    series.push({ key: 'hf/tor-van/snr_db', value: hfSnr }, { key: 'hf/tor-van/muf_mhz', value: muf });

    // GEO broadcast satellite.
    const rain = r1(clamp(2.2 * Math.max(0, Math.sin((t - 200) / 80)) + 0.2 * smooth(i, 111, 10), 0, 9)), margin = r1(5.1 - rain);
    entities.push({ id: 'geo1', module: 'sig-sat', kind: 'satellite', label: 'GEO broadcast, 107.3° W', frame: 'earth', lat: geo.lat, lon: geo.lon, alt_m: geo.alt, status: 'good', props: { orbit: 'GEO', band: 'Ku', eirp_dbw: 51 } });
    links.push({ id: 'geo1/downlink', module: 'sig-sat', kind: 'satcom', from: 'geo1', to: 'gcs1', status: margin > 3 ? 'good' : margin > 0 ? 'warn' : 'bad', label: 'Ku downlink, DVB-S2 QPSK 3/4',
      metrics: { margin_db: margin, cn0_dbhz: r1(84.2 - rain), rain_fade_db: rain, elevation_deg: 32.6, delay_s: 0.1262 }, props: { modcod: 'QPSK 3/4', receive_only: true } });
    series.push({ key: 'geo1/downlink/margin_db', value: margin });

    // TCP between Ajax and Vancouver riding the GEO hop.
    const rtt = r2(0.56 + 0.02 * smooth(i, 121, 6)), cwnd = Math.round(clamp(10 + (t % 47) * 1.6, 10, 80));
    links.push({ id: 'tcp/ajax-van', module: 'netsim', kind: 'tcp', from: 'gcs1', to: 'hf-van', status: 'good', label: 'TCP via GEO hop',
      metrics: { rtt_s: rtt, cwnd_segments: cwnd, goodput_bps: Math.round(cwnd * 1460 * 8 / rtt), retransmits: Math.floor(t / 47) }, props: { stack: 'smoltcp' } });

    // Solar frame: Sun, Earth, Mars and the deep-space link.
    const pl = planets(t), rangeAu = Math.hypot(pl.earth[0] - pl.mars[0], pl.earth[1] - pl.mars[1], pl.earth[2] - pl.mars[2]), light = r1(rangeAu * AU_LIGHT_S);
    entities.push({ id: 'sun', module: 'sig-deepspace', kind: 'star', label: 'Sun', frame: 'solar', pos_au: [0, 0, 0], status: 'unknown', props: {} });
    entities.push({ id: 'earth', module: 'sig-deepspace', kind: 'planet', label: 'Earth', frame: 'solar', pos_au: pl.earth.map((v) => Math.round(v * 1e5) / 1e5), status: 'good', props: { station: 'DSN 34 m (model)' } });
    entities.push({ id: 'mars', module: 'sig-deepspace', kind: 'planet', label: 'Mars', frame: 'solar', pos_au: pl.mars.map((v) => Math.round(v * 1e5) / 1e5), status: 'good', props: { asset: 'orbiter relay (model)' } });
    const contact = (t % 300) < 210;
    links.push({ id: 'ds/earth-mars', module: 'sig-deepspace', kind: 'deepspace', from: 'earth', to: 'mars', status: contact ? 'good' : 'off', label: 'X-band, 34 m dish',
      metrics: { delay_s: light, range_au: r2(rangeAu), rx_dbm: r1(-148 - 20 * Math.log10(rangeAu)), rate_bps: contact ? 500000 : 0, margin_db: 3.4 }, props: { contact_window: contact } });
    const delivered = Math.max(0, Math.floor((t - light) / 20)), sent = Math.floor(t / 20);
    links.push({ id: 'bp/earth-mars', module: 'netsim', kind: 'bundle', from: 'earth', to: 'mars', status: contact ? 'good' : 'warn', label: 'Bundle Protocol, store and forward',
      metrics: { delay_s: light, bundles_sent: sent, bundles_delivered: delivered, bundles_stored: sent - delivered }, props: { custody: true } });
    series.push({ key: 'ds/earth-mars/delay_s', value: light }, { key: 'bp/earth-mars/bundles_stored', value: sent - delivered });

    // Optional extra movers to test smoothness with a few hundred entities.
    for (let k = 0; k < extra; k++) {
      const a = t / (60 + (k % 17) * 7) * 2 * Math.PI + k, rad = 2 + (k % 23) * 0.45;
      const p = offset(AJAX.lat, AJAX.lon, rad * Math.cos(a), rad * Math.sin(a) * 0.8);
      const sc = 50 + 50 * Math.sin(t / 30 + k);
      entities.push({ id: `x${k}`, module: 'rf-world', kind: k % 3 === 0 ? 'drone' : 'track', label: `x${k}`, frame: 'earth', lat: p.lat, lon: p.lon, alt_m: 120 + (k % 9) * 15, status: scoreStatus(sc),
        heading_deg: ((-a * 180 / Math.PI) % 360 + 360) % 360, props: { extra: true } });
      if (k % 10 === 0) links.push({ id: `x${k}/telemetry`, module: 'link-health', kind: 'telemetry', from: 'gcs1', to: `x${k}`, status: scoreStatus(sc), label: 'telemetry', metrics: { score: Math.round(sc) }, props: {} });
    }

    const c1 = control(0, i), c2 = control(1, i);
    const panels = [
      { module: 'link-health', title: 'Control links', rows: [
        { label: 'd1 score', value: c1.score, unit: '', status: c1.status }, { label: 'd1 SNR', value: c1.snr, unit: 'dB', status: c1.status },
        { label: 'd1 likely cause', value: c1.cause === 'none' ? 'none' : `${CAUSE_TEXT[c1.cause]} (${Math.round(c1.confidence * 100)}%)`, unit: '', status: c1.cause === 'none' ? 'good' : 'warn' },
        { label: 'd2 score', value: c2.score, unit: '', status: c2.status }, { label: 'd2 SNR', value: c2.snr, unit: 'dB', status: c2.status },
        { label: 'd2 likely cause', value: c2.cause === 'none' ? 'none' : `${CAUSE_TEXT[c2.cause]} (${Math.round(c2.confidence * 100)}%)`, unit: '', status: c2.cause === 'none' ? 'good' : 'warn' } ] },
      { module: 'sig-gnss', title: 'GNSS at d1', rows: [
        { label: 'Satellites used', value: g0.sats, unit: '', status: g0.sats >= 7 ? 'good' : 'warn' }, { label: 'HDOP', value: g0.hdop, unit: '', status: g0.hdop < 2 ? 'good' : 'warn' },
        { label: 'Mean C/N0', value: g0.cn0, unit: 'dB-Hz', status: g0.status }, { label: 'C/N0 drop from interference', value: r1(g0.drop), unit: 'dB', status: g0.drop > 3 ? 'bad' : 'good' } ] },
      { module: 'sig-hf', title: 'HF path Toronto to Vancouver', rows: [
        { label: 'MUF', value: muf, unit: 'MHz', status: 'unknown' }, { label: 'Working frequency', value: freq, unit: 'MHz', status: freq < muf ? 'good' : 'bad' },
        { label: 'SNR in 3 kHz', value: hfSnr, unit: 'dB', status: scoreStatus(hfScore) }, { label: 'Great-circle path', value: 3360, unit: 'km', status: 'unknown' } ] },
      { module: 'sig-sat', title: 'GEO downlink at Ajax', rows: [
        { label: 'Link margin', value: margin, unit: 'dB', status: margin > 3 ? 'good' : margin > 0 ? 'warn' : 'bad' }, { label: 'Rain fade', value: rain, unit: 'dB', status: rain > 3 ? 'warn' : 'good' },
        { label: 'Elevation', value: 32.6, unit: '°', status: 'unknown' } ] },
      { module: 'netsim', title: 'TCP over Mars link', rows: [
        { label: 'Handshake', value: 'timed out', unit: '', status: 'bad' }, { label: 'One-way light time', value: light, unit: 's', status: 'unknown' },
        { label: 'Bundles delivered', value: delivered, unit: '', status: 'good' }, { label: 'Bundles in storage', value: sent - delivered, unit: '', status: 'unknown' } ] },
      { module: 'netsim', title: 'TCP Ajax to Vancouver (GEO hop)', rows: [
        { label: 'Round-trip time', value: rtt, unit: 's', status: 'good' }, { label: 'Congestion window', value: cwnd, unit: 'segments', status: 'unknown' } ] },
    ];

    const fieldStep = Math.floor(t / 2) * 2000;
    const fields = [
      { id: 'interference/ism2400', module: 'rf-world', title: 'Interference, 2.4 GHz', unit: 'dBm', updated_t_ms: fieldStep },
      { id: 'coverage/lora915', module: 'sig-lora', title: 'LoRa gateway signal, 915 MHz', unit: 'dBm', updated_t_ms: 0 },
    ];

    const evIn = Math.round(t * 48);
    return {
      type: 'frame', t_ms: tMs, utc: new Date(startUtc + tMs).toISOString().replace(/\.\d+Z$/, 'Z'), state: 'running', speed: 1,
      entities, links, panels, series, fields, events,
      counters: { events_in: evIn, envelopes_verified: evIn, tracks: trackOn ? 1 : 0, alerts: (c1.status === 'bad' ? 1 : 0) + (c2.status === 'bad' ? 1 : 0), entities: entities.length, links: links.length },
    };
  }

  /** Grid for GET /api/sim/field/{id}, at simulated time t_ms. Values row-major, south to north. */
  function field(id, tMs) {
    const t = tMs / 1000, rows = 48, cols = 64;
    const sw = { lat: AJAX.lat - 0.055, lon: AJAX.lon - 0.095 }, ne = { lat: AJAX.lat + 0.055, lon: AJAX.lon + 0.095 };
    const values = new Array(rows * cols), nodata = -9999;
    let min = Infinity, max = -Infinity;
    const lora = id === 'coverage/lora915';
    if (!lora && id !== 'interference/ism2400') return null;
    for (let r = 0; r < rows; r++) {
      const lat = sw.lat + (r + 0.5) / rows * (ne.lat - sw.lat);
      for (let c = 0; c < cols; c++) {
        const lon = sw.lon + (c + 0.5) / cols * (ne.lon - sw.lon);
        let v;
        if (lora) {
          // Lake Ontario side of the grid has no receivers: nodata, to exercise transparency.
          if (lat < AJAX.lat - 0.036 + 0.012 * Math.sin((lon + 79) * 60)) v = nodata;
          else v = -70 - 30 * Math.log10(distKm(lat, lon, gw.lat, gw.lon) + 0.15) - 7 * (0.5 + 0.5 * Math.sin(lat * 900) * Math.cos(lon * 700));
        } else {
          let mw = 10 ** (-101 / 10);
          if (active(int1, t)) mw += 10 ** ((30 - 100.1 - 22 * Math.log10(distKm(lat, lon, int1.lat, int1.lon) + 0.03)) / 10);
          v = 10 * Math.log10(mw) + 0.8 * noise(r * cols + c, Math.floor(t / 2));
        }
        if (v !== nodata) { v = r1(v); if (v < min) min = v; if (v > max) max = v; }
        values[r * cols + c] = v;
      }
    }
    return { id, unit: 'dBm', title: lora ? 'LoRa gateway signal, 915 MHz' : 'Interference, 2.4 GHz', sw, ne, rows, cols,
      min: lora ? min : -102, max: lora ? max : -40, values, nodata, updated_t_ms: lora ? 0 : Math.floor(t / 2) * 2000 };
  }

  return { meta, count, frameMs, frame, field };
}
