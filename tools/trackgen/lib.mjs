// Shared helpers for trackgen: OSM loop assembly, projection, resampling, smoothing.
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import crypto from 'node:crypto';

export const here = path.dirname(fileURLToPath(import.meta.url));
export const cacheDir = path.join(here, 'cache');
export const outDir = path.join(here, '..', '..', 'data', 'tracks', 'bathurst');
export const sleep = ms => new Promise(r => setTimeout(r, ms));

export function loadOsm() {
  const j = JSON.parse(fs.readFileSync(path.join(cacheDir, 'osm.json'), 'utf8'));
  const nodes = new Map(), ways = new Map(); let rel = null;
  for (const e of j.elements) {
    if (e.type === 'node') nodes.set(e.id, e);
    else if (e.type === 'way') ways.set(e.id, e);
    else if (e.type === 'relation' && e.tags && e.tags.type === 'circuit') rel = e;
  }
  return { nodes, ways, rel };
}

// Chain ways (node id lists) into one sequence, flipping as needed. Returns node ids.
export function chainWays(list) {
  const rest = list.map(w => w.slice());
  let seq = rest.shift();
  while (rest.length) {
    const end = seq[seq.length - 1], start = seq[0];
    let k = rest.findIndex(w => w[0] === end || w[w.length - 1] === end);
    if (k >= 0) { let w = rest.splice(k, 1)[0]; if (w[0] !== end) w.reverse(); seq = seq.concat(w.slice(1)); continue; }
    k = rest.findIndex(w => w[0] === start || w[w.length - 1] === start);
    if (k >= 0) { let w = rest.splice(k, 1)[0]; if (w[w.length - 1] !== start) w.reverse(); seq = w.slice(0, -1).concat(seq); continue; }
    throw new Error('ways do not chain; ' + rest.length + ' left');
  }
  return seq;
}

// Equirectangular projection around (lat0, lon0): x = east (m), z = north (m).
export function projector(lat0, lon0) {
  const R = 6371008.8, k = Math.cos(lat0 * Math.PI / 180);
  return {
    fwd: (lat, lon) => [(lon - lon0) * Math.PI / 180 * R * k, (lat - lat0) * Math.PI / 180 * R],
    inv: (x, z) => [lat0 + z / R * 180 / Math.PI, lon0 + x / (R * k) * 180 / Math.PI],
  };
}

// Closed polyline -> uniform spacing `step` (linear).
export function resampleClosed(P, step) {
  const n = P.length, out = [];
  let total = 0; const segL = [];
  for (let i = 0; i < n; i++) { const a = P[i], b = P[(i + 1) % n]; const L = Math.hypot(b[0] - a[0], b[1] - a[1]); segL.push(L); total += L; }
  const N = Math.round(total / step), ds = total / N;
  let i = 0, acc = 0;
  for (let k = 0; k < N; k++) {
    const s = k * ds;
    while (acc + segL[i] < s) { acc += segL[i]; i = (i + 1) % n; }
    const u = segL[i] > 0 ? (s - acc) / segL[i] : 0, a = P[i], b = P[(i + 1) % n];
    out.push([a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u]);
  }
  return out;
}

// Circular gaussian smoothing of an array of numbers or of [x,z] (sigma in samples).
export function smoothClosed(arr, sigma) {
  const n = arr.length, r = Math.ceil(sigma * 3), w = [];
  for (let k = -r; k <= r; k++) w.push(Math.exp(-k * k / (2 * sigma * sigma)));
  const isVec = Array.isArray(arr[0]);
  return arr.map((_, i) => {
    let sw = 0, sx = 0, sz = 0;
    for (let k = -r; k <= r; k++) {
      const v = arr[((i + k) % n + n) % n], ww = w[k + r]; sw += ww;
      if (isVec) { sx += v[0] * ww; sz += v[1] * ww; } else sx += v * ww;
    }
    return isVec ? [sx / sw, sz / sw] : sx / sw;
  });
}

// Signed curvature per point (1/m, + = right-hander when x = east, z = north and travel follows the array).
export function curvature(P, half = 4) {
  const n = P.length;
  return P.map((_, i) => {
    const a = P[(i - half + n) % n], b = P[i], c = P[(i + half) % n];
    const h1 = Math.atan2(b[0] - a[0], b[1] - a[1]), h2 = Math.atan2(c[0] - b[0], c[1] - b[1]);
    let dh = h2 - h1; while (dh > Math.PI) dh -= 2 * Math.PI; while (dh < -Math.PI) dh += 2 * Math.PI;
    const L = Math.hypot(b[0] - a[0], b[1] - a[1]) + Math.hypot(c[0] - b[0], c[1] - b[1]);
    return dh / (L / 2) / 1; // heading(+clockwise from north) increase = right turn
  });
}

// Fetch elevations from OpenTopoData (100 locations/request, ~1 req/s), cached per request.
export async function elevations(dataset, latlons, tag) {
  const out = [];
  for (let i = 0; i < latlons.length; i += 100) {
    const chunk = latlons.slice(i, i + 100);
    const key = crypto.createHash('md5').update(JSON.stringify(chunk.map(([a, b]) => [a.toFixed(6), b.toFixed(6)]))).digest('hex').slice(0, 12);
    const f = path.join(cacheDir, `elev_${dataset}_${tag}_${key}.json`); // keyed by content: stale points never reused
    let j;
    if (fs.existsSync(f)) j = JSON.parse(fs.readFileSync(f, 'utf8'));
    else {
      const loc = chunk.map(([la, lo]) => la.toFixed(6) + ',' + lo.toFixed(6)).join('|');
      for (let tries = 0; ; tries++) {
        const r = await fetch(`https://api.opentopodata.org/v1/${dataset}`, { method: 'POST', headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ locations: loc, interpolation: 'bilinear' }), signal: AbortSignal.timeout(60000) }).catch(e => ({ ok: false, status: e.message }));
        if (r.ok) { j = await r.json(); if (j.status === 'OK') break; }
        if (tries > 6) throw new Error('elevation fetch failed ' + r.status);
        await sleep(3000 * (tries + 1));
      }
      fs.writeFileSync(f, JSON.stringify(j));
      await sleep(1100);
    }
    for (const r of j.results) out.push(r.elevation);
    if ((i / 100) % 10 === 0) process.stdout.write(`  ${dataset} ${tag}: ${Math.min(i + 100, latlons.length)}/${latlons.length}\n`);
  }
  return out;
}
