// Mount Panorama (Bathurst) track asset generator.
//   node tools/trackgen/fetch_osm.mjs     (once: OSM download -> cache/osm.json)
//   node tools/trackgen/trackgen.mjs      (elevation fetch is cached in cache/; writes data/tracks/bathurst/)
// Inputs: OSM circuit relation 6942508 (centreline, pit lane) + OSM barrier=wall ways (concrete walls),
// NSW Spatial Services elevation: 1 m LiDAR DEM tiles if present in apexsim_assets/nsw_lidar (dem_local.mjs), else
// the state-wide 5 m DEM (nsw5m.mjs); SRTM 1" (OpenTopoData) only as a cross-check / outside the DEM. Outputs (local metres: x = east, z = north, y = up):
//   track.csv   centreline every ~2 m from the finish line in race direction (anticlockwise)
//   walls.csv   wall segments (2D) with height and catch-fence height
//   terrain.bin heightfield (10 m) already blended into the road corridor
//   track.ini   start pose, pit building, reference elevations, [surface] section ages
//   track.ini   start pose, pit building, reference elevations
import fs from 'node:fs';
import path from 'node:path';
import * as L from './lib.mjs';
import { loadNsw5m } from './nsw5m.mjs';
import { findLocalDemDir, loadLocalDem } from './dem_local.mjs';

const STEP = 2.0;                 // centreline spacing (m)
const VERGE_MIN = 0.6;            // min gap road edge -> wall (m)
const WALL_H = 1.0;               // concrete wall height (m) (estimate: F-type / jersey barrier ~0.9-1.1 m)
const FENCE_H = 2.6;              // debris fence above the wall where spectators are close (estimate)
const ROAD_W = 13.0;              // default road width (m) where walls don't constrain it (estimate)
const PIT_W = 15.0;               // pit straight width (estimate)
const ASL_LOW = 688;               // local y origin (m ASL); published: 862 m top, 174 m total change (Bathurst Regional Council)
const FINISH_X = 600;             // finish line: Pit Straight just after Murray's, before the pit bays (local x, m)
const START_AHEAD = 135;          // grid: the start line is ~143 m past the finish line (Wikipedia); car just behind it

const { nodes, ways, rel } = L.loadOsm();
const ll = id => { const n = nodes.get(id); return [n.lat, n.lon]; };

// ---------------- centreline ----------------
let seq = L.chainWays(rel.members.filter(m => m.role === 'circuit').map(m => ways.get(m.ref).nodes));
if (seq[0] === seq[seq.length - 1]) seq.pop();
let lat0 = 0, lon0 = 0; for (const id of seq) { const [a, b] = ll(id); lat0 += a; lon0 += b; }
lat0 /= seq.length; lon0 /= seq.length;
const pr = L.projector(lat0, lon0);
let P = seq.map(id => pr.fwd(...ll(id)));
{ let A = 0; for (let i = 0; i < P.length; i++) { const a = P[i], b = P[(i + 1) % P.length]; A += a[0] * b[1] - b[0] * a[1]; } if (A < 0) P.reverse(); } // race runs anticlockwise
P = L.smoothClosed(L.resampleClosed(catmull(P), STEP), 2.0);
function catmull(Q) { // centripetal-ish densify through OSM nodes so corners aren't polygonal
  const n = Q.length, out = [];
  for (let i = 0; i < n; i++) {
    const p0 = Q[(i - 1 + n) % n], p1 = Q[i], p2 = Q[(i + 1) % n], p3 = Q[(i + 2) % n];
    const L12 = Math.hypot(p2[0] - p1[0], p2[1] - p1[1]), m = Math.max(1, Math.ceil(L12 / 1.0));
    const d1 = Math.hypot(p1[0] - p0[0], p1[1] - p0[1]) || 1, d3 = Math.hypot(p3[0] - p2[0], p3[1] - p2[1]) || 1;
    for (let k = 0; k < m; k++) {
      const t = k / m, h = [2 * t ** 3 - 3 * t * t + 1, t ** 3 - 2 * t * t + t, -2 * t ** 3 + 3 * t * t, t ** 3 - t * t];
      const out2 = [0, 1].map(c => { // tangents scaled to segment length (avoids overshoot next to short segments)
        const m1 = (p2[c] - p0[c]) * L12 / (d1 + L12), m2 = (p3[c] - p1[c]) * L12 / (L12 + d3);
        return h[0] * p1[c] + h[1] * m1 + h[2] * p2[c] + h[3] * m2;
      });
      out.push(out2);
    }
  }
  return out;
}
// rotate so index 0 is the finish line on Pit Straight
function rotateToFinish(Q) {
  let best = 0, bd = 1e18;
  for (let i = 0; i < Q.length; i++) { const d = Math.abs(Q[i][0] - FINISH_X) + (Q[i][1] < 1100 ? 1e6 : 0); if (d < bd) { bd = d; best = i; } }
  return Q.slice(best).concat(Q.slice(0, best));
}
P = rotateToFinish(P);

function frames(Q) { // fwd/right (right = cross(up, fwd) = (fz, -fx)), cumulative s
  const n = Q.length; let s = 0; const F = [], S = [];
  for (let i = 0; i < n; i++) {
    const a = Q[(i - 1 + n) % n], b = Q[(i + 1) % n], l = Math.hypot(b[0] - a[0], b[1] - a[1]);
    F.push([(b[0] - a[0]) / l, (b[1] - a[1]) / l]); S.push(s);
    s += Math.hypot(Q[(i + 1) % n][0] - Q[i][0], Q[(i + 1) % n][1] - Q[i][1]);
  }
  return { F, R: F.map(f => [f[1], -f[0]]), S, len: s };
}

// ---------------- walls (OSM barrier=wall) -> 2D pieces <= 4 m, measured against the centreline ----------------
const wallWays = [...ways.values()].filter(w => w.tags && w.tags.barrier === 'wall').map(w => w.nodes.map(id => pr.fwd(...ll(id))));
function grid(Q, cell) { // bucket grid for nearest-centreline lookups
  const g = new Map(); Q.forEach((p, i) => { const k = Math.floor(p[0] / cell) + ',' + Math.floor(p[1] / cell); (g.get(k) || g.set(k, []).get(k)).push(i); });
  return (x, z, r) => { const out = []; const c0 = Math.floor((x - r) / cell), c1 = Math.floor((x + r) / cell), d0 = Math.floor((z - r) / cell), d1 = Math.floor((z + r) / cell);
    for (let a = c0; a <= c1; a++) for (let b = d0; b <= d1; b++) { const l = g.get(a + ',' + b); if (l) out.push(...l); } return out; };
}
function nearest(Q, fr, near, x, z, r = 60) { // -> {i, t (signed, + right), d}
  let bi = -1, bd = 1e18; for (const i of near(x, z, r)) { const d = (Q[i][0] - x) ** 2 + (Q[i][1] - z) ** 2; if (d < bd) { bd = d; bi = i; } }
  if (bi < 0) return null;
  const t = (x - Q[bi][0]) * fr.R[bi][0] + (z - Q[bi][1]) * fr.R[bi][1];
  return { i: bi, t, d: Math.sqrt(bd) };
}
function wallPieces(Q, fr) {
  const near = grid(Q, 25), out = [];
  for (const w of wallWays) for (let j = 0; j + 1 < w.length; j++) {
    const a = w[j], b = w[j + 1], Ls = Math.hypot(b[0] - a[0], b[1] - a[1]), m = Math.max(1, Math.ceil(Ls / 4));
    for (let k = 0; k < m; k++) {
      const p = [a[0] + (b[0] - a[0]) * k / m, a[1] + (b[1] - a[1]) * k / m], q = [a[0] + (b[0] - a[0]) * (k + 1) / m, a[1] + (b[1] - a[1]) * (k + 1) / m];
      const mid = [(p[0] + q[0]) / 2, (p[1] + q[1]) / 2], nn = nearest(Q, fr, near, mid[0], mid[1]);
      if (!nn || Math.abs(nn.t) > 45) continue;
      out.push({ p, q, i: nn.i, t: nn.t });
    }
  }
  return out;
}
// Running minimum over +-r samples then light smoothing: a conservative, smooth wall envelope (the raw
// per-piece distances jitter by ~0.5 m, which would otherwise end up as curvature noise in the road edges).
function envelope(a, r = 8) {
  const n = a.length, m = a.map((_, i) => { let v = 99; for (let k = -r; k <= r; k++) v = Math.min(v, a[((i + k) % n + n) % n]); return v; });
  return L.smoothClosed(m, r / 2);
}
function wallClearance(Q, pieces) { // nearest wall each side per centreline sample (99 = none within 45 m)
  const n = Q.length, wl = new Array(n).fill(Infinity), wr = new Array(n).fill(Infinity);
  for (const w of pieces) for (let k = -2; k <= 2; k++) {
    const i = ((w.i + k) % n + n) % n;
    if (w.t < 0) wl[i] = Math.min(wl[i], -w.t); else wr[i] = Math.min(wr[i], w.t);
  }
  return { wl: envelope(wl.map(v => Math.min(99, v))), wr: envelope(wr.map(v => Math.min(99, v))) };
}

// ---------------- road width + centre shift from the walls ----------------
let fr = frames(P), pieces = wallPieces(P, fr), { wl, wr } = wallClearance(P, pieces);
const n0 = P.length, isPit = i => fr.S[i] < 420 || fr.S[i] > fr.len - 120;
let shift = new Array(n0).fill(0), W = new Array(n0).fill(ROAD_W);
for (let i = 0; i < n0; i++) {
  const want = isPit(i) ? PIT_W : ROAD_W;
  const lo = -wl[i] + VERGE_MIN, hi = wr[i] - VERGE_MIN; // allowed band for the road
  if (hi - lo < want) { W[i] = Math.max(8, hi - lo); shift[i] = (lo + hi) / 2; }
  else { W[i] = want; shift[i] = Math.min(Math.max(0, lo + want / 2), hi - want / 2); }
  if (!isFinite(shift[i])) shift[i] = 0;
}
shift = L.smoothClosed(shift, 20); W = L.smoothClosed(W, 10); // long wavelengths only: shifting must not add curvature
P = P.map((p, i) => [p[0] + fr.R[i][0] * shift[i], p[1] + fr.R[i][1] * shift[i]]);
P = L.smoothClosed(L.resampleClosed(P, STEP), 1.5);
P = rotateToFinish(P);
// re-measure against the shifted line; widths re-derived so the road never touches a wall
fr = frames(P); pieces = wallPieces(P, fr); ({ wl, wr } = wallClearance(P, pieces));
const n = P.length;
let hw = new Array(n);
for (let i = 0; i < n; i++) {
  const want = (isPit(i) ? PIT_W : ROAD_W) / 2;
  hw[i] = Math.max(4.0, Math.min(want, Math.min(wl[i], wr[i]) - VERGE_MIN));
}
hw = L.smoothClosed(hw, 8).map((h, i) => Math.max(4.0, Math.min(h, Math.min(wl[i], wr[i]) - 0.35)));
const curv = L.curvature(P, 5);

// ---------------- kerbs (curvature based: inside at the apex, outside on tighter exits) ----------------
const kerbL = new Array(n).fill(0), kerbR = new Array(n).fill(0);
for (let i = 0; i < n; i++) {
  let kmax = 0; for (let k = -6; k <= 6; k++) { const c = curv[((i + k) % n + n) % n]; if (Math.abs(c) > Math.abs(kmax)) kmax = c; }
  const ak = Math.abs(kmax);
  if (ak > 1 / 140) {
    const inner = kmax > 0 ? 'R' : 'L';
    const w = ak > 1 / 50 ? 1.4 : 1.1;
    if (inner === 'R') kerbR[i] = w; else kerbL[i] = w;
    if (ak > 1 / 70) { if (inner === 'R') kerbL[i] = 0.9; else kerbR[i] = 0.9; } // exit kerb on the outside
  }
}
// clamp to the space before the wall, drop fragments shorter than 12 m
for (const [K, wc] of [[kerbL, wl], [kerbR, wr]]) {
  for (let i = 0; i < n; i++) { const room = wc[i] - hw[i] - 0.3; if (K[i] > room) K[i] = room >= 0.5 ? room : 0; }
  for (let i = 0; i < n;) { let j = i; while (j < n && K[j] > 0) j++; if (j - i > 0 && j - i < 6) for (let k = i; k < j; k++) K[k] = 0; i = j + 1; }
}
for (const K of [kerbL, kerbR]) { const sm = L.smoothClosed(K, 1.5); for (let i = 0; i < n; i++) K[i] = K[i] > 0 ? Math.max(0.4, sm[i]) : 0; }

// ---------------- off-road surfaces ----------------
// 2 = grass (default), 3 = gravel: run-off traps where the wall is far away on the outside of a corner
// (Hell Corner, The Chase, Murray's: published as sand/gravel traps), 4 = dirt: narrow verge before a close wall.
const surfL = new Array(n).fill(2), surfR = new Array(n).fill(2);
for (let i = 0; i < n; i++) {
  let kmax = 0; for (let k = -25; k <= 10; k++) { const c = curv[((i + k) % n + n) % n]; if (Math.abs(c) > Math.abs(kmax)) kmax = c; }
  for (const [side, wc, S] of [['L', wl, surfL], ['R', wr, surfR]]) {
    const outside = (kmax > 0 && side === 'L') || (kmax < 0 && side === 'R');
    const room = wc[i] - hw[i];
    if (outside && Math.abs(kmax) > 1 / 110 && room > 14) S[i] = 3;
    else if (room < 2.5) S[i] = 4;
  }
}

// ---------------- corners ----------------
fr = frames(P);
const sOf = i => fr.S[i];
{
  const peaks = [];
  for (let i = 0; i < n; i++) { const a = Math.abs(curv[i]); if (a > 1 / 90 && a >= Math.abs(curv[(i + 1) % n]) && a >= Math.abs(curv[(i - 1 + n) % n])) peaks.push(i); }
  console.log('corner apexes (s, radius, side):');
  for (const i of peaks) console.log(`  s=${sOf(i).toFixed(0)}  R=${(1 / Math.abs(curv[i])).toFixed(0)}  ${curv[i] > 0 ? 'right' : 'left'}`);
}

// ---------------- elevation sources ----------------
// 1. 1 m LiDAR DEM tiles (ELVIS, GeoTIFF / ASC, MGA 55) in apexsim_assets/nsw_lidar, if the user has them
// 2. NSW Spatial Services 5 m DEM (public ImageServer, cached)    3. SRTM 1" (OpenTopoData) cross-check + fallback
const xs = P.map(p => p[0]), zs = P.map(p => p[1]);
const M = 900, GC = 30;
const gx0 = Math.floor((Math.min(...xs) - M) / GC) * GC, gz0 = Math.floor((Math.min(...zs) - M) / GC) * GC;
const gnx = Math.ceil((Math.max(...xs) + M - gx0) / GC) + 1, gnz = Math.ceil((Math.max(...zs) + M - gz0) / GC) + 1;
const llB = [pr.inv(gx0 - 60, gz0 - 60), pr.inv(gx0 + (gnx - 1) * GC + 60, gz0 + (gnz - 1) * GC + 60)];
const bounds = { latMin: llB[0][0], latMax: llB[1][0], lonMin: llB[0][1], lonMax: llB[1][1] };
let lidar = null;
const lidarDir = findLocalDemDir();
if (lidarDir) {
  try { lidar = loadLocalDem(lidarDir, bounds); } catch (e) { console.log(`LiDAR tiles in ${lidarDir} unusable (${e.message}); using the 5 m DEM`); lidar = null; }
  if (lidar) console.log(`LiDAR: ${lidar.tiles} tile(s), ${lidar.cellSize} m cells, ${lidar.crsSummary}`);
  else console.log(`no usable LiDAR tiles in ${lidarDir}; using the NSW 5 m DEM`);
} else console.log('no LiDAR folder (apexsim_assets/nsw_lidar): using the NSW 5 m DEM');
console.log('NSW 5 m DEM (Spatial Services ImageServer, cached in tools/trackgen/cache):');
const dem5 = await loadNsw5m(bounds);
let lidarHits = 0, demHits = 0;
const elev = (x, z) => {
  const [la, lo] = pr.inv(x, z);
  if (lidar) { const h = lidar.sample(la, lo); if (Number.isFinite(h)) { lidarHits++; return h; } }
  const h = dem5.sample(la, lo); if (Number.isFinite(h)) demHits++;
  return h;
};
// SRTM (already cached from M2): cross-check of the road profile + fallback outside the DEM coverage
const dsAlong = 10, idxAlong = [];
for (let i = 0; i < n; i += Math.round(dsAlong / STEP)) idxAlong.push(i);
const srtmRoad = await L.elevations('srtm30m', idxAlong.map(i => pr.inv(P[i][0], P[i][1])), 'road');
const llGrid = []; for (let j = 0; j < gnz; j++) for (let i = 0; i < gnx; i++) llGrid.push(pr.inv(gx0 + i * GC, gz0 + j * GC));
const demGrid = await L.elevations('srtm30m', llGrid, `grid${gnx}x${gnz}`);

// ---------------- road profile + camber from the DEM ----------------
// Per 2 m station: DEM samples across the road (|t| <= 0.5 halfWidth, so cutting banks / verges stay out of
// the fit), robust line fit h = a + b t (refit without outliers > 0.4 m). a = road centre height,
// b = cross-slope. Then along s: running median (kills tree / bridge / pole spikes shorter than ~15 m),
// and Gaussian smoothing so the vertical curvature stays road-like (the 5 m DEM has ~0.3 m noise:
// unsmoothed that would be +-2 g of vertical "bumps" at 200 km/h).
const lat5 = [-1, -0.5, 0, 0.5, 1];
const rawA = new Array(n), rawB = new Array(n);
for (let i = 0; i < n; i++) {
  const half = hw[i] * 0.5, pts = [];
  for (const f of lat5) { const t = f * half, h = elev(P[i][0] + fr.R[i][0] * t, P[i][1] + fr.R[i][1] * t); if (Number.isFinite(h)) pts.push([t, h]); }
  const fit = q => { const m = q.length, st = q.reduce((a, p) => a + p[0], 0) / m, sh = q.reduce((a, p) => a + p[1], 0) / m;
    let num = 0, den = 0; for (const [t, h] of q) { num += (t - st) * (h - sh); den += (t - st) ** 2; }
    const b = den > 1e-9 ? num / den : 0; return [sh - b * st, b]; };
  if (pts.length < 2) { rawA[i] = NaN; rawB[i] = 0; continue; }
  let [a, b] = fit(pts);
  const keep = pts.filter(([t, h]) => Math.abs(h - (a + b * t)) < 0.4);
  if (keep.length >= 3 && keep.length < pts.length) [a, b] = fit(keep);
  rawA[i] = a; rawB[i] = b;
}
// fill DEM gaps (none expected) from SRTM
const srtmAt = i => { const k = Math.min(idxAlong.length - 1, Math.floor(i / Math.round(dsAlong / STEP))); return srtmRoad[k]; };
let gaps = 0; for (let i = 0; i < n; i++) if (!Number.isFinite(rawA[i])) { rawA[i] = srtmAt(i); gaps++; }
if (gaps) console.log(`  ${gaps} stations outside the DEM: SRTM used there`);
function medianClosed(a, r) { const m = a.length; return a.map((_, i) => { const w = []; for (let k = -r; k <= r; k++) w.push(a[((i + k) % m + m) % m]); w.sort((p, q) => p - q); return w[r]; }); }
const stats = (a, name) => { let mn = 1e9, mx = -1e9, mi = 0, xi = 0; a.forEach((v, i) => { if (v < mn) { mn = v; mi = i; } if (v > mx) { mx = v; xi = i; } });
  console.log(`${name}: min ${mn.toFixed(1)} @s=${sOf(mi).toFixed(0)}  max ${mx.toFixed(1)} @s=${sOf(xi).toFixed(0)}  range ${(mx - mn).toFixed(1)}`); return { mn, mx }; };
stats(rawA, 'DEM raw road profile (m AHD)');
let yASL = L.smoothClosed(medianClosed(rawA, 7), 6);   // median +-14 m, then Gaussian sigma 12 m
const sm = stats(yASL, 'DEM road profile, smoothed');
{ // DEM noise left after smoothing + SRTM agreement (sanity)
  let e = 0, d = 0, dm = 0; for (let i = 0; i < n; i++) e += (rawA[i] - yASL[i]) ** 2;
  idxAlong.forEach((i, k) => { d += srtmRoad[k] - yASL[i]; }); d /= idxAlong.length;
  idxAlong.forEach((i, k) => { dm = Math.max(dm, Math.abs(srtmRoad[k] - d - yASL[i])); });
  console.log(`  raw-vs-smoothed RMS ${Math.sqrt(e / n).toFixed(2)} m; SRTM is ${d.toFixed(1)} m ${d > 0 ? 'above' : 'below'} on average, worst local difference ${dm.toFixed(1)} m`);
}
console.log(`published: 862 m top, 174 m total change (Bathurst Regional Council); DEM gives ${sm.mx.toFixed(1)} m top, ${(sm.mx - sm.mn).toFixed(1)} m change`);
const Y0 = ASL_LOW;                     // local y = ASL - 688 (unchanged origin; heights are the DEM's own AHD values)
const y = yASL.map(v => v - Y0);
let maxG = 0, maxGs = 0; for (let i = 0; i < n; i += 5) { const j = (i + 10) % n, g = (y[j] - y[i]) / (sOf(j) - sOf(i) || 1); if (Math.abs(g) > Math.abs(maxG)) { maxG = g; maxGs = sOf(i); } }
console.log(`steepest 20 m grade ${(maxG * 100).toFixed(1)}% at s=${maxGs.toFixed(0)}  (published max 1:6.13 = 16.3%)`);
{ // vertical curvature (crests / compressions): what the car feels at speed
  let kmin = 0, kmax = 0, imin = 0, imax = 0; const h = 8;
  for (let i = 0; i < n; i++) { const k = (y[(i + h) % n] - 2 * y[i] + y[(i - h + n) % n]) / ((h * STEP) ** 2); if (k < kmin) { kmin = k; imin = i; } if (k > kmax) { kmax = k; imax = i; } }
  console.log(`sharpest crest R=${(-1 / kmin).toFixed(0)} m at s=${sOf(imin).toFixed(0)}, sharpest compression R=${(1 / kmax).toFixed(0)} m at s=${sOf(imax).toFixed(0)}`);
}
console.log('profile every 250 m (s: ASL):', Array.from({ length: Math.ceil(fr.len / 250) }, (_, k) => { const i = Math.min(n - 1, Math.round(k * 250 / STEP)); return `${(k * 250)}:${yASL[i].toFixed(0)}`; }).join(' '));

// camber: cross-slope from the same fits (+ bank = right side lower: h = y - tan(bank) t  ->  bank = atan(-b)),
// median + Gaussian (sigma 16 m)
const bankRaw = L.smoothClosed(medianClosed(rawB.map(b => Math.atan(-b)), 7), 8);
{ const q = bankRaw.map(Math.abs).sort((a, b) => a - b); console.log(`raw DEM cross-slope |deg| percentiles 50/75/90/99: ${[0.5, 0.75, 0.9, 0.99].map(p => (q[Math.floor(p * q.length)] * 180 / Math.PI).toFixed(1)).join("/")}`); }
// With 1 m LiDAR the fit sees the road itself: clamp at +-7 %. With the 5 m DEM a 9-13 m road is only ~2 cells
// wide and on hillsides the fit also sees the cut / fill slopes (median 2 deg, 90th percentile 5.6 deg: e.g. the
// hillside above The Cutting reads as 2.5 deg of off-camber), so keep its sign and shape but scale it down and
// soft-limit to ~ +-3 % (typical crossfall 2-3 %).
let bank = lidar ? bankRaw.map(b => Math.max(-0.07, Math.min(0.07, b))) : bankRaw.map(b => 0.03 * Math.tanh(0.6 * b / 0.03));
{
  const deg = b => (b / Math.PI * 180).toFixed(1);
  let pos = 0, neg = 0; for (const b of bank) { if (b > 0.01) pos++; if (b < -0.01) neg++; }
  console.log(`camber: ${(100 * pos / n).toFixed(0)}% of the lap right side lower > 0.6 deg, ${(100 * neg / n).toFixed(0)}% left side lower; max ${deg(Math.max(...bank))} / min ${deg(Math.min(...bank))} deg`);
  console.log('camber every 250 m (s: deg, + = right side lower):', Array.from({ length: Math.ceil(fr.len / 250) }, (_, k) => { const i = Math.min(n - 1, Math.round(k * 250 / STEP)); return `${k * 250}:${deg(bank[i])}`; }).join(' '));
}

// ---------------- terrain heightfield (10 m) from the DEM, blended into the road corridor ----------------
const TC = 10, tnx = Math.floor((gnx - 1) * GC / TC) + 1, tnz = Math.floor((gnz - 1) * GC / TC) + 1;
let srtmOff = 0; { let d = 0; idxAlong.forEach((i, k) => { d += srtmRoad[k] - yASL[i]; }); srtmOff = d / idxAlong.length; }
const srtmAt2 = (x, z) => { // bilinear on the 30 m SRTM grid, shifted onto the DEM's datum (outside the DEM only)
  const fx = Math.min(gnx - 1.001, Math.max(0, (x - gx0) / GC)), fz = Math.min(gnz - 1.001, Math.max(0, (z - gz0) / GC));
  const i = Math.floor(fx), j = Math.floor(fz), u = fx - i, v = fz - j, g = (a, b) => demGrid[b * gnx + a];
  return (g(i, j) * (1 - u) + g(i + 1, j) * u) * (1 - v) + (g(i, j + 1) * (1 - u) + g(i + 1, j + 1) * u) * v - srtmOff;
};
const nearP = grid(P, 25);
const terr = new Float32Array(tnx * tnz);
let terrFallback = 0;
for (let j = 0; j < tnz; j++) for (let i = 0; i < tnx; i++) {
  const x = gx0 + i * TC, z = gz0 + j * TC;
  let h = elev(x, z);
  if (!Number.isFinite(h)) { h = srtmAt2(x, z); terrFallback++; }
  h -= Y0;
  const nn = nearest(P, fr, nearP, x, z, 90);
  if (nn) {
    const edge = hw[nn.i] + Math.max(kerbL[nn.i], kerbR[nn.i]);
    const w = 1 - smooth(edge + 8, edge + 45, Math.abs(nn.t));
    // tucked just under the road ribbon / verge (follows the camber across the road)
    const tc = Math.max(-hw[nn.i], Math.min(hw[nn.i], nn.t));
    const roadH = y[nn.i] - Math.tan(bank[nn.i]) * tc - 0.35;
    h = h * (1 - w) + roadH * w;
  }
  terr[j * tnx + i] = h;
}
console.log(`terrain ${tnx}x${tnz} @${TC} m: ${terrFallback} cells outside the DEM (SRTM); samples: ${lidarHits} LiDAR, ${demHits} NSW 5 m`);
// ---------------- named features (plan s from the finish line, identified from the apex list above) ----------------
const s3 = new Array(n); { let a = 0; for (let i = 0; i < n; i++) { s3[i] = a; const j = (i + 1) % n; a += Math.hypot(P[j][0] - P[i][0], P[j][1] - P[i][1], y[j] - y[i]); } }
const at = sp => Math.min(n - 1, Math.round(sp / STEP)); // plan s -> point
const NAMED = [['Start/finish line', 0], ['Hell Corner', 405], ['Mountain Straight (mid)', 950], ['Griffins Bend', 1540], ['The Cutting', 2030],
  ['Reid Park', 2170], ['Sulman Park', 2350], ['McPhillamy Park', 3025], ['Skyline', 3333], ['The Esses', 3465], ['The Dipper', 3539],
  ["Forrest's Elbow", 3914], ['Conrod Straight hump', 4720], ['The Chase', 5560], ["Murray's Corner", 6094]];
console.log('named features: elevation (m AHD), grade over +-20 m, camber (deg, + = right side lower)');
for (const [nm, sp] of NAMED) { const i = at(sp), a = (i - 10 + n) % n, b = (i + 10) % n;
  console.log(`  ${nm.padEnd(24)} s=${String(sp).padStart(4)}  ${yASL[i].toFixed(1)} m  grade ${((yASL[b] - yASL[a]) / 40 * 100).toFixed(1)}%  camber ${(bank[i] * 180 / Math.PI).toFixed(1)}`); }
{ const i0 = at(3920), i1 = at(5480); console.log(`Conrod Straight (Forrest's Elbow exit -> The Chase): ${yASL[i0].toFixed(1)} -> ${yASL[i1].toFixed(1)} m (${(yASL[i1] - yASL[i0]).toFixed(1)} m over ${(sOf(i1) - sOf(i0)).toFixed(0)} m)`); }
// surface age along the lap (surface map): the Mountain's older, patched, bumpier surface vs the smoother
// Conrod Straight and pit straight; knots given in plan s, written in along-the-road s (what the sim uses)
const AGE_KNOTS = [[0, 0.35], [420, 0.4], [520, 0.55], [1380, 0.6], [1480, 0.9], [3880, 0.9], [4000, 0.25], [5400, 0.25], [5480, 0.45], [5720, 0.45], [5800, 0.4]];
const SURFACE_AGE = AGE_KNOTS.map(([sp, a]) => `${s3[at(sp)].toFixed(0)}:${a}`).join(', ');
const elevSource = lidar ? `NSW LiDAR 1 m DEM (${lidar.tiles} ELVIS tiles, ${lidar.crsSummary}) + NSW 5 m DEM outside` : 'NSW Spatial Services 5 m DEM (NSW_5M_Elevation ImageServer)';
function smooth(a, b, x) { const t = Math.min(1, Math.max(0, (x - a) / (b - a))); return t * t * (3 - 2 * t); }

// ---------------- pit lane / pit building ----------------
const pitWays = rel.members.filter(m => m.role === 'pit_lane').map(m => ways.get(m.ref).nodes);
const pit = L.chainWays(pitWays).map(id => pr.fwd(...ll(id)));
// building: straight box parallel to the pit straight, 14 m beyond the pit lane centre (away from the track)
const pitStraight = pit.filter(p => p[1] > 1100 && p[0] < 600 && p[0] > 160);
const pa = pitStraight[0], pb = pitStraight[pitStraight.length - 1];
const dir = [pb[0] - pa[0], pb[1] - pa[1]], dl = Math.hypot(...dir), nrm = [dir[1] / dl, -dir[0] / dl];
const midP = [(pa[0] + pb[0]) / 2, (pa[1] + pb[1]) / 2], toTrack = nearest(P, fr, nearP, midP[0], midP[1], 120);
const away = toTrack ? Math.sign(((midP[0] - P[toTrack.i][0]) * nrm[0] + (midP[1] - P[toTrack.i][1]) * nrm[1])) || 1 : 1;
const bOff = [nrm[0] * away * 14, nrm[1] * away * 14];

// ---------------- write ----------------
fs.mkdirSync(L.outDir, { recursive: true });
const f2 = v => (Math.round(v * 1000) / 1000).toString();
let csv = '# Mount Panorama centreline, race direction, from the finish line. x=east z=north y=up (m, y = ASL - 688)\n' +
          '# x,y,z,halfWidth,bank(rad,+ = right side lower),kerbL,kerbR,surfL,surfR,wallL,wallR (wall = clearance from centreline, 99 = none)\n';
for (let i = 0; i < n; i++)
  csv += [P[i][0], y[i], P[i][1], hw[i], bank[i], kerbL[i], kerbR[i]].map(f2).join(',') + `,${surfL[i]},${surfR[i]},` +
         [Math.min(99, wl[i]), Math.min(99, wr[i])].map(f2).join(',') + '\n';
fs.writeFileSync(path.join(L.outDir, 'track.csv'), csv);

// walls: merge consecutive collinear pieces; fence where the wall is close to the road (spectator side assumed)
let wcsv = '# x0,z0,x1,z1,height,fenceHeight (m; height above local ground)\n'; let nw = 0, wlen = 0;
for (const w of pieces) {
  const room = Math.abs(w.t) - hw[w.i];
  if (room < 0.3) continue; // never inside the road
  const fence = Math.abs(w.t) < 16 && (fr.S[w.i] < 600 || fr.S[w.i] > 4300 || (fr.S[w.i] > 2600 && fr.S[w.i] < 3500)) ? FENCE_H : 0;
  wcsv += [w.p[0], w.p[1], w.q[0], w.q[1]].map(f2).join(',') + `,${WALL_H},${fence}\n`; nw++; wlen += Math.hypot(w.q[0] - w.p[0], w.q[1] - w.p[1]);
}
fs.writeFileSync(path.join(L.outDir, 'walls.csv'), wcsv);

const hdr = Buffer.alloc(32);
hdr.write('APXT', 0); hdr.writeInt32LE(tnx, 4); hdr.writeInt32LE(tnz, 8);
hdr.writeFloatLE(gx0, 12); hdr.writeFloatLE(gz0, 16); hdr.writeFloatLE(TC, 20); hdr.writeFloatLE(Y0, 24);
fs.writeFileSync(path.join(L.outDir, 'terrain.bin'), Buffer.concat([hdr, Buffer.from(terr.buffer)]));

const ini = `; Mount Panorama Circuit - generated by tools/trackgen/trackgen.mjs (do not edit by hand)
[track]
name=Mount Panorama Circuit
length=${fr.len.toFixed(1)}
start_s=${START_AHEAD}
elev_base_asl=${Y0}
; air density (kg/m^3): 690-860 m ASL on a ~25 C February (12 Hour) day ~= 1.10. Aero and engine use it.
air_density=1.10
origin_lat=${lat0.toFixed(7)}
origin_lon=${lon0.toFixed(7)}
; elevation: ${elevSource}
[surface]
; road surface age along the lap (s:age, 0 = fresh smooth asphalt .. 1 = old bumpy surface); see src/track/surface_map.h
age=${SURFACE_AGE}
seed=1
[pits]
x0=${(pa[0] + bOff[0]).toFixed(1)}
z0=${(pa[1] + bOff[1]).toFixed(1)}
x1=${(pb[0] + bOff[0]).toFixed(1)}
z1=${(pb[1] + bOff[1]).toFixed(1)}
`;
fs.writeFileSync(path.join(L.outDir, 'track.ini'), ini);
{ let L3 = 0; for (let i = 0; i < n; i++) { const j = (i + 1) % n; L3 += Math.hypot(P[j][0] - P[i][0], P[j][1] - P[i][1], y[j] - y[i]); } console.log(`lap length: ${fr.len.toFixed(1)} m plan, ${L3.toFixed(1)} m along the road (published 6213 m)`); }
console.log(`wrote ${n} points (${fr.len.toFixed(0)} m), ${nw} wall pieces (${(wlen / 1000).toFixed(1)} km), terrain ${tnx}x${tnz}`);
const hws = hw.map(h => 2 * h); console.log(`road width min ${Math.min(...hws).toFixed(1)} max ${Math.max(...hws).toFixed(1)}`);
for (let s = 0; s < fr.len; s += 250) { const i = Math.round(s / STEP) % n; console.log(`  s=${s} W=${(2 * hw[i]).toFixed(1)} wallL=${wl[i].toFixed(1)} wallR=${wr[i].toFixed(1)} kerb=${kerbL[i].toFixed(1)}/${kerbR[i].toFixed(1)} surf=${surfL[i]}/${surfR[i]}`); }
