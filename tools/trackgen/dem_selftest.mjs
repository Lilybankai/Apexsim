// Self-test for dem_local.mjs: projection/datum references + synthetic ASC/GeoTIFF tiles through loadLocalDem.
//   node tools/trackgen/dem_selftest.mjs [tempDir]     (default temp dir: <os tmp>/apexsim_demtest)
import fs from 'node:fs';
import path from 'node:path';
import os from 'node:os';
import zlib from 'node:zlib';
import { readTiff, readAsc, llToMga, gda2020ToGda94, loadLocalDem } from './dem_local.mjs';

const root = path.resolve(process.argv[2] || path.join(os.tmpdir(), 'apexsim_demtest'));
let fails = 0;
const check = (name, ok, info = '') => { console.log(`${ok ? 'PASS' : 'FAIL'} ${name}${info ? ' - ' + info : ''}`); if (!ok) fails++; };
const quiet = [], qlog = m => quiet.push(m);

// ---------- projection reference: Flinders Peak (GDA94 Technical Manual worked example) ----------
{
  const dms = (d, m, s) => Math.sign(d) * (Math.abs(d) + m / 60 + s / 3600);
  const [E, N] = llToMga(dms(-37, 57, 3.7203), dms(144, 25, 29.5244), 55);
  const dE = E - 273741.297, dN = N - 5796489.777;
  check('llToMga Flinders Peak within 2 mm', Math.abs(dE) < 0.002 && Math.abs(dN) < 0.002, `E ${E.toFixed(4)} N ${N.toFixed(4)} (dE ${(dE * 1000).toFixed(2)} mm, dN ${(dN * 1000).toFixed(2)} mm)`);
  const [Ec, Nc] = llToMga(0, 147, 55);
  check('llToMga central meridian / equator', Math.abs(Ec - 500000) < 1e-6 && Math.abs(Nc - 10000000) < 1e-6);
}
// ---------- datum shift sanity at Bathurst ----------
{
  const lat = -33.45, lon = 149.554, [la, lo] = gda2020ToGda94(lat, lon);
  const [E20, N20] = llToMga(lat, lon), [E94, N94] = llToMga(la, lo), dE = E20 - E94, dN = N20 - N94, m = Math.hypot(dE, dN);
  check('GDA2020->GDA94 shift 1.4-1.8 m, GDA94 coords SW of GDA2020', m >= 1.4 && m <= 1.8 && dN > 0 && dE > 0,
    `E2020-E94 ${dE.toFixed(3)} m, N2020-N94 ${dN.toFixed(3)} m, |d| ${m.toFixed(3)} m`);
}

// ---------- minimal TIFF writer + LZW encoder ----------
function lzwEncode(src) {
  const out = []; let acc = 0, nacc = 0, width = 9, dict = new Map(), next = 258, w = -1;
  const put = code => { acc = (acc << width) | code; nacc += width; while (nacc >= 8) { out.push((acc >>> (nacc - 8)) & 255); nacc -= 8; } acc &= (1 << nacc) - 1; };
  const grow = () => { next++; if (next === 4094) { put(256); dict = new Map(); next = 258; width = 9; } else if (next > (1 << width) - 1) width++; };
  put(256);
  for (const byte of src) {
    if (w < 0) { w = byte; continue; }
    const key = w * 256 + byte, hit = dict.get(key);
    if (hit !== undefined) { w = hit; continue; }
    put(w); dict.set(key, next); grow(); w = byte;
  }
  if (w >= 0) { put(w); grow(); }
  put(257); if (nacc > 0) out.push((acc << (8 - nacc)) & 255);
  return new Uint8Array(out);
}

// opts: W,H,data,sf,bits,le,tile(0=strips),rps,comp(1/5/8),pred(1/2/3),epsg,ul:[E,N],nodata
function writeTiff(file, o) {
  const { W, H, data, sf, bits, le = true, tile = 0, rps = H, comp = 1, pred = 1, epsg = 0, ul = null, nodata = null } = o;
  const bs = bits / 8, cw = tile || W, ch = tile || rps, across = Math.ceil(W / cw), down = Math.ceil(H / ch), chunks = [];
  const put = (v, off, x, e) => sf === 3 ? (bits === 32 ? v.setFloat32(off, x, e) : v.setFloat64(off, x, e))
    : bits === 16 ? v.setInt16(off, x, e) : bits === 32 ? v.setInt32(off, x, e) : v.setInt8(off, x);
  for (let ty = 0; ty < down; ty++) for (let tx = 0; tx < across; tx++) {
    const rows = tile ? ch : Math.min(ch, H - ty * ch), b = new Uint8Array(cw * rows * bs), v = new DataView(b.buffer);
    for (let r = 0; r < rows; r++) {
      const y = ty * ch + r; let prev = 0;
      for (let c = 0; c < cw; c++) {
        const x = tx * cw + c, val = x < W && y < H ? data[y * W + x] : 0;
        put(v, (r * cw + c) * bs, pred === 2 && c > 0 ? val - prev : val, pred === 3 ? false : le); prev = val;
      }
      if (pred === 3) { // shuffle big-endian bytes into planes, then byte differencing
        const rb = cw * bs, off = r * rb, tmp = new Uint8Array(rb);
        for (let k = 0; k < cw; k++) for (let q = 0; q < bs; q++) tmp[q * cw + k] = b[off + k * bs + q];
        for (let i = rb - 1; i > 0; i--) tmp[i] = tmp[i] - tmp[i - 1];
        b.set(tmp, off);
      }
    }
    chunks.push(comp === 8 ? new Uint8Array(zlib.deflateSync(b)) : comp === 5 ? lzwEncode(b) : b);
  }
  const offs = [], cnts = []; let off = 8;
  for (const c of chunks) { offs.push(off); cnts.push(c.length); off += c.length + (c.length & 1); }
  const ent = [[256, 4, [W]], [257, 4, [H]], [258, 3, [bits]], [259, 3, [comp]], [262, 3, [1]], [277, 3, [1]], [284, 3, [1]],
    [317, 3, [pred]], [339, 3, [sf]]];
  if (tile) ent.push([322, 4, [tile]], [323, 4, [tile]], [324, 4, offs], [325, 4, cnts]);
  else ent.push([273, 4, offs], [278, 4, [rps]], [279, 4, cnts]);
  if (ul) ent.push([33550, 12, [1, 1, 0]], [33922, 12, [0, 0, 0, ul[0], ul[1], 0]]);
  if (epsg) ent.push([34735, 3, [1, 1, 0, 3, 1024, 0, 1, 1, 1025, 0, 1, 1, 3072, 0, 1, epsg]]);
  if (nodata != null) ent.push([42113, 2, String(nodata)]);
  ent.sort((a, b) => a[0] - b[0]);
  const ifdOff = off, sz = { 2: 1, 3: 2, 4: 4, 12: 8 };
  let extra = ifdOff + 2 + ent.length * 12 + 4;
  const ext = [];
  for (const e of ent) { const n = typeof e[2] === 'string' ? e[2].length + 1 : e[2].length; e.n = n; if (n * sz[e[1]] > 4) { e.pos = extra; extra += n * sz[e[1]]; extra += extra & 1; } }
  const out = new Uint8Array(extra), v = new DataView(out.buffer);
  out[0] = out[1] = le ? 0x49 : 0x4d; v.setUint16(2, 42, le); v.setUint32(4, ifdOff, le);
  chunks.forEach((c, i) => out.set(c, offs[i]));
  v.setUint16(ifdOff, ent.length, le);
  ent.forEach((e, i) => {
    const p = ifdOff + 2 + i * 12; v.setUint16(p, e[0], le); v.setUint16(p + 2, e[1], le); v.setUint32(p + 4, e.n, le);
    let q = e.pos ?? p + 8; if (e.pos != null) v.setUint32(p + 8, e.pos, le);
    if (typeof e[2] === 'string') { for (const ch of e[2]) out[q++] = ch.charCodeAt(0); return; }
    for (const x of e[2]) { if (e[1] === 3) v.setUint16(q, x, le); else if (e[1] === 4) v.setUint32(q, x, le); else v.setFloat64(q, x, le); q += sz[e[1]]; }
  });
  fs.mkdirSync(path.dirname(file), { recursive: true });
  fs.writeFileSync(file, out);
}

// ---------- synthetic surface ----------
const LAT0 = -33.4505, LON0 = 149.5536;
const [E0r, N0r] = llToMga(LAT0, LON0), E0 = Math.round(E0r), N0 = Math.round(N0r);
const hf = (E, N) => 700 + 0.05 * (E - E0) + 10 * Math.sin((N - N0) / 50);
const W = 601, H = 601, ulE = E0 - 300, ulN = N0 + 300;
const grid = (sE, sN) => { const a = new Float32Array(W * H); for (let r = 0; r < H; r++) for (let c = 0; c < W; c++) a[r * W + c] = hf(ulE + c + 0.5 + sE, ulN - r - 0.5 + sN); return a; };
// GDA94 grid: a point at GDA94 (E,N) sits at GDA2020 (E+dE, N+dN); the shift is constant to << 1 mm over 600 m
const [la94, lo94] = gda2020ToGda94(LAT0, LON0), [E94, N94] = llToMga(la94, lo94);
const g20 = grid(0, 0), g94 = grid(E0r - E94, N0r - N94);

fs.rmSync(root, { recursive: true, force: true });
// (a) ESRI ASC + .prj GDA2020 zone 55, one nodata pixel
{
  const a = g20.slice(); a[300 * W + 300] = -9999;
  let s = `ncols ${W}\nnrows ${H}\nxllcorner ${ulE}\nyllcorner ${ulN - H}\ncellsize 1\nNODATA_value -9999\n`;
  const lines = []; for (let r = 0; r < H; r++) lines.push(Array.from(a.subarray(r * W, r * W + W), x => x === -9999 ? '-9999' : x.toFixed(4)).join(' '));
  fs.mkdirSync(path.join(root, 'a_asc'), { recursive: true });
  fs.writeFileSync(path.join(root, 'a_asc', 'tile.asc'), s + lines.join('\n') + '\n');
  fs.writeFileSync(path.join(root, 'a_asc', 'TILE.prj'), 'PROJCS["GDA2020_MGA_Zone_55",GEOGCS["GCS_GDA2020",DATUM["D_GDA2020",SPHEROID["GRS_1980",6378137.0,298.257222101]]]]');
}
// (b) float32 uncompressed strips (7 rows, last strip short), big-endian, EPSG:7855
writeTiff(path.join(root, 'b_strip', 'b.tif'), { W, H, data: g20, sf: 3, bits: 32, le: false, rps: 7, epsg: 7855, ul: [ulE, ulN], nodata: -9999 });
// (c) float32 tiled 256 deflate predictor 3, EPSG:28355, GDA94 grid
writeTiff(path.join(root, 'c_tiled', 'c.TIF'), { W, H, data: g94, sf: 3, bits: 32, tile: 256, comp: 8, pred: 3, epsg: 28355, ul: [ulE, ulN] });
// (d) int16 LZW predictor 2 strips (no georeferencing -> loadLocalDem must skip it)
const ints = new Int16Array(W * H); for (let i = 0; i < ints.length; i++) ints[i] = Math.round((g20[i] - 700) * 100);
writeTiff(path.join(root, 'd_int16', 'd.tiff'), { W, H, data: ints, sf: 2, bits: 16, rps: 16, comp: 5, pred: 2 });
// (e) float32 tiled 128 LZW predictor 3, big-endian, EPSG:7855
writeTiff(path.join(root, 'e_lzwfp', 'e.tif'), { W, H, data: g20, sf: 3, bits: 32, le: false, tile: 128, comp: 5, pred: 3, epsg: 7855, ul: [ulE, ulN] });

// ---------- decode checks ----------
const same = (a, b) => a.length === b.length && a.every((x, i) => x === b[i]);
{
  const c = readTiff(fs.readFileSync(path.join(root, 'c_tiled', 'c.TIF')));
  check('readTiff tiled deflate+pred3, 601x601 in 256 tiles (edge crop) exact', c.width === W && c.height === H && same(c.data, g94), `epsg ${c.geo.epsg}`);
  const d = readTiff(fs.readFileSync(path.join(root, 'd_int16', 'd.tiff')));
  check('readTiff int16 LZW+pred2 strips exact', same(d.data, ints) && d.geo.epsg === null);
  const b = readTiff(fs.readFileSync(path.join(root, 'b_strip', 'b.tif')));
  check('readTiff big-endian float32 strips exact', same(b.data, g20) && b.nodata === -9999 && b.geo.epsg === 7855);
  const e = readTiff(fs.readFileSync(path.join(root, 'e_lzwfp', 'e.tif')));
  check('readTiff big-endian tiled LZW+pred3 exact', same(e.data, g20));
  const a = readAsc(fs.readFileSync(path.join(root, 'a_asc', 'tile.asc'), 'utf8'));
  check('readAsc geo (tiepoint = UL corner)', a.geo.tiepoint[3] === ulE && a.geo.tiepoint[4] === ulN && a.nodata === -9999 && a.width === W);
  const x = readAsc('ncols 2 nrows 2\nxllcenter 10.5 yllcenter 20.5 cellsize 1\n1 2\n\t3\n 4');
  check('readAsc xllcenter + free whitespace', x.geo.tiepoint[3] === 10 && x.geo.tiepoint[4] === 22 && same(x.data, [1, 2, 3, 4]));
  let msg = '';
  try { const buf = fs.readFileSync(path.join(root, 'b_strip', 'b.tif')); const t = readTiff(buf); t; const bb = Buffer.from(buf);
    // patch Compression (259) value to 34887 in the big-endian IFD
    const ifd = bb.readUInt32BE(4), n = bb.readUInt16BE(ifd);
    for (let i = 0; i < n; i++) if (bb.readUInt16BE(ifd + 2 + i * 12) === 259) bb.writeUInt16BE(34887, ifd + 2 + i * 12 + 8);
    readTiff(bb);
  } catch (err) { msg = err.message; }
  check('unsupported compression -> clear error', /34887 \(LERC\)/.test(msg), msg);
}

// ---------- loadLocalDem ----------
let seed = 12345; const rnd = () => ((seed = (seed * 1103515245 + 12345) & 0x7fffffff) / 0x7fffffff);
const bounds = { latMin: LAT0 - 0.003, latMax: LAT0 + 0.003, lonMin: LON0 - 0.003, lonMax: LON0 + 0.003 };
const pts = []; for (let i = 0; i < 200; i++) pts.push([LAT0 + (rnd() - 0.5) * 0.004, LON0 + (rnd() - 0.5) * 0.004]);
for (const sub of ['a_asc', 'b_strip', 'c_tiled', 'e_lzwfp', '.']) {
  quiet.length = 0;
  const dem = loadLocalDem(path.join(root, sub), bounds, qlog);
  if (!dem) { check(`loadLocalDem ${sub}`, false, 'returned null'); continue; }
  let maxErr = 0;
  for (const [la, lo] of pts) { const h = dem.sample(la, lo), t = hf(...llToMga(la, lo)); maxErr = Math.max(maxErr, Number.isNaN(h) ? Infinity : Math.abs(h - t)); }
  check(`loadLocalDem ${sub}: 200 samples within 0.05 m`, maxErr < 0.05, `max err ${maxErr.toFixed(4)} m, ${dem.tiles} tile(s), cell ${dem.cellSize} m, ${dem.crsSummary}`);
  check(`loadLocalDem ${sub}: outside -> NaN`, Number.isNaN(dem.sample(-33.47, LON0)) && Number.isNaN(dem.sample(LAT0, 149.58)));
  if (sub === '.') check('loadLocalDem root: recursive, int16 tile without CRS skipped with warning',
    dem.tiles === 4 && quiet.some(m => /d\.tiff: unknown CRS/.test(m)), dem.files.join(', '));
  if (sub === 'a_asc') { // nodata pixel centre at (E0+0.5, N0-0.5) -> nearest valid fallback, still finite
    const near = [[0.3, -0.4], [0.7, -0.6], [0.5, -0.5]].map(([dx, dy]) => { const p = dem.sample(LAT0 + dy * 9e-6, LON0 + dx * 1.08e-5); return p; });
    check('nodata neighbour -> nearest valid fallback', near.every(p => Number.isFinite(p) && Math.abs(p - 700) < 1), near.map(p => p.toFixed(3)).join(' '));
  }
}
{
  quiet.length = 0;
  const far = loadLocalDem(root, { latMin: -34.0, latMax: -33.9, lonMin: 150.0, lonMax: 150.1 }, qlog);
  check('loadLocalDem far-away bounds -> null (tiles skipped)', far === null, quiet.join(' | '));
  check('loadLocalDem missing dir -> null', loadLocalDem(path.join(root, 'nope'), bounds, qlog) === null);
  // asc without .prj: GDA94 assumed and logged
  fs.mkdirSync(path.join(root, 'f_noprj'), { recursive: true });
  fs.copyFileSync(path.join(root, 'a_asc', 'tile.asc'), path.join(root, 'f_noprj', 'x.asc'));
  quiet.length = 0; const np = loadLocalDem(path.join(root, 'f_noprj'), bounds, qlog);
  check('asc without .prj -> GDA94 assumed and logged', np && /GDA94/.test(np.crsSummary) && quiet.some(m => /assuming GDA94/.test(m)));
  // two adjacent tiles split at column 300: bilinear across the seam must reach into the neighbour tile
  const half = (c0, w) => { const a = new Float32Array(w * H); for (let r = 0; r < H; r++) for (let c = 0; c < w; c++) a[r * w + c] = g20[r * W + c0 + c]; return a; };
  writeTiff(path.join(root, 'g_split', 'l.tif'), { W: 300, H, data: half(0, 300), sf: 3, bits: 32, comp: 8, epsg: 7855, ul: [ulE, ulN] });
  writeTiff(path.join(root, 'g_split', 'r.tif'), { W: 301, H, data: half(300, 301), sf: 3, bits: 32, comp: 8, epsg: 7855, ul: [ulE + 300, ulN] });
  const sp = loadLocalDem(path.join(root, 'g_split'), bounds, qlog); let me = 0;
  for (let k = 0; k < 50; k++) { const la = LAT0 + (rnd() - 0.5) * 0.004, lo = LON0 + (rnd() - 0.5) * 1.5e-5; me = Math.max(me, Math.abs(sp.sample(la, lo) - hf(...llToMga(la, lo)))); }
  check('two tiles: samples straddling the seam within 0.05 m', sp.tiles === 2 && me < 0.05, `max err ${me.toFixed(4)} m`);
}
console.log(fails ? `${fails} FAILED` : 'ALL PASS');
process.exit(fails ? 1 : 0);
