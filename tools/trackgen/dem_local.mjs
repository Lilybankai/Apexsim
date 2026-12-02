// Drop-in local DEM reader for trackgen (Node built-ins only, no npm deps).
//
// Optional user data: NSW Spatial Services 1 m LiDAR DEM tiles from ELVIS (https://elevation.fsdf.org.au).
//   Formats: GeoTIFF (.tif/.tiff; float32 or int; uncompressed, deflate or LZW; strips or tiles; predictor 1/2/3)
//            or ESRI ASCII grid (.asc, plus optional sibling .prj naming the datum/zone).
//   CRS:     MGA zone 55 (54/56 also understood), GDA94 (EPSG:28355) or GDA2020 (EPSG:7855). Heights: AHD metres.
//   Where:   C:\Users\<you>\Documents\apexsim_assets\nsw_lidar\   or   %APEXSIM_ASSETS%\nsw_lidar\
//            (sub-folders are scanned; tiles outside the track area are skipped without being decoded).
// An .asc without a .prj is assumed to be GDA94 / MGA zone 55. LERC/JPEG-compressed TIFFs are not supported:
// re-export as uncompressed/deflate GeoTIFF or as .asc.
//
// GeoTIFF convention: PixelIsArea (default) -> tiepoint is the upper-left corner of the upper-left pixel and pixel
// (col,row) has its centre at raster coords (col+0.5,row+0.5); PixelIsPoint files are shifted to match.
import fs from 'node:fs';
import path from 'node:path';
import os from 'node:os';
import zlib from 'node:zlib';

// ---------------- TIFF ----------------
const TSIZE = { 1: 1, 2: 1, 3: 2, 4: 4, 5: 8, 6: 1, 7: 1, 8: 2, 9: 4, 10: 8, 11: 4, 12: 8, 16: 8, 17: 8, 18: 8 };
const CNAME = { 2: 'CCITT RLE', 3: 'CCITT G3', 4: 'CCITT G4', 6: 'old-style JPEG', 7: 'JPEG', 34712: 'JPEG2000',
  34887: 'LERC', 34925: 'LZMA', 50000: 'ZSTD', 50001: 'WebP' };

// Parse the first IFD (tags only, no pixel decoding). Returns { t: {tag: values|string}, le, buf, width, height, geo, nodata }.
export function parseTiff(buffer) {
  const buf = buffer instanceof Uint8Array ? buffer : new Uint8Array(buffer);
  const dv = new DataView(buf.buffer, buf.byteOffset, buf.byteLength);
  const bo = String.fromCharCode(buf[0], buf[1]);
  if (bo !== 'II' && bo !== 'MM') throw new Error('not a TIFF (bad byte-order mark)');
  const le = bo === 'II', magic = dv.getUint16(2, le), big = magic === 43;
  if (magic !== 42 && !big) throw new Error('not a TIFF (magic ' + magic + ')');
  const u64 = o => Number(dv.getBigUint64(o, le));
  const ifd = big ? u64(8) : dv.getUint32(4, le), n = big ? u64(ifd) : dv.getUint16(ifd, le);
  const rd = (ty, p) => {
    switch (ty) {
      case 1: case 7: return dv.getUint8(p); case 6: return dv.getInt8(p);
      case 3: return dv.getUint16(p, le); case 8: return dv.getInt16(p, le);
      case 4: return dv.getUint32(p, le); case 9: return dv.getInt32(p, le);
      case 5: return dv.getUint32(p, le) / dv.getUint32(p + 4, le); case 10: return dv.getInt32(p, le) / dv.getInt32(p + 4, le);
      case 11: return dv.getFloat32(p, le); case 12: return dv.getFloat64(p, le);
      case 17: return Number(dv.getBigInt64(p, le)); default: return u64(p);
    }
  };
  const t = {};
  for (let i = 0; i < n; i++) {
    const e = big ? ifd + 8 + i * 20 : ifd + 2 + i * 12;
    const tag = dv.getUint16(e, le), ty = dv.getUint16(e + 2, le), cnt = big ? u64(e + 4) : dv.getUint32(e + 4, le);
    const sz = TSIZE[ty]; if (!sz) continue;
    const vo = big ? e + 12 : e + 8;
    let p = sz * cnt <= (big ? 8 : 4) ? vo : (big ? u64(vo) : dv.getUint32(vo, le));
    if (ty === 2) { t[tag] = new TextDecoder('latin1').decode(buf.subarray(p, p + cnt)).replace(/\0+$/, ''); continue; }
    const v = new Array(cnt);
    for (let k = 0; k < cnt; k++, p += sz) v[k] = rd(ty, p);
    t[tag] = v;
  }
  if (!t[256] || !t[257]) throw new Error('TIFF has no ImageWidth/ImageLength');
  const nd = t[42113] != null ? parseFloat(t[42113]) : null;
  return { t, le, buf, width: t[256][0], height: t[257][0], geo: geoFrom(t), nodata: nd };
}

function geoFrom(t) {
  const g = { tiepoint: t[33922] ? t[33922].slice(0, 6) : null, scale: t[33550] ? t[33550].slice(0, 3) : null,
    transform: t[34264] && t[34264].length >= 16 ? t[34264].slice(0, 16) : null, epsg: null, citation: null, pixelIsPoint: false };
  const d = t[34735], k = {};
  if (d) for (let i = 4; i + 3 < d.length && i < 4 + 4 * d[3]; i += 4) {
    const [id, loc, cnt, off] = d.slice(i, i + 4);
    k[id] = loc === 0 ? off : loc === 34736 ? (t[34736] || [])[off]
      : loc === 34737 ? (t[34737] || '').substr(off, cnt).replace(/[|\0]+$/, '') : null;
  }
  const ok = v => typeof v === 'number' && v > 0 && v < 32767;
  g.epsg = ok(k[3072]) ? k[3072] : ok(k[2048]) ? k[2048] : null;
  g.citation = k[3073] || k[1026] || k[2049] || null;
  g.pixelIsPoint = k[1025] === 2;
  return g;
}

// Decode band 1 of a parsed TIFF into Float32Array.
function decodeTiff(p) {
  const { t, le, buf, width: W, height: H } = p;
  const spp = t[277] ? t[277][0] : 1, bits = t[258] ? t[258][0] : 1, sf = t[339] ? t[339][0] : 1;
  const comp = t[259] ? t[259][0] : 1, pred = t[317] ? t[317][0] : 1, planar = t[284] ? t[284][0] : 1;
  if (![1, 5, 8, 32946, 32773].includes(comp))
    throw new Error(`TIFF compression ${comp} (${CNAME[comp] || 'unknown'}) is not supported; re-export as uncompressed, ` +
      'deflate or LZW GeoTIFF (e.g. gdal_translate -co COMPRESS=DEFLATE) or as an ESRI ASCII grid (.asc)');
  const get = getter(sf, bits);
  if (!get) throw new Error(`TIFF sample format ${sf} with ${bits} bits is not supported`);
  const tiled = !!t[322], cw = tiled ? t[322][0] : W, ch = tiled ? t[323][0] : Math.min(t[278] ? t[278][0] : H, H);
  const offs = t[tiled ? 324 : 273], cnts = t[tiled ? 325 : 279];
  if (!offs || !cnts) throw new Error('TIFF has no strip/tile offsets');
  const across = Math.ceil(W / cw), per = across * Math.ceil(H / ch);
  const cs = planar === 2 ? 1 : spp, bs = bits / 8, px = cs * bs, out = new Float32Array(W * H);
  for (let k = 0; k < per; k++) { // planar 2: the first `per` chunks are band 1
    const x0 = (k % across) * cw, y0 = Math.floor(k / across) * ch, rowsHere = tiled ? ch : Math.min(ch, H - y0);
    const raw = buf.subarray(offs[k], offs[k] + cnts[k]), want = cw * rowsHere * px;
    const b = comp === 1 ? new Uint8Array(raw) : comp === 5 ? lzwDecode(raw, want) : comp === 32773 ? packBits(raw, want) : inflate(raw);
    const rows = Math.min(rowsHere, Math.floor(b.length / (cw * px)));
    let cle = le;
    if (pred === 2) unPred2(b, cw, rows, cs, bs, le);
    else if (pred === 3) { unPredFp(b, cw, rows, cs, bs); cle = false; } // fp predictor output is big-endian bytes
    const v = new DataView(b.buffer, b.byteOffset, b.byteLength), nr = Math.min(rows, H - y0), nc = Math.min(cw, W - x0);
    for (let r = 0; r < nr; r++) {
      const d = (y0 + r) * W + x0;
      for (let c = 0, o = r * cw * px; c < nc; c++, o += px) out[d + c] = get(v, o, cle);
    }
  }
  return out;
}

export function readTiff(buffer) {
  const p = parseTiff(buffer);
  return { width: p.width, height: p.height, data: decodeTiff(p), nodata: p.nodata, geo: p.geo };
}

function getter(sf, bits) {
  const m = {
    '3/32': (v, o, le) => v.getFloat32(o, le), '3/64': (v, o, le) => v.getFloat64(o, le),
    '2/8': (v, o) => v.getInt8(o), '2/16': (v, o, le) => v.getInt16(o, le), '2/32': (v, o, le) => v.getInt32(o, le),
    '1/8': (v, o) => v.getUint8(o), '1/16': (v, o, le) => v.getUint16(o, le), '1/32': (v, o, le) => v.getUint32(o, le),
  };
  return m[sf + '/' + bits];
}

function inflate(raw) { try { return new Uint8Array(zlib.inflateSync(raw)); } catch { return new Uint8Array(zlib.inflateRawSync(raw)); } }

function packBits(src, want) {
  const out = new Uint8Array(want); let i = 0, n = 0;
  while (i < src.length && n < want) {
    const h = src[i++] << 24 >> 24;
    if (h >= 0) { for (let k = 0; k <= h && n < want; k++) out[n++] = src[i++]; }
    else if (h !== -128) { const b = src[i++]; for (let k = 0; k <= -h && n < want; k++) out[n++] = b; }
  }
  return out.subarray(0, n);
}

// TIFF LZW: MSB-first codes, 256 = clear, 257 = EOI, 9..12 bits with "early change" (as libtiff).
function lzwDecode(src, want) {
  const pre = new Int32Array(4096), suf = new Uint8Array(4096), first = new Uint8Array(4096), len = new Uint16Array(4096);
  for (let i = 0; i < 256; i++) { pre[i] = -1; suf[i] = first[i] = i; len[i] = 1; }
  let out = new Uint8Array(Math.max(want, 64)), n = 0, pos = 0, width = 9, next = 258, prev = -1;
  const total = src.length * 8;
  const ensure = k => { if (n + k > out.length) { const o = new Uint8Array(Math.max(out.length * 2, n + k)); o.set(out); out = o; } };
  const emit = c => { const l = len[c]; ensure(l); for (let x = c, p = n + l - 1; x >= 0; x = pre[x]) out[p--] = suf[x]; n += l; };
  while (pos + width <= total) {
    const by = pos >> 3, w24 = (src[by] << 16) | ((src[by + 1] ?? 0) << 8) | (src[by + 2] ?? 0);
    const code = (w24 >> (24 - (pos & 7) - width)) & ((1 << width) - 1); pos += width;
    if (code === 257) break;
    if (code === 256) { next = 258; width = 9; prev = -1; continue; }
    if (prev < 0) { if (code > 255) throw new Error('LZW: bad first code'); emit(code); prev = code; continue; }
    let fc;
    if (code < next) { emit(code); fc = first[code]; }
    else if (code === next) { fc = first[prev]; emit(prev); ensure(1); out[n++] = fc; }
    else throw new Error('LZW: bad code ' + code);
    if (next < 4096) { pre[next] = prev; suf[next] = fc; first[next] = first[prev]; len[next] = len[prev] + 1; next++; }
    if (next >= (1 << width) - 1 && width < 12) width++;
    prev = code;
  }
  return out.subarray(0, n);
}

// Predictor 2: horizontal differencing per sample (integer, in file byte order).
function unPred2(b, cw, rows, cs, bs, le) {
  const v = new DataView(b.buffer, b.byteOffset, b.byteLength), rb = cw * cs * bs;
  for (let r = 0; r < rows; r++) for (let i = cs; i < cw * cs; i++) {
    const o = r * rb + i * bs, p = o - cs * bs;
    if (bs === 1) b[o] = b[o] + b[p];
    else if (bs === 2) v.setUint16(o, v.getUint16(o, le) + v.getUint16(p, le), le);
    else if (bs === 4) v.setUint32(o, v.getUint32(o, le) + v.getUint32(p, le), le);
  }
}

// Predictor 3 (floating point, libtiff/GDAL): per row, byte-wise accumulate (stride = samples) then un-shuffle
// byte planes (MSB plane first). Result is big-endian values.
function unPredFp(b, cw, rows, cs, bs) {
  const wc = cw * cs, rb = wc * bs, tmp = new Uint8Array(rb);
  for (let r = 0; r < rows; r++) {
    const off = r * rb;
    for (let i = cs; i < rb; i++) b[off + i] = b[off + i] + b[off + i - cs];
    tmp.set(b.subarray(off, off + rb));
    for (let k = 0; k < wc; k++) for (let y = 0; y < bs; y++) b[off + k * bs + y] = tmp[y * wc + k];
  }
}

// ---------------- ESRI ASCII grid ----------------
function ascHeader(text) {
  const re = /\S+/g, h = {}; let m;
  while ((m = re.exec(text))) {
    if (!/^[a-z_]/i.test(m[0])) { re.lastIndex = m.index; break; }
    const key = m[0].toLowerCase(), v = re.exec(text);
    if (!v) break;
    h[key] = parseFloat(v[0]);
  }
  if (!(h.ncols > 0 && h.nrows > 0)) throw new Error('ASC header lacks ncols/nrows');
  const dx = h.dx ?? h.cellsize, dy = h.dy ?? h.cellsize;
  if (!(dx > 0 && dy > 0)) throw new Error('ASC header lacks cellsize');
  const xll = h.xllcorner ?? h.xllcenter - dx / 2, yll = h.yllcorner ?? h.yllcenter - dy / 2;
  if (!Number.isFinite(xll) || !Number.isFinite(yll)) throw new Error('ASC header lacks xll/yll');
  const geo = { tiepoint: [0, 0, 0, xll, yll + h.nrows * dy, 0], scale: [dx, dy, 0], transform: null, epsg: null, citation: null, pixelIsPoint: false };
  return { width: h.ncols, height: h.nrows, nodata: h.nodata_value ?? null, geo, re };
}

export function readAsc(text) {
  const { width, height, nodata, geo, re } = ascHeader(text), N = width * height, data = new Float32Array(N);
  let i = 0, m;
  while (i < N && (m = re.exec(text))) data[i++] = +m[0];
  if (i < N) throw new Error(`ASC has ${i} values, expected ${N}`);
  return { width, height, data, nodata, geo };
}

// ---------------- projection / datum ----------------
const D2R = Math.PI / 180, A_ = 6378137, F_ = 1 / 298.257222101, E2 = F_ * (2 - F_), EE = Math.sqrt(E2);
const n1 = F_ / (2 - F_), n2 = n1 * n1, n3 = n2 * n1, n4 = n3 * n1, n5 = n4 * n1, n6 = n5 * n1;
const AA = A_ / (1 + n1) * (1 + n2 / 4 + n4 / 64 + n6 / 256); // rectifying radius
const ALPHA = [ // Krüger n-series to n^6 (Karney 2011)
  n1 / 2 - 2 * n2 / 3 + 5 * n3 / 16 + 41 * n4 / 180 - 127 * n5 / 288 + 7891 * n6 / 37800,
  13 * n2 / 48 - 3 * n3 / 5 + 557 * n4 / 1440 + 281 * n5 / 630 - 1983433 * n6 / 1935360,
  61 * n3 / 240 - 103 * n4 / 140 + 15061 * n5 / 26880 + 167603 * n6 / 181440,
  49561 * n4 / 161280 - 179 * n5 / 168 + 6601661 * n6 / 7257600,
  34729 * n5 / 80640 - 3418889 * n6 / 1995840,
  212378941 * n6 / 319334400];

// GRS80 lat/lon (deg) -> MGA [E, N] (m) in the given zone (datum is whatever the input is in).
export function llToMga(lat, lon, zone = 55) {
  const phi = lat * D2R, lam = (lon - (6 * zone - 183)) * D2R, s = Math.sin(phi);
  const t = Math.sinh(Math.atanh(s) - EE * Math.atanh(EE * s));
  const xi = Math.atan2(t, Math.cos(lam)), eta = Math.atanh(Math.sin(lam) / Math.sqrt(1 + t * t));
  let X = xi, Y = eta;
  for (let j = 1; j <= 6; j++) {
    X += ALPHA[j - 1] * Math.sin(2 * j * xi) * Math.cosh(2 * j * eta);
    Y += ALPHA[j - 1] * Math.cos(2 * j * xi) * Math.sinh(2 * j * eta);
  }
  return [500000 + 0.9996 * AA * Y, 10000000 + 0.9996 * AA * X];
}

const toXyz = (lat, lon) => {
  const p = lat * D2R, l = lon * D2R, N = A_ / Math.sqrt(1 - E2 * Math.sin(p) ** 2);
  return [N * Math.cos(p) * Math.cos(l), N * Math.cos(p) * Math.sin(l), N * (1 - E2) * Math.sin(p)];
};
const fromXyz = ([x, y, z]) => {
  const p = Math.hypot(x, y); let lat = Math.atan2(z, p * (1 - E2));
  for (let i = 0; i < 6; i++) {
    const N = A_ / Math.sqrt(1 - E2 * Math.sin(lat) ** 2), h = p / Math.cos(lat) - N;
    lat = Math.atan2(z, p * (1 - E2 * N / (N + h)));
  }
  return [lat / D2R, Math.atan2(y, x) / D2R];
};
// ICSM GDA94 -> GDA2020 7-parameter Helmert, coordinate-frame rotation convention (GDA2020 Technical Manual).
const AS = Math.PI / 648000;
const HP = { tx: 0.06155, ty: -0.01087, tz: -0.04019, rx: -0.0394924 * AS, ry: -0.0327221 * AS, rz: -0.0328979 * AS, s: -0.009994e-6 };
function h94to20([x, y, z]) {
  const k = 1 + HP.s;
  return [HP.tx + k * (x + HP.rz * y - HP.ry * z), HP.ty + k * (-HP.rz * x + y + HP.rx * z), HP.tz + k * (HP.ry * x - HP.rx * y + z)];
}
export function gda94ToGda2020(lat, lon) { return fromXyz(h94to20(toXyz(lat, lon))); }
// Inverse by fixed-point iteration (sub-micrometre after 2 rounds). WGS84 input is treated as GDA2020.
export function gda2020ToGda94(lat, lon) {
  const p20 = toXyz(lat, lon); let p = p20;
  for (let i = 0; i < 3; i++) { const f = h94to20(p); p = p.map((v, k) => v + p20[k] - f[k]); }
  return fromXyz(p);
}

// ---------------- local DEM folder ----------------
export function findLocalDemDir() {
  const c = [];
  if (process.env.APEXSIM_ASSETS) c.push(path.join(process.env.APEXSIM_ASSETS, 'nsw_lidar'));
  c.push(path.join(os.homedir(), 'Documents', 'apexsim_assets', 'nsw_lidar'));
  return c.find(d => { try { return fs.statSync(d).isDirectory(); } catch { return false; } }) || null;
}

function walk(dir, out = []) {
  for (const e of fs.readdirSync(dir, { withFileTypes: true })) {
    const f = path.join(dir, e.name);
    if (e.isDirectory()) walk(f, out); else if (/\.(tiff?|asc)$/i.test(e.name)) out.push(f);
  }
  return out;
}

// raster (i,j) <-> world (x,y) affine; pixel (c,r) centre at raster (c+0.5, r+0.5).
function affine(geo) {
  let a, b, c, d, e, f; const t = geo.transform;
  if (t) [a, b, c, d, e, f] = [t[0], t[1], t[3], t[4], t[5], t[7]];
  else if (geo.tiepoint && geo.scale) {
    const [I, J, , X, Y] = geo.tiepoint, [sx, sy] = geo.scale;
    [a, b, c, d, e, f] = [sx, 0, X - I * sx, 0, -sy, Y + J * sy];
  } else return null;
  if (geo.pixelIsPoint) { c -= (a + b) / 2; f -= (d + e) / 2; }
  const det = a * e - b * d;
  if (!det) return null;
  return { fwd: (i, j) => [a * i + b * j + c, d * i + e * j + f], cell: Math.sqrt(Math.abs(det)),
    inv: (x, y) => { x -= c; y -= f; return [(e * x - b * y) / det, (-d * x + a * y) / det]; } };
}

const crsFromEpsg = (epsg, cit) => {
  if (epsg >= 28348 && epsg <= 28358) return { gda94: true, zone: epsg - 28300 };
  if (epsg >= 7846 && epsg <= 7859) return { gda94: false, zone: epsg - 7800 };
  if (cit && /MGA/i.test(cit)) return crsFromText(cit);
  return null;
};
const crsFromText = s => { const m = /(?:zone[\s_]*|_)(\d{2})(?!\d)/i.exec(s); return { gda94: !/GDA\s*_?2020/i.test(s), zone: m ? +m[1] : 55 }; };
const crsLabel = c => `${c.gda94 ? 'GDA94' : 'GDA2020'} / MGA zone ${c.zone} (EPSG:${c.gda94 ? 28300 + c.zone : 7800 + c.zone})`;
const project = (crs, lat, lon) => crs.gda94 ? llToMga(...gda2020ToGda94(lat, lon), crs.zone) : llToMga(lat, lon, crs.zone);

// Load every tile in `dir` (recursive) that overlaps bounds {latMin,latMax,lonMin,lonMax} (WGS84/GDA2020).
// Returns null if nothing usable, else { tiles, cellSize, crsSummary, files, sample(lat, lon) -> AHD m | NaN }.
export function loadLocalDem(dir, bounds, log = console.log) {
  if (!dir || !fs.existsSync(dir)) return null;
  const tiles = [], files = [], counts = {}; let skipped = 0;
  for (const f of walk(dir)) {
    const name = path.relative(dir, f);
    try {
      let info, crs, decode;
      if (/\.asc$/i.test(f)) {
        const fd = fs.openSync(f, 'r'), hb = Buffer.alloc(4096), nb = fs.readSync(fd, hb, 0, 4096, 0); fs.closeSync(fd);
        info = ascHeader(hb.toString('latin1', 0, nb));
        const base = path.basename(f).replace(/\.asc$/i, '').toLowerCase();
        const prj = fs.readdirSync(path.dirname(f)).find(e => e.toLowerCase() === base + '.prj');
        if (prj) crs = crsFromText(fs.readFileSync(path.join(path.dirname(f), prj), 'latin1'));
        else { crs = { gda94: true, zone: 55 }; log(`[dem] ${name}: no .prj, assuming GDA94 / MGA zone 55`); }
        decode = () => readAsc(fs.readFileSync(f, 'latin1'));
      } else {
        const p = parseTiff(fs.readFileSync(f));
        info = p; crs = crsFromEpsg(p.geo.epsg, p.geo.citation);
        decode = () => ({ data: decodeTiff(p), nodata: p.nodata });
      }
      if (!crs) { log(`[dem] ${name}: unknown CRS (EPSG ${info.geo.epsg}, "${info.geo.citation || ''}") - skipped`); continue; }
      const A = affine(info.geo);
      if (!A) { log(`[dem] ${name}: no georeferencing - skipped`); continue; }
      // tile extent vs. bounds projected into the tile's CRS (5x5 samples, 50 m margin)
      let x0 = 1e18, x1 = -1e18, y0 = 1e18, y1 = -1e18, bx0 = 1e18, bx1 = -1e18, by0 = 1e18, by1 = -1e18;
      for (const [i, j] of [[0, 0], [info.width, 0], [0, info.height], [info.width, info.height]]) {
        const [x, y] = A.fwd(i, j); x0 = Math.min(x0, x); x1 = Math.max(x1, x); y0 = Math.min(y0, y); y1 = Math.max(y1, y);
      }
      for (let u = 0; u <= 4; u++) for (let v = 0; v <= 4; v++) {
        const [x, y] = project(crs, bounds.latMin + (bounds.latMax - bounds.latMin) * u / 4, bounds.lonMin + (bounds.lonMax - bounds.lonMin) * v / 4);
        bx0 = Math.min(bx0, x); bx1 = Math.max(bx1, x); by0 = Math.min(by0, y); by1 = Math.max(by1, y);
      }
      if (x1 < bx0 - 50 || x0 > bx1 + 50 || y1 < by0 - 50 || y0 > by1 + 50) { skipped++; continue; }
      const r = decode(), lbl = crsLabel(crs);
      tiles.push({ crs, key: crs.zone + (crs.gda94 ? '/94' : '/20'), w: info.width, h: info.height, data: r.data, A,
        nd: r.nodata == null ? NaN : Math.fround(r.nodata) });
      files.push(name); counts[lbl] = (counts[lbl] || 0) + 1;
    } catch (e) { log(`[dem] ${name}: ${e.message} - skipped`); }
  }
  if (skipped) log(`[dem] ${skipped} tile(s) outside the area skipped`);
  if (!tiles.length) return null;
  tiles.sort((a, b) => a.A.cell - b.A.cell); // finest first
  const groups = new Map();
  for (const T of tiles) { if (!groups.has(T.key)) groups.set(T.key, { crs: T.crs, tiles: [] }); groups.get(T.key).tiles.push(T); }

  const ok = (v, T) => Number.isFinite(v) && v !== T.nd && v > -1000 && v < 100000;
  const px = (g, T, c, r) => { // pixel centre value, looking into neighbouring tiles at the edges
    if (c >= 0 && r >= 0 && c < T.w && r < T.h) { const v = T.data[r * T.w + c]; return ok(v, T) ? v : NaN; }
    const [x, y] = T.A.fwd(c + 0.5, r + 0.5);
    for (const U of g.tiles) {
      if (U === T) continue;
      const [i, j] = U.A.inv(x, y), cc = Math.floor(i), rr = Math.floor(j);
      if (cc >= 0 && rr >= 0 && cc < U.w && rr < U.h) { const v = U.data[rr * U.w + cc]; return ok(v, U) ? v : NaN; }
    }
    return NaN;
  };
  const sample = (lat, lon) => {
    for (const g of groups.values()) {
      const [x, y] = project(g.crs, lat, lon);
      for (const T of g.tiles) {
        const [i, j] = T.A.inv(x, y);
        if (!(i >= 0 && j >= 0 && i <= T.w && j <= T.h)) continue;
        const fx = i - 0.5, fy = j - 0.5, c0 = Math.floor(fx), r0 = Math.floor(fy), tx = fx - c0, ty = fy - r0;
        const w = [(1 - tx) * (1 - ty), tx * (1 - ty), (1 - tx) * ty, tx * ty];
        const v = [px(g, T, c0, r0), px(g, T, c0 + 1, r0), px(g, T, c0, r0 + 1), px(g, T, c0 + 1, r0 + 1)];
        let s = 0, best = -1;
        for (let k = 0; k < 4; k++) { if (Number.isNaN(v[k])) continue; s += w[k] * v[k]; if (best < 0 || w[k] > w[best]) best = k; }
        if (best < 0) return NaN;
        return v.some(Number.isNaN) ? v[best] : s; // 1-3 nodata -> nearest valid neighbour
      }
    }
    return NaN;
  };
  const crsSummary = Object.entries(counts).map(([k, n]) => `${k} x${n}`).join('; ');
  return { tiles: tiles.length, cellSize: tiles[0].A.cell, crsSummary, files, sample };
}
