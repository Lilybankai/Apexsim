// build_textures.mjs - reproducible PBR texture build for APEXSIM (Node >= 18, no npm deps).
//
// Usage (from the repo root):
//   node tools/textures/build_textures.mjs            # download (if missing) + build all + verify
//   node tools/textures/build_textures.mjs asphalt    # build only the named material(s)
//   node tools/textures/build_textures.mjs --verify   # only verify existing data/textures/*.dds
//
// Requirements:
//   - tools/textures/bin/texconv.exe  (DirectXTex, MIT; https://github.com/microsoft/DirectXTex/releases)
//     The script downloads releases/latest/download/texconv.exe if it is missing.
//   - ffmpeg.exe on PATH or at %LOCALAPPDATA%\Microsoft\WinGet\Links\ffmpeg.exe (image decoding only)
//   - C:\Windows\System32\tar.exe (bsdtar, ships with Windows 10+) to unpack ambientCG zips
//
// Pipeline per material:
//   download CC0 source maps -> tools/textures/cache/<src>_<id>_<res>/ (gitignored; archives are
//   extracted into their own empty dir and only image files are read, nothing is executed)
//   -> ffmpeg decodes each map to raw RGBA -> Node channel-packs / adjusts -> uncompressed DDS
//   -> texconv: resize + full mip chain + BC7_UNORM_SRGB (albedo) / BC5_UNORM (normal) / BC7_UNORM (rma)
//   -> data/textures/<name>_{albedo,normal,rma}.dds
// Finally writes data/textures/textures.txt (incl. mean albedo of the top mip) and verifies headers.
//
// Channel conventions (consumed by the engine):
//   albedo : sRGB colour, A = 1 (leaves: A = opacity, mips use texconv -keepcoverage)
//   normal : BC5 R = X, G = Y of the tangent-space normal, OpenGL convention (+Y up the image)
//   rma    : R = roughness, G = ambient occlusion (1 if none), B = height (0.5 if none), linear

import fs from 'node:fs';
import path from 'node:path';
import { execFileSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';

const HERE = path.dirname(fileURLToPath(import.meta.url));
const ROOT = path.resolve(HERE, '..', '..');
const CACHE = path.join(HERE, 'cache');
const BIN = path.join(HERE, 'bin');
const WORK = path.join(CACHE, '_work');
const OUT = path.join(ROOT, 'data', 'textures');
const TEXCONV = path.join(BIN, 'texconv.exe');
const TEXCONV_URL = 'https://github.com/microsoft/DirectXTex/releases/latest/download/texconv.exe';
const TAR = 'C:\\Windows\\System32\\tar.exe';

function findFfmpeg() {
  const cands = [path.join(process.env.LOCALAPPDATA || '', 'Microsoft', 'WinGet', 'Links', 'ffmpeg.exe')];
  for (const c of cands) if (fs.existsSync(c)) return c;
  return 'ffmpeg';
}
const FFMPEG = findFfmpeg();

// ---------------------------------------------------------------------------------------------
// Material definitions.
//   src 'ph'  = Poly Haven (polyhaven.com, CC0). Maps fetched individually at `res` (2k).
//   src 'acg' = ambientCG (ambientcg.com, CC0). One zip per `res` variant (e.g. 2K-JPG).
//   size: output resolution [w, h] per map. sizeM: real-world size covered by one tile (metres).
//   adjust: optional albedo calibration (documented in textures.txt).
// ---------------------------------------------------------------------------------------------
const MATERIALS = [
  { name: 'asphalt', src: 'ph', id: 'asphalt_track', res: '2k', author: 'Dimitrios Savva',
    sizeM: 2.0, albedo: [2048, 2048], normal: [2048, 2048], rma: [1024, 1024],
    // Source scan is a very dark fresh tarmac (mean sRGB ~34,30,27) with a warm cast; lift to a
    // mid/dark grey race surface and remove most of the brown tint (detail is preserved: linear gain).
    adjust: { targetMeanSRGB: 72, saturation: 0.35 },
    notes: 'race-track asphalt, fine aggregate, no markings/cracks' },
  { name: 'concrete', src: 'ph', id: 'concrete_wall_009', res: '2k', author: 'Charlotte Baglioni',
    sizeM: 1.805, albedo: [2048, 2048], normal: [1024, 1024], rma: [1024, 1024],
    notes: 'light grey cast concrete wall, faint horizontal formwork lines, light weathering' },
  { name: 'grass', src: 'ph', id: 'grass_ground', res: '2k', author: 'Charlotte Baglioni',
    sizeM: 2.51, albedo: [2048, 2048], normal: [1024, 1024], rma: [1024, 1024],
    notes: 'short dry mown grass, yellow-green/straw with dirt patches (summer look)' },
  { name: 'dirt', src: 'ph', id: 'red_dirt_mud_01', res: '2k', author: 'Rob Tuytel',
    sizeM: 1.5, albedo: [1024, 1024], normal: [1024, 1024], rma: [1024, 1024],
    notes: 'dry red-brown/ochre soil with fine grit' },
  { name: 'gravel', src: 'ph', id: 'clean_pebbles', res: '2k', author: 'Dario Barresi (processing), Charlotte Baglioni (photography)',
    sizeM: 2.0, albedo: [1024, 1024], normal: [1024, 1024], rma: [1024, 1024],
    notes: 'small rounded grey-beige pebbles (gravel trap)' },
  { name: 'rock', src: 'ph', id: 'rock_face_03', res: '2k', author: 'Dario Barresi (photography), Rico Cilliers (processing)',
    sizeM: 2.7, albedo: [1024, 1024], normal: [1024, 1024], rma: [1024, 1024],
    notes: 'weathered brown rock face for cuttings/embankments' },
  { name: 'bark', src: 'acg', id: 'Bark009', res: '2K-JPG', author: 'Lennart Demes (ambientCG)',
    sizeM: 1.0, albedo: [1024, 1024], normal: [1024, 1024], rma: [1024, 1024],
    notes: 'smooth pale cream/grey bark with peeling patches (ghost-gum-like). sizeM is an estimate (no metadata)' },
  { name: 'leaves', src: 'acg', id: 'LeafSet013', res: '2K-PNG', author: 'Lennart Demes (ambientCG)', atlas: true,
    sizeM: 0.30, albedo: [2048, 1024], normal: [1024, 512], rma: [1024, 512],
    notes: 'atlas of 6 narrow lance-shaped leaves (eucalyptus-like) in a row, 2:1 aspect; alpha = opacity; ' +
           'transparent texels colour-dilated (push-pull) to avoid halos. sizeM = atlas width estimate' },
  { name: 'fabric', src: 'acg', id: 'Fabric030', res: '1K-JPG', author: 'Lennart Demes (ambientCG)',
    sizeM: 0.5, albedo: [512, 512], normal: [512, 512], rma: [512, 512],
    // Source is mid grey (sRGB ~95); darken to a dark technical/alcantara-like cockpit fabric.
    adjust: { targetMeanSRGB: 45, saturation: 0.5 },
    notes: 'fine grey woven fabric darkened for cockpit trim. sizeM is an estimate' },
];

// ---------------------------------------------------------------------------------------------
// Utilities
// ---------------------------------------------------------------------------------------------
const log = (...a) => console.log(...a);
const mkdirp = (d) => fs.mkdirSync(d, { recursive: true });

async function download(url, dest) {
  if (fs.existsSync(dest) && fs.statSync(dest).size > 0) return dest;
  log(`  download ${url}`);
  let buf;
  for (let attempt = 1; ; attempt++) {
    try {
      const r = await fetch(url, { redirect: 'follow' });
      if (!r.ok) throw new Error(`HTTP ${r.status} for ${url}`);
      buf = Buffer.from(await r.arrayBuffer());
      break;
    } catch (e) {
      if (attempt >= 4) throw e;
      log(`    retry ${attempt} (${e.message})`);
      await new Promise((res) => setTimeout(res, 2000 * attempt));
    }
  }
  mkdirp(path.dirname(dest));
  fs.writeFileSync(dest + '.part', buf);
  fs.renameSync(dest + '.part', dest);
  return dest;
}

async function ensureTexconv() {
  if (fs.existsSync(TEXCONV)) return;
  mkdirp(BIN);
  await download(TEXCONV_URL, TEXCONV);
}

// Poly Haven: one file per map. Normals as PNG (avoid JPEG artefacts in the vector data).
async function fetchPolyHaven(m) {
  const dir = path.join(CACHE, `ph_${m.id}_${m.res}`);
  mkdirp(dir);
  const filesJson = path.join(dir, 'files.json');
  if (!fs.existsSync(filesJson)) await download(`https://api.polyhaven.com/files/${m.id}`, filesJson);
  const files = JSON.parse(fs.readFileSync(filesJson, 'utf8'));
  const pick = (key, fmt) => files[key]?.[m.res]?.[fmt]?.url;
  const want = {
    color: pick('Diffuse', 'png'),
    normal: pick('nor_gl', 'png'),
    rough: pick('Rough', 'jpg'),
    ao: pick('AO', 'jpg'),
    disp: pick('Displacement', 'jpg'),
  };
  if (!want.color || !want.normal) throw new Error(`Poly Haven ${m.id}: missing diffuse or nor_gl at ${m.res}`);
  const out = { sourceUrl: `https://polyhaven.com/a/${m.id}` };
  for (const [k, url] of Object.entries(want)) {
    if (!url) continue;
    out[k] = await download(url, path.join(dir, path.basename(new URL(url).pathname)));
  }
  return out;
}

// ambientCG: one zip; extracted with bsdtar into its own empty dir (data only).
async function fetchAmbientCG(m) {
  const key = `acg_${m.id}_${m.res}`;
  const zip = path.join(CACHE, `${key}.zip`);
  await download(`https://ambientcg.com/get?file=${m.id}_${m.res}.zip`, zip);
  const head = fs.readFileSync(zip).subarray(0, 4);
  if (head.toString('binary') !== 'PK\x03\x04') throw new Error(`${zip} is not a zip`);
  const dir = path.join(CACHE, key);
  if (!fs.existsSync(dir) || fs.readdirSync(dir).length === 0) {
    mkdirp(dir);
    execFileSync(TAR, ['-xf', zip, '-C', dir]);
  }
  const files = fs.readdirSync(dir);
  const find = (suffix) => {
    const f = files.find((n) => n.toLowerCase().endsWith(suffix.toLowerCase()) && !n.includes('..'));
    return f ? path.join(dir, f) : undefined;
  };
  const ext = m.res.endsWith('PNG') ? '.png' : '.jpg';
  const out = {
    sourceUrl: `https://ambientcg.com/view?id=${m.id}`,
    color: find(`_Color${ext}`),
    normal: find(`_NormalGL${ext}`),
    rough: find(`_Roughness${ext}`),
    ao: find(`_AmbientOcclusion${ext}`),
    disp: find(`_Displacement${ext}`),
    opacity: find(`_Opacity${ext}`),
  };
  if (!out.color || !out.normal) throw new Error(`ambientCG ${m.id}: missing Color or NormalGL`);
  return out;
}

// Decode any image to 8-bit RGBA via ffmpeg (no scaling; texconv does the resizing).
function decodeRGBA(file) {
  let stderr = '';
  let data;
  try {
    data = execFileSync(FFMPEG, ['-hide_banner', '-loglevel', 'error', '-i', file, '-frames:v', '1',
      '-f', 'rawvideo', '-pix_fmt', 'rgba', '-'], { maxBuffer: 1 << 30, stdio: ['ignore', 'pipe', 'pipe'] });
  } catch (e) { throw new Error(`ffmpeg failed on ${file}: ${e.stderr}`); }
  // ffmpeg -i with no output exits non-zero but prints the stream info (incl. WxH) on stderr.
  try {
    execFileSync(FFMPEG, ['-hide_banner', '-i', file], { stdio: ['ignore', 'pipe', 'pipe'] });
  } catch (e) { stderr = e.stderr.toString(); }
  const mm = /Stream .*Video: .*?, (\d+)x(\d+)/.exec(stderr);
  if (!mm) throw new Error(`cannot read size of ${file}`);
  const w = +mm[1], h = +mm[2];
  if (data.length !== w * h * 4) throw new Error(`size mismatch decoding ${file}: ${data.length} vs ${w}x${h}`);
  return { w, h, data };
}

// Write an uncompressed DX10-header DDS (R8G8B8A8_UNORM or _SRGB), single mip.
function writeDDS(file, w, h, rgba, srgb) {
  const hdr = Buffer.alloc(4 + 124 + 20);
  hdr.write('DDS ', 0, 'ascii');
  hdr.writeUInt32LE(124, 4);                       // dwSize
  hdr.writeUInt32LE(0x1 | 0x2 | 0x4 | 0x1000 | 0x8, 8); // CAPS|HEIGHT|WIDTH|PIXELFORMAT|PITCH
  hdr.writeUInt32LE(h, 12);
  hdr.writeUInt32LE(w, 16);
  hdr.writeUInt32LE(w * 4, 20);                    // pitch
  hdr.writeUInt32LE(1, 28);                        // mip count
  hdr.writeUInt32LE(32, 76);                       // ddspf.dwSize
  hdr.writeUInt32LE(0x4, 80);                      // DDPF_FOURCC
  hdr.write('DX10', 84, 'ascii');
  hdr.writeUInt32LE(0x1000, 108);                  // DDSCAPS_TEXTURE
  hdr.writeUInt32LE(srgb ? 29 : 28, 128);          // DXGI_FORMAT_R8G8B8A8_UNORM(_SRGB)
  hdr.writeUInt32LE(3, 132);                       // D3D10_RESOURCE_DIMENSION_TEXTURE2D
  hdr.writeUInt32LE(0, 136);
  hdr.writeUInt32LE(1, 140);                       // array size
  hdr.writeUInt32LE(0, 144);
  fs.writeFileSync(file, Buffer.concat([hdr, rgba]));
}

const s2l = (c) => { c /= 255; return c <= 0.04045 ? c / 12.92 : Math.pow((c + 0.055) / 1.055, 2.4); };
const l2s = (c) => { c = Math.min(1, Math.max(0, c)); return 255 * (c <= 0.0031308 ? c * 12.92 : 1.055 * Math.pow(c, 1 / 2.4) - 0.055); };
const S2L = new Float64Array(256).map((_, i) => s2l(i));

// Linear-space gain so that mean luminance hits targetMeanSRGB; optional saturation scale.
function adjustAlbedo(img, { targetMeanSRGB, saturation = 1 }) {
  const { data } = img; const n = data.length / 4;
  let sum = 0;
  for (let i = 0; i < n; i++) {
    const r = S2L[data[i * 4]], g = S2L[data[i * 4 + 1]], b = S2L[data[i * 4 + 2]];
    sum += 0.2126 * r + 0.7152 * g + 0.0722 * b;
  }
  const gain = s2l(targetMeanSRGB) / (sum / n);
  for (let i = 0; i < n; i++) {
    let r = S2L[data[i * 4]] * gain, g = S2L[data[i * 4 + 1]] * gain, b = S2L[data[i * 4 + 2]] * gain;
    const y = 0.2126 * r + 0.7152 * g + 0.0722 * b;
    r = y + (r - y) * saturation; g = y + (g - y) * saturation; b = y + (b - y) * saturation;
    data[i * 4] = Math.round(l2s(r)); data[i * 4 + 1] = Math.round(l2s(g)); data[i * 4 + 2] = Math.round(l2s(b));
  }
  return gain;
}

// Push-pull colour dilation: fills RGB of transparent texels from nearby opaque ones (in linear),
// so mips / bilinear filtering never pull in the atlas background colour.
function dilateByAlpha(img) {
  const { w, h, data } = img;
  const levels = [];
  let cw = w, ch = h;
  let C = new Float32Array(w * h * 3), W = new Float32Array(w * h);
  for (let i = 0; i < w * h; i++) {
    const a = data[i * 4 + 3] / 255;
    W[i] = a;
    for (let k = 0; k < 3; k++) C[i * 3 + k] = S2L[data[i * 4 + k]] * a;
  }
  levels.push({ w: cw, h: ch, C, W });
  while (cw > 1 || ch > 1) {
    const nw = Math.max(1, cw >> 1), nh = Math.max(1, ch >> 1);
    const NC = new Float32Array(nw * nh * 3), NW = new Float32Array(nw * nh);
    for (let y = 0; y < nh; y++) for (let x = 0; x < nw; x++) {
      let ws = 0; const cs = [0, 0, 0]; let cnt = 0;
      for (let dy = 0; dy < 2; dy++) for (let dx = 0; dx < 2; dx++) {
        const sx = Math.min(cw - 1, x * 2 + dx), sy = Math.min(ch - 1, y * 2 + dy), si = sy * cw + sx;
        ws += W[si]; for (let k = 0; k < 3; k++) cs[k] += C[si * 3 + k]; cnt++;
      }
      const o = y * nw + x;
      NW[o] = ws / cnt; for (let k = 0; k < 3; k++) NC[o * 3 + k] = cs[k] / cnt;
    }
    levels.push({ w: nw, h: nh, C: NC, W: NW });
    C = NC; W = NW; cw = nw; ch = nh;
  }
  // pull: F_l = c + (1 - w) * up(F_{l+1}), with premultiplied c.
  let top = levels[levels.length - 1];
  let F = new Float32Array(3);
  for (let k = 0; k < 3; k++) F[k] = top.W[0] > 0 ? top.C[k] / top.W[0] : 0;
  for (let l = levels.length - 2; l >= 0; l--) {
    const L = levels[l], P = levels[l + 1];
    const NF = new Float32Array(L.w * L.h * 3);
    for (let y = 0; y < L.h; y++) for (let x = 0; x < L.w; x++) {
      const i = y * L.w + x, pi = Math.min(P.h - 1, y >> 1) * P.w + Math.min(P.w - 1, x >> 1);
      const wv = Math.min(1, L.W[i]);
      for (let k = 0; k < 3; k++) NF[i * 3 + k] = L.C[i * 3 + k] + (1 - wv) * F[pi * 3 + k];
    }
    F = NF;
  }
  for (let i = 0; i < w * h; i++) {
    if (data[i * 4 + 3] === 255) continue;
    for (let k = 0; k < 3; k++) {
      const a = data[i * 4 + 3] / 255;
      // keep the original colour weight for partially covered texels, fill the rest
      const lin = a > 0 ? (S2L[data[i * 4 + k]] * a + F[i * 3 + k] * (1 - a)) : F[i * 3 + k];
      data[i * 4 + k] = Math.round(l2s(a > 0 ? lin : F[i * 3 + k]));
    }
  }
}

function texconv(input, outDir, fmt, [w, h], extra = []) {
  const args = ['-nologo', '-y', '-dx10', '-f', fmt, '-m', '0', '-w', String(w), '-h', String(h), '-o', outDir, ...extra, input];
  execFileSync(TEXCONV, args, { stdio: ['ignore', 'pipe', 'pipe'] });
}

// ---------------------------------------------------------------------------------------------
// Build one material
// ---------------------------------------------------------------------------------------------
async function buildMaterial(m) {
  log(`[${m.name}] ${m.src}:${m.id} (${m.res})`);
  const src = m.src === 'ph' ? await fetchPolyHaven(m) : await fetchAmbientCG(m);
  m.sourceUrl = src.sourceUrl;
  const work = path.join(WORK, m.name);
  fs.rmSync(work, { recursive: true, force: true });
  mkdirp(work);

  // Albedo
  const col = decodeRGBA(src.color);
  m.sourceRes = `${col.w}x${col.h}`;
  if (m.atlas && src.opacity) {
    const op = decodeRGBA(src.opacity);
    if (op.w !== col.w || op.h !== col.h) throw new Error('opacity size mismatch');
    for (let i = 0; i < col.w * col.h; i++) col.data[i * 4 + 3] = op.data[i * 4];
    dilateByAlpha(col);
  } else {
    for (let i = 0; i < col.w * col.h; i++) col.data[i * 4 + 3] = 255;
  }
  if (m.adjust) m.gain = adjustAlbedo(col, m.adjust);
  const albIn = path.join(work, `${m.name}_albedo.dds`);
  writeDDS(albIn, col.w, col.h, col.data, true);
  const albExtra = ['-srgb'];
  if (m.atlas) albExtra.push('-keepcoverage', '0.5', '-sepalpha');
  texconv(albIn, OUT, 'BC7_UNORM_SRGB', m.albedo, albExtra);

  // Normal (OpenGL convention, X/Y into R/G)
  const nor = decodeRGBA(src.normal);
  for (let i = 0; i < nor.w * nor.h; i++) nor.data[i * 4 + 3] = 255;
  const norIn = path.join(work, `${m.name}_normal.dds`);
  writeDDS(norIn, nor.w, nor.h, nor.data, false);
  texconv(norIn, OUT, 'BC5_UNORM', m.normal);

  // RMA pack
  const r = src.rough ? decodeRGBA(src.rough) : null;
  const a = src.ao ? decodeRGBA(src.ao) : null;
  const d = src.disp ? decodeRGBA(src.disp) : null;
  const base = r || a || d || nor;
  for (const x of [r, a, d]) if (x && (x.w !== base.w || x.h !== base.h)) throw new Error(`${m.name}: rma map size mismatch`);
  const rma = Buffer.alloc(base.w * base.h * 4);
  for (let i = 0; i < base.w * base.h; i++) {
    rma[i * 4] = r ? r.data[i * 4] : 204;    // default roughness 0.8
    rma[i * 4 + 1] = a ? a.data[i * 4] : 255;
    rma[i * 4 + 2] = d ? d.data[i * 4] : 128;
    rma[i * 4 + 3] = 255;
  }
  m.rmaSources = `R=${r ? 'roughness' : 'const 0.8'} G=${a ? 'AO' : 'const 1'} B=${d ? 'displacement' : 'const 0.5'}`;
  const rmaIn = path.join(work, `${m.name}_rma.dds`);
  writeDDS(rmaIn, base.w, base.h, rma, false);
  texconv(rmaIn, OUT, 'BC7_UNORM', m.rma);
}

// ---------------------------------------------------------------------------------------------
// Verification: parse DDS headers, compute top-mip mean albedo, contact sheet.
// ---------------------------------------------------------------------------------------------
const DXGI = { 98: 'BC7_UNORM', 99: 'BC7_UNORM_SRGB', 83: 'BC5_UNORM', 71: 'BC1_UNORM', 72: 'BC1_UNORM_SRGB', 28: 'R8G8B8A8_UNORM', 29: 'R8G8B8A8_UNORM_SRGB' };
function readDDSHeader(file) {
  const b = fs.readFileSync(file);
  if (b.toString('ascii', 0, 4) !== 'DDS ') throw new Error(`${file}: not DDS`);
  const h = b.readUInt32LE(12), w = b.readUInt32LE(16), mips = b.readUInt32LE(28) || 1;
  const fourcc = b.toString('ascii', 84, 88);
  const fmt = fourcc === 'DX10' ? (DXGI[b.readUInt32LE(128)] || `DXGI ${b.readUInt32LE(128)}`) : fourcc;
  const fullMips = Math.floor(Math.log2(Math.max(w, h))) + 1;
  // expected payload size for BC formats
  const bpb = /BC1/.test(fmt) ? 8 : 16;
  let bytes = 0;
  for (let i = 0, mw = w, mh = h; i < mips; i++, mw = Math.max(1, mw >> 1), mh = Math.max(1, mh >> 1))
    bytes += Math.max(1, Math.ceil(mw / 4)) * Math.max(1, Math.ceil(mh / 4)) * bpb;
  const hdrSize = fourcc === 'DX10' ? 148 : 128;
  return { w, h, mips, fullMips, fmt, size: b.length, payloadOk: b.length === hdrSize + bytes };
}

function meanAlbedo(ddsFile, tmpDir) {
  mkdirp(tmpDir);
  execFileSync(TEXCONV, ['-nologo', '-y', '-ft', 'png', '-f', 'R8G8B8A8_UNORM_SRGB', '-m', '1', '-o', tmpDir, ddsFile], { stdio: 'pipe' });
  const png = path.join(tmpDir, path.basename(ddsFile, '.dds') + '.png');
  const img = decodeRGBA(png);
  let s = [0, 0, 0], l = [0, 0, 0], wsum = 0;
  for (let i = 0; i < img.w * img.h; i++) {
    const a = img.data[i * 4 + 3] / 255;
    if (a < 0.5) continue; // leaves: only count opaque texels
    wsum++;
    for (let k = 0; k < 3; k++) { s[k] += img.data[i * 4 + k]; l[k] += S2L[img.data[i * 4 + k]]; }
  }
  const srgb = s.map((v) => Math.round(v / wsum));
  const lin = l.map((v) => v / wsum);
  const lum = 0.2126 * lin[0] + 0.7152 * lin[1] + 0.0722 * lin[2];
  return { png, srgb, linSRGB: lin.map((v) => Math.round(l2s(v))), lum, coverage: wsum / (img.w * img.h) };
}

function verifyAndReport(materials) {
  const tmp = path.join(CACHE, '_verify');
  fs.rmSync(tmp, { recursive: true, force: true });
  mkdirp(tmp);
  let total = 0; let ok = true;
  const lines = [];
  for (const m of materials) {
    const info = {};
    for (const kind of ['albedo', 'normal', 'rma']) {
      const f = path.join(OUT, `${m.name}_${kind}.dds`);
      if (!fs.existsSync(f)) { log(`  MISSING ${f}`); ok = false; continue; }
      const hd = readDDSHeader(f);
      total += hd.size;
      const want = kind === 'albedo' ? 'BC7_UNORM_SRGB' : kind === 'normal' ? 'BC5_UNORM' : 'BC7_UNORM';
      const good = hd.fmt === want && hd.mips === hd.fullMips && hd.payloadOk && (hd.w & (hd.w - 1)) === 0 && (hd.h & (hd.h - 1)) === 0;
      if (!good) ok = false;
      info[kind] = hd;
      log(`  ${good ? 'ok ' : 'BAD'} ${path.basename(f).padEnd(22)} ${hd.fmt.padEnd(15)} ${hd.w}x${hd.h} mips ${hd.mips}/${hd.fullMips} ${(hd.size / 1048576).toFixed(2)} MB`);
    }
    const alb = path.join(OUT, `${m.name}_albedo.dds`);
    if (fs.existsSync(alb)) { m.mean = meanAlbedo(alb, tmp); m.info = info; }
  }
  log(`  total data/textures DDS: ${(total / 1048576).toFixed(2)} MB`);
  return { ok, total, tmp };
}

function contactSheet(materials, tmp) {
  // Each albedo top mip tiled 2x2 (to expose seams), 256 px per tile -> 512 px cells.
  const cells = materials.filter((m) => m.mean).map((m) => m.mean.png);
  const out = path.join(tmp, 'contact_sheet.png');
  const cols = Math.min(cells.length, 5), rows = Math.ceil(cells.length / cols), S = 512;
  const args = ['-y', '-loglevel', 'error'];
  for (const c of cells) args.push('-i', c);
  let fc = cells.map((_, i) => `[${i}:v]scale=256:256:flags=area,format=rgb24,split=4[a${i}][b${i}][c${i}][d${i}];` +
    `[a${i}][b${i}]hstack[t${i}];[c${i}][d${i}]hstack[u${i}];[t${i}][u${i}]vstack[v${i}]`).join(';');
  for (let i = cells.length; i < cols * rows; i++) fc += `;color=black:s=${S}x${S},format=rgb24[v${i}]`;
  const layout = Array.from({ length: cols * rows }, (_, i) => `${(i % cols) * S}_${Math.floor(i / cols) * S}`).join('|');
  fc += ';' + Array.from({ length: cols * rows }, (_, i) => `[v${i}]`).join('') + `xstack=inputs=${cols * rows}:layout=${layout}[o]`;
  args.push('-filter_complex', fc, '-map', '[o]', '-frames:v', '1', out);
  execFileSync(FFMPEG, args);
  return out;
}

function writeTexturesTxt(materials) {
  const L = [];
  L.push('# APEXSIM PBR textures - generated by tools/textures/build_textures.mjs (do not hand-edit; rerun the script)');
  L.push('# All sources are CC0 1.0 (public domain). Real-world size = metres covered by one texture repeat (U and V).');
  L.push('# Formats: *_albedo.dds BC7_UNORM_SRGB | *_normal.dds BC5_UNORM (R=X, G=Y, OpenGL +Y up, reconstruct Z) |');
  L.push('#          *_rma.dds BC7_UNORM linear (R=roughness, G=AO, B=height; 0.5 = no displacement). Full mip chains, DX10 headers.');
  L.push('# mean_albedo = mean over the top mip (sRGB 0-255); "lin" = linear-space mean re-encoded to sRGB; Y = linear luminance.');
  L.push('');
  L.push('# name | source id | url | licence | size_m | albedo res | normal res | rma res | mean_albedo_srgb | mean_albedo_lin_srgb | Y_linear | notes');
  for (const m of materials) {
    const mn = m.mean || { srgb: [0, 0, 0], linSRGB: [0, 0, 0], lum: 0 };
    const res = (k) => m.info?.[k] ? `${m.info[k].w}x${m.info[k].h}` : `${m[k][0]}x${m[k][1]}`;
    let notes = m.notes;
    if (m.adjust) notes += `; albedo calibrated in build: linear gain x${m.gain ? m.gain.toFixed(2) : '?'} to mean sRGB ${m.adjust.targetMeanSRGB}, saturation x${m.adjust.saturation}`;
    if (m.rmaSources) notes += `; rma ${m.rmaSources}`;
    if (m.atlas && m.mean) notes += `; opaque coverage ${(m.mean.coverage * 100).toFixed(1)}% (mean over opaque texels only)`;
    notes += `; source ${m.src === 'ph' ? 'Poly Haven' : 'ambientCG'} ${m.res}${m.sourceRes ? ' ' + m.sourceRes : ''}`;
    L.push([m.name, m.id, m.sourceUrl || '', 'CC0', m.sizeM.toFixed(2), res('albedo'), res('normal'), res('rma'),
      mn.srgb.join(','), mn.linSRGB.join(','), mn.lum.toFixed(4), notes].join(' | '));
  }
  fs.writeFileSync(path.join(OUT, 'textures.txt'), L.join('\n') + '\n', 'utf8');
}

// ---------------------------------------------------------------------------------------------
async function main() {
  const argv = process.argv.slice(2);
  const verifyOnly = argv.includes('--verify');
  const names = argv.filter((a) => !a.startsWith('--'));
  mkdirp(OUT); mkdirp(CACHE);
  await ensureTexconv();
  const selected = names.length ? MATERIALS.filter((m) => names.includes(m.name)) : MATERIALS;
  if (!verifyOnly) {
    for (const m of selected) await buildMaterial(m);
  }
  // Source URLs for the report even when only verifying.
  for (const m of MATERIALS) m.sourceUrl ??= m.src === 'ph' ? `https://polyhaven.com/a/${m.id}` : `https://ambientcg.com/view?id=${m.id}`;
  log('verify:');
  const { ok, tmp } = verifyAndReport(MATERIALS);
  if (!verifyOnly && !names.length) writeTexturesTxt(MATERIALS);
  const sheet = contactSheet(MATERIALS, tmp);
  log(`contact sheet: ${sheet}`);
  if (!ok) { console.error('verification FAILED'); process.exit(1); }
}

main().catch((e) => { console.error(e); process.exit(1); });
