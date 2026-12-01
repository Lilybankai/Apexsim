// Granular engine extractor: onboard race recording -> pitch-synchronous engine grains (grains.bin).
//
// node --max-old-space-size=8192 tools/audioextract/grains.mjs [--in full.wav] [--out data/sounds/engine]
//      [--range 35-875] [--exclude 35-47,812-823] [--k 40] [--max 6000] [--per 40] [--denoise 1] [--nocache]
//      [--dash t:gear:kmh,...] [--probe t,...] [--analyse-only]   (~2.5 min for 14 min of audio)
//
// Why grains: race footage never holds revs, so pitch-flattened loops wandered 5-20% and short loops
// repeated audibly ("whooping"). Instead we cut thousands of short (3 engine cycles) grains, each tagged
// with its exact rpm and load, and the runtime overlap-adds them pitch-synchronously.
//
// Method:
//  1. Coarse rpm: 12 kHz STFT, harmonic comb over 55-215 Hz (the tracked order, rpm = K x pitch; K = 40
//     tracks the 1.5 order of the I6), Viterbi path with a jump penalty (no octave/order flips).
//  2. Fine rpm + phase: three passes of phase-locked demodulation of orders 1.5/3/4.5/6 (Hann window of
//     exactly 6 tracked periods = 2 engine cycles, which nulls every 0.5-order neighbour), frequency
//     correction from the phase advance, robust smoothing (median + Gaussian). Gives the absolute phase of
//     the 1.5 order (pitch marks) and of the 0.5 order (which of the 3 marks starts an engine cycle).
//  3. Features per 10 ms: level, spectral shape (24 bands), tilt, rpm slope, harmonicity.
//  4. Load: on (loud, revs rising), off (quiet, revs falling); ambiguous frames dropped.
//  5. Rejects: gear shifts (rpm jumps), weak tracking, transients (pops, kerbs), spectral outliers vs the
//     median shape at that rpm/state (radio/speech, wind gusts, anything odd).
//  6. Grains: 9 tracked periods (3 engine cycles) from a cycle start, resampled along the measured phase
//     so every period has the same length (grain rpm exact). Cycle start and sub-period timing are refined
//     by matching each grain's mean cycle to a per-rpm-bin waveform template (chained across bins; overrun
//     aligned to load), so overlapping grains from different moments add without phasing. Each grain is
//     normalised to its state's level. Diverse picks per 50-rpm bin (spread over source time).
//  7. Pops: 200 Hz-6 kHz bursts on overrun / around shifts (lift crackle, downshift-blip bangs) as one-shots.
// Output (all local, never committed; data/sounds is gitignored): grains.bin, grains.ini, pops/pop_NN.wav,
// engine.ini, grains_report.txt, grains_track.csv + grains_frames.csv (diagnostics), _work/ (track cache).
import fs from 'fs';
import path from 'path';

const args = process.argv.slice(2);
const opt = (k, d) => { const i = args.indexOf(k); return i >= 0 ? args[i + 1] : d; };
const IN = opt('--in', 'C:/Users/Scot/Documents/apexsim_audio_src/portimao/full.wav');
const OUT = opt('--out', 'data/sounds/engine');
const [T0, T1] = opt('--range', '35-875').split('-').map(Number);
const K = +opt('--k', 40);                 // rpm per Hz of the tracked order (1.5 order: rpm/40 Hz)
const MPER = 9, HOPPER = 3;                // grain = 9 tracked periods = 3 engine cycles; runtime hop = 1 cycle
const MAXG = +opt('--max', 6000), PER_BIN = +opt('--per', 40);
const DENOISE = +opt('--denoise', 1);
const WORK = path.join(OUT, '_work');
fs.mkdirSync(path.join(OUT, 'pops'), { recursive: true }); fs.mkdirSync(WORK, { recursive: true });
const log = [], say = (s) => { log.push(s); console.log(s); };
const tic = Date.now(), el = () => ((Date.now() - tic) / 1000).toFixed(1) + 's';

// ---------------- io ----------------
function readWavMono(p, t0, t1) {
  const b = fs.readFileSync(p);
  let off = 12, fmt = null, dOff = 0, dLen = 0;
  while (off + 8 <= b.length) {
    const id = b.toString('ascii', off, off + 4), sz = b.readUInt32LE(off + 4);
    if (id === 'fmt ') fmt = { ch: b.readUInt16LE(off + 10), sr: b.readUInt32LE(off + 12), bits: b.readUInt16LE(off + 22) };
    if (id === 'data') { dOff = off + 8; dLen = Math.min(sz, b.length - dOff); break; }
    off += 8 + sz + (sz & 1);
  }
  if (!fmt || !dOff || fmt.bits !== 16) throw new Error('need 16-bit PCM wav');
  const ch = fmt.ch, total = Math.floor(dLen / 2 / ch);
  const s0 = Math.max(0, Math.floor(t0 * fmt.sr)), s1 = Math.min(total, Math.floor(t1 * fmt.sr));
  const x = new Float32Array(s1 - s0);
  for (let i = 0; i < x.length; i++) { let s = 0; const o = dOff + (s0 + i) * ch * 2; for (let c = 0; c < ch; c++) s += b.readInt16LE(o + 2 * c); x[i] = s / ch / 32768; }
  return { sr: fmt.sr, x, tOff: s0 / fmt.sr, dur: total / fmt.sr };
}
function writeWav(p, x, sr) {
  const b = Buffer.alloc(44 + x.length * 2);
  b.write('RIFF', 0); b.writeUInt32LE(36 + x.length * 2, 4); b.write('WAVEfmt ', 8);
  b.writeUInt32LE(16, 16); b.writeUInt16LE(1, 20); b.writeUInt16LE(1, 22); b.writeUInt32LE(sr, 24);
  b.writeUInt32LE(sr * 2, 28); b.writeUInt16LE(2, 32); b.writeUInt16LE(16, 34); b.write('data', 36); b.writeUInt32LE(x.length * 2, 40);
  for (let i = 0; i < x.length; i++) b.writeInt16LE(Math.max(-32767, Math.min(32767, Math.round(x[i] * 32767))), 44 + i * 2);
  fs.writeFileSync(p, b);
}

// ---------------- FFT (radix 2, tables cached per size) ----------------
const fftTabs = new Map();
function fft(re, im) {
  const n = re.length;
  let T = fftTabs.get(n);
  if (!T) {
    const rev = new Uint32Array(n), cs = new Float64Array(n / 2), sn = new Float64Array(n / 2), bits = Math.log2(n);
    for (let i = 0; i < n; i++) { let r = 0; for (let b = 0; b < bits; b++) r |= ((i >> b) & 1) << (bits - 1 - b); rev[i] = r; }
    for (let i = 0; i < n / 2; i++) { cs[i] = Math.cos(-2 * Math.PI * i / n); sn[i] = Math.sin(-2 * Math.PI * i / n); }
    T = { rev, cs, sn }; fftTabs.set(n, T);
  }
  const { rev, cs, sn } = T;
  for (let i = 0; i < n; i++) { const j = rev[i]; if (i < j) { let t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; } }
  for (let len = 2; len <= n; len <<= 1) {
    const half = len >> 1, step = n / len;
    for (let i = 0; i < n; i += len) for (let k = 0; k < half; k++) {
      const wr = cs[k * step], wi = sn[k * step], a = i + k, b = a + half;
      const vr = re[b] * wr - im[b] * wi, vi = re[b] * wi + im[b] * wr;
      re[b] = re[a] - vr; im[b] = im[a] - vi; re[a] += vr; im[a] += vi;
    }
  }
}
const median = (a) => { const s = Float64Array.from(a).sort(); return s.length ? s[s.length >> 1] : 0; };
const pct = (a, q) => { const s = Float64Array.from(a).sort(); return s.length ? s[Math.min(s.length - 1, Math.floor(q * s.length))] : 0; };
const wrapPi = (a) => a - 2 * Math.PI * Math.round(a / (2 * Math.PI));
const fmtT = (t) => { const m = Math.floor(t / 60); return `${m}:${(t - m * 60).toFixed(1).padStart(4, '0')}`; };

// ---------------- load ----------------
const { sr, x, tOff } = readWavMono(IN, T0, T1);
const NS = x.length;
say(`input ${IN}: ${sr} Hz, onboard range ${T0}-${T1} s (${(NS / sr).toFixed(0)} s), K = ${K} rpm/Hz  [${el()}]`);

// ======================= 1. coarse track (12 kHz, comb + Viterbi) =======================
const HOPF = Math.round(0.010 * sr);                 // 10 ms analysis frames (centre = k * HOPF)
const NF = Math.floor(NS / HOPF);
const tF = (k) => tOff + k * HOPF / sr;               // absolute time of frame k
const cachePath = path.join(WORK, `track_${T0}_${T1}_${K}.bin`);
let fC;                                              // coarse pitch per frame (Hz)
let combConf;                                        // normalised comb peakiness per frame
if (fs.existsSync(cachePath) && !args.includes('--nocache')) {
  const b = fs.readFileSync(cachePath); const a = new Float32Array(b.buffer, b.byteOffset, b.length / 4);
  fC = a.slice(0, NF); combConf = a.slice(NF, 2 * NF);
  say(`coarse track: cached (${cachePath})`);
} else {
  const D = 4, srd = sr / D, taps = 63, h = new Float32Array(taps), fc = 5000 / sr;
  for (let i = 0; i < taps; i++) { const m = i - 31; h[i] = (m === 0 ? 2 * fc : Math.sin(2 * Math.PI * fc * m) / (Math.PI * m)) * (0.42 - 0.5 * Math.cos(2 * Math.PI * i / (taps - 1)) + 0.08 * Math.cos(4 * Math.PI * i / (taps - 1))); }
  const nd = Math.floor(NS / D), xd = new Float32Array(nd);
  for (let j = 0; j < nd; j++) { let s = 0; const c = j * D - 31; if (c < 0 || c + taps > NS) continue; for (let i = 0; i < taps; i++) s += h[i] * x[c + i]; xd[j] = s; }
  const N = 2048, binHz = srd / N, win = new Float64Array(N).map((_, i) => 0.5 - 0.5 * Math.cos(2 * Math.PI * i / N));
  // States are rpm (stored as tracked-order Hz = rpm/K). The comb covers every half order (an engine
  // cycle is 2 revs, so a 4-stroke only makes multiples of rpm/120 Hz) up to order 12, with the 1.5-order
  // multiples weighted up. Values below the local spectral mean count NEGATIVE: a wrong hypothesis
  // (2/3, 1/2, 3/2 x rpm) puts comb teeth into the gaps and loses. A plain 1.5-order comb locked onto
  // order 1.0 (rpm x 2/3) in places.
  const RMIN = 1800, RMAX = 8800, RAT = 1.004, S = Math.ceil(Math.log(RMAX / RMIN) / Math.log(RAT));
  const fS = new Float64Array(S).map((_, s) => RMIN * Math.pow(RAT, s) / K);
  const NK = 24, KW = Array.from({ length: NK + 1 }, (_, k) => k === 0 ? 0 : k <= 2 ? 0.3 : k % 3 === 0 ? 1 : 0.5);
  const KWS = KW.reduce((a, b) => a + b, 0);
  const re = new Float64Array(N), im = new Float64Array(N), lm = new Float64Array(N / 2), pk = new Float64Array(N / 2), cum = new Float64Array(N / 2 + 1);
  const back = new Int16Array(NF * S); let prev = new Float64Array(S), cur = new Float64Array(S), sc = new Float64Array(S);
  combConf = new Float32Array(NF);
  const JMAX = 12, LAM = 0.003;
  for (let k = 0; k < NF; k++) {
    const c = Math.round(k * HOPF / D) - N / 2;
    for (let i = 0; i < N; i++) { const j = c + i; re[i] = (j >= 0 && j < nd ? xd[j] : 0) * win[i]; im[i] = 0; }
    fft(re, im);
    for (let i = 0; i < N / 2; i++) lm[i] = Math.log(Math.hypot(re[i], im[i]) + 1e-7);
    cum[0] = 0; for (let i = 0; i < N / 2; i++) cum[i + 1] = cum[i] + lm[i];
    for (let i = 0; i < N / 2; i++) { const a = Math.max(0, i - 10), b = Math.min(N / 2, i + 11); pk[i] = Math.max(-1, Math.min(3, lm[i] - (cum[b] - cum[a]) / (b - a))); }
    let mx = -1e9, mn = 1e9;
    for (let s = 0; s < S; s++) {
      let v = 0; const fh = fS[s] / 3;   // half-order spacing (Hz)
      for (let kk = 1; kk <= NK; kk++) {
        const q = kk * fh / binHz, q0 = q | 0, u = q - q0;
        // peak within +-half a bin (the line may fall between bins)
        v += KW[kk] * Math.max(pk[q0] * (1 - u) + pk[q0 + 1] * u, u < 0.5 ? pk[q0] : pk[q0 + 1]);
      }
      sc[s] = v / KWS; if (sc[s] > mx) mx = sc[s]; if (sc[s] < mn) mn = sc[s];
    }
    combConf[k] = mx;
    for (let s = 0; s < S; s++) {
      const obs = (sc[s] - mn) / (mx - mn + 1e-9);
      if (k === 0) { cur[s] = obs; continue; }
      let best = -1e9, bj = s;
      for (let d = -JMAX; d <= JMAX; d++) { const j = s + d; if (j < 0 || j >= S) continue; const v = prev[j] - LAM * d * d; if (v > best) { best = v; bj = j; } }
      cur[s] = best + obs; back[k * S + s] = bj;
    }
    [prev, cur] = [cur, prev];
  }
  let s = 0; for (let j = 1; j < S; j++) if (prev[j] > prev[s]) s = j;
  fC = new Float32Array(NF);
  for (let k = NF - 1; k >= 0; k--) { fC[k] = fS[s]; if (k > 0) s = back[k * S + s]; }
  const outB = new Float32Array(2 * NF); outB.set(fC, 0); outB.set(combConf, NF);
  fs.writeFileSync(cachePath, Buffer.from(outB.buffer));
  say(`coarse track: ${NF} frames, comb ${S} states  [${el()}]`);
}

// ======================= 2. fine track: phase-locked demodulation =======================
// Points every 5 ms. f is Hz of the tracked (1.5) order.
const HOPP = Math.round(0.005 * sr), NP = Math.floor(NS / HOPP);
const tP = (p) => p * HOPP / sr;                     // relative to x[0]
function smoothTrack(f, medHalf, sigma) {           // robust: running median then Gaussian (in points)
  const n = f.length, m = new Float64Array(n), out = new Float64Array(n), tmp = [];
  for (let i = 0; i < n; i++) { tmp.length = 0; for (let k = -medHalf; k <= medHalf; k++) tmp.push(f[Math.min(n - 1, Math.max(0, i + k))]); tmp.sort((a, b) => a - b); m[i] = tmp[medHalf]; }
  const R = Math.ceil(3 * sigma), g = new Float64Array(2 * R + 1).map((_, i) => Math.exp(-0.5 * ((i - R) / sigma) ** 2));
  for (let i = 0; i < n; i++) { let s = 0, w = 0; for (let k = -R; k <= R; k++) { const j = i + k; if (j < 0 || j >= n) continue; s += g[k + R] * m[j]; w += g[k + R]; } out[i] = s / w; }
  return out;
}
// initial reference from the coarse track (10 ms frames -> 5 ms points)
let fRef = new Float64Array(NP);
{ const fs5 = smoothTrack(fC, 3, 2); for (let p = 0; p < NP; p++) { const u = p / 2, a = Math.min(NF - 1, Math.floor(u)), b = Math.min(NF - 1, a + 1), w = u - a; fRef[p] = fs5[a] * (1 - w) + fs5[b] * w; } }
const HS = [1, 2, 3, 4];                             // harmonics of the tracked order demodulated
function demodPass(fr, withSub) {
  // reference phase (radians of the tracked order) at each point: trapezoid integral of fr
  const ph = new Float64Array(NP);
  for (let p = 1; p < NP; p++) ph[p] = ph[p - 1] + Math.PI * (fr[p - 1] + fr[p]) * HOPP / sr;
  const zr = HS.map(() => new Float64Array(NP)), zi = HS.map(() => new Float64Array(NP));
  const sr3 = new Float64Array(NP), si3 = new Float64Array(NP), ptot = new Float64Array(NP), harm = new Float64Array(NP);
  for (let p = 0; p < NP; p++) {
    const f = fr[p], slope = (fr[Math.min(NP - 1, p + 1)] - fr[Math.max(0, p - 1)]) / ((Math.min(NP - 1, p + 1) - Math.max(0, p - 1)) * HOPP / sr || 1);
    const W = Math.round(6 * sr / f), c = p * HOPP, a = c - (W >> 1);
    if (a < 0 || a + W >= NS) continue;
    // rotator e^{-j phi(n)}, phi = ph[p] + 2pi (f tau + slope tau^2 / 2), advanced by recurrence
    const tau0 = (a - c) / sr, phi0 = ph[p] + 2 * Math.PI * (f * tau0 + 0.5 * slope * tau0 * tau0);
    let cr = Math.cos(phi0), ci = -Math.sin(phi0);
    let c3r = Math.cos(phi0 / 3), c3i = -Math.sin(phi0 / 3);
    const w0 = 2 * Math.PI * (f + slope * tau0) / sr;
    let w = w0, accR = [0, 0, 0, 0], accI = [0, 0, 0, 0], a3r = 0, a3i = 0, e = 0, sw = 0, sw2 = 0;
    let rr = Math.cos(w), ri = -Math.sin(w), r3r = Math.cos(w / 3), r3i = -Math.sin(w / 3);
    for (let i = 0; i < W; i++) {
      const hw = 0.5 - 0.5 * Math.cos(2 * Math.PI * (i + 0.5) / W), v = x[a + i] * hw;
      e += v * v; sw += hw; sw2 += hw * hw;
      // z^h by multiplication
      let pr = cr, pi = ci;
      accR[0] += v * pr; accI[0] += v * pi;
      let qr = pr * cr - pi * ci, qi = pr * ci + pi * cr; accR[1] += v * qr; accI[1] += v * qi;
      let tr = qr * cr - qi * ci, ti = qr * ci + qi * cr; accR[2] += v * tr; accI[2] += v * ti;
      let ur = tr * cr - ti * ci, ui = tr * ci + ti * cr; accR[3] += v * ur; accI[3] += v * ui;
      if (withSub) { a3r += v * c3r; a3i += v * c3i; }
      // advance rotators; the step itself rotates (chirp)
      let nr = cr * rr - ci * ri; ci = cr * ri + ci * rr; cr = nr;
      if (withSub) { nr = c3r * r3r - c3i * r3i; c3i = c3r * r3i + c3i * r3r; c3r = nr; }
      if ((i & 63) === 63) {   // re-anchor (keeps the recurrence exact over long windows)
        const tau = (a + i + 1 - c) / sr, phi = ph[p] + 2 * Math.PI * (f * tau + 0.5 * slope * tau * tau);
        cr = Math.cos(phi); ci = -Math.sin(phi); c3r = Math.cos(phi / 3); c3i = -Math.sin(phi / 3);
        w = 2 * Math.PI * (f + slope * tau) / sr; rr = Math.cos(w); ri = -Math.sin(w); r3r = Math.cos(w / 3); r3i = -Math.sin(w / 3);
      }   // between anchors the step is held: the chirp error over 64 samples is < 1e-3 rad
    }
    for (let h = 0; h < 4; h++) { zr[h][p] = accR[h]; zi[h][p] = accI[h]; }
    sr3[p] = a3r; si3[p] = a3i;
    const pt = e / sw2; ptot[p] = pt;                 // mean power (window-compensated)
    let hp = 0; for (let h = 0; h < 4; h++) hp += 2 * (accR[h] ** 2 + accI[h] ** 2) / (sw * sw);
    harm[p] = hp / (pt + 1e-12);
  }
  return { ph, zr, zi, sr3, si3, ptot, harm };
}
function correct(fr, d) {
  const df = new Float64Array(NP), wsum = new Float64Array(NP);
  for (let p = 0; p + 1 < NP; p++) {
    let s = 0, ws = 0;
    for (let h = 0; h < 4; h++) {
      const a = Math.atan2(d.zi[h][p], d.zr[h][p]), b = Math.atan2(d.zi[h][p + 1], d.zr[h][p + 1]);
      const m = Math.hypot(d.zr[h][p], d.zi[h][p]) * Math.hypot(d.zr[h][p + 1], d.zi[h][p + 1]);
      if (!(m > 0)) continue;
      const dth = wrapPi(b - a), dfh = dth / (2 * Math.PI * (h + 1) * HOPP / sr); // arg z = phi_true - phi_ref
      const w = m * (h + 1) ** 2; s += w * dfh; ws += w;
    }
    df[p] = ws > 0 ? s / ws : 0; wsum[p] = ws;
  }
  const raw = new Float64Array(NP);
  for (let p = 0; p < NP; p++) raw[p] = fr[p] + 0.5 * (df[Math.max(0, p - 1)] + df[p]);
  return raw;
}
// sign check of the correction convention happens implicitly: a wrong sign diverges (checked below)
let d;
for (let pass = 0; pass < 3; pass++) {
  d = demodPass(fRef, pass === 2);
  if (pass === 2) break;
  const raw = correct(fRef, d);
  const sm = smoothTrack(raw, 4, 3);
  let chg = 0; for (let p = 0; p < NP; p++) chg += Math.abs(sm[p] / fRef[p] - 1);
  say(`fine pass ${pass + 1}: mean |correction| ${(100 * chg / NP).toFixed(2)}%  [${el()}]`);
  fRef = Float64Array.from(sm);
}
// residual correction of the last pass (diagnostic) + final phase
{
  const raw = correct(fRef, d); let chg = 0; for (let p = 0; p < NP; p++) chg += Math.abs(raw[p] / fRef[p] - 1);
  say(`fine pass 3: residual mean |raw correction| ${(100 * chg / NP).toFixed(2)}% (unsmoothed)`);
}
const fP = fRef;                                       // final tracked frequency per point (Hz)
const rpmP = Float64Array.from(fP, (f) => f * K);
// absolute phase of the tracked order: reference + measured offset (unwrapped, lightly smoothed)
const thetaOff = new Float64Array(NP); { let prev = 0; for (let p = 0; p < NP; p++) { let a = Math.atan2(d.zi[0][p], d.zr[0][p]); a = prev + wrapPi(a - prev); thetaOff[p] = a; prev = a; } }
const thSm = smoothTrack(thetaOff, 2, 2);
const Theta = Float64Array.from(d.ph, (v, p) => v + thSm[p]);
// Cycle phase. Psi = phase of the 0.5 order (once per engine cycle). E = Psi - Theta/3 varies slowly
// (Theta is unwrapped over the whole file, so Theta/3 is well defined). At pitch mark m (Theta = 2 pi m),
// Psi = E + 2 pi m / 3: the mark where that is ~0 mod 2 pi starts an engine cycle. Grains that all start
// on a cycle start line up their 0.5-order content as well, not just the 1.5-order multiples.
const Ec = new Float64Array(NP), sub = new Float64Array(NP);
for (let p = 0; p < NP; p++) {
  Ec[p] = wrapPi(Math.atan2(d.si3[p], d.sr3[p]) - thSm[p] / 3);
  sub[p] = Math.hypot(d.sr3[p], d.si3[p]) / (Math.hypot(d.zr[0][p], d.zi[0][p]) + 1e-12);
}
const EcS = new Float64Array(NP); { const R = 10; for (let p = 0; p < NP; p++) { let c = 0, s = 0; for (let k = -R; k <= R; k++) { const j = p + k; if (j < 0 || j >= NP) continue; const w = sub[j]; c += w * Math.cos(Ec[j]); s += w * Math.sin(Ec[j]); } EcS[p] = Math.atan2(s, c); } }
say(`0.5-order strength vs 1.5-order: median ${median(sub).toFixed(2)}  [${el()}]`);

// ======================= 3. features per 10 ms frame =======================
// frame k <-> points 2k. Bands from a 2048-pt STFT (43 ms) at full rate.
const NB = 24, bandEdges = Array.from({ length: NB + 1 }, (_, i) => 30 * Math.pow(16000 / 30, i / NB));
const bands = new Float32Array(NF * NB), lvl = new Float32Array(NF), tilt = new Float32Array(NF), hfE = new Float32Array(NF);
{
  const N = 2048, win = new Float64Array(N).map((_, i) => 0.5 - 0.5 * Math.cos(2 * Math.PI * i / N)), re = new Float64Array(N), im = new Float64Array(N);
  const bk = bandEdges.map((f) => Math.round(f * N / sr));
  let noiseSpec = DENOISE ? new Float64Array(N / 2) : null;
  for (let k = 0; k < NF; k++) {
    const c = k * HOPF - N / 2;
    for (let i = 0; i < N; i++) { const j = c + i; re[i] = (j >= 0 && j < NS ? x[j] : 0) * win[i]; im[i] = 0; }
    fft(re, im);
    let tot = 1e-12, lo = 1e-12, hi = 1e-12;
    for (let b = 0; b < NB; b++) {
      let s = 1e-12; for (let i = bk[b]; i < Math.max(bk[b] + 1, bk[b + 1]); i++) s += re[i] * re[i] + im[i] * im[i];
      bands[k * NB + b] = 10 * Math.log10(s); tot += s;
      if (bandEdges[b + 1] <= 500) lo += s; if (bandEdges[b] >= 1000) hi += s;
    }
    lvl[k] = 10 * Math.log10(tot); tilt[k] = 10 * Math.log10(hi / lo);
    let h = 1e-12; for (let i = Math.round(3000 * N / sr); i < Math.round(12000 * N / sr); i++) h += re[i] * re[i] + im[i] * im[i];
    hfE[k] = 10 * Math.log10(h);
  }
}
const rpmF = new Float64Array(NF), slopeF = new Float64Array(NF), harmF = new Float64Array(NF);
for (let k = 0; k < NF; k++) {
  const p = Math.min(NP - 1, 2 * k); rpmF[k] = rpmP[p]; harmF[k] = d.harm[p];
  const a = Math.max(0, p - 10), b = Math.min(NP - 1, p + 10);   // +-50 ms
  slopeF[k] = (rpmP[b] - rpmP[a]) / ((b - a) * HOPP / sr) / rpmP[p]; // 1/s
}
say(`features done  [${el()}]`);

// ======================= 4/5. state + rejection =======================
// level relative to the median level at that rpm (250 rpm bins)
const lvlRes = new Float64Array(NF);
{
  const byBin = new Map(); for (let k = 0; k < NF; k++) { const b = Math.round(rpmF[k] / 250); if (!byBin.has(b)) byBin.set(b, []); byBin.get(b).push(lvl[k]); }
  const med = new Map(); for (const [b, v] of byBin) med.set(b, median(v));
  for (let k = 0; k < NF; k++) lvlRes[k] = lvl[k] - med.get(Math.round(rpmF[k] / 250));
}
// shift / jump detection: fast rpm change over 30 ms
const shiftMask = new Uint8Array(NF);
let nShiftUp = 0, nShiftDn = 0;
{
  const ev = [];
  for (let k = 3; k + 3 < NF; k++) {
    const r = rpmF[k + 3] / rpmF[k - 3] - 1;   // 60 ms
    if (Math.abs(r) > 0.06) ev.push([k, r]);
  }
  let last = -1000;
  // the flagged frames already span the jump +-30 ms; pad 50 ms before (cut/blip starts) and 120 ms after
  // (driveline shunt). Wider padding lost the top of every pull and most of the braking-zone overrun.
  for (const [k, r] of ev) { if (k - last > 30) { if (r < 0) nShiftUp++; else nShiftDn++; } last = k; for (let j = Math.max(0, k - 5); j < Math.min(NF, k + 12); j++) shiftMask[j] = 1; }
}
// transients: 2.5 ms block energy of the HF (first difference) and LF (<100 Hz) signal vs the local median
// HF: second difference (12 dB/oct tilt) in 2.5 ms blocks -> pops/cracks are sharp broadband clicks.
// LF: < 100 Hz (2-pole) in 10 ms blocks (shorter blocks just see the 20-60 Hz half-order ripple) vs the
// median of the previous 300 ms -> kerb strikes / suspension thumps.
const BLK = Math.round(0.0025 * sr), NBK = Math.floor(NS / BLK), eHF = new Float32Array(NBK), eLF = new Float32Array(NBK);
{
  let lp = 0, lp2 = 0; const a = 1 - Math.exp(-2 * Math.PI * 100 / sr);
  for (let b = 0; b < NBK; b++) {
    let h = 0, l = 0;
    for (let i = b * BLK; i < (b + 1) * BLK; i++) { const d2 = i > 1 ? x[i] - 2 * x[i - 1] + x[i - 2] : 0; h += d2 * d2; lp += (x[i] - lp) * a; lp2 += (lp - lp2) * a; l += lp2 * lp2; }
    eHF[b] = h; eLF[b] = l;
  }
}
const popCand = [], transMask = new Uint8Array(NF), kerbMask = new Uint8Array(NF);
const POP_R = +opt('--popr', 5), KERB_R = +opt('--kerbr', 6);
{
  const W = 40, hist = [], rHs = [], rLs = [];
  let lastPop = -1e9;
  for (let b = 120; b < NBK - 4; b++) {
    hist.length = 0; for (let j = b - W; j < b - 2; j++) hist.push(eHF[j]); hist.sort((p, q) => p - q);
    const rH = eHF[b] / (hist[hist.length >> 1] + 1e-12);
    const k = Math.round(b * BLK / HOPF);
    if (b % 4 === 0) {   // LF on 10 ms blocks
      const cur = eLF[b] + eLF[b + 1] + eLF[b + 2] + eLF[b + 3];
      hist.length = 0; for (let j = b - 120; j < b; j += 4) hist.push(eLF[j] + eLF[j + 1] + eLF[j + 2] + eLF[j + 3]); hist.sort((p, q) => p - q);
      const rL = cur / (hist[hist.length >> 1] + 1e-12); rLs.push(rL);
      if (rL > KERB_R) for (let j = Math.max(0, k - 5); j < Math.min(NF, k + 20); j++) kerbMask[j] = 1;
    }
    rHs.push(rH);
    if (rH > POP_R) for (let j = Math.max(0, k - 3); j < Math.min(NF, k + 12); j++) transMask[j] = 1;
  }
  say(`transients: HF click ratio p99 ${pct(rHs, 0.99).toFixed(1)} p99.9 ${pct(rHs, 0.999).toFixed(1)} max ${pct(rHs, 1).toFixed(0)} (> ${POP_R} masked); LF ratio p99 ${pct(rLs, 0.99).toFixed(1)} p99.9 ${pct(rLs, 0.999).toFixed(1)} (kerb > ${KERB_R})`);
}
// Pops / crackle. In this cabin recording the overrun bangs are not sharp HF clicks (wind masks the
// top end): they are 5-30 ms bursts that jump the 200 Hz-6 kHz energy well above the engine bed. Score =
// 5 ms band energy vs the median of the previous 150 ms. Strong ones mask grains; candidates on overrun
// or around shifts become one-shots.
const eBand = (() => {
  const B5 = Math.round(0.005 * sr), n = Math.floor(NS / B5), e = new Float32Array(n);
  const ah = Math.exp(-2 * Math.PI * 200 / sr), al = 1 - Math.exp(-2 * Math.PI * 6000 / sr);
  let hp = 0, xp = 0, lp = 0;
  for (let b = 0; b < n; b++) { let s = 0; for (let i = b * B5; i < (b + 1) * B5; i++) { hp = ah * (hp + x[i] - xp); xp = x[i]; lp += (hp - lp) * al; s += lp * lp; } e[b] = s; }
  return { e, B5 };
})();
const POPB_R = +opt('--popb', 4);   // ~6 dB burst over the bed
const popScore = new Float32Array(eBand.e.length);
{
  const { e, B5 } = eBand, hist = [], rs = [];
  for (let b = 30; b < e.length; b++) {
    hist.length = 0; for (let j = b - 30; j < b - 1; j++) hist.push(e[j]); hist.sort((p, q) => p - q);
    const r = e[b] / (hist[hist.length >> 1] + 1e-12); popScore[b] = r; rs.push(r);
    if (r > POPB_R && r >= popScore[b - 1]) {
      const k = Math.round(b * B5 / HOPF);
      if (popCand.length && b - popCand.at(-1).b5 < 6) { if (r > popCand.at(-1).r) Object.assign(popCand.at(-1), { b5: b, b: Math.round(b * B5 / BLK), k, r, t: b * B5 / sr }); }
      else popCand.push({ b5: b, b: Math.round(b * B5 / BLK), k, r, t: b * B5 / sr });
      if (r > 2 * POPB_R) for (let j = Math.max(0, k - 2); j < Math.min(NF, k + 10); j++) transMask[j] = 1;
    }
  }
  say(`pop bursts (200 Hz-6 kHz, 5 ms vs 150 ms bed): ratio p99 ${pct(rs, 0.99).toFixed(1)} p99.9 ${pct(rs, 0.999).toFixed(1)}; ${popCand.length} bursts > ${POPB_R}, strong (> ${2 * POPB_R}) ones masked from grains`);
}
// load classification: on = louder than typical for that rpm, revs not falling; off = quieter, revs falling
const loadF = new Float64Array(NF), state = new Int8Array(NF);   // state 1 on, 0 off, -1 ambiguous
for (let k = 0; k < NF; k++) {
  const sl = slopeF[k];
  // logistic score from level residual (dB), rpm slope (1/s) and tilt
  const z = 0.45 * lvlRes[k] + 6 * sl;
  loadF[k] = 1 / (1 + Math.exp(-z));
  // measured on this recording: falling-rpm frames mostly sit at -12..-1.5 dB vs the per-rpm median level,
  // rising ones at -1.5..+3 dB; the dense cloud at slope ~0 / 0 dB is flat-out in a tall gear (= on).
  // Above ~5600 rpm a lift barely drops the level (200+ km/h wind keeps it up), so a clearly falling rpm
  // (outside a shift, masked separately) means overrun whatever the level: braking in gear.
  state[k] = (sl > -0.03 && lvlRes[k] > -2) || (sl > 0.03 && lvlRes[k] > -4) ? 1 : (sl < -0.08 || (lvlRes[k] < -1 && sl < -0.05) || (lvlRes[k] < -4.5 && sl < 0.02)) ? 0 : -1;
}
{ // majority filter (110 ms): no state flicker inside a grain
  const s2 = new Int8Array(NF);
  for (let k = 0; k < NF; k++) {
    let c1 = 0, c0 = 0; for (let j = Math.max(0, k - 5); j <= Math.min(NF - 1, k + 5); j++) { if (state[j] === 1) c1++; else if (state[j] === 0) c0++; }
    s2[k] = c1 >= 8 ? 1 : c0 >= 8 ? 0 : -1;
  }
  state.set(s2);
}
// diagnostics dump
{
  const lines = ['t,rpm,slope,lvl,lvlRes,tilt,harm,comb,state,shift,trans,kerb'];
  for (let k = 0; k < NF; k += 5) lines.push([tF(k).toFixed(2), rpmF[k].toFixed(0), slopeF[k].toFixed(3), lvl[k].toFixed(1), lvlRes[k].toFixed(1), tilt[k].toFixed(1), harmF[k].toFixed(2), combConf[k].toFixed(2), state[k], shiftMask[k], transMask[k], kerbMask[k]].join(','));
  fs.writeFileSync(path.join(OUT, 'grains_track.csv'), lines.join('\n') + '\n');
}
{
  const h = {}; for (let k = 0; k < NF; k++) { const b = Math.round(rpmF[k] / 500) * 500; h[b] = (h[b] || 0) + 1; }
  say('rpm histogram (500 rpm bins, % of onboard frames): ' + Object.keys(h).map(Number).sort((a, b) => a - b).map((b) => `${b}:${(100 * h[b] / NF).toFixed(1)}`).join(' '));
  say(`harmonicity median ${median(harmF).toFixed(2)}, p10 ${pct(harmF, 0.1).toFixed(2)}; shifts: ${nShiftUp} down-jumps (upshifts), ${nShiftDn} up-jumps (blips)`);
  const c = [0, 0, 0]; for (let k = 0; k < NF; k++) c[state[k] + 1]++;
  say(`state frames: on ${(100 * c[2] / NF).toFixed(0)}%, off ${(100 * c[0] / NF).toFixed(0)}%, ambiguous ${(100 * c[1] / NF).toFixed(0)}%`);
  // Independent calibration check: gear / speed read off the dash in the video (t:gear:kmh). In one gear
  // rpm/speed is fixed, so every reading in a gear must agree, and the gear steps must look like a gearbox.
  const DASH = opt('--dash', '72:3:123,100:4:163,120:4:171,140:2:76,160:5:212,180:4:182,220:2:109,240:4:192,260:5:200,300:5:210,340:3:132,360:3:153,380:6:271,400:4:171,480:6:260,490:3:155,510:5:189,520:4:168,540:5:217,560:3:146,580:6:244,620:2:118,640:4:203,680:5:226,760:3:138,800:4:148,840:4:175');
  if (DASH) {
    const byG = {};
    for (const e of DASH.split(',')) {
      const [t, g, v] = e.split(':').map(Number), k = Math.round((t - tOff) * sr / HOPF);
      if (k < 10 || k >= NF - 10) continue;
      let r = 0; for (let j = k - 10; j <= k + 10; j++) r += rpmF[j]; r /= 21;
      const sh = shiftMask.slice(k - 10, k + 11).some((q) => q);
      (byG[g] ||= []).push({ t, v, r, q: r / v, sh });
    }
    const meds = {};
    for (const g of Object.keys(byG).sort()) {
      const rs = byG[g].filter((o) => !o.sh); meds[g] = median((rs.length ? rs : byG[g]).map((o) => o.q));
      say(`dash gear ${g}: rpm per km/h ${byG[g].map((o) => `${o.t}s ${o.q.toFixed(2)}${o.sh ? '(shift)' : ''}`).join(', ')}  -> median ${meds[g].toFixed(2)}, max dev ${(100 * Math.max(...byG[g].filter((o) => !o.sh).map((o) => Math.abs(o.q / meds[g] - 1)))).toFixed(1)}%`);
    }
    const gs = Object.keys(meds).map(Number).sort((a, b) => a - b);
    say(`dash gear steps: ${gs.slice(1).map((g, i) => `${gs[i]}->${g} ${(meds[gs[i]] / meds[g]).toFixed(3)}`).join(', ')}; top gear ${gs.at(-1)} at ${(7300 / meds[gs.at(-1)]).toFixed(0)} km/h @ 7300 rpm`);
  }
  { // implausible stretches (above the limiter): listed so they can be inspected
    const segsHi = []; let s = -1;
    for (let k = 0; k <= NF; k++) { const hi = k < NF && rpmF[k] > 7700; if (hi && s < 0) s = k; if (!hi && s >= 0) { segsHi.push([s, k]); s = -1; } }
    say(`above 7700 rpm: ${segsHi.length} stretches, ${segsHi.reduce((a, [p, q]) => a + q - p, 0) / 100} s total` + (segsHi.length ? ': ' + segsHi.slice(0, 12).map(([p, q]) => `${tF(p).toFixed(1)}+${((q - p) / 100).toFixed(2)}`).join(' ') : ''));
  }
  for (const t of (opt('--probe', '72') + '').split(',').map(Number)) { const k = Math.round((t - tOff) * sr / HOPF); if (k >= 0 && k < NF) say(`probe t=${t}s: rpm ${rpmF[k].toFixed(0)} slope ${(100 * slopeF[k]).toFixed(0)}%/s lvlRes ${lvlRes[k].toFixed(1)} dB state ${state[k]}`); }
}
if (args.includes('--analyse-only')) { fs.writeFileSync(path.join(OUT, 'grains_report.txt'), log.join('\n') + '\n'); process.exit(0); }

// ======================= mild denoise: spectral gate on the steady hiss above ~2 kHz =======================
// Minimum-statistics noise floor per bin (1.5 s memory), Wiener-style gain floored at -6 dB, smoothed in
// time and frequency (no musical noise). Below 1.5 kHz untouched: the deep tones stay exactly as recorded.
let y = x;
if (DENOISE) {
  const N = 2048, H = 512, nb = N / 2 + 1, win = new Float64Array(N).map((_, i) => Math.sqrt(0.5 - 0.5 * Math.cos(2 * Math.PI * i / N)));
  y = new Float32Array(NS);
  const re = new Float64Array(N), im = new Float64Array(N), Ps = new Float64Array(nb), gPrev = new Float64Array(nb).fill(1);
  const U = 8, V = 18, subMin = Array.from({ length: U }, () => new Float64Array(nb).fill(1e9)), curMin = new Float64Array(nb).fill(1e9);
  const kLo = Math.round(1500 * N / sr), kHi = Math.round(2500 * N / sr), g = new Float64Array(nb), gs = new Float64Array(nb);
  const bandsDn = [[2000, 4000], [4000, 8000], [8000, 16000]], eIn = [0, 0, 0], eOut = [0, 0, 0];
  let fr = 0, si = 0;
  for (let c = -N; c < NS; c += H, fr++) {
    for (let i = 0; i < N; i++) { const j = c + i; re[i] = (j >= 0 && j < NS ? x[j] : 0) * win[i]; im[i] = 0; }
    fft(re, im);
    for (let k = 0; k < nb; k++) {
      const p = re[k] * re[k] + im[k] * im[k];
      Ps[k] = fr ? 0.8 * Ps[k] + 0.2 * p : p;
      if (Ps[k] < curMin[k]) curMin[k] = Ps[k];
    }
    if (fr % V === V - 1) { subMin[si].set(curMin); si = (si + 1) % U; curMin.fill(1e9); }
    for (let k = 0; k < nb; k++) {
      let nmin = curMin[k]; for (let u = 0; u < U; u++) nmin = Math.min(nmin, subMin[u][k]);
      const noise = 1.5 * nmin, gain = Math.max(0.5, Math.min(1, 1 - noise / (Ps[k] + 1e-20)));
      const blend = k <= kLo ? 0 : k >= kHi ? 1 : (k - kLo) / (kHi - kLo);
      g[k] = 1 - blend * (1 - gain);
    }
    for (let k = 0; k < nb; k++) { const a = g[Math.max(0, k - 1)], b = g[Math.min(nb - 1, k + 1)]; gs[k] = (a + 2 * g[k] + b) / 4; gs[k] = Math.max(gs[k], 0.6 * gPrev[k] + 0.4 * gs[k]); gPrev[k] = gs[k]; }
    for (let k = 0; k < nb; k++) {
      const f = k * sr / N; for (let q = 0; q < 3; q++) if (f >= bandsDn[q][0] && f < bandsDn[q][1]) { const p = re[k] * re[k] + im[k] * im[k]; eIn[q] += p; eOut[q] += p * gs[k] * gs[k]; }
      re[k] *= gs[k]; im[k] *= gs[k]; if (k > 0 && k < N / 2) { re[N - k] = re[k]; im[N - k] = -im[k]; }
    }
    for (let i = 0; i < N; i++) im[i] = -im[i];   // inverse FFT via conjugation
    fft(re, im);
    for (let i = 0; i < N; i++) { const j = c + i; if (j >= 0 && j < NS) y[j] += re[i] / N * win[i] * 0.5; }   // sqrt-Hann^2 at 75% overlap sums to 2
  }
  say(`denoise: hiss gate above 2 kHz, change 2-4k ${(10 * Math.log10(eOut[0] / eIn[0])).toFixed(1)} dB, 4-8k ${(10 * Math.log10(eOut[1] / eIn[1])).toFixed(1)} dB, 8-16k ${(10 * Math.log10(eOut[2] / eIn[2])).toFixed(1)} dB (below 1.5 kHz untouched)  [${el()}]`);
}

// ======================= rejection: per-frame reasons =======================
const HARM_MIN = 0.2, RPM_LO = 2300, RPM_HI = 7450;
// spectral-shape novelty vs the median shape at the same state and rpm (250 rpm bins)
const nov = new Float32Array(NF), novBand = new Int8Array(NF);
{
  const groups = new Map();
  for (let k = 0; k < NF; k++) { if (state[k] < 0 || shiftMask[k] || transMask[k]) continue; const key = state[k] * 1000 + Math.round(rpmF[k] / 250); if (!groups.has(key)) groups.set(key, []); groups.get(key).push(k); }
  const ref = new Map();
  for (const [key, ks] of groups) {
    const step = Math.max(1, Math.floor(ks.length / 400)), med = new Float64Array(NB), mad = new Float64Array(NB);
    for (let b = 0; b < NB; b++) {
      const v = []; for (let i = 0; i < ks.length; i += step) v.push(bands[ks[i] * NB + b] - lvl[ks[i]]);
      med[b] = median(v); mad[b] = median(v.map((q) => Math.abs(q - med[b])));
    }
    ref.set(key, { med, mad, n: ks.length });
  }
  for (let k = 0; k < NF; k++) {
    if (state[k] < 0) continue;
    const r = ref.get(state[k] * 1000 + Math.round(rpmF[k] / 250)); if (!r || r.n < 30) { nov[k] = 99; continue; }
    let s = 0, n = 0, bx = 0, bv = -1e9;
    for (let b = 2; b <= 22; b++) { const dv = bands[k * NB + b] - lvl[k] - r.med[b]; s += Math.abs(dv) / (1.4826 * r.mad[b] + 0.5); n++; if (dv > bv) { bv = dv; bx = b; } }
    nov[k] = s / n; novBand[k] = bx;
  }
}
const novVals = []; for (let k = 0; k < NF; k++) if (state[k] >= 0 && nov[k] < 99) novVals.push(nov[k]);
const NOV_T = Math.max(1.6, pct(novVals, 0.92));
const REASONS = ['ok', 'rpm range', 'ambiguous load', 'gear shift', 'weak tracking', 'pop/transient', 'kerb/bump', 'radio/speech-like', 'wind/hiss gust', 'low rumble', 'other outlier', 'excluded (pit lane / slow zone)'];
// Portimao video: 35-47 s pit exit on the pit limiter (1st gear, 60 km/h), 812-823 s a slow part-throttle
// cruise at ~80 km/h. Both made low-rpm "load" grains that are not load at all (the limiter stutter even
// showed as a 2 Hz wander in the low-rpm steady hold).
const EXCL = opt('--exclude', '35-47,812-823').split(',').filter(Boolean).map((s) => s.split('-').map(Number));
const reason = new Uint8Array(NF);
for (let k = 0; k < NF; k++) {
  let r = 0;
  const ta = tF(k);
  if (EXCL.some(([a, b]) => ta >= a && ta < b)) r = 11;
  else if (rpmF[k] < RPM_LO || rpmF[k] > RPM_HI) r = 1;
  else if (state[k] < 0) r = 2;
  else if (shiftMask[k]) r = 3;
  else if (harmF[k] < HARM_MIN) r = 4;
  else if (transMask[k]) r = 5;
  else if (kerbMask[k]) r = 6;
  else if (nov[k] > NOV_T) { const f = bandEdges[novBand[k]]; r = f < 150 ? 9 : (f >= 250 && f < 3500 && harmF[k] < 0.4) ? 7 : f >= 1500 ? 8 : 10; }
  reason[k] = r;
}
{
  const lines = ['t,rpm,slope,lvlRes,state,reason,harm,nov'];
  for (let k = 0; k < NF; k += 2) lines.push([tF(k).toFixed(2), rpmF[k].toFixed(0), slopeF[k].toFixed(3), lvlRes[k].toFixed(1), state[k], reason[k], harmF[k].toFixed(2), nov[k].toFixed(2)].join(','));
  fs.writeFileSync(path.join(OUT, 'grains_frames.csv'), lines.join('\n') + '\n');
  const c = new Array(REASONS.length).fill(0); for (let k = 0; k < NF; k++) c[reason[k]]++;
  say(`frame verdicts (10 ms frames, ${NF}): ` + REASONS.map((n, i) => `${n} ${(100 * c[i] / NF).toFixed(1)}%`).join(', ') + `  (novelty threshold ${NOV_T.toFixed(2)})`);
}

// ======================= pitch marks + cycle starts =======================
const markS = [];   // sample position of mark i (Theta = 2 pi (m0 + i))
const m0 = Math.ceil(Theta[0] / (2 * Math.PI));
{
  let p = 0;
  for (let m = m0; ; m++) {
    const tg = 2 * Math.PI * m;
    while (p + 1 < NP && Theta[p + 1] < tg) p++;
    if (p + 1 >= NP) break;
    const dt = Theta[p + 1] - Theta[p];
    markS.push(dt > 0 ? (p + (tg - Theta[p]) / dt) * HOPP : p * HOPP);
  }
}
const isCycleStart = (i) => { const p = Math.min(NP - 1, Math.round(markS[i] / HOPP)); return Math.abs(wrapPi(EcS[p] + 2 * Math.PI * (m0 + i) / 3)) < Math.PI / 3; };

// ======================= grain candidates =======================
// Every 3rd mark is a candidate start (the final cycle offset 0..2 is chosen later by waveform template
// matching, so frames up to mark i + 12 must be clean too).
const cands = [];
const rejG = {};
for (let i = 0; i + MPER + 3 < markS.length; i++) {
  if (!isCycleStart(i)) continue;
  const s0 = markS[i], s1 = markS[i + MPER + 2];
  const k0 = Math.floor(s0 / HOPF), k1 = Math.min(NF - 1, Math.ceil(s1 / HOPF));
  let bad = 0, st = state[k0], sl = 0, lv = 0, hm = 0, ld = 0, rf = 0, n = 0;
  for (let k = k0; k <= k1; k++) { if (reason[k]) { bad = reason[k]; break; } if (state[k] !== st) { bad = 2; break; } sl += slopeF[k]; lv += lvl[k]; hm += harmF[k]; ld += loadF[k]; rf += rpmF[k]; n++; }
  if (bad) { rejG[REASONS[bad]] = (rejG[REASONS[bad]] || 0) + 1; continue; }
  const rpm = K * (MPER + 2) * sr / (s1 - s0);
  if (Math.abs(rpm / (rf / n) - 1) > 0.02) { rejG['mark/track mismatch'] = (rejG['mark/track mismatch'] || 0) + 1; continue; }
  cands.push({ i, s0, s1, st, rpm, slope: sl / n, lvl: lv / n, harm: hm / n, load: ld / n, t: tOff + s0 / sr });
}
// phase-domain cut: nS samples spanning nPer periods from mark i (Theta = 2 pi (m0 + i))
function cutPhase(sig, i, nPer, nS, frac = 0) {   // frac: start offset in periods (sub-period timing)
  const out = new Float32Array(nS);
  let p = Math.max(0, Math.floor(markS[i] / HOPP) - 2);
  for (let j = 0; j < nS; j++) {
    const tg = 2 * Math.PI * (m0 + i + frac + nPer * j / nS);
    while (p + 1 < NP && Theta[p + 1] < tg) p++;
    const dt = Theta[p + 1] - Theta[p], pos = dt > 0 ? (p + (tg - Theta[p]) / dt) * HOPP : p * HOPP;
    out[j] = sampleAt(sig, pos);
  }
  return out;
}
function sampleAt(sig, pos) {   // 4-point Hermite
  const i = Math.floor(pos), t = pos - i;
  if (i < 1 || i + 2 >= sig.length) return 0;
  const p0 = sig[i - 1], p1 = sig[i], p2 = sig[i + 1], p3 = sig[i + 2];
  const c1 = 0.5 * (p2 - p0), c2 = p0 - 2.5 * p1 + 2 * p2 - 0.5 * p3, c3 = 0.5 * (p3 - p0) + 1.5 * (p1 - p2);
  return ((c3 * t + c2) * t + c1) * t + p1;
}
say(`grain candidates (cycle starts, 3 cycles each): ${cands.length} (on ${cands.filter((c) => c.st === 1).length}, off ${cands.filter((c) => c.st === 0).length}); rejected candidates: ` + Object.entries(rejG).sort((a, b) => b[1] - a[1]).map(([k, v]) => `${k} ${v}`).join(', '));

// diverse selection: per state and 50-rpm bin, best harmonicity first, >= 0.3 s apart in the source
const chosen = [];
{
  const bins = new Map();
  for (const c of cands) { const key = c.st * 1000 + Math.round(c.rpm / 50); if (!bins.has(key)) bins.set(key, []); bins.get(key).push(c); }
  for (const [, v] of bins) {
    v.sort((a, b) => b.harm - a.harm);
    const sel = [];
    for (const c of v) { if (sel.length >= PER_BIN) break; if (sel.every((q) => Math.abs(q.t - c.t) >= 0.3)) sel.push(c); }
    if (sel.length < PER_BIN) for (const c of v) { if (sel.length >= PER_BIN) break; if (!sel.includes(c) && sel.every((q) => Math.abs(q.t - c.t) >= 0.06)) sel.push(c); }
    chosen.push(...sel);
  }
  if (chosen.length > MAXG) { chosen.sort((a, b) => b.harm - a.harm); chosen.length = MAXG; }
  chosen.sort((a, b) => a.st - b.st || a.rpm - b.rpm);
}

// ======================= cycle alignment: waveform templates =======================
// The 0.5-order phase alone picked the wrong third of the cycle for >25% of grain pairs. So: each grain's
// mean cycle (4 cycles from its start, 64 samples per period, phase domain) is matched against a template
// per state and 200-rpm bin at rotations of 0/1/2 periods; templates are refined from their aligned members
// and chained bin to bin (on load first; off load aligned to the on template at the same rpm, so blended
// on/off streams line up too).
{
  const SPP = 64, CL = 3 * SPP;
  const norm = (v) => { let m = 0; for (const q of v) m += q; m /= v.length; let e = 0; for (let j = 0; j < v.length; j++) { v[j] -= m; e += v[j] * v[j]; } e = Math.sqrt(e) || 1; for (let j = 0; j < v.length; j++) v[j] /= e; return v; };
  const dotRot = (c, o, T) => { let s = 0; for (let q = 0; q < CL; q++) s += c[(q + o * SPP) % CL] * T[q]; return s; };
  const bestRot = (c, T) => { let b = 0, bv = -9; for (let o = 0; o < 3; o++) { const v = dotRot(c, o, T); if (v > bv) { bv = v; b = o; } } return [b, bv]; };
  for (const g of chosen) {
    const pr = cutPhase(y, g.i, 12, 12 * SPP), c = new Float32Array(CL);
    for (let q = 0; q < CL; q++) c[q] = (pr[q] + pr[q + CL] + pr[q + 2 * CL] + pr[q + 3 * CL]) / 4;
    g.cyc = norm(c); g.o = 0;
  }
  const templ = [new Map(), new Map()];
  const scores = [];
  for (const st of [1, 0]) {
    const bins = new Map(); for (const g of chosen) if (g.st === st) { const b = Math.round(g.rpm / 200); if (!bins.has(b)) bins.set(b, []); bins.get(b).push(g); }
    let prevT = null;
    for (const b of [...bins.keys()].sort((p, q) => p - q)) {
      const mem = bins.get(b), ref = st === 0 ? (templ[1].get(b) || templ[1].get(b - 1) || templ[1].get(b + 1) || prevT) : prevT;
      if (ref) for (const g of mem) g.o = bestRot(g.cyc, ref)[0];
      let T = null;
      for (let it = 0; it < 4; it++) {
        T = new Float32Array(CL); for (const g of mem) for (let q = 0; q < CL; q++) T[q] += g.cyc[(q + g.o * SPP) % CL];
        norm(T);
        for (const g of mem) g.o = bestRot(g.cyc, T)[0];
      }
      if (ref) {   // keep the chain: rotate the whole bin if its template fits the reference better rotated
        const [ro] = bestRot(T, ref);
        if (ro) { for (const g of mem) g.o = (g.o + ro) % 3; const T2 = new Float32Array(CL); for (let q = 0; q < CL; q++) T2[q] = T[(q + ro * SPP) % CL]; T = T2; }
      }
      // sub-period timing: best circular shift within +-1/4 period (parabolic), applied when cutting
      for (const g of mem) {
        const cs = (s) => { let v = 0; for (let q = 0; q < CL; q++) v += g.cyc[(((q + g.o * SPP + s) % CL) + CL) % CL] * T[q]; return v; };
        let bs = 0, bv = -9; const vals = {};
        for (let s = -16; s <= 16; s++) { vals[s] = cs(s); if (vals[s] > bv) { bv = vals[s]; bs = s; } }
        let fr = bs; if (bs > -16 && bs < 16) { const a = vals[bs - 1], c2 = vals[bs + 1], den = a - 2 * bv + c2; if (den < 0) fr = bs + Math.max(-0.5, Math.min(0.5, 0.5 * (a - c2) / den)); }
        g.frac = fr / SPP; scores.push(bv);
      }
      templ[st].set(b, T); prevT = T;
    }
  }
  say(`cycle alignment: member-to-template correlation median ${median(scores).toFixed(2)}, p25 ${pct(scores, 0.25).toFixed(2)}; offsets used 0/1/2: ${[0, 1, 2].map((o) => chosen.filter((g) => g.o === o).length).join('/')}`);
}

// ======================= cut: resample along the measured phase =======================
// Output sample j of a grain sits at phase 2 pi (m + 9 j / L): every period gets exactly L/9 samples, so
// the grain's rpm is exact and the runtime can align grains period by period.
for (const g of chosen) {
  g.i += g.o;
  const L = Math.round(markS[g.i + MPER] - markS[g.i]);
  g.x = cutPhase(y, g.i, MPER, L, g.frac || 0); g.rpm = K * MPER * sr / L;   // exact rpm of the stored grain
  g.t = tOff + markS[g.i] / sr;
  let e = 0; for (let j = 0; j < L; j++) e += g.x[j] * g.x[j]; g.db = 10 * Math.log10(e / L + 1e-12);
  // level steadiness inside the grain: RMS of each of its 3 cycles (spread in dB). Unsteady grains
  // (traction-control cuts on hairpin exits, misfire-like stutter, gusts) made the overlap-add wander.
  const cl = []; for (let c = 0; c < 3; c++) { let s = 0; const a = Math.floor(c * L / 3), b = Math.floor((c + 1) * L / 3); for (let j = a; j < b; j++) s += g.x[j] * g.x[j]; cl.push(10 * Math.log10(s / (b - a) + 1e-12)); }
  g.cspread = Math.max(...cl) - Math.min(...cl);
}
{
  const rows = [];
  for (const st of [1, 0]) for (let r = 3000; r < 7000; r += 500) {
    const v = chosen.filter((g) => g.st === st && g.rpm >= r && g.rpm < r + 500).map((g) => g.cspread);
    if (v.length) rows.push(`${st ? 'on' : 'off'}${r}: med ${median(v).toFixed(1)} p90 ${pct(v, 0.9).toFixed(1)} (n ${v.length})`);
  }
  say('cycle level spread inside grains (dB): ' + rows.join(', '));
}
const CSPREAD_MAX = +opt('--cspread', 99);
const nSpread = chosen.length;
for (let i = chosen.length - 1; i >= 0; i--) if (chosen[i].cspread > CSPREAD_MAX) chosen.splice(i, 1);
if (CSPREAD_MAX < 99) say(`unsteady grains (cycle level spread > ${CSPREAD_MAX} dB) dropped: ${nSpread - chosen.length}`);
// Level: every grain is normalised to its state's median level (one number for on, one for off), so the
// on/off difference of the real car is kept but nothing else: a random pick never jumps in level (that
// read as roughness/whoop), and the rpm-vs-level shape comes from the runtime, not from the camera's AGC
// (in this video the level DROPS ~3 dB from 5000 to 6000 rpm: high rpm = tall gears = wind, AGC).
const curve = [0, 1].map((st) => {
  const m = new Map(); for (const g of chosen) if (g.st === st) { const b = Math.round(g.rpm / 250); if (!m.has(b)) m.set(b, []); m.get(b).push(g.db); }
  const keys = [...m.keys()].sort((a, b) => a - b), raw = keys.map((b) => median(m.get(b)));
  const flat = median(chosen.filter((g) => g.st === st).map((g) => g.db));
  return { rpm: keys.map((b) => b * 250), db: raw, flat };
});
const curveAt = (st) => curve[st].flat;
let levelOut = 0;
const grains = chosen.filter((g) => { const dv = curveAt(g.st) - g.db; if (Math.abs(dv) > 6) { levelOut++; return false; } g.gain = Math.pow(10, dv / 20); return true; });
let peak = 1e-9; for (const g of grains) for (let j = 0; j < g.x.length; j++) peak = Math.max(peak, Math.abs(g.x[j] * g.gain));
const scale = 0.95 / peak;
say(`grains: ${grains.length} kept (level outliers > 6 dB dropped: ${levelOut}); global scale ${(20 * Math.log10(scale)).toFixed(1)} dB`);
say(`recorded level vs rpm (dB, informational) on: ${curve[1].rpm.map((r, i) => i % 2 ? '' : `${r}:${curve[1].db[i].toFixed(1)}`).filter(Boolean).join(' ')}`);
say(`recorded level vs rpm (dB, informational) off: ${curve[0].rpm.map((r, i) => i % 2 ? '' : `${r}:${curve[0].db[i].toFixed(1)}`).filter(Boolean).join(' ')}`);
say(`normalised levels: on ${curve[1].flat.toFixed(1)} dB, off ${curve[0].flat.toFixed(1)} dB (off ${(curve[0].flat - curve[1].flat).toFixed(1)} dB vs on, kept)`);
{
  const cov = []; for (let r = 2500; r <= 7500; r += 250) { const on = grains.filter((g) => g.st === 1 && Math.abs(g.rpm - r) < 125).length, off = grains.filter((g) => g.st === 0 && Math.abs(g.rpm - r) < 125).length; cov.push(`${r}:${on}/${off}`); }
  say(`coverage (250-rpm bins, on/off grains): ${cov.join(' ')}`);
  let gapOn = 0, gapOff = 0;
  for (const st of [0, 1]) { const rs = grains.filter((g) => g.st === st).map((g) => g.rpm).sort((a, b) => a - b); let mx = 0; for (let i = 1; i < rs.length; i++) mx = Math.max(mx, rs[i] / rs[i - 1] - 1); if (st) gapOn = mx; else gapOff = mx; }
  const rr = (st) => { const rs = grains.filter((g) => g.st === st).map((g) => g.rpm); return rs.length ? `${Math.min(...rs).toFixed(0)}-${Math.max(...rs).toFixed(0)}` : '-'; };
  say(`rpm range on ${rr(1)}, off ${rr(0)}; largest rpm gap between neighbouring grains: on ${(100 * gapOn).toFixed(1)}%, off ${(100 * gapOff).toFixed(1)}%`);
  const dur = grains.reduce((a, g) => a + g.x.length, 0) / sr; say(`grain audio ${dur.toFixed(1)} s, mean grain ${(1000 * dur / grains.length).toFixed(0)} ms, distinct source seconds ${new Set(grains.map((g) => Math.floor(g.t))).size}`);
}

// ======================= write grains.bin =======================
{
  const GAP = 2, REC = 36, HDR = 64;
  let pool = GAP; for (const g of grains) { g.off = pool; pool += g.x.length + GAP; }
  const b = Buffer.alloc(HDR + REC * grains.length + 2 * pool);
  b.write('APXGRN01', 0, 'ascii'); b.writeUInt32LE(1, 8); b.writeUInt32LE(sr, 12); b.writeUInt32LE(MPER, 16); b.writeUInt32LE(HOPPER, 20);
  b.writeFloatLE(K, 24); b.writeUInt32LE(grains.length, 28); b.writeUInt32LE(pool, 32); b.writeFloatLE(1 / 32767, 36);
  b.writeFloatLE(Math.min(...grains.map((g) => g.rpm)), 40); b.writeFloatLE(Math.max(...grains.map((g) => g.rpm)), 44);
  grains.forEach((g, n) => {
    const o = HDR + REC * n;
    b.writeUInt32LE(g.off, o); b.writeUInt32LE(g.x.length, o + 4); b.writeFloatLE(g.rpm, o + 8); b.writeFloatLE(1, o + 12);
    b.writeFloatLE(g.load, o + 16); b.writeFloatLE(g.slope, o + 20); b.writeFloatLE(g.db, o + 24); b.writeFloatLE(g.t, o + 28);
    b.writeUInt8(g.st, o + 32);
  });
  const po = HDR + REC * grains.length;
  for (const g of grains) for (let j = 0; j < g.x.length; j++) b.writeInt16LE(Math.max(-32767, Math.min(32767, Math.round(g.x[j] * g.gain * scale * 32767))), po + 2 * (g.off + j));
  fs.writeFileSync(path.join(OUT, 'grains.bin'), b);
  say(`wrote grains.bin: ${(b.length / 1048576).toFixed(1)} MB (${grains.length} grains, pool ${pool} samples)`);
  fs.writeFileSync(path.join(OUT, 'grains.ini'), [
    '; APEXSIM granular engine table, generated by tools/audioextract/grains.mjs (local only, never commit)',
    `; source: ${path.basename(IN)} range ${T0}-${T1} s`,
    '[format]',
    '; grains.bin (little endian): 64-byte header, then nGrains x 36-byte records, then int16 mono pool',
    ';   header: char[8] "APXGRN01", u32 version, u32 sampleRate, u32 periodsPerGrain, u32 hopPeriods,',
    ';           f32 K (rpm per Hz of the tracked order), u32 nGrains, u32 poolSamples, f32 sampleScale,',
    ';           f32 rpmMin, f32 rpmMax, 16 bytes reserved',
    ';   record: u32 offset, u32 length (pool samples), f32 rpm, f32 gain, f32 load (0..1), f32 rpmSlope (1/s),',
    ';           f32 levelDb (before normalisation), f32 srcTime (s), u8 state (1 on / 0 off), 3 bytes pad',
    ';   every grain starts on an engine-cycle start and holds exactly periodsPerGrain periods of the tracked',
    ';   order: rpm = K * periodsPerGrain * sampleRate / length. Grains are level-normalised per state.',
    `version=1`, `sampleRate=${sr}`, `periodsPerGrain=${MPER}`, `hopPeriods=${HOPPER}`, '',
    '[calibration]',
    `; tracked order 1.5 (rpm/40 Hz), K = ${K} rpm per Hz; cross-checked against the dash (gear, km/h): see grains_report.txt`,
    `K=${K}`, '',
    '[stats]', `grains=${grains.length}`, `on=${grains.filter((g) => g.st === 1).length}`, `off=${grains.filter((g) => g.st === 0).length}`, '',
  ].join('\n'));
}

// ======================= pops: overrun crackle + downshift-blip bangs =======================
{
  for (const f of fs.readdirSync(path.join(OUT, 'pops'))) if (/\.wav$/i.test(f)) fs.unlinkSync(path.join(OUT, 'pops', f));
  // blips = fast rpm rises while off load; a pop near one counts even if the state there is ambiguous
  const nearBlip = new Uint8Array(NF);
  for (let k = 3; k + 3 < NF; k++) if (rpmF[k + 3] / rpmF[k - 3] > 1.06) for (let j = Math.max(0, k - 40); j < Math.min(NF, k + 40); j++) nearBlip[j] = 1;
  const pc = popCand.filter((c) => c.k < NF && (state[c.k] === 0 || nearBlip[c.k] || (shiftMask[c.k] && state[Math.max(0, c.k - 30)] === 1)) && !kerbMask[c.k]);
  pc.sort((a, b) => b.r - a.r);
  const sel = [];
  for (const c of pc) { if (sel.length >= 16) break; if (sel.every((q) => Math.abs(q.t - c.t) > 0.6)) sel.push(c); }
  sel.sort((a, b) => a.t - b.t);
  let ini = `; generated by tools/audioextract/grains.mjs\n[engine]\ngain=1.0\n\n[grains]\n; recorded granular engine (grains.bin). lowpass=0: no extra filtering (the deep tones stay)\ngain=1.0\nlowpass=0\n\n`;
  sel.forEach((c, n) => {
    const { e: eb, B5 } = eBand, b5 = c.b5;
    // onset: first 1 ms block (within the burst's 5 ms block and the one before) above twice the bed
    const pre = []; for (let j = b5 - 30; j < b5 - 1; j++) pre.push(eb[j]); const base = median(pre);
    let on = (b5 - 1) * B5;
    { const bed = base / B5; for (let i = (b5 - 1) * B5; i < (b5 + 1) * B5; i += 48) { let s = 0; for (let q = i; q < i + 48; q++) s += x[q] * x[q]; if (s / 48 > 3 * bed) { on = i; break; } } }
    const s0 = on - Math.round(0.004 * sr);
    // end: band energy back under 2x the bed for 15 ms (min 30 ms, max 250 ms)
    let e = b5 + 6, run = 0;
    for (let bb = b5 + 1; bb < Math.min(eb.length, b5 + 50); bb++) { if (eb[bb] < 2 * base) { if (++run >= 3 && bb >= b5 + 6) { e = bb; break; } } else run = 0; e = bb; }
    const len = (e * B5 - s0) + Math.round(0.03 * sr), z = new Float32Array(len);
    let pk = 1e-9; for (let j = 0; j < len; j++) { z[j] = y[s0 + j] || 0; pk = Math.max(pk, Math.abs(z[j])); }
    const fin = Math.round(0.002 * sr), fo = Math.round(0.03 * sr);
    for (let j = 0; j < len; j++) { let g = 1; if (j < fin) g = j / fin; if (j > len - fo) g = 0.5 + 0.5 * Math.cos(Math.PI * (j - (len - fo)) / fo); z[j] *= g * 0.8 / pk; }
    const name = `pop_${String(n).padStart(2, '0')}.wav`;
    writeWav(path.join(OUT, 'pops', name), z, sr);
    say(`${name} src ${fmtT(c.t + tOff)} strength ${c.r.toFixed(0)} len ${(1000 * len / sr).toFixed(0)} ms ${state[c.k] === 0 ? 'overrun' : nearBlip[c.k] ? 'downshift blip' : 'upshift cut'}`);
  });
  ini += `[pops]\ncount=${sel.length}\ngain=1.0\n`;
  fs.writeFileSync(path.join(OUT, 'engine.ini'), ini);
  say(`pops: ${pc.length} candidate transients on overrun / shifts, ${sel.length} written`);
}
// ======================= alignment check =======================
// Pairs of grains of the same state within 1% rpm, stretched to a common length: normalised correlation at
// zero lag vs the best lag within +-1.5 periods. Pitch-synchronous OLA only works if the best lag is ~0
// (otherwise overlapping grains comb-filter / phase).
{
  const lagStat = [], c0s = [], cbs = [];
  const byS = [0, 1].map((s) => grains.filter((g) => g.st === s));
  for (let n = 0; n < 600; n++) {
    const set = byS[n % 2], a = set[(n * 7919) % set.length], cands2 = set.filter((g) => g !== a && Math.abs(g.rpm / a.rpm - 1) < 0.01 && Math.abs(g.t - a.t) > 1);
    if (!cands2.length) continue;
    const b = cands2[(n * 104729) % cands2.length], L = a.x.length, P = L / MPER;
    const bb = (j) => { const p = j * b.x.length / L, i = Math.floor(p), u = p - i; return i + 1 < b.x.length ? b.x[i] * (1 - u) + b.x[i + 1] * u : 0; };
    const w = (j) => 0.5 - 0.5 * Math.cos(2 * Math.PI * j / L);
    const corr = (lag) => { let s = 0, ea = 0, eb = 0; for (let j = 0; j < L; j++) { const jj = j + lag; if (jj < 0 || jj >= L) continue; const va = a.x[j] * w(j), vb = bb(jj) * w(jj); s += va * vb; ea += va * va; eb += vb * vb; } return s / Math.sqrt(ea * eb + 1e-20); };
    let best = -2, bl = 0; for (let lag = -Math.round(1.5 * P); lag <= Math.round(1.5 * P); lag += 2) { const c = corr(lag); if (c > best) { best = c; bl = lag; } }
    c0s.push(corr(0)); cbs.push(best); lagStat.push(Math.abs(bl) / P);
  }
  say(`alignment (${c0s.length} random grain pairs, same state, rpm within 1%, from different moments): corr at zero lag median ${median(c0s).toFixed(2)}, best-lag corr median ${median(cbs).toFixed(2)}, |best lag| median ${median(lagStat).toFixed(2)} periods (p75 ${pct(lagStat, 0.75).toFixed(2)})`);
}
fs.writeFileSync(path.join(OUT, 'grains_report.txt'), log.join('\n') + '\n');
say(`done [${el()}]`);
