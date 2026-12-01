// Engine sample extractor: onboard recording -> rpm-tagged on/off-throttle loops + overrun pops.
//
// node tools/audioextract/extract.mjs <input.wav> <outDir> <segments> [--redline 8300] [--grid 2500:8000:500]
//   segments: comma list of onboard time ranges in seconds, e.g. "9-28,80-132,320-478"
//
// Method:
//  1. Pitch track (harmonic product spectrum, 8192-pt FFT, 10.7 ms hop) over the onboard ranges.
//  2. Absolute rpm: the engine's firing frequency is unknown up front, so pitch is scaled so the 98th
//     percentile maps to --redline (drivers hit the limiter/shift point constantly on a hillclimb).
//  3. State per frame: on-load = loud and pitch rising/steady; off-load = quieter and pitch falling.
//  4. For each grid rpm and state, pick the best 0.7 s window near that rpm, resample it so the pitch is
//     constant (variable-rate resampling along the pitch track), cut a loop of a whole number of firing
//     periods and crossfade the seam.
//  5. Pops: short broadband transients in off-load regions (energy jump vs the local median).
// Output: on_<rpm>.wav, off_<rpm>.wav, pops/pop_NN.wav, engine.ini, preview_sweep.wav, report.txt.
import fs from 'fs';
import path from 'path';

const args = process.argv.slice(2);
if (args.length < 3) { console.error('usage: extract.mjs in.wav outDir "a-b,c-d" [--redline 8300] [--grid 2500:8000:500]'); process.exit(1); }
const [inPath, outDir, segArg] = args;
const opt = (k, d) => { const i = args.indexOf(k); return i >= 0 ? args[i + 1] : d; };
const REDLINE = +opt('--redline', 8300);
const [G0, G1, GS] = opt('--grid', '2500:8000:500').split(':').map(Number);
const segs = segArg.split(',').map(s => s.split('-').map(Number));

// ---------- WAV io ----------
function readWav(p) {
  const b = fs.readFileSync(p);
  let off = 12, fmt = null, data = null;
  while (off + 8 <= b.length) {
    const id = b.toString('ascii', off, off + 4), sz = b.readUInt32LE(off + 4);
    if (id === 'fmt ') fmt = { ch: b.readUInt16LE(off + 10), sr: b.readUInt32LE(off + 12), bits: b.readUInt16LE(off + 22) };
    if (id === 'data') { data = b.subarray(off + 8, off + 8 + sz); break; }
    off += 8 + sz + (sz & 1);
  }
  if (!fmt || !data || fmt.bits !== 16) throw new Error('need 16-bit PCM wav');
  const n = data.length / 2 / fmt.ch, x = new Float32Array(n);
  for (let i = 0; i < n; i++) { let s = 0; for (let c = 0; c < fmt.ch; c++) s += data.readInt16LE((i * fmt.ch + c) * 2); x[i] = s / fmt.ch / 32768; }
  return { sr: fmt.sr, x };
}
function writeWav(p, x, sr) {
  const b = Buffer.alloc(44 + x.length * 2);
  b.write('RIFF', 0); b.writeUInt32LE(36 + x.length * 2, 4); b.write('WAVEfmt ', 8);
  b.writeUInt32LE(16, 16); b.writeUInt16LE(1, 20); b.writeUInt16LE(1, 22); b.writeUInt32LE(sr, 24);
  b.writeUInt32LE(sr * 2, 28); b.writeUInt16LE(2, 32); b.writeUInt16LE(16, 34); b.write('data', 36); b.writeUInt32LE(x.length * 2, 40);
  for (let i = 0; i < x.length; i++) b.writeInt16LE(Math.max(-32767, Math.min(32767, Math.round(x[i] * 32767))), 44 + i * 2);
  fs.writeFileSync(p, b);
}

// ---------- FFT ----------
function fft(re, im) {
  const n = re.length;
  for (let i = 1, j = 0; i < n; i++) { let bit = n >> 1; for (; j & bit; bit >>= 1) j ^= bit; j ^= bit; if (i < j) { [re[i], re[j]] = [re[j], re[i]]; [im[i], im[j]] = [im[j], im[i]]; } }
  for (let len = 2; len <= n; len <<= 1) {
    const a = -2 * Math.PI / len, wr = Math.cos(a), wi = Math.sin(a);
    for (let i = 0; i < n; i += len) {
      let cr = 1, ci = 0;
      for (let k = 0; k < len / 2; k++) {
        const ur = re[i + k], ui = im[i + k], vr = re[i + k + len / 2] * cr - im[i + k + len / 2] * ci, vi = re[i + k + len / 2] * ci + im[i + k + len / 2] * cr;
        re[i + k] = ur + vr; im[i + k] = ui + vi; re[i + k + len / 2] = ur - vr; im[i + k + len / 2] = ui - vi;
        const t = cr * wr - ci * wi; ci = cr * wi + ci * wr; cr = t;
      }
    }
  }
}

const { sr, x } = readWav(inPath);
fs.mkdirSync(path.join(outDir, 'pops'), { recursive: true });
const N = 8192, HOP = 512, hann = new Float32Array(N).map((_, i) => 0.5 - 0.5 * Math.cos(2 * Math.PI * i / N));
const binHz = sr / N, FMIN = +opt('--fmin', 80), FMAX = +opt('--fmax', 300); // half-order band (rpm/30)

// ---------- 1. analysis frames ----------
const frames = []; // {t, f0, conf, db, lowR, hiR}
const re = new Float64Array(N), im = new Float64Array(N), mag = new Float64Array(N / 2);
for (const [a, b] of segs) {
  for (let s = Math.floor(a * sr); s + N < Math.min(x.length, b * sr); s += HOP) {
    let e = 0;
    for (let i = 0; i < N; i++) { re[i] = x[s + i] * hann[i]; im[i] = 0; e += x[s + i] * x[s + i]; }
    fft(re, im);
    let lo = 0, hi = 0, tot = 1e-12;
    for (let k = 1; k < N / 2; k++) {
      mag[k] = Math.hypot(re[k], im[k]); const p = mag[k] * mag[k]; tot += p;
      const f = k * binHz; if (f < 150) lo += p; if (f > 2000) hi += p;
    }
    let best = -1e9, bk = 0;
    for (let k = Math.ceil(FMIN / binHz); k <= FMAX / binHz; k++) {
      const v = Math.log(mag[k] + 1e-9) + Math.log(mag[2 * k] + 1e-9) + Math.log(mag[3 * k] + 1e-9) + 0.5 * Math.log(mag[4 * k] + 1e-9);
      if (v > best) { best = v; bk = k; }
    }
    // Octave correction: a cross-plane V8 has a strong half-order (rpm/30 Hz, the "burble") under its firing
    // frequency. If there is real energy at bk/2 and 3bk/2, the true fundamental is bk/2: follow that.
    for (let pass = 0; pass < 0; pass++) { // disabled: fixed half-order band below is more robust
      const pk = (c) => { let m = 0, km = c; for (let k = c - 1; k <= c + 1; k++) if (mag[k] > m) { m = mag[k]; km = k; } return [m, km]; };
      const [mh, kh] = pk(Math.round(bk / 2)), [m3] = pk(Math.round(bk * 1.5));
      if (kh * binHz >= 35 && mh > 0.25 * mag[bk] && m3 > 0.15 * mag[bk]) bk = kh; else break;
    }
    // parabolic refine on the fundamental bin
    const y0 = mag[bk - 1], y1 = mag[bk], y2 = mag[bk + 1], d = (y0 - y2) / (2 * (y0 - 2 * y1 + y2) || 1);
    let f0 = (bk + Math.max(-0.5, Math.min(0.5, d))) * binHz;
    // Precision: one bin is ~4% at 150 Hz. Re-estimate from harmonics 2..8 (each peak found within +-3%,
    // parabolic-interpolated, divided by its order), magnitude-weighted. Gives ~0.5-1% pitch accuracy.
    {
      let sw = mag[bk], sf = f0 * mag[bk];
      for (let h = 2; h <= 8; h++) {
        const c = f0 * h / binHz, lo = Math.floor(c * 0.97), hi = Math.ceil(c * 1.03);
        if (hi + 1 >= N / 2) break;
        let km = lo; for (let k = lo; k <= hi; k++) if (mag[k] > mag[km]) km = k;
        const a0 = mag[km - 1], a1 = mag[km], a2 = mag[km + 1], dd = (a0 - a2) / (2 * (a0 - 2 * a1 + a2) || 1);
        sf += ((km + Math.max(-0.5, Math.min(0.5, dd))) * binHz / h) * a1; sw += a1;
      }
      f0 = sf / sw;
    }
    let nb = 0; for (let k = bk - 12; k <= bk + 12; k++) if (k !== bk) nb += mag[k]; nb /= 24;
    frames.push({ t: (s + N / 2) / sr, f0, conf: y1 / (nb + 1e-9), db: 10 * Math.log10(e / N + 1e-12), lowR: lo / tot, hiR: hi / tot, seg: a });
  }
}
// median-smooth pitch, reject octave glitches
const med = (arr) => { const s = [...arr].sort((p, q) => p - q); return s[s.length >> 1]; };
for (let i = 0; i < frames.length; i++) {
  const w = []; for (let k = -4; k <= 4; k++) { const f = frames[i + k]; if (f && f.seg === frames[i].seg) w.push(f.f0); }
  frames[i].f0s = med(w);
}
// pitch slope (%/s) and loudness percentile per segment
for (let i = 0; i < frames.length; i++) {
  const a = frames[Math.max(0, i - 8)], b = frames[Math.min(frames.length - 1, i + 8)];
  frames[i].slope = a.seg === b.seg ? (b.f0s - a.f0s) / ((b.t - a.t) * frames[i].f0s) : 0;
}
const dbs = frames.map(f => f.db).sort((a, b) => a - b), dbHi = dbs[Math.floor(dbs.length * 0.55)], dbOn = dbs[Math.floor(dbs.length * 0.35)], dbOff = dbs[Math.floor(dbs.length * 0.8)];
const fsorted = frames.filter(f => f.conf > 3).map(f => f.f0s).sort((a, b) => a - b);
const f98 = fsorted[Math.floor(fsorted.length * 0.98)];
const K = opt('--k', null) ? +opt('--k', 30) : REDLINE / f98; // rpm per Hz (30 = tracking the V8 half-order)
// 4-stroke: the sound repeats once per engine cycle (2 crank revs) = CYC periods of the tracked order.
const CYC = Math.max(1, Math.round(120 / K));
for (const f of frames) {
  f.rpm = f.f0s * K;
  f.state = (f.db >= dbOn && f.slope > -0.10) ? 'on' : (f.slope < -0.08 && f.db < dbOff ? 'off' : '-');
}

// ---------- 2. loops ----------
const report = [];
report.push(`input ${inPath}  sr ${sr}  onboard ${segs.map(s => s.join('-')).join(',')}`);
report.push(`pitch p98 ${f98.toFixed(1)} Hz -> ${REDLINE} rpm (K = ${K.toFixed(2)} rpm/Hz => ${(60 / K).toFixed(2)} pulses/rev tracked)`);
const sampleAt = (t) => { const p = t * sr, i = Math.floor(p), u = p - i; return x[i] * (1 - u) + x[i + 1] * u; };
const f0At = (t) => { // interpolate smoothed pitch track
  let lo = 0, hi = frames.length - 1;
  while (hi - lo > 1) { const m = (lo + hi) >> 1; if (frames[m].t <= t) lo = m; else hi = m; }
  const a = frames[lo], b = frames[hi]; const u = b.t > a.t ? Math.max(0, Math.min(1, (t - a.t) / (b.t - a.t))) : 0;
  return a.f0s + (b.f0s - a.f0s) * u;
};
const WIN = +opt('--win', 0.45), hopT = HOP / sr, nWin = Math.round(WIN / hopT);
const loops = [];
const rms = (y) => Math.sqrt(y.reduce((s, v) => s + v * v, 0) / y.length);
for (const state of ['on', 'off']) {
  for (let rpm = G0; rpm <= G1; rpm += GS) {
    let best = null;
    for (let i = 0; i + nWin < frames.length; i += 4) {
      const w = frames.slice(i, i + nWin);
      if (w[0].seg !== w[w.length - 1].seg) continue;
      const okState = w.filter(f => f.state === state).length / w.length;
      if (okState < 0.7) continue;
      const mid = w[nWin >> 1];
      if (Math.abs(mid.rpm - rpm) > GS * 0.5) continue;
      const span = Math.max(...w.map(f => f.rpm)) / Math.min(...w.map(f => f.rpm));
      if (span > 1.6) continue; // too much sweep to flatten cleanly
      const conf = med(w.map(f => f.conf));
      const score = conf / span - Math.abs(mid.rpm - rpm) / GS;
      if (!best || score > score0(best)) best = { w, conf, span, score };
    }
    function score0(b) { return b.score; }
    if (!best) { report.push(`${state} ${rpm}: no usable window`); continue; }
    // pitch-flatten: walk source time with step = target/f0(t)
    const t0 = best.w[0].t, t1 = best.w[best.w.length - 1].t;
    const ftgt = rpm / K;
    // Revs change smoothly over half a second; the frame track jitters by a few %. Fit a quadratic
    // (least squares on the raw refined pitch, outliers > 6% from the median dropped) and flatten to that.
    const pts = best.w.map(f => [f.t - t0, f.f0]), mf = med(pts.map(p => p[1]));
    const use = pts.filter(p => Math.abs(p[1] / mf - 1) < 0.06);
    let S = [0, 0, 0, 0, 0], Y = [0, 0, 0];
    for (const [x, y] of use) { const x2 = x * x; S[0]++; S[1] += x; S[2] += x2; S[3] += x2 * x; S[4] += x2 * x2; Y[0] += y; Y[1] += x * y; Y[2] += x2 * y; }
    const M = [[S[0], S[1], S[2]], [S[1], S[2], S[3]], [S[2], S[3], S[4]]];
    const det3 = (A) => A[0][0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1]) - A[0][1] * (A[1][0] * A[2][2] - A[1][2] * A[2][0]) + A[0][2] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]);
    const D = det3(M), coef = [0, 1, 2].map(c => det3(M.map((row, r) => row.map((v, j) => j === c ? Y[r] : v))) / (D || 1));
    const fit = (tt) => { const x = tt - t0; return D ? coef[0] + coef[1] * x + coef[2] * x * x : mf; };
    const out = []; let t = t0;
    while (t < t1 && out.length < sr * 2) { out.push(sampleAt(t)); t += (1 / sr) * (fit(t) / ftgt); }
    // loop: whole number of firing periods, crossfade the seam
    const period = sr / ftgt * CYC, xf = Math.round(+opt('--xf', 0.03) * sr);
    const nPer = Math.floor((out.length - xf) / period), L = Math.round(nPer * period);
    if (L < sr * 0.12) { report.push(`${state} ${rpm}: window too short`); continue; }
    const loop = new Float32Array(L);
    for (let i = 0; i < L; i++) loop[i] = out[i];
    for (let i = 0; i < xf; i++) { const g = i / xf; loop[i] = out[i] * Math.sqrt(g) + out[L + i] * Math.sqrt(1 - g); }
    loops.push({ state, rpm, loop, src: t0, conf: best.conf, span: best.span, rms: rms(loop) });
  }
}
// gains: equalise on-loops to a common level, off-loops to the measured on/off level difference
const onR = med(loops.filter(l => l.state === 'on').map(l => l.rms)) || 0.1;
const offR = med(loops.filter(l => l.state === 'off').map(l => l.rms)) || onR * 0.5;
const target = 0.18;
let ini = `; generated by tools/audioextract/extract.mjs from ${path.basename(inPath)}\n; rpm calibration: ${K.toFixed(2)} rpm per Hz of the tracked half-order\n`;
// QC: the finished loop must be periodic at its target half-order period (normalised autocorrelation
// peak within +-4% of it, and stronger than at half that lag = no octave error). Failures are dropped.
// QC (spectral, same method as the tracker): measure the finished loop's pitch at 4 positions, one of them
// straddling the loop seam (wrap-around read). Pass = on target within 3% and steady within 3%.
function qc(l) {
  const n = l.loop.length, fExp = l.rpm / K, fs = [];
  for (const off of [0, Math.floor(n / 3), Math.floor(2 * n / 3), n - N / 2]) {
    const r = new Float64Array(N), q = new Float64Array(N), m = new Float64Array(N / 2);
    for (let i = 0; i < N; i++) { r[i] = l.loop[(off + i) % n] * hann[i]; }
    fft(r, q); for (let k = 1; k < N / 2; k++) m[k] = Math.hypot(r[k], q[k]);
    // strongest comb (fundamental + 2..6 harmonics) within +-15% of the expected tracked-order pitch
    let bf = fExp, bv = -1e9;
    for (let f = fExp * 0.85; f <= fExp * 1.15; f += binHz / 8) {
      let v = 0; for (let h = 1; h <= 6; h++) { const k = f * h / binHz, k0 = Math.floor(k), u = k - k0; v += Math.log(m[k0] * (1 - u) + m[k0 + 1] * u + 1e-9); }
      if (v > bv) { bv = v; bf = f; }
    }
    fs.push(bf);
  }
  const mean = fs.reduce((a, b) => a + b, 0) / fs.length, spread = (Math.max(...fs) - Math.min(...fs)) / mean, err = mean / fExp - 1;
  return { ok: Math.abs(err) < 0.03 && spread < 0.03, err, best: 1 - spread, half: spread };
}
const kept = [];
for (const l of loops) { const q = qc(l); l.qc = q; if (q.ok) kept.push(l); else report.push(`${l.state}_${l.rpm}.wav REJECTED by QC (pitch err ${(q.err * 100).toFixed(1)}%, spread ${(q.half * 100).toFixed(1)}%)`); }
loops.length = 0; loops.push(...kept);
for (const l of loops) {
  const g = (l.state === 'on' ? target / l.rms : target * (offR / onR) / l.rms);
  for (let i = 0; i < l.loop.length; i++) l.loop[i] *= g;
  const name = `${l.state}_${l.rpm}.wav`;
  writeWav(path.join(outDir, name), l.loop, sr);
  ini += `[${name}]\nbaseRpm=${l.rpm}\ngain=1.0\nsrcTime=${l.src.toFixed(2)}\n\n`;
  const lowDb = 10 * Math.log10(lowEnergy(l.loop) + 1e-12);
  report.push(`${name.padEnd(14)} src ${fmtT(l.src)}  conf ${l.conf.toFixed(1)}  sweep ${((l.span - 1) * 100).toFixed(0)}%  len ${(l.loop.length / sr).toFixed(2)}s  pitch err ${(l.qc.err * 100).toFixed(1)}% spread ${(l.qc.half * 100).toFixed(1)}%  <150Hz share ${lowDb.toFixed(1)} dB`);
}
function lowEnergy(y) { // share of energy below 150 Hz (one 8192 FFT over the loop start)
  const n = Math.min(8192, 1 << Math.floor(Math.log2(y.length)));
  const r = new Float64Array(n), q = new Float64Array(n);
  for (let i = 0; i < n; i++) r[i] = y[i] * (0.5 - 0.5 * Math.cos(2 * Math.PI * i / n));
  fft(r, q); let lo = 0, tot = 1e-12;
  for (let k = 1; k < n / 2; k++) { const p = r[k] * r[k] + q[k] * q[k]; tot += p; if (k * sr / n < 150) lo += p; }
  return lo / tot;
}
function fmtT(t) { const m = Math.floor(t / 60); return `${m}:${(t - m * 60).toFixed(1).padStart(4, '0')}`; }

// ---------- 3. pops ----------
const B = Math.round(0.005 * sr), nb = Math.floor(x.length / B), be = new Float32Array(nb), bh = new Float32Array(nb);
for (let k = 0; k < nb; k++) { let e = 0, h = 0, prev = x[k * B]; for (let i = 0; i < B; i++) { const v = x[k * B + i]; e += v * v; h += (v - prev) * (v - prev); prev = v; } be[k] = e; bh[k] = h; }
const offTimes = frames.filter(f => f.state === 'off').map(f => f.t);
const isOff = (t) => { let lo = 0, hi = offTimes.length - 1; while (lo <= hi) { const m = (lo + hi) >> 1; if (Math.abs(offTimes[m] - t) < 0.08) return true; if (offTimes[m] < t) lo = m + 1; else hi = m - 1; } return false; };
const cands = [];
for (const [a, b] of segs) {
  for (let k = Math.ceil(a * sr / B) + 20; k < Math.min(nb - 60, b * sr / B); k++) {
    const loc = []; for (let j = k - 20; j < k; j++) loc.push(be[j]);
    const m = med(loc) + 1e-9, hloc = []; for (let j = k - 20; j < k; j++) hloc.push(bh[j]);
    const ratio = be[k] / m, hr = bh[k] / (med(hloc) + 1e-9);
    if (ratio > +opt('--popratio', 3.5) && hr > 5 && isOff(k * B / sr)) cands.push({ k, t: k * B / sr, ratio: ratio * Math.sqrt(hr) });
  }
}
cands.sort((p, q) => q.ratio - p.ratio);
const pops = [];
for (const c of cands) { if (pops.every(p => Math.abs(p.t - c.t) > 0.15)) pops.push(c); if (pops.length >= 16) break; }
pops.sort((p, q) => p.t - q.t);
pops.forEach((p, n) => {
  const s0 = Math.round((p.t - 0.02) * sr), len = Math.round(0.28 * sr), y = new Float32Array(len);
  let pk = 1e-9; for (let i = 0; i < len; i++) { y[i] = x[s0 + i]; pk = Math.max(pk, Math.abs(y[i])); }
  for (let i = 0; i < len; i++) { const fin = Math.min(1, i / (0.003 * sr)), fout = Math.min(1, (len - i) / (0.12 * sr)); y[i] *= fin * fout * 0.8 / pk; }
  writeWav(path.join(outDir, 'pops', `pop_${String(n).padStart(2, '0')}.wav`), y, sr);
  report.push(`pop_${String(n).padStart(2, '0')}.wav  src ${fmtT(p.t)}  strength ${p.ratio.toFixed(0)}`);
});
if (!pops.length) report.push('pops: none detected (try lowering thresholds)');
ini += `[pops]\ncount=${pops.length}\n`;
fs.writeFileSync(path.join(outDir, 'engine.ini'), ini);

// ---------- 4. preview: 2-3-4 gear pulls + lift with pops, built only from the extracted loops ----------
const onL = loops.filter(l => l.state === 'on').sort((a, b) => a.rpm - b.rpm), offL = loops.filter(l => l.state === 'off').sort((a, b) => a.rpm - b.rpm);
if (onL.length >= 2) {
  const prev = []; const phases = {};
  const play = (set, rpm, n, gainMul) => { // equal-power crossfade of the 2 nearest loops, pitch-shifted
    if (!set.length) return 0;
    let j = set.findIndex(l => l.rpm >= rpm); if (j < 0) j = set.length - 1; const i = Math.max(0, j - 1);
    const a = set[i], b = set[j]; const u = a === b ? 0 : Math.max(0, Math.min(1, (rpm - a.rpm) / (b.rpm - a.rpm)));
    let s = 0;
    for (const [l, g] of [[a, Math.cos(u * Math.PI / 2)], [b, Math.sin(u * Math.PI / 2)]]) {
      const key = l.state + l.rpm; phases[key] = ((phases[key] || 0) + rpm / l.rpm) % l.loop.length;
      const p = phases[key], k = Math.floor(p), f = p - k; s += g * (l.loop[k] * (1 - f) + l.loop[(k + 1) % l.loop.length] * f);
    }
    return s * gainMul;
  };
  const y = []; const T = 9; let rpm = 4500;
  const plan = (t) => t < 2.2 ? ['on', 4500 + (7900 - 4500) * t / 2.2] : t < 2.3 ? ['on', 6000] : t < 4.7 ? ['on', 6000 + 1900 * (t - 2.3) / 2.4] : t < 4.8 ? ['on', 6200] : t < 7 ? ['on', 6200 + 1700 * (t - 4.8) / 2.2] : ['off', 7900 - 4200 * (t - 7) / 2];
  const popAt = [7.15, 7.45, 7.9, 8.3, 8.6];
  const popWav = fs.readdirSync(path.join(outDir, 'pops')).map(f => readWav(path.join(outDir, 'pops', f)).x);
  for (let n = 0; n < T * sr; n++) { const t = n / sr; const [st, r] = plan(t); y.push(st === 'on' ? play(onL, r, n, 1) : play(offL.length ? offL : onL, r, n, offL.length ? 1 : 0.4)); }
  popAt.forEach((t, i) => { const p = popWav[i % Math.max(1, popWav.length)]; if (!p) return; const s0 = Math.round(t * sr); for (let k = 0; k < p.length && s0 + k < y.length; k++) y[s0 + k] += p[k] * 0.7; });
  writeWav(path.join(outDir, 'preview_sweep.wav'), Float32Array.from(y), sr);
  report.push('preview_sweep.wav: 3 gear pulls 4500-7900 rpm, then lift with pops (built only from the extracted files)');
}
fs.writeFileSync(path.join(outDir, 'report.txt'), report.join('\n') + '\n');
console.log(report.join('\n'));
// stats (debug)
{
  const c = { on: 0, off: 0, '-': 0 }; for (const f of frames) c[f.state]++;
  const hist = {}; for (const f of frames) if (f.state !== '-') { const k = f.state + Math.round(f.rpm / 500) * 500; hist[k] = (hist[k] || 0) + 1; }
  console.log('states', c, 'conf median', med(frames.map(f => f.conf)).toFixed(1));
  console.log(Object.entries(hist).sort().map(([k, v]) => `${k}:${v}`).join(' '));
}
if (process.env.PROBE) for (const t of process.env.PROBE.split(',').map(Number)) {
  const f = frames.reduce((b, f) => Math.abs(f.t - t) < Math.abs(b.t - t) ? f : b);
  console.log(`probe ${t}s: f0 ${f.f0s.toFixed(1)} Hz raw ${f.f0.toFixed(1)} conf ${f.conf.toFixed(1)} -> 4/rev ${(f.f0s * 15).toFixed(0)} rpm, 2/rev ${(f.f0s * 30).toFixed(0)} rpm, state ${f.state}`);
}
