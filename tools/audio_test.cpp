// Offline audio validation: drives the real car physics headless (1 kHz, infinite flat asphalt plane),
// fills AudioFrame each tick and renders the procedural synth (48 samples / tick) with no device.
// Writes build\audio_test.wav and prints numeric checks (levels, clipping, engine orders, tyre
// progression, front/rear, ABS rate, performance).
// Usage: audio_test.exe [-device] [-wav path]
//   -device: opens the real playback device at master volume 0 for ~0.5 s (silent) to prove Init /
//            Push / Shutdown don't crash, then exits.
#include <cstdio>
#include <cmath>
#include <cstring>
#include <vector>
#include <string>
#include <complex>
#include <chrono>
#include <thread>
#include <functional>
#include <algorithm>
#include <filesystem>
#include "../src/audio/audio_frame.h"
#include "../src/audio/graphic_eq.h"
#include <xmmintrin.h>
#include "../src/sim/autopilot.h"
#include "../src/core/ini.h"

static const int FS = 48000, SPT = 48;   // samples per 1 ms physics tick
static const double DT = 0.001;

// ---------------- analysis helpers ----------------
static void FFT(std::vector<std::complex<double>>& a) {
    const size_t n = a.size();
    for (size_t i = 1, j = 0; i < n; i++) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(a[i], a[j]);
    }
    for (size_t len = 2; len <= n; len <<= 1) {
        double ang = -2 * kPi / (double)len;
        std::complex<double> wl(std::cos(ang), std::sin(ang));
        for (size_t i = 0; i < n; i += len) {
            std::complex<double> w(1);
            for (size_t k = 0; k < len / 2; k++) {
                auto u = a[i + k], v = a[i + k + len / 2] * w;
                a[i + k] = u + v; a[i + k + len / 2] = u - v; w *= wl;
            }
        }
    }
}
struct Spec { std::vector<double> p; double df = 1; };   // power spectrum
// Hann-windowed power spectrum of `n` (power of 2) mono samples (L+R)/2 from interleaved pcm.
static Spec Spectrum(const std::vector<float>& pcm, size_t frame0, int n, int rate = FS, int stride = 2) {
    std::vector<std::complex<double>> a(n);
    for (int i = 0; i < n; i++) {
        size_t k = (frame0 + i) * stride;
        double x = stride == 2 ? 0.5 * (pcm[k] + pcm[k + 1]) : pcm[k];
        a[i] = x * (0.5 - 0.5 * std::cos(2 * kPi * i / (n - 1)));
    }
    FFT(a);
    Spec s; s.df = (double)rate / n; s.p.resize(n / 2);
    for (int i = 0; i < n / 2; i++) s.p[i] = std::norm(a[i]);
    return s;
}
static double PeakHz(const Spec& s, double lo, double hi, double* db = nullptr) {
    size_t a = std::max<size_t>(1, (size_t)(lo / s.df)), b = std::min(s.p.size() - 2, (size_t)(hi / s.df));
    size_t best = a;
    for (size_t i = a; i <= b; i++) if (s.p[i] > s.p[best]) best = i;
    double y0 = std::log(s.p[best - 1] + 1e-30), y1 = std::log(s.p[best] + 1e-30), y2 = std::log(s.p[best + 1] + 1e-30);
    double d = 0.5 * (y0 - y2) / (y0 - 2 * y1 + y2 + 1e-30);
    if (db) *db = 10 * std::log10(s.p[best] + 1e-30);
    return ((double)best + Clamp(d, -0.5, 0.5)) * s.df;
}
static double Centroid(const Spec& s, double lo, double hi) {
    double num = 0, den = 0;
    for (size_t i = (size_t)(lo / s.df); i < s.p.size() && i * s.df <= hi; i++) { num += s.p[i] * i * s.df; den += s.p[i]; }
    return den > 0 ? num / den : 0;
}
static double Flatness(const Spec& s, double lo, double hi) {  // 1 = white noise, -> 0 = pure tone
    double lg = 0, ar = 0; int n = 0;
    for (size_t i = (size_t)(lo / s.df); i < s.p.size() && i * s.df <= hi; i++) { lg += std::log(s.p[i] + 1e-30); ar += s.p[i]; n++; }
    return n ? std::exp(lg / n) / (ar / n + 1e-30) : 0;
}
static double Db(double x) { return 20 * std::log10(x + 1e-12); }
static double Rms(const std::vector<float>& pcm, size_t f0, size_t f1, int ch = -1) {   // ch -1: both
    double s = 0; size_t n = 0;
    for (size_t f = f0; f < f1; f++) for (int c = 0; c < 2; c++) if (ch < 0 || ch == c) { s += (double)pcm[2 * f + c] * pcm[2 * f + c]; n++; }
    return n ? std::sqrt(s / n) : 0;
}
static double Peak(const std::vector<float>& pcm, size_t f0, size_t f1) {
    double p = 0; for (size_t i = 2 * f0; i < 2 * f1; i++) p = std::max(p, (double)std::fabs(pcm[i])); return p;
}
static bool WriteWav(const char* path, const std::vector<float>& pcm) {
    FILE* f = fopen(path, "wb"); if (!f) return false;
    uint32_t n = (uint32_t)pcm.size(), bytes = n * 2, rate = FS, br = FS * 4, sz = 36 + bytes, fmt = 16;
    uint16_t pcmFmt = 1, ch = 2, ba = 4, bits = 16;
    fwrite("RIFF", 1, 4, f); fwrite(&sz, 4, 1, f); fwrite("WAVEfmt ", 1, 8, f); fwrite(&fmt, 4, 1, f);
    fwrite(&pcmFmt, 2, 1, f); fwrite(&ch, 2, 1, f); fwrite(&rate, 4, 1, f); fwrite(&br, 4, 1, f);
    fwrite(&ba, 2, 1, f); fwrite(&bits, 2, 1, f); fwrite("data", 1, 4, f); fwrite(&bytes, 4, 1, f);
    std::vector<int16_t> s(n);
    for (uint32_t i = 0; i < n; i++) s[i] = (int16_t)std::lround(Clamp((double)pcm[i], -1.0, 1.0) * 32767);
    fwrite(s.data(), 2, n, f); fclose(f); return true;
}

// ---------------- renderer: one full mix + isolated buses (same frames) ----------------
struct Bus {
    AudioSynth* s = nullptr; AudioSettings set; std::vector<float> pcm; uint64_t nan = 0, clipPost = 0;
    void Init(double e, double t, double a, const char* dir = nullptr) { s = Audio::CreateOffline(FS, dir); set.engine = e; set.tyres = t; set.ambient = a; set.master = 1.0; }
    void Render(const AudioFrame& f, int n) {
        size_t o = pcm.size(); pcm.resize(o + 2 * (size_t)n); Audio::RenderOffline(s, f, set, &pcm[o], n);
    }
    void Done() { AudioStats st = Audio::OfflineStats(s, false); nan = st.nanCount; clipPost = st.clipPost; Audio::DestroyOffline(s); s = nullptr; }
};

struct TickLog { float rpm, rhoMax, kmh; bool shifting, abs, lim; int gear; };

struct Session {
    Car c; CarInput in; AudioFrame fr;
    Bus mix, eng, tyr, amb;
    std::vector<TickLog> log;
    double renderSec = 0;
    bool frozen = false, paused = false;
    int extraImpacts = 0; float impactSpeed = 0;
    struct Seg { std::string name; size_t f0, f1; AudioStats st; size_t t0, t1; };
    std::vector<Seg> segs;
    Session() {
        c.Init(CarParams(), nullptr); c.Reset({0, 0, 0}, 0);
        mix.Init(1, 1, 1); eng.Init(1, 0, 0); tyr.Init(0, 1, 0); amb.Init(0, 0, 1);
    }
    double Kmh() const { return Dot(c.vel, c.Fwd()) * 3.6; }
    void KeepStraight() { in.steer = Clamp(-c.angVel.y * 0.5 - Dot(c.vel, c.Right()) * 0.02, -0.2, 0.2); }
    // ctl: set inputs (return false to end the segment); ovr: override frame fields after the car fill
    void Run(const char* name, double maxT, const std::function<bool(double)>& ctl, const std::function<void(double)>& ovr = nullptr) {
        Seg sg{name, mix.pcm.size() / 2, 0, {}, log.size(), 0};
        Audio::OfflineStats(mix.s, true);
        for (double t = 0; t < maxT; t += DT) {
            in.shiftUp = in.shiftDown = false;
            if (!ctl(t)) break;
            if (!frozen) c.Step(in, DT);
            AudioFrameFromCar(c, in.throttle, fr);
            fr.paused = paused; fr.impacts += extraImpacts; if (extraImpacts) fr.impactSpeed = impactSpeed;
            if (ovr) ovr(t);
            auto t0 = std::chrono::high_resolution_clock::now();
            mix.Render(fr, SPT);
            renderSec += std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
            eng.Render(fr, SPT); tyr.Render(fr, SPT); amb.Render(fr, SPT);
            float rm = 0; for (int i = 0; i < 4; i++) rm = std::max(rm, fr.rho[i]);
            log.push_back({fr.rpm, rm, (float)Kmh(), fr.shifting, fr.abs, fr.limiter, fr.gear});
        }
        sg.f1 = mix.pcm.size() / 2; sg.t1 = log.size(); sg.st = Audio::OfflineStats(mix.s, true);
        segs.push_back(sg);
    }
};

static int gHold = 0;
static void ShiftUpOnly(Session& s, int maxGear) {
    if (gHold > 0) { gHold--; return; }
    if (s.c.tel.rpm > s.c.Params().shiftRpm && s.c.gear < maxGear && s.c.gear > 0) { s.in.shiftUp = true; gHold = 150; }
}
static void AutoShift(Session& s) {
    if (gHold > 0) { gHold--; return; }
    if (s.c.tel.rpm > s.c.Params().shiftRpm && s.c.gear < CarParams::kGears && s.c.gear > 0) { s.in.shiftUp = true; gHold = 150; }
    else if (s.c.gear > 1 && s.c.tel.rpm < 3800) { s.in.shiftDown = true; gHold = 150; }
}

// ---------------- the scripted drive ----------------
static void Drive(Session& S) {
    Car& c = S.c; CarInput& in = S.in;
    S.Run("idle", 2.0, [&](double) { in.throttle = 0; in.brake = 0; return true; });
    double t5 = -1;
    S.Run("launch 1->5 full throttle", 18.0, [&](double t) {
        in.throttle = 1; S.KeepStraight(); ShiftUpOnly(S, 5);
        if (c.gear == 5 && t5 < 0) t5 = t;
        return !(t5 >= 0 && t - t5 > 1.5);
    });
    S.Run("lift: overrun pops + BOV", 3.0, [&](double) { in.throttle = 0; S.KeepStraight(); return true; });
    S.Run("brake + downshifts (ABS on)", 6.0, [&](double) {
        in.brake = 1; in.throttle = 0; in.steer = Clamp(-c.angVel.y * 0.5, -0.1, 0.1);
        if (gHold > 0) gHold--; else if (c.gear > 2 && c.tel.rpm < 5600) { in.shiftDown = true; gHold = 350; }
        return S.Kmh() > 75;
    });
    double tl = -1;
    S.Run("limiter hold (2nd)", 9.0, [&](double t) {
        in.brake = 0; in.throttle = 1; S.KeepStraight();
        if (c.tel.limiter && tl < 0) tl = t;
        return !(tl >= 0 && t - tl > 1.5);
    });
    c.SetAssists(0, 4);
    S.Run("lock-up (ABS off)", 1.5, [&](double) { in.throttle = 0; in.brake = 1; in.steer = Clamp(-c.angVel.y * 0.5, -0.1, 0.1); return S.Kmh() > 15; });
    c.SetAssists(4, 4);
    S.Run("accelerate to 100", 8.0, [&](double) { in.brake = 0; in.throttle = 1; S.KeepStraight(); AutoShift(S); return S.Kmh() < 100; });
    double steer = 0, integ = 0;
    S.Run("skidpad ramp ~100 km/h past the limit", 14.0, [&](double) {
        double err = 100 - S.Kmh(); integ = Clamp(integ + err * DT, -5.0, 5.0);
        in.throttle = Clamp(0.3 + err * 0.15 + integ * 0.4, 0.0, 1.0); in.brake = 0;
        steer += DT * 0.05; in.steer = steer; AutoShift(S);
        double beta = std::atan2(Dot(c.vel, c.Right()), std::max(1.0, Dot(c.vel, c.Fwd()))) / kDeg;
        return std::fabs(beta) < 14 && S.Kmh() > 60;
    });
    S.frozen = true; S.paused = true;
    S.Run("paused (fade)", 1.2, [&](double) { return true; });
    S.frozen = false; S.paused = false;
    c.Reset({0, 0, 0}, 0); in = CarInput(); gHold = 0;
    c.SetAssists(4, 0);
    S.Run("wheelspin launch (TC off)", 3.0, [&](double) { in.throttle = 1; S.KeepStraight(); AutoShift(S); return true; });
    c.SetAssists(4, 4);
    S.Run("accelerate to 100 (2)", 6.0, [&](double) { in.throttle = 1; S.KeepStraight(); AutoShift(S); return S.Kmh() < 100; });
    // kerb: left wheels on ridged kerb; synthetic ridge travel velocity (flat plane has no kerbs) + edge thumps
    S.Run("kerb (left wheels)", 2.0, [&](double) { in.throttle = 0.45; S.KeepStraight(); AutoShift(S); return true; },
        [&](double t) {
            double v = std::max(1.0, (double)S.fr.speed), wb = c.Params().wheelbase;
            for (int i : {FL, RL}) {
                double tt = t - (i == RL ? wb / v : 0);
                if (tt < 0) continue;
                double tv = 0.25 * std::sin(2 * kPi * v * tt / kKerbRidgePitch);
                if (tt < 0.004 || std::fabs(tt - 1.0) < 0.003) tv += 0.7;   // kerb edge / step
                S.fr.surface[i] = SURF_KERB; S.fr.travelVel[i] = (float)tv;
                S.fr.bumpPeak[i] = std::max(S.fr.bumpPeak[i], (float)std::fabs(tv));
            }
        });
    S.Run("wall impact 8 m/s + scrape", 1.5, [&](double) { in.throttle = 0.3; S.KeepStraight(); AutoShift(S); return true; },
        [&](double t) {
            if (S.extraImpacts == 0) { S.extraImpacts = 1; S.impactSpeed = 8; S.fr.impacts += 1; S.fr.impactSpeed = 8; }
            S.fr.wallContact = t > 0.05 && t < 0.85;
        });
    S.Run("grass", 2.0, [&](double) { in.throttle = 0.3; S.KeepStraight(); AutoShift(S); return true; },
        [&](double) { for (int i = 0; i < 4; i++) S.fr.surface[i] = SURF_GRASS; });
    S.Run("gravel", 1.0, [&](double) { in.throttle = 0.2; S.KeepStraight(); AutoShift(S); return true; },
        [&](double) { for (int i = 0; i < 4; i++) S.fr.surface[i] = SURF_GRAVEL; });
    S.Run("coast + brake to idle", 2.5, [&](double) { in.throttle = 0; in.brake = 0.4; S.KeepStraight(); AutoShift(S); return true; });
}

// ---------------- synthetic-frame checks ----------------
static AudioFrame BaseFrame() {
    AudioFrame f; f.speed = 30; f.gear = 4; f.rpm = 4000; f.propRpm = 30 / 0.355f * 3 * 60 / (2 * (float)kPi);
    for (int i = 0; i < 4; i++) { f.contact[i] = true; f.fz[i] = 3800; f.wheelSpeed[i] = 30; }
    return f;
}
static double TorqueAt(double rpm) {
    CarParams p; int i = 0;
    while (i < CarParams::kCurveN - 2 && rpm > p.curveRpm[i + 1]) i++;
    double t = Clamp((rpm - p.curveRpm[i]) / (p.curveRpm[i + 1] - p.curveRpm[i]), 0.0, 1.0);
    return p.curveNm[i] + (p.curveNm[i + 1] - p.curveNm[i]) * t;
}
// Render `sec` seconds of a fixed frame on bus b (appends to b.pcm); returns first frame index.
static size_t Hold(Bus& b, const AudioFrame& f, double sec) {
    size_t f0 = b.pcm.size() / 2;
    for (int k = 0; k < (int)(sec * 1000); k++) b.Render(f, SPT);
    return f0;
}

static void EngineOrders(Session& S) {
    printf("\n== Engine orders: steady full load (synthetic frames), engine bus only, 16384-pt FFT (2.9 Hz bins) ==\n");
    printf("  rpm   | top peak Hz | 3x expect | err   | 1.5x peak Hz (expect) err, level vs top | 6x peak rel | verdict\n");
    int pass = 0, n = 0;
    for (double r : {2500.0, 4000.0, 5500.0, 7000.0}) {
        Bus b; b.Init(1, 0, 0);
        AudioFrame f = BaseFrame(); f.rpm = (float)r; f.throttle = f.pedal = 1; f.boost = (float)Clamp((r - 2000) / 2500, 0.0, 1.0);
        f.engineTorque = (float)TorqueAt(r);
        Hold(b, f, 1.0);
        Spec s = Spectrum(b.pcm, 48000 - 16384, 16384);
        double topDb, h15Db, h6Db, e3 = 3 * r / 60, e15 = 1.5 * r / 60;
        double top = PeakHz(s, 20, 5000, &topDb);
        double h15 = PeakHz(s, e15 * 0.94, e15 * 1.06, &h15Db);
        double h6 = PeakHz(s, 2 * e3 * 0.96, 2 * e3 * 1.04, &h6Db);
        double err = (top / e3 - 1) * 100, err15 = (h15 / e15 - 1) * 100;
        bool ok = std::fabs(err) < 3 && std::fabs(err15) < 3 && h15Db - topDb > -30;
        pass += ok; n++;
        printf("  %5.0f | %8.1f    | %7.1f   | %+4.1f%% | %7.1f (%6.1f) %+4.1f%%, %+5.1f dB        | %+5.1f dB   | %s\n",
               r, top, e3, err, h15, e15, err15, h15Db - topDb, h6Db - topDb, ok ? "PASS" : "FAIL");
        b.Done();
    }
    // overrun timbre: thinner (lower centroid of tonal part / weaker 3rd order relative to 1.5)
    {
        Bus b; b.Init(1, 0, 0);
        AudioFrame f = BaseFrame(); f.rpm = 6000; f.throttle = f.pedal = 0; f.engineTorque = -60;
        Hold(b, f, 1.0);
        Spec s = Spectrum(b.pcm, 48000 - 16384, 16384);
        double topDb, h15Db; double top = PeakHz(s, 20, 5000, &topDb); PeakHz(s, 140, 160, &h15Db);
        double rmsO = Rms(b.pcm, 48000 - 16384, 48000);
        Bus b2; b2.Init(1, 0, 0); AudioFrame g = f; g.throttle = g.pedal = 1; g.engineTorque = (float)TorqueAt(6000); g.boost = 1;
        Hold(b2, g, 1.0); Spec s2 = Spectrum(b2.pcm, 48000 - 16384, 16384); double rmsL = Rms(b2.pcm, 48000 - 16384, 48000);
        printf("  overrun 6000 rpm: top %.1f Hz (3x = 300), 1.5x %+.1f dB vs top; level %.1f dBFS vs full load %.1f dBFS; centroid %.0f Hz vs %.0f Hz (load)\n",
               top, h15Db - topDb, Db(rmsO), Db(rmsL), Centroid(s, 50, 8000), Centroid(s2, 50, 8000));
        b.Done(); b2.Done();
    }
    // the real car: windows inside the full-throttle pull where rpm barely moves
    printf("  real-car pull (launch segment), 8192-pt windows with rpm spread < 2%%:\n");
    const auto& sg = S.segs[1];
    int shown = 0; double lastRpm = 0;
    for (size_t t = sg.t0 + 200; t + 171 < sg.t1 && shown < 8; t += 20) {
        double lo = 1e9, hi = 0, mean = 0; bool sh = false;
        for (size_t k = t; k < t + 171; k++) { lo = std::min(lo, (double)S.log[k].rpm); hi = std::max(hi, (double)S.log[k].rpm); mean += S.log[k].rpm; sh |= S.log[k].shifting; }
        mean /= 171;
        if (sh || hi - lo > 0.02 * mean || mean < 3000 || std::fabs(mean - lastRpm) < 700) continue;
        Spec s = Spectrum(S.eng.pcm, t * SPT, 8192);
        double db; double top = PeakHz(s, 20, 5000, &db);
        double err = (top / (3 * mean / 60) - 1) * 100;
        printf("    gear %d rpm %.0f (%.0f..%.0f): top %.1f Hz, 3x = %.1f Hz, err %+.1f%% -> %s\n", S.log[t].gear, mean, lo, hi, top, 3 * mean / 60, err,
               std::fabs(err) < 3 ? "PASS" : "FAIL");
        n++; pass += std::fabs(err) < 3; shown++; lastRpm = mean;
    }
    printf("  engine order checks: %d/%d PASS\n", pass, n);
}

static void TyreChecks() {
    printf("\n== Tyres: rho sweep (all 4 wheels, 30 m/s, slipSpeed = 3.5*rho, Fz 3800 N), tyre bus only ==\n");
    printf("  rho  | RMS dBFS | centroid Hz | flatness (1=noise,0=tone) | dominant Hz\n");
    Bus b; b.Init(0, 1, 0);
    double prev = -1e9; bool mono = true;
    for (double r = 0; r <= 1.801; r += 0.1) {
        AudioFrame f = BaseFrame();
        for (int i = 0; i < 4; i++) { f.rho[i] = (float)r; f.slipSpeed[i] = (float)(3.5 * r); f.alphaDeg[i] = (float)(7 * r); }
        size_t f0 = Hold(b, f, 1.2);                // 0.2 s settle, 1.0 s measured (squeal grain is random)
        size_t m0 = f0 + 57600 - 16384;
        double rms = Rms(b.pcm, f0 + 9600, f0 + 57600);
        Spec s = Spectrum(b.pcm, m0, 16384);
        double dom = PeakHz(s, 100, 8000);
        double d = Db(rms);
        // strictly rising up to the squeal plateau; past rho 1.4 it saturates (allow 0.3 dB of grain noise)
        if (r > 0.25 && d < prev - (r > 1.45 ? 0.3 : 0.0)) mono = false;
        printf("  %.1f  | %7.1f  | %8.0f    | %.3f                     | %6.0f\n", r, rms > 1e-7 ? d : -140.0, rms > 1e-7 ? Centroid(s, 100, 10000) : 0.0,
               rms > 1e-7 ? Flatness(s, 200, 6000) : 0.0, rms > 1e-7 ? dom : 0.0);
        if (rms > 1e-7) prev = d;
    }
    printf("  level monotonic in rho (strict to 1.4, 0.3 dB plateau tolerance beyond): %s\n", mono ? "PASS" : "FAIL");
    b.Done();

    printf("\n== Tyres: single wheel squeal (rho 1.3, slipSpeed 4.5 m/s) - pitch and stereo ==\n");
    const char* nm[4] = {"FL", "FR", "RL", "RR"};
    double pitch[4];
    for (int w = 0; w < 4; w++) {
        Bus t; t.Init(0, 1, 0);
        AudioFrame f = BaseFrame(); f.rho[w] = 1.3f; f.slipSpeed[w] = 4.5f;
        size_t f0 = Hold(t, f, 0.8);
        Spec s = Spectrum(t.pcm, f0 + 38400 - 32768, 32768);
        pitch[w] = PeakHz(s, 500, 2000);
        double l = Rms(t.pcm, f0 + 9600, f0 + 38400, 0), r = Rms(t.pcm, f0 + 9600, f0 + 38400, 1);
        printf("  %s: squeal peak %.0f Hz, L %.1f dBFS R %.1f dBFS (L-R %+.1f dB)\n", nm[w], pitch[w], Db(l), Db(r), Db(l) - Db(r));
        t.Done();
    }
    printf("  rear vs front pitch: %.0f vs %.0f Hz (%.0f%% lower) -> %s\n", pitch[2], pitch[0], (1 - pitch[2] / pitch[0]) * 100, pitch[2] < pitch[0] * 0.95 ? "PASS" : "FAIL");
    // lock-up and wheelspin
    {
        Bus t; t.Init(0, 1, 0);
        AudioFrame f = BaseFrame(); f.rho[0] = 2.0f; f.slipSpeed[0] = 15; f.kappa[0] = -0.6f; f.wheelSpeed[0] = 12;
        size_t f0 = Hold(t, f, 0.8);
        Spec s = Spectrum(t.pcm, f0 + 38400 - 32768, 32768);
        printf("  FL lock-up (kappa -0.6): peak %.0f Hz (vs %.0f cornering), centroid %.0f Hz, RMS %.1f dBFS\n", PeakHz(s, 500, 2500), pitch[0],
               Centroid(s, 100, 10000), Db(Rms(t.pcm, f0 + 9600, f0 + 38400)));
        t.Done();
        Bus u; u.Init(0, 1, 0);
        AudioFrame g = BaseFrame(); g.speed = 4; g.rho[2] = g.rho[3] = 1.6f; g.kappa[2] = g.kappa[3] = 0.5f; g.slipSpeed[2] = g.slipSpeed[3] = 5;
        g.wheelSpeed[2] = g.wheelSpeed[3] = 9;
        size_t g0 = Hold(u, g, 0.8);
        Spec s2 = Spectrum(u.pcm, g0 + 38400 - 32768, 32768);
        printf("  rear wheelspin at 4 m/s (kappa 0.5): peak %.0f Hz, RMS %.1f dBFS\n", PeakHz(s2, 500, 2500), Db(Rms(u.pcm, g0 + 9600, g0 + 38400)));
        u.Done();
        Bus v; v.Init(0, 1, 0);
        AudioFrame h = BaseFrame(); for (int i = 0; i < 4; i++) { h.rho[i] = 1.3f; h.slipSpeed[i] = 4.5f; h.surface[i] = SURF_GRASS; }
        size_t h0 = Hold(v, h, 0.8);
        Spec s3 = Spectrum(v.pcm, h0 + 38400 - 32768, 32768);
        printf("  same slide on grass: RMS %.1f dBFS, flatness %.3f (noise-like, no squeal), centroid %.0f Hz\n", Db(Rms(v.pcm, h0 + 9600, h0 + 38400)),
               Flatness(s3, 200, 6000), Centroid(s3, 50, 10000));
        v.Done();
        Bus z; z.Init(0, 1, 0);
        AudioFrame k = BaseFrame(); k.speed = 0.1f; for (int i = 0; i < 4; i++) { k.rho[i] = 1.3f; k.slipSpeed[i] = 0.1f; k.wheelSpeed[i] = 0.1f; }
        size_t k0 = Hold(z, k, 0.5);
        printf("  at 0.1 m/s with rho 1.3: RMS %.1f dBFS (silent at very low speed)\n", Db(Rms(z.pcm, k0 + 4800, k0 + 24000)));
        z.Done();
    }
}

// Rhythm of a pulsed source: envelope (1 ms RMS) spectrum peak.
static double EnvelopeRate(const std::vector<float>& pcm, size_t f0, int ms, double lo, double hi) {
    std::vector<float> env(ms);
    for (int k = 0; k < ms; k++) env[k] = (float)Rms(pcm, f0 + (size_t)k * 48, f0 + (size_t)k * 48 + 48);
    double mean = 0; for (float e : env) mean += e; mean /= ms;
    for (float& e : env) e -= (float)mean;
    int n = 1; while (n * 2 <= ms) n *= 2;
    Spec s = Spectrum(env, 0, n, 1000, 1);
    return PeakHz(s, lo, hi);
}

static double BandPow(const Spec& s, double lo, double hi);
struct ModResult { double depth = 0, rate = 0, peak = 0, conc = 0; };
static ModResult EnvMod(const std::vector<float>& pcm, size_t f0, size_t f1);
static void AmbientChecks() {
    printf("\n== Ambient ==\n");
    {
        Bus b; b.Init(0, 0, 1);
        AudioFrame f = BaseFrame(); f.abs = true; f.brake = 1;
        size_t f0 = Hold(b, f, 2.5);
        printf("  ABS chatter: envelope modulation %.1f Hz (target 15-20)\n", EnvelopeRate(b.pcm, f0 + 4800, 2048, 5, 60));
        b.Done();
    }
    {
        Bus b; b.Init(0, 0, 1);
        AudioFrame f = BaseFrame(); f.speed = 25; f.surface[0] = f.surface[2] = SURF_KERB;
        size_t f0 = Hold(b, f, 1.0);
        Spec s = Spectrum(b.pcm, f0 + 48000 - 32768, 32768);
        double l = Rms(b.pcm, f0 + 9600, f0 + 48000, 0), r = Rms(b.pcm, f0 + 9600, f0 + 48000, 1);
        printf("  kerb (left wheels) at 25 m/s: rumble fundamental %.1f Hz (expect speed/0.5 = 50.0), L-R %+.1f dB\n", PeakHz(s, 20, 150), Db(l) - Db(r));
        b.Done();
    }
    { // M7 surface map: rough old surface a little louder/grittier, no hiss, no periodic modulation; joints thump
        double rms[2], cen[2], hf[2], mod[2];
        for (int k = 0; k < 2; k++) {
            Bus b; b.Init(0, 0, 1);
            AudioFrame f = BaseFrame(); f.speed = 30;
            for (int i = 0; i < 4; i++) { f.wheelSpeed[i] = 30; f.roadRough[i] = k ? 1.6f : 0.65f; }
            size_t f0 = Hold(b, f, 2.0);
            Spec s = Spectrum(b.pcm, f0 + 96000 - 32768, 32768);
            rms[k] = Rms(b.pcm, f0 + 48000, f0 + 96000); cen[k] = Centroid(s, 20, 10000);
            hf[k] = 10 * std::log10((BandPow(s, 2000, 10000) + 1e-20) / (BandPow(s, 20, 10000) + 1e-20));
            mod[k] = EnvMod(b.pcm, f0 + 48000, f0 + 96000).depth;
            b.Done();
        }
        double dB = Db(rms[1]) - Db(rms[0]);
        bool ok = dB > 0.5 && dB < 3.5 && hf[1] < hf[0] + 3 && mod[1] < mod[0] + 0.02; // louder, no extra hiss, no added modulation
        printf("  road surface (30 m/s, ambient bus): rough old surface vs fresh %+.1f dB, centroid %.0f vs %.0f Hz, >2 kHz share %.0f vs %.0f dB, envelope modulation %.3f vs %.3f -> %s\n",
               dB, cen[1], cen[0], hf[1], hf[0], mod[1], mod[0], ok ? "PASS" : "FAIL");
        Bus b; b.Init(0, 0, 1);
        AudioFrame f = BaseFrame(); f.speed = 50;
        for (int i = 0; i < 4; i++) f.wheelSpeed[i] = 50;
        size_t f0 = Hold(b, f, 0.5);
        double quiet = Peak(b.pcm, f0 + 12000, f0 + 24000);
        for (int i = 0; i < 4; i++) { f.seamHits[i] = 1; f.seamDepth[i] = 0.9f; }
        size_t f1 = Hold(b, f, 0.3);
        double thump = Peak(b.pcm, f1, f1 + 4800);
        bool ok2 = thump > quiet * 1.15 && thump < 0.9;
        printf("  paving joint thump: peak %.3f vs road %.3f (x%.2f) -> %s\n", thump, quiet, thump / std::max(1e-9, quiet), ok2 ? "PASS" : "FAIL");
        b.Done();
    }
    { // body rumble (AudioFrame::bodyVib from the suspension forces): louder with more road vibration, low
      // frequency only (no hiss), no modulation of its own (steady input -> steady rumble, no whoop)
        double rms[3], lo[3], hf[3], mod[3]; const float bv[3] = {0.0f, 0.06f, 1.0f};
        for (int k = 0; k < 3; k++) {
            Bus b; b.Init(0, 0, 1);
            AudioFrame f = BaseFrame(); f.speed = 40; for (int i = 0; i < 4; i++) f.wheelSpeed[i] = 40; f.bodyVib = bv[k];
            size_t f0 = Hold(b, f, 2.0);
            Spec s = Spectrum(b.pcm, f0 + 96000 - 32768, 32768);
            rms[k] = Rms(b.pcm, f0 + 48000, f0 + 96000);
            lo[k] = BandPow(s, 25, 120); hf[k] = 10 * std::log10((BandPow(s, 2000, 10000) + 1e-20) / (BandPow(s, 20, 10000) + 1e-20));
            mod[k] = EnvMod(b.pcm, f0 + 48000, f0 + 96000).depth;
            b.Done();
        }
        double dMt = Db(rms[1]) - Db(rms[0]), dKb = Db(rms[2]) - Db(rms[0]), dLo = 10 * std::log10((lo[2] + 1e-20) / (lo[0] + 1e-20));
        bool ok = dMt > 0.2 && dMt < 3 && dKb > 3 && dLo > 6 && hf[2] < hf[0] + 1.0 && mod[1] < mod[0] + 0.03;
        printf("  body rumble (40 m/s): Mountain-like road vibration %+.1f dB, kerb-like %+.1f dB (25-120 Hz band %+.1f dB), >2 kHz share %.0f vs %.0f dB, envelope modulation %.3f vs %.3f -> %s\n",
               dMt, dKb, dLo, hf[2], hf[0], mod[1], mod[0], ok ? "PASS" : "FAIL");
    }
    printf("  wind/road vs speed (ambient bus, asphalt, no slip):\n");
    for (double v : {10.0, 30.0, 50.0, 70.0, 80.0}) {
        Bus b; b.Init(0, 0, 1);
        AudioFrame f = BaseFrame(); f.speed = (float)v; f.propRpm = (float)(v / 0.355 * 3 * 60 / (2 * kPi)); f.engineTorque = 200;
        for (int i = 0; i < 4; i++) f.wheelSpeed[i] = (float)v;
        size_t f0 = Hold(b, f, 0.6);
        Spec s = Spectrum(b.pcm, f0 + 28800 - 16384, 16384);
        printf("    %3.0f km/h: RMS %6.1f dBFS, centroid %5.0f Hz, whine peak %.0f Hz (final-drive mesh expect %.0f)\n", v * 3.6,
               Db(Rms(b.pcm, f0 + 9600, f0 + 28800)), Centroid(s, 20, 10000), PeakHz(s, 13 * f.propRpm / 60 * 0.9, 13 * f.propRpm / 60 * 1.1), 13 * f.propRpm / 60);
        b.Done();
    }
}

// Wind voice alone (Audio::OfflineWindOnly): no narrow peak, no "hollow" mid band, no hiss, no level wander.
// Welch PSD (4096-pt Hann, 50% overlap, ~5 s = ~115 averages), mono (L+R)/2. Peak = the largest excess of a
// 1/12-octave smoothed spectrum over its 1/3-octave envelope, 60 Hz - 5 kHz (a resonance or a flat band
// with a cliff edge shows up here; a smooth roll-off stays < 1 dB). Mid band = power 500-1500 Hz vs 100-400
// Hz (the old white-noise band with a 3-pole edge at up to 1.3 kHz measured about +5 dB: hollow).
// Stationary surrogate: the same power spectrum with random phases (per channel), i.e. ideal steady noise of
// the same colour. Any noise has some envelope fluctuation (more the narrower/lower its band); the wind must
// not fluctuate more than its own surrogate (no gusts, no AM, no periodic whoop).
static std::vector<float> Surrogate(const std::vector<float>& pcm, size_t f0, int n, uint32_t seed) {
    std::vector<float> out(2 * (size_t)n);
    for (int c = 0; c < 2; c++) {
        std::vector<std::complex<double>> a(n);
        for (int i = 0; i < n; i++) a[i] = pcm[2 * (f0 + i) + c];
        FFT(a);
        for (int k = 1; k < n / 2; k++) {
            seed = seed * 1664525u + 1013904223u;
            const double ph = 2 * kPi * (seed >> 8) / 16777216.0, m = std::abs(a[k]);
            a[k] = std::polar(m, ph); a[n - k] = std::conj(a[k]);
        }
        for (auto& v : a) v = std::conj(v);
        FFT(a);
        for (int i = 0; i < n; i++) out[2 * (size_t)i + c] = (float)(a[i].real() / n);
    }
    return out;
}
static double AWeightDb(double f) {   // IEC 61672 A-weighting
    const double f2 = f * f, ra = 12194.0 * 12194.0 * f2 * f2 /
        ((f2 + 20.6 * 20.6) * std::sqrt((f2 + 107.7 * 107.7) * (f2 + 737.9 * 737.9)) * (f2 + 12194.0 * 12194.0));
    return 20 * std::log10(ra + 1e-30) + 2.0;
}
static void WindChecks() {
    printf("\n== Wind (synth wind voice only) ==\n");
    int fails = 0;
    for (double kmh : {150.0, 220.0, 280.0}) {
        Bus b; b.Init(0, 0, 1); Audio::OfflineWindOnly(b.s, true);
        AudioFrame f = BaseFrame(); f.speed = (float)(kmh / 3.6);
        for (int i = 0; i < 4; i++) f.wheelSpeed[i] = f.speed;
        const int NS = 1 << 18;   // 5.46 s
        size_t f0 = Hold(b, f, 7.0) + 48000, f1 = f0 + NS;
        const int N = 4096; Spec w; w.p.assign(N / 2, 0.0); int nAvg = 0;
        for (size_t t = f0; t + N <= f1; t += N / 2) { Spec s = Spectrum(b.pcm, t, N); w.df = s.df; for (int k = 0; k < N / 2; k++) w.p[k] += s.p[k]; nAvg++; }
        auto band = [&](double fc, double halfOct) { double lo = fc * std::pow(2.0, -halfOct), hi = fc * std::pow(2.0, halfOct), s = 0; int n = 0;
            for (size_t k = (size_t)std::ceil(lo / w.df); k < w.p.size() && k * w.df <= hi; k++) { s += w.p[k]; n++; }
            return n ? 10 * std::log10(s / n + 1e-30) : -300.0; };
        double peak = -99, peakHz = 0;
        for (double fc = 60; fc <= 5000; fc *= std::pow(2.0, 1.0 / 24)) {
            double ex = band(fc, 1.0 / 24) - band(fc, 1.0 / 6);
            if (ex > peak) { peak = ex; peakHz = fc; }
        }
        const double mid = 10 * std::log10((BandPow(w, 500, 1500) + 1e-30) / (BandPow(w, 100, 400) + 1e-30));
        const double hiss = 10 * std::log10((BandPow(w, 3000, 20000) + 1e-30) / (BandPow(w, 20, 20000) + 1e-30));
        ModResult m = EnvMod(b.pcm, f0, f1);
        std::vector<float> sur = Surrogate(b.pcm, f0, NS, 0xC0FFEEu + (uint32_t)kmh);
        ModResult ms = EnvMod(sur, 0, NS);
        const double rms = Db(Rms(b.pcm, f0, f1));
        double pa = 0, pt = 0; for (size_t k = 1; k < w.p.size(); k++) { pt += w.p[k]; pa += w.p[k] * std::pow(10.0, AWeightDb(k * w.df) / 10); }
        const double dbA = rms + 10 * std::log10(pa / (pt + 1e-30));
        const bool ok = peak < 4 && mid < -6 && hiss < -30 && m.depth < ms.depth * 1.2 + 0.01 && m.conc < 0.35;
        fails += !ok;
        printf("  %3.0f km/h: RMS %6.1f dBFS (A-weighted %6.1f), spectral peak %+.1f dB at %4.0f Hz over the 1/3-oct envelope (< 4), 0.5-1.5 kHz vs 0.1-0.4 kHz %+.1f dB (< -6), "
               ">3 kHz share %.0f dB (< -30), envelope modulation %.3f vs stationary surrogate %.3f (< x1.2), strongest %.1f Hz, concentration %.2f (< 0.35) -> %s\n",
               kmh, rms, dbA, peak, peakHz, mid, hiss, m.depth, ms.depth, m.rate, m.conc, ok ? "PASS" : "FAIL");
        b.Done();
    }
    printf("  wind checks: %s\n", fails ? "FAIL" : "PASS");
}

static void Robustness() {
    printf("\n== Robustness ==\n");
    Bus b; b.Init(1, 1, 1);
    AudioFrame f = BaseFrame();
    volatile float big = 1e30f; const float inf = big * big, nan = inf - inf;
    f.rpm = nan; f.rho[0] = inf; f.engineTorque = -inf; f.speed = nan; f.slipSpeed[1] = 1e30f; f.fz[2] = -5;
    Hold(b, f, 0.3);
    AudioFrame g = BaseFrame(); g.rpm = 1e9f; g.limiterRpm = 0; g.idleRpm = -1; g.maxTorque = 0;
    Hold(b, g, 0.3);
    AudioSettings s = b.set; s.master = 1e9; b.set = s; Hold(b, BaseFrame(), 0.2);
    s.enabled = false; b.set = s; size_t z0 = Hold(b, BaseFrame(), 0.1);
    AudioStats st = Audio::OfflineStats(b.s, false);
    bool finite = true; for (float x : b.pcm) finite &= std::isfinite(x) != 0;
    printf("  garbage frames (NaN/Inf/huge) + master 1e9 + disabled: output finite %s, NaN caught %llu, clip after limiter %llu, peak %.3f, disabled RMS %.1f dBFS -> %s\n",
           finite ? "yes" : "NO", (unsigned long long)st.nanCount, (unsigned long long)st.clipPost, st.peakPost, Db(Rms(b.pcm, z0, z0 + 4800)),
           finite && st.clipPost == 0 ? "PASS" : "FAIL");
    b.Done();
    AudioSynth* nul = nullptr; float tmp[8]; Audio::RenderOffline(nul, AudioFrame(), AudioSettings(), tmp, 4);
}

// ---------------- master graphic EQ (graphic_eq.h + the synth's master chain) ----------------
namespace eqt {
struct Hp {   // RBJ high-pass biquad (measurement only)
    double b0, b1, b2, a1, a2, z1 = 0, z2 = 0;
    Hp(double fc, double fs) { double w = 2 * kPi * fc / fs, al = std::sin(w) / (2 * 0.7071), c = std::cos(w), a0 = 1 + al;
                               b0 = (1 + c) / 2 / a0; b1 = -(1 + c) / a0; b2 = b0; a1 = -2 * c / a0; a2 = (1 - al) / a0; }
    double Tick(double x) { double y = b0 * x + z1; z1 = b1 * x - a1 * y + z2; z2 = b2 * x - a2 * y; return y; }
};
// Sine through a fresh EQ (stereo, 32-sample blocks like the synth, gains settled), gain in dB
static double SineGainDb(const double* tgt, double f, double fs) {
    geq::GraphicEq e(fs); e.SetTargets(tgt);
    std::vector<float> b(64);
    double ph = 0, si = 0, so = 0; const int nb = (int)(fs * 0.6 / 32);
    for (int k = 0; k < nb; k++) {
        for (int i = 0; i < 32; i++) { float x = (float)(0.25 * std::sin(ph)); ph += 2 * kPi * f / fs; b[2 * i] = b[2 * i + 1] = x; if (k > nb / 2) si += (double)x * x; }
        e.Process(b.data(), 32, 1.0);
        if (k > nb / 2) for (int i = 0; i < 32; i++) so += (double)b[2 * i] * b[2 * i];
    }
    return 10 * std::log10(so / si);
}
}

static void EqChecks() {
    printf("\n== Master graphic EQ: 31 bands, ISO 1/3-octave 20 Hz - 20 kHz, +-12 dB, constant-Q (1/2-octave RBJ peaking), interaction-corrected ==\n");
    int fails = 0;
    const unsigned csr = _mm_getcsr(); _mm_setcsr(csr | 0x8040);   // as the synth runs it (FTZ + DAZ)
    // 1) designed response at the band centres vs the slider curve (exact magnitude), presets + random curves
    for (double fs : {48000.0, 44100.0}) {
        geq::GraphicEq e(fs);
        double worstP = 0, worstS = 0, worstR = 0, ripP = 0;
        for (int p = 0; p < geq::kPresetCount; p++) {
            e.SetTargets(geq::kPresets[p].db);
            for (int b = 0; b < e.Bands(); b++) worstP = std::max(worstP, std::fabs(e.ResponseDb(geq::kCentre[b]) - geq::kPresets[p].db[b]));
            for (int b = 0; b + 1 < e.Bands(); b++) {   // between centres: within the two neighbours (+-0.75 dB)
                double fm = std::sqrt(geq::kCentre[b] * geq::kCentre[b + 1]), r = e.ResponseDb(fm);
                double lo = std::min(geq::kPresets[p].db[b], geq::kPresets[p].db[b + 1]), hi = std::max(geq::kPresets[p].db[b], geq::kPresets[p].db[b + 1]);
                ripP = std::max(ripP, std::max(lo - r, r - hi));
            }
        }
        uint32_t seed = 12345;
        auto rnd = [&]() { seed = seed * 1664525u + 1013904223u; return (seed >> 8) / 16777216.0; };
        for (int k = 0; k < 60; k++) {   // smooth curves: a random walk, steps up to 4 dB per third
            double t[geq::kBands], v = (rnd() * 2 - 1) * 8;
            for (int b = 0; b < geq::kBands; b++) { v = Clamp(v + (rnd() * 2 - 1) * 4, -12.0, 12.0); t[b] = std::round(v * 2) / 2; }
            e.SetTargets(t);
            for (int b = 0; b < e.Bands(); b++) worstS = std::max(worstS, std::fabs(e.ResponseDb(geq::kCentre[b]) - t[b]));
        }
        for (int k = 0; k < 30; k++) {   // anything goes (adjacent sliders up to 24 dB apart)
            double t[geq::kBands];
            for (int b = 0; b < geq::kBands; b++) t[b] = std::round((rnd() * 2 - 1) * 12);
            e.SetTargets(t);
            for (int b = 0; b < e.Bands(); b++) worstR = std::max(worstR, std::fabs(e.ResponseDb(geq::kCentre[b]) - t[b]));
        }
        bool ok = worstP < 0.5 && worstS < 0.5 && ripP < 0.75;
        fails += !ok;
        printf("  %5.0f Hz: centre error presets %.3f dB, 60 smooth random curves %.3f dB (target < 0.5), 30 jagged random curves %.2f dB (info); presets between centres %.2f dB outside the neighbours -> %s\n",
               fs, worstP, worstS, worstR, ripP, ok ? "PASS" : "FAIL");
    }
    // 2) measured: sines through the real processing (stereo blocks of 32), Deep tones + Less wind / hiss
    {
        double worst = 0;
        for (int p : {1, 2, 3})
            for (int b = 0; b < geq::kBands; b += 2) worst = std::max(worst, std::fabs(eqt::SineGainDb(geq::kPresets[p].db, geq::kCentre[b], FS) - geq::kPresets[p].db[b]));
        bool ok = worst < 0.5; fails += !ok;
        printf("  measured with sines (3 presets, 16 centres each): worst error %.3f dB -> %s\n", worst, ok ? "PASS" : "FAIL");
    }
    // 3) flat = bypassed = bit-exact; after a curve is reset to flat the bands glide out and bypass again
    {
        geq::GraphicEq e(FS); double z[geq::kBands] = {}; e.SetTargets(z);
        std::vector<float> a(2 * 4800), b; uint32_t s = 7;
        for (auto& x : a) { s = s * 1664525u + 1013904223u; x = ((s >> 8) / 16777216.f * 2 - 1) * 0.5f; }
        b = a; for (int i = 0; i + 32 <= 4800; i += 32) e.Process(&b[2 * i], 32, 0.026);
        double md = 0; for (size_t i = 0; i < a.size(); i++) md = std::max(md, (double)std::fabs(a[i] - b[i]));
        e.SetTargets(geq::kPresets[1].db);
        std::vector<float> c(2 * 32, 0.1f);
        for (int k = 0; k < 200; k++) e.Process(c.data(), 32, 0.026);
        int act = e.ActiveBands();
        e.SetTargets(z);
        int blocks = 0; while (e.ActiveBands() > 0 && blocks < 3000) { e.Process(c.data(), 32, 0.026); blocks++; }
        bool ok = md == 0 && act > 0 && e.ActiveBands() == 0;
        fails += !ok;
        printf("  flat: max sample difference %.3g (bit-exact bypass); curve on: %d bands active; back to flat: all bypassed after %.0f ms -> %s\n",
               md, act, blocks * 32 * 1000.0 / FS, ok ? "PASS" : "FAIL");
    }
    // 4) dragging a slider: 1 kHz sine while the 1 kHz band is dragged -12 -> +12 -> -12 dB in 1 dB steps every
    //    16 ms (a 60 fps UI). Energy above 4 kHz (8th-order high-pass) relative to the signal: zipper / clicks.
    {
        auto run = [&](double smooth) {
            geq::GraphicEq e(FS); double t[geq::kBands] = {};
            std::vector<float> b(64); double ph = 0, eh = 0, ea = 0;
            eqt::Hp hp[4] = {{4000, FS}, {4000, FS}, {4000, FS}, {4000, FS}};
            int step = 0; double v = -12, dir = 1;
            for (int k = 0; k < FS * 4 / 32; k++) {
                if (k % 24 == 0 && step < 48) { t[17] = v; e.SetTargets(t); v += dir; if (v > 12) { v = 12; dir = -1; } step++; }
                for (int i = 0; i < 32; i++) { float x = (float)(0.2 * std::sin(ph)); ph += 2 * kPi * 1000 / FS; b[2 * i] = b[2 * i + 1] = x; }
                e.Process(b.data(), 32, smooth);
                for (int i = 0; i < 32; i++) {
                    double y = b[2 * i], h = y; for (auto& f : hp) h = f.Tick(h);
                    if (k > 50) { eh += h * h; ea += y * y; }
                }
            }
            return 10 * std::log10(eh / ea + 1e-30);
        };
        double sm = run(1 - std::exp(-32.0 / FS / 0.025)), raw = run(1.0);
        bool ok = sm < -80 && sm < raw;
        fails += !ok;
        printf("  slider drag on a 1 kHz tone: energy above 4 kHz %.1f dB (smoothed) vs %.1f dB (coefficients stepped per UI frame) -> %s\n", sm, raw, ok ? "PASS" : "FAIL");
    }
    // 5) denormals / decay: an impulse into 31 boosted bands, then 30 s of silence: output decays to exact zero
    //    (FTZ/DAZ as the synth sets them) and the silent tail costs no more than signal
    {
        geq::GraphicEq e(FS); double t[geq::kBands]; for (int b = 0; b < geq::kBands; b++) t[b] = (b % 2) ? 9 : -6; e.SetTargets(t);
        std::vector<float> blk(64, 0.f); bool finite = true; double last = 0;
        blk[0] = blk[1] = 1.f;
        auto t0 = std::chrono::high_resolution_clock::now();
        for (int k = 0; k < FS * 30 / 32; k++) {
            e.Process(blk.data(), 32, 0.026);
            for (int i = 0; i < 64; i++) { finite &= std::isfinite(blk[i]) != 0; last = blk[i]; }
            std::fill(blk.begin(), blk.end(), 0.f);
        }
        double tail = std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
        std::vector<float> nb(64); uint32_t s = 3;
        auto t1 = std::chrono::high_resolution_clock::now();
        for (int k = 0; k < FS * 30 / 32; k++) {
            for (auto& x : nb) { s = s * 1664525u + 1013904223u; x = ((s >> 8) / 16777216.f * 2 - 1) * 0.3f; }
            e.Process(nb.data(), 32, 0.026);
        }
        double sig = std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t1).count();
        bool ok = finite && last == 0 && tail < sig * 1.5 + 0.01;
        fails += !ok;
        printf("  impulse + 30 s silence: finite %s, final sample %.3g, tail %.1f ms vs noise %.1f ms for 30 s (31 active bands: %.2f%% of a core) -> %s\n",
               finite ? "yes" : "NO", last, tail * 1000, sig * 1000, sig / 30 * 100, ok ? "PASS" : "FAIL");
    }
    _mm_setcsr(csr);
    // 6) through the synth: flat EQ on == EQ off bit-exact, CPU cost of a full 31-band curve, garbage settings
    {
        Bus a, b, c; a.Init(1, 1, 1); b.Init(1, 1, 1); c.Init(1, 1, 1);
        a.set.eqOn = false; b.set.eqOn = true;
        c.set.eqOn = true; for (int k = 0; k < geq::kBands; k++) c.set.eq[k] = (k % 3) - 1.0 + geq::kPresets[1].db[k];
        AudioFrame f = BaseFrame(); f.rpm = 6000; f.throttle = 1; f.pedal = 1; f.speed = 50;
        double ta = 0, tc = 0;
        for (int k = 0; k < 4000; k++) {
            auto t0 = std::chrono::high_resolution_clock::now(); a.Render(f, SPT);
            auto t1 = std::chrono::high_resolution_clock::now(); b.Render(f, SPT);
            auto t2 = std::chrono::high_resolution_clock::now(); c.Render(f, SPT);
            auto t3 = std::chrono::high_resolution_clock::now();
            ta += std::chrono::duration<double>(t1 - t0).count(); tc += std::chrono::duration<double>(t3 - t2).count();
        }
        double md = 0; for (size_t i = 0; i < a.pcm.size(); i++) md = std::max(md, (double)std::fabs(a.pcm[i] - b.pcm[i]));
        int act = Audio::OfflineEqActiveBands(c.s);
        // garbage EQ settings must stay finite and limited
        AudioSettings g = c.set; volatile double big = 1e300; g.eq[3] = big * big; g.eq[9] = -1e9; g.eqPre = big * big - big * big; c.set = g;
        size_t g0 = c.pcm.size(); for (int k = 0; k < 300; k++) c.Render(f, SPT);
        bool fin = true; for (size_t i = g0; i < c.pcm.size(); i++) fin &= std::isfinite(c.pcm[i]) != 0;
        AudioStats sc = Audio::OfflineStats(c.s, false);
        bool ok = md == 0 && act == geq::kBands && fin && sc.clipPost == 0 && sc.nanCount == 0;
        fails += !ok;
        printf("  synth: flat EQ vs EQ off max difference %.3g (bit-exact); 31-band curve: %d bands active, synth CPU %.2f%% -> %.2f%% of a core (+%.2f%%); NaN/Inf EQ settings: finite %s, clip after limiter %llu -> %s\n",
               md, act, ta / 4.0 * 100, tc / 4.0 * 100, (tc - ta) / 4.0 * 100, fin ? "yes" : "NO", (unsigned long long)sc.clipPost, ok ? "PASS" : "FAIL");
        a.Done(); b.Done(); c.Done();
    }
    printf("  EQ checks: %s\n", fails ? "FAIL" : "PASS");
}

// ---------------- optional recordings: generated test set (never real recordings) ----------------
static bool WriteWavFile(const std::string& path, const std::vector<float>& L, const std::vector<float>* R, int rate, int bits, bool isFloat) {
    FILE* f = fopen(path.c_str(), "wb"); if (!f) return false;
    uint16_t ch = R ? 2 : 1, tag = isFloat ? 3 : 1, bps = (uint16_t)(bits / 8), ba = (uint16_t)(ch * bps), bt = (uint16_t)bits;
    uint32_t n = (uint32_t)L.size(), bytes = n * ba, sz = 36 + bytes, fmt = 16, r = (uint32_t)rate, br = r * ba;
    fwrite("RIFF", 1, 4, f); fwrite(&sz, 4, 1, f); fwrite("WAVEfmt ", 1, 8, f); fwrite(&fmt, 4, 1, f);
    fwrite(&tag, 2, 1, f); fwrite(&ch, 2, 1, f); fwrite(&r, 4, 1, f); fwrite(&br, 4, 1, f); fwrite(&ba, 2, 1, f); fwrite(&bt, 2, 1, f);
    fwrite("data", 1, 4, f); fwrite(&bytes, 4, 1, f);
    for (uint32_t i = 0; i < n; i++) for (int c = 0; c < ch; c++) {
        float x = (float)Clamp((double)(c ? (*R)[i] : L[i]), -1.0, 1.0);
        if (isFloat) fwrite(&x, 4, 1, f);
        else if (bits == 16) { int16_t v = (int16_t)std::lround(x * 32767); fwrite(&v, 2, 1, f); }
        else { int32_t v = (int32_t)std::lround(x * 8388607); fwrite(&v, 3, 1, f); }
    }
    fclose(f); return true;
}
// A seamless engine loop: an exact whole number of 720-degree cycles, partials given as crank orders.
static void EngineLoop(const std::string& path, double rpm, int rate, int bits, bool isFloat, bool stereo,
                       std::initializer_list<std::pair<double, double>> parts, double phase0) {
    double fc = rpm / 120; int C = (int)std::ceil(fc); size_t len = (size_t)std::llround(C * rate / fc); fc = C * (double)rate / len;
    std::vector<float> l(len), r(len);
    for (size_t i = 0; i < len; i++) {
        double x = 0;
        for (auto& p : parts) x += p.second * std::sin(2 * kPi * p.first * 2 * fc * i / rate + phase0);
        l[i] = r[i] = (float)(0.3 * x);   // identical channels: stereo and mono files must match in level
    }
    WriteWavFile(path, l, stereo ? &r : nullptr, rate, bits, isFloat);
}

static void SampleChecks() {
    namespace fsys = std::filesystem;
    printf("\n== Optional recordings (generated test loops in build\\test_sounds, not real recordings) ==\n");
    const std::string A = "build\\test_sounds\\sweep\\", B = "build\\test_sounds\\onoff\\";
    std::error_code ec;
    fsys::remove_all("build\\test_sounds", ec);
    fsys::create_directories(A + "engine", ec); fsys::create_directories(A + "tyres", ec); fsys::create_directories(B + "engine", ec);
    // Set A: on_ loops only, 1500..7500 every 1000 rpm, order 3 + 6. Mixed formats/rates to exercise the
    // reader + resampler. Neighbouring loops are in quadrature so an equal-power fade must sum flat.
    const int rates[3] = {44100, 48000, 22050}, bitsA[3] = {16, 24, 32};
    int idx = 0;
    for (double r = 1500; r <= 7500; r += 1000, idx++) {
        char nm[64]; snprintf(nm, sizeof nm, "on_%.0f.wav", r);
        EngineLoop(A + "engine\\" + nm, r, rates[idx % 3], bitsA[idx % 3], idx % 3 == 2, idx % 2 == 1, {{3.0, 1.0}, {6.0, 0.4}}, (idx % 2) * kPi / 2);
    }
    { FILE* f = fopen((A + "engine\\engine.ini").c_str(), "wb"); if (f) { fputs("[engine]\r\ngain=1\r\ncabin=0\r\n[on_7500]\r\nrpm=7500\r\ngain=1\r\n", f); fclose(f); } }
    { std::vector<float> s(48000); for (int i = 0; i < 48000; i++) s[i] = (float)(0.5 * std::sin(2 * kPi * 950 * i / 48000.0)); WriteWavFile(A + "tyres\\squeal.wav", s, nullptr, 48000, 16, false); }
    // Set B: one on and one off loop at 4000 rpm with different marker orders (6 vs 1.5)
    EngineLoop(B + "engine\\on_4000.wav", 4000, 48000, 16, false, false, {{6.0, 1.0}}, 0);
    EngineLoop(B + "engine\\off_4000.wav", 4000, 44100, 24, false, true, {{1.5, 1.0}}, 0);

    // (a) + (b): rpm sweep 1500 -> 7500 in 8 s at full load
    Bus b; b.s = Audio::CreateOffline(FS, A.c_str()); b.set.engine = 1; b.set.tyres = 0; b.set.ambient = 0; b.set.master = 1;
    printf("  set A loaded: %d files\n", Audio::OfflineStats(b.s, false).samplesLoaded);
    AudioFrame f = BaseFrame(); f.throttle = f.pedal = 1; f.engineTorque = 665; f.rpm = 1500;
    Hold(b, f, 0.3);
    size_t s0 = b.pcm.size() / 2;
    std::vector<float> rpmAt;
    for (int k = 0; k < 8000; k++) { f.rpm = (float)(1500 + 6000 * k / 8000.0); rpmAt.push_back(f.rpm); b.Render(f, SPT); }
    size_t s1 = b.pcm.size() / 2;
    double lo = 1e9, hi = -1e9, maxStep = 0, prev = 0, maxD = 0;
    for (size_t w = s0; w + 2400 <= s1; w += 2400) {   // 50 ms: several periods even at 1500 rpm
        double d = Db(Rms(b.pcm, w, w + 2400));
        lo = std::min(lo, d); hi = std::max(hi, d);
        if (w > s0) maxStep = std::max(maxStep, std::fabs(d - prev));
        prev = d;
    }
    for (size_t i = 2 * s0 + 2; i < 2 * s1; i++) maxD = std::max(maxD, (double)std::fabs(b.pcm[i] - b.pcm[i - 2]));
    f.rpm = 7500; size_t h0 = Hold(b, f, 0.5); double maxD75 = 0;
    for (size_t i = 2 * h0 + 4800; i < b.pcm.size(); i++) maxD75 = std::max(maxD75, (double)std::fabs(b.pcm[i] - b.pcm[i - 2]));
    printf("  (a) sweep 1500->7500 rpm, 50 ms RMS windows: level range %.2f dB (min %.1f, max %.1f dBFS), max window-to-window step %.2f dB -> %s\n",
           hi - lo, lo, hi, maxStep, (hi - lo < 1.5 && maxStep < 1.0) ? "PASS" : "FAIL");
    printf("      max sample-to-sample delta during sweep %.4f vs steady 7500 rpm %.4f (ratio %.2f; a click would be >> 1) -> %s\n",
           maxD, maxD75, maxD / maxD75, maxD / maxD75 < 1.15 ? "PASS" : "FAIL");
    printf("  (b) pitch tracking (steady rpm, 16384-pt FFT):\n");
    int okb = 0, nb = 0;
    for (double r : {2000.0, 3000.0, 4500.0, 5200.0, 6800.0, 7300.0}) {
        f.rpm = (float)r; size_t q = Hold(b, f, 0.6);
        Spec s = Spectrum(b.pcm, q + 28800 - 16384, 16384);
        double pk = PeakHz(s, 20, 5000), err = (pk / (3 * r / 60) - 1) * 100;
        printf("      %4.0f rpm: peak %.1f Hz, 3x = %.1f Hz, err %+.2f%%\n", r, pk, 3 * r / 60, err);
        okb += std::fabs(err) < 1; nb++;
    }
    printf("      -> %d/%d within 1%% %s\n", okb, nb, okb == nb ? "PASS" : "FAIL");
    // recorded squeal follows the synth squeal pitch (front 950 Hz reference * slip factors)
    {
        Bus t; t.s = Audio::CreateOffline(FS, A.c_str()); t.set.engine = 0; t.set.tyres = 1; t.set.ambient = 0; t.set.master = 1;
        AudioFrame g = BaseFrame(); g.rho[0] = 1.3f; g.slipSpeed[0] = 4.5f; g.rho[2] = 1.3f; g.slipSpeed[2] = 4.5f;
        size_t q = Hold(t, g, 0.8); Spec s = Spectrum(t.pcm, q + 38400 - 32768, 32768);
        double p1 = PeakHz(s, 600, 1300), p1db, p2db; PeakHz(s, 900, 1300, &p1db); double p2 = PeakHz(s, 600, 950, &p2db);
        printf("  squeal.wav (950 Hz sine) on FL + RL: peaks %.0f Hz and %.0f Hz (synth pitches ~1015 / ~850) -> %s\n", std::max(p1, p2), std::min(p1, p2) < 950 ? p2 : p1,
               std::fabs(std::max(p1, p2) - 1015) < 40 ? "PASS" : "CHECK");
        t.Done();
    }
    b.Done();
    // (c) on/off blend vs throttle at 4000 rpm (load = throttle here)
    printf("  (c) on/off blend at 4000 rpm: marker power on (order 6, 400 Hz) vs off (order 1.5, 100 Hz)\n");
    printf("      load | on share measured | sin^2(load*pi/2) | total power dB\n");
    Bus c; c.s = Audio::CreateOffline(FS, B.c_str()); c.set.engine = 1; c.set.tyres = 0; c.set.ambient = 0; c.set.master = 1;
    int okc = 0;
    for (double L : {0.0, 0.25, 0.5, 0.75, 1.0}) {
        AudioFrame g = BaseFrame(); g.rpm = 4000; g.throttle = g.pedal = (float)L; g.engineTorque = (float)(L * 665);
        size_t q = Hold(c, g, 0.6); Spec s = Spectrum(c.pcm, q + 28800 - 16384, 16384);
        double pOn = 0, pOff = 0;
        for (size_t i = 0; i < s.p.size(); i++) { double hz = i * s.df; if (std::fabs(hz - 400) < 15) pOn += s.p[i]; if (std::fabs(hz - 100) < 15) pOff += s.p[i]; }
        double share = pOn / (pOn + pOff + 1e-30), want = std::pow(std::sin(L * kPi / 2), 2);
        okc += std::fabs(share - want) < 0.03;
        printf("      %.2f | %.3f             | %.3f            | %6.2f\n", L, share, want, 10 * std::log10(pOn + pOff + 1e-30));
    }
    printf("      -> %s\n", okc == 5 ? "PASS (equal-power, follows throttle)" : "FAIL");
    c.Done();
    // (c2) one side missing: on-only (set A) and off-only (set C) still sound on load and on overrun
    {
        const std::string Cdir = "build\\test_sounds\\offonly\\";
        fsys::create_directories(Cdir + "engine", ec);
        EngineLoop(Cdir + "engine\\off_3000.wav", 3000, 48000, 16, false, false, {{3.0, 1.0}, {1.5, 0.5}}, 0);
        printf("  (c2) missing side fallback (level dBFS at load 0 / 1):");
        for (int k = 0; k < 2; k++) {
            Bus x; x.Init(1, 0, 0, k ? Cdir.c_str() : A.c_str());
            for (double r : {3000.0, 6000.0}) {
                double d[2];
                for (int L = 0; L < 2; L++) {
                    AudioFrame g = BaseFrame(); g.rpm = (float)r; g.throttle = g.pedal = (float)L; g.engineTorque = L ? 600.f : -60.f;
                    size_t q = Hold(x, g, 0.4); d[L] = Db(Rms(x.pcm, q + 9600, q + 19200));
                }
                printf("  %s %4.0f rpm %.1f / %.1f", k ? "off-only" : "on-only", r, d[0], d[1]);
            }
            x.Done();
        }
        printf("\n");
    }
    // (d) missing folder -> identical to the pure synth
    {
        Bus x; x.s = Audio::CreateOffline(FS, "build\\no_such_sounds_dir\\"); x.set.master = 1;
        Bus y; y.s = Audio::CreateOffline(FS); y.set.master = 1;
        AudioFrame g = BaseFrame(); g.rpm = 5000; g.throttle = g.pedal = 1; g.engineTorque = 600; g.rho[0] = 1.2f; g.slipSpeed[0] = 3;
        Hold(x, g, 0.5); Hold(y, g, 0.5);
        double md = 0; for (size_t i = 0; i < x.pcm.size(); i++) md = std::max(md, (double)std::fabs(x.pcm[i] - y.pcm[i]));
        printf("  (d) missing folder: %d files loaded, max |difference| vs pure synth %.3g -> %s\n", Audio::OfflineStats(x.s, false).samplesLoaded, md,
               md == 0 ? "PASS" : "FAIL");
        x.Done(); y.Done();
    }
}

// ---------------- noise bed ("rain on a metal roof") checks ----------------
// Frames are recorded once from the physics, then rendered three ways (engine bus, noise bed =
// tyres + ambient, full mix) with and without the recordings in data/sounds.
static double BandPow(const Spec& s, double lo, double hi) {
    double p = 0; for (size_t i = (size_t)(lo / s.df); i < s.p.size() && i * s.df < hi; i++) p += s.p[i]; return p;
}
struct NoiseResult { double bedVsEng = 0, hfVsEng = 0, hfEng = 0, hfBed = 0, crest = 0, crestMax = 0, kurt = 0, kurtD = 0, kurtDq = 0, crestMaxQ = 0, kurtDe = 0; int n = 0, nq = 0; };
// window = 16384 samples (341 ms); pick(frame range) decides which windows count
static NoiseResult MeasureNoise(const std::vector<AudioFrame>& fr, const char* dir, const std::function<bool(size_t, size_t)>& pick) {
    Bus eng, bed, mix; eng.Init(1, 0, 0, dir); bed.Init(0, 1, 1, dir); mix.Init(1, 1, 1, dir);
    for (auto& f : fr) { eng.Render(f, SPT); bed.Render(f, SPT); mix.Render(f, SPT); }
    const int N = 16384;
    double sBed = 0, sEng = 0, sHF = 0, sEB = 0, sHFe = 0, sHFb = 0; NoiseResult r;
    for (size_t w = 0; (w + 1) * N <= mix.pcm.size() / 2; w++) {
        size_t a = w * N, t0 = a / SPT, t1 = (a + N) / SPT;
        if (!pick(t0, t1)) continue;
        double pe = 0, pb = 0, pk = 0, m4 = 0, d2 = 0, d4 = 0, prev = 0, e2 = 0, e4 = 0, eprev = 0;
        for (size_t i = a; i < a + N; i++) {
            double e = 0.5 * (eng.pcm[2 * i] + eng.pcm[2 * i + 1]), b = 0.5 * (bed.pcm[2 * i] + bed.pcm[2 * i + 1]);
            pe += e * e; pb += b * b; m4 += b * b * b * b; pk = std::max(pk, std::fabs(b));
            double d = b - prev; prev = b; double de = e - eprev; eprev = e;
            if (i > a) { d2 += d * d; d4 += d * d * d * d; e2 += de * de; e4 += de * de * de * de; }
        }
        pe /= N; pb /= N; m4 /= N; d2 /= (N - 1); d4 /= (N - 1); e2 /= (N - 1); e4 /= (N - 1);
        r.kurtDe += e2 > 0 ? e4 / (e2 * e2) : 0;
        // event-free = no gear change / wall impact in the window (clunks and thuds are wanted impulses)
        const size_t tl = std::min(t1, fr.size() - 1);
        const bool quiet = fr[tl].gearChanges == fr[t0].gearChanges && fr[tl].impacts == fr[t0].impacts;
        Spec s = Spectrum(mix.pcm, a, N), se = Spectrum(eng.pcm, a, N), sb = Spectrum(bed.pcm, a, N);
        double eb = BandPow(s, 80, 1000);
        sBed += pb; sEng += pe; sHF += BandPow(s, 2000, 8000); sEB += eb; sHFe += BandPow(se, 2000, 8000); sHFb += BandPow(sb, 2000, 8000);
        double cr = pb > 0 ? 20 * std::log10(pk / std::sqrt(pb)) : 0;
        r.crest += cr; r.crestMax = std::max(r.crestMax, cr);
        r.kurt += pb > 0 ? m4 / (pb * pb) : 0; double kd = d2 > 0 ? d4 / (d2 * d2) : 0; r.kurtD += kd; r.n++;
        if (quiet) { r.kurtDq += kd; r.crestMaxQ = std::max(r.crestMaxQ, cr); r.nq++; }
        if (kd > 8 && getenv("NOISE_DIAG")) {
            int surf[5] = {}; float bp = 0, rho = 0, ss = 0; int abs = 0, wall = 0;
            for (size_t t = t0; t < t1 && t < fr.size(); t++) for (int i = 0; i < 4; i++) {
                surf[std::clamp(fr[t].surface[i], 0, 4)]++; bp = std::max(bp, fr[t].bumpPeak[i]); rho = std::max(rho, fr[t].rho[i]);
                ss = std::max(ss, fr[t].slipSpeed[i]); abs += fr[t].abs && i == 0; wall += fr[t].wallContact && i == 0;
            }
            int gc = fr[std::min(t1, fr.size() - 1)].gearChanges - fr[t0].gearChanges;
            printf("      diag: t %5.1f s kurt d/dt %6.1f crest %4.1f dB | %3.0f km/h surf asph/kerb/grass/grav/dirt %d/%d/%d/%d/%d bumpPk %.2f rho %.2f slip %.1f abs %d wall %d shifts %d\n",
                   t0 / 1000.0, kd, cr, fr[t0].speed * 3.6, surf[0], surf[1], surf[2], surf[3], surf[4], bp, rho, ss, abs, wall, gc);
        }
    }
    if (r.nq) r.kurtDq /= r.nq;
    if (r.n) { r.crest /= r.n; r.kurt /= r.n; r.kurtD /= r.n; r.kurtDe /= r.n;r.bedVsEng = 10 * std::log10((sBed + 1e-30) / (sEng + 1e-30)); r.hfVsEng = 10 * std::log10((sHF + 1e-30) / (sEB + 1e-30)); r.hfEng = 10 * std::log10((sHFe + 1e-30) / (sEB + 1e-30)); r.hfBed = 10 * std::log10((sHFb + 1e-30) / (sEB + 1e-30)); }
    eng.Done(); bed.Done(); mix.Done();
    return r;
}
static void PrintNoise(const char* name, const NoiseResult& r) {
    printf("  %-48s %3d | %+6.1f | %+6.1f (eng %+6.1f, bed %+6.1f) | %4.1f / %4.1f (no-event %4.1f) | %4.1f | %5.1f (no-event %5.1f) | eng %5.1f\n", name, r.n,
           r.bedVsEng, r.hfVsEng, r.hfEng, r.hfBed, r.crest, r.crestMax, r.crestMaxQ, r.kurt, r.kurtD, r.kurtDq, r.kurtDe);
}
static void NoiseChecks() {
    printf("\n== Noise bed vs engine (target: bed >= 10-15 dB under the engine at cruise, little 2-8 kHz, Gaussian-like bed) ==\n");
    printf("  kurtosis: Gaussian noise = 3.0; impulsive 'rain' textures >> 3, esp. of the 1st difference (HF clicks)\n");
    printf("  %-48s %3s | bed-eng dB | mix 2-8k vs 80-1k dB (HF from eng / bed bus) | bed crest avg/max dB | kurt | kurt d/dt\n", "scene [engine source]", "win");
    const std::string snd = DataDir() + "sounds\\";
    // flat plane: steady 150 km/h straight cruise in top-ish gear
    std::vector<AudioFrame> cruise;
    {
        Car c; c.Init(CarParams(), nullptr); c.Reset({0, 0, 0}, 0);
        CarInput in; AudioFrame f; double integ = 0; int hold = 0;
        for (int i = 0; i < 14000; i++) {
            double kmh = Dot(c.vel, c.Fwd()) * 3.6, err = 150 - kmh;
            if (i < 7000 && kmh < 150) in.throttle = 1;
            else { integ = Clamp(integ + err * DT, -5.0, 5.0); in.throttle = Clamp(0.35 + err * 0.15 + integ * 0.4, 0.0, 1.0); }
            in.steer = Clamp(-c.angVel.y * 0.5 - Dot(c.vel, c.Right()) * 0.02, -0.2, 0.2);
            in.shiftUp = in.shiftDown = false;
            if (hold > 0) hold--; else if (c.tel.rpm > 7200 && c.gear < 6) { in.shiftUp = true; hold = 150; } else if (c.gear > 1 && c.tel.rpm < 3800) { in.shiftDown = true; hold = 150; }
            c.Step(in, DT); AudioFrameFromCar(c, in.throttle, f); cruise.push_back(f);
        }
    }
    std::vector<AudioFrame> corner = cruise;   // same, with all four tyres working at rho 0.8
    for (auto& f : corner) for (int i = 0; i < 4; i++) { f.rho[i] = 0.8f; f.slipSpeed[i] = 2.8f; f.alphaDeg[i] = 5.6f; }
    auto last4s = [&](size_t t0, size_t) { return t0 >= 10000; };
    for (int k = 0; k < 2; k++) {
        const char* dir = k ? snd.c_str() : nullptr; const char* tag = k ? "data/sounds" : "synth";
        char nm[96];
        snprintf(nm, sizeof nm, "flat 150 km/h cruise [%s]", tag); PrintNoise(nm, MeasureNoise(cruise, dir, last4s));
        snprintf(nm, sizeof nm, "flat 150 km/h, all tyres rho 0.8 [%s]", tag); PrintNoise(nm, MeasureNoise(corner, dir, last4s));
    }
    // Bathurst autopilot (what -test plays): real road texture, kerbs, corners
    Track tr; std::string err;
    if (!LoadTrack(DataDir() + "tracks\\bathurst\\", tr, err)) { printf("  (bathurst not loaded: %s)\n", err.c_str()); return; }
    std::vector<AudioFrame> lap;
    {
        Car c; c.Init(CarParams(), &tr); c.Reset(tr.startPos, tr.startYaw);
        Autopilot ap; ap.Build(tr, c);
        AudioFrame f;
        for (int i = 0; i < 110000; i++) { CarInput ci = ap.Drive(c, CarInput()); c.Step(ci, DT); AudioFrameFromCar(c, ci.throttle, f); lap.push_back(f); }
    }
    auto win = [&](size_t t0, size_t t1, int mode) {
        double v = 0, lat = 0, rho = 0; int k = 0;
        for (size_t t = t0; t < t1 && t < lap.size(); t++, k++) {
            v += lap[t].speed * 3.6; lat += std::fabs(lap[t].latG);
            float m = 0; for (int i = 0; i < 4; i++) m = std::max(m, lap[t].rho[i]); rho += m;
        }
        if (!k) return false; v /= k; lat /= k; rho /= k;
        if (mode == 0) return t0 > 3000;
        if (mode == 1) return v > 135 && v < 165 && lat < 0.3;
        return rho > 0.6 && rho < 1.0 && v > 60;
    };
    for (int k = 0; k < 2; k++) {
        const char* dir = k ? snd.c_str() : nullptr; const char* tag = k ? "data/sounds" : "synth";
        char nm[96];
        snprintf(nm, sizeof nm, "bathurst autopilot 110 s, all [%s]", tag); PrintNoise(nm, MeasureNoise(lap, dir, [&](size_t a, size_t b) { return win(a, b, 0); }));
        snprintf(nm, sizeof nm, "bathurst cruise 135-165 km/h, <0.3 g [%s]", tag); PrintNoise(nm, MeasureNoise(lap, dir, [&](size_t a, size_t b) { return win(a, b, 1); }));
        snprintf(nm, sizeof nm, "bathurst mid-corner rho 0.6-1.0 [%s]", tag); PrintNoise(nm, MeasureNoise(lap, dir, [&](size_t a, size_t b) { return win(a, b, 2); }));
    }
    // knock / thump trigger rate on the real road (sparse impulses must be rare)
    int jumps = 0; std::vector<float> prev(4, 0.f);
    for (auto& f : lap) for (int i = 0; i < 4; i++) { if (f.bumpPeak[i] > 0.18f && f.bumpPeak[i] > prev[i] * 1.25f + 0.05f) jumps++; prev[i] = std::max(f.bumpPeak[i], prev[i] * 0.98f); }
    printf("  bathurst: bumpPeak jumps that would trigger a knock (old rule): %d in 110 s\n", jumps);
}

// The real (sparse) recorded set in data/sounds: continuity across rpm with gaps, on/off fallback,
// recorded pop one-shots. Only runs when data/sounds/engine exists.
static void RealSetChecks() {
    const std::string snd = DataDir() + "sounds\\";
    std::error_code ec;
    if (!std::filesystem::is_directory(snd + "engine", ec)) { printf("\n(no data/sounds/engine: real-set checks skipped)\n"); return; }
    printf("\n== Real recorded set (data/sounds) ==\n");
    Bus probe; probe.Init(1, 0, 0, snd.c_str());
    int nFiles = Audio::OfflineStats(probe.s, false).samplesLoaded; probe.Done();
    int nWav = 0, nPop = 0;
    for (auto& e : std::filesystem::directory_iterator(snd + "engine", ec)) {
        std::string n = e.path().filename().string();
        if ((n.rfind("on_", 0) == 0 || n.rfind("off_", 0) == 0) && e.path().extension() == ".wav") nWav++;
    }
    for (auto& e : std::filesystem::directory_iterator(snd + "engine\\pops", ec)) nPop += e.path().extension() == ".wav";
    const int nGr = std::filesystem::exists(snd + "engine\\grains.bin", ec) ? 1 : 0;
    printf("  loaded %d files (expected %d on_/off_ loops + %d pops + %d grains.bin; previews, reports ignored) -> %s\n", nFiles, nWav, nPop, nGr,
           nFiles == nWav + nPop + nGr ? "PASS" : "FAIL");
    // the loops' own texture at steady rpm (no crossfade involved): 50 ms level wander + impulsiveness
    printf("  steady holds (each loop alone, 1.5 s): 50 ms level range / max step, engine-bus kurtosis of d/dt (3 = smooth noise)\n");
    double steadyStep[2] = {0, 0};
    for (int over = 0; over < 2; over++) for (double r : {3500.0, 6000.0, 7000.0, 7400.0}) {
        Bus b; b.Init(1, 0, 0, snd.c_str());
        AudioFrame f = BaseFrame(); f.rpm = (float)r;
        if (over) { f.throttle = f.pedal = 0; f.engineTorque = -60; } else { f.throttle = f.pedal = 1; f.engineTorque = 600; }
        size_t q = Hold(b, f, 1.5) + 9600, e = b.pcm.size() / 2;
        double lo = 1e9, hi = -1e9, step = 0, prev = 0, d2 = 0, d4 = 0;
        for (size_t w = q; w + 2400 <= e; w += 2400) { double d = Db(Rms(b.pcm, w, w + 2400)); lo = std::min(lo, d); hi = std::max(hi, d); if (w > q) step = std::max(step, std::fabs(d - prev)); prev = d; }
        for (size_t i = q + 1; i < e; i++) { double x = 0.5 * (b.pcm[2 * i] + b.pcm[2 * i + 1]) - 0.5 * (b.pcm[2 * i - 2] + b.pcm[2 * i - 1]); d2 += x * x; d4 += x * x * x * x; }
        d2 /= (double)(e - q); d4 /= (double)(e - q);
        steadyStep[over] = std::max(steadyStep[over], step);
        printf("    %s %4.0f rpm: range %4.1f dB, max step %4.1f dB, kurt d/dt %5.1f\n", over ? "overrun  " : "full load", r, hi - lo, step, d4 / (d2 * d2));
        b.Done();
    }
    // rpm sweeps at full load and on overrun: no level bumps / clicks across loop gaps and set fallbacks
    for (int over = 0; over < 2; over++) {
        Bus b; b.Init(1, 0, 0, snd.c_str());
        AudioFrame f = BaseFrame(); f.rpm = 1800;
        if (over) { f.throttle = f.pedal = 0; f.engineTorque = -60; } else { f.throttle = f.pedal = 1; f.engineTorque = 600; }
        Hold(b, f, 0.3);
        size_t s0 = b.pcm.size() / 2;
        for (int k = 0; k < 10000; k++) { f.rpm = (float)(1800 + 5600 * k / 10000.0); b.Render(f, SPT); }
        size_t s1 = b.pcm.size() / 2;
        double lo = 1e9, hi = -1e9, step = 0, prev = 0, maxD = 0;
        for (size_t w = s0; w + 2400 <= s1; w += 2400) {
            double d = Db(Rms(b.pcm, w, w + 2400)); lo = std::min(lo, d); hi = std::max(hi, d);
            if (w > s0) step = std::max(step, std::fabs(d - prev));
            if (getenv("SWEEP_DIAG") && w > s0 && std::fabs(d - prev) > 1.5) printf("      step %+.1f dB at %.0f rpm\n", d - prev, 1800 + 5600.0 * (w - s0) / (s1 - s0));
            prev = d;
        }
        for (size_t i = 2 * s0 + 2; i < 2 * s1; i++) maxD = std::max(maxD, (double)std::fabs(b.pcm[i] - b.pcm[i - 2]));
        double rmsAll = Rms(b.pcm, s0, s1);
        // the crossfade must not add jumps beyond the loops' own steady wander (+1.5 dB)
        printf("  %s sweep 1800->7400 rpm: 50 ms level range %.1f dB (%.1f..%.1f dBFS), max step %.2f dB vs loops' own steady max step %.1f dB, max sample delta %.1fx RMS -> %s\n",
               over ? "overrun" : "full-load", hi - lo, lo, hi, step, steadyStep[over], maxD / rmsAll, step <= steadyStep[over] + 1.5 ? "PASS" : "FAIL");
        b.Done();
    }
    // on/off blend at a covered rpm (2500: both sets) and an uncovered one (6000: only on-loops exist)
    for (double r : {2500.0, 6000.0}) {
        Bus b; b.Init(1, 0, 0, snd.c_str());
        printf("  %4.0f rpm level vs load:", r);
        double prevDb = 0;
        for (double L : {0.0, 0.25, 0.5, 0.75, 1.0}) {
            AudioFrame f = BaseFrame(); f.rpm = (float)r; f.throttle = f.pedal = (float)L; f.engineTorque = (float)(L > 0 ? L * 600 : -60);
            size_t q = Hold(b, f, 0.5); double d = Db(Rms(b.pcm, q + 9600, q + 24000));
            printf(" %.2f:%.1f", L, d); prevDb = d;
        }
        printf(" dBFS\n");
        (void)prevDb;
        b.Done();
    }
    // lift at high rpm: recorded pop one-shots replace the procedural ones; rate-limited, level-matched
    for (int k = 0; k < 2; k++) {
        Bus b; b.Init(1, 0, 0, k ? snd.c_str() : nullptr);
        AudioFrame f = BaseFrame(); f.rpm = 6800; f.throttle = f.pedal = 1; f.engineTorque = 600; f.boost = 1;
        Hold(b, f, 0.5);
        f.throttle = f.pedal = 0; f.engineTorque = -65;
        Audio::OfflineStats(b.s, true);
        size_t q = Hold(b, f, 3.0);
        uint64_t fired = Audio::OfflineStats(b.s, false).popsFired;
        std::vector<double> env;   // 1 ms RMS envelope of the engine bus
        for (size_t t = q; t + 48 <= b.pcm.size() / 2; t += 48) env.push_back(Rms(b.pcm, t, t + 48));
        int onsets = 0; double minGap = 1e9; int last = -100000;
        for (size_t i = 5; i < env.size(); i++) {
            double base = 0; for (size_t j = i - 5; j < i; j++) base = std::max(base, env[j]);
            if (env[i] > 2.0 * base + 1e-4 && (int)i - last > 20) { if (last >= 0) minGap = std::min(minGap, (double)((int)i - last)); last = (int)i; onsets++; }
        }
        printf("  lift at 6800 rpm, 3 s overrun [%s]: pops fired %llu (rate-limited >= 120 ms apart with recordings), engine peak %.1f dBFS, RMS %.1f dBFS (crest %.1f dB), envelope onsets %d\n",
               k ? "recorded engine + pops" : "synth engine + procedural pops", (unsigned long long)fired, Db(Peak(b.pcm, q, b.pcm.size() / 2)),
               Db(Rms(b.pcm, q, b.pcm.size() / 2)), Db(Peak(b.pcm, q, b.pcm.size() / 2)) - Db(Rms(b.pcm, q, b.pcm.size() / 2)), onsets);
        (void)minGap;
        b.Done();
    }
}

// ---------------- granular recorded engine (data/sounds/engine/grains.bin) ----------------
// Envelope modulation in 0.5-15 Hz ("whoop"): RMS over a 40 ms Hann window every 10 ms (a plain 10 ms window
// is shorter than one firing period below ~3500 rpm: it measured the waveform and aliased the cycle
// pulsation into the band), zero-padded FFT. depth = sqrt2 x band RMS /
// mean (the equivalent sine AM depth), rate = strongest bin, peak = that bin / median bin, conc = share of the
// band power within +-0.4 Hz of it. A periodic whoop is deep AND concentrated; random grain texture spreads.
// (The old loop engine measured depth 0.2-0.4 at 0.5 Hz or 4-8 Hz; target < 0.12, no dominant peak.)
static ModResult EnvMod(const std::vector<float>& pcm, size_t f0, size_t f1) {
    std::vector<double> env; const int W = 1920;
    std::vector<double> hw(W); double hs = 0; for (int i = 0; i < W; i++) { hw[i] = 0.5 - 0.5 * std::cos(2 * kPi * (i + 0.5) / W); hs += hw[i]; }
    for (size_t t = f0; t + W <= f1; t += 480) {
        double s = 0; for (int i = 0; i < W; i++) { size_t k = 2 * (t + i); s += hw[i] * 0.5 * ((double)pcm[k] * pcm[k] + (double)pcm[k + 1] * pcm[k + 1]); }
        env.push_back(std::sqrt(s / hs));
    }
    const int M = (int)env.size(); ModResult r;
    if (M < 64) return r;
    double mean = 0; for (double e : env) mean += e; mean /= M;
    int n = 1; while (n < M) n *= 2; n *= 2;
    std::vector<std::complex<double>> a(n); for (int i = 0; i < M; i++) a[i] = env[i] - mean;
    FFT(a);
    const double df = 100.0 / n; const int k0 = (int)std::ceil(0.5 / df), k1 = (int)(15 / df);
    double sum = 0, pmax = 0; int kb = k0; std::vector<double> p;
    for (int k = k0; k <= k1; k++) { double v = std::norm(a[k]); p.push_back(v); sum += v; if (v > pmax) { pmax = v; kb = k; } }
    r.depth = std::sqrt(2.0) * std::sqrt(2 * sum / ((double)n * M)) / (mean + 1e-12); r.rate = kb * df;
    std::vector<double> s = p; std::nth_element(s.begin(), s.begin() + s.size() / 2, s.end()); r.peak = pmax / (s[s.size() / 2] + 1e-30);
    double nearP = 0; for (int k = k0; k <= k1; k++) if (std::fabs((k - kb) * df) <= 0.4) nearP += p[k - k0];
    r.conc = nearP / (sum + 1e-30);
    return r;
}
// Clicks: samples where |third difference| exceeds 10x its local (+-5 ms) RMS, 1 ms dead time. Counted on a
// mono signal over [a, b); returns the count.
static int ClickCount(const std::vector<float>& m, size_t a, size_t b, double* crest = nullptr) {
    if (b < a + 600) return 0;
    std::vector<double> d(b - a, 0.0), cs(b - a + 1, 0.0);
    for (size_t i = a + 3; i < b; i++) d[i - a] = (double)m[i] - 3.0 * m[i - 1] + 3.0 * m[i - 2] - m[i - 3];   // 3rd difference
    for (size_t i = 0; i < d.size(); i++) cs[i + 1] = cs[i] + d[i] * d[i];
    int n = 0; size_t last = 0; double cr = 0;
    for (size_t i = 2; i < d.size(); i++) {
        size_t lo = i > 240 ? i - 240 : 0, hi = std::min(d.size(), i + 240);
        double rms = std::sqrt((cs[hi] - cs[lo]) / (double)(hi - lo));
        if (rms > 1e-7) cr = std::max(cr, std::fabs(d[i]) / rms);
        if (rms > 1e-7 && std::fabs(d[i]) > 10 * rms && (n == 0 || i - last > 48)) { n++; last = i; }
    }
    if (crest) *crest = std::max(*crest, cr);
    return n;
}
static std::vector<float> Mono(const std::vector<float>& pcm) { std::vector<float> m(pcm.size() / 2); for (size_t i = 0; i < m.size(); i++) m[i] = 0.5f * (pcm[2 * i] + pcm[2 * i + 1]); return m; }
// Fine peak (Hann, zero-padded x8, parabolic on log power) of n mono samples from frame f0, within [lo, hi] Hz.
static double PeakFine(const std::vector<float>& pcm, size_t f0, int n, double lo, double hi) {
    const int N = n * 8; std::vector<std::complex<double>> a(N);
    for (int i = 0; i < n; i++) a[i] = 0.5 * (pcm[2 * (f0 + i)] + pcm[2 * (f0 + i) + 1]) * (0.5 - 0.5 * std::cos(2 * kPi * i / (n - 1)));
    FFT(a); Spec s; s.df = (double)FS / N; s.p.resize(N / 2); for (int i = 0; i < N / 2; i++) s.p[i] = std::norm(a[i]);
    return PeakHz(s, lo, hi);
}
// Skid to a stop with the real car physics (ABS on: it hands over to a lock in the last metres, as in the
// game; then ABS off: locked from the start). The squeal must not sweep in pitch as it dies away (the old
// "toy" slide at the very end): pitch of every 85 ms window where the squeal is within 20 dB of its peak,
// spread over the whole stop and over the last second; and it must fade out (last 100 ms well down).
static void SkidStopChecks() {
    printf("\n== Tyres: skid to a stop (real car physics, tyre bus) ==\n");
    int fails = 0;
    for (int abs : {4, 0}) {
        Car c; c.Init(CarParams(), nullptr); c.Reset({0, 0, 0}, 0); c.SetTyreTemps(85); c.SetAssists(abs, 4);
        CarInput in; AudioFrame fr; int hold = 0;
        for (int i = 0; i < 20000 && Dot(c.vel, c.Fwd()) * 3.6 < 75; i++) {   // up to 75 km/h, no audio
            in.throttle = 1; in.shiftUp = false;
            if (hold > 0) hold--; else if (c.tel.rpm > 7000 && c.gear < 3) { in.shiftUp = true; hold = 150; }
            in.steer = Clamp(-c.angVel.y * 0.5, -0.1, 0.1); c.Step(in, DT);
        }
        Bus b; b.Init(0, 1, 0);
        std::vector<float> kmh;
        double tStop = -1;
        for (int i = 0; i < 9000; i++) {
            in.throttle = 0; in.brake = 1; in.shiftUp = false; in.steer = Clamp(-c.angVel.y * 0.5, -0.1, 0.1);
            c.Step(in, DT);
            AudioFrameFromCar(c, 0, fr); b.Render(fr, SPT);
            double v = c.tel.speed * 3.6; kmh.push_back((float)v);
            if (tStop < 0 && v < 0.5) tStop = i * DT;
            if (tStop >= 0 && i * DT > tStop + 0.6) break;
        }
        const int W = 4096, H = 2048; const size_t nF = b.pcm.size() / 2;
        std::vector<double> lev, pit, tw, all;
        for (size_t f0 = 0; f0 + W <= nF; f0 += H) {
            // tonal squeal only: the 600-1500 Hz peak must stand well above the band around it (scrub is noise)
            Spec sp = Spectrum(b.pcm, f0, W); double pk = 0, mean = 0; int nb = 0;
            for (size_t q = 0; q < sp.p.size(); q++) { double f = q * sp.df; if (f < 500 || f > 2000) continue; mean += sp.p[q]; nb++; if (f >= 600 && f <= 1500) pk = std::max(pk, sp.p[q]); }
            mean /= std::max(1, nb);
            bool tonal = pk > 12 * mean;
            lev.push_back(tonal ? Db(Rms(b.pcm, f0, f0 + W)) : -200); all.push_back(Db(Rms(b.pcm, f0, f0 + W)));
            pit.push_back(PeakFine(b.pcm, f0, W, 600, 1500)); tw.push_back((f0 + W / 2) / (double)FS);
            if (getenv("SKIDDBG")) printf("    t %.3f v %5.1f km/h level %6.1f tonal %d pitch %.0f\n", tw.back(), (double)kmh[std::min(kmh.size() - 1, (size_t)(tw.back() * 1000))], all.back(), (int)tonal, pit.back());
        }
        double lmax = -200, amax = -200; for (size_t k = 0; k < lev.size(); k++) { lmax = std::max(lmax, lev[k]); amax = std::max(amax, all[k]); }
        double pMin = 1e9, pMax = 0; int nA = 0; std::vector<double> all2, end2; double tLast = -1;
        for (size_t k = 0; k < lev.size(); k++) {
            if (lev[k] < lmax - 20 || tw[k] > tStop) continue;
            nA++; pMin = std::min(pMin, pit[k]); pMax = std::max(pMax, pit[k]); all2.push_back(pit[k]); tLast = tw[k];
        }
        for (size_t k = 0; k < lev.size(); k++) if (lev[k] >= lmax - 20 && tw[k] <= tStop && tw[k] > tLast - 0.5) end2.push_back(pit[k]);
        auto med = [](std::vector<double> v) { if (v.empty()) return 0.0; std::sort(v.begin(), v.end()); return v[v.size() / 2]; };
        const double mAll = med(all2), mEnd = med(end2), drift = mAll > 0 ? (mEnd / mAll - 1) * 100 : 0;
        double tail = Db(Rms(b.pcm, (size_t)std::max(0.0, (tStop - 0.1) * FS), (size_t)(tStop * FS))) - amax;   // vs the loudest window
        // pitch may differ between the front (950 Hz) and rear (890 Hz) voices, but the end of the squeal must
        // sit where the squeal was (no slide as it dies), and the stop must fade out. No squeal at all
        // (ABS holding the tyres under the limit) passes the pitch part trivially.
        double spread = nA ? (pMax / pMin - 1) * 100 : 0;
        bool ok = (nA < 3 || (spread < 12 && std::fabs(drift) < 4)) && tail < -10;
        fails += !ok;
        printf("  ABS %s: stop from %.0f km/h in %.2f s; squeal heard in %d windows, pitch %.0f-%.0f Hz (spread %.1f%%), median %.0f Hz, last 0.5 s of it %.0f Hz (drift %+.1f%%); last 100 ms before the stop %.1f dB vs the loudest (%.1f dBFS) -> %s\n",
               abs ? "on " : "off", kmh.empty() ? 0.0 : kmh[0], tStop, nA, nA ? pMin : 0.0, pMax, spread, mAll, mEnd, drift, tail, amax,
               ok ? "PASS (no pitch sweep, fades out)" : "FAIL");
        b.Done();
    }
    printf("  skid-stop checks: %s\n", fails ? "FAIL" : "PASS");
}

// Raw grains.bin reader (for the source-texture reference only; the synth has its own loader).
struct RawGrains { int per = 0; float K = 0, scale = 0; std::vector<int16_t> pool; struct G { uint32_t off, len; float rpm; uint8_t st; }; std::vector<G> g; };
static bool ReadRawGrains(const std::string& p, RawGrains& r) {
    FILE* f = fopen(p.c_str(), "rb"); if (!f) return false;
    std::vector<uint8_t> d; fseek(f, 0, SEEK_END); d.resize((size_t)ftell(f)); fseek(f, 0, SEEK_SET);
    bool ok = fread(d.data(), 1, d.size(), f) == d.size(); fclose(f);
    if (!ok || d.size() < 64 || memcmp(d.data(), "APXGRN01", 8)) return false;
    uint32_t n, pool; memcpy(&r.per, &d[16], 4); memcpy(&r.K, &d[24], 4); memcpy(&n, &d[28], 4); memcpy(&pool, &d[32], 4); memcpy(&r.scale, &d[36], 4);
    size_t po = 64 + 36 * (size_t)n; if (po + 2 * (size_t)pool != d.size()) return false;
    for (uint32_t i = 0; i < n; i++) { RawGrains::G g; size_t o = 64 + 36 * (size_t)i; memcpy(&g.off, &d[o], 4); memcpy(&g.len, &d[o + 4], 4); memcpy(&g.rpm, &d[o + 8], 4); g.st = d[o + 32]; r.g.push_back(g); }
    r.pool.resize(pool); memcpy(r.pool.data(), &d[po], 2 * (size_t)pool);
    return true;
}

static void GranularChecks(bool preview) {
    const std::string snd = DataDir() + "sounds\\", gpath = snd + "engine\\grains.bin";
    RawGrains raw;
    if (!ReadRawGrains(gpath, raw)) { printf("\n(no data/sounds/engine/grains.bin: granular checks skipped)\n"); return; }
    printf("\n== Granular recorded engine (%s) ==\n", gpath.c_str());
    {
        int on = 0, off = 0; float lo[2] = {1e9f, 1e9f}, hi[2] = {0, 0};
        for (auto& g : raw.g) { (g.st ? on : off)++; lo[g.st] = std::min(lo[g.st], g.rpm); hi[g.st] = std::max(hi[g.st], g.rpm); }
        Bus probe; probe.Init(1, 0, 0, snd.c_str()); int nf = Audio::OfflineStats(probe.s, false).samplesLoaded; probe.Done();
        printf("  table: %zu grains (load %d: %.0f-%.0f rpm, overrun %d: %.0f-%.0f rpm), %d periods each, K = %.0f; synth loaded %d files incl. grains.bin\n",
               raw.g.size(), on, lo[1], hi[1], off, lo[0], hi[0], raw.per, raw.K, nf);
    }
    // source texture reference: click rate inside the raw grains (middle 60% of each, no windowing/OLA)
    double srcClick = 0, srcCrest = 0, outCrest = 0;
    {
        std::vector<float> m(raw.pool.size()); for (size_t i = 0; i < m.size(); i++) m[i] = raw.pool[i] * raw.scale;
        int n = 0; double sec = 0;
        for (auto& g : raw.g) { size_t a = g.off + g.len / 5, b = g.off + g.len * 4 / 5; n += ClickCount(m, a, b, &srcCrest); sec += (double)(b - a) / FS; }
        srcClick = n / sec;
    }
    // 1. steady holds: whoop metric, clicks, level (granular engine vs the procedural synth)
    printf("  steady holds, engine bus, 5 s each (first 0.5 s skipped): envelope modulation 0.5-15 Hz / clicks / level\n");
    // (overrun holds at zero torque: closed throttle -> overrun grains, but no random pop one-shots, which
    // would dominate a 10 ms envelope and say nothing about the grain bed)
    printf("    state   rpm  | granular: depth  rate   peak/med conc | clicks/s | RMS dBFS || synth: depth rate  RMS dBFS\n");
    double worstDepth = 0, worstConc = 0; int whoopFail = 0; double clickMax = 0; uint64_t nanAll = 0, clipAll = 0;
    double cpuSec = 0, cpuAudio = 0;
    for (int over = 0; over < 2; over++) for (double r : {3200.0, 3500.0, 4500.0, 5500.0, 6500.0, 7200.0}) {
        AudioFrame f = BaseFrame(); f.rpm = (float)r;
        if (over) { f.throttle = f.pedal = 0; f.engineTorque = 0; } else { f.throttle = f.pedal = 1; f.engineTorque = (float)TorqueAt(r); f.boost = 1; }
        Bus g; g.Init(1, 0, 0, snd.c_str()); Bus s; s.Init(1, 0, 0);
        auto t0 = std::chrono::high_resolution_clock::now();
        size_t q = Hold(g, f, 5.0);
        cpuSec += std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count(); cpuAudio += 5.0;
        Hold(s, f, 5.0);
        size_t a = q + 24000, e = g.pcm.size() / 2;
        ModResult mg = EnvMod(g.pcm, a, e), ms = EnvMod(s.pcm, a, e);
        std::vector<float> m = Mono(g.pcm); double cl = ClickCount(m, a, e, &outCrest) / ((double)(e - a) / FS);
        if (over == 0 && r == 5500) {   // detector self-test: steps of 1/2 and 1/4 the signal RMS must be caught
            const float st = (float)Rms(g.pcm, a, e);
            std::vector<float> mm = m; for (size_t i = a + 48000; i < e; i++) mm[i] += 0.5f * st;
            for (size_t i = a + 96000; i < e; i++) mm[i] += 0.25f * st;
            printf("    (click detector self-test: steps of 0.5x and 0.25x the RMS injected -> %d found; the 0.5x one must be)\n", ClickCount(mm, a, e) - ClickCount(m, a, e));
        }
        bool whoop = mg.depth >= 0.12 || (mg.peak > 25 && mg.conc > 0.25);
        whoopFail += whoop; worstDepth = std::max(worstDepth, mg.depth); worstConc = std::max(worstConc, mg.conc); clickMax = std::max(clickMax, cl);
        printf("    %-7s %4.0f | %14.3f %5.1f Hz %6.1f %5.2f | %7.1f  | %6.1f   || %.3f %4.1f Hz  %6.1f %s\n", over ? "overrun" : "load", r, mg.depth, mg.rate, mg.peak, mg.conc, cl,
               Db(Rms(g.pcm, a, e)), ms.depth, ms.rate, Db(Rms(s.pcm, a, e)), whoop ? "<- WHOOP" : "");
        g.Done(); s.Done(); nanAll += g.nan; clipAll += g.clipPost;
    }
    printf("  whoop check: worst depth %.3f (target < 0.12), worst concentration %.2f -> %s\n", worstDepth, worstConc, whoopFail ? "FAIL" : "PASS");
    printf("  clicks (|3rd difference| > 10x local RMS): worst steady %.1f /s vs %.1f /s inside the raw grains themselves; max crest %.1f vs %.1f in the raw grains -> %s\n",
           clickMax, srcClick, outCrest, srcCrest,
           clickMax <= srcClick * 1.5 + 1 && outCrest <= srcCrest * 1.2 ? "PASS (no grain-boundary clicks above the recording's own texture)" : "FAIL");
    // 2. pitch tracking: sweeps; the rendered 1.5 and 3rd orders vs the commanded rpm (4096-sample windows)
    for (int over = 0; over < 2; over++) {
        Bus b; b.Init(1, 0, 0, snd.c_str());
        AudioFrame f = BaseFrame();
        const double r0 = over ? 7000 : 3000, r1 = over ? 3200 : 7300;
        if (over) { f.throttle = f.pedal = 0; f.engineTorque = -60; } else { f.throttle = f.pedal = 1; f.engineTorque = 600; f.boost = 1; }
        f.rpm = (float)r0; Hold(b, f, 0.5);
        size_t s0 = b.pcm.size() / 2; std::vector<double> cmd;
        auto t0 = std::chrono::high_resolution_clock::now();
        for (int k = 0; k < 6000; k++) { f.rpm = (float)(r0 + (r1 - r0) * k / 6000.0); cmd.push_back(f.rpm); b.Render(f, SPT); }
        cpuSec += std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count(); cpuAudio += 6.0;
        const size_t s1 = b.pcm.size() / 2;
        double sum15 = 0, max15 = 0, sum3 = 0, max3 = 0; int n = 0, in2 = 0;
        for (size_t w = s0 + 2048; w + 4096 <= s1; w += 2048) {
            double r = cmd[std::min(cmd.size() - 1, (w + 2048 - s0) / SPT)];
            double e15 = r / 40, e3 = r / 20;
            double p15 = PeakFine(b.pcm, w, 4096, e15 * 0.94, e15 * 1.06), p3 = PeakFine(b.pcm, w, 4096, e3 * 0.94, e3 * 1.06);
            double er15 = std::fabs(p15 / e15 - 1), er3 = std::fabs(p3 / e3 - 1);
            sum15 += er15; sum3 += er3; max15 = std::max(max15, er15); max3 = std::max(max3, er3); n++; in2 += std::min(er15, er3) < 0.02;
        }
        printf("  pitch, %s sweep %.0f->%.0f rpm in 6 s: order 1.5 err mean %.2f%% max %.2f%%; order 3 err mean %.2f%% max %.2f%%; windows within 2%%: %d/%d -> %s\n",
               over ? "overrun" : "load", r0, r1, 100 * sum15 / n, 100 * max15, 100 * sum3 / n, 100 * max3, in2, n,
               (sum15 / n < 0.02 || sum3 / n < 0.02) && in2 >= n * 9 / 10 ? "PASS" : "FAIL");
        b.Done(); nanAll += b.nan; clipAll += b.clipPost;
    }
    printf("  CPU (engine bus incl. grains, %0.f s audio): %.3f s -> %.2f%% of one core\n", cpuAudio, cpuSec, 100 * cpuSec / cpuAudio);
    printf("  NaN %llu, clipped after limiter %llu -> %s\n", (unsigned long long)nanAll, (unsigned long long)clipAll, nanAll == 0 && clipAll == 0 ? "PASS" : "FAIL");
    if (!preview) return;

    // 3. preview: a lap-like sequence with the real car physics (pulls through the gears, lifts with pops,
    // braking with blipped downshifts, part-throttle corners), full mix + engine-only
    Car c; c.Init(CarParams(), nullptr); c.Reset({0, 0, 0}, 0);
    CarInput in; AudioFrame fr;
    Bus mix, eng; mix.Init(1, 1, 1, snd.c_str()); eng.Init(1, 0, 0, snd.c_str());
    double rSec = 0; int hold = 0;
    auto kmh = [&]() { return Dot(c.vel, c.Fwd()) * 3.6; };
    auto straight = [&]() { in.steer = Clamp(-c.angVel.y * 0.5 - Dot(c.vel, c.Right()) * 0.02, -0.2, 0.2); };
    auto run = [&](const char* name, double maxT, const std::function<bool(double)>& ctl) {
        double rmin = 1e9, rmax = 0; size_t f0 = mix.pcm.size() / 2; uint64_t pops0 = Audio::OfflineStats(eng.s, false).popsFired;
        for (double t = 0; t < maxT; t += DT) {
            in.shiftUp = in.shiftDown = false;
            if (hold > 0) hold--;
            if (!ctl(t)) break;
            c.Step(in, DT); AudioFrameFromCar(c, in.throttle, fr);
            auto t0 = std::chrono::high_resolution_clock::now();
            mix.Render(fr, SPT);
            rSec += std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
            eng.Render(fr, SPT);
            rmin = std::min(rmin, (double)fr.rpm); rmax = std::max(rmax, (double)fr.rpm);
        }
        printf("    %-34s %5.2f s  rpm %4.0f-%4.0f  gear %d  %3.0f km/h  engine %5.1f dBFS  pops %llu\n", name, (mix.pcm.size() / 2 - f0) / (double)FS, rmin, rmax, c.gear, kmh(),
               Db(Rms(eng.pcm, f0, eng.pcm.size() / 2)), (unsigned long long)(Audio::OfflineStats(eng.s, false).popsFired - pops0));
    };
    auto upAt = [&](double r, int maxG) { if (hold == 0 && c.tel.rpm > r && c.gear < maxG && c.gear > 0) { in.shiftUp = true; hold = 150; } };
    auto brakeTo = [&](const char* name, double v, int minG) {
        run(name, 8, [&](double) { in.throttle = 0; in.brake = 0.9; in.steer = Clamp(-c.angVel.y * 0.5, -0.1, 0.1);
            if (hold == 0 && c.gear > minG && c.tel.rpm < 5400) { in.shiftDown = true; hold = 450; }
            return kmh() > v; });
        in.brake = 0;
    };
    printf("  preview (lap-like sequence, real car physics):\n");
    run("idle", 1.0, [&](double) { in.throttle = 0; return true; });
    run("launch, pull 1->4", 20, [&](double) { in.throttle = 1; straight(); upAt(6900, 4); return !(c.gear == 4 && c.tel.rpm > 6850); });
    run("lift (overrun pops)", 0.7, [&](double) { in.throttle = 0; straight(); return true; });
    brakeTo("brake, blipped downshifts to 2nd", 95, 2);
    run("corner, part throttle 35%", 1.5, [&](double) { in.throttle = 0.35; straight(); return true; });
    run("corner exit 60%", 0.8, [&](double) { in.throttle = 0.6; straight(); return true; });
    run("pull 2->5", 25, [&](double) { in.throttle = 1; straight(); upAt(6900, 5); return !(c.gear == 5 && c.tel.rpm > 6700); });
    run("lift (overrun pops)", 0.6, [&](double) { in.throttle = 0; straight(); return true; });
    brakeTo("brake, downshifts to 3rd", 130, 3);
    run("corner, part throttle 40%", 1.2, [&](double) { in.throttle = 0.4; straight(); return true; });
    run("pull 3->4", 15, [&](double) { in.throttle = 1; straight(); upAt(6900, 4); return !(c.gear == 4 && c.tel.rpm > 6800); });
    run("lift and coast (crackle)", 1.6, [&](double) { in.throttle = 0; straight(); return true; });
    brakeTo("brake, downshifts to 2nd", 70, 2);
    run("roll off throttle", 1.5, [&](double) { in.throttle = 0; in.brake = 0.2; straight(); return true; });
    const double sec = mix.pcm.size() / 2.0 / FS;
    printf("    full-mix render CPU %.2f%% of one core; mix NaN %llu, clipped after limiter %llu\n", 100 * rSec / sec,
           (unsigned long long)Audio::OfflineStats(mix.s, false).nanCount, (unsigned long long)Audio::OfflineStats(mix.s, false).clipPost);
    const std::string p1 = snd + "engine\\preview_granular.wav", p2 = snd + "engine\\preview_granular_engine.wav";
    printf("    wrote %s (full mix, %.1f s): %s\n", p1.c_str(), sec, WriteWav(p1.c_str(), mix.pcm) ? "ok" : "FAILED");
    printf("    wrote %s (engine bus only): %s\n", p2.c_str(), WriteWav(p2.c_str(), eng.pcm) ? "ok" : "FAILED");
    mix.Done(); eng.Done();
}

static int DeviceTest() {
    Audio a;
    a.Shutdown();                         // before Init: must be safe
    AudioSettings s; s.master = 0;        // silent
    a.SetSettings(s);
    AudioFrame f; f.rpm = 1500; f.idleRpm = 1500;
    a.Push(f);
    bool ok = a.Init();
    printf("device: Init() -> %s (Running %d)\n", ok ? "opened default playback device" : "no device / failed (staying silent)", (int)a.Running());
    for (int i = 0; i < 500; i++) { a.Push(f); std::this_thread::sleep_for(std::chrono::milliseconds(1)); }
    a.Shutdown(); a.Shutdown();
    printf("device: Shutdown twice OK\n");
    return 0;
}

int main(int argc, char** argv) {
    std::string wav = "build\\audio_test.wav";
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "-device")) return DeviceTest();
        if (!strcmp(argv[i], "-noise")) { NoiseChecks(); RealSetChecks(); return 0; }
        if (!strcmp(argv[i], "-wind")) { WindChecks(); return 0; }
        if (!strcmp(argv[i], "-eq")) { EqChecks(); return 0; }
        if (!strcmp(argv[i], "-skid")) { SkidStopChecks(); return 0; }
        if (!strcmp(argv[i], "-granular")) { GranularChecks(true); return 0; }   // + writes the preview WAVs
        if (!strcmp(argv[i], "-wav") && i + 1 < argc) wav = argv[++i];
    }
    printf("APEXSIM audio test - procedural synth, %d Hz stereo, 48 samples per 1 ms physics tick\n", FS);
    Session S;
    Drive(S);
    double audioSec = (double)S.mix.pcm.size() / 2 / FS;
    printf("\n== Scripted drive (real car physics), %.1f s ==\n", audioSec);
    printf("  %-38s %5s | mix peak  RMS   | eng RMS tyre RMS amb RMS | clip pre/post NaN | notes\n", "segment", "dur");
    for (auto& g : S.segs) {
        if (g.f1 <= g.f0) continue;
        double rmin = 1e9, rmax = 0, rho = 0; int abs = 0, lim = 0, n = 0;
        for (size_t t = g.t0; t < g.t1; t++) { auto& L = S.log[t]; rmin = std::min(rmin, (double)L.rpm); rmax = std::max(rmax, (double)L.rpm); rho = std::max(rho, (double)L.rhoMax); abs += L.abs; lim += L.lim; n++; }
        printf("  %-38s %5.2f | %5.1f %6.1f | %6.1f  %6.1f  %6.1f | %4llu/%llu %llu | rpm %4.0f-%4.0f, rho max %.2f, ABS %2.0f%%, limiter %2.0f%%, %3.0f->%3.0f km/h\n",
               g.name.c_str(), (g.f1 - g.f0) / (double)FS, Db(Peak(S.mix.pcm, g.f0, g.f1)), Db(Rms(S.mix.pcm, g.f0, g.f1)),
               Db(Rms(S.eng.pcm, g.f0, g.f1)), Db(Rms(S.tyr.pcm, g.f0, g.f1)), Db(Rms(S.amb.pcm, g.f0, g.f1)),
               (unsigned long long)g.st.clipPre, (unsigned long long)g.st.clipPost, (unsigned long long)g.st.nanCount,
               rmin, rmax, rho, 100.0 * abs / std::max(1, n), 100.0 * lim / std::max(1, n), S.log[g.t0].kmh, S.log[g.t1 - 1].kmh);
    }
    // skidpad: tyre level vs rho from the real car (100 ms windows)
    for (auto& g : S.segs) if (g.name.rfind("skidpad", 0) == 0) {
        printf("  skidpad tyre bus vs real rho (0.1 s windows, every ~1 s):\n");
        for (size_t t = g.t0; t + 100 <= g.t1; t += 1000) {
            double rho = 0; for (size_t k = t; k < t + 100; k++) rho += S.log[k].rhoMax; rho /= 100;
            printf("    t %5.1f s  rho %.2f  tyre RMS %6.1f dBFS\n", (t - g.t0) / 1000.0, rho, Db(Rms(S.tyr.pcm, t * SPT, (t + 100) * SPT)));
        }
        size_t t = g.t1 - 100; double rho = 0; for (size_t k = t; k < g.t1; k++) rho += S.log[k].rhoMax; rho /= 100;
        printf("    end        rho %.2f  tyre RMS %6.1f dBFS\n", rho, Db(Rms(S.tyr.pcm, t * SPT, g.t1 * SPT)));
    }
    // paused fade: last 0.3 s of the pause segment
    for (auto& g : S.segs) if (g.name.rfind("paused", 0) == 0) {
        size_t a = g.f1 - 14400;
        printf("  paused, last 0.3 s: engine %.1f dBFS, tyres %.1f dBFS, ambient %.1f dBFS\n", Db(Rms(S.eng.pcm, a, g.f1)), Db(Rms(S.tyr.pcm, a, g.f1)), Db(Rms(S.amb.pcm, a, g.f1)));
    }
    double rtf = S.renderSec / audioSec;
    printf("  perf (full mix synth): %.3f s CPU for %.1f s audio -> %.2f%% of one core (realtime factor %.0fx)\n", S.renderSec, audioSec, rtf * 100, 1 / rtf);
    S.mix.Done(); S.tyr.Done(); S.amb.Done();
    printf("  totals: mix NaN %llu, clip after limiter %llu\n", (unsigned long long)S.mix.nan, (unsigned long long)S.mix.clipPost);
    if (WriteWav(wav.c_str(), S.mix.pcm)) printf("  wrote %s\n", wav.c_str()); else printf("  could not write %s\n", wav.c_str());

    EngineOrders(S);
    S.eng.Done();
    TyreChecks();
    SkidStopChecks();
    AmbientChecks();
    WindChecks();
    Robustness();
    EqChecks();
    SampleChecks();
    NoiseChecks();
    RealSetChecks();
    GranularChecks(false);
    return 0;
}
