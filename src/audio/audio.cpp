// APEXSIM procedural audio. Device I/O: miniaudio release tag 0.11.25 (third_party/miniaudio, compiled
// in miniaudio_impl.cpp). Everything else is synthesised here, unless optional local recordings exist in
// data/sounds (loaded at Init, never in the callback): the granular engine (engine/grains.bin, see
// GrainBank), legacy engine loops, pop one-shots, tyre/road/wind loops.
//
// Structure: the synth renders in fixed 32-sample blocks. Once per block ("control rate", 1.5 kHz) it
// reads the latest AudioFrame, smooths every continuous parameter (one-pole) and detects events from
// counter/flag changes; per sample it ramps those parameters linearly across the block so nothing
// zippers even though the frame only changes once per device buffer (~10 ms). Oscillators only ever
// accumulate phase. Three groups (engine / tyres / ambient) are summed, DC-blocked, equalised (31-band
// graphic EQ, graphic_eq.h; bypassed when flat) and peak-limited.
#include "audio.h"
#include <cmath>
#include <cstring>
#include <new>
#include <cstdio>
#include <vector>
#include <string>
#include <algorithm>
#include <filesystem>
#include <xmmintrin.h>
#include "../core/ini.h"
#include "graphic_eq.h"

#define MA_NO_DECODING          // keep identical to miniaudio_impl.cpp
#define MA_NO_ENCODING
#define MA_NO_RESOURCE_MANAGER
#define MA_NO_NODE_GRAPH
#define MA_NO_ENGINE
#define MA_NO_GENERATION
#define MA_NO_WAV
#define MA_NO_FLAC
#define MA_NO_MP3
#define MA_ENABLE_ONLY_SPECIFIC_BACKENDS
#define MA_ENABLE_WASAPI
#define MA_ENABLE_DSOUND
#define MA_ENABLE_WINMM
#pragma warning(push, 0)
#include "../../third_party/miniaudio/miniaudio.h"
#pragma warning(pop)

namespace {
constexpr float kPiF = 3.14159265f;
constexpr int kBlock = 32, kTab = 4096;
enum { S_ASPHALT = 0, S_KERB = 1, S_GRASS = 2, S_GRAVEL = 3, S_DIRT = 4 }; // = track.h Surface

inline float Clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
inline float SStep(float e0, float e1, float x) { float t = Clampf((x - e0) / (e1 - e0), 0.f, 1.f); return t * t * (3 - 2 * t); }
inline float Sat(float x) { x = Clampf(x, -3.f, 3.f); return x * (27 + x * x) / (27 + 9 * x * x); } // tanh-like, |y| <= 1
inline float Wrap(float p) { return p >= 1.f ? p - (float)(int)p : p; }                          // phase >= 0
inline float Fin(float x, float lo, float hi) { return std::isfinite(x) ? Clampf(x, lo, hi) : 0.f; } // sanitise inputs

struct Rng {
    uint32_t s;
    float U() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return (float)(s >> 8) * (1.f / 16777216.f); }
    float N() { return U() * 2 - 1; }   // white, RMS 0.577
};

// Cytomic trapezoidal state-variable filter: stays stable while its cutoff moves every block.
struct SVF {
    float ic1 = 0, ic2 = 0, a1 = 1, a2 = 0, a3 = 0, k = 1, lp = 0, bp = 0;
    void Set(float fc, float q, float fs) {
        fc = Clampf(fc, 5.f, fs * 0.45f);
        float g = std::tan(kPiF * fc / fs); k = 1 / q;
        a1 = 1 / (1 + g * (g + k)); a2 = g * a1; a3 = g * a2;
    }
    void Tick(float v0) {
        float v3 = v0 - ic2, v1 = a1 * ic1 + a2 * v3, v2 = ic2 + a2 * ic1 + a3 * v3;
        ic1 = 2 * v1 - ic1; ic2 = 2 * v2 - ic2; lp = v2; bp = v1;
    }
    float Band(float x) { Tick(x); return k * bp; }   // unity gain at fc
    float Low(float x) { Tick(x); return lp; }
    float High(float x) { Tick(x); return x - k * bp - lp; }
};
struct OnePole {
    float y = 0, a = 1;
    void Set(float fc, float fs) { a = 1 - std::exp(-2 * kPiF * fc / fs); }
    float Tick(float x) { y += (x - y) * a; return y; }
};
// Control-rate one-pole smoothing + per-sample linear ramp across the block.
struct Param {
    float s = 0, v = 0, d = 0;
    void Go(float target, float coef) { s += (target - s) * coef; d = (s - v) * (1.f / kBlock); }
    float Next() { v += d; return v; }
    bool Quiet() const { return s < 1e-6f && v < 1e-6f; }
};
// A decaying noise burst used to excite resonant filters (pops, knocks, clunks, clicks).
struct Burst {
    float env = 0, amp = 0, dec = 0, delay = 0;
    void Fire(float a, float tau, float fs, float del = 0) { amp = a; env = 1; dec = std::exp(-1 / (fs * tau)); delay = del; }
    float Tick(float n, float dt) {
        if (delay > 0) { delay -= dt; return 0; }
        float y = n * env * amp; env *= dec; return y;
    }
    bool Live() const { return env > 1e-4f || delay > 0; }
};

// Engine harmonics, as multiples k of the 4-stroke cycle rate (rpm/120): order = k/2. An I6 fires 3x
// per crank rev, so k = 6 (order 3) dominates; k = 3 (order 1.5) comes from cylinder-to-cylinder
// imbalance (the two 3-cylinder exhaust groups), then 4.5 / 6 / 9 ... Two timbres: on load (bright,
// full) and overrun (thin, hollow: firing order weak, half orders relatively strong).
constexpr int kNH = 20;
constexpr float kHk[kNH]  = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 14, 15, 18, 21, 24, 27, 30, 36};
constexpr float kHaL[kNH] = {.04f, .07f, .30f, .05f, .05f, 1.f, .05f, .05f, .32f, .04f, .04f, .50f, .05f, .18f, .28f, .10f, .16f, .06f, .08f, .05f};
constexpr float kHaO[kNH] = {.05f, .07f, .32f, .04f, .04f, .45f, .04f, .04f, .16f, .03f, .03f, .14f, .02f, .05f, .06f, .02f, .03f, .01f, .01f, .005f};
constexpr float kCylVar[6] = {1.00f, 0.90f, 1.07f, 0.94f, 1.04f, 0.88f}; // per-cylinder pulse strength
constexpr int kGearTeeth[7] = {0, 15, 18, 20, 22, 24, 26};               // input-gear teeth per gear (whine)

// ---------------- optional recordings (data/sounds) ----------------
// A loop resampled to the output rate at load time, padded by one sample before and two after so the
// 4-point Hermite read never needs a modulo in the callback.
struct Loop {
    std::vector<float> l, r;    // padded: [0] = x[n-1], [1..n] = x[0..n-1], [n+1] = x[0], [n+2] = x[1]
    size_t n = 0; float base = 1, gain = 1; bool stereo = false;
    static float At(const float* p, float t) {   // p[0..3] = x[i-1..i+2]
        float c1 = 0.5f * (p[2] - p[0]), c2 = p[0] - 2.5f * p[1] + 2 * p[2] - 0.5f * p[3], c3 = 0.5f * (p[3] - p[0]) + 1.5f * (p[1] - p[2]);
        return ((c3 * t + c2) * t + c1) * t + p[1];
    }
    float L(double pos) const { size_t i = (size_t)pos; return At(&l[i], (float)(pos - (double)i)); }
    float R(double pos) const { size_t i = (size_t)pos; return At(stereo ? &r[i] : &l[i], (float)(pos - (double)i)); }
    void Adv(double& pos, double inc) const { pos += inc; while (pos >= (double)n) pos -= (double)n; }
    double Off(double pos, double frac) const { pos += frac * (double)n; return pos >= (double)n ? pos - (double)n : pos; }
};
constexpr int kMaxLoops = 32;
// Reference pitches the override samples are assumed to be recorded at (playback rate = synth value / ref).
constexpr float kRefSqueal = 950, kRefScrub = 380, kRefRoad = 136, kRefKerb = 50, kRefWind = 700;

// Granular recorded engine (engine/grains.bin, made by tools/audioextract/grains.mjs). Every grain is
// `per` periods of the tracked engine order (K rpm per Hz; 9 periods of the 1.5 order = 3 engine cycles),
// starts on an engine-cycle start and is level-normalised per state (on load / overrun). The player
// overlap-adds Hann-windowed grains pitch-synchronously: one output phase (in periods) drives every voice,
// so overlapping grains from different moments stay aligned period by period at any rpm.
struct GrainBank {
    struct G { uint32_t off, len; float rpm, gain; uint8_t st; };
    std::vector<int16_t> pool;          // mono, zero gaps between grains (Hermite reads never leave a gap)
    std::vector<G> g;                   // sorted by state then rpm
    std::vector<float> rpms[2];         // per state (0 overrun, 1 load): grain rpms, ascending
    int first[2] = {0, 0};              // index of each state's first grain in g
    float K = 40, lo = 0, hi = 0;       // rpm per Hz of the tracked order; load-set rpm coverage
    int per = 9, hop = 3;
    float gain = 1, lowpass = 0;        // level so the loudest state matches the synth; engine.ini [grains]
    float subGain = 0.5f;               // overrun/load level ratio: load grains standing in for overrun
    bool Ok() const { return !g.empty() && !rpms[1].empty(); }
};
// Loads + validates grains.bin (any inconsistency = not used). Allocation/IO only here (load time).
bool LoadGrains(const std::string& path, float fs, GrainBank& b) {
    FILE* f = fopen(path.c_str(), "rb");
    if (!f) return false;
    fseek(f, 0, SEEK_END); long sz = ftell(f); fseek(f, 0, SEEK_SET);
    if (sz < 64 || sz > (512l << 20)) { fclose(f); return false; }
    std::vector<uint8_t> d((size_t)sz);
    size_t got = fread(d.data(), 1, d.size(), f); fclose(f);
    if (got != d.size() || memcmp(d.data(), "APXGRN01", 8)) return false;
    auto u32 = [&](size_t o) { uint32_t v; memcpy(&v, &d[o], 4); return v; };
    auto f32 = [&](size_t o) { float v; memcpy(&v, &d[o], 4); return v; };
    const uint32_t ver = u32(8), rate = u32(12), per = u32(16), hop = u32(20), n = u32(28), pool = u32(32);
    const float K = f32(24), scale = f32(36);
    const size_t rec = 36, recs = 64, pOff = recs + rec * (size_t)n;
    // the grains are stored at the device rate (48 kHz); any other rate would need resampling: skip
    if (ver != 1 || per < 2 || per > 64 || hop < 1 || hop >= per || !(K > 1 && K < 1000) || n == 0 || n > 200000 ||
        std::fabs((float)rate - fs) > 1 || pOff + 2 * (size_t)pool != d.size()) return false;
    b.pool.resize(pool); memcpy(b.pool.data(), &d[pOff], 2 * (size_t)pool);
    b.g.clear(); b.g.reserve(n);
    double eOn = 0, nOn = 0, eOff = 0, nOff = 0;
    for (uint32_t i = 0; i < n; i++) {
        const size_t o = recs + rec * i;
        GrainBank::G g{u32(o), u32(o + 4), f32(o + 8), f32(o + 12) * scale, d[o + 32]};
        if (g.len < 16 || (size_t)g.off < 2 || (size_t)g.off + g.len + 2 > pool || !(g.rpm > 500 && g.rpm < 20000) ||
            !(g.gain > 0 && g.gain < 1) || g.st > 1) continue;
        // the stored rpm must match the length: rpm = K * per * rate / len (else the alignment breaks)
        if (std::fabs(K * per * (float)rate / (float)g.len / g.rpm - 1) > 0.01f) continue;
        double e = 0; for (uint32_t j = 0; j < g.len; j++) { double v = b.pool[g.off + j] * (double)g.gain; e += v * v; }
        (g.st ? eOn : eOff) += e; (g.st ? nOn : nOff) += g.len;
        b.g.push_back(g);
    }
    std::sort(b.g.begin(), b.g.end(), [](const GrainBank::G& x, const GrainBank::G& y) { return x.st != y.st ? x.st < y.st : x.rpm < y.rpm; });
    for (int s = 0; s < 2; s++) b.rpms[s].clear();
    for (size_t i = 0; i < b.g.size(); i++) { int s = b.g[i].st; if (b.rpms[s].empty()) b.first[s] = (int)i; b.rpms[s].push_back(b.g[i].rpm); }
    if (b.rpms[1].size() < 8) { b.g.clear(); return false; }
    b.K = K; b.per = (int)per; b.hop = (int)hop; b.lo = b.rpms[1].front(); b.hi = b.rpms[1].back();
    // loudest state's grain RMS -> 0.2 (= the synth engine's full-load level; the power-normalised overlap-add
    // keeps a single grain's level); the overrun set keeps its recorded level relative to it
    const double rOn = nOn > 0 ? std::sqrt(eOn / nOn) : 0, rOff = nOff > 0 ? std::sqrt(eOff / nOff) : 0;
    const double mx = std::max(rOn, rOff);
    b.gain = mx > 1e-9 ? (float)(0.2 / mx) : 0;
    b.subGain = rOn > 1e-9 && rOff > 1e-9 ? (float)std::min(1.0, rOff / rOn) : 0.5f;
    return b.gain > 0;
}

struct SoundBank {
    std::vector<Loop> on, off;     // engine loops, sorted by base rpm
    std::vector<Loop> pops;        // engine/pops/*.wav one-shots
    Loop limiter, squeal, scrub, road, kerb, wind;
    GrainBank grains;              // engine/grains.bin: takes over from the loops when present
    bool cabin = false;            // engine.ini [engine] cabin=1: apply the cabin muffling to the recordings
    float lowpass = 2500;          // engine.ini [engine] lowpass (Hz, 0 = off) when cabin=0
    int count = 0;
    bool Grains() const { return grains.Ok(); }
    bool Engine() const { return !Grains() && (!on.empty() || !off.empty()); }   // loop engine
    bool Recorded() const { return Grains() || Engine(); }
};

// Tiny WAV reader: PCM 8/16/24/32-bit int or 32/64-bit float, any channel count (first two kept), any rate
// (linear-resampled to fs with wrap-around so the loop stays seamless).
bool LoadWav(const std::string& path, float fs, Loop& out) {
    FILE* f = fopen(path.c_str(), "rb");
    if (!f) return false;
    fseek(f, 0, SEEK_END); long sz = ftell(f); fseek(f, 0, SEEK_SET);
    if (sz < 44 || sz > (256l << 20)) { fclose(f); return false; }
    std::vector<uint8_t> d((size_t)sz);
    size_t got = fread(d.data(), 1, d.size(), f); fclose(f);
    if (got != d.size() || memcmp(&d[0], "RIFF", 4) || memcmp(&d[8], "WAVE", 4)) return false;
    auto u16 = [&](size_t o) { return (uint32_t)d[o] | ((uint32_t)d[o + 1] << 8); };
    auto u32 = [&](size_t o) { return u16(o) | (u16(o + 2) << 16); };
    uint32_t tag = 0, ch = 0, rate = 0, bits = 0; size_t data = 0, dataN = 0;
    for (size_t o = 12; o + 8 <= d.size();) {
        size_t body = o + 8, len = u32(o + 4);
        if (body + len > d.size()) len = d.size() - body;     // tolerate a truncated last chunk
        if (!memcmp(&d[o], "fmt ", 4) && len >= 16) {
            tag = u16(body); ch = u16(body + 2); rate = u32(body + 4); bits = u16(body + 14);
            if (tag == 0xFFFE && len >= 26) tag = u16(body + 24);   // WAVE_FORMAT_EXTENSIBLE sub-format
        } else if (!memcmp(&d[o], "data", 4)) { data = body; dataN = len; }
        o = body + len + (len & 1);
    }
    bool okFmt = (tag == 1 && (bits == 8 || bits == 16 || bits == 24 || bits == 32)) || (tag == 3 && (bits == 32 || bits == 64));
    if (!okFmt || !data || ch < 1 || rate < 4000 || rate > 384000) return false;
    const size_t bps = bits / 8, frames = dataN / (bps * ch);
    if (frames < 64) return false;
    std::vector<float> sl(frames), sr(frames);
    for (size_t i = 0; i < frames; i++) for (uint32_t c = 0; c < 2 && c < ch; c++) {
        const uint8_t* p = &d[data + (i * ch + c) * bps];
        float v;
        if (tag == 3) { if (bits == 32) { float x; memcpy(&x, p, 4); v = x; } else { double x; memcpy(&x, p, 8); v = (float)x; } }
        else if (bits == 8) v = ((int)p[0] - 128) / 128.f;
        else if (bits == 16) v = (int16_t)(p[0] | (p[1] << 8)) / 32768.f;
        else if (bits == 24) v = (float)((int32_t)(((uint32_t)p[0] << 8) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 24)) >> 8) / 8388608.f;
        else { int32_t x; memcpy(&x, p, 4); v = (float)x / 2147483648.f; }
        if (!std::isfinite(v)) v = 0;
        (c == 0 ? sl : sr)[i] = v;
    }
    out.stereo = ch >= 2;
    const size_t n = (size_t)std::llround((double)frames * fs / rate);
    if (n < 64) return false;
    out.n = n; out.l.assign(n + 3, 0); if (out.stereo) out.r.assign(n + 3, 0);
    const double step = (double)frames / (double)n;
    for (size_t j = 0; j < n; j++) {
        double x = j * step; size_t i = (size_t)x; float t = (float)(x - (double)i); size_t i1 = (i + 1) % frames;
        out.l[j + 1] = sl[i] + (sl[i1] - sl[i]) * t;
        if (out.stereo) out.r[j + 1] = sr[i] + (sr[i1] - sr[i]) * t;
    }
    for (auto* v : {&out.l, &out.r}) if (!v->empty()) { (*v)[0] = (*v)[n]; (*v)[n + 1] = (*v)[1]; (*v)[n + 2] = (*v)[2]; }
    return true;
}
float LoopRms(const Loop& l) {
    double s = 0; for (size_t i = 1; i <= l.n; i++) { s += (double)l.l[i] * l.l[i]; if (l.stereo) s += (double)l.r[i] * l.r[i]; }
    return (float)std::sqrt(s / (double)(l.n * (l.stereo ? 2 : 1)));
}

// Loads whatever exists under dir (engine/, tyres/, road/). Returns nullptr when nothing usable is there.
SoundBank* LoadBank(std::string dir, float fs) {
    namespace fsys = std::filesystem;
    if (dir.empty()) return nullptr;
    if (dir.back() != '\\' && dir.back() != '/') dir += '\\';
    SoundBank* b = new (std::nothrow) SoundBank;
    if (!b) return nullptr;
    try {
        std::error_code ec;
        // engine: on_<rpm>.wav / off_<rpm>.wav / idle.wav / limiter.wav, engine.ini [<file stem>] rpm, gain
        const std::string ed = dir + "engine\\";
        if (fsys::is_directory(ed, ec)) {
            Ini ini; ini.Load(ed + "engine.ini");
            // per-file keys: section "<stem>" or "<stem>.wav"; base rpm as "rpm" or "baseRpm"
            auto key = [&](const std::string& stem, const char* k, const char* alt, double def) {
                for (const std::string& sec : {stem, stem + ".wav"}) {
                    if (ini.Has(sec, k)) return ini.Get(sec, k, def);
                    if (alt && ini.Has(sec, alt)) return ini.Get(sec, alt, def);
                }
                return def;
            };
            for (const auto& e : fsys::directory_iterator(ed, ec)) {   // not recursive: pops/ is read below
                std::string ext = e.path().extension().string(), stem = e.path().stem().string();
                for (auto& c : ext) c = (char)tolower((unsigned char)c);
                for (auto& c : stem) c = (char)tolower((unsigned char)c);
                if (ext != ".wav") continue;
                bool isOn = stem.rfind("on_", 0) == 0, isOff = stem.rfind("off_", 0) == 0;
                bool isIdle = stem == "idle", isLim = stem == "limiter";
                if (!isOn && !isOff && !isIdle && !isLim) continue;
                double def = isIdle ? 1500 : isLim ? 7400 : atof(stem.c_str() + (isOn ? 3 : 4));
                Loop l;
                if (!LoadWav(e.path().string(), fs, l)) continue;
                l.base = (float)key(stem, "rpm", "baseRpm", def); l.gain = (float)key(stem, "gain", nullptr, 1.0);
                if (!(l.base > 100 && l.base < 30000)) continue;
                if (isLim) b->limiter = std::move(l);
                else if (isIdle) { b->on.push_back(l); b->off.push_back(std::move(l)); }  // idle anchors both sets
                else (isOn ? b->on : b->off).push_back(std::move(l));
                b->count++;
            }
            for (auto* v : {&b->on, &b->off}) {
                std::sort(v->begin(), v->end(), [](const Loop& x, const Loop& y) { return x.base < y.base; });
                if (v->size() > (size_t)kMaxLoops) v->resize(kMaxLoops);
            }
            // one scale for the whole set (keeps the recordings' own on/off/rpm level differences):
            // loudest loop -> the synth engine's full-load level
            float mx = 0;
            for (auto* v : {&b->on, &b->off}) for (auto& l : *v) mx = std::max(mx, LoopRms(l));
            if (b->limiter.n) mx = std::max(mx, LoopRms(b->limiter));
            float k = mx > 1e-6f ? 0.2f / mx * (float)ini.Get("engine", "gain", 1.0) : 0;
            for (auto* v : {&b->on, &b->off}) for (auto& l : *v) l.gain *= k;
            b->limiter.gain *= k;
            b->cabin = ini.Get("engine", "cabin", 0.0) != 0;
            // on-board recordings carry wind/tyre/road hiss: low-pass them (interior view) unless told not to
            b->lowpass = (float)ini.Get("engine", "lowpass", 2500.0);
            // engine/pops/*.wav: one-shot overrun pops, peak-normalised so the loudest procedural pop level
            // maps to the same peak; ini [pops] gain
            std::vector<std::string> pf;
            for (const auto& e : fsys::directory_iterator(ed + "pops\\", ec)) {
                std::string ext = e.path().extension().string();
                for (auto& c : ext) c = (char)tolower((unsigned char)c);
                if (ext == ".wav") pf.push_back(e.path().string());
            }
            std::sort(pf.begin(), pf.end());
            const float pg = (float)ini.Get("pops", "gain", 1.0);
            for (auto& p : pf) {
                if (b->pops.size() >= 16) break;
                Loop l;
                if (!LoadWav(p, fs, l)) continue;
                float pk = 0; for (size_t i = 1; i <= l.n; i++) pk = std::max(pk, std::fabs(l.l[i]));
                if (pk < 1e-5f) continue;
                l.gain = 0.3f / pk * pg;
                b->pops.push_back(std::move(l)); b->count++;
            }
            // granular engine: replaces the loops; ini [grains] gain (on top of [engine] gain), lowpass
            // (Hz, default 0 = none: the extractor already gated the hiss, the deep tones stay as recorded)
            if (LoadGrains(ed + "grains.bin", fs, b->grains)) {
                b->grains.gain *= (float)(ini.Get("grains", "gain", 1.0) * ini.Get("engine", "gain", 1.0));
                b->grains.lowpass = (float)ini.Get("grains", "lowpass", 0.0);
                b->count++;
            }
        }
        // single-file overrides, RMS-normalised to the synth layer they replace; <folder>.ini [<stem>] gain
        auto one = [&](const char* sub, const char* name, Loop& l, float rms) {
            Ini ini; ini.Load(dir + sub + "\\" + sub + ".ini");
            if (!LoadWav(dir + sub + "\\" + name + ".wav", fs, l)) { l = Loop(); return; }
            float r = LoopRms(l);
            l.gain = r > 1e-6f ? rms / r * (float)ini.Get(name, "gain", 1.0) : 0;
            b->count++;
        };
        one("tyres", "squeal", b->squeal, 0.65f); one("tyres", "scrub", b->scrub, 0.8f);
        one("road", "road", b->road, 1.0f); one("road", "kerb", b->kerb, 0.7f); one("road", "wind", b->wind, 1.0f);
    } catch (...) { delete b; return nullptr; }
    if (!b->count) { delete b; return nullptr; }
    return b;
}
}

class AudioSynth {
public:
    explicit AudioSynth(int rate);
    ~AudioSynth() { delete bank; }
    void Render(const AudioFrame& f, const AudioSettings& s, float* out, int n);
    void LoadSounds(const char* dir) {   // load time only (file I/O + allocation)
        delete bank; bank = LoadBank(dir ? dir : "", fs); BindBank();
    }
    int Loaded() const { return bank ? bank->count : 0; }
    void SetWindOnly(bool b) { windOnly = b; }
    int EqActive() const { return eq.ActiveBands(); }
    AudioStats stats;
private:
    void BindBank() {   // decorrelate the per-wheel / per-channel read positions
        for (auto& s : gv) for (auto& v : s) v.gi = -1;
        gPhase = gNext = 0; gHistN[0] = gHistN[1] = 0;
        if (!bank) return;
        const float lpHz = bank->Grains() ? bank->grains.lowpass : bank->lowpass;
        float lp = lpHz > 100 ? lpHz : fs * 0.45f;
        gSubLP.Set(1800, fs);   // load grains standing in for missing overrun grains: duller
        recLPL.Set(lp, 0.6f, fs); recLPR.Set(lp, 0.6f, fs); recLP1L.Set(lp * 1.3f, fs); recLP1R.Set(lp * 1.3f, fs);
        for (int i = 0; i < 4; i++) {
            if (bank->squeal.n) sqPos[i] = bank->squeal.Off(0, 0.23 * i);
            if (bank->scrub.n) scPos[i] = bank->scrub.Off(0, 0.31 * i);
        }
    }
    void Block(const AudioFrame& f, const AudioSettings& st);
    void Control(const AudioFrame& f);
    void Engine(float& L, float& R);
    void Tyres(float& L, float& R);
    void Ambient(float& L, float& R);
    void WindVoice(float& l, float& r, float nl, float nr, float wi);
    float C(float tau) const { return 1 - std::exp(-dtB / tau); }     // control-rate one-pole coefficient
    float NG(float bw) const { return 1.7f * std::sqrt(0.5f * fs / std::fmax(bw, 1.f)); } // noise band -> ~unit RMS
    float Sin(float ph) const { float x = ph * kTab; int i = (int)x; float fr = x - (float)i; i &= kTab - 1; return tab[i] + (tab[i + 1] - tab[i]) * fr; }
    // Every pop/crackle/bark trigger lands here. With recorded pops: a random one-shot (never the same one
    // twice in a row, slight pitch spread), rate-limited so bursts don't pile up into a machine-gun.
    void Pop(float amp, float tau, float delay = 0) {
        if (bank && !bank->pops.empty()) {
            if (popCool > 0) return;
            for (auto& v : popV) if (v.idx < 0) {
                int n = (int)bank->pops.size(), k = (int)(rng.U() * n) % n;
                if (n > 1 && k == lastPop) k = (k + 1) % n;
                v.idx = lastPop = k; v.pos = 0; v.amp = amp; v.inc = 0.94 + 0.12 * rng.U(); v.delay = delay; stats.popsFired++;
                popCool = 0.12f;   // a pop file is ~0.25 s: closer triggers smear into a rattle
                return;
            }
            return;
        }
        for (auto& p : pops) if (!p.Live()) { p.Fire(amp, tau, fs, delay); stats.popsFired++; return; }
    }

    int rate;
    float fs, dt, dtB;
    float tab[kTab + 1];
    float buf[kBlock * 2] = {};
    int bufPos = kBlock;
    bool started = false, needReset = false;
    Rng rng{0x9E3779B9u};
    // group / master
    Param gE, gT, gA, pause, gPre;
    geq::GraphicEq eq;
    double eqZero[geq::kBands] = {};
    float roadMul = 1, windMul = 1;   // player levels of road roar / wind inside the ambient group
    float dcL = 0, dcR = 0, dcxL = 0, dcxR = 0, limEnv = 0, limRel = 0, dcA = 0;
    // ---- engine ----
    Param rpm, load, eGain, drive, rasp, intake, turboAmt, turboF, bovAmt;
    float phase = 0, hA[kNH] = {}, hJit[kNH], hOff[kNH], cyl[6];
    float turb = 0, limHold = 0, limPh = 0, pedalPk = 0, liftRecent = 0, bovEnv = 0, bovF = 20, bovPh = 0, bovCool = 0;
    float over = 0, phT = 0, overS = 0;
    bool prevCut = false, prevShiftUp = false, lastShiftUp = true;
    SVF raspBP, intakeBP, cabinLP, boom1, boom2, popThump, turboBP, bovHi, bovLo;
    OnePole turboLP, cabin2;
    Burst pops[6];
    // ---- tyres ----
    struct Tyre {
        Param hiss, scrub, squeal, off, f0, harsh;
        SVF hissHP, scrubBP, sqBP, offBP;
        OnePole grainLP, cabin;
        float ph = 0, lfo = 0, jit = 0, am = 0, tw = 1, ngSq = 1, ngSc = 1, ngOff = 1, fsc = 400;
        float panL = 1, panR = 1;
        Rng r;
        bool active = false;
    } ty[4];
    // ---- ambient ----
    Param rumble; SVF rumBP1, rumBP2, rumLP1, rumLP2; float ngRum1 = 1, ngRum2 = 1;
    Param road, wind, kerbL, kerbR, kerbF, rough, grav, whine1, whine2, wf1, wf2, shaftF, absLvl, scrape;
    SVF roadL, roadR, kerbLP, roughLP, gravRum, gravBP1, gravBP2, knL1, knL2, knR1, knR2;
    SVF absBP, impT1, impT2, impCr, scrBP, clk1, clk2;
    OnePole roughAM, scrAM, absGate, road1L, road1R, gravAM;
    // wind: pink-ish noise -> one-pole high-pass -> two one-pole low-passes -> one-pole high-shelf cut.
    // Only first-order sections: the spectrum falls monotonically, it cannot ring or whistle.
    struct WindCh { float pk[3] = {}; OnePole hp, lp, lp2, sh; } wch[2];
    float windShelf = 1;
    bool windOnly = false;   // offline tests: the ambient bus carries the wind alone
    float ngRoad = 1, ngWind = 1, ngRough = 1, ngScr = 1, ngCr = 1, ngGrav = 1;
    float kph = 0, phW1 = 0, phW2 = 0, phShaft = 0, absPh = 0, absBz = 0, absHold = 0, wallHold = 0, phScr = 0, gravRate = 0;
    float crEnv = 0, crDec = 0, impAmp = 0, bumpPrev[4] = {}, roughS = 1;
    int seamPrev[4] = {};
    Burst impact, knockL, knockR, absClick, clunk;
    Rng nL{0x1234567u}, nR{0x7654321u};
    int lastImpacts = 0, lastGearChanges = 0;
    // ---- optional recordings ----
    SoundBank* bank = nullptr;
    double ePos[2][kMaxLoops] = {}, limPos = 0, sqPos[4] = {}, scPos[4] = {}, roadPos = 0, kerbPos = 0, windPos = 0;
    float eW[2][kMaxLoops] = {}, eDW[2][kMaxLoops] = {};   // per-loop crossfade weight + per-sample step
    Param limW, sGate, sFade;
    float roadInc = 1, windInc = 1;
    struct PopVoice { int idx = -1; double pos = 0, inc = 1; float amp = 0, delay = 0; } popV[4];
    int lastPop = -1; float popCool = 0;
    SVF recLPL, recLPR; OnePole recLP1L, recLP1R;   // recordings low-pass (3-pole)
    // ---- granular engine (grains.bin): two streams, [0] overrun, [1] load, crossfaded by load ----
    // A new grain starts on every stream each `hop` periods of the output phase (= one engine cycle); a grain
    // lives `per` periods, so 3 overlap (Hann, constant sum 1.5). All voices read at the same phase.
    struct GVoice { int gi = -1; double onset = 0; bool sub = false; };
    static constexpr int kGV = 5, kGHist = 8;
    GVoice gv[2][kGV];
    float gRho[2][kGV][kGV] = {};      // windowed correlation between overlapping voices (set at spawn)
    double gPhase = 0, gNext = 0;      // output phase in tracked-order periods; next onset
    int gHist[2][kGHist] = {}, gHistN[2] = {}, gHistPos[2] = {};
    Param gOn, gOff, gFade, gTilt;
    float gCovOff = 1;                 // overrun grains near this rpm (0..1); short = load grains stand in
    OnePole gSubLP;
    int PickGrain(int s, float r);
    void SpawnGrain(int s, double onset, float r);
    float GrainCorr(const GVoice& a, const GVoice& b) const;
};

// Correlation of two overlapping voices over their common span, weighted by both windows, read at 32
// points per period in phase coordinates (a = the newer voice). Feeds the power normalisation in Engine():
// grains from different moments are partly coherent (rho ~0.4-0.9); a fixed 1/sum(w) let the level swing
// ~3 dB with every pick, which at low rpm (grain rate < 20 Hz) was a measurable 0.5-15 Hz wander.
float AudioSynth::GrainCorr(const GVoice& a, const GVoice& b) const {
    const GrainBank& gb = bank->grains;
    const float per = (float)gb.per, d = (float)(a.onset - b.onset);
    if (!(d > 0 && d < per)) return 0;
    const GrainBank::G& ga = gb.g[a.gi]; const GrainBank::G& gc = gb.g[b.gi];
    const float span = per - d; const int M = std::max(8, (int)(span * 32));
    auto lin = [&](const GrainBank::G& g, float u) { float p = u * (float)g.len / per; int i = (int)p; float t = p - (float)i;
        return (float)gb.pool[g.off + i] + ((float)gb.pool[g.off + i + 1] - (float)gb.pool[g.off + i]) * t; };
    float sab = 0, saa = 0, sbb = 0;
    for (int m = 0; m < M; m++) {
        const float u = ((float)m + 0.5f) * span / (float)M, ub = u + d;
        const float wa = Sin(u / (2 * per)), wb = Sin(ub / (2 * per)), ww = wa * wa * wb * wb;
        const float xa = lin(ga, u), xb = lin(gc, ub);
        sab += ww * xa * xb; saa += ww * xa * xa; sbb += ww * xb * xb;
    }
    return Clampf(sab / std::sqrt(saa * sbb + 1e-6f), -0.3f, 1.f);
}

// Random grain of state s near rpm r: candidates within +-1.5%, widened until there are 32 (up to +-8%; the
// read rate corrects the pitch), and never one of the last 8 picks of that stream. The pool must be several
// times the history: with ~13 candidates and a 12-deep history the picks cycled and the level wandered at
// ~2 Hz (a measurable whoop). Real-time safe: binary search + a few random draws, no allocation.
int AudioSynth::PickGrain(int s, float r) {
    const GrainBank& gb = bank->grains;
    const std::vector<float>& v = gb.rpms[s];
    const int n = (int)v.size();
    if (!n) return -1;
    int lo = 0, hi = 0;
    for (float w = 0.015f;; w *= 1.4f) {
        lo = (int)(std::lower_bound(v.begin(), v.end(), r / (1 + w)) - v.begin());
        hi = (int)(std::upper_bound(v.begin(), v.end(), r * (1 + w)) - v.begin());
        if (hi - lo >= 32 || (w > 0.08f && hi - lo >= 8) || w > 0.3f) break;
    }
    if (hi <= lo) { if (lo >= n) { lo = std::max(0, n - 8); hi = n; } else { lo = 0; hi = std::min(n, 8); } }
    int k = gb.first[s] + lo;
    for (int tries = 0; tries < 8; tries++) {
        k = gb.first[s] + lo + std::min(hi - lo - 1, (int)(rng.U() * (float)(hi - lo)));
        bool seen = false;
        for (int j = 0; j < gHistN[s]; j++) if (gHist[s][j] == k) { seen = true; break; }
        if (!seen) break;
    }
    gHist[s][gHistPos[s]] = k; gHistPos[s] = (gHistPos[s] + 1) % kGHist; gHistN[s] = std::min(gHistN[s] + 1, kGHist);
    return k;
}
void AudioSynth::SpawnGrain(int s, double onset, float r) {
    bool sub = false;
    int k;
    if (s == 0 && gCovOff < 1 && rng.U() >= gCovOff) { k = PickGrain(1, r); sub = true; }   // no overrun grains here
    else k = PickGrain(s, r);
    if (k < 0) return;
    GVoice* slot = &gv[s][0];
    for (auto& v : gv[s]) { if (v.gi < 0) { slot = &v; break; } if (v.onset < slot->onset) slot = &v; }   // free, else oldest
    slot->gi = k; slot->onset = onset; slot->sub = sub;
    const int a = (int)(slot - gv[s]);
    for (int j = 0; j < kGV; j++) {
        gRho[s][a][j] = gRho[s][j][a] = (j == a) ? 1.f : (gv[s][j].gi >= 0 ? GrainCorr(*slot, gv[s][j]) : 0.f);
    }
}

AudioSynth::AudioSynth(int r) : rate(r) {
    fs = (float)(r > 8000 ? r : 48000); dt = 1 / fs; dtB = kBlock / fs;
    for (int i = 0; i <= kTab; i++) tab[i] = (float)std::sin(2 * 3.14159265358979 * i / kTab);
    for (int h = 0; h < kNH; h++) { hJit[h] = 1; hOff[h] = rng.U(); }
    for (int c = 0; c < 6; c++) cyl[c] = kCylVar[c];
    limRel = std::exp(-1 / (fs * 0.15f)); dcA = std::exp(-2 * kPiF * 12 / fs);
    eq.Init(fs); gPre.s = gPre.v = 1;
    for (int i = 0; i < 4; i++) {
        Tyre& t = ty[i];
        t.r.s = 0xA511E9B3u * (i + 1); t.lfo = 0.27f * i;
        t.hissHP.Set(i < 2 ? 1700.f : 1400.f, 0.7f, fs);
        t.grainLP.Set(70, fs); t.cabin.Set(2500, fs);
        bool left = (i == 0 || i == 2);  // left wheels left; rear sound sits a bit wider and quieter
        t.panL = left ? 0.95f : 0.42f; t.panR = left ? 0.42f : 0.95f;
    }
    cabinLP.Set(3000, 0.7f, fs); cabin2.Set(4000, fs);
    boom1.Set(92, 3, fs); boom2.Set(168, 4, fs);
    popThump.Set(115, 2.5f, fs); turboLP.Set(6500, fs);
    bovHi.Set(2300, 1.5f, fs); bovLo.Set(520, 2.5f, fs);
    kerbLP.Set(260, 0.7f, fs); roughLP.Set(170, 0.7f, fs); gravRum.Set(220, 0.7f, fs);
    rumBP1.Set(55, 0.6f, fs); rumBP2.Set(55, 0.6f, fs); rumLP1.Set(110, 0.7f, fs); rumLP2.Set(110, 0.7f, fs); ngRum1 = NG(55 / 0.6f * 1.57f); ngRum2 = ngRum1;
    gravBP1.Set(900, 1.2f, fs); gravBP2.Set(1150, 4, fs);
    knL1.Set(72, 4, fs); knL2.Set(230, 3, fs); knR1.Set(72, 4, fs); knR2.Set(230, 3, fs);
    absBP.Set(950, 5, fs); impT1.Set(48, 5, fs); impT2.Set(96, 4, fs); impCr.Set(1500, 0.8f, fs);
    scrBP.Set(900, 1.5f, fs); clk1.Set(140, 6, fs); clk2.Set(480, 8, fs);
    for (auto& w : wch) { w.hp.Set(80, fs); w.lp.Set(500, fs); w.lp2.Set(1700, fs); w.sh.Set(800, fs); }
    roughAM.Set(10, fs); scrAM.Set(40, fs); absGate.Set(120, fs); gravAM.Set(25, fs);
    ngRough = NG(170 * 1.1f); ngScr = NG(900 / 1.5f * 1.57f); ngCr = NG(1500 / 0.8f * 1.57f); ngGrav = NG(900 / 1.2f * 1.57f);
}

void AudioSynth::Control(const AudioFrame& f) {
    const bool paused = f.paused;
    pause.Go(paused ? 0.f : 1.f, C(0.25f));
    const float pf = pause.s;
    float idle = Fin(f.idleRpm, 0, 4000); if (idle < 300) idle = 1500;
    float lim = Fin(f.limiterRpm, 0, 15000); if (lim < 2000) lim = 7400;
    float maxTq = Fin(f.maxTorque, 0, 5000); if (maxTq < 50) maxTq = 665;
    const float rpmIn = paused ? idle : Fin(f.rpm, 0, 15000);
    const float thr = paused ? 0 : Fin(f.throttle, 0, 1), pedal = paused ? 0 : Fin(f.pedal, 0, 1);
    const float tq = paused ? 0 : Fin(f.engineTorque, -3000, 3000);
    const float spd = Fin(f.speed, 0, 150);
    const int gear = f.gear;

    // first block: adopt the counters so a mid-session start does not fire stale events
    if (!started) { started = true; lastImpacts = f.impacts; lastGearChanges = f.gearChanges; rpm.s = rpm.v = rpmIn; for (int i = 0; i < 4; i++) seamPrev[i] = f.seamHits[i]; }

    // ---------------- engine ----------------
    // Rev limiter: the physics flag flickers at the sim rate and we only see ~1 snapshot per buffer, so
    // hold it and generate our own ~23 Hz ignition-cut chop (the classic limiter stutter).
    if (f.limiter && !paused) limHold = 0.09f; else limHold -= dtB;
    const bool onLim = limHold > 0;
    if (onLim) limPh = Wrap(limPh + 23 * dtB);
    const bool cut = onLim && limPh > 0.55f;
    if (cut && !prevCut && rng.U() < 0.4f) Pop(0.25f + 0.3f * rng.U(), 0.004f);
    prevCut = cut;

    float loadT = Clampf(0.6f * thr + 0.4f * std::fmax(0.f, tq) / maxTq, 0, 1);
    if (onLim) loadT = cut ? 0 : pedal;
    float overT = (tq < 0 && thr < 0.05f) ? Clampf(-tq / (0.10f * maxTq), 0, 1) : 0;
    rpm.Go(rpmIn, C(paused ? 0.4f : 0.010f));
    load.Go(loadT, C(onLim ? 0.003f : 0.025f));
    overS += (overT - overS) * C(0.05f);
    const float rpmN = Clampf(rpm.s / lim, 0, 1.2f), L = load.s;
    float eg = (0.26f + 0.74f * L) * (0.45f + 0.55f * rpmN) + 0.10f * overS;
    eg *= SStep(150, 700, rpm.s) * (paused ? 0.35f : 1.f);  // no tone (and no DC) on a stopped engine
    eGain.Go(eg, C(0.008f));
    drive.Go(0.5f + 1.6f * L, C(0.03f));
    rasp.Go((0.05f + 0.45f * L) * (0.3f + 0.7f * rpmN), C(0.02f));
    intake.Go(0.55f * std::pow(L, 1.5f) * std::pow(rpmN, 1.3f) * (paused ? 0 : 1.f), C(0.03f));
    // harmonic weights: load blends the timbre; slow random drift keeps the tone alive
    const float tim = std::pow(L, 0.7f), fcyc = rpm.s / 120;
    for (int h = 0; h < kNH; h++) {
        hJit[h] += (1 + 0.18f * rng.N() - hJit[h]) * 0.03f;
        float a = kHaO[h] + (kHaL[h] - kHaO[h]) * tim;
        if (kHk[h] >= 12) a *= 0.6f + 0.4f * rpmN;                  // brighter as revs rise
        a *= Clampf((0.42f * fs - kHk[h] * fcyc) / 400, 0, 1);      // band limit
        hA[h] = a * hJit[h];
    }
    raspBP.Set(700 + 0.12f * rpm.s, 1.2f, fs);   // kept low: a bright rasp read as crackle
    intakeBP.Set(220 + 0.10f * rpm.s, 1.1f, fs);
    cabinLP.Set(2200 + 1500 * L, 0.7f, fs);

    // turbo: the turbine spins up slower than it spins down, so the whistle lags boost
    const float b = paused ? 0 : Fin(f.boost, 0, 1.5f);
    turb += (b - turb) * C(b > turb ? 0.25f : 0.9f);
    // (half level over the granular engine: the recording already carries the real turbo)
    turboAmt.Go(0.035f * turb * turb * (0.35f + 0.65f * L) * (bank && bank->Grains() ? 0.5f : 1.f), C(0.02f));
    turboF.Go(2600 + 6400 * turb, C(0.02f));
    turboBP.Set(turboF.s, 8, fs);
    // lift detection (pedal drop from a held peak): blow-off valve + compressor flutter, and primes pops
    pedalPk = std::fmax(pedal, pedalPk - dtB * 5);
    bovCool -= dtB;
    if (pedalPk - pedal > 0.5f) {
        if (rpm.s > 3500) liftRecent = 1;
        if (turb > 0.35f && bovCool <= 0) { bovEnv = 1; bovF = 24; bovCool = 0.8f; bovPh = 0; }
        pedalPk = pedal;
    }
    bovEnv *= std::exp(-dtB / 0.30f);
    bovF += (11 - bovF) * C(0.25f);
    bovAmt.Go(0.6f * bovEnv * Clampf(turb * 1.3f, 0, 1), C(0.004f));
    // overrun pops / crackles: random, more at high rpm and just after a lift
    liftRecent *= std::exp(-dtB / 1.0f);
    float popRate = 7 * overS * SStep(3500, 6500, rpm.s) * (0.25f + 2.5f * liftRecent);
    if (!paused && rng.U() < popRate * dtB) Pop((0.25f + 0.75f * rng.U()) * (0.5f + 0.5f * rpmN), 0.003f + 0.007f * rng.U());
    // shifts: upshift ignition cut -> exhaust crack; downshift -> blip (physics) + occasional pop
    const bool shUp = f.shifting && f.shiftingUp;
    if (f.shifting) lastShiftUp = f.shiftingUp;
    if (shUp && !prevShiftUp && rpm.s > 4500 && pedal > 0.5f) Pop(0.9f + 0.1f * rng.U(), 0.012f, 0.004f + 0.01f * rng.U());
    prevShiftUp = shUp;
    if (f.gearChanges != lastGearChanges) {
        lastGearChanges = f.gearChanges;
        clunk.Fire((lastShiftUp ? 0.35f : 0.28f) * (0.8f + 0.4f * rng.U()), 0.002f, fs);
        if (!lastShiftUp && rpm.s > 4000 && rng.U() < 0.5f) Pop(0.5f, 0.007f, 0.01f);
    }
    // granular engine: equal-power load/overrun crossfade; the procedural engine takes over below the
    // recording's lowest rpm (idle, pit lane); +3 dB from low rpm to the limiter (the grains themselves are
    // level-flat: the camera's AGC made the recorded level drop at high rpm)
    if (bank && bank->Grains()) {
        const GrainBank& gb = bank->grains;
        sGate.Go(onLim && cut ? 0.55f : 1.f, C(0.003f));
        gFade.Go(SStep(gb.lo * 0.78f, gb.lo * 0.95f, rpm.s), C(0.02f));
        gOn.Go(std::sin(L * kPiF * 0.5f), C(0.015f)); gOff.Go(std::cos(L * kPiF * 0.5f), C(0.015f));
        gTilt.Go(0.5f + 0.5f * Clampf(rpm.s / lim, 0, 1.1f), C(0.02f));
        const auto& v = gb.rpms[0];
        const int cnt = v.empty() ? 0 : (int)(std::upper_bound(v.begin(), v.end(), rpm.s * 1.05f) - std::lower_bound(v.begin(), v.end(), rpm.s / 1.05f));
        gCovOff = Clampf((float)(cnt - 2) / 8.f, 0, 1);
    }
    // recorded engine core: equal-power crossfade between the two nearest-rpm loops of each set and
    // between the on (load) and off (overrun) sets; limiter.wav takes over on the limiter if present
    if (bank && bank->Engine()) {
        const bool limRec = bank->limiter.n > 0;
        limW.Go(limRec && onLim ? 1.f : 0.f, C(0.02f));
        sGate.Go(onLim && cut && !limRec ? 0.55f : 1.f, C(0.003f));
        sFade.Go(SStep(150, 700, rpm.s) * (paused ? 0.35f : 1.f), C(0.01f));
        // A set "covers" rpm within its loops' range +-30% (beyond that the pitch shift gets cartoonish).
        // Where one side does not cover (sparse or missing set), the other set's loops stand in for it:
        // on-loops play quieter for overrun, off-loops play for load. Both covered = plain equal power.
        auto cover = [&](const std::vector<Loop>& v) {
            if (v.empty()) return 0.f;
            const float r = rpm.s, lo = v.front().base / 1.3f, hi = v.back().base * 1.3f;
            return SStep(lo * 0.9f, lo, r) * (1 - SStep(hi, hi * 1.1f, r));
        };
        const float cOn = cover(bank->on), cOff = cover(bank->off);
        const float pOn = std::sin(L * kPiF * 0.5f), pOff = std::cos(L * kPiF * 0.5f);
        float won = pOn * cOn + pOff * (1 - cOff) * 0.5f, woff = pOff * cOff + pOn * (1 - cOn);
        if (bank->on.empty()) won = 0;
        if (bank->off.empty()) woff = 0;
        if (won + woff < 1e-3f) { if (!bank->on.empty()) won = 0.35f + 0.65f * L; else woff = 1; }   // outside both ranges
        const float keep = 1 - limW.s;
        for (int s = 0; s < 2; s++) {
            const auto& v = s ? bank->off : bank->on;
            const int nl = (int)v.size();
            float tw[kMaxLoops] = {};
            if (nl) {
                const float r = rpm.s;
                if (r <= v[0].base) tw[0] = 1;
                else if (r >= v[nl - 1].base) tw[nl - 1] = 1;
                else {
                    int j = 0; while (j < nl - 2 && r >= v[j + 1].base) j++;
                    float x = Clampf((r - v[j].base) / std::fmax(1.f, v[j + 1].base - v[j].base), 0, 1);
                    tw[j] = std::cos(x * kPiF * 0.5f); tw[j + 1] = std::sin(x * kPiF * 0.5f);
                }
            }
            const float sw = (s ? woff : won) * keep;
            for (int k = 0; k < nl; k++) eDW[s][k] = (tw[k] * sw - eW[s][k]) * (1.f / kBlock);
        }
    }

    // ---------------- tyres ----------------
    // Progression per wheel: silent below rho 0.6 -> smooth low scrub band (0.6..1.0) -> tonal squeal
    // (0.85..1.35). No broadband hiss and no per-sample rectified "grain": both read as rain/crackle.
    // Each layer's level is non-decreasing in rho, so the total rises monotonically towards the limit.
    popCool -= dtB;
    const float c20 = C(0.02f);
    for (int i = 0; i < 4; i++) {
        Tyre& t = ty[i];
        const bool front = i < 2;
        const float rho = Fin(f.rho[i], 0, 5), ss = Fin(f.slipSpeed[i], 0, 100), kp = Fin(f.kappa[i], -1, 5);
        const float ws = std::fabs(Fin(f.wheelSpeed[i], -300, 300));
        const float gate = SStep(0.4f, 2.5f, std::fmax(spd, ws)) * pf;    // silent when (nearly) stopped
        const float lf = f.contact[i] ? std::sqrt(Clampf(Fin(f.fz[i], 0, 40000) / 3500, 0, 2.5f)) : 0;
        const int sf = f.surface[i];
        t.tw += ((sf == S_ASPHALT || sf == S_KERB ? 1.f : 0.f) - t.tw) * C(0.06f);
        const float kl = SStep(0.12f, 0.45f, -kp);                                  // lock-up
        const float ks = SStep(0.10f, 0.35f, kp) * (1 - SStep(20, 45, spd));          // wheelspin chirp
        const float ssN = SStep(0, 5, ss);
        // Squeal energy comes from the rubber sliding on the road: it needs sliding speed and fades with it
        // (a skid to a stop dies away; it does not change pitch). Scrub likewise, more gently.
        const float sqE = SStep(0.5f, 5.0f, ss), scE = SStep(0.1f, 1.5f, ss);
        float scrub = 0.032f * SStep(0.60f, 1.00f, rho) * (0.6f + 0.4f * ssN) * scE;
        float sq = 0.080f * SStep(0.85f, 1.35f, rho) * (0.55f + 0.45f * ssN) * (1 + 0.3f * SStep(1.3f, 2.5f, rho));
        sq = std::fmax(sq, 0.10f * kl * (0.5f + 0.5f * ssN));
        sq = std::fmax(sq, 0.08f * ks);
        sq *= sqE;
        const float g = gate * lf * (front ? 1.f : 0.88f);
        t.hiss.Go(0, c20);   // broadband hiss layer retired (kept as a zero param so state stays simple)
        t.scrub.Go(scrub * g * t.tw, c20);
        t.squeal.Go(sq * g * t.tw, c20);
        // off tarmac: no squeal, a low sliding rumble instead
        t.off.Go(g * (1 - t.tw) * (0.03f + 0.07f * SStep(0.3f, 1.2f, rho)) * SStep(0.5f, 15, std::fmax(spd, ss)), c20);
        // Squeal pitch is set by the tyre and the road (the tread blocks' stick-slip resonance), only a little
        // by how fast it slides: rear lower, a few % higher on a locked or spinning wheel. It is held, not
        // slid: below ~4 m/s of sliding the pitch freezes while the level fades out with the sliding speed,
        // and a squeal that starts from silence starts at its pitch (no glide in). The old voice rose 12 %
        // with slip speed and 35 % with lock-up, so a skid to a stop (ABS hands over to a lock in the last
        // metres, the slip speed falls to zero) swept it up and down like a toy.
        t.lfo = Wrap(t.lfo + 6.3f * dtB);
        t.jit += (t.r.N() - t.jit) * 0.12f;
        t.am += (t.r.N() - t.am) * 0.01f;    // slow (~2 Hz) level wander instead of granular AM
        float f0 = (front ? 950.f : 890.f) * (1 + 0.02f * SStep(4, 12, ss)) * (1 + 0.03f * (Clampf(lf, 0.5f, 1.5f) - 1)) * (1 + 0.06f * kl) * (1 + 0.05f * ks);
        f0 *= 1 + 0.010f * Sin(t.lfo) + 0.012f * t.jit;
        const float hold = SStep(1.5f, 4.0f, ss);
        if (t.squeal.Quiet() || t.f0.s < 100) t.f0.Go(f0, 1.f);
        else t.f0.Go(f0, C(0.03f) * hold);
        t.harsh.Go(kl, C(0.02f));
        t.active = !(t.hiss.Quiet() && t.scrub.Quiet() && t.squeal.Quiet() && t.off.Quiet());
        if (t.active) {
            t.sqBP.Set(t.f0.s, 20, fs); t.ngSq = NG(t.f0.s / 20 * 1.57f);
            float fsc = (front ? 380.f : 320.f) * (1 + 0.06f * SStep(4, 12, ss));   // (fixed band: no sweep as it dies away)
            t.scrubBP.Set(fsc, 2.0f, fs); t.ngSc = NG(fsc / 2.0f * 1.57f); t.fsc = fsc;
            float fo = 160 + 3 * spd; t.offBP.Set(fo, 1.0f, fs); t.ngOff = NG(fo / 1.0f * 1.57f);
        }
    }

    // ---------------- ambient ----------------
    int nC = 0, nRg = 0; float onTar = 0, onRough = 0, onGrav = 0, kL = 0, kR = 0, rgh = 0;
    for (int i = 0; i < 4; i++) {
        if (!f.contact[i]) continue;
        nC++;
        int sf = f.surface[i];
        onTar += (sf == S_ASPHALT || sf == S_KERB); onRough += (sf == S_GRASS || sf == S_DIRT); onGrav += (sf == S_GRAVEL);
        if (sf == S_ASPHALT) { rgh += Fin(f.roadRough[i], 0.3f, 2.5f); nRg++; }
        if (sf == S_KERB) { if (i == 0 || i == 2) kL += 0.5f; else kR += 0.5f; }
    }
    const float inv = nC ? 1.f / 4 : 0.f;
    const float vN = Clampf(spd / 70, 0, 1.4f);
    roughS += ((nRg ? rgh / nRg : roughS) - roughS) * C(0.3f);          // surface roughness, ~0.3 s smoothing
    const float rMul = Clampf(0.70f + 0.30f * roughS, 0.85f, 1.25f);     // fresh ~0.9 .. old Mountain ~1.2 (+2.5 dB road)
    road.Go(0.022f * std::pow(vN, 1.3f) * (0.5f + 0.5f * onTar * inv) * rMul * pf * roadMul, C(0.05f));
    // road roar: 3-pole low-passed noise, energy mostly < 500 Hz (brown-ish, no hiss); a rougher surface
    // opens the filter slightly (grittier), still capped at 420 Hz
    float fr = std::fmin((70 + 2.2f * spd) * Clampf(0.9f + 0.12f * roughS, 0.95f, 1.12f), 420.f); roadL.Set(fr, 0.6f, fs); roadR.Set(fr * 1.07f, 0.6f, fs); road1L.Set(fr * 1.2f, fs); road1R.Set(fr * 1.3f, fs); ngRoad = NG(fr * 0.9f);
    // body rumble: the tub and floor resonating (a broad 30-110 Hz band) under the structure-borne road vibration
    // the suspension passes in (AudioFrame::bodyVib, from the physics). It follows the real road energy:
    // louder on the old Mountain surface, over ripples, joints and kerbs, and with speed; on smooth fresh
    // tarmac it is a low hum under the roar. Low frequencies only (no hiss), no modulator of its own (its
    // level is the road's, ~50 ms, so there is nothing periodic to "whoop").
    {
        const float bv = Clampf(Fin(f.bodyVib, 0, 50) / 0.12f, 0, 4);
        rumble.Go(0.010f * std::pow(bv, 0.8f) * SStep(2, 12, spd) * pf * roadMul, C(0.06f));
    }
    // kerbs: rounded transverse ridges every 0.5 m -> rumble at speed / 0.5 Hz (per side)
    const float kerbSp = SStep(1, 25, spd) * pf;
    kerbL.Go(0.30f * kL * kerbSp, C(0.03f)); kerbR.Go(0.30f * kR * kerbSp, C(0.03f));
    kerbF.Go(spd / 0.5f, C(0.02f));
    rough.Go(0.16f * onRough * inv * SStep(0.5f, 25, spd) * pf, C(0.05f));
    grav.Go(0.14f * onGrav * inv * SStep(0.5f, 20, spd) * pf, C(0.05f));
    gravRate = (40 + 8 * spd) * onGrav * inv * pf;
    // wind ~ v^2.6, kept under the engine (about -7 dB(A) vs the old voice at 280 km/h). A closed GT3 cabin
    // hears a broad, low roar: pink-ish noise with a gentle low-pass that opens only slightly with speed
    // (470 Hz at 150 km/h, 610 Hz at 280), a fixed 1.7 kHz pole (no hiss) and a high shelf above ~800 Hz
    // that deepens with speed (-2.5 .. -6 dB), so the 0.5-1.5 kHz band never stands out as a "hollow",
    // pipe-like band. The old voice (white noise, 3-pole low-pass up to 1.3 kHz) was a flat band with a cliff
    // edge: that plateau read as hollow/whistly. No gust AM either: any slow level wander reads as a whoop.
    // audio_test -wind checks the spectrum (no peak, mid band, hiss) and the envelope against steady noise.
    wind.Go(0.150f * std::pow(Clampf(spd / 80, 0, 1.3f), 2.6f) * pf * windMul, C(0.05f));
    const float fw = 300 + 4.0f * spd;
    windShelf = 0.75f - 0.25f * SStep(25, 80, spd);
    for (auto& w : wch) w.lp.Set(fw, fs);
    ngWind = 0.55f;   // level scale of the pink chain
    roadInc = fr / kRefRoad; windInc = std::fmin(250 + 9 * spd, 1300.f) / kRefWind;   // recorded overrides
    // transmission whine (straight-cut): final-drive pinion (13 teeth on the propshaft) + gear-pair mesh
    const float prop = std::fabs(Fin(f.propRpm, -30000, 30000)) / 60;
    const float tqN = std::fabs(tq) / maxTq * (tq < 0 ? 1.4f : 1.f);
    const float wBase = (0.004f + 0.014f * Clampf(tqN, 0, 1.2f)) * SStep(2, 15, spd) * (gear != 0 ? 1.f : 0.f) * pf;
    whine1.Go(wBase, C(0.03f)); whine2.Go(wBase * 0.55f * (f.shifting ? 0.2f : 1.f), C(0.03f));
    wf1.Go(prop * 13, C(0.01f)); shaftF.Go(prop, C(0.01f));
    wf2.Go(rpm.s / 60 * (float)kGearTeeth[gear >= 1 && gear <= 6 ? gear : 1], C(0.01f));
    // ABS: the flag flickers too -> hold it; the pump/valve chatter itself is generated at ~17 Hz
    if (f.abs && !paused) absHold = 0.12f; else absHold -= dtB;
    absLvl.Go(absHold > 0 ? 0.09f * SStep(1, 8, spd) : 0.f, C(0.01f));
    // wall: impact = heavy low thud + crunch; contact = grinding scrape
    if (f.impacts != lastImpacts) {
        lastImpacts = f.impacts;
        impAmp = Clampf(Fin(f.impactSpeed, 0, 100) / 10, 0.15f, 1.2f) * pf;
        impact.Fire(1, 0.015f, fs); crEnv = 1; crDec = std::exp(-1 / (fs * 0.12f));
    }
    if (f.wallContact && !paused) wallHold = 0.06f; else wallHold -= dtB;
    scrape.Go(wallHold > 0 ? 0.25f * SStep(0.5f, 15, spd) : 0.f, C(0.03f));
    // paving joints: one soft low thump per wheel crossing (no rhythm unless the joints have one)
    for (int i = 0; i < 4; i++) {
        if (f.seamHits[i] != seamPrev[i]) {
            seamPrev[i] = f.seamHits[i];
            float amp = 0.30f * Clampf(f.seamDepth[i], 0, 1) * SStep(4, 45, spd) * (i < 2 ? 1.f : 0.8f) * pf;
            Burst& k = (i == 0 || i == 2) ? knockL : knockR;
            if (amp > 0.01f && amp > k.env * k.amp) k.Fire(amp, 0.004f, fs);
        }
    }
    // suspension knocks / kerb thumps from |travelVel| peak-hold jumps
    for (int i = 0; i < 4; i++) {
        float bp = Fin(f.bumpPeak[i], 0, 20);
        if (bp > 0.25f && bp > bumpPrev[i] * 1.25f + 0.05f) {
            float a = Clampf((bp - 0.12f) * 1.5f, 0, 1) * pf;
            Burst& k = (i == 0 || i == 2) ? knockL : knockR;
            if (a > k.env * k.amp) k.Fire(a, 0.003f, fs);
        }
        bumpPrev[i] = std::fmax(bp, bumpPrev[i] * std::exp(-dtB / 0.06f));
    }
}

// One engine sample (stereo: the engine sits ahead and the driver on the left -> slightly right).
void AudioSynth::Engine(float& L, float& R) {
    const float r = rpm.Next(), eg = eGain.Next(), dr = drive.Next(), ra = rasp.Next(), in = intake.Next();
    const float fcyc = r / 120;
    phase += fcyc * dt;
    if (phase >= 1) {   // new 720-degree cycle: small random cycle-to-cycle combustion variation
        phase -= (float)(int)phase;
        for (int c = 0; c < 6; c++) cyl[c] = kCylVar[c] * (1 + 0.06f * rng.N());
    }
    float e = 0, sl = 0, sr = 0;
    float pw = bank && bank->Engine() ? 0.f : 1.f;   // procedural engine core weight
    if (bank && bank->Grains()) {
        const GrainBank& gb = bank->grains;
        const float gon = gOn.Next(), goff = gOff.Next(), gf = gFade.Next(), gt = gTilt.Next(), gate = sGate.Next();
        gPhase += (double)r / ((double)gb.K * fs);
        while (gPhase >= gNext) { SpawnGrain(1, gNext, r); SpawnGrain(0, gNext, r); gNext += gb.hop; }
        float acc[2] = {0, 0}, accSub = 0;
        const float per = (float)gb.per, invPer = 1.f / per;
        for (int s = 0; s < 2; s++) {
            float w[kGV] = {}, den = 0;
            for (int k = 0; k < kGV; k++) {
                GVoice& v = gv[s][k];
                if (v.gi < 0) continue;
                const float u = (float)(gPhase - v.onset);
                if (u >= per) { v.gi = -1; continue; }
                const GrainBank::G& g = gb.g[v.gi];
                // position follows the shared phase: grain-local period u maps to u * len / per samples, so
                // the read rate is rpm / grainRpm and every voice hits its period boundaries together
                const float pos = u * (float)g.len * invPer;
                const int i = (int)pos;
                const int16_t* q = &gb.pool[g.off + (uint32_t)i - 1];
                const float pp[4] = {(float)q[0], (float)q[1], (float)q[2], (float)q[3]};
                const float sw = Sin(u * invPer * 0.5f); w[k] = sw * sw;   // sin(pi u/per)^2 = Hann
                const float x = Loop::At(pp, pos - (float)i) * g.gain * w[k];
                if (v.sub) accSub += x; else acc[s] += x;
            }
            // expected power of the windowed sum of unit-power grains = sum_ij w_i w_j rho_ij: dividing by
            // its root keeps the level of a single grain whatever the picks' mutual coherence
            for (int a = 0; a < kGV; a++) if (w[a] > 0) for (int b = 0; b < kGV; b++) if (w[b] > 0) den += w[a] * w[b] * gRho[s][a][b];
            const float nrm = 1.f / std::sqrt(std::fmax(den, 0.3f));
            acc[s] *= nrm; if (s == 0) accSub *= nrm;
        }
        const float off = acc[0] + gSubLP.Tick(accSub) * gb.subGain;
        const float gr = (acc[1] * gon + off * goff) * gb.gain * gt * gf * gate;
        sl += gr; sr += gr;
        // below the recording's rpm range the synth takes over; level-matched to the grains at the handover
        // (measured at 3200 rpm: synth load +4 dB louder, synth overrun ~6 dB quieter than the recording)
        // (only around the handover: idle and the paused engine keep the synth's own level)
        const float ld = load.s, hz = SStep(gb.lo * 0.6f, gb.lo * 0.78f, r);   // load: control-rate value
        pw = (1 - gf) * (1 + (2.0f * (1 - ld) + 0.65f * ld - 1) * hz);
        if (bank->cabin) { e += 0.5f * (sl + sr); sl = sr = 0; }
    }
    if (bank && bank->Engine()) {
        // recorded core: every loop's read position keeps advancing at rpm/base so a loop that fades
        // in later is already phase-continuous; only loops with weight are actually read
        const float lw = limW.Next(), gate = sGate.Next(), fade = sFade.Next();
        for (int s = 0; s < 2; s++) {
            const auto& v = s ? bank->off : bank->on;
            for (int k = 0; k < (int)v.size(); k++) {
                v[k].Adv(ePos[s][k], r / v[k].base);
                float w = eW[s][k] = std::fmax(0.f, eW[s][k] + eDW[s][k]);
                if (w > 1e-6f) { float g = w * v[k].gain; sl += v[k].L(ePos[s][k]) * g; sr += v[k].R(ePos[s][k]) * g; }
            }
        }
        if (bank->limiter.n) {
            bank->limiter.Adv(limPos, r / bank->limiter.base);
            if (lw > 1e-6f) { float g = lw * bank->limiter.gain; sl += bank->limiter.L(limPos) * g; sr += bank->limiter.R(limPos) * g; }
        }
        const float g = gate * fade;
        sl *= g; sr *= g;
        if (bank->cabin) { e += 0.5f * (sl + sr); sl = sr = 0; }   // muffle it with the procedural layers
    }
    // recorded pop one-shots (engine/pops/*.wav), routed with the recordings
    if (bank && !bank->pops.empty()) {
        float ps = 0;
        for (auto& v : popV) if (v.idx >= 0) {
            if (v.delay > 0) { v.delay -= dt; continue; }
            const Loop& p = bank->pops[v.idx];
            ps += p.L(v.pos) * p.gain * v.amp;
            v.pos += v.inc; if (v.pos >= (double)(p.n - 1)) v.idx = -1;
        }
        if (bank->Recorded() && !bank->cabin) { sl += ps; sr += ps; } else e += ps;
    }
    if (bank && bank->Recorded() && !bank->cabin && (bank->Grains() ? bank->grains.lowpass : bank->lowpass) > 100) {   // tame the recordings' hiss
        sl = recLP1L.Tick(recLPL.Low(sl)); sr = recLP1R.Tick(recLPR.Low(sr));
    }
    if (pw > 1e-4f) {
        // exhaust: additive orders, then a load-dependent soft saturation for rasp / intermodulation
        float tone = 0;
        for (int h = 0; h < kNH; h++) tone += hA[h] * Sin(Wrap(kHk[h] * phase + hOff[h]));
        const float k = 0.30f * dr;
        float ex = Sat(tone * k) / k;
        // combustion rasp: noise bursts gated by each firing pulse with per-cylinder strength
        const float p6 = phase * 6; int cy = (int)p6; if (cy > 5) cy = 5;
        float pe = 1 - (p6 - (float)cy); pe *= pe * pe;                        // (1-p)^3: soft pulse, no tick
        ex += raspBP.Band(rng.N()) * 0.9f * ra * pe * cyl[cy];
        // intake roar: band noise breathing with the firing pulses
        float intk = intakeBP.Band(rng.N()) * in * (0.55f + 0.45f * pe * cyl[cy]) * 1.6f;
        e += (ex * 0.30f + intk) * eg * pw;
    }
    // pops / crackles / bark: crack + low exhaust thump
    float exc = 0;
    for (auto& p : pops) if (p.Live()) exc += p.Tick(rng.N(), dt);
    e += (exc * 0.9f + popThump.Band(exc) * 5) * 0.6f;
    // blow-off: "pssh" + low flutter chatter
    float bv = bovAmt.Next();
    if (bv > 1e-5f) {
        bovPh = Wrap(bovPh + bovF * dt);
        float am = 0.5f + 0.5f * Sin(bovPh);
        e += bv * (bovHi.Band(rng.N()) * 0.5f + bovLo.Band(rng.N()) * 2.2f * am * am);
    }
    // cabin: muffled exterior sound + a couple of body booms
    e = cabin2.Tick(cabinLP.Low(e));
    e += boom1.Band(e) * 0.9f + boom2.Band(e) * 0.6f;
    // turbo whistle (less muffled: it sits right behind the bulkhead)
    float ta = turboAmt.Next(), tf = turboF.Next();
    if (ta > 1e-6f) {
        phT = Wrap(phT + tf * dt);
        float w = Sin(phT) + 0.3f * Sin(Wrap(phT * 1.5f)) + turboBP.Band(rng.N()) * 1.5f;
        e += turboLP.Tick(w * ta);
    }
    L = e * 0.90f + sl * 0.95f; R = e + sr;
}

void AudioSynth::Tyres(float& L, float& R) {
    for (auto& t : ty) {
        if (!t.active) continue;
        t.hiss.Next();
        const float sc = t.scrub.Next(), sq = t.squeal.Next(), of = t.off.Next(), f0 = t.f0.Next(), hr = t.harsh.Next();
        const float n = t.r.N(), am = 0.85f + 0.15f * t.am;   // slow level wander only (no grain)
        float v = 0;
        const int wi = (int)(&t - ty);
        if (bank && bank->scrub.n) {   // recorded scrub, pitched like the synth band
            if (sc > 1e-6f) { bank->scrub.Adv(scPos[wi], t.fsc / kRefScrub); v += bank->scrub.L(scPos[wi]) * bank->scrub.gain * sc; }
        } else v += t.scrubBP.Band(n) * t.ngSc * am * sc;
        if (sq > 1e-6f) {
            float tone;
            if (bank && bank->squeal.n) {   // recorded squeal: rate = synth squeal pitch / reference
                bank->squeal.Adv(sqPos[wi], f0 / kRefSqueal);
                tone = bank->squeal.L(sqPos[wi]) * bank->squeal.gain;
                if (hr > 0.01f) tone = Sat(tone * (1 + 3 * hr)) * (1 + 0.4f * hr);
                v += tone * sq;
            } else {
                t.ph = Wrap(t.ph + f0 * dt);
                tone = Sin(t.ph) + 0.25f * Sin(Wrap(t.ph * 2));
                if (hr > 0.01f) tone = Sat(tone * (1 + 3 * hr)) * (1 + 0.4f * hr);  // lock-up: harsher
                v += (0.8f * tone + 0.25f * t.sqBP.Band(n) * t.ngSq) * am * sq;
            }
        }
        if (of > 1e-6f) v += t.offBP.Band(n) * t.ngOff * am * of;
        v = t.cabin.Tick(v);
        L += v * t.panL; R += v * t.panR;
    }
}

// Wind (synth): per channel, pink-ish noise (P. Kellet's economy filter, -3 dB/oct from ~30 Hz) -> one-pole
// high-pass 80 Hz (leaves the sub band to the road) -> one-pole low-pass (speed) -> one-pole 1.7 kHz ->
// high shelf (one-pole split at 800 Hz, upper part scaled by windShelf). L uses the right noise source and
// vice versa, so the wind is independent of the road roar in each channel.
void AudioSynth::WindVoice(float& l, float& r, float nl, float nr, float wi) {
    const float n[2] = {nr, nl}; float y[2];
    for (int c = 0; c < 2; c++) {
        WindCh& w = wch[c]; const float x = n[c];
        w.pk[0] = 0.99765f * w.pk[0] + x * 0.0990460f;
        w.pk[1] = 0.96300f * w.pk[1] + x * 0.2965164f;
        w.pk[2] = 0.57000f * w.pk[2] + x * 1.0526913f;
        float p = w.pk[0] + w.pk[1] + w.pk[2] + x * 0.1848f;
        p -= w.hp.Tick(p);
        p = w.lp2.Tick(w.lp.Tick(p));
        const float lo = w.sh.Tick(p);
        y[c] = (lo + windShelf * (p - lo)) * ngWind * wi;
    }
    l += y[0]; r += y[1];
}

void AudioSynth::Ambient(float& L, float& R) {
    const float nl = nL.N(), nr = nR.N();
    // no gusts: a closed GT3 cabin barely buffets, and any slow level wander read as a repeating "whoop"
    const float ro = road.Next(), wi = wind.Next();
    float l = 0, r = 0;
    if (windOnly) {   // offline tests: wind voice alone (synth path)
        WindVoice(l, r, nl, nr, wi); L += l; R += r; return;
    }
    // a mono recording is read twice, half a loop apart, so left and right stay decorrelated
    if (bank && bank->road.n) {
        const Loop& s = bank->road; s.Adv(roadPos, roadInc);
        double p2 = s.stereo ? roadPos : s.Off(roadPos, 0.5);
        l += s.L(roadPos) * s.gain * ro; r += s.R(p2) * s.gain * ro;
    } else { l += road1L.Tick(roadL.Low(nl)) * ngRoad * ro; r += road1R.Tick(roadR.Low(nr)) * ngRoad * ro; }
    if (bank && bank->wind.n) {
        const Loop& s = bank->wind; s.Adv(windPos, windInc);
        double p2 = s.stereo ? windPos : s.Off(windPos, 0.5);
        l += s.L(windPos) * s.gain * wi; r += s.R(p2) * s.gain * wi;
    } else if (wi > 1e-7f) WindVoice(l, r, nl, nr, wi);
    // body rumble (mono-ish: the floor is under both ears)
    const float rb = rumble.Next();
    if (rb > 1e-7f) { const float c = rumLP1.Low(rumBP1.Band(nl)) * ngRum1, d = rumLP2.Low(rumBP2.Band(nr)) * ngRum2; l += (0.85f * c + 0.3f * d) * rb; r += (0.3f * c + 0.85f * d) * rb; }
    // kerb ridges
    const float kl = kerbL.Next(), kr = kerbR.Next(), kf = kerbF.Next();
    if (kl + kr > 1e-6f) {
        float rum;
        if (bank && bank->kerb.n) { bank->kerb.Adv(kerbPos, kf / kRefKerb); rum = bank->kerb.L(kerbPos) * bank->kerb.gain; }
        else {
            kph = Wrap(kph + kf * dt);
            float s = 0.5f + 0.5f * Sin(kph), bump = s * s * s;
            rum = kerbLP.Low((bump - 0.31f) * 2.5f + 0.6f * nl * bump);
        }
        l += rum * kl; r += rum * kr;
    }
    // grass / dirt: bumpy low rumble; gravel: rumble + a dense band of crunch (no sparse clicks)
    const float ru = rough.Next(), gv = grav.Next();
    if (ru > 1e-6f) { float x = roughLP.Low(nr) * ngRough * ru * Clampf(0.5f + 25 * std::fabs(roughAM.Tick(nl)), 0, 2); l += x; r += x; }
    if (gv > 1e-6f) {
        float x = gravRum.Low(nl) * ngRough * 0.7f + gravBP1.Band(nr) * ngGrav * 0.35f * Clampf(0.6f + 12 * std::fabs(gravAM.Tick(nl)), 0, 1.6f);
        l += x * gv; r += x * gv * 0.9f;
    }
    // transmission whine
    const float w1 = whine1.Next(), w2 = whine2.Next(), f1 = wf1.Next(), f2 = wf2.Next(), fsh = shaftF.Next();
    if (w1 > 1e-6f) {
        phW1 = Wrap(phW1 + f1 * dt); phW2 = Wrap(phW2 + f2 * dt); phShaft = Wrap(phShaft + fsh * dt);
        float g1 = Clampf((0.42f * fs - 2 * f1) / 500, 0, 1), g2 = Clampf((0.42f * fs - f2) / 500, 0, 1);
        float x = w1 * g1 * (Sin(phW1) + 0.3f * Sin(Wrap(phW1 * 2))) * (1 + 0.25f * Sin(phShaft)) + w2 * g2 * Sin(phW2);
        l += x; r += x;
    }
    // ABS: a low pump/valve buzz pulsed at ~17 Hz with soft edges (noise-burst clicks read as rain)
    const float ab = absLvl.Next();
    if (ab > 1e-6f) {
        absPh = Wrap(absPh + 17 * dt); absBz = Wrap(absBz + 55 * dt);
        float gate = absGate.Tick(absPh < 0.45f ? 1.f : 0.f);
        float x = gate * (Sin(absBz) + 0.4f * Sin(Wrap(absBz * 2))) * ab;
        l += x; r += x;
    }
    // suspension knocks / kerb thumps (per side): low resonator only
    if (knockL.Live() || knockR.Live()) {
        float el = knockL.Tick(nl, dt), er = knockR.Tick(nr, dt);
        float xl = knL1.Band(el) * 22, xr = knR1.Band(er) * 22;
        l += xl * 0.8f + xr * 0.35f; r += xr * 0.8f + xl * 0.35f;
    }
    // wall impact + scrape
    if (impact.Live() || crEnv > 1e-4f) {
        float e = impact.Tick(rng.N(), dt);
        float thud = impT1.Band(e) * 26 + impT2.Band(e) * 14;
        float crk = impCr.Band(rng.N()) * ngCr * crEnv * Clampf(0.3f + 30 * std::fabs(scrAM.Tick(rng.N())), 0, 2);
        crEnv *= crDec;
        float x = impAmp * (0.55f * thud + 0.25f * crk);
        l += x; r += x;
    }
    const float sp = scrape.Next();
    if (sp > 1e-6f) {
        phScr = Wrap(phScr + 1700 * (1 + 0.05f * rng.N()) * dt);
        float x = sp * (scrBP.Band(rng.N()) * ngScr * Clampf(0.2f + 30 * std::fabs(scrAM.Tick(rng.N())), 0, 2) + 0.3f * Sin(phScr));
        l += x; r += x * 0.9f;
    }
    // gear-change clunk (mechanical, through the floor)
    if (clunk.Live()) { float e = clunk.Tick(rng.N(), dt); float x = clk1.Band(e) * 20 + clk2.Band(e) * 3; l += x; r += x; }
    L += l; R += r;
}

void AudioSynth::Block(const AudioFrame& f, const AudioSettings& st) {
    if (needReset) {   // a NaN got in: rebuild all DSP state (no allocation: placement-new over ourselves)
        AudioStats keep = stats; int rt = rate; SoundBank* b = bank;   // the bank survives (no free here)
        bank = nullptr; this->~AudioSynth(); new (this) AudioSynth(rt);
        stats = keep; bank = b; BindBank();
    }
    const float m = Fin((float)st.master, 0, 1.5f);
    gE.Go(m * Fin((float)st.engine, 0, 1.5f), C(0.05f));
    gT.Go(m * Fin((float)st.tyres, 0, 1.5f), C(0.05f));
    gA.Go(m * Fin((float)st.ambient, 0, 1.5f), C(0.05f));
    roadMul = Fin((float)st.road, 0, 1.5f); windMul = Fin((float)st.wind, 0, 1.5f);
    // EQ: off = flat targets (the bands glide back to 0 dB and then bypass), so toggling never clicks
    eq.SetTargets(st.eqOn ? st.eq : eqZero);
    gPre.Go(st.eqOn ? std::pow(10.f, Fin((float)st.eqPre, -12, 12) / 20) : 1.f, C(0.03f));
    Control(f);
    for (int i = 0; i < kBlock; i++) {
        const float ge = gE.Next(), gt = gT.Next(), ga = gA.Next(), gp = gPre.Next();
        float el, er; Engine(el, er);
        float tl = 0, tr = 0, al = 0, ar = 0;
        Tyres(tl, tr);
        Ambient(al, ar);
        float L = ge * el + gt * tl + ga * al;
        float R = ge * er + gt * tr + ga * ar;
        // DC blocker (asymmetric sources: pops, kerb bumps, saturation)
        float yl = L - dcxL + dcA * dcL, yr = R - dcxR + dcA * dcR;
        dcxL = L; dcxR = R; dcL = yl; dcR = yr;
        buf[2 * i] = yl * gp; buf[2 * i + 1] = yr * gp;
    }
    eq.Process(buf, kBlock, 1 - std::exp(-dtB / 0.025f));
    for (int i = 0; i < kBlock; i++) {
        float L = buf[2 * i], R = buf[2 * i + 1];
        if (!std::isfinite(L) || !std::isfinite(R)) { stats.nanCount++; needReset = true; L = R = 0; dcL = dcR = dcxL = dcxR = 0; eq.Reset(); }
        float a = std::fmax(std::fabs(L), std::fabs(R));
        stats.peakPre = std::fmax(stats.peakPre, a);
        if (a >= 0.999f) stats.clipPre++;
        // peak limiter: instant attack (envelope >= |x| always, so output <= threshold), 150 ms release
        limEnv = a > limEnv ? a : a + (limEnv - a) * limRel;
        const float th = 0.70f, g = limEnv > th ? th / limEnv : 1.f;
        L = Clampf(L * g, -0.98f, 0.98f); R = Clampf(R * g, -0.98f, 0.98f);
        a = std::fmax(std::fabs(L), std::fabs(R));
        stats.peakPost = std::fmax(stats.peakPost, a);
        if (a >= 0.999f) stats.clipPost++;
        stats.samples++;
        buf[2 * i] = L; buf[2 * i + 1] = R;
    }
}

void AudioSynth::Render(const AudioFrame& f, const AudioSettings& st, float* out, int n) {
    const unsigned csr = _mm_getcsr();
    _mm_setcsr(csr | 0x8040);   // flush-to-zero + denormals-are-zero: decaying filters never go denormal
    if (!st.enabled) { std::memset(out, 0, sizeof(float) * 2 * (size_t)n); _mm_setcsr(csr); return; }
    for (int i = 0; i < n; i++) {
        if (bufPos >= kBlock) { Block(f, st); bufPos = 0; }
        out[2 * i] = buf[2 * bufPos]; out[2 * i + 1] = buf[2 * bufPos + 1]; bufPos++;
    }
    _mm_setcsr(csr);
}

// ---------------- Audio (device + seqlock) ----------------
namespace {
template <class T> void SeqWrite(std::atomic<uint32_t>& seq, T& dst, const T& src) {
    const uint32_t s = seq.load(std::memory_order_relaxed);
    seq.store(s + 1, std::memory_order_relaxed);          // odd: write in progress
    std::atomic_thread_fence(std::memory_order_release);
    std::memcpy(&dst, &src, sizeof(T));
    seq.store(s + 2, std::memory_order_release);
}
template <class T> void SeqRead(const std::atomic<uint32_t>& seq, const T& src, T& dst) {
    for (int tries = 0; tries < 4; tries++) {
        const uint32_t a = seq.load(std::memory_order_acquire);
        if (a & 1) { for (int k = 0; k < 32; k++) _mm_pause(); continue; }
        T tmp; std::memcpy(&tmp, &src, sizeof(T));
        std::atomic_thread_fence(std::memory_order_acquire);
        if (seq.load(std::memory_order_relaxed) == a) { dst = tmp; return; }
    }
    // writer kept us out: keep the previous copy (it is at most one buffer old)
}
void DataCb(ma_device* d, void* out, const void*, ma_uint32 frames) {
    static_cast<Audio*>(d->pUserData)->Callback(static_cast<float*>(out), frames);
}
}

bool Audio::Init(const char* soundsDir) {
    if (device_) return true;
    ma_device* d = new (std::nothrow) ma_device;
    if (!d) return false;
    ma_device_config c = ma_device_config_init(ma_device_type_playback);
    c.playback.format = ma_format_f32; c.playback.channels = 2; c.sampleRate = 48000;
    c.periodSizeInMilliseconds = 10; c.performanceProfile = ma_performance_profile_low_latency;
    c.dataCallback = DataCb; c.pUserData = this;
    if (ma_device_init(nullptr, &c, d) != MA_SUCCESS) { delete d; return false; }
    synth_ = new (std::nothrow) AudioSynth((int)d->sampleRate);   // before start: the callback needs it
    if (synth_) {   // optional recordings: loaded now, on this thread, before the callback can run
        try { std::string dir = soundsDir ? std::string(soundsDir) : DataDir() + "sounds\\"; synth_->LoadSounds(dir.c_str()); } catch (...) {}
    }
    if (!synth_ || ma_device_start(d) != MA_SUCCESS) {
        ma_device_uninit(d); delete d; delete synth_; synth_ = nullptr; return false;
    }
    device_ = d;
    return true;
}

void Audio::Shutdown() {
    if (device_) { ma_device* d = static_cast<ma_device*>(device_); ma_device_uninit(d); delete d; device_ = nullptr; }
    delete synth_; synth_ = nullptr;   // only after the device (and its callback thread) is gone
}

bool Audio::Healthy() const {
    if (!device_) return false;
    return ma_device_get_state(static_cast<ma_device*>(device_)) == ma_device_state_started;
}

void Audio::SetSettings(const AudioSettings& s) { SeqWrite(setSeq_, setShared_, s); }
void Audio::Push(const AudioFrame& f) { SeqWrite(seq_, shared_, f); }

void Audio::Callback(float* out, unsigned frames) {
    SeqRead(seq_, shared_, cur_);
    SeqRead(setSeq_, setShared_, setCur_);
    if (!synth_) { std::memset(out, 0, sizeof(float) * 2 * frames); return; }
    synth_->Render(cur_, setCur_, out, (int)frames);
}

AudioSynth* Audio::CreateOffline(int rate, const char* soundsDir) {
    AudioSynth* s = new (std::nothrow) AudioSynth(rate);
    if (s && soundsDir) s->LoadSounds(soundsDir);
    return s;
}
int Audio::SamplesLoaded() const { return synth_ ? synth_->Loaded() : 0; }
void Audio::RenderOffline(AudioSynth* s, const AudioFrame& f, const AudioSettings& set, float* out, int n) {
    if (s) s->Render(f, set, out, n); else std::memset(out, 0, sizeof(float) * 2 * (size_t)n);
}
void Audio::DestroyOffline(AudioSynth* s) { delete s; }
void Audio::OfflineWindOnly(AudioSynth* s, bool on) { if (s) s->SetWindOnly(on); }
int Audio::OfflineEqActiveBands(AudioSynth* s) { return s ? s->EqActive() : 0; }
AudioStats Audio::OfflineStats(AudioSynth* s, bool reset) {
    if (!s) return {};
    AudioStats r = s->stats; r.samplesLoaded = s->Loaded();
    if (reset) s->stats = {};
    return r;
}
