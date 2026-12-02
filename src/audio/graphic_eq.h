#pragma once
// 31-band graphic equaliser: ISO 1/3-octave centres 20 Hz .. 20 kHz, +-12 dB per band.
//
// Each band is an RBJ peaking biquad with a fixed (constant-Q) bandwidth of 1/2 octave (Q ~2.87), defined
// in the digital domain (the RBJ "BW" form, so the top bands keep their width near Nyquist). Neighbouring
// bands overlap, so the slider values are not used as filter gains directly: an interaction matrix
// (response of every band at every centre) maps the slider curve to filter gains, refined by two
// fixed-point iterations on the exact response, so the curve passes through every slider value
// (audio_test: within 0.05 dB for smooth curves) with < 1 dB ripple between centres.
//
// Audio-thread rules: no allocation, all state in fixed arrays; Design() runs only when the targets
// change (~0.05 ms), Process() smooths the filter gains (25 ms one-pole per 32-sample block, coefficients
// recomputed only for moving bands) so dragging a slider never zippers or clicks; bands that are flat
// (target 0 and settled) are bypassed entirely, so a flat EQ costs nothing and is bit-transparent.
// State and coefficients are double: the 20-40 Hz bands at 48 kHz need it.
#include <cmath>
#include <cstring>

namespace geq {

constexpr int kBands = 31;
constexpr double kCentre[kBands] = {20, 25, 31.5, 40, 50, 63, 80, 100, 125, 160, 200, 250, 315, 400, 500, 630, 800,
                                    1000, 1250, 1600, 2000, 2500, 3150, 4000, 5000, 6300, 8000, 10000, 12500, 16000, 20000};
constexpr const char* kLabel[kBands] = {"20", "25", "31", "40", "50", "63", "80", "100", "125", "160", "200", "250", "315", "400", "500", "630", "800",
                                        "1k", "1.2k", "1.6k", "2k", "2.5k", "3.1k", "4k", "5k", "6.3k", "8k", "10k", "12k", "16k", "20k"};
// Presets (also used by audio_test): dB per band, plus the output gain that keeps the level about the same
struct Preset { const char* name; double pre; double db[kBands]; };
constexpr int kPresetCount = 4;
constexpr Preset kPresets[kPresetCount] = {
    {"Flat (reset)", 0, {}},
    // deep tones: a broad low shelf, +6 dB from 31 to 63 Hz easing to 0 by 250 Hz (engine body, road rumble)
    {"Deep tones (more bass)", -2, {4, 5, 6, 6, 6, 6, 5, 4, 3, 2, 1, 0.5}},
    // the wind is a broad roar under the engine around 0.5-2 kHz; hiss is the top octave and a half
    {"Less wind / hiss", 0, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, -1, -2, -3, -3.5, -3.5, -3, -2.5, -2, -1.5, -1, -1.5, -2.5, -3.5, -4.5, -5.5, -6, -6, -6}},
    // headphones: no room gain in the low end; tame the 2.5-4 kHz presence peak most headphones have
    {"Headphones", -1, {3, 3, 3, 3, 2.5, 2, 1.5, 1, 0.5, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, -0.5, -1.5, -2.5, -2.5, -1.5, -1, -1.5, -2, -2, -2, -2}},
};

constexpr double kBwOct = 0.5;       // band width (octaves) of each peaking filter
constexpr double kMaxDb = 12;        // slider range
constexpr double kMaxFilterDb = 24;  // filter gain clamp (a zig-zag of +-12 dB a third apart is not reachable)

class GraphicEq {
public:
    explicit GraphicEq(double fs = 48000) { Init(fs); }
    void Init(double fs) {
        fs_ = fs > 8000 ? fs : 48000;
        n_ = 0;
        for (int b = 0; b < kBands; b++) if (kCentre[b] < 0.46 * fs_) n_ = b + 1;   // bands above ~0.46 fs: off
        for (int b = 0; b < kBands; b++) {
            const double w0 = 2 * kPi_ * kCentre[b] / fs_;
            cw_[b] = std::cos(w0);
            alpha_[b] = std::sin(w0) * std::sinh(0.5 * std::log(2.0) * kBwOct * w0 / std::sin(w0));
            const double w = 2 * kPi_ * kCentre[b] / fs_;
            c1_[b] = std::cos(w); c2_[b] = std::cos(2 * w);
        }
        // interaction matrix at a 12 dB prototype gain, LU-factorised once (partial pivoting)
        const double gp = 12;
        for (int c = 0; c < n_; c++)
            for (int b = 0; b < n_; b++) lu_[c][b] = BandDb(b, gp, c1_[c], c2_[c]) / gp;
        for (int i = 0; i < n_; i++) piv_[i] = i;
        for (int i = 0; i < n_; i++) {
            int p = i;
            for (int k = i + 1; k < n_; k++) if (std::fabs(lu_[k][i]) > std::fabs(lu_[p][i])) p = k;
            if (p != i) { for (int j = 0; j < n_; j++) { double t = lu_[i][j]; lu_[i][j] = lu_[p][j]; lu_[p][j] = t; } int t = piv_[i]; piv_[i] = piv_[p]; piv_[p] = t; }
            for (int k = i + 1; k < n_; k++) {
                lu_[k][i] /= lu_[i][i];
                for (int j = i + 1; j < n_; j++) lu_[k][j] -= lu_[k][i] * lu_[i][j];
            }
        }
        Reset();
        for (int b = 0; b < kBands; b++) { tgt_[b] = gain_[b] = cur_[b] = 0; SetCoef(b, 0); }
        designed_ = false;
    }
    void Reset() { std::memset(z_, 0, sizeof z_); }

    // Slider curve (dB per band, clamped to +-12) -> filter gains. Returns true if anything changed.
    bool SetTargets(const double* db) {
        bool same = designed_;
        for (int b = 0; b < kBands; b++) {
            double v = std::isfinite(db[b]) ? db[b] : 0; v = v < -kMaxDb ? -kMaxDb : (v > kMaxDb ? kMaxDb : v);
            if (v != tgt_[b]) same = false;
            tgt_[b] = v;
        }
        if (same) return false;
        Design();
        designed_ = true;
        return true;
    }
    const double* FilterGains() const { return gain_; }

    // Exact magnitude response (dB) of the designed filter gains at frequency f (UI curve, tests).
    double ResponseDb(double f) const { return ResponseDbOf(gain_, f); }
    // ... of the gains the audio is using right now (after smoothing)
    double LiveResponseDb(double f) const { return ResponseDbOf(cur_, f); }

    // Process an interleaved stereo block in place (n <= any). Call once per block; smoothing steps per call
    // by `smooth` (0..1, one-pole coefficient toward the designed gains).
    void Process(float* lr, int n, double smooth) {
        for (int b = 0; b < n_; b++) {
            double g = cur_[b];
            if (g != gain_[b]) {
                g += (gain_[b] - g) * smooth;
                if (std::fabs(g - gain_[b]) < 1e-4) g = gain_[b];
                cur_[b] = g; SetCoef(b, g);
            }
            if (g == 0) {   // flat and settled: bypassed (state cleared so a later change starts clean)
                if (live_[b]) { live_[b] = false; std::memset(z_[b], 0, sizeof z_[b]); }
                continue;
            }
            live_[b] = true;
            const double b0 = k_[b][0], b1 = k_[b][1], b2 = k_[b][2], a1 = k_[b][3], a2 = k_[b][4];
            for (int ch = 0; ch < 2; ch++) {
                double s1 = z_[b][ch][0], s2 = z_[b][ch][1];
                float* p = lr + ch;
                for (int i = 0; i < n; i++, p += 2) {   // transposed direct form II
                    const double x = *p, y = b0 * x + s1;
                    s1 = b1 * x - a1 * y + s2;
                    s2 = b2 * x - a2 * y;
                    *p = (float)y;
                }
                z_[b][ch][0] = s1; z_[b][ch][1] = s2;
            }
        }
    }
    int ActiveBands() const { int k = 0; for (int b = 0; b < n_; b++) k += live_[b]; return k; }
    int Bands() const { return n_; }

private:
    static constexpr double kPi_ = 3.14159265358979323846;
    // RBJ peaking biquad, a0-normalised
    void Coef(int b, double db, double* k) const {
        const double A = std::pow(10.0, db / 40), al = alpha_[b], a0 = 1 + al / A;
        k[0] = (1 + al * A) / a0; k[1] = -2 * cw_[b] / a0; k[2] = (1 - al * A) / a0;
        k[3] = -2 * cw_[b] / a0; k[4] = (1 - al / A) / a0;
    }
    void SetCoef(int b, double db) { Coef(b, db, k_[b]); }
    // |H|^2 of band b at gain db, at the frequency with cos(w) = c1, cos(2w) = c2
    double BandPow(int b, double db, double c1, double c2) const {
        double k[5]; Coef(b, db, k);
        const double num = k[0] * k[0] + k[1] * k[1] + k[2] * k[2] + 2 * (k[0] * k[1] + k[1] * k[2]) * c1 + 2 * k[0] * k[2] * c2;
        const double den = 1 + k[3] * k[3] + k[4] * k[4] + 2 * (k[3] + k[3] * k[4]) * c1 + 2 * k[4] * c2;
        return num / den;
    }
    double BandDb(int b, double db, double c1, double c2) const { return 10 * std::log10(BandPow(b, db, c1, c2)); }
    double ResponseDbOf(const double* g, double f) const {
        if (f <= 0 || f >= 0.5 * fs_) return 0;
        const double w = 2 * kPi_ * f / fs_, c1 = std::cos(w), c2 = std::cos(2 * w);
        double p = 1;
        for (int b = 0; b < n_; b++) if (g[b] != 0) p *= BandPow(b, g[b], c1, c2);
        return 10 * std::log10(p);
    }
    void Solve(double* x) const {   // in place: x = B^-1 x
        double y[kBands];
        for (int i = 0; i < n_; i++) y[i] = x[piv_[i]];
        for (int i = 0; i < n_; i++) for (int j = 0; j < i; j++) y[i] -= lu_[i][j] * y[j];
        for (int i = n_ - 1; i >= 0; i--) { for (int j = i + 1; j < n_; j++) y[i] -= lu_[i][j] * y[j]; y[i] /= lu_[i][i]; }
        for (int i = 0; i < n_; i++) x[i] = y[i];
    }
    void Design() {
        bool flat = true;
        for (int b = 0; b < n_; b++) flat &= tgt_[b] == 0;
        if (flat) { for (int b = 0; b < kBands; b++) gain_[b] = 0; return; }
        double g[kBands];
        for (int b = 0; b < n_; b++) g[b] = tgt_[b];
        Solve(g);
        for (int it = 0; it < 2; it++) {
            double e[kBands];
            for (int c = 0; c < n_; c++) {
                double p = 1;
                for (int b = 0; b < n_; b++) p *= BandPow(b, g[b], c1_[c], c2_[c]);
                e[c] = tgt_[c] - 10 * std::log10(p);
            }
            Solve(e);
            for (int b = 0; b < n_; b++) g[b] += e[b];
        }
        for (int b = 0; b < kBands; b++) {
            double v = b < n_ && std::isfinite(g[b]) ? g[b] : 0;
            v = v < -kMaxFilterDb ? -kMaxFilterDb : (v > kMaxFilterDb ? kMaxFilterDb : v);
            if (std::fabs(v) < 1e-6) v = 0;
            gain_[b] = v;
        }
    }

    double fs_ = 48000;
    int n_ = kBands;
    double cw_[kBands] = {}, alpha_[kBands] = {}, c1_[kBands] = {}, c2_[kBands] = {};
    double lu_[kBands][kBands] = {}; int piv_[kBands] = {};
    double tgt_[kBands] = {}, gain_[kBands] = {}, cur_[kBands] = {};
    double k_[kBands][5] = {};
    double z_[kBands][2][2] = {};
    bool live_[kBands] = {};
    bool designed_ = false;
};

}  // namespace geq
