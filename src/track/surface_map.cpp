#include "surface_map.h"
#include "track.h"
#include <cmath>
#include <algorithm>

const char* RoadTypeName(int t) {
    static const char* k[RS_COUNT] = {"asphalt", "rubber", "dusty", "paint", "patch", "seam", "ripple"};
    return t >= 0 && t < RS_COUNT ? k[t] : "?";
}

namespace {
constexpr double kLane = 3.6;   // paving lane width: longitudinal joints at t = k * kLane (mirrored in the shader)
struct Rng { // splitmix64: deterministic on every compiler / platform
    uint64_t s;
    uint64_t Next() { uint64_t z = (s += 0x9E3779B97F4A7C15ull); z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull; z = (z ^ (z >> 27)) * 0x94D049BB133111EBull; return z ^ (z >> 31); }
    double U() { return (Next() >> 11) * (1.0 / 9007199254740992.0); }
};
struct Patch { double s0, s1, t0, t1; };
inline uint8_t Q(double v) { return (uint8_t)Clamp((int)std::lround(v), 0, 255); }
}

double SurfaceMap::AgeAt(double s) const {
    if (rows_ == 0 || !std::isfinite(s)) return 0.5;
    double f = std::fmod(s, len_); if (f < 0) f += len_;
    double r = f / kRowStep; int i = (int)r; double u = r - i;
    return Lerp((double)age_[i % rows_], (double)age_[(i + 1) % rows_], u);
}

void SurfaceMap::Build(const Track& tr, const std::vector<double>& lineIn, const SurfaceConfig& cfg) {
    const int n = (int)tr.pts.size();
    rows_ = 0; cell_.clear(); rowd_.clear(); age_.clear(); hw_.clear();
    if (n < 8 || tr.length <= 10) return;
    len_ = tr.length; cfg_ = cfg;
    rows_ = (int)std::ceil(len_ / kRowStep);
    std::vector<double> line(n, 0.0);
    if ((int)lineIn.size() == n) line = lineIn;

    // ---- per track point: line curvature -> crude speed profile -> braking zones ----
    // (generic GT3 numbers: only *where* the braking zones are matters, not the exact speeds)
    std::vector<double> kl(n), vmax(n), v(n), brakeP(n, 0.0);
    auto LP = [&](int i) { i = (i % n + n) % n; return tr.pts[i].p + tr.pts[i].right * line[i]; };
    for (int i = 0; i < n; i++) {
        V3 a = LP(i - 4), b = LP(i), c = LP(i + 4);
        double ha = std::atan2(b.x - a.x, b.z - a.z), hb = std::atan2(c.x - b.x, c.z - b.z);
        double dl = 0.5 * (Len(V3{b.x - a.x, 0, b.z - a.z}) + Len(V3{c.x - b.x, 0, c.z - b.z}));
        kl[i] = std::remainder(hb - ha, 2 * kPi) / std::max(0.5, dl);
    }
    const double mu = 1.45, ka = 0.0012, G = 9.81;
    for (int i = 0; i < n; i++) {
        double k = 0; for (int j = -2; j <= 2; j++) k = std::max(k, std::fabs(kl[(i + j + n) % n]));
        double den = k - mu * ka;
        vmax[i] = den > 1e-6 ? std::min(80.0, std::sqrt(mu * G / den)) : 80.0;
    }
    v = vmax;
    auto segL = [&](int i) { return Len(tr.pts[(i + 1) % n].p - tr.pts[i].p); };
    for (int pass = 0; pass < 2; pass++) {
        for (int ii = 2 * n; ii > 0; ii--) { int i = ii % n, j = (i + 1) % n; v[i] = std::min(v[i], std::sqrt(v[j] * v[j] + 2 * 14.0 * segL(i))); }
        for (int ii = 1; ii <= 2 * n; ii++) { int i = ii % n, j = (i - 1 + n) % n; v[i] = std::min(v[i], std::sqrt(v[j] * v[j] + 2 * 5.0 * segL(j))); }
    }
    // braking zone = stretch where the speed falls; weight by how much speed the zone sheds
    for (int i = 0; i < n;) {
        int j = i; while (j < 2 * n && v[(j + 1) % n] < v[j % n] - 1e-3) j++;
        if (j > i) {
            double drop = v[i % n] - v[j % n];
            double w = Smoothstep(10.0, 30.0, drop);
            if (w > 0) {
                double zl = 0; for (int k = i; k < j; k++) zl += segL(k % n);
                double acc = 0;
                for (int k = i; k <= j; k++) {
                    double x = zl > 0 ? acc / zl : 1;  // 0 at the braking point .. 1 at turn-in
                    brakeP[k % n] = std::max(brakeP[k % n], w * Smoothstep(0.0, 0.15, x) * (1 - Smoothstep(0.92, 1.0, x)) * (0.6 + 0.4 * x));
                    acc += segL(k % n);
                }
            }
            i = j + 1;
        } else i++;
    }

    // ---- per row: interpolated geometry ----
    std::vector<double> rLine(rows_), rCurv(rows_), rBrake(rows_);
    age_.resize(rows_); hw_.resize(rows_); rowd_.resize(rows_);
    {
        int i = 0;
        for (int r = 0; r < rows_; r++) {
            double s = r * kRowStep;
            while (i + 1 < n && tr.pts[i + 1].s <= s) i++;
            int j = (i + 1) % n;
            double sj = i + 1 < n ? tr.pts[j].s : len_, seg = sj - tr.pts[i].s;
            double u = seg > 0 ? Clamp((s - tr.pts[i].s) / seg, 0.0, 1.0) : 0;
            hw_[r] = (float)Lerp(tr.pts[i].halfWidth, tr.pts[j].halfWidth, u);
            rLine[r] = Lerp(line[i], line[j], u);
            double k = 0; for (int q = -5; q <= 5; q++) { double c = tr.curv.empty() ? 0 : tr.curv[(i + q + n) % n]; if (std::fabs(c) > std::fabs(k)) k = c; }
            rCurv[r] = k;
            rBrake[r] = Lerp(brakeP[i], brakeP[j], u);
            double a = 0.5;
            if (!cfg.ageS.empty() && cfg.ageS.size() == cfg.ageV.size()) {
                const auto& S = cfg.ageS; const auto& A = cfg.ageV; size_t m = S.size();
                if (s <= S[0] || s >= S[m - 1]) { // wrap between the last and first knot
                    double span = S[0] + len_ - S[m - 1], x = s >= S[m - 1] ? s - S[m - 1] : s + len_ - S[m - 1];
                    a = span > 0 ? Lerp(A[m - 1], A[0], x / span) : A[0];
                } else { size_t k = 1; while (S[k] < s) k++; a = Lerp(A[k - 1], A[k], (s - S[k - 1]) / std::max(1e-6, S[k] - S[k - 1])); }
            }
            age_[r] = (float)Clamp(a, 0.0, 1.0);
            // B: racing-line offset (t / 20 m + 0.5) for the shader (oil drips along the line in braking zones)
            rowd_[r] = Q(age_[r] * 255) | (Q(hw_[r] / 10.0 * 255) << 8) | (Q((rLine[r] / 20.0 + 0.5) * 255) << 16);
        }
    }

    // ---- repair patches (older surface: more of them) ----
    Rng rng{0x5EEDull * 1000003ull + cfg.seed * 7919ull + (uint64_t)std::llround(len_ * 10)};
    std::vector<Patch> patches;
    for (double b = 20; b + 60 < len_ - 10; b += 60) {
        double age = AgeAt(b + 30);
        double p = rng.U(), L = 3 + 22 * rng.U(), off = rng.U(), kind = rng.U(), c = rng.U(), w = rng.U(), lane = rng.U();
        if (p > 0.06 + 0.34 * age) continue;
        double s0 = b + off * (60 - L);
        int r0 = Clamp((int)(s0 / kRowStep), 0, rows_ - 1);
        double hw = hw_[r0];
        Patch q; q.s0 = std::round(s0 / kRowStep) * kRowStep; q.s1 = q.s0 + std::round(L / kRowStep) * kRowStep;
        if (kind < 0.6) { // one paving lane, edge to joint
            int nl = (int)std::floor(hw / kLane) + 1, k = (int)std::floor(lane * 2 * nl) - nl;
            q.t0 = std::max(-hw, k * kLane); q.t1 = std::min(hw, (k + 1) * kLane);
            if (q.t1 - q.t0 < 1.0) continue;
        } else {          // a local repair
            double cw = 0.8 + 2.4 * w, cc = (c * 2 - 1) * std::max(0.0, hw - cw * 0.5 - 0.3);
            q.t0 = cc - cw * 0.5; q.t1 = cc + cw * 0.5;
        }
        patches.push_back(q);
    }
    // ---- transverse joints: each paving lane has its own run lengths (staggered between lanes) ----
    const int kLanes = 6, laneMin = -3; // lanes k = -3..2 cover t = -10.8..+7.2 (wide enough for any road here)
    std::vector<std::vector<double>> joints(kLanes);
    for (int l = 0; l < kLanes; l++) {
        double s = 0;
        for (;;) {
            s += 90 + 130 * rng.U();
            if (s > len_ - 30) break;
            joints[l].push_back(std::round(s / kRowStep) * kRowStep);
        }
        joints[l].push_back(len_ + 0.0); // the lap seam (finish line area) counts as a joint too
    }

    // ---- cells ----
    cell_.assign((size_t)rows_ * kCols, 0);
    size_t pFirst = 0;
    for (int r = 0; r < rows_; r++) {
        double s = r * kRowStep, hw = hw_[r], o = rLine[r], k = rCurv[r], bz = rBrake[r];
        while (pFirst < patches.size() && patches[pFirst].s1 + 3 < s) pFirst++;
        for (int c = 0; c < kCols; c++) {
            double t = (c - kCols / 2) * kColStep;
            double d = t - o;
            // rubber: two tyre tracks ~1.6 m apart + a broad band where many lines overlap
            double tr1 = std::exp(-(d - 0.8) * (d - 0.8) / (2 * 0.45 * 0.45)), tr2 = std::exp(-(d + 0.8) * (d + 0.8) / (2 * 0.45 * 0.45));
            double rub = Clamp(0.85 * std::max(tr1, tr2) + 0.35 * std::exp(-d * d / (2 * 1.8 * 1.8)), 0.0, 1.0);
            // dust: away from the line, worst near the edges; marbles outside the line in corners
            double dust = Smoothstep(2.8, 5.0, std::fabs(d)) * (0.55 + 0.45 * Smoothstep(hw - 2.5, hw - 0.3, std::fabs(t)));
            double ak = std::fabs(k);
            if (ak > 1.0 / 250) {
                double outside = k > 0 ? -d : d; // right-hander: the outside is to the left of the line
                dust = std::max(dust, Smoothstep(1.7, 3.2, outside) * Smoothstep(1.0 / 250, 1.0 / 70, ak));
            }
            double wear = Clamp(rub - dust, -1.0, 1.0);
            // patch signed distance (box SDF in the s-t plane)
            double sd = 2.0;
            for (size_t q = pFirst; q < patches.size() && patches[q].s0 - 3 < s; q++) {
                const Patch& P = patches[q];
                double cx = 0.5 * (P.s0 + P.s1), cy = 0.5 * (P.t0 + P.t1), hx = 0.5 * (P.s1 - P.s0), hy = 0.5 * (P.t1 - P.t0);
                double qx = std::fabs(s - cx) - hx, qy = std::fabs(t - cy) - hy;
                double out = std::sqrt(std::max(qx, 0.0) * std::max(qx, 0.0) + std::max(qy, 0.0) * std::max(qy, 0.0));
                sd = std::min(sd, out + std::min(std::max(qx, qy), 0.0));
            }
            if (std::fabs(t) > hw) sd = std::max(sd, 0.3); // patches stop at the road edge
            // braking zone (felt / visible around the racing line)
            double br = bz * std::exp(-d * d / (2 * 1.5 * 1.5));
            // transverse joint distance in this cell's lane
            int lane = Clamp((int)std::floor(t / kLane) - laneMin, 0, kLanes - 1);
            const auto& J = joints[lane];
            double jd = 1.0;
            {
                auto it = std::lower_bound(J.begin(), J.end(), s);
                if (it != J.end()) jd = std::min(jd, *it - s);
                if (it != J.begin()) jd = std::min(jd, s - *(it - 1));
                if (s < 1.0) jd = std::min(jd, s); // joint at s = 0 (wrap)
            }
            cell_[(size_t)r * kCols + c] = Q(128 + 127 * wear) | (Q(128 + 64 * Clamp(sd, -2.0, 1.98)) << 8) | (Q(255 * Clamp(br, 0.0, 1.0)) << 16) | (Q(255 * jd) << 24);
        }
    }
}

void SurfaceMap::Fetch(double s, double t, double out[4]) const {
    if (!std::isfinite(s) || !std::isfinite(t)) { out[0] = 0; out[1] = 2; out[2] = 0; out[3] = 1; return; }
    double f = std::fmod(s, len_); if (f < 0) f += len_;
    double ry = f / kRowStep, cx = Clamp(t / kColStep + kCols / 2, 0.0, kCols - 1.0001);
    int r0 = (int)ry, c0 = (int)cx; double v = ry - r0, u = cx - c0;
    r0 %= rows_; int r1 = (r0 + 1) % rows_;
    const uint32_t* a = &cell_[(size_t)r0 * kCols + c0]; const uint32_t* b = &cell_[(size_t)r1 * kCols + c0];
    for (int ch = 0; ch < 4; ch++) {
        int sh = ch * 8;
        double x0 = Lerp((double)((a[0] >> sh) & 255), (double)((a[1] >> sh) & 255), u);
        double x1 = Lerp((double)((b[0] >> sh) & 255), (double)((b[1] >> sh) & 255), u);
        out[ch] = Lerp(x0, x1, v);
    }
    out[0] = (out[0] - 128) / 127.0;       // wear -1..1
    out[1] = (out[1] - 128) / 64.0;        // patch SDF (m)
    out[2] = out[2] / 255.0;               // brake 0..1
    out[3] = out[3] / 255.0;               // joint distance (m)
}

RoadSample SurfaceMap::Sample(double s, double t) const {
    RoadSample o;
    if (rows_ == 0 || !std::isfinite(s) || !std::isfinite(t)) return o;
    double ch[4]; Fetch(s, t, ch);
    double f = std::fmod(s, len_); if (f < 0) f += len_;
    double ry = f / kRowStep; int r0 = (int)ry % rows_;
    double hw = Lerp((double)hw_[r0], (double)hw_[(r0 + 1) % rows_], ry - (int)ry);
    o.age = AgeAt(s);
    o.rubber = std::max(0.0, ch[0]); o.dust = std::max(0.0, -ch[0]);
    o.patch = Smoothstep(0.05, -0.05, ch[1]);
    o.brake = ch[2];
    double dl = std::fabs(t - kLane * std::round(t / kLane));
    double jd = std::min(ch[3], std::fabs(t) < hw - 0.5 ? dl : 1.0);
    o.seam = 1 - Smoothstep(0.0, 0.15, jd);
    // paint: fraction of the line under a ~0.3 m wide tyre footprint (edge lines + start/finish line)
    auto overlap = [](double a0, double a1, double b0, double b1) { return std::max(0.0, std::min(a1, b1) - std::max(a0, b0)); };
    double at = std::fabs(t), pc = hw - kPaintInset;
    double paint = overlap(at - 0.15, at + 0.15, pc - kPaintHalf, pc + kPaintHalf) / (2 * kPaintHalf);
    if (at < hw - 0.2) paint = std::max(paint, overlap(f - 0.15, f + 0.15, kStartLine0, kStartLine1) / 0.3);
    o.paint = Clamp(paint, 0.0, 1.0);
    const SurfaceConfig& d = cfg_;
    o.grip = Clamp(1 + d.gripRubber * o.rubber + d.gripDust * o.dust + d.gripPaint * o.paint + d.gripPatch * o.patch, 0.80, 1.05);
    o.rough = (0.55 + 1.0 * o.age) * (1 - 0.4 * o.patch) + 0.4 * o.brake + 0.3 * o.seam;
    if (o.paint > 0.3) o.type = RS_PAINT;
    else if (o.seam > 0.5) o.type = RS_SEAM;
    else if (o.patch > 0.5) o.type = RS_PATCH;
    else if (o.brake > 0.3) o.type = RS_RIPPLE;
    else if (o.rubber > 0.5) o.type = RS_RUBBER;
    else if (o.dust > 0.4) o.type = RS_DUSTY;
    return o;
}

double SurfaceMap::Bump(double s, double t, double x, double z) const {
    if (rows_ == 0 || !std::isfinite(s) || !std::isfinite(t)) return 0.0006 * RoadNoise(x, z, 1.5);
    double ch[4]; Fetch(s, t, ch);
    double age = AgeAt(s);
    double patch = Smoothstep(0.12, -0.12, ch[1]);
    double rough = (0.55 + 1.0 * age) * (1 - 0.4 * patch);
    // fine texture (as the old flat asphalt at rough 1), plus waviness that grows with age (squared: a settled,
    // patched old public-road base is wavy at 2-10 m, a fresh racing surface barely is). The waviness is what
    // the chassis and the camera feel on the Mountain; Conrod's fresh tarmac stays smooth even at 280 km/h.
    const double a2 = age * age;
    double h = 0.0006 * rough * RoadNoise(x, z, 1.5)
             + (0.0004 * age + 0.0020 * a2) * RoadNoise(x * 0.9 + 31.7, z * 0.9 - 17.3, 6.0)
             + 0.0007 * a2 * RoadNoise(x * 1.1 - 5.3, z * 1.1 + 12.9, 2.5);
    double jd = ch[3];                                                   // transverse joint: rounded dip
    if (jd < 0.15) h -= (0.0010 + 0.0016 * age) * 0.5 * (1 + std::cos(kPi * jd / 0.15));
    double f = std::fmod(s, len_); if (f < 0) f += len_;
    double ry = f / kRowStep; int r0 = (int)ry % rows_;
    double hw = Lerp((double)hw_[r0], (double)hw_[(r0 + 1) % rows_], ry - (int)ry);
    double dl = std::fabs(t - kLane * std::round(t / kLane));             // longitudinal lane joint: shallow
    if (dl < 0.12 && std::fabs(t) < hw - 0.5) h -= 0.0005 * 0.5 * (1 + std::cos(kPi * dl / 0.12));
    h += 0.0015 * patch;                                                 // patches sit a little proud
    double br = ch[2];
    if (br > 0.01) { // braking ripples: quasi-periodic (~1.2 m, wandering phase, so no pure tone)
        double ph = 2 * kPi * f / 1.2 + 3.0 * RoadNoise(f * 0.05, t * 0.05 + 7.7, 1.0);
        h += 0.0025 * br * (0.65 + 0.35 * RoadNoise(x, z, 3.0)) * std::sin(ph);
    }
    return h;
}

uint32_t SurfaceMap::Hash() const {
    uint32_t h = 2166136261u;
    auto mix = [&](uint32_t v) { for (int k = 0; k < 4; k++) { h ^= (v >> (8 * k)) & 255; h *= 16777619u; } };
    for (uint32_t v : cell_) mix(v);
    for (uint32_t v : rowd_) mix(v);
    return h;
}
