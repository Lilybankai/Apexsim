#include "racing_line.h"
#include "track.h"
#include <cmath>
#include <cstdio>
#include <cstring>

void RacingLineBounds(const Track& t, std::vector<double>& lo, std::vector<double>& hi) {
    const int n = (int)t.pts.size();
    lo.assign(n, 0); hi.assign(n, 0);
    for (int i = 0; i < n; i++) {
        const TrackPoint& q = t.pts[i];
        // car half width (1.02) + margin; more where a wall is close to the edge (a tracking error there is a hit)
        const double mL = 1.30 + (q.wallL - q.halfWidth < 2.0 ? 0.45 : 0.0), mR = 1.30 + (q.wallR - q.halfWidth < 2.0 ? 0.45 : 0.0);
        lo[i] = -(q.halfWidth - mL + 0.4 * q.kerbL); hi[i] = q.halfWidth - mR + 0.4 * q.kerbR;
        if (lo[i] > hi[i]) lo[i] = hi[i] = 0;
    }
    // erode + smooth the bounds (+-20 m) so a line riding the edge doesn't inherit width steps as curvature
    const int R = 10;
    std::vector<double> l2(n), h2(n);
    for (int i = 0; i < n; i++) {
        double a = -1e9, b = 1e9;
        for (int k = -R; k <= R; k++) { a = std::max(a, lo[(i + k + n) % n]); b = std::min(b, hi[(i + k + n) % n]); }
        l2[i] = a; h2[i] = b;
    }
    for (int i = 0; i < n; i++) {
        double a = 0, b = 0;
        for (int k = -R; k <= R; k++) { a += l2[(i + k + n) % n]; b += h2[(i + k + n) % n]; }
        lo[i] = std::max(lo[i], a / (2 * R + 1)); hi[i] = std::min(hi[i], b / (2 * R + 1));
        if (lo[i] > hi[i]) lo[i] = hi[i] = 0.5 * (lo[i] + hi[i]);
    }
}

// Menger curvature of three points in the ground plane (sign consistent: + = right-hander)
static double Menger(const V3& a, const V3& b, const V3& c) {
    double ux = b.x - a.x, uz = b.z - a.z, vx = c.x - b.x, vz = c.z - b.z;
    double d = std::sqrt((ux * ux + uz * uz) * (vx * vx + vz * vz) * ((c.x - a.x) * (c.x - a.x) + (c.z - a.z) * (c.z - a.z)));
    return d > 1e-12 ? 2 * (uz * vx - ux * vz) / d : 0.0;
}

// K1999-style relaxation: move each point laterally until its curvature is the mean of its neighbours'
// (-> piecewise-constant curvature, i.e. the min-curvature line). Uses true geometric curvature, so
// there is no bias toward the inside of corners. Coarse-to-fine strides 32..1.
void MinCurvatureLine(const Track& t, const std::vector<double>& lo, const std::vector<double>& hi, std::vector<double>& o) {
    const int n = (int)t.pts.size();
    o.assign(n, 0.0);
    auto P = [&](int i, double d = 0) { i = (i % n + n) % n; return t.pts[i].p + t.pts[i].right * (o[i] + d); };
    for (int stride = 32; stride >= 1; stride /= 2) {
        if (stride < 32)
            for (int i = stride; i < n; i += 2 * stride) o[i] = Clamp(0.5 * (o[i - stride] + o[(i + stride) % n]), lo[i], hi[i]);
        const int iters = stride >= 4 ? 400 : 200;
        for (int it = 0; it < iters; it++)
            for (int i = 0; i < n; i += stride) {
                V3 pp = P(i - 2 * stride), pv = P(i - stride), pc = P(i), nx = P(i + stride), nn = P(i + 2 * stride);
                double kt = 0.5 * (Menger(pp, pv, pc) + Menger(pc, nx, nn));
                double k0 = Menger(pv, pc, nx), dk = (Menger(pv, P(i, 0.01), nx) - k0) / 0.01;
                if (std::fabs(dk) > 1e-9) o[i] = Clamp(o[i] + 0.9 * (kt - k0) / dk, lo[i], hi[i]);
            }
    }
}

void LineCurvature(const Track& t, const std::vector<double>& o, int h, std::vector<double>& k) {
    const int n = (int)t.pts.size();
    k.assign(n, 0.0);
    auto P = [&](int i) { i = (i % n + n) % n; return t.pts[i].p + t.pts[i].right * o[i]; };
    for (int i = 0; i < n; i++) {
        V3 a = P(i - h), b = P(i), c = P(i + h);
        double ha = std::atan2(b.x - a.x, b.z - a.z), hb = std::atan2(c.x - b.x, c.z - b.z);
        double dl = 0.5 * (Len(V3{b.x - a.x, 0, b.z - a.z}) + Len(V3{c.x - b.x, 0, c.z - b.z}));
        k[i] = std::remainder(hb - ha, 2 * kPi) / std::max(0.5, dl);
    }
}

uint32_t TrackGeomHash(const Track& t) {
    uint32_t h = 2166136261u;
    auto mix = [&](double v) { long long q = std::llround(v * 100); for (int k = 0; k < 8; k++) { h ^= (uint32_t)((q >> (8 * k)) & 255); h *= 16777619u; } };
    for (auto& p : t.pts) { mix(p.p.x); mix(p.p.z); mix(p.halfWidth); mix(p.kerbL); mix(p.kerbR); mix(p.wallL); mix(p.wallR); }
    return h;
}

bool LoadRacingLine(const std::string& path, const Track& t, std::vector<double>& o, std::vector<double>* v, std::string* why) {
    FILE* f = fopen(path.c_str(), "r");
    if (!f) { if (why) *why = "no " + path; return false; }
    char line[256]; unsigned hash = 0; int n = 0; double lap = 0;
    bool ok = fgets(line, sizeof line, f) && sscanf(line, "# hash %x n %d lap %lf", &hash, &n, &lap) >= 2;
    if (ok && (n != (int)t.pts.size() || hash != TrackGeomHash(t))) { ok = false; if (why) *why = "stale line.csv (track geometry changed: re-bake with physics_test -bakeline)"; }
    else if (!ok && why) *why = "bad header in " + path;
    std::vector<double> oo, vv;
    while (ok && fgets(line, sizeof line, f)) {
        if (line[0] == '#') continue;
        double a = 0, b = 0; int c = sscanf(line, "%lf,%lf", &a, &b);
        if (c >= 1) { oo.push_back(a); vv.push_back(c >= 2 ? b : 0); }
    }
    fclose(f);
    if (ok && (int)oo.size() != n) { ok = false; if (why) *why = "short line.csv"; }
    if (!ok) return false;
    o = oo; if (v) *v = vv;
    return true;
}

bool SaveRacingLine(const std::string& path, const Track& t, const std::vector<double>& o, const std::vector<double>& v, double lapTime) {
    FILE* f = fopen(path.c_str(), "w");
    if (!f) return false;
    fprintf(f, "# hash %08x n %d lap %.3f\n", TrackGeomHash(t), (int)t.pts.size(), lapTime);
    fprintf(f, "# optimised racing line (physics_test -bakeline): lateral offset from the centreline (m, + = right), predicted speed (m/s)\n");
    for (size_t i = 0; i < o.size(); i++) fprintf(f, "%.3f,%.2f\n", o[i], i < v.size() ? v[i] : 0.0);
    fclose(f);
    return true;
}
