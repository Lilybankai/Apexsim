// Procedural eucalyptus bush + verge grass. See vegetation.h and data/shaders/materials_veg.hlsli.
#include "vegetation.h"
#include "trackside.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>
#include <algorithm>

namespace {

struct Rng {
    uint32_t s;
    explicit Rng(uint32_t seed) : s(seed * 2654435761u + 12345u) {}
    double U() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return (s >> 8) / 16777216.0; }
    double R(double a, double b) { return a + (b - a) * U(); }
};

Vertex MkV(V3 p, V3 n, double u, double v, uint32_t col) {
    Vertex x; x.p = p; x.n = n; x.u = (float)u; x.v = (float)v; x.col = col; return x;
}

// ---------------------------------------------------------------------------------------------
// tree skeleton
struct Stem { std::vector<V3> p; std::vector<double> r; int level = 0; };
struct Clump { V3 c; double r; };
struct TreeModel {
    std::vector<Stem> stems;
    std::vector<Clump> clumps;
    V3 crownC; double crownR = 1, crownH = 1, h = 1, extent = 1;
    V3 barkTint; bool shrub = false;
};
struct TreeType {
    double h, trunkR, fork; int leaders; double lean, crownW, crownDepth; int clumps; double clumpR;
    V3 barkTint; uint32_t seed; bool shrub;
};

V3 Bezier(V3 a, V3 b, V3 c, double t) { double u = 1 - t; return a * (u * u) + b * (2 * u * t) + c * (t * t); }

TreeModel MakeTree(const TreeType& T) {
    Rng rng(T.seed);
    TreeModel m; m.h = T.h; m.barkTint = T.barkTint; m.shrub = T.shrub;
    const double la = rng.R(0, 2 * kPi);
    const V3 leanDir{std::cos(la), 0, std::sin(la)};
    const double leanK = std::tan(T.lean);
    const double Hf = T.h * T.fork;
    auto leanAt = [&](double y) { return leanDir * (leanK * std::max(y, 0.0) * (0.6 + 0.4 * std::max(y, 0.0) / T.h)); };
    // trunk: base sunk well into the ground, gentle wander, buttress flare
    Stem tr; tr.level = 0;
    V3 wob{};
    const int ns = std::max(3, (int)(Hf / 1.6) + 2);
    for (int i = 0; i <= ns; i++) {
        double y = -1.4 + (Hf + 1.4) * i / ns;
        if (i > 1) wob += V3{rng.R(-1, 1), 0, rng.R(-1, 1)} * (0.06 * T.trunkR / 0.3);
        tr.p.push_back(V3{0, y, 0} + leanAt(y) + wob * (std::max(y, 0.0) / std::max(Hf, 1.0)));
        double yy = std::max(y, 0.0);
        tr.r.push_back(T.trunkR * (1 - 0.3 * yy / std::max(Hf, 0.5)) * (1 + 0.45 * std::exp(-yy / 0.6)));
    }
    V3 F = tr.p.back(); double rF = tr.r.back();
    if (!T.shrub) m.stems.push_back(tr);
    // leaders (shrub: several stems from the ground)
    const double topY = T.h;
    for (int k = 0; k < T.leaders; k++) {
        double a = la + k * 2 * kPi / T.leaders + rng.R(-0.5, 0.5);
        V3 d{std::cos(a), 0, std::sin(a)};
        V3 base = T.shrub ? V3{d.x * 0.08, -0.6, d.z * 0.08} : F;
        double reach = T.crownW * (T.leaders == 1 ? 0.1 : rng.R(0.25, 0.5));
        V3 tgt = V3{0, 0, 0} + d * reach + V3{0, topY * rng.R(0.84, 0.97), 0} + leanAt(topY);
        V3 ctl = base + (tgt - base) * 0.45 + V3{0, (tgt.y - base.y) * 0.2, 0} - d * (reach * 0.25);
        Stem s; s.level = 1;
        const int np = 6;
        double r0 = T.shrub ? T.trunkR : rF * (T.leaders == 1 ? 0.95 : 0.78), r1 = std::max(0.03, T.trunkR * 0.12);
        for (int i = 0; i <= np; i++) { double t = i / (double)np; s.p.push_back(Bezier(base, ctl, tgt, t)); s.r.push_back(Lerp(r0, r1, std::pow(t, 0.8))); }
        m.stems.push_back(s);
    }
    // clumps: an irregular umbrella-ish crown made of separate clumps (gaps between them)
    const double cTop = T.h - T.clumpR * 0.55;
    for (int c = 0; c < T.clumps; c++) {
        Clump best{}; double bestScore = -1;
        for (int tries = 0; tries < 24; tries++) {
            double a = rng.R(0, 2 * kPi), rr = T.crownW * std::sqrt(rng.R(0.04, 1.0));
            double y = cTop - T.crownDepth * std::pow(rr / T.crownW, 2) * rng.R(0.5, 1.0) - rng.R(0, 0.35) * T.crownDepth;
            y = std::max(y, Hf + T.clumpR * 0.6);
            V3 p = V3{std::cos(a) * rr, y, std::sin(a) * rr} + leanAt(y);
            double dmin = 1e9;
            for (auto& o : m.clumps) dmin = std::min(dmin, Len(o.c - p));
            if (dmin > bestScore) { bestScore = dmin; best = {p, T.clumpR * rng.R(0.75, 1.2)}; }
            if (dmin > T.clumpR * 1.5) break;
        }
        m.clumps.push_back(best);
    }
    // branches: from the closest leader/trunk point to each clump; twigs fan into the clump
    std::vector<std::pair<V3, double>> anchors;
    for (auto& s : m.stems) for (size_t i = 0; i < s.p.size(); i++) if (s.p[i].y > Hf * 0.8 || T.shrub) anchors.push_back({s.p[i], s.r[i]});
    for (auto& cl : m.clumps) {
        V3 E = cl.c - V3{0, cl.r * 0.35, 0};
        double bd = 1e9; V3 A = F; double rA = rF;
        for (auto& an : anchors) { double d = Len(an.first - E) + std::max(0.0, an.first.y - E.y) * 2; if (d < bd) { bd = d; A = an.first; rA = an.second; } }
        double L = Len(E - A);
        if (L < 0.3) continue;
        Stem b; b.level = 2;
        V3 ctl = A + (E - A) * 0.5 + V3{0, L * 0.22, 0};
        double r0 = Clamp(rA * 0.55, 0.035, 0.2 * T.trunkR / 0.3 + 0.03), r1 = 0.025;
        for (int i = 0; i <= 4; i++) { double t = i / 4.0; b.p.push_back(Bezier(A, ctl, E, t)); b.r.push_back(Lerp(r0, r1, t)); }
        m.stems.push_back(b);
        for (int k = 0; k < 3; k++) {
            Stem tw; tw.level = 3;
            V3 tip = cl.c + V3{rng.R(-1, 1), rng.R(-0.4, 0.8), rng.R(-1, 1)} * (cl.r * 0.75);
            tw.p = {E, (E + tip) * 0.5 + V3{0, 0.15, 0}, tip}; tw.r = {0.022, 0.016, 0.01};
            m.stems.push_back(tw);
        }
    }
    // crown bounds (for bent normals / AO)
    V3 cc{}; for (auto& c : m.clumps) cc += c.c;
    cc = cc / (double)std::max<size_t>(1, m.clumps.size());
    double R = 0.5, H = 0.5, ext = 0;
    for (auto& c : m.clumps) {
        R = std::max(R, std::hypot(c.c.x - cc.x, c.c.z - cc.z) + c.r);
        H = std::max(H, std::fabs(c.c.y - cc.y) + c.r);
        ext = std::max(ext, std::hypot(c.c.x, c.c.z) + c.r);
    }
    m.crownC = cc; m.crownR = R; m.crownH = H; m.extent = ext;
    return m;
}

// bent canopy normal + ambient occlusion at a point of the crown
void CanopyShade(const TreeModel& T, const Clump& cl, V3 p, V3& n, double& ao) {
    V3 dc = p - T.crownC; V3 e{dc.x / T.crownR, dc.y / T.crownH, dc.z / T.crownR};
    V3 dl = Norm(p - cl.c);
    n = Norm(Norm(e) * 0.55 + dl * 0.45 + V3{0, 0.3, 0});
    double r = Len(e);
    ao = 0.38 + 0.62 * Smoothstep(0.15, 1.05, r);
    ao *= 0.8 + 0.2 * Clamp(0.5 + dc.y / T.crownH * 0.5, 0.0, 1.0);    // under side of the crown darker
    if (T.shrub) ao = 0.45 + 0.55 * ao;
}

uint32_t Col(V3 c, double a) { return RGBA((float)c.x, (float)c.y, (float)c.z, (float)a); }

// bark tube along a polyline (u around in m-ish, v = 1000 + arc length)
void AddStem(MeshCPU& m, const TreeModel& T, const Stem& s, int sides, int step) {
    if (s.p.size() < 2) return;
    std::vector<int> idx;
    for (int i = 0; i < (int)s.p.size(); i += step) idx.push_back(i);
    if (idx.back() != (int)s.p.size() - 1) idx.push_back((int)s.p.size() - 1);
    V3 t0 = Norm(s.p[1] - s.p[0]);
    V3 nrm = Norm(Cross(t0, std::fabs(t0.y) < 0.9 ? V3{0, 1, 0} : V3{1, 0, 0}));
    const double U = std::max(1.0, std::round(2 * kPi * s.r[0] / 0.9));
    double arc = 0;
    uint32_t base = (uint32_t)m.v.size();
    for (size_t k = 0; k < idx.size(); k++) {
        int i = idx[k];
        if (k > 0) arc += Len(s.p[i] - s.p[idx[k - 1]]);
        int a = std::max(0, i - 1), b = std::min((int)s.p.size() - 1, i + 1);
        V3 t = Norm(s.p[b] - s.p[a]);
        nrm = Norm(nrm - t * Dot(nrm, t));
        V3 bn = Cross(t, nrm);
        double y = s.p[i].y;
        V3 tint = T.barkTint;
        double ao = 1;
        if (s.level == 0 || (T.shrub && s.level == 1)) {
            // darker rough "stocking" at the base of the trunk, pale smooth bark above
            double st = Smoothstep(0.4, 3.2, y);
            tint = V3{tint.x * Lerp(0.62, 1.0, st), tint.y * Lerp(0.56, 1.0, st), tint.z * Lerp(0.50, 1.0, st)};
            ao = 0.55 + 0.45 * Smoothstep(-0.4, 1.8, y);
        } else ao = s.level >= 2 ? 0.72 : 0.85;
        for (int j = 0; j <= sides; j++) {
            double an = 2 * kPi * j / sides;
            V3 dir = nrm * std::cos(an) + bn * std::sin(an);
            m.v.push_back(MkV(s.p[i] + dir * s.r[i], dir, U * j / sides, 1000 + arc, Col(tint, ao)));
        }
    }
    for (size_t k = 0; k + 1 < idx.size(); k++)
        for (int j = 0; j < sides; j++) {
            uint32_t a = base + (uint32_t)(k * (sides + 1) + j), b = a + 1, c = a + sides + 1, d = c + 1;
            m.i.insert(m.i.end(), {a, c, d, a, d, b});
        }
}

// leaf card: uv = local + 4 * (seed, cells per unit)
void AddCard(MeshCPU& m, const TreeModel& T, const Clump& cl, V3 c, V3 right, V3 up, double hs, int seed, V3 tint, bool billboard) {
    double cpu = Clamp(std::round(hs / 0.17), 1.0, 200.0);
    uint32_t base = (uint32_t)m.v.size();
    const double L[4][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
    for (auto& q : L) {
        V3 p = c + right * (hs * q[0]) + up * (hs * q[1]);
        V3 n; double ao; CanopyShade(T, cl, p, n, ao);
        if (billboard) { n = Norm(n * 0.65 + V3{0, 0, 0.75}); if (n.z < 0.35) n = Norm(V3{n.x, n.y, 0.35}); }
        m.v.push_back(MkV(p, n, q[0] + 4.0 * seed, q[1] + 4.0 * cpu, Col(tint, ao)));
    }
    m.i.insert(m.i.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
}

V3 LeafTint(Rng& rng) { double a = rng.R(-1, 1), b = rng.R(-1, 1); return V3{0.93 + 0.06 * a, 0.95 + 0.04 * b, 0.93 - 0.05 * a}; }

// LOD 0 / 1: 3D bark + cards; LOD 2: billboard (x right, y up, z toward the eye)
MeshCPU BuildTreeLod(const TreeModel& T, int lod, uint32_t seed) {
    MeshCPU m; Rng rng(seed * 7 + lod);
    if (lod < 2) {
        for (auto& s : T.stems) {
            if (lod == 1 && s.level == 3) continue;
            int sides = s.level == 0 ? (lod ? 5 : 8) : s.level == 1 ? (lod ? 4 : 6) : s.level == 2 ? (lod ? 3 : 4) : 3;
            if (T.shrub) sides = std::max(3, sides - 2);
            AddStem(m, T, s, sides, lod ? (s.level >= 2 ? 4 : 2) : 1);
        }
        for (auto& cl : T.clumps) {
            V3 tint = LeafTint(rng);
            if (lod == 0) {
                int nc = (int)Clamp(std::round(cl.r * cl.r * 2.5), 4.0, 10.0);
                for (int k = 0; k < nc; k++) {
                    V3 off{rng.R(-1, 1), rng.R(-0.7, 0.7), rng.R(-1, 1)};
                    V3 c = cl.c + off * (cl.r * 0.55);
                    double ya = rng.R(0, 2 * kPi);
                    V3 n = Norm(V3{std::cos(ya), rng.R(-0.6, 0.6), std::sin(ya)});
                    V3 right = Norm(Cross(V3{0, 1, 0}, n)), up = Cross(n, right);
                    double roll = rng.R(-0.45, 0.45);
                    V3 r2 = right * std::cos(roll) + up * std::sin(roll), u2 = up * std::cos(roll) - right * std::sin(roll);
                    double hs = Clamp(cl.r * rng.R(0.42, 0.6), 0.35, 0.85);
                    AddCard(m, T, cl, c, r2, u2, hs, (int)rng.R(0, 127.99), tint, false);
                }
            } else {
                double y0 = rng.R(0, kPi);
                for (int k = 0; k < 2; k++) {
                    double ya = y0 + k * kPi / 2;
                    V3 n = Norm(V3{std::cos(ya), rng.R(-0.3, 0.3), std::sin(ya)});
                    V3 right = Norm(Cross(V3{0, 1, 0}, n)), up = Cross(n, right);
                    AddCard(m, T, cl, cl.c, right, up, cl.r * 0.98, (int)rng.R(0, 127.99), tint, false);
                }
            }
        }
    } else {
        // impostor: bark as flat strips in the billboard plane (rounded normals), one quad per clump
        auto strip = [&](V3 a, V3 b, double ra, double rb, double v0) {
            V3 d{b.x - a.x, b.y - a.y, 0}; d = Norm(d);
            V3 pp{-d.y, d.x, 0};
            uint32_t k = (uint32_t)m.v.size();
            double ao = a.y < 2 ? 0.65 : 0.8;
            V3 tint = T.barkTint * 0.85;
            if (a.y < 2) tint = V3{tint.x * 0.75, tint.y * 0.7, tint.z * 0.65};
            double L = Len(b - a);
            for (int e = 0; e < 2; e++) for (int sd = -1; sd <= 1; sd += 2) {
                V3 p = (e ? b : a) + pp * (sd * (e ? rb : ra));
                V3 n = Norm(pp * (sd * 0.7) + V3{0, 0, 0.75});
                m.v.push_back(MkV(p, n, (sd + 1) * 0.5 * 1.2, 1000 + v0 + e * L, Col(tint, ao)));
            }
            m.i.insert(m.i.end(), {k, k + 1, k + 3, k, k + 3, k + 2});
        };
        int nBranch = 0;
        for (auto& s : T.stems) {
            if (s.level == 3) continue;
            if (s.level == 2 && (lod == 3 || nBranch++ >= 7)) continue;
            size_t n = s.p.size();
            if (s.level == 0 && lod == 2) { size_t mid = n / 2; strip(s.p[0], s.p[mid], s.r[0], s.r[mid], 0); strip(s.p[mid], s.p[n - 1], s.r[mid], s.r[n - 1], 3); }
            else strip(s.p[0], s.p[n - 1], s.r[0] * 1.1, s.r[n - 1] * 1.5, 0);
        }
        if (lod == 2) {
            for (auto& cl : T.clumps)
                AddCard(m, T, cl, cl.c, V3{1, 0, 0}, V3{0, 1, 0}, cl.r * 1.08, (int)rng.R(0, 127.99), LeafTint(rng), true);
        } else {
            // far impostor: clumps merged into ~5 larger sprays (k-means on the clump centres)
            int K = std::max(2, (int)(T.clumps.size() + 2) / 3);
            std::vector<V3> cen(K);
            for (int k = 0; k < K; k++) cen[k] = T.clumps[(k * T.clumps.size()) / K].c;
            std::vector<int> as(T.clumps.size(), 0);
            for (int it = 0; it < 8; it++) {
                for (size_t c = 0; c < T.clumps.size(); c++) {
                    double bd = 1e9;
                    for (int k = 0; k < K; k++) { double d = Len(T.clumps[c].c - cen[k]); if (d < bd) { bd = d; as[c] = k; } }
                }
                for (int k = 0; k < K; k++) {
                    V3 s{}; int cnt = 0;
                    for (size_t c = 0; c < T.clumps.size(); c++) if (as[c] == k) { s += T.clumps[c].c; cnt++; }
                    if (cnt) cen[k] = s / (double)cnt;
                }
            }
            for (int k = 0; k < K; k++) {
                double R = 0; int cnt = 0;
                for (size_t c = 0; c < T.clumps.size(); c++) if (as[c] == k) { R = std::max(R, Len(V3{T.clumps[c].c.x - cen[k].x, T.clumps[c].c.y - cen[k].y, 0}) + T.clumps[c].r); cnt++; }
                if (!cnt) continue;
                Clump g{cen[k], R};
                AddCard(m, T, g, cen[k], V3{1, 0, 0}, V3{0, 1, 0}, R * 0.95, (int)rng.R(0, 127.99), LeafTint(rng), true);
            }
        }
    }
    return m;
}

// grass tuft: thin tapered blades (3 tris each), uva.y = 0 root .. 1 tip
MeshCPU BuildGrassClump() {
    MeshCPU m; Rng rng(777);
    const int nb = 30;
    for (int b = 0; b < nb; b++) {
        double a = rng.R(0, 2 * kPi), r0 = rng.R(0.0, 0.13);
        double H = rng.R(0.14, 0.42) * (r0 < 0.06 ? 1.15 : 0.85), L = rng.R(0.1, 0.45) * H, w = rng.R(0.006, 0.012);
        V3 d{std::cos(a), 0, std::sin(a)};
        double tw = a + rng.R(-0.6, 0.6) + kPi / 2;
        V3 wa{std::cos(tw), 0, std::sin(tw)};
        V3 B{d.x * r0, -0.04, d.z * r0};
        double dryR = rng.R(0.25, 1.0), bright = rng.U();
        auto P = [&](double t) { return B + V3{0, H * t, 0} + d * (L * t * t); };
        auto Nm = [&](double t) { V3 tg = Norm(V3{0, H, 0} + d * (2 * L * t)); return Norm(Cross(tg, wa)); };
        uint32_t k = (uint32_t)m.v.size();
        const double ts[3] = {0, 0.55, 1};
        for (int i = 0; i < 3; i++) {
            double t = ts[i], ww = w * (1 - t * 0.85);
            uint32_t c = RGBA((float)dryR, 0.5f, (float)bright, 1.0f);
            if (i < 2) {
                m.v.push_back(MkV(P(t) - wa * ww, Nm(t), 0, t, c));
                m.v.push_back(MkV(P(t) + wa * ww, Nm(t), 1, t, c));
            } else m.v.push_back(MkV(P(t), Nm(t), 0.5, t, c));
        }
        m.i.insert(m.i.end(), {k, k + 1, k + 3, k, k + 3, k + 2, k + 2, k + 3, k + 4});
    }
    return m;
}

// ---------------------------------------------------------------------------------------------
// Leaf-card atlas, painted procedurally at load: 4 x 4 tiles of 512 px (RGBA8 sRGB, alpha = coverage).
// Row = leaf scale (0: sprig with ~0.17 m leaves for 1.2 m cards ... 3: dense mass of tiny leaves for
// whole-clump impostor cards); column = variant. Narrow, falcate (sickle-curved), pendulous lance leaves
// in olive / grey-green with lighter midribs, a few old yellow-brown and new reddish tips, thin twigs.
struct Atlas {
    int N; std::vector<float> c;   // linear-ish sRGB rgb + alpha, premultiplied-free
    explicit Atlas(int n) : N(n), c((size_t)n * n * 4, 0.f) {}
    void Over(int x, int y, float r, float g, float b, float a) {
        if (x < 0 || y < 0 || x >= N || y >= N || a <= 0) return;
        float* p = &c[((size_t)y * N + x) * 4];
        float ia = 1 - a;
        p[0] = r * a + p[0] * ia; p[1] = g * a + p[1] * ia; p[2] = b * a + p[2] * ia; p[3] = a + p[3] * ia;
    }
};
double Hash2(double x, double y) { double h = std::sin(x * 127.1 + y * 311.7) * 43758.5453; return h - std::floor(h); }
double VNoise2(double x, double y) {
    double ix = std::floor(x), iy = std::floor(y), fx = x - ix, fy = y - iy;
    fx = fx * fx * (3 - 2 * fx); fy = fy * fy * (3 - 2 * fy);
    double a = Hash2(ix, iy), b = Hash2(ix + 1, iy), c = Hash2(ix, iy + 1), d = Hash2(ix + 1, iy + 1);
    return Lerp(Lerp(a, b, fx), Lerp(c, d, fx), fy);
}

// one leaf: stem point (x,y) px, direction (unit), length L px, curvature k, colour
void PaintLeaf(Atlas& A, double x, double y, double dx, double dy, double L, double bend, const float col[3], Rng& rng) {
    const double W = L * rng.R(0.15, 0.2);
    double px = -dy, py = dx;
    int x0 = (int)std::floor(std::min(x, x + dx * L) - L * 0.4), x1 = (int)std::ceil(std::max(x, x + dx * L) + L * 0.4);
    int y0 = (int)std::floor(std::min(y, y + dy * L) - L * 0.4), y1 = (int)std::ceil(std::max(y, y + dy * L) + L * 0.4);
    double spotSeed = rng.R(0, 100), shade = rng.R(0.85, 1.12), fold = rng.U() < 0.5 ? -1 : 1;
    for (int j = y0; j <= y1; j++) for (int i = x0; i <= x1; i++) {
        double rx = i + 0.5 - x, ry = j + 0.5 - y;
        double t = (rx * dx + ry * dy) / L;                 // 0 stem .. 1 tip
        if (t < -0.08 || t > 1.02) continue;
        double s = rx * px + ry * py;                       // across (px)
        s -= bend * L * t * t;                              // sickle curve
        // petiole (thin stalk) for t < 0.08, then the blade: widest ~35% along, long drawn-out tip
        double hw = t < 0.08 ? 0.6 : W * 0.5 * std::pow(std::sin(kPi * std::min(1.0, (t - 0.06) / 0.96)), 0.75) * (1.15 - 0.45 * t);
        double d = hw - std::fabs(s);
        if (d < -0.7) continue;
        double a = Clamp(d + 0.5, 0.0, 1.0);
        float r = col[0], g = col[1], b = col[2];
        if (t < 0.08) { r = 0.36f; g = 0.30f; b = 0.20f; }
        else {
            double mid = Clamp(1.0 - std::fabs(s) / 0.8, 0.0, 1.0) * 0.18;           // pale midrib
            double side = s * fold > 0 ? 0.9 : 1.04;                                   // fold: two halves catch light differently
            double edge = 1.0 - 0.18 * Clamp(1.0 - (hw - std::fabs(s)) / 1.6, 0.0, 1.0);
            double nse = 0.9 + 0.2 * VNoise2(i * 0.35 + spotSeed, j * 0.35);
            double spot = VNoise2(i * 0.6 + spotSeed * 3, j * 0.6) > 0.82 ? 0.7 : 1.0;   // small dark lesions
            double k = shade * side * edge * nse * spot;
            r = (float)((r + mid * 0.6) * k); g = (float)((g + mid * 0.6) * k); b = (float)((b + mid * 0.4) * k);
        }
        A.Over(i, j, r, g, b, (float)a);
    }
}

void PaintTwig(Atlas& A, double x0, double y0, double x1, double y1, double w0, double w1) {
    double L = std::hypot(x1 - x0, y1 - y0); if (L < 1) return;
    int n = (int)(L * 2);
    for (int k = 0; k <= n; k++) {
        double t = k / (double)n, x = Lerp(x0, x1, t), y = Lerp(y0, y1, t), w = Lerp(w0, w1, t);
        for (int j = (int)(y - w - 1); j <= (int)(y + w + 1); j++) for (int i = (int)(x - w - 1); i <= (int)(x + w + 1); i++) {
            double d = std::hypot(i + 0.5 - x, j + 0.5 - y);
            double a = Clamp(w - d + 0.5, 0.0, 1.0);
            if (a > 0) A.Over(i, j, 0.30f, 0.25f, 0.19f, (float)a * 0.9f);
        }
    }
}

// a hanging sprig: twig from (x,y) going down/out along angle ang, leaves alternate along it
void PaintSprig(Atlas& A, double x, double y, double ang, double len, double leafL, int nLeaves, Rng& rng, double tw) {
    static const float pal[6][3] = {
        {0.32f, 0.37f, 0.22f}, {0.36f, 0.41f, 0.31f}, {0.27f, 0.32f, 0.20f},   // olive, grey-green, dark olive (sRGB)
        {0.40f, 0.43f, 0.33f}, {0.47f, 0.42f, 0.24f}, {0.45f, 0.30f, 0.20f}};  // pale grey-green, old yellow-brown, new red tip
    double dx = std::sin(ang), dy = std::cos(ang);       // y down in the image = hanging
    double ex = x + dx * len, ey = y + dy * len;
    if (tw > 0) PaintTwig(A, x, y, ex, ey, tw, tw * 0.4);
    for (int k = 0; k < nLeaves; k++) {
        double t = (k + 0.5) / nLeaves * 0.9 + 0.1 * rng.U();
        double sx = Lerp(x, ex, t), sy = Lerp(y, ey, t);
        double side = (k & 1) ? 1 : -1;
        double la = ang + side * rng.R(0.25, 0.75) + rng.R(-0.15, 0.15);   // leaves droop, angled off the twig
        la = Lerp(la, 0.0, 0.35);                                            // gravity: pull toward straight down
        double u = rng.U();
        int ci = u < 0.38 ? 0 : (u < 0.68 ? 1 : (u < 0.84 ? 2 : (u < 0.93 ? 3 : (u < 0.975 ? 4 : 5))));
        PaintLeaf(A, sx, sy, std::sin(la), std::cos(la), leafL * rng.R(0.75, 1.2), rng.R(-0.12, 0.12) + side * 0.05, pal[ci], rng);
    }
}

std::vector<uint32_t> BakeLeafAtlas(int& sizeOut) {
    const int N = 2048, T = 512, pad = 14, area = T - 2 * pad;
    Atlas A(N);
    for (int row = 0; row < 4; row++) for (int col = 0; col < 4; col++) {
        Rng rng(1000 + row * 17 + col * 131);
        double ox = col * T + pad, oy = row * T + pad;
        const double leafL[4] = {66, 34, 17, 9};   // px (card spans 2 local units = area px)
        double L = leafL[row];
        // sprig anchors inside an ellipse (more toward the top: sprigs hang down from there)
        int nSprig = row == 0 ? 2 : (row == 1 ? 22 : (row == 2 ? 95 : 380));
        for (int s = 0; s < nSprig; s++) {
            double ax, ay;
            if (row == 0) { ax = area * (s == 0 ? 0.42 : 0.6) + rng.R(-15, 15); ay = area * (s == 0 ? 0.05 : 0.22); }
            else {
                double r = std::sqrt(rng.U()) * 0.92, a = rng.R(0, 2 * kPi);
                ax = area * 0.5 + std::cos(a) * r * area * 0.47; ay = area * 0.5 + std::sin(a) * r * area * 0.45 - L * 1.2;
            }
            double ang = rng.R(-0.5, 0.5) + (ax - area * 0.5) / area * 0.9;   // splay outward
            double len = row == 0 ? area * (s == 0 ? 0.62 : 0.5) : L * rng.R(2.4, 3.8);
            int nl = row == 0 ? 22 : (int)rng.R(8, 13);
            Rng r2(rng.s);
            PaintSprig(A, ox + ax, oy + ay, ang, len, L, nl, r2, row == 0 ? 2.2 : (row == 1 ? 1.0 : 0.0));
            if (row == 0) {   // side twigs off the main sprig
                for (int b = 0; b < 4; b++) {
                    double t = rng.R(0.15, 0.7);
                    double bx = ox + ax + std::sin(ang) * len * t, by = oy + ay + std::cos(ang) * len * t;
                    double ba = ang + (b & 1 ? 1 : -1) * rng.R(0.5, 0.9);
                    Rng r3(rng.s + b);
                    PaintSprig(A, bx, by, ba, area * rng.R(0.25, 0.38), L * 0.95, 9, r3, 1.4);
                }
            }
        }
    }
    // background colour = average leaf colour (no dark halos when mips blend in transparent texels)
    std::vector<uint32_t> out((size_t)N * N);
    for (size_t i = 0; i < out.size(); i++) {
        float* p = &A.c[i * 4];
        float a = p[3];
        float r = a > 0 ? p[0] / std::max(a, 1e-3f) : 0.34f, g = a > 0 ? p[1] / std::max(a, 1e-3f) : 0.38f, b = a > 0 ? p[2] / std::max(a, 1e-3f) : 0.25f;
        if (a < 0.5f) { float w = a * 2; r = Lerp(0.34f, r, (double)w); g = Lerp(0.38f, g, (double)w); b = Lerp(0.25f, b, (double)w); }
        out[i] = RGBA(r, g, b, a);
    }
    sizeOut = N;
    return out;
}

// exact height of the rendered terrain mesh (triangles a-d-e / a-e-b, see Scene::BuildTerrain)
double MeshH(const Track& t, double x, double z) {
    if (t.hf.empty()) return t.groundY;
    double fx = Clamp((x - t.hfX0) / t.hfCell, 0.0, t.hfNx - 1.001), fz = Clamp((z - t.hfZ0) / t.hfCell, 0.0, t.hfNz - 1.001);
    int i = (int)fx, j = (int)fz; double u = fx - i, v = fz - j;
    const float* r0 = &t.hf[(size_t)j * t.hfNx + i]; const float* r1 = r0 + t.hfNx;
    double a = r0[0], b = r0[1], d = r1[0], e = r1[1];
    if (v >= u) return a + (e - d) * u + (d - a) * v;   // triangle a, d, e
    return a + (b - a) * u + (e - b) * v;                // triangle a, e, b
}

} // namespace

// ---------------------------------------------------------------------------------------------
void Vegetation::Build(Renderer& r, const Track& t) {
    terrain_ = !t.hf.empty();
    const int n = (int)t.pts.size();
    for (auto& a : lod_) for (int& x : a) x = -1;
    for (auto& a : sets_) for (int& x : a) x = -1;

    // ---- baked leaf-card atlas (t37, see materials_veg.hlsli)
    {
        int nA = 0;
        std::vector<uint32_t> px = BakeLeafAtlas(nA);
        if (const char* e = std::getenv("APEXSIM_VEGDBG"); e && (std::atoi(e) & 128))
            if (FILE* f = fopen("leaf_atlas.rgba", "wb")) { fwrite(px.data(), 4, px.size(), f); fclose(f); }
        int tex = r.CreateTexture(nA, nA, px.data(), true, true);
        if (tex >= 0) r.SetUserTexture(0, tex);
    }
    // ---- tree types and meshes
    const TreeType types[NMESH] = {
        //  h    trunkR fork leaders lean  crownW depth clumps clumpR  bark tint             seed  shrub
        {21.0, 0.33, 0.48, 2, 0.06, 5.0, 3.2, 13, 1.85, V3{0.76, 0.75, 0.72}, 11, false},   // tall ghost gum
        {15.5, 0.40, 0.33, 3, 0.12, 6.2, 2.6, 15, 1.75, V3{0.62, 0.57, 0.50}, 23, false},   // spreading gum
        { 4.2, 0.07, 0.05, 4, 0.10, 1.9, 1.2,  7, 0.95, V3{0.55, 0.50, 0.45}, 37, true},    // shrub / young regrowth
    };
    TreeModel models[NMESH];
    for (int k = 0; k < NMESH; k++) {
        models[k] = MakeTree(types[k]);
        for (int l = 0; l < 4; l++) {
            MeshCPU m = BuildTreeLod(models[k], l, types[k].seed);
            stats_.lodTris[k][l] = (int)(m.i.size() / 3);
            lod_[k][l] = r.CreateMesh(m, 0);
        }
    }
    {
        MeshCPU g = BuildGrassClump();
        stats_.grassTris = (int)(g.i.size() / 3);
        grassMesh_ = r.CreateMesh(g, 0);
    }

    // ---- distance to the centreline on a coarse grid (chamfer transform) for bands / falloff
    double x0, z0, x1, z1;
    if (terrain_) { x0 = t.hfX0; z0 = t.hfZ0; x1 = t.hfX0 + (t.hfNx - 1) * t.hfCell; z1 = t.hfZ0 + (t.hfNz - 1) * t.hfCell; }
    else {
        x0 = z0 = 1e9; x1 = z1 = -1e9;
        for (auto& p : t.pts) { x0 = std::min(x0, p.p.x); x1 = std::max(x1, p.p.x); z0 = std::min(z0, p.p.z); z1 = std::max(z1, p.p.z); }
        x0 -= 700; z0 -= 700; x1 += 700; z1 += 700;
    }
    const double dc = 10; const int dnx = (int)((x1 - x0) / dc) + 1, dnz = (int)((z1 - z0) / dc) + 1;
    std::vector<float> dist((size_t)dnx * dnz, 1e9f);
    for (int i = 0; i < n; i++) {
        int cx = (int)((t.pts[i].p.x - x0) / dc), cz = (int)((t.pts[i].p.z - z0) / dc);
        if (cx >= 0 && cz >= 0 && cx < dnx && cz < dnz) dist[(size_t)cz * dnx + cx] = 0;
    }
    for (int pass = 0; pass < 2; pass++) {
        for (int jj = 0; jj < dnz; jj++) for (int ii = 0; ii < dnx; ii++) {
            int j = pass ? dnz - 1 - jj : jj, i = pass ? dnx - 1 - ii : ii, s = pass ? 1 : -1;
            float& d = dist[(size_t)j * dnx + i];
            auto at = [&](int a, int b) { return (a < 0 || b < 0 || a >= dnx || b >= dnz) ? 1e9f : dist[(size_t)b * dnx + a]; };
            d = std::min({d, at(i + s, j) + (float)dc, at(i, j + s) + (float)dc, at(i + s, j + s) + (float)(dc * 1.414), at(i - s, j + s) + (float)(dc * 1.414)});
        }
    }
    auto distAt = [&](double x, double z) {
        int cx = Clamp((int)((x - x0) / dc), 0, dnx - 1), cz = Clamp((int)((z - z0) / dc), 0, dnz - 1);
        return (double)dist[(size_t)cz * dnx + cx];
    };
    const double pitY = t.pts[0].p.y;
    // the pit straight (both sides): pits + grandstands, no trees
    // the pit straight (pits + grandstands, see trackside.cpp): no trees within 75 m of its centreline
    std::vector<V3> pitPts;
    if (t.hasPits) for (auto& p : t.pts) if (p.s > t.length - 200 || p.s < 370) pitPts.push_back(p.p);
    auto pitZone = [&](double x, double z) {
        for (size_t i = 0; i < pitPts.size(); i += 2) {
            double dx = pitPts[i].x - x, dz = pitPts[i].z - z;
            if (dx * dx + dz * dz < 75.0 * 75.0) return true;
        }
        return false;
    };

    // ---- scatter
    const std::vector<TracksideFootprint> sites = TracksideFootprints(t);
    std::vector<Instance> inst[NMESH][NBAND];
    Rng rng(4242);
    const double step = 3.0;
    for (double z = z0 + 5; z < z1 - 5; z += step) for (double x = x0 + 5; x < x1 - 5; x += step) {
        double px = x + rng.R(-0.5, 0.5) * step, pz = z + rng.R(-0.5, 0.5) * step;
        double d = distAt(px, pz);
        if (d > 1350) { rng.U(); rng.U(); continue; }
        double gy = MeshH(t, px, pz);
        double elev = gy - pitY;
        double mountain = Smoothstep(28, 75, elev);
        double n1 = RoadNoise(px, pz, 170), n2 = RoadNoise(px + 911, pz - 377, 55);
        double treeD, shrubD;   // per m^2
        {
            double bush = (1.0 / 85) * Clamp(0.6 + 0.8 * n1 + 0.3 * n2, 0.08, 1.4);
            double plain = (1.0 / 900) * (n1 > 0.3 ? 4.5 : (n1 > 0.0 ? 0.8 : 0.1)) * Clamp(0.7 + 0.5 * n2, 0.2, 1.2);
            treeD = Lerp(plain, bush, mountain);
            shrubD = Lerp(1.0 / 1500, (1.0 / 320) * Clamp(0.5 + n2, 0.1, 1.3), mountain);
            if (d > 450) { double f = std::exp(-(d - 450) / 380); treeD *= 0.35 + 0.65 * f; shrubD *= f * f; }
        }
        double pT = treeD * step * step, pS = d < 120 ? shrubD * step * step : 0;
        double u = rng.U();
        int type;
        if (u < pT) type = rng.U() < 0.55 ? MESH_A : MESH_B;
        else if (u < pT + pS) type = MESH_S;
        else continue;
        if (pitZone(px, pz)) continue;
        bool onBuilding = false;
        for (auto& f : sites) if (std::hypot(f.x - px, f.z - pz) < std::max(f.hx, f.hz) + 7) onBuilding = true;
        if (onBuilding) continue;
        // keep the corridor clear: off the road, kerbs, verges and run-off; behind walls is fine
        GroundHit g = t.Query(px, pz);
        double scale = type == MESH_S ? rng.R(0.6, 1.4) : rng.R(0.75, 1.25);
        double canopy = models[type].extent * scale;
        if (g.seg >= 0) {
            const TrackPoint& tp = t.pts[g.seg];
            double at = std::fabs(g.t), wall = g.t > 0 ? tp.wallR : tp.wallL;
            int surf = g.t > 0 ? tp.surfR : tp.surfL;
            double edge = tp.halfWidth + (g.t > 0 ? tp.kerbR : tp.kerbL);
            if (wall < 40) {
                if (at < wall + (type == MESH_S ? 1.6 : 2.4) + 0.12 * canopy) continue;
            } else {
                double clear = edge + (surf == SURF_GRAVEL ? 26.0 : 10.0) + (type == MESH_S ? 2.0 : 4.0) + 0.3 * canopy;
                if (at < clear) continue;
            }
        }
        Instance I;
        I.pos = F3((float)px, (float)(gy - (type == MESH_S ? 0.2 : 0.35)), (float)pz);
        I.scale = (float)scale; I.yaw = (float)rng.R(0, 2 * kPi);
        bool dark = rng.U() < 0.14;
        I.tint = (float)(dark ? rng.R(0.62, 0.75) : rng.R(0.85, 1.12));
        bool dead = type != MESH_S && mountain > 0.3 && rng.U() < 0.035;
        I.variant = (float)(dead ? rng.R(0.95, 0.999) : rng.R(0.0, 0.935));
        I.sway = type == MESH_S ? 1.2f : (float)(0.3 / scale);
        int band = d < 55 ? BAND_NEAR : (d < 230 ? BAND_MID : BAND_FAR);
        if (type == MESH_S) band = BAND_NEAR;
        inst[type][band].push_back(I);
        if (type == MESH_S) stats_.shrubs++; else { stats_.trees++; trees_.push_back(I); }
    }
    const double cells[NBAND] = {96, 224, 448};
    for (int k = 0; k < NMESH; k++) for (int b = 0; b < NBAND; b++) {
        if (inst[k][b].empty()) continue;
        float rad = (float)(models[k].extent + 0.5), hgt = (float)(models[k].h + models[k].crownH * 0.3 + 1);
        sets_[k][b] = r.CreateInstances(inst[k][b], cells[b], rad, hgt);
    }

    // ---- grass tufts along the verges (and run-off), denser toward walls / fence bases
    std::vector<Instance> grass;
    Rng gr(99);
    for (int i = 0; i < n; i++) {
        const TrackPoint& p = t.pts[i];
        double sA = p.s, sB = i + 1 < n ? t.pts[i + 1].s : t.length;
        for (int side = -1; side <= 1; side += 2) {
            int surf = side < 0 ? p.surfL : p.surfR;
            double edge = p.halfWidth + (side < 0 ? p.kerbL : p.kerbR), wall = side < 0 ? p.wallL : p.wallR;
            double vergeOut = std::max(edge + 0.5, std::min(edge + (surf == SURF_GRAVEL ? 24.0 : 8.0), wall + 0.3));
            double outer = wall < 40 ? wall - 0.18 : edge + 15;
            if (outer <= edge + 0.4) continue;
            double area = (outer - edge) * (sB - sA);
            double dens = surf == SURF_GRASS ? 2.0 : (surf == SURF_DIRT ? 1.2 : 0.15);
            int cnt = (int)(area * dens + gr.U());
            for (int c = 0; c < cnt; c++) {
                double s = gr.R(sA, sB);
                // more tufts away from the road edge (mown strip near the kerb), clumped; some right at the edge too: they are
                // the nearest things to the car and stream past on the side screens
                double f = std::pow(gr.U(), 0.75);
                double tt = edge + 0.35 + (outer - edge - 0.35) * f;
                V3 q = t.At(s, side * tt);
                double patch = RoadNoise(q.x, q.z, 6.0);
                bool nearWall = wall < 40 && tt > wall - 1.2;
                if (patch < -0.25 && !nearWall) continue;
                if (surf == SURF_GRAVEL && tt < vergeOut - 1) continue;
                GroundHit g = t.Query(q.x, q.z, i);
                double y;
                if (tt <= vergeOut) { double fr = (tt - edge) / std::max(0.5, vergeOut - edge); y = g.h + 0.015 + 0.06 * fr - 0.01; }
                else y = std::min(g.h, MeshH(t, q.x, q.z)) - 0.02;
                Instance I;
                I.pos = F3((float)q.x, (float)y, (float)q.z);
                I.scale = (float)(gr.R(0.7, 1.25) * (nearWall ? 1.35 : 1.0) * (tt > vergeOut ? 1.2 : 1.0) * (0.85 + 0.3 * f));
                I.yaw = (float)gr.R(0, 2 * kPi); I.tint = 1; I.variant = (float)gr.U(); I.sway = 220;
                grass.push_back(I);
            }
        }
    }
    stats_.grass = (int)grass.size();
    if (!grass.empty()) grassSet_ = r.CreateInstances(grass, 32, 0.6f, 0.8f);

    if (FILE* f = fopen("veg_stats.txt", "w")) {
        fprintf(f, "trees=%d shrubs=%d grass=%d grassTris=%d\n", stats_.trees, stats_.shrubs, stats_.grass, stats_.grassTris);
        const char* nm[NMESH] = {"A", "B", "S"};
        for (int k = 0; k < NMESH; k++) {
            fprintf(f, "%s tris lod0=%d lod1=%d lod2=%d lod3=%d inst near=%d mid=%d far=%d\n", nm[k], stats_.lodTris[k][0], stats_.lodTris[k][1], stats_.lodTris[k][2], stats_.lodTris[k][3],
                    (int)inst[k][0].size(), (int)inst[k][1].size(), (int)inst[k][2].size());
        }
        fclose(f);
    }
}

// APEXSIM_VEGDBG (profiling): bitmask 1 no far band, 2 no mid band, 4 no near band, 8 no grass,
// 16 trees cast no shadows, 32 no trackside, 64 no impostor LOD
int VegDebugFlags() {
    static int f = [] { const char* e = std::getenv("APEXSIM_VEGDBG"); return e ? std::atoi(e) : 0; }();
    return f;
}

void Vegetation::Draw(Renderer& r) {
    const int dbg = VegDebugFlags();
    const Quality& q = r.GetQuality();
    const float vd = q.vegDist;
    const bool drawB = q.vegDensity >= 0.6f;
    const float bDist = q.vegDensity >= 0.9f ? 1.0f : 0.6f;
    Material fol; fol.id = MAT_FOLIAGE; fol.rough = 0.5f;
    Material imp; imp.id = MAT_IMPOSTOR; imp.rough = 0.5f;
    const uint32_t fl = DF_ALPHA_TEST;
    for (int k = 0; k < NMESH; k++) {
        if (k == MESH_B && !drawB) continue;
        if (k == MESH_S && q.vegDensity < 0.6f) continue;
        float dm = k == MESH_B ? bDist : 1.0f;
        for (int b = 0; b < NBAND; b++) {
            int set = sets_[k][b];
            if (set < 0) continue;
            if ((b == BAND_FAR && (dbg & 1)) || (b == BAND_MID && (dbg & 2)) || (b == BAND_NEAR && (dbg & 4))) continue;
            InstLod L[4]; int nl = 0;
            float farD = vd * dm;
            if (k == MESH_S) farD = std::min(farD, 260.0f);
            if (b == BAND_NEAR) {
                L[nl++] = {lod_[k][0], k == MESH_S ? q.vegLod0 * 0.67f : q.vegLod0, fol, fl};
                L[nl++] = {lod_[k][1], k == MESH_S ? q.vegLod1 * 0.7f : q.vegLod1, fol, fl};
            } else if (b == BAND_MID) {
                L[nl++] = {lod_[k][1], q.vegLod0, fol, fl};
            }
            if (!(dbg & 64)) {
                static const float impOv = [] { const char* e = std::getenv("APEXSIM_VEGIMP"); return e ? (float)std::atof(e) : 0.0f; }();   // profiling override (m)
                const float vImp = impOv > 0 ? impOv : q.vegImp;
                float d2 = b == BAND_NEAR ? vImp : (b == BAND_MID ? vImp * 0.6f : 0.0f);
                if (k == MESH_S) d2 = farD;
                if (d2 > 0) L[nl++] = {lod_[k][2], std::min(d2, farD), imp, fl};
                if (d2 < farD) L[nl++] = {lod_[k][3], farD, imp, fl};
            }
            // far band: no shadow casting (beyond the cascades anyway), mid + far: not in the mirrors
            for (int l = 0; l < nl; l++) {
                if (b == BAND_FAR) L[l].flags |= DF_NO_CAST;
                if (b != BAND_NEAR) L[l].flags |= DF_NO_MIRROR;
                if (dbg & 16) L[l].flags |= DF_NO_CAST;
            }
            if (nl) r.DrawInstanced(set, L, nl);
        }
    }
    if (grassSet_ >= 0 && q.grassDist > 0.5f && !(dbg & 8)) {
        Material gm; gm.id = MAT_GRASSBLADE; gm.rough = 0.75f;
        InstLod L{grassMesh_, q.grassDist, gm, DF_NO_CAST};
        r.DrawInstanced(grassSet_, &L, 1);
    }
}
