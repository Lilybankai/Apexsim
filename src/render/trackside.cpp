// Trackside scenery, generic and brand-free (see trackside.h). Everything is procedural from the Track.
#include "trackside.h"
#include <cmath>
#include <vector>
#include <algorithm>

namespace {

struct Rng {
    uint32_t s;
    explicit Rng(uint32_t seed) : s(seed * 2654435761u + 977u) {}
    double U() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return (s >> 8) / 16777216.0; }
    double R(double a, double b) { return a + (b - a) * U(); }
};

Vertex MkV(V3 p, V3 n, double u, double v, uint32_t col, double aux = 0) {
    Vertex x; x.p = p; x.n = n; x.u = (float)u; x.v = (float)v; x.aux = (float)aux; x.col = col; return x;
}
void Quad(MeshCPU& m, V3 a, V3 b, V3 c, V3 d, V3 n, const double uv[8], uint32_t col, double aux = 0) {
    m.Quad(MkV(a, n, uv[0], uv[1], col, aux), MkV(b, n, uv[2], uv[3], col, aux), MkV(c, n, uv[4], uv[5], col, aux), MkV(d, n, uv[6], uv[7], col, aux));
}
void Tri(MeshCPU& m, V3 a, V3 b, V3 c, uint32_t col) {
    V3 n = Norm(Cross(b - a, c - a));
    uint32_t k = (uint32_t)m.v.size();
    m.v.push_back(MkV(a, n, a.x, a.y, col)); m.v.push_back(MkV(b, n, b.x, b.y, col)); m.v.push_back(MkV(c, n, c.x, c.y, col));
    m.i.insert(m.i.end(), {k, k + 1, k + 2});
}

// Oriented box with UVs in metres: sides u = along the face, v = height above the box bottom (+ v0);
// top u,v = world-ish x,z. No bottom face (never seen).
void Box(MeshCPU& m, V3 c, double yaw, V3 h, uint32_t col, double v0 = 0, bool top = true) {
    Quat q = Quat::AxisAngle({0, 1, 0}, yaw);
    V3 X = q.Rot({1, 0, 0}), Y{0, 1, 0}, Z = q.Rot({0, 0, 1});
    auto P = [&](double x, double y, double z) { return c + X * x + Y * y + Z * z; };
    double ox = Dot(c, X), oz = Dot(c, Z), hx = h.x, hy = h.y, hz = h.z;
    double vb = v0, vt = v0 + 2 * hy;
    { double uv[8] = {ox - hx, vb, ox - hx, vt, ox + hx, vt, ox + hx, vb}; Quad(m, P(-hx, -hy, hz), P(-hx, hy, hz), P(hx, hy, hz), P(hx, -hy, hz), Z, uv, col); }
    { double uv[8] = {ox + hx, vb, ox + hx, vt, ox - hx, vt, ox - hx, vb}; Quad(m, P(hx, -hy, -hz), P(hx, hy, -hz), P(-hx, hy, -hz), P(-hx, -hy, -hz), -Z, uv, col); }
    { double uv[8] = {oz - hz, vb, oz - hz, vt, oz + hz, vt, oz + hz, vb}; Quad(m, P(hx, -hy, -hz), P(hx, hy, -hz), P(hx, hy, hz), P(hx, -hy, hz), X, uv, col); }
    { double uv[8] = {oz + hz, vb, oz + hz, vt, oz - hz, vt, oz - hz, vb}; Quad(m, P(-hx, -hy, hz), P(-hx, hy, hz), P(-hx, hy, -hz), P(-hx, -hy, -hz), -X, uv, col); }
    if (top) { double uv[8] = {ox - hx, oz - hz + vt + 1, ox - hx, oz + hz + vt + 1, ox + hx, oz + hz + vt + 1, ox + hx, oz - hz + vt + 1};
               Quad(m, P(-hx, hy, -hz), P(-hx, hy, hz), P(hx, hy, hz), P(hx, hy, -hz), Y, uv, col); }
}

// vertical cylinder (tyre stack, pole) with a top cap
void Cyl(MeshCPU& m, V3 base, double r, double h, int sides, uint32_t col) {
    uint32_t k = (uint32_t)m.v.size();
    for (int s = 0; s <= sides; s++) {
        double a = 2 * kPi * s / sides; V3 n{std::cos(a), 0, std::sin(a)};
        m.v.push_back(MkV(base + n * r, n, s / (double)sides * 2 * kPi * r, 0, col));
        m.v.push_back(MkV(base + n * r + V3{0, h, 0}, n, s / (double)sides * 2 * kPi * r, h, col));
    }
    for (int s = 0; s < sides; s++) { uint32_t a = k + s * 2; m.i.insert(m.i.end(), {a, a + 1, a + 3, a, a + 3, a + 2}); }
    uint32_t c = (uint32_t)m.v.size();
    m.v.push_back(MkV(base + V3{0, h, 0}, {0, 1, 0}, 0, 0, col));
    for (int s = 0; s < sides; s++) {
        double a = 2 * kPi * s / sides; m.v.push_back(MkV(base + V3{std::cos(a) * r, h, std::sin(a) * r}, {0, 1, 0}, 0, 0, col));
    }
    for (int s = 0; s < sides; s++) m.i.insert(m.i.end(), {c, c + 1 + s, c + 1 + (s + 1) % sides});
}

// a flat sign panel: u = metres along, v = 0..1 up; aux = seed + 1000 * round(height * 10)
void Panel(MeshCPU& m, V3 a, V3 b, double ya0, double ya1, double yb0, double yb1, V3 n, double u0, double u1, uint32_t col, int seed) {
    double H = std::max(ya1 - ya0, 0.1);
    double aux = seed + 1000.0 * std::round(H * 10);
    double uv[8] = {u0, 0, u0, 1, u1, 1, u1, 0};
    Quad(m, V3{a.x, ya0, a.z}, V3{a.x, ya1, a.z}, V3{b.x, yb1, b.z}, V3{b.x, yb0, b.z}, n, uv, col, aux);
}

// seven-segment numeral (plain geometry, no font): o = lower-left on the board face, X right, Y up, Z out
void Digit(MeshCPU& m, int d, V3 o, V3 X, V3 Y, V3 Z, double w, double h, uint32_t col) {
    static const char* segs[10] = {"abcdef", "bc", "abged", "abcdg", "bcfg", "acdfg", "acdefg", "abc", "abcdefg", "abcdfg"};
    double t = w * 0.21;
    if (d == 0) {
        // zero: an open oval ring (reads as "0" from far away, unlike a seven-segment box that blurs into a block)
        const int N = 28;
        double cx = w * 0.5, cy = h * 0.5, ro = w * 0.5, ri = w * 0.5 - t, ho = h * 0.5, hi = h * 0.5 - t * 0.9;
        V3 p = o + Z * 0.004;
        for (int k = 0; k < N; k++) {
            double a0 = 2 * kPi * k / N, a1 = 2 * kPi * (k + 1) / N;
            auto at = [&](double a, double rx, double ry) { return p + X * (cx + rx * std::cos(a)) + Y * (cy + ry * std::sin(a)); };
            double uv[8] = {0, 0, 0, 1, 1, 1, 1, 0};
            Quad(m, at(a0, ri, hi), at(a0, ro, ho), at(a1, ro, ho), at(a1, ri, hi), Z, uv, col);
        }
        return;
    }
    for (const char* s = segs[d]; *s; s++) {
        double x0, y0, x1, y1;
        switch (*s) {
            case 'a': x0 = 0; y0 = h - t; x1 = w; y1 = h; break;
            case 'b': x0 = w - t; y0 = h * 0.5; x1 = w; y1 = h; break;
            case 'c': x0 = w - t; y0 = 0; x1 = w; y1 = h * 0.5; break;
            case 'd': x0 = 0; y0 = 0; x1 = w; y1 = t; break;
            case 'e': x0 = 0; y0 = 0; x1 = t; y1 = h * 0.5; break;
            case 'f': x0 = 0; y0 = h * 0.5; x1 = t; y1 = h; break;
            default:  x0 = 0; y0 = h * 0.5 - t * 0.5; x1 = w; y1 = h * 0.5 + t * 0.5; break;
        }
        V3 p = o + Z * 0.004;
        double uv[8] = {0, 0, 0, 1, 1, 1, 1, 0};
        Quad(m, p + X * x0 + Y * y0, p + X * x0 + Y * y1, p + X * x1 + Y * y1, p + X * x1 + Y * y0, Z, uv, col);
    }
}

double MeshH(const Track& t, double x, double z) {
    if (t.hf.empty()) return t.groundY;
    double fx = Clamp((x - t.hfX0) / t.hfCell, 0.0, t.hfNx - 1.001), fz = Clamp((z - t.hfZ0) / t.hfCell, 0.0, t.hfNz - 1.001);
    int i = (int)fx, j = (int)fz; double u = fx - i, v = fz - j;
    const float* r0 = &t.hf[(size_t)j * t.hfNx + i]; const float* r1 = r0 + t.hfNx;
    double a = r0[0], b = r0[1], d = r1[0], e = r1[1];
    if (v >= u) return a + (e - d) * u + (d - a) * v;
    return a + (b - a) * u + (e - b) * v;
}
// lowest of the visible ground surfaces at (x,z): objects sit on it and extend below
double GroundY(const Track& t, double x, double z) {
    GroundHit g = t.Query(x, z);
    return t.hf.empty() ? g.h : std::min(g.h, MeshH(t, x, z));
}
double YawOf(V3 fw) { return std::atan2(fw.x, fw.z); }
// is (x,z) clear of every road (incl. a margin)? uses the nearest centreline segment
bool ClearOfRoad(const Track& t, double x, double z, double margin) {
    GroundHit g = t.Query(x, z);
    if (g.seg < 0) return true;
    const TrackPoint& p = t.pts[g.seg];
    double wall = g.t > 0 ? p.wallR : p.wallL;
    double lim = wall < 40 ? wall + margin : p.halfWidth + 10 + margin;
    return std::fabs(g.t) > lim;
}

uint32_t C(double r, double g, double b) { return RGBA((float)r, (float)g, (float)b, 1.0f); }

} // namespace

void Trackside::Build(Renderer& r, const Track& t) {
    const int n = (int)t.pts.size();
    MeshCPU M[M_COUNT];
    MeshCPU &conc = M[M_CONC], &metal = M[M_METAL], &plain = M[M_PLAIN], &sign = M[M_SIGN], &glass = M[M_GLASS],
            &rubber = M[M_RUBBER], &lane = M[M_LANE], &roof = M[M_ROOF];
    Rng rng(2024);
    const uint32_t white = C(0.86, 0.86, 0.84), black = C(0.03, 0.03, 0.03), red = C(0.65, 0.05, 0.04), orange = C(0.95, 0.42, 0.05);
    const uint32_t signCols[8] = {C(0.04, 0.16, 0.50), C(0.70, 0.05, 0.05), C(0.95, 0.74, 0.05), C(0.88, 0.88, 0.86),
                                  C(0.05, 0.36, 0.16), C(0.06, 0.06, 0.07), C(0.95, 0.40, 0.05), C(0.05, 0.45, 0.55)};
    auto curvAt = [&](int i) { i = ((i % n) + n) % n; return (int)t.curv.size() == n ? t.curv[i] : 0.0; };
    auto wallOf = [&](const TrackPoint& p, int side) { return side < 0 ? p.wallL : p.wallR; };
    auto edgeOf = [&](const TrackPoint& p, int side) { return p.halfWidth + (side < 0 ? p.kerbL : p.kerbR); };
    // pit straight zone (pits, grandstands): keep other clutter out
    auto nearPits = [&](V3 q, double R) {
        if (!t.hasPits) return false;
        GroundHit g = t.Query(q.x, q.z);
        if (g.seg < 0) return false;
        return (g.s > t.length - 190 || g.s < 360) && std::fabs(g.t) < R;
    };

    // ---------------- guide posts (white, red reflector on the left), every 50 m where there is no wall
    for (int i = 1; i < n; i++) {
        const TrackPoint& p = t.pts[i];
        if ((int)(p.s / 50) == (int)(t.pts[i - 1].s / 50)) continue;
        V3 fw; t.At(p.s, 0, &fw); double yaw = YawOf(fw);
        for (int sd = -1; sd <= 1; sd += 2) {
            double wall = wallOf(p, sd), edge = edgeOf(p, sd);
            if (wall < edge + 12) continue;
            double off = edge + ((sd < 0 ? p.surfL : p.surfR) == SURF_GRAVEL ? 25.5 : 8.6);
            V3 q = t.At(p.s, sd * off); q.y = GroundY(t, q.x, q.z);
            if (nearPits(q, 60)) continue;
            Box(plain, q + V3{0, 0.45, 0}, yaw, {0.05, 0.6, 0.07}, white);
            Box(plain, q + V3{0, 0.88, 0} - fw * 0.075, yaw, {0.035, 0.06, 0.006}, sd < 0 ? red : white);
        }
    }

    // ---------------- brake boards 300 / 200 / 100 before the heavy braking zones (outside of the corner)
    {
        double lastCorner = -1e9;
        for (int i = 0; i < n; i++) {
            const TrackPoint& p = t.pts[i];
            if (std::fabs(curvAt(i)) < 0.011) continue;
            bool straight = true;
            for (int k = 8; k <= 90 && straight; k++) straight = std::fabs(curvAt(i - k)) < 0.004;
            if (!straight || p.s - lastCorner < 400) continue;
            lastCorner = p.s;
            const int sd0 = curvAt(i) > 0 ? -1 : 1;
            for (int b = 1; b <= 3; b++) {
                double s = p.s - 100.0 * b;
                if (s < 0) s += t.length;
                V3 fw; t.At(s, 0, &fw); double yaw = YawOf(fw);
                GroundHit g0 = t.Query(t.At(s, 0).x, t.At(s, 0).z);
                const TrackPoint& bp = t.pts[g0.seg >= 0 ? g0.seg : 0];
                // outside of the corner, else the inside; never in the pits / grandstand zone
                int sd = 0; double wall = 99, edge = 0; V3 q;
                for (int tryS : {sd0, -sd0}) {
                    double w2 = wallOf(bp, tryS), e2 = edgeOf(bp, tryS);
                    V3 q2 = t.At(s, tryS * (w2 < 40 ? w2 + 0.9 : e2 + 6));
                    if (nearPits(q2, 70) || !ClearOfRoad(t, q2.x, q2.z, 0.5)) continue;
                    sd = tryS; wall = w2; edge = e2; q = q2; break;
                }
                if (!sd) continue;
                (void)edge;
                q.y = GroundY(t, q.x, q.z);
                double bottom = wall < 40 ? 1.55 : 1.0;   // above the wall top
                Quat qq = Quat::AxisAngle({0, 1, 0}, yaw);
                V3 X = qq.Rot({1, 0, 0}), Z = -fw;
                for (int pp = -1; pp <= 1; pp += 2) Box(metal, q + X * (0.5 * pp) + V3{0, (bottom + 0.5) * 0.5, 0}, yaw, {0.04, (bottom + 1.0) * 0.5 + 0.3, 0.04}, white);
                V3 bc = q + V3{0, bottom + 0.48, 0};
                Box(plain, bc, yaw, {0.75, 0.48, 0.03}, white);
                // numerals: b00
                double w = 0.3, h = 0.56, gap = 0.08, x0 = -(3 * w + 2 * gap) * 0.5;
                V3 o = bc + Z * 0.031 + V3{0, -h * 0.5, 0};
                // the face toward approaching cars: viewer's right = track right = X
                Digit(plain, b, o + X * x0, X, V3{0, 1, 0}, Z, w, h, black);
                Digit(plain, 0, o + X * (x0 + w + gap), X, V3{0, 1, 0}, Z, w, h, black);
                Digit(plain, 0, o + X * (x0 + 2 * (w + gap)), X, V3{0, 1, 0}, Z, w, h, black);
            }
        }
    }

    // ---------------- marshal posts: small open shelters with a roof and a flag point, every ~420 m
    {
        int side = 1;
        for (double s = 260; s < t.length - 100; s += 420, side = -side) {
            V3 fw; V3 c0 = t.At(s, 0, &fw);
            GroundHit g0 = t.Query(c0.x, c0.z);
            const TrackPoint& p = t.pts[g0.seg >= 0 ? g0.seg : 0];
            int sd = side;
            if (wallOf(p, sd) < 40 && wallOf(p, -sd) >= 40) sd = -sd;
            double wall = wallOf(p, sd), edge = edgeOf(p, sd);
            double off = wall < 40 ? wall + 2.6 : edge + 11;
            V3 q = t.At(s, sd * off);
            if (nearPits(q, 70) || !ClearOfRoad(t, q.x, q.z, 1.5)) continue;
            q.y = GroundY(t, q.x, q.z);
            double yaw = YawOf(fw) + (sd > 0 ? kPi / 2 : -kPi / 2);   // local -Z faces the track
            Quat qq = Quat::AxisAngle({0, 1, 0}, yaw);
            auto L = [&](double x, double y, double z) { return q + qq.Rot({x, y, z}); };
            Box(conc, L(0, -0.4, 0), yaw, {1.7, 0.5, 1.4}, white, -0.5);
            Box(conc, L(0, 0.65, 1.3), yaw, {1.7, 0.55, 0.1}, white, 0.1);
            Box(conc, L(1.6, 0.65, 0.4), yaw, {0.1, 0.55, 0.9}, white, 0.1);
            Box(conc, L(-1.6, 0.65, 0.4), yaw, {0.1, 0.55, 0.9}, white, 0.1);
            for (int a = -1; a <= 1; a += 2) for (int b = -1; b <= 1; b += 2) Box(metal, L(a * 1.6, 1.35, b * 1.3), yaw, {0.04, 1.25, 0.04}, white);
            Box(roof, L(0, 2.62, 0.05), yaw, {1.95, 0.04, 1.65}, C(0.30, 0.34, 0.30));
            Box(plain, L(-0.9, 1.45, -1.36), yaw, {0.55, 0.3, 0.02}, orange);    // flag point board
            Box(plain, L(0.9, 1.45, -1.36), yaw, {0.45, 0.3, 0.02}, white);
            Box(metal, L(1.9, 2.0, -1.5), yaw, {0.03, 2.0, 0.03}, white);        // flag pole
        }
    }

    // ---------------- signage boards on the racing face of the walls (abstract colour panels)
    if (!t.walls.empty()) {
        double acc = 0, b0 = 0, b1 = -1, nextStart = 3; int seed = 0; uint32_t col = white; int hint = -1;
        for (size_t k = 0; k < t.walls.size(); k++) {
            const Wall& w = t.walls[k];
            bool joinedPrev = k > 0 && std::fabs(t.walls[k - 1].x1 - w.x0) + std::fabs(t.walls[k - 1].z1 - w.z0) <= 0.1;
            if (!joinedPrev) { acc = 0; b1 = -1; nextStart = rng.R(2, 20); }
            V3 a{w.x0, 0, w.z0}, b{w.x1, 0, w.z1};
            double L = Len(b - a);
            if (L < 1e-3) continue;
            V3 d = (b - a) / L, nrm{w.nx, 0, w.nz};
            if (Len(nrm) < 0.5) nrm = V3{d.z, 0, -d.x};
            GroundHit ga = t.Query(a.x, a.z, hint), gb = t.Query(b.x, b.z, ga.seg); hint = gb.seg;
            double u0 = acc, u1 = acc + L;
            double H = std::min(0.8, w.h - 0.14);
            while (H > 0.3) {
                if (b1 < u0) {   // start the next board
                    if (nextStart > u1) break;
                    b0 = std::max(nextStart, u0); b1 = b0 + rng.R(6, 11);
                    bool gapLong = rng.U() < 0.4;
                    nextStart = b1 + (gapLong ? rng.R(25, 90) : rng.R(0.6, 3));
                    seed = (int)rng.R(0, 999); col = signCols[(int)rng.R(0, 7.999)];
                }
                double s0 = std::max(b0, u0), s1 = std::min(b1, u1);
                if (s1 > s0) {
                    V3 pa = a + d * (s0 - u0) + nrm * 0.153, pb = a + d * (s1 - u0) + nrm * 0.153;
                    double fa = (s0 - u0) / L, fb = (s1 - u0) / L;
                    double ha = Lerp(ga.h, gb.h, fa), hb = Lerp(ga.h, gb.h, fb), m0 = (w.h - H) * 0.5;
                    Panel(sign, pa, pb, ha + m0, ha + m0 + H, hb + m0, hb + m0 + H, nrm, s0 - b0, s1 - b0, col, seed);
                }
                if (b1 > u1) break;
                if (b1 >= u0 && nextStart > u1) { b1 = -1; break; }
                if (b1 < u0) continue;
                b1 = -1;   // finished inside this segment: maybe start another
            }
            acc = u1;
        }
    }

    // ---------------- large hoardings on frames behind the walls (pit straight far side, Conrod, the Chase)
    for (double s = 4350; s < 5600 && t.length > 5600; s += 70) {
        V3 fw; t.At(s, 0, &fw);
        int sd = ((int)(s / 70) & 1) ? 1 : -1;
        GroundHit g0 = t.Query(t.At(s, 0).x, t.At(s, 0).z);
        const TrackPoint& p = t.pts[g0.seg >= 0 ? g0.seg : 0];
        double wall = wallOf(p, sd);
        if (wall > 30) continue;
        V3 q = t.At(s, sd * (wall + 2.2));
        if (!ClearOfRoad(t, q.x, q.z, 1.2)) continue;
        q.y = GroundY(t, q.x, q.z);
        double yaw = YawOf(fw);
        Quat qq = Quat::AxisAngle({0, 1, 0}, yaw);
        V3 X = qq.Rot({1, 0, 0});
        // board faces the track (normal -sd * right), long axis along the track
        double W = 7.0, y0 = q.y + 1.9, y1 = q.y + 4.3;
        V3 a = q - fw * (W * 0.5), b = q + fw * (W * 0.5);
        V3 nn = X * (-sd);
        Panel(sign, a + nn * 0.05, b + nn * 0.05, y0, y1, y0, y1, nn, 0, W, signCols[(int)rng.R(0, 7.999)], (int)rng.R(0, 999));
        Box(metal, q - fw * (W * 0.5 - 0.5) + V3{0, 2.2, 0} - nn * 0.1, yaw, {0.06, 2.3, 0.06}, white);
        Box(metal, q + fw * (W * 0.5 - 0.5) + V3{0, 2.2, 0} - nn * 0.1, yaw, {0.06, 2.3, 0.06}, white);
        Box(metal, q + V3{0, 3.1, 0} - nn * 0.12, yaw, {0.04, 1.25, W * 0.5}, white);
    }

    // ---------------- start / finish gantry
    {
        V3 fw; V3 a = t.At(1.0, 0, &fw); double yaw = YawOf(fw);
        const TrackPoint& p = t.pts[0];
        double wl = std::min(p.wallL, p.halfWidth + 6), wr = std::min(p.wallR, p.halfWidth + 6);
        Quat q = Quat::AxisAngle({0, 1, 0}, yaw);
        V3 X = q.Rot({1, 0, 0});
        double top = 7.4;
        V3 pl = a - X * (wl + 0.7), pr = a + X * (wr + 0.7);
        pl.y = GroundY(t, pl.x, pl.z); pr.y = GroundY(t, pr.x, pr.z);
        double yb = a.y + top;
        Box(metal, V3{pl.x, (pl.y - 0.5 + yb + 0.6) * 0.5, pl.z}, yaw, {0.35, (yb + 0.6 - pl.y + 0.5) * 0.5, 0.35}, white);
        Box(metal, V3{pr.x, (pr.y - 0.5 + yb + 0.6) * 0.5, pr.z}, yaw, {0.35, (yb + 0.6 - pr.y + 0.5) * 0.5, 0.35}, white);
        double span = (wl + wr + 1.4) * 0.5;
        V3 mid = (pl + pr) * 0.5; mid.y = yb;
        // truss: two chords + verticals
        Box(metal, mid + V3{0, 0.55, 0}, yaw, {span, 0.07, 0.25}, white);
        Box(metal, mid - V3{0, 0.55, 0}, yaw, {span, 0.07, 0.25}, white);
        for (double x = -span; x <= span + 1e-3; x += 1.2) Box(metal, mid + X * x, yaw, {0.04, 0.55, 0.22}, white);
        // abstract sign band facing approaching cars + start light housing
        V3 nb = -fw;
        Panel(sign, mid - X * (span - 0.6) + nb * 0.3, mid + X * (span - 0.6) + nb * 0.3, yb + 0.62, yb + 1.62, yb + 0.62, yb + 1.62, nb, 0, 2 * span - 1.2,
              signCols[0], 17);
        Box(plain, mid + V3{0, -1.1, 0}, yaw, {1.4, 0.4, 0.2}, black);
        for (int k = -2; k <= 2; k++) Box(plain, mid + V3{0, -1.1, 0} + X * (k * 0.52) + nb * 0.21, yaw, {0.16, 0.16, 0.01}, C(0.12, 0.02, 0.02));
    }

    // ---------------- pit building (garages + glazed upper level), pit lane apron, control tower
    // Built parallel to the pit straight on the pits side (the [pits] footprint line only picks the side:
    // it is not parallel to the straight), from just before the finish line toward Hell Corner.
    if (t.hasPits) {
        GroundHit gp = t.Query(t.pitA.x, t.pitA.z);
        const double side = gp.t > 0 ? 1.0 : -1.0;
        const double depth = 15, bay = 6.0, laneW = 13.0;
        const double sFrom = -150, sTo = 250;
        bool towerDone = false;
        for (double s0 = sFrom; s0 < sTo; s0 += bay) {
            double sm = s0 + bay * 0.5; if (sm < 0) sm += t.length;
            V3 fw; t.At(sm, 0, &fw);
            GroundHit gc = t.Query(t.At(sm, 0).x, t.At(sm, 0).z);
            const TrackPoint& tp = t.pts[gc.seg >= 0 ? gc.seg : 0];
            double wall = side > 0 ? tp.wallR : tp.wallL;
            if (wall > 40) wall = tp.halfWidth + 6;
            double fo = wall + laneW;
            V3 P0 = t.At(s0 < 0 ? s0 + t.length : s0, side * fo), P1 = t.At(s0 + bay < 0 ? s0 + bay + t.length : s0 + bay, side * fo);
            V3 d = P1 - P0; d.y = 0; double segL = Len(d); d = d / segL;
            V3 away = Norm(V3{d.z, 0, -d.x} * side);
            double yaw = std::atan2(d.x, d.z);
            V3 f = (P0 + P1) * 0.5;
            V3 c = f + away * (depth * 0.5);
            bool ok = true;
            for (double e : {-0.5, 0.5}) for (double z : {0.0, 1.0}) if (!ClearOfRoad(t, f.x + d.x * e * bay + away.x * depth * z, f.z + d.z * e * bay + away.z * depth * z, 2.0)) ok = false;
            if (!ok) continue;
            double gy = std::min(GroundY(t, f.x, f.z), GroundY(t, c.x + away.x * 7, c.z + away.z * 7));
            V3 base{c.x, gy, c.z}, fr{f.x, gy, f.z};
            double hb = segL * 0.5 + 0.02;
            // body (concrete), garage pier + roller door + lintel
            Box(conc, base + V3{0, 1.6, 0} + away * 1.0, yaw, {depth * 0.5 - 1.0, 3.0, hb}, white, -1.4);
            Box(conc, fr + V3{0, 2.0, 0} + away * 0.3 + d * (hb - 0.45), yaw, {0.3, 2.4, 0.45}, white, -0.4);
            {
                V3 p0 = fr + away * 0.12 - d * hb, p1 = fr + away * 0.12 + d * (hb - 0.9);
                double uv[8] = {0, 0, 0, 3.8, 1, 3.8, 1, 0};
                Quad(metal, p0, p0 + V3{0, 3.8, 0}, p1 + V3{0, 3.8, 0}, p1, -away, uv, white);
                Box(conc, fr + V3{0, 4.15, 0} + away * 0.3, yaw, {0.3, 0.35, hb}, white, 3.8);
            }
            // first floor slab / fascia, glazed upper level, roof overhanging the pit lane
            Box(conc, fr + V3{0, 4.75, 0} + away * (depth * 0.5 - 0.3), yaw, {depth * 0.5 + 0.3, 0.3, hb}, white, 4.4);
            {
                V3 p0 = fr + away * 0.45 - d * hb, p1 = fr + away * 0.45 + d * hb;
                double uv[8] = {0, 5.05, 0, 8.3, 1, 8.3, 1, 5.05};
                Quad(glass, p0 + V3{0, 5.05, 0}, p0 + V3{0, 8.3, 0}, p1 + V3{0, 8.3, 0}, p1 + V3{0, 5.05, 0}, -away, uv, white);
                for (int mm = 0; mm < 3; mm++) Box(metal, fr + away * 0.42 + d * (-hb + mm * segL / 3) + V3{0, 6.7, 0}, yaw, {0.05, 1.65, 0.06}, white);
                Box(conc, base + V3{0, 6.7, 0} + away * 1.5, yaw, {depth * 0.5 - 1.5, 1.65, hb}, white, 5.05);
            }
            Box(roof, fr + V3{0, 8.55, 0} + away * (depth * 0.5 - 2.2), yaw, {depth * 0.5 + 2.2, 0.22, hb + 0.01}, C(0.62, 0.63, 0.64));
            // pit lane apron: asphalt from the garages to the back of the pit wall
            {
                const int K = 6;
                double sa = s0 < 0 ? s0 + t.length : s0, sb = s0 + bay < 0 ? s0 + bay + t.length : s0 + bay;
                V3 w0 = t.At(sa, side * (wall + 0.32)), w1 = t.At(sb, side * (wall + 0.32));
                double hw = 0.5 * (fo - wall - 0.32);
                uint32_t k0 = (uint32_t)lane.v.size();
                for (int e = 0; e < 2; e++) for (int j = 0; j <= K; j++) {
                    V3 A0 = e ? P1 : P0, A1 = e ? w1 : w0;
                    V3 q = A0 + (A1 - A0) * (j / (double)K);
                    double y = std::max(t.Query(q.x, q.z).h, MeshH(t, q.x, q.z)) + 0.035;
                    lane.v.push_back(MkV(V3{q.x, y, q.z}, {0, 1, 0}, -hw + 2 * hw * j / K, s0 + e * bay,
                                         RGBA(0.05f, 0.25f, 0, j == 0 ? 0.7f : 1.0f), hw + 0.5));
                }
                for (int j = 0; j < K; j++) {
                    uint32_t a0 = k0 + j, a1 = a0 + 1, c0 = k0 + K + 1 + j, c1 = c0 + 1;
                    lane.i.insert(lane.i.end(), {a0, c0, c1, a0, c1, a1});
                }
            }
            // control tower behind the garages, near the finish line
            if (!towerDone && s0 >= -12) {
                towerDone = true;
                V3 tcn = base + away * (depth * 0.5 + 6.5);
                tcn.y = GroundY(t, tcn.x, tcn.z);
                Box(conc, tcn + V3{0, 8.0, 0}, yaw, {6, 9.0, 6}, white, -1.0);
                for (int fl = 0; fl < 3; fl++) {
                    double y0 = 6.0 + fl * 3.6;
                    for (int s4 = 0; s4 < 4; s4++) {
                        Quat qq = Quat::AxisAngle({0, 1, 0}, yaw + s4 * kPi / 2);
                        V3 nx = qq.Rot({0, 0, 1}), xx = qq.Rot({1, 0, 0});
                        V3 c2 = tcn + nx * 6.03;
                        double uv[8] = {0, 0, 0, 1, 1, 1, 1, 0};
                        Quad(glass, c2 - xx * 5.6 + V3{0, y0, 0}, c2 - xx * 5.6 + V3{0, y0 + 2.4, 0}, c2 + xx * 5.6 + V3{0, y0 + 2.4, 0}, c2 + xx * 5.6 + V3{0, y0, 0}, nx, uv, white);
                    }
                }
                Box(roof, tcn + V3{0, 17.3, 0}, yaw, {7.2, 0.3, 7.2}, C(0.62, 0.63, 0.64));
                Box(metal, tcn + V3{2, 19.5, 2}, yaw, {0.08, 2.0, 0.08}, white);
            }
        }
    }

    // ---------------- grandstands with roofs, opposite the pits (right side of the pit straight)
    if (t.hasPits) {
        GroundHit gp = t.Query(t.pitA.x, t.pitA.z);
        int pitSide = gp.t > 0 ? 1 : -1, sd = -pitSide;
        for (double sc : {110.0, 205.0, 300.0}) {
            if (sc > t.length * 0.2) continue;
            V3 fw; V3 c0 = t.At(sc, 0, &fw);
            GroundHit g0 = t.Query(c0.x, c0.z);
            const TrackPoint& p = t.pts[g0.seg >= 0 ? g0.seg : 0];
            double wall = std::min(wallOf(p, sd), p.halfWidth + 9);
            double yaw = YawOf(fw);
            Quat q = Quat::AxisAngle({0, 1, 0}, yaw);
            V3 X = q.Rot({1, 0, 0}) * sd;     // away from the track
            V3 front = t.At(sc, sd * (wall + 8.0));
            const double L = 80, rowD = 0.85, rise = 0.42; const int rows = 15;
            bool ok = true;
            for (double e : {-0.5, 0.5}) for (double z : {0.0, rows * rowD + 2}) {
                V3 qq = front + fw * (e * L) + X * z;
                if (!ClearOfRoad(t, qq.x, qq.z, 3.0) || std::fabs(t.Query(qq.x, qq.z).t) < wall + 3.5) ok = false;
            }
            if (!ok) continue;
            double gy = 1e9;
            for (double e : {-0.5, 0.0, 0.5}) { V3 qq = front + fw * (e * L); gy = std::min(gy, GroundY(t, qq.x, qq.z)); }
            front.y = gy;
            uint32_t seat = ((int)sc / 100) % 2 ? C(0.10, 0.22, 0.48) : C(0.55, 0.57, 0.60);
            for (int rr = 0; rr < rows; rr++) {
                double z = (rr + 0.5) * rowD, top = 0.9 + rr * rise;
                Box(conc, front + X * z + V3{0, (top - 1.5) * 0.5, 0}, yaw, {rowD * 0.5, (top + 1.5) * 0.5, L * 0.5}, white, -1.5);
                Box(plain, front + X * (z + 0.12) + V3{0, top + 0.2, 0}, yaw, {0.22, 0.2, L * 0.5 - 0.3}, seat);
            }
            double back = rows * rowD + 0.25, topY = 0.9 + rows * rise;
            Box(conc, front + X * back + V3{0, (topY + 4.2 - 1.5) * 0.5, 0}, yaw, {0.25, (topY + 4.2 + 1.5) * 0.5, L * 0.5}, white, -1.5);
            // roof: cantilever from the back wall, slight fall toward the back
            double ry = topY + 4.3;
            V3 r0 = front + X * (back + 0.4), r1 = front + X * 1.8;
            {
                V3 a0 = r0 - fw * (L * 0.5 + 0.5) + V3{0, ry, 0}, a1 = r0 + fw * (L * 0.5 + 0.5) + V3{0, ry, 0};
                V3 b0 = r1 - fw * (L * 0.5 + 0.5) + V3{0, ry + 0.9, 0}, b1 = r1 + fw * (L * 0.5 + 0.5) + V3{0, ry + 0.9, 0};
                double uv[8] = {0, 0, 0, 1, 1, 1, 1, 0};
                V3 nn = Norm(Cross(a1 - a0, b0 - a0)); if (nn.y < 0) nn = -nn;
                Quad(roof, a0, b0, b1, a1, nn, uv, C(0.70, 0.71, 0.72));
                Quad(roof, a0 - V3{0, 0.25, 0}, b0 - V3{0, 0.25, 0}, b1 - V3{0, 0.25, 0}, a1 - V3{0, 0.25, 0}, -nn, uv, C(0.45, 0.46, 0.47));
            }
            for (double e = -L * 0.5; e <= L * 0.5 + 1e-3; e += 10) {
                V3 cb = front + X * (back + 0.3) + fw * e;
                Box(metal, cb + V3{0, ry * 0.5, 0}, yaw, {0.15, ry * 0.5 + 0.4, 0.15}, white);
                // raking roof beam
                V3 a0 = cb + V3{0, ry + 0.1, 0}, b0 = front + X * 1.8 + fw * e + V3{0, ry + 0.9 - 0.1, 0};
                V3 cm = (a0 + b0) * 0.5; double len = Len(b0 - a0);
                Box(metal, cm - V3{0, 0.3, 0}, yaw, {len * 0.5, 0.25, 0.1}, white);
            }
            // a sign fascia along the roof front edge, facing the track
            V3 nt = -X;
            V3 fa = front + X * 1.75 - fw * (L * 0.5) + V3{0, 0, 0}, fb = front + X * 1.75 + fw * (L * 0.5);
            Panel(sign, fa, fb, ry + 0.1, ry + 1.0, ry + 0.1, ry + 1.0, nt, 0, L, signCols[(int)(sc / 100) % 8], (int)sc);
        }
    }

    // ---------------- footbridge over Conrod Straight (generic), on the straightest piece of it
    if (t.length > 5600) {
        double bestS = -1, bestC = 1e9;
        for (double s = 4500; s < 5200; s += 10) {
            int i = (int)(s / (t.length / n));
            double c = 0; for (int k = -15; k <= 15; k++) c += std::fabs(curvAt(i + k));
            const TrackPoint& p = t.pts[((i % n) + n) % n];
            if (p.wallL > 30 || p.wallR > 30) continue;
            if (c < bestC) { bestC = c; bestS = s; }
        }
        if (bestS > 0) {
            V3 fw; V3 c0 = t.At(bestS, 0, &fw);
            double yaw = YawOf(fw);
            GroundHit g0 = t.Query(c0.x, c0.z);
            const TrackPoint& p = t.pts[g0.seg >= 0 ? g0.seg : 0];
            Quat q = Quat::AxisAngle({0, 1, 0}, yaw);
            V3 X = q.Rot({1, 0, 0});
            double wl = p.wallL + 2.8, wr = p.wallR + 2.8;
            double deckY = c0.y + 6.3;
            V3 cm = c0 + X * ((wr - wl) * 0.5); cm.y = deckY;
            double span = (wl + wr) * 0.5;
            Box(conc, cm, yaw, {span + 2.0, 0.35, 1.6}, white, 5.95 - 6.3);
            for (int e = -1; e <= 1; e += 2) {
                // side parapets carry banners facing the traffic
                V3 pc = cm + fw * (1.62 * e) + V3{0, 1.0, 0};
                V3 nn = fw * (double)e;
                Panel(sign, pc - X * span + nn * 0.02 + V3{0, -0.65, 0}, pc + X * span + nn * 0.02 + V3{0, -0.65, 0},
                      deckY + 0.35, deckY + 1.55, deckY + 0.35, deckY + 1.55, nn, 0, 2 * span, signCols[e > 0 ? 3 : 2], e > 0 ? 401 : 402);
                Box(metal, cm + fw * (1.55 * e) + V3{0, 2.8, 0}, yaw, {span + 2.0, 0.05, 0.05}, white);
                for (double x = -span; x <= span; x += 2.0) Box(metal, cm + fw * (1.55 * e) + X * x + V3{0, 2.0, 0}, yaw, {0.04, 1.65, 0.04}, white);
            }
            Box(roof, cm + V3{0, 3.65, 0}, yaw, {span + 2.0, 0.08, 1.9}, C(0.55, 0.57, 0.6));
            for (int e = -1; e <= 1; e += 2) {
                V3 tw = cm + X * ((span + 2.0 + 2.2) * e);
                double gy = GroundY(t, tw.x, tw.z);
                Box(conc, V3{tw.x, (gy - 0.8 + deckY + 3.7) * 0.5, tw.z}, yaw, {2.2, (deckY + 3.7 - gy + 0.8) * 0.5, 2.0}, white, -0.8);
            }
        }
    }

    // ---------------- tyre barriers in front of the walls at big run-off areas (the Chase, Hell, Murray's)
    for (int i = 0; i < n; i += 1) {
        const TrackPoint& p = t.pts[i];
        double c = curvAt(i);
        if (std::fabs(c) < 0.006) continue;
        int sd = c > 0 ? -1 : 1;
        double wall = wallOf(p, sd), edge = edgeOf(p, sd);
        if (wall > 40 || wall - edge < 9) continue;
        double s = p.s, sB = i + 1 < n ? t.pts[i + 1].s : t.length;
        double step = 0.64 / (1 + std::fabs(c) * wall);   // spacing at the wall (outside of the curve)
        for (double ss = s; ss < sB; ss += step) {
            V3 q = t.At(ss, sd * (wall - 0.4));
            q.y = t.Query(q.x, q.z).h - 0.04;
            // stack of 4 tyres: bulged profile per tyre (reads as tyres, not as a pipe)
            const int S = 7;
            for (int ty = 0; ty < 4; ty++) {
                const double prof[3][2] = {{0.0, 0.27}, {0.12, 0.315}, {0.245, 0.27}};
                uint32_t k = (uint32_t)rubber.v.size();
                double rot = ty * 0.45 + ss * 1.3;
                for (int j = 0; j < 3; j++) for (int a = 0; a <= S; a++) {
                    double an = 2 * kPi * a / S + rot; V3 dn{std::cos(an), 0, std::sin(an)};
                    V3 nn = Norm(dn + V3{0, j == 0 ? -0.8 : (j == 2 ? 0.8 : 0), 0});
                    rubber.v.push_back(MkV(q + dn * prof[j][1] + V3{0, ty * 0.25 + prof[j][0], 0}, nn, a, j, C(1, 1, 1)));
                }
                for (int j = 0; j < 2; j++) for (int a = 0; a < S; a++) {
                    uint32_t i0 = k + j * (S + 1) + a, i1 = i0 + 1, i2 = i0 + S + 1, i3 = i2 + 1;
                    rubber.i.insert(rubber.i.end(), {i0, i2, i3, i0, i3, i1});
                }
            }
        }
    }

    // ---------------- farms on the plain: houses + sheds (footprints shared with the vegetation)
    for (const auto& fp : TracksideFootprints(t)) {
        if (fp.kind == 0) continue;
        V3 c{fp.x, GroundY(t, fp.x, fp.z), fp.z};
        double yaw = fp.yaw;
        Quat q = Quat::AxisAngle({0, 1, 0}, yaw);
        V3 X = q.Rot({1, 0, 0}), Z = q.Rot({0, 0, 1});
        double hx = fp.hx, hz = fp.hz, wh = fp.kind == 1 ? 2.9 : 4.2, pitch = fp.kind == 1 ? 2.2 : 1.3;
        uint32_t wc = fp.kind == 1 ? (fp.style & 1 ? C(0.80, 0.76, 0.66) : C(0.52, 0.30, 0.22)) : white;
        MeshCPU& wm = fp.kind == 1 ? plain : metal;
        Box(wm, c + V3{0, wh * 0.5 - 0.4, 0}, yaw, {hx, wh * 0.5 + 0.4, hz}, wc, -0.8);
        V3 top = c + V3{0, wh, 0};
        Tri(wm, top + X * hx + Z * hz, top + X * hx - Z * hz, top + X * hx + V3{0, pitch, 0}, wc);
        Tri(wm, top - X * hx + Z * hz, top - X * hx - Z * hz, top - X * hx + V3{0, pitch, 0}, wc);
        uint32_t rc = fp.style % 3 == 0 ? C(0.42, 0.13, 0.08) : (fp.style % 3 == 1 ? C(0.22, 0.30, 0.23) : C(0.55, 0.56, 0.57));
        double o = 0.45, uv[8] = {0, 0, 0, 1, 1, 1, 1, 0};
        V3 r0 = top + V3{0, pitch, 0};
        for (int e = -1; e <= 1; e += 2) {
            V3 a = top - X * (hx + o) + Z * ((hz + o) * e) - V3{0, 0.25, 0}, b = top + X * (hx + o) + Z * ((hz + o) * e) - V3{0, 0.25, 0};
            V3 ra = r0 - X * (hx + o), rb = r0 + X * (hx + o);
            V3 nn = Norm(Cross(b - a, ra - a)); if (nn.y < 0) nn = -nn;
            Quad(roof, a, ra, rb, b, nn, uv, rc);
        }
        if (fp.kind == 1) {   // windows
            for (int e = -1; e <= 1; e += 2) for (int w = -1; w <= 1; w += 2) {
                V3 wc2 = c + Z * ((hz + 0.02) * e) + X * (w * hx * 0.5) + V3{0, 1.6, 0};
                double uv2[8] = {0, 0, 0, 1, 1, 1, 1, 0};
                Quad(glass, wc2 - X * 0.8 - V3{0, 0.6, 0}, wc2 - X * 0.8 + V3{0, 0.6, 0}, wc2 + X * 0.8 + V3{0, 0.6, 0}, wc2 + X * 0.8 - V3{0, 0.6, 0}, Z * (double)e, uv2, white);
            }
        }
    }

    for (int k = 0; k < M_COUNT; k++) mesh_[k] = M[k].v.empty() ? -1 : r.CreateMesh(M[k], 150);
}

// Building footprints off the track (houses / sheds on the plain), deterministic: the vegetation keeps clear.
std::vector<TracksideFootprint> TracksideFootprints(const Track& t) {
    std::vector<TracksideFootprint> out;
    if (t.hf.empty() || t.pts.empty()) return out;
    Rng rng(555);
    const double pitY = t.pts[0].p.y;
    double x0 = t.hfX0 + 200, z0 = t.hfZ0 + 200, x1 = t.hfX0 + (t.hfNx - 1) * t.hfCell - 200, z1 = t.hfZ0 + (t.hfNz - 1) * t.hfCell - 200;
    int farms = 0;
    for (int tries = 0; tries < 3000 && farms < 9; tries++) {
        double x = rng.R(x0, x1), z = rng.R(z0, z1);
        double dmin = 1e9;
        for (size_t i = 0; i < t.pts.size(); i += 8) dmin = std::min(dmin, std::hypot(t.pts[i].p.x - x, t.pts[i].p.z - z));
        if (dmin < 160 || dmin > 900) continue;
        if (MeshH(t, x, z) - pitY > 30) continue;
        if (std::fabs(MeshH(t, x + 15, z) - MeshH(t, x - 15, z)) > 4 || std::fabs(MeshH(t, x, z + 15) - MeshH(t, x, z - 15)) > 4) continue;
        bool clash = false;
        for (auto& f : out) if (std::hypot(f.x - x, f.z - z) < 150) clash = true;
        if (clash) continue;
        double yaw = rng.R(0, kPi);
        TracksideFootprint h{x, z, yaw, rng.R(6, 8), rng.R(4.5, 5.5), 1, (int)rng.R(0, 5.99)};
        out.push_back(h);
        double ang = rng.R(0, 2 * kPi);
        TracksideFootprint s{x + std::cos(ang) * 28, z + std::sin(ang) * 28, yaw + rng.R(-0.2, 0.2), rng.R(7, 10), rng.R(5, 7), 2, (int)rng.R(0, 5.99)};
        out.push_back(s);
        farms++;
    }
    return out;
}

int VegDebugFlags();   // vegetation.cpp (profiling switch)
void Trackside::Draw(Renderer& r) {
    if (VegDebugFlags() & 32) return;
    Material conc; conc.id = MAT_CONCRETE;
    Material metal; metal.id = MAT_METAL; metal.r = 0.62f; metal.g = 0.63f; metal.b = 0.64f; metal.rough = 0.42f;
    Material plain; plain.id = MAT_PLAIN; plain.rough = 0.6f;
    Material sign; sign.id = MAT_SIGN; sign.rough = 0.5f;
    Material glass; glass.id = MAT_PLAIN; glass.r = 0.05f; glass.g = 0.065f; glass.b = 0.08f; glass.rough = 0.06f;
    Material rubber; rubber.id = MAT_RUBBER; rubber.r = 0.035f; rubber.g = 0.035f; rubber.b = 0.037f;
    Material lane; lane.id = MAT_ASPHALT;
    Material roof; roof.id = MAT_PLAIN; roof.rough = 0.42f;
    const Material* mats[M_COUNT] = {&conc, &metal, &plain, &sign, &glass, &rubber, &lane, &roof};
    for (int k = 0; k < M_COUNT; k++) if (mesh_[k] >= 0) r.Draw(mesh_[k], M4::Identity(), *mats[k]);
}
