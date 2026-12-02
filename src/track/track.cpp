#include "track.h"
#include "racing_line.h"
#include <cstdio>
#include <cmath>
#include <cfloat>
#include <cstdint>

const SurfaceProps& GetSurface(int s) {
    static const SurfaceProps k[SURF_COUNT] = {
        {1.00, 0.000, 0.0006, 1.5},  // asphalt
        {0.95, 0.002, 0.0040, 0.25}, // kerb
        {0.55, 0.060, 0.0150, 0.9},  // grass
        {0.45, 0.250, 0.0200, 0.4},  // gravel
        {0.60, 0.080, 0.0150, 0.7},  // dirt
    };
    return k[Clamp(s, 0, SURF_COUNT - 1)];
}

static double Hash2(int x, int z) {
    uint32_t h = (uint32_t)x * 374761393u + (uint32_t)z * 668265263u;
    h = (h ^ (h >> 13)) * 1274126177u; h ^= h >> 16;
    return (h & 0xFFFFFF) / (double)0xFFFFFF * 2.0 - 1.0;
}
static double ValueNoise(double x, double z) {
    double fx = std::floor(x), fz = std::floor(z);
    int ix = (int)fx, iz = (int)fz;
    double u = x - fx, v = z - fz;
    u = u * u * (3 - 2 * u); v = v * v * (3 - 2 * v);
    double a = Hash2(ix, iz), b = Hash2(ix + 1, iz), c = Hash2(ix, iz + 1), d = Hash2(ix + 1, iz + 1);
    return Lerp(Lerp(a, b, u), Lerp(c, d, u), v);
}
double RoadNoise(double x, double z, double scale) {
    double s = 1.0 / scale;
    return 0.7 * ValueNoise(x * s, z * s) + 0.3 * ValueNoise(x * s * 2.7 + 17.3, z * s * 2.7 - 9.1);
}

void Track::Finalize() {
    size_t n = pts.size();
    double s = 0;
    for (size_t i = 0; i < n; i++) {
        pts[i].s = s;
        const V3& a = pts[i].p; const V3& b = pts[(i + 1) % n].p;
        V3 d{b.x - a.x, 0, b.z - a.z};
        s += Len(V3{b.x - a.x, b.y - a.y, b.z - a.z});
        pts[i].fwd = Norm(d);
        pts[i].right = Cross(V3{0, 1, 0}, pts[i].fwd);
    }
    length = s;
    // signed curvature over a +-6 point window (heading change / distance)
    curv.assign(n, 0.0);
    for (int i = 0; i < (int)n; i++) {
        int a = (i - 6 + (int)n) % (int)n, b = (i + 6) % (int)n;
        double ha = std::atan2(pts[a].fwd.x, pts[a].fwd.z), hb = std::atan2(pts[b].fwd.x, pts[b].fwd.z);
        double dh = std::remainder(hb - ha, 2 * kPi);
        double ds = pts[b].s - pts[a].s; if (ds <= 0) ds += s;
        curv[i] = dh / std::max(1.0, ds);
    }
    // spatial grid of segments (padded by max reach so off-track queries still find the nearest segment)
    double mnx = DBL_MAX, mnz = DBL_MAX, mxx = -DBL_MAX, mxz = -DBL_MAX;
    for (auto& p : pts) { mnx = std::min(mnx, p.p.x); mnz = std::min(mnz, p.p.z); mxx = std::max(mxx, p.p.x); mxz = std::max(mxz, p.p.z); }
    const double pad = 400;
    minX_ = mnx - pad; minZ_ = mnz - pad;
    nx_ = (int)((mxx - mnx + 2 * pad) / cellSize_) + 1;
    nz_ = (int)((mxz - mnz + 2 * pad) / cellSize_) + 1;
    grid_.assign((size_t)nx_ * nz_, {});
    const double reach = 60; // segments are registered in all cells within this distance
    for (int i = 0; i < (int)n; i++) {
        const V3& a = pts[i].p; const V3& b = pts[(i + 1) % n].p;
        int x0 = (int)((std::min(a.x, b.x) - reach - minX_) / cellSize_), x1 = (int)((std::max(a.x, b.x) + reach - minX_) / cellSize_);
        int z0 = (int)((std::min(a.z, b.z) - reach - minZ_) / cellSize_), z1 = (int)((std::max(a.z, b.z) + reach - minZ_) / cellSize_);
        for (int z = std::max(0, z0); z <= std::min(nz_ - 1, z1); z++)
            for (int x = std::max(0, x0); x <= std::min(nx_ - 1, x1); x++) grid_[(size_t)z * nx_ + x].segs.push_back(i);
    }
    // wall grid: a wall is listed in every cell it passes within 4 m of, so one lookup at the car's
    // centre finds every wall its body (half diagonal ~2.7 m) can touch
    wallGrid_.clear(); wNx_ = wNz_ = 0;
    if (!walls.empty()) {
        double wx0 = DBL_MAX, wz0 = DBL_MAX, wx1 = -DBL_MAX, wz1 = -DBL_MAX;
        for (auto& w : walls) { wx0 = std::min({wx0, w.x0, w.x1}); wz0 = std::min({wz0, w.z0, w.z1}); wx1 = std::max({wx1, w.x0, w.x1}); wz1 = std::max({wz1, w.z0, w.z1}); }
        const double r = 4.0;
        wMinX_ = wx0 - r - wCell_; wMinZ_ = wz0 - r - wCell_;
        wNx_ = (int)((wx1 - wMinX_ + r) / wCell_) + 2; wNz_ = (int)((wz1 - wMinZ_ + r) / wCell_) + 2;
        wallGrid_.assign((size_t)wNx_ * wNz_, {});
        for (int k = 0; k < (int)walls.size(); k++) {
            const Wall& w = walls[k];
            int x0 = (int)((std::min(w.x0, w.x1) - r - wMinX_) / wCell_), x1 = (int)((std::max(w.x0, w.x1) + r - wMinX_) / wCell_);
            int z0 = (int)((std::min(w.z0, w.z1) - r - wMinZ_) / wCell_), z1 = (int)((std::max(w.z0, w.z1) + r - wMinZ_) / wCell_);
            for (int z = std::max(0, z0); z <= std::min(wNz_ - 1, z1); z++)
                for (int x = std::max(0, x0); x <= std::min(wNx_ - 1, x1); x++) wallGrid_[(size_t)z * wNx_ + x].push_back(k);
        }
        // track-facing normals (toward the nearest centreline point) and free ends
        for (auto& w : walls) {
            double dx = w.x1 - w.x0, dz = w.z1 - w.z0, L = std::max(1e-6, std::sqrt(dx * dx + dz * dz));
            double nx = dz / L, nz = -dx / L, mx = 0.5 * (w.x0 + w.x1), mz = 0.5 * (w.z0 + w.z1);
            GroundHit g = Query(mx, mz);
            double side = 1;
            if (g.seg >= 0) { const V3& c = pts[g.seg].p; side = (c.x - mx) * nx + (c.z - mz) * nz >= 0 ? 1 : -1; }
            w.nx = nx * side; w.nz = nz * side;
        }
        for (int k = 0; k < (int)walls.size(); k++) {
            Wall& w = walls[k];
            for (int j : WallsNear(w.x0, w.z0)) if (j != k) {
                const Wall& o = walls[j];
                if (std::fabs(o.x1 - w.x0) + std::fabs(o.z1 - w.z0) < 0.05 || std::fabs(o.x0 - w.x0) + std::fabs(o.z0 - w.z0) < 0.05) w.endA = false;
            }
            for (int j : WallsNear(w.x1, w.z1)) if (j != k) {
                const Wall& o = walls[j];
                if (std::fabs(o.x0 - w.x1) + std::fabs(o.z0 - w.z1) < 0.05 || std::fabs(o.x1 - w.x1) + std::fabs(o.z1 - w.z1) < 0.05) w.endB = false;
            }
        }
    }
}

const std::vector<int>& Track::WallsNear(double x, double z) const {
    static const std::vector<int> none;
    if (wallGrid_.empty()) return none;
    int cx = (int)std::floor((x - wMinX_) / wCell_), cz = (int)std::floor((z - wMinZ_) / wCell_);
    if (cx < 0 || cz < 0 || cx >= wNx_ || cz >= wNz_) return none;
    return wallGrid_[(size_t)cz * wNx_ + cx];
}

double Track::TerrainH(double x, double z) const {
    if (hf.empty()) return groundY;
    double fx = Clamp((x - hfX0) / hfCell, 0.0, hfNx - 1.001), fz = Clamp((z - hfZ0) / hfCell, 0.0, hfNz - 1.001);
    int i = (int)fx, j = (int)fz; double u = fx - i, v = fz - j;
    const float* r0 = &hf[(size_t)j * hfNx + i]; const float* r1 = r0 + hfNx;
    return Lerp(Lerp((double)r0[0], (double)r0[1], u), Lerp((double)r1[0], (double)r1[1], u), v);
}

V3 Track::TerrainN(double x, double z) const {
    if (hf.empty()) return {0, 1, 0};
    const double e = 2.0;
    double dx = TerrainH(x + e, z) - TerrainH(x - e, z), dz = TerrainH(x, z + e) - TerrainH(x, z - e);
    return Norm(V3{-dx, 2 * e, -dz});
}

// Squared horizontal distance from (x,z) to segment i; u = 0..1 along, t = signed lateral (+ right).
// (x, z) -> station u along segment i and lateral offset t: the exact inverse of At(). A segment's region is
// bounded by the cross-section lines of its two stations (each along that station's right vector), and the
// cross-section direction is interpolated in between, exactly as the road mesh is built (scene.cpp uses At()).
// The old perpendicular projection onto each straight 2 m chord disagreed with that: on the inside of a
// corner two neighbouring chords mapped the same point to stations about t x (heading change) apart, so the
// height (grade x that), bank and kerb profile stepped at every station boundary. At Forrest's Elbow the
// inside wheels hit a 2 m "washboard" (inside front unloading to 0 N at 12 Hz): the high-frequency
// shake in tight corners. Returns the squared distance used to pick the segment (t^2 inside its region).
double Track::ProjectSeg(int i, double x, double z, double& t, double& u) const {
    const TrackPoint& A = pts[i]; const TrackPoint& B = pts[(i + 1) % pts.size()];
    const double dx = B.p.x - A.p.x, dz = B.p.z - A.p.z, L2 = dx * dx + dz * dz;
    const double px = x - A.p.x, pz = z - A.p.z;
    if (L2 <= 0) { u = 0; t = px * A.right.x + pz * A.right.z; return px * px + pz * pz; }
    // f(u) = (P - A - D u) . F(u), F(u) = lerp(A.fwd, B.fwd, u): quadratic, solved by Newton from the chord projection
    const double fax = A.fwd.x, faz = A.fwd.z, gx = B.fwd.x - fax, gz = B.fwd.z - faz;
    const double c0 = px * fax + pz * faz, c1 = px * gx + pz * gz - (dx * fax + dz * faz), c2 = -(dx * gx + dz * gz);
    double uu = (px * dx + pz * dz) / L2;
    for (int k = 0; k < 4; k++) {
        const double f = c0 + uu * (c1 + uu * c2), df = c1 + 2 * c2 * uu;
        if (std::fabs(df) < 1e-12) break;
        uu -= f / df;
    }
    if (!std::isfinite(uu)) uu = (px * dx + pz * dz) / L2;
    u = Clamp(uu, 0.0, 1.0);
    const double cx = dx * u, cz = dz * u;
    double rx = A.right.x + (B.right.x - A.right.x) * u, rz = A.right.z + (B.right.z - A.right.z) * u;
    const double rl = std::sqrt(rx * rx + rz * rz); if (rl > 1e-9) { rx /= rl; rz /= rl; }
    const double ex = px - cx, ez = pz - cz;
    t = ex * rx + ez * rz;
    // outside the region: distance to the nearest station cross-section adds on (picks the neighbour)
    const double over = (uu - u) * std::sqrt(L2);
    return t * t + over * over;
}

double Track::CentreH(int seg, double u, double* slope) const {
    const int n = (int)pts.size();
    const TrackPoint& P = pts[(seg - 1 + n) % n]; const TrackPoint& A = pts[seg];
    const TrackPoint& B = pts[(seg + 1) % n]; const TrackPoint& Q = pts[(seg + 2) % n];
    auto hd = [](const V3& a, const V3& b) { return std::max(0.05, std::sqrt((b.x - a.x) * (b.x - a.x) + (b.z - a.z) * (b.z - a.z))); };
    const double d0 = hd(P.p, A.p), d1 = hd(A.p, B.p), d2 = hd(B.p, Q.p);
    const double mA = (B.p.y - P.p.y) / (d0 + d1), mB = (Q.p.y - A.p.y) / (d1 + d2);   // slopes at A and B
    const double u2 = u * u, u3 = u2 * u;
    const double h = (2 * u3 - 3 * u2 + 1) * A.p.y + (u3 - 2 * u2 + u) * d1 * mA + (-2 * u3 + 3 * u2) * B.p.y + (u3 - u2) * d1 * mB;
    if (slope) *slope = ((6 * u2 - 6 * u) * A.p.y + (3 * u2 - 4 * u + 1) * d1 * mA + (-6 * u2 + 6 * u) * B.p.y + (3 * u2 - 2 * u) * d1 * mB) / d1;
    return h;
}

// Ground height at (x,z) using centreline segment `seg`: road (+bank, kerb lip), blending to the
// terrain over 6 m beyond the kerb. surf/blend are optional outputs.
double Track::SurfaceH(int seg, double x, double z, int* surf, double* blend) const {
    int n = (int)pts.size();
    double t, u; ProjectSeg(seg, x, z, t, u);
    const TrackPoint& A = pts[seg]; const TrackPoint& B = pts[(seg + 1) % n];
    double hw = Lerp(A.halfWidth, B.halfWidth, u), bank = Lerp(A.bank, B.bank, u);
    double kerbW = t > 0 ? Lerp(A.kerbR, B.kerbR, u) : Lerp(A.kerbL, B.kerbL, u);
    double roadH = CentreH(seg, u) - std::tan(bank) * t;
    double at = std::fabs(t), edge = hw + kerbW;
    int s = SURF_ASPHALT;
    if (at > edge) s = t > 0 ? (u < 0.5 ? A.surfR : B.surfR) : (u < 0.5 ? A.surfL : B.surfL);
    else if (at > hw) {
        s = SURF_KERB;
        double k = (at - hw) / std::max(0.05, kerbW); // raised kerb profile: crown kerbH, ramped up from the road
        roadH += Lerp(A.kerbH, B.kerbH, u) * std::sin(Clamp(k, 0.0, 1.0) * kPi * 0.5 + 0.3);
        // rounded transverse rumble ridges (cosine, so a tyre rolls over them: rhythm, not kicks),
        // faded in over the first 15 cm so the kerb edge itself has no step
        double sAl = A.s + u * Len(B.p - A.p);
        roadH += kKerbRidgeHeight * 0.5 * (1 - std::cos(2 * kPi * sAl / kKerbRidgePitch)) * Smoothstep(0.0, 0.15, at - hw);
    }
    double b = Smoothstep(edge, edge + 6.0, at);
    if (surf) *surf = s;
    if (blend) *blend = b;
    return b > 0 ? roadH * (1 - b) + TerrainH(x, z) * b : roadH;
}

GroundHit Track::Query(double x, double z, int hint) const {
    GroundHit g;
    int n = (int)pts.size();
    int best = -1; double bestD = DBL_MAX, bestT = 0, bestU = 0;
    auto test = [&](int i) { double t, u, d = ProjectSeg(i, x, z, t, u); if (d < bestD) { bestD = d; best = i; bestT = t; bestU = u; } };
    if (hint >= 0) for (int k = -3; k <= 3; k++) test(((hint + k) % n + n) % n);
    if (hint < 0 || bestD > 25.0) {
        int cx = (int)((x - minX_) / cellSize_), cz = (int)((z - minZ_) / cellSize_);
        if (cx >= 0 && cz >= 0 && cx < nx_ && cz < nz_) for (int i : grid_[(size_t)cz * nx_ + cx].segs) test(i);
    }
    if (best < 0) { g.h = TerrainH(x, z); g.n = TerrainN(x, z); return g; } // far from the track
    const TrackPoint& A = pts[best]; const TrackPoint& B = pts[(best + 1) % n];
    g.seg = best; g.t = bestT; g.s = A.s + bestU * Len(B.p - A.p);
    double blend;
    g.h = SurfaceH(best, x, z, &g.surface, &blend);
    if (blend <= 0) {
        // on the road: analytic normal from the centreline slope and banking
        double bank = Lerp(A.bank, B.bank, bestU);
        double slopeF; CentreH(best, bestU, &slopeF);
        const V3 fu = Norm(A.fwd * (1 - bestU) + B.fwd * bestU), ru = Norm(A.right * (1 - bestU) + B.right * bestU);
        V3 tf = Norm(fu + V3{0, slopeF, 0}), tr = Norm(ru + V3{0, -std::tan(bank), 0});
        g.n = Norm(Cross(tf, tr));
    } else {
        // verge / terrain: finite differences of the blended surface (only off-road, so rarely paid)
        const double e = 0.5;
        double dx = SurfaceH(best, x + e, z, nullptr, nullptr) - SurfaceH(best, x - e, z, nullptr, nullptr);
        double dz = SurfaceH(best, x, z + e, nullptr, nullptr) - SurfaceH(best, x, z - e, nullptr, nullptr);
        g.n = Norm(V3{-dx, 2 * e, -dz});
    }
    if (g.n.y < 0) g.n = -g.n;
    return g;
}

V3 Track::At(double s, double t, V3* fwd) const {
    int n = (int)pts.size();
    s = std::fmod(s, length); if (s < 0) s += length;
    // binary search segment
    int lo = 0, hi = n - 1;
    while (lo < hi) { int m = (lo + hi + 1) / 2; if (pts[m].s <= s) lo = m; else hi = m - 1; }
    const TrackPoint& A = pts[lo]; const TrackPoint& B = pts[(lo + 1) % n];
    double segL = (lo + 1 < n ? B.s : length) - A.s;
    double u = segL > 0 ? (s - A.s) / segL : 0;
    V3 p = A.p + (B.p - A.p) * u;
    p.y = CentreH(lo, u);
    V3 r = Norm(A.right * (1 - u) + B.right * u);
    if (fwd) *fwd = Norm(A.fwd * (1 - u) + B.fwd * u);
    double bank = Lerp(A.bank, B.bank, u);
    return p + r * t + V3{0, -std::tan(bank) * t, 0};
}

void Track::BuildLineAndSurface(const std::string& lineCsv, const SurfaceConfig& cfg) {
    std::string why;
    lineBaked = !lineCsv.empty() && LoadRacingLine(lineCsv, *this, line, &lineV, &why);
    if (lineBaked) lineNote = "baked optimised line (" + lineCsv + ")";
    if (!lineBaked) {
        lineNote = lineCsv.empty() ? "minimum-curvature line" : why + ", using the minimum-curvature line";
        std::vector<double> lo, hi; RacingLineBounds(*this, lo, hi);
        MinCurvatureLine(*this, lo, hi, line); lineV.clear();
    }
    surf.Build(*this, line, cfg);
}

// ---------------------------------------------------------------------------------------------
// Test track: closed Catmull-Rom loop through control points, flat. Width 12 m, kerbs on corners.
// ---------------------------------------------------------------------------------------------
static V3 CatmullRom(const V3& p0, const V3& p1, const V3& p2, const V3& p3, double t) {
    double t2 = t * t, t3 = t2 * t;
    return (p1 * 2.0 + (p2 - p0) * t + (p0 * 2.0 - p1 * 5.0 + p2 * 4.0 - p3) * t2 + (p3 - p0 + p1 * 3.0 - p2 * 3.0) * t3) * 0.5;
}

Track MakeTestTrack() {
    Track tr;
    tr.name = "Test Circuit";
    // Control points (x, z) in metres. Clockwise when viewed from above. Main straight along +Z.
    const double cp[][2] = {
        {0, -200}, {0, 300}, {0, 800},                    // main straight (1 km+)
        {15, 900}, {60, 940}, {110, 920}, {125, 870},     // hairpin (tight right)
        {120, 780}, {150, 700}, {210, 660},              // short chute, kink left
        {280, 640}, {330, 590}, {320, 520}, {260, 480},   // esses
        {250, 400}, {300, 320}, {420, 260},               // fast sweeper right
        {520, 160}, {540, 40}, {500, -80},                // long fast right-hander
        {420, -160}, {380, -260}, {400, -360},            // chicane
        {370, -450}, {280, -480}, {160, -440},            // medium right
        {80, -380}, {20, -320},                           // final left-right onto straight
    };
    const int nc = sizeof(cp) / sizeof(cp[0]);
    std::vector<V3> c(nc);
    for (int i = 0; i < nc; i++) c[i] = V3{cp[i][0], 0, cp[i][1]};
    // sample densely then resample to uniform ~2 m spacing
    std::vector<V3> dense;
    for (int i = 0; i < nc; i++)
        for (int k = 0; k < 200; k++)
            dense.push_back(CatmullRom(c[(i - 1 + nc) % nc], c[i], c[(i + 1) % nc], c[(i + 2) % nc], k / 200.0));
    std::vector<V3> uni; uni.push_back(dense[0]);
    double acc = 0; const double step = 2.0;
    for (size_t i = 1; i <= dense.size(); i++) {
        V3 a = dense[i - 1], b = dense[i % dense.size()];
        double L = Len(b - a);
        while (acc + L >= step) { double u = (step - acc) / L; a = a + (b - a) * u; L -= step - acc; acc = 0; uni.push_back(a); }
        acc += L;
    }
    if (Len(uni.back() - uni.front()) < 1.0) uni.pop_back();
    for (auto& p : uni) tr.pts.push_back(TrackPoint{p, 6.0, 0, 0, 0, 0, {}, {}});
    tr.Finalize();
    // kerbs where curvature is significant (on the inside, and outside on exits)
    int n = (int)tr.pts.size();
    for (int i = 0; i < n; i++) {
        V3 f0 = tr.pts[(i - 4 + n) % n].fwd, f1 = tr.pts[(i + 4) % n].fwd;
        double turn = Cross(f0, f1).y; // >0 = turning right (with our convention)
        double curv = std::fabs(turn) / 16.0;
        if (curv > 0.0025) {
            double w = 1.2;
            if (turn > 0) { tr.pts[i].kerbR = w; tr.pts[i].kerbL = 0.9; } else { tr.pts[i].kerbL = w; tr.pts[i].kerbR = 0.9; }
        }
    }
    tr.groundY = 0;
    tr.startPos = tr.At(60, 0, nullptr);
    tr.startYaw = 0; // main straight heads +Z
    tr.BuildLineAndSurface("", SurfaceConfig{});
    return tr;
}
