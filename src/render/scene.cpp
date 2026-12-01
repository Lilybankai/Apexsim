#include "scene.h"
#include <cmath>

static double Rand01(uint32_t& s) { s = s * 1664525u + 1013904223u; return (s >> 8) / 16777216.0; }

static M4 BoxXf(V3 c, double yaw = 0) { return M4::FromRT(Quat::AxisAngle({0, 1, 0}, yaw), c); }

// Normal of the road surface at (s, t): slope along + banking across (matters on Bathurst's 16% grades).
static V3 RoadN(const Track& t, double s, double tt) {
    V3 f = t.At(s + 1, tt) - t.At(s - 1, tt), rr = t.At(s, tt + 0.5) - t.At(s, tt - 0.5);
    V3 nn = Norm(Cross(f, rr));
    return nn.y < 0 ? -nn : nn;
}

void Scene::Build(Renderer& r, const Track& t, const CarParams& cp) {
    const int n = (int)t.pts.size();
    // ---------------- road ----------------
    {
        MeshCPU m;
        for (int i = 0; i <= n; i++) {
            const TrackPoint& p = t.pts[i % n];
            double s = i < n ? p.s : t.length;
            for (int side = -1; side <= 1; side += 2) {
                double tt = side * p.halfWidth;
                Vertex v; v.p = t.At(p.s, tt); v.n = RoadN(t, p.s, tt); v.u = (float)tt; v.v = (float)s; v.aux = (float)p.halfWidth;
                m.v.push_back(v);
            }
        }
        for (int i = 0; i < n; i++) {
            uint32_t a = i * 2, b = a + 1, c = a + 2, d = a + 3;
            m.i.insert(m.i.end(), {a, c, d, a, d, b});
        }
        road_ = r.CreateMesh(m);
    }
    // ---------------- kerbs ----------------
    {
        MeshCPU m;
        for (int side = -1; side <= 1; side += 2) {
            for (int i = 0; i < n; i++) {
                const TrackPoint& A = t.pts[i]; const TrackPoint& B = t.pts[(i + 1) % n];
                double kA = side < 0 ? A.kerbL : A.kerbR, kB = side < 0 ? B.kerbL : B.kerbR;
                if (kA <= 0 || kB <= 0) continue;
                double sB = (i + 1 < n) ? B.s : t.length;
                const double prof[3][2] = {{0, 0.0}, {0.5, 0.02}, {1.0, 0.025}};
                for (int k = 0; k < 2; k++) {
                    auto vtx = [&](const TrackPoint& P, double kw, double sv, int j) {
                        double tt = side * (P.halfWidth + kw * prof[j][0]);
                        Vertex v; v.p = t.At(P.s, tt); v.p.y += (float)prof[j][1]; v.n = RoadN(t, P.s, tt);
                        v.u = (float)tt; v.v = (float)sv; v.aux = (float)P.halfWidth; return v;
                    };
                    Vertex a = vtx(A, kA, A.s, k), b = vtx(A, kA, A.s, k + 1), c = vtx(B, kB, sB, k + 1), d = vtx(B, kB, sB, k);
                    m.Quad(a, b, c, d);
                }
                // outer face down to ground
                V3 o1 = t.At(A.s, side * (A.halfWidth + kA)), o2 = t.At(B.s, side * (B.halfWidth + kB));
                AddQuad(m, o1 + V3{0, 0.025, 0}, o2 + V3{0, 0.025, 0}, o2 + V3{0, -0.05, 0}, o1 + V3{0, -0.05, 0}, RGBA(0.8f, 0.8f, 0.8f), false);
            }
        }
        kerbs_ = r.CreateMesh(m);
    }
    // ---------------- ground: DEM terrain (real tracks) or flat plane (test circuit) + distant hills ----------------
    V3 c{};
    for (auto& p : t.pts) c += p.p;
    c = c / (double)n;
    const bool terrain = !t.hf.empty();
    {
        MeshCPU m;
        const double R = terrain ? 9000 : 2600, gy = t.groundY - (terrain ? 25.0 : 0.03);
        const int N = 64;
        if (!terrain) {
            for (int z = 0; z <= N; z++) for (int x = 0; x <= N; x++) { // grid so fog/vertex precision is fine
                Vertex v; v.p = V3{c.x - R + 2 * R * x / N, gy, c.z - R + 2 * R * z / N}; v.n = {0, 1, 0};
                m.v.push_back(v);
            }
            for (int z = 0; z < N; z++) for (int x = 0; x < N; x++) {
                uint32_t a = z * (N + 1) + x, b = a + 1, d = a + N + 1, e = d + 1;
                m.i.insert(m.i.end(), {a, d, e, a, e, b});
            }
        } else {
            // heightfield mesh (already blended into the road corridor by trackgen)
            const int nx = t.hfNx, nz = t.hfNz;
            for (int j = 0; j < nz; j++) for (int i = 0; i < nx; i++) {
                double x = t.hfX0 + i * t.hfCell, z = t.hfZ0 + j * t.hfCell;
                Vertex v; v.p = V3{x, (double)t.hf[(size_t)j * nx + i], z}; v.n = t.TerrainN(x, z);
                m.v.push_back(v);
            }
            for (int j = 0; j + 1 < nz; j++) for (int i = 0; i + 1 < nx; i++) {
                uint32_t a = j * nx + i, b = a + 1, d = a + nx, e = d + 1;
                m.i.insert(m.i.end(), {a, d, e, a, e, b});
            }
            // skirt from the heightfield border down to the far plane, then the far plane as a ring
            std::vector<V3> edge;
            for (int i = 0; i < nx - 1; i++) edge.push_back({t.hfX0 + i * t.hfCell, 0, t.hfZ0});
            for (int j = 0; j < nz - 1; j++) edge.push_back({t.hfX0 + (nx - 1) * t.hfCell, 0, t.hfZ0 + j * t.hfCell});
            for (int i = nx - 1; i > 0; i--) edge.push_back({t.hfX0 + i * t.hfCell, 0, t.hfZ0 + (nz - 1) * t.hfCell});
            for (int j = nz - 1; j > 0; j--) edge.push_back({t.hfX0, 0, t.hfZ0 + j * t.hfCell});
            uint32_t base = (uint32_t)m.v.size();
            for (auto& e : edge) {
                V3 out = Norm(V3{e.x - c.x, 0, e.z - c.z});
                Vertex a; a.p = V3{e.x, t.TerrainH(e.x, e.z), e.z}; a.n = t.TerrainN(e.x, e.z);
                Vertex b; b.p = V3{e.x + out.x * 1500, gy, e.z + out.z * 1500}; b.n = {0, 1, 0};
                m.v.push_back(a); m.v.push_back(b);
            }
            uint32_t ne = (uint32_t)edge.size();
            for (uint32_t k = 0; k < ne; k++) {
                uint32_t a = base + k * 2, b = a + 1, c2 = base + ((k + 1) % ne) * 2, d = c2 + 1;
                m.i.insert(m.i.end(), {a, c2, d, a, d, b});
            }
            // far plane ring out to R
            uint32_t rb = (uint32_t)m.v.size();
            for (uint32_t k = 0; k < ne; k++) {
                V3 e = edge[k]; V3 out = Norm(V3{e.x - c.x, 0, e.z - c.z});
                Vertex v; v.p = V3{c.x + out.x * R * 0.92, gy, c.z + out.z * R * 0.92}; v.n = {0, 1, 0};
                m.v.push_back(v);
            }
            for (uint32_t k = 0; k < ne; k++) {
                uint32_t a = base + k * 2 + 1, c2 = base + ((k + 1) % ne) * 2 + 1, o0 = rb + k, o1 = rb + (k + 1) % ne;
                m.i.insert(m.i.end(), {a, o0, o1, a, o1, c2});
            }
        }
        // hills ring
        uint32_t base = (uint32_t)m.v.size();
        const int S = 256;
        for (int i = 0; i <= S; i++) {
            double an = 2 * kPi * i / S;
            double h = 60 + 140 * RoadNoise(std::cos(an) * 6, std::sin(an) * 6, 1.0) + 90 * RoadNoise(an * 9, 3.3, 1.0);
            h = std::max(25.0, h + 80) * (terrain ? 2.0 : 1.0);
            for (int k = 0; k < 3; k++) {
                double rr = R * (k == 0 ? 0.92 : (k == 1 ? 1.05 : 1.25));
                double yy = k == 0 ? gy : gy + (k == 1 ? h * 0.75 : h);
                Vertex v; v.p = V3{c.x + std::cos(an) * rr, yy, c.z + std::sin(an) * rr}; v.n = Norm(V3{-std::cos(an) * 0.5, 1, -std::sin(an) * 0.5});
                v.col = RGBA(0.75f, 0.85f, 0.95f);
                m.v.push_back(v);
            }
        }
        for (int i = 0; i < S; i++) for (int k = 0; k < 2; k++) {
            uint32_t a = base + i * 3 + k, b = a + 1, d = a + 3, e = d + 1;
            m.i.insert(m.i.end(), {a, d, e, a, e, b});
        }
        ground_ = r.CreateMesh(m);
    }
    // ---------------- verges: strips from the kerb edge out to the wall / terrain, following Query() ----------------
    // so the visible ground matches what the wheels feel. Grass uses the grass shader; dirt and gravel are tinted.
    if (terrain) {
        MeshCPU grass, plain;
        const uint32_t dirtCol = RGBA(0.30f, 0.22f, 0.14f), gravelCol = RGBA(0.55f, 0.50f, 0.40f);
        const int K = 5;
        for (int side = -1; side <= 1; side += 2) {
            for (int i = 0; i < n; i++) {
                const TrackPoint& A = t.pts[i]; const TrackPoint& B = t.pts[(i + 1) % n];
                int surf = side < 0 ? A.surfL : A.surfR;
                auto outer = [&](const TrackPoint& P) { // strip width: up to the wall (dirt), a gravel trap, or 8 m of grass
                    double edge = P.halfWidth + (side < 0 ? P.kerbL : P.kerbR), wall = side < 0 ? P.wallL : P.wallR;
                    double w = surf == SURF_GRAVEL ? 24.0 : 8.0;
                    return std::make_pair(edge, std::max(edge + 0.5, std::min(edge + w, wall + 0.3)));
                };
                auto [eA, oA] = outer(A); auto [eB, oB] = outer(B);
                double sB = i + 1 < n ? B.s : t.length;
                MeshCPU& m = surf == SURF_GRASS ? grass : plain;
                uint32_t col = surf == SURF_GRAVEL ? gravelCol : (surf == SURF_DIRT ? dirtCol : 0xFFFFFFFF);
                uint32_t k0 = (uint32_t)m.v.size();
                for (int e = 0; e < 2; e++) {
                    const TrackPoint& P = e ? B : A; double ed = e ? eB : eA, od = e ? oB : oA, sv = e ? sB : A.s;
                    for (int k = 0; k <= K; k++) {
                        double tt = side * (ed + (od - ed) * k / K);
                        V3 q = t.At(P.s, tt);
                        GroundHit g = t.Query(q.x, q.z, i);
                        Vertex v; v.p = V3{q.x, g.h + 0.015 + 0.06 * k / K, q.z}; v.n = g.n; v.col = col; v.u = (float)tt; v.v = (float)sv;
                        m.v.push_back(v);
                    }
                }
                for (int k = 0; k < K; k++) {
                    uint32_t a = k0 + k, b = a + 1, d = k0 + K + 1 + k, e2 = d + 1;
                    m.i.insert(m.i.end(), {a, d, e2, a, e2, b});
                }
            }
        }
        verge_ = r.CreateMesh(grass);
        vergePlain_ = r.CreateMesh(plain);
    }
    // ---------------- concrete walls + debris fences ----------------
    if (!t.walls.empty()) {
        MeshCPU m, f;
        const uint32_t concrete = RGBA(0.60f, 0.60f, 0.58f), post = RGBA(0.30f, 0.31f, 0.33f), wire = RGBA(0.42f, 0.43f, 0.45f);
        const double th = 0.14; // half thickness
        int hint = -1;
        for (size_t k = 0; k < t.walls.size(); k++) {
            const Wall& w = t.walls[k];
            V3 a{w.x0, 0, w.z0}, b{w.x1, 0, w.z1};
            V3 d = Norm(b - a), nrm{d.z, 0, -d.x};
            GroundHit ga = t.Query(a.x, a.z, hint), gb = t.Query(b.x, b.z, ga.seg); hint = gb.seg;
            double ya = ga.h, yb = gb.h;
            // tiny overlap along the wall so consecutive pieces join without cracks
            V3 a0 = a - d * 0.02, b0 = b + d * 0.02;
            V3 A0 = a0 + nrm * th, A1 = a0 - nrm * th, B0 = b0 + nrm * th, B1 = b0 - nrm * th;
            auto P = [](V3 p, double y) { return V3{p.x, y, p.z}; };
            double ta = ya + w.h, tb = yb + w.h, ba = ya - 0.4, bb = yb - 0.4;
            AddQuad(m, P(A0, ba), P(A0, ta), P(B0, tb), P(B0, bb), concrete);
            AddQuad(m, P(B1, bb), P(B1, tb), P(A1, ta), P(A1, ba), concrete);
            AddQuad(m, P(A0, ta), P(A1, ta), P(B1, tb), P(B0, tb), concrete);
            if (k == 0 || std::fabs(t.walls[k - 1].x1 - w.x0) + std::fabs(t.walls[k - 1].z1 - w.z0) > 0.1) // exposed start cap
                AddQuad(m, P(A1, ba), P(A1, ta), P(A0, ta), P(A0, ba), concrete);
            if (k + 1 == t.walls.size() || std::fabs(t.walls[k + 1].x0 - w.x1) + std::fabs(t.walls[k + 1].z0 - w.z1) > 0.1)
                AddQuad(m, P(B0, bb), P(B0, tb), P(B1, tb), P(B1, bb), concrete);
            if (w.fence > 0) {
                AddBox(f, BoxXf(P(a, ta + w.fence * 0.5), std::atan2(d.x, d.z)), {0.04f, (float)w.fence * 0.5f, 0.04f}, post);
                for (int wi = 1; wi <= 6; wi++) { // wires of the debris fence (no alpha blending yet: thin strips)
                    double hh = w.fence * wi / 6.0;
                    AddQuad(f, P(a, ta + hh - 0.012), P(a, ta + hh + 0.012), P(b, tb + hh + 0.012), P(b, tb + hh - 0.012), wire, true);
                }
            }
        }
        walls_ = r.CreateMesh(m);
        fences_ = r.CreateMesh(f);
    }
    // ---------------- trackside objects ----------------
    {
        MeshCPU m;
        uint32_t white = RGBA(0.85f, 0.85f, 0.85f), black = RGBA(0.04f, 0.04f, 0.04f), grey = RGBA(0.35f, 0.36f, 0.38f);
        uint32_t tyre = RGBA(0.05f, 0.05f, 0.05f), blue = RGBA(0.1f, 0.25f, 0.65f), red = RGBA(0.7f, 0.08f, 0.06f);
        const bool walled = !t.walls.empty();
        auto groundAt = [&](V3 q) { GroundHit g = t.Query(q.x, q.z); return V3{q.x, g.h, q.z}; };
        // curvature for corner detection
        std::vector<double> curv(n);
        for (int i = 0; i < n; i++) curv[i] = Cross(t.pts[(i - 5 + n) % n].fwd, t.pts[(i + 5) % n].fwd).y / 20.0;
        for (int i = 0; i < n; i++) {
            const TrackPoint& p = t.pts[i];
            // marker posts every 100 m (just inside the wall if it is close)
            if ((int)(p.s / 100) != (int)(t.pts[(i + n - 1) % n].s / 100) && i > 0) {
                for (int sd = -1; sd <= 1; sd += 2) {
                    double wall = sd < 0 ? p.wallL : p.wallR, off = std::min(p.halfWidth + 5.0, wall - 0.4);
                    if (off < p.halfWidth + (sd < 0 ? p.kerbL : p.kerbR) + 0.4) continue;
                    V3 q = groundAt(t.At(p.s, sd * off));
                    AddBox(m, BoxXf(q + V3{0, 0.5, 0}), {0.06f, 0.5f, 0.06f}, white);
                    AddBox(m, BoxXf(q + V3{0, 0.85, 0}), {0.065f, 0.1f, 0.065f}, black);
                }
            }
            // corner entry: brake boards on the outside (skipped where the wall leaves no room)
            bool entry = std::fabs(curv[i]) > 0.010;
            bool before = true;
            for (int k = 1; k <= 60 && before; k++) before = std::fabs(curv[(i - k + n) % n]) < 0.006;
            if (entry && before) {
                int sd = curv[i] > 0 ? -1 : 1; // right turn -> boards on the left
                for (int b = 1; b <= 3; b++) {
                    double s = p.s - 50.0 * b;
                    const TrackPoint& bp = t.pts[((int)(s / (t.length / n)) % n + n) % n];
                    double wall = sd < 0 ? bp.wallL : bp.wallR;
                    if (wall < bp.halfWidth + 4.2) continue;
                    V3 fw; V3 q = groundAt(t.At(s, sd * (bp.halfWidth + 3.5))); t.At(s, 0, &fw);
                    double yaw = std::atan2(fw.x, fw.z);
                    AddBox(m, BoxXf(q + V3{0, 0.6, 0}, yaw), {0.05f, 0.6f, 0.05f}, grey);
                    AddBox(m, BoxXf(q + V3{0, 1.45, 0}, yaw), {0.5f, 0.35f, 0.03f}, white);
                    for (int bar = 0; bar < b; bar++)
                        AddBox(m, BoxXf(q + V3{0, 1.45, 0} + Quat::AxisAngle({0, 1, 0}, yaw).Rot({-0.3 + 0.3 * bar, 0, -0.035}), yaw), {0.07f, 0.28f, 0.01f}, black);
                }
            }
            // tyre walls on the outside of corners, 14 m out (test circuit only: real tracks have their walls)
            if (!walled && std::fabs(curv[i]) > 0.008 && i % 2 == 0) {
                int sd = curv[i] > 0 ? -1 : 1;
                V3 q = t.At(p.s, sd * (p.halfWidth + 14.0)); V3 fw; t.At(p.s, 0, &fw);
                double yaw = std::atan2(fw.x, fw.z);
                AddBox(m, BoxXf(q + V3{0, 0.45, 0}, yaw), {0.45f, 0.45f, 1.05f}, i % 8 < 4 ? tyre : (i % 16 < 8 ? blue : red));
            }
        }
        // start gantry
        {
            V3 fw; V3 a = t.At(0.5, 0, &fw); double yaw = std::atan2(fw.x, fw.z);
            double hw = t.pts[0].halfWidth + 1.5;
            Quat q = Quat::AxisAngle({0, 1, 0}, yaw);
            for (int sd = -1; sd <= 1; sd += 2) AddBox(m, BoxXf(a + q.Rot({sd * hw, 3.5, 0}), yaw), {0.25f, 3.5f, 0.25f}, grey);
            AddBox(m, BoxXf(a + q.Rot({0, 7.2, 0}), yaw), {(float)hw + 0.3f, 0.6f, 0.3f}, RGBA(0.12f, 0.12f, 0.14f));
            AddBox(m, BoxXf(a + q.Rot({0, 7.2, -0.32}), yaw), {(float)hw - 1.0f, 0.4f, 0.02f}, RGBA(0.9f, 0.9f, 0.9f));
        }
        if (t.hasPits) {
            // pit building along the far side of the pit lane (footprint line from trackgen), grandstand opposite
            V3 A = groundAt(t.pitA), B = groundAt(t.pitB), d = B - A; d.y = 0;
            double L = Len(d), yaw = std::atan2(d.x, d.z);
            V3 mid = (A + B) * 0.5; double base = std::min(A.y, B.y) - 1.0;
            Quat q = Quat::AxisAngle({0, 1, 0}, yaw);
            V3 side = q.Rot({1, 0, 0});
            GroundHit gm = t.Query(mid.x, mid.z);
            double away = gm.t > 0 ? 1.0 : -1.0; // building extends away from the track
            // garages (two storeys) with a roof overhang, plus a control tower block
            V3 cb{mid.x, base, mid.z}; cb = cb + side * (away * 7.0);
            AddBox(m, BoxXf(cb + V3{0, 5.0 + (mid.y - base), 0}, yaw), {7.0f, 5.0f + (float)(mid.y - base) * 0.5f, (float)L * 0.5f}, RGBA(0.80f, 0.80f, 0.82f));
            AddBox(m, BoxXf(cb + V3{0, 10.3 + (mid.y - base), 0} - side * (away * 1.0), yaw), {8.2f, 0.3f, (float)L * 0.5f + 1}, RGBA(0.2f, 0.2f, 0.22f));
            for (int g = 0; g < 40; g++) { // garage doors facing the pit lane
                double z = -L * 0.5 + (g + 0.5) * L / 40;
                AddBox(m, BoxXf(cb - side * (away * 7.02) + q.Rot({0, 2.2 + (mid.y - base), z}), yaw), {0.02f, 1.6f, (float)L / 40 * 0.38f}, RGBA(0.15f, 0.17f, 0.2f));
            }
            AddBox(m, BoxXf(cb + V3{0, 14 + (mid.y - base), 0} + q.Rot({0, 0, L * 0.25}), yaw), {6.0f, 4.0f, 12.0f}, RGBA(0.9f, 0.9f, 0.92f));
            // grandstand on the other side of the straight, behind its wall
            const TrackPoint& sp = t.pts[gm.seg >= 0 ? gm.seg : 0];
            double gw = (away > 0 ? sp.wallL : sp.wallR); if (gw > 40) gw = sp.halfWidth + 8;
            V3 fw; t.At(sp.s, 0, &fw); double gyaw = std::atan2(fw.x, fw.z); Quat gq = Quat::AxisAngle({0, 1, 0}, gyaw);
            for (int k = 0; k < 8; k++) {
                V3 gp = groundAt(t.At(sp.s, -away * (gw + 4 + k * 2.0)));
                AddBox(m, BoxXf(gp + V3{0, 0.8 + k * 1.0, 0}, gyaw), {1.0f, 0.8f + k * 0.5f, 70.0f}, k % 2 ? RGBA(0.25f, 0.3f, 0.5f) : RGBA(0.6f, 0.6f, 0.62f));
            }
            V3 gr = groundAt(t.At(sp.s, -away * (gw + 12)));
            AddBox(m, BoxXf(gr + V3{0, 10.5, 0}, gyaw), {9.5f, 0.25f, 72.0f}, RGBA(0.9f, 0.9f, 0.9f));
            (void)gq;
        } else {
            // pit building (left of the main straight) + grandstand (right): test circuit
            V3 fw; V3 a = t.At(t.length - 120, 0, &fw); double yaw = std::atan2(fw.x, fw.z);
            Quat q = Quat::AxisAngle({0, 1, 0}, yaw);
            double hw = t.pts[0].halfWidth;
            AddBox(m, BoxXf(a + q.Rot({-(hw + 26), 5, 60}), yaw), {9.0f, 5.0f, 110.0f}, RGBA(0.78f, 0.78f, 0.80f));
            AddBox(m, BoxXf(a + q.Rot({-(hw + 26), 10.3, 60}), yaw), {10.0f, 0.3f, 111.0f}, RGBA(0.2f, 0.2f, 0.22f));
            AddBox(m, BoxXf(a + q.Rot({-(hw + 14), 0.5, 60}), yaw), {0.3f, 0.5f, 110.0f}, white); // pit wall
            AddBox(m, BoxXf(a + q.Rot({-(hw + 8.5), 0.6, 60}), yaw), {0.25f, 0.6f, 120.0f}, RGBA(0.75f, 0.75f, 0.75f)); // pit wall
            for (int k = 0; k < 8; k++)
                AddBox(m, BoxXf(a + q.Rot({hw + 18 + k * 2.0, 0.8 + k * 1.0, 70}), yaw), {1.0f, 0.8f + k * 0.0f, 80.0f}, k % 2 ? RGBA(0.25f, 0.3f, 0.5f) : RGBA(0.6f, 0.6f, 0.62f));
            AddBox(m, BoxXf(a + q.Rot({hw + 26, 10.5, 70}), yaw), {9.5f, 0.25f, 82.0f}, RGBA(0.9f, 0.9f, 0.9f));
        }
        objects_ = r.CreateMesh(m);
    }
    // ---------------- trees ----------------
    {
        MeshCPU m; uint32_t seed = 12345;
        int placed = 0;
        const int want = terrain ? 5000 : 2600;
        double ext = terrain ? 0.5 * std::min(t.hfNx, t.hfNz) * t.hfCell : 1100;
        for (int tries = 0; tries < 60000 && placed < want; tries++) {
            double ang = Rand01(seed) * 2 * kPi, rad = 40 + Rand01(seed) * ext;
            V3 p{c.x + std::cos(ang) * rad * 1.3, 0, c.z + std::sin(ang) * rad};
            GroundHit g = t.Query(p.x, p.z);
            if (g.seg >= 0) {
                const TrackPoint& tp = t.pts[g.seg];
                double wall = g.t > 0 ? tp.wallR : tp.wallL, at = std::fabs(g.t);
                if (at < tp.halfWidth + 28 && !(wall < 40 && at > wall + 5)) continue; // clear of the road; behind a wall is fine
            }
            if (t.hasPits) { // keep the paddock clear
                V3 a = t.pitA, d = t.pitB - t.pitA; double L2 = d.x * d.x + d.z * d.z;
                double u = Clamp(((p.x - a.x) * d.x + (p.z - a.z) * d.z) / L2, -0.2, 1.2);
                if (Len(V3{p.x - a.x - d.x * u, 0, p.z - a.z - d.z * u}) < 70) continue;
            }
            p.y = terrain ? t.TerrainH(p.x, p.z) - 0.3 : t.groundY;
            double h = 9 + Rand01(seed) * 12, rr = h * (0.22 + Rand01(seed) * 0.08);
            float tint = 0.75f + 0.5f * (float)Rand01(seed);
            AddTube(m, p, p + V3{0, h * 0.3, 0}, 0.25, 5, RGBA(0.25f, 0.18f, 0.12f));
            AddCone(m, p + V3{0, h * 0.18, 0}, rr, h * 0.85, 7, RGBA(0.06f * tint, 0.16f * tint, 0.07f * tint));
            placed++;
        }
        trees_ = r.CreateMesh(m);
    }

    // ---------------- cockpit (car space, relative to CoG) ----------------
    {
        V3 E{cp.eyeX, cp.eyeY, cp.eyeZ};
        MeshCPU m;
        uint32_t carbon = RGBA(0.035f, 0.035f, 0.04f), cage = RGBA(0.22f, 0.22f, 0.24f), dashc = RGBA(0.05f, 0.05f, 0.055f);
        double roofY = 0.82, cowlY = 0.33, cowlZ = 0.80, headerZ = 0.08;
        // dash
        AddBox(m, BoxXf({0, 0.22, 0.55}), {0.76f, 0.11f, 0.28f}, dashc);
        AddBox(m, BoxXf({E.x, 0.35, 0.40}), {0.17f, 0.05f, 0.08f}, carbon);            // binnacle hood
        // roof + header
        AddQuad(m, {-0.72, roofY, -1.0}, {0.72, roofY, -1.0}, {0.72, roofY, headerZ}, {-0.72, roofY, headerZ}, carbon, true);
        AddBox(m, BoxXf({0, roofY - 0.04, headerZ + 0.03}), {0.74f, 0.05f, 0.06f}, carbon);
        // A-pillars
        for (int sd = -1; sd <= 1; sd += 2) {
            AddTube(m, {sd * 0.76, cowlY, cowlZ}, {sd * 0.68, roofY - 0.02, headerZ}, 0.055, 8, carbon);
            AddTube(m, {sd * 0.70, cowlY + 0.02, cowlZ - 0.08}, {sd * 0.62, roofY - 0.06, headerZ - 0.05}, 0.024, 8, cage); // cage A-bar
            // door top + inner door
            AddTube(m, {sd * 0.80, 0.36, -0.9}, {sd * 0.80, 0.36, cowlZ}, 0.035, 6, carbon);
            AddQuad(m, {sd * 0.80, -0.2, -0.9}, {sd * 0.80, -0.2, cowlZ}, {sd * 0.80, 0.34, cowlZ}, {sd * 0.80, 0.34, -0.9}, dashc, true);
            // door X-bars
            AddTube(m, {sd * 0.70, 0.0, -0.7}, {sd * 0.70, 0.34, 0.5}, 0.022, 8, cage);
            AddTube(m, {sd * 0.70, 0.34, -0.7}, {sd * 0.70, 0.0, 0.5}, 0.022, 8, cage);
            // B-pillar hoop sides
            AddTube(m, {sd * 0.66, -0.2, -0.75}, {sd * 0.62, roofY - 0.06, -0.70}, 0.026, 8, cage);
        }
        AddTube(m, {-0.62, roofY - 0.06, headerZ - 0.05}, {0.62, roofY - 0.06, headerZ - 0.05}, 0.024, 8, cage); // windscreen bar
        AddTube(m, {-0.62, roofY - 0.06, -0.70}, {0.62, roofY - 0.06, -0.70}, 0.026, 8, cage);                   // main hoop top
        AddTube(m, {-0.62, roofY - 0.06, -0.70}, {0.62, roofY - 0.06, headerZ - 0.05}, 0.022, 8, cage);         // roof diagonal
        AddTube(m, {-0.72, 0.18, 0.66}, {0.72, 0.18, 0.66}, 0.022, 8, cage);                                     // dash bar
        // rear-view mirror
        AddBox(m, BoxXf({0.0, roofY - 0.12, headerZ + 0.02}), {0.11f, 0.03f, 0.01f}, carbon);
        // wiper
        AddTube(m, {-0.5, cowlY + 0.03, cowlZ + 0.05}, {0.35, cowlY + 0.05, cowlZ - 0.02}, 0.008, 4, carbon);
        cockpit_ = r.CreateMesh(m);
    }
    {   // painted body visible from the cockpit: bonnet, wings, mirror housings
        MeshCPU m;
        uint32_t w = 0xFFFFFFFF;
        const int NX = 12, NZ = 16;
        double z0 = 0.80, z1 = 2.40;
        for (int iz = 0; iz <= NZ; iz++) for (int ix = 0; ix <= NX; ix++) {
            double fx = -1 + 2.0 * ix / NX, fz = (double)iz / NZ;
            double x = fx * 0.92, z = z0 + (z1 - z0) * fz;
            double y = 0.31 - 0.20 * fz * fz + 0.05 * (1 - fx * fx);
            // front wheel arch bulges
            double ax = std::fabs(x) - 0.78, az = z - cp.FrontAxleZ();
            y += 0.06 * std::exp(-(ax * ax) / 0.01 - (az * az) / 0.12) * (std::fabs(x) > 0.6);
            Vertex v; v.p = V3{x, y, z}; v.n = {0, 1, 0}; v.col = w; m.v.push_back(v);
        }
        for (int iz = 0; iz < NZ; iz++) for (int ix = 0; ix < NX; ix++) {
            uint32_t a = iz * (NX + 1) + ix, b = a + 1, d = a + NX + 1, e = d + 1;
            m.i.insert(m.i.end(), {a, d, e, a, e, b});
        }
        // recompute normals
        for (auto& v : m.v) v.n = {0, 0, 0};
        for (size_t k = 0; k < m.i.size(); k += 3) {
            Vertex &A = m.v[m.i[k]], &B = m.v[m.i[k + 1]], &C = m.v[m.i[k + 2]];
            V3 pa{A.p.x, A.p.y, A.p.z}, pb{B.p.x, B.p.y, B.p.z}, pc{C.p.x, C.p.y, C.p.z};
            V3 nn = Cross(pb - pa, pc - pa); if (nn.y < 0) nn = -nn;
            for (Vertex* q : {&A, &B, &C}) { q->n.x += (float)nn.x; q->n.y += (float)nn.y; q->n.z += (float)nn.z; }
        }
        for (auto& v : m.v) { V3 nn = Norm(V3{v.n.x, v.n.y, v.n.z}); v.n = nn; }
        for (int sd = -1; sd <= 1; sd += 2) {
            AddBox(m, BoxXf({sd * 1.00, 0.44, 0.66}), {0.11f, 0.06f, 0.05f}, w);
            AddTube(m, {sd * 0.84, 0.42, 0.66}, {sd * 0.93, 0.44, 0.66}, 0.015, 5, w);
        }
        paint_ = r.CreateMesh(m);
    }
    {   // steering wheel (local: XY = rim plane, +Z toward the dash)
        MeshCPU m;
        uint32_t suede = RGBA(0.06f, 0.06f, 0.065f), cf = RGBA(0.03f, 0.03f, 0.035f);
        AddTorus(m, M4::Scale(1.0f, 0.86f, 1.0f), 0.145, 0.017, 40, 10, suede);
        AddBox(m, M4::Translate(0, 0, 0.02f), {0.13f, 0.07f, 0.012f}, cf);
        AddBox(m, M4::Translate(0, -0.085f, 0.02f), {0.03f, 0.04f, 0.010f}, cf);
        for (int sd = -1; sd <= 1; sd += 2) {
            AddBox(m, M4::Translate(sd * 0.125f, 0, 0.015f), {0.03f, 0.05f, 0.014f}, cf);
            AddBox(m, M4::Translate(sd * 0.085f, 0.06f, 0.05f), {0.035f, 0.055f, 0.004f}, RGBA(0.5f, 0.5f, 0.52f)); // paddles
            for (int k = 0; k < 3; k++)
                AddBox(m, M4::Translate(sd * (0.06f + 0.022f * k), -0.035f, 0.005f), {0.008f, 0.008f, 0.006f},
                       k == 0 ? RGBA(0.8f, 0.1f, 0.1f) : (k == 1 ? RGBA(0.1f, 0.4f, 0.9f) : RGBA(0.9f, 0.7f, 0.1f)));
        }
        AddTube(m, {0, 0, 0.03}, {0, 0, 0.30}, 0.03, 8, cf); // column
        wheel_ = r.CreateMesh(m);
        MeshCPU d;
        AddQuad(d, {-0.045, -0.025, 0.006}, {-0.045, 0.025, 0.006}, {0.045, 0.025, 0.006}, {0.045, -0.025, 0.006}, 0xFFFFFFFF, true);
        wheelDisplay_ = r.CreateMesh(d);
        MeshCPU dd; // dash display
        AddQuad(dd, {-0.09, -0.035, 0}, {-0.09, 0.035, 0}, {0.09, 0.035, 0}, {0.09, -0.035, 0}, 0xFFFFFFFF, true);
        dash_ = r.CreateMesh(dd);
        V3 E{cp.eyeX, cp.eyeY, cp.eyeZ};
        V3 hub{E.x, E.y - 0.34, E.z + 0.47};
        wheelLocal_ = M4::FromRT(Quat::AxisAngle({1, 0, 0}, 20 * kDeg), hub);
    }
}

void Scene::Draw(Renderer& r, const RenderState& s, const CarParams& cp, const SimStatus& st) {
    Material road; road.id = MAT_ASPHALT;
    r.Draw(road_, M4::Identity(), road);
    Material kerb; kerb.id = MAT_KERB;
    r.Draw(kerbs_, M4::Identity(), kerb);
    Material grass; grass.id = MAT_GRASS;
    r.Draw(ground_, M4::Identity(), grass);
    if (verge_ >= 0) r.Draw(verge_, M4::Identity(), grass);
    Material plain; plain.rough = 0.7f;
    r.Draw(objects_, M4::Identity(), plain);
    Material rough; rough.rough = 0.92f;
    if (vergePlain_ >= 0) r.Draw(vergePlain_, M4::Identity(), rough);
    if (walls_ >= 0) r.Draw(walls_, M4::Identity(), rough);
    Material metal; metal.rough = 0.5f; metal.metal = 0.6f;
    if (fences_ >= 0) r.Draw(fences_, M4::Identity(), metal);
    Material tree; tree.rough = 0.9f;
    r.Draw(trees_, M4::Identity(), tree);

    M4 car = M4::FromRT(s.rot, s.pos);
    Material cab; cab.rough = 0.55f;
    r.Draw(cockpit_, car, cab, true);
    Material paint; paint.id = MAT_PAINT; paint.r = 0.02f; paint.g = 0.07f; paint.b = 0.26f; paint.rough = 0.28f; paint.metal = 0.4f;
    r.Draw(paint_, car, paint);
    M4 wheel = M4::FromRT(Quat::AxisAngle({0, 0, 1}, -s.steerWheelDeg * kDeg), {0, 0, 0}) * wheelLocal_ * car;
    Material sw; sw.rough = 0.7f;
    r.Draw(wheel_, wheel, sw, true);
    // displays: colour encodes state (green = normal, amber = shift light / TC, red = limiter)
    Material disp; disp.id = MAT_EMISSIVE; disp.emissive = 1.2f;
    double rpmFrac = st.tel.rpm / cp.limiterRpm;
    if (rpmFrac > 0.97) { disp.r = 1.0f; disp.g = 0.1f; disp.b = 0.1f; }
    else if (rpmFrac > 0.92) { disp.r = 1.0f; disp.g = 0.6f; disp.b = 0.05f; }
    else { disp.r = 0.1f; disp.g = 0.35f; disp.b = 0.6f; }
    r.Draw(wheelDisplay_, wheel, disp, true);
    V3 E{cp.eyeX, cp.eyeY, cp.eyeZ};
    M4 dashM = M4::FromRT(Quat::AxisAngle({1, 0, 0}, -15 * kDeg), {E.x, 0.33, 0.33}) * car;
    Material dm = disp; dm.emissive = 0.6f;
    r.Draw(dash_, dashM, dm, true);
}
