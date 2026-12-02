#include "scene.h"
#include "texture.h"
#include <cmath>
#include <unordered_map>
#include "../physics/car.h"
#include "../sim/autopilot.h"

static M4 BoxXf(V3 c, double yaw = 0) { return M4::FromRT(Quat::AxisAngle({0, 1, 0}, yaw), c); }
static uint32_t PackCol(double r, double g, double b, double a) {
    auto c = [](double x) { return (uint32_t)(Clamp(x, 0.0, 1.0) * 255.0 + 0.5); };
    return c(r) | (c(g) << 8) | (c(b) << 16) | (c(a) << 24);
}
static Vertex MkV(V3 p, V3 n, double u, double v, uint32_t col = 0xFFFFFFFF, double aux = 0) {
    Vertex x; x.p = p; x.n = n; x.u = (float)u; x.v = (float)v; x.aux = (float)aux; x.col = col; return x;
}

// Normal of the road surface at (s, t): slope along + banking across (matters on Bathurst's 16% grades).
static V3 RoadN(const Track& t, double s, double tt) {
    V3 f = t.At(s + 1, tt) - t.At(s - 1, tt), rr = t.At(s, tt + 0.5) - t.At(s, tt - 0.5);
    V3 nn = Norm(Cross(f, rr));
    return nn.y < 0 ? -nn : nn;
}

void Scene::Build(Renderer& r, const Track& t, const CarParams& cp) {
    terrain_ = !t.hf.empty();
    vegetation_.Build(r, t);       // first: the terrain bake uses the tree positions (shade under canopies)
    BuildRoad(r, t, cp);
    BuildTerrain(r, t);
    BuildWalls(r, t);
    trackside_.Build(r, t);
    particles_.Init(&t);
    if (!useModel_ || !model_.Build(r, cp)) cockpit_.Build(r, cp);
}

// ---------------- road + kerbs: lateral subdivisions carry the baked racing-line rubber and edge AO ----------------
void Scene::BuildRoad(Renderer& r, const Track& t, const CarParams& cp) {
    const int n = (int)t.pts.size();
    // the track's racing line (same line the AI drives and the surface map rubbers in)
    std::vector<double> line(n, 0.0);
    {
        if ((int)t.line.size() == n) line = t.line;
        // smooth a little: rubber is laid by many cars on slightly different lines
        std::vector<double> sm(n);
        for (int i = 0; i < n; i++) { double a = 0; for (int k = -6; k <= 6; k++) a += line[(i + k + n) % n]; sm[i] = a / 13; }
        line = sm;
    }
    {
        MeshCPU m;
        const int NS = 10;
        for (int i = 0; i <= n; i++) {
            const TrackPoint& p = t.pts[i % n];
            double s = i < n ? p.s : t.length;
            double lo = line[i % n];
            for (int k = 0; k <= NS; k++) {
                double tt = -p.halfWidth + 2 * p.halfWidth * k / NS;
                double d = tt - lo;
                double rub = std::exp(-(d * d) / (1.3 * 1.3)) + 0.25 * std::exp(-(d * d) / (3.2 * 3.2));
                double edgeDist = p.halfWidth - std::fabs(tt);
                double dust = Clamp((std::fabs(d) - 2.5) / 4.0, 0.0, 1.0) * Clamp(1.2 - edgeDist / 3.0, 0.0, 1.0);
                double wall = tt < 0 ? p.wallL : p.wallR;
                double ao = 1.0 - 0.35 * Clamp(1.0 - (wall - std::fabs(tt)) / 2.0, 0.0, 1.0);
                m.v.push_back(MkV(t.At(p.s, tt), RoadN(t, p.s, tt), tt, s, PackCol(Clamp(rub, 0.0, 1.0), dust, 0, ao), p.halfWidth));
            }
        }
        for (int i = 0; i < n; i++) for (int k = 0; k < NS; k++) {
            uint32_t a = i * (NS + 1) + k, b = a + 1, c = a + NS + 1, d = c + 1;
            m.i.insert(m.i.end(), {a, c, d, a, d, b});
        }
        road_ = r.CreateMesh(m, 120);
    }
    // road aggregate grain (procedural stones, tileable, full mips): t40
    aggTex_ = r.AddTexture(MakeAggregateTexture(r.Device(), r.Ctx(), 1024));
    if (aggTex_ >= 0) r.SetUserTexture(3, aggTex_);
    // road surface map -> textures (the exact bytes the tyres and audio sample): t38 cells, t39 per-row age
    if (!t.surf.Empty()) {
        surfTex_ = r.CreateTexture(SurfaceMap::kCols, t.surf.Rows(), t.surf.Cells().data(), false, true);
        surfRowTex_ = r.CreateTexture(1, t.surf.Rows(), t.surf.RowData().data(), false, true);
        if (surfTex_ >= 0 && surfRowTex_ >= 0) { r.SetUserTexture(1, surfTex_); r.SetUserTexture(2, surfRowTex_); surfRows_ = t.surf.Rows(); }
        else surfTex_ = -1;
    }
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
                        V3 q = t.At(P.s, tt); q.y += prof[j][1];
                        double rub = j == 0 ? 0.5 : 0.15;
                        return MkV(q, RoadN(t, P.s, tt), tt, sv, PackCol(rub, 0, 0, 1), P.halfWidth);
                    };
                    m.Quad(vtx(A, kA, A.s, k), vtx(A, kA, A.s, k + 1), vtx(B, kB, sB, k + 1), vtx(B, kB, sB, k));
                }
                V3 o1 = t.At(A.s, side * (A.halfWidth + kA)), o2 = t.At(B.s, side * (B.halfWidth + kB));
                V3 nn = Norm(V3{A.right.x * side, 0.2, A.right.z * side});
                m.Quad(MkV(o1 + V3{0, 0.025, 0}, nn, 0, A.s, PackCol(0, 0, 0, 0.9)), MkV(o2 + V3{0, 0.025, 0}, nn, 0, sB, PackCol(0, 0, 0, 0.9)),
                       MkV(o2 + V3{0, -0.05, 0}, nn, 0.08, sB, PackCol(0, 0, 0, 0.6)), MkV(o1 + V3{0, -0.05, 0}, nn, 0.08, A.s, PackCol(0, 0, 0, 0.6)));
            }
        }
        kerbs_ = r.CreateMesh(m, 120);
    }
}

// ---------------- terrain (DEM heightfield with baked horizon AO) + verges ----------------
void Scene::BuildTerrain(Renderer& r, const Track& t) {
    const int n = (int)t.pts.size();
    V3 c{};
    for (auto& p : t.pts) c += p.p;
    c = c / (double)n;
    {
        MeshCPU m;
        const double R = terrain_ ? 9000 : 2600, gy = t.groundY - (terrain_ ? 25.0 : 0.03);
        const int N = 64;
        if (!terrain_) {
            for (int z = 0; z <= N; z++) for (int x = 0; x <= N; x++) {
                V3 p{c.x - R + 2 * R * x / N, gy, c.z - R + 2 * R * z / N};
                m.v.push_back(MkV(p, {0, 1, 0}, 0, 0, PackCol(1, 0, 0, 1)));
            }
            for (int z = 0; z < N; z++) for (int x = 0; x < N; x++) {
                uint32_t a = z * (N + 1) + x, b = a + 1, d = a + N + 1, e = d + 1;
                m.i.insert(m.i.end(), {a, d, e, a, e, b});
            }
        } else {
            const int nx = t.hfNx, nz = t.hfNz;
            // horizon-based ambient occlusion from the heightfield (8 directions, up to ~250 m)
            auto H = [&](int i, int j) { i = std::clamp(i, 0, nx - 1); j = std::clamp(j, 0, nz - 1); return (double)t.hf[(size_t)j * nx + i]; };
            const int steps[] = {1, 2, 4, 7, 12, 20};
            // trees binned on a coarse grid: sky occlusion under / around canopies (soft dark pools under the gums)
            const double tc = 25.0;
            std::unordered_map<int64_t, std::vector<int>> tgrid;
            const auto& trees = vegetation_.Trees();
            auto tkey = [&](double x, double z) { return ((int64_t)std::floor(x / tc) << 32) ^ (int64_t)(uint32_t)(int32_t)std::floor(z / tc); };
            for (int k = 0; k < (int)trees.size(); k++) tgrid[tkey(trees[k].pos.x, trees[k].pos.z)].push_back(k);
            auto treeShade = [&](double x, double z) {
                double occ = 1.0;
                for (int dz = -1; dz <= 1; dz++) for (int dx = -1; dx <= 1; dx++) {
                    auto it = tgrid.find(tkey(x + dx * tc, z + dz * tc));
                    if (it == tgrid.end()) continue;
                    for (int k : it->second) {
                        const Instance& I = trees[k];
                        double R = Vegetation::CanopyRadius() * I.scale * 1.4;
                        double d = std::hypot(x - I.pos.x, z - I.pos.z);
                        if (d < R) occ *= 1.0 - 0.3 * Smoothstep(R, R * 0.3, d);
                    }
                }
                return std::max(occ, 0.45);
            };
            for (int j = 0; j < nz; j++) for (int i = 0; i < nx; i++) {
                double x = t.hfX0 + i * t.hfCell, z = t.hfZ0 + j * t.hfCell, h0 = H(i, j);
                double occ = 0;
                for (int d = 0; d < 8; d++) {
                    double an = d * kPi / 4, dx = std::cos(an), dz = std::sin(an), mx = 0;
                    for (int st : steps) {
                        double hh = H(i + (int)std::lround(dx * st), j + (int)std::lround(dz * st)) - h0;
                        mx = std::max(mx, hh / (st * t.hfCell));
                    }
                    occ += std::sin(std::atan(mx));
                }
                double ao = Clamp(1.0 - occ / 8 * 1.1, 0.35, 1.0) * treeShade(x, z);
                m.v.push_back(MkV(V3{x, h0, z}, t.TerrainN(x, z), 0, 0, PackCol(1, 0, 0, ao)));
            }
            for (int j = 0; j + 1 < nz; j++) for (int i = 0; i + 1 < nx; i++) {
                uint32_t a = j * nx + i, b = a + 1, d = a + nx, e = d + 1;
                m.i.insert(m.i.end(), {a, d, e, a, e, b});
            }
            std::vector<V3> edge;
            for (int i = 0; i < nx - 1; i++) edge.push_back({t.hfX0 + i * t.hfCell, 0, t.hfZ0});
            for (int j = 0; j < nz - 1; j++) edge.push_back({t.hfX0 + (nx - 1) * t.hfCell, 0, t.hfZ0 + j * t.hfCell});
            for (int i = nx - 1; i > 0; i--) edge.push_back({t.hfX0 + i * t.hfCell, 0, t.hfZ0 + (nz - 1) * t.hfCell});
            for (int j = nz - 1; j > 0; j--) edge.push_back({t.hfX0, 0, t.hfZ0 + j * t.hfCell});
            uint32_t base = (uint32_t)m.v.size();
            for (auto& e : edge) {
                V3 out = Norm(V3{e.x - c.x, 0, e.z - c.z});
                m.v.push_back(MkV(V3{e.x, t.TerrainH(e.x, e.z), e.z}, t.TerrainN(e.x, e.z), 0, 0, PackCol(1, 0, 0, 1)));
                m.v.push_back(MkV(V3{e.x + out.x * 1500, gy, e.z + out.z * 1500}, {0, 1, 0}, 0, 0, PackCol(1, 0, 0.5, 1)));
            }
            uint32_t ne = (uint32_t)edge.size();
            for (uint32_t k = 0; k < ne; k++) {
                uint32_t a = base + k * 2, b = a + 1, c2 = base + ((k + 1) % ne) * 2, d = c2 + 1;
                m.i.insert(m.i.end(), {a, c2, d, a, d, b});
            }
            uint32_t rb = (uint32_t)m.v.size();
            for (uint32_t k = 0; k < ne; k++) {
                V3 e = edge[k]; V3 out = Norm(V3{e.x - c.x, 0, e.z - c.z});
                m.v.push_back(MkV(V3{c.x + out.x * R * 0.92, gy, c.z + out.z * R * 0.92}, {0, 1, 0}, 0, 0, PackCol(1, 0, 1, 1)));
            }
            for (uint32_t k = 0; k < ne; k++) {
                uint32_t a = base + k * 2 + 1, c2 = base + ((k + 1) % ne) * 2 + 1, o0 = rb + k, o1 = rb + (k + 1) % ne;
                m.i.insert(m.i.end(), {a, o0, o1, a, o1, c2});
            }
        }
        // distant hills ring
        uint32_t base = (uint32_t)m.v.size();
        const int S = 256;
        for (int i = 0; i <= S; i++) {
            double an = 2 * kPi * i / S;
            double h = 60 + 140 * RoadNoise(std::cos(an) * 6, std::sin(an) * 6, 1.0) + 90 * RoadNoise(an * 9, 3.3, 1.0);
            h = std::max(25.0, h + 80) * (terrain_ ? 2.0 : 1.0);
            for (int k = 0; k < 3; k++) {
                double rr = R * (k == 0 ? 0.92 : (k == 1 ? 1.05 : 1.25));
                double yy = k == 0 ? gy : gy + (k == 1 ? h * 0.75 : h);
                m.v.push_back(MkV(V3{c.x + std::cos(an) * rr, yy, c.z + std::sin(an) * rr}, Norm(V3{-std::cos(an) * 0.5, 1, -std::sin(an) * 0.5}), 0, 0, PackCol(1, 0, 1, 1)));
            }
        }
        for (int i = 0; i < S; i++) for (int k = 0; k < 2; k++) {
            uint32_t a = base + i * 3 + k, b = a + 1, d = a + 3, e = d + 1;
            m.i.insert(m.i.end(), {a, d, e, a, e, b});
        }
        ground_ = r.CreateMesh(m, 250);
    }
    // verges: strips from the kerb edge out to the wall / terrain, following Query() so the visible ground matches
    // what the wheels feel
    if (terrain_) {
        MeshCPU grass, dirt, gravel;
        const int K = 5;
        for (int side = -1; side <= 1; side += 2) {
            for (int i = 0; i < n; i++) {
                const TrackPoint& A = t.pts[i]; const TrackPoint& B = t.pts[(i + 1) % n];
                int surf = side < 0 ? A.surfL : A.surfR;
                auto outer = [&](const TrackPoint& P) {
                    double edge = P.halfWidth + (side < 0 ? P.kerbL : P.kerbR), wall = side < 0 ? P.wallL : P.wallR;
                    double w = surf == SURF_GRAVEL ? 24.0 : 8.0;
                    return std::make_pair(edge, std::max(edge + 0.5, std::min(edge + w, wall + 0.3)));
                };
                auto [eA, oA] = outer(A); auto [eB, oB] = outer(B);
                double sB = i + 1 < n ? B.s : t.length;
                MeshCPU& m = surf == SURF_GRASS ? grass : (surf == SURF_GRAVEL ? gravel : dirt);
                uint32_t k0 = (uint32_t)m.v.size();
                for (int e = 0; e < 2; e++) {
                    const TrackPoint& P = e ? B : A; double ed = e ? eB : eA, od = e ? oB : oA, sv = e ? sB : A.s;
                    double wall = side < 0 ? P.wallL : P.wallR;
                    for (int k = 0; k <= K; k++) {
                        double tt = side * (ed + (od - ed) * k / K);
                        V3 q = t.At(P.s, tt);
                        GroundHit g = t.Query(q.x, q.z, i);
                        double nearWall = Clamp(1.0 - (wall - std::fabs(tt)) / 1.2, 0.0, 1.0);
                        double ao = 1.0 - 0.45 * nearWall;
                        double wearEdge = k == 0 ? 0.35 : 0.0;
                        // aux = the road-side edge (m from the centreline): the shader puts tyre ruts, stones and the edge wear
                        m.v.push_back(MkV(V3{q.x, g.h + 0.015 + 0.06 * k / K, q.z}, g.n, tt, sv, PackCol(1, wearEdge, 0, ao), ed));
                    }
                }
                for (int k = 0; k < K; k++) {
                    uint32_t a = k0 + k, b = a + 1, d = k0 + K + 1 + k, e2 = d + 1;
                    m.i.insert(m.i.end(), {a, d, e2, a, e2, b});
                }
            }
        }
        verge_ = r.CreateMesh(grass, 120);
        vergeDirt_ = r.CreateMesh(dirt, 120);
        vergeGravel_ = r.CreateMesh(gravel, 120);
    }
}

// ---------------- concrete walls (u along, v up) + chain-link debris fences ----------------
void Scene::BuildWalls(Renderer& r, const Track& t) {
    if (t.walls.empty()) return;
    MeshCPU m, f, posts;
    const uint32_t postCol = PackCol(0.55, 0.56, 0.58, 1);
    const double th = 0.14;
    int hint = -1;
    double acc = 0;
    for (size_t k = 0; k < t.walls.size(); k++) {
        const Wall& w = t.walls[k];
        bool joinedPrev = k > 0 && std::fabs(t.walls[k - 1].x1 - w.x0) + std::fabs(t.walls[k - 1].z1 - w.z0) <= 0.1;
        bool joinedNext = k + 1 < t.walls.size() && std::fabs(t.walls[k + 1].x0 - w.x1) + std::fabs(t.walls[k + 1].z0 - w.z1) <= 0.1;
        if (!joinedPrev) acc = 0;
        V3 a{w.x0, 0, w.z0}, b{w.x1, 0, w.z1};
        double L = Len(b - a);
        V3 d = Norm(b - a), nrm{d.z, 0, -d.x};
        GroundHit ga = t.Query(a.x, a.z, hint), gb = t.Query(b.x, b.z, ga.seg); hint = gb.seg;
        double ya = ga.h, yb = gb.h;
        V3 a0 = a - d * 0.02, b0 = b + d * 0.02;
        V3 A0 = a0 + nrm * th, A1 = a0 - nrm * th, B0 = b0 + nrm * th, B1 = b0 - nrm * th;
        auto P = [](V3 p, double y) { return V3{p.x, y, p.z}; };
        double ta = ya + w.h, tb = yb + w.h, ba = ya - 0.4, bb = yb - 0.4;
        double u0 = acc, u1 = acc + L;
        // faces (u along the wall, v = height above the local ground)
        m.Quad(MkV(P(A0, ba), nrm, u0, -0.4), MkV(P(A0, ta), nrm, u0, w.h), MkV(P(B0, tb), nrm, u1, w.h), MkV(P(B0, bb), nrm, u1, -0.4));
        m.Quad(MkV(P(B1, bb), -nrm, u1, -0.4), MkV(P(B1, tb), -nrm, u1, w.h), MkV(P(A1, ta), -nrm, u0, w.h), MkV(P(A1, ba), -nrm, u0, -0.4));
        m.Quad(MkV(P(A0, ta), {0, 1, 0}, u0, w.h + 0.3), MkV(P(A1, ta), {0, 1, 0}, u0, w.h), MkV(P(B1, tb), {0, 1, 0}, u1, w.h), MkV(P(B0, tb), {0, 1, 0}, u1, w.h + 0.3));
        if (!joinedPrev) m.Quad(MkV(P(A1, ba), -d, 0, -0.4), MkV(P(A1, ta), -d, 0, w.h), MkV(P(A0, ta), -d, 0.28, w.h), MkV(P(A0, ba), -d, 0.28, -0.4));
        if (!joinedNext) m.Quad(MkV(P(B0, bb), d, 0, -0.4), MkV(P(B0, tb), d, 0, w.h), MkV(P(B1, tb), d, 0.28, w.h), MkV(P(B1, bb), d, 0.28, -0.4));
        if (w.fence > 0) {
            AddBox(posts, BoxXf(P(a, ta + w.fence * 0.5), std::atan2(d.x, d.z)), {0.035f, (float)w.fence * 0.5f, 0.035f}, postCol);
            // intermediate catch-fence posts every 3.2 m (real fences): close, regular verticals stream past at
            // speed, one of the strongest speed cues on the side screens
            for (double uu = std::ceil((acc + 0.4) / 3.2) * 3.2; uu < acc + L - 0.4; uu += 3.2) {
                const double f = (uu - acc) / L;
                const V3 pp = a + (b - a) * f; const double ty = ta + (tb - ta) * f;
                AddBox(posts, BoxXf(P(pp, ty + w.fence * 0.5), std::atan2(d.x, d.z)), {0.024f, (float)w.fence * 0.5f, 0.024f}, postCol);
            }
            // mesh panel (one quad: the wire pattern is analytic in the shader), top cable
            f.Quad(MkV(P(a, ta), nrm, u0, 0), MkV(P(a, ta + w.fence), nrm, u0, w.fence), MkV(P(b, tb + w.fence), nrm, u1, w.fence), MkV(P(b, tb), nrm, u1, 0));
            AddTube(posts, P(a, ta + w.fence - 0.02), P(b, tb + w.fence - 0.02), 0.006, 4, postCol);
        }
        acc = u1;
    }
    walls_ = r.CreateMesh(m, 120);
    fences_ = r.CreateMesh(f, 120);
    fencePosts_ = r.CreateMesh(posts, 120);
}

void Scene::Draw(Renderer& r, const RenderState& s, const CarParams& cp, const SimStatus& st) {
    (void)st;
    Material road; road.id = MAT_ASPHALT;
    if (surfTex_ >= 0) { road.p0 = 1.0f / surfRows_; road.p1 = (float)SurfaceMap::kRowStep; road.p2 = 1; }
    r.Draw(road_, M4::Identity(), road);
    Material kerb; kerb.id = MAT_KERB;
    r.Draw(kerbs_, M4::Identity(), kerb);
    Material ground; ground.id = terrain_ ? MAT_TERRAIN : MAT_GRASS;
    r.Draw(ground_, M4::Identity(), ground, DF_SHADOW_PUSH);
    Material grass; grass.id = MAT_GRASS;
    if (verge_ >= 0) r.Draw(verge_, M4::Identity(), grass);
    Material dirt; dirt.id = MAT_DIRT; if (vergeDirt_ >= 0) r.Draw(vergeDirt_, M4::Identity(), dirt);
    Material gravel; gravel.id = MAT_GRAVEL; if (vergeGravel_ >= 0) r.Draw(vergeGravel_, M4::Identity(), gravel);
    Material conc; conc.id = MAT_CONCRETE;
    if (walls_ >= 0) r.Draw(walls_, M4::Identity(), conc);
    Material fence; fence.id = MAT_FENCE; fence.r = 0.30f; fence.g = 0.31f; fence.b = 0.32f;
    if (fences_ >= 0) r.Draw(fences_, M4::Identity(), fence, DF_BLEND | DF_NO_CAST);
    Material metal; metal.id = MAT_METAL; metal.r = 0.6f; metal.g = 0.61f; metal.b = 0.62f; metal.rough = 0.5f;
    if (fencePosts_ >= 0) r.Draw(fencePosts_, M4::Identity(), metal);
    vegetation_.Draw(r);
    trackside_.Draw(r);
    if (model_.Loaded()) model_.Draw(r, s, cp, st);
    else cockpit_.Draw(r, s, cp, st);
    particles_.Update(r, s, cp, st);
}
