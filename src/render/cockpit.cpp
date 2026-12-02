// Procedural GT3 cockpit (M4 GT3 EVO-like proportions, generic, no logos).
// Everything is modelled in car space (X right, Y up, Z forward, origin at the CoG; ground at y = -cogHeight).
// Meshes are merged by material (one draw each). After building, a small CPU ray tracer bakes, per vertex:
//   col.a = local ambient occlusion (crevices, contact, <= 0.3 m)  -> s.ao (also micro-shadows the sun a little)
//   aux   = sky visibility through the glass (0..1, cosine weighted, 4 m) -> cabin ambient boost near the windows
//           (aux < 0 is reserved for emissive backlighting strength, e.g. button rings)
#include "cockpit.h"
#include <cmath>
#include <functional>
#include <thread>
#include <atomic>
#include <algorithm>
#include <vector>
#include <cstdio>
#include <cstdlib>
#include <chrono>

namespace {

struct V2 { double x = 0, y = 0; };
constexpr int kFlagsInterior = DF_CABIN | DF_INTERIOR | DF_NO_MIRROR;

V3 Lerp3(const V3& a, const V3& b, double t) { return a + (b - a) * t; }
double Lerp1(double a, double b, double t) { return a + (b - a) * t; }
uint32_t Srgb(double r, double g, double b, double ao = 1) { return RGBA((float)r, (float)g, (float)b, (float)ao); }
Vertex MkV(const V3& p, const V3& n, double u, double v, uint32_t col, float aux = 0) {
    Vertex x; x.p = p; x.n = n; x.u = (float)u; x.v = (float)v; x.aux = aux; x.col = col; return x;
}
V3 XfP(const M4& m, const V3& p) {
    return {p.x * m.m[0][0] + p.y * m.m[1][0] + p.z * m.m[2][0] + m.m[3][0],
            p.x * m.m[0][1] + p.y * m.m[1][1] + p.z * m.m[2][1] + m.m[3][1],
            p.x * m.m[0][2] + p.y * m.m[1][2] + p.z * m.m[2][2] + m.m[3][2]};
}
V3 XfN(const M4& m, const V3& n) {
    return Norm(V3{n.x * m.m[0][0] + n.y * m.m[1][0] + n.z * m.m[2][0],
                   n.x * m.m[0][1] + n.y * m.m[1][1] + n.z * m.m[2][1],
                   n.x * m.m[0][2] + n.y * m.m[1][2] + n.z * m.m[2][2]});
}
// frame from basis vectors (rows = local X, Y, Z in parent space) + origin
M4 Basis(const V3& X, const V3& Y, const V3& Z, const V3& o) {
    M4 r = M4::Identity();
    r.m[0][0] = (float)X.x; r.m[0][1] = (float)X.y; r.m[0][2] = (float)X.z;
    r.m[1][0] = (float)Y.x; r.m[1][1] = (float)Y.y; r.m[1][2] = (float)Y.z;
    r.m[2][0] = (float)Z.x; r.m[2][1] = (float)Z.y; r.m[2][2] = (float)Z.z;
    r.m[3][0] = (float)o.x; r.m[3][1] = (float)o.y; r.m[3][2] = (float)o.z;
    return r;
}
M4 RotFrame(const Quat& q, const V3& o) { return M4::FromRT(q, o); }

using RefFn = std::function<V3(const V3&)>;   // desired normal side at a point (normals are flipped to agree)

// Structured grid surface: P[j * (nu + 1) + i]. Smooth normals (central differences), UVs = arc length (m).
void Grid(MeshCPU& m, const std::vector<V3>& P, int nu, int nv, uint32_t col, const RefFn& ref = nullptr, float aux = 0, bool wrapU = false) {
    auto at = [&](int i, int j) -> const V3& {
        if (wrapU) i = ((i % nu) + nu) % nu; else i = std::clamp(i, 0, nu);
        j = std::clamp(j, 0, nv);
        return P[j * (nu + 1) + i];
    };
    uint32_t base = (uint32_t)m.v.size();
    std::vector<double> ucum((nu + 1) * (nv + 1)), vcum((nu + 1) * (nv + 1));
    for (int j = 0; j <= nv; j++) for (int i = 0; i <= nu; i++) {
        int k = j * (nu + 1) + i;
        ucum[k] = i ? ucum[k - 1] + Len(at(i, j) - at(i - 1, j)) : 0;
        vcum[k] = j ? vcum[k - (nu + 1)] + Len(at(i, j) - at(i, j - 1)) : 0;
    }
    for (int j = 0; j <= nv; j++) for (int i = 0; i <= nu; i++) {
        V3 du = at(i + 1, j) - at(i - 1, j), dv = at(i, j + 1) - at(i, j - 1);
        if (Len(du) < 1e-9) du = at(i + 1, std::min(j + 1, nv)) - at(i - 1, std::min(j + 1, nv));
        if (Len(du) < 1e-9) du = at(i + 1, std::max(j - 1, 0)) - at(i - 1, std::max(j - 1, 0));
        if (Len(dv) < 1e-9) dv = at(std::min(i + 1, nu), j + 1) - at(std::min(i + 1, nu), j - 1);
        V3 n = Norm(Cross(du, dv));
        if (Len(n) < 0.5) n = {0, 1, 0};
        const V3& p = at(i, j);
        if (ref && Dot(n, ref(p)) < 0) n = -n;
        int k = j * (nu + 1) + i;
        m.v.push_back(MkV(p, n, ucum[k], vcum[k], col, aux));
    }
    for (int j = 0; j < nv; j++) for (int i = 0; i < nu; i++) {
        uint32_t a = base + j * (nu + 1) + i, b = a + 1, c = a + nu + 2, d = a + nu + 1;
        m.i.insert(m.i.end(), {a, b, c, a, c, d});
    }
}
void PatchF(MeshCPU& m, int nu, int nv, const std::function<V3(double, double)>& f, uint32_t col, const RefFn& ref = nullptr, float aux = 0) {
    std::vector<V3> P; P.reserve((nu + 1) * (nv + 1));
    for (int j = 0; j <= nv; j++) for (int i = 0; i <= nu; i++) P.push_back(f((double)i / nu, (double)j / nv));
    Grid(m, P, nu, nv, col, ref, aux);
}
// bilinear quad a(0,0) b(1,0) c(1,1) d(0,1)
void Quad4(MeshCPU& m, V3 a, V3 b, V3 c, V3 d, int nu, int nv, uint32_t col, const RefFn& ref = nullptr, float aux = 0) {
    PatchF(m, nu, nv, [&](double u, double v) { return Lerp3(Lerp3(a, b, u), Lerp3(d, c, u), v); }, col, ref, aux);
}
RefFn Toward(V3 p0) { return [p0](const V3& p) { return p0 - p; }; }
RefFn Away(V3 p0) { return [p0](const V3& p) { return p - p0; }; }
RefFn Dir(V3 d) { return [d](const V3&) { return d; }; }

// Tube along a polyline with rounded bends (parallel-transport frames).
void TubePath(MeshCPU& m, const std::vector<V3>& pts, double r, int sides, uint32_t col, double bend = 0.10, bool caps = true, float aux = 0) {
    std::vector<V3> path;
    path.push_back(pts[0]);
    for (size_t i = 1; i + 1 < pts.size(); i++) {
        V3 a = pts[i - 1], p = pts[i], c = pts[i + 1];
        double la = Len(p - a), lc = Len(c - p);
        double b = std::min({bend, la * 0.45, lc * 0.45});
        V3 A = p + Norm(a - p) * b, C = p + Norm(c - p) * b;
        const int ns = 6;
        for (int k = 0; k <= ns; k++) {
            double t = (double)k / ns;
            path.push_back(A * ((1 - t) * (1 - t)) + p * (2 * t * (1 - t)) + C * (t * t));
        }
    }
    path.push_back(pts.back());
    std::vector<V3> P2;
    for (auto& p : path) if (P2.empty() || Len(p - P2.back()) > 1e-5) P2.push_back(p);
    path = P2;
    int n = (int)path.size();
    if (n < 2) return;
    V3 t0 = Norm(path[1] - path[0]);
    V3 ref = std::fabs(t0.y) < 0.9 ? V3{0, 1, 0} : V3{1, 0, 0};
    V3 u = Norm(Cross(t0, ref)), w = Cross(u, t0);
    uint32_t base = (uint32_t)m.v.size();
    double vlen = 0;
    V3 prevT = t0;
    for (int i = 0; i < n; i++) {
        V3 T = i == 0 ? t0 : (i == n - 1 ? Norm(path[i] - path[i - 1]) : Norm(path[i + 1] - path[i - 1]));
        // parallel transport u, w from prevT to T
        V3 ax = Cross(prevT, T); double sa = Len(ax);
        if (sa > 1e-8) {
            ax = ax / sa; double ca = Clamp(Dot(prevT, T), -1.0, 1.0), ang = std::atan2(sa, ca);
            Quat q = Quat::AxisAngle(ax, ang);
            // our Quat rotates with the convention documented in mathx.h; verify direction and fall back if needed
            V3 tt = q.Rot(prevT);
            if (Dot(tt, T) < Dot(prevT, T)) q = Quat::AxisAngle(ax, -ang);
            u = Norm(q.Rot(u)); w = Norm(q.Rot(w));
        }
        u = Norm(u - T * Dot(u, T)); w = Norm(Cross(u, T));
        prevT = T;
        if (i) vlen += Len(path[i] - path[i - 1]);
        for (int s = 0; s <= sides; s++) {
            double an = 2 * kPi * s / sides;
            V3 nn = u * std::cos(an) + w * std::sin(an);
            m.v.push_back(MkV(path[i] + nn * r, nn, an * r, vlen, col, aux));
        }
    }
    for (int i = 0; i + 1 < n; i++) for (int s = 0; s < sides; s++) {
        uint32_t a = base + i * (sides + 1) + s, b = a + 1, c = a + sides + 2, d = a + sides + 1;
        m.i.insert(m.i.end(), {a, b, c, a, c, d});
    }
    if (caps) {
        for (int e = 0; e < 2; e++) {
            int i = e ? n - 1 : 0;
            V3 T = e ? Norm(path[n - 1] - path[n - 2]) : -Norm(path[1] - path[0]);
            uint32_t c0 = (uint32_t)m.v.size();
            m.v.push_back(MkV(path[i], T, 0, 0, col, aux));
            for (int s = 0; s <= sides; s++) {
                Vertex v = m.v[base + i * (sides + 1) + s]; v.n = T; m.v.push_back(v);
            }
            for (int s = 0; s < sides; s++) m.i.insert(m.i.end(), {c0, c0 + 1 + s, c0 + 2 + s});
        }
    }
}

// Rounded box (half extents h, edge radius r), smooth normals, transformed by xf.
void RoundBox(MeshCPU& out, const M4& xf, V3 h, double r, int seg, uint32_t col, float aux = 0) {
    r = std::min({r, h.x * 0.999, h.y * 0.999, h.z * 0.999});
    MeshCPU m;
    auto stops = [&](double H) {
        std::vector<double> s;
        for (int k = seg; k >= 1; k--) s.push_back(-(H - r) - r * std::tan(kPi / 4 * k / seg));
        s.push_back(-(H - r));
        if (H - r > 1e-6) s.push_back(H - r);
        for (int k = 1; k <= seg; k++) s.push_back((H - r) + r * std::tan(kPi / 4 * k / seg));
        return s;
    };
    std::vector<double> sx = stops(h.x), sy = stops(h.y), sz = stops(h.z);
    auto emit = [&](int axis, double sign) {
        const std::vector<double>& A = axis == 0 ? sy : sx;
        const std::vector<double>& B = axis == 2 ? sy : sz;
        int na = (int)A.size() - 1, nb = (int)B.size() - 1;
        uint32_t base = (uint32_t)m.v.size();
        for (int j = 0; j <= nb; j++) for (int i = 0; i <= na; i++) {
            V3 q;
            if (axis == 0) q = {sign * h.x, A[i], B[j]};
            else if (axis == 1) q = {A[i], sign * h.y, B[j]};
            else q = {A[i], B[j], sign * h.z};
            // clamp the face point onto the face, then project onto the rounded shell
            q.x = Clamp(q.x, -h.x, h.x); q.y = Clamp(q.y, -h.y, h.y); q.z = Clamp(q.z, -h.z, h.z);
            V3 in{Clamp(q.x, -(h.x - r), h.x - r), Clamp(q.y, -(h.y - r), h.y - r), Clamp(q.z, -(h.z - r), h.z - r)};
            V3 d = q - in; V3 n = Norm(d);
            if (Len(n) < 0.5) n = axis == 0 ? V3{sign, 0, 0} : (axis == 1 ? V3{0, sign, 0} : V3{0, 0, sign});
            V3 p = in + n * r;
            m.v.push_back(MkV(p, n, axis == 0 ? p.z : p.x, axis == 1 ? p.z : p.y, col, aux));
        }
        for (int j = 0; j < nb; j++) for (int i = 0; i < na; i++) {
            uint32_t a = base + j * (na + 1) + i, b = a + 1, c = a + na + 2, d = a + na + 1;
            m.i.insert(m.i.end(), {a, b, c, a, c, d});
        }
    };
    for (int ax = 0; ax < 3; ax++) { emit(ax, 1); emit(ax, -1); }
    out.Append(m, xf);
}

// Surface of revolution around local +Y: profile (radius, height) pairs; duplicated points = hard edge.
void Lathe(MeshCPU& out, const M4& xf, const std::vector<V2>& prof, int sides, uint32_t col, float aux = 0) {
    MeshCPU m;
    int n = (int)prof.size();
    std::vector<V2> nrm(n);
    for (int k = 0; k < n; k++) {
        V2 a = prof[std::max(k - 1, 0)], b = prof[std::min(k + 1, n - 1)];
        if (k > 0 && std::fabs(prof[k].x - prof[k - 1].x) + std::fabs(prof[k].y - prof[k - 1].y) < 1e-9) a = prof[k];
        if (k + 1 < n && std::fabs(prof[k].x - prof[k + 1].x) + std::fabs(prof[k].y - prof[k + 1].y) < 1e-9) b = prof[k];
        V2 t{b.x - a.x, b.y - a.y};
        double l = std::sqrt(t.x * t.x + t.y * t.y); if (l < 1e-12) { t = {0, 1}; l = 1; }
        nrm[k] = {t.y / l, -t.x / l};   // outward for a profile running bottom -> top at positive radius
    }
    uint32_t base = 0;
    double vcum = 0;
    for (int k = 0; k < n; k++) {
        if (k) vcum += std::hypot(prof[k].x - prof[k - 1].x, prof[k].y - prof[k - 1].y);
        for (int s = 0; s <= sides; s++) {
            double an = 2 * kPi * s / sides, c = std::cos(an), sn = std::sin(an);
            V3 p{prof[k].x * c, prof[k].y, prof[k].x * sn};
            V3 nn = Norm(V3{nrm[k].x * c, nrm[k].y, nrm[k].x * sn});
            m.v.push_back(MkV(p, nn, an * std::max(prof[k].x, 0.005), vcum, col, aux));
        }
    }
    for (int k = 0; k + 1 < n; k++) for (int s = 0; s < sides; s++) {
        uint32_t a = base + k * (sides + 1) + s, b = a + 1, c = a + sides + 2, d = a + sides + 1;
        m.i.insert(m.i.end(), {a, b, c, a, c, d});
    }
    out.Append(m, xf);
}
// closed cylinder with bevelled edges along local +Y from 0 to len
std::vector<V2> CylProf(double r, double len, double bev) {
    return {{0, 0}, {r - bev, 0}, {r - bev * 0.3, bev * 0.1}, {r, bev}, {r, len - bev}, {r - bev * 0.3, len - bev * 0.1}, {r - bev, len}, {0, len}};
}
// frame whose local +Y is `axis` at `base`
M4 AxisFrame(V3 base, V3 axis) {
    V3 Y = Norm(axis);
    V3 t = std::fabs(Y.y) < 0.9 ? V3{0, 1, 0} : V3{1, 0, 0};
    V3 X = Norm(Cross(t, Y)), Z = Cross(X, Y);
    return Basis(X, Y, Z, base);
}

// Ear clipping for a simple CCW polygon (x, y).
std::vector<int> Triangulate(const std::vector<V2>& p) {
    std::vector<int> idx(p.size()), out;
    for (size_t i = 0; i < p.size(); i++) idx[i] = (int)i;
    auto cross = [](V2 a, V2 b, V2 c) { return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x); };
    int guard = 0;
    while (idx.size() > 3 && guard++ < 10000) {
        bool found = false;
        for (size_t k = 0; k < idx.size(); k++) {
            int ia = idx[(k + idx.size() - 1) % idx.size()], ib = idx[k], ic = idx[(k + 1) % idx.size()];
            if (cross(p[ia], p[ib], p[ic]) <= 1e-12) continue;
            bool inside = false;
            for (int j : idx) {
                if (j == ia || j == ib || j == ic) continue;
                if (cross(p[ia], p[ib], p[j]) >= 0 && cross(p[ib], p[ic], p[j]) >= 0 && cross(p[ic], p[ia], p[j]) >= 0) { inside = true; break; }
            }
            if (inside) continue;
            out.insert(out.end(), {ia, ib, ic});
            idx.erase(idx.begin() + k);
            found = true; break;
        }
        if (!found) break;
    }
    if (idx.size() == 3) out.insert(out.end(), {idx[0], idx[1], idx[2]});
    return out;
}

// Extrude a CCW outline (local XY) from z0 to z1 with a bevel; local -Z face first. Transformed by xf.
void Extrude(MeshCPU& out, const M4& xf, const std::vector<V2>& poly, double z0, double z1, double bev, uint32_t col, float aux = 0) {
    MeshCPU m;
    int n = (int)poly.size();
    std::vector<V2> en(n), vn(n), inset(n);
    for (int i = 0; i < n; i++) {
        V2 a = poly[i], b = poly[(i + 1) % n];
        double dx = b.x - a.x, dy = b.y - a.y, l = std::sqrt(dx * dx + dy * dy);
        en[i] = {dy / l, -dx / l};   // outward for CCW
    }
    for (int i = 0; i < n; i++) {
        V2 a = en[(i + n - 1) % n], b = en[i];
        V2 s{a.x + b.x, a.y + b.y}; double l = std::sqrt(s.x * s.x + s.y * s.y);
        vn[i] = {s.x / l, s.y / l};
        double c = std::max(0.3, vn[i].x * b.x + vn[i].y * b.y);
        inset[i] = {poly[i].x - vn[i].x * bev / c, poly[i].y - vn[i].y * bev / c};
    }
    std::vector<int> tri = Triangulate(inset);
    for (int f = 0; f < 2; f++) {
        double z = f ? z1 : z0; V3 nn{0, 0, f ? 1.0 : -1.0};
        uint32_t b = (uint32_t)m.v.size();
        for (int i = 0; i < n; i++) m.v.push_back(MkV({inset[i].x, inset[i].y, z}, nn, inset[i].x, inset[i].y, col, aux));
        for (size_t k = 0; k < tri.size(); k += 3) m.i.insert(m.i.end(), {b + (uint32_t)tri[k], b + (uint32_t)tri[k + 1], b + (uint32_t)tri[k + 2]});
    }
    // side rings: inset@z0, outline@z0+bev, outline@z1-bev, inset@z1
    uint32_t b = (uint32_t)m.v.size();
    const double zs[4] = {z0, z0 + bev, z1 - bev, z1};
    for (int r = 0; r < 4; r++) for (int i = 0; i <= n; i++) {
        int k = i % n;
        V2 p = (r == 0 || r == 3) ? inset[k] : poly[k];
        double nz = r == 0 ? -0.75 : (r == 3 ? 0.75 : (r == 1 ? -0.25 : 0.25));
        V3 nn = Norm(V3{vn[k].x, vn[k].y, nz});
        m.v.push_back(MkV({p.x, p.y, zs[r]}, nn, i * 0.01, zs[r], col, aux));
    }
    for (int r = 0; r < 3; r++) for (int i = 0; i < n; i++) {
        uint32_t a = b + r * (n + 1) + i, c = a + 1, d = a + n + 2, e = a + n + 1;
        m.i.insert(m.i.end(), {a, c, d, a, d, e});
    }
    out.Append(m, xf);
}

// Flat ribbon (strap) along a polyline lying on surfaces; `up` = strap face normal hint per point.
void Ribbon(MeshCPU& m, const std::vector<V3>& pts, const std::vector<V3>& nrm, double w, uint32_t col, float aux = 0) {
    std::vector<V3> P;
    int n = (int)pts.size();
    for (int i = 0; i < n; i++) {
        V3 t = Norm(pts[std::min(i + 1, n - 1)] - pts[std::max(i - 1, 0)]);
        V3 side = Norm(Cross(nrm[i], t));
        P.push_back(pts[i] - side * (w * 0.5));
        P.push_back(pts[i] + side * (w * 0.5));
    }
    // Grid expects rows of (nu + 1): here nu = 1 across, nv = n - 1 along
    V3 avgN{}; for (auto& q : nrm) avgN += q;
    std::vector<V3> nr = nrm;
    Grid(m, P, 1, n - 1, col, [&nr, &pts](const V3& p) {
        size_t best = 0; double bd = 1e9;
        for (size_t i = 0; i < pts.size(); i++) { double d = Len(pts[i] - p); if (d < bd) { bd = d; best = i; } }
        return nr[best];
    }, aux);
}

// ---------------------------------------------------------------------------------------------
// AO / sky-visibility baker: uniform grid of triangles, 3D-DDA any-hit rays.
class AoBaker {
public:
    void Add(const MeshCPU& m) {
        for (size_t k = 0; k + 2 < m.i.size(); k += 3) {
            const F3 &a = m.v[m.i[k]].p, &b = m.v[m.i[k + 1]].p, &c = m.v[m.i[k + 2]].p;
            Tri t; t.a = a; t.e1 = {b.x - a.x, b.y - a.y, b.z - a.z}; t.e2 = {c.x - a.x, c.y - a.y, c.z - a.z};
            tris_.push_back(t);
        }
    }
    void Build(double cell) {
        mn_ = {1e9f, 1e9f, 1e9f}; F3 mx{-1e9f, -1e9f, -1e9f};
        auto grow = [&](F3 p) { mn_.x = std::min(mn_.x, p.x); mn_.y = std::min(mn_.y, p.y); mn_.z = std::min(mn_.z, p.z); mx.x = std::max(mx.x, p.x); mx.y = std::max(mx.y, p.y); mx.z = std::max(mx.z, p.z); };
        for (auto& t : tris_) { grow(t.a); grow({t.a.x + t.e1.x, t.a.y + t.e1.y, t.a.z + t.e1.z}); grow({t.a.x + t.e2.x, t.a.y + t.e2.y, t.a.z + t.e2.z}); }
        mn_ = {mn_.x - 0.01f, mn_.y - 0.01f, mn_.z - 0.01f};
        cell_ = (float)cell;
        n_[0] = std::max(1, (int)std::ceil((mx.x + 0.01f - mn_.x) / cell_));
        n_[1] = std::max(1, (int)std::ceil((mx.y + 0.01f - mn_.y) / cell_));
        n_[2] = std::max(1, (int)std::ceil((mx.z + 0.01f - mn_.z) / cell_));
        size_t nc = (size_t)n_[0] * n_[1] * n_[2];
        std::vector<uint32_t> cnt(nc + 1, 0);
        auto range = [&](const Tri& t, int lo[3], int hi[3]) {
            float bx[2][3] = {{1e9f, 1e9f, 1e9f}, {-1e9f, -1e9f, -1e9f}};
            F3 v[3] = {t.a, {t.a.x + t.e1.x, t.a.y + t.e1.y, t.a.z + t.e1.z}, {t.a.x + t.e2.x, t.a.y + t.e2.y, t.a.z + t.e2.z}};
            for (auto& q : v) { float c[3] = {q.x, q.y, q.z}; for (int a = 0; a < 3; a++) { bx[0][a] = std::min(bx[0][a], c[a]); bx[1][a] = std::max(bx[1][a], c[a]); } }
            float o[3] = {mn_.x, mn_.y, mn_.z};
            for (int a = 0; a < 3; a++) { lo[a] = std::clamp((int)((bx[0][a] - o[a]) / cell_), 0, n_[a] - 1); hi[a] = std::clamp((int)((bx[1][a] - o[a]) / cell_), 0, n_[a] - 1); }
        };
        for (auto& t : tris_) {
            int lo[3], hi[3]; range(t, lo, hi);
            for (int z = lo[2]; z <= hi[2]; z++) for (int y = lo[1]; y <= hi[1]; y++) for (int x = lo[0]; x <= hi[0]; x++) cnt[Cell(x, y, z) + 1]++;
        }
        for (size_t c = 0; c < nc; c++) cnt[c + 1] += cnt[c];
        start_ = cnt;
        list_.resize(cnt[nc]);
        std::vector<uint32_t> fill(cnt.begin(), cnt.end() - 1);
        for (uint32_t ti = 0; ti < tris_.size(); ti++) {
            int lo[3], hi[3]; range(tris_[ti], lo, hi);
            for (int z = lo[2]; z <= hi[2]; z++) for (int y = lo[1]; y <= hi[1]; y++) for (int x = lo[0]; x <= hi[0]; x++) list_[fill[Cell(x, y, z)]++] = ti;
        }
    }
    // Returns the hit distance (or tmax if nothing hit up to tmax).
    float Trace(F3 o, F3 d, float tmax, std::vector<uint32_t>& mail, uint32_t stamp) const {
        float org[3] = {o.x, o.y, o.z}, dir[3] = {d.x, d.y, d.z}, gmn[3] = {mn_.x, mn_.y, mn_.z};
        int c[3], step[3]; float tMax[3], tDel[3];
        for (int a = 0; a < 3; a++) {
            c[a] = (int)std::floor((org[a] - gmn[a]) / cell_);
            if (c[a] < 0 || c[a] >= n_[a]) return tmax;
            if (dir[a] > 1e-9f) { step[a] = 1; tMax[a] = (gmn[a] + (c[a] + 1) * cell_ - org[a]) / dir[a]; tDel[a] = cell_ / dir[a]; }
            else if (dir[a] < -1e-9f) { step[a] = -1; tMax[a] = (gmn[a] + c[a] * cell_ - org[a]) / dir[a]; tDel[a] = -cell_ / dir[a]; }
            else { step[a] = 0; tMax[a] = 1e30f; tDel[a] = 1e30f; }
        }
        float best = tmax;
        for (;;) {
            size_t cell = Cell(c[0], c[1], c[2]);
            for (uint32_t k = start_[cell]; k < start_[cell + 1]; k++) {
                uint32_t ti = list_[k];
                if (mail[ti] == stamp) continue;
                mail[ti] = stamp;
                float t = Hit(tris_[ti], o, d);
                if (t > 0 && t < best) best = t;
            }
            int a = tMax[0] < tMax[1] ? (tMax[0] < tMax[2] ? 0 : 2) : (tMax[1] < tMax[2] ? 1 : 2);
            if (tMax[a] > best) break;
            c[a] += step[a];
            if (c[a] < 0 || c[a] >= n_[a]) break;
            tMax[a] += tDel[a];
        }
        return best;
    }
    size_t TriCount() const { return tris_.size(); }

private:
    struct Tri { F3 a, e1, e2; };
    size_t Cell(int x, int y, int z) const { return ((size_t)z * n_[1] + y) * n_[0] + x; }
    static float Hit(const Tri& t, F3 o, F3 d) {
        F3 p{d.y * t.e2.z - d.z * t.e2.y, d.z * t.e2.x - d.x * t.e2.z, d.x * t.e2.y - d.y * t.e2.x};
        float det = t.e1.x * p.x + t.e1.y * p.y + t.e1.z * p.z;
        if (std::fabs(det) < 1e-12f) return -1;
        float inv = 1 / det;
        F3 s{o.x - t.a.x, o.y - t.a.y, o.z - t.a.z};
        float u = (s.x * p.x + s.y * p.y + s.z * p.z) * inv;
        if (u < 0 || u > 1) return -1;
        F3 q{s.y * t.e1.z - s.z * t.e1.y, s.z * t.e1.x - s.x * t.e1.z, s.x * t.e1.y - s.y * t.e1.x};
        float v = (d.x * q.x + d.y * q.y + d.z * q.z) * inv;
        if (v < 0 || u + v > 1) return -1;
        return (t.e2.x * q.x + t.e2.y * q.y + t.e2.z * q.z) * inv;
    }
    std::vector<Tri> tris_;
    std::vector<uint32_t> start_, list_;
    F3 mn_; float cell_ = 0.05f; int n_[3] = {1, 1, 1};
};

// Bake per-vertex local AO (col.a *= ao) and sky visibility (aux, unless aux < 0) for the given meshes.
void BakeAO(const AoBaker& bk, std::vector<MeshCPU*> meshes, int rays, float localR, float skyR, bool writeSky) {
    struct Job { MeshCPU* m; size_t v; };
    std::vector<Job> jobs;
    for (MeshCPU* m : meshes) for (size_t i = 0; i < m->v.size(); i++) jobs.push_back({m, i});
    std::vector<F3> dirs(rays);
    for (int k = 0; k < rays; k++) {   // Hammersley, cosine weighted (tangent space, z = normal)
        uint32_t b = (uint32_t)k; b = (b << 16) | (b >> 16); b = ((b & 0x55555555u) << 1) | ((b & 0xAAAAAAAAu) >> 1);
        b = ((b & 0x33333333u) << 2) | ((b & 0xCCCCCCCCu) >> 2); b = ((b & 0x0F0F0F0Fu) << 4) | ((b & 0xF0F0F0F0u) >> 4); b = ((b & 0x00FF00FFu) << 8) | ((b & 0xFF00FF00u) >> 8);
        double u1 = (k + 0.5) / rays, u2 = b * 2.3283064365386963e-10;
        double r = std::sqrt(u1), ph = 2 * kPi * u2;
        dirs[k] = {(float)(r * std::cos(ph)), (float)(r * std::sin(ph)), (float)std::sqrt(std::max(0.0, 1 - u1))};
    }
    std::atomic<size_t> next{0};
    int nt = std::clamp((int)std::thread::hardware_concurrency(), 1, 16);
    auto work = [&]() {
        std::vector<uint32_t> mail(bk.TriCount() + 1, 0);
        uint32_t stamp = 0;
        for (;;) {
            size_t j0 = next.fetch_add(256);
            if (j0 >= jobs.size()) break;
            for (size_t j = j0; j < std::min(jobs.size(), j0 + 256); j++) {
                Vertex& vx = jobs[j].m->v[jobs[j].v];
                V3 n{vx.n.x, vx.n.y, vx.n.z};
                if (Len(n) < 0.5) continue;
                n = Norm(n);
                V3 t = Norm(Cross(n, std::fabs(n.y) < 0.9 ? V3{0, 1, 0} : V3{1, 0, 0})), b = Cross(n, t);
                double rot = (std::fmod(jobs[j].v * 0.6180339887, 1.0)) * 2 * kPi;
                double cr = std::cos(rot), sr = std::sin(rot);
                F3 o{(float)(vx.p.x + n.x * 0.003), (float)(vx.p.y + n.y * 0.003), (float)(vx.p.z + n.z * 0.003)};
                double occ = 0, sky = 0;
                for (int k = 0; k < rays; k++) {
                    double dx = dirs[k].x * cr - dirs[k].y * sr, dy = dirs[k].x * sr + dirs[k].y * cr;
                    V3 d = t * dx + b * dy + n * (double)dirs[k].z;
                    F3 df{(float)d.x, (float)d.y, (float)d.z};
                    if (++stamp == 0) { std::fill(mail.begin(), mail.end(), 0); stamp = 1; }
                    float h = bk.Trace(o, df, skyR, mail, stamp);
                    if (h < localR) occ += 1.0 - 0.6 * (h / localR);   // nearer hits occlude more
                    if (h >= skyR) sky += 1;
                }
                occ /= rays; sky /= rays;
                double ao = Clamp(1.0 - 1.05 * occ, 0.12, 1.0);
                float a0 = ((vx.col >> 24) & 255) / 255.f;
                uint32_t a = (uint32_t)Clamp(a0 * ao * 255.0 + 0.5, 0.0, 255.0);
                vx.col = (vx.col & 0x00FFFFFFu) | (a << 24);
                if (writeSky && vx.aux >= 0) vx.aux = (float)sky;
            }
        }
    };
    std::vector<std::thread> th;
    for (int i = 0; i < nt; i++) th.emplace_back(work);
    for (auto& x : th) x.join();
}

// ---------------------------------------------------------------------------------------------
// Car layout (car space). Eye = cp.eye*. Ground at y = -0.43.
constexpr double kFloorY = -0.30, kSillY = 0.02, kRearZ = -1.06, kFireZ = 0.95;
constexpr double kDoorX = 0.765;                  // door card inner face
// windscreen: base B(s), top T(s), s in [-1, 1] (left .. right), slight outward crown
V3 WsOut() { return Norm(V3{0, 0.69, 0.441}); }
V3 Windscreen(double s, double t) {
    V3 B{s * 0.79, 0.335, 0.865 - 0.05 * s * s};
    V3 T{s * 0.69, 0.768 + 0.008 * (1 - s * s), 0.16 - 0.045 * s * s};
    return Lerp3(B, T, t) + WsOut() * (0.022 * (1 - s * s) * (0.6 + 0.4 * std::sin(kPi * t)));
}
// side glass plane: x = sd * SideX(y)
double SideX(double y) { return 0.815 - 0.30 * (y - 0.36); }
double BeltY(double z) { return 0.365 + 0.035 * Clamp((0.75 - z) / 1.6, 0.0, 1.0); }
double RoofRailY(double z) { return 0.752 - 0.012 * Clamp((0.10 - z) / 1.0, 0.0, 1.0); }
// side window front edge (behind the A-pillar): z at height y
double WinFrontZ(double y) { return 0.765 - (y - 0.36) / (0.752 - 0.36) * 0.62; }
// dash
double DashRearZ(double x) { return 0.40 + 0.07 * Smoothstep(0.06, 0.30, x) + 0.06 * Smoothstep(0.55, 0.80, std::fabs(x)); }
double DashRearY(double x) { return 0.386 - 0.012 * Smoothstep(0.06, 0.30, x) - 0.03 * Smoothstep(0.55, 0.80, std::fabs(x)); }
double DashTopY(double x, double z) {   // top surface height
    double zr = DashRearZ(x), yr = DashRearY(x);
    double tz = Clamp((0.935 - z) / (0.935 - zr), 0.0, 1.0);
    return 0.322 + (yr - 0.322) * std::pow(tz, 1.6);
}
// bonnet / wings height field
double BodyH(double x, double z) {
    double t = (z - 0.90) / 1.70, ax = std::fabs(x);
    double y = 0.326 - 0.075 * t - 0.15 * t * t;
    y += 0.022 * (1 - std::min(1.0, (x / 0.95) * (x / 0.95)));
    // central power dome with crisp shoulders
    y += 0.034 * (1 - Smoothstep(0.24, 0.33, ax)) * Smoothstep(0.98, 1.20, z) * (1 - Smoothstep(2.10, 2.42, z));
    // wings rising over the front wheels (GT3 arches) + outer roll-off
    double ex = (ax - 0.80) / 0.14, ez = (z - 1.48) / 0.46;
    y += 0.085 * std::exp(-ex * ex - ez * ez);
    y -= 3.2 * std::pow(std::max(0.0, ax - 0.90), 2.0);
    return y;
}
}  // namespace

// =================================================================================================
void Cockpit::Build(Renderer& r, const CarParams& cp) {
    const auto tBuild0 = std::chrono::steady_clock::now();
    const V3 E{cp.eyeX, cp.eyeY, cp.eyeZ};
    const double FA = cp.FrontAxleZ();
    MeshCPU G[G_COUNT];
    MeshCPU& carbon = G[G_CARBON]; MeshCPU& fabric = G[G_FABRIC]; MeshCPU& satin = G[G_SATIN]; MeshCPU& metal = G[G_METAL];
    MeshCPU& paint = G[G_PAINT]; MeshCPU& trim = G[G_TRIM]; MeshCPU& glass = G[G_GLASS]; MeshCPU& screen = G[G_SCREEN];
    MeshCPU& mirh = G[G_MIRHOUSE]; MeshCPU& ddu = G[G_DDU]; MeshCPU& dduScr = G[G_DDUSCREEN];   // door mirror housings: not drawn into the mirror views (they sit between the reflected eye and the glass)
    // palette (sRGB vertex colours; material colour = white)
    const uint32_t cCarbon = Srgb(0.30, 0.30, 0.32), cFlock = Srgb(0.13, 0.13, 0.135), cHead = Srgb(0.15, 0.15, 0.155);
    const uint32_t cSatin = Srgb(0.10, 0.10, 0.105), cCage = Srgb(0.20, 0.205, 0.21), cFloor = Srgb(0.12, 0.12, 0.125);
    const uint32_t cBulk = Srgb(0.34, 0.35, 0.36), cRed = Srgb(0.72, 0.05, 0.04), cBlackPlastic = Srgb(0.07, 0.07, 0.075);
    const uint32_t cSeat = Srgb(0.10, 0.10, 0.105), cFoam = Srgb(0.06, 0.06, 0.062), cPaint = Srgb(0.15, 0.23, 0.36);     // deep steel blue (generic livery): dark base so the clear coat reflections and curvature read
    const uint32_t cTrim = Srgb(0.06, 0.06, 0.065), cAlu = Srgb(0.80, 0.80, 0.80), cGold = Srgb(0.95, 0.70, 0.28);
    const RefFn toEye = Toward(E);

    // ---------------- windscreen + side glass ----------------
    {
        const int NU = 20, NV = 10;
        std::vector<V3> P;
        for (int j = 0; j <= NV; j++) for (int i = 0; i <= NU; i++) {
            double s = -1.02 + 2.04 * i / NU, t = -0.03 + 1.06 * j / NV;
            P.push_back(Windscreen(s, t));
        }
        size_t v0 = glass.v.size();
        Grid(glass, P, NU, NV, 0xFFFFFFFF, toEye);
        // aux = distance to the nearest visible edge (ceramic frit band at the base / sides)
        for (size_t k = v0; k < glass.v.size(); k++) {
            int i = (int)((k - v0) % (NU + 1)), j = (int)((k - v0) / (NU + 1));
            double s = -1.02 + 2.04 * i / NU, t = -0.03 + 1.06 * j / NV;
            double dBase = (t - 0.0) * 0.82, dSide = (1 - std::fabs(s)) * 0.74, dTop = (1 - t) * 0.82;
            glass.v[k].aux = (float)std::max(0.0, std::min({dBase + 0.02, dSide + 0.02, dTop + 0.02}));
        }
        for (int sd = -1; sd <= 1; sd += 2) {
            PatchF(glass, 10, 6, [&](double u, double v) {
                double y = Lerp1(0.345, 0.765, v);
                double zf = WinFrontZ(y) + 0.03, zr = -0.82;
                double z = Lerp1(zf, zr, u);
                return V3{sd * SideX(y), y, z};
            }, 0xFFFFFFFF, toEye, 1.0f);
        }
    }

    // ---------------- A-pillars (interior trim), header, headliner ----------------
    for (int sd = -1; sd <= 1; sd += 2) {
        const int NT = 18, NP = 9;
        std::vector<V3> P;
        V3 nSo = Norm(V3{(double)sd, 0.30, 0}), nSi = -nSo, nWi = -WsOut();
        for (int j = 0; j <= NT; j++) {
            double t = -0.08 + 1.14 * j / NT;
            V3 L = Windscreen(sd, t);
            V3 Ld = Norm(Windscreen(sd, t + 0.01) - Windscreen(sd, t - 0.01));
            V3 Wd = Norm(Windscreen(sd * 0.9, t) - L);
            V3 Sb = Norm(Cross(nSo, Ld)); if (Sb.z > 0) Sb = -Sb;
            // thicker at the bottom (structure), thinner at the top
            double wW = 0.070 - 0.012 * t, wS = 0.060 - 0.010 * t, dep = 0.115 - 0.02 * t;
            V3 p0 = L + Wd * wW + nWi * 0.006, p2 = L + Sb * wS + nSi * 0.006;
            V3 ctrl = L + Norm(nWi + nSi) * dep;
            for (int i = 0; i <= NP; i++) {
                double u = (double)i / NP;
                P.push_back(p0 * ((1 - u) * (1 - u)) + ctrl * (2 * u * (1 - u)) + p2 * (u * u));
            }
        }
        Grid(fabric, P, NP, NT, cHead, toEye);
    }
    {   // header: transverse beam under the windscreen top edge
        const int NX = 24;
        std::vector<V3> P;
        const int NP = 6;
        for (int j = 0; j <= NX; j++) {
            double s = -1.0 + 2.0 * j / NX;
            V3 T = Windscreen(s, 1.0);
            double x = T.x;
            V3 prof[NP + 1] = {Windscreen(s, 0.90) + V3{0, -0.008, 0}, T + V3{0, -0.045, -0.02}, T + V3{0, -0.062, -0.07},
                               T + V3{0, -0.058, -0.12}, T + V3{0, -0.040, -0.16}, T + V3{0, -0.018, -0.19}, {x, 0.79 - 0.05 * (x / 0.70) * (x / 0.70), T.z - 0.20}};
            for (auto& q : prof) P.push_back(q);
        }
        Grid(fabric, P, NP, NX, cHead, toEye);
    }
    {   // headliner
        PatchF(fabric, 18, 22, [&](double u, double v) {
            double x = Lerp1(-0.74, 0.74, u), z = Lerp1(kRearZ - 0.01, 0.0, v);
            double y = 0.79 - 0.055 * std::pow(std::fabs(x) / 0.74, 2.2);
            return V3{x, y, z};
        }, cHead, Dir({0, -1, 0}));
    }

    // ---------------- doors, sills, B-pillars, rear bulkhead, floor, firewall, kick panels ----------------
    for (int sd = -1; sd <= 1; sd += 2) {
        double xd = sd * kDoorX;
        // door card (carbon), slight inward bulge in the middle
        PatchF(carbon, 16, 8, [&](double u, double v) {
            double z = Lerp1(0.86, -0.84, u), y0 = kSillY - 0.01, y1 = BeltY(z) - 0.008;
            double y = Lerp1(y0, y1, v);
            double bul = 0.012 * std::sin(kPi * v) * std::sin(kPi * u);
            return V3{xd - sd * bul, y, z};
        }, cCarbon, Dir({(double)-sd, 0, 0}));
        // window ledge: from the door card top to beyond the glass plane
        PatchF(carbon, 16, 3, [&](double u, double v) {
            double z = Lerp1(0.86, -0.84, u), yb = BeltY(z);
            double x = Lerp1(kDoorX, SideX(yb) + 0.03, v), y = yb - 0.008 + 0.006 * std::sin(kPi * v);
            return V3{sd * x, y, z};
        }, cCarbon, Dir({0, 1, 0}));
        // door foam block (impact absorber) + pull strap
        RoundBox(fabric, M4::Translate((float)(sd * (kDoorX - 0.03)), 0.12f, -0.18f), {0.03, 0.10, 0.34}, 0.025, 2, cFoam);
        Ribbon(fabric, {{sd * (kDoorX - 0.005), 0.30, 0.10}, {sd * (kDoorX - 0.035), 0.27, 0.05}, {sd * (kDoorX - 0.035), 0.24, -0.05}, {sd * (kDoorX - 0.005), 0.21, -0.10}},
               {{(double)-sd, 0.2, 0}, {(double)-sd, 0, 0}, {(double)-sd, 0, 0}, {(double)-sd, -0.2, 0}}, 0.035, cRed);
        // sill: top + inner face
        Quad4(satin, {sd * 0.60, kSillY, 0.90}, {sd * 0.60, kSillY, kRearZ}, {sd * 0.80, kSillY, kRearZ}, {sd * 0.80, kSillY, 0.90}, 2, 12, cSatin, Dir({0, 1, 0}));
        Quad4(satin, {sd * 0.60, kFloorY - 0.01, 0.90}, {sd * 0.60, kFloorY - 0.01, kRearZ}, {sd * 0.60, kSillY, kRearZ}, {sd * 0.60, kSillY, 0.90}, 12, 3, cSatin, Dir({(double)-sd, 0, 0}));
        // kick panel (footwell side, in front of the door) and its step
        Quad4(satin, {xd, kFloorY - 0.01, 0.80}, {xd, kFloorY - 0.01, kFireZ + 0.02}, {xd, 0.34, kFireZ + 0.02}, {xd, 0.34, 0.80}, 2, 6, cSatin, Dir({(double)-sd, 0, 0}));
        // B-pillar / rear side panel (behind the door glass to the bulkhead)
        PatchF(satin, 3, 10, [&](double u, double v) {
            double y = Lerp1(kSillY - 0.01, 0.79, v), z = Lerp1(-0.79, kRearZ - 0.01, u);
            double x = y > 0.36 ? SideX(y) - 0.005 : kDoorX + (SideX(0.36) - kDoorX) * Smoothstep(0.30, 0.36, y);
            return V3{sd * x, y, z};
        }, cSatin, Dir({(double)-sd, 0, 0}));
        // roof rail trim between the headliner edge and the glass top
        PatchF(fabric, 12, 2, [&](double u, double v) {
            double z = Lerp1(0.10, kRearZ, u), y0 = RoofRailY(z) - 0.012;
            double x = Lerp1(SideX(y0) + 0.02, 0.735, v), y = Lerp1(y0, 0.742, v) + 0.012 * std::sin(kPi * v);
            return V3{sd * x, y, z};
        }, cHead, toEye);
    }
    // rear bulkhead (fuel cell wall, satin grey)
    Quad4(satin, {-0.84, kFloorY - 0.01, kRearZ}, {0.84, kFloorY - 0.01, kRearZ}, {0.84, 0.80, kRearZ}, {-0.84, 0.80, kRearZ}, 12, 8, cBulk, Dir({0, 0, 1}));
    // floor with transmission tunnel
    PatchF(satin, 32, 20, [&](double u, double v) {
        double x = Lerp1(-0.80, 0.80, u), z = Lerp1(kRearZ, kFireZ + 0.02, v);
        double tun = Smoothstep(0.20, 0.11, std::fabs(x)) * 0.17;
        return V3{x, kFloorY + tun, z};
    }, cFloor, Dir({0, 1, 0}));
    // firewall (front footwell bulkhead), leaning back toward the dash underside
    PatchF(satin, 16, 6, [&](double u, double v) {
        double x = Lerp1(-0.80, 0.80, u), y = Lerp1(kFloorY - 0.01, 0.12, v);
        return V3{x, y, kFireZ - 0.08 * v + 0.01};
    }, cFloor, Dir({0, 0, -1}));

    // ---------------- dash ----------------
    {
        const int NX = 44;
        // profile: top (front -> rear), nose, face, underside, front wall. Index ranges: [0, kTop] flock/carbon, rest carbon.
        auto profile = [&](double x, std::vector<V3>& out, int part) {
            double zr = DashRearZ(x), yr = DashRearY(x);
            // display recesses (driver display + camera screen) under the hood lip
            double rec = std::max(0.075 * (1 - Smoothstep(0.115, 0.17, std::fabs(x - E.x))), 0.06 * (1 - Smoothstep(0.13, 0.18, std::fabs(x + 0.09))));
            out.clear();
            if (part == 0 || part == 1) {   // 0: carbon strip at the screen base, 1: flock top + nose
                const int NT = 12;
                double zs = part == 0 ? 0.945 : 0.79, ze = part == 0 ? 0.79 : zr;
                for (int k = 0; k <= NT; k++) { double z = Lerp1(zs, ze, (double)k / NT); out.push_back({x, DashTopY(x, z) + (part == 0 ? 0.0015 : 0), z}); }
                if (part == 1) {
                    const double rn = 0.024;
                    V3 c{x, yr - rn, zr};
                    for (int k = 1; k <= 6; k++) { double a = kPi * 0.85 * k / 6; out.push_back(c + V3{0, rn * std::cos(a), -rn * std::sin(a)}); }
                }
            } else {   // face + underside + front wall
                const double rn = 0.024;
                V3 c{x, yr - rn, zr};
                double a = kPi * 0.85;
                V3 st = c + V3{0, rn * std::cos(a), -rn * std::sin(a)};
                out.push_back(st);
                out.push_back({x, yr - 0.07, zr + 0.002 + rec});
                out.push_back({x, 0.25, zr + 0.02 + rec});
                out.push_back({x, 0.16, zr + 0.05 + rec * 0.8});
                out.push_back({x, 0.10, zr + 0.10 + rec * 0.4});
                out.push_back({x, 0.085, 0.60});
                out.push_back({x, 0.08, kFireZ - 0.06});
                out.push_back({x, 0.20, kFireZ - 0.02});
                out.push_back({x, 0.322, 0.945});
            }
        };
        for (int part = 0; part < 3; part++) {
            std::vector<V3> P, row;
            int np = 0;
            for (int j = 0; j <= NX; j++) {
                double x = -0.80 + 1.60 * j / NX;
                profile(x, row, part);
                np = (int)row.size() - 1;
                P.insert(P.end(), row.begin(), row.end());
            }
            MeshCPU& dst = part == 1 ? fabric : carbon;
            Grid(dst, P, np, NX, part == 1 ? cFlock : cCarbon, [&](const V3& p) { return p - V3{p.x, 0.22, 0.66}; });
        }
        // dash end caps (fan over the profile)
        for (int sd = -1; sd <= 1; sd += 2) {
            double x = sd * 0.80;
            std::vector<V3> a, b, c, loop;
            profile(x, a, 0); profile(x, b, 1); profile(x, c, 2);
            loop.insert(loop.end(), a.begin(), a.end());
            loop.insert(loop.end(), b.begin() + 1, b.end());
            loop.insert(loop.end(), c.begin(), c.end());
            V3 ctr{x, 0.22, 0.62};
            uint32_t base = (uint32_t)carbon.v.size();
            V3 nn{(double)sd, 0, 0};
            carbon.v.push_back(MkV(ctr, nn, ctr.z, ctr.y, cCarbon));
            for (auto& p : loop) carbon.v.push_back(MkV(p, nn, p.z, p.y, cCarbon));
            for (uint32_t k = 0; k + 1 < loop.size(); k++) carbon.i.insert(carbon.i.end(), {base, base + 1 + k, base + 2 + k});
        }
    }

    // ---------------- dash display (Bosch-style) + camera screen housings ----------------
    auto atlasUV = [](float x0, float y0, float x1, float y1, double u, double v) { return std::pair<double, double>{(x0 + u * (x1 - x0)) / 1024.0, (y0 + v * (y1 - y0)) / 512.0}; };
    {
        // driver display: faces the eye
        V3 C{E.x, 0.305, 0.335};
        dduC_ = C; eye_ = E;
        V3 toE = Norm(E - C);
        V3 Zl = -toE;                                    // local +Z away from the driver
        V3 Xl = Norm(Cross(V3{0, 1, 0}, Zl)); V3 Yl = Cross(Zl, Xl);
        M4 F = Basis(Xl, Yl, Zl, C);
        RoundBox(ddu, F, {0.103, 0.072, 0.019}, 0.012, 2, cBlackPlastic);
        // mount to the column
        RoundBox(ddu, M4::Translate(0, -0.06f, 0.04f) * F, {0.05, 0.02, 0.03}, 0.008, 1, cBlackPlastic);
        // screen quad (atlas UVs)
        double w = 0.084, h = 0.0525;
        uint32_t base = (uint32_t)dduScr.v.size();
        for (int j = 0; j <= 1; j++) for (int i = 0; i <= 1; i++) {
            auto uv = atlasUV(kDashX0, kDashY0, kDashX1, kDashY1, i, j);
            V3 p = XfP(F, {(i ? w : -w), (j ? -h : h), -0.0195});
            dduScr.v.push_back(MkV(p, -Zl, uv.first, uv.second, 0xFFFFFFFF, 0.3f));
        }
        dduScr.i.insert(dduScr.i.end(), {base, base + 1, base + 3, base, base + 3, base + 2});
        // binnacle stalk for the virtual dash offset: unit height (y 0..1), scaled at draw time
        MeshCPU st;
        RoundBox(st, M4::Translate(0, 0.5f, 0), {0.04, 0.5, 0.022}, 0.006, 1, cBlackPlastic);
        stalkMesh_ = r.CreateMesh(st);
        stalkBase_ = C + Yl * (-0.06) + Zl * 0.02;
    }
    M4 camF;
    {
        V3 C{-0.09, 0.312, 0.355};
        V3 toE = Norm(E - C);
        V3 Zl = -toE;
        V3 Xl = Norm(Cross(V3{0, 1, 0}, Zl)); V3 Yl = Cross(Zl, Xl);
        camF = Basis(Xl, Yl, Zl, C);
        RoundBox(satin, camF, {0.118, 0.076, 0.02}, 0.012, 2, cBlackPlastic);
        RoundBox(satin, M4::Translate(0, -0.05f, 0.05f) * camF, {0.04, 0.03, 0.04}, 0.008, 1, cBlackPlastic);
        double w = 0.106, h = w / camAspect_;
        MeshCPU q;
        uint32_t base = 0;
        for (int j = 0; j <= 1; j++) for (int i = 0; i <= 1; i++) {
            V3 p = XfP(camF, {(i ? w : -w), (j ? -h : h), -0.0205});
            q.v.push_back(MkV(p, -Zl, i, j, 0xFFFFFFFF));
        }
        q.i = {base, base + 1, base + 3, base, base + 3, base + 2};
        mirrorMesh_[0] = r.CreateMesh(q);
        mirrorLocal_[0].camera = true; mirrorLocal_[0].enabled = true;
        mirrorLocal_[0].pos = {0, 0.865, -1.32};
        mirrorLocal_[0].fwd = Norm(V3{0, -0.13, -1});
        mirrorLocal_[0].up = {0, 1, 0};
        mirrorLocal_[0].vfovDeg = 36;
    }

    // ---------------- steering column, damper, pedals ----------------
    V3 hub{E.x, E.y - 0.34, E.z + 0.47};
    wheelLocal_ = M4::FromRT(Quat::AxisAngle({1, 0, 0}, 20 * kDeg), hub);
    {
        V3 ax = XfN(wheelLocal_, {0, 0, 1});            // column axis (toward the dash, forward-down)
        V3 c0 = hub + ax * 0.065, c1 = hub + ax * 0.78;
        TubePath(satin, {c0, c1}, 0.028, 14, cSatin, 0.05, true);
        // shroud where the column enters the dash
        Lathe(satin, AxisFrame(hub + ax * 0.16, ax), CylProf(0.045, 0.11, 0.01), 18, cBlackPlastic);
        // gold anodised steering damper body + collar (as in the reference)
        Lathe(metal, AxisFrame(hub + ax * 0.085, ax), CylProf(0.040, 0.07, 0.006), 24, cGold);
        Lathe(metal, AxisFrame(hub + ax * 0.075, ax), CylProf(0.033, 0.012, 0.002), 18, cAlu);
        // paddle-shift wiring loom down the column
        TubePath(satin, {hub + ax * 0.10 + V3{0.035, 0.02, 0}, hub + ax * 0.30 + V3{0.04, -0.01, 0}, hub + ax * 0.55 + V3{0.03, -0.05, 0}}, 0.006, 6, cBlackPlastic, 0.1);
        // pedal box + pedals (two-pedal GT3: throttle + brake) + footrest
        RoundBox(satin, M4::Translate((float)E.x, -0.18f, 0.90f), {0.20, 0.11, 0.05}, 0.01, 1, cSatin);
        RoundBox(metal, RotFrame(Quat::AxisAngle({1, 0, 0}, -28 * kDeg), {E.x - 0.035, -0.12, 0.80}), {0.055, 0.075, 0.008}, 0.006, 1, cAlu);
        RoundBox(metal, RotFrame(Quat::AxisAngle({1, 0, 0}, -32 * kDeg), {E.x + 0.11, -0.13, 0.82}), {0.035, 0.085, 0.007}, 0.005, 1, cAlu);
        TubePath(metal, {{E.x - 0.035, -0.10, 0.82}, {E.x - 0.035, -0.02, 0.88}}, 0.01, 8, cAlu);
        TubePath(metal, {{E.x + 0.11, -0.09, 0.84}, {E.x + 0.11, 0.0, 0.89}}, 0.008, 8, cAlu);
        RoundBox(metal, RotFrame(Quat::AxisAngle({1, 0, 0}, -40 * kDeg), {E.x - 0.20, -0.20, 0.78}), {0.05, 0.09, 0.006}, 0.005, 1, cAlu);
    }

    // ---------------- centre console + switch panel ----------------
    {
        // console body from the dash face down to the tunnel
        PatchF(carbon, 10, 8, [&](double u, double v) {
            double x = Lerp1(-0.12, 0.18, u);
            double z = Lerp1(0.48, 0.12, v), y = Lerp1(0.12, -0.02, v) + 0.015 * std::sin(kPi * u);
            return V3{x, y, z};
        }, cCarbon, Dir({0, 1, -0.3}));
        for (int sd = -1; sd <= 1; sd += 2) {
            double x = sd < 0 ? -0.12 : 0.18;
            Quad4(carbon, {x, kFloorY + 0.10, 0.12}, {x, kFloorY + 0.10, 0.50}, {x, 0.12, 0.48}, {x, -0.02, 0.12}, 4, 4, cCarbon, Dir({(double)sd, 0, 0}));
        }
        // switch panel plate, facing the eye
        V3 C{0.03, 0.055, 0.30};
        V3 Zl = -Norm(E - C);
        V3 Xl = Norm(Cross(V3{0, 1, 0.4}, Zl)); V3 Yl = Cross(Zl, Xl);
        M4 F = Basis(Xl, Yl, Zl, C);
        RoundBox(carbon, F, {0.088, 0.112, 0.009}, 0.006, 1, cCarbon);
        // 4 x 5 rubber caps, tops = backlit legends from the atlas
        for (int row = 0; row < 5; row++) for (int col = 0; col < 4; col++) {
            double x = -0.0555 + col * 0.037, y = 0.074 - row * 0.037;
            RoundBox(satin, M4::Translate((float)x, (float)y, -0.013f) * F, {0.015, 0.015, 0.005}, 0.004, 1, cBlackPlastic);
            uint32_t base = (uint32_t)screen.v.size();
            float cx0 = kPanelX0 + col * 64.f, cy0 = kPanelY0 + row * 64.f;
            for (int j = 0; j <= 1; j++) for (int i = 0; i <= 1; i++) {
                auto uv = atlasUV(cx0, cy0, cx0 + 64, cy0 + 64, i, j);
                V3 p = XfP(F, {x + (i ? 0.0125 : -0.0125), y + (j ? -0.0125 : 0.0125), -0.0182});
                screen.v.push_back(MkV(p, -Zl, uv.first, uv.second, 0xFFFFFFFF, 0.15f));
            }
            screen.i.insert(screen.i.end(), {base, base + 1, base + 3, base, base + 3, base + 2});
        }
        // red fire-system pull handle next to the panel
        Lathe(metal, AxisFrame(XfP(F, {0.075, -0.135, -0.005}), -Zl), CylProf(0.014, 0.018, 0.003), 14, cRed);
        // fire extinguisher bottle on the passenger floor
        Lathe(metal, AxisFrame({0.42, kFloorY + 0.085, -0.55}, {0, 0, 1}), {{0, 0}, {0.07, 0}, {0.08, 0.02}, {0.08, 0.40}, {0.06, 0.45}, {0.025, 0.47}, {0.025, 0.52}, {0, 0.52}}, 20, cRed);
    }

    // ---------------- seat, harness, window net ----------------
    {
        V3 S0{E.x, -0.21, -0.74}, S1{E.x, 0.70, -0.50};
        V3 up = Norm(S1 - S0), fwd = Norm(Cross({1, 0, 0}, up));   // forward-ish
        if (fwd.z < 0) fwd = -fwd;
        auto wAt = [](double t) { return t < 0.55 ? Lerp1(0.235, 0.255, t / 0.55) : (t < 0.72 ? Lerp1(0.255, 0.185, (t - 0.55) / 0.17) : Lerp1(0.185, 0.160, (t - 0.72) / 0.28)); };
        auto dAt = [](double t) {
            double d = 0.15 - 0.06 * Smoothstep(0.1, 0.35, t) + 0.05 * Smoothstep(0.35, 0.55, t) - 0.08 * Smoothstep(0.58, 0.70, t) + 0.16 * Smoothstep(0.72, 0.85, t);
            return d;
        };
        const int NT = 22, NP = 14;
        std::vector<V3> P;
        for (int j = 0; j <= NT; j++) {
            double t = (double)j / NT;
            V3 o = Lerp3(S0, S1, t);
            double w = wAt(t), d = dAt(t), pad = 0.035 + 0.06 * Smoothstep(0.75, 0.85, t) * 0.0;
            for (int i = 0; i <= NP; i++) {
                double a = -1 + 2.0 * i / NP;   // -1 left wing tip .. 1 right wing tip
                double side = a < 0 ? -1 : 1, aa = std::fabs(a);
                double lat, f;
                if (aa > 0.55) { double k = (aa - 0.55) / 0.45; lat = w; f = Lerp1(0.04, d, k); }
                else { double k = aa / 0.55; lat = w * (0.55 * k + 0.45 * std::sin(k * kPi / 2)); f = 0.04 * std::pow(k, 4) - 0.02 * (1 - k * k); }
                (void)pad;
                P.push_back(o + V3{side * lat, 0, 0} + fwd * f);
            }
        }
        Grid(fabric, P, NP, NT, cSeat, [&](const V3& p) { V3 o = S0 + up * Dot(p - S0, up); return (o + fwd * 0.3) - p; });
        // wing tip rolls (thick rounded edges)
        for (int sd = -1; sd <= 1; sd += 2) {
            std::vector<V3> edge;
            for (int j = 0; j <= NT; j += 2) { double t = (double)j / NT; edge.push_back(Lerp3(S0, S1, t) + V3{sd * wAt(t), 0, 0} + fwd * dAt(t)); }
            TubePath(fabric, edge, 0.022, 8, cSeat, 0.05, true);
        }
        // headrest padding behind the head
        RoundBox(fabric, Basis({1, 0, 0}, up, fwd, Lerp3(S0, S1, 0.86) + fwd * 0.05), {0.12, 0.10, 0.045}, 0.035, 2, cSeat);
        // cushion with thigh bolsters
        PatchF(fabric, 12, 10, [&](double u, double v) {
            double xl = Lerp1(-0.24, 0.24, u), z = Lerp1(-0.76, -0.22, v);
            double y = -0.225 + 0.11 * Smoothstep(0.13, 0.23, std::fabs(xl)) + 0.04 * Smoothstep(-0.40, -0.22, z) + 0.01 * v;
            return V3{E.x + xl, y, z};
        }, cSeat, Dir({0, 1, 0}));
        // harness: shoulder straps over the backrest, lap belts, buckle
        for (int sd = -1; sd <= 1; sd += 2) {
            std::vector<V3> pts, nrm;
            for (int k = 0; k <= 8; k++) {
                double t = Lerp1(0.70, 0.12, k / 8.0);
                double lat = sd * Lerp1(0.075, 0.10, k / 8.0);
                double a = std::fabs(lat) / wAt(t) / 0.55;
                double f = 0.04 * std::pow(std::min(a, 1.0), 4) - 0.02 * (1 - a * a);
                pts.push_back(Lerp3(S0, S1, t) + V3{lat, 0, 0} + fwd * (f + 0.012));
                nrm.push_back(fwd);
            }
            // over the top of the seat to the rear bar
            pts.insert(pts.begin(), Lerp3(S0, S1, 0.72) + V3{sd * 0.07, 0, 0} - fwd * 0.05 + up * 0.02);
            nrm.insert(nrm.begin(), up);
            Ribbon(fabric, pts, nrm, 0.075, cRed);
            // lap belt from the seat side to the buckle
            std::vector<V3> lp = {{E.x + sd * 0.235, -0.12, -0.66}, {E.x + sd * 0.20, -0.14, -0.58}, {E.x + sd * 0.12, -0.16, -0.50}, {E.x + sd * 0.04, -0.165, -0.46}};
            Ribbon(fabric, lp, {{(double)sd, 0.6, 0.3}, {0.3 * sd, 1, 0.2}, {0, 1, 0.1}, {0, 1, 0}}, 0.075, cRed);
        }
        Ribbon(fabric, {{E.x, -0.20, -0.30}, {E.x, -0.18, -0.38}, {E.x, -0.165, -0.45}}, {{0, 1, 0.2}, {0, 1, 0}, {0, 1, 0}}, 0.05, cRed);
        Lathe(metal, AxisFrame({E.x, -0.17, -0.455}, {0, 1, 0}), CylProf(0.042, 0.014, 0.004), 20, cAlu);
        // window net on the driver door: black strap + red latch at the A-pillar cage tube
        Ribbon(fabric, {{-0.70, 0.36, 0.56}, {-0.71, 0.30, 0.40}, {-0.72, 0.26, 0.20}, {-0.73, 0.25, 0.00}},
               {{1, 0, 0}, {1, 0, 0}, {1, 0, 0}, {1, 0, 0}}, 0.05, Srgb(0.05, 0.05, 0.05));
        Lathe(metal, AxisFrame({-0.66, 0.37, 0.60}, {0, 0.3, -1}), CylProf(0.016, 0.05, 0.004), 14, cRed);
        RoundBox(fabric, RotFrame(Quat::AxisAngle({0, 0, 1}, 0.4), {-0.665, 0.33, 0.56}), {0.012, 0.035, 0.004}, 0.003, 1, cRed);
    }

    // ---------------- roll cage ----------------
    {
        const double rT = 0.0225; const int sides = 12;
        for (int sd = -1; sd <= 1; sd += 2) {
            // A-pillar bar: floor -> up the pillar -> header
            V3 a0{sd * 0.69, kFloorY, 0.74}, a1{sd * 0.69, 0.30, 0.70}, a2{sd * 0.615, 0.712, 0.07};
            TubePath(satin, {a0, a1, a2, {sd * 0.30, 0.722, 0.05}}, rT, sides, cCage, 0.12);
            // roof side bar back to the main hoop
            TubePath(satin, {a2, {sd * 0.635, 0.728, -0.93}}, rT, sides, cCage, 0.1);
            // door bars (X)
            TubePath(satin, {{sd * 0.70, -0.02, 0.66}, {sd * 0.715, 0.20, -0.20}, {sd * 0.70, 0.30, -0.93}}, rT, sides, cCage, 0.25);
            TubePath(satin, {{sd * 0.70, 0.27, 0.66}, {sd * 0.715, 0.12, -0.15}, {sd * 0.70, -0.05, -0.93}}, rT, sides, cCage, 0.25);
            // gussets near the pillar joint
            TubePath(satin, {{sd * 0.69, 0.25, 0.70}, {sd * 0.70, 0.30, 0.55}}, 0.012, 8, cCage);
        }
        TubePath(satin, {{-0.30, 0.722, 0.05}, {0.30, 0.722, 0.05}}, rT, sides, cCage, 0.1);
        // main hoop
        TubePath(satin, {{-0.70, kFloorY, -0.95}, {-0.70, 0.42, -0.95}, {-0.635, 0.728, -0.93}, {0.635, 0.728, -0.93}, {0.70, 0.42, -0.95}, {0.70, kFloorY, -0.95}}, rT, sides, cCage, 0.14);
        TubePath(satin, {{-0.69, kFloorY + 0.05, -0.95}, {0.66, 0.70, -0.94}}, rT, sides, cCage);
        // roof diagonal
        TubePath(satin, {{-0.60, 0.728, 0.02}, {0.62, 0.728, -0.92}}, rT, sides, cCage);
        // harness bar behind the seat
        TubePath(satin, {{-0.69, 0.42, -0.95}, {0.69, 0.42, -0.95}}, rT * 0.9, sides, cCage);
        // foam padding on the tubes near the head (driver side)
        TubePath(fabric, {{-0.675, 0.40, 0.66}, {-0.62, 0.69, 0.11}}, 0.042, 14, cFoam, 0.05, true);
        TubePath(fabric, {{-0.617, 0.712, 0.0}, {-0.632, 0.726, -0.75}}, 0.040, 14, cFoam, 0.05, true);
        TubePath(fabric, {{-0.712, 0.215, 0.20}, {-0.712, 0.17, -0.45}}, 0.036, 14, cFoam, 0.05, true);
    }

    // ---------------- exterior: bonnet + wings, cowl, wipers, vents, door skins, mirrors ----------------
    {
        const int NX = 56, NZ = 52;
        std::vector<V3> P;
        for (int j = 0; j <= NZ; j++) for (int i = 0; i <= NX; i++) {
            double x = -1.0 + 2.0 * i / NX, z = 0.90 + (2.62 - 0.90) * std::pow((double)j / NZ, 1.15);
            P.push_back({x, BodyH(x, z), z});
        }
        Grid(paint, P, NX, NZ, cPaint, Dir({0, 1, 0}));
        // louvre pockets: dark inserts lying on the surface under the slats
        for (int sd = -1; sd <= 1; sd += 2) {
            auto pocket = [&](double x0, double x1, double z0, double z1) {
                PatchF(trim, 8, 6, [&](double u, double v) {
                    double x = Lerp1(x0, x1, u), z = Lerp1(z0, z1, v);
                    return V3{x, BodyH(x, z) + 0.0025, z};
                }, Srgb(0.02, 0.02, 0.022), Dir({0, 1, 0}));
            };
            pocket(sd < 0 ? -0.64 : 0.38, sd < 0 ? -0.38 : 0.64, 1.92, 2.26);
            pocket(sd < 0 ? -0.93 : 0.70, sd < 0 ? -0.70 : 0.93, 1.12, 1.38);
        }
        // nose drop and wing sides (for the mirrors)
        PatchF(paint, NX, 4, [&](double u, double v) {
            double x = -1.0 + 2.0 * u, z = 2.62 + 0.05 * v;
            return V3{x, Lerp1(BodyH(x, 2.62), -0.25, v), z};
        }, cPaint, Dir({0, 0, 1}));
        for (int sd = -1; sd <= 1; sd += 2)
            PatchF(paint, 24, 4, [&](double u, double v) {
                double z = Lerp1(0.90, 2.62, u), x = sd * 1.0;
                return V3{x + sd * 0.01 * v, Lerp1(BodyH(x, z), -0.25, v), z};
            }, cPaint, Dir({(double)sd, 0, 0}));
        // louvre slats (trim): bonnet vents + wing-top vents
        auto slats = [&](double x0, double x1, double z0, double z1, int n) {
            for (int k = 0; k < n; k++) {
                double z = Lerp1(z0, z1, (k + 0.5) / n);
                const int NS = 8;
                std::vector<V3> Q;
                for (int a = 0; a <= 1; a++) for (int i = 0; i <= NS; i++) {
                    double x = Lerp1(x0, x1, (double)i / NS);
                    double y = BodyH(x, z);
                    Q.push_back(a ? V3{x, y + 0.012, z + 0.010} : V3{x, y + 0.003, z - 0.008});
                }
                Grid(trim, Q, NS, 1, cTrim, Dir({0, 1, 0.5}));
            }
        };
        for (int sd = -1; sd <= 1; sd += 2) {
            slats(sd < 0 ? -0.64 : 0.38, sd < 0 ? -0.38 : 0.64, 1.92, 2.26, 11);
            slats(sd < 0 ? -0.93 : 0.70, sd < 0 ? -0.70 : 0.93, 1.12, 1.38, 9);
        }
        // cowl panel (black, between the glass base and the bonnet), with a raised lip at the glass
        PatchF(trim, 28, 4, [&](double u, double v) {
            double s = -1.04 + 2.08 * u;
            V3 g = Windscreen(s, 0.0);
            double z = Lerp1(g.z - 0.005, 0.95, v);
            double y = Lerp1(g.y + 0.004, BodyH(g.x, 0.95) + 0.003, v) + 0.006 * std::sin(kPi * v);
            return V3{g.x, y, z};
        }, cTrim, Dir({0, 1, 0}));
        // single pantograph wiper parked along the base: arm + blade (rubber edge)
        {
            V3 piv{0.40, 0.352, 0.915};
            std::vector<V3> arm;
            for (int k = 0; k <= 10; k++) {
                double s = Lerp1(0.50, -0.66, k / 10.0);
                V3 g = Windscreen(s, 0.035);
                arm.push_back(g + WsOut() * 0.018);
            }
            TubePath(trim, {piv, arm[1], arm[5], arm[10]}, 0.0045, 6, cTrim, 0.04);
            std::vector<V3> blade, bn;
            for (int k = 0; k <= 12; k++) { double s = Lerp1(0.48, -0.68, k / 12.0); blade.push_back(Windscreen(s, 0.06) + WsOut() * 0.006); bn.push_back(WsOut()); }
            Ribbon(trim, blade, bn, 0.016, cTrim);
            Lathe(trim, AxisFrame(piv - V3{0, 0.01, 0}, {0, 1, 0}), CylProf(0.018, 0.02, 0.004), 12, cTrim);
        }
        // outer A-pillar skins (painted)
        for (int sd = -1; sd <= 1; sd += 2) {
            const int NT = 12, NP = 5;
            std::vector<V3> P2;
            V3 nSo = Norm(V3{(double)sd, 0.30, 0});
            for (int j = 0; j <= NT; j++) {
                double t = -0.05 + 1.10 * j / NT;
                V3 L = Windscreen(sd, t);
                V3 Ld = Norm(Windscreen(sd, t + 0.01) - Windscreen(sd, t - 0.01));
                V3 Wd = Norm(Windscreen(sd * 0.9, t) - L);
                V3 Sb = Norm(Cross(nSo, Ld)); if (Sb.z > 0) Sb = -Sb;
                V3 p0 = L + Wd * 0.012 + WsOut() * 0.004, p2 = L + Sb * 0.03 + nSo * 0.004;
                V3 ctrl = L + Norm(WsOut() + nSo) * 0.03;
                for (int i = 0; i <= NP; i++) { double u = (double)i / NP; P2.push_back(p0 * ((1 - u) * (1 - u)) + ctrl * (2 * u * (1 - u)) + p2 * (u * u)); }
            }
            Grid(trim, P2, NP, NT, cTrim, [&](const V3& p) { return p - V3{0, 0.4, 0.0}; });
            // door outer skin + rear quarter with the GT3 rear arch flare
            PatchF(paint, 30, 8, [&](double u, double v) {
                double z = Lerp1(1.02, -2.30, u), y = Lerp1(-0.24, BeltY(std::max(z, -0.85)) + 0.005, v);
                double bulge = 0.02 * (1 - std::pow((y - 0.10) / 0.35, 2));
                double rf = 0.11 * std::exp(-std::pow((z - cp.RearAxleZ()) / 0.55, 2)) * Smoothstep(-0.30, 0.10, y) * (1 - Smoothstep(0.30, 0.42, y));
                double ff = 0.06 * std::exp(-std::pow((z - FA) / 0.5, 2));
                double tuck = 0.035 * Smoothstep(0.20, 0.40, y);   // skin tucks in toward the belt line
                return V3{sd * (0.885 + bulge + rf + ff - tuck), y, z};
            }, cPaint, Dir({(double)sd, 0, 0}));
            // belt-line seal between the outer skin and the glass (black rubber)
            PatchF(trim, 20, 2, [&](double u, double v) {
                double z = Lerp1(0.86, -0.84, u), yb = BeltY(z);
                double x = Lerp1(0.855, SideX(yb) - 0.004, v);
                return V3{sd * x, yb + 0.004 + 0.006 * std::sin(kPi * v), z};
            }, cTrim, Dir({0, 1, 0}));
            // C-pillar / rear quarter above the belt behind the door glass
            PatchF(paint, 8, 6, [&](double u, double v) {
                double z = Lerp1(-0.80, -1.75, u);
                double ytop = Lerp1(0.76, 0.52, Smoothstep(-0.85, -1.75, z));
                double y = Lerp1(BeltY(-0.85), ytop, v);
                double x = Lerp1(0.855, SideX(std::min(y, 0.76)) - 0.02, v);
                return V3{sd * x, y, z};
            }, cPaint, Dir({(double)sd, 0.3, 0}));
        }
    }
    // door mirrors: housing + arm (trim), glass (mirror slots 1 = left, 2 = right)
    for (int sd = -1; sd <= 1; sd += 2) {
        V3 C{sd * 1.035, 0.455, 0.555};
        V3 d = Norm(C - E);
        double rdx = sd < 0 ? 0.028 : 0.05;   // aim: slightly outboard, a sliver of the flank on the inboard edge
        V3 rd = Norm(V3{sd * rdx, -0.008, -1.0});
        V3 n = Norm(rd - d);                             // glass normal, facing the driver
        V3 upg = Norm(V3{0, 1, 0} - n * n.y);
        V3 rightg = Norm(Cross(upg, -n));                // right as the driver sees it
        double w = 0.192, h = 0.098;
        // housing: rounded box behind the glass (local Z = -n, away from the driver)
        M4 F = Basis(rightg, upg, -n, C + (-n) * 0.052);
        RoundBox(mirh, F, {w * 0.5 + 0.018, h * 0.5 + 0.016, 0.046}, 0.028, 2, cTrim);
        // rim around the recessed glass
        RoundBox(mirh, M4::Translate(0, (float)(h * 0.5 + 0.009), -0.048f) * F, {w * 0.5 + 0.017, 0.008, 0.012}, 0.006, 1, cTrim);
        RoundBox(mirh, M4::Translate(0, (float)(-h * 0.5 - 0.009), -0.048f) * F, {w * 0.5 + 0.017, 0.008, 0.012}, 0.006, 1, cTrim);
        RoundBox(mirh, M4::Translate((float)(w * 0.5 + 0.009), 0, -0.048f) * F, {0.008, h * 0.5 + 0.01, 0.012}, 0.006, 1, cTrim);
        RoundBox(mirh, M4::Translate((float)(-w * 0.5 - 0.009), 0, -0.048f) * F, {0.008, h * 0.5 + 0.01, 0.012}, 0.006, 1, cTrim);
        // arm to the door
        V3 armIn{sd * 0.875, 0.395, 0.66};
        TubePath(mirh, {armIn, C + (-n) * 0.06 - rightg * (sd * 0.0) + V3{-sd * 0.05, -0.04, 0}}, 0.016, 10, cTrim, 0.05, true);
        RoundBox(mirh, M4::Translate((float)(sd * 0.885), 0.39f, 0.68f), {0.03, 0.03, 0.06}, 0.012, 1, cTrim);
        // glass: rounded rectangle
        MeshCPU q;
        std::vector<V2> poly;
        const double rc = 0.022;
        for (int c = 0; c < 4; c++) {
            double cx = (c == 0 || c == 3) ? w / 2 - rc : -w / 2 + rc, cy = (c < 2) ? h / 2 - rc : -h / 2 + rc;
            double a0 = c * kPi / 2;
            for (int k = 0; k <= 4; k++) { double a = a0 + k * kPi / 8; poly.push_back({cx + rc * std::cos(a), cy + rc * std::sin(a)}); }
        }
        std::vector<int> tri = Triangulate(poly);
        for (auto& p : poly) {
            V3 wp = C + rightg * p.x + upg * p.y;
            q.v.push_back(MkV(wp, n, 0.5 + p.x / w, 0.5 - p.y / h, 0xFFFFFFFF));
        }
        for (int k : tri) q.i.push_back((uint32_t)k);
        int k = sd < 0 ? 1 : 2;
        mirrorMesh_[k] = r.CreateMesh(q);
        mirC_[k] = C; mirN0_[k] = n; mirRd_[k] = rd;
        mirrorLocal_[k].bl = C - rightg * (w / 2) - upg * (h / 2);
        mirrorLocal_[k].br = C + rightg * (w / 2) - upg * (h / 2);
        mirrorLocal_[k].tl = C - rightg * (w / 2) + upg * (h / 2);
        mirrorLocal_[k].enabled = true;
    }

    // ---------------- rear: deck lid, tail panel, rear window, swan-neck wing (seen in the mirrors / rear camera) ----------------
    {
        const double zDeck0 = -1.74, zDeck1 = -2.44;
        auto deckH = [&](double x, double z) {
            double t = Clamp((zDeck0 - z) / (zDeck0 - zDeck1), 0.0, 1.0), ax = std::fabs(x);
            double y = 0.535 - 0.045 * t - 0.03 * t * t;
            y += 0.02 * (1 - std::min(1.0, (x / 0.9) * (x / 0.9)));
            // rear arches: the deck rolls over the wide rear wings
            double ez = (z - cp.RearAxleZ()) / 0.55;
            y -= 0.10 * Smoothstep(0.55, 0.98, ax) * (1 - 0.6 * std::exp(-ez * ez));
            return y;
        };
        const int NX = 30, NZ = 12;
        std::vector<V3> P;
        for (int j = 0; j <= NZ; j++) for (int i = 0; i <= NX; i++) {
            double x = -0.98 + 1.96 * i / NX, z = Lerp1(zDeck0 + 0.02, zDeck1, (double)j / NZ);
            P.push_back({x, deckH(x, z), z});
        }
        Grid(paint, P, NX, NZ, cPaint, Dir({0, 1, 0}));
        // tail panel down to the diffuser
        PatchF(paint, NX, 3, [&](double u, double v) {
            double x = -0.98 + 1.96 * u;
            return V3{x, Lerp1(deckH(x, zDeck1), -0.20, v), zDeck1 - 0.03 * v};
        }, cPaint, Dir({0, 0, -1}));
        // rear quarter tops: close the gap between the flank skins and the deck edge
        for (int sd = -1; sd <= 1; sd += 2)
            PatchF(paint, 16, 3, [&](double u, double v) {
                double z = Lerp1(-1.70, zDeck1, u);
                double xo = 0.885 + 0.11 * std::exp(-std::pow((z - cp.RearAxleZ()) / 0.55, 2));
                double x = Lerp1(xo, 0.97, v);
                return V3{sd * x, Lerp1(BeltY(-0.85) - 0.01, deckH(sd * 0.97, z), v), z};
            }, cPaint, Dir({(double)sd, 0.6, 0}));
        // rear window (dark tinted, in the trim group so it shows in the camera / mirrors)
        PatchF(trim, 10, 4, [&](double u, double v) {
            double x = Lerp1(-0.62, 0.62, u) * Lerp1(1.0, 0.92, v);
            double z = Lerp1(-0.86, zDeck0 + 0.02, v);
            double y = Lerp1(0.745, deckH(x, zDeck0 + 0.02) + 0.004, v) - 0.03 * std::sin(kPi * v) * 0.3;
            return V3{x, y, z};
        }, Srgb(0.03, 0.035, 0.04), Dir({0, 1, -0.6}));
        // swan-neck rear wing: main plane + flap, end plates, two pylons from the deck over the top of the plane
        const double wy = 0.95, wz0 = -2.20, wz1 = -2.50, span = 0.90;
        auto aero = [&](double zc0, double zc1, double y0, double y1, double thick) {
            for (int side = 0; side < 2; side++)
                PatchF(trim, 20, 4, [&, side](double u, double v) {
                    double x = Lerp1(-span, span, u);
                    double z = Lerp1(zc0, zc1, v), y = Lerp1(y0, y1, v) + (side ? 1 : -1) * thick * std::sin(kPi * std::sqrt(v)) * 0.5;
                    return V3{x, y, z};
                }, cTrim, Dir({0, side ? 1.0 : -1.0, 0}));
        };
        aero(wz0, wz0 - 0.24, wy, wy + 0.035, 0.030);                 // main plane
        aero(wz0 - 0.21, wz1, wy + 0.055, wy + 0.13, 0.016);           // gurney-style flap
        for (int sd = -1; sd <= 1; sd += 2) {
            // end plate
            RoundBox(trim, M4::Translate((float)(sd * (span + 0.01)), (float)(wy - 0.02), (float)((wz0 + wz1) * 0.5 - 0.02)), {0.006, 0.16, 0.24}, 0.004, 1, cTrim);
            // swan-neck pylon: rises from the deck behind the plane and hooks over its top surface
            double px = sd * 0.34, zb = -2.30;
            std::vector<V3> path = {{px, deckH(px, zb) - 0.01, zb}, {px, wy - 0.10, -2.38}, {px, wy + 0.10, -2.30}, {px, wy + 0.06, -2.22}};
            TubePath(trim, path, 0.014, 8, cTrim, 0.06, true);
        }
    }

    // ---------------- bake AO + sky visibility, upload ----------------
    {
        AoBaker bk;
        for (int g = 0; g < G_COUNT; g++) if (g != G_GLASS && g != G_SCREEN && g != G_DDUSCREEN) bk.Add(G[g]);
        bk.Build(0.05);
        std::vector<MeshCPU*> rec;
        for (int g = 0; g < G_COUNT; g++) if (g != G_GLASS) rec.push_back(&G[g]);
        BakeAO(bk, rec, 48, 0.30f, 4.0f, true);
    }
    tris_ = 0;
    FILE* lg = getenv("APEX_COCKPIT_LOG") ? fopen("cockpit_log.txt", "w") : nullptr;
    for (int g = 0; g < G_COUNT; g++) {
        if (lg) {
            F3 mn{1e9f, 1e9f, 1e9f}, mx{-1e9f, -1e9f, -1e9f}; int bad = 0;
            for (auto& v : G[g].v) {
                if (!std::isfinite(v.p.x) || !std::isfinite(v.p.y) || !std::isfinite(v.p.z) || !std::isfinite(v.n.x)) bad++;
                mn.x = std::min(mn.x, v.p.x); mn.y = std::min(mn.y, v.p.y); mn.z = std::min(mn.z, v.p.z);
                mx.x = std::max(mx.x, v.p.x); mx.y = std::max(mx.y, v.p.y); mx.z = std::max(mx.z, v.p.z);
            }
            fprintf(lg, "group %d: %zu verts %zu tris bad %d  min %.3f %.3f %.3f max %.3f %.3f %.3f\n", g, G[g].v.size(), G[g].i.size() / 3, bad, mn.x, mn.y, mn.z, mx.x, mx.y, mx.z);
        }
        if (G[g].i.empty()) continue;
        mesh_[g] = r.CreateMesh(G[g]);
        tris_ += (int)G[g].i.size() / 3;
    }

    // ---------------- steering wheel (local: XY = wheel plane, -Z toward the driver) ----------------
    {
        MeshCPU W[W_COUNT];
        const uint32_t cW = Srgb(0.34, 0.34, 0.36), cBtn = Srgb(0.06, 0.06, 0.065), cKnob = Srgb(0.12, 0.12, 0.13), cGrip = Srgb(0.16, 0.16, 0.165);
        std::vector<V2> body = {{0, -0.095}, {0.065, -0.095}, {0.095, -0.083}, {0.112, -0.063}, {0.119, -0.04}, {0.119, 0.05}, {0.113, 0.072}, {0.096, 0.086},
                                {0.062, 0.090}, {0.030, 0.081}, {0, 0.076}, {-0.030, 0.081}, {-0.062, 0.090}, {-0.096, 0.086}, {-0.113, 0.072}, {-0.119, 0.05},
                                {-0.119, -0.04}, {-0.112, -0.063}, {-0.095, -0.083}, {-0.065, -0.095}};
        Extrude(W[W_CARBON], M4::Identity(), body, -0.012, 0.012, 0.004, cW);
        // grips (rubber), slightly toed out at the top
        for (int sd = -1; sd <= 1; sd += 2) {
            M4 g = RotFrame(Quat::AxisAngle({0, 0, 1}, -sd * 5 * kDeg), {sd * 0.134, -0.004, 0.0});
            RoundBox(W[W_GRIP], g, {0.020, 0.074, 0.023}, 0.018, 3, cGrip);
            // finger ridges on the back of the grips
            for (int k = 0; k < 4; k++) RoundBox(W[W_GRIP], M4::Translate(0, (float)(-0.045 + k * 0.026), 0.018f) * g, {0.016, 0.006, 0.008}, 0.005, 1, cGrip);
        }
        // button clusters: black caps with coloured backlit rings (aux < 0 = emissive strength)
        struct Btn { double x, y; uint32_t c; };
        const uint32_t g1 = Srgb(0.25, 0.95, 0.45), b1 = Srgb(0.25, 0.55, 1.0), w1 = Srgb(0.92, 0.92, 0.95), p1 = Srgb(0.70, 0.35, 1.0), r1 = Srgb(1.0, 0.22, 0.15), y1 = Srgb(1.0, 0.72, 0.15), c1 = Srgb(0.2, 0.9, 0.95);
        const Btn btn[] = {{-0.088, 0.062, w1}, {-0.100, 0.036, g1}, {-0.101, 0.010, b1}, {-0.096, -0.016, w1}, {-0.074, 0.044, r1}, {-0.077, 0.018, y1},
                           {0.088, 0.062, b1}, {0.100, 0.036, g1}, {0.101, 0.010, p1}, {0.096, -0.016, c1}, {0.074, 0.044, w1}, {0.077, 0.018, g1},
                           {-0.060, -0.040, g1}, {0.060, -0.040, p1}, {-0.030, 0.062, y1}, {0.030, 0.062, b1}};
        for (const Btn& b : btn) {
            M4 f = AxisFrame({b.x, b.y, -0.0115}, {0, 0, -1});
            Lathe(W[W_PLASTIC], f, CylProf(0.0078, 0.0065, 0.0022), 14, cBtn);
            Lathe(W[W_PLASTIC], f, {{0.0090, 0.0}, {0.0090, 0.0008}, {0.0079, 0.0008}}, 16, b.c, -0.9f);
        }
        // rotary knobs (knurled) with white pointers
        const V2 knobs[] = {{-0.040, -0.070}, {0.040, -0.070}, {0.0, -0.050}, {-0.080, -0.055}, {0.080, -0.055}};
        for (int k = 0; k < 5; k++) {
            double rr = k == 2 ? 0.014 : 0.0115;
            M4 f = AxisFrame({knobs[k].x, knobs[k].y, -0.0115}, {0, 0, -1});
            Lathe(W[W_PLASTIC], f, CylProf(rr * 1.15, 0.004, 0.001), 20, cBtn);
            Lathe(W[W_METAL], M4::Translate(0, 0.004f, 0) * f, CylProf(rr, 0.010, 0.0025), 24, cKnob);
            RoundBox(W[W_PLASTIC], M4::Translate(0, 0.0143f, (float)(rr * 0.55)) * f, {0.0012, 0.0006, rr * 0.4}, 0.0005, 1, w1, -0.6f);
        }
        // screen bezel + screen
        RoundBox(W[W_PLASTIC], M4::Translate(0, 0.040f, -0.0125f), {0.046, 0.022, 0.003}, 0.003, 1, cBtn);
        {
            double w = 0.040, h = 0.018;
            uint32_t b = 0;
            MeshCPU& s = W[W_SCREEN];
            for (int j = 0; j <= 1; j++) for (int i = 0; i <= 1; i++) s.v.push_back(MkV({i ? w : -w, 0.040 + (j ? -h : h), -0.0158}, {0, 0, -1}, i, j, 0xFFFFFFFF, 0.3f));
            s.i = {b, b + 1, b + 3, b, b + 3, b + 2};
        }
        // paddles (anodised alu) behind the wheel: shift (upper) + clutch (lower)
        for (int sd = -1; sd <= 1; sd += 2) {
            RoundBox(W[W_METAL], RotFrame(Quat::AxisAngle({0, 0, 1}, sd * 12 * kDeg), {sd * 0.115, 0.030, 0.021}), {0.065, 0.016, 0.003}, 0.003, 1, Srgb(0.55, 0.56, 0.58));
            RoundBox(W[W_CARBON], RotFrame(Quat::AxisAngle({0, 0, 1}, -sd * 18 * kDeg), {sd * 0.105, -0.040, 0.027}), {0.060, 0.014, 0.003}, 0.003, 1, cW);
        }
        // quick release hub + shift unit housing
        Lathe(W[W_METAL], AxisFrame({0, 0, 0.012}, {0, 0, 1}), CylProf(0.030, 0.035, 0.003), 24, Srgb(0.55, 0.56, 0.58));
        Lathe(W[W_METAL], AxisFrame({0, 0, 0.047}, {0, 0, 1}), CylProf(0.024, 0.018, 0.002), 20, cGold);
        RoundBox(W[W_PLASTIC], M4::Translate(0, 0.0f, 0.03f), {0.075, 0.032, 0.012}, 0.008, 1, cBtn);
        // bake wheel self-AO
        AoBaker bk;
        for (int k = 0; k < W_COUNT; k++) if (k != W_SCREEN) bk.Add(W[k]);
        bk.Build(0.01);
        std::vector<MeshCPU*> rec;
        for (int k = 0; k < W_COUNT; k++) if (k != W_SCREEN) rec.push_back(&W[k]);
        BakeAO(bk, rec, 32, 0.04f, 0.3f, false);
        for (int k = 0; k < W_COUNT; k++) {
            if (W[k].i.empty()) continue;
            for (auto& v : W[k].v) if (v.aux >= 0 && k != W_SCREEN) v.aux = 0.25f;
            wheel_[k] = r.CreateMesh(W[k]);
            tris_ += (int)W[k].i.size() / 3;
            if (lg) fprintf(lg, "wheel %d: %zu verts %zu tris\n", k, W[k].v.size(), W[k].i.size() / 3);
        }
    }
    if (lg) {
        fprintf(lg, "total tris %d, build %.0f ms\n", tris_, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tBuild0).count());
        fclose(lg);
    }
}

static Quat Between(const V3& a, const V3& b) {
    V3 ax = Cross(a, b); double sn = Len(ax), cs = Dot(a, b);
    if (sn < 1e-9) return Quat{};
    double ang = std::atan2(sn, cs);
    Quat q = Quat::AxisAngle(ax, ang);
    if (Len(q.Rot(a) - b) > Len(Quat::AxisAngle(ax, -ang).Rot(a) - b)) q = Quat::AxisAngle(ax, -ang);   // handedness-proof
    return q;
}

V3 Cockpit::MirrorAim(int k) const {
    V3 rd = mirRd_[k];
    if (Len(rd) < 0.5) return rd;
    // trims in azimuth / elevation of the reflected (rearward) direction: + yaw = toward +x (car right), + pitch = up
    double h = std::sqrt(rd.x * rd.x + rd.z * rd.z);
    double el = std::atan2(rd.y, h) + trimPitch_[k] * kDeg;
    double az = std::atan2(rd.x, -rd.z) + trimYaw_[k] * kDeg;
    return Norm(V3{std::cos(el) * std::sin(az), std::sin(el), -std::cos(el) * std::cos(az)});
}

Quat Cockpit::MirrorRot(int k) const {
    if (Len(mirN0_[k]) < 0.5) return Quat{};
    V3 E = eye_ + eyeOff_;
    V3 d = Norm(mirC_[k] - E);                 // eye -> mirror
    V3 n = Norm(MirrorAim(k) - d);             // bisector: reflects d into the aim direction
    return Between(mirN0_[k], n);
}

double Cockpit::LiftFor(double angleBelowDeg) const {
    double tn = std::tan(Clamp(angleBelowDeg, 1.0, 60.0) * kDeg);
    double dy = dduC_.y - eye_.y, dz = dduC_.z - eye_.z;
    return std::max(0.0, (-tn * dz - dy) / (1 - 0.35 * tn));
}

// =================================================================================================
void Cockpit::Draw(Renderer& r, const RenderState& s, const CarParams& cp, const SimStatus& st) {
    (void)st; (void)cp;
    M4 car = M4::FromRT(s.rot, s.pos);
    r.SetCarWorld(car);
    auto mat = [](int id, float rough, float p0 = 0, float p1 = 0) { Material m; m.id = id; m.rough = rough; m.p0 = p0; m.p1 = p1; return m; };
    if (mesh_[G_CARBON] >= 0) r.Draw(mesh_[G_CARBON], car, mat(MAT_CARBON, 0.45f, 0.35f), kFlagsInterior);
    if (mesh_[G_FABRIC] >= 0) r.Draw(mesh_[G_FABRIC], car, mat(MAT_FABRIC, 0.95f), kFlagsInterior);
    if (mesh_[G_SATIN] >= 0) r.Draw(mesh_[G_SATIN], car, mat(MAT_PLASTIC, 0.50f, 0.3f), kFlagsInterior);
    if (mesh_[G_METAL] >= 0) r.Draw(mesh_[G_METAL], car, mat(MAT_METAL, 0.32f), kFlagsInterior);
    if (mesh_[G_PAINT] >= 0) r.Draw(mesh_[G_PAINT], car, mat(MAT_PAINT, 0.32f), DF_CABIN);
    if (mesh_[G_TRIM] >= 0) r.Draw(mesh_[G_TRIM], car, mat(MAT_PLASTIC, 0.55f, 0.5f), DF_CABIN);
    if (mesh_[G_MIRHOUSE] >= 0) r.Draw(mesh_[G_MIRHOUSE], car, mat(MAT_PLASTIC, 0.5f, 0.5f), DF_CABIN | DF_NO_MIRROR);
    if (mesh_[G_SCREEN] >= 0) {
        Material m = mat(MAT_SCREEN, 0.1f); m.emissive = 1.6f; m.p0 = 0; m.p1 = 0; m.p2 = 1; m.p3 = 1;
        r.Draw(mesh_[G_SCREEN], car, m, kFlagsInterior | DF_NO_CAST);
    }
    // driver display (optionally raised into view: virtual dash offset)
    M4 lift = M4::Translate(0, (float)lift_, (float)(-0.35 * lift_));
    if (lift_ > 0.005 && stalkMesh_ >= 0) {
        // raised binnacle: a stalk from inside the dash / column shroud up to the lifted display (nothing floats)
        M4 sc = M4::Identity(); sc.m[1][1] = (float)(lift_ + 0.12);
        V3 b = stalkBase_ + V3{0, -0.12, -0.35 * lift_ * 0.5};
        r.Draw(stalkMesh_, sc * M4::Translate((float)b.x, (float)b.y, (float)b.z) * car, mat(MAT_PLASTIC, 0.5f, 0.3f), kFlagsInterior);
    }
    if (mesh_[G_DDU] >= 0) r.Draw(mesh_[G_DDU], lift * car, mat(MAT_PLASTIC, 0.50f, 0.3f), kFlagsInterior);
    if (mesh_[G_DDUSCREEN] >= 0) {
        Material m = mat(MAT_SCREEN, 0.1f); m.emissive = 1.6f; m.p0 = 0; m.p1 = 0; m.p2 = 1; m.p3 = 1;
        r.Draw(mesh_[G_DDUSCREEN], lift * car, m, kFlagsInterior | DF_NO_CAST);
    }
    // steering wheel
    M4 wheel = M4::FromRT(Quat::AxisAngle({0, 0, 1}, -s.steerWheelDeg * kDeg), {0, 0, 0}) * wheelLocal_ * car;   // the wheel stays on its column (only the display rises)
    if (wheel_[W_CARBON] >= 0) r.Draw(wheel_[W_CARBON], wheel, mat(MAT_CARBON, 0.35f, 0.9f, 1.0f), kFlagsInterior);
    if (wheel_[W_GRIP] >= 0) r.Draw(wheel_[W_GRIP], wheel, mat(MAT_RUBBER, 0.85f), kFlagsInterior);
    if (wheel_[W_PLASTIC] >= 0) r.Draw(wheel_[W_PLASTIC], wheel, mat(MAT_PLASTIC, 0.45f, 0.6f), kFlagsInterior);
    if (wheel_[W_METAL] >= 0) r.Draw(wheel_[W_METAL], wheel, mat(MAT_METAL, 0.35f), kFlagsInterior);
    if (wheel_[W_SCREEN] >= 0) {
        Material m = mat(MAT_SCREEN, 0.1f); m.emissive = 1.6f;
        m.p0 = kWheelX0 / 1024.f; m.p1 = kWheelY0 / 512.f; m.p2 = kWheelX1 / 1024.f; m.p3 = kWheelY1 / 512.f;
        r.Draw(wheel_[W_SCREEN], wheel, m, kFlagsInterior | DF_NO_CAST);
    }
    // glass last (blended)
    if (mesh_[G_GLASS] >= 0) r.Draw(mesh_[G_GLASS], car, mat(MAT_GLASS, 0.05f), DF_CABIN | DF_BLEND | DF_NO_CAST | DF_NO_MIRROR);
    // mirrors: slot 0 = rear-view camera screen, 1/2 = door mirrors
    const Quality& q = r.GetQuality();
    double slotAspect = q.mirrorH > 0 ? (double)q.mirrorW / q.mirrorH : 2.9;
    for (int k = 0; k < 3; k++) {
        if (mirrorMesh_[k] < 0) continue;
        MirrorDef md = mirrorLocal_[k];
        if (md.camera) {
            md.pos = s.pos + s.rot.Rot(mirrorLocal_[k].pos); md.fwd = s.rot.Rot(mirrorLocal_[k].fwd); md.up = s.rot.Rot(mirrorLocal_[k].up);
        } else {
            Quat mq = MirrorRot(k);
            const V3& C = mirC_[k];
            V3 bl = C + mq.Rot(mirrorLocal_[k].bl - C), br = C + mq.Rot(mirrorLocal_[k].br - C), tl = C + mq.Rot(mirrorLocal_[k].tl - C);
            md.bl = s.pos + s.rot.Rot(bl); md.br = s.pos + s.rot.Rot(br); md.tl = s.pos + s.rot.Rot(tl);
            md.convex = 1.55;   // door mirrors are slightly convex: wider view, less aim-sensitive
        }
        r.SetMirror(k, md);
        Material mm; mm.id = MAT_MIRROR; mm.p0 = (float)k;
        if (md.camera) { mm.p1 = 1; mm.p2 = (float)std::min(1.0, camAspect_ / slotAspect); mm.emissive = 1; }
        M4 glass = car;
        if (!md.camera) {   // the glass tilts about its centre with the auto-aim / trim
            const V3& C = mirC_[k];
            glass = M4::Translate((float)-C.x, (float)-C.y, (float)-C.z) * M4::FromRT(MirrorRot(k), C) * car;
        }
        r.Draw(mirrorMesh_[k], glass, mm, DF_CABIN | DF_NO_MIRROR | DF_NO_CAST | (md.camera ? DF_INTERIOR : 0));
    }
}
