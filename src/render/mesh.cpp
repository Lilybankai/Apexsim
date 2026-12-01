// Winding: the renderer uses clockwise front faces (D3D default) in a left-handed system.
// For a quad a,b,c,d we emit triangles (a,b,c) and (a,c,d); a,b,c,d must be clockwise when seen from
// the front. The normal is Cross(b - a, c - a) which, in our left-handed convention, faces the viewer.
#include "mesh.h"

static F3 XfP(const M4& m, const F3& p) {
    return {p.x * m.m[0][0] + p.y * m.m[1][0] + p.z * m.m[2][0] + m.m[3][0],
            p.x * m.m[0][1] + p.y * m.m[1][1] + p.z * m.m[2][1] + m.m[3][1],
            p.x * m.m[0][2] + p.y * m.m[1][2] + p.z * m.m[2][2] + m.m[3][2]};
}
static F3 XfN(const M4& m, const F3& n) {
    F3 r{n.x * m.m[0][0] + n.y * m.m[1][0] + n.z * m.m[2][0],
         n.x * m.m[0][1] + n.y * m.m[1][1] + n.z * m.m[2][1],
         n.x * m.m[0][2] + n.y * m.m[1][2] + n.z * m.m[2][2]};
    float l = std::sqrt(r.x * r.x + r.y * r.y + r.z * r.z); if (l > 0) { r.x /= l; r.y /= l; r.z /= l; }
    return r;
}

void MeshCPU::Append(const MeshCPU& m, const M4& xf) {
    uint32_t base = (uint32_t)v.size();
    for (auto vv : m.v) { vv.p = XfP(xf, vv.p); vv.n = XfN(xf, vv.n); v.push_back(vv); }
    for (auto idx : m.i) i.push_back(base + idx);
}

void MeshCPU::Quad(const Vertex& a, const Vertex& b, const Vertex& c, const Vertex& d) {
    uint32_t k = (uint32_t)v.size();
    v.push_back(a); v.push_back(b); v.push_back(c); v.push_back(d);
    i.insert(i.end(), {k, k + 1, k + 2, k, k + 2, k + 3});
}

void AddQuad(MeshCPU& out, V3 a, V3 b, V3 c, V3 d, uint32_t col, bool ds) {
    V3 n = Norm(Cross(b - a, c - a));
    auto mk = [&](V3 p, V3 nn) { Vertex x; x.p = p; x.n = nn; x.col = col; x.u = (float)p.x; x.v = (float)p.z; return x; };
    out.Quad(mk(a, n), mk(b, n), mk(c, n), mk(d, n));
    if (ds) out.Quad(mk(d, -n), mk(c, -n), mk(b, -n), mk(a, -n));
}

void AddBox(MeshCPU& out, const M4& xf, F3 h, uint32_t col) {
    MeshCPU m;
    double x = h.x, y = h.y, z = h.z;
    V3 p[8] = {{-x, -y, -z}, {x, -y, -z}, {x, y, -z}, {-x, y, -z}, {-x, -y, z}, {x, -y, z}, {x, y, z}, {-x, y, z}};
    // faces: each listed clockwise seen from outside
    AddQuad(m, p[0], p[3], p[2], p[1], col); // -Z (front face seen from -Z)
    AddQuad(m, p[5], p[6], p[7], p[4], col); // +Z
    AddQuad(m, p[4], p[7], p[3], p[0], col); // -X
    AddQuad(m, p[1], p[2], p[6], p[5], col); // +X
    AddQuad(m, p[3], p[7], p[6], p[2], col); // +Y
    AddQuad(m, p[4], p[0], p[1], p[5], col); // -Y
    out.Append(m, xf);
}

void AddTube(MeshCPU& out, V3 a, V3 b, double r, int sides, uint32_t col) {
    V3 ax = Norm(b - a);
    V3 t = std::fabs(ax.y) < 0.9 ? V3{0, 1, 0} : V3{1, 0, 0};
    V3 u = Norm(Cross(ax, t)), w = Cross(u, ax);
    uint32_t k = (uint32_t)out.v.size();
    for (int s = 0; s <= sides; s++) {
        double an = 2 * kPi * s / sides;
        V3 n = u * std::cos(an) + w * std::sin(an);
        for (int e = 0; e < 2; e++) {
            Vertex x; x.p = (e ? b : a) + n * r; x.n = n; x.col = col; x.u = (float)(s / (double)sides); x.v = (float)e;
            out.v.push_back(x);
        }
    }
    for (int s = 0; s < sides; s++) {
        uint32_t i0 = k + s * 2, i1 = i0 + 1, i2 = i0 + 2, i3 = i0 + 3;
        out.i.insert(out.i.end(), {i0, i2, i3, i0, i3, i1});
    }
}

void AddTorus(MeshCPU& out, const M4& xf, double R, double r, int segs, int sides, uint32_t col) {
    MeshCPU m;
    for (int i = 0; i <= segs; i++) {
        double a = 2 * kPi * i / segs;
        V3 c{std::cos(a) * R, std::sin(a) * R, 0};
        V3 radial{std::cos(a), std::sin(a), 0};
        for (int j = 0; j <= sides; j++) {
            double b = 2 * kPi * j / sides;
            V3 n = radial * std::cos(b) + V3{0, 0, 1} * std::sin(b);
            Vertex x; x.p = c + n * r; x.n = n; x.col = col; x.u = (float)i / segs; x.v = (float)j / sides;
            m.v.push_back(x);
        }
    }
    for (int i = 0; i < segs; i++) for (int j = 0; j < sides; j++) {
        uint32_t a0 = i * (sides + 1) + j, a1 = a0 + 1, b0 = a0 + sides + 1, b1 = b0 + 1;
        m.i.insert(m.i.end(), {a0, a1, b1, a0, b1, b0});
    }
    out.Append(m, xf);
}

void AddCone(MeshCPU& out, V3 base, double r, double h, int sides, uint32_t col) {
    uint32_t k = (uint32_t)out.v.size();
    V3 tip = base + V3{0, h, 0};
    double slope = r / h;
    for (int s = 0; s <= sides; s++) {
        double an = 2 * kPi * s / sides;
        V3 d{std::cos(an), 0, std::sin(an)};
        V3 n = Norm(d + V3{0, slope, 0});
        Vertex a; a.p = base + d * r; a.n = n; a.col = col;
        Vertex t; t.p = tip; t.n = n; t.col = col;
        out.v.push_back(a); out.v.push_back(t);
    }
    for (int s = 0; s < sides; s++) {
        uint32_t i0 = k + s * 2;
        out.i.insert(out.i.end(), {i0, i0 + 1, i0 + 2});
    }
}
