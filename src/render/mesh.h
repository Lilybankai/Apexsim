#pragma once
#include <vector>
#include <cstdint>
#include "../core/mathx.h"

struct Vertex {
    F3 p; F3 n;
    float u = 0, v = 0;     // material coords (track: u = lateral m, v = distance m)
    float aux = 0;          // material extra (track: road half width)
    uint32_t col = 0xFFFFFFFF; // RGBA8 tint (r in low byte)
};

inline uint32_t RGBA(float r, float g, float b, float a = 1) {
    auto c = [](float x) { return (uint32_t)(Clamp(x, 0.f, 1.f) * 255.f + 0.5f); };
    return c(r) | (c(g) << 8) | (c(b) << 16) | (c(a) << 24);
}

struct MeshCPU {
    std::vector<Vertex> v;
    std::vector<uint32_t> i;
    void Append(const MeshCPU& m, const M4& xf);
    void Quad(const Vertex& a, const Vertex& b, const Vertex& c, const Vertex& d); // a-b-c-d CCW from front? (see .cpp)
    void Clear() { v.clear(); i.clear(); }
};

// Primitive builders (unit-ish, then transformed). All add to `out` with colour `col`.
void AddBox(MeshCPU& out, const M4& xf, F3 halfExt, uint32_t col);
// Tube from a to b (world/local), radius r, n sides.
void AddTube(MeshCPU& out, V3 a, V3 b, double r, int sides, uint32_t col);
// Torus in the XY plane around origin (major radius R, minor r), then transformed.
void AddTorus(MeshCPU& out, const M4& xf, double R, double r, int segs, int sides, uint32_t col);
// Cone (tip up), base radius r, height h, at position p.
void AddCone(MeshCPU& out, V3 base, double r, double h, int sides, uint32_t col);
// Flat quad given 4 corners (counter-clockwise when seen from the side the normal faces).
void AddQuad(MeshCPU& out, V3 a, V3 b, V3 c, V3 d, uint32_t col, bool doubleSided = false);
