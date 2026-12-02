#pragma once
// Road surface map: ONE source of truth for what the tarmac is like at (s, t), shared by the tyre model
// (grip multiplier), the wheel contact (micro-bump height), the audio (surface type, roughness) and the
// track shader (the renderer uploads the same bytes as textures). Built deterministically at load from
// the track geometry, its racing line and the [surface] section of track.ini.
//
// Grid: rows every kRowStep m along s (row r is at s = r * kRowStep), kCols columns across the road
// (column c is centred at t = (c - kCols/2) * kColStep). Joints are snapped to row / column centres, so
// the bilinearly filtered distance fields (on the GPU too) reproduce them exactly.
// Cell (RGBA8, r in the low byte):
//   R wear    128 + 127 * (rubber - dust): rubbered racing line (two tyre tracks) vs dusty / marbles off line
//   G patch   128 + 64 * signed distance to the nearest repair patch edge (m, negative inside, +-2 m)
//   B brake   0..255 braking-zone intensity (ripples felt in the wheels, tyre marks in the shader)
//   A seam    255 * distance to the nearest paving joint (m, 0..1): transverse run ends + lane joints
// Per row (RGBA8): R age 0..1 (0 = fresh smooth asphalt, 1 = old bumpy surface), G half width / 10 m,
//   B racing-line offset t / 20 m + 0.5 (shader only).
// Paint (edge lines, start/finish line) is analytic from the half width: kPaint* constants, mirrored in
// data/shaders/materials.hlsli (MatAsphalt).
#include <cstdint>
#include <string>
#include <vector>

class Track;

enum RoadType : int {
    RS_ASPHALT = 0,  // plain tarmac
    RS_RUBBER,       // rubbered racing line (more grip)
    RS_DUSTY,        // off line: dust / marbles (less grip)
    RS_PAINT,        // painted line (slippery)
    RS_PATCH,        // repair patch / resurfaced strip
    RS_SEAM,         // paving joint (thump)
    RS_RIPPLE,       // braking-zone ripples
    RS_COUNT
};
const char* RoadTypeName(int t);

struct RoadSample {
    double grip = 1;      // tyre friction multiplier (1 = plain asphalt)
    double rubber = 0, dust = 0, paint = 0, patch = 0, seam = 0, brake = 0; // 0..1 each (seam = joint proximity)
    double age = 0.5;     // surface age 0..1 (section)
    double rough = 1;     // texture roughness multiplier (micro-bump / road-noise loudness), ~0.5..1.8
    int type = RS_ASPHALT;
};

struct SurfaceConfig {
    // surface age along s: piecewise linear through (s, age) knots (sorted); empty = 0.5 everywhere
    std::vector<double> ageS, ageV;
    // grip deltas (fraction): rubbered line, dusty / marbles, paint, fresh repair patch
    double gripRubber = 0.025, gripDust = -0.065, gripPaint = -0.12, gripPatch = -0.01;
    uint32_t seed = 1;    // patch / joint layout (same seed + geometry = same map)
};

class SurfaceMap {
public:
    static constexpr double kRowStep = 0.5;      // m along s
    static constexpr int kCols = 65;             // across the road
    static constexpr double kColStep = 0.3;      // m
    static constexpr double kPaintInset = 0.32;  // edge line centre: |t| = halfWidth - inset
    static constexpr double kPaintHalf = 0.075;  // edge line half width (m)
    static constexpr double kStartLine0 = 0.15, kStartLine1 = 0.85; // start/finish line band (s, m)

    // line: racing-line offset per track point (may be empty: centreline)
    void Build(const Track& t, const std::vector<double>& line, const SurfaceConfig& cfg);
    bool Empty() const { return rows_ == 0; }
    RoadSample Sample(double s, double t) const;
    // micro-bump height (m) to add to the road height: texture, undulation, joints, patch edges and
    // braking ripples. Smooth at >= ~0.25 m wavelengths (what a tyre contact patch can follow), so the
    // 4 kHz wheel contact never aliases. (x, z) only seed the noise.
    double Bump(double s, double t, double x, double z) const;
    double AgeAt(double s) const;

    int Rows() const { return rows_; }
    double Length() const { return len_; }
    const std::vector<uint32_t>& Cells() const { return cell_; } // rows x kCols
    const std::vector<uint32_t>& RowData() const { return rowd_; } // rows x 1
    uint32_t Hash() const;                                       // FNV-1a of the cells (determinism test)

private:
    int rows_ = 0; double len_ = 0;
    std::vector<uint32_t> cell_, rowd_;
    std::vector<float> age_, hw_;
    SurfaceConfig cfg_;
    void Fetch(double s, double t, double out[4]) const;        // bilinear, decoded channels
};
