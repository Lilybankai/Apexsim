#pragma once
#include "renderer.h"
#include "../physics/car_params.h"
#include "../sim/sim.h"

// The car as seen from the driver's seat (BMW M4 GT3 EVO-like, generic, no logos): closed cabin shell, padded dash,
// roll cage, seat, harness, centre console + switch panel, steering column, GT3 steering wheel, bonnet/wings/mirrors,
// glass, live screens (display atlas) and the three mirror slots (0 = rear-view camera screen, 1/2 = door mirrors).
// Car space: X right, Y up, Z forward, origin at the CoG. All meshes are built once (vertex AO is ray-traced at
// build time against the cockpit itself); per frame only transforms and mirror definitions are updated.
class Cockpit {
public:
    void Build(Renderer& r, const CarParams& cp);
    void Draw(Renderer& r, const RenderState& s, const CarParams& cp, const SimStatus& st);
    int Triangles() const { return tris_; }

    // display atlas layout (pixels in the 1024x512 atlas), shared with app/displays.cpp
    static constexpr float kDashX0 = 0, kDashY0 = 0, kDashX1 = 512, kDashY1 = 320;     // Bosch-style dash display
    static constexpr float kWheelX0 = 512, kWheelY0 = 0, kWheelX1 = 768, kWheelY1 = 128; // steering wheel screen
    static constexpr float kPanelX0 = 768, kPanelY0 = 0, kPanelX1 = 1024, kPanelY1 = 320; // switch panel caps (4x5 cells)

private:
    enum { G_CARBON, G_FABRIC, G_SATIN, G_METAL, G_PAINT, G_TRIM, G_GLASS, G_SCREEN, G_MIRHOUSE, G_COUNT };
    enum { W_CARBON, W_GRIP, W_PLASTIC, W_METAL, W_SCREEN, W_COUNT };
    int mesh_[G_COUNT] = {-1, -1, -1, -1, -1, -1, -1, -1, -1};
    int wheel_[W_COUNT] = {-1, -1, -1, -1, -1};
    int mirrorMesh_[3] = {-1, -1, -1};
    MirrorDef mirrorLocal_[3];        // car space (camera slot: pos/fwd/up)
    double camAspect_ = 1.7;          // rear-view camera screen aspect (w/h)
    M4 wheelLocal_;                   // steering wheel hub frame in car space
    int tris_ = 0;
};
