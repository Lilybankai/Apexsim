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
    // Optional view aid: raise the driver display and the steering wheel by liftM (and a little toward the driver)
    void SetDashLift(double liftM) { lift_ = liftM; }
    // Lift (m) that puts the driver display centre angleBelowDeg below the eye line (0 if it is already higher)
    double LiftFor(double angleBelowDeg) const;
    // Door mirror auto-aim: the current eye offset from the default eye point (car space, m) and per-mirror
    // trims (deg; k = 1 left, 2 right). Each door mirror glass is re-tilted so that, from this eye, it still
    // looks at the point behind the car it was aimed at for the default eye; trims rotate that aim.
    void SetEyeOffset(const V3& off) { eyeOff_ = off; }
    void SetMirrorTrim(int k, double yawDeg, double pitchDeg) { if (k >= 1 && k <= 2) { trimYaw_[k] = yawDeg; trimPitch_[k] = pitchDeg; } }
    // reflected direction of door mirror k from the current eye (car space): for tests / UI
    V3 MirrorAim(int k) const;

    // display atlas layout (pixels in the 1024x512 atlas), shared with app/displays.cpp
    static constexpr float kDashX0 = 0, kDashY0 = 0, kDashX1 = 512, kDashY1 = 320;     // Bosch-style dash display
    static constexpr float kWheelX0 = 512, kWheelY0 = 0, kWheelX1 = 768, kWheelY1 = 128; // steering wheel screen
    static constexpr float kPanelX0 = 768, kPanelY0 = 0, kPanelX1 = 1024, kPanelY1 = 320; // switch panel caps (4x5 cells)

private:
    // G_DDU / G_DDUSCREEN: the driver display housing + screen, separate so the optional virtual dash offset can move it
    enum { G_CARBON, G_FABRIC, G_SATIN, G_METAL, G_PAINT, G_TRIM, G_GLASS, G_SCREEN, G_MIRHOUSE, G_DDU, G_DDUSCREEN, G_COUNT };
    enum { W_CARBON, W_GRIP, W_PLASTIC, W_METAL, W_SCREEN, W_COUNT };
    int mesh_[G_COUNT] = {-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1};
    double lift_ = 0;
    int stalkMesh_ = -1; V3 stalkBase_; // virtual dash binnacle stalk
    V3 dduC_, eye_;                   // display centre and eye point (car space)
    V3 eyeOff_;                       // current eye offset (seat)
    V3 mirC_[3], mirN0_[3], mirRd_[3]; // door mirrors: glass centre, built normal, built reflected direction (car space)
    double trimYaw_[3] = {}, trimPitch_[3] = {};
    Quat MirrorRot(int k) const;      // rotation of the glass about its centre for the current eye + trim                 // virtual dash offset (m): display + wheel raised into view
    int wheel_[W_COUNT] = {-1, -1, -1, -1, -1};
    int mirrorMesh_[3] = {-1, -1, -1};
    MirrorDef mirrorLocal_[3];        // car space (camera slot: pos/fwd/up)
    double camAspect_ = 1.7;          // rear-view camera screen aspect (w/h)
    M4 wheelLocal_;                   // steering wheel hub frame in car space
    int tris_ = 0;
};
