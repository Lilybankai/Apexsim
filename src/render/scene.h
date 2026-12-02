#pragma once
#include "renderer.h"
#include "vegetation.h"
#include "trackside.h"
#include "cockpit.h"
#include "car_model.h"
#include "particles.h"
#include "../track/track.h"
#include "../physics/car_params.h"
#include "../sim/sim.h"

// Static world (track surface, terrain, verges, walls/fences) built procedurally from the Track, plus the
// vegetation, trackside props and the cockpit modules.
class Scene {
public:
    void Build(Renderer& r, const Track& t, const CarParams& cp);
    void Draw(Renderer& r, const RenderState& s, const CarParams& cp, const SimStatus& st);
    void SetDashLift(double m) { cockpit_.SetDashLift(m); model_.SetDashLift(m); }
    double DashLiftFor(double angleBelowDeg) const { return model_.Loaded() ? model_.LiftFor(angleBelowDeg) : cockpit_.LiftFor(angleBelowDeg); }
    void SetEyeOffset(const V3& off) { cockpit_.SetEyeOffset(off); model_.SetEyeOffset(off); }
    void SetMirrorTrim(int k, double yawDeg, double pitchDeg) { cockpit_.SetMirrorTrim(k, yawDeg, pitchDeg); model_.SetMirrorTrim(k, yawDeg, pitchDeg); }
    // the real car model (M6) is used when present; else the procedural cockpit
    bool CarModelLoaded() const { return model_.Loaded(); }
    const CarModel& Model() const { return model_; }
    // default eye point (car space, before the seat offsets): the model's own when it is loaded
    V3 EyeBase(const CarParams& cp) const { return model_.Loaded() ? model_.EyeBase() : V3{cp.eyeX, cp.eyeY, cp.eyeZ}; }
    void SetUseModel(bool on) { useModel_ = on; }
private:
    void BuildRoad(Renderer& r, const Track& t, const CarParams& cp);
    void BuildTerrain(Renderer& r, const Track& t);
    void BuildWalls(Renderer& r, const Track& t);
    int road_ = -1, kerbs_ = -1, ground_ = -1;
    int aggTex_ = -1;                                   // procedural road aggregate (t40)
    int surfTex_ = -1, surfRowTex_ = -1, surfRows_ = 0;  // road surface map textures (t38 / t39)
    int verge_ = -1, vergeDirt_ = -1, vergeGravel_ = -1, walls_ = -1, fences_ = -1, fencePosts_ = -1;
    bool terrain_ = false;
    Vegetation vegetation_;
    Trackside trackside_;
    Cockpit cockpit_;
    CarModel model_;
    Particles particles_;   // wheel dust, tyre smoke, edge dust, floating particulates
    bool useModel_ = true;
};
