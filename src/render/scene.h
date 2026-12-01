#pragma once
#include "renderer.h"
#include "../track/track.h"
#include "../physics/car_params.h"
#include "../sim/sim.h"

// Static world (track, ground, trackside objects) + the cockpit, built procedurally.
class Scene {
public:
    void Build(Renderer& r, const Track& t, const CarParams& cp);
    void Draw(Renderer& r, const RenderState& s, const CarParams& cp, const SimStatus& st);
private:
    int road_ = -1, kerbs_ = -1, ground_ = -1, objects_ = -1, trees_ = -1, boards_ = -1;
    int verge_ = -1, vergePlain_ = -1, walls_ = -1, fences_ = -1;
    int cockpit_ = -1, paint_ = -1, wheel_ = -1, wheelDisplay_ = -1, dash_ = -1, glass_ = -1;
    M4 wheelLocal_;     // steering wheel hub frame in car space
};
