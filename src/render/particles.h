#pragma once
// Cheap CPU-simulated particles, drawn by the renderer as instanced soft billboards (data/shaders/particles.hlsl):
//  - dust kicked up by wheels on grass / gravel / dirt (surface per wheel from the sim snapshot, read-only)
//  - tyre smoke on lock-ups and wheelspin (slip ratio / slip angle from the sim snapshot)
//  - faint dust drifting in the wind along the track edges ahead
//  - floating particulates / pollen around the driver: lit only in sunlight, strongly forward scattering (they
//    show up in the sun shafts), streaked by the motion relative to the camera (a real speed cue)
// No sorting: low-opacity premultiplied blobs, depth-tested, faded against the ground (soft) and near the eye.
// Budget per quality preset (Quality::particleMax / motes): Low a small pool and no motes.
#include "renderer.h"
#include "../track/track.h"
#include "../physics/car_params.h"
#include "../sim/sim.h"
#include <vector>

class Particles {
public:
    void Init(const Track* t) { track_ = t; }
    // once per frame before Renderer::End: simulate (sim time, so pause freezes it) and hand the GPU list over
    void Update(Renderer& r, const RenderState& s, const CarParams& cp, const SimStatus& st);
private:
    struct P { V3 pos, vel; float r0, r1, life, age, opacity, groundY; int type; float tint, drag, rise; };
    void Emit(const P& p);
    const Track* track_ = nullptr;
    std::vector<P> pool_;
    std::vector<V3> motes_;
    std::vector<float> gpu_;
    double lastT_ = -1; V3 lastPos_; V3 vel_; bool havePos_ = false;
    double emitAcc_[4][2] = {}, edgeAcc_ = 0;
    uint32_t rng_ = 12345;
    float U() { rng_ = rng_ * 1664525u + 1013904223u; return (rng_ >> 8) * (1.0f / 16777216.0f); }
    float R(float a, float b) { return a + (b - a) * U(); }
    int maxP_ = 0;
};
