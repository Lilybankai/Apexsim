#pragma once
#include "renderer.h"
#include "vegetation.h"
#include "trackside.h"
#include "cockpit.h"
#include "../track/track.h"
#include "../physics/car_params.h"
#include "../sim/sim.h"

// Static world (track surface, terrain, verges, walls/fences) built procedurally from the Track, plus the
// vegetation, trackside props and the cockpit modules.
class Scene {
public:
    void Build(Renderer& r, const Track& t, const CarParams& cp);
    void Draw(Renderer& r, const RenderState& s, const CarParams& cp, const SimStatus& st);
private:
    void BuildRoad(Renderer& r, const Track& t, const CarParams& cp);
    void BuildTerrain(Renderer& r, const Track& t);
    void BuildWalls(Renderer& r, const Track& t);
    int road_ = -1, kerbs_ = -1, ground_ = -1;
    int verge_ = -1, vergeDirt_ = -1, vergeGravel_ = -1, walls_ = -1, fences_ = -1, fencePosts_ = -1;
    bool terrain_ = false;
    Vegetation vegetation_;
    Trackside trackside_;
    Cockpit cockpit_;
};
