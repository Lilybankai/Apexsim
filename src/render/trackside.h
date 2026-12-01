#pragma once
#include "renderer.h"
#include "../track/track.h"
#include <vector>

// Trackside scenery (generic, brand-free): guide posts, 300/200/100 brake boards, marshal posts, wall signage
// and hoardings, start/finish gantry, pit building + pit lane + control tower, grandstands, a footbridge over
// Conrod Straight, tyre barriers, farm sheds / houses on the plain. All static, chunked meshes grouped by
// material (one draw per material per visible chunk).
// Footprint of a building placed off the track (kind 1 house, 2 shed): x,z centre, yaw, half extents.
struct TracksideFootprint { double x, z, yaw, hx, hz; int kind, style; };
// Deterministic (same result for the vegetation, which keeps trees off these).
std::vector<TracksideFootprint> TracksideFootprints(const Track& t);

class Trackside {
public:
    void Build(Renderer& r, const Track& t);
    void Draw(Renderer& r);
private:
    enum { M_CONC, M_METAL, M_PLAIN, M_SIGN, M_GLASS, M_RUBBER, M_LANE, M_ROOF, M_COUNT };
    int mesh_[M_COUNT] = {-1, -1, -1, -1, -1, -1, -1, -1};
};
