#pragma once
#include "renderer.h"
#include "../track/track.h"

// Procedural eucalyptus bush (instanced, 3 LODs incl. a billboard impostor) and grass tufts along the verges.
//  - tree meshes: tall ghost gum (A), spreading gum (B), shrub (S); bark + leaf cards share one material
//    (MAT_FOLIAGE, see materials_veg.hlsli), so each LOD is a single draw per instance chunk.
//  - instances are split into distance bands from the track (near: small chunks, all LODs; mid: LOD1 +
//    impostor; far: impostor only, big chunks) to keep both triangles and draw calls bounded.
//  - Quality: vegDensity < 0.6 draws only the "A" sets (~55%), < 0.9 draws the "B" sets to 60% of vegDist,
//    vegDist limits the impostor distance, grassDist the grass (0 = none).
class Vegetation {
public:
    void Build(Renderer& r, const Track& t);
    void Draw(Renderer& r);
    struct Stats { int trees = 0, shrubs = 0, grass = 0; int lodTris[3][4] = {}; int grassTris = 0; };
    const Stats& GetStats() const { return stats_; }
    // All placed trees (types A + B, every band / density tier; shrubs excluded). pos = trunk base (sunk
    // ~0.35 m), scale = instance scale; canopy radius ~ CanopyRadius() * scale around the trunk.
    const std::vector<Instance>& Trees() const { return trees_; }
    static float CanopyRadius() { return 6.0f; }
private:
    std::vector<Instance> trees_;
    enum { MESH_A, MESH_B, MESH_S, NMESH };
    enum { BAND_NEAR, BAND_MID, BAND_FAR, NBAND };
    int lod_[NMESH][4] = {};             // mesh ids per tree type and LOD (0 near .. 3 far impostor)
    int sets_[NMESH][NBAND] = {};        // instance sets (-1 = none)
    int grassMesh_ = -1, grassSet_ = -1;
    bool terrain_ = false;
    Stats stats_;
};
