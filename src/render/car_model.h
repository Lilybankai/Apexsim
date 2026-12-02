#pragma once
// The real car model (private tech demo, M6): the user's local glTF of the BMW M4 GT3 EVO (third-party, CC BY-NC-SA,
// never committed or shipped) replaces the procedural cockpit when it is present.
//   Search: data\cars\bmw_m4_gt3\model\ (private package / package.bat private), then %APEXSIM_ASSETS%
//   (default %USERPROFILE%\Documents\apexsim_assets\bmw_m4_gt3_evo\source\). APEXSIM_NOMODEL=1 or -nomodel: off.
//   First load: cgltf parse -> node hierarchy flattened into car space (axes and scale found from the four tyres:
//   wheel centres on the physics axles, tyre bottoms on the ground at -cogHeight) -> parts classified by node /
//   material name -> merged per part and material -> per-vertex AO + sky visibility baked -> binary cache in
//   data\cars\bmw_m4_gt3\model\cache\ (gitignored) with BC7/BC5 textures (texconv) or RGBA8 + mips without it.
//   Later loads read the cache (rebuilt when the .glb, the alignment inputs or the bake version change).
//   Livery: the body uses the generic steel-blue paint; decals, banners, number plates and sponsor panels are
//   dropped, and the texture atlases the kept parts use have their brand marks painted out at bake time.
//   Live parts: steering wheel group about the real column axis, the dash display + rear-view camera screen,
//   shift-light LEDs (dash bar, wheel rings), TC / ABS / MAP knob rings, the door mirror glass (auto-aimed) and the
//   interior mirror (auto-aimed straight back; High / Ultra / Medium, dark glass on Low).
#include "renderer.h"
#include "../physics/car_params.h"
#include "../sim/sim.h"
#include <string>
#include <vector>

class CarModel {
public:
    // false: no model (procedural cockpit) or a load error (logged); the caller falls back to the procedural cockpit
    bool Build(Renderer& r, const CarParams& cp);
    bool Loaded() const { return loaded_; }
    void Draw(Renderer& r, const RenderState& s, const CarParams& cp, const SimStatus& st);
    // the model's default eye point (car space, before the user's seat offsets)
    V3 EyeBase() const { return eyeBase_; }
    void SetDashLift(double m) { lift_ = m; }
    double LiftFor(double angleBelowDeg) const;
    void SetEyeOffset(const V3& off) { eyeOff_ = off; }
    void SetMirrorTrim(int k, double yawDeg, double pitchDeg) { if (k >= 1 && k <= 2) { trimYaw_[k] = yawDeg; trimPitch_[k] = pitchDeg; } }
    V3 MirrorAim(int k) const;
    int Triangles() const { return tris_; }
    const std::string& Info() const { return info_; }
    static std::string FindModel();   // .glb path or ""

    // parts (cache format: keep the values stable)
    enum Part {
        P_STATIC = 0, P_STEER = 1, P_DISPLAY = 2, P_CAMSCREEN = 3, P_MIRROR_L = 4, P_MIRROR_R = 5, P_MIRROR_C = 6,
        P_LED_DASH = 7, P_LED_RING = 8, P_LED_KNOB0 = 9, P_LED_KNOB1 = 10, P_LED_KNOB2 = 11, P_LED_MISC = 12,
        P_GLASS = 13, P_MIRRORONLY = 14, P_EXTERIOR = 15, P_COUNT = 16
    };
    struct Group { int part = 0, mat = 0; int mesh = -1; uint32_t tris = 0; };
    struct MatRec { Material m; uint32_t flags = 0; char name[48] = {}; };

private:
    bool LoadCache(Renderer& r, const std::string& dir, uint64_t key, const CarParams& cp);
    void Setup(const CarParams& cp, const std::vector<MeshCPU>& meshes);
    Quat MirrorRot(int k) const;

    bool loaded_ = false;
    std::vector<Group> groups_;
    std::vector<uint32_t> groupFlags_;
    std::vector<MatRec> mats_;
    int tris_ = 0;
    std::string info_;
    V3 eyeBase_;
    // steering wheel: pivot + column axis (toward the dash), car space
    V3 steerPivot_, steerAxis_{0, 0, 1};
    // display / camera screen centres (virtual dash lift)
    V3 dduC_, dduN_;
    double lift_ = 0;
    int dduBack_ = -1, stalk_ = -1;
    // mirrors: 0 camera screen, 1 left, 2 right, 3 interior (car space)
    MirrorDef mirrorLocal_[4];
    V3 mirC_[4], mirN0_[4], mirRd_[4];
    double trimYaw_[4] = {}, trimPitch_[4] = {};
    V3 eyeOff_;
    double camAspect_ = 1.68;
};
