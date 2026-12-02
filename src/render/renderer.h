#pragma once
// Forward HDR renderer (D3D11).
//  - Multi-view: all screens (and the 3 mirrors, and the shadow cascades) are drawn in ONE pass using
//    SV_ViewportArrayIndex / SV_RenderTargetArrayIndex from the vertex shader (instanced per view), when
//    the GPU supports D3D11_FEATURE_DATA_D3D11_OPTIONS3::VPAndRTArrayIndexFromAnyShaderFeedingRasterizer.
//    Otherwise each view is a separate pass (same shaders, compiled without the array index output).
//  - Static world is split into spatial chunks; every chunk is frustum-culled per view and drawn only into
//    the views that see it (view mask -> instance count).
//  - Sun: stable cascaded shadow maps (texel-snapped bounding spheres) + a car-space cockpit shadow map,
//    PCF with PCSS-style contact hardening. Physically based sky LUT (Rayleigh/Mie/ozone single scattering)
//    -> sky, ambient irradiance, reflections and aerial perspective. Bloom + AgX tonemapping.
#include <d3d11_3.h>
#include <dxgi1_5.h>
#include <vector>
#include <string>
#include "mesh.h"

enum MatId {
    MAT_PLAIN = 0, MAT_ASPHALT = 1, MAT_KERB = 2, MAT_GRASS = 3, MAT_EMISSIVE = 4, MAT_PAINT = 5, MAT_GLASS = 6,
    MAT_CONCRETE = 7, MAT_DIRT = 8, MAT_GRAVEL = 9, MAT_FOLIAGE = 10, MAT_BARK = 11, MAT_FENCE = 12,
    MAT_CARBON = 13, MAT_FABRIC = 14, MAT_METAL = 15, MAT_RUBBER = 16, MAT_SCREEN = 17, MAT_MIRROR = 18,
    MAT_SIGN = 19, MAT_TERRAIN = 20, MAT_GRASSBLADE = 21, MAT_IMPOSTOR = 22, MAT_PLASTIC = 23,
    MAT_GLTF = 24,   // textured glTF PBR (tex[] = base colour, normal, metal-roughness, emissive)
    MAT_LED = 25,    // indicator LEDs: uva.z = LED index, vertex colour = lit colour, p0 = lit mask, p1 = blink colour mode
};

// p0..p3 are material-specific (e.g. MAT_SCREEN: p0..p3 = uv rect in the display atlas; MAT_MIRROR: p0 = mirror index).
// tex: renderer texture ids (AddTexture / CreateTexture) bound at t41..t44 for this draw (-1 = none).
struct Material {
    float r = 1, g = 1, b = 1, a = 1;
    float rough = 0.6f, metal = 0, emissive = 0;
    int id = MAT_PLAIN;
    float p0 = 0, p1 = 0, p2 = 0, p3 = 0;
    int tex[4] = {-1, -1, -1, -1};
};

enum DrawFlags : uint32_t {
    DF_CABIN = 1,       // part of the car: casts into the cockpit shadow map (not the world cascades), car-space
    DF_NO_CAST = 2,     // casts no shadow at all
    DF_NO_MIRROR = 4,   // not drawn in mirror views
    DF_ALPHA_TEST = 8,  // alpha-tested: alpha-to-coverage under MSAA, clip() in the shadow pass
    DF_BLEND = 16,      // transparent: after opaque, premultiplied alpha, no depth write (glass, fences)
    DF_INTERIOR = 32,   // inside the cabin: occluded ambient
    DF_NO_MAIN = 64,    // not drawn in the main views (e.g. mirror-only proxies)
    DF_SHADOW_PUSH = 128, // pushed 0.6 m away from the sun in the shadow map (terrain under the road: no self-shadow seams)
};

// Static instance (trees, grass, props): 32 bytes, matches the shader's StructuredBuffer layout.
struct Instance { F3 pos; float scale = 1; float yaw = 0; float tint = 1; float variant = 0; float sway = 1; };
// Instanced LOD level: draw `mesh` for chunks closer than maxDist (m). Billboard impostor meshes use MAT_IMPOSTOR.
struct InstLod { int mesh = -1; float maxDist = 1e9f; Material mat; uint32_t flags = 0; };

struct View {
    D3D11_VIEWPORT vp{};
    M4 view, proj, viewProj;
    V3 eye;
};

// A planar mirror: three world-space corners as the driver sees it (bottom-left, bottom-right, top-left).
// Or (camera = true) a camera view (e.g. the rear-view camera screen): pos/fwd/up world, vertical FOV, aspect = slot aspect.
// Mirror glass uses MAT_MIRROR (p0 = slot): planar mirrors project the pixel; camera slots are mapped by mesh UV
// (p1 = 1: horizontally flipped like a mirror image, which is how rear-view camera screens display).
// convex > 1 (planar slots): widens the mirror's field of view by that factor, like a convex door mirror.
// Slots: 0 rear-view camera, 1 left door, 2 right door, 3 interior mirror (Quality::interiorMirror; the cabin is drawn into it).
struct MirrorDef { V3 bl, br, tl; bool enabled = false; bool camera = false; V3 pos, fwd, up; double vfovDeg = 30; double convex = 1.0; };

struct FrameParams {
    std::vector<View> views;
    V3 sunDir{0.35, 0.75, 0.45};   // toward the sun (world)
    double exposure = 1.0;         // user exposure multiplier
    double time = 0;
    double haze = 1.0;             // aerosol amount (1 = clear summer day)
    double cloudCover = 0.45;      // 0 clear .. 1 overcast
    double altitude = 700;         // camera altitude ASL (m) for the atmosphere
    bool cabinShade = true;
    M4 carWorld = M4::Identity();  // car body -> world (cockpit shadow space)
    MirrorDef mirrors[4];
    float wbTempShift = 0;         // white balance tweak (-1 cool .. 1 warm)
};

struct Quality {
    int preset = 2;                // 0 Low, 1 Medium, 2 High, 3 Ultra, 4 Custom
    int msaa = 4;
    int shadowRes = 2048, cascades = 4; float shadowDist = 220; int pcfTaps = 12; bool pcss = true;
    int cockpitShadowRes = 2048;
    int mirrorW = 512, mirrorH = 176; int mirrorEvery = 1; float mirrorDist = 350;
    float vegDensity = 1, vegDist = 1600, grassDist = 55;
    float vegLod0 = 30, vegLod1 = 100, vegImp = 200;   // tree LOD switch distances (m): full mesh, reduced mesh, 3D billboard -> flat impostor
    float resScale = 1; bool dynRes = false; float dynTargetFps = 120;
    int aniso = 8; bool bloom = true; bool cloudShadows = true;
    int roadAniso = 16;            // road surfaces (sampler s6): from a ~1 m eye the road 10-20 m ahead is seen at 10:1-20:1
    bool interiorMirror = true;    // live interior rear-view mirror (4th mirror slot); off on Low
    bool cheapRoad = false;        // Low: asphalt with one scan sample and no procedural noise (materials.hlsli MatAsphalt)
    // speed / atmosphere (polish 2): particle pool (wheel dust, tyre smoke, edge dust), floating particulates around
    // the eye, translational motion blur taps (0 = off), screen-space sun shafts, film grain amount
    int particleMax = 3000, motes = 500, motionBlur = 8; bool sunShafts = true; float grain = 0.016f;
    static Quality Preset(int p);
};

struct GpuTimes { double total = 0, sky = 0, shadows = 0, mirrors = 0, main = 0, post = 0; };

class Renderer {
public:
    // offW/offH > 0: render to an offscreen target of that size instead of the window (benchmarks)
    bool Init(HWND hwnd, const Quality& q, int offW = 0, int offH = 0);
    void Shutdown();
    void Resize(int w, int h);
    int Width() const { return w_; }
    int Height() const { return h_; }
    ID3D11Device* Device() { return dev_; }
    ID3D11DeviceContext* Ctx() { return ctx_; }
    void SetQuality(const Quality& q);
    const Quality& GetQuality() const { return q_; }
    bool MultiViewSupported() const { return multiView_; }
    void ForceMultiPass(bool f) { forceMultiPass_ = f; }
    void SetDebugView(int d) { debugView_ = d; }   // 0 off, 2 sun shadow, 3 cascades, 4 cockpit shadow, 5 albedo, 6 normals

    // chunkCell > 0: split the mesh into spatial chunks of that size (m, world xz) for culling (static world).
    int CreateMesh(const MeshCPU& m, double chunkCell = 0);
    // Instances grouped into spatial cells; radius/height bound the mesh around each instance (scaled).
    int CreateInstances(const std::vector<Instance>& inst, double cell, float radius, float height);

    // Runtime-generated texture (RGBA8, row-major w*h pixels, r in the low byte). srgb: colour data; mips: full chain.
    // Bound globally (all lit and shadow passes) at shader register t(37 + slot), slot 0..3, via SetUserTexture.
    int CreateTexture(int w, int h, const uint32_t* rgba, bool srgb, bool mips);
    void SetUserTexture(int slot, int tex) { if (slot >= 0 && slot < 4) userTexSlot_[slot] = tex; }
    // Adopt a shader resource view (the renderer releases it at shutdown); returns its texture id (or -1 for null).
    int AddTexture(ID3D11ShaderResourceView* srv) { if (!srv) return -1; userTex_.push_back(srv); return (int)userTex_.size() - 1; }
    // DDS file -> texture id (-1 if missing / unsupported)
    int LoadTexture(const std::string& ddsPath);

    void Begin(const FrameParams& fp);
    void Draw(int mesh, const M4& world, const Material& mat, uint32_t flags = 0);
    void DrawInstanced(int set, const InstLod* lods, int nLods);
    static const int kMirrorSlots = 4;
    void SetMirror(int k, const MirrorDef& m) { if (k >= 0 && k < kMirrorSlots) fp_.mirrors[k] = m; }
    void SetCarWorld(const M4& w) { fp_.carWorld = w; }
    // particles for this frame (src/render/particles.cpp): 12 floats each, drawn in the main views after the opaque pass
    void SetParticles(const float* data, int count) { partCpu_.assign(data ? data : nullptr, data ? data + (size_t)count * 12 : nullptr); }
    const FrameParams& Frame() const { return fp_; }
    void End();                           // renders everything, resolves, tonemaps to the back buffer / offscreen target
    void BindBackBuffer();                // for ImGui
    void Present(int syncInterval);   // 0 = no v-sync (tearing allowed), 1 = every refresh, 2 = every second refresh
    bool SaveScreenshot(const std::wstring& pngPath); // final image -> PNG (call before Present)
    // mirror atlas (4 slots: rear camera, left, right, interior) -> PNG; stats[slot][0 lower half, 1 upper half] = fraction of ground-like pixels
    bool SaveMirrorAtlas(const std::wstring& pngPath, float stats[4][2]);
    bool ReloadShaders();
    std::string LastError() const { return err_; }
    double GpuMs() const { return gpu_.total; }
    const GpuTimes& Gpu() const { return gpu_; }
    int DrawCalls() const { return drawCalls_; }
    float ResScale() const { return resScale_; }
    float EyeAdapt() const { return eyeAdapt_; }   // eye adaptation exposure lift (1 = none)
    float EyeKey() const { return eyeKey_; }       // metered log-average luminance (exposed scene units)
    bool Offscreen() const { return offscreen_; }
    // device removed / reset (driver crash, GPU change): the caller rebuilds the renderer and the scene
    bool DeviceLost() const { return deviceLost_; }
    void SimulateDeviceLost() { deviceLost_ = true; }
    const std::string& AdapterName() const { return adapter_; }
    size_t AdapterVramMB() const { return vramMB_; }

    // Live display atlas (dash + steering wheel screens): render into it each frame (e.g. ImGui draw lists).
    ID3D11RenderTargetView* DisplayRTV() { return dispRtv_; }
    static const int kDispW = 2048, kDispH = 1024;   // 2x the logical 1024x512 layout: sharp text on 1440p triples
    int DisplayW() const { return kDispW; }
    int DisplayH() const { return kDispH; }
    void GenerateDisplayMips() { if (dispSrv_) ctx_->GenerateMips(dispSrv_); }

    // per-draw constants (matches cbuffer Obj in common.hlsli); padded to 256 bytes for constant buffer offsets
    struct CbObjGpu { M4 world; F4 color, params, params2; uint32_t drawInfo[4]; F4 matP; };
    struct CbObjPad { CbObjGpu c; uint8_t pad[256 - sizeof(CbObjGpu)]; };
private:
    struct ViewGpu { M4 viewProj, invViewProj; F4 eye, right, up, info; };
    struct Plane { float a, b, c, d; };
    struct Frustum { Plane p[6]; int n = 0; V3 eye; float maxDist = 1e9f; };
    struct Aabb { F3 mn, mx; };
    struct Chunk { uint32_t first, count; Aabb box; };
    struct GMesh { ID3D11Buffer* vb = nullptr; ID3D11Buffer* ib = nullptr; std::vector<Chunk> chunks; Aabb box; };
    struct InstChunk { uint32_t first, count; Aabb box; };
    struct InstSet { ID3D11Buffer* buf = nullptr; ID3D11ShaderResourceView* srv = nullptr; std::vector<InstChunk> chunks; };
    struct Item { int mesh; M4 world; Material mat; uint32_t flags; int inst = -1; uint32_t instFirst = 0, instCount = 0; bool identity = true; Aabb ibox{}; };
    struct Rec { int item; int chunk; uint32_t mask; float dist; };
    enum PassKind { PASS_MAIN, PASS_MIRROR, PASS_CSM, PASS_COCKPIT };
    struct Pass {
        PassKind kind; std::vector<ViewGpu> views; std::vector<Frustum> fr; std::vector<D3D11_VIEWPORT> vps;
        int interiorView = -1;            // mirror pass: the interior mirror's view (also draws the cabin)
        V3 lodEye; bool arraySlices = false; // shadow: views go to array slices (RT index) instead of viewports
        ID3D11DepthStencilView* const* sliceDsv = nullptr;
    };

    bool CreateTargets();
    void ReleaseTargets();
    bool CreateShadowTargets();
    void ReleaseShadowTargets();
    bool CreateMirrorTargets();
    void ReleaseMirrorTargets();
    bool Compile(const std::string& file, const char* entry, const char* target, ID3DBlob** out, bool multiView);
    void ExpandInstanced();
    void RenderPass(Pass& p);
    void DrawRecords(Pass& p, std::vector<Rec>& recs, int phase);
    void SetupCascades(Pass& p);
    void SetupCockpitShadow(Pass& p);
    void SetupMirrors(Pass& p, bool drawMain, bool drawInterior);
    void SkyPass();
    void PostPass();
    void UpdateTimers();
    static Frustum MakeFrustum(const M4& vp, bool ortho, const V3& eye, float maxDist);
    static bool Visible(const Frustum& f, const Aabb& b, float* dist);

    HWND hwnd_ = nullptr;
    ID3D11Device* dev_ = nullptr; ID3D11DeviceContext* ctx_ = nullptr; IDXGISwapChain1* sc_ = nullptr;
    bool tearing_ = false, multiView_ = false, forceMultiPass_ = false, offscreen_ = false;
    int w_ = 0, h_ = 0, winW_ = 0, winH_ = 0, msaa_ = 4, frame_ = 0, debugView_ = 0;
    Quality q_; float resScale_ = 1;
    // final + HDR targets
    ID3D11RenderTargetView* bbRtv_ = nullptr; ID3D11RenderTargetView* bbRtvSrgb_ = nullptr;
    ID3D11Texture2D* offTex_ = nullptr;
    ID3D11Texture2D* hdrMs_ = nullptr; ID3D11RenderTargetView* hdrMsRtv_ = nullptr;
    ID3D11Texture2D* hdr_ = nullptr; ID3D11ShaderResourceView* hdrSrv_ = nullptr;
    ID3D11Texture2D* depth_ = nullptr; ID3D11DepthStencilView* dsv_ = nullptr;
    static const int kBloom = 6;
    ID3D11Texture2D* bloomTex_[kBloom] = {}; ID3D11RenderTargetView* bloomRtv_[kBloom] = {}; ID3D11ShaderResourceView* bloomSrv_[kBloom] = {};
    int bloomW_[kBloom] = {}, bloomH_[kBloom] = {};
    // eye adaptation: the smallest bloom level is copied to a staging ring and read back a few frames later
    static const int kEye = 3;
    ID3D11Texture2D* eyeStage_[kEye] = {}; bool eyeBusy_[kEye] = {};
    float eyeAdapt_ = 1, eyeKey_ = 0; double eyeT_ = -1; std::vector<float> eyeLum_;
    void EyeAdaptation();
    // shadows
    ID3D11Texture2D* csmTex_ = nullptr; ID3D11DepthStencilView* csmDsvAll_ = nullptr; ID3D11DepthStencilView* csmDsv_[4] = {}; ID3D11ShaderResourceView* csmSrv_ = nullptr;
    ID3D11Texture2D* cpTex_ = nullptr; ID3D11DepthStencilView* cpDsv_ = nullptr; ID3D11ShaderResourceView* cpSrv_ = nullptr;
    int csmRes_ = 0, cpRes_ = 0, csmCount_ = 0;
    // mirrors
    ID3D11Texture2D* mirTex_ = nullptr; ID3D11RenderTargetView* mirRtv_ = nullptr; ID3D11ShaderResourceView* mirSrv_ = nullptr;
    ID3D11Texture2D* mirDepth_ = nullptr; ID3D11DepthStencilView* mirDsv_ = nullptr; int mirW_ = 0, mirH_ = 0;
    M4 mirrorVP_[kMirrorSlots]; bool mirrorOn_[kMirrorSlots] = {}; float mirrorConvex_[kMirrorSlots] = {1, 1, 1, 1}; F4 mirrorPlane3_{};
    // sky
    ID3D11Texture2D* skyTex_ = nullptr; ID3D11RenderTargetView* skyRtv_ = nullptr; ID3D11ShaderResourceView* skySrv_ = nullptr;
    ID3D11Texture2D* irrTex_ = nullptr; ID3D11RenderTargetView* irrRtv_ = nullptr; ID3D11ShaderResourceView* irrSrv_ = nullptr;
    // displays
    ID3D11Texture2D* dispTex_ = nullptr; ID3D11RenderTargetView* dispRtv_ = nullptr; ID3D11ShaderResourceView* dispSrv_ = nullptr;
    // material textures (t10..), noise
    std::vector<ID3D11ShaderResourceView*> matSrv_; ID3D11ShaderResourceView* noiseSrv_ = nullptr;
    // shaders
    ID3D11VertexShader* vsLit_[2] = {}; ID3D11PixelShader* psLit_ = nullptr; ID3D11InputLayout* layout_ = nullptr;
    ID3D11VertexShader* vsShadow_[2] = {}; ID3D11PixelShader* psShadowAlpha_ = nullptr;
    ID3D11VertexShader* vsSky_[2] = {}; ID3D11PixelShader* psSky_ = nullptr;
    ID3D11VertexShader* vsFull_ = nullptr; ID3D11PixelShader* psSkyLut_ = nullptr; ID3D11PixelShader* psIrr_ = nullptr;
    ID3D11PixelShader* psDown_ = nullptr; ID3D11PixelShader* psDownFirst_ = nullptr; ID3D11PixelShader* psUp_ = nullptr; ID3D11PixelShader* psTone_ = nullptr;
    // state
    ID3D11Buffer* cbFrame_ = nullptr; ID3D11Buffer* cbView_ = nullptr; ID3D11Buffer* cbObj_ = nullptr; ID3D11Buffer* cbPost_ = nullptr;
    ID3D11RasterizerState* rs_ = nullptr; ID3D11RasterizerState* rsShadow_ = nullptr; ID3D11RasterizerState* rsNoMs_ = nullptr;
    ID3D11DepthStencilState* dsLess_ = nullptr; ID3D11DepthStencilState* dsOff_ = nullptr; ID3D11DepthStencilState* dsSky_ = nullptr;
    ID3D11DepthStencilState* dsNoWrite_ = nullptr; ID3D11DepthStencilState* dsShadow_ = nullptr;
    ID3D11SamplerState* sampWrap_ = nullptr; ID3D11SamplerState* sampClamp_ = nullptr; ID3D11SamplerState* sampCmp_ = nullptr;
    ID3D11SamplerState* sampPoint_ = nullptr; ID3D11SamplerState* sampSky_ = nullptr; ID3D11SamplerState* sampAniClamp_ = nullptr; ID3D11SamplerState* sampRoad_ = nullptr;
    ID3D11BlendState* blendOff_ = nullptr; ID3D11BlendState* blendA2C_ = nullptr; ID3D11BlendState* blendPremul_ = nullptr; ID3D11BlendState* blendAdd_ = nullptr;
    // GPU timing
    static const int kTq = 5, kTs = 7;
    ID3D11Query* tqDisjoint_[kTq] = {}; ID3D11Query* tq_[kTq][kTs] = {}; bool tqUsed_[kTq] = {};
    GpuTimes gpu_; double gpuTotalAvg_ = 0;
    int drawCalls_ = 0, drawCallsCur_ = 0;
    std::vector<GMesh> meshes_;
    std::vector<InstSet> inst_;
    std::vector<Item> items_;
    std::vector<Rec> recs_;
    std::vector<ID3D11ShaderResourceView*> userTex_; int userTexSlot_[4] = {-1, -1, -1, -1};
    ID3D11DeviceContext1* ctx1_ = nullptr; ID3D11Buffer* cbRing_ = nullptr;
    static const UINT kRingSlots = 8192; UINT ringPos_ = 0; bool ringFirst_ = true;
    std::vector<CbObjPad> objTmp_; std::vector<int> recTmp_;
    FrameParams fp_;
    V3 sunColor_; double sunE_ = 0;
    M4 csmVP_[4]; float csmTexel_[4] = {}, csmRange_[4] = {}; M4 cockpitVP_; float cpTexel_ = 0, cpRange_ = 0;
    struct PendingInst { int set; InstLod lods[4]; int n; };
    std::vector<PendingInst> pendingInst_;
    std::string err_;
    bool deviceLost_ = false; std::string adapter_; size_t vramMB_ = 0;
    uint64_t shaderHash_ = 0;
    bool gpuSample_ = false; double dynEma_ = 0; int dynHold_ = 0;   // dynamic resolution controller
    // polish 2: particles, depth SRV (motion blur, sun shafts), quarter-res sun shaft targets, post-fx constants
    std::vector<float> partCpu_; ID3D11Buffer* partBuf_ = nullptr; ID3D11ShaderResourceView* partSrv_ = nullptr; int partCap_ = 0;
    ID3D11VertexShader* vsPart_[2] = {}; ID3D11PixelShader* psPart_ = nullptr;
    ID3D11PixelShader* psShaftMask_ = nullptr; ID3D11PixelShader* psShaftBlur_ = nullptr; ID3D11PixelShader* psToneFx_ = nullptr;
    ID3D11ShaderResourceView* depthSrv_ = nullptr;
    ID3D11Texture2D* shaftTex_[2] = {}; ID3D11RenderTargetView* shaftRtv_[2] = {}; ID3D11ShaderResourceView* shaftSrv_[2] = {}; int shaftW_ = 0, shaftH_ = 0;
    ID3D11Buffer* cbFx_ = nullptr; bool shaftsOn_ = false;
    V3 prevEye_; double prevEyeT_ = -1; V3 eyeVel_;
    void DrawParticles(Pass& p);
};
