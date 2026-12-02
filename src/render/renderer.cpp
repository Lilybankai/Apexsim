#include "renderer.h"
#include "texture.h"
#include <d3dcompiler.h>
#include <wincodec.h>
#include <algorithm>
#include <cstring>
#include <cstdlib>
#include "../core/ini.h"

#define SAFE_RELEASE(x) do { if (x) { (x)->Release(); (x) = nullptr; } } while (0)

// ---- constant buffers (must match data/shaders/common.hlsli) ----
struct CbFrame {
    F4 sunDir, sunColor, fog, misc;
    M4 shadowVP[4];
    F4 cascadeInfo[4];
    F4 shadowParams;
    M4 cockpitVP; F4 cockpitInfo;
    M4 mirrorVP[4]; F4 mirrorInfo;
    F4 groundAlbedo, wind, grade, wb, eyeMain;
    F4 mirrorPlane3;      // interior mirror: re-aimed glass plane (xyz normal, w = n.p; 0 = off)
};
static const int kMaxViews = 8;
using CbObj = Renderer::CbObjGpu;
struct CbPost { F4 a, b; };
// post effects (must match cbuffer Fx in post.hlsl): per main view the translated "shutter-open" view-projection
// (motion blur), its viewport in HDR pixels, the sun position in NDC (sun shafts) + blur weight
struct CbFx { M4 prevVP[3]; M4 worldToCar; F4 rect[3]; F4 sun[3]; F4 fx, fx2; };
static const double kShutter = 1.0 / 100.0;   // motion blur exposure (s); particles.cpp streaks use the same
// APEXSIM_FXDBG (profiling, A/B): bits 1 no motion blur, 2 no sun shafts, 4 no particles
static const int kFxDbg = [] { const char* e = std::getenv("APEXSIM_FXDBG"); return e ? std::atoi(e) : 0; }();

static const char* kMatNames[] = {"asphalt", "concrete", "grass", "dirt", "gravel", "rock", "bark", "leaves", "fabric"};
static const int kMatCount = 9, kMatSlot0 = 10;

static M4 Inverse(const M4& M) {
    const float* m = &M.m[0][0]; double inv[16];
    inv[0] = (double)m[5]*m[10]*m[15]-(double)m[5]*m[11]*m[14]-(double)m[9]*m[6]*m[15]+(double)m[9]*m[7]*m[14]+(double)m[13]*m[6]*m[11]-(double)m[13]*m[7]*m[10];
    inv[4] = -(double)m[4]*m[10]*m[15]+(double)m[4]*m[11]*m[14]+(double)m[8]*m[6]*m[15]-(double)m[8]*m[7]*m[14]-(double)m[12]*m[6]*m[11]+(double)m[12]*m[7]*m[10];
    inv[8] = (double)m[4]*m[9]*m[15]-(double)m[4]*m[11]*m[13]-(double)m[8]*m[5]*m[15]+(double)m[8]*m[7]*m[13]+(double)m[12]*m[5]*m[11]-(double)m[12]*m[7]*m[9];
    inv[12] = -(double)m[4]*m[9]*m[14]+(double)m[4]*m[10]*m[13]+(double)m[8]*m[5]*m[14]-(double)m[8]*m[6]*m[13]-(double)m[12]*m[5]*m[10]+(double)m[12]*m[6]*m[9];
    inv[1] = -(double)m[1]*m[10]*m[15]+(double)m[1]*m[11]*m[14]+(double)m[9]*m[2]*m[15]-(double)m[9]*m[3]*m[14]-(double)m[13]*m[2]*m[11]+(double)m[13]*m[3]*m[10];
    inv[5] = (double)m[0]*m[10]*m[15]-(double)m[0]*m[11]*m[14]-(double)m[8]*m[2]*m[15]+(double)m[8]*m[3]*m[14]+(double)m[12]*m[2]*m[11]-(double)m[12]*m[3]*m[10];
    inv[9] = -(double)m[0]*m[9]*m[15]+(double)m[0]*m[11]*m[13]+(double)m[8]*m[1]*m[15]-(double)m[8]*m[3]*m[13]-(double)m[12]*m[1]*m[11]+(double)m[12]*m[3]*m[9];
    inv[13] = (double)m[0]*m[9]*m[14]-(double)m[0]*m[10]*m[13]-(double)m[8]*m[1]*m[14]+(double)m[8]*m[2]*m[13]+(double)m[12]*m[1]*m[10]-(double)m[12]*m[2]*m[9];
    inv[2] = (double)m[1]*m[6]*m[15]-(double)m[1]*m[7]*m[14]-(double)m[5]*m[2]*m[15]+(double)m[5]*m[3]*m[14]+(double)m[13]*m[2]*m[7]-(double)m[13]*m[3]*m[6];
    inv[6] = -(double)m[0]*m[6]*m[15]+(double)m[0]*m[7]*m[14]+(double)m[4]*m[2]*m[15]-(double)m[4]*m[3]*m[14]-(double)m[12]*m[2]*m[7]+(double)m[12]*m[3]*m[6];
    inv[10] = (double)m[0]*m[5]*m[15]-(double)m[0]*m[7]*m[13]-(double)m[4]*m[1]*m[15]+(double)m[4]*m[3]*m[13]+(double)m[12]*m[1]*m[7]-(double)m[12]*m[3]*m[5];
    inv[14] = -(double)m[0]*m[5]*m[14]+(double)m[0]*m[6]*m[13]+(double)m[4]*m[1]*m[14]-(double)m[4]*m[2]*m[13]-(double)m[12]*m[1]*m[6]+(double)m[12]*m[2]*m[5];
    inv[3] = -(double)m[1]*m[6]*m[11]+(double)m[1]*m[7]*m[10]+(double)m[5]*m[2]*m[11]-(double)m[5]*m[3]*m[10]-(double)m[9]*m[2]*m[7]+(double)m[9]*m[3]*m[6];
    inv[7] = (double)m[0]*m[6]*m[11]-(double)m[0]*m[7]*m[10]-(double)m[4]*m[2]*m[11]+(double)m[4]*m[3]*m[10]+(double)m[8]*m[2]*m[7]-(double)m[8]*m[3]*m[6];
    inv[11] = -(double)m[0]*m[5]*m[11]+(double)m[0]*m[7]*m[9]+(double)m[4]*m[1]*m[11]-(double)m[4]*m[3]*m[9]-(double)m[8]*m[1]*m[7]+(double)m[8]*m[3]*m[5];
    inv[15] = (double)m[0]*m[5]*m[10]-(double)m[0]*m[6]*m[9]-(double)m[4]*m[1]*m[10]+(double)m[4]*m[2]*m[9]+(double)m[8]*m[1]*m[6]-(double)m[8]*m[2]*m[5];
    double det = m[0]*inv[0]+m[1]*inv[4]+m[2]*inv[8]+m[3]*inv[12];
    M4 r; if (det == 0) return M4::Identity();
    for (int i = 0; i < 16; i++) (&r.m[0][0])[i] = (float)(inv[i] / det);
    return r;
}

static F4 ToF4(const V3& v, double w = 0) { return {(float)v.x, (float)v.y, (float)v.z, (float)w}; }
static V3 XfPoint(const M4& m, const V3& p) {
    double x = p.x * m.m[0][0] + p.y * m.m[1][0] + p.z * m.m[2][0] + m.m[3][0];
    double y = p.x * m.m[0][1] + p.y * m.m[1][1] + p.z * m.m[2][1] + m.m[3][1];
    double z = p.x * m.m[0][2] + p.y * m.m[1][2] + p.z * m.m[2][2] + m.m[3][2];
    double w = p.x * m.m[0][3] + p.y * m.m[1][3] + p.z * m.m[2][3] + m.m[3][3];
    return V3{x, y, z} / (std::fabs(w) > 1e-12 ? w : 1.0);
}
// world -> view for an orthonormal basis (r, u, f) at origin o (row-vector convention)
static M4 BasisView(const V3& o, const V3& r, const V3& u, const V3& f) {
    M4 v = M4::Identity();
    v.m[0][0] = (float)r.x; v.m[1][0] = (float)r.y; v.m[2][0] = (float)r.z; v.m[3][0] = (float)-Dot(r, o);
    v.m[0][1] = (float)u.x; v.m[1][1] = (float)u.y; v.m[2][1] = (float)u.z; v.m[3][1] = (float)-Dot(u, o);
    v.m[0][2] = (float)f.x; v.m[1][2] = (float)f.y; v.m[2][2] = (float)f.z; v.m[3][2] = (float)-Dot(f, o);
    return v;
}
static M4 Ortho(double rx, double ry, double zn, double zf) {
    M4 p = M4::Identity();
    p.m[0][0] = (float)(1 / rx); p.m[1][1] = (float)(1 / ry); p.m[2][2] = (float)(1 / (zf - zn)); p.m[3][2] = (float)(-zn / (zf - zn));
    return p;
}
static M4 ProjOffCenterRevInf(double l, double r, double b, double t, double n) {
    M4 p;
    p.m[0][0] = (float)(2 * n / (r - l)); p.m[1][1] = (float)(2 * n / (t - b));
    p.m[2][0] = (float)((l + r) / (l - r)); p.m[2][1] = (float)((t + b) / (b - t));
    p.m[2][2] = 0; p.m[2][3] = 1; p.m[3][2] = (float)n;
    return p;
}

// ---- atmosphere (CPU side: sun transmittance; the sky itself is computed on the GPU, same constants) ----
static V3 SunTransmittance(double cosZ, double altitude) {
    const double Re = 6360e3, Ra = 6460e3;
    const V3 bR{5.802e-6, 13.558e-6, 33.1e-6}, bO{0.650e-6, 1.881e-6, 0.085e-6};
    const double bM = 4.40e-6;
    double r0 = Re + altitude;
    double mu = cosZ;
    double disc = r0 * r0 * (mu * mu - 1) + Ra * Ra;
    if (disc < 0) return {0, 0, 0};
    double tTop = -r0 * mu + std::sqrt(disc);
    // ground hit?
    double dg = r0 * r0 * (mu * mu - 1) + Re * Re;
    if (dg > 0 && -r0 * mu - std::sqrt(dg) > 0) return {0, 0, 0};
    const int N = 64; V3 od{};
    for (int i = 0; i < N; i++) {
        double t = (i + 0.5) / N * tTop;
        double r = std::sqrt(r0 * r0 + t * t + 2 * r0 * t * mu), h = r - Re;
        double dR = std::exp(-h / 8000), dM = std::exp(-h / 1200), dO = std::max(0.0, 1 - std::fabs(h - 25000) / 15000);
        od += (bR * dR + V3{bM, bM, bM} * dM + bO * dO) * (tTop / N);
    }
    return {std::exp(-od.x), std::exp(-od.y), std::exp(-od.z)};
}

Quality Quality::Preset(int p) {
    Quality q; q.preset = p;
    switch (p) {
        case 0: // Low: GTX 1660 class at 1080p
            q.msaa = 2; q.shadowRes = 1024; q.cascades = 2; q.shadowDist = 110; q.pcfTaps = 4; q.pcss = false;
            q.cockpitShadowRes = 1024; q.mirrorW = 320; q.mirrorH = 112; q.mirrorEvery = 2; q.mirrorDist = 180;
            q.vegDensity = 0.45f; q.vegDist = 900; q.grassDist = 0; q.aniso = 4; q.roadAniso = 4; q.bloom = true; q.cloudShadows = false; q.cheapRoad = true; q.interiorMirror = false;
            q.vegLod0 = 18; q.vegLod1 = 60; q.vegImp = 120;
            q.particleMax = 600; q.motes = 0; q.motionBlur = 0; q.sunShafts = false; q.grain = 0; break;
        case 1: // Medium
            q.msaa = 4; q.shadowRes = 2048; q.cascades = 3; q.shadowDist = 160; q.pcfTaps = 8; q.pcss = false;
            q.cockpitShadowRes = 1024; q.mirrorW = 400; q.mirrorH = 140; q.mirrorEvery = 1; q.mirrorDist = 250;
            q.vegDensity = 0.7f; q.vegDist = 1200; q.grassDist = 30; q.aniso = 8;
            q.vegLod0 = 24; q.vegLod1 = 80; q.vegImp = 160;
            q.particleMax = 1500; q.motes = 350; q.motionBlur = 6; q.sunShafts = true; break;
        case 3: // Ultra
            q.msaa = 4; q.shadowRes = 3072; q.cascades = 4; q.shadowDist = 260; q.pcfTaps = 16; q.pcss = true;
            q.cockpitShadowRes = 2048; q.mirrorW = 576; q.mirrorH = 200; q.mirrorEvery = 1; q.mirrorDist = 400;
            q.vegDensity = 1.0f; q.vegDist = 1800; q.grassDist = 60; q.aniso = 8;
            q.vegLod0 = 36; q.vegLod1 = 120; q.vegImp = 240;
            q.particleMax = 4000; q.motes = 1000; q.motionBlur = 12; break;
        default: // High
            q.preset = 2; break;
    }
    return q;
}

// ------------------------------------------------------------------------------------------------
bool Renderer::Init(HWND hwnd, const Quality& q, int offW, int offH) {
    hwnd_ = hwnd; q_ = q; msaa_ = q.msaa; resScale_ = q.resScale;
    RECT rc; GetClientRect(hwnd, &rc); winW_ = std::max(1L, rc.right - rc.left); winH_ = std::max(1L, rc.bottom - rc.top);
    offscreen_ = offW > 0 && offH > 0;
    w_ = offscreen_ ? offW : winW_; h_ = offscreen_ ? offH : winH_;
    UINT flags = 0;
#ifdef _DEBUG
    flags |= D3D11_CREATE_DEVICE_DEBUG;
#endif
    D3D_FEATURE_LEVEL fl[] = {D3D_FEATURE_LEVEL_11_1, D3D_FEATURE_LEVEL_11_0};
    if (FAILED(D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, flags, fl, 2, D3D11_SDK_VERSION, &dev_, nullptr, &ctx_))) {
        err_ = "D3D11CreateDevice failed"; return false;
    }
    D3D11_FEATURE_DATA_D3D11_OPTIONS3 o3{};
    if (SUCCEEDED(dev_->CheckFeatureSupport(D3D11_FEATURE_D3D11_OPTIONS3, &o3, sizeof o3))) multiView_ = o3.VPAndRTArrayIndexFromAnyShaderFeedingRasterizer != FALSE;
    IDXGIDevice* dd = nullptr; dev_->QueryInterface(&dd);
    IDXGIAdapter* ad = nullptr; dd->GetAdapter(&ad);
    { DXGI_ADAPTER_DESC adesc{}; if (SUCCEEDED(ad->GetDesc(&adesc))) { for (wchar_t* c = adesc.Description; *c; c++) adapter_ += (*c < 128 ? (char)*c : '?'); vramMB_ = adesc.DedicatedVideoMemory >> 20; } }
    IDXGIFactory2* fac = nullptr; ad->GetParent(__uuidof(IDXGIFactory2), (void**)&fac);
    IDXGIFactory5* f5 = nullptr;
    if (SUCCEEDED(fac->QueryInterface(&f5))) { BOOL t = FALSE; f5->CheckFeatureSupport(DXGI_FEATURE_PRESENT_ALLOW_TEARING, &t, sizeof t); tearing_ = t; f5->Release(); }
    DXGI_SWAP_CHAIN_DESC1 sd{};
    sd.Width = winW_; sd.Height = winH_; sd.Format = DXGI_FORMAT_R8G8B8A8_UNORM; sd.SampleDesc.Count = 1;
    sd.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT; sd.BufferCount = 3; sd.SwapEffect = DXGI_SWAP_EFFECT_FLIP_DISCARD;
    sd.Flags = tearing_ ? DXGI_SWAP_CHAIN_FLAG_ALLOW_TEARING : 0;
    HRESULT hr = fac->CreateSwapChainForHwnd(dev_, hwnd, &sd, nullptr, nullptr, &sc_);
    fac->MakeWindowAssociation(hwnd, DXGI_MWA_NO_ALT_ENTER);
    fac->Release(); ad->Release(); dd->Release();
    if (FAILED(hr)) { err_ = "CreateSwapChain failed"; return false; }

    D3D11_BUFFER_DESC bd{}; bd.Usage = D3D11_USAGE_DYNAMIC; bd.BindFlags = D3D11_BIND_CONSTANT_BUFFER; bd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    bd.ByteWidth = sizeof(CbFrame); dev_->CreateBuffer(&bd, nullptr, &cbFrame_);
    bd.ByteWidth = sizeof(ViewGpu) * kMaxViews; dev_->CreateBuffer(&bd, nullptr, &cbView_);
    bd.ByteWidth = sizeof(CbObj); dev_->CreateBuffer(&bd, nullptr, &cbObj_);
    bd.ByteWidth = sizeof(CbPost); dev_->CreateBuffer(&bd, nullptr, &cbPost_);
    bd.ByteWidth = (sizeof(CbFx) + 15) / 16 * 16; dev_->CreateBuffer(&bd, nullptr, &cbFx_);
    {   // per-draw constants ring (D3D11.1 constant buffer offsets + NO_OVERWRITE maps): one Map per pass instead of per draw
        D3D11_FEATURE_DATA_D3D11_OPTIONS o{};
        if (SUCCEEDED(dev_->CheckFeatureSupport(D3D11_FEATURE_D3D11_OPTIONS, &o, sizeof o)) && o.ConstantBufferOffsetting && o.MapNoOverwriteOnDynamicConstantBuffer &&
            SUCCEEDED(ctx_->QueryInterface(__uuidof(ID3D11DeviceContext1), (void**)&ctx1_))) {
            bd.ByteWidth = sizeof(CbObjPad) * kRingSlots;
            if (FAILED(dev_->CreateBuffer(&bd, nullptr, &cbRing_))) { cbRing_ = nullptr; }
        }
    }

    D3D11_RASTERIZER_DESC rd{}; rd.FillMode = D3D11_FILL_SOLID; rd.CullMode = D3D11_CULL_NONE; rd.DepthClipEnable = TRUE;
    rd.MultisampleEnable = TRUE;
    dev_->CreateRasterizerState(&rd, &rs_);
    rd.MultisampleEnable = FALSE; dev_->CreateRasterizerState(&rd, &rsNoMs_);
    rd.DepthClipEnable = FALSE; rd.DepthBias = 600; rd.SlopeScaledDepthBias = 1.6f; rd.DepthBiasClamp = 0.004f;
    dev_->CreateRasterizerState(&rd, &rsShadow_);
    D3D11_DEPTH_STENCIL_DESC ds{}; ds.DepthEnable = TRUE; ds.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ALL; ds.DepthFunc = D3D11_COMPARISON_GREATER_EQUAL; // reversed Z
    dev_->CreateDepthStencilState(&ds, &dsLess_);
    ds.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ZERO; dev_->CreateDepthStencilState(&ds, &dsNoWrite_);
    ds.DepthFunc = D3D11_COMPARISON_EQUAL; dev_->CreateDepthStencilState(&ds, &dsSky_);
    ds.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ALL; ds.DepthFunc = D3D11_COMPARISON_LESS_EQUAL; dev_->CreateDepthStencilState(&ds, &dsShadow_);
    ds.DepthEnable = FALSE; ds.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ZERO;
    dev_->CreateDepthStencilState(&ds, &dsOff_);
    D3D11_SAMPLER_DESC sm{}; sm.Filter = D3D11_FILTER_ANISOTROPIC; sm.MaxAnisotropy = std::clamp(q.aniso, 1, 16);
    sm.AddressU = sm.AddressV = sm.AddressW = D3D11_TEXTURE_ADDRESS_WRAP; sm.MaxLOD = D3D11_FLOAT32_MAX;
    dev_->CreateSamplerState(&sm, &sampWrap_);
    sm.Filter = D3D11_FILTER_MIN_MAG_MIP_LINEAR; sm.AddressU = sm.AddressV = sm.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
    dev_->CreateSamplerState(&sm, &sampClamp_);
    sm.AddressU = D3D11_TEXTURE_ADDRESS_WRAP; dev_->CreateSamplerState(&sm, &sampSky_);
    {   // road surfaces (asphalt, kerbs, verges): their own anisotropy. From a ~1 m eye the road 10-20 m ahead is seen
        // at 10:1-20:1, so at 8x its grain blurs along the direction of travel exactly where it should stream past
        D3D11_SAMPLER_DESC sr{}; sr.Filter = D3D11_FILTER_ANISOTROPIC; sr.MaxAnisotropy = std::clamp(q.roadAniso, 1, 16); sr.MaxLOD = D3D11_FLOAT32_MAX;
        sr.AddressU = sr.AddressV = sr.AddressW = D3D11_TEXTURE_ADDRESS_WRAP; dev_->CreateSamplerState(&sr, &sampRoad_);
    }
    {   // anisotropic + clamp: the live car screens (atlas with mips, seen at an angle)
        D3D11_SAMPLER_DESC sa{}; sa.Filter = D3D11_FILTER_ANISOTROPIC; sa.MaxAnisotropy = 8; sa.MaxLOD = D3D11_FLOAT32_MAX;
        sa.AddressU = sa.AddressV = sa.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP; dev_->CreateSamplerState(&sa, &sampAniClamp_);
    }
    sm.Filter = D3D11_FILTER_MIN_MAG_MIP_POINT; sm.AddressU = D3D11_TEXTURE_ADDRESS_CLAMP; dev_->CreateSamplerState(&sm, &sampPoint_);
    sm.Filter = D3D11_FILTER_COMPARISON_MIN_MAG_LINEAR_MIP_POINT; sm.ComparisonFunc = D3D11_COMPARISON_LESS_EQUAL;
    sm.AddressU = sm.AddressV = sm.AddressW = D3D11_TEXTURE_ADDRESS_BORDER; sm.BorderColor[0] = sm.BorderColor[1] = sm.BorderColor[2] = sm.BorderColor[3] = 1;
    dev_->CreateSamplerState(&sm, &sampCmp_);
    D3D11_BLEND_DESC bl{}; bl.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
    dev_->CreateBlendState(&bl, &blendOff_);
    bl.AlphaToCoverageEnable = TRUE; dev_->CreateBlendState(&bl, &blendA2C_); bl.AlphaToCoverageEnable = FALSE;
    auto& b = bl.RenderTarget[0]; b.BlendEnable = TRUE; b.SrcBlend = D3D11_BLEND_ONE; b.DestBlend = D3D11_BLEND_INV_SRC_ALPHA; b.BlendOp = D3D11_BLEND_OP_ADD;
    b.SrcBlendAlpha = D3D11_BLEND_ONE; b.DestBlendAlpha = D3D11_BLEND_INV_SRC_ALPHA; b.BlendOpAlpha = D3D11_BLEND_OP_ADD;
    dev_->CreateBlendState(&bl, &blendPremul_);
    b.DestBlend = D3D11_BLEND_ONE; b.DestBlendAlpha = D3D11_BLEND_ONE; dev_->CreateBlendState(&bl, &blendAdd_);

    for (int i = 0; i < kTq; i++) {
        D3D11_QUERY_DESC qd{D3D11_QUERY_TIMESTAMP_DISJOINT, 0}; dev_->CreateQuery(&qd, &tqDisjoint_[i]);
        qd.Query = D3D11_QUERY_TIMESTAMP; for (int j = 0; j < kTs; j++) dev_->CreateQuery(&qd, &tq_[i][j]);
    }

    // material textures (missing files fall back to neutral 1x1 textures)
    for (int k = 0; k < kMatCount; k++) {
        const char* suf[3] = {"_albedo.dds", "_normal.dds", "_rma.dds"};
        const uint32_t fb[3] = {0xFF606060u, 0xFF8080FFu, 0xFF80FFCCu};
        for (int j = 0; j < 3; j++) {
            ID3D11ShaderResourceView* s = LoadDDS(dev_, DataDir() + "textures\\" + kMatNames[k] + suf[j]);
            if (!s) s = MakeSolidTexture(dev_, fb[j]);
            matSrv_.push_back(s);
        }
    }
    noiseSrv_ = MakeNoiseTexture(dev_, ctx_, 512);

    // sky LUT (lat-long radiance, mips for rough reflections) + irradiance
    {
        D3D11_TEXTURE2D_DESC td{}; td.Width = 256; td.Height = 128; td.MipLevels = 0; td.ArraySize = 1; td.Format = DXGI_FORMAT_R16G16B16A16_FLOAT;
        td.SampleDesc.Count = 1; td.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE; td.MiscFlags = D3D11_RESOURCE_MISC_GENERATE_MIPS;
        dev_->CreateTexture2D(&td, nullptr, &skyTex_); dev_->CreateRenderTargetView(skyTex_, nullptr, &skyRtv_); dev_->CreateShaderResourceView(skyTex_, nullptr, &skySrv_);
        td.Width = 32; td.Height = 16; td.MipLevels = 1; td.MiscFlags = 0;
        dev_->CreateTexture2D(&td, nullptr, &irrTex_); dev_->CreateRenderTargetView(irrTex_, nullptr, &irrRtv_); dev_->CreateShaderResourceView(irrTex_, nullptr, &irrSrv_);
    }
    // live display atlas: ImGui writes gamma-space values (UNORM RTV), materials read it linearised (SRGB SRV)
    {
        D3D11_TEXTURE2D_DESC td{}; td.Width = kDispW; td.Height = kDispH; td.MipLevels = 0; td.ArraySize = 1; td.Format = DXGI_FORMAT_R8G8B8A8_TYPELESS;
        td.SampleDesc.Count = 1; td.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE; td.MiscFlags = D3D11_RESOURCE_MISC_GENERATE_MIPS;
        dev_->CreateTexture2D(&td, nullptr, &dispTex_);
        D3D11_RENDER_TARGET_VIEW_DESC rv{}; rv.Format = DXGI_FORMAT_R8G8B8A8_UNORM; rv.ViewDimension = D3D11_RTV_DIMENSION_TEXTURE2D;
        dev_->CreateRenderTargetView(dispTex_, &rv, &dispRtv_);
        D3D11_SHADER_RESOURCE_VIEW_DESC sv{}; sv.Format = DXGI_FORMAT_R8G8B8A8_UNORM_SRGB; sv.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D; sv.Texture2D.MipLevels = (UINT)-1;
        dev_->CreateShaderResourceView(dispTex_, &sv, &dispSrv_);
        float c[4] = {0, 0, 0, 1}; ctx_->ClearRenderTargetView(dispRtv_, c);
    }

    if (!ReloadShaders()) return false;
    if (!CreateShadowTargets() || !CreateMirrorTargets()) return false;
    return CreateTargets();
}

// Shader cache: compiled blobs keyed by a hash of every shader source file + entry point + variant, stored in
// shadercache next to the exe. A first start compiles (several seconds); later starts load in milliseconds.
static uint64_t Fnv(const void* d, size_t n, uint64_t h = 1469598103934665603ull) {
    const uint8_t* p = (const uint8_t*)d; for (size_t i = 0; i < n; i++) { h ^= p[i]; h *= 1099511628211ull; } return h;
}
static uint64_t ShaderSourceHash() {
    uint64_t h = 1469598103934665603ull;
    WIN32_FIND_DATAA fd; std::string dir = DataDir() + "shaders\\";
    std::vector<std::string> names;
    HANDLE f = FindFirstFileA((dir + "*.hlsl*").c_str(), &fd);
    if (f != INVALID_HANDLE_VALUE) { do names.push_back(fd.cFileName); while (FindNextFileA(f, &fd)); FindClose(f); }
    std::sort(names.begin(), names.end());
    for (auto& n : names) {
        h = Fnv(n.data(), n.size(), h);
        if (FILE* fp = fopen((dir + n).c_str(), "rb")) { char b[8192]; size_t k; while ((k = fread(b, 1, sizeof b, fp)) > 0) h = Fnv(b, k, h); fclose(fp); }
    }
    return h;
}

bool Renderer::Compile(const std::string& file, const char* entry, const char* target, ID3DBlob** out, bool mv) {
    char key[160]; snprintf(key, sizeof key, "%016llx_%s_%s_%s_%d.cso", (unsigned long long)shaderHash_, file.c_str(), entry, target, mv ? 1 : 0);
    std::string cdir = UserDir() + "shadercache\\", cpath = cdir + key;
    if (FILE* fp = fopen(cpath.c_str(), "rb")) {
        fseek(fp, 0, SEEK_END); long n = ftell(fp); fseek(fp, 0, SEEK_SET);
        if (n > 0 && SUCCEEDED(D3DCreateBlob((SIZE_T)n, out)) && fread((*out)->GetBufferPointer(), 1, (size_t)n, fp) == (size_t)n) { fclose(fp); return true; }
        if (*out) { (*out)->Release(); *out = nullptr; }
        fclose(fp);
    }
    std::string path = DataDir() + "shaders\\" + file;
    std::wstring wp(path.begin(), path.end());
    ID3DBlob* errs = nullptr;
    D3D_SHADER_MACRO defs[] = {{"MULTIVIEW", mv ? "1" : "0"}, {nullptr, nullptr}};
    HRESULT hr = D3DCompileFromFile(wp.c_str(), defs, D3D_COMPILE_STANDARD_FILE_INCLUDE, entry, target,
                                    D3DCOMPILE_OPTIMIZATION_LEVEL3, 0, out, &errs);
    if (FAILED(hr)) {
        err_ = path + " (" + entry + "): " + (errs ? std::string((const char*)errs->GetBufferPointer(), errs->GetBufferSize()) : std::string("file not found"));
        SAFE_RELEASE(errs); return false;
    }
    SAFE_RELEASE(errs);
    CreateDirectoryA(cdir.c_str(), nullptr);
    std::string tmp = cpath + ".tmp";
    if (FILE* fp = fopen(tmp.c_str(), "wb")) {
        bool ok = fwrite((*out)->GetBufferPointer(), 1, (*out)->GetBufferSize(), fp) == (*out)->GetBufferSize();
        fclose(fp);
        if (ok) MoveFileExA(tmp.c_str(), cpath.c_str(), MOVEFILE_REPLACE_EXISTING); else DeleteFileA(tmp.c_str());
    }
    return true;
}

bool Renderer::ReloadShaders() {
    shaderHash_ = ShaderSourceHash();
    {   // drop cache entries of older shader sources
        char pre[24]; snprintf(pre, sizeof pre, "%016llx_", (unsigned long long)shaderHash_);
        std::string cdir = UserDir() + "shadercache\\";
        WIN32_FIND_DATAA fd; HANDLE f = FindFirstFileA((cdir + "*.cso").c_str(), &fd);
        if (f != INVALID_HANDLE_VALUE) {
            do if (strncmp(fd.cFileName, pre, 17) != 0) DeleteFileA((cdir + fd.cFileName).c_str()); while (FindNextFileA(f, &fd));
            FindClose(f);
        }
    }
    struct Job { const char* file; const char* entry; const char* tgt; bool mv; ID3DBlob* blob = nullptr; };
    std::vector<Job> jobs = {
        {"lit.hlsl", "VSMain", "vs_5_0", false}, {"lit.hlsl", "VSMain", "vs_5_0", true}, {"lit.hlsl", "PSMain", "ps_5_0", false},
        {"shadow.hlsl", "VSShadow", "vs_5_0", false}, {"shadow.hlsl", "VSShadow", "vs_5_0", true}, {"shadow.hlsl", "PSShadowAlpha", "ps_5_0", false},
        {"sky.hlsl", "VSSky", "vs_5_0", false}, {"sky.hlsl", "VSSky", "vs_5_0", true}, {"sky.hlsl", "PSSky", "ps_5_0", false},
        {"sky.hlsl", "PSSkyLut", "ps_5_0", false}, {"sky.hlsl", "PSIrradiance", "ps_5_0", false},
        {"post.hlsl", "VSFull", "vs_5_0", false}, {"post.hlsl", "PSDownFirst", "ps_5_0", false}, {"post.hlsl", "PSDown", "ps_5_0", false},
        {"post.hlsl", "PSUp", "ps_5_0", false}, {"post.hlsl", "PSTone", "ps_5_0", false},
        {"particles.hlsl", "VSParticle", "vs_5_0", false}, {"particles.hlsl", "VSParticle", "vs_5_0", true}, {"particles.hlsl", "PSParticle", "ps_5_0", false},
        {"post.hlsl", "PSShaftMask", "ps_5_0", false}, {"post.hlsl", "PSShaftBlur", "ps_5_0", false},
        {"post.hlsl", "PSToneFx", "ps_5_0", false},
    };
    bool ok = true;
    for (auto& j : jobs) {
        if (j.mv && !multiView_) continue;
        if (!Compile(j.file, j.entry, j.tgt, &j.blob, j.mv)) { ok = false; break; }
    }
    if (!ok) { for (auto& j : jobs) SAFE_RELEASE(j.blob); return false; }
    for (int i = 0; i < 2; i++) { SAFE_RELEASE(vsLit_[i]); SAFE_RELEASE(vsShadow_[i]); SAFE_RELEASE(vsSky_[i]); }
    SAFE_RELEASE(psLit_); SAFE_RELEASE(layout_); SAFE_RELEASE(psShadowAlpha_); SAFE_RELEASE(psSky_); SAFE_RELEASE(psSkyLut_); SAFE_RELEASE(psIrr_);
    SAFE_RELEASE(vsFull_); SAFE_RELEASE(psDownFirst_); SAFE_RELEASE(psDown_); SAFE_RELEASE(psUp_); SAFE_RELEASE(psTone_);
    auto VS = [&](Job& j, ID3D11VertexShader** o) { if (j.blob) dev_->CreateVertexShader(j.blob->GetBufferPointer(), j.blob->GetBufferSize(), nullptr, o); };
    auto PS = [&](Job& j, ID3D11PixelShader** o) { if (j.blob) dev_->CreatePixelShader(j.blob->GetBufferPointer(), j.blob->GetBufferSize(), nullptr, o); };
    VS(jobs[0], &vsLit_[0]); VS(jobs[1], &vsLit_[1]); PS(jobs[2], &psLit_);
    VS(jobs[3], &vsShadow_[0]); VS(jobs[4], &vsShadow_[1]); PS(jobs[5], &psShadowAlpha_);
    VS(jobs[6], &vsSky_[0]); VS(jobs[7], &vsSky_[1]); PS(jobs[8], &psSky_); PS(jobs[9], &psSkyLut_); PS(jobs[10], &psIrr_);
    VS(jobs[11], &vsFull_); PS(jobs[12], &psDownFirst_); PS(jobs[13], &psDown_); PS(jobs[14], &psUp_); PS(jobs[15], &psTone_);
    for (int i = 0; i < 2; i++) SAFE_RELEASE(vsPart_[i]);
    SAFE_RELEASE(psPart_); SAFE_RELEASE(psShaftMask_); SAFE_RELEASE(psShaftBlur_); SAFE_RELEASE(psToneFx_);
    VS(jobs[16], &vsPart_[0]); VS(jobs[17], &vsPart_[1]); PS(jobs[18], &psPart_); PS(jobs[19], &psShaftMask_); PS(jobs[20], &psShaftBlur_);
    PS(jobs[21], &psToneFx_);
    D3D11_INPUT_ELEMENT_DESC il[] = {
        {"POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, 0, D3D11_INPUT_PER_VERTEX_DATA, 0},
        {"NORMAL", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0},
        {"TEXCOORD", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, 24, D3D11_INPUT_PER_VERTEX_DATA, 0},
        {"COLOR", 0, DXGI_FORMAT_R8G8B8A8_UNORM, 0, 36, D3D11_INPUT_PER_VERTEX_DATA, 0},
    };
    dev_->CreateInputLayout(il, 4, jobs[0].blob->GetBufferPointer(), jobs[0].blob->GetBufferSize(), &layout_);
    for (auto& j : jobs) SAFE_RELEASE(j.blob);
    return true;
}

bool Renderer::CreateTargets() {
    if (offscreen_) {
        D3D11_TEXTURE2D_DESC td{}; td.Width = w_; td.Height = h_; td.MipLevels = 1; td.ArraySize = 1; td.Format = DXGI_FORMAT_R8G8B8A8_TYPELESS;
        td.SampleDesc.Count = 1; td.BindFlags = D3D11_BIND_RENDER_TARGET;
        if (FAILED(dev_->CreateTexture2D(&td, nullptr, &offTex_))) { err_ = "offscreen target"; return false; }
        D3D11_RENDER_TARGET_VIEW_DESC rv{}; rv.ViewDimension = D3D11_RTV_DIMENSION_TEXTURE2D;
        rv.Format = DXGI_FORMAT_R8G8B8A8_UNORM_SRGB; dev_->CreateRenderTargetView(offTex_, &rv, &bbRtvSrgb_);
        ID3D11Texture2D* bb = nullptr; sc_->GetBuffer(0, __uuidof(ID3D11Texture2D), (void**)&bb);
        rv.Format = DXGI_FORMAT_R8G8B8A8_UNORM; dev_->CreateRenderTargetView(bb, &rv, &bbRtv_); bb->Release();
    } else {
        ID3D11Texture2D* bb = nullptr;
        sc_->GetBuffer(0, __uuidof(ID3D11Texture2D), (void**)&bb);
        D3D11_RENDER_TARGET_VIEW_DESC rv{}; rv.ViewDimension = D3D11_RTV_DIMENSION_TEXTURE2D;
        rv.Format = DXGI_FORMAT_R8G8B8A8_UNORM; dev_->CreateRenderTargetView(bb, &rv, &bbRtv_);
        rv.Format = DXGI_FORMAT_R8G8B8A8_UNORM_SRGB; dev_->CreateRenderTargetView(bb, &rv, &bbRtvSrgb_);
        bb->Release();
    }
    UINT q = 0;
    int samples = q_.msaa;
    while (samples > 1 && (FAILED(dev_->CheckMultisampleQualityLevels(DXGI_FORMAT_R11G11B10_FLOAT, samples, &q)) || q == 0)) samples /= 2;
    msaa_ = std::max(1, samples);
    D3D11_TEXTURE2D_DESC td{}; td.Width = w_; td.Height = h_; td.MipLevels = 1; td.ArraySize = 1;
    td.Format = DXGI_FORMAT_R11G11B10_FLOAT; td.SampleDesc.Count = msaa_; td.BindFlags = D3D11_BIND_RENDER_TARGET | (msaa_ == 1 ? D3D11_BIND_SHADER_RESOURCE : 0);
    if (FAILED(dev_->CreateTexture2D(&td, nullptr, &hdrMs_))) { err_ = "HDR target"; return false; }
    dev_->CreateRenderTargetView(hdrMs_, nullptr, &hdrMsRtv_);
    if (msaa_ > 1) {
        td.SampleDesc.Count = 1; td.BindFlags = D3D11_BIND_SHADER_RESOURCE;
        dev_->CreateTexture2D(&td, nullptr, &hdr_);
    } else { hdr_ = hdrMs_; hdr_->AddRef(); }
    dev_->CreateShaderResourceView(hdr_, nullptr, &hdrSrv_);
    // depth is also read by the post passes (motion blur, sun shaft mask): typeless with a float SRV
    td.Format = DXGI_FORMAT_R32_TYPELESS; td.SampleDesc.Count = msaa_; td.BindFlags = D3D11_BIND_DEPTH_STENCIL | D3D11_BIND_SHADER_RESOURCE;
    dev_->CreateTexture2D(&td, nullptr, &depth_);
    {
        D3D11_DEPTH_STENCIL_VIEW_DESC dv{}; dv.Format = DXGI_FORMAT_D32_FLOAT;
        dv.ViewDimension = msaa_ > 1 ? D3D11_DSV_DIMENSION_TEXTURE2DMS : D3D11_DSV_DIMENSION_TEXTURE2D;
        dev_->CreateDepthStencilView(depth_, &dv, &dsv_);
        D3D11_SHADER_RESOURCE_VIEW_DESC sv{}; sv.Format = DXGI_FORMAT_R32_FLOAT;
        sv.ViewDimension = msaa_ > 1 ? D3D11_SRV_DIMENSION_TEXTURE2DMS : D3D11_SRV_DIMENSION_TEXTURE2D; sv.Texture2D.MipLevels = 1;
        if (msaa_ > 1) dev_->CreateShaderResourceView(depth_, &sv, &depthSrv_);   // the post shaders read Texture2DMS
    }
    // sun shafts: quarter resolution mask + radial blur
    shaftW_ = std::max(1, w_ / 4); shaftH_ = std::max(1, h_ / 4);
    for (int i = 0; i < 2; i++) {
        D3D11_TEXTURE2D_DESC sd{}; sd.Width = shaftW_; sd.Height = shaftH_; sd.MipLevels = 1; sd.ArraySize = 1; sd.Format = DXGI_FORMAT_R11G11B10_FLOAT;
        sd.SampleDesc.Count = 1; sd.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
        dev_->CreateTexture2D(&sd, nullptr, &shaftTex_[i]); dev_->CreateRenderTargetView(shaftTex_[i], nullptr, &shaftRtv_[i]);
        dev_->CreateShaderResourceView(shaftTex_[i], nullptr, &shaftSrv_[i]);
    }
    // bloom chain
    int bw = w_, bh = h_;
    for (int i = 0; i < kBloom; i++) {
        bw = std::max(1, bw / 2); bh = std::max(1, bh / 2); bloomW_[i] = bw; bloomH_[i] = bh;
        D3D11_TEXTURE2D_DESC bd{}; bd.Width = bw; bd.Height = bh; bd.MipLevels = 1; bd.ArraySize = 1; bd.Format = DXGI_FORMAT_R11G11B10_FLOAT;
        bd.SampleDesc.Count = 1; bd.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
        dev_->CreateTexture2D(&bd, nullptr, &bloomTex_[i]); dev_->CreateRenderTargetView(bloomTex_[i], nullptr, &bloomRtv_[i]);
        dev_->CreateShaderResourceView(bloomTex_[i], nullptr, &bloomSrv_[i]);
    }
    {   // eye adaptation read-back ring (smallest bloom level, a few KB)
        D3D11_TEXTURE2D_DESC sd{}; sd.Width = bloomW_[kBloom - 1]; sd.Height = bloomH_[kBloom - 1]; sd.MipLevels = 1; sd.ArraySize = 1;
        sd.Format = DXGI_FORMAT_R11G11B10_FLOAT; sd.SampleDesc.Count = 1; sd.Usage = D3D11_USAGE_STAGING; sd.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
        for (int i = 0; i < kEye; i++) { dev_->CreateTexture2D(&sd, nullptr, &eyeStage_[i]); eyeBusy_[i] = false; }
    }
    return true;
}

void Renderer::ReleaseTargets() {
    SAFE_RELEASE(bbRtv_); SAFE_RELEASE(bbRtvSrgb_); SAFE_RELEASE(offTex_); SAFE_RELEASE(hdrMsRtv_); SAFE_RELEASE(hdrMs_);
    SAFE_RELEASE(hdrSrv_); SAFE_RELEASE(hdr_); SAFE_RELEASE(dsv_); SAFE_RELEASE(depthSrv_); SAFE_RELEASE(depth_);
    for (int i = 0; i < 2; i++) { SAFE_RELEASE(shaftTex_[i]); SAFE_RELEASE(shaftRtv_[i]); SAFE_RELEASE(shaftSrv_[i]); }
    for (int i = 0; i < kBloom; i++) { SAFE_RELEASE(bloomTex_[i]); SAFE_RELEASE(bloomRtv_[i]); SAFE_RELEASE(bloomSrv_[i]); }
    for (int i = 0; i < kEye; i++) { SAFE_RELEASE(eyeStage_[i]); eyeBusy_[i] = false; }
}

bool Renderer::CreateShadowTargets() {
    csmRes_ = q_.shadowRes; csmCount_ = std::clamp(q_.cascades, 1, 4); cpRes_ = q_.cockpitShadowRes;
    auto make = [&](int res, int n, ID3D11Texture2D** tex, ID3D11ShaderResourceView** srv, ID3D11DepthStencilView** all, ID3D11DepthStencilView** slices) {
        D3D11_TEXTURE2D_DESC td{}; td.Width = td.Height = res; td.MipLevels = 1; td.ArraySize = n; td.Format = DXGI_FORMAT_R32_TYPELESS;
        td.SampleDesc.Count = 1; td.BindFlags = D3D11_BIND_DEPTH_STENCIL | D3D11_BIND_SHADER_RESOURCE;
        if (FAILED(dev_->CreateTexture2D(&td, nullptr, tex))) return false;
        D3D11_DEPTH_STENCIL_VIEW_DESC dv{}; dv.Format = DXGI_FORMAT_D32_FLOAT; dv.ViewDimension = D3D11_DSV_DIMENSION_TEXTURE2DARRAY;
        dv.Texture2DArray.ArraySize = n; dev_->CreateDepthStencilView(*tex, &dv, all);
        for (int i = 0; slices && i < n; i++) { dv.Texture2DArray.FirstArraySlice = i; dv.Texture2DArray.ArraySize = 1; dev_->CreateDepthStencilView(*tex, &dv, &slices[i]); }
        D3D11_SHADER_RESOURCE_VIEW_DESC sv{}; sv.Format = DXGI_FORMAT_R32_FLOAT; sv.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2DARRAY;
        sv.Texture2DArray.MipLevels = 1; sv.Texture2DArray.ArraySize = n; dev_->CreateShaderResourceView(*tex, &sv, srv);
        return true;
    };
    if (!make(csmRes_, csmCount_, &csmTex_, &csmSrv_, &csmDsvAll_, csmDsv_)) { err_ = "shadow map"; return false; }
    if (!make(cpRes_, 1, &cpTex_, &cpSrv_, &cpDsv_, nullptr)) { err_ = "cockpit shadow map"; return false; }
    return true;
}
void Renderer::ReleaseShadowTargets() {
    SAFE_RELEASE(csmTex_); SAFE_RELEASE(csmDsvAll_); SAFE_RELEASE(csmSrv_); for (auto& d : csmDsv_) SAFE_RELEASE(d);
    SAFE_RELEASE(cpTex_); SAFE_RELEASE(cpDsv_); SAFE_RELEASE(cpSrv_);
}
bool Renderer::CreateMirrorTargets() {
    mirW_ = q_.mirrorW; mirH_ = q_.mirrorH;
    D3D11_TEXTURE2D_DESC td{}; td.Width = mirW_ * kMirrorSlots; td.Height = mirH_; td.MipLevels = 1; td.ArraySize = 1; td.Format = DXGI_FORMAT_R11G11B10_FLOAT;
    td.SampleDesc.Count = 1; td.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
    if (FAILED(dev_->CreateTexture2D(&td, nullptr, &mirTex_))) { err_ = "mirror target"; return false; }
    dev_->CreateRenderTargetView(mirTex_, nullptr, &mirRtv_); dev_->CreateShaderResourceView(mirTex_, nullptr, &mirSrv_);
    td.Format = DXGI_FORMAT_D32_FLOAT; td.BindFlags = D3D11_BIND_DEPTH_STENCIL;
    dev_->CreateTexture2D(&td, nullptr, &mirDepth_); dev_->CreateDepthStencilView(mirDepth_, nullptr, &mirDsv_);
    float c[4] = {0, 0, 0, 0}; ctx_->ClearRenderTargetView(mirRtv_, c);
    return true;
}
void Renderer::ReleaseMirrorTargets() { SAFE_RELEASE(mirTex_); SAFE_RELEASE(mirRtv_); SAFE_RELEASE(mirSrv_); SAFE_RELEASE(mirDepth_); SAFE_RELEASE(mirDsv_); }

void Renderer::SetQuality(const Quality& q) {
    Quality old = q_; q_ = q;
    ctx_->OMSetRenderTargets(0, nullptr, nullptr);
    ctx_->ClearState();
    if (old.msaa != q.msaa) { ReleaseTargets(); CreateTargets(); }
    if (old.shadowRes != q.shadowRes || old.cascades != q.cascades || old.cockpitShadowRes != q.cockpitShadowRes) { ReleaseShadowTargets(); CreateShadowTargets(); }
    if (old.mirrorW != q.mirrorW || old.mirrorH != q.mirrorH) { ReleaseMirrorTargets(); CreateMirrorTargets(); }
    if (old.aniso != q.aniso) {
        SAFE_RELEASE(sampWrap_);
        D3D11_SAMPLER_DESC sm{}; sm.Filter = D3D11_FILTER_ANISOTROPIC; sm.MaxAnisotropy = std::clamp(q.aniso, 1, 16);
        sm.AddressU = sm.AddressV = sm.AddressW = D3D11_TEXTURE_ADDRESS_WRAP; sm.MaxLOD = D3D11_FLOAT32_MAX;
        dev_->CreateSamplerState(&sm, &sampWrap_);
    }
    if (old.roadAniso != q.roadAniso) {
        SAFE_RELEASE(sampRoad_);
        D3D11_SAMPLER_DESC sm{}; sm.Filter = D3D11_FILTER_ANISOTROPIC; sm.MaxAnisotropy = std::clamp(q.roadAniso, 1, 16);
        sm.AddressU = sm.AddressV = sm.AddressW = D3D11_TEXTURE_ADDRESS_WRAP; sm.MaxLOD = D3D11_FLOAT32_MAX;
        dev_->CreateSamplerState(&sm, &sampRoad_);
    }
    if (!q.dynRes) resScale_ = q.resScale;
}

void Renderer::Resize(int w, int h) {
    if (w <= 0 || h <= 0 || (w == winW_ && h == winH_)) return;
    winW_ = w; winH_ = h;
    if (!offscreen_) { w_ = w; h_ = h; }
    ctx_->OMSetRenderTargets(0, nullptr, nullptr);
    ReleaseTargets();
    HRESULT hr = sc_->ResizeBuffers(0, w, h, DXGI_FORMAT_UNKNOWN, tearing_ ? DXGI_SWAP_CHAIN_FLAG_ALLOW_TEARING : 0);
    if (hr == DXGI_ERROR_DEVICE_REMOVED || hr == DXGI_ERROR_DEVICE_RESET) { deviceLost_ = true; return; }
    if (!CreateTargets()) deviceLost_ = true;
}

void Renderer::Shutdown() {
    if (ctx_) ctx_->ClearState();
    for (auto& m : meshes_) { SAFE_RELEASE(m.vb); SAFE_RELEASE(m.ib); }
    meshes_.clear();
    for (auto& s : inst_) { SAFE_RELEASE(s.buf); SAFE_RELEASE(s.srv); }
    inst_.clear();
    ReleaseTargets(); ReleaseShadowTargets(); ReleaseMirrorTargets();
    for (auto* s : matSrv_) if (s) s->Release();
    for (auto* s : userTex_) if (s) s->Release();
    userTex_.clear();
    matSrv_.clear(); SAFE_RELEASE(noiseSrv_);
    SAFE_RELEASE(skyTex_); SAFE_RELEASE(skyRtv_); SAFE_RELEASE(skySrv_); SAFE_RELEASE(irrTex_); SAFE_RELEASE(irrRtv_); SAFE_RELEASE(irrSrv_);
    SAFE_RELEASE(dispTex_); SAFE_RELEASE(dispRtv_); SAFE_RELEASE(dispSrv_);
    for (int i = 0; i < 2; i++) { SAFE_RELEASE(vsLit_[i]); SAFE_RELEASE(vsShadow_[i]); SAFE_RELEASE(vsSky_[i]); }
    SAFE_RELEASE(psLit_); SAFE_RELEASE(layout_); SAFE_RELEASE(psShadowAlpha_); SAFE_RELEASE(psSky_); SAFE_RELEASE(psSkyLut_); SAFE_RELEASE(psIrr_);
    SAFE_RELEASE(vsFull_); SAFE_RELEASE(psDownFirst_); SAFE_RELEASE(psDown_); SAFE_RELEASE(psUp_); SAFE_RELEASE(psTone_);
    SAFE_RELEASE(cbFrame_); SAFE_RELEASE(cbView_); SAFE_RELEASE(cbObj_); SAFE_RELEASE(cbPost_); SAFE_RELEASE(cbRing_); SAFE_RELEASE(ctx1_);
    SAFE_RELEASE(cbFx_); SAFE_RELEASE(partBuf_); SAFE_RELEASE(partSrv_); partCap_ = 0;
    for (int i = 0; i < 2; i++) SAFE_RELEASE(vsPart_[i]);
    SAFE_RELEASE(psPart_); SAFE_RELEASE(psShaftMask_); SAFE_RELEASE(psShaftBlur_); SAFE_RELEASE(psToneFx_);
    SAFE_RELEASE(rs_); SAFE_RELEASE(rsShadow_); SAFE_RELEASE(rsNoMs_);
    SAFE_RELEASE(dsLess_); SAFE_RELEASE(dsOff_); SAFE_RELEASE(dsSky_); SAFE_RELEASE(dsNoWrite_); SAFE_RELEASE(dsShadow_);
    SAFE_RELEASE(sampWrap_); SAFE_RELEASE(sampClamp_); SAFE_RELEASE(sampCmp_); SAFE_RELEASE(sampPoint_); SAFE_RELEASE(sampSky_); SAFE_RELEASE(sampAniClamp_); SAFE_RELEASE(sampRoad_);
    SAFE_RELEASE(blendOff_); SAFE_RELEASE(blendA2C_); SAFE_RELEASE(blendPremul_); SAFE_RELEASE(blendAdd_);
    for (int i = 0; i < kTq; i++) { SAFE_RELEASE(tqDisjoint_[i]); for (int j = 0; j < kTs; j++) SAFE_RELEASE(tq_[i][j]); }
    SAFE_RELEASE(sc_); SAFE_RELEASE(ctx_); SAFE_RELEASE(dev_);
}

// ------------------------------------------------------------------------------------------------
// meshes / instances
int Renderer::CreateMesh(const MeshCPU& m, double cell) {
    GMesh g;
    if (m.v.empty() || m.i.empty()) { meshes_.push_back(g); return (int)meshes_.size() - 1; }
    auto boxOf = [&](const std::vector<uint32_t>& idx, size_t a, size_t b) {
        Aabb bx{{1e30f, 1e30f, 1e30f}, {-1e30f, -1e30f, -1e30f}};
        for (size_t k = a; k < b; k++) {
            const F3& p = m.v[idx[k]].p;
            bx.mn.x = std::min(bx.mn.x, p.x); bx.mn.y = std::min(bx.mn.y, p.y); bx.mn.z = std::min(bx.mn.z, p.z);
            bx.mx.x = std::max(bx.mx.x, p.x); bx.mx.y = std::max(bx.mx.y, p.y); bx.mx.z = std::max(bx.mx.z, p.z);
        }
        return bx;
    };
    std::vector<uint32_t> idx;
    if (cell <= 0) {
        idx = m.i;
        g.chunks.push_back({0, (uint32_t)idx.size(), boxOf(idx, 0, idx.size())});
    } else {
        // bucket triangles by centroid cell (xz); indices stay global (one VB)
        struct Key { int x, z; };
        std::vector<std::pair<uint64_t, uint32_t>> tri; tri.reserve(m.i.size() / 3);
        for (size_t t = 0; t + 2 < m.i.size(); t += 3) {
            const F3 &a = m.v[m.i[t]].p, &b = m.v[m.i[t + 1]].p, &c = m.v[m.i[t + 2]].p;
            int cx = (int)std::floor((a.x + b.x + c.x) / 3 / cell) + 100000, cz = (int)std::floor((a.z + b.z + c.z) / 3 / cell) + 100000;
            tri.push_back({((uint64_t)cx << 32) | (uint32_t)cz, (uint32_t)t});
        }
        std::stable_sort(tri.begin(), tri.end(), [](auto& x, auto& y) { return x.first < y.first; });
        idx.reserve(m.i.size());
        size_t k = 0;
        while (k < tri.size()) {
            size_t e = k; uint32_t first = (uint32_t)idx.size();
            while (e < tri.size() && tri[e].first == tri[k].first) { uint32_t t = tri[e].second; idx.push_back(m.i[t]); idx.push_back(m.i[t + 1]); idx.push_back(m.i[t + 2]); e++; }
            g.chunks.push_back({first, (uint32_t)(idx.size() - first), boxOf(idx, first, idx.size())});
            k = e;
        }
    }
    g.box = boxOf(idx, 0, idx.size());
    D3D11_BUFFER_DESC bd{}; bd.Usage = D3D11_USAGE_IMMUTABLE;
    bd.ByteWidth = (UINT)(m.v.size() * sizeof(Vertex)); bd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
    D3D11_SUBRESOURCE_DATA sd{m.v.data()};
    dev_->CreateBuffer(&bd, &sd, &g.vb);
    bd.ByteWidth = (UINT)(idx.size() * 4); bd.BindFlags = D3D11_BIND_INDEX_BUFFER; sd.pSysMem = idx.data();
    dev_->CreateBuffer(&bd, &sd, &g.ib);
    meshes_.push_back(std::move(g));
    return (int)meshes_.size() - 1;
}

int Renderer::CreateInstances(const std::vector<Instance>& in, double cell, float radius, float height) {
    InstSet s;
    if (in.empty()) { inst_.push_back(s); return (int)inst_.size() - 1; }
    std::vector<std::pair<uint64_t, uint32_t>> key;
    for (uint32_t i = 0; i < in.size(); i++) {
        int cx = (int)std::floor(in[i].pos.x / cell) + 100000, cz = (int)std::floor(in[i].pos.z / cell) + 100000;
        key.push_back({((uint64_t)cx << 32) | (uint32_t)cz, i});
    }
    std::stable_sort(key.begin(), key.end(), [](auto& a, auto& b) { return a.first < b.first; });
    std::vector<Instance> sorted; sorted.reserve(in.size());
    size_t k = 0;
    while (k < key.size()) {
        size_t e = k; InstChunk c{(uint32_t)sorted.size(), 0, {{1e30f, 1e30f, 1e30f}, {-1e30f, -1e30f, -1e30f}}};
        while (e < key.size() && key[e].first == key[k].first) {
            const Instance& I = in[key[e].second]; sorted.push_back(I);
            float r = radius * I.scale + 1.0f, h = height * I.scale + 1.0f;   // + wind sway / leaf-card margin: no edge-of-screen pops
            c.box.mn.x = std::min(c.box.mn.x, I.pos.x - r); c.box.mn.y = std::min(c.box.mn.y, I.pos.y - r * 0.2f); c.box.mn.z = std::min(c.box.mn.z, I.pos.z - r);
            c.box.mx.x = std::max(c.box.mx.x, I.pos.x + r); c.box.mx.y = std::max(c.box.mx.y, I.pos.y + h); c.box.mx.z = std::max(c.box.mx.z, I.pos.z + r);
            e++;
        }
        c.count = (uint32_t)(sorted.size() - c.first);
        s.chunks.push_back(c); k = e;
    }
    D3D11_BUFFER_DESC bd{}; bd.Usage = D3D11_USAGE_IMMUTABLE; bd.ByteWidth = (UINT)(sorted.size() * sizeof(Instance));
    bd.BindFlags = D3D11_BIND_SHADER_RESOURCE; bd.MiscFlags = D3D11_RESOURCE_MISC_BUFFER_STRUCTURED; bd.StructureByteStride = 16;
    D3D11_SUBRESOURCE_DATA sd{sorted.data()};
    bd.MiscFlags = 0; bd.StructureByteStride = 0;
    // typed float4 buffer (2 x float4 per instance)
    if (SUCCEEDED(dev_->CreateBuffer(&bd, &sd, &s.buf))) {
        D3D11_SHADER_RESOURCE_VIEW_DESC sv{}; sv.Format = DXGI_FORMAT_R32G32B32A32_FLOAT; sv.ViewDimension = D3D11_SRV_DIMENSION_BUFFER;
        sv.Buffer.FirstElement = 0; sv.Buffer.NumElements = (UINT)sorted.size() * 2;
        dev_->CreateShaderResourceView(s.buf, &sv, &s.srv);
    }
    inst_.push_back(std::move(s));
    return (int)inst_.size() - 1;
}

int Renderer::CreateTexture(int w, int h, const uint32_t* rgba, bool srgb, bool mips) {
    D3D11_TEXTURE2D_DESC td{}; td.Width = w; td.Height = h; td.MipLevels = mips ? 0 : 1; td.ArraySize = 1;
    td.Format = srgb ? DXGI_FORMAT_R8G8B8A8_UNORM_SRGB : DXGI_FORMAT_R8G8B8A8_UNORM;
    td.SampleDesc.Count = 1; td.Usage = D3D11_USAGE_DEFAULT;
    td.BindFlags = D3D11_BIND_SHADER_RESOURCE | (mips ? D3D11_BIND_RENDER_TARGET : 0); td.MiscFlags = mips ? D3D11_RESOURCE_MISC_GENERATE_MIPS : 0;
    ID3D11Texture2D* t = nullptr; ID3D11ShaderResourceView* srv = nullptr;
    if (FAILED(dev_->CreateTexture2D(&td, nullptr, &t))) return -1;
    ctx_->UpdateSubresource(t, 0, nullptr, rgba, w * 4, 0);
    dev_->CreateShaderResourceView(t, nullptr, &srv);
    if (mips) ctx_->GenerateMips(srv);
    t->Release();
    userTex_.push_back(srv);
    return (int)userTex_.size() - 1;
}

int Renderer::LoadTexture(const std::string& path) { return AddTexture(LoadDDS(dev_, path)); }

void Renderer::Begin(const FrameParams& fp) { fp_ = fp; items_.clear(); pendingInst_.clear(); partCpu_.clear(); }

void Renderer::Draw(int mesh, const M4& world, const Material& mat, uint32_t flags) {
    if (mesh < 0 || mesh >= (int)meshes_.size() || !meshes_[mesh].vb) return;
    Item it; it.mesh = mesh; it.world = world; it.mat = mat; it.flags = flags;
    const M4 I = M4::Identity();
    it.identity = memcmp(&world, &I, sizeof(M4)) == 0;
    items_.push_back(it);
}

void Renderer::DrawInstanced(int set, const InstLod* lods, int n) {
    if (set < 0 || set >= (int)inst_.size() || !inst_[set].srv || n <= 0) return;
    PendingInst p; p.set = set; p.n = std::min(n, 4);
    for (int i = 0; i < p.n; i++) p.lods[i] = lods[i];
    pendingInst_.push_back(p);
}

// LOD selection per instance chunk from the main eye, then one item per (chunk, lod).
void Renderer::ExpandInstanced() {
    if (fp_.views.empty()) return;
    V3 eye = fp_.views[0].eye;
    for (const PendingInst& p : pendingInst_) {
        const InstSet& s = inst_[p.set];
        for (const InstChunk& c : s.chunks) {
            double dx = std::max({(double)c.box.mn.x - eye.x, 0.0, eye.x - (double)c.box.mx.x});
            double dz = std::max({(double)c.box.mn.z - eye.z, 0.0, eye.z - (double)c.box.mx.z});
            double d = std::sqrt(dx * dx + dz * dz);
            static const bool noXfade = [] { const char* e = std::getenv("APEXSIM_VEGDBG"); return e && (std::atoi(e) & 256); }();   // profiling / A-B
            const bool xfade = p.lods[0].mat.id != MAT_GRASSBLADE && !noXfade;
            if (!xfade) {
                for (int l = 0; l < p.n; l++) {
                    if (d < p.lods[l].maxDist) {
                        if (p.lods[l].mesh < 0 || !meshes_[p.lods[l].mesh].vb) break;
                        Item it; it.mesh = p.lods[l].mesh; it.world = M4::Identity(); it.mat = p.lods[l].mat; it.flags = p.lods[l].flags;
                        it.inst = p.set; it.instFirst = c.first; it.instCount = c.count; it.identity = true; it.ibox = c.box;
                        items_.push_back(it);
                        break;
                    }
                }
                continue;
            }
            // Per-instance LOD selection with a dithered crossfade (vertex.hlsli): every LOD whose distance range
            // (plus half the fade band) overlaps this chunk's distance range is drawn; instances outside their
            // LOD's range collapse in the vertex shader. No more whole-chunk pops at the LOD distances.
            double fx = std::max(std::fabs((double)c.box.mn.x - eye.x), std::fabs((double)c.box.mx.x - eye.x));
            double fz = std::max(std::fabs((double)c.box.mn.z - eye.z), std::fabs((double)c.box.mx.z - eye.z));
            double dFar = std::sqrt(fx * fx + fz * fz);
            float lo = 0;
            for (int l = 0; l < p.n; l++) {
                float hi = p.lods[l].maxDist;
                float fLo = lo > 0 ? std::clamp(lo * 0.15f, 4.0f, 30.0f) : 0.0f, fHi = std::clamp(hi * 0.15f, 4.0f, 30.0f);
                if (p.lods[l].mesh < 0 || !meshes_[p.lods[l].mesh].vb) break;
                if (dFar >= lo - fLo * 0.5 && d <= hi + fHi * 0.5) {
                    Item it; it.mesh = p.lods[l].mesh; it.world = M4::Identity(); it.mat = p.lods[l].mat; it.flags = p.lods[l].flags;
                    // matP: near edge, far edge, near fade width, far fade width (the same width on both sides of an edge)
                    it.mat.p0 = lo; it.mat.p1 = hi; it.mat.p2 = fLo; it.mat.p3 = fHi;
                    it.inst = p.set; it.instFirst = c.first; it.instCount = c.count; it.identity = true; it.ibox = c.box;
                    items_.push_back(it);
                }
                lo = hi;
            }
        }
    }
}

template <class T> static void Upload(ID3D11DeviceContext* c, ID3D11Buffer* b, const T* d, size_t n = 1) {
    D3D11_MAPPED_SUBRESOURCE ms; if (SUCCEEDED(c->Map(b, 0, D3D11_MAP_WRITE_DISCARD, 0, &ms))) { memcpy(ms.pData, d, sizeof(T) * n); c->Unmap(b, 0); }
}

// ------------------------------------------------------------------------------------------------
// culling
Renderer::Frustum Renderer::MakeFrustum(const M4& M, bool ortho, const V3& eye, float maxDist) {
    Frustum f; f.eye = eye; f.maxDist = maxDist;
    auto col = [&](int j) { return Plane{M.m[0][j], M.m[1][j], M.m[2][j], M.m[3][j]}; };
    Plane c0 = col(0), c1 = col(1), c2 = col(2), c3 = col(3);
    auto add = [&](Plane p) {
        float l = std::sqrt(p.a * p.a + p.b * p.b + p.c * p.c); if (l < 1e-12f) return;
        f.p[f.n++] = {p.a / l, p.b / l, p.c / l, p.d / l};
    };
    add({c3.a + c0.a, c3.b + c0.b, c3.c + c0.c, c3.d + c0.d});
    add({c3.a - c0.a, c3.b - c0.b, c3.c - c0.c, c3.d - c0.d});
    add({c3.a + c1.a, c3.b + c1.b, c3.c + c1.c, c3.d + c1.d});
    add({c3.a - c1.a, c3.b - c1.b, c3.c - c1.c, c3.d - c1.d});
    if (ortho) add({c3.a - c2.a, c3.b - c2.b, c3.c - c2.c, c3.d - c2.d});  // far side of the light volume
    else add({c3.a - c2.a, c3.b - c2.b, c3.c - c2.c, c3.d - c2.d});        // reversed-Z near plane (z <= w)
    return f;
}

bool Renderer::Visible(const Frustum& f, const Aabb& b, float* dist) {
    for (int i = 0; i < f.n; i++) {
        const Plane& p = f.p[i];
        float x = p.a > 0 ? b.mx.x : b.mn.x, y = p.b > 0 ? b.mx.y : b.mn.y, z = p.c > 0 ? b.mx.z : b.mn.z;
        if (p.a * x + p.b * y + p.c * z + p.d < 0) return false;
    }
    double dx = std::max({(double)b.mn.x - f.eye.x, 0.0, f.eye.x - (double)b.mx.x});
    double dy = std::max({(double)b.mn.y - f.eye.y, 0.0, f.eye.y - (double)b.mx.y});
    double dz = std::max({(double)b.mn.z - f.eye.z, 0.0, f.eye.z - (double)b.mx.z});
    double d = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (d > f.maxDist) return false;
    if (dist) *dist = (float)d;
    return true;
}

// ------------------------------------------------------------------------------------------------
// pass setup

void Renderer::SetupCascades(Pass& p) {
    p.kind = PASS_CSM; p.arraySlices = true;
    const View& v0 = fp_.views[0];
    V3 L = Norm(fp_.sunDir), f = -L;
    V3 up = std::fabs(f.y) < 0.99 ? V3{0, 1, 0} : V3{0, 0, 1};
    V3 r = Norm(Cross(up, f)), u = Cross(f, r);
    float D = q_.shadowDist;
    float splits[5];
    int n = csmCount_;
    if (n == 4) { float s[5] = {0.05f, 9, 28, 80, D}; memcpy(splits, s, sizeof s); }
    else if (n == 3) { float s[4] = {0.05f, 12, 45, D}; memcpy(splits, s, sizeof s); }
    else if (n == 2) { float s[3] = {0.05f, 20, D}; memcpy(splits, s, sizeof s); }
    else { splits[0] = 0.05f; splits[1] = D; }
    for (int c = 0; c < n; c++) {
        std::vector<V3> pts;
        for (const View& v : fp_.views) {
            M4 inv = Inverse(v.viewProj);
            double nearP = v.proj.m[3][2];
            for (int k = 0; k < 2; k++) {
                double d = std::max((double)splits[c + k], nearP * 1.001);
                for (int cx = -1; cx <= 1; cx += 2) for (int cy = -1; cy <= 1; cy += 2) pts.push_back(XfPoint(inv, V3{(double)cx, (double)cy, nearP / d}));
            }
        }
        V3 ctr{}; for (auto& q : pts) ctr += q; ctr = ctr / (double)pts.size();
        double R = 0; for (auto& q : pts) R = std::max(R, Len(q - ctr));
        R = std::ceil(R * 8) / 8 + 0.25;
        double texel = 2 * R / csmRes_;
        double cx = std::floor(Dot(ctr, r) / texel) * texel, cy = std::floor(Dot(ctr, u) / texel) * texel;
        V3 o = r * cx + u * cy + f * Dot(ctr, f);
        double zn = -R - 60, zf = R + 5;
        M4 vp = BasisView(o, r, u, f) * Ortho(R, R, zn, zf);
        csmVP_[c] = vp; csmTexel_[c] = (float)texel; csmRange_[c] = (float)(zf - zn);
        ViewGpu g{}; g.viewProj = vp; g.invViewProj = Inverse(vp); g.eye = ToF4(o - f * 1000); g.right = ToF4(r); g.up = ToF4(u); g.info = {1, 0, 0, 0};
        p.views.push_back(g);
        p.fr.push_back(MakeFrustum(vp, true, v0.eye, 1e9f));
        p.vps.push_back({0, 0, (float)csmRes_, (float)csmRes_, 0, 1});
    }
    p.lodEye = v0.eye;
}

void Renderer::SetupCockpitShadow(Pass& p) {
    p.kind = PASS_COCKPIT; p.arraySlices = true;
    const M4& cw = fp_.carWorld;
    V3 carPos{cw.m[3][0], cw.m[3][1], cw.m[3][2]}, carFwd{cw.m[2][0], cw.m[2][1], cw.m[2][2]}, carUp{cw.m[1][0], cw.m[1][1], cw.m[1][2]};
    V3 L = Norm(fp_.sunDir), f = -L;
    V3 ref = std::fabs(Dot(carFwd, f)) < 0.95 ? carFwd : carUp;
    V3 r = Norm(Cross(ref, f)), u = Cross(f, r);
    double el = std::max(0.08, L.y);
    double R = std::min(6.5, 3.3 + 0.9 / el);            // long low-sun shadows of the car on the road
    V3 ctr = carPos + carUp * 0.35;
    double zn = -R - 3, zf = R + 2;
    M4 vp = BasisView(ctr, r, u, f) * Ortho(R, R, zn, zf);
    cockpitVP_ = vp; cpTexel_ = (float)(2 * R / cpRes_); cpRange_ = (float)(zf - zn);
    ViewGpu g{}; g.viewProj = vp; g.invViewProj = Inverse(vp); g.eye = ToF4(ctr - f * 1000); g.right = ToF4(r); g.up = ToF4(u); g.info = {1, 0, 0, 0};
    p.views.push_back(g);
    p.fr.push_back(MakeFrustum(vp, true, ctr, 1e9f));
    p.vps.push_back({0, 0, (float)cpRes_, (float)cpRes_, 0, 1});
    p.lodEye = fp_.views[0].eye;
}

// Every frame: the projection of every enabled slot (the glass samples its slot through it, so it must match the
// current car position even when the slot is not redrawn). Views are added only for the slots drawn this frame:
// drawMain = camera + door mirrors (every mirrorEvery frames), drawInterior = the interior mirror (every 2nd frame).
void Renderer::SetupMirrors(Pass& p, bool drawMain, bool drawInterior) {
    p.kind = PASS_MIRROR;
    V3 eye = fp_.views[0].eye;
    p.interiorView = -1;
    mirrorPlane3_ = {0, 0, 0, 0};
    for (int k = 0; k < kMirrorSlots; k++) {
        mirrorOn_[k] = false;
        const MirrorDef& m = fp_.mirrors[k];
        if (!m.enabled || (k == 3 && !q_.interiorMirror)) continue;
        if (m.camera) {
            V3 f = Norm(m.fwd), u = Norm(m.up - f * Dot(m.up, f)), r = Cross(u, f);
            double nearP = 0.05, ty = std::tan(m.vfovDeg * kDeg * 0.5) * nearP, tx = ty * mirW_ / (double)mirH_;
            M4 vp = BasisView(m.pos, r, u, f) * ProjOffCenterRevInf(-tx, tx, -ty, ty, nearP);
            mirrorVP_[k] = vp; mirrorOn_[k] = true;
            if (!drawMain) continue;
            ViewGpu g{}; g.viewProj = vp; g.invViewProj = Inverse(vp); g.eye = ToF4(m.pos); g.right = ToF4(r); g.up = ToF4(u); g.info = {0, 1, (float)k, 0};
            p.views.push_back(g);
            p.fr.push_back(MakeFrustum(vp, false, m.pos, q_.mirrorDist));
            p.vps.push_back({(float)(k * mirW_), 0, (float)mirW_, (float)mirH_, 0, 1});
            continue;
        }
        V3 rx = m.br - m.bl, uy = m.tl - m.bl;
        V3 n = Norm(Cross(rx, uy));
        if (Dot(eye - m.bl, n) < 0) n = -n;
        V3 e2 = eye - n * (2 * Dot(eye - m.bl, n));
        V3 f = n;
        V3 u = Norm(uy - f * Dot(uy, f)), r = Cross(u, f);
        double d = Dot(m.bl - e2, f);
        if (d < 0.01) continue;
        V3 cs[4] = {m.bl, m.br, m.tl, m.br + uy};
        double l = 1e9, rr = -1e9, b = 1e9, t = -1e9;
        for (auto& c : cs) { double x = Dot(c - e2, r), y = Dot(c - e2, u); l = std::min(l, x); rr = std::max(rr, x); b = std::min(b, y); t = std::max(t, y); }
        double cv = std::max(1.0, m.convex), cx = (l + rr) * 0.5, cy = (b + t) * 0.5;
        // interior mirror: the glass is drawn unrotated in its housing and the shader intersects the view ray with
        // the re-aimed plane, which lands a little outside the re-aimed rectangle near the ends: 30 % margin
        const double margin = k == 3 ? 1.3 : 1.0;
        l = cx + (l - cx) * cv * margin; rr = cx + (rr - cx) * cv * margin; b = cy + (b - cy) * cv * margin; t = cy + (t - cy) * cv * margin;
        if (k == 3) mirrorPlane3_ = ToF4(n, Dot(n, m.bl));
        mirrorConvex_[k] = (float)cv;
        // Near plane at the glass. The interior mirror's glass is re-aimed (~19 deg) inside a housing that stays put,
        // so part of the housing ends up on the reflected side of the glass plane and filled half the view with a
        // black slab. Nothing sits in the first ~15 cm behind an interior mirror (the air in front of the driver's
        // face), so its near plane is pushed that far into the cabin: the housing and the headliner around it clip.
        double nearP = k == 3 ? d + 0.15 : d * 0.995, k2 = nearP / d;
        M4 vp = BasisView(e2, r, u, f) * ProjOffCenterRevInf(l * k2, rr * k2, b * k2, t * k2, nearP);
        mirrorVP_[k] = vp; mirrorOn_[k] = true;
        if (k == 3 ? !drawInterior : !drawMain) continue;
        ViewGpu g{}; g.viewProj = vp; g.invViewProj = Inverse(vp); g.eye = ToF4(e2); g.right = ToF4(r); g.up = ToF4(u); g.info = {0, 1, (float)k, 0};
        if (k == 3) p.interiorView = (int)p.views.size();
        p.views.push_back(g);
        // the interior mirror sees the world through the rear window only: a shorter draw distance
        p.fr.push_back(MakeFrustum(vp, false, e2, k == 3 ? q_.mirrorDist * 0.6f : q_.mirrorDist));
        p.vps.push_back({(float)(k * mirW_), 0, (float)mirW_, (float)mirH_, 0, 1});
    }
    p.lodEye = eye;
}

// ------------------------------------------------------------------------------------------------
void Renderer::RenderPass(Pass& p) {
    if (p.views.empty()) return;
    const bool shadow = p.kind == PASS_CSM || p.kind == PASS_COCKPIT;
    std::vector<ViewGpu> vg = p.views; vg.resize(kMaxViews);
    Upload(ctx_, cbView_, vg.data(), kMaxViews);
    recs_.clear();
    const int nv = (int)p.views.size();
    for (int i = 0; i < (int)items_.size(); i++) {
        const Item& it = items_[i];
        const uint32_t fl = it.flags;
        uint32_t allow = ~0u;   // views this item may be drawn into
        switch (p.kind) {
            case PASS_MAIN: if (fl & DF_NO_MAIN) continue; break;
            case PASS_MIRROR:
                if (it.mat.id == MAT_GRASSBLADE || it.mat.id == MAT_MIRROR) continue;
                // cabin parts are kept out of the door mirrors / camera, but the interior mirror looks back through the cabin
                if (fl & DF_NO_MIRROR) { if (!(fl & DF_INTERIOR) || p.interiorView < 0) continue; allow = 1u << p.interiorView; }
                // instanced vegetation stays out of the interior mirror (it only sees out through the small rear window)
                if (it.inst >= 0 && p.interiorView >= 0) allow &= ~(1u << p.interiorView);
                break;
            case PASS_CSM: if (fl & (DF_NO_CAST | DF_CABIN | DF_BLEND)) continue; if (it.mat.id == MAT_GRASSBLADE) continue; break;
            case PASS_COCKPIT: if (!(fl & DF_CABIN) || (fl & (DF_NO_CAST | DF_BLEND))) continue; break;
        }
        const GMesh& g = meshes_[it.mesh];
        auto test = [&](const Aabb& bx, int chunk) {
            uint32_t mask = 0; float dmin = 1e30f;
            for (int v = 0; v < nv; v++) { float d; if (((allow >> v) & 1u) && Visible(p.fr[v], bx, &d)) { mask |= 1u << v; dmin = std::min(dmin, d); } }
            if (mask) recs_.push_back({i, chunk, mask, dmin});
        };
        if (it.inst >= 0) { test(it.ibox, -1); continue; }
        for (int c = 0; c < (int)g.chunks.size(); c++) {
            Aabb bx = g.chunks[c].box;
            if (!it.identity) {
                Aabb w{{1e30f, 1e30f, 1e30f}, {-1e30f, -1e30f, -1e30f}};
                for (int k = 0; k < 8; k++) {
                    V3 q{(k & 1) ? bx.mx.x : bx.mn.x, (k & 2) ? bx.mx.y : bx.mn.y, (k & 4) ? bx.mx.z : bx.mn.z};
                    V3 t = XfPoint(it.world, q);
                    w.mn.x = std::min(w.mn.x, (float)t.x); w.mn.y = std::min(w.mn.y, (float)t.y); w.mn.z = std::min(w.mn.z, (float)t.z);
                    w.mx.x = std::max(w.mx.x, (float)t.x); w.mx.y = std::max(w.mx.y, (float)t.y); w.mx.z = std::max(w.mx.z, (float)t.z);
                }
                bx = w;
            }
            test(bx, c);
        }
    }
    // order: opaque front-to-back (car interior first: it covers a lot of the screen), then alpha-tested, then blended back-to-front
    auto phaseOf = [&](const Rec& r) { uint32_t f = items_[r.item].flags; return (f & DF_BLEND) ? 2 : ((f & DF_ALPHA_TEST) ? 1 : 0); };
    std::sort(recs_.begin(), recs_.end(), [&](const Rec& a, const Rec& b) {
        int pa = phaseOf(a), pb = phaseOf(b);
        if (pa != pb) return pa < pb;
        return pa == 2 ? a.dist > b.dist : a.dist < b.dist;
    });

    // pipeline
    ctx_->IASetInputLayout(layout_);
    ctx_->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    const bool mv = multiView_ && !forceMultiPass_;
    if (shadow) {
        ctx_->RSSetState(rsShadow_);
        ctx_->OMSetDepthStencilState(dsShadow_, 0);
        ctx_->VSSetShader(vsShadow_[mv ? 1 : 0], nullptr, 0);
    } else {
        ctx_->RSSetState(p.kind == PASS_MIRROR ? rsNoMs_ : rs_);
        ctx_->OMSetDepthStencilState(dsLess_, 0);
        ctx_->VSSetShader(vsLit_[mv ? 1 : 0], nullptr, 0);
        ctx_->PSSetShader(psLit_, nullptr, 0);
    }
    if (mv) {
        ctx_->RSSetViewports((UINT)p.vps.size(), p.vps.data());
        DrawRecords(p, recs_, -1);
    } else {
        for (int v = 0; v < nv; v++) {
            if (shadow && p.kind == PASS_CSM) ctx_->OMSetRenderTargets(0, nullptr, csmDsv_[v]);
            ctx_->RSSetViewports(1, &p.vps[v]);
            DrawRecords(p, recs_, v);
        }
    }
}

// view = -1: multi-view (mask -> list); else only records visible in view v, drawn into that view alone.
// Per-draw constants go into a ring buffer with one Map per call (D3D11.1 constant buffer offsets).
void Renderer::DrawRecords(Pass& p, std::vector<Rec>& recs, int view) {
    const bool shadow = p.kind == PASS_CSM || p.kind == PASS_COCKPIT;
    float bf[4] = {0, 0, 0, 0};
    // 1) constants for every record drawn
    objTmp_.clear(); recTmp_.clear();
    for (int ri = 0; ri < (int)recs.size(); ri++) {
        const Rec& r = recs[ri];
        if (view >= 0 && !(r.mask & (1u << view))) continue;
        const Item& it = items_[r.item];
        int phase = (it.flags & DF_BLEND) ? 2 : ((it.flags & DF_ALPHA_TEST) ? 1 : 0);
        uint32_t list = 0, cnt = 0;
        if (view >= 0) { list = (uint32_t)view; cnt = 1; }
        else for (int v = 0; v < 8; v++) if (r.mask & (1u << v)) { list |= (uint32_t)v << (4 * cnt); cnt++; }
        CbObjPad o{};
        o.c.world = it.world;
        o.c.color = {it.mat.r, it.mat.g, it.mat.b, it.mat.a};
        o.c.params = {it.mat.rough, it.mat.metal, it.mat.emissive, (float)it.mat.id};
        o.c.params2 = {(it.flags & DF_CABIN) ? 1.f : 0.f, it.inst >= 0 ? (it.mat.id == MAT_IMPOSTOR ? 2.f : 1.f) : 0.f,
                       (it.flags & DF_INTERIOR) ? 1.f : 0.f, phase == 1 ? 1.f : 0.f};
        o.c.drawInfo[0] = list; o.c.drawInfo[1] = cnt; o.c.drawInfo[2] = it.instFirst; o.c.drawInfo[3] = it.flags;
        o.c.matP = {it.mat.p0, it.mat.p1, it.mat.p2, it.mat.p3};
        objTmp_.push_back(o); recTmp_.push_back(ri);
    }
    if (objTmp_.empty()) return;
    const bool ring = ctx1_ && cbRing_;
    UINT base = 0;
    if (ring) {
        UINT n = (UINT)objTmp_.size();
        if (n > kRingSlots) n = kRingSlots;                 // (never in practice: 4096 draws per call)
        D3D11_MAP mode = D3D11_MAP_WRITE_NO_OVERWRITE;
        if (ringPos_ + n > kRingSlots) { ringPos_ = 0; mode = D3D11_MAP_WRITE_DISCARD; }
        if (ringFirst_) { mode = D3D11_MAP_WRITE_DISCARD; ringFirst_ = false; ringPos_ = 0; }
        D3D11_MAPPED_SUBRESOURCE ms;
        if (SUCCEEDED(ctx_->Map(cbRing_, 0, mode, 0, &ms))) {
            memcpy((uint8_t*)ms.pData + (size_t)ringPos_ * sizeof(CbObjPad), objTmp_.data(), n * sizeof(CbObjPad));
            ctx_->Unmap(cbRing_, 0);
        }
        base = ringPos_; ringPos_ += n;
    }
    // 2) draws
    int lastMesh = -1, lastInst = -2, lastPhase = -1;
    int lastTex[4] = {-2, -2, -2, -2};
    for (size_t k = 0; k < recTmp_.size(); k++) {
        const Rec& r = recs[recTmp_[k]];
        const Item& it = items_[r.item];
        if (memcmp(lastTex, it.mat.tex, sizeof lastTex) != 0) {   // per-material textures (glTF): t41..t44
            ID3D11ShaderResourceView* t[4];
            for (int j = 0; j < 4; j++) { int id = it.mat.tex[j]; t[j] = (id >= 0 && id < (int)userTex_.size()) ? userTex_[id] : nullptr; lastTex[j] = id; }
            ctx_->PSSetShaderResources(41, 4, t);
        }
        int phase = (it.flags & DF_BLEND) ? 2 : ((it.flags & DF_ALPHA_TEST) ? 1 : 0);
        if (phase != lastPhase) {
            lastPhase = phase;
            if (shadow) ctx_->PSSetShader(phase == 1 ? psShadowAlpha_ : nullptr, nullptr, 0);
            else {
                ctx_->OMSetBlendState(phase == 2 ? blendPremul_ : (phase == 1 && msaa_ > 1 && p.kind == PASS_MAIN ? blendA2C_ : blendOff_), bf, 0xffffffff);
                ctx_->OMSetDepthStencilState(phase == 2 ? dsNoWrite_ : dsLess_, 0);
            }
        }
        const GMesh& g = meshes_[it.mesh];
        if (it.mesh != lastMesh) {
            UINT stride = sizeof(Vertex), off = 0;
            ctx_->IASetVertexBuffers(0, 1, &g.vb, &stride, &off);
            ctx_->IASetIndexBuffer(g.ib, DXGI_FORMAT_R32_UINT, 0);
            lastMesh = it.mesh;
        }
        if (it.inst != lastInst) {
            ID3D11ShaderResourceView* s = it.inst >= 0 ? inst_[it.inst].srv : nullptr;
            ctx_->VSSetShaderResources(7, 1, &s);
            lastInst = it.inst;
        }
        if (ring && base + k < kRingSlots) {
            UINT first = (UINT)(base + k) * (sizeof(CbObjPad) / 16), num = sizeof(CbObjPad) / 16;
            ctx1_->VSSetConstantBuffers1(2, 1, &cbRing_, &first, &num);
            ctx1_->PSSetConstantBuffers1(2, 1, &cbRing_, &first, &num);
        } else {
            Upload(ctx_, cbObj_, &objTmp_[k].c);
            ctx_->VSSetConstantBuffers(2, 1, &cbObj_); ctx_->PSSetConstantBuffers(2, 1, &cbObj_);
        }
        uint32_t cnt = objTmp_[k].c.drawInfo[1];
        uint32_t ninst = it.inst >= 0 ? it.instCount : 1;
        if (r.chunk < 0) {
            for (const Chunk& c : g.chunks) { ctx_->DrawIndexedInstanced(c.count, ninst * cnt, c.first, 0, 0); drawCallsCur_++; }
        } else {
            const Chunk& c = g.chunks[r.chunk];
            ctx_->DrawIndexedInstanced(c.count, ninst * cnt, c.first, 0, 0); drawCallsCur_++;
        }
    }
    // restore the plain object buffer binding for passes that upload directly (sky)
    ctx_->VSSetConstantBuffers(2, 1, &cbObj_); ctx_->PSSetConstantBuffers(2, 1, &cbObj_);
}
// ------------------------------------------------------------------------------------------------
void Renderer::SkyPass() {
    ID3D11ShaderResourceView* nulls[16] = {};
    ctx_->PSSetShaderResources(0, 16, nulls);
    ctx_->VSSetShaderResources(2, 1, nulls);
    ctx_->OMSetRenderTargets(1, &skyRtv_, nullptr);
    D3D11_VIEWPORT vp{0, 0, 256, 128, 0, 1}; ctx_->RSSetViewports(1, &vp);
    ctx_->RSSetState(rsNoMs_); ctx_->OMSetDepthStencilState(dsOff_, 0);
    float bf[4] = {}; ctx_->OMSetBlendState(blendOff_, bf, 0xffffffff);
    ctx_->IASetInputLayout(nullptr); ctx_->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    ctx_->VSSetShader(vsFull_, nullptr, 0); ctx_->PSSetShader(psSkyLut_, nullptr, 0);
    ctx_->Draw(3, 0);
    ctx_->OMSetRenderTargets(0, nullptr, nullptr);
    ctx_->GenerateMips(skySrv_);
    ctx_->OMSetRenderTargets(1, &irrRtv_, nullptr);
    vp = {0, 0, 32, 16, 0, 1}; ctx_->RSSetViewports(1, &vp);
    ctx_->PSSetShaderResources(2, 1, &skySrv_);
    ctx_->PSSetShader(psIrr_, nullptr, 0);
    ctx_->Draw(3, 0);
    ctx_->OMSetRenderTargets(0, nullptr, nullptr);
}

void Renderer::End() {
    drawCallsCur_ = 0;
    ringFirst_ = true;
    if (fp_.views.empty()) return;
    const int tqi = frame_ % kTq;
    ctx_->Begin(tqDisjoint_[tqi]);
    ctx_->End(tq_[tqi][0]);

    ExpandInstanced();
    const View& v0 = fp_.views[0];

    // ---- frame constants ----
    V3 sd = Norm(fp_.sunDir);
    const double E0 = 12.0; // top-of-atmosphere sun illuminance (scene units)
    V3 T = SunTransmittance(sd.y, fp_.altitude);
    // aerosols (haze) dim + redden a low sun a little more
    double hz = std::exp(-0.05 * fp_.haze / std::max(0.05, sd.y));
    sunColor_ = T * (E0 * hz) * Smoothstep(-0.02, 0.03, sd.y);
    Pass csm, cp, mir, main;
    SetupCascades(csm);
    SetupCockpitShadow(cp);
    const bool doMirrors = q_.mirrorW > 0 && (frame_ % std::max(1, q_.mirrorEvery)) == 0;
    const bool doInterior = q_.mirrorW > 0 && (frame_ & 1);   // the interior mirror view (cabin geometry) at half rate
    if (q_.mirrorW > 0) SetupMirrors(mir, doMirrors, doInterior);

    CbFrame f{};
    f.sunDir = ToF4(sd, E0);
    f.sunColor = ToF4(sunColor_, 0);
    f.fog = {(float)(1.2e-5 * fp_.haze), (float)debugView_, 1400.0f, (float)fp_.time};
    EyeAdaptation();
    f.misc = {(float)(fp_.exposure * eyeAdapt_), resScale_, (float)fp_.cloudCover, q_.cloudShadows ? 1.f : 0.f};
    for (int c = 0; c < 4; c++) { f.shadowVP[c] = csmVP_[std::min(c, csmCount_ - 1)]; f.cascadeInfo[c] = {csmTexel_[c], csmRange_[c], 0, 0}; }
    f.shadowParams = {(float)csmCount_, (float)q_.pcfTaps, q_.pcss ? 1.f : 0.f, (float)csmRes_};
    f.cockpitVP = cockpitVP_; f.cockpitInfo = {1, cpTexel_, cpRange_, (float)cpRes_};
    for (int k = 0; k < kMirrorSlots; k++) f.mirrorVP[k] = mirrorVP_[k];
    f.mirrorInfo = {mirrorOn_[0] ? mirrorConvex_[0] : 0.f, mirrorOn_[1] ? mirrorConvex_[1] : 0.f, mirrorOn_[2] ? mirrorConvex_[2] : 0.f, mirrorOn_[3] ? mirrorConvex_[3] : 0.f};   // convex scale per slot (0 = off)
    f.groundAlbedo = {0.10f, 0.105f, 0.075f, (float)fp_.altitude};
    f.wind = {0.8f, 0.6f, 1.0f, q_.cheapRoad ? 1.f : 0.f};   // w: Low-preset road material path
    float wb = fp_.wbTempShift;
    f.grade = {1.0f, 1.0f, 0.18f, q_.bloom ? 0.045f : 0.0f};
    f.wb = {1.0f + 0.06f * wb, 1.0f, 1.0f - 0.08f * wb, 0};
    f.eyeMain = ToF4(v0.eye, q_.grassDist);
    f.mirrorPlane3 = mirrorOn_[3] ? mirrorPlane3_ : F4{0, 0, 0, 0};
    Upload(ctx_, cbFrame_, &f);

    ID3D11Buffer* cbs[4] = {cbFrame_, cbView_, cbObj_, cbPost_};
    ctx_->VSSetConstantBuffers(0, 4, cbs); ctx_->PSSetConstantBuffers(0, 4, cbs);
    ID3D11SamplerState* ss[7] = {sampWrap_, sampClamp_, sampCmp_, sampPoint_, sampSky_, sampAniClamp_, sampRoad_};
    ctx_->VSSetSamplers(0, 7, ss); ctx_->PSSetSamplers(0, 7, ss);
    ctx_->VSSetShaderResources(8, 1, &noiseSrv_);

    // ---- sky LUT + irradiance ----
    SkyPass();
    ctx_->End(tq_[tqi][1]);

    // ---- shadows ----
    ID3D11ShaderResourceView* nulls[48] = {};
    ctx_->PSSetShaderResources(0, 48, nulls);
    ctx_->PSSetShaderResources(kMatSlot0, (UINT)matSrv_.size(), matSrv_.data());
    ctx_->PSSetShaderResources(8, 1, &noiseSrv_);
    for (int k = 0; k < 4; k++) {
        ID3D11ShaderResourceView* s = (userTexSlot_[k] >= 0 && userTexSlot_[k] < (int)userTex_.size()) ? userTex_[userTexSlot_[k]] : nullptr;
        ctx_->PSSetShaderResources(37 + k, 1, &s);
    }
    ctx_->ClearDepthStencilView(csmDsvAll_, D3D11_CLEAR_DEPTH, 1.0f, 0);
    ctx_->OMSetRenderTargets(0, nullptr, csmDsvAll_);
    RenderPass(csm);
    ctx_->ClearDepthStencilView(cpDsv_, D3D11_CLEAR_DEPTH, 1.0f, 0);
    ctx_->OMSetRenderTargets(0, nullptr, cpDsv_);
    RenderPass(cp);
    ctx_->OMSetRenderTargets(0, nullptr, nullptr);
    ctx_->End(tq_[tqi][2]);

    // ---- bind lighting resources for the lit passes ----
    ID3D11ShaderResourceView* lightSrv[7] = {csmSrv_, cpSrv_, skySrv_, irrSrv_, dispSrv_, nullptr, nullptr};
    ctx_->PSSetShaderResources(0, 7, lightSrv);
    ctx_->VSSetShaderResources(2, 1, &skySrv_);   // per-vertex aerial perspective (lit.hlsl)
    float clear[4] = {0, 0, 0, 0};
    float bf[4] = {0, 0, 0, 0};
    auto drawSky = [&](Pass& p) {
        const bool mv = multiView_ && !forceMultiPass_;
        ctx_->OMSetDepthStencilState(dsSky_, 0); ctx_->OMSetBlendState(blendOff_, bf, 0xffffffff);
        ctx_->IASetInputLayout(nullptr);
        ctx_->VSSetShader(vsSky_[mv ? 1 : 0], nullptr, 0); ctx_->PSSetShader(psSky_, nullptr, 0);
        CbObj o{}; o.drawInfo[1] = 1;
        if (mv) {
            ctx_->RSSetViewports((UINT)p.vps.size(), p.vps.data());
            for (int v = 0; v < (int)p.views.size(); v++) o.drawInfo[0] |= (uint32_t)v << (4 * v);
            o.drawInfo[1] = (uint32_t)p.views.size();
            Upload(ctx_, cbObj_, &o);
            ctx_->DrawInstanced(3, (UINT)p.views.size(), 0, 0); drawCallsCur_++;
        } else {
            for (int v = 0; v < (int)p.views.size(); v++) {
                ctx_->RSSetViewports(1, &p.vps[v]); o.drawInfo[0] = v; Upload(ctx_, cbObj_, &o);
                ctx_->DrawInstanced(3, 1, 0, 0); drawCallsCur_++;
            }
        }
    };

    // ---- mirrors ----
    if (!mir.views.empty()) {   // no colour clear: geometry + sky cover each drawn slot; slots not drawn keep their image
        ctx_->ClearDepthStencilView(mirDsv_, D3D11_CLEAR_DEPTH, 0.0f, 0);
        ctx_->OMSetRenderTargets(1, &mirRtv_, mirDsv_);
        RenderPass(mir);
        drawSky(mir);
        ctx_->RSSetState(rsNoMs_);
        DrawParticles(mir);   // dust and smoke behind the car are mostly seen in the mirrors
        ctx_->OMSetRenderTargets(0, nullptr, nullptr);
    }
    ctx_->PSSetShaderResources(5, 1, &mirSrv_);
    ctx_->End(tq_[tqi][3]);

    // ---- main views ----
    // dynamic resolution from the measured GPU time
    // Controller: GPU cost ~ pixels ~ scale^2. Smoothed GPU time (new samples only, the timer lags a few
    // frames) against ~90 % of the frame budget; drops fast on spikes, climbs back slowly, 0.02 steps with
    // hysteresis (no hunting), a few frames between changes so the timer sees the effect of the last one.
    if (q_.dynRes) {
        if (gpuSample_) {
            gpuSample_ = false;
            double budget = 1000.0 / std::max(30.0f, q_.dynTargetFps) * 0.90;
            double g = gpu_.total;
            dynEma_ = dynEma_ <= 0 ? g : dynEma_ + (g - dynEma_) * 0.15;
            if (dynHold_ > 0) dynHold_--;
            else {
                // GPU time at full res (pixels scale with scale^2; ~15 % of the cost does not scale)
                double s2 = (double)resScale_ * resScale_;
                double full = dynEma_ / (0.15 + 0.85 * s2);
                double want = std::sqrt(Clamp((budget / full - 0.15) / 0.85, 0.25, 1.0));
                want = Clamp(want, 0.6, 1.0);
                bool spike = g > budget * 1.35 && resScale_ > 0.6f;
                if (spike || want < resScale_ - 0.03) { resScale_ = (float)std::max(0.6, std::round((spike ? std::min(want, resScale_ - 0.06) : want) * 50) / 50); dynHold_ = 6; dynEma_ = 0; }
                else if (want > resScale_ + 0.05) { resScale_ = (float)std::min(1.0, resScale_ + 0.02); dynHold_ = 10; dynEma_ = 0; }
            }
        }
    } else resScale_ = Clamp(q_.resScale, 0.5f, 1.0f);
    main.kind = PASS_MAIN;
    for (const View& v : fp_.views) {
        ViewGpu g{}; g.viewProj = v.viewProj; g.invViewProj = Inverse(v.viewProj); g.eye = ToF4(v.eye);
        g.right = {v.view.m[0][0], v.view.m[1][0], v.view.m[2][0], 0}; g.up = {v.view.m[0][1], v.view.m[1][1], v.view.m[2][1], 0};
        g.info = {0, 0, 0, msaa_ > 1 ? 1.f : 0.f};
        main.views.push_back(g);
        main.fr.push_back(MakeFrustum(v.viewProj, false, v.eye, 1e9f));
        D3D11_VIEWPORT vp = v.vp; vp.TopLeftX *= resScale_; vp.TopLeftY *= resScale_; vp.Width *= resScale_; vp.Height *= resScale_;
        main.vps.push_back(vp);
    }
    main.lodEye = v0.eye;
    ctx_->ClearRenderTargetView(hdrMsRtv_, clear);
    ctx_->ClearDepthStencilView(dsv_, D3D11_CLEAR_DEPTH, 0.0f, 0); // reversed Z: far = 0
    ctx_->OMSetRenderTargets(1, &hdrMsRtv_, dsv_);
    // opaque + alpha-tested first, then sky (only where nothing was drawn), then blended
    {
        std::vector<Item> all = items_;
        std::vector<Item> opaque, blend;
        for (auto& it : all) ((it.flags & DF_BLEND) ? blend : opaque).push_back(it);
        items_ = opaque; RenderPass(main);
        ctx_->RSSetState(rs_);
        drawSky(main);
        DrawParticles(main);   // after the opaque world + sky, before the blended glass / fences
        if (!blend.empty()) { items_ = blend; RenderPass(main); }
        items_ = all;
    }
    ctx_->OMSetBlendState(blendOff_, bf, 0xffffffff);
    ctx_->End(tq_[tqi][4]);

    PostPass();
    ctx_->End(tq_[tqi][6]);
    ctx_->End(tqDisjoint_[tqi]);
    tqUsed_[tqi] = true;
    drawCalls_ = drawCallsCur_;
    frame_++;
    UpdateTimers();
}

// Particles: one instanced draw (6 vertices per particle and view), premultiplied blend, depth test without writes.
void Renderer::DrawParticles(Pass& p) {
    const int n = (int)(partCpu_.size() / 12);
    if (n <= 0 || !psPart_ || p.views.empty() || (kFxDbg & 4)) return;
    const bool mv = multiView_ && !forceMultiPass_;
    if (!vsPart_[mv ? 1 : 0]) return;
    if (n > partCap_) {   // grow the dynamic buffer (3 float4 per particle)
        SAFE_RELEASE(partBuf_); SAFE_RELEASE(partSrv_);
        partCap_ = std::max(n, 1024) * 3 / 2;
        D3D11_BUFFER_DESC bd{}; bd.Usage = D3D11_USAGE_DYNAMIC; bd.BindFlags = D3D11_BIND_SHADER_RESOURCE; bd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
        bd.ByteWidth = (UINT)(partCap_ * 48);
        if (FAILED(dev_->CreateBuffer(&bd, nullptr, &partBuf_))) { partCap_ = 0; return; }
        D3D11_SHADER_RESOURCE_VIEW_DESC sv{}; sv.Format = DXGI_FORMAT_R32G32B32A32_FLOAT; sv.ViewDimension = D3D11_SRV_DIMENSION_BUFFER;
        sv.Buffer.NumElements = (UINT)partCap_ * 3;
        dev_->CreateShaderResourceView(partBuf_, &sv, &partSrv_);
    }
    D3D11_MAPPED_SUBRESOURCE ms;
    if (FAILED(ctx_->Map(partBuf_, 0, D3D11_MAP_WRITE_DISCARD, 0, &ms))) return;
    memcpy(ms.pData, partCpu_.data(), (size_t)n * 48); ctx_->Unmap(partBuf_, 0);
    float bf[4] = {};
    ctx_->IASetInputLayout(nullptr); ctx_->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    ctx_->OMSetBlendState(blendPremul_, bf, 0xffffffff); ctx_->OMSetDepthStencilState(dsNoWrite_, 0);
    ctx_->VSSetShader(vsPart_[mv ? 1 : 0], nullptr, 0); ctx_->PSSetShader(psPart_, nullptr, 0);
    ctx_->VSSetShaderResources(9, 1, &partSrv_);
    ID3D11ShaderResourceView* lightVs[4] = {csmSrv_, cpSrv_, skySrv_, irrSrv_};   // per-vertex particle lighting
    ctx_->VSSetShaderResources(0, 4, lightVs);
    // smallest drawn radius: ~1.3 pixels (angular size of a pixel from the first view's projection)
    const View& v0 = fp_.views[0];
    const float pixAng = 2.0f / std::max(1e-3f, v0.proj.m[1][1] * std::max(1.0f, v0.vp.Height * resScale_));
    CbObj o{}; o.matP = {pixAng * 1.3f, 0, 0, 0};
    const int nv = (int)p.views.size();
    if (mv) {
        ctx_->RSSetViewports((UINT)p.vps.size(), p.vps.data());
        for (int v = 0; v < nv; v++) o.drawInfo[0] |= (uint32_t)v << (4 * v);
        o.drawInfo[1] = (uint32_t)nv;
        Upload(ctx_, cbObj_, &o);
        ctx_->VSSetConstantBuffers(2, 1, &cbObj_); ctx_->PSSetConstantBuffers(2, 1, &cbObj_);
        ctx_->DrawInstanced(6, (UINT)(n * nv), 0, 0); drawCallsCur_++;
    } else {
        for (int v = 0; v < nv; v++) {
            ctx_->RSSetViewports(1, &p.vps[v]); o.drawInfo[0] = (uint32_t)v; o.drawInfo[1] = 1; Upload(ctx_, cbObj_, &o);
            ctx_->VSSetConstantBuffers(2, 1, &cbObj_); ctx_->PSSetConstantBuffers(2, 1, &cbObj_);
            ctx_->DrawInstanced(6, (UINT)n, 0, 0); drawCallsCur_++;
        }
    }
    ID3D11ShaderResourceView* nul = nullptr; ctx_->VSSetShaderResources(9, 1, &nul);
    ctx_->VSSetShaderResources(0, 1, &nul); ctx_->VSSetShaderResources(1, 1, &nul); ctx_->VSSetShaderResources(3, 1, &nul);
    ctx_->OMSetBlendState(blendOff_, bf, 0xffffffff); ctx_->OMSetDepthStencilState(dsLess_, 0);
}

void Renderer::PostPass() {
    ID3D11ShaderResourceView* nulls[8] = {};
    ctx_->PSSetShaderResources(0, 8, nulls);
    if (msaa_ > 1) ctx_->ResolveSubresource(hdr_, 0, hdrMs_, 0, DXGI_FORMAT_R11G11B10_FLOAT);
    ctx_->RSSetState(rsNoMs_); ctx_->OMSetDepthStencilState(dsOff_, 0);
    ctx_->IASetInputLayout(nullptr); ctx_->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    ctx_->VSSetShader(vsFull_, nullptr, 0);
    float bf[4] = {};
    CbPost cp{};
    // ---- post-fx constants: translational motion blur (the eye's travel over the shutter time, rotation
    // excluded: the eyes stabilise that) and the sun in each main view ----
    {
        const double t = fp_.time; const V3 eye = fp_.views[0].eye;
        if (prevEyeT_ >= 0 && t > prevEyeT_ + 1e-4) {
            V3 v = (eye - prevEye_) / (t - prevEyeT_);
            if (Len(v) > 120) v = eyeVel_;                         // teleport (reset): keep the old estimate
            eyeVel_ = eyeVel_ + (v - eyeVel_) * std::min(1.0, (t - prevEyeT_) / 0.04);
        }
        if (t != prevEyeT_) { prevEye_ = eye; prevEyeT_ = t; }
        CbFx fx{};
        const int nv = std::min(3, (int)fp_.views.size());
        const V3 d = eyeVel_ * kShutter;
        const M4 T = M4::Translate((float)d.x, (float)d.y, (float)d.z);
        const bool fxOk = depthSrv_ != nullptr;
        for (int v = 0; v < nv; v++) {
            const View& vw = fp_.views[v];
            fx.prevVP[v] = T * vw.viewProj;
            fx.rect[v] = {vw.vp.TopLeftX * resScale_, vw.vp.TopLeftY * resScale_, vw.vp.Width * resScale_, vw.vp.Height * resScale_};
            // sun position (direction: w = 0); visibility fades out as it leaves the screen
            const V3 s = Norm(fp_.sunDir);
            const M4& m = vw.viewProj;
            double cx = s.x * m.m[0][0] + s.y * m.m[1][0] + s.z * m.m[2][0], cy = s.x * m.m[0][1] + s.y * m.m[1][1] + s.z * m.m[2][1];
            double cw = s.x * m.m[0][3] + s.y * m.m[1][3] + s.z * m.m[2][3];
            float vis = 0, nx = 0, ny = 0;
            if (cw > 1e-4) { nx = (float)(cx / cw); ny = (float)(cy / cw); vis = (float)Clamp(2.2 - std::max(std::fabs(nx), std::fabs(ny)), 0.0, 1.0); }
            vis *= (float)Smoothstep(-0.02, 0.08, s.y);
            // motion blur weight: the side screens (peripheral vision, where speed is read); the centre screen
            // only on Ultra (gaze stays sharp ahead, and it saves a third of the cost on High)
            const float w = nv == 3 ? (v == 1 ? (q_.motionBlur >= 10 ? 0.5f : 0.0f) : 1.0f) : 0.8f;
            fx.sun[v] = {nx, ny, vis, w};
        }
        fx.worldToCar = Inverse(fp_.carWorld);
        bool sunSeen = false; for (int v = 0; v < nv; v++) sunSeen |= fx.sun[v].z > 0;
        shaftsOn_ = fxOk && q_.sunShafts && psShaftMask_ && psShaftBlur_ && sunSeen && !(kFxDbg & 2);   // only while a screen sees the sun
        fx.fx = {(float)(fxOk && !(kFxDbg & 1) ? q_.motionBlur : 0), 1.0f, shaftsOn_ ? 0.38f : 0.0f, q_.grain};
        fx.fx2 = {(float)nv, (float)w_, (float)h_, 0.05f / 2.2f};   // w: reversed-Z depth of points nearer than 2.2 m (near plane 0.05 m)
        Upload(ctx_, cbFx_, &fx);
        ctx_->PSSetConstantBuffers(4, 1, &cbFx_);
    }
    // ---- sun shafts: sky (depth = far) near the sun at quarter resolution, radially blurred toward the sun ----
    const bool shafts = shaftsOn_;
    if (shafts) {
        ctx_->OMSetBlendState(blendOff_, bf, 0xffffffff);
        D3D11_VIEWPORT vp{0, 0, (float)shaftW_, (float)shaftH_, 0, 1}; ctx_->RSSetViewports(1, &vp);
        ctx_->OMSetRenderTargets(1, &shaftRtv_[0], nullptr);
        cp.a = {1.0f / w_, 1.0f / h_, resScale_, resScale_}; Upload(ctx_, cbPost_, &cp);
        ID3D11ShaderResourceView* s3[3] = {hdrSrv_, nullptr, depthSrv_};
        ctx_->PSSetShaderResources(0, 3, s3);
        ctx_->PSSetShader(psShaftMask_, nullptr, 0); ctx_->Draw(3, 0);
        ctx_->PSSetShaderResources(0, 3, nulls);
        ctx_->OMSetRenderTargets(1, &shaftRtv_[1], nullptr);
        cp.a = {1.0f / shaftW_, 1.0f / shaftH_, resScale_, resScale_}; Upload(ctx_, cbPost_, &cp);
        ctx_->PSSetShaderResources(0, 1, &shaftSrv_[0]);
        ctx_->PSSetShader(psShaftBlur_, nullptr, 0); ctx_->Draw(3, 0);
        ctx_->PSSetShaderResources(0, 1, nulls);
        ctx_->OMSetRenderTargets(0, nullptr, nullptr);
    }
    if (q_.bloom) {
        for (int i = 0; i < kBloom; i++) {
            ctx_->OMSetBlendState(blendOff_, bf, 0xffffffff);
            ctx_->OMSetRenderTargets(1, &bloomRtv_[i], nullptr);
            D3D11_VIEWPORT vp{0, 0, (float)bloomW_[i], (float)bloomH_[i], 0, 1}; ctx_->RSSetViewports(1, &vp);
            int sw = i == 0 ? w_ : bloomW_[i - 1], sh = i == 0 ? h_ : bloomH_[i - 1];
            float us = i == 0 ? resScale_ : 1.0f;
            cp.a = {1.0f / sw, 1.0f / sh, us, us}; Upload(ctx_, cbPost_, &cp);
            ID3D11ShaderResourceView* src = i == 0 ? hdrSrv_ : bloomSrv_[i - 1];
            ctx_->PSSetShaderResources(0, 1, &src);
            ctx_->PSSetShader(i == 0 ? psDownFirst_ : psDown_, nullptr, 0);
            ctx_->Draw(3, 0);
            ctx_->PSSetShaderResources(0, 1, nulls);
        }
        {   // eye adaptation: copy the smallest level (pure downsample, before the up passes add into the others)
            const int s = frame_ % kEye;
            if (eyeStage_[s] && !eyeBusy_[s]) { ctx_->CopyResource(eyeStage_[s], bloomTex_[kBloom - 1]); eyeBusy_[s] = true; }
        }
        ctx_->OMSetBlendState(blendAdd_, bf, 0xffffffff);
        for (int i = kBloom - 1; i > 0; i--) {
            ctx_->OMSetRenderTargets(1, &bloomRtv_[i - 1], nullptr);
            D3D11_VIEWPORT vp{0, 0, (float)bloomW_[i - 1], (float)bloomH_[i - 1], 0, 1}; ctx_->RSSetViewports(1, &vp);
            cp.a = {1.0f / bloomW_[i], 1.0f / bloomH_[i], 1, 1}; cp.b = {0.85f, 0, 0, 0}; Upload(ctx_, cbPost_, &cp);
            ctx_->PSSetShaderResources(0, 1, &bloomSrv_[i]);
            ctx_->PSSetShader(psUp_, nullptr, 0);
            ctx_->Draw(3, 0);
            ctx_->PSSetShaderResources(0, 1, nulls);
        }
    }
    // timestamp before writing the swap chain buffer: with a flip-model swap chain the GPU may wait there
    // for the buffer to come back from the display (vsync), which is not render cost
    ctx_->End(tq_[frame_ % kTq][5]);
    ctx_->OMSetBlendState(blendOff_, bf, 0xffffffff);
    ctx_->OMSetRenderTargets(1, &bbRtvSrgb_, nullptr);
    D3D11_VIEWPORT full{0, 0, (float)w_, (float)h_, 0, 1};
    ctx_->RSSetViewports(1, &full);
    cp.a = {1.0f / w_, 1.0f / h_, resScale_, resScale_}; cp.b = {(float)frame_, (float)w_, (float)h_, q_.bloom ? 1.f : 0.f}; Upload(ctx_, cbPost_, &cp);
    // depth only when the motion blur reads it (binding a compressed MSAA depth buffer can cost a decompress)
    const bool mbOn = q_.motionBlur > 0 && !(kFxDbg & 1);
    ID3D11ShaderResourceView* srcs[4] = {hdrSrv_, bloomSrv_[0], mbOn ? depthSrv_ : nullptr, shafts ? shaftSrv_[1] : nullptr};
    ctx_->PSSetShaderResources(0, 4, srcs);
    const bool toneFx = psToneFx_ && (q_.motionBlur > 0 || shafts || q_.grain > 0);
    ctx_->PSSetShader(toneFx ? psToneFx_ : psTone_, nullptr, 0);
    ctx_->Draw(3, 0);
    ctx_->PSSetShaderResources(0, 4, nulls);
}

void Renderer::UpdateTimers() {
    int i = frame_ % kTq; // oldest
    if (!tqUsed_[i]) return;
    D3D11_QUERY_DATA_TIMESTAMP_DISJOINT dj;
    if (ctx_->GetData(tqDisjoint_[i], &dj, sizeof dj, D3D11_ASYNC_GETDATA_DONOTFLUSH) != S_OK) return;
    UINT64 t[kTs];
    for (int k = 0; k < kTs; k++) if (ctx_->GetData(tq_[i][k], &t[k], sizeof(UINT64), D3D11_ASYNC_GETDATA_DONOTFLUSH) != S_OK) return;
    tqUsed_[i] = false;
    if (dj.Disjoint || dj.Frequency == 0) return;
    auto ms = [&](int a, int b) { return (double)(t[b] - t[a]) / dj.Frequency * 1000.0; };
    // offscreen: the final tonemap is real work (no present wait) -> include it; windowed: up to the last
    // pass before the back buffer, plus a fixed estimate of the tonemap pass (~0.04 ms per megapixel on this class of GPU)
    gpu_.sky = ms(0, 1); gpu_.shadows = ms(1, 2); gpu_.mirrors = ms(2, 3); gpu_.main = ms(3, 4);
    double tone = offscreen_ ? ms(5, 6) : 0.04 * (w_ * (double)h_) / 1e6;
    gpu_.post = ms(4, 5) + tone; gpu_.total = ms(0, 5) + tone;
    gpuSample_ = true;
}

void Renderer::BindBackBuffer() {
    ctx_->OMSetRenderTargets(1, &bbRtv_, nullptr);
    D3D11_VIEWPORT full{0, 0, (float)winW_, (float)winH_, 0, 1};
    ctx_->RSSetViewports(1, &full);
}

// Mirror atlas (R11G11B10 HDR) -> PNG with a simple tone curve, for tests. Returns the fraction of
// "road-like" pixels (grey, low saturation, darker than the sky) in the lower and upper half of each slot.
static float UF(uint32_t bits, int mbits) {
    uint32_t e = bits >> mbits, m = bits & ((1u << mbits) - 1);
    if (e == 0) return (float)m / (1 << mbits) * std::pow(2.0f, -14.0f);
    if (e == 31) return 65504.0f;
    return (1.0f + (float)m / (1 << mbits)) * std::pow(2.0f, (float)e - 15.0f);
}
// Eye adaptation, lift only: when the view out of the car is dim (golden hour in the shade of the trees), the
// eyes adapt and the exposure rises a little (up to +0.7 EV); a bright frame never goes below the time-of-day
// exposure, so midday and sunlit golden-hour frames look as before. Metered from the smallest bloom level
// (1/64 of the frame, already the HDR radiance), read back from a staging ring without stalling (the copy
// is 2+ frames old).
void Renderer::EyeAdaptation() {
    const double t = fp_.time, dt = eyeT_ < 0 ? 0.0 : Clamp(t - eyeT_, 0.0, 0.25);
    eyeT_ = t;
    const float expo = (float)fp_.exposure * 0.56f;   // as the tonemap scales the scene
    for (int k = 1; k <= kEye; k++) {
        const int s = (frame_ + k) % kEye;            // oldest copy first
        if (!eyeBusy_[s] || !eyeStage_[s]) continue;
        D3D11_MAPPED_SUBRESOURCE ms;
        if (ctx_->Map(eyeStage_[s], 0, D3D11_MAP_READ, D3D11_MAP_FLAG_DO_NOT_WAIT, &ms) != S_OK) continue;
        const int w = bloomW_[kBloom - 1], h = bloomH_[kBloom - 1];
        eyeLum_.clear();
        for (int y = 0; y < h; y++) {
            const uint32_t* row = (const uint32_t*)((const uint8_t*)ms.pData + (size_t)y * ms.RowPitch);
            for (int x = 0; x < w; x++) {
                const uint32_t v = row[x];
                const float r = UF(v & 0x7FF, 6), g = UF((v >> 11) & 0x7FF, 6), b = UF((v >> 22) & 0x3FF, 5);
                const float l = (0.2126f * r + 0.7152f * g + 0.0722f * b) * expo;
                if (std::isfinite(l)) eyeLum_.push_back(std::max(l, 1e-4f));
            }
        }
        ctx_->Unmap(eyeStage_[s], 0);
        eyeBusy_[s] = false;
        // the view out of the car: the 60th-95th percentile band. The cabin fills the dark half of every frame
        // at every time of day (it metered the same at midday and in the golden-hour shade); the top 5 % is
        // sun and sky.
        const size_t n = eyeLum_.size();
        if (n >= 16) {
            std::sort(eyeLum_.begin(), eyeLum_.end());
            double sum = 0; size_t a = n * 60 / 100, e = n * 95 / 100;
            for (size_t i = a; i < e; i++) sum += std::log2((double)eyeLum_[i]);
            eyeKey_ = (float)std::exp2(sum / (double)(e - a));
        }
    }
    // target: +0.5 EV per EV the frame is below the reference key, capped at +0.7 EV; ~1 s to adapt
    const float kRef = 0.045f;   // the dimmest midday frames on the lap (0.045-0.07); golden-hour shade ~0.022
    const float want = eyeKey_ > 0 ? Clamp(std::sqrt(kRef / eyeKey_), 1.0f, 1.62f) : 1.0f;
    if (!q_.bloom) eyeAdapt_ = 1;
    else eyeAdapt_ += (want - eyeAdapt_) * (float)(1 - std::exp(-dt / 1.0));
}

bool Renderer::SaveMirrorAtlas(const std::wstring& path, float stats[4][2]) {
    if (!mirTex_) return false;
    D3D11_TEXTURE2D_DESC td; mirTex_->GetDesc(&td);
    td.Usage = D3D11_USAGE_STAGING; td.BindFlags = 0; td.CPUAccessFlags = D3D11_CPU_ACCESS_READ; td.MiscFlags = 0;
    ID3D11Texture2D* st = nullptr; dev_->CreateTexture2D(&td, nullptr, &st);
    if (!st) return false;
    ctx_->CopyResource(st, mirTex_);
    D3D11_MAPPED_SUBRESOURCE ms; bool ok = false;
    if (SUCCEEDED(ctx_->Map(st, 0, D3D11_MAP_READ, 0, &ms))) {
        std::vector<uint8_t> buf((size_t)td.Width * td.Height * 4);
        int cnt[kMirrorSlots][2] = {}, tot[kMirrorSlots][2] = {};
        const float k = (float)(fp_.exposure * 0.35);
        for (UINT y = 0; y < td.Height; y++) {
            const uint32_t* src = (const uint32_t*)((const uint8_t*)ms.pData + (size_t)y * ms.RowPitch);
            for (UINT x = 0; x < td.Width; x++) {
                uint32_t v = src[x];
                float r = UF(v & 0x7FF, 6), g = UF((v >> 11) & 0x7FF, 6), b = UF((v >> 22) & 0x3FF, 5);
                float c[3] = {r * k, g * k, b * k};
                uint8_t* d = &buf[((size_t)y * td.Width + x) * 4];
                for (int j = 0; j < 3; j++) d[2 - j] = (uint8_t)(255.0f * std::pow(c[j] / (1 + c[j]), 1 / 2.2f));
                d[3] = 255;
                int slot = std::min(kMirrorSlots - 1, (int)(x / std::max(1, mirW_))), half = y < td.Height / 2 ? 1 : 0;
                float mx = std::max({r, g, b}), mn = std::min({r, g, b});
                bool sky = b > r * 1.15f && b > g * 1.02f && mx > 0.05f;           // bluish and bright
                bool ground = !sky && mx > 1e-4f && (mx - mn) / mx < 0.45f;           // greyish road / wall / terrain
                tot[slot][half]++; if (ground) cnt[slot][half]++;
            }
        }
        if (stats) for (int s = 0; s < kMirrorSlots; s++) for (int h = 0; h < 2; h++) stats[s][h] = tot[s][h] ? (float)cnt[s][h] / tot[s][h] : 0;
        ctx_->Unmap(st, 0);
        CoInitializeEx(nullptr, COINIT_MULTITHREADED);
        IWICImagingFactory* f = nullptr;
        if (SUCCEEDED(CoCreateInstance(CLSID_WICImagingFactory, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&f)))) {
            IWICStream* s = nullptr; IWICBitmapEncoder* e = nullptr; IWICBitmapFrameEncode* fr = nullptr;
            f->CreateStream(&s); s->InitializeFromFilename(path.c_str(), GENERIC_WRITE);
            f->CreateEncoder(GUID_ContainerFormatPng, nullptr, &e); e->Initialize(s, WICBitmapEncoderNoCache);
            e->CreateNewFrame(&fr, nullptr); fr->Initialize(nullptr); fr->SetSize(td.Width, td.Height);
            WICPixelFormatGUID pf = GUID_WICPixelFormat32bppBGRA; fr->SetPixelFormat(&pf);
            ok = SUCCEEDED(fr->WritePixels(td.Height, td.Width * 4, (UINT)buf.size(), buf.data()));
            fr->Commit(); e->Commit(); fr->Release(); e->Release(); s->Release(); f->Release();
        }
    }
    st->Release();
    return ok;
}

bool Renderer::SaveScreenshot(const std::wstring& path) {
    ID3D11Texture2D* bb = nullptr;
    if (offscreen_) { bb = offTex_; bb->AddRef(); }
    else if (FAILED(sc_->GetBuffer(0, __uuidof(ID3D11Texture2D), (void**)&bb))) return false;
    D3D11_TEXTURE2D_DESC td; bb->GetDesc(&td);
    td.Usage = D3D11_USAGE_STAGING; td.BindFlags = 0; td.CPUAccessFlags = D3D11_CPU_ACCESS_READ; td.MiscFlags = 0;
    if (td.Format == DXGI_FORMAT_R8G8B8A8_TYPELESS) td.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    ID3D11Texture2D* st = nullptr;
    dev_->CreateTexture2D(&td, nullptr, &st);
    if (!st) { bb->Release(); return false; }
    ctx_->CopyResource(st, bb); bb->Release();
    D3D11_MAPPED_SUBRESOURCE ms;
    bool ok = false;
    if (SUCCEEDED(ctx_->Map(st, 0, D3D11_MAP_READ, 0, &ms))) {
        CoInitializeEx(nullptr, COINIT_MULTITHREADED);
        IWICImagingFactory* f = nullptr;
        if (SUCCEEDED(CoCreateInstance(CLSID_WICImagingFactory, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&f)))) {
            IWICStream* s = nullptr; IWICBitmapEncoder* e = nullptr; IWICBitmapFrameEncode* fr = nullptr;
            f->CreateStream(&s); s->InitializeFromFilename(path.c_str(), GENERIC_WRITE);
            f->CreateEncoder(GUID_ContainerFormatPng, nullptr, &e); e->Initialize(s, WICBitmapEncoderNoCache);
            e->CreateNewFrame(&fr, nullptr); fr->Initialize(nullptr); fr->SetSize(td.Width, td.Height);
            WICPixelFormatGUID pf = GUID_WICPixelFormat32bppBGRA; fr->SetPixelFormat(&pf);
            std::vector<uint8_t> buf((size_t)td.Width * td.Height * 4);
            for (UINT y = 0; y < td.Height; y++) {
                const uint8_t* src = (const uint8_t*)ms.pData + (size_t)y * ms.RowPitch;
                uint8_t* dst = &buf[(size_t)y * td.Width * 4];
                for (UINT x = 0; x < td.Width; x++) { dst[x * 4 + 0] = src[x * 4 + 2]; dst[x * 4 + 1] = src[x * 4 + 1]; dst[x * 4 + 2] = src[x * 4 + 0]; dst[x * 4 + 3] = 255; }
            }
            ok = SUCCEEDED(fr->WritePixels(td.Height, td.Width * 4, (UINT)buf.size(), buf.data()));
            fr->Commit(); e->Commit();
            fr->Release(); e->Release(); s->Release(); f->Release();
        }
        ctx_->Unmap(st, 0);
    }
    st->Release();
    return ok;
}

void Renderer::Present(int syncInterval) {
    const bool vsync = syncInterval > 0;
    if (offscreen_) {
        float c[4] = {0.02f, 0.02f, 0.03f, 1}; ctx_->ClearRenderTargetView(bbRtv_, c);
    }
    HRESULT hr = sc_->Present(vsync ? std::min(syncInterval, 4) : 0, (!vsync && tearing_) ? DXGI_PRESENT_ALLOW_TEARING : 0);
    if (hr == DXGI_ERROR_DEVICE_REMOVED || hr == DXGI_ERROR_DEVICE_RESET || hr == DXGI_ERROR_DEVICE_HUNG) deviceLost_ = true;
}
