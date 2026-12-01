#include "renderer.h"
#include <d3dcompiler.h>
#include <wincodec.h>
#include "../core/ini.h"

#define SAFE_RELEASE(x) do { if (x) { (x)->Release(); (x) = nullptr; } } while (0)

struct CbFrame { F4 sunDir, sunColor, skyZenith, skyHorizon, ground, misc; };
struct CbView { M4 viewProj, invViewProj; F4 eye; };
struct CbObj { M4 world; F4 color, params, params2; };

static M4 Inverse(const M4& M) {
    const float* m = &M.m[0][0]; float inv[16];
    inv[0] = m[5]*m[10]*m[15]-m[5]*m[11]*m[14]-m[9]*m[6]*m[15]+m[9]*m[7]*m[14]+m[13]*m[6]*m[11]-m[13]*m[7]*m[10];
    inv[4] = -m[4]*m[10]*m[15]+m[4]*m[11]*m[14]+m[8]*m[6]*m[15]-m[8]*m[7]*m[14]-m[12]*m[6]*m[11]+m[12]*m[7]*m[10];
    inv[8] = m[4]*m[9]*m[15]-m[4]*m[11]*m[13]-m[8]*m[5]*m[15]+m[8]*m[7]*m[13]+m[12]*m[5]*m[11]-m[12]*m[7]*m[9];
    inv[12] = -m[4]*m[9]*m[14]+m[4]*m[10]*m[13]+m[8]*m[5]*m[14]-m[8]*m[6]*m[13]-m[12]*m[5]*m[10]+m[12]*m[6]*m[9];
    inv[1] = -m[1]*m[10]*m[15]+m[1]*m[11]*m[14]+m[9]*m[2]*m[15]-m[9]*m[3]*m[14]-m[13]*m[2]*m[11]+m[13]*m[3]*m[10];
    inv[5] = m[0]*m[10]*m[15]-m[0]*m[11]*m[14]-m[8]*m[2]*m[15]+m[8]*m[3]*m[14]+m[12]*m[2]*m[11]-m[12]*m[3]*m[10];
    inv[9] = -m[0]*m[9]*m[15]+m[0]*m[11]*m[13]+m[8]*m[1]*m[15]-m[8]*m[3]*m[13]-m[12]*m[1]*m[11]+m[12]*m[3]*m[9];
    inv[13] = m[0]*m[9]*m[14]-m[0]*m[10]*m[13]-m[8]*m[1]*m[14]+m[8]*m[2]*m[13]+m[12]*m[1]*m[10]-m[12]*m[2]*m[9];
    inv[2] = m[1]*m[6]*m[15]-m[1]*m[7]*m[14]-m[5]*m[2]*m[15]+m[5]*m[3]*m[14]+m[13]*m[2]*m[7]-m[13]*m[3]*m[6];
    inv[6] = -m[0]*m[6]*m[15]+m[0]*m[7]*m[14]+m[4]*m[2]*m[15]-m[4]*m[3]*m[14]-m[12]*m[2]*m[7]+m[12]*m[3]*m[6];
    inv[10] = m[0]*m[5]*m[15]-m[0]*m[7]*m[13]-m[4]*m[1]*m[15]+m[4]*m[3]*m[13]+m[12]*m[1]*m[7]-m[12]*m[3]*m[5];
    inv[14] = -m[0]*m[5]*m[14]+m[0]*m[6]*m[13]+m[4]*m[1]*m[14]-m[4]*m[2]*m[13]-m[12]*m[1]*m[6]+m[12]*m[2]*m[5];
    inv[3] = -m[1]*m[6]*m[11]+m[1]*m[7]*m[10]+m[5]*m[2]*m[11]-m[5]*m[3]*m[10]-m[9]*m[2]*m[7]+m[9]*m[3]*m[6];
    inv[7] = m[0]*m[6]*m[11]-m[0]*m[7]*m[10]-m[4]*m[2]*m[11]+m[4]*m[3]*m[10]+m[8]*m[2]*m[7]-m[8]*m[3]*m[6];
    inv[11] = -m[0]*m[5]*m[11]+m[0]*m[7]*m[9]+m[4]*m[1]*m[11]-m[4]*m[3]*m[9]-m[8]*m[1]*m[7]+m[8]*m[3]*m[5];
    inv[15] = m[0]*m[5]*m[10]-m[0]*m[6]*m[9]-m[4]*m[1]*m[10]+m[4]*m[2]*m[9]+m[8]*m[1]*m[6]-m[8]*m[2]*m[5];
    double det = m[0]*inv[0]+m[1]*inv[4]+m[2]*inv[8]+m[3]*inv[12];
    M4 r; if (det == 0) return M4::Identity();
    for (int i = 0; i < 16; i++) (&r.m[0][0])[i] = (float)(inv[i] / det);
    return r;
}

bool Renderer::Init(HWND hwnd, int msaa) {
    hwnd_ = hwnd; msaa_ = msaa;
    RECT rc; GetClientRect(hwnd, &rc); w_ = std::max(1L, rc.right - rc.left); h_ = std::max(1L, rc.bottom - rc.top);
    UINT flags = 0;
#ifdef _DEBUG
    flags |= D3D11_CREATE_DEVICE_DEBUG;
#endif
    D3D_FEATURE_LEVEL fl[] = {D3D_FEATURE_LEVEL_11_1, D3D_FEATURE_LEVEL_11_0};
    if (FAILED(D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, flags, fl, 2, D3D11_SDK_VERSION, &dev_, nullptr, &ctx_))) {
        err_ = "D3D11CreateDevice failed"; return false;
    }
    IDXGIDevice* dd = nullptr; dev_->QueryInterface(&dd);
    IDXGIAdapter* ad = nullptr; dd->GetAdapter(&ad);
    IDXGIFactory2* fac = nullptr; ad->GetParent(__uuidof(IDXGIFactory2), (void**)&fac);
    IDXGIFactory5* f5 = nullptr;
    if (SUCCEEDED(fac->QueryInterface(&f5))) { BOOL t = FALSE; f5->CheckFeatureSupport(DXGI_FEATURE_PRESENT_ALLOW_TEARING, &t, sizeof t); tearing_ = t; f5->Release(); }
    DXGI_SWAP_CHAIN_DESC1 sd{};
    sd.Width = w_; sd.Height = h_; sd.Format = DXGI_FORMAT_R8G8B8A8_UNORM; sd.SampleDesc.Count = 1;
    sd.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT; sd.BufferCount = 3; sd.SwapEffect = DXGI_SWAP_EFFECT_FLIP_DISCARD;
    sd.Flags = tearing_ ? DXGI_SWAP_CHAIN_FLAG_ALLOW_TEARING : 0;
    HRESULT hr = fac->CreateSwapChainForHwnd(dev_, hwnd, &sd, nullptr, nullptr, &sc_);
    fac->MakeWindowAssociation(hwnd, DXGI_MWA_NO_ALT_ENTER);
    fac->Release(); ad->Release(); dd->Release();
    if (FAILED(hr)) { err_ = "CreateSwapChain failed"; return false; }

    D3D11_BUFFER_DESC bd{}; bd.Usage = D3D11_USAGE_DYNAMIC; bd.BindFlags = D3D11_BIND_CONSTANT_BUFFER; bd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    bd.ByteWidth = sizeof(CbFrame); dev_->CreateBuffer(&bd, nullptr, &cbFrame_);
    bd.ByteWidth = sizeof(CbView); dev_->CreateBuffer(&bd, nullptr, &cbView_);
    bd.ByteWidth = sizeof(CbObj); dev_->CreateBuffer(&bd, nullptr, &cbObj_);

    D3D11_RASTERIZER_DESC rd{}; rd.FillMode = D3D11_FILL_SOLID; rd.CullMode = D3D11_CULL_NONE; rd.DepthClipEnable = TRUE;
    rd.MultisampleEnable = TRUE; rd.AntialiasedLineEnable = FALSE;
    dev_->CreateRasterizerState(&rd, &rs_);
    D3D11_DEPTH_STENCIL_DESC ds{}; ds.DepthEnable = TRUE; ds.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ALL; ds.DepthFunc = D3D11_COMPARISON_GREATER_EQUAL; // reversed Z
    dev_->CreateDepthStencilState(&ds, &dsLess_);
    ds.DepthEnable = FALSE; ds.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ZERO;
    dev_->CreateDepthStencilState(&ds, &dsOff_);
    D3D11_SAMPLER_DESC sm{}; sm.Filter = D3D11_FILTER_MIN_MAG_MIP_LINEAR; sm.AddressU = sm.AddressV = sm.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP; sm.MaxLOD = D3D11_FLOAT32_MAX;
    dev_->CreateSamplerState(&sm, &samp_);
    D3D11_BLEND_DESC bl{}; bl.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
    dev_->CreateBlendState(&bl, &blendOff_);

    if (!ReloadShaders()) return false;
    return CreateTargets();
}

bool Renderer::Compile(const std::string& file, const char* entry, const char* target, ID3DBlob** out) {
    std::string path = DataDir() + "shaders\\" + file;
    std::wstring wp(path.begin(), path.end());
    ID3DBlob* errs = nullptr;
    HRESULT hr = D3DCompileFromFile(wp.c_str(), nullptr, D3D_COMPILE_STANDARD_FILE_INCLUDE, entry, target,
                                    D3DCOMPILE_OPTIMIZATION_LEVEL3, 0, out, &errs);
    if (FAILED(hr)) {
        err_ = path + ": " + (errs ? std::string((const char*)errs->GetBufferPointer(), errs->GetBufferSize()) : std::string("file not found"));
        SAFE_RELEASE(errs); return false;
    }
    SAFE_RELEASE(errs);
    return true;
}

bool Renderer::ReloadShaders() {
    ID3DBlob *vs = nullptr, *ps = nullptr, *vf = nullptr, *sky = nullptr, *tone = nullptr;
    if (!Compile("lit.hlsl", "VSMain", "vs_5_0", &vs) || !Compile("lit.hlsl", "PSMain", "ps_5_0", &ps) ||
        !Compile("post.hlsl", "VSFull", "vs_5_0", &vf) || !Compile("post.hlsl", "PSSky", "ps_5_0", &sky) ||
        !Compile("post.hlsl", "PSTone", "ps_5_0", &tone)) {
        SAFE_RELEASE(vs); SAFE_RELEASE(ps); SAFE_RELEASE(vf); SAFE_RELEASE(sky); SAFE_RELEASE(tone);
        return false;
    }
    SAFE_RELEASE(vsLit_); SAFE_RELEASE(psLit_); SAFE_RELEASE(layout_); SAFE_RELEASE(vsFull_); SAFE_RELEASE(psSky_); SAFE_RELEASE(psTone_);
    dev_->CreateVertexShader(vs->GetBufferPointer(), vs->GetBufferSize(), nullptr, &vsLit_);
    dev_->CreatePixelShader(ps->GetBufferPointer(), ps->GetBufferSize(), nullptr, &psLit_);
    dev_->CreateVertexShader(vf->GetBufferPointer(), vf->GetBufferSize(), nullptr, &vsFull_);
    dev_->CreatePixelShader(sky->GetBufferPointer(), sky->GetBufferSize(), nullptr, &psSky_);
    dev_->CreatePixelShader(tone->GetBufferPointer(), tone->GetBufferSize(), nullptr, &psTone_);
    D3D11_INPUT_ELEMENT_DESC il[] = {
        {"POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, 0, D3D11_INPUT_PER_VERTEX_DATA, 0},
        {"NORMAL", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0},
        {"TEXCOORD", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, 24, D3D11_INPUT_PER_VERTEX_DATA, 0},
        {"COLOR", 0, DXGI_FORMAT_R8G8B8A8_UNORM, 0, 36, D3D11_INPUT_PER_VERTEX_DATA, 0},
    };
    dev_->CreateInputLayout(il, 4, vs->GetBufferPointer(), vs->GetBufferSize(), &layout_);
    vs->Release(); ps->Release(); vf->Release(); sky->Release(); tone->Release();
    return true;
}

bool Renderer::CreateTargets() {
    ID3D11Texture2D* bb = nullptr;
    sc_->GetBuffer(0, __uuidof(ID3D11Texture2D), (void**)&bb);
    D3D11_RENDER_TARGET_VIEW_DESC rv{}; rv.ViewDimension = D3D11_RTV_DIMENSION_TEXTURE2D;
    rv.Format = DXGI_FORMAT_R8G8B8A8_UNORM; dev_->CreateRenderTargetView(bb, &rv, &bbRtv_);
    rv.Format = DXGI_FORMAT_R8G8B8A8_UNORM_SRGB; dev_->CreateRenderTargetView(bb, &rv, &bbRtvSrgb_);
    bb->Release();

    UINT q = 0;
    int samples = msaa_;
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
    td.Format = DXGI_FORMAT_D32_FLOAT; td.SampleDesc.Count = msaa_; td.BindFlags = D3D11_BIND_DEPTH_STENCIL;
    dev_->CreateTexture2D(&td, nullptr, &depth_);
    dev_->CreateDepthStencilView(depth_, nullptr, &dsv_);
    return true;
}

void Renderer::ReleaseTargets() {
    SAFE_RELEASE(bbRtv_); SAFE_RELEASE(bbRtvSrgb_); SAFE_RELEASE(hdrMsRtv_); SAFE_RELEASE(hdrMs_);
    SAFE_RELEASE(hdrSrv_); SAFE_RELEASE(hdr_); SAFE_RELEASE(dsv_); SAFE_RELEASE(depth_);
}

void Renderer::Resize(int w, int h) {
    if (w <= 0 || h <= 0 || (w == w_ && h == h_)) return;
    w_ = w; h_ = h;
    ctx_->OMSetRenderTargets(0, nullptr, nullptr);
    ReleaseTargets();
    sc_->ResizeBuffers(0, w, h, DXGI_FORMAT_UNKNOWN, tearing_ ? DXGI_SWAP_CHAIN_FLAG_ALLOW_TEARING : 0);
    CreateTargets();
}

void Renderer::Shutdown() {
    for (auto& m : meshes_) { SAFE_RELEASE(m.vb); SAFE_RELEASE(m.ib); }
    meshes_.clear();
    ReleaseTargets();
    SAFE_RELEASE(vsLit_); SAFE_RELEASE(psLit_); SAFE_RELEASE(layout_); SAFE_RELEASE(vsFull_); SAFE_RELEASE(psSky_); SAFE_RELEASE(psTone_);
    SAFE_RELEASE(cbFrame_); SAFE_RELEASE(cbView_); SAFE_RELEASE(cbObj_);
    SAFE_RELEASE(rs_); SAFE_RELEASE(dsLess_); SAFE_RELEASE(dsOff_); SAFE_RELEASE(samp_); SAFE_RELEASE(blendOff_);
    SAFE_RELEASE(sc_); SAFE_RELEASE(ctx_); SAFE_RELEASE(dev_);
}

int Renderer::CreateMesh(const MeshCPU& m) {
    GMesh g;
    if (m.v.empty() || m.i.empty()) { meshes_.push_back(g); return (int)meshes_.size() - 1; }
    D3D11_BUFFER_DESC bd{}; bd.Usage = D3D11_USAGE_IMMUTABLE;
    bd.ByteWidth = (UINT)(m.v.size() * sizeof(Vertex)); bd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
    D3D11_SUBRESOURCE_DATA sd{m.v.data()};
    dev_->CreateBuffer(&bd, &sd, &g.vb);
    bd.ByteWidth = (UINT)(m.i.size() * 4); bd.BindFlags = D3D11_BIND_INDEX_BUFFER; sd.pSysMem = m.i.data();
    dev_->CreateBuffer(&bd, &sd, &g.ib);
    g.count = (uint32_t)m.i.size();
    meshes_.push_back(g);
    return (int)meshes_.size() - 1;
}

void Renderer::Begin(const FrameParams& fp) { fp_ = fp; items_.clear(); }

void Renderer::Draw(int mesh, const M4& world, const Material& mat, bool cabin) {
    if (mesh < 0 || mesh >= (int)meshes_.size() || !meshes_[mesh].vb) return;
    items_.push_back({mesh, world, mat, cabin});
}

template <class T> static void Upload(ID3D11DeviceContext* c, ID3D11Buffer* b, const T& d) {
    D3D11_MAPPED_SUBRESOURCE ms; if (SUCCEEDED(c->Map(b, 0, D3D11_MAP_WRITE_DISCARD, 0, &ms))) { memcpy(ms.pData, &d, sizeof(T)); c->Unmap(b, 0); }
}

void Renderer::End() {
    // frame constants: sun + sky colours from sun elevation
    V3 sd = Norm(fp_.sunDir);
    double el = std::max(0.0, sd.y);
    CbFrame f{};
    f.sunDir = {(float)sd.x, (float)sd.y, (float)sd.z, 0};
    float warm = (float)Clamp(1.0 - el * 1.6, 0.0, 1.0);
    f.sunColor = {(float)(3.4 * (1.0)), (float)(3.4 * (0.93 - 0.25 * warm)), (float)(3.4 * (0.85 - 0.45 * warm)), 0};
    f.skyZenith = {0.16f, 0.32f, 0.70f, 0};
    f.skyHorizon = {0.62f + 0.2f * warm, 0.72f + 0.05f * warm, 0.86f - 0.2f * warm, 0};
    f.ground = {0.20f, 0.22f, 0.16f, 0};
    f.misc = {0.00035f, 0.0f, (float)fp_.exposure, (float)fp_.time};
    Upload(ctx_, cbFrame_, f);

    float clear[4] = {0, 0, 0, 0};
    ctx_->ClearRenderTargetView(hdrMsRtv_, clear);
    ctx_->ClearDepthStencilView(dsv_, D3D11_CLEAR_DEPTH, 0.0f, 0); // reversed Z: far = 0
    ctx_->OMSetRenderTargets(1, &hdrMsRtv_, dsv_);
    ctx_->RSSetState(rs_);
    float bf[4] = {0, 0, 0, 0};
    ctx_->OMSetBlendState(blendOff_, bf, 0xffffffff);
    ID3D11Buffer* cbs[3] = {cbFrame_, cbView_, cbObj_};
    ctx_->VSSetConstantBuffers(0, 3, cbs); ctx_->PSSetConstantBuffers(0, 3, cbs);

    for (const View& v : fp_.views) {
        ctx_->RSSetViewports(1, &v.vp);
        CbView cv; cv.viewProj = v.viewProj; cv.invViewProj = Inverse(v.viewProj);
        cv.eye = {(float)v.eye.x, (float)v.eye.y, (float)v.eye.z, 0};
        Upload(ctx_, cbView_, cv);
        // sky
        ctx_->OMSetDepthStencilState(dsOff_, 0);
        ctx_->IASetInputLayout(nullptr);
        ctx_->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
        ctx_->VSSetShader(vsFull_, nullptr, 0); ctx_->PSSetShader(psSky_, nullptr, 0);
        ctx_->Draw(3, 0);
        // geometry
        ctx_->OMSetDepthStencilState(dsLess_, 0);
        ctx_->IASetInputLayout(layout_);
        ctx_->VSSetShader(vsLit_, nullptr, 0); ctx_->PSSetShader(psLit_, nullptr, 0);
        for (const Item& it : items_) {
            const GMesh& g = meshes_[it.mesh];
            CbObj o; o.world = it.world;
            o.color = {it.mat.r, it.mat.g, it.mat.b, it.mat.a};
            o.params = {it.mat.rough, it.mat.metal, it.mat.emissive, (float)it.mat.id};
            o.params2 = {it.cabin && fp_.cabinShade ? 1.f : 0.f, 0, 0, 0};
            Upload(ctx_, cbObj_, o);
            UINT stride = sizeof(Vertex), off = 0;
            ctx_->IASetVertexBuffers(0, 1, &g.vb, &stride, &off);
            ctx_->IASetIndexBuffer(g.ib, DXGI_FORMAT_R32_UINT, 0);
            ctx_->DrawIndexed(g.count, 0, 0);
        }
    }
    // resolve + tonemap
    if (msaa_ > 1) ctx_->ResolveSubresource(hdr_, 0, hdrMs_, 0, DXGI_FORMAT_R11G11B10_FLOAT);
    ctx_->OMSetRenderTargets(1, &bbRtvSrgb_, nullptr);
    D3D11_VIEWPORT full{0, 0, (float)w_, (float)h_, 0, 1};
    ctx_->RSSetViewports(1, &full);
    ctx_->OMSetDepthStencilState(dsOff_, 0);
    ctx_->IASetInputLayout(nullptr);
    ctx_->VSSetShader(vsFull_, nullptr, 0); ctx_->PSSetShader(psTone_, nullptr, 0);
    ctx_->PSSetShaderResources(0, 1, &hdrSrv_); ctx_->PSSetSamplers(0, 1, &samp_);
    ctx_->Draw(3, 0);
    ID3D11ShaderResourceView* nullSrv = nullptr; ctx_->PSSetShaderResources(0, 1, &nullSrv);
}

void Renderer::BindBackBuffer() {
    ctx_->OMSetRenderTargets(1, &bbRtv_, nullptr);
    D3D11_VIEWPORT full{0, 0, (float)w_, (float)h_, 0, 1};
    ctx_->RSSetViewports(1, &full);
}

bool Renderer::SaveScreenshot(const std::wstring& path) {
    ID3D11Texture2D* bb = nullptr;
    if (FAILED(sc_->GetBuffer(0, __uuidof(ID3D11Texture2D), (void**)&bb))) return false;
    D3D11_TEXTURE2D_DESC td; bb->GetDesc(&td);
    td.Usage = D3D11_USAGE_STAGING; td.BindFlags = 0; td.CPUAccessFlags = D3D11_CPU_ACCESS_READ; td.MiscFlags = 0;
    ID3D11Texture2D* st = nullptr;
    dev_->CreateTexture2D(&td, nullptr, &st);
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
            // RGBA -> BGRA, opaque alpha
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

void Renderer::Present(bool vsync) {
    sc_->Present(vsync ? 1 : 0, (!vsync && tearing_) ? DXGI_PRESENT_ALLOW_TEARING : 0);
}
