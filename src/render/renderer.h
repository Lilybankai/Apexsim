#pragma once
#include <d3d11.h>
#include <dxgi1_5.h>
#include <vector>
#include <string>
#include "mesh.h"

enum MatId { MAT_PLAIN = 0, MAT_ASPHALT = 1, MAT_KERB = 2, MAT_GRASS = 3, MAT_EMISSIVE = 4, MAT_PAINT = 5, MAT_GLASS = 6 };

struct Material {
    float r = 1, g = 1, b = 1, a = 1;
    float rough = 0.6f, metal = 0, emissive = 0;
    int id = MAT_PLAIN;
};

struct View {
    D3D11_VIEWPORT vp{};
    M4 view, proj, viewProj;
    V3 eye;
};

struct FrameParams {
    std::vector<View> views;
    V3 sunDir{0.35, 0.75, 0.45};   // toward the sun
    double exposure = 1.0;
    double time = 0;
    bool cabinShade = true;
};

class Renderer {
public:
    bool Init(HWND hwnd, int msaa);
    void Shutdown();
    void Resize(int w, int h);
    int Width() const { return w_; }
    int Height() const { return h_; }
    ID3D11Device* Device() { return dev_; }
    ID3D11DeviceContext* Ctx() { return ctx_; }

    int CreateMesh(const MeshCPU& m);
    void Begin(const FrameParams& fp);
    void Draw(int mesh, const M4& world, const Material& mat, bool cabin = false);
    void End();                           // renders all views, resolves, tonemaps to the back buffer
    void BindBackBuffer();                // for ImGui
    void Present(bool vsync);
    bool SaveScreenshot(const std::wstring& pngPath); // back buffer -> PNG (call before Present)
    bool ReloadShaders();
    std::string LastError() const { return err_; }
    double GpuMs() const { return gpuMs_; }

private:
    bool CreateTargets();
    void ReleaseTargets();
    bool Compile(const std::string& file, const char* entry, const char* target, ID3DBlob** out);

    HWND hwnd_ = nullptr;
    ID3D11Device* dev_ = nullptr; ID3D11DeviceContext* ctx_ = nullptr; IDXGISwapChain1* sc_ = nullptr;
    bool tearing_ = false;
    int w_ = 0, h_ = 0, msaa_ = 4;
    ID3D11RenderTargetView* bbRtv_ = nullptr; ID3D11RenderTargetView* bbRtvSrgb_ = nullptr;
    ID3D11Texture2D* hdrMs_ = nullptr; ID3D11RenderTargetView* hdrMsRtv_ = nullptr;
    ID3D11Texture2D* hdr_ = nullptr; ID3D11ShaderResourceView* hdrSrv_ = nullptr;
    ID3D11Texture2D* depth_ = nullptr; ID3D11DepthStencilView* dsv_ = nullptr;
    ID3D11VertexShader* vsLit_ = nullptr; ID3D11PixelShader* psLit_ = nullptr; ID3D11InputLayout* layout_ = nullptr;
    ID3D11VertexShader* vsFull_ = nullptr; ID3D11PixelShader* psSky_ = nullptr; ID3D11PixelShader* psTone_ = nullptr;
    ID3D11Buffer* cbFrame_ = nullptr; ID3D11Buffer* cbView_ = nullptr; ID3D11Buffer* cbObj_ = nullptr;
    ID3D11RasterizerState* rs_ = nullptr; ID3D11DepthStencilState* dsLess_ = nullptr; ID3D11DepthStencilState* dsOff_ = nullptr;
    ID3D11SamplerState* samp_ = nullptr; ID3D11BlendState* blendOff_ = nullptr;
    ID3D11Query* tq_[3][3] = {}; int tqFrame_ = 0; double gpuMs_ = 0;
    struct GMesh { ID3D11Buffer* vb = nullptr; ID3D11Buffer* ib = nullptr; uint32_t count = 0; };
    std::vector<GMesh> meshes_;
    struct Item { int mesh; M4 world; Material mat; bool cabin; };
    std::vector<Item> items_;
    FrameParams fp_;
    std::string err_;
};
