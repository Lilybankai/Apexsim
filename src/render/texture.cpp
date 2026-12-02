#include "texture.h"
#include <cstdio>
#include <cstdint>
#include <cmath>
#include <vector>
#include <cstring>
#include <algorithm>

static uint32_t FourCC(const char* s) { return (uint32_t)s[0] | ((uint32_t)s[1] << 8) | ((uint32_t)s[2] << 16) | ((uint32_t)s[3] << 24); }

static int BlockBytes(DXGI_FORMAT f) {
    switch (f) {
        case DXGI_FORMAT_BC1_UNORM: case DXGI_FORMAT_BC1_UNORM_SRGB: case DXGI_FORMAT_BC4_UNORM: case DXGI_FORMAT_BC4_SNORM: return 8;
        case DXGI_FORMAT_BC2_UNORM: case DXGI_FORMAT_BC2_UNORM_SRGB: case DXGI_FORMAT_BC3_UNORM: case DXGI_FORMAT_BC3_UNORM_SRGB:
        case DXGI_FORMAT_BC5_UNORM: case DXGI_FORMAT_BC5_SNORM: case DXGI_FORMAT_BC6H_UF16: case DXGI_FORMAT_BC6H_SF16:
        case DXGI_FORMAT_BC7_UNORM: case DXGI_FORMAT_BC7_UNORM_SRGB: return 16;
        default: return 0;
    }
}
static int PixelBytes(DXGI_FORMAT f) {
    switch (f) {
        case DXGI_FORMAT_R8G8B8A8_UNORM: case DXGI_FORMAT_R8G8B8A8_UNORM_SRGB: case DXGI_FORMAT_B8G8R8A8_UNORM: case DXGI_FORMAT_B8G8R8A8_UNORM_SRGB: return 4;
        case DXGI_FORMAT_R8G8_UNORM: return 2;
        case DXGI_FORMAT_R8_UNORM: return 1;
        case DXGI_FORMAT_R16G16B16A16_FLOAT: return 8;
        default: return 0;
    }
}

ID3D11ShaderResourceView* LoadDDS(ID3D11Device* dev, const std::string& path, int* ow, int* oh, std::string* err) {
    FILE* f = fopen(path.c_str(), "rb");
    if (!f) { if (err) *err = "missing " + path; return nullptr; }
    fseek(f, 0, SEEK_END); long n = ftell(f); fseek(f, 0, SEEK_SET);
    std::vector<uint8_t> d((size_t)std::max(0L, n));
    size_t got = fread(d.data(), 1, d.size(), f); fclose(f);
    if (got < 128 || memcmp(d.data(), "DDS ", 4) != 0) { if (err) *err = "not a DDS: " + path; return nullptr; }
    auto U32 = [&](size_t o) { uint32_t v; memcpy(&v, &d[o], 4); return v; };
    uint32_t h = U32(4 + 8), w = U32(4 + 12), mips = std::max(1u, U32(4 + 24));
    uint32_t pfFlags = U32(4 + 76), four = U32(4 + 80), rgbBits = U32(4 + 84);
    size_t off = 128;
    uint32_t arraySize = 1;
    DXGI_FORMAT fmt = DXGI_FORMAT_UNKNOWN;
    if ((pfFlags & 4) && four == FourCC("DX10")) {
        if (d.size() < 148) return nullptr;
        fmt = (DXGI_FORMAT)U32(128); arraySize = std::max(1u, U32(128 + 12)); off = 148;
    } else if (pfFlags & 4) {
        if (four == FourCC("DXT1")) fmt = DXGI_FORMAT_BC1_UNORM;
        else if (four == FourCC("DXT3")) fmt = DXGI_FORMAT_BC2_UNORM;
        else if (four == FourCC("DXT5")) fmt = DXGI_FORMAT_BC3_UNORM;
        else if (four == FourCC("ATI1") || four == FourCC("BC4U")) fmt = DXGI_FORMAT_BC4_UNORM;
        else if (four == FourCC("ATI2") || four == FourCC("BC5U")) fmt = DXGI_FORMAT_BC5_UNORM;
    } else if ((pfFlags & 0x40) && rgbBits == 32) {
        fmt = U32(4 + 88) == 0x000000ff ? DXGI_FORMAT_R8G8B8A8_UNORM : DXGI_FORMAT_B8G8R8A8_UNORM;
    }
    int bb = BlockBytes(fmt), pb = PixelBytes(fmt);
    if (!bb && !pb) { if (err) *err = "unsupported DDS format in " + path; return nullptr; }
    std::vector<D3D11_SUBRESOURCE_DATA> sub;
    size_t p = off;
    for (uint32_t a = 0; a < arraySize; a++) {
        uint32_t mw = w, mh = h;
        for (uint32_t m = 0; m < mips; m++) {
            size_t pitch, size;
            if (bb) { pitch = (size_t)std::max(1u, (mw + 3) / 4) * bb; size = pitch * std::max(1u, (mh + 3) / 4); }
            else { pitch = (size_t)mw * pb; size = pitch * mh; }
            if (p + size > d.size()) { if (err) *err = "truncated DDS " + path; return nullptr; }
            D3D11_SUBRESOURCE_DATA s{&d[p], (UINT)pitch, (UINT)size};
            sub.push_back(s);
            p += size; mw = std::max(1u, mw / 2); mh = std::max(1u, mh / 2);
        }
    }
    D3D11_TEXTURE2D_DESC td{}; td.Width = w; td.Height = h; td.MipLevels = mips; td.ArraySize = arraySize; td.Format = fmt;
    td.SampleDesc.Count = 1; td.Usage = D3D11_USAGE_IMMUTABLE; td.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    ID3D11Texture2D* tex = nullptr;
    if (FAILED(dev->CreateTexture2D(&td, sub.data(), &tex))) { if (err) *err = "CreateTexture2D failed for " + path; return nullptr; }
    ID3D11ShaderResourceView* srv = nullptr;
    D3D11_SHADER_RESOURCE_VIEW_DESC sd{}; sd.Format = fmt;
    if (arraySize > 1) { sd.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2DARRAY; sd.Texture2DArray.MipLevels = mips; sd.Texture2DArray.ArraySize = arraySize; }
    else { sd.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D; sd.Texture2D.MipLevels = mips; }
    dev->CreateShaderResourceView(tex, &sd, &srv);
    tex->Release();
    if (ow) *ow = (int)w;
    if (oh) *oh = (int)h;
    return srv;
}

ID3D11ShaderResourceView* MakeSolidTexture(ID3D11Device* dev, uint32_t rgba) {
    D3D11_TEXTURE2D_DESC td{}; td.Width = td.Height = 1; td.MipLevels = 1; td.ArraySize = 1; td.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    td.SampleDesc.Count = 1; td.Usage = D3D11_USAGE_IMMUTABLE; td.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    D3D11_SUBRESOURCE_DATA s{&rgba, 4, 4};
    ID3D11Texture2D* t = nullptr; ID3D11ShaderResourceView* srv = nullptr;
    if (SUCCEEDED(dev->CreateTexture2D(&td, &s, &t))) { dev->CreateShaderResourceView(t, nullptr, &srv); t->Release(); }
    return srv;
}

// periodic value noise on an integer lattice of period P
static float Hash2(int x, int y, int seed) {
    uint32_t h = (uint32_t)x * 374761393u + (uint32_t)y * 668265263u + (uint32_t)seed * 2246822519u;
    h = (h ^ (h >> 13)) * 1274126177u; h ^= h >> 16;
    return (h & 0xffffff) / 16777215.0f;
}
static float PNoise(float x, float y, int P, int seed) {
    int xi = (int)std::floor(x), yi = (int)std::floor(y);
    float fx = x - xi, fy = y - yi;
    fx = fx * fx * (3 - 2 * fx); fy = fy * fy * (3 - 2 * fy);
    auto H = [&](int a, int b) { return Hash2(((a % P) + P) % P, ((b % P) + P) % P, seed); };
    float a = H(xi, yi), b = H(xi + 1, yi), c = H(xi, yi + 1), dd = H(xi + 1, yi + 1);
    return (a + (b - a) * fx) + ((c + (dd - c) * fx) - (a + (b - a) * fx)) * fy;
}
static float PFbm(float u, float v, int baseP, int oct, int seed, bool ridged = false) {
    float s = 0, a = 0.5f, norm = 0; int P = baseP;
    for (int o = 0; o < oct; o++) {
        float n = PNoise(u * P, v * P, P, seed + o * 17);
        if (ridged) n = 1 - std::fabs(n * 2 - 1);
        s += a * n; norm += a; a *= 0.5f; P *= 2;
    }
    return s / norm;
}

ID3D11ShaderResourceView* MakeNoiseTexture(ID3D11Device* dev, ID3D11DeviceContext* ctx, int N) {
    std::vector<uint32_t> px((size_t)N * N);
    for (int y = 0; y < N; y++) for (int x = 0; x < N; x++) {
        float u = (x + 0.5f) / N, v = (y + 0.5f) / N;
        auto c = [](float f) { return (uint32_t)std::lround(std::min(1.f, std::max(0.f, f)) * 255); };
        // stretch contrast: fbm clusters around 0.5
        auto st = [](float f) { return 0.5f + (f - 0.5f) * 1.9f; };
        float r = st(PFbm(u, v, 4, 6, 1)), g = st(PFbm(u, v, 16, 5, 7)), b = st(PFbm(u, v, 64, 3, 13));
        float a = PFbm(u, v, 8, 5, 29, true);
        px[(size_t)y * N + x] = c(r) | (c(g) << 8) | (c(b) << 16) | (c(a * a) << 24);
    }
    D3D11_TEXTURE2D_DESC td{}; td.Width = td.Height = N; td.MipLevels = 0; td.ArraySize = 1; td.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    td.SampleDesc.Count = 1; td.Usage = D3D11_USAGE_DEFAULT; td.BindFlags = D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_RENDER_TARGET;
    td.MiscFlags = D3D11_RESOURCE_MISC_GENERATE_MIPS;
    ID3D11Texture2D* t = nullptr; ID3D11ShaderResourceView* srv = nullptr;
    if (FAILED(dev->CreateTexture2D(&td, nullptr, &t))) return nullptr;
    ctx->UpdateSubresource(t, 0, nullptr, px.data(), N * 4, 0);
    dev->CreateShaderResourceView(t, nullptr, &srv);
    ctx->GenerateMips(srv);
    t->Release();
    return srv;
}

// Road aggregate (procedural, tileable): stones of a dense-graded race asphalt (3-8 mm chips, a few light quartz
// ones) packed in dark binder, with small voids and fine grit. One tile covers kAggTileM metres (the shader's scale).
// R = albedo factor / 2 (mean exactly 1 after normalisation, so the far mips change nothing), G = height,
// B/A = tangent-space normal x/y (0.5 = flat, +x along u, +y along v). Mips: box-filtered (GenerateMips), so the
// grain fades to its mean with distance instead of shimmering.
ID3D11ShaderResourceView* MakeAggregateTexture(ID3D11Device* dev, ID3D11DeviceContext* ctx, int N) {
    const int G = 96;                       // stone cells per side (cell = N / G texels, ~8 mm at 0.8 m per tile)
    const float cell = (float)N / G, mmPerTx = 800.0f / N;
    struct Stone { float x, y, r, ax, ay, tone, h, h2, h3, ph; };
    std::vector<Stone> st; st.reserve((size_t)G * G * 2);
    std::vector<int> first((size_t)G * G + 1);
    for (int cy = 0; cy < G; cy++) for (int cx = 0; cx < G; cx++) {
        first[(size_t)cy * G + cx] = (int)st.size();
        int seed = cy * G + cx;
        int n = Hash2(cx, cy, 101) < 0.55f ? 1 : 2;
        for (int k = 0; k < n; k++) {
            Stone s;
            s.x = (cx + 0.15f + 0.7f * Hash2(cx, cy, 200 + k)) * cell;
            s.y = (cy + 0.15f + 0.7f * Hash2(cx, cy, 300 + k)) * cell;
            float rr = Hash2(cx, cy, 400 + k);
            s.r = (2.2f + 4.0f * rr * rr) / mmPerTx * (k ? 0.7f : 1.0f);   // radius 2.2-6.2 mm
            float a = 6.2831853f * Hash2(cx, cy, 500 + k), asp = 0.55f + 0.45f * Hash2(cx, cy, 600 + k);
            s.ax = std::cos(a); s.ay = std::sin(a); s.h = asp;
            float t = Hash2(cx, cy, 700 + k);
            s.tone = t < 0.12f ? 1.9f + 0.5f * Hash2(cx, cy, 800 + k)     // light quartz / limestone chips
                   : t < 0.3f ? 0.55f + 0.2f * Hash2(cx, cy, 800 + k)     // dark basalt
                   : 1.05f + 0.45f * Hash2(cx, cy, 800 + k);              // grey aggregate
            s.h2 = 0.12f * Hash2(cx, cy, 900 + k); s.h3 = 0.10f * Hash2(cx, cy, 1000 + k); s.ph = 6.28f * Hash2(cx, cy, 1100 + k);
            st.push_back(s);
        }
        (void)seed;
    }
    first[(size_t)G * G] = (int)st.size();
    std::vector<float> alb((size_t)N * N), hgt((size_t)N * N);
    double sum = 0;
    for (int y = 0; y < N; y++) for (int x = 0; x < N; x++) {
        float px = x + 0.5f, py = y + 0.5f;
        int cx = (int)(px / cell), cy = (int)(py / cell);
        float bestH = 0, tone = 0;
        for (int dy = -1; dy <= 1; dy++) for (int dx = -1; dx <= 1; dx++) {
            int qx = cx + dx, qy = cy + dy;
            float ox = 0, oy = 0;
            if (qx < 0) { qx += G; ox = -(float)N; } else if (qx >= G) { qx -= G; ox = (float)N; }
            if (qy < 0) { qy += G; oy = -(float)N; } else if (qy >= G) { qy -= G; oy = (float)N; }
            size_t c = (size_t)qy * G + qx;
            for (int i = first[c]; i < first[c + 1]; i++) {
                const Stone& s = st[i];
                float rx = px - (s.x + ox), ry = py - (s.y + oy);
                float u = (rx * s.ax + ry * s.ay), v = (-rx * s.ay + ry * s.ax) / s.h;
                const float d0 = (u * u + v * v) / (s.r * s.r);
                if (d0 > 1.6f) continue;
                float ang = std::atan2(v, u);
                float rad = s.r * (1 + s.h2 * std::cos(3 * ang + s.ph) + s.h3 * std::cos(5 * ang - s.ph));   // angular, crushed chips
                float d2 = (u * u + v * v) / (rad * rad);
                if (d2 < 1) {
                    float h = std::sqrt(1 - d2) * (0.6f + 0.4f * s.r * mmPerTx / 6.2f);
                    if (h > bestH) { bestH = h; tone = s.tone * (0.85f + 0.15f * std::sqrt(1 - d2)); }
                }
            }
        }
        float grit = Hash2(x, y, 7) - 0.5f;
        float a;
        if (bestH > 0) a = tone * (1 + 0.12f * grit);
        else {
            // binder + fine sand; occasional voids (open texture) as dark pits
            float pv = PNoise(px / 8.0f, py / 8.0f, N / 8, 31);
            a = 0.42f + 0.18f * PNoise(px / 2.0f, py / 2.0f, N / 2, 37) + 0.2f * grit;
            if (pv < 0.22f) { a *= 0.45f; bestH = -0.25f * (0.22f - pv) / 0.22f; }
        }
        alb[(size_t)y * N + x] = a; hgt[(size_t)y * N + x] = bestH; sum += a;
    }
    const float norm = (float)(sum / ((double)N * N));
    std::vector<uint32_t> px((size_t)N * N);
    auto c8 = [](float f) { return (uint32_t)std::lround(std::min(1.f, std::max(0.f, f)) * 255); };
    for (int y = 0; y < N; y++) for (int x = 0; x < N; x++) {
        auto H = [&](int xx, int yy) { return hgt[(size_t)((yy + N) % N) * N + (xx + N) % N]; };
        float gx = (H(x + 1, y) - H(x - 1, y)) * 0.5f, gy = (H(x, y + 1) - H(x, y - 1)) * 0.5f;
        // slope per texel -> normal; the stones' height scale is ~1.5 mm, i.e. ~2 texels
        // OpenGL convention like the scanned sets (y = up in the image, i.e. toward -v): ny = +dh/dv
        float nx = -gx * 1.6f, ny = gy * 1.6f, l = std::sqrt(nx * nx + ny * ny + 1);
        nx /= l; ny /= l;
        float a = alb[(size_t)y * N + x] / norm;
        px[(size_t)y * N + x] = c8(a * 0.5f) | (c8(0.5f + 0.5f * hgt[(size_t)y * N + x]) << 8) | (c8(0.5f + 0.5f * nx) << 16) | (c8(0.5f + 0.5f * ny) << 24);
    }
    D3D11_TEXTURE2D_DESC td{}; td.Width = td.Height = N; td.MipLevels = 0; td.ArraySize = 1; td.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    td.SampleDesc.Count = 1; td.Usage = D3D11_USAGE_DEFAULT; td.BindFlags = D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_RENDER_TARGET;
    td.MiscFlags = D3D11_RESOURCE_MISC_GENERATE_MIPS;
    ID3D11Texture2D* t = nullptr; ID3D11ShaderResourceView* srv = nullptr;
    if (FAILED(dev->CreateTexture2D(&td, nullptr, &t))) return nullptr;
    ctx->UpdateSubresource(t, 0, nullptr, px.data(), N * 4, 0);
    dev->CreateShaderResourceView(t, nullptr, &srv);
    ctx->GenerateMips(srv);
    t->Release();
    return srv;
}
