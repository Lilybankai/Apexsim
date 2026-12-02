// The real car model (M6, private tech demo): glTF load + one-time bake into a binary cache, alignment to the
// physics, livery / logo removal and the live parts. See car_model.h.
#define CGLTF_IMPLEMENTATION
#include "../../third_party/cgltf/cgltf.h"
#include "car_model.h"
#include "texture.h"
#include "ao_bake.h"
#include "../core/ini.h"
#include "../core/log.h"
#include <windows.h>
#include <wincodec.h>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <cmath>
#include <map>
#include <set>
#include <algorithm>
#include <chrono>
#include <functional>

namespace {

constexpr uint32_t kBakeVersion = 16;   // bump when the bake output changes (forces a rebuild of every cache)
constexpr char kMagic[8] = {'A', 'P', 'X', 'C', 'A', 'R', '0', '1'};

// default seat offset (settings.h: the user's chosen seat on the procedural cockpit, m)
const V3 kDefaultSeat{0.0, -0.136, -0.010};

double Now() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

bool FileExists(const std::string& p) { DWORD a = GetFileAttributesA(p.c_str()); return a != INVALID_FILE_ATTRIBUTES && !(a & FILE_ATTRIBUTE_DIRECTORY); }
bool FileStamp(const std::string& p, uint64_t& size, uint64_t& mtime) {
    WIN32_FILE_ATTRIBUTE_DATA d;
    if (!GetFileAttributesExA(p.c_str(), GetFileExInfoStandard, &d)) return false;
    size = ((uint64_t)d.nFileSizeHigh << 32) | d.nFileSizeLow;
    mtime = ((uint64_t)d.ftLastWriteTime.dwHighDateTime << 32) | d.ftLastWriteTime.dwLowDateTime;
    return true;
}
uint64_t Fnv(const void* p, size_t n, uint64_t h = 1469598103934665603ull) {
    const uint8_t* b = (const uint8_t*)p; for (size_t i = 0; i < n; i++) { h ^= b[i]; h *= 1099511628211ull; } return h;
}
std::string Lower(std::string s) { for (auto& c : s) c = (char)tolower((unsigned char)c); return s; }
bool Starts(const std::string& s, const char* p) { return s.rfind(p, 0) == 0; }

// ---------------------------------------------------------------------------------------------
// small linear algebra: symmetric 3x3 eigen decomposition (Jacobi)
void Eigen3(double a[3][3], double val[3], V3 vec[3]) {
    double v[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for (int it = 0; it < 50; it++) {
        int p = 0, q = 1; double mx = std::fabs(a[0][1]);
        if (std::fabs(a[0][2]) > mx) { mx = std::fabs(a[0][2]); p = 0; q = 2; }
        if (std::fabs(a[1][2]) > mx) { mx = std::fabs(a[1][2]); p = 1; q = 2; }
        if (mx < 1e-15) break;
        double th = 0.5 * std::atan2(2 * a[p][q], a[q][q] - a[p][p]);
        double c = std::cos(th), s = std::sin(th);
        for (int k = 0; k < 3; k++) { double akp = a[k][p], akq = a[k][q]; a[k][p] = c * akp - s * akq; a[k][q] = s * akp + c * akq; }
        for (int k = 0; k < 3; k++) { double apk = a[p][k], aqk = a[q][k]; a[p][k] = c * apk - s * aqk; a[q][k] = s * apk + c * aqk; }
        for (int k = 0; k < 3; k++) { double vkp = v[k][p], vkq = v[k][q]; v[k][p] = c * vkp - s * vkq; v[k][q] = s * vkp + c * vkq; }
    }
    for (int i = 0; i < 3; i++) { val[i] = a[i][i]; vec[i] = Norm(V3{v[0][i], v[1][i], v[2][i]}); }
}
// plane fit (area weighted over triangles): centroid + normal (smallest variance axis)
bool FitPlane(const std::vector<const MeshCPU*>& ms, V3& c, V3& n) {
    double A = 0; V3 s{};
    for (auto* m : ms) for (size_t t = 0; t + 2 < m->i.size(); t += 3) {
        V3 a = V3{m->v[m->i[t]].p.x, m->v[m->i[t]].p.y, m->v[m->i[t]].p.z}, b{m->v[m->i[t + 1]].p.x, m->v[m->i[t + 1]].p.y, m->v[m->i[t + 1]].p.z}, cc{m->v[m->i[t + 2]].p.x, m->v[m->i[t + 2]].p.y, m->v[m->i[t + 2]].p.z};
        double ar = Len(Cross(b - a, cc - a)) * 0.5 + 1e-12;
        s += (a + b + cc) * (ar / 3); A += ar;
    }
    if (A <= 0) return false;
    c = s / A;
    double C[3][3] = {};
    for (auto* m : ms) for (auto& v : m->v) {
        double d[3] = {v.p.x - c.x, v.p.y - c.y, v.p.z - c.z};
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) C[i][j] += d[i] * d[j];
    }
    double val[3]; V3 vec[3]; Eigen3(C, val, vec);
    int k = 0; for (int i = 1; i < 3; i++) if (val[i] < val[k]) k = i;
    n = vec[k];
    return true;
}
// in-plane frame: right = car +x projected, up = completes (toward +y)
void PlaneFrame(const V3& n, V3& R, V3& U) {
    R = Norm(V3{1, 0, 0} - n * n.x);
    U = Norm(Cross(n, R));
    if (U.y < 0) U = -U;
}

// ---------------------------------------------------------------------------------------------
// images: WIC decode, brand-mark masks, mips, DDS out, texconv
bool DecodeImage(const uint8_t* data, size_t n, int& w, int& h, std::vector<uint8_t>& rgba) {
    CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    IWICImagingFactory* f = nullptr; IWICStream* s = nullptr; IWICBitmapDecoder* d = nullptr; IWICBitmapFrameDecode* fr = nullptr; IWICFormatConverter* c = nullptr;
    bool ok = false;
    if (SUCCEEDED(CoCreateInstance(CLSID_WICImagingFactory, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&f))) &&
        SUCCEEDED(f->CreateStream(&s)) && SUCCEEDED(s->InitializeFromMemory((BYTE*)data, (DWORD)n)) &&
        SUCCEEDED(f->CreateDecoderFromStream(s, nullptr, WICDecodeMetadataCacheOnDemand, &d)) && SUCCEEDED(d->GetFrame(0, &fr)) &&
        SUCCEEDED(f->CreateFormatConverter(&c)) &&
        SUCCEEDED(c->Initialize(fr, GUID_WICPixelFormat32bppRGBA, WICBitmapDitherTypeNone, nullptr, 0, WICBitmapPaletteTypeCustom))) {
        UINT W = 0, H = 0; c->GetSize(&W, &H); w = (int)W; h = (int)H;
        rgba.resize((size_t)W * H * 4);
        ok = SUCCEEDED(c->CopyPixels(nullptr, W * 4, (UINT)rgba.size(), rgba.data()));
    }
    if (c) c->Release(); if (fr) fr->Release(); if (d) d->Release(); if (s) s->Release(); if (f) f->Release();
    return ok;
}

// Brand marks in the atlases that kept parts sample (pixel rects in the original image; image index + size
// identify this model's atlases). keep = true: everything OUTSIDE the listed rects is painted out.
struct Rect { int x0, y0, x1, y1; };
struct ImgMask { int image, w, h; bool keep; uint8_t r, g, b; std::vector<Rect> rects; std::vector<Rect> also; };
const std::vector<ImgMask>& Masks() {
    static const std::vector<ImgMask> m = {
        // decal / button atlas (steering wheel buttons, dash switch caps, wheel LEDs): keep the generic button
        // legends, the coloured mini-buttons and the LED colour bars; brand lettering, roundels and sponsor
        // labels are painted out (also the small "technology" logo inside the button area)
        {1, 2048, 1024, true, 40, 41, 43, {{0, 500, 662, 1024}, {546, 192, 662, 500}, {0, 386, 48, 500}}, {{396, 498, 530, 632}}},
        // seat belt strap: harness maker lettering
        {17, 512, 512, false, 0, 0, 0, {{90, 12, 198, 506}}, {}},
        // position light box: maker sticker + label
        {28, 1024, 1024, false, 38, 38, 38, {{78, 206, 268, 388}, {792, 0, 1024, 198}}, {}},
        // interior electronics atlas: small printed maker mark
        {36, 2048, 2048, false, 8, 8, 8, {{190, 736, 290, 800}}, {}},
        // exterior mechanics atlas: embedded copy of the decal atlas + sponsor stickers
        {6, 2048, 2048, false, 34, 34, 34, {{1022, 1535, 1284, 1806}}, {}},
    };
    return m;
}
void ApplyMask(int image, int w, int h, std::vector<uint8_t>& px) {
    for (const ImgMask& m : Masks()) {
        if (m.image != image || m.w != w || m.h != h) continue;
        uint8_t fill[3] = {m.r, m.g, m.b};
        if (!m.keep && m.r == 0 && m.g == 0 && m.b == 0 && !m.rects.empty()) {   // sample the fill colour next to the first rect
            const Rect& r = m.rects[0]; int sx = std::min(w - 1, r.x1 + 40), sy = (r.y0 + r.y1) / 2;
            for (int k = 0; k < 3; k++) fill[k] = px[((size_t)sy * w + sx) * 4 + k];
        }
        auto inside = [&](const std::vector<Rect>& rs, int x, int y) { for (auto& r : rs) if (x >= r.x0 && x < r.x1 && y >= r.y0 && y < r.y1) return true; return false; };
        for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) {
            bool paint = m.keep ? (!inside(m.rects, x, y) || inside(m.also, x, y)) : inside(m.rects, x, y);
            if (!paint) continue;
            uint8_t* p = &px[((size_t)y * w + x) * 4];
            p[0] = fill[0]; p[1] = fill[1]; p[2] = fill[2];
        }
    }
}

bool WriteDDS(const std::string& path, int w, int h, const std::vector<std::vector<uint8_t>>& mips, DXGI_FORMAT fmt) {
    FILE* f = fopen(path.c_str(), "wb"); if (!f) return false;
    uint32_t hd[32] = {};
    hd[0] = 124; hd[1] = 0x1 | 0x2 | 0x4 | 0x1000 | 0x8 | 0x20000; hd[2] = (uint32_t)h; hd[3] = (uint32_t)w; hd[4] = (uint32_t)w * 4;
    hd[6] = (uint32_t)mips.size();
    hd[18] = 32; hd[19] = 0x4; hd[20] = 0x30315844;   // 'DX10'
    hd[26] = 0x1000 | 0x400000 | 0x8;
    uint32_t dx10[5] = {(uint32_t)fmt, 3, 0, 1, 0};
    fwrite("DDS ", 1, 4, f); fwrite(hd, 4, 31, f); fwrite(dx10, 4, 5, f);
    for (auto& m : mips) fwrite(m.data(), 1, m.size(), f);
    bool ok = ferror(f) == 0; fclose(f);
    return ok;
}
std::vector<std::vector<uint8_t>> MakeMips(int w, int h, const std::vector<uint8_t>& px) {
    std::vector<std::vector<uint8_t>> out{px};
    while (w > 1 || h > 1) {
        int nw = std::max(1, w / 2), nh = std::max(1, h / 2);
        const auto& s = out.back(); std::vector<uint8_t> d((size_t)nw * nh * 4);
        for (int y = 0; y < nh; y++) for (int x = 0; x < nw; x++) for (int k = 0; k < 4; k++) {
            int x0 = std::min(w - 1, x * 2), x1 = std::min(w - 1, x * 2 + 1), y0 = std::min(h - 1, y * 2), y1 = std::min(h - 1, y * 2 + 1);
            int a = s[((size_t)y0 * w + x0) * 4 + k] + s[((size_t)y0 * w + x1) * 4 + k] + s[((size_t)y1 * w + x0) * 4 + k] + s[((size_t)y1 * w + x1) * 4 + k];
            d[((size_t)y * nw + x) * 4 + k] = (uint8_t)((a + 2) / 4);
        }
        out.push_back(std::move(d)); w = nw; h = nh;
    }
    return out;
}
std::string FindTexconv() {
    std::string cands[] = {DataDir() + "..\\tools\\textures\\bin\\texconv.exe", UserDir() + "..\\tools\\textures\\bin\\texconv.exe", UserDir() + "texconv.exe"};
    for (auto& c : cands) if (FileExists(c)) return c;
    return "";
}
bool RunProcess(const std::string& cmd, DWORD timeoutMs) {
    STARTUPINFOA si{}; si.cb = sizeof si; si.dwFlags = STARTF_USESHOWWINDOW; si.wShowWindow = SW_HIDE;
    PROCESS_INFORMATION pi{};
    std::string c = cmd;
    if (!CreateProcessA(nullptr, c.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi)) return false;
    DWORD w = WaitForSingleObject(pi.hProcess, timeoutMs);
    DWORD code = 1; GetExitCodeProcess(pi.hProcess, &code);
    if (w != WAIT_OBJECT_0) TerminateProcess(pi.hProcess, 1);
    CloseHandle(pi.hProcess); CloseHandle(pi.hThread);
    return w == WAIT_OBJECT_0 && code == 0;
}

// ---------------------------------------------------------------------------------------------
// bake
struct TexReq { int image; int kind; };   // kind: 0 sRGB colour, 1 normal map, 2 linear data (metal-roughness)
struct GroupKey { int part, mat; uint32_t flags; bool operator<(const GroupKey& o) const { return std::tie(part, mat, flags) < std::tie(o.part, o.mat, o.flags); } };

std::string BaseName(const cgltf_node* n) {
    // Sketchfab: mesh nodes "Object_N" under a named parent "<name>_<index>"
    const cgltf_node* p = n;
    std::string s = n->name ? n->name : "";
    if ((s.empty() || Starts(s, "Object_")) && n->parent && n->parent->name) { p = n->parent; s = p->name; }
    size_t u = s.find_last_of('_');
    if (u != std::string::npos && u + 1 < s.size() && s.find_first_not_of("0123456789", u + 1) == std::string::npos) s = s.substr(0, u);
    return s;
}

constexpr uint32_t kFlagsInterior = DF_CABIN | DF_INTERIOR | DF_NO_MIRROR;
constexpr uint32_t kFlagsExterior = DF_CABIN;
constexpr uint32_t kFlagsMirrorOnly = DF_CABIN | DF_NO_MAIN | DF_NO_CAST;

uint32_t Srgb8(double r, double g, double b) { return RGBA((float)r, (float)g, (float)b, 1); }
void SrgbToLin(double r, double g, double b, float out[3]) { double c[3] = {r, g, b}; for (int k = 0; k < 3; k++) out[k] = (float)std::pow(c[k], 2.2); }

struct Baker {
    const CarParams& cp;
    cgltf_data* data = nullptr;
    std::vector<CarModel::MatRec> mats;
    std::map<std::string, int> matIdx;
    std::vector<TexReq> texs;
    std::map<std::pair<int, int>, int> texIdx;
    std::map<GroupKey, MeshCPU> groups;
    // model -> car transform
    V3 mOrigin, mX, mY, mZ, cOff; double mScale = 1;
    std::string log;
    int hiddenTris = 0;
    V3 mirGlass[2]; bool haveMir[2] = {};
    bool NearMirror(const V3& c) const {
        for (int k = 0; k < 2; k++) if (haveMir[k]) { V3 d = c - mirGlass[k]; if (std::fabs(d.x) < 0.17 && d.y > -0.17 && d.y < 0.11 && d.z > -0.12 && d.z < 0.24) return true; }
        return false;
    }

    explicit Baker(const CarParams& c) : cp(c) {}

    V3 ToCar(const V3& p) const { V3 d = p - mOrigin; return V3{Dot(d, mX), Dot(d, mY), Dot(d, mZ)} * mScale + cOff; }
    V3 DirToCar(const V3& n) const { return Norm(V3{Dot(n, mX), Dot(n, mY), Dot(n, mZ)}); }

    int Tex(const cgltf_texture_view& tv, int kind) {
        if (!tv.texture || !tv.texture->image) return -1;
        int img = (int)(tv.texture->image - data->images);
        auto k = std::make_pair(img, kind);
        auto it = texIdx.find(k); if (it != texIdx.end()) return it->second;
        texs.push_back({img, kind}); return texIdx[k] = (int)texs.size() - 1;
    }
    int Mat(const std::string& key, const std::function<CarModel::MatRec()>& make) {
        auto it = matIdx.find(key); if (it != matIdx.end()) return it->second;
        CarModel::MatRec r = make();
        snprintf(r.name, sizeof r.name, "%s", key.c_str());
        mats.push_back(r); return matIdx[key] = (int)mats.size() - 1;
    }
    static CarModel::MatRec Proc(int id, double r, double g, double b, float rough, float p0 = 0, float p1 = 0, float metal = 0) {
        // r, g, b = the sRGB tint: written into the vertex colours at bake time (the material colour is reset to
        // white before the cache is written)
        CarModel::MatRec m; m.m.id = id;
        m.m.r = (float)r; m.m.g = (float)g; m.m.b = (float)b; m.m.rough = rough; m.m.metal = metal; m.m.p0 = p0; m.m.p1 = p1;
        return m;
    }
    // material for a glTF material on a given part; boxUV = the material is procedural (UVs = car-space metres)
    int MatFor(const cgltf_material* gm, const std::string& base, int part, bool& boxUV, bool& alphaTest, bool& blend) {
        std::string mn = gm && gm->name ? gm->name : "none";
        boxUV = false; alphaTest = false; blend = false;
        auto proc = [&](const char* key, int id, double r, double g, double b, float rough, float p0 = 0, float p1 = 0, float metal = 0) {
            boxUV = true;
            return Mat(key, [&] { CarModel::MatRec m = Proc(id, r, g, b, rough, p0, p1, metal); return m; });
        };
        if (part == CarModel::P_DISPLAY) return Mat("#display", [] { CarModel::MatRec m; m.m.id = MAT_SCREEN; m.m.rough = 0.1f; m.m.emissive = 1.6f; m.m.p0 = 0; m.m.p1 = 0; m.m.p2 = 0.5f; m.m.p3 = 0.625f; return m; });
        if (part == CarModel::P_CAMSCREEN) return Mat("#camscreen", [] { CarModel::MatRec m; m.m.id = MAT_MIRROR; m.m.p0 = 0; m.m.p1 = 1; m.m.emissive = 1; return m; });
        if (part == CarModel::P_MIRROR_L || part == CarModel::P_MIRROR_R) return Mat(part == CarModel::P_MIRROR_L ? "#mirrorL" : "#mirrorR", [part] { CarModel::MatRec m; m.m.id = MAT_MIRROR; m.m.p0 = part == CarModel::P_MIRROR_L ? 1.f : 2.f; return m; });
        if (part == CarModel::P_MIRROR_C) return proc("#mirrorC", MAT_METAL, 0.62, 0.62, 0.63, 0.04f);
        if (part >= CarModel::P_LED_DASH && part <= CarModel::P_LED_MISC) return Mat("#led", [] { CarModel::MatRec m; m.m.id = MAT_LED; m.m.emissive = 6.0f; return m; });
        if (part == CarModel::P_GLASS) { blend = true; boxUV = true; return Mat("#glass", [] { CarModel::MatRec m; m.m.id = MAT_GLASS; m.m.rough = 0.05f; return m; }); }
        // livery: the generic deep steel-blue paint of the procedural car (M5)
        if (mn == "EXT_Carpaint_Inst") return proc("#paint", MAT_PAINT, 0.15, 0.23, 0.36, 0.32f);
        if (mn == "carbon" || mn == "INT_Carbon" || mn == "INT_Carbon_Kevlar") return proc("#carbon", MAT_CARBON, 0.30, 0.30, 0.32, 0.45f, 0.35f);
        if (mn == "INT_Steer_Carbon_Forged") return proc("#forged", MAT_CARBON, 0.34, 0.34, 0.36, 0.35f, 0.9f, 1.0f);
        if (mn == "INT_Cage") return proc("#cage", MAT_PLASTIC, 0.50, 0.51, 0.53, 0.42f, 0.25f);
        if (mn == "INT_Seat") return proc("#seat", MAT_FABRIC, 0.10, 0.10, 0.105, 0.95f);
        if (mn == "BELT_Schroth") return proc("#belt", MAT_FABRIC, 0.11, 0.11, 0.12, 0.9f);   // plain strap (the texture carries the maker lettering)
        if (mn == "INT_Alcantra" || mn == "plastics") return proc("#flock", MAT_FABRIC, 0.13, 0.13, 0.135, 0.95f);
        if (mn == "INT_Occlusion_Inst") return proc("#tub", MAT_PLASTIC, 0.12, 0.12, 0.125, 0.55f, 0.3f);
        if (mn == "INT_ELECTRONICS_2" || mn == "INT_Eletronics_2" || mn == "INT_Details_2") return proc("#blackplastic", MAT_PLASTIC, 0.07, 0.07, 0.075, 0.5f, 0.3f);
        if (mn == "EXT_RIM") return proc("#rim", MAT_METAL, 0.10, 0.10, 0.11, 0.35f);
        if (mn == "EXT_Tyre") return proc("#tyre", MAT_RUBBER, 0.07, 0.07, 0.075, 0.85f);
        if (mn == "EXT_Disc") return proc("#disc", MAT_METAL, 0.45, 0.45, 0.46, 0.45f);
        if (mn == "LED_STEER_0") return proc("#knob", MAT_PLASTIC, 0.08, 0.08, 0.085, 0.45f, 0.4f);
        // everything else: the model's own textured PBR material
        return Mat("gltf:" + mn, [&] {
            CarModel::MatRec m; m.m.id = MAT_GLTF;
            const cgltf_pbr_metallic_roughness& pb = gm->pbr_metallic_roughness;
            m.m.r = pb.base_color_factor[0]; m.m.g = pb.base_color_factor[1]; m.m.b = pb.base_color_factor[2]; m.m.a = pb.base_color_factor[3];
            m.m.rough = pb.roughness_factor; m.m.metal = pb.metallic_factor;
            int bits = 0;
            if ((m.m.tex[0] = Tex(pb.base_color_texture, 0)) >= 0) bits |= 1;
            if ((m.m.tex[1] = Tex(gm->normal_texture, 1)) >= 0) { bits |= 2; m.m.p1 = gm->normal_texture.scale > 0 ? gm->normal_texture.scale : 1.f; }
            if ((m.m.tex[2] = Tex(pb.metallic_roughness_texture, 2)) >= 0) bits |= 4;
            if (gm->emissive_texture.texture && (m.m.tex[3] = Tex(gm->emissive_texture, 0)) >= 0) { bits |= 8; m.m.emissive = 1.0f; }
            m.m.p0 = (float)bits;
            // Sketchfab exports some buttons with a full white emissive factor and no texture: backlit legends instead
            if (mn == "BTN_STTER") m.m.p2 = 0.35f;
            if (mn == "INT_DECALS") m.m.p2 = 0.12f;
            if (mn == "AUX_LIGHT" || mn == "LUMI") m.m.p2 = 0.0f;
            return m;
        });
    }
    bool IsAlphaTested(const cgltf_material* gm) {
        if (!gm) return false;
        std::string mn = gm->name ? gm->name : "";
        return mn == "BTN_STTER" || mn == "EXT_Grid" || mn == "EXT_Disc" || gm->alpha_mode == cgltf_alpha_mode_mask;
    }

    // part classification by node base name + material; -1 = dropped
    int Classify(const std::string& b, const std::string& mn, const V3& cM, uint32_t& flags) {
        flags = kFlagsInterior;
        // brand / sponsor surfaces: decals, banners, number plates, data logger plate, digit fields (baked numbers)
        static const char* dropBase[] = {"EXT_NUMBERPLATE", "EXT_DECALS", "EXT_Decals", "INT_DECALS", "INT_Banner", "EXT_Banner", "RACE_LOGIC", "EXT_FUEL", "FUEL_LCD", "INT_Dash.001"};
        for (auto* d : dropBase) if (Starts(b, d)) return -1;
        static const char* dropMat[] = {"TRANSPARENTE", "EXT_Decals", "INT_Banner", "EXT_Banner", "NUMBERPLATE_2018_EMISSIVE_PRO", "RACE_LOGIC", "INT_Dash_Alcantra",
                                        "EXT_Emissive_Light_Front", "EXT_Glass_Emissive_Front", "EXT_CHROME_LIGHTS", "refractrear", "refractrear.001", "refractrear.002",
                                        "EXT_Glass_Emissive_Rear", "EXT_Emissive_Light_Rear", "EXT_Radiator"};
        for (auto* d : dropMat) if (mn == d) return -1;
        if (mn == "INT_DECALS" && !(Starts(b, "DASH_BTN") || Starts(b, "BTN_"))) return -1;   // only the switch caps stay
        // wheels: never visible from the seat; the rear ones can show in the door mirrors
        if (Starts(b, "EXT_TYRE") || Starts(b, "EXT_RIM") || Starts(b, "EXT_DISC") || Starts(b, "EXT_CALIPPER")) {
            if (b.find("F") == b.size() - 1) return -1;   // _LF / _RF
            flags = kFlagsMirrorOnly; return CarModel::P_MIRRORONLY;
        }
        if (Starts(b, "EXT_EXAUTOR")) { flags = kFlagsMirrorOnly; return CarModel::P_MIRRORONLY; }
        if (mn == "MIRROR") {
            if (Starts(b, "MIRROR_L")) { flags = DF_CABIN | DF_NO_MIRROR | DF_NO_CAST; return CarModel::P_MIRROR_L; }
            if (Starts(b, "MIRROR_R")) { flags = DF_CABIN | DF_NO_MIRROR | DF_NO_CAST; return CarModel::P_MIRROR_R; }
            // "MIRRORS": the rear-view camera screen on the dash + the interior mirror at the top of the windscreen
            if (cM.y < 0.95) { flags = kFlagsInterior | DF_NO_CAST; return CarModel::P_CAMSCREEN; }   // (MIRRORS is split per triangle in AddPrim)
            flags = kFlagsInterior; return CarModel::P_MIRROR_C;
        }
        if (Starts(b, "DISPLAY")) { flags = kFlagsInterior | DF_NO_CAST; return CarModel::P_DISPLAY; }
        if (mn == "LED_RPM") { flags = kFlagsInterior | DF_NO_CAST; return CarModel::P_LED_DASH; }
        if (mn == "INT_LED") { flags = kFlagsInterior | DF_NO_CAST; return CarModel::P_LED_MISC; }
        if (Starts(b, "LED_STEER")) return CarModel::P_STEER;   // split into LED rings later (per component)
        if (Starts(b, "INT_Steer") || Starts(b, "STEER_BTN")) return CarModel::P_STEER;
        if (mn == "INT_Windshield" || mn == "INT_Windows" || mn == "INT_Glass") { flags = DF_CABIN | DF_BLEND | DF_NO_CAST | DF_NO_MIRROR; return CarModel::P_GLASS; }
        if (mn == "EXT_Windows") { flags = DF_CABIN | DF_BLEND | DF_NO_CAST | DF_NO_MAIN; return CarModel::P_GLASS; }
        bool ext = Starts(b, "EXT_") || Starts(b, "WIPER") || mn == "EXT_Carpaint_Inst" || mn == "EXT_Mechanics" || mn == "EXT_Grid";
        if (ext) { flags = kFlagsExterior; return CarModel::P_EXTERIOR; }
        return CarModel::P_STATIC;
    }

    bool Align(std::string& err) {
        // four tyres -> axles, track, ground, up/forward/right axes and scale
        V3 c[4]; bool have[4] = {}; double ground = 1e9;
        const char* nm[4] = {"EXT_TYRE_LF", "EXT_TYRE_RF", "EXT_TYRE_LR", "EXT_TYRE_RR"};
        std::vector<V3> pts[4];
        for (cgltf_size i = 0; i < data->nodes_count; i++) {
            const cgltf_node* n = &data->nodes[i];
            if (!n->mesh) continue;
            std::string b = BaseName(n);
            for (int k = 0; k < 4; k++) {
                if (b != nm[k]) continue;
                float M[16]; cgltf_node_transform_world(n, M);
                for (cgltf_size p = 0; p < n->mesh->primitives_count; p++) {
                    const cgltf_accessor* a = nullptr;
                    for (cgltf_size j = 0; j < n->mesh->primitives[p].attributes_count; j++) if (n->mesh->primitives[p].attributes[j].type == cgltf_attribute_type_position) a = n->mesh->primitives[p].attributes[j].data;
                    if (!a) continue;
                    for (cgltf_size v = 0; v < a->count; v++) {
                        float q[3]; cgltf_accessor_read_float(a, v, q, 3);
                        pts[k].push_back({M[0] * q[0] + M[4] * q[1] + M[8] * q[2] + M[12], M[1] * q[0] + M[5] * q[1] + M[9] * q[2] + M[13], M[2] * q[0] + M[6] * q[1] + M[10] * q[2] + M[14]});
                    }
                }
            }
        }
        for (int k = 0; k < 4; k++) {
            if (pts[k].empty()) continue;
            V3 mn{1e9, 1e9, 1e9}, mx{-1e9, -1e9, -1e9};
            for (auto& p : pts[k]) { mn = {std::min(mn.x, p.x), std::min(mn.y, p.y), std::min(mn.z, p.z)}; mx = {std::max(mx.x, p.x), std::max(mx.y, p.y), std::max(mx.z, p.z)}; }
            c[k] = (mn + mx) * 0.5; have[k] = true;
        }
        if (!(have[0] && have[1] && have[2] && have[3])) { err = "the four EXT_TYRE_* nodes were not found (alignment)"; return false; }
        V3 fwd = (c[0] + c[1]) * 0.5 - (c[2] + c[3]) * 0.5;           // rear axle -> front axle
        V3 left = (c[0] + c[2]) * 0.5 - (c[1] + c[3]) * 0.5;          // right -> left
        double wb = Len(fwd);
        mZ = Norm(fwd);
        V3 right = Norm(-left - mZ * Dot(-left, mZ));
        mX = right;
        // up: perpendicular to both; our convention Y = Cross(Z, X)
        mY = Norm(Cross(mX, mZ));   // glTF is right-handed: right x forward = up
        // the tyres stand on the ground: ground = lowest tyre point along up
        for (int k = 0; k < 4; k++) for (auto& p : pts[k]) ground = std::min(ground, Dot(p, mY));

        mScale = cp.wheelbase / std::max(1e-6, wb);
        // origin: mid point between the axles on the ground, then shifted onto our axle positions
        V3 mid = (c[0] + c[1] + c[2] + c[3]) * 0.25;
        mOrigin = mid - mY * (Dot(mid, mY) - ground);
        double zMid = 0.5 * (cp.FrontAxleZ() + cp.RearAxleZ());
        cOff = V3{0, -cp.cogHeight, zMid};
        char b[400];
        double trF = Len(c[0] - c[1]) * mScale, trR = Len(c[2] - c[3]) * mScale;
        double rad = 0; for (int k = 0; k < 4; k++) rad += (Dot(c[k], mY) - ground) * mScale / 4;
        snprintf(b, sizeof b, "align: model wheelbase %.3f m (scale %.4f), track F %.3f / R %.3f m (physics %.2f / %.2f), tyre radius %.3f (physics %.3f / %.3f), axes right (%.2f %.2f %.2f) up (%.2f %.2f %.2f) fwd (%.2f %.2f %.2f)",
                 wb, mScale, trF, trR, cp.front.track, cp.rear.track, rad, cp.front.tyre.radius, cp.rear.tyre.radius, mX.x, mX.y, mX.z, mY.x, mY.y, mY.z, mZ.x, mZ.y, mZ.z);
        log += b; log += "\n";
        if (mScale < 0.2 || mScale > 5) { err = "implausible model scale"; return false; }
        // door mirror glass centres (car space): the housings around them are kept out of the mirror views
        for (cgltf_size i = 0; i < data->nodes_count; i++) {
            const cgltf_node* n = &data->nodes[i];
            if (!n->mesh) continue;
            std::string b2 = BaseName(n);
            int k = b2 == "MIRROR_L" ? 0 : (b2 == "MIRROR_R" ? 1 : -1);
            if (k < 0) continue;
            float M[16]; cgltf_node_transform_world(n, M);
            V3 acc{}; int cnt = 0;
            for (cgltf_size p = 0; p < n->mesh->primitives_count; p++) for (cgltf_size j = 0; j < n->mesh->primitives[p].attributes_count; j++) {
                const auto& at = n->mesh->primitives[p].attributes[j];
                if (at.type != cgltf_attribute_type_position) continue;
                for (cgltf_size v = 0; v < at.data->count; v++) {
                    float q[3]; cgltf_accessor_read_float(at.data, v, q, 3);
                    acc += ToCar({M[0] * q[0] + M[4] * q[1] + M[8] * q[2] + M[12], M[1] * q[0] + M[5] * q[1] + M[9] * q[2] + M[13], M[2] * q[0] + M[6] * q[1] + M[10] * q[2] + M[14]}); cnt++;
                }
            }
            if (cnt) { mirGlass[k] = acc / (double)cnt; haveMir[k] = true; }
        }
        return true;
    }

    bool Run(const std::string& glb, std::string& err) {
        cgltf_options opt{};
        if (cgltf_parse_file(&opt, glb.c_str(), &data) != cgltf_result_success) { err = "cgltf_parse_file failed"; return false; }
        if (cgltf_load_buffers(&opt, data, glb.c_str()) != cgltf_result_success) { err = "cgltf_load_buffers failed"; return false; }
        if (!Align(err)) return false;
        for (cgltf_size i = 0; i < data->nodes_count; i++) {
            const cgltf_node* n = &data->nodes[i];
            if (!n->mesh) continue;
            std::string b = BaseName(n);
            float M[16]; cgltf_node_transform_world(n, M);
            // normal matrix: inverse transpose of the upper 3x3
            double a[9] = {M[0], M[1], M[2], M[4], M[5], M[6], M[8], M[9], M[10]};   // columns
            auto col = [&](int c) { return V3{a[c * 3], a[c * 3 + 1], a[c * 3 + 2]}; };
            V3 c0 = col(0), c1 = col(1), c2 = col(2);
            double det = Dot(c0, Cross(c1, c2));
            V3 r0 = Cross(c1, c2) / det, r1 = Cross(c2, c0) / det, r2 = Cross(c0, c1) / det;   // rows of the inverse = cols of inverse-transpose
            for (cgltf_size p = 0; p < n->mesh->primitives_count; p++) AddPrim(n->mesh->primitives[p], b, M, r0, r1, r2);
        }
        return true;
    }

    void AddPrim(const cgltf_primitive& pr, const std::string& b, const float* M, const V3& n0, const V3& n1, const V3& n2) {
        if (pr.type != cgltf_primitive_type_triangles) return;
        const cgltf_accessor *pos = nullptr, *nor = nullptr, *uv0 = nullptr;
        for (cgltf_size j = 0; j < pr.attributes_count; j++) {
            const auto& at = pr.attributes[j];
            if (at.type == cgltf_attribute_type_position) pos = at.data;
            else if (at.type == cgltf_attribute_type_normal) nor = at.data;
            else if (at.type == cgltf_attribute_type_texcoord && at.index == 0) uv0 = at.data;
        }
        if (!pos) return;
        const cgltf_material* gm = pr.material;
        std::string mn = gm && gm->name ? gm->name : "";
        std::vector<V3> P(pos->count), N(pos->count);
        std::vector<float> U(pos->count * 2, 0.f);
        V3 cM{};
        for (cgltf_size v = 0; v < pos->count; v++) {
            float q[3]; cgltf_accessor_read_float(pos, v, q, 3);
            V3 wm{M[0] * q[0] + M[4] * q[1] + M[8] * q[2] + M[12], M[1] * q[0] + M[5] * q[1] + M[9] * q[2] + M[13], M[2] * q[0] + M[6] * q[1] + M[10] * q[2] + M[14]};
            cM += wm;
            P[v] = ToCar(wm);
            V3 nn{0, 1, 0};
            if (nor) { float m[3]; cgltf_accessor_read_float(nor, v, m, 3); nn = n0 * m[0] + n1 * m[1] + n2 * m[2]; }
            N[v] = DirToCar(nn);
            if (uv0) cgltf_accessor_read_float(uv0, v, &U[v * 2], 2);
        }
        cM = cM / (double)std::max<cgltf_size>(1, pos->count);
        // model-space centroid in "model metres, model axes" for the classifier: use car space (+cogHeight) instead
        V3 cCar = ToCar(cM);
        V3 cls{-cCar.x, cCar.y + cp.cogHeight, cCar.z};   // compare against model-like heights (ground = 0)
        uint32_t flags;
        int part = Classify(b, mn, cls, flags);
        std::vector<uint32_t> idx;
        if (pr.indices) { idx.resize(pr.indices->count); for (cgltf_size k = 0; k < pr.indices->count; k++) idx[k] = (uint32_t)cgltf_accessor_read_index(pr.indices, k); }
        else { idx.resize(pos->count); for (size_t k = 0; k < idx.size(); k++) idx[k] = (uint32_t)k; }
        if (part < 0) { hiddenTris += (int)idx.size() / 3; return; }
        bool boxUV, alphaTest, blend;
        int mat = MatFor(gm, b, part, boxUV, alphaTest, blend);
        if (IsAlphaTested(gm) && mats[mat].m.id == MAT_GLTF) flags |= DF_ALPHA_TEST;
        // UV transform (KHR_texture_transform) of the texture that drives the UVs
        if (gm && mats[mat].m.id == MAT_GLTF) {
            const cgltf_texture_view* tv = gm->pbr_metallic_roughness.base_color_texture.texture ? &gm->pbr_metallic_roughness.base_color_texture : (gm->normal_texture.texture ? &gm->normal_texture : nullptr);
            if (tv && tv->has_transform) {
                const auto& t = tv->transform; double cs = std::cos(t.rotation), sn = std::sin(t.rotation);
                for (size_t v = 0; v < P.size(); v++) {
                    double x = U[v * 2] * t.scale[0], y = U[v * 2 + 1] * t.scale[1];
                    U[v * 2] = (float)(cs * x + sn * y + t.offset[0]); U[v * 2 + 1] = (float)(-sn * x + cs * y + t.offset[1]);
                }
            }
        }
        // procedural materials: the tint goes into the vertex colour (sRGB), the material colour is white
        auto emit = [&](int prt, uint32_t fl, const std::vector<uint32_t>& tri, int mt = -1) {
            if (mt < 0) mt = mat;
            const CarModel::MatRec mr = mats[mt];
            const bool box = mr.m.id != MAT_GLTF;
            uint32_t vcol = 0xFFFFFFFF;
            if (box && mr.m.id != MAT_GLASS && mr.m.id != MAT_MIRROR && mr.m.id != MAT_SCREEN && mr.m.id != MAT_LED) vcol = Srgb8(mr.m.r, mr.m.g, mr.m.b);
            MeshCPU& m = groups[{prt, mt, fl}];
            std::map<uint32_t, uint32_t> remap;
            for (uint32_t k : tri) {
                auto it = remap.find(k);
                if (it == remap.end()) {
                    Vertex x; x.p = P[k]; x.n = N[k]; x.col = vcol;
                    if (box) {
                        V3 an{std::fabs(N[k].x), std::fabs(N[k].y), std::fabs(N[k].z)};
                        if (an.x >= an.y && an.x >= an.z) { x.u = (float)P[k].z; x.v = (float)P[k].y; }
                        else if (an.y >= an.z) { x.u = (float)P[k].x; x.v = (float)P[k].z; }
                        else { x.u = (float)P[k].x; x.v = (float)P[k].y; }
                    } else { x.u = U[k * 2]; x.v = U[k * 2 + 1]; }
                    x.aux = (mr.m.id == MAT_GLASS) ? 1.0f : 0.0f;
                    it = remap.emplace(k, (uint32_t)m.v.size()).first;
                    m.v.push_back(x);
                }
                m.i.push_back(it->second);
            }
        };
        // MIRRORS: the rear-view camera screen on the dash (low) + the interior mirror (top of the windscreen)
        if (Starts(b, "MIRRORS")) {
            std::vector<uint32_t> lo, hi;
            for (size_t t = 0; t + 2 < idx.size(); t += 3) {
                double y = (P[idx[t]].y + P[idx[t + 1]].y + P[idx[t + 2]].y) / 3;
                auto& dst = y < 0.52 ? lo : hi; dst.insert(dst.end(), {idx[t], idx[t + 1], idx[t + 2]});
            }
            bool b1, b2, b3;
            if (!lo.empty()) emit(CarModel::P_CAMSCREEN, kFlagsInterior | DF_NO_CAST, lo, MatFor(gm, b, CarModel::P_CAMSCREEN, b1, b2, b3));
            if (!hi.empty()) emit(CarModel::P_MIRROR_C, kFlagsInterior, hi, MatFor(gm, b, CarModel::P_MIRROR_C, b1, b2, b3));
            return;
        }
        // exterior: the door mirror housings + arms are not drawn into the mirror views (they sit between the
        // reflected eye and the glass)
        auto emitExt = [&](uint32_t fl, const std::vector<uint32_t>& tri) {
            std::vector<uint32_t> nearM, farM;
            for (size_t t = 0; t + 2 < tri.size(); t += 3) {
                V3 c = (P[tri[t]] + P[tri[t + 1]] + P[tri[t + 2]]) / 3.0;
                auto& dst = NearMirror(c) ? nearM : farM; dst.insert(dst.end(), {tri[t], tri[t + 1], tri[t + 2]});
            }
            if (!farM.empty()) emit(CarModel::P_EXTERIOR, fl, farM);
            if (!nearM.empty()) emit(CarModel::P_EXTERIOR, fl | DF_NO_MIRROR, nearM);
        };
        if (part == CarModel::P_EXTERIOR) { emitExt(flags, idx); return; }
        // interior-named meshes that reach outside the cabin (roof, tail, flanks): those triangles are exterior
        if (part == CarModel::P_STATIC) {
            std::vector<uint32_t> in, out;
            for (size_t t = 0; t + 2 < idx.size(); t += 3) {
                V3 c = (P[idx[t]] + P[idx[t + 1]] + P[idx[t + 2]]) / 3.0;
                bool outside = c.z < -1.36 || c.z > 1.12 || std::fabs(c.x) > 0.86;
                auto& dst = outside ? out : in;
                dst.insert(dst.end(), {idx[t], idx[t + 1], idx[t + 2]});
            }
            if (!in.empty()) emit(CarModel::P_STATIC, flags, in);
            if (!out.empty()) emitExt(kFlagsExterior | (flags & DF_ALPHA_TEST), out);
            return;
        }
        // LED_STEER: split into connected components; the small dot rings become LED groups (attached to the wheel)
        if (Starts(b, "LED_STEER")) { SplitSteerLeds(P, idx, flags); (void)mat; return; }
        if (part == CarModel::P_LED_DASH || part == CarModel::P_LED_MISC) {
            int li = 0;
            if (part == CarModel::P_LED_DASH) { size_t u = b.find('_'); li = u != std::string::npos ? atoi(b.c_str() + u + 1) : 0; }
            else li = Starts(b, "LED_PIT") ? 0 : Starts(b, "LED_FUEL") ? 1 : Starts(b, "LIGHT_ON") ? 2 : 3;
            size_t v0 = groups[{part, mat, flags}].v.size();
            emit(part, flags, idx);
            MeshCPU& m = groups[{part, mat, flags}];
            for (size_t v = v0; v < m.v.size(); v++) { m.v[v].aux = (float)li; m.v[v].col = LedColour(part, li); }
            return;
        }
        emit(part, flags, idx);
    }

    static uint32_t LedColour(int part, int i) {
        if (part == CarModel::P_LED_DASH) return i < 4 ? Srgb8(0.25, 1.0, 0.35) : (i < 7 ? Srgb8(1.0, 0.62, 0.08) : Srgb8(1.0, 0.12, 0.08));
        if (part == CarModel::P_LED_RING) return i < 5 ? Srgb8(0.25, 1.0, 0.35) : (i < 9 ? Srgb8(1.0, 0.62, 0.08) : Srgb8(1.0, 0.12, 0.08));
        if (part == CarModel::P_LED_KNOB0) return Srgb8(1.0, 0.65, 0.10);
        if (part == CarModel::P_LED_KNOB1) return Srgb8(0.30, 0.55, 1.0);
        if (part == CarModel::P_LED_KNOB2) return Srgb8(0.85, 0.88, 0.92);
        return i == 0 ? Srgb8(0.3, 0.6, 1.0) : (i == 1 ? Srgb8(1.0, 0.6, 0.1) : Srgb8(0.3, 1.0, 0.4));
    }

    void SplitSteerLeds(const std::vector<V3>& P, const std::vector<uint32_t>& idx, uint32_t flags) {
        // union-find over welded positions
        std::map<std::tuple<int, int, int>, int> weld; std::vector<int> vid(P.size()), par;
        for (size_t v = 0; v < P.size(); v++) {
            auto k = std::make_tuple((int)std::lround(P[v].x * 1e4), (int)std::lround(P[v].y * 1e4), (int)std::lround(P[v].z * 1e4));
            auto it = weld.find(k); if (it == weld.end()) { it = weld.emplace(k, (int)par.size()).first; par.push_back((int)par.size()); }
            vid[v] = it->second;
        }
        std::function<int(int)> f = [&](int x) { while (par[x] != x) { par[x] = par[par[x]]; x = par[x]; } return x; };
        for (size_t t = 0; t + 2 < idx.size(); t += 3) { int a = f(vid[idx[t]]), b2 = f(vid[idx[t + 1]]), c = f(vid[idx[t + 2]]); par[b2] = a; par[f(c)] = a; }
        std::map<int, std::vector<uint32_t>> comps;
        for (size_t t = 0; t + 2 < idx.size(); t += 3) { auto& c = comps[f(vid[idx[t]])]; c.insert(c.end(), {idx[t], idx[t + 1], idx[t + 2]}); }
        struct LedDot { V3 c; std::vector<uint32_t> tri; };
        std::vector<LedDot> dots; std::vector<uint32_t> rest;
        for (auto& [k, tri] : comps) {
            V3 c{}; for (uint32_t i : tri) c += P[i]; c = c / (double)tri.size();
            if (tri.size() / 3 <= 6) dots.push_back({c, tri}); else rest.insert(rest.end(), tri.begin(), tri.end());
        }
        // rest (knob faces, ring bodies): plain wheel plastic
        int plast = Mat("#knob", [] { return Proc(MAT_PLASTIC, 0.08, 0.08, 0.085, 0.45f, 0.4f); });
        {
            MeshCPU& m = groups[{CarModel::P_STEER, plast, flags}];
            for (uint32_t i : rest) {
                Vertex x; x.p = P[i]; x.n = {0, 0, -1}; x.col = Srgb8(0.08, 0.08, 0.085); x.u = (float)P[i].x; x.v = (float)P[i].y;
                m.i.push_back((uint32_t)m.v.size()); m.v.push_back(x);
            }
            // flat-shaded normals per triangle
            for (size_t t = m.i.size() - rest.size(); t + 2 < m.i.size(); t += 3) {
                V3 a{m.v[m.i[t]].p.x, m.v[m.i[t]].p.y, m.v[m.i[t]].p.z}, bb{m.v[m.i[t + 1]].p.x, m.v[m.i[t + 1]].p.y, m.v[m.i[t + 1]].p.z}, c{m.v[m.i[t + 2]].p.x, m.v[m.i[t + 2]].p.y, m.v[m.i[t + 2]].p.z};
                F3 nn = Norm(Cross(bb - a, c - a)); m.v[m.i[t]].n = m.v[m.i[t + 1]].n = m.v[m.i[t + 2]].n = nn;
            }
        }
        // cluster the dots into rings of 12 (k-means seeded by spatial sorting)
        std::vector<int> ring(dots.size(), -1);
        std::vector<std::vector<int>> rings;
        for (size_t d = 0; d < dots.size(); d++) {
            if (ring[d] >= 0) continue;
            std::vector<int> mem{(int)d}; ring[d] = (int)rings.size();
            for (size_t q = 0; q < mem.size(); q++) for (size_t e = 0; e < dots.size(); e++)
                if (ring[e] < 0 && Len(dots[e].c - dots[mem[q]].c) < 0.0125) { ring[e] = ring[d]; mem.push_back((int)e); }
            rings.push_back(mem);
        }
        int led = Mat("#led", [] { CarModel::MatRec m; m.m.id = MAT_LED; m.m.emissive = 6.0f; return m; });
        char lb[200];
        for (auto& rg : rings) {
            V3 c{}; for (int d : rg) c += dots[d].c; c = c / (double)rg.size();
            // ring plane
            double C[3][3] = {};
            for (int d : rg) { V3 q = dots[d].c - c; double v[3] = {q.x, q.y, q.z}; for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) C[i][j] += v[i] * v[j]; }
            double val[3]; V3 vec[3]; Eigen3(C, val, vec);
            int k = 0; for (int i = 1; i < 3; i++) if (val[i] < val[k]) k = i;
            V3 n = vec[k];
            // side rings stand vertical with their axis across the car (|n.x| large): shift lights; the knob rings
            // face the driver: identity decided below once all rings are known
            int part = std::fabs(n.x) > 0.7 ? (int)CarModel::P_LED_RING : -1;
            snprintf(lb, sizeof lb, "steer leds: ring of %zu at (%.3f %.3f %.3f) n (%.2f %.2f %.2f)\n", rg.size(), c.x, c.y, c.z, n.x, n.y, n.z);
            log += lb;
            ringInfo.push_back({c, n, part});
            ringMembers.push_back(rg);
        }
        // knob rings: the lowest is MAP, of the other two the left one TC, the right one ABS
        std::vector<int> kr; for (size_t i = 0; i < ringInfo.size(); i++) if (ringInfo[i].part < 0) kr.push_back((int)i);
        std::sort(kr.begin(), kr.end(), [&](int a, int b) { return ringInfo[a].c.y < ringInfo[b].c.y; });
        if (!kr.empty()) ringInfo[kr[0]].part = CarModel::P_LED_KNOB2;
        if (kr.size() >= 3) {
            int a = kr[1], b = kr[2]; if (ringInfo[a].c.x > ringInfo[b].c.x) std::swap(a, b);
            ringInfo[a].part = CarModel::P_LED_KNOB0; ringInfo[b].part = CarModel::P_LED_KNOB1;
        }
        for (size_t r = 0; r < ringInfo.size(); r++) {
            int part = ringInfo[r].part; if (part < 0) part = CarModel::P_LED_KNOB2;
            V3 c = ringInfo[r].c, n = ringInfo[r].n;
            // angular order in the ring plane, starting at 7 o'clock (gauge style), clockwise as seen from the driver
            V3 up{0, 1, 0}; if (std::fabs(Dot(up, n)) > 0.9) up = {0, 0, 1};
            V3 u = Norm(up - n * Dot(up, n)), rr = Norm(Cross(u, n));
            if (part == CarModel::P_LED_RING) { u = Norm(V3{0, 1, 0} - n * n.y); rr = Norm(Cross(n, u)); }
            auto ang = [&](const V3& p) { V3 q = p - c; double a = std::atan2(Dot(q, rr), Dot(q, u)); a -= 210 * kDeg * (part == CarModel::P_LED_RING ? 0.5 : 1.0); while (a < 0) a += 2 * kPi; return a; };
            std::vector<int> ord = ringMembers[r];
            std::sort(ord.begin(), ord.end(), [&](int a, int b) { return ang(dots[a].c) < ang(dots[b].c); });
            MeshCPU& m = groups[{part, led, flags | DF_NO_CAST}];
            for (size_t j = 0; j < ord.size(); j++) {
                const LedDot& d = dots[ord[j]];
                for (uint32_t i : d.tri) {
                    Vertex x; x.p = P[i]; x.n = n; x.aux = (float)j; x.col = LedColour(part, (int)j);
                    m.i.push_back((uint32_t)m.v.size()); m.v.push_back(x);
                }
            }
        }
        ringInfo.clear(); ringMembers.clear();
    }
    struct RingInfo { V3 c, n; int part; };
    std::vector<RingInfo> ringInfo; std::vector<std::vector<int>> ringMembers;

};

}  // namespace

// =====================================================================================================
std::string CarModel::FindModel() {
    if (const char* e = getenv("APEXSIM_NOMODEL")) if (*e && *e != '0') return "";
    std::vector<std::string> c;
    std::string d = DataDir() + "cars\\bmw_m4_gt3\\model\\";
    c.push_back(d + "source\\bmw_m4_gt3_evo.glb");
    c.push_back(d + "bmw_m4_gt3_evo.glb");
    c.push_back(d + "bmw_m4_gt3_evo\\source\\bmw_m4_gt3_evo.glb");
    std::string a;
    if (const char* e = getenv("APEXSIM_ASSETS")) a = e;
    if (!a.empty()) {
        if (a.back() != '\\' && a.back() != '/') a += "\\";
        c.push_back(a + "bmw_m4_gt3_evo\\source\\bmw_m4_gt3_evo.glb");
        c.push_back(a + "source\\bmw_m4_gt3_evo.glb");
        c.push_back(a + "bmw_m4_gt3_evo.glb");
    }
    if (const char* up = getenv("USERPROFILE")) c.push_back(std::string(up) + "\\Documents\\apexsim_assets\\bmw_m4_gt3_evo\\source\\bmw_m4_gt3_evo.glb");
    for (auto& p : c) if (FileExists(p)) return p;
    return "";
}

static uint64_t CacheKey(const std::string& glb, const CarParams& cp) {
    // size + the first and last MB of the file (not the modification time: zip extraction / copies change it)
    uint64_t size = 0, mt = 0; FileStamp(glb, size, mt);
    uint64_t h = Fnv(&size, 8);
    if (FILE* f = fopen(glb.c_str(), "rb")) {
        std::vector<uint8_t> b(1 << 20);
        size_t n = fread(b.data(), 1, b.size(), f); h = Fnv(b.data(), n, h);
        if (size > b.size() * 2) { _fseeki64(f, (long long)size - (long long)b.size(), SEEK_SET); n = fread(b.data(), 1, b.size(), f); h = Fnv(b.data(), n, h); }
        fclose(f);
    }
    uint32_t v = kBakeVersion; h = Fnv(&v, 4, h);
    double a[8] = {cp.wheelbase, cp.frontWeight, cp.cogHeight, cp.front.track, cp.rear.track, cp.front.tyre.radius, cp.rear.tyre.radius, 0};
    return Fnv(a, sizeof a, h);
}

// ---- cache file layout ----
//   magic[8] u32 version u64 key u32 nTex u32 nMat u32 nGroup
//   nTex x { char file[32] }    nMat x MatRec (tex[] = index into the texture list)
//   nGroup x { i32 part, mat; u32 flags, nv, ni; Vertex[nv]; u32[ni] }
struct CacheGroupHdr { int32_t part, mat; uint32_t flags, nv, ni; };

static bool WriteCache(const std::string& dir, uint64_t key, Baker& bk, std::vector<std::string>& texFiles) {
    std::string tmp = dir + "car.bin.tmp";
    FILE* f = fopen(tmp.c_str(), "wb"); if (!f) return false;
    uint32_t ver = kBakeVersion, nt = (uint32_t)texFiles.size(), nm = (uint32_t)bk.mats.size(), ng = 0;
    for (auto& [k, m] : bk.groups) if (!m.i.empty()) ng++;
    fwrite(kMagic, 1, 8, f); fwrite(&ver, 4, 1, f); fwrite(&key, 8, 1, f); fwrite(&nt, 4, 1, f); fwrite(&nm, 4, 1, f); fwrite(&ng, 4, 1, f);
    for (auto& t : texFiles) { char b[32] = {}; snprintf(b, sizeof b, "%s", t.c_str()); fwrite(b, 1, 32, f); }
    fwrite(bk.mats.data(), sizeof(CarModel::MatRec), bk.mats.size(), f);
    for (auto& [k, m] : bk.groups) {
        if (m.i.empty()) continue;
        CacheGroupHdr h{k.part, k.mat, k.flags, (uint32_t)m.v.size(), (uint32_t)m.i.size()};
        fwrite(&h, sizeof h, 1, f); fwrite(m.v.data(), sizeof(Vertex), m.v.size(), f); fwrite(m.i.data(), 4, m.i.size(), f);
    }
    bool ok = ferror(f) == 0; fclose(f);
    if (!ok) { DeleteFileA(tmp.c_str()); return false; }
    return MoveFileExA(tmp.c_str(), (dir + "car.bin").c_str(), MOVEFILE_REPLACE_EXISTING) != 0;
}

static bool Bake(const std::string& glb, const std::string& dir, uint64_t key, const CarParams& cp, std::string& err) {
    double t0 = Now();
    Baker bk(cp);
    bool ok = bk.Run(glb, err);
    if (!ok) { if (bk.data) cgltf_free(bk.data); return false; }
    double t1 = Now();
    // ---- windscreen frit distance: the forward-most interior glass group is the windscreen ----
    for (auto& [k, m] : bk.groups) {
        if (bk.mats[k.mat].m.id != MAT_GLASS || (k.flags & DF_NO_MAIN)) continue;
        // boundary edges per connected sheet; only sheets that face forward-up (windscreen) get the frit
        std::map<std::pair<uint64_t, uint64_t>, int> ecount;
        auto vkey = [&](uint32_t i) { const F3& p = m.v[i].p; return ((uint64_t)(uint32_t)std::lround(p.x * 2000 + 100000) << 40) ^ ((uint64_t)(uint32_t)std::lround(p.y * 2000 + 100000) << 20) ^ (uint64_t)(uint32_t)std::lround(p.z * 2000 + 100000); };
        for (size_t t = 0; t + 2 < m.i.size(); t += 3) for (int e = 0; e < 3; e++) {
            uint64_t a = vkey(m.i[t + e]), b = vkey(m.i[t + (e + 1) % 3]); if (a > b) std::swap(a, b);
            ecount[{a, b}]++;
        }
        std::vector<std::pair<V3, V3>> edges;
        for (size_t t = 0; t + 2 < m.i.size(); t += 3) for (int e = 0; e < 3; e++) {
            uint32_t ia = m.i[t + e], ib = m.i[t + (e + 1) % 3];
            uint64_t a = vkey(ia), b = vkey(ib); if (a > b) std::swap(a, b);
            if (ecount[{a, b}] == 1) edges.push_back({V3{m.v[ia].p.x, m.v[ia].p.y, m.v[ia].p.z}, V3{m.v[ib].p.x, m.v[ib].p.y, m.v[ib].p.z}});
        }
        for (auto& v : m.v) {
            V3 p{v.p.x, v.p.y, v.p.z}, n{v.n.x, v.n.y, v.n.z};
            bool screen = p.z > 0.15 && std::fabs(n.z) > 0.25 && std::fabs(n.y) > 0.5;   // windscreen: forward of the driver, raked
            if (!screen) { v.aux = 1.0f; continue; }
            double best = 1.0;
            for (auto& e : edges) {
                V3 d = e.second - e.first; double l2 = Dot(d, d); double t = l2 > 0 ? Clamp(Dot(p - e.first, d) / l2, 0.0, 1.0) : 0;
                best = std::min(best, Len(p - (e.first + d * t)));
            }
            v.aux = (float)std::min(best, 0.85);
        }
    }
    // ---- AO + sky visibility through the glass ----
    {
        aobake::AoBaker ao;
        std::vector<MeshCPU*> rec;
        for (auto& [k, m] : bk.groups) {
            int id = bk.mats[k.mat].m.id;
            if (id == MAT_GLASS) continue;
            if (!(k.flags & DF_NO_MAIN)) ao.Add(m);
            if (id != MAT_LED && id != MAT_SCREEN && id != MAT_MIRROR && !(k.flags & DF_NO_MAIN)) rec.push_back(&m);
        }
        ao.Build(0.05);
        aobake::BakeAO(ao, rec, 24, 0.30f, 4.0f, true);
    }
    double t2 = Now();
    // ---- textures ----
    std::vector<std::string> texFiles(bk.texs.size());
    std::string texconv = FindTexconv();
    std::string tmpDir = dir + "tmp\\";
    CreateDirectoryA(tmpDir.c_str(), nullptr);
    int nConv = 0;
    for (size_t t = 0; t < bk.texs.size(); t++) {
        const TexReq& tr = bk.texs[t];
        const cgltf_image& im = bk.data->images[tr.image];
        char name[32]; snprintf(name, sizeof name, "t%02d_%d.dds", tr.image, tr.kind);
        texFiles[t] = name;
        int w = 0, h = 0; std::vector<uint8_t> px;
        bool dec = false;
        if (im.buffer_view && im.buffer_view->buffer->data) dec = DecodeImage((const uint8_t*)im.buffer_view->buffer->data + im.buffer_view->offset, im.buffer_view->size, w, h, px);
        if (!dec) { texFiles[t].clear(); continue; }
        ApplyMask(tr.image, w, h, px);
        DXGI_FORMAT fmt = tr.kind == 0 ? DXGI_FORMAT_R8G8B8A8_UNORM_SRGB : DXGI_FORMAT_R8G8B8A8_UNORM;
        bool done = false;
        if (!texconv.empty() && w >= 4 && h >= 4) {
            std::string src = tmpDir + name;
            if (WriteDDS(src, w, h, {px}, fmt)) {
                const char* cf = tr.kind == 0 ? "BC7_UNORM_SRGB" : (tr.kind == 1 ? "BC5_UNORM" : "BC7_UNORM");
                std::string cmd = "\"" + texconv + "\" -nologo -y -dx10 -f " + cf + " -m 0 -o \"" + dir.substr(0, dir.size() - 1) + "\" \"" + src + "\"";
                done = RunProcess(cmd, 120000) && FileExists(dir + name);
                DeleteFileA(src.c_str());
                if (done) nConv++;
            }
        }
        if (!done && !WriteDDS(dir + name, w, h, MakeMips(w, h, px), fmt)) texFiles[t].clear();
    }
    RemoveDirectoryA(tmpDir.c_str());
    double t3 = Now();
    for (auto& m : bk.mats) if (m.m.id != MAT_GLTF) { m.m.r = m.m.g = m.m.b = 1; m.m.a = 1; }   // tint lives in the vertices
    ok = WriteCache(dir, key, bk, texFiles);
    int tris = 0; for (auto& [k, m] : bk.groups) tris += (int)m.i.size() / 3;
    Log("car model: baked in %.1f s (parse + classify %.1f s, AO %.1f s, %zu textures %.1f s, %d via texconv%s); %d triangles kept, %d dropped (decals, banners, plates, lights, digit fields)",
        Now() - t0, t1 - t0, t2 - t1, texFiles.size(), t3 - t2, nConv, texconv.empty() ? ", not found: RGBA8" : "", tris, bk.hiddenTris);
    std::string l = bk.log; size_t p = 0;
    while (p < l.size()) { size_t e = l.find('\n', p); if (e == std::string::npos) e = l.size(); if (e > p) Log("car model: %s", l.substr(p, e - p).c_str()); p = e + 1; }
    cgltf_free(bk.data);
    if (!ok) err = "could not write the cache in " + dir;
    return ok;
}

bool CarModel::LoadCache(Renderer& r, const std::string& dir, uint64_t key, const CarParams& cp) {
    FILE* f = fopen((dir + "car.bin").c_str(), "rb");
    if (!f) return false;
    fseek(f, 0, SEEK_END); long n = ftell(f); fseek(f, 0, SEEK_SET);
    std::vector<uint8_t> d((size_t)std::max(0L, n));
    size_t got = fread(d.data(), 1, d.size(), f); fclose(f);
    if (got != d.size() || d.size() < 32 || memcmp(d.data(), kMagic, 8) != 0) return false;
    size_t o = 8;
    auto rd = [&](void* dst, size_t sz) { if (o + sz > d.size()) return false; memcpy(dst, &d[o], sz); o += sz; return true; };
    uint32_t ver = 0, nt = 0, nm = 0, ng = 0; uint64_t k = 0;
    if (!rd(&ver, 4) || !rd(&k, 8) || ver != kBakeVersion || k != key) return false;
    if (!rd(&nt, 4) || !rd(&nm, 4) || !rd(&ng, 4)) return false;
    std::vector<int> texId(nt, -1);
    for (uint32_t t = 0; t < nt; t++) {
        char b[33] = {}; if (!rd(b, 32)) return false;
        if (b[0]) texId[t] = r.LoadTexture(dir + b);
    }
    mats_.resize(nm);
    if (!rd(mats_.data(), sizeof(MatRec) * nm)) return false;
    for (auto& m : mats_) for (int j = 0; j < 4; j++) m.m.tex[j] = (m.m.tex[j] >= 0 && m.m.tex[j] < (int)nt) ? texId[m.m.tex[j]] : -1;
    // drop texture bits whose texture failed to load
    for (auto& m : mats_) if (m.m.id == MAT_GLTF) {
        int bits = (int)(m.m.p0 + 0.5f);
        for (int j = 0; j < 4; j++) if (m.m.tex[j] < 0) bits &= ~(1 << j);
        m.m.p0 = (float)bits;
    }
    std::vector<MeshCPU> cpu(ng);
    groups_.clear(); tris_ = 0;
    for (uint32_t g = 0; g < ng; g++) {
        CacheGroupHdr h; if (!rd(&h, sizeof h)) return false;
        MeshCPU& m = cpu[g];
        m.v.resize(h.nv); m.i.resize(h.ni);
        if (!rd(m.v.data(), sizeof(Vertex) * h.nv) || !rd(m.i.data(), 4 * (size_t)h.ni)) return false;
        Group gr; gr.part = h.part; gr.mat = h.mat; gr.tris = h.ni / 3;
        groups_.push_back(gr);
        mats_[h.mat].flags = 0;
        groupFlags_.push_back(h.flags);
    }
    Setup(cp, cpu);
    for (size_t g = 0; g < groups_.size(); g++) { groups_[g].mesh = r.CreateMesh(cpu[g]); tris_ += (int)groups_[g].tris; }
    return true;
}

// ---------------------------------------------------------------------------------------------
// eye point relative to the steering wheel centre (car space, m), for the default seat (settings.h offsets).
// Chosen so the view through the windscreen matches the user's chosen view on the procedural cockpit
// (see the M6 notes in README.md); EyeBase() = this - the default seat offset.
static const double kEyeAboveWheel = 0.17, kEyeBehindWheel = 0.54;

void CarModel::Setup(const CarParams& cp, const std::vector<MeshCPU>& cpu) {
    (void)cp;
    auto groupsOf = [&](int part) { std::vector<const MeshCPU*> r; for (size_t g = 0; g < groups_.size(); g++) if (groups_[g].part == part) r.push_back(&cpu[g]); return r; };
    auto extents = [&](const std::vector<const MeshCPU*>& ms, const V3& c, const V3& R, const V3& U, double e[4]) {
        e[0] = e[2] = 1e9; e[1] = e[3] = -1e9;
        for (auto* m : ms) for (auto& v : m->v) { V3 d = V3{v.p.x, v.p.y, v.p.z} - c; double x = Dot(d, R), y = Dot(d, U); e[0] = std::min(e[0], x); e[1] = std::max(e[1], x); e[2] = std::min(e[2], y); e[3] = std::max(e[3], y); }
    };
    char b[300];
    // ---- steering wheel: rim plane normal through its centre = column axis ----
    {
        auto ms = groupsOf(P_STEER);
        V3 c, n;
        if (FitPlane(ms, c, n)) {
            // The wheel is thick (paddles, hub, grips), so a variance fit of all its points does not give the face:
            // use the area-weighted normal of the triangles that face the driver or the dash (front / back plate).
            V3 acc{};
            for (auto* m : ms) for (size_t t = 0; t + 2 < m->i.size(); t += 3) {
                const F3 &a = m->v[m->i[t]].p, &b2 = m->v[m->i[t + 1]].p, &cc = m->v[m->i[t + 2]].p;
                V3 nn = Cross(V3{b2.x - a.x, b2.y - a.y, b2.z - a.z}, V3{cc.x - a.x, cc.y - a.y, cc.z - a.z}) * 0.5;
                double l = Len(nn); if (l < 1e-12) continue;
                if (nn.z < 0) nn = -nn;
                if (nn.z / l > 0.75) acc += nn;
            }
            if (Len(acc) > 1e-9) n = Norm(acc);
            if (n.z < 0) n = -n;
            V3 R, U; PlaneFrame(n, R, U);
            double e[4]; extents(ms, c, R, U, e);
            steerPivot_ = c + R * ((e[0] + e[1]) * 0.5) + U * ((e[2] + e[3]) * 0.5);
            steerAxis_ = n;
            snprintf(b, sizeof b, "steering wheel: centre (%.3f %.3f %.3f), column axis (%.3f %.3f %.3f) = %.1f deg from horizontal, %.0f x %.0f mm",
                     steerPivot_.x, steerPivot_.y, steerPivot_.z, n.x, n.y, n.z, std::asin(Clamp(-n.y, -1.0, 1.0)) / kDeg, (e[1] - e[0]) * 1000, (e[3] - e[2]) * 1000);
            Log("car model: %s", b);
        }
    }
    // ---- screens: planar UVs (u right, v down as the driver sees them) ----
    auto screen = [&](int part, V3& C, V3& N, double& w, double& h) {
        for (size_t g = 0; g < groups_.size(); g++) if (groups_[g].part == part) {
            MeshCPU& m = const_cast<MeshCPU&>(cpu[g]);
            V3 c, n; if (!FitPlane({&m}, c, n)) continue;
            if (n.z > 0) n = -n;                       // toward the driver
            V3 R, U; PlaneFrame(n, R, U);
            double e[4]; extents({&m}, c, R, U, e);
            for (auto& v : m.v) {
                V3 d = V3{v.p.x, v.p.y, v.p.z} - c;
                v.u = (float)((Dot(d, R) - e[0]) / std::max(1e-6, e[1] - e[0])); v.v = (float)((e[3] - Dot(d, U)) / std::max(1e-6, e[3] - e[2]));
                v.aux = 0.3f;
            }
            C = c + R * ((e[0] + e[1]) * 0.5) + U * ((e[2] + e[3]) * 0.5); N = n; w = e[1] - e[0]; h = e[3] - e[2];
            return true;
        }
        return false;
    };
    double w = 0, h = 0; V3 C, N;
    if (screen(P_DISPLAY, C, N, w, h)) { dduC_ = C; dduN_ = N; Log("car model: dash display %.0f x %.0f mm at (%.3f %.3f %.3f)", w * 1000, h * 1000, C.x, C.y, C.z); }
    if (screen(P_CAMSCREEN, C, N, w, h)) { camAspect_ = w / std::max(1e-6, h); Log("car model: rear-view camera screen %.0f x %.0f mm at (%.3f %.3f %.3f)", w * 1000, h * 1000, C.x, C.y, C.z); }
    // ---- eye point ----
    V3 eye = steerPivot_ + V3{0, kEyeAboveWheel, -kEyeBehindWheel};
    eyeBase_ = eye - kDefaultSeat;
    Log("car model: eye at the default seat (%.3f %.3f %.3f), base eye point (%.3f %.3f %.3f) (procedural cockpit: %.3f %.3f %.3f)",
        eye.x, eye.y, eye.z, eyeBase_.x, eyeBase_.y, eyeBase_.z, cp.eyeX, cp.eyeY, cp.eyeZ);
    // ---- door mirrors: glass plane from the model, aimed like the procedural car (auto-aim keeps the aim) ----
    for (int k = 1; k <= 2; k++) {
        auto ms = groupsOf(k == 1 ? P_MIRROR_L : P_MIRROR_R);
        V3 c, n;
        if (!FitPlane(ms, c, n)) continue;
        V3 toE = Norm(eyeBase_ - c); if (Dot(n, toE) < 0) n = -n;
        V3 R, U; PlaneFrame(n, R, U);
        double e[4]; extents(ms, c, R, U, e);
        V3 Cc = c + R * ((e[0] + e[1]) * 0.5) + U * ((e[2] + e[3]) * 0.5);
        double sd = k == 1 ? -1 : 1, rdx = k == 1 ? 0.028 : 0.05;
        mirC_[k] = Cc; mirN0_[k] = n; mirRd_[k] = Norm(V3{sd * rdx, -0.008, -1.0});
        double hw = (e[1] - e[0]) * 0.5, hh = (e[3] - e[2]) * 0.5;
        mirrorLocal_[k].bl = Cc - R * hw - U * hh; mirrorLocal_[k].br = Cc + R * hw - U * hh; mirrorLocal_[k].tl = Cc - R * hw + U * hh;
        mirrorLocal_[k].enabled = true;
        Log("car model: door mirror %c glass %.0f x %.0f mm at (%.3f %.3f %.3f)", k == 1 ? 'L' : 'R', hw * 2000, hh * 2000, Cc.x, Cc.y, Cc.z);
    }
    // ---- interior mirror (top of the windscreen): glass plane from the model, aimed so the driver looks straight
    // back through the rear window (a real driver sets it so); the view also draws the cabin behind the seat ----
    {
        auto ms = groupsOf(P_MIRROR_C);
        V3 c, n;
        if (FitPlane(ms, c, n)) {
            V3 toE = Norm(eyeBase_ - c); if (Dot(n, toE) < 0) n = -n;
            V3 R, U; PlaneFrame(n, R, U);
            double e[4]; extents(ms, c, R, U, e);
            V3 Cc = c + R * ((e[0] + e[1]) * 0.5) + U * ((e[2] + e[3]) * 0.5);
            mirC_[3] = Cc; mirN0_[3] = n; mirRd_[3] = Norm(V3{-Cc.x, -0.06, -1.40 - Cc.z});   // toward the rear window centre (x 0, z -1.4)
            double hw = (e[1] - e[0]) * 0.5, hh = (e[3] - e[2]) * 0.5;
            mirrorLocal_[3].bl = Cc - R * hw - U * hh; mirrorLocal_[3].br = Cc + R * hw - U * hh; mirrorLocal_[3].tl = Cc - R * hw + U * hh;
            mirrorLocal_[3].enabled = hw > 0.03 && hh > 0.01;
            const double ang = 2 * std::acos(Clamp(std::fabs(MirrorRot(3).w), 0.0, 1.0)) / kDeg;
            Log("car model: interior mirror glass %.0f x %.0f mm at (%.3f %.3f %.3f), re-aimed by %.1f deg", hw * 2000, hh * 2000, Cc.x, Cc.y, Cc.z, ang);
        }
    }
    // ---- rear-view camera: at the rear edge of the roof, looking back and down over the deck and the wing ----
    mirrorLocal_[0].camera = true; mirrorLocal_[0].enabled = true;
    mirrorLocal_[0].pos = {0, 0.875, -1.36};
    mirrorLocal_[0].fwd = Norm(V3{0, -0.16, -1});
    mirrorLocal_[0].up = {0, 1, 0};
    mirrorLocal_[0].vfovDeg = 34;
}

bool CarModel::Build(Renderer& r, const CarParams& cp) {
    loaded_ = false;
    std::string glb = FindModel();
    if (glb.empty()) { Log("car model: not found (procedural cockpit)"); return false; }
    double t0 = Now();
    std::string dir = DataDir() + "cars\\bmw_m4_gt3\\model\\";
    CreateDirectoryA((DataDir() + "cars").c_str(), nullptr);
    CreateDirectoryA((DataDir() + "cars\\bmw_m4_gt3").c_str(), nullptr);
    CreateDirectoryA(dir.c_str(), nullptr);
    dir += "cache\\";
    CreateDirectoryA(dir.c_str(), nullptr);
    uint64_t key = CacheKey(glb, cp);
    bool fromCache = LoadCache(r, dir, key, cp);
    if (!fromCache) {
        Log("car model: %s - building the cache in %s", glb.c_str(), dir.c_str());
        std::string err;
        if (!Bake(glb, dir, key, cp, err)) { Log("car model: bake failed: %s (procedural cockpit)", err.c_str()); return false; }
        groups_.clear(); mats_.clear(); groupFlags_.clear();
        if (!LoadCache(r, dir, key, cp)) { Log("car model: cache load failed after the bake (procedural cockpit)"); return false; }
    }
    // virtual dash lift: backing box + stalk for the raised display
    if (Len(dduN_) > 0.5) {
        V3 n = dduN_, R, U; PlaneFrame(n, R, U);
        auto frame = [&](const V3& o) { M4 f = M4::Identity(); f.m[0][0] = (float)R.x; f.m[0][1] = (float)R.y; f.m[0][2] = (float)R.z; f.m[1][0] = (float)U.x; f.m[1][1] = (float)U.y; f.m[1][2] = (float)U.z; f.m[2][0] = (float)-n.x; f.m[2][1] = (float)-n.y; f.m[2][2] = (float)-n.z; f.m[3][0] = (float)o.x; f.m[3][1] = (float)o.y; f.m[3][2] = (float)o.z; return f; };
        MeshCPU bx; AddBox(bx, frame(dduC_ - n * 0.022), {0.088f, 0.058f, 0.02f}, RGBA(0.07f, 0.07f, 0.075f));
        dduBack_ = r.CreateMesh(bx);
        MeshCPU st; AddBox(st, M4::Translate(0, 0.5f, 0), {0.035f, 0.5f, 0.02f}, RGBA(0.07f, 0.07f, 0.075f));
        stalk_ = r.CreateMesh(st);
    }
    loaded_ = true;
    char b[200]; snprintf(b, sizeof b, "%zu draw groups, %d triangles, %zu materials", groups_.size(), tris_, mats_.size());
    info_ = b;
    Log("car model: %s (%s), %s, loaded in %.2f s", glb.c_str(), fromCache ? "cache" : "fresh bake", b, Now() - t0);
    return true;
}

V3 CarModel::MirrorAim(int k) const {
    V3 rd = mirRd_[k];
    if (Len(rd) < 0.5) return rd;
    double hz = std::sqrt(rd.x * rd.x + rd.z * rd.z);
    double el = std::atan2(rd.y, hz) + trimPitch_[k] * kDeg;
    double az = std::atan2(rd.x, -rd.z) + trimYaw_[k] * kDeg;
    return Norm(V3{std::cos(el) * std::sin(az), std::sin(el), -std::cos(el) * std::cos(az)});
}
static Quat Between2(const V3& a, const V3& b) {
    V3 ax = Cross(a, b); double sn = Len(ax), cs = Dot(a, b);
    if (sn < 1e-9) return Quat{};
    double ang = std::atan2(sn, cs);
    Quat q = Quat::AxisAngle(ax, ang);
    if (Len(q.Rot(a) - b) > Len(Quat::AxisAngle(ax, -ang).Rot(a) - b)) q = Quat::AxisAngle(ax, -ang);
    return q;
}
Quat CarModel::MirrorRot(int k) const {
    if (Len(mirN0_[k]) < 0.5) return Quat{};
    V3 E = eyeBase_ + eyeOff_;
    V3 d = Norm(mirC_[k] - E);
    V3 n = Norm(MirrorAim(k) - d);
    return Between2(mirN0_[k], n);
}
double CarModel::LiftFor(double angleBelowDeg) const {
    double tn = std::tan(Clamp(angleBelowDeg, 1.0, 60.0) * kDeg);
    V3 E = eyeBase_ + eyeOff_;
    double dy = dduC_.y - E.y, dz = dduC_.z - E.z;
    return std::max(0.0, (-tn * dz - dy) / (1 - 0.35 * tn));
}

void CarModel::Draw(Renderer& r, const RenderState& s, const CarParams& cp, const SimStatus& st) {
    M4 car = M4::FromRT(s.rot, s.pos);
    r.SetCarWorld(car);
    // steering wheel about the column axis through the rim centre
    const V3& P = steerPivot_;
    M4 wheel = M4::Translate((float)-P.x, (float)-P.y, (float)-P.z) * M4::FromRT(Quat::AxisAngle(steerAxis_, -s.steerWheelDeg * kDeg), P) * car;
    M4 lift = M4::Translate(0, (float)lift_, (float)(-0.35 * lift_)) * car;
    const bool lifted = lift_ > 0.005;
    // shift lights / knob rings
    const double frac = s.rpm / std::max(1.0, cp.limiterRpm);
    const bool limiter = frac > 0.985 || st.tel.limiter;
    const bool blink = ((int)(s.time * 8) & 1) != 0;
    auto rev = [&](int n, double on0, double step) {
        uint32_t m = 0;
        if (limiter) return blink ? (1u << n) - 1 : 0u;
        for (int i = 0; i < n; i++) if (frac >= on0 + step * i) m |= 1u << i;
        return m;
    };
    const Quality& q = r.GetQuality();
    double slotAspect = q.mirrorH > 0 ? (double)q.mirrorW / q.mirrorH : 2.9;
    // APEXSIM_INTMIRROR=0: interior mirror off (dark glass) for A/B profiling
    static const bool intMirrorEnv = [] { const char* e = getenv("APEXSIM_INTMIRROR"); return !(e && e[0] == '0'); }();
    const bool interiorLive = intMirrorEnv && q.interiorMirror && q.mirrorW > 0 && mirrorLocal_[3].enabled;
    // APEXSIM_CARHIDE=a,b,...: hide groups whose material name contains one of the strings (inspection)
    static const std::vector<std::string> hide = [] {
        std::vector<std::string> v; const char* e = getenv("APEXSIM_CARHIDE"); std::string s = e ? e : ""; size_t p = 0;
        while (p < s.size()) { size_t q = s.find(',', p); if (q == std::string::npos) q = s.size(); if (q > p) v.push_back(s.substr(p, q - p)); p = q + 1; }
        return v;
    }();
    for (size_t g = 0; g < groups_.size(); g++) {
        const Group& gr = groups_[g];
        if (gr.mesh < 0) continue;
        bool hid = false; for (auto& h : hide) if (strstr(mats_[gr.mat].name, h.c_str()) || (h[0] == 'p' && atoi(h.c_str() + 1) == gr.part && isdigit((unsigned char)h[1]))) hid = true;
        if (hid) continue;
        Material m = mats_[gr.mat].m;
        uint32_t fl = groupFlags_[g];
        const M4* xf = &car;
        switch (gr.part) {
            case P_STEER: xf = &wheel; break;
            case P_DISPLAY: if (lifted) xf = &lift; break;
            case P_LED_DASH: if (lifted) xf = &lift; m.p0 = (float)rev(10, 0.74, 0.026); m.p1 = limiter ? 1.f : 0.f; break;
            case P_LED_RING: xf = &wheel; m.p0 = (float)rev(12, 0.80, 0.016); m.p1 = limiter ? 1.f : 0.f; break;
            case P_LED_KNOB0: xf = &wheel; m.p0 = (float)(1u << std::clamp(st.tcLevel, 0, 11)); m.emissive = 2.5f; break;
            case P_LED_KNOB1: xf = &wheel; m.p0 = (float)(1u << std::clamp(st.absLevel, 0, 11)); m.emissive = 2.5f; break;
            case P_LED_KNOB2: xf = &wheel; m.p0 = (float)(1u << 3); m.emissive = 2.5f; break;
            case P_LED_MISC: m.p0 = 0; break;   // pit limiter / fuel / lights: off
            case P_CAMSCREEN: m.p2 = (float)std::min(1.0, camAspect_ / slotAspect); break;
            default: break;
        }
        if (gr.part == P_MIRROR_C && interiorLive) { m = Material{}; m.id = MAT_MIRROR; m.p0 = 3; }
        // The interior mirror glass stays where the model has it (inside its housing): turning it by the ~19 deg
        // re-aim buried one end in the housing (a black slab on the glass). The shader intersects the view ray with
        // the re-aimed mirror plane instead (renderer mirrorPlane3), so the image is that of the re-aimed mirror.
        if (gr.part == P_MIRROR_L || gr.part == P_MIRROR_R) {
            int k = gr.part == P_MIRROR_L ? 1 : (gr.part == P_MIRROR_R ? 2 : 3);
            const V3& C = mirC_[k];
            M4 glass = M4::Translate((float)-C.x, (float)-C.y, (float)-C.z) * M4::FromRT(MirrorRot(k), C) * car;
            r.Draw(gr.mesh, glass, m, fl);
            continue;
        }
        r.Draw(gr.mesh, *xf, m, fl);
    }
    if (lifted && dduBack_ >= 0) {
        Material pm; pm.id = MAT_PLASTIC; pm.rough = 0.5f; pm.p0 = 0.3f;
        r.Draw(dduBack_, lift, pm, DF_CABIN | DF_INTERIOR | DF_NO_MIRROR);
        if (stalk_ >= 0) {
            M4 sc = M4::Identity(); sc.m[1][1] = (float)(lift_ + 0.10);
            V3 b0 = dduC_ - dduN_ * 0.03 + V3{0, -0.10, -0.35 * lift_ * 0.5};
            r.Draw(stalk_, sc * M4::Translate((float)b0.x, (float)b0.y, (float)b0.z) * car, pm, DF_CABIN | DF_INTERIOR | DF_NO_MIRROR);
        }
    }
    // mirror views: slot 0 rear-view camera, 1/2 door mirrors (glass re-aimed for the current eye + trims), 3 interior
    for (int k = 0; k < 4; k++) {
        if (!mirrorLocal_[k].enabled || (k == 3 && !interiorLive)) continue;
        MirrorDef md = mirrorLocal_[k];
        if (md.camera) { md.pos = s.pos + s.rot.Rot(md.pos); md.fwd = s.rot.Rot(md.fwd); md.up = s.rot.Rot(md.up); }
        else {
            Quat mq = MirrorRot(k); const V3& C = mirC_[k];
            md.bl = s.pos + s.rot.Rot(C + mq.Rot(mirrorLocal_[k].bl - C));
            md.br = s.pos + s.rot.Rot(C + mq.Rot(mirrorLocal_[k].br - C));
            md.tl = s.pos + s.rot.Rot(C + mq.Rot(mirrorLocal_[k].tl - C));
            md.convex = k == 3 ? 1.0 : 1.55;   // the interior mirror is flat
        }
        r.SetMirror(k, md);
    }
}
