#include "displays.h"
#include "../render/cockpit.h"
#include "imgui.h"
#include "imgui_impl_dx11.h"
#include <cstdio>
#include <cmath>
#include <vector>
#include <algorithm>

namespace {

// fonts 3..5 (UiInitFonts) are baked large for the 2x display atlas; 0..2 are the UI fonts (fallback)
ImFont* Font(int i) {
    ImFontAtlas* a = ImGui::GetIO().Fonts;
    if (i + 3 < a->Fonts.Size) return a->Fonts[i + 3];
    return (i < a->Fonts.Size) ? a->Fonts[i] : a->Fonts[0];
}
// alignX: 0 left, 0.5 centre, 1 right
void Txt(ImDrawList& dl, int font, float size, ImVec2 p, ImU32 col, const char* s, float alignX = 0) {
    ImFont* f = Font(font);
    if (alignX != 0) { ImVec2 sz = f->CalcTextSizeA(size, 1e9f, 0, s); p.x -= sz.x * alignX; }
    dl.AddText(f, size, ImVec2(std::floor(p.x + 0.5f), std::floor(p.y + 0.5f)), col, s);
}
float TxtW(int font, float size, const char* s) { return Font(font)->CalcTextSizeA(size, 1e9f, 0, s).x; }

void FmtLap(char* b, size_t n, double t) {
    if (t <= 0) { snprintf(b, n, "-:--.---"); return; }
    int m = (int)(t / 60); snprintf(b, n, "%d:%06.3f", m, t - m * 60);
}
const char* GearStr(int g) {
    static const char* s[] = {"R", "N", "1", "2", "3", "4", "5", "6", "7"};
    return s[std::clamp(g + 1, 0, 8)];
}

// Bosch DDU-like palette: white/grey text on black, muted status colours.
const ImU32 kBg = IM_COL32(7, 8, 10, 255), kBox = IM_COL32(22, 25, 29, 255), kLine = IM_COL32(52, 58, 64, 255);
const ImU32 kWhite = IM_COL32(232, 235, 236, 255), kGrey = IM_COL32(128, 136, 142, 255), kDim = IM_COL32(78, 84, 90, 255);
const ImU32 kGreen = IM_COL32(52, 196, 92, 255), kAmber = IM_COL32(245, 168, 28, 255), kRed = IM_COL32(226, 46, 36, 255);
const ImU32 kBlue = IM_COL32(52, 118, 236, 255), kLedOff = IM_COL32(20, 22, 25, 255);

// Live state the sim does not provide (lap delta reference, fuel, fluid temps): kept here.
struct DashState {
    std::vector<float> cur, best;      // lap time at 5 m bins of track distance
    int lastLaps = -1;
    double fuel = 62.0, fuelLapStart = 62.0, lapFuel = 0;
    double load = 0.3;                 // filtered engine load
    double lastLapTime = 0;
};
DashState gD;

void Field(ImDrawList& dl, float x0, float y0, float x1, float y1, const char* label, const char* val, ImU32 vcol, float vsize = 30, ImU32 bg = 0) {
    if (bg) dl.AddRectFilled(ImVec2(x0, y0), ImVec2(x1, y1), bg, 3);
    dl.AddRect(ImVec2(x0, y0), ImVec2(x1, y1), kLine, 3);
    Txt(dl, 0, 13, ImVec2(x0 + 5, y0 + 2), kGrey, label);
    Txt(dl, 1, vsize, ImVec2(x1 - 6, y1 - vsize - 2), vcol, val, 1.0f);
}

}  // namespace

void RenderCarDisplays(Renderer& r, const SimStatus& st, const CarParams& cp) {
    ID3D11RenderTargetView* rtv = r.DisplayRTV();
    if (!rtv) return;
    const CarTelemetry& t = st.tel;
    static double lastT = -1; const double nowT = ImGui::GetTime();   // own clock: not called every frame
    const float dt = lastT < 0 ? 0.0f : (float)std::clamp(nowT - lastT, 0.0, 0.1); lastT = nowT;
    // ---- derived live state ----
    {
        DashState& D = gD;
        const int bins = 6000;
        if (D.cur.empty()) { D.cur.assign(bins, -1.f); D.best.assign(bins, -1.f); }
        if (D.lastLaps < 0) D.lastLaps = st.laps;
        if (st.laps != D.lastLaps) {
            if (st.lastLap > 0 && std::fabs(st.lastLap - st.bestLap) < 1e-6) D.best = D.cur;
            std::fill(D.cur.begin(), D.cur.end(), -1.f);
            D.lapFuel = D.fuelLapStart - D.fuel; D.fuelLapStart = D.fuel;
            D.lastLaps = st.laps;
        }
        int b = std::clamp((int)(st.trackS / 5.0), 0, bins - 1);
        if (!st.paused && st.lapTime > 0) D.cur[b] = (float)st.lapTime;
        double ld = std::clamp(t.thrEff, 0.0, 1.0) * std::clamp(t.rpm / cp.limiterRpm, 0.0, 1.0);
        if (!st.paused) {
            D.load += (ld - D.load) * std::min(1.0, dt * 0.05);
            D.fuel = std::max(0.0, D.fuel - dt * (0.0035 + 0.048 * ld));
        }
    }
    double delta = 0; bool haveDelta = false;
    {
        int b = std::clamp((int)(st.trackS / 5.0), 0, 5999);
        if (!gD.best.empty() && gD.best[b] > 0 && st.lapTime > 0) { delta = st.lapTime - gD.best[b]; haveDelta = true; }
    }

    ImDrawList dl(ImGui::GetDrawListSharedData());
    dl._ResetForNewFrame();
    dl.PushClipRect(ImVec2(0, 0), ImVec2(1024, 512));
    dl.PushTextureID(ImGui::GetIO().Fonts->TexID);
    char buf[64], buf2[64];
    const double frac = t.rpm / cp.limiterRpm;
    const bool limiter = frac > 0.985 || t.limiter;
    const bool blink = ((int)(st.lapTime * 8) & 1) != 0;
    const char* gear = GearStr(t.gear);

    // ================= dash display (Bosch-style colour DDU), 512 x 320 =================
    {
        const float X0 = Cockpit::kDashX0, Y0 = Cockpit::kDashY0, W = Cockpit::kDashX1 - X0, H = Cockpit::kDashY1 - Y0;
        dl.PushClipRect(ImVec2(X0, Y0), ImVec2(X0 + W, Y0 + H), true);
        dl.AddRectFilled(ImVec2(X0, Y0), ImVec2(X0 + W, Y0 + H), kBg);
        // shift lights: 12 segments across the top
        for (int i = 0; i < 12; i++) {
            double on = 0.72 + 0.022 * i;
            ImU32 c = i < 4 ? kGreen : (i < 8 ? kAmber : kRed);
            if (limiter) c = blink ? kBlue : kLedOff;
            else if (frac < on) c = kLedOff;
            float x = X0 + 10 + i * 41.f;
            dl.AddRectFilled(ImVec2(x, Y0 + 6), ImVec2(x + 35, Y0 + 20), c, 2);
        }
        // --- left column: tyre pressures (bar) 2x2 with window colouring, fuel
        Txt(dl, 0, 13, ImVec2(X0 + 10, Y0 + 27), kGrey, "TYRE PRESSURE");
        for (int k = 0; k < 4; k++) {
            float x = X0 + 10 + (k & 1) * 74.f, y = Y0 + 44 + (k >> 1) * 40.f;
            double p = st.pressure[k];
            ImU32 bg = p < 1.55 ? IM_COL32(24, 52, 104, 255) : (p > 1.95 ? IM_COL32(128, 30, 24, 255) : IM_COL32(20, 84, 44, 255));
            dl.AddRectFilled(ImVec2(x, y), ImVec2(x + 68, y + 35), bg, 3);
            snprintf(buf, sizeof buf, "%.2f", p);
            Txt(dl, 1, 27, ImVec2(x + 34, y + 3), kWhite, buf, 0.5f);
        }
        snprintf(buf, sizeof buf, "%.2f", gD.lapFuel > 0.05 ? gD.lapFuel : 2.85);
        Field(dl, X0 + 10, Y0 + 130, X0 + 152, Y0 + 176, "LAP FUEL", buf, kWhite, 28);
        snprintf(buf, sizeof buf, "%.1f", gD.fuel);
        Field(dl, X0 + 10, Y0 + 182, X0 + 152, Y0 + 228, "FUEL REM", buf, gD.fuel < 8 ? kAmber : kWhite, 28);
        // --- centre: gear + speed
        Txt(dl, 0, 13, ImVec2(X0 + 256, Y0 + 27), kGrey, "GEAR", 0.5f);
        Txt(dl, 2, 118, ImVec2(X0 + 256, Y0 + 30), limiter ? kRed : kWhite, gear, 0.5f);
        snprintf(buf, sizeof buf, "%.0f", t.speed * 3.6);
        Txt(dl, 1, 50, ImVec2(X0 + 256, Y0 + 158), kWhite, buf, 0.5f);
        Txt(dl, 0, 13, ImVec2(X0 + 256, Y0 + 210), kGrey, "KM/H", 0.5f);
        // --- right column: TC / ABS (highlight while intervening), bias, temps
        {
            ImU32 bg = t.tcActive ? IM_COL32(150, 98, 12, 255) : kBox;
            snprintf(buf, sizeof buf, "%d", st.tcLevel);
            Field(dl, X0 + 360, Y0 + 27, X0 + 430, Y0 + 78, "TC", buf, kWhite, 32, bg);
            bg = t.absActive ? IM_COL32(30, 74, 150, 255) : kBox;
            snprintf(buf, sizeof buf, "%d", st.absLevel);
            Field(dl, X0 + 436, Y0 + 27, X0 + 502, Y0 + 78, "ABS", buf, kWhite, 32, bg);
            Field(dl, X0 + 360, Y0 + 84, X0 + 502, Y0 + 130, "BRAKE BIAS", "57.0", kWhite, 28);
            double water = 82 + 10 * gD.load, oil = 94 + 18 * gD.load;
            snprintf(buf, sizeof buf, "%.0f", water);
            Field(dl, X0 + 360, Y0 + 136, X0 + 430, Y0 + 182, "WATER", buf, kWhite, 26);
            snprintf(buf, sizeof buf, "%.0f", oil);
            Field(dl, X0 + 436, Y0 + 136, X0 + 502, Y0 + 182, "OIL", buf, kWhite, 26);
            double tf = 0.5 * (st.tempSurf[0] + st.tempSurf[1]), tr = 0.5 * (st.tempSurf[2] + st.tempSurf[3]);
            snprintf(buf, sizeof buf, "%.0f/%.0f", tf, tr);
            Field(dl, X0 + 360, Y0 + 188, X0 + 502, Y0 + 228, "TYRE TEMP F/R", buf, kWhite, 22);
        }
        // --- bottom row: lap, delta, last, best, lap count
        dl.AddLine(ImVec2(X0 + 8, Y0 + 236), ImVec2(X0 + W - 8, Y0 + 236), kLine, 1.0f);
        FmtLap(buf, sizeof buf, st.lapTime);
        Txt(dl, 0, 13, ImVec2(X0 + 10, Y0 + 242), kGrey, "LAP TIME");
        Txt(dl, 1, 30, ImVec2(X0 + 10, Y0 + 256), kWhite, buf);
        Txt(dl, 0, 13, ImVec2(X0 + 196, Y0 + 242), kGrey, "DELTA");
        if (haveDelta) {
            snprintf(buf, sizeof buf, "%+.2f", delta);
            Txt(dl, 1, 30, ImVec2(X0 + 196, Y0 + 256), delta <= 0 ? kGreen : kRed, buf);
            float bw = (float)std::clamp(delta / 2.0, -1.0, 1.0) * 60;
            dl.AddRectFilled(ImVec2(X0 + 250 + std::min(bw, 0.f), Y0 + 296), ImVec2(X0 + 250 + std::max(bw, 0.f), Y0 + 304), delta <= 0 ? kGreen : kRed);
        } else Txt(dl, 1, 30, ImVec2(X0 + 196, Y0 + 256), kDim, "--.--");
        dl.AddLine(ImVec2(X0 + 186, Y0 + 242), ImVec2(X0 + 186, Y0 + 312), kLine);
        dl.AddLine(ImVec2(X0 + 318, Y0 + 242), ImVec2(X0 + 318, Y0 + 312), kLine);
        FmtLap(buf, sizeof buf, st.lastLap); FmtLap(buf2, sizeof buf2, st.bestLap);
        Txt(dl, 0, 13, ImVec2(X0 + 326, Y0 + 242), kGrey, "LAST");
        Txt(dl, 0, 20, ImVec2(X0 + 502, Y0 + 240), kWhite, buf, 1.0f);
        Txt(dl, 0, 13, ImVec2(X0 + 326, Y0 + 266), kGrey, "BEST");
        Txt(dl, 0, 20, ImVec2(X0 + 502, Y0 + 264), IM_COL32(190, 120, 235, 255), buf2, 1.0f);
        snprintf(buf, sizeof buf, "%d", st.laps + 1);
        Txt(dl, 0, 13, ImVec2(X0 + 326, Y0 + 290), kGrey, "LAP");
        Txt(dl, 0, 20, ImVec2(X0 + 502, Y0 + 288), kWhite, buf, 1.0f);
        if (!st.lapValid) Txt(dl, 0, 13, ImVec2(X0 + 120, Y0 + 242), kRed, "INVALID");
        // pit-limiter style info strip when stopped / reversing
        if (t.gear <= 0) dl.AddRect(ImVec2(X0 + 196, Y0 + 30), ImVec2(X0 + 316, Y0 + 150), kAmber, 4, 0, 2.0f);
        dl.PopClipRect();
    }

    // ================= steering wheel screen, 256 x 128 =================
    {
        const float X0 = Cockpit::kWheelX0, Y0 = Cockpit::kWheelY0, W = Cockpit::kWheelX1 - X0, H = Cockpit::kWheelY1 - Y0;
        dl.PushClipRect(ImVec2(X0, Y0), ImVec2(X0 + W, Y0 + H), true);
        dl.AddRectFilled(ImVec2(X0, Y0), ImVec2(X0 + W, Y0 + H), kBg);
        for (int i = 0; i < 8; i++) {
            double on = 0.80 + 0.024 * i;
            ImU32 c = frac >= on ? (i < 3 ? kGreen : (i < 6 ? kAmber : kRed)) : kLedOff;
            if (limiter) c = blink ? kBlue : kLedOff;
            dl.AddRectFilled(ImVec2(X0 + 14 + i * 29.f, Y0 + 5), ImVec2(X0 + 37 + i * 29.f, Y0 + 15), c, 2);
        }
        Txt(dl, 2, 92, ImVec2(X0 + W * 0.5f, Y0 + 18), limiter ? kRed : kWhite, gear, 0.5f);
        snprintf(buf, sizeof buf, "%.0f", t.speed * 3.6);
        Txt(dl, 1, 34, ImVec2(X0 + 10, Y0 + 40), kWhite, buf);
        Txt(dl, 0, 13, ImVec2(X0 + 10, Y0 + 76), kGrey, "KM/H");
        if (haveDelta) { snprintf(buf, sizeof buf, "%+.2f", delta); Txt(dl, 1, 28, ImVec2(X0 + W - 8, Y0 + 40), delta <= 0 ? kGreen : kRed, buf, 1.0f); }
        else Txt(dl, 1, 28, ImVec2(X0 + W - 8, Y0 + 40), kDim, "--.--", 1.0f);
        snprintf(buf, sizeof buf, "TC %d", st.tcLevel);
        Txt(dl, 0, 17, ImVec2(X0 + 10, Y0 + 104), t.tcActive ? kAmber : kGrey, buf);
        snprintf(buf, sizeof buf, "ABS %d", st.absLevel);
        Txt(dl, 0, 17, ImVec2(X0 + W - 8, Y0 + 104), t.absActive ? kBlue : kGrey, buf, 1.0f);
        dl.PopClipRect();
    }

    // ================= switch panel cap legends: 4 x 5 cells of 64 px =================
    {
        const char* lbl[20] = {"IGN", "START", "PIT", "LIGHT", "WIPE", "RAIN", "FLASH", "HORN", "FAN", "DRINK", "RADIO", "DISP",
                               "TC +", "TC -", "ABS +", "ABS -", "MAP", "BIAS", "RESET", "EXT"};
        const int led[20] = {1, 0, 2, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 3, 0, 0, 4};
        for (int k = 0; k < 20; k++) {
            float x = Cockpit::kPanelX0 + (k % 4) * 64.f, y = Cockpit::kPanelY0 + (k / 4) * 64.f;
            dl.AddRectFilled(ImVec2(x, y), ImVec2(x + 64, y + 64), IM_COL32(10, 10, 11, 255));
            ImU32 lc = k == 19 ? IM_COL32(220, 60, 50, 255) : IM_COL32(196, 202, 206, 255);
            float w = TxtW(0, 17, lbl[k]);
            float sz = w > 52 ? 17 * 52 / w : 17;
            Txt(dl, 0, sz, ImVec2(x + 32, y + 22), lc, lbl[k], 0.5f);
            if (led[k]) {
                ImU32 c = led[k] == 1 ? kGreen : (led[k] == 2 ? (blink ? kAmber : kLedOff) : (led[k] == 3 ? kBlue : kRed));
                if (k == 8 || k == 0) c = kGreen;
                dl.AddRectFilled(ImVec2(x + 26, y + 46), ImVec2(x + 38, y + 50), c, 1);
            }
            dl.AddRect(ImVec2(x + 6, y + 6), ImVec2(x + 58, y + 58), IM_COL32(28, 30, 33, 255), 6, 0, 1.0f);
        }
    }

    ImDrawData dd;
    dd.Valid = true;
    dd.CmdLists.push_back(&dl);
    dd.CmdListsCount = 1;
    dd.TotalVtxCount = dl.VtxBuffer.Size;
    dd.TotalIdxCount = dl.IdxBuffer.Size;
    dd.DisplayPos = ImVec2(0, 0);
    // the layout is in 1024x512 units; the atlas is 2x: scale the geometry (text uses fonts baked at 2x size)
    const float S = (float)r.DisplayW() / 1024.0f;
    for (ImDrawVert& v : dl.VtxBuffer) { v.pos.x *= S; v.pos.y *= S; }
    for (ImDrawCmd& cmd : dl.CmdBuffer) { cmd.ClipRect.x *= S; cmd.ClipRect.y *= S; cmd.ClipRect.z *= S; cmd.ClipRect.w *= S; }
    dd.DisplaySize = ImVec2((float)r.DisplayW(), (float)r.DisplayH());
    dd.FramebufferScale = ImVec2(1, 1);
    ID3D11DeviceContext* ctx = r.Ctx();
    float c[4] = {0, 0, 0, 1};
    ctx->ClearRenderTargetView(rtv, c);
    ctx->OMSetRenderTargets(1, &rtv, nullptr);
    ImGui_ImplDX11_RenderDrawData(&dd);
    ctx->OMSetRenderTargets(0, nullptr, nullptr);
    r.GenerateDisplayMips();
}
