#include "ui.h"
#include "menu.h"
#include "imgui.h"
#include <cstdio>
#include <cmath>
#include "../core/ini.h"

static ImFont* gFontUi = nullptr; static ImFont* gFontBig = nullptr; static ImFont* gFontMid = nullptr;

ImFont* UiFontBig() { return gFontBig; }
ImFont* UiFontMid() { return gFontMid; }

void UiInitFonts() {
    ImGuiIO& io = ImGui::GetIO();
    const char* seg = "C:\\Windows\\Fonts\\segoeui.ttf";
    const char* segb = "C:\\Windows\\Fonts\\seguisb.ttf";
    FILE* f = fopen(seg, "rb");
    if (f) {
        fclose(f);
        gFontUi = io.Fonts->AddFontFromFileTTF(seg, 19.0f);
        FILE* g = fopen(segb, "rb");
        const char* bold = g ? segb : seg; if (g) fclose(g);
        gFontMid = io.Fonts->AddFontFromFileTTF(bold, 30.0f);
        gFontBig = io.Fonts->AddFontFromFileTTF(bold, 72.0f);
        // car display fonts (indices 3..5, used by displays.cpp on the 2x atlas): semibold, baked at ~2x their use
        static const ImWchar bigRange[] = {0x20, 0x5A, 0};   // digits, capitals, a little punctuation
        io.Fonts->AddFontFromFileTTF(bold, 40.0f);
        io.Fonts->AddFontFromFileTTF(bold, 100.0f);
        io.Fonts->AddFontFromFileTTF(bold, 200.0f, nullptr, bigRange);
    } else {
        gFontUi = io.Fonts->AddFontDefault();
    }
    ImGuiStyle& s = ImGui::GetStyle();
    ImGui::StyleColorsDark();
    s.WindowRounding = 6; s.FrameRounding = 4; s.GrabRounding = 4; s.WindowBorderSize = 0;
    s.Colors[ImGuiCol_WindowBg] = ImVec4(0.06f, 0.07f, 0.09f, 0.92f);
    s.Colors[ImGuiCol_Header] = ImVec4(0.16f, 0.30f, 0.55f, 0.6f);
    s.Colors[ImGuiCol_SliderGrab] = ImVec4(0.30f, 0.55f, 0.95f, 1);
    s.Colors[ImGuiCol_Button] = ImVec4(0.16f, 0.30f, 0.55f, 0.8f);
}

static void FmtTime(char* b, size_t n, double t) {
    if (t <= 0) { snprintf(b, n, "-:--.---"); return; }
    int m = (int)(t / 60); double s = t - m * 60;
    snprintf(b, n, "%d:%06.3f", m, s);
}

void UiDrawHud(UiContext& c, const SimStatus& st) {
    const CarTelemetry& t = st.tel;
    const ImGuiWindowFlags fl = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoInputs |
                                ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoSavedSettings;
    // transient notices (shown even with the HUD off): track limits, new personal best
    static int lastCuts = 0, lastLaps = 0; static double cutT = -100, pbT = -100, invT = -100;
    double now = ImGui::GetTime();
    if (st.cuts > lastCuts) cutT = now;
    if (st.laps > lastLaps) { if (st.newPb) pbT = now; else if (!st.lastLapValid) invT = now; }
    lastCuts = st.cuts; lastLaps = st.laps;
    static int lastFfb = 0; static double ffbOkT = -100;
    if (st.ffbState == 1 && lastFfb == 2) ffbOkT = now;
    lastFfb = st.ffbState;
    if (!c.menuOpen && (st.ffbState == 2 || now - ffbOkT < 3.0)) {
        ImGui::SetNextWindowPos(ImVec2(c.centerX + c.centerW * 0.5f, 10), ImGuiCond_Always, ImVec2(0.5f, 0.0f));
        ImGui::SetNextWindowBgAlpha(0.5f);
        ImGui::Begin("##ffbnote", nullptr, fl);
        if (st.ffbState == 2) ImGui::TextColored(ImVec4(1, 0.7f, 0.2f, 1), "FFB: wheel busy (another program has it) - retrying");
        else ImGui::TextColored(ImVec4(0.4f, 1, 0.5f, 1), "FFB active");
        ImGui::End();
    }
    const char* notice = nullptr; ImVec4 ncol(1, 0.75f, 0.2f, 1);
    if (now - cutT < 3.0) notice = "TRACK LIMITS  -  lap invalid";
    else if (now - pbT < 4.0) { notice = "NEW PERSONAL BEST"; ncol = ImVec4(0.75f, 0.45f, 1, 1); }
    else if (now - invT < 3.0) notice = "Lap not counted (invalid)";
    if (notice && !c.menuOpen) {
        ImGui::SetNextWindowPos(ImVec2(c.centerX + c.centerW * 0.5f, c.height * 0.16f), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
        ImGui::SetNextWindowBgAlpha(0.55f);
        ImGui::Begin("##notice", nullptr, fl);
        if (gFontMid) ImGui::PushFont(gFontMid);
        ImGui::TextColored(ncol, "%s", notice);
        if (gFontMid) ImGui::PopFont();
        ImGui::End();
    }
    if (c.hudOn && !c.menuOpen) {
        // bottom right of the centre screen: clear of the dash display and wheel (also when the virtual dash raises them)
        ImGui::SetNextWindowPos(ImVec2(c.centerX + c.centerW - 24, c.height - 18), ImGuiCond_Always, ImVec2(1.0f, 1.0f));
        ImGui::SetNextWindowBgAlpha(0.40f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(14, 8));
        ImGui::Begin("##hud", nullptr, fl);
        double frac = Clamp(t.rpm / 7400.0, 0.0, 1.0);
        ImVec4 col = frac > 0.97 ? ImVec4(1, 0.15f, 0.15f, 1) : (frac > 0.92 ? ImVec4(1, 0.65f, 0.1f, 1) : ImVec4(0.3f, 0.75f, 1, 1));
        ImGui::PushStyleColor(ImGuiCol_PlotHistogram, col);
        ImGui::ProgressBar((float)frac, ImVec2(380, 6), "");
        ImGui::PopStyleColor();
        if (gFontBig) { ImGui::PushFont(gFontBig); ImGui::SetWindowFontScale(0.75f); }
        char g[8]; snprintf(g, sizeof g, "%s", t.gear < 0 ? "R" : (t.gear == 0 ? "N" : std::to_string(t.gear).c_str()));
        ImGui::Text("%s", g);
        if (gFontBig) { ImGui::SetWindowFontScale(1.0f); ImGui::PopFont(); }
        ImGui::SameLine(80);
        ImGui::BeginGroup();
        if (gFontMid) ImGui::PushFont(gFontMid);
        ImGui::Text("%3.0f", t.speed * 3.6); ImGui::SameLine(); ImGui::TextColored(ImVec4(0.7f, 0.7f, 0.7f, 1), "km/h");
        if (c.hudDelta && st.haveDelta) {
            ImGui::SameLine(210);
            ImGui::TextColored(st.delta <= 0 ? ImVec4(0.35f, 1, 0.45f, 1) : ImVec4(1, 0.35f, 0.3f, 1), "%+.2f", st.delta);
        }
        if (gFontMid) ImGui::PopFont();
        char cur[32], best[32];
        FmtTime(cur, sizeof cur, st.lapTime); FmtTime(best, sizeof best, st.pbLap > 0 ? st.pbLap : st.bestLap);
        ImGui::Text("Lap %s", cur);
        if (!st.lapValid) { ImGui::SameLine(); ImGui::TextColored(ImVec4(1, 0.6f, 0.2f, 1), "INVALID"); }
        ImGui::SameLine(); ImGui::TextColored(ImVec4(0.7f, 0.7f, 0.7f, 1), "  Best %s", best);
        ImGui::TextColored(t.absActive ? ImVec4(1, 0.8f, 0.2f, 1) : ImVec4(0.6f, 0.6f, 0.6f, 1), "ABS %d", st.absLevel);
        ImGui::SameLine();
        ImGui::TextColored(t.tcActive ? ImVec4(0.3f, 1, 0.4f, 1) : ImVec4(0.6f, 0.6f, 0.6f, 1), " TC %d", st.tcLevel);
        if (st.paused) { ImGui::SameLine(); ImGui::TextColored(ImVec4(1, 1, 0, 1), "  PAUSED"); }
        ImGui::EndGroup();
        ImGui::End();
        ImGui::PopStyleVar();
    }
    // key hint: while paused (not in the menu), for the first seconds of a session, or with the dev panels open
    if (!c.menuOpen && (st.paused || now < c.hintUntil || c.showPanels)) {
        ImGui::SetNextWindowPos(ImVec2(c.centerX + 12, 12));
        ImGui::SetNextWindowBgAlpha(0.3f);
        ImGui::Begin("##hint", nullptr, fl);
        ImGui::TextColored(ImVec4(0.85f, 0.85f, 0.85f, 0.85f), "Esc menu   F5 back to grid   P pause   F1 dev panels   %.0f fps", c.fps);
        if (!st.in.haveWheel) ImGui::TextColored(ImVec4(1, 0.8f, 0.3f, 1), "No wheel: W/A/S/D or arrows, Q/E shift, or a gamepad. Esc > Controls to bind a wheel.");
        ImGui::End();
    }
}

// ------------------------------------------------------------------------------------------------
static bool SliderD(const char* label, double& v, double lo, double hi, const char* fmt = "%.3f") {
    float f = (float)v; bool ch = ImGui::SliderFloat(label, &f, (float)lo, (float)hi, fmt); if (ch) v = f; return ch;
}

static const char* DetectName(Input::Detect d) {
    switch (d) {
        case Input::Detect::Steer: return "Turn the wheel left and right";
        case Input::Detect::Throttle: return "Press the throttle fully, then release";
        case Input::Detect::Brake: return "Press the brake fully, then release";
        case Input::Detect::Clutch: return "Press the clutch fully, then release";
        default: return "Press the button";
    }
}

static void BindRow(UiContext& c, const char* label, const AxisBind* a, const ButtonBind* b, Input::Detect d, float live) {
    ImGui::PushID(label);
    ImGui::TextUnformatted(label); ImGui::SameLine(130);
    char desc[160];
    if (a) snprintf(desc, sizeof desc, a->Valid() ? "%s / %s" : "(unbound)", a->device.c_str(), a->Valid() ? kAxisNames[a->axis] : "");
    else snprintf(desc, sizeof desc, b->Valid() ? "%s / button %d" : "(unbound)", b->device.c_str(), b->button + 1);
    ImGui::TextColored(ImVec4(0.7f, 0.8f, 1, 1), "%s", desc);
    ImGui::SameLine(560);
    if (ImGui::SmallButton("Detect")) c.sim->Detect(d);
    if (live >= 0) { ImGui::SameLine(); ImGui::ProgressBar(live, ImVec2(140, 14), ""); }
    ImGui::PopID();
}

void UiDrawPanels(UiContext& c, const SimStatus& st) {
    if (!c.showPanels) return;
    AppSettings& s = *c.settings;
    bool ch = false;
    ImGui::SetNextWindowPos(ImVec2(c.centerX + 40, 40), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(900, c.height * 0.8f), ImGuiCond_FirstUseEver);
    ImGui::Begin("APEXSIM", &c.showPanels);
    ImGui::Text("Render %.0f fps (%.2f ms)   Physics %.0f Hz (%.3f ms/step)", c.fps, c.frameMs, st.loopHz, st.physMs);
    ImGui::Text("CPU render submit %.2f ms", c.cpuMs);
    ImGui::Text("GPU %.2f ms: sky %.2f  shadows %.2f  mirrors %.2f  main %.2f  post %.2f   draws %d   res %.0f%%   %s",
                c.gpu.total, c.gpu.sky, c.gpu.shadows, c.gpu.mirrors, c.gpu.main, c.gpu.post, c.drawCalls, c.resScale * 100,
                c.multiView ? "single-pass views" : "multi-pass views");
    if (!c.renderError.empty()) ImGui::TextColored(ImVec4(1, 0.4f, 0.4f, 1), "%s", c.renderError.c_str());
    if (ImGui::Button("Reset car (F5)")) c.sim->ResetCar();
    ImGui::SameLine();
    if (ImGui::Button(st.paused ? "Resume (P)" : "Pause (P)")) c.sim->SetPaused(!st.paused);
    ImGui::SameLine();
    if (ImGui::Button("Save settings")) s.Save();
    ImGui::SameLine();
    if (ImGui::Button("Reload shaders")) c.reloadShaders = true;

    if (ImGui::BeginTabBar("tabs")) {
        // ---------------- Controls ----------------
        if (ImGui::BeginTabItem("Controls")) {
            ImGui::Text("Force-feedback wheel: %s", st.haveFfb ? st.ffbDevice.c_str() : "none found");
            ImGui::SameLine(); if (ImGui::SmallButton("Rescan devices")) c.sim->Rescan();
            char buf[64]; snprintf(buf, sizeof buf, "%s", s.ctl.ffbDeviceMatch.c_str());
            if (ImGui::InputText("FFB device name contains", buf, sizeof buf)) { s.ctl.ffbDeviceMatch = buf; ch = true; }
            Input::Detect det = c.sim->Detecting();
            if (det != Input::Detect::None) ImGui::TextColored(ImVec4(1, 0.9f, 0.3f, 1), ">>> %s ...", DetectName(det));
            ImGui::Separator();
            const InputFrame& in = st.in;
            BindRow(c, "Steering", &s.ctl.steer, nullptr, Input::Detect::Steer, (float)Clamp(0.5 + in.steerDeg / s.ctl.wheelBaseRotation, 0.0, 1.0));
            BindRow(c, "Throttle", &s.ctl.throttle, nullptr, Input::Detect::Throttle, (float)in.throttle);
            BindRow(c, "Brake", &s.ctl.brake, nullptr, Input::Detect::Brake, (float)in.brake);
            BindRow(c, "Clutch", &s.ctl.clutch, nullptr, Input::Detect::Clutch, (float)in.clutch);
            BindRow(c, "Shift up", nullptr, &s.ctl.shiftUp, Input::Detect::ShiftUp, in.shiftUp ? 1.f : 0.f);
            BindRow(c, "Shift down", nullptr, &s.ctl.shiftDown, Input::Detect::ShiftDown, in.shiftDown ? 1.f : 0.f);
            BindRow(c, "Reset car", nullptr, &s.ctl.resetCar, Input::Detect::Reset, -1);
            BindRow(c, "ABS +", nullptr, &s.ctl.absUp, Input::Detect::AbsUp, -1);
            BindRow(c, "ABS -", nullptr, &s.ctl.absDown, Input::Detect::AbsDown, -1);
            BindRow(c, "TC +", nullptr, &s.ctl.tcUp, Input::Detect::TcUp, -1);
            BindRow(c, "TC -", nullptr, &s.ctl.tcDown, Input::Detect::TcDown, -1);
            ImGui::Separator();
            ch |= SliderD("Wheelbase rotation (Pit House, deg)", s.ctl.wheelBaseRotation, 180, 1440, "%.0f");
            ImGui::TextDisabled("Must equal the rotation set in your wheelbase software. The car uses %.0f deg lock-to-lock (soft lock).", c.carParams->wheelRotation);
            ch |= SliderD("Pedal deadzone", s.ctl.pedalDeadzone, 0, 0.15);
            ch |= SliderD("Brake gamma", s.ctl.brakeGamma, 0.5, 2.5, "%.2f");
            ImGui::Text("Steering %.1f deg   source: %s", in.steerDeg, in.source == 1 ? "wheel" : in.source == 2 ? "gamepad" : in.source == 3 ? "keyboard" : "-");
            if (ImGui::CollapsingHeader("Devices (live)")) {
                for (auto& d : c.sim->Devices()) {
                    ImGui::Text("%s%s", d.name.c_str(), d.ffb ? "  [FFB]" : "");
                    for (int a = 0; a < kAxes; a++) {
                        ImGui::SameLine(a == 0 ? 360.f : 0.f);
                        ImGui::ProgressBar((d.axes[a] + 32768) / 65535.f, ImVec2(46, 12), kAxisNames[a]);
                    }
                    if (!d.pressed.empty()) { ImGui::SameLine(); ImGui::Text("btn %d", d.pressed[0] + 1); }
                }
            }
            ImGui::EndTabItem();
        }
        // ---------------- FFB ----------------
        if (ImGui::BeginTabItem("Force feedback")) {
            FfbSettings& f = s.ffb;
            ch |= ImGui::Checkbox("FFB enabled", &f.enabled);
            ImGui::SameLine(); if (ImGui::Button("Test pulse (should turn RIGHT)")) c.sim->TestPulse();
            ImGui::SameLine(); if (ImGui::Button("Calibrate direction")) c.sim->Calibrate();
            static int calib = 0; if (int r = c.sim->TakeCalibResult()) calib = r;
            if (calib) { ImGui::SameLine(); ImGui::Text(calib == 99 ? "wheel didn't move - hands off and retry" : "OK (dir %d)", calib); }
            ImGui::Text("Wheel torque %.1f Nm  base %.2f  out %.2f  clip %.1f%%", st.ffb.steerNm, st.ffb.base, st.ffb.out, st.ffb.clipPct);
            ImGui::ProgressBar((float)(0.5 + 0.5 * st.ffb.out), ImVec2(-1, 10), "");
            ch |= SliderD("Gain", f.gain, 0, 1.5);
            ch |= SliderD("Torque reference (Nm = 100%)", f.refNm, 5, 80, "%.1f");
            ch |= SliderD("Road (physics torque detail)", f.road, 0, 3); ch |= SliderD("Road texture", f.roadTexture, 0, 3); ch |= SliderD("Kerbs", f.kerbs, 0, 2);
            ch |= SliderD("Tyre slip", f.slips, 0, 3);
            ch |= SliderD("ABS", f.abs, 0, 2); ch |= SliderD("Lock-ups", f.lockups, 0, 2); ch |= SliderD("Wheelspin", f.wheelspin, 0, 2);
            ch |= SliderD("Engine", f.engine, 0, 2); ch |= SliderD("Gearshift", f.gearShift, 0, 2); ch |= SliderD("Impacts", f.impacts, 0, 2);
            ImGui::Text("layers: texture %+.3f kerb %+.3f slip %+.3f abs %+.3f gear %+.3f impact %+.3f eng %+.3f", st.ffb.tex, st.ffb.kerb, st.ffb.slip, st.ffb.absFx, st.ffb.gear, st.ffb.impact, st.ffb.engine);
            ch |= SliderD("Centre boost", f.centerBoost, 0, 0.3);
            ch |= SliderD("Damper gain", f.damperGain, 0, 0.5); ch |= SliderD("Minimum damper", f.minimumDamper, 0, 1); ch |= SliderD("Dynamic damping", f.dynamicDamping, 0, 1);
            ch |= SliderD("Low-speed damping", f.lowSpeedDamping, 0, 1.5); ch |= SliderD("High-speed damping", f.hsDamping, 0, 1);
            ch |= SliderD("Soft lock", f.softLock, 0, 1.5); ch |= SliderD("Output limit", f.masterLimit, 0.1, 1);
            ImGui::Text("Direction sign: %d (MOZA R9 = -1)", f.dirSign);
            ImGui::EndTabItem();
        }
        // ---------------- Display ----------------
        if (ImGui::BeginTabItem("Display")) {
            DisplaySettings& d = s.disp;
            const char* modes[] = {"Auto", "Single screen", "Triple screens"};
            ch |= ImGui::Combo("Mode", &d.mode, modes, 3);
            ImGui::Text("%s: horizontal FOV %.1f deg, vertical %.1f deg%s", c.triple ? "Triple" : "Single", c.hfovDeg, c.vfovDeg,
                        c.triple ? "" : " (centre screen)");
            if (c.triple) ImGui::Text("Side screen angle %.1f deg", c.sideAngleDeg);
            ch |= SliderD("Screen width (cm, visible area)", d.screenWidthCm, 20, 200, "%.1f");
            ch |= SliderD("Screen height (cm)", d.screenHeightCm, 10, 120, "%.1f");
            ch |= SliderD("Eye to screen distance (cm)", d.distanceCm, 30, 250, "%.0f");
            ch |= SliderD("Bezel (cm, each)", d.bezelCm, 0, 5, "%.1f");
            ch |= SliderD("Side screen angle (0 = auto)", d.sideAngleDeg, 0, 80, "%.1f");
            ch |= SliderD("FOV scale (1 = correct)", d.fovScale, 0.7, 1.6, "%.2f");
            ImGui::Separator();
            ch |= SliderD("Seat left/right (cm)", d.seatX, -15, 15, "%.1f");
            ch |= SliderD("Seat up/down (cm)", d.seatY, -15, 15, "%.1f");
            ch |= SliderD("Seat fore/aft (cm)", d.seatZ, -20, 20, "%.1f");
            ch |= SliderD("Head motion (overall)", d.headMotion, 0, 2.5, "%.2f");
            ch |= SliderD("  lateral", d.headLat, 0, 2.5, "%.2f");
            ch |= SliderD("  longitudinal", d.headLon, 0, 2.5, "%.2f"); ch |= SliderD("  vertical", d.headVert, 0, 2.5, "%.2f");
            ch |= SliderD("Body roll / pitch visibility", d.bodyMotion, 0, 5, "%.2f");
            ch |= SliderD("Camera vibration (road, kerbs, bumps)", d.camShake, 0, 2, "%.2f");
            ch |= SliderD("View pitch (deg, - = chin down)", d.viewPitch, -15, 10, "%+.1f"); ch |= SliderD("Look to apex", d.apexLook, 0, 1, "%.2f");
            ch |= SliderD("Exposure", d.exposure, 0.3, 2.5, "%.2f");
            ch |= ImGui::Checkbox("V-sync", &d.vsync);
            if (d.vsync) { bool half = d.vsyncInterval == 2; if (ImGui::Checkbox("  at half refresh (even pacing)", &half)) { d.vsyncInterval = half ? 2 : 1; ch = true; } }
            ImGui::TextDisabled("F11 toggles fullscreen.");
            ImGui::Separator();
            ImGui::TextDisabled("Graphics");
            const char* presets[] = {"Low (GTX 1660 class)", "Medium", "High", "Ultra"};
            if (ImGui::Combo("Quality", &d.quality, presets, 4)) { ch = true; c.qualityChanged = true; }
            {
                Quality q = Quality::Preset(d.quality);
                ImGui::TextDisabled("MSAA %dx, shadows %d x %d cascades to %.0f m, mirrors %dx%d, vegetation %.0f%% to %.0f m, grass %.0f m",
                                    q.msaa, q.shadowRes, q.cascades, q.shadowDist, q.mirrorW, q.mirrorH, q.vegDensity * 100, q.vegDist, q.grassDist);
            }
            if (ImGui::Checkbox("Dynamic resolution", &d.dynRes)) { ch = true; c.qualityChanged = true; }
            if (d.dynRes) { if (SliderD("Target fps", d.dynTargetFps, 60, 240, "%.0f")) { ch = true; c.qualityChanged = true; } }
            else if (SliderD("Resolution scale", d.resScale, 0.5, 1.0, "%.2f")) { ch = true; c.qualityChanged = true; }
            const char* tods[] = {"Morning", "Midday", "Golden hour"};
            ch |= ImGui::Combo("Time of day", &d.timeOfDay, tods, 3);
            ch |= SliderD("Cloud cover", d.cloudCover, 0, 1, "%.2f");
            ch |= SliderD("Haze", d.haze, 0.3, 3, "%.2f");
            ImGui::EndTabItem();
        }
        // ---------------- Audio ----------------
        if (ImGui::BeginTabItem("Audio")) {
            AudioSettings& a = s.audio;
            ImGui::Text("Output: %s", c.audioRunning ? "default playback device" : "no audio device (silent)");
            ch |= ImGui::Checkbox("Sound enabled", &a.enabled);
            ch |= SliderD("Master", a.master, 0, 1.5, "%.2f");
            ch |= SliderD("Engine", a.engine, 0, 1.5, "%.2f");
            ch |= SliderD("Tyres (the limit cue)", a.tyres, 0, 1.5, "%.2f");
            ch |= SliderD("Ambient (road, wind, gearbox, impacts)", a.ambient, 0, 1.5, "%.2f");
            ch |= SliderD("  road roar", a.road, 0, 1.5, "%.2f"); ch |= SliderD("  wind", a.wind, 0, 1.5, "%.2f");
            ImGui::TextDisabled("Tyres: hiss -> scrub -> squeal as the slip approaches and passes the peak grip.");
            ImGui::Separator();
            ch |= AudioEqWidget(a);
            ImGui::EndTabItem();
        }
        // ---------------- Car ----------------
        if (ImGui::BeginTabItem("Car")) {
            ImGui::Text("%s", c.carParams->name.c_str());
            ch |= ImGui::SliderInt("ABS level (0 = off)", &s.absLevel, 0, 12);
            ch |= ImGui::SliderInt("TC level (0 = off)", &s.tcLevel, 0, 12);
            ch |= SliderD("Brake bias (front)", s.brakeBias, 0.45, 0.70, "%.3f");
            if (ImGui::CollapsingHeader("Physics tuning (live)")) {
                CarParams& p = *c.carParams;
                bool pc = false;
                ImGui::TextDisabled("Tyres");
                pc |= SliderD("Front mu", p.front.tyre.mu0, 1.2, 2.2); pc |= SliderD("Rear mu", p.rear.tyre.mu0, 1.2, 2.2);
                pc |= SliderD("Load sensitivity F", p.front.tyre.loadSens, 0, 0.3); pc |= SliderD("Load sensitivity R", p.rear.tyre.loadSens, 0, 0.3);
                pc |= SliderD("Peak slip angle F (deg)", p.front.tyre.peakSlipAngleDeg, 3, 12, "%.1f"); pc |= SliderD("Peak slip angle R (deg)", p.rear.tyre.peakSlipAngleDeg, 3, 12, "%.1f");
                pc |= SliderD("Curve C (fall-off)", p.front.tyre.shapeC, 1.1, 1.9); p.rear.tyre.shapeC = p.front.tyre.shapeC;
                pc |= SliderD("Curve E (peak shape)", p.front.tyre.shapeE, -2, 0.8); p.rear.tyre.shapeE = p.front.tyre.shapeE;
                pc |= SliderD("Relaxation lat (m)", p.front.tyre.relaxLat, 0.1, 1.0); p.rear.tyre.relaxLat = p.front.tyre.relaxLat;
                pc |= SliderD("Pneumatic trail (m)", p.front.tyre.pneuTrail, 0, 0.06);
                ImGui::TextDisabled("Suspension / balance");
                pc |= SliderD("Spring F (N/m)", p.front.springRate, 80000, 300000, "%.0f"); pc |= SliderD("Spring R (N/m)", p.rear.springRate, 80000, 300000, "%.0f");
                pc |= SliderD("ARB F (N/m)", p.front.arbRate, 0, 300000, "%.0f"); pc |= SliderD("ARB R (N/m)", p.rear.arbRate, 0, 300000, "%.0f");
                pc |= SliderD("Downforce ClA", p.clA, 0, 5); pc |= SliderD("Aero balance (front)", p.aeroBalance, 0.3, 0.6);
                pc |= SliderD("LSD preload (Nm)", p.lsdPreload, 0, 300, "%.0f"); pc |= SliderD("LSD power ramp", p.lsdPowerRamp, 0, 1); pc |= SliderD("LSD coast ramp", p.lsdCoastRamp, 0, 1);
                pc |= SliderD("Power scale (BoP)", p.powerScale, 0.7, 1.2);
                pc |= SliderD("Steering ratio", p.steerRatio, 8, 18, "%.1f"); pc |= SliderD("Power assist", p.powerAssist, 0, 0.9);
                pc |= SliderD("Mechanical trail (m)", p.mechTrail, 0, 0.08);
                if (pc) c.sim->SetCarParams(p);
                if (ImGui::Button("Save car.ini")) p.Save(DataDir() + "cars\\bmw_m4_gt3\\car.ini");
            }
            ImGui::EndTabItem();
        }
        // ---------------- Telemetry ----------------
        if (ImGui::BeginTabItem("Telemetry")) {
            const CarTelemetry& t = st.tel;
            static float hT[300], hLat[300], hLong[300]; static int hi = 0;
            hT[hi] = (float)t.steerTorqueNm; hLat[hi] = (float)t.latG; hLong[hi] = (float)t.longG; hi = (hi + 1) % 300;
            ImGui::Text("Speed %.1f km/h  rpm %.0f  gear %d  lat %.2f g  long %.2f g  vert %.2f g", t.speed * 3.6, t.rpm, t.gear, t.latG, t.longG, t.vertG);
            ImGui::Text("Downforce F %.0f N  R %.0f N  drag %.0f N  TC cut %.0f%%", t.downforceF, t.downforceR, t.drag, t.tcCut * 100);
            ImGui::PlotLines("Wheel torque Nm", hT, 300, hi, nullptr, -30, 30, ImVec2(0, 70));
            ImGui::PlotLines("Lateral g", hLat, 300, hi, nullptr, -2.5f, 2.5f, ImVec2(0, 70));
            ImGui::PlotLines("Long g", hLong, 300, hi, nullptr, -2.5f, 2.5f, ImVec2(0, 70));
            if (ImGui::BeginTable("wheels", 5, ImGuiTableFlags_Borders)) {
                const char* nm[4] = {"FL", "FR", "RL", "RR"};
                ImGui::TableSetupColumn(""); for (int k = 0; k < 4; k++) ImGui::TableSetupColumn(nm[k]);
                ImGui::TableHeadersRow();
                auto row = [&](const char* l, const double* v, const char* fmt) {
                    ImGui::TableNextRow(); ImGui::TableNextColumn(); ImGui::TextUnformatted(l);
                    for (int k = 0; k < 4; k++) { ImGui::TableNextColumn(); ImGui::Text(fmt, v[k]); }
                };
                row("Load N", st.fz, "%.0f"); row("Slip angle", st.slipAngle, "%.2f"); row("Slip ratio", st.slipRatio, "%.3f");
                row("Grip use (rho)", st.rho, "%.2f"); row("Travel mm", st.travelMm, "%.1f"); row("Camber", st.camber, "%.2f");
                row("Tread C", st.tempSurf, "%.0f"); row("Core C", st.tempCore, "%.0f"); row("Pressure bar", st.pressure, "%.2f");
                row("Temp grip", st.gripT, "%.3f");
                ImGui::EndTable();
            }
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }
    ImGui::End();
    if (ch) c.settingsChanged = true;
}
