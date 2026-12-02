#include "menu.h"
#include "ui.h"
#include "imgui.h"
#include "../core/log.h"
#include "../audio/graphic_eq.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdarg>
#include <vector>

// ------------------------------------------------------------------------------------------------
DisplayInfo QueryDisplay(HWND hwnd) {
    DisplayInfo d;
    RECT rc; GetClientRect(hwnd, &rc); d.winW = rc.right - rc.left; d.winH = rc.bottom - rc.top;
    d.monitors = GetSystemMetrics(SM_CMONITORS);
    HMONITOR mon = MonitorFromWindow(hwnd, MONITOR_DEFAULTTOPRIMARY);
    MONITORINFOEXW mi{}; mi.cbSize = sizeof mi;
    if (GetMonitorInfoW(mon, &mi)) {
        d.monW = mi.rcMonitor.right - mi.rcMonitor.left; d.monH = mi.rcMonitor.bottom - mi.rcMonitor.top;
        HDC dc = CreateDCW(L"DISPLAY", mi.szDevice, nullptr, nullptr);
        if (dc) { d.monWcm = GetDeviceCaps(dc, HORZSIZE) / 10.0; d.monHcm = GetDeviceCaps(dc, VERTSIZE) / 10.0; DeleteDC(dc); }
    }
    d.spanned = d.monH > 0 && (double)d.monW / d.monH >= 4.0;
    return d;
}

// ------------------------------------------------------------------------------------------------
namespace {
bool SliderD(const char* label, double& v, double lo, double hi, const char* fmt = "%.2f") {
    float f = (float)v; bool ch = ImGui::SliderFloat(label, &f, (float)lo, (float)hi, fmt); if (ch) v = f; return ch;
}
void FmtTime(char* b, size_t n, double t) {
    if (t <= 0) { snprintf(b, n, "-:--.---"); return; }
    int m = (int)(t / 60); double s = t - m * 60;
    snprintf(b, n, "%d:%06.3f", m, s);
}
void Heading(const char* t) {
    if (ImFont* f = UiFontMid()) ImGui::PushFont(f);
    ImGui::TextUnformatted(t);
    if (UiFontMid()) ImGui::PopFont();
}
void Hint(const char* fmt, ...) {
    char b[512]; va_list ap; va_start(ap, fmt); vsnprintf(b, sizeof b, fmt, ap); va_end(ap);
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.62f, 0.66f, 0.72f, 1));
    ImGui::TextWrapped("%s", b);
    ImGui::PopStyleColor();
}
bool BigButton(const char* label, float w, float h = 44) { return ImGui::Button(label, ImVec2(w, h)); }

const char* DetectPrompt(Input::Detect d) {
    switch (d) {
        case Input::Detect::Steer: return "Turn the wheel left and right";
        case Input::Detect::Throttle: return "Press the throttle fully, then release";
        case Input::Detect::Brake: return "Press the brake fully, then release";
        case Input::Detect::Clutch: return "Press the clutch fully, then release";
        default: return "Press the button / paddle now";
    }
}
void BindRow(Sim* sim, const char* label, const AxisBind* a, const ButtonBind* b, Input::Detect d, float live, float wDesc) {
    ImGui::PushID(label);
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted(label); ImGui::SameLine(150);
    char desc[200];
    if (a) snprintf(desc, sizeof desc, a->Valid() ? "%s / %s axis" : "not bound", a->device.c_str(), a->Valid() ? kAxisNames[a->axis] : "");
    else snprintf(desc, sizeof desc, b->Valid() ? "%s / button %d" : "not bound", b->device.c_str(), b->button + 1);
    ImGui::PushStyleColor(ImGuiCol_Text, (a ? a->Valid() : b->Valid()) ? ImVec4(0.75f, 0.85f, 1, 1) : ImVec4(0.6f, 0.6f, 0.6f, 1));
    ImGui::TextUnformatted(desc);
    ImGui::PopStyleColor();
    ImGui::SameLine(150 + wDesc);
    bool busy = sim->Detecting() != Input::Detect::None;
    if (busy && sim->Detecting() == d) ImGui::TextColored(ImVec4(1, 0.85f, 0.3f, 1), "listening...");
    else { ImGui::BeginDisabled(busy); if (ImGui::Button("Detect")) sim->Detect(d); ImGui::EndDisabled(); }
    if (live >= 0) { ImGui::SameLine(150 + wDesc + 110); ImGui::ProgressBar(live, ImVec2(150, 16), ""); }
    ImGui::PopID();
}

struct AspectPreset { const char* name; double a; };
const AspectPreset kAspects[] = {{"16:9", 16.0 / 9}, {"16:10", 16.0 / 10}, {"21:9 (ultrawide)", 64.0 / 27}, {"32:9 (super ultrawide)", 32.0 / 9}, {"4:3", 4.0 / 3}};
const int kAspectN = 5;

// Window covering part of the centre screen
void PlaceWindow(const MenuContext& c, float wFrac, float hFrac, float maxW, float xAlign = 0.5f) {
    float w = std::min(c.centerW * wFrac, maxW), h = c.height * hFrac;
    float x = c.centerX + (c.centerW - w) * xAlign;
    ImGui::SetNextWindowPos(ImVec2(x, (c.height - h) * 0.5f), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(w, h), ImGuiCond_Always);
}
const ImGuiWindowFlags kMenuFlags = ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoTitleBar;

const geq::Preset* kEqPresets = geq::kPresets;
static_assert(geq::kPresetCount == kAudioEqPresets, "EQ preset count");
}  // namespace

const char* AudioEqPresetName(int i) { return i >= 0 && i < kAudioEqPresets ? kEqPresets[i].name : ""; }
void AudioEqApplyPreset(AudioSettings& a, int i) {
    if (i < 0 || i >= kAudioEqPresets) return;
    for (int b = 0; b < geq::kBands; b++) a.eq[b] = kEqPresets[i].db[b];
    a.eqPre = kEqPresets[i].pre; a.eqOn = true;
}

bool AudioEqWidget(AudioSettings& a) {
    static_assert(AudioSettings::kEqBands == geq::kBands, "EQ band count");
    static geq::GraphicEq design(48000);   // UI copy of the audio EQ: draws the exact response it will apply
    bool ch = false;
    ImGui::PushID("##eq");
    ch |= ImGui::Checkbox("Equaliser on", &a.eqOn);
    for (int i = 0; i < kAudioEqPresets; i++) {
        ImGui::SameLine();
        bool match = a.eqOn && std::fabs(a.eqPre - kEqPresets[i].pre) < 1e-6;
        for (int b = 0; b < geq::kBands && match; b++) match = std::fabs(a.eq[b] - kEqPresets[i].db[b]) < 1e-6;
        if (match) ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.25f, 0.55f, 0.95f, 1));
        if (ImGui::Button(kEqPresets[i].name)) { AudioEqApplyPreset(a, i); ch = true; }
        if (match) ImGui::PopStyleColor();
    }
    ImGui::SetNextItemWidth(320);
    ch |= SliderD("Output gain (dB)", a.eqPre, -12, 12, "%+.1f");
    for (int b = 0; b < geq::kBands; b++) a.eq[b] = Clamp(a.eq[b], -12.0, 12.0);
    design.SetTargets(a.eq);

    // layout: one column per band; the curve above shares the columns (log frequency axis)
    const float spacing = 4, avail = ImGui::GetContentRegionAvail().x, axisW = 34;
    const float colW = std::max(18.0f, std::floor((avail - axisW - spacing * (geq::kBands - 1)) / geq::kBands));
    const ImVec2 o = ImGui::GetCursorScreenPos();
    const float x0 = o.x + axisW + colW * 0.5f, x1 = x0 + (geq::kBands - 1) * (colW + spacing);
    const float curveH = 130, rangeDb = 15;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 c0(o.x + axisW - 4, o.y), c1(x1 + colW * 0.5f + 4, o.y + curveH);
    dl->AddRectFilled(c0, c1, IM_COL32(14, 18, 26, 235), 4);
    auto yOf = [&](double db) { return (float)(o.y + curveH * 0.5 - db / rangeDb * (curveH * 0.5 - 8)); };
    auto xOf = [&](double f) { return (float)(x0 + (x1 - x0) * std::log10(f / 20.0) / 3.0); };
    for (int g = -12; g <= 12; g += 6) {
        dl->AddLine(ImVec2(c0.x, yOf(g)), ImVec2(c1.x, yOf(g)), g == 0 ? IM_COL32(120, 130, 150, 150) : IM_COL32(70, 78, 95, 110));
        char lb[8]; snprintf(lb, sizeof lb, "%+d", g); if (g == 0) snprintf(lb, sizeof lb, "0");
        dl->AddText(ImVec2(o.x, yOf(g) - 7), IM_COL32(140, 150, 170, 255), lb);
    }
    const double fGrid[] = {50, 100, 200, 500, 1000, 2000, 5000, 10000};
    for (double f : fGrid) dl->AddLine(ImVec2(xOf(f), c0.y + 2), ImVec2(xOf(f), c1.y - 2), IM_COL32(70, 78, 95, 80));
    // response: the exact designed EQ (all bands interacting) plus the output gain
    const double pre = a.eqOn ? a.eqPre : 0;
    ImVec2 pts[160];
    const int np = 160;
    for (int i = 0; i < np; i++) {
        double f = 20 * std::pow(1000.0, i / (np - 1.0)) * (i == np - 1 ? 0.999 : 1.0);
        double db = (a.eqOn ? design.ResponseDb(f) : 0) + pre;
        pts[i] = ImVec2(xOf(f), std::clamp(yOf(db), c0.y + 1, c1.y - 1));
    }
    dl->PushClipRect(c0, c1, true);
    dl->AddPolyline(pts, np, a.eqOn ? IM_COL32(90, 200, 255, 255) : IM_COL32(110, 120, 135, 200), 0, 2.5f);
    for (int b = 0; b < geq::kBands; b++)
        dl->AddCircleFilled(ImVec2(xOf(geq::kCentre[b]), yOf(a.eq[b] + pre)), 3, a.eqOn ? IM_COL32(255, 200, 90, 230) : IM_COL32(130, 130, 130, 160));
    dl->PopClipRect();
    ImGui::Dummy(ImVec2(c1.x - o.x, curveH + 6));

    // sliders
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(spacing, 4));
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(2, 3));
    const float sliderH = 160;
    ImGui::SetCursorScreenPos(ImVec2(o.x + axisW, ImGui::GetCursorScreenPos().y));
    const ImVec2 rowTop = ImGui::GetCursorScreenPos();
    for (int b = 0; b < geq::kBands; b++) {
        if (b) ImGui::SameLine();
        ImGui::PushID(b);
        float v = (float)a.eq[b];
        if (ImGui::VSliderFloat("##b", ImVec2(colW, sliderH), &v, -12.0f, 12.0f, std::fabs(v) < 0.05f ? "0" : (std::fabs(v - std::round(v)) > 0.05f ? "%+.1f" : "%+.0f"))) {
            a.eq[b] = std::round(v * 2) / 2;   // 0.5 dB steps
            ch = true;
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s Hz: %+.1f dB\n(right-click: 0 dB)", geq::kLabel[b], a.eq[b]);
            if (ImGui::IsMouseClicked(ImGuiMouseButton_Right)) { a.eq[b] = 0; ch = true; }
        }
        ImGui::PopID();
    }
    // frequency labels under the columns
    const float ly = rowTop.y + sliderH + 3;
    for (int b = 0; b < geq::kBands; b++) {
        const char* lb = geq::kLabel[b];
        float tw = ImGui::CalcTextSize(lb).x;
        float cx = rowTop.x + b * (colW + spacing) + colW * 0.5f;
        dl->AddText(ImVec2(cx - tw * 0.5f, ly), IM_COL32(170, 180, 200, 255), lb);
    }
    ImGui::PopStyleVar(2);
    ImGui::SetCursorScreenPos(ImVec2(o.x, ly + ImGui::GetTextLineHeight() + 6));
    ImGui::Dummy(ImVec2(1, 1));
    ImGui::PopID();
    return ch;
}

// ------------------------------------------------------------------------------------------------
void Menu::Open(Screen s, int tab) {
    if (s == Screen::Settings || s == Screen::Controls || s == Screen::Quit || s == Screen::Profiles) back_ = screen_ == Screen::None ? Screen::None : Screen::Main;
    if (s == Screen::Profiles) { profBack_ = screen_ == Screen::Settings ? Screen::Settings : Screen::Main; pu_.mode = ProfUi::List; pu_.refreshed = false; }
    screen_ = s; tab_ = tab;
    if (s == Screen::Wizard) wizStep_ = 0;
}
void Menu::Close() { screen_ = Screen::None; }
void Menu::OnEscape() {
    if (bench_.running) return;
    switch (screen_) {
        case Screen::None: screen_ = Screen::Main; break;
        case Screen::Main: screen_ = Screen::None; break;
        case Screen::Wizard: screen_ = Screen::Main; break;
        case Screen::Profiles: if (pu_.mode != ProfUi::List) pu_.mode = ProfUi::List; else screen_ = profBack_; break;
        default: screen_ = back_ == Screen::None ? Screen::None : Screen::Main; break;
    }
}

void Menu::Draw(MenuContext& c, const SimStatus& st) {
    if (screen_ == Screen::None) return;
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(22, 18));
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(10, 8));
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(8, 5));
    switch (screen_) {
        case Screen::Main: DrawMain(c, st); break;
        case Screen::Settings: DrawSettings(c, st); break;
        case Screen::Controls:
            PlaceWindow(c, 0.86f, 0.86f, 1180);
            ImGui::SetNextWindowBgAlpha(0.94f);
            if (ImGui::Begin("##controls", nullptr, kMenuFlags)) {
                Heading("Controls");
                ImGui::Separator();
                ImGui::BeginChild("##cscroll", ImVec2(0, -56));
                DrawControls(c, st, false);
                ImGui::EndChild();
                ImGui::Separator();
                if (BigButton("Back", 160, 38)) { screen_ = back_ == Screen::None ? Screen::None : Screen::Main; }
                ImGui::SameLine(); if (ImGui::Button("Save", ImVec2(120, 38))) c.settings->Save();
            }
            ImGui::End();
            break;
        case Screen::Wizard: DrawWizard(c, st); break;
        case Screen::Quit: DrawQuit(c); break;
        case Screen::Profiles: DrawProfiles(c, st); break;
        default: break;
    }
    ImGui::PopStyleVar(3);
}

// ------------------------------------------------------------------------------------------------
void Menu::DrawMain(MenuContext& c, const SimStatus& st) {
    PlaceWindow(c, 0.42f, 0.84f, 560);
    ImGui::SetNextWindowBgAlpha(0.90f);
    if (!ImGui::Begin("##main", nullptr, kMenuFlags)) { ImGui::End(); return; }
    if (ImFont* f = UiFontBig()) { ImGui::PushFont(f); ImGui::SetWindowFontScale(0.62f); }
    ImGui::TextUnformatted("APEXSIM");
    if (UiFontBig()) { ImGui::SetWindowFontScale(1.0f); ImGui::PopFont(); }
    Hint("GT3 cockpit demo  -  %s", c.trackName.c_str());
    ImGui::Spacing();
    char last[32], best[32], pb[32];
    FmtTime(last, sizeof last, st.lastLap); FmtTime(best, sizeof best, st.bestLap); FmtTime(pb, sizeof pb, st.pbLap);
    ImGui::Text("Last %s%s   Session best %s", last, (st.laps > 0 && !st.lastLapValid) ? " (invalid)" : "", best);
    ImGui::Text("Personal best %s   Laps %d   Track-limit cuts %d", pb, st.laps, st.cuts);
    ImGui::Spacing(); ImGui::Separator(); ImGui::Spacing();
    float bw = ImGui::GetContentRegionAvail().x;
    if (BigButton(st.laps > 0 || st.lapTime > 1 ? "Drive (resume)" : "Drive", bw, 56)) Close();
    if (BigButton("Back to the grid", bw)) { c.sim->ResetCar(); Close(); }
    if (BigButton("Restart session (clears session laps)", bw)) { c.sim->RestartSession(); Close(); }
    ImGui::Spacing();
    if (BigButton("Settings", bw)) Open(Screen::Settings, 0);
    if (BigButton("Controls", bw)) Open(Screen::Controls);
    {   // the active profile in the label (one line less than a status line)
        std::string lb = "Profiles (save, load, share settings)";
        if (c.profiles && c.profiles->HaveActive())
            lb = "Profiles  -  " + c.profiles->ActiveName() + (c.profiles->Modified(*c.settings) ? "  (modified)" : "");
        if (BigButton((lb + "###profiles").c_str(), bw)) Open(Screen::Profiles);
    }
    if (BigButton("Setup wizard", bw)) Open(Screen::Wizard);
    ImGui::Spacing();
    if (BigButton("Quit to desktop", bw)) Open(Screen::Quit);
    ImGui::Spacing();
    Hint("Esc: this menu   F5: back to the grid   P: pause   F11: fullscreen   F1: developer / tuning panels");
    if (!st.in.haveWheel) Hint("No wheel in use: keyboard (W/A/S/D or arrows, Q/E shift) or an Xbox-style gamepad drives the car.");
    ImGui::End();
}

void Menu::DrawQuit(MenuContext& c) {
    PlaceWindow(c, 0.36f, 0.22f, 460);
    ImGui::SetNextWindowBgAlpha(0.95f);
    if (ImGui::Begin("##quit", nullptr, kMenuFlags)) {
        Heading("Quit APEXSIM?");
        Hint("Settings are saved automatically.");
        ImGui::Spacing();
        float bw = (ImGui::GetContentRegionAvail().x - 10) * 0.5f;
        if (BigButton("Quit", bw)) c.quit = true;
        ImGui::SameLine();
        if (BigButton("Cancel", bw)) screen_ = Screen::Main;
    }
    ImGui::End();
}

// ------------------------------------------------------------------------------------------------
// Profiles: save / load / share settings files (src/app/profiles.h)
namespace {
void CopyStr(char* dst, size_t n, const std::string& s) { snprintf(dst, n, "%s", s.c_str()); }
const ImVec4 kGood(0.4f, 1, 0.5f, 1), kWarn(1, 0.75f, 0.3f, 1), kBad(1, 0.45f, 0.4f, 1), kAccent(0.5f, 0.9f, 1, 1);
}

void Menu::ProfileStatusLine(MenuContext& c) {
    if (!c.profiles) return;
    if (!c.profiles->HaveActive()) { Hint("Profile: none (settings not saved as a profile yet)"); return; }
    bool mod = c.profiles->Modified(*c.settings);
    ImGui::TextColored(ImVec4(0.62f, 0.66f, 0.72f, 1), "Profile:"); ImGui::SameLine(0, 6);
    ImGui::TextColored(kAccent, "%s", c.profiles->ActiveName().c_str());
    if (mod) { ImGui::SameLine(0, 6); ImGui::TextColored(kWarn, "* modified since load"); }
}

void Menu::BeginLoad(MenuContext& c, const std::string& file) {
    std::string err;
    if (!c.profiles->Load(file, *c.settings, pu_.pending, pu_.pendingInfo, &pu_.rejected, &err)) {
        pu_.msg = "Cannot load " + file + ": " + err; pu_.msgErr = true; pu_.msgUntil = ImGui::GetTime() + 8; return;
    }
    const AppSettings& s = *c.settings;
    pu_.here = CurrentMachine(s, c.display.monitors, c.display.monW, c.display.monH, c.display.spanned);
    pu_.foreign = !ProfileSameMachine(pu_.here, pu_.pendingInfo.machine);
    int mask = ProfileDefaultCats(pu_.here, pu_.pendingInfo.machine, &pu_.keepStrength);
    for (int i = 0; i < PC_Count; i++) pu_.cats[i] = (mask >> i) & 1;
    pu_.mode = ProfUi::Load;
}

void Menu::DrawProfiles(MenuContext& c, const SimStatus& st) {
    (void)st;
    PlaceWindow(c, 0.86f, 0.88f, 1180);
    ImGui::SetNextWindowBgAlpha(0.94f);
    if (!ImGui::Begin("##profiles", nullptr, kMenuFlags | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse)) { ImGui::End(); return; }
    ProfileStore* ps = c.profiles;
    Heading("Profiles");
    if (!ps) { Hint("Profiles are not available."); ImGui::End(); return; }
    if (!pu_.refreshed) { ps->EnsureDir(); ps->Refresh(); pu_.refreshed = true; }
    AppSettings& s = *c.settings;
    const double now = ImGui::GetTime();
    auto Msg = [&](const std::string& m, bool err) { pu_.msg = m; pu_.msgErr = err; pu_.msgUntil = now + (err ? 10 : 8); if (err) Log("profiles: %s", m.c_str()); };
    MachineSig here = CurrentMachine(s, c.display.monitors, c.display.monW, c.display.monH, c.display.spanned);

    // file dialogs (own thread): pick up the result
    {
        std::wstring path; int r = pu_.dlg.Poll(path);
        if (r == 1 && pu_.dlgKind == 1) {
            std::string nf, err;
            if (ps->Import(path, &nf, &err)) { pu_.sel = nf; Msg("Imported " + WideToUtf8(path) + " as \"" + nf + "\". Select it and click Load.", false); }
            else Msg("Import failed: " + err, true);
        } else if (r == 1 && pu_.dlgKind == 2) {
            std::wstring w; std::string err;
            if (ps->Export(pu_.sel, L"", path, &w, &err)) { pu_.lastExport = w; Msg("Exported to " + WideToUtf8(w), false); }
            else Msg("Export failed: " + err, true);
        }
        if (r) pu_.dlgKind = 0;
    }

    ProfileStatusLine(c);
    Hint("A profile is one .ini file with all your settings. Save a few to compare set-ups; send one to a friend with \"Export for sharing\" (he imports it or drops it into his profiles folder). Loading lets you choose what to apply.");

    const std::vector<ProfileInfo>& L = ps->List();
    int selIdx = ps->Find(pu_.sel);
    const ProfileInfo* sel = selIdx >= 0 ? &L[selIdx] : nullptr;
    const float availH = ImGui::GetContentRegionAvail().y - 72;   // minus the footer
    const float panelH = std::min(availH - 110, pu_.mode == ProfUi::List ? 112.0f : (pu_.mode == ProfUi::Load ? 440.0f : 170.0f));

    // ---- the list ----
    ImGui::BeginChild("##plist", ImVec2(0, std::max(60.0f, availH - panelH - 8)), ImGuiChildFlags_Borders);
    if (L.empty()) Hint("No profiles yet. Click \"Save current as new\" below. Files dropped into the profiles folder appear here too.");
    else if (ImGui::BeginTable("##ptab", 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_ScrollY)) {
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn("Name", ImGuiTableColumnFlags_WidthStretch, 2.2f);
        ImGui::TableSetupColumn("Modified", ImGuiTableColumnFlags_WidthFixed, 150);
        ImGui::TableSetupColumn("Saved on", ImGuiTableColumnFlags_WidthStretch, 1.6f);
        ImGui::TableSetupColumn("Notes", ImGuiTableColumnFlags_WidthStretch, 3.0f);
        ImGui::TableHeadersRow();
        for (size_t i = 0; i < L.size(); i++) {
            const ProfileInfo& p = L[i];
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::PushID((int)i);
            bool isSel = (int)i == selIdx, active = ps->HaveActive() && !_stricmp(s.activeProfile.c_str(), p.file.c_str());
            char lb[160]; snprintf(lb, sizeof lb, "%s%s", p.name.c_str(), active ? "  (active)" : "");
            if (!p.valid) ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.55f, 0.55f, 0.55f, 1));
            else if (active) ImGui::PushStyleColor(ImGuiCol_Text, kAccent);
            if (ImGui::Selectable(lb, isSel, ImGuiSelectableFlags_SpanAllColumns | ImGuiSelectableFlags_AllowDoubleClick)) {
                if (pu_.mode == ProfUi::List || pu_.mode == ProfUi::Load) { pu_.sel = p.file; if (pu_.mode == ProfUi::Load) pu_.mode = ProfUi::List; }
                if (p.valid && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) BeginLoad(c, p.file);
            }
            if (!p.valid || active) ImGui::PopStyleColor();
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s\n%s", p.file.c_str(), p.valid ? p.app.c_str() : p.error.c_str());
            ImGui::TableNextColumn(); ImGui::TextUnformatted(p.modified.c_str());
            ImGui::TableNextColumn();
            if (!p.valid) ImGui::TextColored(kBad, "not a profile: %s", p.error.c_str());
            else if (ProfileSameMachine(here, p.machine)) ImGui::TextUnformatted("this PC");
            else ImGui::TextColored(kWarn, "other PC%s%s", p.machine.wheel.empty() ? "" : ": ", p.machine.wheel.c_str());
            ImGui::TableNextColumn(); ImGui::TextWrapped("%s", p.notes.c_str());
            ImGui::PopID();
        }
        ImGui::EndTable();
    }
    ImGui::EndChild();

    // ---- action panel ----
    ImGui::BeginChild("##ppanel", ImVec2(0, panelH));
    const bool busy = pu_.dlg.Running();
    switch (pu_.mode) {
    case ProfUi::List: {
        ImGui::BeginDisabled(busy);
        ImGui::BeginDisabled(!sel || !sel->valid);
        if (ImGui::Button("Load...", ImVec2(110, 34))) BeginLoad(c, sel->file);
        ImGui::EndDisabled();
        ImGui::SameLine();
        if (ImGui::Button("Save current as new...", ImVec2(0, 34))) {
            pu_.mode = ProfUi::SaveNew; CopyStr(pu_.name, sizeof pu_.name, ""); CopyStr(pu_.notes, sizeof pu_.notes, "");
        }
        ImGui::BeginDisabled(!sel);
        ImGui::SameLine(); if (ImGui::Button("Overwrite with current...", ImVec2(0, 34))) { pu_.mode = ProfUi::Overwrite; CopyStr(pu_.notes, sizeof pu_.notes, sel->notes); }
        ImGui::SameLine(); if (ImGui::Button("Rename...", ImVec2(0, 34))) { pu_.mode = ProfUi::Rename; CopyStr(pu_.name, sizeof pu_.name, sel->name); }
        ImGui::SameLine(); if (ImGui::Button("Duplicate", ImVec2(0, 34))) {
            std::string nf, err;
            if (ps->Duplicate(sel->file, &nf, &err)) { pu_.sel = nf; Msg("Duplicated as \"" + nf + "\".", false); } else Msg("Duplicate failed: " + err, true);
            sel = nullptr;
        }
        ImGui::SameLine(); if (sel && ImGui::Button("Delete...", ImVec2(0, 34))) pu_.mode = ProfUi::Delete;
        ImGui::EndDisabled();
        // sharing row
        ImGui::BeginDisabled(!sel || !sel->valid);
        if (ImGui::Button(c.profileExportDir.empty() ? "Export for sharing (to the Desktop)" : "Export for sharing", ImVec2(0, 34))) {
            std::wstring w; std::string err;
            if (ps->Export(sel->file, c.profileExportDir, L"", &w, &err)) { pu_.lastExport = w; Msg("Exported to " + WideToUtf8(w) + "  -  attach this file to an e-mail or chat.", false); }
            else Msg("Export failed: " + err, true);
        }
        ImGui::SameLine();
        if (ImGui::Button("Export to...", ImVec2(0, 34))) {
            std::string stem = sel->file.substr(0, sel->file.size() - 4); for (char& ch : stem) if (ch == ' ') ch = '_';
            pu_.dlgKind = 2; pu_.dlg.StartSave(L"Export APEXSIM profile", Utf8ToWide("APEXSIM_" + stem + ".ini"));
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        if (ImGui::Button("Import...", ImVec2(0, 34))) { pu_.dlgKind = 1; pu_.dlg.StartOpen(L"Import an APEXSIM profile (.ini)"); }
        ImGui::SameLine(); if (ImGui::Button("Open profiles folder", ImVec2(0, 34))) ps->OpenFolder();
        ImGui::SameLine(); if (ImGui::Button("Refresh", ImVec2(0, 34))) { ps->Refresh(); Msg("Profiles folder rescanned.", false); }
        ImGui::EndDisabled();
        if (busy) ImGui::TextColored(kWarn, "Choose a file in the Windows dialog...");
        else Hint("Folder: %s", WideToUtf8(ps->Dir()).c_str());
        break;
    }
    case ProfUi::SaveNew:
    case ProfUi::Overwrite:
    case ProfUi::Rename: {
        const bool saveNew = pu_.mode == ProfUi::SaveNew, ow = pu_.mode == ProfUi::Overwrite;
        if (saveNew) ImGui::TextUnformatted("Save the current settings as a new profile");
        else if (ow) ImGui::Text("Overwrite \"%s\" with the current settings?", sel ? sel->name.c_str() : "?");
        else ImGui::Text("Rename \"%s\"", sel ? sel->name.c_str() : "?");
        ImGui::SetNextItemWidth(520);
        if (!ow) ImGui::InputTextWithHint("Name", "e.g. Bathurst - soft FFB", pu_.name, sizeof pu_.name);
        if (saveNew || ow) {
            ImGui::SetNextItemWidth(-90);
            ImGui::InputTextWithHint("Notes", "what to try / what changed (optional)", pu_.notes, sizeof pu_.notes);
        }
        if (ow) Hint("Keeps the name and the created date; unknown keys from a newer APEXSIM in the file are kept.");
        bool okName = ow || pu_.name[0] != 0;
        ImGui::BeginDisabled(!okName || (!saveNew && !sel));
        if (ImGui::Button(saveNew ? "Save" : ow ? "Overwrite" : "Rename", ImVec2(140, 34))) {
            std::string nf, err;
            const std::string selFile = sel ? sel->file : std::string();   // the list is rebuilt by every file operation
            if (saveNew || ow) {
                std::string nm = saveNew ? std::string(pu_.name) : sel->name;
                if (ps->Save(nm, pu_.notes, s, here, saveNew ? "" : selFile, &nf, &err)) {
                    ps->SetActive(s, nf, kProfileAllCats, s); c.settingsChanged = true; pu_.sel = nf;
                    Msg((saveNew ? "Saved \"" : "Overwrote \"") + nm + "\" (" + nf + "). It is now the active profile.", false);
                } else Msg("Save failed: " + err, true);
            } else {
                if (ps->Rename(selFile, pu_.name, &nf, &err)) {
                    if (!_stricmp(s.activeProfile.c_str(), selFile.c_str())) { s.activeProfile = nf; c.settingsChanged = true; }
                    pu_.sel = nf; Msg("Renamed to \"" + std::string(pu_.name) + "\".", false);
                } else Msg("Rename failed: " + err, true);
            }
            pu_.mode = ProfUi::List;
        }
        ImGui::EndDisabled();
        ImGui::SameLine(); if (ImGui::Button("Cancel", ImVec2(120, 34))) pu_.mode = ProfUi::List;
        break;
    }
    case ProfUi::Delete: {
        ImGui::TextColored(kWarn, "Delete \"%s\"?", sel ? sel->name.c_str() : "?");
        Hint("This deletes %s from the profiles folder. Your current settings are not changed.", sel ? sel->file.c_str() : "");
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.65f, 0.18f, 0.16f, 1));
        ImGui::BeginDisabled(!sel);
        if (ImGui::Button("Delete", ImVec2(140, 34))) {
            std::string err, f = sel->file, nm = sel->name;
            if (ps->Delete(f, &err)) {
                if (!_stricmp(s.activeProfile.c_str(), f.c_str())) { ps->ClearActive(s); c.settingsChanged = true; }
                pu_.sel.clear(); Msg("Deleted \"" + nm + "\".", false);
            } else Msg("Delete failed: " + err, true);
            pu_.mode = ProfUi::List;
        }
        ImGui::EndDisabled();
        ImGui::PopStyleColor();
        ImGui::SameLine(); if (ImGui::Button("Cancel", ImVec2(120, 34))) pu_.mode = ProfUi::List;
        break;
    }
    case ProfUi::Load: {
        const ProfileInfo& pi = pu_.pendingInfo;
        ImGui::Text("Load \"%s\"", pi.name.c_str());
        ImGui::SameLine(); Hint("  modified %s%s%s", pi.modified.c_str(), pi.app.empty() ? "" : "  -  ", pi.app.c_str());
        if (!pi.notes.empty()) ImGui::TextWrapped("Notes: %s", pi.notes.c_str());
        if (pu_.foreign) {
            ImGui::TextColored(kWarn, "Saved on another PC%s%s%s%s.", pi.machine.wheel.empty() ? "" : " with \"", pi.machine.wheel.c_str(), pi.machine.wheel.empty() ? "" : "\"",
                               pi.machine.screens.empty() ? "" : (", " + pi.machine.screens).c_str());
            Hint("Your screen geometry and control bindings are kept by default (they belong to your rig). Tick them only if your rig matches.");
        } else ImGui::TextColored(kGood, "Saved on this PC: everything is applied by default.");
        if (pu_.rejected > 0) ImGui::TextColored(kWarn, "%d value%s in the file were unreadable or out of range: ignored or clamped to the allowed range.", pu_.rejected, pu_.rejected == 1 ? "" : "s");
        ImGui::Spacing();
        ImGui::TextUnformatted("Apply:");
        ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(4, 2));
        if (ImGui::BeginTable("##pcats", 2, ImGuiTableFlags_SizingFixedFit)) {
            ImGui::TableSetupColumn("c", ImGuiTableColumnFlags_WidthFixed, 250);
            ImGui::TableSetupColumn("d", ImGuiTableColumnFlags_WidthStretch);
            for (int i = 0; i < PC_Count; i++) {
                ImGui::TableNextRow();
                ImGui::TableNextColumn(); ImGui::Checkbox(ProfileCatName(i), &pu_.cats[i]);
                ImGui::TableNextColumn(); ImGui::AlignTextToFramePadding();
                ImGui::TextColored(ImVec4(0.55f, 0.6f, 0.66f, 1), "%s", ProfileCatDesc(i));
            }
            ImGui::EndTable();
        }
        ImGui::PopStyleVar();
        ImGui::BeginDisabled(!pu_.cats[PC_Ffb]);
        ImGui::Checkbox("Keep my own force-feedback strength (gain, torque reference, output limit)", &pu_.keepStrength);
        ImGui::EndDisabled();
        if (pu_.cats[PC_Ffb] && !pu_.keepStrength && pu_.foreign && _stricmp(pi.machine.wheel.c_str(), here.wheel.c_str()) != 0)
            ImGui::TextColored(kWarn, "Strength tuned on a different wheel: hold the rim when you start driving.");
        int mask = 0; for (int i = 0; i < PC_Count; i++) if (pu_.cats[i]) mask |= 1 << i;
        ImGui::BeginDisabled(mask == 0);
        if (ImGui::Button("Apply", ImVec2(140, 34))) {
            ProfileApply(s, pu_.pending, mask, pu_.keepStrength);
            ps->SetActive(s, pi.file, mask | (pu_.keepStrength ? kProfileKeepStrengthBit : 0), pu_.pending);
            c.settingsChanged = true;
            if (mask & ((1 << PC_Graphics) | (1 << PC_Display))) c.qualityChanged = true;
            sizeInit_ = false;   // the Display page's diagonal helper follows the new screen size
            std::string what; for (int i = 0; i < PC_Count; i++) if (mask & (1 << i)) { if (!what.empty()) what += ", "; what += ProfileCatName(i); }
            Msg("Loaded \"" + pi.name + "\": " + what + ". Applied live (no restart needed).", false);
            Log("profiles: loaded %s (cats 0x%x, keep strength %d, %d values clamped)", pi.file.c_str(), mask, (int)pu_.keepStrength, pu_.rejected);
            pu_.mode = ProfUi::List;
        }
        ImGui::EndDisabled();
        ImGui::SameLine(); if (ImGui::Button("Cancel", ImVec2(120, 34))) pu_.mode = ProfUi::List;
        ImGui::SameLine(); if (ImGui::Button("All")) for (bool& b : pu_.cats) b = true;
        ImGui::SameLine(); if (ImGui::Button("None")) for (bool& b : pu_.cats) b = false;
        ImGui::SameLine(); if (ImGui::Button("Defaults")) { int m = ProfileDefaultCats(here, pi.machine, &pu_.keepStrength); for (int i = 0; i < PC_Count; i++) pu_.cats[i] = (m >> i) & 1; }
        break;
    }
    }
    ImGui::EndChild();

    // ---- footer ----
    ImGui::Separator();
    if (BigButton("Back", 160, 38)) { pu_.mode = ProfUi::List; screen_ = profBack_; }
    if (!pu_.msg.empty() && now < pu_.msgUntil) {
        if (!pu_.lastExport.empty() && !pu_.msgErr) {
            ImGui::SameLine(); if (ImGui::Button("Show in Explorer", ImVec2(0, 38))) ProfileStore::ShowInExplorer(pu_.lastExport);
        }
        ImGui::SameLine();
        ImGui::PushStyleColor(ImGuiCol_Text, pu_.msgErr ? kBad : kGood);
        ImGui::TextWrapped("%s", pu_.msg.c_str());
        ImGui::PopStyleColor();
    }
    ImGui::End();
}

void Menu::ProfilesScript(MenuContext& c, int step) {
    if (!c.profiles) return;
    Open(Screen::Main); Open(Screen::Profiles);
    c.profiles->Refresh(); pu_.refreshed = true;
    const auto& L = c.profiles->List();
    auto pick = [&](const char* contains) { for (auto& p : L) if (p.name.find(contains) != std::string::npos) return p.file; return L.empty() ? std::string() : L[0].file; };
    pu_.msg.clear(); pu_.lastExport.clear();
    switch (step) {
        case 0: pu_.sel = pick("Soft"); break;
        case 1: pu_.sel = pick("Carl"); BeginLoad(c, pu_.sel); break;
        case 2: pu_.mode = ProfUi::SaveNew; CopyStr(pu_.name, sizeof pu_.name, "Bathurst - heavier FFB"); CopyStr(pu_.notes, sizeof pu_.notes, "gain 0.5, more kerbs: try at the Chase"); break;
        case 3: pu_.sel = pick("Soft"); pu_.mode = ProfUi::Delete; break;
        case 4: {
            pu_.sel = pick("baseline");
            std::wstring w; std::string err;
            if (c.profiles->Export(pu_.sel, c.profileExportDir, L"", &w, &err)) { pu_.lastExport = w; pu_.msg = "Exported to " + WideToUtf8(w) + "  -  attach this file to an e-mail or chat."; pu_.msgErr = false; }
            else { pu_.msg = "Export failed: " + err; pu_.msgErr = true; }
            pu_.msgUntil = ImGui::GetTime() + 60;
            break;
        }
    }
}

// ------------------------------------------------------------------------------------------------
void Menu::DisplayPage(MenuContext& c, bool wizard) {
    AppSettings& s = *c.settings; DisplaySettings& d = s.disp;
    bool ch = false;
    const DisplayInfo& di = c.display;
    if (!sizeInit_) {   // start the diagonal helper from the current size
        sizeInit_ = true;
        diagIn_ = std::sqrt(d.screenWidthCm * d.screenWidthCm + d.screenHeightCm * d.screenHeightCm) / 2.54;
        double a = d.screenWidthCm / std::max(1.0, d.screenHeightCm), best = 1e9;
        for (int i = 0; i < kAspectN; i++) if (std::fabs(kAspects[i].a - a) < best) { best = std::fabs(kAspects[i].a - a); aspectIdx_ = i; }
    }
    if (wizard) {
        ImGui::Text("Detected: %d x %d display, %d monitor%s%s", di.monW, di.monH, di.monitors, di.monitors == 1 ? "" : "s",
                    di.spanned ? "  -  one wide surface (NVIDIA Surround / AMD Eyefinity): triple screens" : "");
        if (di.monWcm > 0) Hint("The display reports %.0f x %.0f cm%s (not always accurate: measure the visible image if you can).", di.monWcm, di.monHcm, di.spanned ? " for the whole surface" : "");
    }
    const char* modes[] = {"Automatic (triple if the image is 4:1 or wider)", "Single screen", "Triple screens"};
    ch |= ImGui::Combo("Layout", &d.mode, modes, 3);
    ImGui::Spacing();
    ImGui::TextUnformatted(c.triple ? "Size of ONE of the three screens (visible image):" : "Screen size (visible image):");
    if (ImGui::RadioButton("Diagonal + aspect", sizeByDiag_)) sizeByDiag_ = true;
    ImGui::SameLine(); if (ImGui::RadioButton("Width x height (cm)", !sizeByDiag_)) sizeByDiag_ = false;
    if (sizeByDiag_) {
        bool dc = false;
        float din = (float)diagIn_;
        dc |= ImGui::SliderFloat("Diagonal (inches)", &din, 13.0f, 85.0f, "%.1f\"");
        diagIn_ = din;
        const char* an[kAspectN]; for (int i = 0; i < kAspectN; i++) an[i] = kAspects[i].name;
        dc |= ImGui::Combo("Aspect ratio", &aspectIdx_, an, kAspectN);
        if (dc) {
            double a = kAspects[aspectIdx_].a, diagCm = diagIn_ * 2.54;
            d.screenWidthCm = diagCm * a / std::sqrt(1 + a * a); d.screenHeightCm = d.screenWidthCm / a; ch = true;
        }
        Hint("= %.1f x %.1f cm", d.screenWidthCm, d.screenHeightCm);
    } else {
        ch |= SliderD("Width (cm)", d.screenWidthCm, 20, 200, "%.1f");
        ch |= SliderD("Height (cm)", d.screenHeightCm, 10, 120, "%.1f");
    }
    ch |= SliderD("Eye to screen (cm)", d.distanceCm, 30, 200, "%.0f");
    Hint("Measure from between your eyes to the %sscreen surface in your driving position.", c.triple ? "centre " : "");
    if (c.triple) {
        ch |= SliderD("Bezel (cm, each edge)", d.bezelCm, 0, 5, "%.1f");
        ch |= SliderD("Side screen angle (0 = automatic)", d.sideAngleDeg, 0, 80, "%.1f");
    }
    ImGui::Spacing();
    ImGui::TextColored(ImVec4(0.5f, 0.9f, 1, 1), "Field of view: %.1f deg horizontal, %.1f deg vertical%s", c.hfovDeg, c.vfovDeg, c.triple ? "" : "");
    if (c.triple) ImGui::TextColored(ImVec4(0.5f, 0.9f, 1, 1), "Side screens angled %.1f deg toward you", c.sideAngleDeg);
    Hint("This is the true-to-life FOV: objects appear at their real size and speed feels right. %s", wizard ? "The view behind this window updates live." : "");
    if (ImGui::TreeNode("Advanced: FOV scale")) {
        ch |= SliderD("FOV scale (1 = correct)", d.fovScale, 0.7, 1.6, "%.2f");
        Hint("Values above 1 widen the view (more visible, but slower-looking and distorted). 1.0 is recommended.");
        ImGui::TreePop();
    }
    ImGui::Separator();
    // view aids
    {
        const char* vd[] = {"Automatic (one screen: just into view; triples: off)", "Off", "On (fixed amount)"};
        int v = d.virtualDash + 1;
        if (ImGui::Combo("Virtual dash offset", &v, vd, 3)) { d.virtualDash = v - 1; ch = true; }
        if (d.virtualDash == 1) ch |= SliderD("Raise the dash display (cm)", d.virtualDashCm, 1, 25, "%.0f");
        else if (d.virtualDash < 0) Hint("Raised %.0f cm for this screen.", c.dashLiftCm);
        Hint("At the true FOV the dash display can sit below the bottom of a single screen. This raises it on a binnacle into view, as many sims do.");
        const char* hm[] = {"Automatic (on for one screen, off for triples)", "Off", "On"};
        int h = d.hud + 1;
        if (ImGui::Combo("Minimal HUD (gear, speed, lap, delta)", &h, hm, 3)) { d.hud = h - 1; ch = true; }
        ch |= ImGui::Checkbox("HUD shows the live delta to your best lap", &d.hudDelta);
    }
    if (!wizard) {
        ImGui::Separator();
        ch |= SliderD("Seat up/down (cm)", d.seatY, -15, 15, "%.1f");
        ch |= SliderD("Seat fore/aft (cm)", d.seatZ, -20, 20, "%.1f");
        ch |= SliderD("Seat left/right (cm)", d.seatX, -15, 15, "%.1f");
        ch |= SliderD("View pitch (deg, - = chin down)", d.viewPitch, -15, 10, "%+.1f");
        Hint("Tilts your view about the eye, as if lowering or raising your chin; the screen geometry stays correct. 0 = straight ahead.");
        ch |= SliderD("Look to apex (0 = off)", d.apexLook, 0, 1, "%.2f");
        Hint("The door mirrors re-aim themselves for the seat position. Fine-tune them here:");
        ch |= SliderD("Left mirror: outward (deg)", d.mirrorYawL, -10, 10, "%.1f"); ch |= SliderD("Left mirror: up (deg)", d.mirrorPitchL, -8, 8, "%.1f");
        ch |= SliderD("Right mirror: outward (deg)", d.mirrorYawR, -10, 10, "%.1f"); ch |= SliderD("Right mirror: up (deg)", d.mirrorPitchR, -8, 8, "%.1f");
        Hint("Head motion (g forces), body roll / pitch and camera vibration: Settings > Motion.");
        if (ImGui::Button(d.fullscreen ? "Switch to windowed (F11)" : "Switch to fullscreen (F11)")) c.toggleFullscreen = true;
    }
    if (ch) c.settingsChanged = true;
}

void Menu::GraphicsPage(MenuContext& c, bool wizard) {
    AppSettings& s = *c.settings; DisplaySettings& d = s.disp;
    bool ch = false;
    if (!c.gpuName.empty()) ImGui::Text("Graphics card: %s", c.gpuName.c_str());
    ImGui::TextUnformatted("Frame-rate goal:");
    const int goals[] = {60, 90, 120, 144};
    for (int g : goals) {
        ImGui::SameLine();
        char lb[16]; snprintf(lb, sizeof lb, "%d fps", g);
        bool sel = std::fabs(d.fpsTarget - g) < 0.5;
        if (sel) ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.25f, 0.55f, 0.95f, 1));
        if (ImGui::Button(lb, ImVec2(90, 0))) { d.fpsTarget = g; ch = true; if (d.dynRes) { d.dynTargetFps = g; c.qualityChanged = true; } }
        if (sel) ImGui::PopStyleColor();
    }
    Hint("Match your monitor's refresh rate if your PC can hold it. Triple 1440p screens are about 3x the work of one.");
    ImGui::Spacing();
    if (bench_.running) {
        static const char* bn[4] = {"Low", "Medium", "High", "Ultra"};
        ImGui::TextColored(ImVec4(1, 0.85f, 0.3f, 1), "Measuring... %s preset", bench_.phase >= 0 && bench_.phase < 4 ? bn[bench_.phase] : "");
        ImGui::ProgressBar((bench_.phase + std::min(1.0f, bench_.frames / 60.0f)) / 4.0f, ImVec2(-1, 14), "");
    } else if (BigButton("Run the quick GPU test (3 seconds)", 340, 38)) StartBenchmark(c);
    if (bench_.done && !bench_.running) {
        const char* nm[4] = {"Low", "Medium", "High", "Ultra"};
        if (ImGui::BeginTable("##bench", 3, ImGuiTableFlags_Borders | ImGuiTableFlags_SizingFixedFit)) {
            ImGui::TableSetupColumn("Preset"); ImGui::TableSetupColumn("GPU ms here"); ImGui::TableSetupColumn("Expected on track");
            ImGui::TableHeadersRow();
            for (int k = 0; k < 4; k++) {
                ImGui::TableNextRow();
                ImGui::TableNextColumn(); ImGui::Text("%s%s", nm[k], k == bench_.pick ? "  <- picked" : "");
                ImGui::TableNextColumn(); ImGui::Text("%.2f", bench_.med[k]);
                ImGui::TableNextColumn(); ImGui::Text("~%.0f fps", bench_.med[k] > 0 ? 1000.0 / (bench_.med[k] * 1.5) : 0.0);
            }
            ImGui::EndTable();
        }
        Hint("Picked the highest preset that should hold %.0f fps in the busiest parts of the lap. Dynamic resolution is on as a safety net.", d.fpsTarget);
    }
    ImGui::Spacing();
    const char* presets[] = {"Low (GTX 1660 class)", "Medium", "High", "Ultra"};
    if (ImGui::Combo("Quality preset", &d.quality, presets, 4)) { ch = true; c.qualityChanged = true; }
    {
        Quality q = Quality::Preset(d.quality);
        Hint("MSAA %dx, shadows %d px / %d cascades to %.0f m, mirrors %dx%d, trees %.0f%% to %.0f m, grass %.0f m", q.msaa, q.shadowRes, q.cascades, q.shadowDist,
             q.mirrorW, q.mirrorH, q.vegDensity * 100, q.vegDist, q.grassDist);
    }
    if (ImGui::Checkbox("Dynamic resolution (holds the frame-rate goal)", &d.dynRes)) { ch = true; c.qualityChanged = true; d.dynTargetFps = d.fpsTarget; }
    if (!d.dynRes) { if (SliderD("Resolution scale", d.resScale, 0.5, 1.0, "%.2f")) { ch = true; c.qualityChanged = true; } }
    else Hint("Lowers the render resolution (down to 60 %%) only when the GPU cannot hold %.0f fps.", d.dynTargetFps);
    ch |= ImGui::Checkbox("V-sync", &d.vsync);
    if (d.vsync) {
        bool half = d.vsyncInterval == 2;
        if (ImGui::Checkbox("V-sync at half the refresh rate (even frame pacing)", &half)) { d.vsyncInterval = half ? 2 : 1; ch = true; }
        Hint("Without G-SYNC / FreeSync, a frame rate below the refresh rate shows some frames for one refresh and some for two: motion judders and reads slower. Half rate (e.g. 90 fps on a 180 Hz panel) is perfectly even. Not needed with G-SYNC / FreeSync.");
    }
    if (!wizard) {
        ImGui::Separator();
        const char* tods[] = {"Morning", "Midday", "Golden hour"};
        ch |= ImGui::Combo("Time of day", &d.timeOfDay, tods, 3);
        ch |= SliderD("Cloud cover", d.cloudCover, 0, 1, "%.2f");
        ch |= SliderD("Haze", d.haze, 0.3, 3, "%.2f");
        ch |= SliderD("Exposure", d.exposure, 0.3, 2.5, "%.2f");
        Hint("Current: %.0f fps", c.fps);
    }
    if (ch) c.settingsChanged = true;
}

void Menu::WheelCheck(MenuContext& c, const SimStatus& st) {
    AppSettings& s = *c.settings;
    ImGui::TextUnformatted("Wheel rotation check");
    bool ch = SliderD("Rotation set in your wheelbase software (deg)", s.ctl.wheelBaseRotation, 180, 1440, "%.0f");
    Hint("Must equal the lock-to-lock rotation in your wheelbase software (Pit House: 720 is typical). The car uses %.0f deg with a soft stop.", c.carParams->wheelRotation);
    double r = st.in.steerDeg;
    ImGui::Text("Turn the wheel a quarter turn to the RIGHT (top of the rim at 3 o'clock): reading %+.0f deg", r);
    float frac = (float)Clamp(0.5 + r / 360.0, 0.0, 1.0);
    ImGui::ProgressBar(frac, ImVec2(360, 16), "");
    bool ok = std::fabs(r - 90) < 8;
    ImGui::SameLine(); if (ok) ImGui::TextColored(ImVec4(0.4f, 1, 0.5f, 1), "OK"); else ImGui::TextColored(ImVec4(0.7f, 0.7f, 0.7f, 1), "aim for 90");
    if (ImGui::Button("Measure (hold it at the quarter turn)")) {
        measured_ = r;
        suggestRot_ = std::fabs(r) > 20 ? std::round(s.ctl.wheelBaseRotation * 90.0 / std::fabs(r) / 10) * 10 : 0;
    }
    if (measured_ != 0) {
        ImGui::SameLine();
        if (suggestRot_ > 0 && std::fabs(suggestRot_ - s.ctl.wheelBaseRotation) > 15) {
            ImGui::Text("read %.0f deg: your base is probably set to %.0f", measured_, suggestRot_);
            ImGui::SameLine(); if (ImGui::SmallButton("Use it")) { s.ctl.wheelBaseRotation = suggestRot_; ch = true; measured_ = 0; }
        } else if (suggestRot_ > 0) ImGui::TextColored(ImVec4(0.4f, 1, 0.5f, 1), "read %.0f deg: rotation matches", measured_);
        else ImGui::TextColored(ImVec4(1, 0.7f, 0.3f, 1), "the wheel barely moved: turn it a quarter turn, then measure");
    }
    if (ch) c.settingsChanged = true;
}

void Menu::FfbPage(MenuContext& c, const SimStatus& st, bool wizard) {
    AppSettings& s = *c.settings; FfbSettings& f = s.ffb;
    bool ch = false;
    if (!st.haveFfb) {
        ImGui::TextColored(ImVec4(1, 0.75f, 0.3f, 1), "No force-feedback wheel found.");
        ImGui::SameLine(); if (ImGui::SmallButton("Rescan devices")) c.sim->Rescan();
        Hint("Plug the wheel in and switch the base on, then rescan. Without a wheel the car drives with keyboard or gamepad.");
    } else {
        ImGui::Text("Force-feedback wheel: %s", st.ffbDevice.c_str());
        ImGui::SameLine();
        if (st.ffbState == 1) ImGui::TextColored(ImVec4(0.4f, 1, 0.5f, 1), "  - force feedback active");
        else if (st.ffbState == 2) ImGui::TextColored(ImVec4(1, 0.7f, 0.2f, 1), "  - busy: another program holds the wheel, retrying every 2 s");
        else if (st.ffbState == 3) ImGui::TextColored(ImVec4(0.7f, 0.7f, 0.7f, 1), "  - shared (test mode, no force feedback)");
    }
    ch |= ImGui::Checkbox("Force feedback enabled", &f.enabled);
    ImGui::BeginDisabled(!st.haveFfb);
    if (ImGui::Button("Test pulse (the wheel should turn RIGHT)")) c.sim->TestPulse();
    ImGui::SameLine(); if (ImGui::Button("Calibrate direction (hands off the wheel)")) c.sim->Calibrate();
    ImGui::EndDisabled();
    static int calib = 0; if (int r = c.sim->TakeCalibResult()) calib = r;
    if (calib) ImGui::TextColored(calib == 99 ? ImVec4(1, 0.6f, 0.3f, 1) : ImVec4(0.4f, 1, 0.5f, 1), calib == 99 ? "The wheel did not move: take your hands off and try again." : "Direction calibrated (%+d).", calib);
    Hint("If the test pulse turns the wheel LEFT, click Calibrate direction with your hands off the rim.");
    ch |= SliderD("Strength (gain)", f.gain, 0, 1.5);
    ImGui::Text("Wheel torque %.1f Nm   output %.0f %%   clipping %.1f %%", st.ffb.steerNm, std::fabs(st.ffb.out) * 100, st.ffb.clipPct);
    if (!wizard) {
        ch |= SliderD("Torque reference (Nm = 100 %)", f.refNm, 5, 80, "%.1f");
        ImGui::SeparatorText("Effect layers (0 = off, 1 = default strength)");
        Hint("All layers are added to the steering torque and go through the same strength, limiter and smoothing, so they stay safe at any setting. Road texture is the tyres riding the surface (old patched Mountain tarmac is busier than Conrod); the others are cues for events.");
        ch |= SliderD("Road texture (tyres on the surface)", f.roadTexture, 0, 3);
        ch |= SliderD("Kerb rumble", f.kerbs, 0, 2);
        ch |= SliderD("Tyre scrub near the limit", f.slips, 0, 3);
        ch |= SliderD("ABS pulse", f.abs, 0, 2);
        ch |= SliderD("Wheel lock-up", f.lockups, 0, 2); ch |= SliderD("Wheelspin", f.wheelspin, 0, 2);
        ch |= SliderD("Gearshift kick", f.gearShift, 0, 2);
        ch |= SliderD("Impacts (walls, bump stops)", f.impacts, 0, 2);
        ch |= SliderD("Engine vibration", f.engine, 0, 2);
        ch |= SliderD("Road detail in the steering torque", f.road, 0, 3);
        if (ImGui::Button("Effect defaults")) { FfbSettings def; f.roadTexture = def.roadTexture; f.kerbs = def.kerbs; f.slips = def.slips; f.abs = def.abs; f.lockups = def.lockups; f.wheelspin = def.wheelspin; f.gearShift = def.gearShift; f.impacts = def.impacts; f.engine = def.engine; f.road = def.road; ch = true; }
        ImGui::SameLine(); if (ImGui::Button("Effects off (pure steering torque)")) { f.roadTexture = f.kerbs = f.slips = f.abs = f.lockups = f.wheelspin = f.gearShift = f.impacts = f.engine = 0; ch = true; }
        ImGui::SeparatorText("Steering feel");
        ch |= SliderD("Centre boost", f.centerBoost, 0, 0.3);
        ch |= SliderD("Damper gain", f.damperGain, 0, 0.5); ch |= SliderD("Minimum damper", f.minimumDamper, 0, 1); ch |= SliderD("Dynamic damping", f.dynamicDamping, 0, 1);
        ch |= SliderD("Low-speed damping", f.lowSpeedDamping, 0, 1.5); ch |= SliderD("High-speed damping", f.hsDamping, 0, 1);
        ch |= SliderD("Soft lock", f.softLock, 0, 1.5); ch |= SliderD("Output limit", f.masterLimit, 0.1, 1);
    }
    if (ch) c.settingsChanged = true;
}

void Menu::DrawControls(MenuContext& c, const SimStatus& st, bool compact) {
    AppSettings& s = *c.settings; ControlsConfig& k = s.ctl;
    bool ch = false;
    const InputFrame& in = st.in;
    ImGui::Text("Force-feedback wheel: %s", st.haveFfb ? st.ffbDevice.c_str() : "none found");
    ImGui::SameLine(); if (ImGui::SmallButton("Rescan devices")) c.sim->Rescan();
    Input::Detect det = c.sim->Detecting();
    if (det != Input::Detect::None) ImGui::TextColored(ImVec4(1, 0.9f, 0.3f, 1), ">>> %s ...", DetectPrompt(det));
    else Hint("Click Detect, then use the control within a few seconds. Steering is bound to the force-feedback wheel automatically.");
    const float wd = 420;
    BindRow(c.sim, "Steering", &k.steer, nullptr, Input::Detect::Steer, (float)Clamp(0.5 + in.steerDeg / std::max(1.0, k.wheelBaseRotation), 0.0, 1.0), wd);
    BindRow(c.sim, "Throttle", &k.throttle, nullptr, Input::Detect::Throttle, (float)in.throttle, wd);
    BindRow(c.sim, "Brake", &k.brake, nullptr, Input::Detect::Brake, (float)in.brake, wd);
    BindRow(c.sim, "Clutch", &k.clutch, nullptr, Input::Detect::Clutch, (float)in.clutch, wd);
    BindRow(c.sim, "Shift up", nullptr, &k.shiftUp, Input::Detect::ShiftUp, in.shiftUp ? 1.f : 0.f, wd);
    BindRow(c.sim, "Shift down", nullptr, &k.shiftDown, Input::Detect::ShiftDown, in.shiftDown ? 1.f : 0.f, wd);
    if (!compact) {
        BindRow(c.sim, "Back to grid", nullptr, &k.resetCar, Input::Detect::Reset, -1, wd);
        BindRow(c.sim, "ABS +", nullptr, &k.absUp, Input::Detect::AbsUp, -1, wd);
        BindRow(c.sim, "ABS -", nullptr, &k.absDown, Input::Detect::AbsDown, -1, wd);
        BindRow(c.sim, "TC +", nullptr, &k.tcUp, Input::Detect::TcUp, -1, wd);
        BindRow(c.sim, "TC -", nullptr, &k.tcDown, Input::Detect::TcDown, -1, wd);
    }
    if (ImGui::SmallButton("Clear the steering binding (use keyboard / gamepad)")) { k.steer = AxisBind{}; ch = true; }
    ImGui::Separator();
    ch |= SliderD("Pedal dead zone", k.pedalDeadzone, 0, 0.15, "%.3f");
    ch |= SliderD("Brake gamma (>1 = finer at the top)", k.brakeGamma, 0.5, 2.5, "%.2f");
    if (!compact) {
        ImGui::Separator();
        ImGui::TextUnformatted("Keyboard / gamepad driving aids (used whenever no wheel is bound)");
        DriveAssists& a = s.assist;
        ch |= SliderD("Speed-sensitive steering", a.steerSpeedSens, 0, 1, "%.2f");
        Hint("Limits the lock to what the front tyres can use at the current speed (0 = full lock at any speed).");
        ch |= SliderD("Counter-steer help", a.counterSteer, 0, 1, "%.2f");
        ch |= SliderD("Steering speed", a.steerSpeed, 0.5, 2, "%.2f");
        ch |= SliderD("Stick dead zone", k.padDeadzone, 0, 0.3, "%.2f");
        ch |= SliderD("Stick response curve (1 = linear)", k.padCurve, 1, 3, "%.2f");
        const char* as[] = {"Off (paddles / keys)", "On", "Automatic: on when no wheel is bound"};
        ch |= ImGui::Combo("Automatic gearbox", &a.autoShift, as, 3);
        ImGui::Text("Steering now %+.0f deg at the wheel (lock limit at this speed %.0f %%), source: %s%s", in.steerDeg, st.steerLimit * 100,
                    in.source == 1 ? "wheel" : in.source == 2 ? "gamepad" : in.source == 3 ? "keyboard" : "-", st.autoShiftOn ? ", auto gearbox" : "");
        ImGui::Separator();
        ImGui::TextUnformatted("Default bindings");
        if (ImGui::BeginTable("##keys", 3, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp)) {
            ImGui::TableSetupColumn("Action"); ImGui::TableSetupColumn("Keyboard"); ImGui::TableSetupColumn("Gamepad (Xbox layout)");
            ImGui::TableHeadersRow();
            const char* rows[][3] = {{"Steer", "A / D  or  Left / Right", "Left stick"}, {"Throttle", "W  or  Up", "Right trigger"},
                                     {"Brake", "S  or  Down", "Left trigger"}, {"Shift up", "E  or  Left Shift", "A  or  RB"},
                                     {"Shift down", "Q  or  Left Ctrl", "X  or  LB"}, {"Back to the grid", "F5", "View / Back"},
                                     {"Pause", "P", "-"}, {"Menu", "Esc", "(mouse)"}, {"Fullscreen", "F11", "-"}, {"Developer panels", "F1", "-"}};
            for (auto& r : rows) { ImGui::TableNextRow(); for (int i = 0; i < 3; i++) { ImGui::TableNextColumn(); ImGui::TextUnformatted(r[i]); } }
            ImGui::EndTable();
        }
    }
    if (ch) c.settingsChanged = true;
}

// ------------------------------------------------------------------------------------------------
void Menu::DrawSettings(MenuContext& c, const SimStatus& st) {
    PlaceWindow(c, 0.86f, 0.88f, 1180);
    ImGui::SetNextWindowBgAlpha(0.94f);
    if (!ImGui::Begin("##settings", nullptr, kMenuFlags)) { ImGui::End(); return; }
    Heading("Settings");
    AppSettings& s = *c.settings;
    bool ch = false;
    if (ImGui::BeginTabBar("##stabs")) {
        int want = tab_; tab_ = -1;
        auto T = [&](const char* name, int idx) { ImGuiTabItemFlags fl = want == idx ? ImGuiTabItemFlags_SetSelected : 0; return ImGui::BeginTabItem(name, nullptr, fl); };
        if (T("Display & FOV", 0)) { ImGui::BeginChild("##p", ImVec2(0, -56)); DisplayPage(c, false); ImGui::EndChild(); ImGui::EndTabItem(); }
        if (T("Graphics", 1)) { ImGui::BeginChild("##p", ImVec2(0, -56)); GraphicsPage(c, false); ImGui::EndChild(); ImGui::EndTabItem(); }
        if (T("Controls", 2)) { ImGui::BeginChild("##p", ImVec2(0, -56)); DrawControls(c, st, false); ImGui::Separator(); WheelCheck(c, st); ImGui::EndChild(); ImGui::EndTabItem(); }
        if (T("Force feedback", 3)) { ImGui::BeginChild("##p", ImVec2(0, -56)); FfbPage(c, st, false); ImGui::EndChild(); ImGui::EndTabItem(); }
        if (T("Car", 4)) {
            ImGui::BeginChild("##p", ImVec2(0, -56));
            ImGui::Text("%s", c.carParams->name.c_str());
            ch |= ImGui::SliderInt("ABS level (0 = off)", &s.absLevel, 0, 12);
            ch |= ImGui::SliderInt("Traction control level (0 = off)", &s.tcLevel, 0, 12);
            ch |= SliderD("Brake bias (front)", s.brakeBias, 0.45, 0.70, "%.3f");
            Hint("GT3 drivers race with ABS and TC on: they are tuned like the real Bosch systems (slip control, not grip). Physics tuning: F1 > Car.");
            ImGui::EndChild(); ImGui::EndTabItem();
        }
        if (T("Audio", 5)) {
            ImGui::BeginChild("##p", ImVec2(0, -56));
            AudioSettings& a = s.audio;
            ImGui::Text("Output: %s", c.audioRunning ? "default playback device" : "no audio device (silent; it is retried automatically)");
            ch |= ImGui::Checkbox("Sound enabled", &a.enabled);
            {   // levels in two columns
                const float half = ImGui::GetContentRegionAvail().x * 0.5f, x0 = ImGui::GetCursorPosX();
                ImGui::PushItemWidth(half - 250);
                ch |= SliderD("Master", a.master, 0, 1.5); ImGui::SameLine(x0 + half); ch |= SliderD("Engine", a.engine, 0, 1.5);
                ch |= SliderD("Tyres (the limit cue)", a.tyres, 0, 1.5); ImGui::SameLine(x0 + half); ch |= SliderD("Effects (all below)", a.ambient, 0, 1.5);
                ch |= SliderD("Road roar", a.road, 0, 1.5); ImGui::SameLine(x0 + half); ch |= SliderD("Wind", a.wind, 0, 1.5);
                ImGui::PopItemWidth();
                Hint("Effects = road roar, wind, gearbox whine, kerbs, gravel, ABS, impacts.");
            }
            ImGui::Separator();
            Heading("Equaliser");
            Hint("31 bands (1/3 octave, 20 Hz - 20 kHz), +-12 dB each, on the final mix. Changes are heard immediately; the Esc menu pauses the car (engine at idle), F1 > Audio has the same equaliser while you drive.");
            ch |= AudioEqWidget(a);
            ImGui::EndChild(); ImGui::EndTabItem();
        }
        if (T("Motion", 6)) {
            ImGui::BeginChild("##p", ImVec2(0, -56));
            DisplaySettings& d = s.disp;
            Hint("On a static rig the view is the only motion cue. The head is a damped spring on the chassis, driven by the g at your eyes: it holds an offset in a long corner or braking zone and slowly recentres. 1 = default strength, 0 = off.");
            ch |= SliderD("Head motion (overall)", d.headMotion, 0, 2.5, "%.2f");
            ch |= SliderD("Lateral: sway to the outside of a corner, slight roll", d.headLat, 0, 2.5, "%.2f");
            ch |= SliderD("Longitudinal: dive under braking, squat under power", d.headLon, 0, 2.5, "%.2f");
            ch |= SliderD("Vertical: crests, compressions, bumps", d.headVert, 0, 2.5, "%.2f");
            ImGui::Spacing();
            ch |= SliderD("Body roll / pitch visibility", d.bodyMotion, 0, 5, "%.2f");
            Hint("Scales the roll and pitch of the car body on its springs as drawn (the cockpit and the view move together, the horizon tilts). 1 = physical: a GT3 is stiff, about 0.7 deg of roll at 2.4 g and 0.3 deg of dive at 2 g, invisible at the true field of view. 0 = the view stays level with the road.");
            ImGui::Spacing();
            ch |= SliderD("Camera vibration (road, kerbs, bumps)", d.camShake, 0, 2, "%.2f");
            Hint("Physically driven: the chassis' own vibration and the buzz the suspension passes into the tub. Busier on the old Mountain surface than on Conrod; kerbs and shifts come through.");
            if (ImGui::Button("Defaults")) { DisplaySettings def; d.headMotion = def.headMotion; d.headLat = def.headLat; d.headLon = def.headLon; d.headVert = def.headVert; d.bodyMotion = def.bodyMotion; d.camShake = def.camShake; ch = true; }
            ImGui::SameLine(); if (ImGui::Button("Off (rigid camera)")) { d.headMotion = 0; d.bodyMotion = 1; d.camShake = 0; ch = true; }
            ImGui::Spacing();
            const SimStatus& t = st;
            ImGui::Text("Now: lateral %+.2f g, longitudinal %+.2f g, vertical %.2f g", t.tel.latG, t.tel.longG, t.tel.vertG);
            ImGui::EndChild(); ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }
    if (ch) c.settingsChanged = true;
    ImGui::Separator();
    if (BigButton("Back", 160, 38)) screen_ = back_ == Screen::None ? Screen::None : Screen::Main;
    ImGui::SameLine(); if (ImGui::Button("Save now", ImVec2(130, 38))) s.Save();
    ImGui::SameLine(); if (ImGui::Button("Profiles...", ImVec2(130, 38))) Open(Screen::Profiles);
    ImGui::SameLine();
    ImGui::BeginGroup(); Hint("Saved automatically when you quit (apexsim.ini next to the program)."); ProfileStatusLine(c); ImGui::EndGroup();
    ImGui::End();
}

// ------------------------------------------------------------------------------------------------
void Menu::DrawWizard(MenuContext& c, const SimStatus& st) {
    AppSettings& s = *c.settings;
    // the display step sits on the left so the live view stays visible
    bool side = wizStep_ == 1;
    if (side) PlaceWindow(c, 0.5f, 0.92f, 760, 0.0f); else PlaceWindow(c, 0.8f, 0.86f, 1100);
    ImGui::SetNextWindowBgAlpha(side ? 0.86f : 0.94f);
    if (!ImGui::Begin("##wizard", nullptr, kMenuFlags)) { ImGui::End(); return; }
    const char* titles[kWizardSteps] = {"Welcome", "Screen and field of view", "Wheel and pedals", "Force feedback and rotation", "Graphics"};
    ImGui::TextColored(ImVec4(0.55f, 0.7f, 0.9f, 1), "SETUP  %d / %d", wizStep_ + 1, kWizardSteps);
    Heading(titles[wizStep_]);
    ImGui::Separator();
    ImGui::BeginChild("##wbody", ImVec2(0, -60));
    switch (wizStep_) {
        case 0: {
            ImGui::TextWrapped("APEXSIM is a GT3 cockpit demo: one car, one mountain circuit, physics and force feedback at 1000 Hz.");
            ImGui::TextWrapped("This setup takes about two minutes: your screen (for a true-to-life field of view), your wheel and pedals, and a graphics level that holds your frame-rate goal. Everything can be changed later under Settings (Esc).");
            ImGui::Spacing();
            const DisplayInfo& di = c.display;
            ImGui::Text("Display: %d x %d, %d monitor%s", di.monW, di.monH, di.monitors, di.monitors == 1 ? "" : "s");
            ImGui::Text("Layout: %s", c.triple ? "triple screens (one wide surface)" : "single screen");
            if (!di.spanned && di.monitors >= 3) Hint("Three monitors found but not one wide surface: for triples, enable NVIDIA Surround / AMD Eyefinity so the game sees one 3-screen display.");
            ImGui::Text("Wheel: %s", st.haveFfb ? st.ffbDevice.c_str() : "no force-feedback wheel found (keyboard / gamepad)");
            if (!c.gpuName.empty()) ImGui::Text("Graphics: %s", c.gpuName.c_str());
            break;
        }
        case 1: DisplayPage(c, true); break;
        case 2: {
            if (!st.haveFfb) {
                ImGui::TextColored(ImVec4(1, 0.75f, 0.3f, 1), "No force-feedback wheel found.");
                ImGui::SameLine(); if (ImGui::SmallButton("Rescan")) c.sim->Rescan();
                Hint("You can drive with the keyboard or an Xbox-style gamepad: steering is speed-sensitive, with counter-steer help and an automatic gearbox (Settings > Controls).");
            } else ImGui::Text("Wheel found: %s  (steering bound to its X axis)", st.ffbDevice.c_str());
            ImGui::Spacing();
            ImGui::TextUnformatted("Bind your pedals and paddles:");
            DrawControls(c, st, true);
            break;
        }
        case 3: {
            if (st.in.haveWheel) { WheelCheck(c, st); ImGui::Separator(); }
            else Hint("No wheel bound: skip this step.");
            FfbPage(c, st, true);
            break;
        }
        case 4: GraphicsPage(c, true); break;
    }
    ImGui::EndChild();
    ImGui::Separator();
    ImGui::BeginDisabled(bench_.running);
    if (wizStep_ > 0) { if (ImGui::Button("< Back", ImVec2(130, 40))) wizStep_--; ImGui::SameLine(); }
    if (wizStep_ < kWizardSteps - 1) { if (ImGui::Button("Next >", ImVec2(160, 40))) wizStep_++; }
    else if (ImGui::Button("Finish and drive", ImVec2(220, 40))) {
        s.setupDone = 1; s.Save(); Log("setup wizard finished"); Close();
    }
    ImGui::SameLine(ImGui::GetContentRegionAvail().x + ImGui::GetCursorPosX() - 140);
    if (ImGui::Button("Skip setup", ImVec2(140, 40))) { s.setupDone = 1; s.Save(); Close(); }
    ImGui::EndDisabled();
    ImGui::End();
}

// ------------------------------------------------------------------------------------------------
// Quick GPU benchmark: each preset for ~0.7 s at the current view (timer lag skipped), median GPU ms.
void Menu::StartBenchmark(MenuContext& c) {
    if (!c.renderer || bench_.running) return;
    bench_ = Bench{};
    bench_.running = true; bench_.phase = -1;
    bench_.savedQuality = c.settings->disp.quality; bench_.savedDynRes = c.settings->disp.dynRes;
    Log("benchmark: start (goal %.0f fps)", c.settings->disp.fpsTarget);
}

void Menu::Frame(MenuContext& c) {
    if (!bench_.running || !c.renderer) return;
    Renderer& r = *c.renderer;
    if (bench_.phase < 0 || (bench_.frames >= 12 && (bench_.n[bench_.phase] >= 64 || bench_.frames > 90))) {
        bench_.phase++;
        bench_.frames = 0;
        if (bench_.phase >= 4) {
            // done: median per preset, pick the best that holds the goal with headroom for the busiest bush sections
            for (int k = 0; k < 4; k++) {
                std::vector<double> v(bench_.gpu[k], bench_.gpu[k] + bench_.n[k]);
                std::sort(v.begin(), v.end());
                bench_.med[k] = v.empty() ? 0 : v[v.size() / 2];
            }
            double budget = 1000.0 / std::max(30.0, c.settings->disp.fpsTarget);
            int pick = 0;
            for (int k = 0; k < 4; k++) if (bench_.med[k] > 0 && bench_.med[k] * 1.5 <= budget) pick = k;
            bench_.pick = pick; bench_.done = true; bench_.running = false;
            DisplaySettings& d = c.settings->disp;
            d.quality = pick; d.dynRes = true; d.dynTargetFps = d.fpsTarget; d.resScale = 1;
            c.qualityChanged = true; c.settingsChanged = true;
            Log("benchmark: gpu ms low %.2f medium %.2f high %.2f ultra %.2f -> preset %d (goal %.0f fps)", bench_.med[0], bench_.med[1], bench_.med[2], bench_.med[3], pick, d.fpsTarget);
            return;
        }
        Quality q = Quality::Preset(bench_.phase); q.dynRes = false; q.resScale = 1;
        r.SetQuality(q);
        return;
    }
    bench_.frames++;
    if (bench_.frames > 10 && r.GpuMs() > 0 && bench_.n[bench_.phase] < 64) bench_.gpu[bench_.phase][bench_.n[bench_.phase]++] = r.GpuMs();
}
