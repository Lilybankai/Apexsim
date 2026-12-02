#pragma once
// Player-facing menus (Dear ImGui): main / pause menu, settings, controls, and the first-run setup wizard
// (display + FOV with a live preview, wheel / pedal binding, rotation check, FFB direction, a quick GPU
// benchmark that picks the graphics preset for a chosen frame-rate goal). The F1 developer panels (ui.cpp)
// stay available separately.
#include "../sim/sim.h"
#include "../render/renderer.h"
#include "profiles.h"
#include <string>

struct DisplayInfo {
    int winW = 0, winH = 0;          // client area of the game window (pixels)
    int monitors = 0;                // monitors attached to the desktop
    int monW = 0, monH = 0;          // the monitor the window is on (pixels)
    double monWcm = 0, monHcm = 0;   // its physical size as reported by the display (EDID), 0 = unknown
    bool spanned = false;            // one very wide surface (NVIDIA Surround / AMD Eyefinity): aspect >= 4
};
DisplayInfo QueryDisplay(HWND hwnd);

// 31-band graphic equaliser panel (presets, output gain, live response curve, vertical band sliders).
// Shared by Settings > Audio and the F1 Audio panel (which does not pause the car). Returns true on change.
bool AudioEqWidget(AudioSettings& a);
// Presets: 0 Flat, 1 Deep tones (more bass), 2 Less wind / hiss, 3 Headphones
constexpr int kAudioEqPresets = 4;
const char* AudioEqPresetName(int i);
void AudioEqApplyPreset(AudioSettings& a, int i);

struct MenuContext {
    Sim* sim = nullptr;
    AppSettings* settings = nullptr;
    CarParams* carParams = nullptr;
    Renderer* renderer = nullptr;
    DisplayInfo display;
    std::string trackName, gpuName;
    bool triple = false;
    double hfovDeg = 0, vfovDeg = 0, sideAngleDeg = 0;
    float centerX = 0, centerW = 0, height = 0;   // centre screen rect (pixels)
    double dashLiftCm = 0;                       // current virtual dash offset
    bool audioRunning = false;
    double fps = 0;
    ProfileStore* profiles = nullptr;            // settings profiles (Esc > Profiles)
    std::wstring profileExportDir;               // "Export for sharing" folder ("" = the Desktop; test runs: shots\)
    // outputs (set during Draw, consumed by the main loop)
    bool settingsChanged = false, qualityChanged = false, quit = false, toggleFullscreen = false;
};

class Menu {
public:
    enum class Screen { None, Main, Settings, Controls, Wizard, Quit, Profiles };
    void Open(Screen s, int tab = 0);
    void Close();
    bool Active() const { return screen_ != Screen::None; }
    Screen Current() const { return screen_; }
    void Draw(MenuContext& c, const SimStatus& st);
    // Escape key: back / close / open the pause menu. Returns true if the menu consumed it.
    void OnEscape();
    // Wizard step (for scripted screenshots: -uishots)
    void SetWizardStep(int s) { wizStep_ = s; }
    int WizardStep() const { return wizStep_; }
    static constexpr int kWizardSteps = 5;
    bool BenchRunning() const { return bench_.running; }
    void StartBenchmark(MenuContext& c);
    // Called every frame after Renderer::End (drives the benchmark state machine).
    void Frame(MenuContext& c);
    bool pausedByMenu = false;   // the sim was paused when the menu opened (main loop resumes it on close)
    // -uishots: put the Profiles screen into a state (0 list, 1 load from another PC, 2 save new, 3 delete
    // confirm, 4 exported for sharing)
    void ProfilesScript(MenuContext& c, int step);
private:
    void DrawProfiles(MenuContext& c, const SimStatus& st);
    void ProfileStatusLine(MenuContext& c);
    void BeginLoad(MenuContext& c, const std::string& file);
    struct ProfUi {
        enum Mode { List, Load, SaveNew, Overwrite, Rename, Delete } mode = List;
        std::string sel;                       // selected file
        char name[96] = {}, notes[420] = {};
        bool cats[PC_Count] = {}; bool keepStrength = false;
        AppSettings pending; ProfileInfo pendingInfo; int rejected = 0; bool foreign = false;
        MachineSig here;
        std::string msg; bool msgErr = false; double msgUntil = 0;
        std::wstring lastExport;
        FileDialogJob dlg; int dlgKind = 0;    // 1 import, 2 export to
        bool refreshed = false;
    } pu_;
    Screen profBack_ = Screen::Main;
    void DrawMain(MenuContext& c, const SimStatus& st);
    void DrawSettings(MenuContext& c, const SimStatus& st);
    void DrawControls(MenuContext& c, const SimStatus& st, bool compact);
    void DrawWizard(MenuContext& c, const SimStatus& st);
    void DrawQuit(MenuContext& c);
    void DisplayPage(MenuContext& c, bool wizard);
    void GraphicsPage(MenuContext& c, bool wizard);
    void FfbPage(MenuContext& c, const SimStatus& st, bool wizard);
    void WheelCheck(MenuContext& c, const SimStatus& st);
    Screen screen_ = Screen::None, back_ = Screen::None;
    int tab_ = 0, wizStep_ = 0;
    // screen size helper state
    double diagIn_ = 27; int aspectIdx_ = 0; bool sizeByDiag_ = true, sizeInit_ = false;
    // wheel rotation check
    double measured_ = 0; double suggestRot_ = 0;
    // benchmark
    struct Bench {
        bool running = false, done = false;
        int phase = -1, frames = 0, savedQuality = 2; bool savedDynRes = false;
        double gpu[4][64] = {}; int n[4] = {};
        double med[4] = {}; int pick = 2;
    } bench_;
};
