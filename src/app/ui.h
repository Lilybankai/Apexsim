#pragma once
#include "../sim/sim.h"
#include "../render/renderer.h"

struct UiContext {
    Sim* sim = nullptr;
    AppSettings* settings = nullptr;
    CarParams* carParams = nullptr;     // editable copy for tuning
    float centerX = 0, centerW = 0, height = 0; // centre screen rect (pixels)
    double fps = 0, frameMs = 0;
    double hfovDeg = 0, vfovDeg = 0, sideAngleDeg = 0;
    bool triple = false;
    bool audioRunning = false;          // an audio device is open
    bool showPanels = false;
    bool hudOn = true, hudDelta = true, menuOpen = false;
    double hintUntil = 12;              // ImGui time until which the key hint is shown
    bool settingsChanged = false;       // UI edited settings this frame
    bool reloadShaders = false;
    bool qualityChanged = false;        // graphics preset / resolution settings edited (renderer targets rebuilt)
    GpuTimes gpu; double cpuMs = 0; int drawCalls = 0; float resScale = 1; bool multiView = false;
    std::string renderError;
};

struct ImFont;
void UiInitFonts();
ImFont* UiFontBig();   // 72 px semibold (null if the system font is missing)
ImFont* UiFontMid();   // 30 px semibold
void UiDrawHud(UiContext& c, const SimStatus& st);
void UiDrawPanels(UiContext& c, const SimStatus& st);
