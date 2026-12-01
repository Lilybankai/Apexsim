#pragma once
#include "../sim/sim.h"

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
    bool settingsChanged = false;       // UI edited settings this frame
    bool reloadShaders = false;
    std::string renderError;
};

void UiInitFonts();
void UiDrawHud(UiContext& c, const SimStatus& st);
void UiDrawPanels(UiContext& c, const SimStatus& st);
