#pragma once
#include "../platform/input.h"
#include "../ffb/ffb.h"
#include "../audio/audio.h"

struct DisplaySettings {
    int mode = 0;               // 0 auto (triple if aspect >= 4), 1 single, 2 triple
    double screenWidthCm = 59.8, screenHeightCm = 33.6;  // one monitor's visible area (27" 16:9)
    double bezelCm = 1.0;       // one bezel edge (gap between images = 2x this)
    double distanceCm = 65;     // eye to centre screen
    double sideAngleDeg = 0;    // 0 = auto (side screens face the eye)
    double fovScale = 1.0;      // 1 = geometrically correct; >1 widens (not recommended)
    bool vsync = true;
    int msaa = 4;
    bool fullscreen = true;
    double seatX = 0, seatY = 0, seatZ = 0; // cm offsets of the eye point
    double headMotion = 0.5;    // G-driven head movement (0 off)
    double camShake = 0.5;      // high-frequency camera vibration from road/kerbs/engine (0 off, 1 = strong)
    double exposure = 1.0;
    // graphics
    int quality = 2;            // 0 Low, 1 Medium, 2 High, 3 Ultra
    bool dynRes = false;        // dynamic resolution (keeps the GPU under the target frame time)
    double dynTargetFps = 120;
    double resScale = 1.0;      // fixed render scale when dynRes is off
    int timeOfDay = 1;          // 0 morning, 1 midday, 2 golden hour
    double cloudCover = 0.4;
    double haze = 1.0;
};

struct AppSettings {
    DisplaySettings disp;
    ControlsConfig ctl;
    FfbSettings ffb;
    AudioSettings audio;
    int absLevel = 4, tcLevel = 4;
    double brakeBias = 0.57;
    void Load();
    void Save() const;
};
