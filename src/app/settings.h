#pragma once
#include "../platform/input.h"
#include "../ffb/ffb.h"
#include "../audio/audio.h"
#include "../sim/assist.h"

struct DisplaySettings {
    int mode = 0;               // 0 auto (triple if aspect >= 4), 1 single, 2 triple
    double screenWidthCm = 59.8, screenHeightCm = 33.6;  // one monitor's visible area (27" 16:9)
    double bezelCm = 1.0;       // one bezel edge (gap between images = 2x this)
    double distanceCm = 65;     // eye to centre screen
    double sideAngleDeg = 0;    // 0 = auto (side screens face the eye)
    double fovScale = 1.0;      // 1 = geometrically correct; >1 widens (not recommended)
    bool vsync = true;
    int vsyncInterval = 1;      // with v-sync: 1 = every refresh, 2 = every second refresh (even frame pacing, e.g. 90 fps on 180 Hz)
    int msaa = 4;
    bool fullscreen = true;
    // cm offsets of the eye point. Default = the user's own GT3 seating on the M4 build (2026-12-02):
    // 13.6 cm lower and 1 cm back from the modelled eye point; reads like a real low GT3 seat.
    double seatX = 0, seatY = -13.6, seatZ = -1;
    // door mirrors: auto-aimed for the eye point; trims (deg) on top: + yaw = outward, + pitch = up
    double mirrorYawL = 0, mirrorPitchL = 0, mirrorYawR = 0, mirrorPitchR = 0;
    // G-driven head motion (static rig: the view is the motion cue). Spring-damper head on the chassis,
    // driven by the g at the eye (src/sim/head_motion.h). Each channel 0..2.5, 1 = default strength.
    double headMotion = 1.0;    // overall (0 off)
    double headLat = 1.0;       // cornering: head sways to the outside of the corner + slight roll
    double headLon = 1.0;       // braking / acceleration: head surges forward and nods (dive) / back (squat)
    double headVert = 1.0;      // crests and compressions (Skyline, the Dipper, the Conrod hump), bumps
    // Body roll / pitch visibility: scales the chassis roll and pitch from the suspension as drawn (car
    // and view together; 1 = physical, a GT3 only rolls ~0.7 deg at 2.4 g, 0 = horizon-locked to the road)
    double bodyMotion = 2.0;
    double camShake = 0.35;     // camera vibration from the chassis (road, kerbs, bumps, shifts; 0 off, 1 = strong)
    // view direction aids: pitch the head about the eye ("lower the chin" = negative), keeping the screen
    // geometry; look-to-apex turns the head toward where the front wheels point (0 off .. 1)
    double viewPitch = 0;       // deg, -15..+10 (+ = look up)
    double apexLook = 0;        // 0..1
    double exposure = 1.0;
    // graphics
    int quality = 2;            // 0 Low, 1 Medium, 2 High, 3 Ultra
    bool dynRes = false;        // dynamic resolution (keeps the GPU under the target frame time)
    double dynTargetFps = 120;
    double resScale = 1.0;      // fixed render scale when dynRes is off
    int timeOfDay = 1;          // 0 morning, 1 midday, 2 golden hour
    double cloudCover = 0.4;
    double haze = 1.0;
    double fpsTarget = 120;     // frame-rate goal chosen in the setup (graphics preset pick + dynamic resolution target)
    // cockpit view aids (many sims offer these: at the true FOV the dash and wheel sit below a single screen)
    int virtualDash = -1;       // -1 auto (on for a single screen, off for triples), 0 off, 1 on
    double virtualDashCm = 7;   // how far the dash display + steering wheel are raised into view (cm)
    int hud = -1;               // minimal HUD (gear / speed / lap / delta): -1 auto (on single, off triple), 0 off, 1 on
    bool hudDelta = true;       // HUD shows the live delta to the best lap
    bool VirtualDashOn(bool triple) const { return virtualDash < 0 ? !triple : virtualDash == 1; }
    bool HudOn(bool triple) const { return hud < 0 ? !triple : hud == 1; }
};

struct AppSettings {
    DisplaySettings disp;
    ControlsConfig ctl;
    FfbSettings ffb;
    AudioSettings audio;
    DriveAssists assist;
    int absLevel = 4, tcLevel = 4;
    double brakeBias = 0.57;
    int setupDone = 0;          // first-run setup wizard completed (version)
    // settings profiles (src/app/profiles.h): the profile last loaded / saved, kept in apexsim.ini [app]
    std::string activeProfile;  // its file name in profiles\ ("" = none)
    int activeProfileCats = 0;  // what was applied from it (ProfileCat bits), for the "modified" marker
    void Load();
    void Save() const;
    bool loaded = false;        // an apexsim.ini existed
    bool readOnly = false;      // test runs: never write apexsim.ini
};

// All the setting keys of apexsim.ini to / from an Ini (load: missing keys keep the current values).
// Profiles reuse it so a profile file has exactly the same sections and keys as apexsim.ini.
class Ini;
void BindSettingsIni(Ini& ini, AppSettings& a, bool load);
