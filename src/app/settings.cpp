#include "settings.h"
#include "../core/ini.h"
#include "../core/mathx.h"
#include <cmath>
#include <cstdio>

static void BindAxis(Ini& ini, const char* name, AxisBind& b, bool load) {
    std::string s = std::string("bind.") + name;
    if (load) b.device = ini.GetS(s, "device", b.device); else ini.SetS(s, "device", b.device);
    ini.Bind(s, "axis", b.axis, load); ini.Bind(s, "rest", b.rest, load); ini.Bind(s, "full", b.full, load);
}
static void BindBtn(Ini& ini, const char* name, ButtonBind& b, bool load) {
    std::string s = std::string("bind.") + name;
    if (load) b.device = ini.GetS(s, "device", b.device); else ini.SetS(s, "device", b.device);
    ini.Bind(s, "button", b.button, load);
}

static void BindAll(Ini& ini, AppSettings& a, bool load) {
    auto& d = a.disp; const char* s = "display";
    ini.Bind(s, "mode", d.mode, load); ini.Bind(s, "screenWidthCm", d.screenWidthCm, load); ini.Bind(s, "screenHeightCm", d.screenHeightCm, load);
    ini.Bind(s, "bezelCm", d.bezelCm, load); ini.Bind(s, "distanceCm", d.distanceCm, load); ini.Bind(s, "sideAngleDeg", d.sideAngleDeg, load);
    ini.Bind(s, "fovScale", d.fovScale, load); ini.Bind(s, "vsync", d.vsync, load); ini.Bind(s, "vsyncInterval", d.vsyncInterval, load); ini.Bind(s, "msaa", d.msaa, load);
    ini.Bind(s, "fullscreen", d.fullscreen, load);
    ini.Bind(s, "seatX", d.seatX, load); ini.Bind(s, "seatY", d.seatY, load); ini.Bind(s, "seatZ", d.seatZ, load);
    ini.Bind(s, "mirrorYawL", d.mirrorYawL, load); ini.Bind(s, "mirrorPitchL", d.mirrorPitchL, load);
    ini.Bind(s, "mirrorYawR", d.mirrorYawR, load); ini.Bind(s, "mirrorPitchR", d.mirrorPitchR, load);
    // "headOverall" (not the old "headMotion" key: that scaled a much weaker model, 0.5 = its default)
    ini.Bind(s, "headOverall", d.headMotion, load); ini.Bind(s, "exposure", d.exposure, load);
    ini.Bind(s, "headLat", d.headLat, load); ini.Bind(s, "headLon", d.headLon, load); ini.Bind(s, "headVert", d.headVert, load);
    ini.Bind(s, "bodyMotion", d.bodyMotion, load);
    ini.Bind(s, "camShake", d.camShake, load);
    ini.Bind(s, "viewPitch", d.viewPitch, load); ini.Bind(s, "apexLook", d.apexLook, load);
    if (load) { d.viewPitch = Clamp(std::isfinite(d.viewPitch) ? d.viewPitch : 0.0, -15.0, 10.0); d.apexLook = Clamp(std::isfinite(d.apexLook) ? d.apexLook : 0.0, 0.0, 1.0); }
    ini.Bind(s, "quality", d.quality, load); ini.Bind(s, "dynRes", d.dynRes, load); ini.Bind(s, "dynTargetFps", d.dynTargetFps, load);
    ini.Bind(s, "resScale", d.resScale, load); ini.Bind(s, "timeOfDay", d.timeOfDay, load);
    ini.Bind(s, "cloudCover", d.cloudCover, load); ini.Bind(s, "haze", d.haze, load);
    ini.Bind(s, "fpsTarget", d.fpsTarget, load);
    ini.Bind(s, "virtualDash", d.virtualDash, load); ini.Bind(s, "virtualDashCm", d.virtualDashCm, load);
    ini.Bind(s, "hud", d.hud, load); ini.Bind(s, "hudDelta", d.hudDelta, load);

    auto& as = a.assist; s = "assists";
    ini.Bind(s, "steerSpeedSens", as.steerSpeedSens, load); ini.Bind(s, "counterSteer", as.counterSteer, load);
    ini.Bind(s, "steerSpeed", as.steerSpeed, load); ini.Bind(s, "autoShift", as.autoShift, load);

    auto& au = a.audio; s = "audio";
    ini.Bind(s, "master", au.master, load); ini.Bind(s, "engine", au.engine, load);
    ini.Bind(s, "tyres", au.tyres, load); ini.Bind(s, "ambient", au.ambient, load); ini.Bind(s, "enabled", au.enabled, load);
    ini.Bind(s, "road", au.road, load); ini.Bind(s, "wind", au.wind, load);
    s = "audio.eq";   // band01 = 20 Hz ... band31 = 20 kHz (ISO 1/3-octave centres), dB
    ini.Bind(s, "on", au.eqOn, load); ini.Bind(s, "preamp", au.eqPre, load);
    for (int b = 0; b < AudioSettings::kEqBands; b++) {
        char k[16]; snprintf(k, sizeof k, "band%02d", b + 1);
        ini.Bind(s, k, au.eq[b], load);
        if (load) au.eq[b] = Clamp(std::isfinite(au.eq[b]) ? au.eq[b] : 0.0, -12.0, 12.0);
    }
    if (load) au.eqPre = Clamp(std::isfinite(au.eqPre) ? au.eqPre : 0.0, -12.0, 12.0);

    auto& c = a.ctl; s = "controls";
    ini.Bind(s, "wheelBaseRotation", c.wheelBaseRotation, load); ini.Bind(s, "pedalDeadzone", c.pedalDeadzone, load);
    ini.Bind(s, "brakeGamma", c.brakeGamma, load);
    ini.Bind(s, "padDeadzone", c.padDeadzone, load); ini.Bind(s, "padCurve", c.padCurve, load);
    if (load) c.ffbDeviceMatch = ini.GetS(s, "ffbDeviceMatch", c.ffbDeviceMatch); else ini.SetS(s, "ffbDeviceMatch", c.ffbDeviceMatch);
    BindAxis(ini, "steer", c.steer, load); BindAxis(ini, "throttle", c.throttle, load);
    BindAxis(ini, "brake", c.brake, load); BindAxis(ini, "clutch", c.clutch, load);
    BindBtn(ini, "shiftUp", c.shiftUp, load); BindBtn(ini, "shiftDown", c.shiftDown, load); BindBtn(ini, "reset", c.resetCar, load);
    BindBtn(ini, "absUp", c.absUp, load); BindBtn(ini, "absDown", c.absDown, load);
    BindBtn(ini, "tcUp", c.tcUp, load); BindBtn(ini, "tcDown", c.tcDown, load);

    auto& f = a.ffb; s = "ffb";
    ini.Bind(s, "gain", f.gain, load); ini.Bind(s, "refNm", f.refNm, load); ini.Bind(s, "road", f.road, load);
    ini.Bind(s, "kerbs", f.kerbs, load); ini.Bind(s, "slips", f.slips, load); ini.Bind(s, "abs", f.abs, load);
    ini.Bind(s, "lockups", f.lockups, load); ini.Bind(s, "wheelspin", f.wheelspin, load); ini.Bind(s, "engine", f.engine, load);
    ini.Bind(s, "roadTexture", f.roadTexture, load); ini.Bind(s, "gearShift", f.gearShift, load); ini.Bind(s, "impacts", f.impacts, load);
    ini.Bind(s, "centerBoost", f.centerBoost, load);
    ini.Bind(s, "minimumDamper", f.minimumDamper, load); ini.Bind(s, "damperGain", f.damperGain, load); ini.Bind(s, "dynamicDamping", f.dynamicDamping, load);
    ini.Bind(s, "lowSpeedDamping", f.lowSpeedDamping, load); ini.Bind(s, "hsDamping", f.hsDamping, load);
    ini.Bind(s, "softLock", f.softLock, load); ini.Bind(s, "masterLimit", f.masterLimit, load);
    ini.Bind(s, "dirSign", f.dirSign, load); ini.Bind(s, "enabled", f.enabled, load);

    s = "car";
    ini.Bind(s, "absLevel", a.absLevel, load); ini.Bind(s, "tcLevel", a.tcLevel, load); ini.Bind(s, "brakeBias", a.brakeBias, load);
    ini.Bind("app", "setupDone", a.setupDone, load);
}

void BindSettingsIni(Ini& ini, AppSettings& a, bool load) { BindAll(ini, a, load); }

// apexsim.ini only (never in a profile file): the active profile
static void BindProfileState(Ini& ini, AppSettings& a, bool load) {
    if (load) a.activeProfile = ini.GetS("app", "activeProfile", a.activeProfile); else ini.SetS("app", "activeProfile", a.activeProfile);
    ini.Bind("app", "activeProfileCats", a.activeProfileCats, load);
}

void AppSettings::Load() { Ini ini; if (ini.Load(UserDir() + "apexsim.ini")) { BindAll(ini, *this, true); BindProfileState(ini, *this, true); loaded = true; } }
void AppSettings::Save() const {
    if (readOnly) return;
    Ini ini; BindAll(ini, const_cast<AppSettings&>(*this), false); BindProfileState(ini, const_cast<AppSettings&>(*this), false);
    ini.Save(UserDir() + "apexsim.ini");
}
