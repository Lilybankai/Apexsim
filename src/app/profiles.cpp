#include "profiles.h"
#include "../core/ini.h"
#include "../core/log.h"
#include "../core/mathx.h"
#include <windows.h>
#include <shellapi.h>
#include <shlobj.h>
#include <shobjidl.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <thread>

#ifndef APEXSIM_COMMIT
#define APEXSIM_COMMIT "dev"
#endif

namespace {
constexpr size_t kMaxFileBytes = 256 * 1024;   // a profile is ~6 KB; anything this big is not one
constexpr size_t kMaxName = 64, kMaxNotes = 400, kMaxDevice = 128;

const char* const kCatNames[PC_Count] = {"Force feedback", "Audio & EQ", "Motion & camera", "Car & assists", "Graphics & HUD",
                                         "Display & seat", "Controls & wheel hardware"};
const char* const kCatDescs[PC_Count] = {
    "strength, effect layers, damping, soft lock",
    "volume levels, 31-band equaliser",
    "head motion, body roll / pitch, camera vibration, view pitch, look to apex",
    "ABS / TC levels, brake bias, keyboard / gamepad driving aids",
    "quality preset, resolution, frame-rate goal, time of day, sky, exposure, HUD, v-sync",
    "screen layout and size, eye distance, bezels, FOV scale, seat position, mirrors, virtual dash",
    "button / axis bindings, wheelbase rotation, pedal and stick shaping, FFB direction and device"};

// one line of text, no control characters, no ';' (the ini comment marker), length-limited (UTF-8 safe)
std::string CleanLine(const std::string& in, size_t maxBytes) {
    std::string o;
    for (unsigned char ch : in) {
        if (ch == '\r' || ch == '\n' || ch == '\t') ch = ' ';
        if (ch < 0x20 || ch == 0x7f) continue;
        if (ch == ';') ch = ',';
        o += (char)ch;
    }
    size_t a = o.find_first_not_of(' '), b = o.find_last_not_of(' ');
    o = a == std::string::npos ? "" : o.substr(a, b - a + 1);
    if (o.size() > maxBytes) {
        size_t n = maxBytes;
        while (n > 0 && ((unsigned char)o[n] & 0xC0) == 0x80) n--;   // do not cut a UTF-8 sequence
        o.resize(n);
    }
    return o;
}

bool IsStringKey(const std::string& sec, const std::string& key) {
    return (sec.rfind("bind.", 0) == 0 && key == "device") || (sec == "controls" && key == "ffbDeviceMatch");
}

bool ParseNumber(const std::string& v, double& out) {
    if (v.empty() || v.size() > 40) return false;
    char* end = nullptr;
    out = strtod(v.c_str(), &end);
    while (end && (*end == ' ' || *end == '\t')) end++;
    return end && *end == 0 && std::isfinite(out) && std::fabs(out) <= 1e9;
}

bool LooksLikeSettings(const Ini& ini) {
    static const char* known[] = {"profile", "ffb", "audio", "audio.eq", "display", "controls", "assists", "car"};
    for (const char* k : known) if (ini.Data().count(k)) return true;
    return false;
}

ProfileMeta MetaFrom(const Ini& ini) {
    ProfileMeta m;
    m.name = CleanLine(ini.GetS("profile", "name", ""), kMaxName);
    m.notes = CleanLine(ini.GetS("profile", "notes", ""), kMaxNotes);
    m.created = CleanLine(ini.GetS("profile", "created", ""), 32);
    m.modified = CleanLine(ini.GetS("profile", "modified", ""), 32);
    m.machine.id = CleanLine(ini.GetS("profile", "machine", ""), 32);
    m.machine.wheel = CleanLine(ini.GetS("profile", "wheel", ""), kMaxDevice);
    m.machine.screens = CleanLine(ini.GetS("profile", "screens", ""), 96);
    return m;
}

// header comment + [profile] first + every other section of body (unknown keys included)
std::string Compose(const ProfileMeta& m, const Ini& body) {
    Ini p, rest = body;
    if (auto it = body.Data().find("profile"); it != body.Data().end())
        for (auto& [k, v] : it->second) p.SetS("profile", k, v);   // unknown [profile] keys survive
    rest.EraseSection("profile");
    rest.EraseSection("app");   // apexsim.ini's own state (setup done, active profile) never travels
    p.SetS("profile", "format", "1");
    p.SetS("profile", "name", CleanLine(m.name, kMaxName));
    p.SetS("profile", "notes", CleanLine(m.notes, kMaxNotes));
    p.SetS("profile", "created", m.created);
    p.SetS("profile", "modified", m.modified);
    p.SetS("profile", "app", std::string("APEXSIM ") + APEXSIM_VERSION + ", build " + APEXSIM_COMMIT);
    p.SetS("profile", "machine", m.machine.id);
    p.SetS("profile", "wheel", CleanLine(m.machine.wheel, kMaxDevice));
    p.SetS("profile", "screens", CleanLine(m.machine.screens, 96));
    std::string h;
    h += "; APEXSIM settings profile\r\n";
    h += "; Name:     " + CleanLine(m.name, kMaxName) + "\r\n";
    if (!m.notes.empty()) h += "; Notes:    " + CleanLine(m.notes, kMaxNotes) + "\r\n";
    h += "; Created:  " + m.created + "    Modified: " + m.modified + "\r\n";
    h += std::string("; App:      APEXSIM ") + APEXSIM_VERSION + ", build " + APEXSIM_COMMIT + "\r\n";
    h += "; Rig:      wheel \"" + (m.machine.wheel.empty() ? std::string("none") : CleanLine(m.machine.wheel, kMaxDevice)) + "\", " + CleanLine(m.machine.screens, 96) + "\r\n";
    h += ";\r\n";
    h += "; To use it: put this file in the \"profiles\" folder next to APEXSIM.exe (or Esc > Profiles > Import),\r\n";
    h += "; then Esc > Profiles > Load. You choose which parts to apply; screen geometry and control bindings\r\n";
    h += "; from another PC are off by default. Every value is range-checked on load; unknown keys are ignored.\r\n";
    h += "\r\n";
    return h + p.ToString() + rest.ToString();
}

bool ReadFileText(const std::wstring& path, std::string& out, std::string* err) {
    FILE* f = _wfopen(path.c_str(), L"rb");
    if (!f) { if (err) *err = "cannot open the file"; return false; }
    fseek(f, 0, SEEK_END); long n = ftell(f); fseek(f, 0, SEEK_SET);
    if (n < 0 || (size_t)n > kMaxFileBytes) { fclose(f); if (err) *err = "the file is too large to be a profile"; return false; }
    out.resize((size_t)n);
    size_t got = n ? fread(&out[0], 1, (size_t)n, f) : 0;
    fclose(f);
    out.resize(got);
    if (out.size() >= 3 && (unsigned char)out[0] == 0xEF && (unsigned char)out[1] == 0xBB && (unsigned char)out[2] == 0xBF) out.erase(0, 3);
    for (char& ch : out) if (ch == 0) ch = ' ';
    return true;
}

bool WriteFileText(const std::wstring& path, const std::string& text, std::string* err) {
    std::wstring tmp = path + L".tmp";
    FILE* f = _wfopen(tmp.c_str(), L"wb");
    if (!f) { if (err) *err = "cannot write the file (folder read-only?)"; return false; }
    bool ok = fwrite(text.data(), 1, text.size(), f) == text.size();
    ok = (fclose(f) == 0) && ok;
    if (!ok || !MoveFileExW(tmp.c_str(), path.c_str(), MOVEFILE_REPLACE_EXISTING)) {
        DeleteFileW(tmp.c_str());
        if (err) *err = "cannot write the file (disk full or read-only?)";
        return false;
    }
    return true;
}

bool Exists(const std::wstring& p) { return GetFileAttributesW(p.c_str()) != INVALID_FILE_ATTRIBUTES; }

bool ValidFileName(const std::string& f) {
    if (f.empty() || f.size() > 200) return false;
    if (f.find_first_of("\\/:*?\"<>|") != std::string::npos || f.find("..") != std::string::npos) return false;
    return f.size() > 4 && _stricmp(f.c_str() + f.size() - 4, ".ini") == 0;
}

std::string Stem(const std::string& file) { size_t d = file.find_last_of('.'); return d == std::string::npos ? file : file.substr(0, d); }
}  // namespace

// ------------------------------------------------------------------------------------------------
std::wstring Utf8ToWide(const std::string& s) {
    if (s.empty()) return L"";
    int n = MultiByteToWideChar(CP_UTF8, 0, s.data(), (int)s.size(), nullptr, 0);
    std::wstring w(n, 0); MultiByteToWideChar(CP_UTF8, 0, s.data(), (int)s.size(), &w[0], n);
    return w;
}
std::string WideToUtf8(const std::wstring& w) {
    if (w.empty()) return "";
    int n = WideCharToMultiByte(CP_UTF8, 0, w.data(), (int)w.size(), nullptr, 0, nullptr, nullptr);
    std::string s(n, 0); WideCharToMultiByte(CP_UTF8, 0, w.data(), (int)w.size(), &s[0], n, nullptr, nullptr);
    return s;
}

const char* ProfileCatName(int c) { return c >= 0 && c < PC_Count ? kCatNames[c] : ""; }
const char* ProfileCatDesc(int c) { return c >= 0 && c < PC_Count ? kCatDescs[c] : ""; }

std::string ProfileNow() {
    SYSTEMTIME t; GetLocalTime(&t);
    char b[32]; snprintf(b, sizeof b, "%04d-%02d-%02d %02d:%02d", t.wYear, t.wMonth, t.wDay, t.wHour, t.wMinute);
    return b;
}

MachineSig CurrentMachine(const AppSettings& s, int monitors, int monW, int monH, bool spanned) {
    MachineSig m;
    wchar_t cn[MAX_COMPUTERNAME_LENGTH + 1] = {}; DWORD n = MAX_COMPUTERNAME_LENGTH + 1;
    GetComputerNameW(cn, &n);
    std::string key = "APEXSIM-machine:" + WideToUtf8(cn);
    unsigned long long h = 1469598103934665603ull;   // FNV-1a 64 (the computer name itself is not stored)
    for (unsigned char ch : key) { h ^= (unsigned char)toupper(ch); h *= 1099511628211ull; }
    char b[32]; snprintf(b, sizeof b, "%016llx", h); m.id = b;
    m.wheel = CleanLine(s.ctl.steer.device, kMaxDevice);
    char sc[96]; snprintf(sc, sizeof sc, "%d monitor%s, %dx%d%s", monitors, monitors == 1 ? "" : "s", monW, monH, spanned ? " (one wide surface)" : "");
    m.screens = sc;
    return m;
}

std::string ProfileSafeFileName(const std::string& name) {
    std::string o;
    for (unsigned char ch : CleanLine(name, kMaxName)) {
        if (ch < 0x20 || strchr("<>:\"/\\|?*", ch)) o += '-';
        else o += (char)ch;
    }
    while (!o.empty() && (o.back() == '.' || o.back() == ' ')) o.pop_back();
    while (!o.empty() && (o[0] == '.' || o[0] == ' ')) o.erase(0, 1);
    if (o.empty()) o = "Profile";
    std::string up; for (char ch : o.substr(0, o.find('.'))) up += (char)toupper((unsigned char)ch);
    static const char* reserved[] = {"CON", "PRN", "AUX", "NUL", "COM1", "COM2", "COM3", "COM4", "COM5", "COM6", "COM7", "COM8", "COM9",
                                     "LPT1", "LPT2", "LPT3", "LPT4", "LPT5", "LPT6", "LPT7", "LPT8", "LPT9"};
    for (const char* r : reserved) if (up == r) { o = "_" + o; break; }
    return o + ".ini";
}

// ------------------------------------------------------------------------------------------------
int ClampSettings(AppSettings& a) {
    int n = 0;
    auto D = [&](double& v, double lo, double hi, double def) {
        double o = v;
        if (!std::isfinite(v)) v = def;
        v = Clamp(v, lo, hi);
        if (!(o == v)) n++;
    };
    auto I = [&](int& v, int lo, int hi) { int o = v; v = Clamp(v, lo, hi); if (o != v) n++; };
    auto S = [&](std::string& v) { std::string o = v; v = CleanLine(v, kMaxDevice); if (o != v) n++; };
    const DisplaySettings dd; const FfbSettings fd; const AudioSettings ad; const ControlsConfig cd; const DriveAssists sd; const AppSettings xd;

    DisplaySettings& d = a.disp;
    I(d.mode, 0, 2);
    D(d.screenWidthCm, 10, 400, dd.screenWidthCm); D(d.screenHeightCm, 5, 250, dd.screenHeightCm);
    D(d.bezelCm, 0, 10, dd.bezelCm); D(d.distanceCm, 20, 300, dd.distanceCm); D(d.sideAngleDeg, 0, 89, dd.sideAngleDeg);
    D(d.fovScale, 0.5, 2.0, dd.fovScale);
    I(d.msaa, 1, 8);
    D(d.seatX, -30, 30, dd.seatX); D(d.seatY, -30, 30, dd.seatY); D(d.seatZ, -30, 30, dd.seatZ);
    D(d.mirrorYawL, -10, 10, 0); D(d.mirrorPitchL, -8, 8, 0); D(d.mirrorYawR, -10, 10, 0); D(d.mirrorPitchR, -8, 8, 0);
    D(d.headMotion, 0, 2.5, dd.headMotion); D(d.headLat, 0, 2.5, dd.headLat); D(d.headLon, 0, 2.5, dd.headLon); D(d.headVert, 0, 2.5, dd.headVert);
    D(d.bodyMotion, 0, 5, dd.bodyMotion); D(d.camShake, 0, 2, dd.camShake);
    D(d.viewPitch, -15, 10, dd.viewPitch); D(d.apexLook, 0, 1, dd.apexLook);
    D(d.exposure, 0.3, 2.5, dd.exposure);
    I(d.quality, 0, 3); D(d.dynTargetFps, 30, 360, dd.dynTargetFps); D(d.resScale, 0.5, 1.0, dd.resScale);
    I(d.timeOfDay, 0, 2); D(d.cloudCover, 0, 1, dd.cloudCover); D(d.haze, 0.3, 3, dd.haze); D(d.fpsTarget, 30, 360, dd.fpsTarget);
    I(d.virtualDash, -1, 1); D(d.virtualDashCm, 0, 25, dd.virtualDashCm); I(d.hud, -1, 1); I(d.vsyncInterval, 1, 2);

    DriveAssists& s = a.assist;
    D(s.steerSpeedSens, 0, 1, sd.steerSpeedSens); D(s.counterSteer, 0, 1, sd.counterSteer); D(s.steerSpeed, 0.5, 2, sd.steerSpeed);
    I(s.autoShift, 0, 2);

    AudioSettings& au = a.audio;
    D(au.master, 0, 1.5, ad.master); D(au.engine, 0, 1.5, ad.engine); D(au.tyres, 0, 1.5, ad.tyres); D(au.ambient, 0, 1.5, ad.ambient);
    D(au.road, 0, 1.5, ad.road); D(au.wind, 0, 1.5, ad.wind);
    D(au.eqPre, -12, 12, 0);
    for (double& b : au.eq) D(b, -12, 12, 0);

    ControlsConfig& c = a.ctl;
    D(c.wheelBaseRotation, 90, 3600, cd.wheelBaseRotation); D(c.pedalDeadzone, 0, 0.3, cd.pedalDeadzone);
    D(c.brakeGamma, 0.5, 2.5, cd.brakeGamma); D(c.padDeadzone, 0, 0.5, cd.padDeadzone); D(c.padCurve, 1, 3, cd.padCurve);
    S(c.ffbDeviceMatch);
    for (AxisBind* b : {&c.steer, &c.throttle, &c.brake, &c.clutch}) {
        S(b->device); I(b->axis, -1, kAxes - 1);
        D(b->rest, -100000, 100000, 0); D(b->full, -100000, 100000, 32767);
    }
    for (ButtonBind* b : {&c.shiftUp, &c.shiftDown, &c.resetCar, &c.absUp, &c.absDown, &c.tcUp, &c.tcDown}) { S(b->device); I(b->button, -1, 127); }

    FfbSettings& f = a.ffb;   // the menu ranges; the FFB pipeline's own limiter / slew limit stay in force on top
    D(f.gain, 0, 1.5, fd.gain); D(f.refNm, 5, 80, fd.refNm); D(f.road, 0, 3, fd.road);
    D(f.kerbs, 0, 2, fd.kerbs); D(f.slips, 0, 3, fd.slips); D(f.abs, 0, 2, fd.abs); D(f.lockups, 0, 2, fd.lockups);
    D(f.wheelspin, 0, 2, fd.wheelspin); D(f.engine, 0, 2, fd.engine); D(f.roadTexture, 0, 3, fd.roadTexture);
    D(f.gearShift, 0, 2, fd.gearShift); D(f.impacts, 0, 2, fd.impacts); D(f.centerBoost, 0, 0.3, fd.centerBoost);
    D(f.minimumDamper, 0, 1, fd.minimumDamper); D(f.damperGain, 0, 0.5, fd.damperGain); D(f.dynamicDamping, 0, 1, fd.dynamicDamping);
    D(f.lowSpeedDamping, 0, 1.5, fd.lowSpeedDamping); D(f.hsDamping, 0, 1, fd.hsDamping);
    D(f.softLock, 0, 1.5, fd.softLock); D(f.masterLimit, 0.1, 1, fd.masterLimit);
    if (f.dirSign != 1 && f.dirSign != -1) { f.dirSign = fd.dirSign; n++; }

    I(a.absLevel, 0, 12); I(a.tcLevel, 0, 12); D(a.brakeBias, 0.45, 0.70, xd.brakeBias);
    return n;
}

bool ProfileParse(const std::string& text, const AppSettings& base, AppSettings& out, ProfileInfo* info, int* rejected, std::string* err) {
    out = base;
    if (rejected) *rejected = 0;
    if (text.size() > kMaxFileBytes) { if (err) *err = "the file is too large to be a profile"; return false; }
    Ini ini; ini.Parse(text);
    if (!LooksLikeSettings(ini)) { if (err) *err = "not an APEXSIM settings file"; return false; }
    ProfileMeta m = MetaFrom(ini);
    // drop every value that is not a clean finite number (string keys aside): those keep the current setting
    // (unknown keys, e.g. from a newer build, are simply not read: not counted as rejected)
    static const Ini known = [] { Ini k; AppSettings d; BindSettingsIni(k, d, false); return k; }();
    Ini clean = ini;
    int bad = 0;
    for (auto& [sec, kv] : ini.Data()) {
        if (sec == "profile" || sec == "app") { clean.EraseSection(sec); continue; }
        for (auto& [k, v] : kv) {
            if (IsStringKey(sec, k) || !known.Has(sec, k)) continue;
            double x;
            if (!ParseNumber(v, x)) { clean.EraseKey(sec, k); bad++; }
        }
    }
    BindSettingsIni(clean, out, true);
    bad += ClampSettings(out);
    // the parts that never come from a file
    out.setupDone = base.setupDone; out.activeProfile = base.activeProfile; out.activeProfileCats = base.activeProfileCats;
    out.readOnly = base.readOnly; out.loaded = base.loaded;
    if (rejected) *rejected = bad;
    if (info) {
        info->valid = true; info->error.clear();
        info->name = m.name; info->notes = m.notes; info->created = m.created; info->modified = m.modified; info->machine = m.machine;
        info->app = CleanLine(ini.GetS("profile", "app", ""), 96);
    }
    return true;
}

std::string ProfileSerialize(const AppSettings& s, const ProfileMeta& meta, const Ini* keep) {
    Ini body;
    if (keep) body = *keep;
    BindSettingsIni(body, const_cast<AppSettings&>(s), false);
    return Compose(meta, body);
}

void ProfileApply(AppSettings& live, const AppSettings& from, int cats, bool keepStrength) {
    DisplaySettings& d = live.disp; const DisplaySettings& f = from.disp;
    if (cats & (1 << PC_Ffb)) {
        const FfbSettings mine = live.ffb;
        live.ffb = from.ffb;
        live.ffb.dirSign = mine.dirSign;   // wheel hardware: travels with Controls
        if (keepStrength) { live.ffb.gain = mine.gain; live.ffb.refNm = mine.refNm; live.ffb.masterLimit = mine.masterLimit; }
    }
    if (cats & (1 << PC_Audio)) live.audio = from.audio;
    if (cats & (1 << PC_Motion)) {
        d.headMotion = f.headMotion; d.headLat = f.headLat; d.headLon = f.headLon; d.headVert = f.headVert;
        d.bodyMotion = f.bodyMotion; d.camShake = f.camShake; d.viewPitch = f.viewPitch; d.apexLook = f.apexLook;
    }
    if (cats & (1 << PC_Car)) { live.assist = from.assist; live.absLevel = from.absLevel; live.tcLevel = from.tcLevel; live.brakeBias = from.brakeBias; }
    if (cats & (1 << PC_Graphics)) {
        d.quality = f.quality; d.dynRes = f.dynRes; d.dynTargetFps = f.dynTargetFps; d.resScale = f.resScale; d.fpsTarget = f.fpsTarget;
        d.timeOfDay = f.timeOfDay; d.cloudCover = f.cloudCover; d.haze = f.haze; d.exposure = f.exposure;
        d.vsync = f.vsync; d.vsyncInterval = f.vsyncInterval; d.msaa = f.msaa; d.hud = f.hud; d.hudDelta = f.hudDelta;
    }
    if (cats & (1 << PC_Display)) {
        d.mode = f.mode; d.screenWidthCm = f.screenWidthCm; d.screenHeightCm = f.screenHeightCm; d.bezelCm = f.bezelCm;
        d.distanceCm = f.distanceCm; d.sideAngleDeg = f.sideAngleDeg; d.fovScale = f.fovScale;
        d.seatX = f.seatX; d.seatY = f.seatY; d.seatZ = f.seatZ;
        d.mirrorYawL = f.mirrorYawL; d.mirrorPitchL = f.mirrorPitchL; d.mirrorYawR = f.mirrorYawR; d.mirrorPitchR = f.mirrorPitchR;
        d.virtualDash = f.virtualDash; d.virtualDashCm = f.virtualDashCm;
    }
    if (cats & (1 << PC_Controls)) { live.ctl = from.ctl; live.ffb.dirSign = from.ffb.dirSign; }
    // never from a profile: fullscreen / windowed (window state), FFB on/off is part of Force feedback
}

bool ProfileSameMachine(const MachineSig& here, const MachineSig& file) { return !file.id.empty() && file.id == here.id; }

int ProfileDefaultCats(const MachineSig& here, const MachineSig& file, bool* keepStrength) {
    if (ProfileSameMachine(here, file)) { if (keepStrength) *keepStrength = false; return kProfileAllCats; }
    if (keepStrength) *keepStrength = _stricmp(here.wheel.c_str(), file.wheel.c_str()) != 0;
    return kProfileAllCats & ~((1 << PC_Display) | (1 << PC_Controls));
}

bool ProfileSettingsEqual(const AppSettings& a, const AppSettings& b) {
    Ini x, y;
    BindSettingsIni(x, const_cast<AppSettings&>(a), false); BindSettingsIni(y, const_cast<AppSettings&>(b), false);
    x.EraseSection("app"); y.EraseSection("app");
    return x.Data() == y.Data();
}

// ------------------------------------------------------------------------------------------------
void ProfileStore::SetDir(const std::wstring& dir) { dir_ = dir; while (!dir_.empty() && (dir_.back() == L'\\' || dir_.back() == L'/')) dir_.pop_back(); }
std::wstring ProfileStore::PathOf(const std::string& file) const { return dir_ + L"\\" + Utf8ToWide(file); }

bool ProfileStore::EnsureDir() {
    if (dir_.empty()) return false;
    // create every missing level (the test folder is shots\profiles)
    for (size_t i = 3; i <= dir_.size(); i++)
        if (i == dir_.size() || dir_[i] == L'\\' || dir_[i] == L'/') CreateDirectoryW(dir_.substr(0, i).c_str(), nullptr);
    DWORD at = GetFileAttributesW(dir_.c_str());
    return at != INVALID_FILE_ATTRIBUTES && (at & FILE_ATTRIBUTE_DIRECTORY);
}

int ProfileStore::Find(const std::string& file) const {
    for (size_t i = 0; i < list_.size(); i++) if (_stricmp(list_[i].file.c_str(), file.c_str()) == 0) return (int)i;
    return -1;
}

void ProfileStore::Refresh() {
    list_.clear();
    WIN32_FIND_DATAW fd;
    HANDLE h = FindFirstFileW((dir_ + L"\\*.ini").c_str(), &fd);
    if (h == INVALID_HANDLE_VALUE) return;
    do {
        if (fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) continue;
        ProfileInfo pi;
        pi.file = WideToUtf8(fd.cFileName);
        if (!ValidFileName(pi.file)) continue;
        pi.path = PathOf(pi.file);
        pi.mtime = ((long long)fd.ftLastWriteTime.dwHighDateTime << 32) | fd.ftLastWriteTime.dwLowDateTime;
        std::string text, err;
        AppSettings tmp;
        if (!ReadFileText(pi.path, text, &err) || !ProfileParse(text, AppSettings{}, tmp, &pi, nullptr, &err)) { pi.valid = false; pi.error = err; }
        if (pi.name.empty()) pi.name = Stem(pi.file);
        if (pi.modified.empty()) {   // a dropped-in file without [profile]: show the file date
            FILETIME lt; SYSTEMTIME t; FileTimeToLocalFileTime(&fd.ftLastWriteTime, &lt); FileTimeToSystemTime(&lt, &t);
            char b[32]; snprintf(b, sizeof b, "%04d-%02d-%02d %02d:%02d", t.wYear, t.wMonth, t.wDay, t.wHour, t.wMinute); pi.modified = b;
        }
        list_.push_back(pi);
    } while (FindNextFileW(h, &fd));
    FindClose(h);
    std::sort(list_.begin(), list_.end(), [](const ProfileInfo& a, const ProfileInfo& b) { return _stricmp(a.name.c_str(), b.name.c_str()) < 0; });
    if (haveActive_) { int i = Find(activeFile_); if (i >= 0) activeName_ = list_[i].name; }
}

std::string ProfileStore::UniqueFile(const std::string& name, const std::string& except) const {
    std::string f = ProfileSafeFileName(name), stem = Stem(f);
    for (int k = 2; k < 1000; k++) {
        if (!_stricmp(f.c_str(), except.c_str()) || !Exists(PathOf(f))) return f;
        f = stem + " (" + std::to_string(k) + ").ini";
    }
    return stem + " (" + std::to_string(GetTickCount()) + ").ini";
}

bool ProfileStore::Save(const std::string& name, const std::string& notes, const AppSettings& s, const MachineSig& here,
                        const std::string& overwriteFile, std::string* outFile, std::string* err) {
    if (!EnsureDir()) { if (err) *err = "cannot create the profiles folder"; return false; }
    ProfileMeta m; m.name = CleanLine(name, kMaxName); m.notes = CleanLine(notes, kMaxNotes); m.machine = here;
    if (m.name.empty()) m.name = "Profile";
    m.created = m.modified = ProfileNow();
    Ini keep; bool haveKeep = false;
    std::string file;
    if (!overwriteFile.empty()) {
        if (!ValidFileName(overwriteFile)) { if (err) *err = "invalid profile file name"; return false; }
        file = overwriteFile;
        std::string old;
        if (ReadFileText(PathOf(file), old, nullptr)) {
            keep.Parse(old); haveKeep = true;
            std::string c = CleanLine(keep.GetS("profile", "created", ""), 32);
            if (!c.empty()) m.created = c;
        }
    } else file = UniqueFile(m.name);
    if (!WriteFileText(PathOf(file), ProfileSerialize(s, m, haveKeep ? &keep : nullptr), err)) return false;
    if (outFile) *outFile = file;
    Refresh();
    return true;
}

bool ProfileStore::Load(const std::string& file, const AppSettings& base, AppSettings& out, ProfileInfo& info, int* rejected, std::string* err) {
    if (!ValidFileName(file)) { if (err) *err = "invalid profile file name"; return false; }
    std::string text;
    if (!ReadFileText(PathOf(file), text, err)) return false;
    info = ProfileInfo{}; info.file = file; info.path = PathOf(file);
    if (!ProfileParse(text, base, out, &info, rejected, err)) return false;
    if (info.name.empty()) info.name = Stem(file);
    return true;
}

bool ProfileStore::Rename(const std::string& file, const std::string& newName, std::string* outFile, std::string* err) {
    if (!ValidFileName(file)) { if (err) *err = "invalid profile file name"; return false; }
    std::string text;
    if (!ReadFileText(PathOf(file), text, err)) return false;
    Ini ini; ini.Parse(text);
    ProfileMeta m = MetaFrom(ini);
    m.name = CleanLine(newName, kMaxName); if (m.name.empty()) { if (err) *err = "the name is empty"; return false; }
    m.modified = ProfileNow(); if (m.created.empty()) m.created = m.modified;
    std::string nf = UniqueFile(m.name, file);
    if (!WriteFileText(PathOf(nf), Compose(m, ini), err)) return false;
    if (_stricmp(nf.c_str(), file.c_str()) != 0) DeleteFileW(PathOf(file).c_str());
    if (haveActive_ && !_stricmp(activeFile_.c_str(), file.c_str())) { activeFile_ = nf; activeName_ = m.name; }
    if (outFile) *outFile = nf;
    Refresh();
    return true;
}

bool ProfileStore::Delete(const std::string& file, std::string* err) {
    if (!ValidFileName(file) || !DeleteFileW(PathOf(file).c_str())) { if (err) *err = "could not delete the file"; Refresh(); return false; }
    Refresh();
    return true;
}

bool ProfileStore::Duplicate(const std::string& file, std::string* outFile, std::string* err) {
    if (!ValidFileName(file)) { if (err) *err = "invalid profile file name"; return false; }
    std::string text;
    if (!ReadFileText(PathOf(file), text, err)) return false;
    Ini ini; ini.Parse(text);
    ProfileMeta m = MetaFrom(ini);
    if (m.name.empty()) m.name = Stem(file);
    m.name = CleanLine(m.name + " (copy)", kMaxName);
    m.created = m.modified = ProfileNow();
    std::string nf = UniqueFile(m.name);
    if (!WriteFileText(PathOf(nf), Compose(m, ini), err)) return false;
    if (outFile) *outFile = nf;
    Refresh();
    return true;
}

std::wstring ProfileStore::DesktopDir() {
    PWSTR p = nullptr; std::wstring r;
    if (SUCCEEDED(SHGetKnownFolderPath(FOLDERID_Desktop, 0, nullptr, &p)) && p) r = p;
    if (p) CoTaskMemFree(p);
    return r;
}

bool ProfileStore::Export(const std::string& file, const std::wstring& folder, const std::wstring& destPath, std::wstring* written, std::string* err) {
    if (!ValidFileName(file)) { if (err) *err = "invalid profile file name"; return false; }
    std::string text;
    if (!ReadFileText(PathOf(file), text, err)) return false;
    std::wstring dest = destPath;
    if (dest.empty()) {
        std::wstring dir = folder.empty() ? DesktopDir() : folder;
        if (dir.empty()) { if (err) *err = "cannot find the Desktop folder"; return false; }
        std::string stem = Stem(file);
        for (char& ch : stem) if (ch == ' ') ch = '_';
        dest = dir + L"\\APEXSIM_" + Utf8ToWide(stem) + L".ini";
    }
    if (!WriteFileText(dest, text, err)) return false;
    if (written) *written = dest;
    return true;
}

bool ProfileStore::Import(const std::wstring& src, std::string* outFile, std::string* err) {
    if (!EnsureDir()) { if (err) *err = "cannot create the profiles folder"; return false; }
    {   // already in the profiles folder: it is listed as it is
        std::wstring sd = src.substr(0, src.find_last_of(L"\\/"));
        wchar_t a[MAX_PATH] = {}, b[MAX_PATH] = {};
        if (GetFullPathNameW(sd.c_str(), MAX_PATH, a, nullptr) && GetFullPathNameW(dir_.c_str(), MAX_PATH, b, nullptr) && !_wcsicmp(a, b)) {
            if (err) *err = "that file is already in the profiles folder (it is in the list)";
            return false;
        }
    }
    std::string text;
    if (!ReadFileText(src, text, err)) return false;
    AppSettings tmp; ProfileInfo pi;
    if (!ProfileParse(text, AppSettings{}, tmp, &pi, nullptr, err)) return false;
    Ini ini; ini.Parse(text);
    ProfileMeta m = MetaFrom(ini);
    if (m.name.empty()) {   // a bare apexsim.ini or an exported APEXSIM_<name>.ini without a name
        std::wstring fn = src.substr(src.find_last_of(L"\\/") + 1);
        std::string stem = Stem(WideToUtf8(fn));
        if (_strnicmp(stem.c_str(), "APEXSIM_", 8) == 0) stem = stem.substr(8);
        for (char& ch : stem) if (ch == '_') ch = ' ';
        m.name = CleanLine(stem, kMaxName);
    }
    if (m.created.empty()) m.created = ProfileNow();
    if (m.modified.empty()) m.modified = m.created;
    std::string nf = UniqueFile(m.name);
    if (!WriteFileText(PathOf(nf), Compose(m, ini), err)) return false;
    if (outFile) *outFile = nf;
    Refresh();
    return true;
}

void ProfileStore::OpenFolder() {
    EnsureDir();
    ShellExecuteW(nullptr, L"open", dir_.c_str(), nullptr, nullptr, SW_SHOWNORMAL);
}
void ProfileStore::ShowInExplorer(const std::wstring& path) {
    std::wstring args = L"/select,\"" + path + L"\"";
    ShellExecuteW(nullptr, L"open", L"explorer.exe", args.c_str(), nullptr, SW_SHOWNORMAL);
}

void ProfileStore::SetActive(AppSettings& s, const std::string& file, int cats, const AppSettings& fileSettings) {
    s.activeProfile = file; s.activeProfileCats = cats;
    haveActive_ = true; activeFile_ = file; activeCats_ = cats; activeSettings_ = fileSettings;
    int i = Find(file); activeName_ = i >= 0 ? list_[i].name : Stem(file);
}
void ProfileStore::ClearActive(AppSettings& s) { s.activeProfile.clear(); s.activeProfileCats = 0; haveActive_ = false; activeFile_.clear(); activeName_.clear(); }

void ProfileStore::InitActive(AppSettings& s) {
    haveActive_ = false;
    if (s.activeProfile.empty()) return;
    AppSettings fs; ProfileInfo pi; std::string err;
    int cats = s.activeProfileCats ? s.activeProfileCats : kProfileAllCats;
    if (!Load(s.activeProfile, s, fs, pi, nullptr, &err)) { Log("profiles: active profile %s not loaded (%s)", s.activeProfile.c_str(), err.c_str()); ClearActive(s); return; }
    SetActive(s, s.activeProfile, cats, fs);
    activeName_ = pi.name;
}

std::string ProfileStore::ActiveName() const { return haveActive_ ? activeName_ : std::string(); }

bool ProfileStore::Modified(const AppSettings& cur) const {
    if (!haveActive_) return false;
    AppSettings x = cur;
    ProfileApply(x, activeSettings_, activeCats_ & kProfileAllCats, (activeCats_ & kProfileKeepStrengthBit) != 0);
    return !ProfileSettingsEqual(x, cur);
}

// ------------------------------------------------------------------------------------------------
struct FileDialogJob::State {
    std::atomic<int> status{0};   // 0 running, 1 picked, 2 cancelled
    std::wstring result;
};

static void RunDialog(std::shared_ptr<FileDialogJob::State> st, bool save, std::wstring title, std::wstring defName, HWND owner);

void FileDialogJob::StartOpen(const std::wstring& title) {
    if (Running()) return;
    st_ = std::make_shared<State>();
    HWND owner = GetActiveWindow();
    std::thread(RunDialog, st_, false, title, std::wstring(), owner).detach();
}
void FileDialogJob::StartSave(const std::wstring& title, const std::wstring& defaultName) {
    if (Running()) return;
    st_ = std::make_shared<State>();
    HWND owner = GetActiveWindow();
    std::thread(RunDialog, st_, true, title, defaultName, owner).detach();
}
bool FileDialogJob::Running() const { return st_ && st_->status.load() == 0; }
int FileDialogJob::Poll(std::wstring& path) {
    if (!st_) return 0;
    int s = st_->status.load();
    if (s == 0) return 0;
    if (s == 1) path = st_->result;
    st_.reset();
    return s;
}

// own thread, own STA apartment (the main thread is MTA); the game window keeps pumping its messages
static void RunDialog(std::shared_ptr<FileDialogJob::State> st, bool save, std::wstring title, std::wstring defName, HWND owner) {
    HRESULT ci = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED | COINIT_DISABLE_OLE1DDE);
    bool ok = false;
    IFileDialog* dlg = nullptr;
    HRESULT hr = save ? CoCreateInstance(__uuidof(FileSaveDialog), nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS((IFileSaveDialog**)&dlg))
                      : CoCreateInstance(__uuidof(FileOpenDialog), nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS((IFileOpenDialog**)&dlg));
    if (SUCCEEDED(hr) && dlg) {
        COMDLG_FILTERSPEC types[] = {{L"APEXSIM settings profile (*.ini)", L"*.ini"}, {L"All files (*.*)", L"*.*"}};
        dlg->SetFileTypes(2, types);
        dlg->SetTitle(title.c_str());
        DWORD opt = 0; dlg->GetOptions(&opt);
        dlg->SetOptions(opt | FOS_FORCEFILESYSTEM | (save ? FOS_OVERWRITEPROMPT : FOS_FILEMUSTEXIST));
        if (save) { dlg->SetDefaultExtension(L"ini"); if (!defName.empty()) dlg->SetFileName(defName.c_str()); }
        IShellItem* desk = nullptr;
        if (SUCCEEDED(SHGetKnownFolderItem(FOLDERID_Desktop, KF_FLAG_DEFAULT, nullptr, IID_PPV_ARGS(&desk))) && desk) { dlg->SetDefaultFolder(desk); desk->Release(); }
        if (SUCCEEDED(dlg->Show(owner))) {
            IShellItem* it = nullptr;
            if (SUCCEEDED(dlg->GetResult(&it)) && it) {
                PWSTR p = nullptr;
                if (SUCCEEDED(it->GetDisplayName(SIGDN_FILESYSPATH, &p)) && p) { st->result = p; ok = true; CoTaskMemFree(p); }
                it->Release();
            }
        }
        dlg->Release();
    }
    if (SUCCEEDED(ci)) CoUninitialize();
    st->status.store(ok ? 1 : 2);
}
