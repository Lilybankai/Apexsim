#pragma once
// Settings profiles: self-contained, human-readable .ini files (same sections and keys as apexsim.ini plus a
// [profile] section and a comment header) in a "profiles" folder next to the exe. Made to be tried, compared
// and sent to a friend:
//  - Loading lets the player pick which categories to apply. A profile saved on another PC (different machine
//    id) defaults to everything except the screen geometry and the control bindings / wheel hardware.
//  - Every value is validated and clamped on load (never trust a shared file): unparsable / non-finite values
//    keep the current setting, numbers are clamped to the ranges the menus offer, strings are length-limited.
//  - Unknown sections and keys are ignored on load and kept when a profile is overwritten or renamed, so files
//    from older and newer builds interoperate.
// No ImGui and no D3D here: the headless tools/profile_test.cpp links this file.
#include "settings.h"
#include <memory>
#include <string>
#include <vector>

enum ProfileCat {
    PC_Ffb,        // force feedback: strength, effect layers, damping (not the direction: that is wheel hardware)
    PC_Audio,      // levels + 31-band EQ
    PC_Motion,     // head motion, body roll / pitch, camera vibration, view pitch, look to apex
    PC_Car,        // ABS / TC levels, brake bias, keyboard / gamepad driving aids
    PC_Graphics,   // quality preset, resolution, frame-rate goal, time of day, sky, exposure, HUD, v-sync
    PC_Display,    // screen layout and size, eye distance, bezels, FOV scale, seat position, mirrors, virtual dash
    PC_Controls,   // bindings, wheelbase rotation, pedal / stick shaping, FFB direction and device (hardware)
    PC_Count
};
constexpr int kProfileAllCats = (1 << PC_Count) - 1;
constexpr int kProfileKeepStrengthBit = 1 << 16;   // in a cats mask: kept the player's own FFB gain / reference / limit
const char* ProfileCatName(int c);
const char* ProfileCatDesc(int c);

// Which PC / rig a profile was saved on. id is a hash of the computer name (the name itself is not written).
struct MachineSig {
    std::string id, wheel, screens;
};
MachineSig CurrentMachine(const AppSettings& s, int monitors, int monW, int monH, bool spanned);

struct ProfileInfo {
    std::wstring path;          // full path
    std::string file;           // file name (UTF-8), the profile's identity
    std::string name, notes, created, modified, app;
    MachineSig machine;
    bool valid = false;         // parsed and looks like APEXSIM settings
    std::string error;          // why not
    long long mtime = 0;        // file time (sorting)
};

// ---- pure functions (tested headless) ----
struct ProfileMeta { std::string name, notes, created, modified; MachineSig machine; };
// Full file text. `keep` (optional): an existing file's Ini whose unknown keys survive the overwrite.
std::string ProfileSerialize(const AppSettings& s, const ProfileMeta& meta, const Ini* keep = nullptr);
// Parse + validate + clamp. out starts as `base` (missing keys keep base values). Returns false when the text is
// not an APEXSIM settings file. *rejected: values that were unparsable / out of range (clamped or ignored).
bool ProfileParse(const std::string& text, const AppSettings& base, AppSettings& out, ProfileInfo* info, int* rejected, std::string* err);
// Clamp every setting to its valid range; non-finite -> default. Returns the number of values changed.
int ClampSettings(AppSettings& s);
// Copy the chosen categories from `from` into `live`. keepStrength: keep live's FFB gain / torque reference / limit.
void ProfileApply(AppSettings& live, const AppSettings& from, int catsMask, bool keepStrength);
// Default categories for loading a profile saved on `file` while running on `here`. *keepStrength: the
// wheel differs (default: keep your own FFB strength).
int ProfileDefaultCats(const MachineSig& here, const MachineSig& file, bool* keepStrength);
bool ProfileSameMachine(const MachineSig& here, const MachineSig& file);
// Equal over every key a profile stores (apexsim.ini keys, [app] excluded).
bool ProfileSettingsEqual(const AppSettings& a, const AppSettings& b);
std::string ProfileSafeFileName(const std::string& name);   // "Fast FFB / Carl" -> "Fast FFB - Carl"
std::string ProfileNow();                                   // local time "YYYY-MM-DD HH:MM"

// ---- the profiles folder ----
class ProfileStore {
public:
    void SetDir(const std::wstring& dir);     // ends without a slash
    const std::wstring& Dir() const { return dir_; }
    bool EnsureDir();
    void Refresh();                            // rescan the folder (also picks up .ini files dropped into it)
    const std::vector<ProfileInfo>& List() const { return list_; }
    int Find(const std::string& file) const;

    // Save the settings as a profile. overwriteFile "" = new file (a unique name is chosen). Returns the file name.
    bool Save(const std::string& name, const std::string& notes, const AppSettings& s, const MachineSig& here,
              const std::string& overwriteFile, std::string* outFile, std::string* err);
    bool Load(const std::string& file, const AppSettings& base, AppSettings& out, ProfileInfo& info, int* rejected, std::string* err);
    bool Rename(const std::string& file, const std::string& newName, std::string* outFile, std::string* err);
    bool Delete(const std::string& file, std::string* err);
    bool Duplicate(const std::string& file, std::string* outFile, std::string* err);
    // Write a copy for sharing: to folder (Desktop when empty) as APEXSIM_<name>.ini; or to exactly destPath.
    bool Export(const std::string& file, const std::wstring& folder, const std::wstring& destPath, std::wstring* written, std::string* err);
    // Copy an outside .ini into the folder (validated; keeps its [profile] data). Returns the new file name.
    bool Import(const std::wstring& src, std::string* outFile, std::string* err);
    void OpenFolder();                          // Explorer
    static void ShowInExplorer(const std::wstring& path);
    static std::wstring DesktopDir();

    // Active profile (persisted in apexsim.ini: AppSettings::activeProfile / activeProfileCats)
    void SetActive(AppSettings& s, const std::string& file, int cats, const AppSettings& fileSettings);
    void ClearActive(AppSettings& s);
    void InitActive(AppSettings& s);           // start-up: re-read the active profile for the "modified" marker
    bool HaveActive() const { return haveActive_; }
    std::string ActiveName() const;
    bool Modified(const AppSettings& cur) const;

private:
    std::wstring PathOf(const std::string& file) const;
    std::string UniqueFile(const std::string& name, const std::string& except = "") const;
    std::wstring dir_;
    std::vector<ProfileInfo> list_;
    bool haveActive_ = false; std::string activeFile_, activeName_; int activeCats_ = 0;
    AppSettings activeSettings_;
};

// Windows common file dialog on its own STA thread (the game loop keeps running; poll every frame).
class FileDialogJob {
public:
    void StartOpen(const std::wstring& title);
    void StartSave(const std::wstring& title, const std::wstring& defaultName);
    bool Running() const;
    // 0 nothing / running, 1 picked (path), 2 cancelled / failed. Resets to idle when it returns 1 or 2.
    int Poll(std::wstring& path);
    struct State;   // shared with the dialog thread (profiles.cpp)
private:
    std::shared_ptr<State> st_;
};

std::wstring Utf8ToWide(const std::string& s);
std::string WideToUtf8(const std::wstring& s);
