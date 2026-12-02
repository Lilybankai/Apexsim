// Headless settings-profile checks (src/app/profiles.cpp): save -> load -> compare every field, the profiles
// folder operations (overwrite keeps unknown keys, rename, duplicate, export, import, delete), clamping of a
// malicious / garbage file plus a fuzz run, cross-PC default categories and partial apply, the "modified"
// marker. Works in its own temp folder; never touches apexsim.ini or the real profiles folder.
// Usage: profile_test.exe     (exit code 0 = all PASS)
#include "../src/app/profiles.h"
#include "../src/core/ini.h"
#include <windows.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

static int gFail = 0, gPass = 0;
static void Check(bool ok, const char* what, const std::string& detail = "") {
    printf("[%s] %s%s%s\n", ok ? "PASS" : "FAIL", what, detail.empty() ? "" : "  -  ", detail.c_str());
    if (ok) gPass++; else gFail++;
}

static unsigned long long gRng = 0x9E3779B97F4A7C15ull;
static double Rnd() { gRng ^= gRng << 13; gRng ^= gRng >> 7; gRng ^= gRng << 17; return (gRng >> 11) * (1.0 / 9007199254740992.0); }

static std::map<std::string, std::map<std::string, std::string>> Keys(const AppSettings& s) {
    Ini i; BindSettingsIni(i, const_cast<AppSettings&>(s), false); i.EraseSection("app"); return i.Data();
}
// first key whose value differs (or "" if none)
static std::string FirstDiff(const AppSettings& a, const AppSettings& b) {
    auto x = Keys(a), y = Keys(b);
    for (auto& [sec, kv] : x) for (auto& [k, v] : kv) {
        auto it = y[sec].find(k);
        if (it == y[sec].end() || it->second != v) return sec + "." + k + ": " + v + " vs " + (it == y[sec].end() ? "(missing)" : it->second);
    }
    for (auto& [sec, kv] : y) for (auto& [k, v] : kv) if (!x[sec].count(k)) return sec + "." + k + " only in the second";
    return "";
}
static int CountKeys(const AppSettings& s) { int n = 0; for (auto& [sec, kv] : Keys(s)) n += (int)kv.size(); return n; }

// every numeric key gets a random value (then clamped into range): a settings set far from the defaults
static AppSettings RandomSettings() {
    AppSettings def;
    Ini ini; BindSettingsIni(ini, def, false);
    Ini r;
    for (auto& [sec, kv] : ini.Data()) for (auto& [k, v] : kv) {
        if (k == "device" || k == "ffbDeviceMatch") continue;
        r.Set(sec, k, (Rnd() * 2 - 1) * (std::fabs(atof(v.c_str())) * 2 + 3) + 0.123456789);
    }
    AppSettings a; BindSettingsIni(r, a, true); ClampSettings(a);
    a.ctl.steer.device = "MOZA R9 Base"; a.ctl.throttle.device = "Heusinkveld Sprint; pedals"; a.ctl.brake.device = "P\xC3\xA9" "dalier \xC3\xBC" "ber";   // UTF-8
    a.ctl.shiftUp.device = "MOZA R9 Base"; a.ctl.ffbDeviceMatch = "MOZA";
    ClampSettings(a);   // the ';' in a device name becomes ',' (the ini comment marker)
    return a;
}

static std::wstring TempDir(const wchar_t* leaf) {
    wchar_t t[MAX_PATH]; GetTempPathW(MAX_PATH, t);
    std::wstring d = std::wstring(t) + L"apexsim_profile_test_" + std::to_wstring(GetCurrentProcessId()) + L"\\" + leaf;
    return d;
}
static void RemoveDir(const std::wstring& d) {
    WIN32_FIND_DATAW fd; HANDLE h = FindFirstFileW((d + L"\\*").c_str(), &fd);
    if (h != INVALID_HANDLE_VALUE) {
        do { if (!(fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY)) DeleteFileW((d + L"\\" + fd.cFileName).c_str()); } while (FindNextFileW(h, &fd));
        FindClose(h);
    }
    RemoveDirectoryW(d.c_str());
}
static std::string ReadAll(const std::wstring& p) {
    std::string s; FILE* f = _wfopen(p.c_str(), L"rb"); if (!f) return s;
    char b[4096]; size_t n; while ((n = fread(b, 1, sizeof b, f)) > 0) s.append(b, n); fclose(f); return s;
}
static void WriteAll(const std::wstring& p, const std::string& s) { FILE* f = _wfopen(p.c_str(), L"wb"); if (f) { fwrite(s.data(), 1, s.size(), f); fclose(f); } }

// ------------------------------------------------------------------------------------------------
static void TestRoundTrip() {
    for (int run = 0; run < 20; run++) {
        AppSettings a = RandomSettings();
        ProfileMeta m; m.name = "Round trip " + std::to_string(run); m.notes = "notes; with a semicolon\nand a newline"; m.created = m.modified = ProfileNow();
        m.machine = {"00ff00ff00ff00ff", "MOZA R9 Base", "3 monitors, 7680x1440 (one wide surface)"};
        std::string text = ProfileSerialize(a, m);
        AppSettings b; ProfileInfo info; int rej = -1; std::string err;
        bool ok = ProfileParse(text, AppSettings{}, b, &info, &rej, &err);
        std::string d = ok ? FirstDiff(a, b) : err;
        if (run == 0 || !ok || !d.empty() || rej != 0) {
            char w[160]; snprintf(w, sizeof w, "round trip %d: save -> load -> all %d keys equal, nothing clamped (rejected %d)", run, CountKeys(a), rej);
            Check(ok && d.empty() && rej == 0 && ProfileSettingsEqual(a, b), w, d);
        }
        if (run == 0) {
            Check(info.name == m.name && info.notes == "notes, with a semicolon and a newline" && info.machine.id == m.machine.id &&
                  info.machine.wheel == m.machine.wheel && info.machine.screens == m.machine.screens && info.modified == m.modified,
                  "round trip: name / notes (cleaned to one line) / machine / dates", info.notes);
            Check(text.find("[profile]") < text.find("[ffb]") && text.rfind("; APEXSIM settings profile", 0) == 0 && text.find("[app]") == std::string::npos,
                  "file layout: comment header, [profile] first, no [app] section");
            // second generation is byte-identical in the settings part
            std::string t2 = ProfileSerialize(b, m);
            Check(t2 == text, "serialise(load(serialise(x))) == serialise(x)");
            // spot checks with tolerance on the struct itself
            bool close = std::fabs(a.ffb.gain - b.ffb.gain) < 1e-5 * (1 + std::fabs(a.ffb.gain)) && a.ctl.steer.axis == b.ctl.steer.axis &&
                         a.ctl.brake.device == b.ctl.brake.device && std::fabs(a.audio.eq[30] - b.audio.eq[30]) < 1e-5 && a.disp.quality == b.disp.quality &&
                         a.ffb.dirSign == b.ffb.dirSign && a.assist.autoShift == b.assist.autoShift && std::fabs(a.disp.viewPitch - b.disp.viewPitch) < 1e-4;
            Check(close, "field spot checks (FFB gain, bindings, UTF-8 device name, EQ band 31, quality, direction, view pitch)");
        }
    }
    Check(true, "20 random settings sets round-tripped");
}

static void TestStore() {
    std::wstring dir = TempDir(L"profiles"), out = TempDir(L"export");
    RemoveDir(dir); RemoveDir(out);
    ProfileStore ps; ps.SetDir(dir);
    Check(ps.EnsureDir(), "profiles folder created on demand (nested)");
    CreateDirectoryW(out.c_str(), nullptr);
    MachineSig here{"1111222233334444", "MOZA R9 Base", "3 monitors, 7680x1440 (one wide surface)"};
    AppSettings a = RandomSettings();
    std::string f, err;
    bool ok = ps.Save("Bathurst / soft: FFB?", "first try", a, here, "", &f, &err);
    Check(ok && f == "Bathurst - soft- FFB-.ini", "save new: safe file name from the profile name", f + " " + err);
    std::string f2; ps.Save("Bathurst / soft: FFB?", "second", a, here, "", &f2, &err);
    Check(f2 == "Bathurst - soft- FFB- (2).ini", "save new with the same name: unique file", f2);
    ps.Refresh();
    Check(ps.List().size() == 2 && ps.Find(f) >= 0 && ps.List()[ps.Find(f)].valid && ps.List()[ps.Find(f)].notes == "first try", "list: 2 valid profiles with notes");

    AppSettings b; ProfileInfo pi; int rej = -1;
    ok = ps.Load(f, AppSettings{}, b, pi, &rej, &err);
    Check(ok && FirstDiff(a, b).empty() && rej == 0, "store: save -> load from disk equal", FirstDiff(a, b) + err);

    // unknown keys (a newer build) survive an overwrite; the created date is kept
    std::wstring p = dir + L"\\" + Utf8ToWide(f);
    std::string t = ReadAll(p);
    size_t at = t.find("[ffb]\r\n"); t.insert(at + 7, "futureKnob=0.77\r\n");
    t += "[future.section]\r\nhello=world\r\n";
    size_t cr = t.find("created="); t.replace(cr, t.find("\r\n", cr) - cr, "created=2020-01-02 03:04");
    WriteAll(p, t);
    AppSettings c = a; c.ffb.gain = 0.9;
    ok = ps.Save("ignored for overwrite", "overwritten", c, here, f, nullptr, &err);
    std::string t3 = ReadAll(p);
    Check(ok && t3.find("futureKnob=0.77") != std::string::npos && t3.find("[future.section]") != std::string::npos && t3.find("hello=world") != std::string::npos,
          "overwrite keeps unknown keys and sections from newer versions");
    Check(t3.find("created=2020-01-02 03:04") != std::string::npos && t3.find("gain=0.9") != std::string::npos, "overwrite keeps the created date, writes the new values");
    ok = ps.Load(f, AppSettings{}, b, pi, &rej, &err);
    Check(ok && std::fabs(b.ffb.gain - 0.9) < 1e-9 && rej == 0, "a file with unknown keys loads (they are ignored)");

    // rename / duplicate
    std::string fr;
    ok = ps.Rename(f, "Renamed set-up", &fr, &err);
    Check(ok && fr == "Renamed set-up.ini" && GetFileAttributesW(p.c_str()) == INVALID_FILE_ATTRIBUTES && ps.Find(fr) >= 0 && ps.List()[ps.Find(fr)].name == "Renamed set-up" &&
          ReadAll(dir + L"\\Renamed set-up.ini").find("futureKnob=0.77") != std::string::npos, "rename: new file + name, old file gone, unknown keys kept", fr);
    std::string fd;
    ok = ps.Duplicate(fr, &fd, &err);
    Check(ok && fd == "Renamed set-up (copy).ini" && ps.List().size() == 3, "duplicate", fd);

    // export / import (Carl's side: a different PC)
    std::wstring w;
    ok = ps.Export(fr, out, L"", &w, &err);
    Check(ok && w == out + L"\\APEXSIM_Renamed_set-up.ini" && ReadAll(w) == ReadAll(dir + L"\\Renamed set-up.ini"), "export for sharing: APEXSIM_<name>.ini, identical copy", WideToUtf8(w));
    std::wstring carlDir = TempDir(L"carl");
    RemoveDir(carlDir);
    ProfileStore carl; carl.SetDir(carlDir);
    std::string fi;
    ok = carl.Import(w, &fi, &err);
    Check(ok && fi == "Renamed set-up.ini" && carl.List().size() == 1 && carl.List()[0].machine.id == here.id, "import on another PC: same name, keeps the machine signature", fi + err);
    ok = carl.Import(carlDir + L"\\" + Utf8ToWide(fi), nullptr, &err);
    Check(!ok, "import of a file already in the profiles folder is refused", err);
    // a bare apexsim.ini (no [profile]) dropped in / imported: named from the file
    std::wstring bare = out + L"\\APEXSIM_my_old_settings.ini";
    WriteAll(bare, "[ffb]\r\ngain=0.5\r\n[app]\r\nsetupDone=1\r\nactiveProfile=..\\..\\evil.ini\r\n");
    ok = carl.Import(bare, &fi, &err);
    Check(ok && fi == "my old settings.ini" && ReadAll(carlDir + L"\\" + Utf8ToWide(fi)).find("[app]") == std::string::npos, "import a bare settings file: named \"my old settings\", [app] dropped", fi + err);
    WriteAll(carlDir + L"\\dropped.ini", ReadAll(w));
    WriteAll(carlDir + L"\\junk.ini", "hello\r\n");
    carl.Refresh();
    int nValid = 0; for (auto& q : carl.List()) nValid += q.valid;
    Check(carl.List().size() == 4 && nValid == 3, "files dropped into the folder are listed; a non-profile .ini is flagged invalid");

    // modified marker
    AppSettings live = a; AppSettings fs; carl.Load("Renamed set-up.ini", live, fs, pi, nullptr, &err);
    MachineSig carlPc{"9999888877776666", "Simucube 2 Pro", "1 monitor, 3440x1440"};
    bool keep = false; int cats = ProfileDefaultCats(carlPc, pi.machine, &keep);
    ProfileApply(live, fs, cats, keep);
    carl.SetActive(live, "Renamed set-up.ini", cats | (keep ? kProfileKeepStrengthBit : 0), fs);
    Check(!carl.Modified(live), "modified marker: off right after load");
    live.disp.screenWidthCm += 3;   // Display was not applied: not a change against the profile
    Check(!carl.Modified(live), "modified marker: a category that was not applied does not count");
    live.audio.master = live.audio.master > 1 ? 0.5 : 1.2;
    Check(carl.Modified(live), "modified marker: on after an audio change");
    live.audio.master = fs.audio.master;
    Check(!carl.Modified(live), "modified marker: off again when the value is put back");
    {   // start-up: InitActive re-reads the file
        AppSettings restart = live; ProfileStore again; again.SetDir(carlDir); again.Refresh(); again.InitActive(restart);
        Check(again.HaveActive() && !again.Modified(restart) && again.ActiveName() == "Renamed set-up", "active profile restored at start-up, not modified");
        AppSettings bad = live; bad.activeProfile = "..\\..\\windows\\win.ini"; again.InitActive(bad);
        Check(!again.HaveActive() && bad.activeProfile.empty(), "a path-like active profile name in apexsim.ini is rejected");
    }

    ok = ps.Delete(fd, &err);
    Check(ok && ps.List().size() == 2 && ps.Find(fd) < 0, "delete");
    RemoveDir(dir); RemoveDir(out); RemoveDir(carlDir);
    RemoveDirectoryW(TempDir(L"").c_str());
}

// every value of a parsed settings set is inside its range (clamping it again changes nothing)
static bool InRange(const AppSettings& s) { AppSettings x = s; return ClampSettings(x) == 0; }

static void TestMalicious() {
    std::string evil =
        "; a hostile profile\r\n"
        "[profile]\r\nname=Evil\x01\x02 name with \x1b[31m escapes and a very long tail " + std::string(500, 'x') + "\r\n"
        "[ffb]\r\ngain=1e300\r\nrefNm=-5\r\nmasterLimit=50\r\nroad=nan\r\nkerbs=inf\r\nslips=-inf\r\nabs=0x7fffffff\r\nlockups=1,5\r\n"
        "wheelspin=\r\nengine=   \r\ndirSign=0\r\nenabled=7\r\nsoftLock=99\r\ncenterBoost=1e-320\r\nimpacts=2e9\r\n"
        "[car]\r\nabsLevel=99999999999\r\ntcLevel=-3\r\nbrakeBias=2\r\n"
        "[display]\r\nquality=-7\r\nmode=12\r\nscreenWidthCm=abc\r\ndistanceCm=0\r\nfovScale=40\r\nseatY=-1e9\r\nviewPitch=90\r\nmsaa=64\r\nhud=5\r\n"
        "[audio]\r\nmaster=1e6\r\nengine=-1\r\n[audio.eq]\r\nband01=inf\r\nband31=-99\r\npreamp=1e30\r\n"
        "[bind.steer]\r\ndevice=" + std::string(5000, 'D') + "\r\naxis=999\r\nrest=1e12\r\n"
        "[bind.brake]\r\ndevice=bad\x07name;with=stuff\r\naxis=-50\r\n"
        "[bind.shiftUp]\r\nbutton=100000\r\n"
        "[controls]\r\nwheelBaseRotation=1e7\r\nffbDeviceMatch=\r\n"
        "[app]\r\nsetupDone=0\r\nactiveProfile=..\\..\\evil.ini\r\n"
        "[[[broken\r\n=novalue\r\nnokey\r\n\x00\xff\xfe garbage line\r\n";
    AppSettings base; base.setupDone = 3; base.activeProfile = "mine.ini";
    AppSettings out; ProfileInfo info; int rej = 0; std::string err;
    bool ok = ProfileParse(evil, base, out, &info, &rej, &err);
    Check(ok, "hostile file parses (it has APEXSIM sections)", err);
    Check(InRange(out), "hostile file: every value ends inside its range");
    char b[256];
    snprintf(b, sizeof b, "gain %.2f (<= 1.5), limit %.2f (<= 1), refNm %.1f (>= 5), soft lock %.2f, dir %d, ABS %d, TC %d, bias %.3f", out.ffb.gain, out.ffb.masterLimit, out.ffb.refNm, out.ffb.softLock,
             out.ffb.dirSign, out.absLevel, out.tcLevel, out.brakeBias);
    Check(out.ffb.gain <= 1.5 && out.ffb.masterLimit <= 1 && out.ffb.refNm >= 5 && out.ffb.softLock <= 1.5 && (out.ffb.dirSign == 1 || out.ffb.dirSign == -1) &&
          out.absLevel <= 12 && out.tcLevel >= 0 && out.brakeBias <= 0.70, "hostile FFB / car values clamped to safe ranges", b);
    Check(out.ffb.road == base.ffb.road && out.ffb.kerbs == base.ffb.kerbs && out.disp.screenWidthCm == base.disp.screenWidthCm && out.ffb.wheelspin == base.ffb.wheelspin,
          "nan / inf / empty / non-numeric values keep the current setting");
    Check(std::isfinite(out.audio.eq[0]) && out.audio.eq[30] >= -12 && out.audio.eqPre <= 12 && out.audio.master <= 1.5, "EQ and audio levels clamped");
    Check(out.ctl.steer.device.size() <= 128 && out.ctl.steer.axis <= 7 && out.ctl.brake.device.find('\x07') == std::string::npos && out.ctl.brake.axis >= -1 &&
          out.ctl.shiftUp.button <= 127 && out.ctl.wheelBaseRotation <= 3600, "binding strings length-limited / cleaned, axis and button indices in range");
    Check(out.setupDone == 3 && out.activeProfile == "mine.ini", "[app] in a shared file is ignored (setup state, active profile)");
    Check(info.name.size() <= 64 && info.name.find('\x1b') == std::string::npos, "profile name cleaned and length-limited");
    snprintf(b, sizeof b, "%d values rejected or clamped", rej);
    Check(rej >= 25, "rejected values are counted (shown in the load panel)", b);

    Check(!ProfileParse("just some text\r\nwith lines\r\n", base, out, nullptr, nullptr, &err), "a non-APEXSIM file is refused", err);
    Check(!ProfileParse("", base, out, nullptr, nullptr, &err), "an empty file is refused", err);
    std::string huge = "[ffb]\r\n" + std::string(300 * 1024, 'a');
    Check(!ProfileParse(huge, base, out, nullptr, nullptr, &err), "a 300 KB file is refused", err);

    // fuzz: random bytes and mutations of a valid profile; never crash, always in range
    ProfileMeta m; m.name = "fuzz"; std::string good = ProfileSerialize(RandomSettings(), m);
    int parsed = 0; bool allIn = true;
    for (int i = 0; i < 3000; i++) {
        std::string t;
        if (i % 3 == 0) { int n = (int)(Rnd() * 600); for (int k = 0; k < n; k++) t += (char)(Rnd() * 256); t = "[ffb]\n" + t; }
        else {
            t = good;
            int muts = 1 + (int)(Rnd() * 40);
            for (int k = 0; k < muts; k++) {
                size_t pos = (size_t)(Rnd() * t.size());
                int op = (int)(Rnd() * 4);
                if (op == 0) t[pos] = (char)(Rnd() * 256);
                else if (op == 1) t.insert(pos, 1, "0123456789.-e+=;[]\n\r nNiI"[(int)(Rnd() * 26)]);
                else if (op == 2) t.erase(pos, (size_t)(Rnd() * 8));
                else t.insert(pos, std::to_string((Rnd() - 0.5) * pow(10, Rnd() * 40)));
            }
        }
        AppSettings o;
        if (ProfileParse(t, base, o, nullptr, nullptr, nullptr)) { parsed++; if (!InRange(o)) allIn = false; }
    }
    snprintf(b, sizeof b, "3000 inputs, %d parsed", parsed);
    Check(allIn && parsed > 1000, "fuzz: no crash, every parsed result in range", b);
}

static void TestCrossPc() {
    MachineSig scot{"aaaa000011112222", "MOZA R9 Base", "3 monitors, 7680x1440 (one wide surface)"};
    MachineSig scotNewScreens{"aaaa000011112222", "MOZA R9 Base", "1 monitor, 2560x1440"};
    MachineSig carlSameWheel{"bbbb000011112222", "MOZA R9 Base", "1 monitor, 3440x1440"};
    MachineSig carl{"bbbb000011112222", "Simucube 2 Pro", "1 monitor, 3440x1440"};
    MachineSig unknown{"", "", ""};
    bool keep = true;
    const int noRig = kProfileAllCats & ~((1 << PC_Display) | (1 << PC_Controls));
    Check(ProfileDefaultCats(scot, scot, &keep) == kProfileAllCats && !keep, "same PC: every category, own FFB strength not forced");
    Check(ProfileDefaultCats(scotNewScreens, scot, &keep) == kProfileAllCats, "same PC with other screens: still every category (it is your PC)");
    Check(ProfileDefaultCats(carlSameWheel, scot, &keep) == noRig && !keep, "other PC, same wheel: all but Display & Controls, the FFB strength applies");
    Check(ProfileDefaultCats(carl, scot, &keep) == noRig && keep, "other PC, other wheel: all but Display & Controls, keep your own FFB strength");
    Check(ProfileDefaultCats(carl, unknown, &keep) == noRig && keep, "a file without a machine signature counts as another PC");

    // apply as Carl would: his screen, bindings and wheel direction stay, the rest comes over
    AppSettings scotS = RandomSettings(); scotS.ffb.dirSign = -1; scotS.disp.fullscreen = false;
    AppSettings carlS; carlS.ffb.dirSign = 1; carlS.ctl.steer.device = "Simucube 2 Pro"; carlS.ctl.steer.axis = 0; carlS.disp.screenWidthCm = 80; carlS.disp.seatY = 2;
    carlS.ffb.gain = 0.2; carlS.ffb.refNm = 40; carlS.disp.fullscreen = true;
    AppSettings before = carlS;
    int cats = ProfileDefaultCats(carl, scot, &keep);
    ProfileApply(carlS, scotS, cats, keep);
    Check(carlS.disp.screenWidthCm == before.disp.screenWidthCm && carlS.disp.seatY == before.disp.seatY && carlS.ctl.steer.device == before.ctl.steer.device &&
          carlS.ffb.dirSign == 1 && carlS.disp.fullscreen, "partial apply: Carl's screen, seat, bindings and FFB direction (and fullscreen) unchanged");
    Check(carlS.ffb.gain == 0.2 && carlS.ffb.refNm == 40 && carlS.ffb.roadTexture == scotS.ffb.roadTexture && carlS.ffb.kerbs == scotS.ffb.kerbs,
          "partial apply: FFB effect layers copied, his own strength kept");
    Check(carlS.audio.eq[5] == scotS.audio.eq[5] && carlS.disp.headLat == scotS.disp.headLat && carlS.brakeBias == scotS.brakeBias &&
          carlS.disp.quality == scotS.disp.quality && carlS.disp.viewPitch == scotS.disp.viewPitch, "partial apply: audio EQ, motion, car, graphics copied");
    AppSettings all = before; ProfileApply(all, scotS, kProfileAllCats, false);
    Check(all.disp.fullscreen == before.disp.fullscreen, "apply everything: fullscreen / windowed is never taken from a profile");
    AppSettings all2 = all; all2.disp.fullscreen = scotS.disp.fullscreen;
    Check(FirstDiff(all2, scotS).empty(), "apply everything: every other key equal", FirstDiff(all2, scotS));
}

static void TestNames() {
    Check(ProfileSafeFileName("CON") == "_CON.ini" && ProfileSafeFileName("a/b:c*d?") == "a-b-c-d-.ini" && ProfileSafeFileName("  ...  ") == "Profile.ini" &&
          ProfileSafeFileName("Carl's rig (34\")") == "Carl's rig (34-).ini" && ProfileSafeFileName("\xC3\x9C" "ber schnell") == "\xC3\x9C" "ber schnell.ini",
          "safe file names (reserved, separators, empty, UTF-8)");
}

int main() {
    SetConsoleOutputCP(CP_UTF8);
    TestRoundTrip();
    TestStore();
    TestMalicious();
    TestCrossPc();
    TestNames();
    printf("\nprofile_test: %d passed, %d failed -> %s\n", gPass, gFail, gFail ? "FAIL" : "ALL PASS");
    return gFail ? 1 : 0;
}
