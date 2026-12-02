// APEXSIM entry point: window, frame loop, cockpit camera + triple-screen projection, menus, robustness.
#include <windows.h>
#include <dbt.h>
#include <csignal>
#include <exception>

#include "imgui.h"
#include "imgui_impl_win32.h"
#include "imgui_impl_dx11.h"
#include "../render/renderer.h"
#include "../render/scene.h"
#include "../sim/sim.h"
#include "../sim/camera_motion.h"
#include "../core/ini.h"
#include "../core/log.h"
#include "ui.h"
#include "menu.h"
#include "displays.h"
#include "../audio/audio.h"
#include <algorithm>
#include <new>
#include <vector>

extern IMGUI_IMPL_API LRESULT ImGui_ImplWin32_WndProcHandler(HWND, UINT, WPARAM, LPARAM);

static Renderer gR;
static bool gResize = false; static int gW = 0, gH = 0;
static bool gQuit = false;
static bool gDevicesChanged = false, gDisplayChanged = false;

// ---- crash safety: whatever happens, the wheel must not be left with a force applied ----
static LONG WINAPI CrashFilter(EXCEPTION_POINTERS* ep) {
    Input::EmergencyStop();
    Log("CRASH: exception 0x%08lX at %p - force feedback zeroed", ep && ep->ExceptionRecord ? ep->ExceptionRecord->ExceptionCode : 0,
        ep && ep->ExceptionRecord ? ep->ExceptionRecord->ExceptionAddress : nullptr);
    LogClose();
    return EXCEPTION_EXECUTE_HANDLER;
}
static void OnTerminate() { Input::EmergencyStop(); Log("CRASH: std::terminate - force feedback zeroed"); LogClose(); _exit(3); }
static void OnSignal(int sig) { Input::EmergencyStop(); Log("CRASH: signal %d - force feedback zeroed", sig); LogClose(); _exit(3); }
static void OnPureCall() { Input::EmergencyStop(); Log("CRASH: pure virtual call - force feedback zeroed"); LogClose(); _exit(3); }

static LRESULT CALLBACK WndProc(HWND h, UINT m, WPARAM w, LPARAM l) {
    if (ImGui_ImplWin32_WndProcHandler(h, m, w, l)) return 1;
    switch (m) {
        case WM_SIZE: if (w != SIZE_MINIMIZED) { gW = LOWORD(l); gH = HIWORD(l); gResize = true; } return 0;
        case WM_SYSCOMMAND: if ((w & 0xfff0) == SC_KEYMENU) return 0; break;
        case WM_DEVICECHANGE: if (w == DBT_DEVNODES_CHANGED || w == DBT_DEVICEARRIVAL || w == DBT_DEVICEREMOVECOMPLETE) gDevicesChanged = true; break;
        case WM_DISPLAYCHANGE: gDisplayChanged = true; break;
        case WM_ENDSESSION: if (w) Input::EmergencyStop(); return 0;
        case WM_CLOSE: gQuit = true; return 0;
        case WM_DESTROY: PostQuitMessage(0); return 0;
    }
    return DefWindowProcW(h, m, w, l);
}


// ------------------------------------------------------------------------------------------------
// Screen geometry -> views. Eye space: X right, Y up, Z forward (head frame).
// Each physical screen is a rectangle; its view uses an off-axis (asymmetric) frustum through it,
// so the picture is geometrically correct for the driver's eye: true scale, true speed.
// ------------------------------------------------------------------------------------------------
struct ScreenGeo { V3 r, u, f; double l, rr, b, t, dist; };

static M4 ProjOffCenterRevInf(double l, double r, double b, double t, double n) {
    M4 p;
    p.m[0][0] = (float)(2 * n / (r - l));
    p.m[1][1] = (float)(2 * n / (t - b));
    p.m[2][0] = (float)((l + r) / (l - r));
    p.m[2][1] = (float)((t + b) / (b - t));
    p.m[2][2] = 0; p.m[2][3] = 1;
    p.m[3][2] = (float)n;
    return p;
}

static std::vector<View> MakeViews(const DisplaySettings& d, int W, int H, const Quat& headRot, const V3& eyeW,
                                   bool& triple, double& hfov, double& vfov, double& sideAng) {
    std::vector<View> out;
    double aspect = (double)W / H;
    triple = d.mode == 2 || (d.mode == 0 && aspect >= 4.0);
    int nScr = triple ? 3 : 1;
    double sw = d.screenWidthCm / 100, sh = d.screenHeightCm / 100, dist = d.distanceCm / 100, bez = d.bezelCm / 100;
    // single monitor: keep the physical height but match the actual window aspect
    double vpW = (double)W / nScr;
    if (!triple) sw = sh * vpW / H;
    double fs = d.fovScale;
    std::vector<ScreenGeo> scr;
    // centre
    scr.push_back({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, -sw / 2 * fs, sw / 2 * fs, -sh / 2 * fs, sh / 2 * fs, dist});
    sideAng = 0;
    if (triple) {
        double A = sw / 2 + 2 * bez;
        double th;
        if (d.sideAngleDeg > 0) th = d.sideAngleDeg * kDeg;
        else { double R = std::sqrt(A * A + dist * dist), phi = std::atan2(dist, A); th = std::acos(Clamp(-sw / (2 * R), -1.0, 1.0)) - phi; }
        sideAng = th / kDeg;
        // right screen: hinge P0, runs along rR
        V3 P0{A, 0, dist}, rR{std::cos(th), 0, -std::sin(th)}, fR{std::sin(th), 0, std::cos(th)};
        double lR = Dot(P0, rR), dR = Dot(P0, fR);
        ScreenGeo right{rR, {0, 1, 0}, fR, lR * fs, (lR + sw) * fs, -sh / 2 * fs, sh / 2 * fs, dR};
        V3 P0L{-A, 0, dist}, rL{std::cos(th), 0, std::sin(th)}, fL{-std::sin(th), 0, std::cos(th)};
        double lL = Dot(P0L, rL), dL = Dot(P0L, fL);
        ScreenGeo left{rL, {0, 1, 0}, fL, (lL - sw) * fs, lL * fs, -sh / 2 * fs, sh / 2 * fs, dL};
        scr = {left, scr[0], right};
    }
    // FOV report
    vfov = 2 * std::atan(sh * fs / 2 / dist) / kDeg;
    hfov = triple ? (2 * (std::atan2(sw * fs / 2, dist) + (0)) / kDeg) : 2 * std::atan(sw * fs / 2 / dist) / kDeg;
    if (triple) {
        // outer edge direction of right screen
        V3 P0{sw / 2 + 2 * bez, 0, dist}; double th = sideAng * kDeg;
        V3 edge = P0 + V3{std::cos(th), 0, -std::sin(th)} * sw;
        hfov = 2 * std::atan2(edge.x, edge.z) / kDeg;
    }
    M4 worldToEye = RigidInverse(headRot, eyeW);
    const double nearP = 0.05;
    for (int i = 0; i < nScr; i++) {
        const ScreenGeo& g = scr[i];
        M4 R = M4::Identity();
        R.m[0][0] = (float)g.r.x; R.m[1][0] = (float)g.r.y; R.m[2][0] = (float)g.r.z;
        R.m[0][1] = (float)g.u.x; R.m[1][1] = (float)g.u.y; R.m[2][1] = (float)g.u.z;
        R.m[0][2] = (float)g.f.x; R.m[1][2] = (float)g.f.y; R.m[2][2] = (float)g.f.z;
        double k = nearP / g.dist;
        View v;
        v.view = worldToEye * R;
        v.proj = ProjOffCenterRevInf(g.l * k, g.rr * k, g.b * k, g.t * k, nearP);
        v.viewProj = v.view * v.proj;
        v.vp = {(float)(vpW * i), 0, (float)vpW, (float)H, 0, 1};
        v.eye = eyeW;
        out.push_back(v);
    }
    return out;
}

// Sun direction (toward the sun; x = east, z = north) for the time-of-day presets at Bathurst (33.4 S, February).
static V3 SunForTimeOfDay(int tod, double* expo, double* haze) {
    double az, el; // azimuth from north toward east, elevation (deg)
    switch (tod) {
        case 0: az = 78; el = 16; *expo = 1.15; *haze = 1.7; break;   // morning
        case 2: az = 284; el = 7; *expo = 1.45; *haze = 1.35; break;  // golden hour
        default: az = 25; el = 58; *expo = 1.0; *haze = 1.0; break;  // midday / early afternoon
    }
    az *= kDeg; el *= kDeg;
    return Norm(V3{std::sin(az) * std::cos(el), std::sin(el), std::cos(az) * std::cos(el)});
}

static Quality QualityFromSettings(const DisplaySettings& d) {
    Quality q = Quality::Preset(std::clamp(d.quality, 0, 3));
    q.dynRes = d.dynRes; q.dynTargetFps = (float)d.dynTargetFps; q.resScale = (float)d.resScale;
    return q;
}

static void SetFullscreen(HWND hwnd, bool fs) {
    if (fs) {
        HMONITOR mon = MonitorFromWindow(hwnd, MONITOR_DEFAULTTOPRIMARY);
        MONITORINFO mi{sizeof mi}; GetMonitorInfoW(mon, &mi);
        SetWindowLongW(hwnd, GWL_STYLE, WS_POPUP | WS_VISIBLE);
        SetWindowPos(hwnd, HWND_TOP, mi.rcMonitor.left, mi.rcMonitor.top, mi.rcMonitor.right - mi.rcMonitor.left,
                     mi.rcMonitor.bottom - mi.rcMonitor.top, SWP_FRAMECHANGED | SWP_SHOWWINDOW);
    } else {
        SetWindowLongW(hwnd, GWL_STYLE, WS_OVERLAPPEDWINDOW | WS_VISIBLE);
        SetWindowPos(hwnd, HWND_TOP, 100, 100, 1600, 900, SWP_FRAMECHANGED | SWP_SHOWWINDOW);
    }
}

// Required data files: a clear message instead of a crash or a black screen when the folder is incomplete.
static bool CheckData(std::string& missing) {
    const char* req[] = {"shaders\\common.hlsli", "shaders\\lit.hlsl", "shaders\\shadow.hlsl", "shaders\\sky.hlsl", "shaders\\post.hlsl",
                         "shaders\\lighting.hlsli", "shaders\\materials.hlsli", "shaders\\materials_car.hlsli", "shaders\\materials_veg.hlsli",
                         "shaders\\vertex.hlsli", "tracks\\bathurst\\track.csv"};   // car.ini is optional (built-in defaults)
    std::string dd = DataDir();
    for (const char* r : req)
        if (GetFileAttributesA((dd + r).c_str()) == INVALID_FILE_ATTRIBUTES) missing += std::string("  data\\") + r + "\n";
    return missing.empty();
}

static std::string WindowsVersion() {
    typedef LONG(WINAPI * RtlGetVersionFn)(OSVERSIONINFOW*);
    OSVERSIONINFOW v{}; v.dwOSVersionInfoSize = sizeof v;
    if (HMODULE nt = GetModuleHandleW(L"ntdll.dll"))
        if (auto f = (RtlGetVersionFn)GetProcAddress(nt, "RtlGetVersion")) f(&v);
    char b[64]; snprintf(b, sizeof b, "Windows %lu.%lu build %lu", v.dwMajorVersion, v.dwMinorVersion, v.dwBuildNumber);
    return b;
}

// -uishots: a few demo profiles in the test profiles folder (shots\profiles), one "from another PC", one not a
// profile at all; the first is active and slightly modified so the screenshots show the marker.
static void SeedDemoProfiles(ProfileStore& ps, AppSettings& s, const DisplayInfo& di) {
    ps.EnsureDir();
    WIN32_FIND_DATAW fd;
    HANDLE h = FindFirstFileW((ps.Dir() + L"\\*.ini").c_str(), &fd);
    if (h != INVALID_HANDLE_VALUE) { do DeleteFileW((ps.Dir() + L"\\" + fd.cFileName).c_str()); while (FindNextFileW(h, &fd)); FindClose(h); }
    MachineSig here = CurrentMachine(s, di.monitors, di.monW, di.monH, di.spanned);
    std::string base, err;
    ps.Save("Bathurst baseline", "everyday set-up: wheel + triple 27in screens", s, here, "", &base, &err);
    AppSettings soft = s; soft.ffb.gain = 0.30; soft.ffb.roadTexture = 0.6; soft.ffb.kerbs = 0.7;
    ps.Save("Soft FFB for long stints", "lighter rim, less road texture", soft, here, "", nullptr, &err);
    AppSettings carl = s; carl.ffb.gain = 0.55; carl.ffb.dirSign = 1; carl.disp.mode = 1; carl.disp.screenWidthCm = 80; carl.disp.screenHeightCm = 33.5;
    carl.disp.distanceCm = 75; carl.ctl.steer.device = "Direct drive wheel"; carl.audio.eq[2] = 4;
    MachineSig other{"0123456789abcdef", "Direct drive wheel", "1 monitor, 3440x1440"};
    ps.Save("Carl's rig (34in ultrawide)", "from Carl: try the stronger FFB", carl, other, "", nullptr, &err);
    if (FILE* g = _wfopen((ps.Dir() + L"\\notes.ini").c_str(), L"wb")) { fputs("this is not a settings file\r\n", g); fclose(g); }
    ps.Refresh();
    AppSettings fs; ProfileInfo pi;
    if (ps.Load(base, s, fs, pi, nullptr, &err)) ps.SetActive(s, base, kProfileAllCats, fs);
    s.brakeBias += 0.005;   // "modified since load"
}

static void LogSettings(const AppSettings& s) {
    const DisplaySettings& d = s.disp;
    Log("settings: layout %d, screen %.1f x %.1f cm, eye %.0f cm, bezel %.1f cm, side %.1f deg, fov scale %.2f, fullscreen %d, vsync %d",
        d.mode, d.screenWidthCm, d.screenHeightCm, d.distanceCm, d.bezelCm, d.sideAngleDeg, d.fovScale, (int)d.fullscreen, (int)d.vsync);
    Log("settings: quality %d, dynamic res %d (target %.0f fps), res scale %.2f, fps goal %.0f, virtual dash %d (%.0f cm), hud %d, tod %d",
        d.quality, (int)d.dynRes, d.dynTargetFps, d.resScale, d.fpsTarget, d.virtualDash, d.virtualDashCm, d.hud, d.timeOfDay);
    Log("settings: ffb %s gain %.2f ref %.1f Nm dir %d, wheelbase rotation %.0f, steer bound %d (%s), throttle %d, brake %d, assists sens %.2f cs %.2f autoshift %d, abs %d tc %d, setupDone %d",
        s.ffb.enabled ? "on" : "off", s.ffb.gain, s.ffb.refNm, s.ffb.dirSign, s.ctl.wheelBaseRotation, (int)s.ctl.steer.Valid(), s.ctl.steer.device.c_str(),
        (int)s.ctl.throttle.Valid(), (int)s.ctl.brake.Valid(), s.assist.steerSpeedSens, s.assist.counterSteer, s.assist.autoShift, s.absLevel, s.tcLevel, s.setupDone);
}

int WINAPI wWinMain(HINSTANCE hi, HINSTANCE, PWSTR cmd, int) {
    SetUnhandledExceptionFilter(CrashFilter);
    std::set_terminate(OnTerminate);
    signal(SIGABRT, OnSignal);
    _set_purecall_handler(OnPureCall);
    SetProcessDpiAwarenessContext(DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2);
    LogOpen(UserDir() + "apexsim.log");
    Log("APEXSIM %s (built %s %s), %s", APEXSIM_VERSION, __DATE__, __TIME__, WindowsVersion().c_str());
    {
        char cl[512] = {}; WideCharToMultiByte(CP_UTF8, 0, cmd ? cmd : L"", -1, cl, sizeof cl - 1, nullptr, nullptr);
        Log("command line: \"%s\", data folder: %s", cl, DataDir().c_str());
    }
    AppSettings settings; settings.Load();
    Log("settings file %s: %s", (UserDir() + "apexsim.ini").c_str(), settings.loaded ? "loaded" : "not found (defaults, first run)");
    auto flag = [&](const wchar_t* f) { return cmd && wcsstr(cmd, f) != nullptr; };
    // -test: windowed, FFB off, settings not saved. -autodrive: autopilot. -shots: screenshots + log, then exit.
    // -triple: force triple-screen layout (test window is 3:0.56 wide). -uishots: menu / wizard screenshots, then exit.
    bool test = flag(L"-test"), autodrive = flag(L"-autodrive"), shots = flag(L"-shots"), tripleTest = flag(L"-triple");
    const bool uiShots = flag(L"-uishots"), wizardTest = flag(L"-wizard"), robust = flag(L"-robust"), mirrorCheck = flag(L"-mirrorcheck");
    bool mirrorDone = false; const bool frameSeq = flag(L"-frameseq"); int seqN = 0;
    if (uiShots) test = true;
    if (flag(L"-windowed") || test) settings.disp.fullscreen = false;
    if (test) settings.ffb.enabled = false;
    if (test) settings.readOnly = true;
    if (tripleTest) settings.disp.mode = 2;
    // -bench WxH: offscreen render at WxH, autodrive, cycle the quality presets, log fps / GPU ms per preset.
    int benchW = 0, benchH = 0;
    if (const wchar_t* p = cmd ? wcsstr(cmd, L"-bench ") : nullptr) {
        swscanf(p + 7, L"%dx%d", &benchW, &benchH);
        if (benchW < 64 || benchH < 64) benchW = benchH = 0;
    }
    const bool bench = benchW > 0;
    // -shotres WxH (test shots): render offscreen at that size (e.g. the 7680x1440 triple) without the bench cycle
    if (const wchar_t* p = cmd ? wcsstr(cmd, L"-shotres ") : nullptr) {
        if (!bench) swscanf(p + 9, L"%dx%d", &benchW, &benchH);
        if (benchW < 64 || benchH < 64) benchW = benchH = 0;
        else settings.disp.mode = 0;
    }
    int benchLock = -1;   // -benchpreset N: the whole lap at one preset (profiling)
    if (const wchar_t* p = cmd ? wcsstr(cmd, L"-benchpreset ") : nullptr) benchLock = std::clamp(_wtoi(p + 13), 0, 3);
    if (bench) { test = true; autodrive = true; settings.disp.fullscreen = false; settings.ffb.enabled = false; settings.disp.vsync = false; settings.disp.dynRes = false; settings.disp.mode = 0; settings.readOnly = true; }
    if (const wchar_t* p = cmd ? wcsstr(cmd, L"-preset ") : nullptr) settings.disp.quality = std::clamp(_wtoi(p + 8), 0, 3);
    if (const wchar_t* p = cmd ? wcsstr(cmd, L"-tod ") : nullptr) settings.disp.timeOfDay = std::clamp(_wtoi(p + 5), 0, 2);
    if (const wchar_t* p = cmd ? wcsstr(cmd, L"-hud ") : nullptr) settings.disp.hud = std::clamp(_wtoi(p + 5), -1, 1);
    if (const wchar_t* p = cmd ? wcsstr(cmd, L"-vdash ") : nullptr) settings.disp.virtualDash = std::clamp(_wtoi(p + 7), -1, 1);
    if (test && !flag(L"-dynres")) settings.disp.dynRes = false;   // test shots / logs: fixed resolution unless asked
    const bool multiPass = flag(L"-multipass");
    // -camlook yaw,pitch (deg, + = right / down): turn the view for inspection shots (not a driving option)
    double camYaw = 0, camPitch = 0;
    if (const wchar_t* p = cmd ? wcsstr(cmd, L"-camlook ") : nullptr) swscanf(p + 9, L"%lf,%lf", &camYaw, &camPitch);
    // -nomodel: ignore the local car model (procedural cockpit), e.g. for A/B benchmarks
    if (flag(L"-nomodel")) _putenv("APEXSIM_NOMODEL=1");
    const bool quick = flag(L"-quick");
    // -fovscale X: widen the view for inspecting the cockpit in test screenshots (not geometrically correct)
    if (const wchar_t* p = cmd ? wcsstr(cmd, L"-fovscale ") : nullptr) settings.disp.fovScale = Clamp(_wtof(p + 10), 0.5, 3.0);
    // -seat x,y,z: eye offset (cm) for inspection shots
    if (const wchar_t* p = cmd ? wcsstr(cmd, L"-seat ") : nullptr) swscanf(p + 6, L"%lf,%lf,%lf", &settings.disp.seatX, &settings.disp.seatY, &settings.disp.seatZ);
    double startAt = -1;   // -at <s>: start at that distance along the track (inspection)
    if (const wchar_t* p = cmd ? wcsstr(cmd, L"-at ") : nullptr) startAt = _wtof(p + 4);

    std::string missing;
    if (!CheckData(missing)) {
        std::string msg = "APEXSIM cannot find some of its data files:\n\n" + missing +
                          "\nLooked in: " + DataDir() + "\n\nExtract the whole APEXSIM folder from the zip (APEXSIM.exe and the data folder side by side) and start it again.";
        Log("fatal: missing data files:\n%s", missing.c_str());
        if (!test) MessageBoxA(nullptr, msg.c_str(), "APEXSIM - data files missing", MB_ICONERROR);
        LogClose();
        return 2;
    }

    WNDCLASSEXW wc{sizeof wc}; wc.style = CS_HREDRAW | CS_VREDRAW; wc.lpfnWndProc = WndProc; wc.hInstance = hi;
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW); wc.lpszClassName = L"APEXSIM";
    wc.hIcon = LoadIcon(nullptr, IDI_APPLICATION);
    RegisterClassExW(&wc);
    HWND hwnd = CreateWindowExW(0, L"APEXSIM", L"APEXSIM", WS_OVERLAPPEDWINDOW, 100, 100, 1600, 900, nullptr, nullptr, hi, nullptr);
    SetFullscreen(hwnd, settings.disp.fullscreen);
    if (test) { RECT rc{0, 0, bench ? 640 : (tripleTest ? 2880 : 1600), bench ? 120 : (tripleTest ? 540 : 900)}; AdjustWindowRect(&rc, WS_OVERLAPPEDWINDOW, FALSE);
                SetWindowPos(hwnd, HWND_TOP, 40, 40, rc.right - rc.left, rc.bottom - rc.top, SWP_SHOWWINDOW); }
    ShowWindow(hwnd, SW_SHOW);

    const int debugView = [&] { const wchar_t* p = cmd ? wcsstr(cmd, L"-debugview ") : nullptr; return p ? _wtoi(p + 11) : 0; }();
    if (!gR.Init(hwnd, QualityFromSettings(settings.disp), benchW, benchH)) {
        Log("fatal: renderer: %s", gR.LastError().c_str());
        if (test) { FILE* e = fopen("render_error.txt", "w"); if (e) { fputs(gR.LastError().c_str(), e); fclose(e); } }
        else MessageBoxA(hwnd, ("The renderer could not start:\n\n" + gR.LastError() + "\n\nAPEXSIM needs a Direct3D 11 graphics card with an up-to-date driver.").c_str(), "APEXSIM - renderer failed", MB_ICONERROR);
        LogClose();
        return 1;
    }
    gR.ForceMultiPass(multiPass);
    gR.SetDebugView(debugView);
    Log("GPU: %s, %zu MB, %s, window %d x %d", gR.AdapterName().c_str(), gR.AdapterVramMB(), gR.MultiViewSupported() ? "single-pass multi-view" : "multi-pass views", gR.Width(), gR.Height());
    DisplayInfo dinfo = QueryDisplay(hwnd);
    {   // frame pacing: with v-sync and no G-SYNC / FreeSync, fps below this rate alternates 1- and 2-refresh frames (judder)
        DEVMODEW dm{}; dm.dmSize = sizeof dm;
        if (EnumDisplaySettingsW(nullptr, ENUM_CURRENT_SETTINGS, &dm)) Log("display refresh %lu Hz, v-sync %d (interval %d)", dm.dmDisplayFrequency, (int)settings.disp.vsync, settings.disp.vsyncInterval);
    }
    Log("display: %d monitor(s), this one %d x %d (%.0f x %.0f cm reported)%s", dinfo.monitors, dinfo.monW, dinfo.monH, dinfo.monWcm, dinfo.monHcm, dinfo.spanned ? ", spanned (Surround/Eyefinity)" : "");
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::GetIO().IniFilename = nullptr;
    UiInitFonts();
    ImGui_ImplWin32_Init(hwnd);
    ImGui_ImplDX11_Init(gR.Device(), gR.Ctx());

    // -track <name>: folder under data/tracks (default bathurst), or "test" for the built-in flat circuit
    std::string trackName = "bathurst";
    if (const wchar_t* p = cmd ? wcsstr(cmd, L"-track ") : nullptr) {
        p += 7; while (*p == L' ') p++;
        trackName.clear(); while (*p && *p != L' ') trackName += (char)*p++;
    }
    Track track; std::string trackErr;
    if (trackName == "test" || !LoadTrack(DataDir() + "tracks\\" + trackName + "\\", track, trackErr)) {
        if (trackName != "test") {
            Log("track '%s' failed: %s - using the test circuit", trackName.c_str(), trackErr.c_str());
            if (test) { FILE* e = fopen("track_error.txt", "w"); if (e) { fputs(trackErr.c_str(), e); fclose(e); } }
            else MessageBoxA(hwnd, ("The track data could not be loaded:\n" + trackErr + "\n\nUsing the flat test circuit instead.").c_str(), "APEXSIM - track", MB_ICONWARNING);
        }
        track = MakeTestTrack();
        trackName = "test";
    }
    Log("track: %s, %.0f m, racing line: %s, surface map %d rows (hash %08x)", track.name.c_str(), track.length, track.lineNote.c_str(), track.surf.Rows(), track.surf.Hash());
    Log("track: %s, %.0f m, %d walls, terrain %dx%d", track.name.c_str(), track.length, (int)track.walls.size(), track.hfNx, track.hfNz);
    bool flatTest = track.hf.empty();
    CarParams cp; cp.Load(DataDir() + "cars\\bmw_m4_gt3\\car.ini");
    Scene scene;
    {
        double t0 = QpcSeconds();
        scene.Build(gR, track, cp);
        Log("scene built in %.2f s", QpcSeconds() - t0);
    }

    // audio: never fatal (no device = silent, retried). Test runs play quietly on the speakers.
    if (test) settings.audio.master = std::min(settings.audio.master, 0.2);
    static Audio audio;
    bool audioOk = audio.Init(); audio.SetSettings(settings.audio);
    Log("audio: %s%s", audioOk ? "default output device open" : "no output device (silent; retried every 5 s)", audioOk && audio.SamplesLoaded() > 0 ? ", optional local recordings loaded" : ", procedural synth");
    Sim sim; sim.SetAudio(&audio);
    if (!test) sim.SetBestFile(UserDir() + "personal_best_" + trackName + ".txt");
    if (startAt >= 0) sim.SetStartS(startAt);
    sim.SetPassiveInput(test);   // test / bench runs never take the wheel exclusively (a game may be using it)
    sim.Start(hwnd, &track, cp, settings);
    if (autodrive) sim.SetAutodrive(true);
    LogSettings(settings);
    // Screenshots: by time on the test circuit; on a real track at named places on the first lap, then
    // the run continues until the second (flying) lap is complete.
    const double shotTimes[] = {4, 12, 25, 45, 70, 125};
    struct ShotAt { double s; const wchar_t* name; };
    const ShotAt shotPlaces[] = {{330, L"hell"}, {1100, L"mountain"}, {1950, L"cutting"}, {2870, L"mcphillamy"},
                                 {3330, L"skyline"}, {3530, L"dipper"}, {3890, L"forrests"}, {4700, L"conrod_crest"},
                                 {5480, L"chase"}, {6060, L"murrays"}};
    int shotIdx = 0; double tStart = QpcSeconds(), logT = 0;
    FILE* tlog = nullptr;
    if (shots || uiShots) { CreateDirectoryW((std::wstring(L"shots")).c_str(), nullptr); }
    if (shots) tlog = _wfopen(L"shots\\log.txt", L"w");
    if (tlog) fprintf(tlog, "track=%s length=%.0f walls=%d terrain=%dx%d\n", track.name.c_str(), track.length, (int)track.walls.size(), track.hfNx, track.hfNz);

    int benchPreset = -1, benchSkip = 0, benchShotPending = -1; bool benchShot[4] = {};
    std::vector<double> benchFrame[4], benchGpu[4]; std::vector<int> benchGpuLag; long long benchDraws[4] = {}; int benchDrawN[4] = {};
    int frameNo = 0; double gpuAcc = 0; int gpuN = 0; double cpuAcc = 0; int cpuN = 0; std::vector<double> benchCpu[4]; double benchPass[4][5] = {};
    if (bench) CreateDirectoryW(L"shots", nullptr);
    SimStatus lastSt;
    UiContext ui; ui.sim = &sim; ui.settings = &settings; ui.carParams = &cp; ui.audioRunning = audio.Running();
    Menu menu;
    MenuContext mc; mc.sim = &sim; mc.settings = &settings; mc.carParams = &cp; mc.renderer = &gR; mc.display = dinfo;
    mc.trackName = trackName == "bathurst" ? "Mount Panorama" : track.name; mc.gpuName = gR.AdapterName();
    // settings profiles: profiles\ next to the exe. Test runs use shots\profiles (never the player's own folder;
    // -uishots fills it with demo profiles) and export to shots\profiles_export instead of the Desktop.
    ProfileStore profiles;
    {
        wchar_t exe[MAX_PATH] = {}, cwd[MAX_PATH] = {};
        GetModuleFileNameW(nullptr, exe, MAX_PATH); GetCurrentDirectoryW(MAX_PATH, cwd);
        std::wstring exeDir = exe; exeDir = exeDir.substr(0, exeDir.find_last_of(L"\\/"));
        profiles.SetDir(test ? std::wstring(cwd) + L"\\shots\\profiles" : exeDir + L"\\profiles");
        if (test) { mc.profileExportDir = std::wstring(cwd) + L"\\shots\\profiles_export"; CreateDirectoryW(L"shots", nullptr); CreateDirectoryW(mc.profileExportDir.c_str(), nullptr); }
        if (uiShots) SeedDemoProfiles(profiles, settings, mc.display);
        profiles.Refresh();
        profiles.InitActive(settings);
        mc.profiles = &profiles;
        sim.SetSettings(settings);
        Log("profiles: %d in %s, active: %s", (int)profiles.List().size(), WideToUtf8(profiles.Dir()).c_str(),
            profiles.HaveActive() ? settings.activeProfile.c_str() : "none");
    }
    if (!test) menu.Open(settings.setupDone ? Menu::Screen::Main : Menu::Screen::Wizard);
    if (wizardTest) menu.Open(Menu::Screen::Wizard);
    bool menuWasActive = false;
    double lastT = QpcSeconds(), fpsAcc = 0; int fpsN = 0;
    bool prevF1 = false, prevF5 = false, prevP = false, prevF11 = false, prevEsc = false;
    double devChangeT = -1, audioCheckT = QpcSeconds(), devLogT = QpcSeconds() + 1.5;
    bool pausedByMinimize = false;
    int uiShot = 0; double uiShotT = QpcSeconds() + 1.5;
    // -motionshots (with -shots on Bathurst): at the peak of a cue (braking into Hell Corner, the Dipper
    // compression, the Chase) one shot with head + body motion, the next frame the same place with a rigid
    // camera (no head motion, physical body roll/pitch), and the numbers in the log.
    const bool motionShots = flag(L"-motionshots");
    // -speedshots (with -test -autodrive): road / verge / shadow inspection shots at fixed places on the first lap,
    // each with its own look direction (yaw, pitch deg, + = right / down), then exit. Eye height is logged.
    const bool speedShots = flag(L"-speedshots");
    int speedShotIdx = 0, speedShotArmed = 0;
    bool motionShotRigid = false; int motionShotIdx = 0; double motionPk = 0; int motionPkFrames = 0;
    struct HeadView { V3 hm; double headRoll = 0, headPitch = 0, bodyRoll = 0, bodyPitch = 0, physRoll = 0, physPitch = 0; } lastHead;
    double headMax[7] = {};   // run maxima: |sway| |heave| |surge| (m), |head roll| |head pitch| |body roll| |body pitch| (deg)

    // Device lost (driver reset / GPU removed): rebuild the renderer, the GPU side of the scene and ImGui's DX11 backend.
    auto rebuildRenderer = [&]() -> bool {
        HRESULT why = gR.Device() ? gR.Device()->GetDeviceRemovedReason() : S_OK;
        Log("renderer: device lost (reason 0x%08lX) - rebuilding", (unsigned long)why);
        ImGui_ImplDX11_Shutdown();
        gR.Shutdown(); gR.~Renderer(); new (&gR) Renderer();
        scene.~Scene(); new (&scene) Scene();
        if (!gR.Init(hwnd, QualityFromSettings(settings.disp), benchW, benchH)) { Log("renderer: rebuild failed: %s", gR.LastError().c_str()); return false; }
        gR.ForceMultiPass(multiPass); gR.SetDebugView(debugView);
        scene.Build(gR, track, cp);
        ImGui_ImplDX11_Init(gR.Device(), gR.Ctx());
        Log("renderer: rebuilt on %s", gR.AdapterName().c_str());
        return true;
    };

    while (!gQuit) {
        MSG msg;
        while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE)) {
            if (msg.message == WM_QUIT) gQuit = true;
            TranslateMessage(&msg); DispatchMessageW(&msg);
        }
        if (gQuit) break;
        double nowQ = QpcSeconds();
        // ---- robustness: device hot-plug, monitor changes, audio device, minimised window, GPU loss ----
        if (gDevicesChanged) { gDevicesChanged = false; devChangeT = nowQ + 1.0; }
        if (devChangeT > 0 && nowQ > devChangeT) { devChangeT = -1; sim.Rescan(); Log("input: devices changed - rescanning"); devLogT = nowQ + 1.0; }
        if (devLogT > 0 && nowQ > devLogT) {
            devLogT = -1;
            for (auto& d : sim.Devices()) Log("input device: %s%s", d.name.c_str(), d.ffb ? " [force feedback]" : "");
            SimStatus s0 = sim.Status();
            Log("input: force-feedback wheel %s", s0.haveFfb ? s0.ffbDevice.c_str() : "none");
        }
        if (gDisplayChanged) {
            gDisplayChanged = false;
            if (settings.disp.fullscreen) SetFullscreen(hwnd, true);
            mc.display = QueryDisplay(hwnd);
            Log("display changed: %d monitor(s), %d x %d", mc.display.monitors, mc.display.monW, mc.display.monH);
        }
        if (nowQ - audioCheckT > 5.0) {
            audioCheckT = nowQ;
            if (settings.audio.enabled && !audio.Healthy()) {
                bool was = audio.Running();
                audio.Shutdown();
                bool ok = audio.Init(); audio.SetSettings(settings.audio);
                if (ok || was) Log("audio: output device %s", ok ? "(re)opened" : "lost");
                ui.audioRunning = mc.audioRunning = ok;
            }
        }
        if (IsIconic(hwnd) && !bench) {
            if (!test && !sim.Paused()) { sim.SetPaused(true); pausedByMinimize = true; }
            if (robust && nowQ - tStart > 21) ShowWindow(hwnd, SW_RESTORE);
            Sleep(30);
            continue;
        } else if (pausedByMinimize) { pausedByMinimize = false; if (!menu.Active()) sim.SetPaused(false); }
        // -robust: scripted faults while the autopilot drives (GPU device lost, input rescan / wheel replug,
        // audio device gone, window resizes); every one must recover without a crash. Then exit at 26 s.
        if (robust) {
            static int step = 0; double el = nowQ - tStart;
            if (step == 0 && el > 6) { step++; gR.SimulateDeviceLost(); Log("test: simulating a lost GPU device"); }
            else if (step == 1 && el > 9) { step++; sim.Rescan(); Log("test: input rescan (wheel unplug / replug path)"); }
            else if (step == 2 && el > 11) { step++; audio.Shutdown(); audioCheckT = nowQ - 4.0; Log("test: audio device closed (as if unplugged)"); }
            else if (step == 3 && el > 15) { step++; SetWindowPos(hwnd, nullptr, 0, 0, 1280, 720, SWP_NOMOVE | SWP_NOZORDER); Log("test: window resized to 1280x720"); }
            else if (step == 4 && el > 17) { step++; SetWindowPos(hwnd, nullptr, 0, 0, 1700, 500, SWP_NOMOVE | SWP_NOZORDER); Log("test: window resized to 1700x500"); }
            else if (step == 5 && el > 19) { step++; ShowWindow(hwnd, SW_MINIMIZE); Log("test: minimised"); }
            else if (step == 6 && el > 21) { step++; ShowWindow(hwnd, SW_RESTORE); Log("test: restored"); }
            else if (step == 7 && el > 24) { step++; SimStatus s9 = sim.Status(); Log("test: robust run OK, speed %.0f km/h, audio %d, resets %d", s9.tel.speed * 3.6, (int)audio.Healthy(), s9.resets); }
            else if (step == 8 && el > 26) gQuit = true;
        }
        if (gR.DeviceLost()) {
            if (!rebuildRenderer()) {
                if (!test) MessageBoxA(hwnd, "The graphics device was lost and could not be restarted.\nPlease restart APEXSIM (see apexsim.log).", "APEXSIM", MB_ICONERROR);
                break;
            }
            gResize = false;
        }
        if (gResize) { gR.Resize(gW, gH); gResize = false; mc.display = QueryDisplay(hwnd); }

        // hotkeys
        bool fg = GetForegroundWindow() == hwnd;
        auto key = [&](int vk, bool& prev) { bool d = fg && (GetAsyncKeyState(vk) & 0x8000); bool e = d && !prev; prev = d; return e; };
        const bool typing = ImGui::GetIO().WantTextInput;
        if (key(VK_F1, prevF1)) ui.showPanels = !ui.showPanels;
        if (key(VK_ESCAPE, prevEsc) && !typing) { if (ui.showPanels && !menu.Active()) ui.showPanels = false; else menu.OnEscape(); }
        if (key(VK_F5, prevF5)) sim.ResetCar();
        if (key('P', prevP) && !typing && !menu.Active()) sim.SetPaused(!sim.Paused());
        if (key(VK_F11, prevF11)) { settings.disp.fullscreen = !settings.disp.fullscreen; SetFullscreen(hwnd, settings.disp.fullscreen); }
        // menus pause the car (not in test runs)
        if (menu.Active() != menuWasActive) {
            if (menu.Active() && !test && !sim.Paused()) { sim.SetPaused(true); menu.pausedByMenu = true; }
            if (!menu.Active()) {
                if (menu.pausedByMenu) { sim.SetPaused(false); menu.pausedByMenu = false; }
                if (!test) settings.Save();
                ui.hintUntil = ImGui::GetTime() + 8;
            }
            menuWasActive = menu.Active();
        }
        {   // menu navigation with keyboard / gamepad only while a menu is open (driving keys stay free otherwise)
            ImGuiIO& io = ImGui::GetIO();
            if (menu.Active()) io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard | ImGuiConfigFlags_NavEnableGamepad;
            else io.ConfigFlags &= ~(ImGuiConfigFlags_NavEnableKeyboard | ImGuiConfigFlags_NavEnableGamepad);
        }

        double now = QpcSeconds(), dtF = now - lastT; lastT = now;
        fpsAcc += dtF; fpsN++;
        if (fpsAcc > 0.5) { ui.fps = fpsN / fpsAcc; ui.frameMs = fpsAcc / fpsN * 1000; fpsAcc = 0; fpsN = 0; }

        // pick up changes made on the sim side (binding detection, ABS/TC buttons, calibration)
        if (sim.HasChanges()) { bool ro = settings.readOnly; settings = sim.GetSettings(); settings.readOnly = ro; }

        RenderState rs = sim.Sample();
        SimStatus st = sim.Status();
        lastSt = st;

        // camera: eye in the car + seat offsets + head motion + body roll / pitch visibility
        const DisplaySettings& d = settings.disp;
        const bool rigidCam = motionShotRigid;   // -motionshots: the comparison frame without any of it
        // Body roll / pitch visibility, gaze stabilisation, head motion and camera vibration: one composition
        // shared with physics_test (src/sim/camera_motion.h), fed by the 1 kHz sim-thread filters
        // (head_motion.h). The view's rotation carries only low-frequency motion; the fast ride is translation.
        CamMotionSettings cms;
        cms.bodyMotion = d.bodyMotion; cms.headMotion = d.headMotion; cms.headLat = d.headLat; cms.headLon = d.headLon;
        cms.headVert = d.headVert; cms.camShake = d.camShake; cms.rigid = rigidCam;
        CamMotionIn cmi; cmi.pos = rs.pos; cmi.rot = rs.rot; cmi.bodyRoll = rs.bodyRoll; cmi.bodyPitch = rs.bodyPitch;
        cmi.stabPitch = rs.stabPitch; cmi.stabRoll = rs.stabRoll; cmi.headD = rs.headD;
        cmi.vibPitch = rs.vibPitch; cmi.vibRoll = rs.vibRoll; cmi.vibHeave = rs.vibHeave;
        const CamMotionOut cmo = ComposeCameraMotion(cmi, cms, cp);
        rs.pos = cmo.pos; rs.rot = cmo.rot;   // the car is drawn with the visible body roll / pitch
        const V3 eyeB = scene.EyeBase(cp);   // the real car model has its own eye point (M6)
        V3 eyeL{eyeB.x + d.seatX / 100, eyeB.y + d.seatY / 100, eyeB.z + d.seatZ / 100};
        V3 hm = cmo.hm; Quat headRot = cmo.headRot;
        const double headRollDeg = cmo.headRollDeg, headPitchDeg = cmo.headPitchDeg, bodyRollDeg = cmo.bodyRollDeg, bodyPitchDeg = cmo.bodyPitchDeg;
        const double physRollDeg = cmo.physRollDeg, physPitchDeg = cmo.physPitchDeg;
        lastHead = {hm, headRollDeg, headPitchDeg, bodyRollDeg, bodyPitchDeg, physRollDeg, physPitchDeg};
        if (!rigidCam) {
            const double hv[7] = {hm.x, hm.y, hm.z, headRollDeg, headPitchDeg, bodyRollDeg, bodyPitchDeg};
            for (int k = 0; k < 7; k++) headMax[k] = std::max(headMax[k], std::fabs(hv[k]));
        }
        // View pitch ("chin down" / up): turns the head about the eye, screens and all, so the triple-screen
        // geometry stays correct (Settings > Display). Look to apex (off by default): the head turns toward
        // where the front wheels point, about the point ~20 m ahead on the arc (steer x 3.4), smoothed 0.25 s.
        {
            static double apexYaw = 0;
            const double wheels = 0.5 * (rs.steer[FL] + rs.steer[FR]) / kDeg;
            const double want = Clamp(d.apexLook, 0.0, 1.0) * Clamp(wheels * 3.4, -15.0, 15.0);
            apexYaw += (want - apexYaw) * Clamp(dtF / 0.25, 0.0, 1.0);
            if (std::fabs(apexYaw) > 1e-4) headRot = headRot * Quat::AxisAngle({0, 1, 0}, apexYaw * kDeg);
            if (d.viewPitch != 0) headRot = headRot * Quat::AxisAngle({1, 0, 0}, -Clamp(d.viewPitch, -15.0, 10.0) * kDeg);
        }
        V3 eyeW = rs.pos + rs.rot.Rot(eyeL + hm);
        if (camYaw != 0 || camPitch != 0) headRot = headRot * Quat::AxisAngle({0, 1, 0}, camYaw * kDeg) * Quat::AxisAngle({1, 0, 0}, camPitch * kDeg);
        // ---- benchmark: cycle presets in 2 s slices over a lap, collect frame + GPU times per preset ----
        if (bench) {
            double el = now - tStart;
            if (el > 4.0) {
                int slice = (int)((el - 4.0) / 2.0);
                int want = benchLock >= 0 ? benchLock : slice % 4;
                if (want != benchPreset) {
                    benchPreset = want; benchSkip = 8;
                    Quality q = Quality::Preset(want); gR.SetQuality(q);
                }
                if (benchSkip > 0) benchSkip--;
                else benchFrame[benchPreset].push_back(dtF * 1000.0);
                if (!benchShot[benchPreset] && benchSkip == 0 && slice >= 4 + benchPreset) {
                    benchShot[benchPreset] = true; benchShotPending = benchPreset;
                }
                if (st.laps >= 1 || el > 200) gQuit = true;
            }
        }
        FrameParams fp;
        bool triple; double hf, vf, sa;
        fp.views = MakeViews(d, gR.Width(), gR.Height(), headRot, eyeW, triple, hf, vf, sa);
        double todExpo = 1, todHaze = 1;
        fp.sunDir = SunForTimeOfDay(d.timeOfDay, &todExpo, &todHaze);
        fp.exposure = d.exposure * todExpo; fp.time = now - tStart;
        fp.haze = todHaze * d.haze; fp.cloudCover = d.cloudCover;
        fp.altitude = eyeW.y + track.elevBaseAsl;
        ui.triple = triple; ui.hfovDeg = hf; ui.vfovDeg = vf; ui.sideAngleDeg = sa;
        ui.centerW = triple ? gR.Width() / 3.0f : (float)gR.Width();
        ui.centerX = triple ? ui.centerW : 0; ui.height = (float)gR.Height();
        if (gR.Offscreen()) { ui.centerW = (float)gR.Width(); ui.centerX = 0; }
        ui.hudOn = d.HudOn(triple); ui.hudDelta = d.hudDelta; ui.menuOpen = menu.Active();
        mc.triple = triple; mc.hfovDeg = hf; mc.vfovDeg = vf; mc.sideAngleDeg = sa;
        mc.centerX = ui.centerX; mc.centerW = ui.centerW; mc.height = ui.height; mc.fps = ui.fps; mc.audioRunning = audio.Running();
        {   // virtual dash offset: auto = the display centre ~2 deg inside the bottom edge of a single screen
            double lift = 0;
            if (d.virtualDash == 1) lift = d.virtualDashCm / 100.0;
            else if (d.virtualDash < 0 && !triple) lift = std::min(0.22, scene.DashLiftFor(vf * 0.5 - 2.0));
            scene.SetDashLift(lift); mc.dashLiftCm = lift * 100;
        }
        // door mirrors follow the seat (auto-aim) + the driver's trims (+ yaw = outward on each side)
        scene.SetEyeOffset(V3{d.seatX / 100, d.seatY / 100, d.seatZ / 100});
        scene.SetMirrorTrim(1, -d.mirrorYawL, d.mirrorPitchL);
        scene.SetMirrorTrim(2, d.mirrorYawR, d.mirrorPitchR);

        ImGui_ImplDX11_NewFrame(); ImGui_ImplWin32_NewFrame(); ImGui::NewFrame();
        double cpu0 = QpcSeconds();
        gR.Begin(fp);
        scene.Draw(gR, rs, cp, st);
        if ((frameNo & 1) == 0 || ui.fps < 90) RenderCarDisplays(gR, st, cp);   // car screens: every 2nd frame at high fps
        gR.End();
        double cpuMs = (QpcSeconds() - cpu0) * 1000;
        cpuAcc += cpuMs; cpuN++;
        if (cpuN >= 30) { ui.cpuMs = cpuAcc / cpuN; cpuAcc = 0; cpuN = 0; }
        if (bench && benchPreset >= 0 && benchSkip == 0) benchCpu[benchPreset].push_back(cpuMs);
        if (bench) {
            // GPU ms for the frame finished kTq frames ago belongs to the preset that was active then
            benchGpuLag.push_back(benchSkip == 0 ? benchPreset : -1);
            if (benchGpuLag.size() > 4) {
                int pr = benchGpuLag.front(); benchGpuLag.erase(benchGpuLag.begin());
                if (pr >= 0 && gR.GpuMs() > 0) { benchGpu[pr].push_back(gR.GpuMs()); benchDraws[pr] += gR.DrawCalls(); benchDrawN[pr]++; const GpuTimes& g = gR.Gpu(); benchPass[pr][0] += g.sky; benchPass[pr][1] += g.shadows; benchPass[pr][2] += g.mirrors; benchPass[pr][3] += g.main; benchPass[pr][4] += g.post; }
            }
            if (benchShotPending >= 0) {
                const char* nm[4] = {"low", "medium", "high", "ultra"};
                wchar_t p[96]; swprintf(p, 96, L"shots\\bench_%dx%d_%S.png", benchW, benchH, nm[benchShotPending]);
                gR.SaveScreenshot(p); benchShotPending = -1;
                benchSkip = 3;   // the PNG encode stalls this frame: keep it out of the statistics
            }
        }
        frameNo++;

        gpuAcc += gR.GpuMs(); gpuN++;
        if (gpuN >= 30) { ui.gpu = gR.Gpu(); ui.gpu.total = gpuAcc / gpuN; gpuAcc = 0; gpuN = 0; }
        ui.drawCalls = gR.DrawCalls(); ui.resScale = gR.ResScale(); ui.multiView = gR.MultiViewSupported() && !multiPass;
        UiDrawHud(ui, st);
        ui.settingsChanged = false;
        UiDrawPanels(ui, st);
        mc.settingsChanged = mc.qualityChanged = false;
        menu.Draw(mc, st);
        menu.Frame(mc);
        if (mc.quit) gQuit = true;
        if (mc.toggleFullscreen) { mc.toggleFullscreen = false; settings.disp.fullscreen = !settings.disp.fullscreen; SetFullscreen(hwnd, settings.disp.fullscreen); }
        if (ui.settingsChanged || mc.settingsChanged) { sim.SetSettings(settings); audio.SetSettings(settings.audio); }
        if (ui.qualityChanged || mc.qualityChanged) { ui.qualityChanged = false; gR.SetQuality(QualityFromSettings(settings.disp)); }
        if (ui.reloadShaders) { ui.reloadShaders = false; ui.renderError = gR.ReloadShaders() ? "" : gR.LastError(); if (!ui.renderError.empty()) Log("shader reload failed: %s", ui.renderError.c_str()); }
        ImGui::Render();
        gR.BindBackBuffer();
        if (!bench) ImGui_ImplDX11_RenderDrawData(ImGui::GetDrawData());
        // ---- -uishots: every menu screen and wizard step, one PNG each (ImGui is in the back buffer here) ----
        if (uiShots && now > uiShotT) {
            struct UiStep { const wchar_t* name; int screen; int arg; };
            static const UiStep steps[] = {
                {L"main_menu", 1, 0}, {L"settings_display", 2, 0}, {L"settings_graphics", 2, 1}, {L"settings_controls", 2, 2},
                {L"settings_ffb", 2, 3}, {L"settings_audio_eq", 2, 5}, {L"settings_motion", 2, 6}, {L"controls", 3, 0}, {L"wizard0_welcome", 4, 0}, {L"wizard1_screen", 4, 1},
                {L"wizard2_wheel", 4, 2}, {L"wizard3_ffb", 4, 3}, {L"wizard4_graphics", 4, 4}, {L"wizard4_benchmark", 5, 4},
                {L"profiles_list", 6, 0}, {L"profiles_load_other_pc", 6, 1}, {L"profiles_save_new", 6, 2}, {L"profiles_delete_confirm", 6, 3},
                {L"profiles_exported", 6, 4}, {L"hud", 0, 0}};
            const int nSteps = (int)(sizeof steps / sizeof steps[0]);
            static int phase = 0;   // 0: set up the screen, 1: shoot
            if (uiShot >= nSteps) gQuit = true;
            else if (phase == 0) {
                const UiStep& u = steps[uiShot];
                if (u.screen == 0) menu.Close();
                else if (u.screen == 1) menu.Open(Menu::Screen::Main);
                else if (u.screen == 2) {
                    menu.Open(Menu::Screen::Main); menu.Open(Menu::Screen::Settings, u.arg);
                    if (u.arg == 5) { AudioEqApplyPreset(settings.audio, 1); audio.SetSettings(settings.audio); }   // show a curve (test runs never save)
                }
                else if (u.screen == 3) { menu.Open(Menu::Screen::Main); menu.Open(Menu::Screen::Controls); }
                else if (u.screen == 4) { if (menu.Current() != Menu::Screen::Wizard) menu.Open(Menu::Screen::Wizard); menu.SetWizardStep(u.arg); }
                else if (u.screen == 5) { menu.SetWizardStep(4); menu.StartBenchmark(mc); }
                else if (u.screen == 6) menu.ProfilesScript(mc, u.arg);
                phase = 1; uiShotT = now + 0.8;
            } else if (menu.BenchRunning()) { uiShotT = now + 0.5; } else {
                wchar_t p[96]; swprintf(p, 96, L"shots\\ui_%02d_%s.png", uiShot, steps[uiShot].name);
                gR.SaveScreenshot(p); Log("uishot %ls", p);
                uiShot++; phase = 0; uiShotT = now + 0.3;
            }
        }
        if (speedShots && !flatTest) {
            struct SpeedAt { double s; const wchar_t* name; double yaw, pitch; };
            static const SpeedAt sp[] = {{240, L"braking_hell", 0, 4}, {1150, L"mountain_close", 0, 14}, {1500, L"mountain_verge", 0, 9},
                                         {2350, L"trees_reid", 0, 6}, {3700, L"trees_dipper", 0, 6}, {4300, L"conrod_speed", 0, 0},
                                         {4950, L"conrod_close", 0, 12}, {5300, L"chase_braking", 0, 4}};
            const int nSp = (int)(sizeof sp / sizeof sp[0]);
            if (speedShotIdx >= nSp || st.laps > 0) gQuit = true;
            else {
                const SpeedAt& a = sp[speedShotIdx];
                if (st.trackS >= a.s - 60 && st.trackS < a.s + 200) { camYaw = a.yaw; camPitch = a.pitch; speedShotArmed++; }
                if (speedShotArmed > 4 && st.trackS >= a.s) {
                    wchar_t p[96]; swprintf(p, 96, L"shots\\speed%d_%ls.png", speedShotIdx, a.name);
                    gR.SaveScreenshot(p);
                    const V3 road = track.At(st.trackS, st.trackT);
                    Log("speedshot %ls: s=%.0f v=%.0f km/h, eye %.3f m above the road (t=%.2f), look %.0f,%.0f", a.name, st.trackS, st.tel.speed * 3.6,
                        eyeW.y - road.y, st.trackT, a.yaw, a.pitch);
                    speedShotIdx++; speedShotArmed = 0; camYaw = camPitch = 0;
                }
            }
        }
        if (shots) {
            double el = now - tStart;
            if (tlog && el - logT >= 1.0) {
                logT = el;
                const GpuTimes& gt = gR.Gpu();
                fprintf(tlog, "gpu=%.2fms (sky %.2f shadow %.2f mirror %.2f main %.2f post %.2f) draws=%d res=%.2f eye=%.2f key=%.3f ", gt.total, gt.sky, gt.shadows, gt.mirrors, gt.main, gt.post, gR.DrawCalls(), gR.ResScale(), gR.EyeAdapt(), gR.EyeKey());
                fprintf(tlog, "t=%5.1f fps=%5.0f phys=%4.0fHz %.3fms v=%5.1f gear=%d rpm=%5.0f lat=%5.2f long=%5.2f s=%6.0f lap=%.2f last=%.3f laps=%d steerNm=%.1f abs=%d tc=%.2f t=%.1f surf=%d%d%d%d alt=%.0f walls=%d/%.1f thr=%.2f brk=%.2f vt=%.0f err=%.1f resets=%d valid=%d cuts=%d\n",
                        el, ui.fps, st.loopHz, st.physMs, st.tel.speed * 3.6, st.tel.gear, st.tel.rpm, st.tel.latG, st.tel.longG,
                        st.trackS, st.lapTime, st.lastLap, st.laps, st.tel.steerTorqueNm, (int)st.tel.absActive, st.tel.tcCut,
                        st.trackT, st.surface[0], st.surface[1], st.surface[2], st.surface[3], rs.pos.y + track.elevBaseAsl,
                        st.tel.wallHits, st.tel.lastImpact * 3.6, st.tel.throttle, st.tel.brake, st.autoTarget * 3.6, st.lineErr, st.resets, (int)st.lapValid, st.cuts);
                fflush(tlog);
                static bool dumped = false;
                if (!dumped && autodrive && el > 2 && sim.DumpProfile("shots\\profile.csv")) {
                    dumped = true; fprintf(tlog, "autopilot predicted lap %.2f s\n", st.predictedLap);
                }
            }
            if (motionShots && !flatTest) {
                // cue: 0 braking (-long g), 1 crest (1 - vert g), 2 compression (vert g - 1), 3 cornering (|lat g|);
                // shot once the cue has been above its threshold for `hold` s (the head lags the car)
                struct MotionAt { double s0, s1; const wchar_t* name; int metric; double minPk, hold; };
                static const MotionAt mp[] = {{200, 420, L"hell_braking", 0, 0.9, 0.25}, {3260, 3380, L"skyline_crest", 1, 0.40, 0.10},
                                              {3500, 3620, L"dipper", 2, 0.10, 0.05}, {4550, 4800, L"conrod_hump", 1, 0.35, 0.10}, {5480, 5660, L"chase", 3, 1.35, 0.35}};
                static double cueT = -1;
                const int nMp = (int)(sizeof mp / sizeof mp[0]);
                if (motionShotRigid) {   // this frame was drawn with the rigid camera
                    wchar_t p[96]; swprintf(p, 96, L"shots\\motion%d_%s_rigid.png", motionShotIdx, mp[motionShotIdx].name);
                    gR.SaveScreenshot(p);
                    motionShotRigid = false; motionShotIdx++; motionPk = 0; motionPkFrames = 0;
                } else if (motionShotIdx < nMp && st.laps == 0) {
                    const MotionAt& m = mp[motionShotIdx];
                    if (st.trackS > m.s1 + 200 && st.trackS < m.s1 + 600) { motionShotIdx++; motionPk = 0; }   // missed
                    else if (st.trackS >= m.s0 && st.trackS <= m.s1) {
                        const double v = m.metric == 0 ? -st.tel.longG : m.metric == 1 ? 1 - st.tel.vertG : m.metric == 2 ? st.tel.vertG - 1 : std::fabs(st.tel.latG);
                        if (v < m.minPk) cueT = -1; else if (cueT < 0) cueT = el;
                        if (cueT >= 0 && el - cueT >= m.hold) {
                            cueT = -1;
                            wchar_t p[96]; swprintf(p, 96, L"shots\\motion%d_%s.png", motionShotIdx, m.name);
                            gR.SaveScreenshot(p);
                            if (tlog) fprintf(tlog, "motionshot %ls: s=%.0f v=%.0f km/h lat=%.2f long=%.2f vert=%.2f g | head sway %+.1f heave %+.1f surge %+.1f cm, roll %+.2f pitch %+.2f deg | body roll %+.2f pitch %+.2f deg (physical %+.2f / %+.2f)\n",
                                              m.name, st.trackS, st.tel.speed * 3.6, st.tel.latG, st.tel.longG, st.tel.vertG, lastHead.hm.x * 100, lastHead.hm.y * 100, lastHead.hm.z * 100,
                                              lastHead.headRoll, lastHead.headPitch, lastHead.bodyRoll, lastHead.bodyPitch, lastHead.physRoll, lastHead.physPitch);
                            motionShotRigid = true;
                        }
                    }
                }
            }
            if (frameSeq && seqN < 12 && el > 9.0) {   // -frameseq: 12 consecutive frames (vegetation popping check)
                wchar_t p[64]; swprintf(p, 64, L"shots\\seq_%02d.png", seqN++); gR.SaveScreenshot(p);
                if (seqN == 12) gQuit = true;
            }
            if (mirrorCheck && !mirrorDone && el > 5.0) {   // -mirrorcheck: dump the mirror views + how much ground they show
                mirrorDone = true; float ms[4][2] = {};
                gR.SaveMirrorAtlas(L"shots\\mirrors.png", ms);
                Log("mirrorcheck: seat %.0f,%.0f,%.0f cm: ground fraction lower/upper half: camera %.2f/%.2f  left %.2f/%.2f  right %.2f/%.2f  interior %.2f/%.2f",
                    d.seatX, d.seatY, d.seatZ, ms[0][0], ms[0][1], ms[1][0], ms[1][1], ms[2][0], ms[2][1], ms[3][0], ms[3][1]);
            }
            if (quick) {   // -quick: a few early shots, then exit (fast iteration on visuals)
                const double qt[] = {3.5, 7, 11, 15};
                if (shotIdx < 4 && el >= qt[shotIdx]) {
                    wchar_t p[64]; swprintf(p, 64, L"shots\\quick%d.png", shotIdx);
                    gR.SaveScreenshot(p); shotIdx++;
                    if (shotIdx == 4) gQuit = true;
                }
            } else if (flatTest) {
                if (shotIdx < (int)(sizeof shotTimes / sizeof shotTimes[0]) && el >= shotTimes[shotIdx]) {
                    wchar_t p[64]; swprintf(p, 64, L"shots\\shot%d.png", shotIdx);
                    gR.SaveScreenshot(p); shotIdx++;
                    if (shotIdx == (int)(sizeof shotTimes / sizeof shotTimes[0])) gQuit = true;
                }
            } else {
                const int nPl = (int)(sizeof shotPlaces / sizeof shotPlaces[0]);
                if (shotIdx == 0 && el > 3) { gR.SaveScreenshot(L"shots\\shot00_grid.png"); shotIdx = 1; }
                else if (shotIdx >= 1 && shotIdx <= nPl && st.laps == 0 && st.trackS >= shotPlaces[shotIdx - 1].s && st.trackS < shotPlaces[shotIdx - 1].s + 80) {
                    wchar_t p[96]; swprintf(p, 96, L"shots\\shot%02d_%s.png", shotIdx, shotPlaces[shotIdx - 1].name);
                    gR.SaveScreenshot(p); shotIdx++;
                } else if (shotIdx >= 1 && shotIdx <= nPl && st.laps == 0 && st.trackS > shotPlaces[shotIdx - 1].s + 80 && st.trackS < shotPlaces[shotIdx - 1].s + 400) shotIdx++; // missed (paused / slow frame)
                // stop after the flying lap (2 laps), or after 7 minutes whatever happens
                if (st.laps >= 2 || el > 420) gQuit = true;
            }
        }
        gR.Present(d.vsync ? std::clamp(d.vsyncInterval, 1, 2) : 0);
    }

    if (bench) {
        wchar_t p[96]; swprintf(p, 96, L"shots\\bench_%dx%d.txt", benchW, benchH);
        FILE* bf = _wfopen(p, L"w");
        if (bf) {
            const char* nm[4] = {"Low", "Medium", "High", "Ultra"};
            fprintf(bf, "bench %dx%d (%s, %s) laps=%d\n", benchW, benchH, (double)benchW / benchH >= 4.0 ? "triple" : "single",
                    gR.MultiViewSupported() && !multiPass ? "single-pass multi-view" : "multi-pass", lastSt.laps);
            fprintf(bf, "preset   frames  avg_fps  1%%low_fps  frame_ms  gpu_avg_ms  gpu_p99_ms  gpu_fps  draws  cpu_render_ms\n");
            for (int k = 0; k < 4; k++) {
                auto& F = benchFrame[k]; auto& G = benchGpu[k];
                if (F.empty() || G.empty()) { fprintf(bf, "%-8s no data\n", nm[k]); continue; }
                double fs = 0; for (double x : F) fs += x;
                std::vector<double> fsrt = F; std::sort(fsrt.begin(), fsrt.end());
                double p99 = fsrt[std::min(fsrt.size() - 1, (size_t)(fsrt.size() * 0.99))];
                double gs = 0; for (double x : G) gs += x;
                std::vector<double> gsrt = G; std::sort(gsrt.begin(), gsrt.end());
                double g99 = gsrt[std::min(gsrt.size() - 1, (size_t)(gsrt.size() * 0.99))];
                double favg = fs / F.size(), gavg = gs / G.size();
                double cs = 0; for (double x : benchCpu[k]) cs += x;
                fprintf(bf, "%-8s %6zu  %7.1f  %9.1f  %8.2f  %10.2f  %10.2f  %7.1f  %5lld  %6.2f\n", nm[k], F.size(), 1000.0 / favg, 1000.0 / p99, favg, gavg, g99,
                        1000.0 / gavg, benchDrawN[k] ? benchDraws[k] / benchDrawN[k] : 0LL, benchCpu[k].empty() ? 0.0 : cs / benchCpu[k].size());
            }
            fprintf(bf, "\nGPU ms per pass (average): preset  sky  shadows  mirrors  main  post\n");
            for (int k = 0; k < 4; k++) if (benchDrawN[k]) {
                double n = benchDrawN[k];
                fprintf(bf, "%-8s %5.2f  %6.2f  %6.2f  %6.2f  %5.2f\n", nm[k], benchPass[k][0] / n, benchPass[k][1] / n, benchPass[k][2] / n, benchPass[k][3] / n, benchPass[k][4] / n);
            }
            fclose(bf);
        }
    }
    { bool ro = settings.readOnly; settings = sim.GetSettings(); settings.readOnly = ro; }
    sim.Stop();               // stops the physics thread: forces zeroed, wheel released
    Input::EmergencyStop();   // belt and braces (no-op once the devices are closed)
    audio.Shutdown();
    if (!test) settings.Save();
    Log("session: laps %d, last %.3f, session best %.3f, personal best %.3f, cuts %d, wall hits %d", lastSt.laps, lastSt.lastLap, lastSt.bestLap, lastSt.pbLap, lastSt.cuts, lastSt.tel.wallHits);
    if (tlog) fprintf(tlog, "head motion maxima: sway %.1f heave %.1f surge %.1f cm, head roll %.2f pitch %.2f deg, body roll %.2f pitch %.2f deg (as drawn)\n",
                      headMax[0] * 100, headMax[1] * 100, headMax[2] * 100, headMax[3], headMax[4], headMax[5], headMax[6]);
    if (tlog) { fprintf(tlog, "final: laps=%d last=%.3f best=%.3f wallHits=%d resets=%d predicted=%.2f predictedFullGrip=%.2f audio=%d cuts=%d lastValid=%d\n", lastSt.laps, lastSt.lastLap, lastSt.bestLap, lastSt.tel.wallHits, lastSt.resets, lastSt.predictedLap, lastSt.predictedFullLap, (int)ui.audioRunning, lastSt.cuts, (int)lastSt.lastLapValid); fclose(tlog); }
    ImGui_ImplDX11_Shutdown(); ImGui_ImplWin32_Shutdown(); ImGui::DestroyContext();
    gR.Shutdown();
    DestroyWindow(hwnd);
    Log("exit OK");
    LogClose();
    return 0;
}
