// APEXSIM entry point: window, frame loop, cockpit camera + triple-screen projection.
#include <windows.h>

#include "imgui.h"
#include "imgui_impl_win32.h"
#include "imgui_impl_dx11.h"
#include "../render/renderer.h"
#include "../render/scene.h"
#include "../sim/sim.h"
#include "../core/ini.h"
#include "ui.h"
#include "displays.h"
#include "../audio/audio.h"
#include <algorithm>
#include <vector>

extern IMGUI_IMPL_API LRESULT ImGui_ImplWin32_WndProcHandler(HWND, UINT, WPARAM, LPARAM);

static Renderer gR;
static bool gResize = false; static int gW = 0, gH = 0;
static bool gQuit = false;

static LRESULT CALLBACK WndProc(HWND h, UINT m, WPARAM w, LPARAM l) {
    if (ImGui_ImplWin32_WndProcHandler(h, m, w, l)) return 1;
    switch (m) {
        case WM_SIZE: if (w != SIZE_MINIMIZED) { gW = LOWORD(l); gH = HIWORD(l); gResize = true; } return 0;
        case WM_SYSCOMMAND: if ((w & 0xfff0) == SC_KEYMENU) return 0; break;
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

int WINAPI wWinMain(HINSTANCE hi, HINSTANCE, PWSTR cmd, int) {
    SetProcessDpiAwarenessContext(DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2);
    AppSettings settings; settings.Load();
    auto flag = [&](const wchar_t* f) { return cmd && wcsstr(cmd, f) != nullptr; };
    // -test: windowed, FFB off, settings not saved. -autodrive: autopilot. -shots: screenshots + log, then exit.
    // -triple: force triple-screen layout (test window is 3:0.56 wide).
    bool test = flag(L"-test"), autodrive = flag(L"-autodrive"), shots = flag(L"-shots"), tripleTest = flag(L"-triple");
    if (flag(L"-windowed") || test) settings.disp.fullscreen = false;
    if (test) settings.ffb.enabled = false;
    if (tripleTest) settings.disp.mode = 2;
    // -bench WxH: offscreen render at WxH, autodrive, cycle the quality presets, log fps / GPU ms per preset.
    int benchW = 0, benchH = 0;
    if (const wchar_t* p = cmd ? wcsstr(cmd, L"-bench ") : nullptr) {
        swscanf(p + 7, L"%dx%d", &benchW, &benchH);
        if (benchW < 64 || benchH < 64) benchW = benchH = 0;
    }
    const bool bench = benchW > 0;
    if (bench) { test = true; autodrive = true; settings.disp.fullscreen = false; settings.ffb.enabled = false; settings.disp.vsync = false; settings.disp.dynRes = false; settings.disp.mode = 0; }
    if (const wchar_t* p = cmd ? wcsstr(cmd, L"-preset ") : nullptr) settings.disp.quality = std::clamp(_wtoi(p + 8), 0, 3);
    if (const wchar_t* p = cmd ? wcsstr(cmd, L"-tod ") : nullptr) settings.disp.timeOfDay = std::clamp(_wtoi(p + 5), 0, 2);
    const bool multiPass = flag(L"-multipass");
    const bool quick = flag(L"-quick");
    // -fovscale X: widen the view for inspecting the cockpit in test screenshots (not geometrically correct)
    if (const wchar_t* p = cmd ? wcsstr(cmd, L"-fovscale ") : nullptr) settings.disp.fovScale = Clamp(_wtof(p + 10), 0.5, 3.0);
    // -seat x,y,z: eye offset (cm) for inspection shots
    if (const wchar_t* p = cmd ? wcsstr(cmd, L"-seat ") : nullptr) swscanf(p + 6, L"%lf,%lf,%lf", &settings.disp.seatX, &settings.disp.seatY, &settings.disp.seatZ);

    WNDCLASSEXW wc{sizeof wc}; wc.style = CS_HREDRAW | CS_VREDRAW; wc.lpfnWndProc = WndProc; wc.hInstance = hi;
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW); wc.lpszClassName = L"APEXSIM";
    RegisterClassExW(&wc);
    HWND hwnd = CreateWindowExW(0, L"APEXSIM", L"APEXSIM", WS_OVERLAPPEDWINDOW, 100, 100, 1600, 900, nullptr, nullptr, hi, nullptr);
    SetFullscreen(hwnd, settings.disp.fullscreen);
    if (test) { RECT rc{0, 0, bench ? 640 : (tripleTest ? 2880 : 1600), bench ? 120 : (tripleTest ? 540 : 900)}; AdjustWindowRect(&rc, WS_OVERLAPPEDWINDOW, FALSE);
                SetWindowPos(hwnd, HWND_TOP, 40, 40, rc.right - rc.left, rc.bottom - rc.top, SWP_SHOWWINDOW); }
    ShowWindow(hwnd, SW_SHOW);

    if (!gR.Init(hwnd, QualityFromSettings(settings.disp), benchW, benchH)) {
        if (test) { FILE* e = fopen("render_error.txt", "w"); if (e) { fputs(gR.LastError().c_str(), e); fclose(e); } }
        else MessageBoxA(hwnd, gR.LastError().c_str(), "APEXSIM - renderer failed", MB_ICONERROR);
        return 1;
    }
    gR.ForceMultiPass(multiPass);
    if (const wchar_t* p = cmd ? wcsstr(cmd, L"-debugview ") : nullptr) gR.SetDebugView(_wtoi(p + 11));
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
            if (test) { FILE* e = fopen("track_error.txt", "w"); if (e) { fputs(trackErr.c_str(), e); fclose(e); } }
            else MessageBoxA(hwnd, (trackErr + "\nUsing the test circuit.").c_str(), "APEXSIM - track", MB_ICONWARNING);
        }
        track = MakeTestTrack();
    }
    bool flatTest = track.hf.empty();
    CarParams cp; cp.Load(DataDir() + "cars\\bmw_m4_gt3\\car.ini");
    Scene scene; scene.Build(gR, track, cp);

    // audio: never fatal (no device = silent). Test runs play quietly on the speakers.
    if (test) settings.audio.master = std::min(settings.audio.master, 0.2);
    static Audio audio; audio.Init(); audio.SetSettings(settings.audio);
    Sim sim; sim.SetAudio(&audio); sim.Start(hwnd, &track, cp, settings);
    if (autodrive) sim.SetAutodrive(true);
    // Screenshots: by time on the test circuit; on a real track at named places on the first lap, then
    // the run continues until the second (flying) lap is complete.
    const double shotTimes[] = {4, 12, 25, 45, 70, 125};
    struct ShotAt { double s; const wchar_t* name; };
    const ShotAt shotPlaces[] = {{330, L"hell"}, {1100, L"mountain"}, {1950, L"cutting"}, {2870, L"mcphillamy"},
                                 {3330, L"skyline"}, {3530, L"dipper"}, {3890, L"forrests"}, {4700, L"conrod_crest"},
                                 {5480, L"chase"}, {6060, L"murrays"}};
    int shotIdx = 0; double tStart = QpcSeconds(), logT = 0;
    FILE* tlog = nullptr;
    if (shots) { CreateDirectoryW((std::wstring(L"shots")).c_str(), nullptr); tlog = _wfopen(L"shots\\log.txt", L"w"); }
    if (tlog) fprintf(tlog, "track=%s length=%.0f walls=%d terrain=%dx%d\n", track.name.c_str(), track.length, (int)track.walls.size(), track.hfNx, track.hfNz);

    int benchPreset = -1, benchSkip = 0, benchShotPending = -1; bool benchShot[4] = {};
    std::vector<double> benchFrame[4], benchGpu[4]; std::vector<int> benchGpuLag; long long benchDraws[4] = {}; int benchDrawN[4] = {};
    int frameNo = 0; double gpuAcc = 0; int gpuN = 0; double cpuAcc = 0; int cpuN = 0; std::vector<double> benchCpu[4]; double benchPass[4][5] = {};
    if (bench) CreateDirectoryW(L"shots", nullptr);
    SimStatus lastSt;
    UiContext ui; ui.sim = &sim; ui.settings = &settings; ui.carParams = &cp; ui.audioRunning = audio.Running();
    double lastT = QpcSeconds(), fpsAcc = 0; int fpsN = 0;
    bool prevF1 = false, prevF5 = false, prevP = false, prevF11 = false, prevEsc = false;

    while (!gQuit) {
        MSG msg;
        while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE)) {
            if (msg.message == WM_QUIT) gQuit = true;
            TranslateMessage(&msg); DispatchMessageW(&msg);
        }
        if (gQuit) break;
        if (gResize) { gR.Resize(gW, gH); gResize = false; }

        // hotkeys
        bool fg = GetForegroundWindow() == hwnd;
        auto key = [&](int vk, bool& prev) { bool d = fg && (GetAsyncKeyState(vk) & 0x8000); bool e = d && !prev; prev = d; return e; };
        if (key(VK_F1, prevF1) || key(VK_ESCAPE, prevEsc)) ui.showPanels = !ui.showPanels;
        if (key(VK_F5, prevF5)) sim.ResetCar();
        if (key('P', prevP) && !ImGui::GetIO().WantTextInput) sim.SetPaused(!sim.Paused());
        if (key(VK_F11, prevF11)) { settings.disp.fullscreen = !settings.disp.fullscreen; SetFullscreen(hwnd, settings.disp.fullscreen); }

        double now = QpcSeconds(), dtF = now - lastT; lastT = now;
        fpsAcc += dtF; fpsN++;
        if (fpsAcc > 0.5) { ui.fps = fpsN / fpsAcc; ui.frameMs = fpsAcc / fpsN * 1000; fpsAcc = 0; fpsN = 0; }

        // pick up changes made on the sim side (binding detection, ABS/TC buttons, calibration)
        if (sim.HasChanges()) settings = sim.GetSettings();

        RenderState rs = sim.Sample();
        SimStatus st = sim.Status();
        lastSt = st;

        // camera: eye in the car + seat offsets + G-driven head motion
        const DisplaySettings& d = settings.disp;
        V3 eyeL{cp.eyeX + d.seatX / 100, cp.eyeY + d.seatY / 100, cp.eyeZ + d.seatZ / 100};
        V3 hm = rs.accelLocal * (-0.0016 * d.headMotion);
        hm = V3{Clamp(hm.x, -0.04, 0.04), Clamp(hm.y * 0.5, -0.02, 0.02), Clamp(hm.z, -0.04, 0.04)};
        // high-frequency camera vibration: road / kerb texture (high-passed suspension velocity from the
        // sim), a speed-scaled floor (tyre roar, aero buffeting) and a little engine buzz. Tiny rotations:
        // on screen they read as speed and surface, especially on triples. 0 = off.
        Quat headRot = rs.rot;
        if (d.camShake > 0) {
            auto n = [&](double s) { return 0.5 * std::sin(2 * kPi * 17.3 * now + s) + 0.3 * std::sin(2 * kPi * 23.9 * now + 2.1 * s) + 0.2 * std::sin(2 * kPi * 31.7 * now + 3.7 * s); };
            double road = Clamp(rs.vibRoad / 0.08, 0.0, 2.0), spd = Clamp(rs.speed / 80, 0.0, 1.2);
            double ampDeg = d.camShake * (0.05 * road + 0.010 * spd + 0.006 * rs.throttle * rs.rpm / 7400);
            hm.y += d.camShake * 0.0012 * road * n(4.2);
            headRot = rs.rot * Quat::AxisAngle({1, 0, 0}, ampDeg * kDeg * n(0.0)) * Quat::AxisAngle({0, 0, 1}, 0.6 * ampDeg * kDeg * n(1.3));
        }
        V3 eyeW = rs.pos + rs.rot.Rot(eyeL + hm);
        // ---- benchmark: cycle presets in 2 s slices over a lap, collect frame + GPU times per preset ----
        if (bench) {
            double el = now - tStart;
            if (el > 4.0) {
                int slice = (int)((el - 4.0) / 2.0);
                int want = slice % 4;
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

        ImGui_ImplDX11_NewFrame(); ImGui_ImplWin32_NewFrame(); ImGui::NewFrame();
        double cpu0 = QpcSeconds();
        gR.Begin(fp);
        scene.Draw(gR, rs, cp, st);
        RenderCarDisplays(gR, st, cp);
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
        if (ui.settingsChanged) { sim.SetSettings(settings); audio.SetSettings(settings.audio); }
        if (ui.qualityChanged) { ui.qualityChanged = false; gR.SetQuality(QualityFromSettings(settings.disp)); }
        if (ui.reloadShaders) { ui.reloadShaders = false; ui.renderError = gR.ReloadShaders() ? "" : gR.LastError(); }
        ImGui::Render();
        gR.BindBackBuffer();
        if (!bench) ImGui_ImplDX11_RenderDrawData(ImGui::GetDrawData());
        if (shots) {
            double el = now - tStart;
            if (tlog && el - logT >= 1.0) {
                logT = el;
                const GpuTimes& gt = gR.Gpu();
                fprintf(tlog, "gpu=%.2fms (sky %.2f shadow %.2f mirror %.2f main %.2f post %.2f) draws=%d res=%.2f ", gt.total, gt.sky, gt.shadows, gt.mirrors, gt.main, gt.post, gR.DrawCalls(), gR.ResScale());
                fprintf(tlog, "t=%5.1f fps=%5.0f phys=%4.0fHz %.3fms v=%5.1f gear=%d rpm=%5.0f lat=%5.2f long=%5.2f s=%6.0f lap=%.2f last=%.3f laps=%d steerNm=%.1f abs=%d tc=%.2f t=%.1f surf=%d%d%d%d alt=%.0f walls=%d/%.1f thr=%.2f brk=%.2f vt=%.0f err=%.1f resets=%d\n",
                        el, ui.fps, st.loopHz, st.physMs, st.tel.speed * 3.6, st.tel.gear, st.tel.rpm, st.tel.latG, st.tel.longG,
                        st.trackS, st.lapTime, st.lastLap, st.laps, st.tel.steerTorqueNm, (int)st.tel.absActive, st.tel.tcCut,
                        st.trackT, st.surface[0], st.surface[1], st.surface[2], st.surface[3], rs.pos.y + track.elevBaseAsl,
                        st.tel.wallHits, st.tel.lastImpact * 3.6, st.tel.throttle, st.tel.brake, st.autoTarget * 3.6, st.lineErr, st.resets);
                fflush(tlog);
                static bool dumped = false;
                if (!dumped && autodrive && el > 2 && sim.DumpProfile("shots\\profile.csv")) {
                    dumped = true; fprintf(tlog, "autopilot predicted lap %.2f s\n", st.predictedLap);
                }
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
        gR.Present(d.vsync);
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
    settings = sim.GetSettings();
    sim.Stop();
    audio.Shutdown();
    if (!test) settings.Save();
    if (tlog) { fprintf(tlog, "final: laps=%d last=%.3f best=%.3f wallHits=%d resets=%d predicted=%.2f predictedFullGrip=%.2f audio=%d\n", lastSt.laps, lastSt.lastLap, lastSt.bestLap, lastSt.tel.wallHits, lastSt.resets, lastSt.predictedLap, lastSt.predictedFullLap, (int)ui.audioRunning); fclose(tlog); }
    ImGui_ImplDX11_Shutdown(); ImGui_ImplWin32_Shutdown(); ImGui::DestroyContext();
    gR.Shutdown();
    DestroyWindow(hwnd);
    return 0;
}
