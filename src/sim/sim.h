#pragma once
// The 1 kHz simulation thread: input -> car physics -> force feedback, lap timing, render snapshots.
#include <atomic>
#include <mutex>
#include <thread>
#include <deque>
#include "../physics/car.h"
#include "../app/settings.h"
#include "autopilot.h"
#include "assist.h"
#include "../audio/audio.h"
#include "head_motion.h"

struct RenderState {
    double time = 0;            // sim time (s)
    V3 pos; Quat rot;
    double travel[4] = {}, spin[4] = {}, steer[4] = {};
    double steerWheelDeg = 0;
    V3 accelLocal;              // body-frame acceleration (m/s^2), smoothed ~50 ms
    V3 headD;                   // driver head displacement vs the chassis at strength 1 (body frame, m; head_motion.h)
    double vibRoad = 0;         // RMS of high-passed suspension velocity (m/s): road/kerb texture (envelope)
    // camera vibration at strength 1 (head_motion.h ChassisVib): head nod / roll below 5 Hz (deg) and eye heave
    // from the chassis 4-25 Hz motion + the structure-borne 15-45 Hz buzz (m)
    double vibPitch = 0, vibRoll = 0, vibHeave = 0;
    double bodyRoll = 0, bodyPitch = 0;   // low-passed suspension roll / pitch (rad, head_motion.h BodyAttitude)
    double stabPitch = 0, stabRoll = 0;   // gaze stabilisation of the chassis' fast pitch / roll (rad, GazeStab)
    double rpm = 0, throttle = 0, speed = 0;
};

struct SimStatus {
    CarTelemetry tel;
    FfbStatus ffb;
    InputFrame in;
    double loopHz = 0, physMs = 0;
    double lapTime = 0, lastLap = 0, bestLap = 0; int laps = 0; bool lapValid = true;
    // lap experience: bestLap = session best (valid laps); pbLap = personal best on this track (saved to disk)
    double pbLap = 0; bool lastLapValid = true; int cuts = 0;   // cuts: track-limit violations this session
    double delta = 0; bool haveDelta = false;                   // live delta to the personal best (s, + = slower)
    double offTrackT = 0;                                       // > 0: all four wheels are beyond the track limits now
    bool newPb = false;                                         // the last lap set a personal best
    double steerLimit = 1;                                      // keyboard/gamepad: speed-dependent lock limit (fraction)
    bool autoShiftOn = false;
    double trackS = 0, trackT = 0;
    double predictedLap = 0;    // autopilot speed-profile lap estimate (s)
    double predictedFullLap = 0; // the same at full measured grip (no driver margin)
    int resets = 0;             // autopilot stuck recoveries
    double autoTarget = 0;      // autopilot target speed (m/s)
    double lineErr = 0;         // autopilot lateral error to the racing line (m, + = right)
    int absLevel = 0, tcLevel = 0;
    bool paused = false;
    std::string ffbDevice;
    bool haveFfb = false;       // a force-feedback wheel is connected
    int ffbState = 0;           // 0 none, 1 active, 2 busy (another program holds it: retrying), 3 passive (test mode)
    // per-wheel debug
    double fz[4] = {}, slipAngle[4] = {}, slipRatio[4] = {}, rho[4] = {}, travelMm[4] = {}, camber[4] = {};
    double tempSurf[4] = {}, tempCore[4] = {}, pressure[4] = {}, gripT[4] = {};
    int surface[4] = {};
};

class Sim {
public:
    void Start(HWND hwnd, const Track* track, const CarParams& cp, const AppSettings& s);
    void Stop();

    void SetSettings(const AppSettings& s);
    AppSettings GetSettings();            // includes binding changes made by detection
    bool HasChanges() { std::lock_guard<std::mutex> g(setM_); return bindingsChanged_; }
    SimStatus Status();
    // Interpolated state at real time "now" minus a small delay (smooth at any refresh rate).
    RenderState Sample();

    void SetAudio(Audio* a) { audio_ = a; }   // call before Start; frames are pushed every tick
    // Personal-best file for this track (time + delta trace); call before Start. Empty = none.
    void SetBestFile(const std::string& path) { bestFile_ = path; }
    void SetPassiveInput(bool p) { passiveInput_ = p; }   // test runs: share devices, no force effects (before Start)
    void ResetCar() { resetReq_ = true; }
    void RestartSession() { restartReq_ = true; }   // back to the grid, clear the session's laps
    // Start position for inspection runs (-at <s>): distance along the track (m), < 0 = the grid. Call before Start.
    void SetStartS(double s) { startS_ = s; }
    void SetAutodrive(bool a) { autodrive_ = a; }
    bool Autodrive() const { return autodrive_; }
    void SetPaused(bool p) { paused_ = p; }
    bool Paused() const { return paused_; }
    void TestPulse() { pulseReq_ = true; }
    void Calibrate() { calibReq_ = true; }
    int TakeCalibResult() { return calibResult_.exchange(0); }
    void Detect(Input::Detect d) { std::lock_guard<std::mutex> g(cmdM_); detectReq_ = d; }
    Input::Detect Detecting() { return detecting_.load(); }
    void Rescan() { rescanReq_ = true; }
    std::vector<DeviceView> Devices() { return input_.Snapshot(); }
    // Live car tuning
    CarParams GetCarParams() { std::lock_guard<std::mutex> g(setM_); return carParams_; }
    void SetCarParams(const CarParams& p) { std::lock_guard<std::mutex> g(setM_); carParams_ = p; carDirty_ = true; }

private:
    void Run();
    void Push(const RenderState& r);
    Autopilot ap_;              // sim thread only
public:
    // Write the racing line / speed profile (s, offset, |k|, v) for offline inspection. Call after it is built.
    bool DumpProfile(const char* path) const { return ap_.DumpProfile(path); }
private:
    std::atomic<bool> autodrive_{false};

    HWND hwnd_ = nullptr;
    const Track* track_ = nullptr;
    std::thread th_;
    std::atomic<bool> run_{false}, resetReq_{false}, paused_{false}, pulseReq_{false}, calibReq_{false}, rescanReq_{false}, restartReq_{false};
    std::string bestFile_;
    double startS_ = -1; bool passiveInput_ = false;
    VirtualSteer vsteer_; AutoShifter ashift_;
    std::atomic<int> calibResult_{0};
    std::atomic<Input::Detect> detecting_{Input::Detect::None};
    Input::Detect detectReq_ = Input::Detect::None;
    std::mutex setM_, stM_, rsM_, cmdM_;
    AppSettings set_; bool setDirty_ = false; bool bindingsChanged_ = false;
    CarParams carParams_; bool carDirty_ = false;
    SimStatus st_;
    std::deque<RenderState> ring_;
    double simTime_ = 0;
    double tvLp_[4] = {}, vibE_ = 0;   // camera vibration envelope (sim thread)
    HeadMotion head_;                  // driver head spring-damper model (sim thread)
    ChassisVib vib_;                   // physically driven camera vibration (sim thread)
    BodyAttitude body_;                // low-passed body roll / pitch for the visibility gain (sim thread)
    GazeStab stab_;                    // gaze stabilisation of the chassis' fast rotation (sim thread)
    Audio* audio_ = nullptr; AudioFrame af_;   // persistent: the frame helper keeps peak-holds in it
    int64_t qpc0_ = 0;
    Car car_;
    Input input_;
    Ffb ffb_;
};

double QpcSeconds();
