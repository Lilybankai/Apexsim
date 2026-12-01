#pragma once
// The 1 kHz simulation thread: input -> car physics -> force feedback, lap timing, render snapshots.
#include <atomic>
#include <mutex>
#include <thread>
#include <deque>
#include "../physics/car.h"
#include "../app/settings.h"

struct RenderState {
    double time = 0;            // sim time (s)
    V3 pos; Quat rot;
    double travel[4] = {}, spin[4] = {}, steer[4] = {};
    double steerWheelDeg = 0;
    V3 accelLocal;              // body-frame acceleration (m/s^2) for head motion
};

struct SimStatus {
    CarTelemetry tel;
    FfbStatus ffb;
    InputFrame in;
    double loopHz = 0, physMs = 0;
    double lapTime = 0, lastLap = 0, bestLap = 0; int laps = 0; bool lapValid = true;
    double trackS = 0, trackT = 0;
    double predictedLap = 0;    // autopilot speed-profile lap estimate (s)
    int resets = 0;             // autopilot stuck recoveries
    double autoTarget = 0;      // autopilot target speed (m/s)
    double lineErr = 0;         // autopilot lateral error to the racing line (m, + = right)
    int absLevel = 0, tcLevel = 0;
    bool paused = false;
    std::string ffbDevice;
    bool haveFfb = false;
    // per-wheel debug
    double fz[4] = {}, slipAngle[4] = {}, slipRatio[4] = {}, rho[4] = {}, travelMm[4] = {}, camber[4] = {};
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

    void ResetCar() { resetReq_ = true; }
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
    CarInput Autopilot(const CarInput& base);
    void BuildSpeedProfile();
    std::vector<double> vProfile_, lineOff_, lineK_;  // per track point: target speed, line offset, |curvature|
    std::vector<V3> line_;                            // racing line points
    double predictedLap_ = 0, autoTarget_ = 0, lineErr_ = 0;
public:
    // Write the racing line / speed profile (s, offset, |k|, v) for offline inspection. Call after it is built.
    bool DumpProfile(const char* path) const;
private:
    std::atomic<bool> autodrive_{false};

    HWND hwnd_ = nullptr;
    const Track* track_ = nullptr;
    std::thread th_;
    std::atomic<bool> run_{false}, resetReq_{false}, paused_{false}, pulseReq_{false}, calibReq_{false}, rescanReq_{false};
    std::atomic<int> calibResult_{0};
    std::atomic<Input::Detect> detecting_{Input::Detect::None};
    Input::Detect detectReq_ = Input::Detect::None;
    std::mutex setM_, stM_, rsM_, cmdM_;
    AppSettings set_; bool setDirty_ = false; bool bindingsChanged_ = false;
    CarParams carParams_; bool carDirty_ = false;
    SimStatus st_;
    std::deque<RenderState> ring_;
    double simTime_ = 0;
    int64_t qpc0_ = 0;
    Car car_;
    Input input_;
    Ffb ffb_;
};

double QpcSeconds();
