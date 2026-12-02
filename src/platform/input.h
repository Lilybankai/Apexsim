#pragma once
// All input devices. Lives entirely on the physics thread (polled at 1 kHz).
//  - DirectInput game controllers: the force-feedback wheel is opened exclusive (effects: constant
//    force + damper, same as MyFFB); pedals/shifters/button boxes non-exclusive.
//  - XInput gamepad and keyboard fallbacks.
// Bindings are stored by device product name (+ instance GUID string as a tie-breaker).
#define DIRECTINPUT_VERSION 0x0800
#include <windows.h>
#include <dinput.h>
#include <string>
#include <vector>
#include <mutex>

constexpr int kAxes = 8; // X Y Z Rx Ry Rz Slider0 Slider1
extern const char* kAxisNames[kAxes];

struct AxisBind {
    std::string device;   // product name ("" = unbound)
    int axis = -1;
    double rest = 0, full = 32767; // raw values at rest / fully pressed (pedals); steering uses full range
    bool Valid() const { return !device.empty() && axis >= 0; }
};
struct ButtonBind {
    std::string device; int button = -1;
    bool Valid() const { return !device.empty() && button >= 0; }
};

struct ControlsConfig {
    AxisBind steer, throttle, brake, clutch;
    ButtonBind shiftUp, shiftDown, resetCar, absUp, absDown, tcUp, tcDown;
    double wheelBaseRotation = 720;  // deg lock-to-lock set in the wheelbase software (Pit House)
    double pedalDeadzone = 0.02;
    double brakeGamma = 1.0;         // >1 = more travel for the first part of the brake
    double padDeadzone = 0.08;       // gamepad stick dead zone (fraction)
    double padCurve = 1.5;           // stick response exponent (1 = linear, >1 = finer near centre)
    std::string ffbDeviceMatch = "MOZA"; // substring; "" = first FFB device
};

struct DeviceView {      // snapshot for the UI
    std::string name; bool ffb = false; bool exclusive = false;
    long axes[kAxes] = {}; std::vector<int> pressed;
};

struct InputFrame {      // result of one poll, physics thread
    double steerDeg = 0;     // physical wheel angle (deg, + = right); keyboard/pad map into this too
    double steerVelDps = 0;
    double steerTarget = 0;  // keyboard / gamepad: stick or keys -1..1 (+ = right), shaped; the sim's VirtualSteer turns it into steering
    double throttle = 0, brake = 0, clutch = 0;
    bool shiftUp = false, shiftDown = false, reset = false;
    bool absUp = false, absDown = false, tcUp = false, tcDown = false;
    bool haveWheel = false;  // physical steering axis bound and present
    bool wheelBound = false; // a steering axis is bound (it may be unplugged: then haveWheel is false)
    int source = 0;          // 0 none, 1 wheel, 2 gamepad, 3 keyboard
};

class Input {
public:
    // passive: never open a device exclusively and never create force effects (test runs share the wheel)
    void SetPassive(bool p) { passive_ = p; }
    enum class FfbState { None, Active, Busy, Passive };
    FfbState GetFfbState() const { return ffbState_; }
    int FfbActivations() const { return ffbActiveCount_; }
    bool Init(HWND hwnd);
    void Shutdown();
    void Rescan();                       // re-enumerate devices (hot-plug)
    InputFrame Poll(double dt, const ControlsConfig& cfg, double carRotationDeg);

    // FFB on the wheel device
    bool HaveFfb() const { return cf_ != nullptr; }           // force effects running
    bool FfbWheelPresent() const { return ffbDev_ != nullptr; } // a force-feedback wheel is connected (maybe busy / passive)
    void SetForce(double f);             // -1..1 DI nominal
    void SetDamper(double coef);         // 0..1
    void StopForces();
    std::string FfbName() const { return ffbName_; }
    bool FfbDeviceOk() const { return ffbDev_ && ffbDev_->ok; }
    // Crash / exit safety: zero and stop every force effect of the open wheel (any thread).
    static void EmergencyStop();

    // Binding detection (call from physics thread via Sim)
    enum class Detect { None, Steer, Throttle, Brake, Clutch, ShiftUp, ShiftDown, Reset, AbsUp, AbsDown, TcUp, TcDown };
    void StartDetect(Detect d);
    bool DetectFinished(ControlsConfig& cfg); // true once per completed detection (cfg updated)
    Detect Detecting() const { return detect_; }
    double DetectTimeLeft() const { return detectLeft_; }

    std::vector<DeviceView> Snapshot();  // thread-safe copy for the UI

private:
    struct Dev {
        IDirectInputDevice8W* d = nullptr;
        std::string name, guid; bool ffb = false, exclusive = false;
        DIJOYSTATE2 st{}; bool ok = false;
    };
    static BOOL CALLBACK EnumCb(const DIDEVICEINSTANCEW* inst, void* ctx);
    void OpenDevices();
    void CloseDevices();
    void CreateEffects(Dev& dv);
    bool TryExclusive();
    void ReleaseEffects();
    bool passive_ = false; FfbState ffbState_ = FfbState::None; double ffbRetryT_ = 0; int ffbActiveCount_ = 0;
    int ffbFailSim_ = 2;   // APEXSIM_FFB_FAIL test hook: the first attempts fail
    static long AxisVal(const DIJOYSTATE2& s, int a);
    Dev* Find(const std::string& name);
    void UpdateDetect(double dt, ControlsConfig* out);

    HWND hwnd_ = nullptr;
    IDirectInput8W* di_ = nullptr;
    std::vector<Dev> devs_;
    std::vector<DIDEVICEINSTANCEW> found_;
    IDirectInputEffect* cf_ = nullptr; IDirectInputEffect* damper_ = nullptr; Dev* ffbDev_ = nullptr;
    std::string ffbName_, ffbMatch_;
    long lastMag_ = 0x7fffffff, lastDamp_ = -1;
    double lastSteerDeg_ = 0, steerVel_ = 0;
    // keyboard / pad pedal ramps
    double kbThr_ = 0, kbBrk_ = 0;
    bool prevBtn_[11] = {};
    // detection
    Detect detect_ = Detect::None; double detectLeft_ = 0; bool detectDone_ = false;
    std::vector<std::vector<long>> base_; std::vector<std::vector<long>> lo_, hi_;
    ControlsConfig detectResult_; bool haveDetectResult_ = false;
    std::mutex snapM_; std::vector<DeviceView> snap_; double snapT_ = 0;
};
