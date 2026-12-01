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
    std::string ffbDeviceMatch = "MOZA"; // substring; "" = first FFB device
};

struct DeviceView {      // snapshot for the UI
    std::string name; bool ffb = false; bool exclusive = false;
    long axes[kAxes] = {}; std::vector<int> pressed;
};

struct InputFrame {      // result of one poll, physics thread
    double steerDeg = 0;     // physical wheel angle (deg, + = right); keyboard/pad map into this too
    double steerVelDps = 0;
    double throttle = 0, brake = 0, clutch = 0;
    bool shiftUp = false, shiftDown = false, reset = false;
    bool absUp = false, absDown = false, tcUp = false, tcDown = false;
    bool haveWheel = false;  // physical steering axis bound and present
    int source = 0;          // 0 none, 1 wheel, 2 gamepad, 3 keyboard
};

class Input {
public:
    bool Init(HWND hwnd);
    void Shutdown();
    void Rescan();                       // re-enumerate devices (hot-plug)
    InputFrame Poll(double dt, const ControlsConfig& cfg, double carRotationDeg);

    // FFB on the wheel device
    bool HaveFfb() const { return cf_ != nullptr; }
    void SetForce(double f);             // -1..1 DI nominal
    void SetDamper(double coef);         // 0..1
    void StopForces();
    std::string FfbName() const { return ffbName_; }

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
    // keyboard / pad smoothing
    double kbSteer_ = 0, kbThr_ = 0, kbBrk_ = 0;
    bool prevBtn_[11] = {};
    // detection
    Detect detect_ = Detect::None; double detectLeft_ = 0; bool detectDone_ = false;
    std::vector<std::vector<long>> base_; std::vector<std::vector<long>> lo_, hi_;
    ControlsConfig detectResult_; bool haveDetectResult_ = false;
    std::mutex snapM_; std::vector<DeviceView> snap_; double snapT_ = 0;
};
