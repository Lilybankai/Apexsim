#include "input.h"
#include <xinput.h>
#include <algorithm>
#include <cmath>
#include <atomic>
#include "../core/mathx.h"
#include "../core/log.h"
#include <cstdlib>

const char* kAxisNames[kAxes] = {"X", "Y", "Z", "Rx", "Ry", "Rz", "Slider0", "Slider1"};

// The open force effects, for EmergencyStop (crash handler / exit paths on any thread).
static std::atomic<IDirectInputEffect*> gCf{nullptr}, gDamper{nullptr};
static std::atomic<IDirectInputDevice8W*> gFfbDev{nullptr};

void Input::EmergencyStop() {
    IDirectInputEffect* cf = gCf.load(); IDirectInputEffect* dp = gDamper.load(); IDirectInputDevice8W* dv = gFfbDev.load();
    if (cf) {
        DICONSTANTFORCE c{0};
        DIEFFECT e{}; e.dwSize = sizeof(e); e.dwFlags = DIEFF_CARTESIAN | DIEFF_OBJECTOFFSETS;
        e.cbTypeSpecificParams = sizeof(c); e.lpvTypeSpecificParams = &c;
        cf->SetParameters(&e, DIEP_TYPESPECIFICPARAMS | DIEP_NORESTART);
        cf->Stop();
    }
    if (dp) dp->Stop();
    if (dv) dv->SendForceFeedbackCommand(DISFFC_STOPALL);
}

static std::string Narrow(const std::wstring& w) {
    std::string s; for (wchar_t c : w) s += (c < 128 ? (char)c : '?'); return s;
}
static std::string Upper(std::string s) { for (auto& c : s) c = (char)toupper((unsigned char)c); return s; }

BOOL CALLBACK Input::EnumCb(const DIDEVICEINSTANCEW* inst, void* ctx) {
    ((Input*)ctx)->found_.push_back(*inst);
    return DIENUM_CONTINUE;
}

bool Input::Init(HWND hwnd) {
    hwnd_ = hwnd;
    if (FAILED(DirectInput8Create(GetModuleHandleW(nullptr), DIRECTINPUT_VERSION, IID_IDirectInput8W, (void**)&di_, nullptr))) di_ = nullptr;
    OpenDevices();
    return true;
}

void Input::Shutdown() { StopForces(); CloseDevices(); if (di_) { di_->Release(); di_ = nullptr; } }

void Input::Rescan() { CloseDevices(); OpenDevices(); }

void Input::CloseDevices() {
    if (cf_) SetForce(0);
    ReleaseEffects();
    if (ffbDev_ && ffbDev_->d && ffbDev_->exclusive) ffbDev_->d->SendForceFeedbackCommand(DISFFC_STOPALL);
    ffbState_ = FfbState::None;
    for (auto& d : devs_) if (d.d) { d.d->Unacquire(); d.d->Release(); }
    devs_.clear(); ffbDev_ = nullptr; ffbName_.clear();
}

void Input::OpenDevices() {
    if (!di_) return;
    found_.clear();
    di_->EnumDevices(DI8DEVCLASS_GAMECTRL, EnumCb, this, DIEDFL_ATTACHEDONLY);
    // which ones have force feedback?
    std::vector<DIDEVICEINSTANCEW> ffbList;
    {
        auto all = found_; found_.clear();
        di_->EnumDevices(DI8DEVCLASS_GAMECTRL, EnumCb, this, DIEDFL_ATTACHEDONLY | DIEDFL_FORCEFEEDBACK);
        ffbList = found_; found_ = all;
    }
    int ffbPick = -1;
    for (size_t i = 0; i < found_.size(); i++) {
        std::string n = Upper(Narrow(found_[i].tszProductName));
        if (n.find("VJOY") != std::string::npos) continue; // never drive a virtual device
        bool isFfb = std::any_of(ffbList.begin(), ffbList.end(), [&](auto& f) { return f.guidInstance == found_[i].guidInstance; });
        if (!isFfb) continue;
        if (ffbPick < 0 || (!ffbMatch_.empty() && n.find(Upper(ffbMatch_)) != std::string::npos)) ffbPick = (int)i;
    }
    devs_.reserve(found_.size());
    for (size_t i = 0; i < found_.size(); i++) {
        Dev dv;
        dv.name = Narrow(found_[i].tszProductName);
        if (Upper(dv.name).find("VJOY") != std::string::npos) continue;
        wchar_t g[64]; StringFromGUID2(found_[i].guidInstance, g, 64); dv.guid = Narrow(g);
        if (FAILED(di_->CreateDevice(found_[i].guidInstance, &dv.d, nullptr))) continue;
        dv.d->SetDataFormat(&c_dfDIJoystick2);
        dv.ffb = (int)i == ffbPick;
        // every device starts non-exclusive (input only); the FFB wheel is then switched to exclusive with
        // effects by TryExclusive (never in passive / test mode, so test runs can't take a wheel from a game)
        dv.d->SetCooperativeLevel(hwnd_, DISCL_NONEXCLUSIVE | DISCL_BACKGROUND);
        DIPROPRANGE rg{}; rg.diph.dwSize = sizeof(rg); rg.diph.dwHeaderSize = sizeof(DIPROPHEADER);
        rg.diph.dwHow = DIPH_DEVICE; rg.lMin = -32768; rg.lMax = 32767;
        dv.d->SetProperty(DIPROP_RANGE, &rg.diph);
        DIPROPDWORD dz{}; dz.diph.dwSize = sizeof(dz); dz.diph.dwHeaderSize = sizeof(DIPROPHEADER); dz.diph.dwHow = DIPH_DEVICE; dz.dwData = 0;
        dv.d->SetProperty(DIPROP_DEADZONE, &dz.diph);
        dv.d->Acquire();
        devs_.push_back(dv);
    }
    ffbState_ = FfbState::None;
    for (auto& d : devs_) if (d.ffb) {
        ffbDev_ = &d; ffbName_ = d.name;
        if (passive_) { ffbState_ = FfbState::Passive; Log("input: %s found, force feedback not opened (test mode: shared, non-exclusive)", d.name.c_str()); }
        else TryExclusive();
        break;
    }
}

// Switch the wheel to exclusive mode and create the effects. If another program holds it exclusively (or the
// effects can't be created), fall back to non-exclusive input and retry every 2 s from Poll.
bool Input::TryExclusive() {
    if (!ffbDev_ || passive_) return false;
    IDirectInputDevice8W* d = ffbDev_->d;
    ReleaseEffects();
    d->Unacquire();
    bool ok = SUCCEEDED(d->SetCooperativeLevel(hwnd_, DISCL_EXCLUSIVE | DISCL_BACKGROUND));
    if (ok) {
        DIPROPDWORD ac{}; ac.diph.dwSize = sizeof(ac); ac.diph.dwHeaderSize = sizeof(DIPROPHEADER);
        ac.diph.dwHow = DIPH_DEVICE; ac.dwData = DIPROPAUTOCENTER_OFF;
        d->SetProperty(DIPROP_AUTOCENTER, &ac.diph);
        ok = SUCCEEDED(d->Acquire());
    }
    if (ok && std::getenv("APEXSIM_FFB_FAIL") && ffbFailSim_ > 0) { ffbFailSim_--; ok = false; }   // test hook: simulate a busy wheel
    if (ok) { CreateEffects(*ffbDev_); ok = cf_ != nullptr; }
    if (!ok) {
        ReleaseEffects();
        d->Unacquire();
        d->SetCooperativeLevel(hwnd_, DISCL_NONEXCLUSIVE | DISCL_BACKGROUND);
        d->Acquire();
        ffbDev_->exclusive = false;
        if (ffbState_ != FfbState::Busy) Log("input: force feedback on %s not available (wheel busy in another program?) - retrying every 2 s", ffbName_.c_str());
        ffbState_ = FfbState::Busy;
        return false;
    }
    ffbDev_->exclusive = true;
    if (ffbState_ != FfbState::Active) Log("input: force feedback active on %s", ffbName_.c_str());
    ffbState_ = FfbState::Active; ffbActiveCount_++;
    return true;
}

void Input::ReleaseEffects() {
    gCf = nullptr; gDamper = nullptr; gFfbDev = nullptr;
    if (cf_) { cf_->Stop(); cf_->Release(); cf_ = nullptr; }
    if (damper_) { damper_->Stop(); damper_->Release(); damper_ = nullptr; }
}

void Input::CreateEffects(Dev& dv) {
    // Constant force + damper on X (identical to MyFFB, known good on MOZA bases).
    DWORD axes[1] = {DIJOFS_X}; LONG dir[1] = {0};
    DICONSTANTFORCE cf{0};
    DIEFFECT e{}; e.dwSize = sizeof(e); e.dwFlags = DIEFF_CARTESIAN | DIEFF_OBJECTOFFSETS;
    e.dwDuration = INFINITE; e.dwGain = DI_FFNOMINALMAX; e.dwTriggerButton = DIEB_NOTRIGGER;
    e.cAxes = 1; e.rgdwAxes = axes; e.rglDirection = dir;
    e.cbTypeSpecificParams = sizeof(cf); e.lpvTypeSpecificParams = &cf;
    if (SUCCEEDED(dv.d->CreateEffect(GUID_ConstantForce, &e, &cf_, nullptr))) cf_->Start(1, 0); else cf_ = nullptr;
    DICONDITION cond{}; cond.dwPositiveSaturation = cond.dwNegativeSaturation = DI_FFNOMINALMAX;
    DIEFFECT d = e; d.cbTypeSpecificParams = sizeof(cond); d.lpvTypeSpecificParams = &cond;
    if (SUCCEEDED(dv.d->CreateEffect(GUID_Damper, &d, &damper_, nullptr))) damper_->Start(1, 0); else damper_ = nullptr;
    lastMag_ = 0x7fffffff; lastDamp_ = -1;
    gCf = cf_; gDamper = damper_; gFfbDev = dv.d;
}

void Input::SetForce(double f) {
    if (!cf_) return;
    long mag = (long)(Clamp(f, -1.0, 1.0) * DI_FFNOMINALMAX);
    if (mag == lastMag_) return;
    lastMag_ = mag;
    DICONSTANTFORCE cf{mag};
    DIEFFECT e{}; e.dwSize = sizeof(e); e.dwFlags = DIEFF_CARTESIAN | DIEFF_OBJECTOFFSETS;
    e.cbTypeSpecificParams = sizeof(cf); e.lpvTypeSpecificParams = &cf;
    HRESULT hr = cf_->SetParameters(&e, DIEP_TYPESPECIFICPARAMS | DIEP_NORESTART);
    if ((hr == DIERR_INPUTLOST || hr == DIERR_NOTACQUIRED || hr == DIERR_NOTEXCLUSIVEACQUIRED) && ffbDev_) {
        // lost the device (another program took it, USB hiccup): reacquire + restart; if that fails, hand over to
        // the 2 s retry (no Acquire spam at 1 kHz)
        lastMag_ = 0x7fffffff;
        if (FAILED(ffbDev_->d->Acquire()) || FAILED(cf_->Start(1, 0))) {
            Log("input: force feedback lost on %s (0x%08lX)", ffbName_.c_str(), (unsigned long)hr);
            TryExclusive();
        } else if (damper_) { damper_->Start(1, 0); lastDamp_ = -1; }
    }
}

void Input::SetDamper(double coef) {
    if (!damper_) return;
    long c = (long)(Clamp(coef, 0.0, 1.0) * DI_FFNOMINALMAX);
    if (std::abs(c - lastDamp_) < 50) return;
    lastDamp_ = c;
    DICONDITION cond{}; cond.lPositiveCoefficient = cond.lNegativeCoefficient = c;
    cond.dwPositiveSaturation = cond.dwNegativeSaturation = DI_FFNOMINALMAX;
    DIEFFECT e{}; e.dwSize = sizeof(e); e.dwFlags = DIEFF_CARTESIAN | DIEFF_OBJECTOFFSETS;
    e.cbTypeSpecificParams = sizeof(cond); e.lpvTypeSpecificParams = &cond;
    HRESULT hr = damper_->SetParameters(&e, DIEP_TYPESPECIFICPARAMS | DIEP_NORESTART);
    if (hr == DIERR_INPUTLOST || hr == DIERR_NOTACQUIRED || hr == DIERR_NOTEXCLUSIVEACQUIRED) lastDamp_ = -1;   // SetForce handles the reacquire
}

void Input::StopForces() { if (cf_) { SetForce(0); } if (damper_) SetDamper(0); }

long Input::AxisVal(const DIJOYSTATE2& s, int a) {
    switch (a) {
        case 0: return s.lX; case 1: return s.lY; case 2: return s.lZ;
        case 3: return s.lRx; case 4: return s.lRy; case 5: return s.lRz;
        case 6: return s.rglSlider[0]; case 7: return s.rglSlider[1];
    }
    return 0;
}

Input::Dev* Input::Find(const std::string& name) {
    for (auto& d : devs_) if (d.name == name && d.ok) return &d;
    return nullptr;
}

void Input::StartDetect(Detect d) {
    detect_ = d; detectLeft_ = (d == Detect::Steer || d == Detect::Throttle || d == Detect::Brake || d == Detect::Clutch) ? 4.0 : 6.0;
    base_.clear(); lo_.clear(); hi_.clear();
    for (auto& dv : devs_) {
        std::vector<long> b(kAxes); for (int a = 0; a < kAxes; a++) b[a] = AxisVal(dv.st, a);
        base_.push_back(b); lo_.push_back(b); hi_.push_back(b);
    }
    for (int i = 0; i < 128 && false; i++) {}
    haveDetectResult_ = false;
}

void Input::UpdateDetect(double dt, ControlsConfig*) {
    if (detect_ == Detect::None) return;
    detectLeft_ -= dt;
    bool axisMode = detect_ == Detect::Steer || detect_ == Detect::Throttle || detect_ == Detect::Brake || detect_ == Detect::Clutch;
    if (base_.size() != devs_.size()) { detect_ = Detect::None; return; }
    if (axisMode) {
        for (size_t i = 0; i < devs_.size(); i++) for (int a = 0; a < kAxes; a++) {
            long v = AxisVal(devs_[i].st, a);
            lo_[i][a] = std::min(lo_[i][a], v); hi_[i][a] = std::max(hi_[i][a], v);
        }
        if (detectLeft_ <= 0) {
            // axis with the biggest excursion from its resting value
            long best = 6000; int bi = -1, ba = -1;
            for (size_t i = 0; i < devs_.size(); i++) for (int a = 0; a < kAxes; a++) {
                long ex = std::max(hi_[i][a] - base_[i][a], base_[i][a] - lo_[i][a]);
                if (ex > best) { best = ex; bi = (int)i; ba = a; }
            }
            if (bi >= 0) {
                AxisBind b; b.device = devs_[bi].name; b.axis = ba; b.rest = base_[bi][ba];
                b.full = (hi_[bi][ba] - base_[bi][ba] > base_[bi][ba] - lo_[bi][ba]) ? hi_[bi][ba] : lo_[bi][ba];
                if (detect_ == Detect::Steer) { b.rest = 0; b.full = 32767; }
                switch (detect_) {
                    case Detect::Steer: detectResult_.steer = b; break;
                    case Detect::Throttle: detectResult_.throttle = b; break;
                    case Detect::Brake: detectResult_.brake = b; break;
                    default: detectResult_.clutch = b; break;
                }
                haveDetectResult_ = true;
            }
            detectDone_ = true; detect_ = Detect::None;
        }
    } else {
        for (auto& dv : devs_) for (int b = 0; b < 128; b++) if (dv.st.rgbButtons[b] & 0x80) {
            ButtonBind bb{dv.name, b};
            switch (detect_) {
                case Detect::ShiftUp: detectResult_.shiftUp = bb; break;
                case Detect::ShiftDown: detectResult_.shiftDown = bb; break;
                case Detect::Reset: detectResult_.resetCar = bb; break;
                case Detect::AbsUp: detectResult_.absUp = bb; break;
                case Detect::AbsDown: detectResult_.absDown = bb; break;
                case Detect::TcUp: detectResult_.tcUp = bb; break;
                default: detectResult_.tcDown = bb; break;
            }
            haveDetectResult_ = true; detectDone_ = true; detect_ = Detect::None; return;
        }
        if (detectLeft_ <= 0) { detectDone_ = true; detect_ = Detect::None; }
    }
    detectResult_.steer.device.size(); // keep fields
}

bool Input::DetectFinished(ControlsConfig& cfg) {
    if (!detectDone_) return false;
    detectDone_ = false;
    if (!haveDetectResult_) return true;
    auto take = [](AxisBind& dst, AxisBind& src) { if (src.Valid()) { dst = src; src = AxisBind{}; } };
    auto takeB = [](ButtonBind& dst, ButtonBind& src) { if (src.Valid()) { dst = src; src = ButtonBind{}; } };
    take(cfg.steer, detectResult_.steer); take(cfg.throttle, detectResult_.throttle);
    take(cfg.brake, detectResult_.brake); take(cfg.clutch, detectResult_.clutch);
    takeB(cfg.shiftUp, detectResult_.shiftUp); takeB(cfg.shiftDown, detectResult_.shiftDown);
    takeB(cfg.resetCar, detectResult_.resetCar);
    takeB(cfg.absUp, detectResult_.absUp); takeB(cfg.absDown, detectResult_.absDown);
    takeB(cfg.tcUp, detectResult_.tcUp); takeB(cfg.tcDown, detectResult_.tcDown);
    return true;
}

InputFrame Input::Poll(double dt, const ControlsConfig& cfg, double carRotationDeg) {
    InputFrame f;
    if (cfg.ffbDeviceMatch != ffbMatch_) { ffbMatch_ = cfg.ffbDeviceMatch; if (di_) Rescan(); }
    for (auto& dv : devs_) {
        dv.d->Poll();
        HRESULT hr = dv.d->GetDeviceState(sizeof(dv.st), &dv.st);
        if (hr == DIERR_INPUTLOST || hr == DIERR_NOTACQUIRED) { dv.d->Acquire(); dv.ok = false; }
        else dv.ok = SUCCEEDED(hr);
    }
    UpdateDetect(dt, nullptr);
    if (ffbState_ == FfbState::Busy && ffbDev_ && di_) {
        ffbRetryT_ += dt;
        if (ffbRetryT_ > 2.0) { ffbRetryT_ = 0; TryExclusive(); }
    }

    auto axis = [&](const AxisBind& b, bool& have) -> double {
        have = false;
        if (!b.Valid()) return 0;
        Dev* d = Find(b.device); if (!d) return 0;
        have = true; return (double)AxisVal(d->st, b.axis);
    };
    auto pedal = [&](const AxisBind& b, bool& have) -> double {
        double raw = axis(b, have); if (!have) return 0;
        double span = b.full - b.rest; if (std::fabs(span) < 100) return 0;
        double v = Clamp((raw - b.rest) / span, 0.0, 1.0);
        return Clamp((v - cfg.pedalDeadzone) / (1 - 2 * cfg.pedalDeadzone), 0.0, 1.0);
    };
    auto button = [&](const ButtonBind& b) -> bool {
        if (!b.Valid()) return false;
        Dev* d = Find(b.device); return d && (d->st.rgbButtons[b.button] & 0x80);
    };

    bool hs, ht, hb, hc;
    double rawSteer = axis(cfg.steer, hs);
    double thr = pedal(cfg.throttle, ht), brk = pedal(cfg.brake, hb), clu = pedal(cfg.clutch, hc);
    brk = std::pow(brk, cfg.brakeGamma);

    bool focus = GetForegroundWindow() == hwnd_;
    auto key = [&](int vk) { return focus && (GetAsyncKeyState(vk) & 0x8000); };

    // XInput pad
    XINPUT_STATE xs{}; bool pad = XInputGetState(0, &xs) == ERROR_SUCCESS;

    f.wheelBound = cfg.steer.Valid();
    if (hs) {
        f.steerDeg = rawSteer / 32768.0 * cfg.wheelBaseRotation / 2;
        f.haveWheel = true; f.source = 1;
    } else {
        // keyboard / pad: report the raw target; the sim's VirtualSteer (speed-sensitive, rate-limited,
        // counter-steer help) turns it into a steering angle and fills steerDeg
        double target = 0;
        if (pad) {
            double lx = xs.Gamepad.sThumbLX / 32767.0;
            double dz = Clamp(cfg.padDeadzone, 0.0, 0.4); lx = std::fabs(lx) < dz ? 0 : (lx - Sgn(lx) * dz) / (1 - dz);
            target = Sgn(lx) * std::pow(std::fabs(lx), Clamp(cfg.padCurve, 1.0, 3.0));
            f.source = 2;
        }
        bool kl = key(VK_LEFT) || key('A'), kr = key(VK_RIGHT) || key('D');
        if (kl != kr) { target = kl ? -1.0 : 1.0; f.source = 3; }
        else if (kl && kr) { target = 0; f.source = 3; }
        f.steerTarget = Clamp(target, -1.0, 1.0);
        f.steerDeg = 0;
    }
    (void)carRotationDeg;
    // pedals: real pedals if bound, otherwise pad/keyboard
    double kT = 0, kB = 0;
    if (pad) { kT = xs.Gamepad.bRightTrigger / 255.0; kB = xs.Gamepad.bLeftTrigger / 255.0; }
    if (key(VK_UP) || key('W')) kT = 1;
    if (key(VK_DOWN) || key('S')) kB = 1;
    kbThr_ += Clamp(kT - kbThr_, -dt * 6, dt * 4);
    kbBrk_ += Clamp(kB - kbBrk_, -dt * 8, dt * 10);   // brake key: full in 0.1 s (ABS does the modulation)
    f.throttle = ht ? std::max(thr, kbThr_) : kbThr_;
    f.brake = hb ? std::max(brk, kbBrk_) : kbBrk_;
    f.clutch = hc ? clu : 0.0;

    // steering velocity (deg/s), filtered
    steerVel_ += 0.2 * ((f.steerDeg - lastSteerDeg_) / std::max(dt, 1e-4) - steerVel_);
    lastSteerDeg_ = f.steerDeg; f.steerVelDps = steerVel_;

    // buttons (edges handled by consumers; we report level)
    bool padUp = pad && (xs.Gamepad.wButtons & (XINPUT_GAMEPAD_A | XINPUT_GAMEPAD_RIGHT_SHOULDER));
    bool padDn = pad && (xs.Gamepad.wButtons & (XINPUT_GAMEPAD_X | XINPUT_GAMEPAD_LEFT_SHOULDER));
    f.shiftUp = button(cfg.shiftUp) || key('E') || key(VK_LSHIFT) || padUp;
    f.shiftDown = button(cfg.shiftDown) || key('Q') || key(VK_LCONTROL) || padDn;
    f.reset = button(cfg.resetCar) || (pad && (xs.Gamepad.wButtons & XINPUT_GAMEPAD_BACK));
    f.absUp = button(cfg.absUp); f.absDown = button(cfg.absDown);
    f.tcUp = button(cfg.tcUp); f.tcDown = button(cfg.tcDown);

    // UI snapshot at ~30 Hz
    snapT_ += dt;
    if (snapT_ > 0.033) {
        snapT_ = 0;
        std::vector<DeviceView> v;
        for (auto& d : devs_) {
            DeviceView dv; dv.name = d.name; dv.ffb = d.ffb; dv.exclusive = d.exclusive;
            for (int a = 0; a < kAxes; a++) dv.axes[a] = AxisVal(d.st, a);
            for (int b = 0; b < 128; b++) if (d.st.rgbButtons[b] & 0x80) dv.pressed.push_back(b);
            v.push_back(dv);
        }
        std::lock_guard<std::mutex> g(snapM_); snap_ = std::move(v);
    }
    return f;
}

std::vector<DeviceView> Input::Snapshot() { std::lock_guard<std::mutex> g(snapM_); return snap_; }
