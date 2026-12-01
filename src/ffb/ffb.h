#pragma once
// Force feedback: physics steering torque -> wheel. Runs inside the 1 kHz physics loop, so there is
// no telemetry hop and no interpolation (MyFFB's biggest limitation in LMU).
//
// Pipeline (MyFFB heritage):
//   base   = steering-wheel torque (Nm, from rack moment / ratio / assist) / refNm
//   road   = high-passed part of base, scaled (road texture is already IN the physics torque)
//   + kerb rumble, front scrub vibration, ABS pulse, lock-up / wheelspin buzz, engine vibration
//   center boost, soft-knee limiter, slew limit, fade in/out, soft bump stop at car lock,
//   stability damping (low speed + high speed), DirectInput damper effect.
#include "../physics/car.h"

struct FfbSettings {
    double gain = 0.42;          // MyFFB baseline-v2 (your tuned AC EVO-matched value)
    double refNm = 26;           // steering-wheel torque that maps to 100% before gain
    double road = 1.0;           // scale of high-frequency torque content (>~8 Hz)
    double kerbs = 1.0, slips = 1.0, abs = 1.0, lockups = 0.6, wheelspin = 0.4, engine = 0.3;
    double centerBoost = 0.06;
    double minimumDamper = 0.17, damperGain = 0.03, dynamicDamping = 0.19; // DI damper (AC EVO style)
    double lowSpeedDamping = 0.5, hsDamping = 0.15;  // stability damping in the constant force
    double softLock = 1.0;
    double masterLimit = 1.0;
    int dirSign = -1;            // +1: positive DI force turns wheel right. MOZA R9 = -1 (from MyFFB)
    bool enabled = true;
};

struct FfbStatus {
    double out = 0, base = 0, clipPct = 0, damper = 0, steerNm = 0;
    double road = 0, kerb = 0, slip = 0, absFx = 0;
    bool active = false;
};

class Ffb {
public:
    // steerDeg: physical wheel angle; carRotation: lock-to-lock (deg); running: sim live & not paused.
    // Returns DI force -1..1; damper written to *damper.
    double Tick(const FfbSettings& s, const Car& car, double steerDeg, double steerVelDps, double carRotation,
                bool running, double dt, double* damper);
    void TestPulse() { pulseTicks_ = 300; }
    void Calibrate(double steerDeg) { calibTicks_ = 400; calibStart_ = steerDeg; }
    int TakeCalibResult() { int r = calibResult_; calibResult_ = 0; return r; }
    FfbStatus Status() const { return st_; }
private:
    double fade_ = 0, out_ = 0, lpBase_ = 0;
    double phKerb_ = 0, phSlip_ = 0, phAbs_ = 0, phEng_ = 0, phLock_ = 0, phSpin_ = 0;
    int pulseTicks_ = 0, calibTicks_ = 0, calibResult_ = 0; double calibStart_ = 0, lastSteer_ = 0;
    int clipCount_ = 0, tickCount_ = 0; double statT_ = 0;
    FfbStatus st_;
};
