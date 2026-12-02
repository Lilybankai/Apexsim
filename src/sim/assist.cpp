#include "assist.h"
#include <algorithm>
#include <cmath>

double VirtualSteer::Limit(const Car& c, double sens) {
    const CarParams& p = c.Params();
    double v = std::max(0.0, Dot(c.vel, c.Fwd()));
    double halfLockRoad = p.wheelRotation / 2 / p.steerRatio;               // road-wheel deg at full lock
    double ayMax = 13.0 + 0.0025 * v * v;                                  // m/s^2, grows with downforce
    double kin = v > 1 ? std::atan(p.wheelbase * ayMax / (v * v)) / kDeg : 90.0;
    double useDeg = kin + p.front.tyre.peakSlipAngleDeg * 0.9;
    double frac = Clamp(useDeg / halfLockRoad, 0.12, 1.0);
    return 1.0 + (frac - 1.0) * Clamp(sens, 0.0, 1.0);
}

double VirtualSteer::Update(double target, int source, const Car& c, const DriveAssists& a, double dt) {
    const CarParams& p = c.Params();
    double v = std::max(0.0, Dot(c.vel, c.Fwd()));
    limit_ = Limit(c, a.steerSpeedSens);
    double want = Clamp(target, -1.0, 1.0) * limit_;
    // virtual wheel speed (fraction of half lock per second): slower at speed so a tap or a flick of the
    // stick is not a snap of lock; returning to centre is quicker than turning in.
    double sp = Clamp(v / 70.0, 0.0, 1.0);
    double in = source == 3 ? (1.6 + (0.55 - 1.6) * sp) : (4.0 + (1.3 - 4.0) * sp);
    // keyboard: rate relative to the speed-dependent limit so a key press reaches the limit in the same time
    if (source == 3) in *= std::max(limit_, 0.25);
    in *= Clamp(a.steerSpeed, 0.3, 3.0);
    bool toCentre = std::fabs(want) < std::fabs(cur_) && want * cur_ >= 0;
    bool reverse = want * cur_ < 0;
    double rate = toCentre || reverse ? in * 2.0 : in;
    cur_ += Clamp(want - cur_, -rate * dt, rate * dt);
    // counter-steer help: point the front wheels along the velocity in a slide (deadband: normal cornering)
    double csWant = 0;
    if (a.counterSteer > 0 && v > 6) {
        double vLat = Dot(c.vel, c.Right()), vLong = std::max(1.0, Dot(c.vel, c.Fwd()));
        double beta = std::atan2(vLat, vLong) / kDeg;                     // + = travelling to the right of the nose
        double ex = std::max(0.0, std::fabs(beta) - 2.5);
        double halfLockRoad = p.wheelRotation / 2 / p.steerRatio;
        csWant = (beta > 0 ? 1 : -1) * Clamp(a.counterSteer, 0.0, 1.0) * 0.9 * ex / halfLockRoad;
    }
    cs_ += (csWant - cs_) * std::min(1.0, dt / 0.04);
    return Clamp(cur_ + cs_, -1.0, 1.0);
}

void AutoShifter::Update(const Car& c, CarInput& in, double dt) {
    if (hold_ > 0) { hold_ -= dt; return; }
    if (c.tel.shifting) return;
    const CarParams& p = c.Params();
    auto ratio = [&](int g) { return g >= 1 && g <= CarParams::kGears ? p.gear[g - 1] : 0.0; };
    double rpm = c.tel.rpm;
    double rearSlip = std::max(c.w[RL].kappa, c.w[RR].kappa);
    if (c.gear == 0 && in.throttle > 0.1 && in.brake < 0.1) { in.shiftUp = true; hold_ = 0.3; return; }
    if (c.gear >= 1 && c.gear < CarParams::kGears && rpm > p.shiftRpm - 60 && in.throttle > 0.3 && rearSlip < 0.2) {
        in.shiftUp = true; hold_ = 0.35; return;
    }
    if (c.gear > 1) {
        double rpmBelow = rpm * ratio(c.gear - 1) / std::max(1e-6, ratio(c.gear));
        bool braking = in.brake > 0.1;
        double floorRpm = braking ? p.shiftRpm - 700 : p.shiftRpm - 1500;   // braking: blip down early for engine braking
        if (rpmBelow < floorRpm && (rpm < 4300 || braking)) { in.shiftDown = true; hold_ = braking ? 0.28 : 0.6; }
    }
}
