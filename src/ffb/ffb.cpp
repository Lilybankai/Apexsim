#include "ffb.h"
#include <cmath>

double Ffb::Tick(const FfbSettings& s, const Car& car, double steerDeg, double steerVel, double carRotation,
                 bool running, double dt, double* damperOut) {
    const CarTelemetry& t = car.tel;
    double speed = t.speed;

    // ---- base: physics torque at the steering wheel ----
    // Car convention: + = pushes the wheel RIGHT. Everything below is in "turns the wheel right" units
    // and converted to DirectInput with dirSign at the end.
    double nm = t.steerTorqueNm;
    double base = nm / std::max(1.0, s.refNm);
    // split low/high frequency: high part = road texture, scaled by the "road" slider
    double a = dt / (1.0 / (2 * kPi * 8.0) + dt);
    lpBase_ += a * (base - lpBase_);
    double hp = base - lpBase_;
    base = lpBase_ + hp * s.road;
    // centre boost (MyFFB): lift tiny forces so the centre isn't dead
    double b = Clamp(s.centerBoost, 0.0, 0.5);
    base = base * (1 - b) + b * std::tanh(base / 0.12);

    // ---- effects (sign-agnostic vibrations) ----
    double kerb = 0, slip = 0, absFx = 0, eng = 0, lock = 0, spin = 0;
    {
        bool onKerb = car.w[FL].surface == SURF_KERB || car.w[FR].surface == SURF_KERB;
        // the physics torque already carries the kerb ridges; this optional layer reinforces the same
        // rhythm (speed / ridge pitch, a sine, not a square buzz) for bases that soften high frequencies
        double f = Clamp(speed / kKerbRidgePitch, 8.0, 120.0);
        phKerb_ = std::fmod(phKerb_ + 2 * kPi * f * dt, 2 * kPi);
        if (onKerb && speed > 2) kerb = s.kerbs * 0.03 * Clamp(speed / 20, 0.0, 1.0) * std::sin(phKerb_);
        // front scrub: grows as fronts approach and pass the peak
        double rho = 0.5 * (car.w[FL].rho + car.w[FR].rho);
        double amt = speed > 3 ? Clamp((rho - 0.85) / 0.6, 0.0, 1.0) : 0.0;
        phSlip_ = std::fmod(phSlip_ + 2 * kPi * (28 + speed * 0.3) * dt, 2 * kPi);
        slip = s.slips * 0.035 * amt * std::sin(phSlip_);
        phAbs_ = std::fmod(phAbs_ + 2 * kPi * 16 * dt, 2 * kPi);
        if (t.absActive) absFx = s.abs * 0.05 * (std::sin(phAbs_) > 0 ? 1 : -1);
        phEng_ = std::fmod(phEng_ + 2 * kPi * Clamp(t.rpm / 60.0 * 1.5, 20.0, 180.0) * dt, 2 * kPi);
        eng = s.engine * 0.008 * std::sin(phEng_) * (0.4 + 0.6 * t.throttle);
        // lock-up (fronts, ABS off or overwhelmed) and wheelspin (rears)
        double lk = std::max(-car.w[FL].kappa, -car.w[FR].kappa);
        phLock_ = std::fmod(phLock_ + 2 * kPi * 22 * dt, 2 * kPi);
        if (speed > 3 && lk > 0.25) lock = s.lockups * 0.06 * Clamp((lk - 0.25) / 0.4, 0.0, 1.0) * std::sin(phLock_);
        double sp = std::max(car.w[RL].kappa, car.w[RR].kappa);
        phSpin_ = std::fmod(phSpin_ + 2 * kPi * 32 * dt, 2 * kPi);
        if (speed > 2 && sp > 0.2) spin = s.wheelspin * 0.04 * Clamp((sp - 0.2) / 0.4, 0.0, 1.0) * std::sin(phSpin_);
    }

    double total = s.gain * (base + kerb + slip + absFx + eng + lock + spin);

    // ---- gating ----
    bool active = s.enabled && running;
    fade_ = Clamp(fade_ + (active ? dt / 0.5 : -dt / 0.25), 0.0, 1.0);

    // soft bump stop at the car's lock (wheelbase set wider, e.g. 720 in Pit House)
    double soft = 0, half = carRotation / 2;
    double excess = std::fabs(steerDeg) - half;
    if (excess > 0 && s.enabled) {
        soft = -Sgn(steerDeg) * Clamp(excess / 4.0, 0.0, 1.0) * s.softLock;
        soft += -Clamp(steerVel * 0.004, -0.5, 0.5) * s.softLock;
    }
    // stability damping (force to the right = -k * wheel velocity)
    double lowW = 1 - Clamp(speed / 8.0, 0.0, 1.0), hiW = Clamp((speed - 15.0) / 35.0, 0.0, 1.0);
    double k = 0.004 * (s.lowSpeedDamping * lowW + s.hsDamping * hiW);
    double stab = Clamp(-k * steerVel, -0.3, 0.3) * fade_;

    double right = total * fade_ + soft + stab;   // "turns the wheel right" units
    if (pulseTicks_ > 0) { pulseTicks_--; right = 0.15; }
    if (calibTicks_ > 0) {
        right = 0.12; // direction unknown during calibration: push "DI +" and see where it goes
        if (--calibTicks_ == 0) {
            double d = steerDeg - calibStart_;
            calibResult_ = std::fabs(d) < 1.0 ? 99 : (d > 0 ? 1 : -1);
        }
    }
    double target = calibTicks_ > 0 ? right : right * (s.dirSign == 0 ? -1 : s.dirSign);

    // soft-knee limiter (MyFFB): linear to 70% of limit, tanh above
    double lim = Clamp(s.masterLimit, 0.0, 1.0);
    bool clipped = std::fabs(target) >= lim;
    double knee = 0.7 * lim, room = lim - knee, at = std::fabs(target);
    if (at > knee && room > 1e-6) target = Sgn(target) * (knee + room * std::tanh((at - knee) / room));
    target = Clamp(target, -lim, lim);
    out_ += Clamp(target - out_, -0.05, 0.05); // slew: full scale in 20 ms

    double lowSpeed = 1.0 / (1.0 + speed / 10.0);
    double damp = s.damperGain * std::max(s.minimumDamper, s.dynamicDamping * lowSpeed) * fade_;
    if (damperOut) *damperOut = s.enabled ? damp : 0;

    // stats
    tickCount_++; clipCount_ += clipped && active;
    statT_ += dt;
    if (statT_ >= 1.0) { st_.clipPct = 100.0 * clipCount_ / std::max(1, tickCount_); clipCount_ = tickCount_ = 0; statT_ = 0; }
    st_.out = out_; st_.base = base; st_.damper = damp; st_.steerNm = nm;
    st_.road = hp; st_.kerb = kerb; st_.slip = slip; st_.absFx = absFx; st_.active = active;
    lastSteer_ = steerDeg;
    return s.enabled || pulseTicks_ > 0 || calibTicks_ > 0 ? out_ : 0.0;
}
