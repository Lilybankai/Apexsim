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

    // ---- effect layers (all in normalised units before gain; + = turns the wheel right) ----
    auto sstep = [](double e0, double e1, double x) { double t = Clamp((x - e0) / (e1 - e0), 0.0, 1.0); return t * t * (3 - 2 * t); };
    double kerb = 0, slip = 0, absFx = 0, eng = 0, lock = 0, spin = 0, tex = 0, gearFx = 0, impFx = 0;
    const bool onKerb = car.w[FL].surface == SURF_KERB || car.w[FR].surface == SURF_KERB;
    {
        // Road texture: the front tyres' vertical deflection (box-averaged over the 4 kHz substeps), high-
        // passed at 5 Hz (load transfer and crests are not texture). A bump under the left front pushes that
        // wheel back at the hub and pulls the rim left, so the left-right difference sets the sign; a bit
        // of the sum adds a short bipolar knock for joints both tyres cross together. 0.18 per mm (MyFFB's
        // LMU road scale was 0.12, but LMU's deflection also carried its own fine texture). Low-passed at
        // 150 Hz (a wheelbase renders little above that), faded in from walking pace, soft-clipped at +-0.2
        // (a kerb strike saturates).
        const double pL = car.w[FL].penAvg, pR = car.w[FR].penAvg;
        if (!haveTex_) { lastPL_ = pL; lastPR_ = pR; haveTex_ = true; }
        const double rc = 1.0 / (2 * kPi * 5.0), ah = rc / (rc + dt);
        hpL_ = ah * (hpL_ + pL - lastPL_); hpR_ = ah * (hpR_ + pR - lastPR_);
        lastPL_ = pL; lastPR_ = pR;
        const double diffMm = (hpL_ - hpR_) * 1000, sumMm = 0.5 * (hpL_ + hpR_) * 1000;
        double raw = -0.18 * (diffMm + 0.3 * sumMm) * sstep(1.0, 8.0, speed);
        const double al = dt / (1.0 / (2 * kPi * 150.0) + dt);
        lpTex_ += al * (raw - lpTex_);
        raw = 0.2 * std::tanh(lpTex_ / 0.2);
        tex = s.roadTexture * raw;
        // kerb rumble: the ridges are already in the texture; on a kerb this layer adds to it and keeps the
        // ridge rhythm (speed / ridge pitch, a sine, not a square buzz) for bases that soften highs
        double f = Clamp(speed / kKerbRidgePitch, 8.0, 160.0);
        phKerb_ = std::fmod(phKerb_ + 2 * kPi * f * dt, 2 * kPi);
        if (onKerb && speed > 2) kerb = s.kerbs * (0.3 * raw + 0.02 * Clamp(speed / 20, 0.0, 1.0) * std::sin(phKerb_));
        // front scrub: grows as the fronts approach and pass the peak, with their sliding speed
        double rho = 0.5 * (car.w[FL].rho + car.w[FR].rho), ssF = 0.5 * (car.w[FL].slipSpeed + car.w[FR].slipSpeed);
        double amt = speed > 3 ? sstep(0.85, 1.35, rho) * (0.5 + 0.5 * sstep(0.5, 4.0, ssF)) : 0.0;
        phSlip_ = std::fmod(phSlip_ + 2 * kPi * (28 + speed * 0.3) * dt, 2 * kPi);
        slip = s.slips * 0.035 * amt * std::sin(phSlip_);
        // ABS: the modulator's ~16 Hz pressure pulses, a soft square (fundamental + 3rd harmonic)
        phAbs_ = std::fmod(phAbs_ + 2 * kPi * 16 * dt, 2 * kPi);
        if (t.absActive) absFx = s.abs * 0.05 * (std::sin(phAbs_) + 0.3 * std::sin(3 * phAbs_));
        // engine: rpm-synchronous (1.5 order of the I6), fades out above ~160 Hz where a wheelbase only hums
        double fe = t.rpm / 60.0 * 1.5;
        phEng_ = std::fmod(phEng_ + 2 * kPi * Clamp(fe, 20.0, 200.0) * dt, 2 * kPi);
        eng = s.engine * 0.012 * std::sin(phEng_) * (0.4 + 0.6 * t.throttle) * (1 - sstep(140.0, 200.0, fe));
        // lock-up (fronts, ABS off or overwhelmed) and wheelspin (rears)
        double lk = std::max(-car.w[FL].kappa, -car.w[FR].kappa);
        phLock_ = std::fmod(phLock_ + 2 * kPi * 22 * dt, 2 * kPi);
        if (speed > 3 && lk > 0.25) lock = s.lockups * 0.06 * Clamp((lk - 0.25) / 0.4, 0.0, 1.0) * std::sin(phLock_);
        double sp = std::max(car.w[RL].kappa, car.w[RR].kappa);
        phSpin_ = std::fmod(phSpin_ + 2 * kPi * 32 * dt, 2 * kPi);
        if (speed > 2 && sp > 0.2) spin = s.wheelspin * 0.04 * Clamp((sp - 0.2) / 0.4, 0.0, 1.0) * std::sin(phSpin_);
        // gearshift: a short damped knock (~28 Hz, 30 ms decay) when a shift completes; upshifts a bit harder
        if (lastGearCh_ < 0) lastGearCh_ = t.gearChanges;
        if (t.gearChanges != lastGearCh_) { lastGearCh_ = t.gearChanges; gearT_ = 0; gearAmp_ = 0.07 * (t.shiftingUp ? 1.0 : 0.75); }
        if (gearT_ < 0.15) { gearFx = s.gearShift * gearAmp_ * std::exp(-gearT_ / 0.03) * std::sin(2 * kPi * 28 * gearT_); gearT_ += dt; }
        // impacts: a wall hit (by its normal speed) or a front bump-stop strike (by how hard it lands)
        if (lastWall_ < 0) lastWall_ = t.wallHits;
        if (t.wallHits != lastWall_) { lastWall_ = t.wallHits; impT_ = 0; impAmp_ = 0.25 * Clamp(t.lastImpact / 8.0, 0.15, 1.0); impF_ = 16; }
        for (int k = 0; k < 2; k++) {
            const Wheel& w = car.w[k];
            if (w.stopF > 2500 && stopPrev_[k] <= 2500 && w.travelVel > 0.3) {
                double a2 = 0.12 * Clamp(w.travelVel / 1.5, 0.0, 1.0);
                if (a2 > impAmp_ * std::exp(-impT_ / 0.05)) { impT_ = 0; impAmp_ = a2; impF_ = 24; }
            }
            stopPrev_[k] = w.stopF;
        }
        if (impT_ < 0.25) { impFx = s.impacts * impAmp_ * std::exp(-impT_ / 0.05) * std::sin(2 * kPi * impF_ * impT_); impT_ += dt; }
    }
    // the layers together are capped (a pile-up of effects never outweighs the steering itself)
    double fx = tex + kerb + slip + absFx + eng + lock + spin + gearFx + impFx;
    fx = 0.6 * std::tanh(fx / 0.6);

    double total = s.gain * (base + fx);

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
    st_.tex = tex; st_.gear = gearFx; st_.impact = impFx; st_.engine = eng; st_.lock = lock + spin; st_.effects = fx;
    lastSteer_ = steerDeg;
    return s.enabled || pulseTicks_ > 0 || calibTicks_ > 0 ? out_ : 0.0;
}
