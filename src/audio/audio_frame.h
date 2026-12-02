#pragma once
// Car -> AudioFrame (call from the sim thread every physics tick, then Audio::Push).
// Separate from audio.h so only the sim (and tests) include the physics headers.
#include <cmath>
#include "audio.h"
#include "../physics/car.h"

// `f` must be the same persistent object every tick: bumpPeak[] is a peak-hold of its previous value.
// Track surface comes from the wheels; callers may override f.surface / f.travelVel afterwards.
inline void AudioFrameFromCar(const Car& c, double pedal, AudioFrame& f, double dt = 0.001) {
    const CarTelemetry& t = c.tel;
    const CarParams& p = c.Params();
    f.rpm = (float)t.rpm; f.throttle = (float)t.thrEff; f.pedal = (float)pedal;
    f.engineTorque = (float)t.engineTorque; f.boost = (float)t.boost; f.tcCut = (float)t.tcCut;
    f.gear = t.gear; f.gearChanges = t.gearChanges; f.limiter = t.limiter;
    f.shifting = t.shifting; f.shiftingUp = t.shiftingUp;
    f.speed = (float)t.speed; f.latG = (float)t.latG; f.longG = (float)t.longG; f.abs = t.absActive;
    f.brake = (float)t.brake;
    double decay = std::exp(-dt / 0.025);
    for (int i = 0; i < 4; i++) {
        const Wheel& w = c.w[i];
        double r = w.front ? p.front.tyre.radius : p.rear.tyre.radius;
        f.slipSpeed[i] = (float)w.slipSpeed; f.rho[i] = (float)w.rho; f.kappa[i] = (float)w.kappa;
        f.alphaDeg[i] = (float)w.alphaDeg; f.fz[i] = (float)w.fz; f.travelVel[i] = (float)w.travelVel;
        f.wheelSpeed[i] = (float)(w.omega * r); f.surface[i] = w.surface; f.contact[i] = w.contact;
        f.bumpPeak[i] = (float)std::fmax(std::fabs(w.travelVel), f.bumpPeak[i] * decay);
        f.roadRough[i] = (float)w.roadRough; f.seamHits[i] = w.seamHits; f.seamDepth[i] = (float)w.seamDepth;
    }
    // body rumble: what the suspension pickups pass into the tub above 15 Hz (texture, joints, ripples, kerb
    // ridges, wheel hop), as an acceleration of the car; two one-pole high-passes, ~50 ms energy
    {
        double fs = 0; for (int i = 0; i < 4; i++) fs += c.w[i].fsAvg;
        const double a = 1.0 / (1.0 + 2 * kPi * 15.0 * dt);
        double h1 = a * (f.vibHp1 + fs - f.vibPrev); f.vibPrev = (float)fs;
        double h2 = a * (f.vibHp2 + h1 - f.vibHp1); f.vibHp1 = (float)h1; f.vibHp2 = (float)h2;
        double x = h2 / p.mass;
        f.vibE = (float)(f.vibE + (x * x - f.vibE) * (dt / 0.05));
        f.bodyVib = (float)std::sqrt(std::fmax(0.0, (double)f.vibE));
        if (!std::isfinite(f.bodyVib)) { f.vibHp1 = f.vibHp2 = f.vibE = f.bodyVib = 0; }
    }
    f.propRpm = (float)(0.5 * (c.w[RL].omega + c.w[RR].omega) * p.finalDrive * 60.0 / (2 * kPi));
    f.impacts = t.wallHits; f.impactSpeed = (float)t.lastImpact; f.wallContact = t.wallContact;
    f.idleRpm = (float)p.idleRpm; f.limiterRpm = (float)p.limiterRpm;
    double mx = 0; for (double nm : p.curveNm) mx = std::fmax(mx, nm);
    f.maxTorque = (float)(mx * p.powerScale);
}
