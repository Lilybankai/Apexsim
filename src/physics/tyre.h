#pragma once
// GT3 slick tyre model.
//  - Normalised combined slip: rho = |(kappa/kappa_p, tan(alpha)/tan(alpha_p))|, one curve f(rho) with
//    its peak at rho = 1 (Magic-Formula shape, B solved so the peak lands exactly there). Broad peak and
//    gentle fall-off (sliding friction ~ sin(C*pi/2) of peak) = progressive, catchable limit.
//  - Load sensitivity, camber window, surface grip.
//  - Slip comes in already relaxed (deflection states live in the wheel, see car.cpp).
//  - Pneumatic trail collapses as rho -> 1: aligning torque drops just before/at the limit (the cue).
#include "car_params.h"

struct TyreOut {
    double fx = 0, fy = 0;  // N, in the wheel/ground frame (fx forward, fy right)
    double mz = 0;          // Nm about the ground normal (+ = turns right) from pneumatic trail
    double rho = 0;         // combined normalised slip (1 = peak)
    double mu = 0;          // effective peak friction used
    double trail = 0;       // pneumatic trail (m)
};

class TyreModel {
public:
    void Init(const TyreParams& p);
    // fz: vertical load (N). kappa: slip ratio. tanAlpha: tan(slip angle) (+ = sliding to the right).
    // camberDeg: inclination to the ground (negative = top leaning toward the car). grip: surface mult.
    TyreOut Eval(double fz, double kappa, double tanAlpha, double camberDeg, double grip, double tempFactor = 1.0) const;
    double Curve(double rho) const;        // normalised force 0..1 (peak 1 at rho = 1)
    double CurveOverRho(double rho) const; // f(rho)/rho, finite at 0
    const TyreParams& P() const { return p_; }
private:
    TyreParams p_;
    double B_ = 1, C_ = 1.45, E_ = 0, tanAp_ = 0.12;
};
