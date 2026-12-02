#pragma once
// GT3 slick tyre model.
//  - Normalised combined slip: rho = |(kappa/kappa_p, tan(alpha)/tan(alpha_p))|, one curve f(rho) with
//    its peak at rho = 1 (Magic-Formula shape, B solved so the peak lands exactly there). Broad peak and
//    gentle fall-off (sliding friction ~ sin(C*pi/2) of peak) = progressive, catchable limit.
//  - Load sensitivity (friction falls with load), camber window, surface grip.
//  - Peak slip angle grows with load (a heavier tyre needs a little more slip angle to reach its peak) and
//    with a softer carcass (hot tread / low pressure); camber thrust as an equivalent slip angle, so it
//    saturates with the rest of the lateral force.
//  - Slip comes in already relaxed (deflection states live in the wheel, see car.cpp). The model reports
//    the relaxation-length scale for the next step: carcass lateral stiffness is roughly constant, so the
//    relaxation length follows the local cornering stiffness (C_alpha / k_y): long at small slip (stable,
//    a little lazy), about 60 % of it at the peak and about half once sliding (a slide answers the
//    counter-steer quickly), and it grows with load (C_alpha grows with Fz).
//  - Pneumatic trail ~ contact patch length (grows ~sqrt(Fz)) and collapses as rho -> 1: the aligning
//    torque peaks around rho 0.6 and drops before the limit (the cue in the rim).
#include "car_params.h"

struct TyreOut {
    double fx = 0, fy = 0;  // N, in the wheel/ground frame (fx forward, fy right)
    double mz = 0;          // Nm about the ground normal (+ = turns right) from pneumatic trail
    double rho = 0;         // combined normalised slip (1 = peak)
    double mu = 0;          // effective peak friction used
    double trail = 0;       // pneumatic trail (m)
    double relax = 1;       // relaxation-length scale for the next step (1 = the parameter value)
};

class TyreModel {
public:
    void Init(const TyreParams& p);
    // fz: vertical load (N). kappa: slip ratio. tanAlpha: tan(slip angle) (+ = sliding to the right).
    // camberDeg: inclination to the ground (negative = top leaning toward the car). grip: surface mult.
    // leanRightDeg: the same inclination expressed as lean toward +right (camber thrust direction).
    // stiff: carcass stiffness factor from pressure / tread temperature (1 = nominal; < 1 softer).
    TyreOut Eval(double fz, double kappa, double tanAlpha, double camberDeg, double grip, double tempFactor = 1.0,
                 double leanRightDeg = 0.0, double stiff = 1.0) const;
    double Curve(double rho) const;        // normalised force 0..1 (peak 1 at rho = 1)
    double CurveOverRho(double rho) const; // f(rho)/rho, finite at 0
    const TyreParams& P() const { return p_; }
private:
    TyreParams p_;
    double B_ = 1, C_ = 1.45, E_ = 0, tanAp_ = 0.12;
};
