#include "tyre.h"
#include "../core/mathx.h"

void TyreModel::Init(const TyreParams& p) {
    p_ = p;
    C_ = Clamp(p.shapeC, 1.05, 1.95);
    E_ = Clamp(p.shapeE, -3.0, 0.9);
    tanAp_ = std::tan(p.peakSlipAngleDeg * kDeg);
    // Solve B so that C*atan(phi(1)) = pi/2, phi(x) = Bx - E(Bx - atan(Bx)).
    double target = std::tan(kPi / (2 * C_));
    double lo = 0.01, hi = 50;
    for (int i = 0; i < 80; i++) {
        double B = 0.5 * (lo + hi);
        double phi = B - E_ * (B - std::atan(B));
        (phi < target ? lo : hi) = B;
    }
    B_ = 0.5 * (lo + hi);
}

double TyreModel::Curve(double r) const {
    double Bx = B_ * r;
    return std::sin(C_ * std::atan(Bx - E_ * (Bx - std::atan(Bx))));
}

double TyreModel::CurveOverRho(double r) const {
    if (r < 1e-4) return C_ * B_;
    return Curve(r) / r;
}

TyreOut TyreModel::Eval(double fz, double kappa, double tanAlpha, double camberDeg, double grip, double tempFactor,
                        double leanRightDeg, double stiff) const {
    TyreOut o;
    if (fz <= 0) return o;
    // Load sensitivity (clamped so a very light or very heavy tyre stays sane).
    double load = fz / p_.fz0;
    double mu = p_.mu0 * Clamp(1.0 - p_.loadSens * (load - 1.0), 0.6, 1.25);
    // Camber window: best at about -2 deg to the ground, mild quadratic loss away from it.
    double dc = camberDeg - (-2.0);
    mu *= Clamp(1.0 - 0.004 * dc * dc, 0.85, 1.0);
    mu *= grip * tempFactor;
    o.mu = mu;

    // Peak slip angle: grows gently with load (cornering stiffness grows less than linearly with Fz, the
    // friction limit roughly linearly) and with a softer carcass. Longitudinal peak follows the carcass only.
    const double lf = Clamp(load, 0.3, 2.2);
    const double st = Clamp(stiff, 0.8, 1.2);
    const double tanAp = tanAp_ * std::pow(lf, p_.peakSlipLoadExp) / st;
    const double kp = p_.peakSlipRatio / std::sqrt(st);

    double kn = kappa / kp;
    // camber thrust: an equivalent slip angle toward the lean (C_gamma / C_alpha), so it saturates with Fy
    double an = (tanAlpha - p_.camberStiff * leanRightDeg * kDeg) / tanAp;
    double rho = std::sqrt(kn * kn + an * an);
    o.rho = rho;
    double fr = CurveOverRho(rho);
    double fxMax = mu * p_.muXScale * fz, fyMax = mu * fz;
    o.fx = fxMax * fr * kn;
    o.fy = -fyMax * fr * an;

    // Pneumatic trail: ~ contact patch length (~sqrt(Fz)); full at zero slip, gone at the peak, slightly
    // negative beyond it.
    double tp = p_.pneuTrail * Clamp(std::pow(lf, p_.trailLoadExp), 0.7, 1.3) * Clamp(1.0 - std::pow(rho, p_.trailFadeExp), -0.10, 1.0);
    o.trail = tp;
    o.mz = -o.fy * tp;

    // Relaxation-length scale for the next step: follows the secant cornering stiffness f(rho)/rho
    // relative to its small-slip value, floored at relaxMinFrac, times the load growth of C_alpha.
    const double sec = fr / (C_ * B_);
    o.relax = (p_.relaxMinFrac + (1 - p_.relaxMinFrac) * Clamp(sec, 0.0, 1.0)) * std::pow(Clamp(load, 0.5, 1.6), p_.relaxLoadExp) / st;
    return o;
}
