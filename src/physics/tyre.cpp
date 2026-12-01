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

TyreOut TyreModel::Eval(double fz, double kappa, double tanAlpha, double camberDeg, double grip, double tempFactor) const {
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

    double kn = kappa / p_.peakSlipRatio;
    double an = tanAlpha / tanAp_;
    double rho = std::sqrt(kn * kn + an * an);
    o.rho = rho;
    double fr = CurveOverRho(rho);
    double fxMax = mu * p_.muXScale * fz, fyMax = mu * fz;
    o.fx = fxMax * fr * kn;
    o.fy = -fyMax * fr * an;
    // Camber thrust (small): leaning the tyre pushes toward the lean.
    o.fy += 0.0; // folded into the camber window for now (GT3 slicks: small effect)

    // Pneumatic trail: full at zero slip, gone at the peak, slightly negative beyond it.
    double tp = p_.pneuTrail * Clamp(1.0 - rho * rho, -0.10, 1.0);
    o.trail = tp;
    o.mz = -o.fy * tp;
    return o;
}
