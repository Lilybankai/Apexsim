// Vehicle dynamics. Runs at 4 kHz internally (4 substeps per 1 ms tick).
//
// Chassis: 6-DOF rigid body (sprung mass). Each corner: unsprung mass on a vertical slider (body up
// axis) with spring / 2-way digressive damper / bump stop / droop stop, anti-roll bars per axle.
// Tyre: radial spring-damper to the ground, relaxed slip (deflection states), normalised combined slip.
// Drivetrain: engine + clutch + gearbox + clutch-pack LSD + brakes solved as velocity constraints
// with friction limits (sequential impulses), which keeps lock-ups, wheelspin and shifts stable.
#include "car.h"
#include <cmath>

static const double G = 9.81;

void Car::Init(const CarParams& p, const Track* track) {
    p_ = p; track_ = track;
    ReInit();
}

void Car::ReInit() {
    tyreF_.Init(p_.front.tyre);
    tyreR_.Init(p_.rear.tyre);
    double zf = p_.FrontAxleZ(), zr = p_.RearAxleZ();
    for (int i = 0; i < 4; i++) {
        bool f = i < 2; const AxleParams& a = f ? p_.front : p_.rear;
        w[i].front = f; w[i].side = (i == FL || i == RL) ? -1 : 1;
        w[i].hp = V3{w[i].side * a.track / 2, a.tyre.radius - p_.cogHeight, f ? zf : zr};
    }
    double unsprung = 2 * (p_.front.unsprungMass + p_.rear.unsprungMass);
    sprungMass_ = p_.mass - unsprung;
    for (int i = 0; i < 4; i++) {
        const AxleParams& a = w[i].front ? p_.front : p_.rear;
        double frac = w[i].front ? p_.frontWeight : 1 - p_.frontWeight;
        staticLoad_[i] = p_.mass * G * frac / 2 - a.unsprungMass * G;
    }
}

void Car::Reset(const V3& p, double yaw) {
    rot = Quat::AxisAngle({0, 1, 0}, yaw);
    GroundHit g = track_ ? track_->Query(p.x, p.z) : GroundHit{};
    pos = V3{p.x, g.h + p_.cogHeight - 0.011, p.z};
    vel = angVel = V3{};
    for (auto& wh : w) { wh.travel = wh.travelVel = wh.vUp = 0; wh.omega = wh.spin = wh.deflX = wh.deflY = 0; wh.absMul = 1; wh.hint = -1; }
    engineOmega = p_.idleRpm * 2 * kPi / 60;
    gear = 1; pendingGear_ = 1; shiftTimer_ = 0; clutchRamp_ = 1; tcCut_ = 0; boost_ = 0;
    havePrev_ = false;
    // settle on the springs, brakes on
    CarInput in; in.brake = 1.0;
    for (int i = 0; i < 1500; i++) Step(in, 0.001);
    vel = angVel = V3{};
    for (auto& wh : w) { wh.omega = 0; wh.deflX = wh.deflY = 0; wh.vUp = 0; wh.travelVel = 0; }
    havePrev_ = false;
}

double Car::EngineTorque(double om, double thr) const {
    double rpm = om * 60 / (2 * kPi);
    const int n = CarParams::kCurveN;
    double full;
    if (rpm <= p_.curveRpm[0]) full = p_.curveNm[0] * std::max(0.0, rpm / p_.curveRpm[0]);
    else if (rpm >= p_.curveRpm[n - 1]) full = p_.curveNm[n - 1];
    else {
        int k = 0; while (k < n - 2 && rpm > p_.curveRpm[k + 1]) k++;
        double u = (rpm - p_.curveRpm[k]) / (p_.curveRpm[k + 1] - p_.curveRpm[k]);
        full = Lerp(p_.curveNm[k], p_.curveNm[k + 1], u);
    }
    full *= p_.powerScale * (1 - p_.turboShare + p_.turboShare * boost_);
    double drag = p_.engineBrakeNm * Clamp(rpm / p_.limiterRpm, 0.15, 1.2) + 8;
    double t = thr * full - (1 - thr) * drag;
    if (rpm < p_.idleRpm) t += Clamp((p_.idleRpm - rpm) * 0.4, 0.0, 180.0); // idle governor
    return t;
}

void Car::Shifts(const CarInput& in) {
    bool up = in.shiftUp && !prevUp_, dn = in.shiftDown && !prevDown_;
    prevUp_ = in.shiftUp; prevDown_ = in.shiftDown;
    if (shiftTimer_ > 0) return;
    auto ratioOf = [&](int g) { return g > 0 ? p_.gear[g - 1] * p_.finalDrive : (g < 0 ? -p_.reverseGear * p_.finalDrive : 0.0); };
    double wheelOm = 0.5 * (w[RL].omega + w[RR].omega);
    if (up && gear < CarParams::kGears) { pendingGear_ = gear + 1; shiftIsUp_ = true; shiftTimer_ = p_.shiftTime; }
    if (dn && gear > -1) {
        int ng = gear - 1;
        double rpmAfter = std::fabs(wheelOm * ratioOf(ng)) * 60 / (2 * kPi);
        if (ng <= 0 || rpmAfter < p_.limiterRpm + 250) { // over-rev protection (like the real car)
            pendingGear_ = ng; shiftIsUp_ = false; shiftTimer_ = p_.shiftTime;
            if (ng < 0 && std::fabs(Dot(vel, Fwd())) > 2) { shiftTimer_ = 0; pendingGear_ = gear; } // no reverse while rolling
        }
    }
}

void Car::Step(const CarInput& in, double dt) {
    Shifts(in);
    const int n = 4;
    for (int i = 0; i < n; i++) Substep(in, dt / n);
    // telemetry
    V3 f = Fwd(), r = Right(), u = Up();
    tel.speed = Len(vel);
    tel.rpm = engineOmega * 60 / (2 * kPi);
    tel.gear = gear; tel.throttle = in.throttle; tel.brake = in.brake; tel.clutch = in.clutch; tel.steer = in.steer;
    if (havePrev_) {
        V3 a = (vel - prevVel_) / dt;
        double k = 0.05; // light smoothing
        tel.latG += k * (Dot(a, r) / G - tel.latG);
        tel.longG += k * (Dot(a, f) / G - tel.longG);
        tel.vertG += k * ((Dot(a, u)) / G + u.y - tel.vertG);
    }
    prevVel_ = vel; havePrev_ = true;
}

void Car::Substep(const CarInput& in, double h) {
    const V3 fwd = Fwd(), up = Up(), right = Right();
    const double vFwd = Dot(vel, fwd);

    // ---------------- steering ----------------
    double swDeg = Clamp(in.steer, -1.0, 1.0) * p_.wheelRotation / 2;
    steerWheelDeg = swDeg;
    double delta = swDeg / p_.steerRatio * kDeg;
    for (int i = 0; i < 4; i++) {
        const AxleParams& a = w[i].front ? p_.front : p_.rear;
        double d = w[i].front ? delta : 0.0;
        // Ackermann: inner wheel steers more. Inner = right wheel in a right turn.
        if (w[i].front) d *= 1.0 + p_.ackermann * 0.15 * Sgn(delta) * w[i].side;
        d += -w[i].side * a.toeDeg * kDeg; // toe-in points the wheel toward the centreline
        w[i].steer = d;
    }

    // ---------------- aero ----------------
    double q = 0.5 * p_.airDensity * vFwd * vFwd;
    double rhF = 0.5 * (w[FL].travel + w[FR].travel), rhR = 0.5 * (w[RL].travel + w[RR].travel);
    double dfF = q * p_.clA * p_.aeroBalance * Clamp(1 + p_.rideHeightSens * rhF, 0.7, 1.3);
    double dfR = q * p_.clA * (1 - p_.aeroBalance) * Clamp(1 + p_.rideHeightSens * rhR, 0.7, 1.3);
    double vMag = Len(vel);
    V3 drag = vMag > 0.1 ? vel * (-0.5 * p_.airDensity * p_.cdA * vMag) : V3{};
    tel.downforceF = dfF; tel.downforceR = dfR; tel.drag = Len(drag);

    V3 F = V3{0, -sprungMass_ * G, 0} + drag;
    V3 T{};
    auto addForceAt = [&](const V3& force, const V3& pointWorld) { F += force; T += Cross(pointWorld - pos, force); };
    addForceAt(up * -dfF, pos + rot.Rot({0, 0, p_.FrontAxleZ()}));
    addForceAt(up * -dfR, pos + rot.Rot({0, 0, p_.RearAxleZ()}));

    // ---------------- assists: targets ----------------
    double absK = p_.absLevel > 0 ? p_.front.tyre.peakSlipRatio * (1.75 - 0.07 * p_.absLevel) : 1e9;
    bool absAny = false;

    // ---------------- suspension + tyres ----------------
    double rackM = 0;
    for (int i = 0; i < 4; i++) {
        Wheel& wh = w[i];
        const AxleParams& a = wh.front ? p_.front : p_.rear;
        const TyreModel& tm = wh.front ? tyreF_ : tyreR_;
        const TyreParams& tp = a.tyre;
        V3 hpW = pos + rot.Rot(wh.hp);
        V3 c = hpW + up * wh.travel;                        // wheel centre (world)
        V3 rArm = c - pos;
        V3 vBodyPt = vel + Cross(angVel, rArm);

        // ground
        GroundHit g; if (track_) g = track_->Query(c.x, c.z, wh.hint); else g.surface = SURF_ASPHALT;
        wh.hint = g.seg; wh.surface = g.surface;
        const SurfaceProps& sp = GetSurface(g.surface);
        double gh = g.h + sp.bumpAmp * RoadNoise(c.x, c.z, sp.bumpScale);
        double d = (c.y - gh) * g.n.y;                       // centre height above ground along n
        double pen = tp.radius - d;
        wh.pen = pen;

        // suspension force (+ pushes body up / wheel down)
        double z = wh.travel, zv = wh.vUp - Dot(vBodyPt, up);
        double spring = std::max(0.0, staticLoad_[i] + a.springRate * z);
        double damp;
        if (zv >= 0) damp = std::fabs(zv) < a.damperKnee ? a.bumpSlow * zv : a.bumpSlow * a.damperKnee + a.bumpFast * (zv - a.damperKnee);
        else damp = std::fabs(zv) < a.damperKnee ? a.reboundSlow * zv : -(a.reboundSlow * a.damperKnee) + a.reboundFast * (zv + a.damperKnee);
        double stop = 0;
        if (z > a.bumpStopGap) { double e = z - a.bumpStopGap; stop = a.bumpStopRate * e * (1 + e / 0.01); }
        if (z < -a.droopTravel) stop = 2e6 * (z + a.droopTravel);
        int mate = i ^ 1; // other wheel on the axle
        double arb = a.arbRate * (z - w[mate].travel);
        double fs = spring + damp + stop + arb;
        wh.suspForce = fs;
        wh.travelVel = zv;

        // tyre vertical
        V3 vc = vBodyPt + up * zv;
        double penRate = -Dot(vc, g.n);
        double fz = 0;
        wh.contact = pen > 0;
        if (pen > 0) fz = std::max(0.0, tp.vertK * pen + tp.vertC * penRate);
        wh.fz = fz;

        // tyre frame on the ground plane
        V3 head = rot.Rot({std::sin(wh.steer), 0, std::cos(wh.steer)});
        V3 fg = Norm(head - g.n * Dot(g.n, head));
        V3 rg = Cross(g.n, fg);
        V3 cp = c - g.n * d;                                 // contact point
        V3 vcp = vel + Cross(angVel, cp - pos);
        double vx = Dot(vcp, fg), vy = Dot(vcp, rg);
        double Re = tp.radius - 0.3 * std::max(0.0, pen);

        // relaxed slip (deflection states). Semi-implicit = unconditionally stable.
        double sx = wh.omega * Re - vx;
        double vref = std::max(std::fabs(vx), 0.3);
        wh.deflX = (wh.deflX + h * sx) / (1 + h * vref / tp.relaxLong);
        wh.deflY = (wh.deflY + h * vy) / (1 + h * vref / tp.relaxLat);
        if (!wh.contact) { wh.deflX *= 0.9; wh.deflY *= 0.9; }
        double kappa = Clamp(wh.deflX / tp.relaxLong, -1.5, 1.5);
        double tanA = Clamp(wh.deflY / tp.relaxLat, -3.0, 3.0);
        wh.kappa = kappa; wh.alphaDeg = std::atan(tanA) / kDeg;

        // camber to the ground
        double gam = (a.staticCamberDeg + a.camberGainDegPerM * z) * kDeg;
        V3 uw = rot.Rot({wh.side * std::sin(gam), std::cos(gam), 0});
        V3 ow = rot.Rot({(double)wh.side, 0, 0});
        V3 og = Norm(ow - g.n * Dot(g.n, ow));
        wh.camberG = std::asin(Clamp(Dot(uw, og), -1.0, 1.0)) / kDeg;

        TyreOut to = tm.Eval(fz, kappa, tanA, wh.camberG, sp.grip);
        double fx = to.fx, fy = to.fy;
        // low-speed damping so the car sits still without buzzing
        double lowW = 1 - Smoothstep(0.5, 3.0, std::fabs(vx));
        if (lowW > 0 && fz > 0) {
            double c0 = to.mu * fz / 0.6;
            fx += lowW * c0 * sx * 0.3; fy += -lowW * c0 * vy * 0.3;
        }
        // rolling resistance
        fx -= (tp.rollRes + sp.rolling) * fz * std::tanh(vx / 0.3);
        // friction circle safety clamp
        double fmax = to.mu * tp.muXScale * fz * 1.02, fh = std::sqrt(fx * fx + fy * fy);
        if (fh > fmax && fh > 0) { fx *= fmax / fh; fy *= fmax / fh; }
        wh.fx = fx; wh.fy = fy; wh.mz = to.mz; wh.rho = to.rho; wh.mu = to.mu;
        wh.slipSpeed = std::sqrt(sx * sx + vy * vy);
        wh.roadTq = -fx * Re;

        // forces into body / wheel DOF
        V3 ftyre = fg * fx + rg * fy + g.n * fz;
        double alongUp = Dot(ftyre, up);
        V3 rcPoint = pos + rot.Rot({wh.hp.x, a.rollCentre - p_.cogHeight, wh.hp.z});
        addForceAt(ftyre - up * alongUp, rcPoint);
        addForceAt(up * fs, hpW);
        T += g.n * to.mz;
        // unsprung vertical dynamics (absolute velocity along body up)
        double mu_ = a.unsprungMass;
        wh.vUp += h * (alongUp - fs - mu_ * G * up.y) / mu_;
        double zvNew = wh.vUp - Dot(vBodyPt, up);
        wh.travel += h * zvNew;

        // steering rack moment (front only): pneumatic + mechanical trail, scrub, KPI/caster jacking
        if (wh.front) {
            rackM += to.mz - fy * p_.mechTrail - wh.side * p_.scrubRadius * fx - p_.kpiJacking * fz * wh.steer;
        }

        // brakes + ABS
        double bias = wh.front ? p_.brakeBias : 1 - p_.brakeBias;
        double pedal = Clamp(in.brake, 0.0, 1.0);
        double bt = pedal * a.brakeMaxTorque * bias * 2.0;   // bias is per axle; x2 because max is "per wheel at 50%"
        if (p_.absLevel > 0 && pedal > 0.05 && vFwd > 3) {
            if (kappa < -absK) { wh.absMul -= h * 25; absAny = true; }
            else wh.absMul += h * 10;
            wh.absMul = Clamp(wh.absMul, 0.15, 1.0);
        } else wh.absMul = 1;
        wh.brakeTq = bt * wh.absMul;
    }
    tel.absActive = absAny;
    tel.rackMoment = rackM;
    tel.steerTorqueNm = rackM / p_.steerRatio * (1 - p_.powerAssist);

    // ---------------- engine + drivetrain ----------------
    double rpm = engineOmega * 60 / (2 * kPi);
    double thr = Clamp(in.throttle, 0.0, 1.0);
    boost_ += (thr * Clamp((rpm - 2000) / 2500, 0.0, 1.0) - boost_) * std::min(1.0, h / p_.turboLag);
    // traction control: rear slip above target cuts torque
    if (p_.tcLevel > 0 && gear > 0) {
        double kt = p_.rear.tyre.peakSlipRatio * (1.6 - 0.07 * p_.tcLevel);
        double rs = std::max(w[RL].kappa, w[RR].kappa);
        double want = vFwd > 1.5 ? Clamp((rs - kt) / (kt * 0.8), 0.0, 0.85) : 0.0;
        tcCut_ += (want - tcCut_) * std::min(1.0, h / (want > tcCut_ ? 0.008 : 0.06));
    } else tcCut_ = 0;
    tel.tcCut = tcCut_; tel.tcActive = tcCut_ > 0.03;
    double thrEff = thr * (1 - tcCut_);
    bool limiter = rpm > p_.limiterRpm;
    if (limiter) thrEff = 0;
    tel.limiter = limiter;

    auto ratioOf = [&](int gg) { return gg > 0 ? p_.gear[gg - 1] * p_.finalDrive : (gg < 0 ? -p_.reverseGear * p_.finalDrive : 0.0); };
    double clutchCap = p_.clutchMaxTorque * (1 - Clamp(in.clutch, 0.0, 1.0));
    // sequential shift: cut / blip, clutch open, then re-engage
    if (shiftTimer_ > 0) {
        shiftTimer_ -= h;
        clutchCap = 0;
        if (shiftIsUp_) thrEff = 0;
        else {
            double target = std::fabs(0.5 * (w[RL].omega + w[RR].omega) * ratioOf(pendingGear_));
            thrEff = Clamp((target - engineOmega) * 0.02, 0.0, 1.0); // auto-blip
        }
        if (shiftTimer_ <= 0) { gear = pendingGear_; clutchRamp_ = 0; }
    }
    clutchRamp_ = std::min(1.0, clutchRamp_ + h / 0.03);
    clutchCap *= clutchRamp_;
    // auto anti-stall: clutch slips near idle (lets you launch and stop without a clutch pedal)
    double autoC = Smoothstep(p_.idleRpm * 1.05, p_.idleRpm * 1.9, rpm);
    clutchCap *= autoC;
    double Te = EngineTorque(engineOmega, thrEff);
    tel.engineTorque = Te;

    // free integration
    for (int i = 0; i < 4; i++) {
        const TyreParams& tp = w[i].front ? p_.front.tyre : p_.rear.tyre;
        w[i].omega += h * w[i].roadTq / tp.inertia;
    }
    engineOmega += h * Te * p_.drivelineEff / p_.engineInertia;

    // constraints (sequential impulses)
    double Gr = ratioOf(gear);
    if (shiftTimer_ > 0) Gr = 0;
    const double Iw[4] = {p_.front.tyre.inertia, p_.front.tyre.inertia, p_.rear.tyre.inertia, p_.rear.tyre.inertia};
    double accClutch = 0, accLsd = 0, accBrake[4] = {};
    double lsdCap = (p_.lsdPreload + (lastDriveTq_ >= 0 ? p_.lsdPowerRamp : p_.lsdCoastRamp) * std::fabs(lastDriveTq_)) * h;
    for (int it = 0; it < 8; it++) {
        if (Gr != 0 && clutchCap > 0) {
            double C = engineOmega - Gr * 0.5 * (w[RL].omega + w[RR].omega);
            double m = 1.0 / (1.0 / p_.engineInertia + (Gr * 0.5) * (Gr * 0.5) * (1 / Iw[RL] + 1 / Iw[RR]));
            double lam = -C * m, cap = clutchCap * h;
            double nacc = Clamp(accClutch + lam, -cap, cap); lam = nacc - accClutch; accClutch = nacc;
            engineOmega += lam / p_.engineInertia;
            w[RL].omega -= lam * Gr * 0.5 / Iw[RL];
            w[RR].omega -= lam * Gr * 0.5 / Iw[RR];
        }
        {   // LSD
            double C = w[RL].omega - w[RR].omega;
            double m = 1.0 / (1 / Iw[RL] + 1 / Iw[RR]);
            double lam = -C * m;
            double nacc = Clamp(accLsd + lam, -lsdCap, lsdCap); lam = nacc - accLsd; accLsd = nacc;
            w[RL].omega += lam / Iw[RL]; w[RR].omega -= lam / Iw[RR];
        }
        for (int i = 0; i < 4; i++) { // brakes
            double cap = w[i].brakeTq * h;
            if (cap <= 0) continue;
            double lam = -w[i].omega * Iw[i];
            double nacc = Clamp(accBrake[i] + lam, -cap, cap); lam = nacc - accBrake[i]; accBrake[i] = nacc;
            w[i].omega += lam / Iw[i];
        }
    }
    lastDriveTq_ = -accClutch / h * Gr; // torque delivered to the axle (+ = driving)
    tel.wheelTorque = lastDriveTq_;
    if (engineOmega < 0) engineOmega = 0;
    for (auto& wh : w) wh.spin = std::fmod(wh.spin + wh.omega * h, 2 * kPi);

    // ---------------- integrate chassis ----------------
    // Along the body's up axis only the sprung mass moves (wheels have their own DOF); sideways and
    // fore-aft the unsprung masses are carried along, so those forces accelerate the whole car.
    V3 Fup = up * Dot(F, up);
    vel += (Fup / sprungMass_ + (F - Fup) / p_.mass) * h;
    pos += vel * h;
    V3 wb = rot.InvRot(angVel), tb = rot.InvRot(T);
    const double I[3] = {p_.inertiaPitch, p_.inertiaYaw, p_.inertiaRoll};
    V3 Iw_{I[0] * wb.x, I[1] * wb.y, I[2] * wb.z};
    V3 gyro = Cross(wb, Iw_);
    wb.x += h * (tb.x - gyro.x) / I[0];
    wb.y += h * (tb.y - gyro.y) / I[1];
    wb.z += h * (tb.z - gyro.z) / I[2];
    angVel = rot.Rot(wb);
    Quat dq{0, angVel.x, angVel.y, angVel.z};
    Quat qd = dq * rot;
    rot.w += 0.5 * h * qd.w; rot.x += 0.5 * h * qd.x; rot.y += 0.5 * h * qd.y; rot.z += 0.5 * h * qd.z;
    rot.Normalize();
}
