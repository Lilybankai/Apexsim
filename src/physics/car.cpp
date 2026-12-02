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
    SetTyreTemps(35);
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
    for (auto& wh : w) { wh.travel = wh.travelVel = wh.vUp = 0; wh.omega = wh.spin = wh.deflX = wh.deflY = 0; wh.absMul = 1; wh.hint = -1;
                         wh.relax = 1; wh.sigX = wh.sigY = 0; wh.slopeX = wh.fxBump = wh.stopF = 0; }
    engineOmega = p_.idleRpm * 2 * kPi / 60;
    gear = 1; pendingGear_ = 1; shiftTimer_ = 0; clutchRamp_ = 1; tcCut_ = 0; boost_ = 0; brakeP_ = 0;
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
    full *= p_.powerScale * (1 - p_.turboShare + p_.turboShare * boost_) * PowerDensityFactor();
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

// Tyre thermals, 3 nodes per tyre (lumped, per physics tick):
//   surface (tread skin, fast)  <- sliding friction power; -> air (convection grows with speed), -> core
//   core (tread bulk)           <- rolling hysteresis (load x speed); <-> surface, carcass
//   carcass (+ inflation air)   <-> core; -> rim/air. Pressure follows it (gas law from the cold set).
// Grip: a wide, shallow window around optTemp on 0.4 surface + 0.6 core (max tempGripLoss, ~4 %), and a
// smaller pressure term. Tuned so cold tyres (35 C) come in over 1-2 laps and a hot stint plateaus near
// the window: progress you can feel, never a cliff.
void Car::Thermal(double dt) {
    const double v = std::fabs(Dot(vel, Fwd()));
    for (auto& wh : w) {
        const TyreParams& tp = wh.front ? p_.front.tyre : p_.rear.tyre;
        double qFric = wh.heatAcc / dt; wh.heatAcc = 0;                      // W
        double qHyst = wh.contact ? 0.6 * tp.rollRes * wh.fz * v : 0.0;    // W, most of the rolling loss
        const double Cs = 1500, Cc = 9000, Ck = 7000;                       // J/K
        const double ambient = 25;
        double hConv = 8 + 2.4 * v;                                          // W/K tread to air
        double kSC = 120, kCK = 45, kKA = 4 + 0.35 * v;                     // W/K
        double dS = (0.65 * qFric - hConv * (wh.tempSurf - ambient) - kSC * (wh.tempSurf - wh.tempCore)) / Cs;
        double dC = (0.35 * qFric + qHyst + kSC * (wh.tempSurf - wh.tempCore) - kCK * (wh.tempCore - wh.tempCarcass)) / Cc;
        double dK = (kCK * (wh.tempCore - wh.tempCarcass) - kKA * (wh.tempCarcass - ambient)) / Ck;
        wh.tempSurf += dt * dS; wh.tempCore += dt * dC; wh.tempCarcass += dt * dK;
        wh.pressure = (tp.coldPressure + 1.013) * (wh.tempCarcass + 273.15) / (ambient + 273.15) - 1.013; // gauge, gas law on absolute
        double x = (0.4 * wh.tempSurf + 0.6 * wh.tempCore - tp.optTemp) / tp.tempWindow;
        double dp = (wh.pressure - tp.optPressure) / 0.3;
        wh.gripT = 1 - tp.tempGripLoss * std::min(1.0, x * x) - 0.015 * std::min(1.5, dp * dp);
        // carcass stiffness: inflation pressure stiffens it, a hot (softer) tread compound softens it a
        // little. Mild on purpose: cold, under-inflated tyres feel a touch vaguer (more slip to the peak,
        // longer relaxation), hot ones settle near nominal.
        wh.stiff = Clamp(1 + 0.35 * (wh.pressure - tp.optPressure) / tp.optPressure - 0.0015 * (wh.tempSurf - tp.optTemp), 0.88, 1.08);
    }
}

void Car::SetTyreTemps(double c) {
    for (auto& wh : w) { wh.tempSurf = wh.tempCore = wh.tempCarcass = c; wh.heatAcc = 0; }
    Thermal(0.001);
}

void Car::Step(const CarInput& in, double dt) {
    Shifts(in);
    const int n = 4;
    double stq = 0, rk = 0;
    for (auto& wh : w) { wh.penAcc = 0; wh.fzAcc = 0; wh.fsAcc = 0; }
    for (int i = 0; i < n; i++) { Substep(in, dt / n); stq += tel.steerTorqueNm; rk += tel.rackMoment; }
    for (auto& wh : w) { wh.penAvg = wh.penAcc / n; wh.fzAvg = wh.fzAcc / n; wh.fsAvg = wh.fsAcc / n; }
    // box-average the substeps: the FFB loop samples once per tick, so 4 kHz road texture must not alias
    tel.steerTorqueNm = stq / n; tel.rackMoment = rk / n;
    Thermal(dt);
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
    const double rhoAir = AirDensity();
    double q = 0.5 * rhoAir * vFwd * vFwd;
    double rhF = 0.5 * (w[FL].travel + w[FR].travel), rhR = 0.5 * (w[RL].travel + w[RR].travel);
    double dfF = q * p_.clA * p_.aeroBalance * Clamp(1 + p_.rideHeightSens * rhF, 0.7, 1.3);
    double dfR = q * p_.clA * (1 - p_.aeroBalance) * Clamp(1 + p_.rideHeightSens * rhR, 0.7, 1.3);
    double vMag = Len(vel);
    V3 drag = vMag > 0.1 ? vel * (-0.5 * rhoAir * p_.cdA * vMag) : V3{};
    tel.downforceF = dfF; tel.downforceR = dfR; tel.drag = Len(drag);

    V3 F = V3{0, -sprungMass_ * G, 0} + drag;
    V3 T{};
    auto addForceAt = [&](const V3& force, const V3& pointWorld) { F += force; T += Cross(pointWorld - pos, force); };
    addForceAt(up * -dfF, pos + rot.Rot({0, 0, p_.FrontAxleZ()}));
    addForceAt(up * -dfR, pos + rot.Rot({0, 0, p_.RearAxleZ()}));

    // ---------------- assists: targets ----------------
    // target slip: level 1 lets the tyre run well past its peak (more bite, less stable), 12 holds it under
    double absK = p_.absLevel > 0 ? p_.front.tyre.peakSlipRatio * (1.45 - 0.05 * p_.absLevel) : 1e9;
    bool absAny = false;
    // brake line pressure: caliper fill + hose/pad compliance make pressure lag the pedal by a few tens
    // of ms (an instant step would also hit the pitch mode like a hammer)
    brakeP_ += (Clamp(in.brake, 0.0, 1.0) - brakeP_) * std::min(1.0, h / 0.03);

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
        double gripMul = sp.grip, gh = g.h;
        if (g.surface == SURF_ASPHALT && track_ && !track_->surf.Empty()) {
            // shared surface map: rubbered line / dust / paint / patches -> grip; texture, joints, ripples -> height
            RoadSample rs = track_->surf.Sample(g.s, g.t);
            gripMul *= rs.grip;
            gh += track_->surf.Bump(g.s, g.t, c.x, c.z);
            wh.roadType = rs.type; wh.roadRough = rs.rough;
            bool onSeam = rs.seam > 0.6;
            if (onSeam && !wh.onSeam && wh.contact) { wh.seamHits++; wh.seamDepth = 0.4 + 0.6 * rs.age; }
            wh.onSeam = onSeam;
        } else {
            gh += sp.bumpAmp * RoadNoise(c.x, c.z, sp.bumpScale);
            wh.roadType = RS_ASPHALT; wh.roadRough = g.surface == SURF_ASPHALT ? 1.0 : 0.0; wh.onSeam = false;
        }
        wh.gripMul = gripMul;
        // Tyre envelope: the contact patch is ~2 x envelopeHalf long, so it rides the road averaged over that
        // length, and where the road is not parallel to the smooth track surface under it (micro-bumps,
        // joints, braking ripples, kerb ridges, a kerb edge met at an angle) the contact force tilts with
        // it: a longitudinal force at the hub (hitting a ridge pushes the wheel back, rolling off it
        // pushes it on). That is the jolt felt through the chassis and, via the kingpin offset, the rim.
        wh.slopeX = 0;
        if (track_ && g.seg >= 0) {
            V3 hd = rot.Rot({std::sin(wh.steer), 0, std::cos(wh.steer)}); hd.y = 0; hd = Norm(hd);
            const double ea = tp.envelopeHalf;
            auto H = [&](double x, double z) {
                GroundHit q = track_->Query(x, z, g.seg);
                double hh = q.h;
                if (q.surface == SURF_ASPHALT && !track_->surf.Empty()) hh += track_->surf.Bump(q.s, q.t, x, z);
                else { const SurfaceProps& qp = GetSurface(q.surface); hh += qp.bumpAmp * RoadNoise(x, z, qp.bumpScale); }
                return hh;
            };
            double hF = H(c.x + hd.x * ea, c.z + hd.z * ea), hB = H(c.x - hd.x * ea, c.z - hd.z * ea);
            double macro = -(g.n.x * hd.x + g.n.z * hd.z) / std::max(0.2, g.n.y);
            wh.slopeX = Clamp((hF - hB) / (2 * ea) - macro, -0.4, 0.4);
            gh = 0.5 * gh + 0.25 * (hF + hB);
        }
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
        wh.suspForce = fs; wh.stopF = stop; wh.fsAcc += fs;
        wh.travelVel = zv;

        // tyre vertical
        V3 vc = vBodyPt + up * zv;
        double penRate = -Dot(vc, g.n);
        double fz = 0;
        wh.contact = pen > 0;
        // carcass stiffness follows inflation pressure (cold tyres are a touch softer)
        if (pen > 0) fz = std::max(0.0, tp.vertK * (0.75 + 0.25 * wh.pressure / tp.optPressure) * pen + tp.vertC * penRate);
        wh.fz = fz;
        wh.penAcc += std::max(0.0, pen); wh.fzAcc += fz;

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
        // relaxation lengths follow the tyre state (load, slip, carcass): see tyre.h. The deflection states
        // are rescaled when the length changes so the slip they represent stays continuous.
        const double rs = Clamp(wh.relax, 0.2, 1.6);
        const double sigX = tp.relaxLong * rs, sigY = tp.relaxLat * rs;
        if (wh.sigX > 0) { wh.deflX *= sigX / wh.sigX; wh.deflY *= sigY / wh.sigY; }
        wh.sigX = sigX; wh.sigY = sigY;
        wh.deflX = (wh.deflX + h * sx) / (1 + h * vref / sigX);
        wh.deflY = (wh.deflY + h * vy) / (1 + h * vref / sigY);
        if (!wh.contact) { wh.deflX *= 0.9; wh.deflY *= 0.9; }
        double kappa = Clamp(wh.deflX / sigX, -1.5, 1.5);
        double tanA = Clamp(wh.deflY / sigY, -3.0, 3.0);
        wh.kappa = kappa; wh.alphaDeg = std::atan(tanA) / kDeg;

        // camber to the ground
        double gam = (a.staticCamberDeg + a.camberGainDegPerM * z) * kDeg;
        V3 uw = rot.Rot({wh.side * std::sin(gam), std::cos(gam), 0});
        V3 ow = rot.Rot({(double)wh.side, 0, 0});
        V3 og = Norm(ow - g.n * Dot(g.n, ow));
        wh.camberG = std::asin(Clamp(Dot(uw, og), -1.0, 1.0)) / kDeg;

        TyreOut to = tm.Eval(fz, kappa, tanA, wh.camberG, gripMul, wh.gripT, wh.camberG * wh.side, wh.stiff);
        if (fz > 0) wh.relax = to.relax;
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
        wh.heatAcc += h * (std::fabs(fx * sx) + std::fabs(fy * vy)); // sliding friction power -> tread
        wh.roadTq = -fx * Re;

        // forces into body / wheel DOF
        wh.fxBump = wh.contact ? -fz * wh.slopeX : 0.0;     // envelope: contact force tilted by the local slope
        V3 ftyre = fg * (fx + wh.fxBump) + rg * fy + g.n * fz;
        double alongUp = Dot(ftyre, up);
        V3 rcPoint = pos + rot.Rot({wh.hp.x, a.rollCentre - p_.cogHeight, wh.hp.z});
        addForceAt(ftyre - up * alongUp, rcPoint);
        // anti-dive / anti-lift / anti-squat: the inclined side-view links turn part of the longitudinal
        // force into a vertical force between body and wheel, so the springs (and the pitch mode) see
        // less of the load transfer; the tyres still get all of it. Braking: front pushed up, rear pulled
        // down; driving: rear pushed up.
        double fAnti = a.antiTan * (wh.front ? -fx : fx);   // (the hub impact force acts at the hub, not through the links)
        addForceAt(up * (fs + fAnti), hpW);
        T += g.n * to.mz;
        // unsprung vertical dynamics (absolute velocity along body up)
        double mu_ = a.unsprungMass;
        wh.vUp += h * (alongUp - fs - fAnti - mu_ * G * up.y) / mu_;
        double zvNew = wh.vUp - Dot(vBodyPt, up);
        wh.travel += h * zvNew;

        // steering rack moment (front only): pneumatic + mechanical trail, scrub, KPI/caster jacking
        if (wh.front) {
            rackM += to.mz - fy * p_.mechTrail - wh.side * p_.scrubRadius * fx - wh.side * p_.hubLever * wh.fxBump - p_.kpiJacking * fz * wh.steer;
        }

        // brakes + ABS
        double bias = wh.front ? p_.brakeBias : 1 - p_.brakeBias;
        double pedal = brakeP_;
        double bt = pedal * a.brakeMaxTorque * bias * 2.0;   // bias is per axle; x2 because max is "per wheel at 50%"
        // ABS: Bosch-style slip controller per wheel with build / hold / dump phases. Outside a hold band
        // around the target slip, pressure is dumped or re-applied at a rate proportional to the slip error
        // plus its rate of change (wheel deceleration - the classic ABS trigger); inside it, pressure is
        // held. Holding matters: a controller that chases every load change while the car pitches feeds
        // the pitch mode (deceleration swung 2.0-2.6 g at 3 Hz); old bang-bang dump/re-apply cycles
        // swung 1.6-2.5 g.
        // (active down to 1.5 m/s like a motorsport ABS; cutting out at 3 m/s locked the wheels for the last
        // metres of every stop: a lurch and a squeal right at the end)
        if (p_.absLevel > 0 && pedal > 0.05 && vFwd > 1.5) {
            double e = (-kappa - absK) / absK, de = (-kappa - wh.absPrevSlip) / (h * absK);
            double x = 0.05 * de + (e > 0.10 ? e - 0.10 : (e < -0.30 ? e + 0.30 : 0.0));
            double rate = -40.0 * x;
            wh.absMul = Clamp(wh.absMul + h * Clamp(rate, -150.0, 40.0), 0.05, 1.0);
            if (wh.absMul < 0.98) absAny = true;
        } else wh.absMul = 1;
        wh.absPrevSlip = -kappa;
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
    // Like a motorsport TC map, the slip target shrinks with lateral acceleration: mid-corner the rear
    // tyre's grip is mostly in use sideways, so the same wheel slip would put it past the combined peak.
    if (p_.tcLevel > 0 && gear > 0) {
        double latA = std::fabs(tel.latG);
        double kt = p_.rear.tyre.peakSlipRatio * (1.6 - 0.07 * p_.tcLevel) * (1 - 0.45 * Clamp(latA / 1.5, 0.0, 1.0));
        double rs = std::max(w[RL].kappa, w[RR].kappa);
        double want = vFwd > 1.5 ? Clamp((rs - kt) / (kt * 0.6), 0.0, 0.85) : 0.0;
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
        if (shiftTimer_ <= 0) { gear = pendingGear_; clutchRamp_ = 0; tel.gearChanges++; }
    }
    tel.shifting = shiftTimer_ > 0; tel.shiftingUp = shiftIsUp_;
    tel.thrEff = thrEff; tel.boost = boost_;
    clutchRamp_ = std::min(1.0, clutchRamp_ + h / 0.03);
    clutchCap *= clutchRamp_;
    // auto anti-stall: clutch slips near idle (lets you launch and stop without a clutch pedal). The bite
    // point rises with throttle like a driver's launch (revs held near ~2800 while the clutch slips, so
    // the turbos start spooling); at part throttle it engages low and gently.
    double bite = p_.idleRpm * 1.05 + thr * 700;
    double autoC = Smoothstep(bite, bite + p_.idleRpm * 0.85, rpm);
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
    WallCollide(h);
}

// Body vs concrete walls: the body is a horizontal oriented box (5.02 x 2.04 m), walls are 2D segments.
// Walls are one-sided: every penetration is resolved toward the wall's track-facing normal, with no
// depth limit, so the car can never be pushed (or tunnel) to the far side; a car that is entirely
// behind a wall (only possible through a gap) treats that side as its own. Free wall ends are tested
// against the box too. Impulses act at CoG height, horizontally, and only change yaw rate, so a hit
// yaws and scrubs the car (time loss) but can never pitch, roll or launch it. At 4 kHz a car at
// 80 m/s moves 2 cm per substep, far less than the box, so discrete checks don't miss contacts.
void Car::WallCollide(double h) {
    tel.wallContact = false;
    if (!track_) return;
    const std::vector<int>& ids = track_->WallsNear(pos.x, pos.z);
    if (ids.empty()) { if (wallHitLatch_ > 0) wallHitLatch_ -= h; return; }
    V3 f = Fwd(); f.y = 0; f = Norm(f);
    V3 r{f.z, 0, -f.x};
    const double hl = 2.51, hw = 1.02;
    const V3 up = Up();
    auto yawOnly = [&](const V3& x) { return up * (Dot(x, up) / p_.inertiaYaw); }; // inverse inertia, yaw axis only
    const double bodyBottom = pos.y - p_.cogHeight + 0.10;
    for (int pass = 0; pass < 2; pass++) // a correction against one piece can create a contact with its neighbour
    for (int id : ids) {
        const Wall& W = track_->walls[id];
        V3 a{W.x0, 0, W.z0}, b{W.x1, 0, W.z1}, d = b - a;
        double L = Len(d); if (L < 1e-3) continue;
        V3 t = d / L, n{W.nx, 0, W.nz};
        V3 c{pos.x, 0, pos.z};
        double uc = Dot(c - a, t), dc = Dot(c - a, n);
        if (uc < -3.5 || uc > L + 3.5) continue;
        if (dc < -3.0) n = -n;                    // wholly on the far side (came through a gap): keep it there
        const V3 corner[4] = {c + f * hl + r * hw, c + f * hl - r * hw, c - f * hl + r * hw, c - f * hl - r * hw};
        const double tolA = W.endA ? 0.0 : 0.3, tolB = W.endB ? 0.0 : 0.3; // joints: overlap so no corner slips between pieces
        double depth = 0; V3 P, nUse = n;
        for (const V3& k : corner) {
            double u = Dot(k - a, t), pen = -Dot(k - a, n);
            if (u >= -tolA && u <= L + tolB && pen > depth) { depth = pen; P = k; nUse = n; }
        }
        for (int e = 0; e < 2; e++) {             // a free wall end poking into the box (nose-on into a wall start)
            if (!(e ? W.endB : W.endA)) continue;
            V3 q = e ? b : a, l = q - c;
            double lx = Dot(l, r), lz = Dot(l, f), px = hw - std::fabs(lx), pz = hl - std::fabs(lz);
            if (px <= 0 || pz <= 0) continue;
            V3 dir = px < pz ? r * -Sgn(lx) : f * -Sgn(lz);
            double pen = std::min(px, pz);
            if (pen > depth) { depth = pen; P = q; nUse = dir; }
        }
        if (depth <= 0) continue;
        GroundHit gw = track_->Query(P.x + n.x * 0.3, P.z + n.z * 0.3, w[0].hint);
        if (bodyBottom > gw.h + W.h) continue;    // airborne above the wall top
        tel.wallContact = true;
        pos += nUse * (depth + 0.001);           // resolve fully, toward the track side
        V3 rP{P.x - pos.x, 0, P.z - pos.z};
        V3 v = vel + Cross(angVel, rP);
        double vn = Dot(v, nUse);
        if (vn >= 0) continue;
        double kN = 1 / p_.mass + Dot(Cross(yawOnly(Cross(rP, nUse)), rP), nUse);
        double e = vn < -3 ? 0.12 : 0.0;          // small bounce on real hits, none when scraping
        double jn = -(1 + e) * vn / kN;
        V3 J = nUse * jn;
        V3 vt = v - nUse * vn; vt -= up * Dot(vt, up);
        double vtl = Len(vt);
        if (vtl > 1e-4) {                         // Coulomb friction (concrete vs bodywork ~0.45)
            V3 td = vt / vtl;
            double kT = 1 / p_.mass + Dot(Cross(yawOnly(Cross(rP, td)), rP), td);
            J -= td * std::min(vtl / kT, 0.45 * jn);
        }
        J.y = 0;
        vel += J / p_.mass;
        angVel += yawOnly(Cross(rP, J));
        if (-vn > 1.0) { // one count per hit, however long the scrape that follows
            if (wallHitLatch_ <= 0) { tel.wallHits++; tel.lastImpact = -vn; } else tel.lastImpact = std::max(tel.lastImpact, -vn);
        }
        wallHitLatch_ = 0.3;
    }
    if (wallHitLatch_ > 0) wallHitLatch_ -= h;
}
