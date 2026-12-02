// Headless physics validation: runs scripted manoeuvres on an infinite flat asphalt plane and prints
// results against GT3 targets. Usage: physics_test.exe [car.ini]
#include <cstdio>
#include <cmath>
#include <string>
#include <windows.h>
#include "../src/physics/car.h"
#include "../src/sim/autopilot.h"
#include "../src/sim/assist.h"
#include <vector>
#include "../src/ffb/ffb.h"
#include "../src/core/ini.h"
#include "../src/track/racing_line.h"
#include "../src/sim/head_motion.h"
#include "../src/audio/audio_frame.h"
#include "../src/sim/camera_motion.h"

static const double DT = 0.001;
static CarParams gP;
static std::string gTrace; // physics_test.exe -trace <test>: print a time series for that test
static std::string gLapTrack; static int gLaps = 3;  // -lap <track>: only run headless autopilot laps of data/tracks/<track>
static double gBrakePedal = 1; // -pedal x: brake trace with a partial pedal and ABS off (passive pitch response)
static bool gPadOnly = false;  // -pad: only the keyboard/gamepad fallback laps
static std::string gBake;      // -bakeline <track>: optimise the racing line and write data/tracks/<track>/line.csv

struct Driver {
    // simple helpers
    static double Kmh(const Car& c) { return Dot(c.vel, c.Fwd()) * 3.6; }
};

static void AutoShift(Car& c, CarInput& in) {
    in.shiftUp = false; in.shiftDown = false;
    static int hold = 0;
    if (hold > 0) { hold--; return; }
    if (c.tel.rpm > c.Params().shiftRpm && c.gear < CarParams::kGears && c.gear > 0) { in.shiftUp = true; hold = 150; }
    else if (c.gear > 1 && c.tel.rpm < 3800) { in.shiftDown = true; hold = 150; }
}

// manoeuvre tests run on tyres in their window (the warm-up itself is tested separately)
static Car NewCar() { Car c; c.Init(gP, nullptr); c.Reset({0, 0, 0}, 0); c.SetTyreTemps(gP.front.tyre.optTemp); return c; }

static void TestStandstill() {
    Car c = NewCar();
    CarInput in;
    double maxV = 0, maxW = 0, maxDz = 0; double y0 = c.pos.y;
    for (int i = 0; i < 5000; i++) {
        c.Step(in, DT);
        maxV = std::max(maxV, Len(c.vel));
        for (auto& w : c.w) maxW = std::max(maxW, std::fabs(w.omega));
        maxDz = std::max(maxDz, std::fabs(c.pos.y - y0));
    }
    printf("[standstill 5 s] max speed %.4f m/s, max wheel omega %.4f rad/s, body drift %.2f mm, rack %.2f Nm -> %s\n",
           maxV, maxW, maxDz * 1000, c.tel.steerTorqueNm, (maxV < 0.02 && maxW < 0.2) ? "PASS" : "FAIL");
    printf("  static: travel F %.1f mm R %.1f mm, Fz FL %.0f FR %.0f RL %.0f RR %.0f N, cog y %.3f\n",
           c.w[0].travel * 1000, c.w[2].travel * 1000, c.w[0].fz, c.w[1].fz, c.w[2].fz, c.w[3].fz, c.pos.y);
}

static void TestAccel() {
    Car c = NewCar();
    CarInput in;
    double t = 0, t100 = -1, t200 = -1, vmax = 0;
    for (int i = 0; i < 90000; i++) {
        in.throttle = 1;
        // keep straight: steer against yaw
        in.steer = Clamp(-c.angVel.y * 0.5 - Dot(c.vel, c.Right()) * 0.02, -0.2, 0.2);
        AutoShift(c, in);
        c.Step(in, DT); t += DT;
        double v = Driver::Kmh(c);
        if (gTrace == "accel" && i % 50 == 0 && t < 5)
            printf("  t=%.2f v=%.1f g=%d rpm=%.0f long=%.2f kRL=%.3f kRR=%.3f tc=%.2f boost=%.2f Te=%.0f fzR=%.0f\n", t, v, c.gear, c.tel.rpm, c.tel.longG,
                   c.w[RL].kappa, c.w[RR].kappa, c.tel.tcCut, c.tel.boost, c.tel.engineTorque, c.w[RL].fz + c.w[RR].fz);
        if (t100 < 0 && v >= 100) t100 = t;
        if (t200 < 0 && v >= 200) t200 = t;
        vmax = std::max(vmax, v);
    }
    printf("[acceleration] 0-100 %.2f s (target 3.4-3.8), 0-200 %.2f s (target ~9-11), top speed %.1f km/h (target 275-285) -> %s\n",
           t100, t200, vmax, (t100 > 3.0 && t100 < 4.2 && vmax > 265 && vmax < 295) ? "PASS" : "CHECK");
}

static void Accelerate(Car& c, double kmh) {
    CarInput in;
    for (int i = 0; i < 120000 && Driver::Kmh(c) < kmh; i++) {
        in.throttle = 1; in.steer = Clamp(-c.angVel.y * 0.5 - Dot(c.vel, c.Right()) * 0.02, -0.2, 0.2);
        AutoShift(c, in); c.Step(in, DT);
    }
}

static void TestBraking() {
    Car c = NewCar();
    Accelerate(c, 200);
    CarInput in; in.brake = 1;
    if (gTrace == "brake") { in.brake = gBrakePedal; if (gBrakePedal < 1) c.SetAssists(0, 4); }
    double peak = 0, peak100 = 0, avg100 = 0, dist = 0, t = 0; double v0 = Driver::Kmh(c);
    int absTicks = 0, ticks = 0;
    double g150 = 0, g80 = 0;
    while (Driver::Kmh(c) > 1 && t < 15) {
        in.steer = Clamp(-c.angVel.y * 0.5, -0.1, 0.1);
        AutoShift(c, in);
        c.Step(in, DT); t += DT; dist += Dot(c.vel, c.Fwd()) * DT;
        double v = Driver::Kmh(c);
        if (gTrace == "brake" && ticks % 20 == 0)
            printf("  t=%.3f v=%.1f long=%.2f y=%.1fmm vy=%.3f trF=%.1f trR=%.1f pitch=%.2fdeg kF=%.3f kR=%.3f absF=%.2f absR=%.2f fzF=%.0f fzR=%.0f fxF=%.0f fxR=%.0f\n", t, v, c.tel.longG,
                   c.pos.y * 1000, c.vel.y, c.w[FL].travel * 1000, c.w[RL].travel * 1000,
                   std::asin(Clamp(c.Fwd().y, -1.0, 1.0)) / kDeg, c.w[FL].kappa, c.w[RL].kappa, c.w[FL].absMul, c.w[RL].absMul,
                   c.w[FL].fz + c.w[FR].fz, c.w[RL].fz + c.w[RR].fz, c.w[FL].fx + c.w[FR].fx, c.w[RL].fx + c.w[RR].fx);
        peak = std::max(peak, -c.tel.longG);
        avg100 += (-c.tel.longG - avg100) * DT / 0.1; peak100 = std::max(peak100, avg100); // ~10 Hz logger view
        if (v < 150 && g150 == 0) g150 = -c.tel.longG;
        if (v < 80 && g80 == 0) g80 = -c.tel.longG;
        absTicks += c.tel.absActive; ticks++;
    }
    printf("[braking %.0f-0, ABS %d] peak %.2f g (%.2f g at 10 Hz; target 1.9-2.2), at 150 %.2f g, at 80 %.2f g, distance %.1f m, ABS active %.0f%% -> %s\n",
           v0, gP.absLevel, peak, peak100, g150, g80, dist, 100.0 * absTicks / std::max(1, ticks), (peak100 > 1.8 && peak100 < 2.4) ? "PASS" : "CHECK");
}

// Constant-speed steering ramp: find peak lateral g.
static void TestSkidpad(double kmh) {
    Car c = NewCar();
    Accelerate(c, kmh);
    CarInput in;
    double best = 0, bestSteer = 0, steer = 0, integ = 0;
    double g1Steer = -1;
    for (int i = 0; i < 60000; i++) {
        double v = Driver::Kmh(c);
        double err = kmh - v; integ = Clamp(integ + err * DT, -5.0, 5.0);
        in.throttle = Clamp(0.3 + err * 0.15 + integ * 0.4, 0.0, 1.0);
        in.brake = err < -8 ? 0.2 : 0;
        steer += DT * 0.012;   // slow ramp (fraction of lock per second)
        in.steer = steer;
        AutoShift(c, in);
        c.Step(in, DT);
        double lat = std::fabs(c.tel.latG);
        if (std::fabs(err) < 4 && lat > best) { best = lat; bestSteer = steer; }
        if (g1Steer < 0 && lat > 1.0 && std::fabs(err) < 4) g1Steer = steer;
        // stop once car is clearly past the limit (big body slip)
        double beta = std::atan2(Dot(c.vel, c.Right()), std::max(1.0, Dot(c.vel, c.Fwd()))) / kDeg;
        if (std::fabs(beta) > 12 || v < kmh * 0.75) break;
    }
    double target = kmh <= 120 ? 1.5 : 2.0;
    printf("[skidpad %3.0f km/h] peak lateral %.2f g at steer %.1f deg wheel (target ~%.1f g); 1 g at %.1f deg wheel -> %s\n",
           kmh, best, bestSteer * gP.wheelRotation / 2, target, g1Steer * gP.wheelRotation / 2,
           std::fabs(best - target) < 0.25 ? "PASS" : "CHECK");
}

static void TestStepSteer() {
    Car c = NewCar();
    Accelerate(c, 150);
    CarInput in; in.throttle = 0.45;
    double steer = 0.10; // fraction of lock
    double peakYaw = 0, t = 0, settle = -1;
    std::vector<double> yaw;
    for (int i = 0; i < 4000; i++) {
        in.steer = steer; AutoShift(c, in); c.Step(in, DT); t += DT;
        double r = c.angVel.y / kDeg;
        yaw.push_back(r);
        peakYaw = std::max(peakYaw, r);
    }
    double ss = 0; for (int i = 3000; i < 4000; i++) ss += yaw[i]; ss /= 1000;
    for (int i = (int)yaw.size() - 1; i >= 0; i--) if (std::fabs(yaw[i] - ss) > 0.05 * std::fabs(ss)) { settle = i * DT; break; }
    double over = ss != 0 ? (peakYaw / ss - 1) * 100 : 0;
    double t90 = -1; for (size_t i = 0; i < yaw.size(); i++) if (yaw[i] > 0.9 * ss) { t90 = i * DT; break; }
    printf("[step steer 150 km/h, %.0f deg wheel] steady yaw %.1f deg/s, lat %.2f g, overshoot %.0f%% (target <25), rise(90%%) %.2f s, settle(5%%) %.2f s -> %s\n",
           steer * gP.wheelRotation / 2, ss, c.tel.latG, over, t90, settle, (over < 25 && settle < 1.2) ? "PASS" : "CHECK");
}

static void TestLiftOff() {
    Car c = NewCar();
    Accelerate(c, 120);
    CarInput in;
    // build up a steady corner near the limit using a yaw-rate target
    double integ = 0;
    for (int i = 0; i < 6000; i++) {
        double v = Driver::Kmh(c), err = 120 - v; integ = Clamp(integ + err * DT, -5.0, 5.0);
        in.throttle = Clamp(0.35 + err * 0.15 + integ * 0.4, 0.0, 1.0);
        in.steer = std::min(0.16, in.steer + DT * 0.05);
        AutoShift(c, in); c.Step(in, DT);
    }
    double lat0 = c.tel.latG, yaw0 = c.angVel.y / kDeg;
    double maxBeta = 0, maxYaw = 0;
    in.throttle = 0;
    for (int i = 0; i < 3000; i++) {
        AutoShift(c, in); c.Step(in, DT);
        double beta = std::atan2(Dot(c.vel, c.Right()), std::max(1.0, Dot(c.vel, c.Fwd()))) / kDeg;
        maxBeta = std::max(maxBeta, std::fabs(beta));
        maxYaw = std::max(maxYaw, c.angVel.y / kDeg);
    }
    printf("[lift-off at 120 km/h, %.2f g] yaw %.1f -> peak %.1f deg/s (+%.0f%%), max body slip %.1f deg -> %s\n",
           lat0, yaw0, maxYaw, (maxYaw / yaw0 - 1) * 100, maxBeta,
           (maxYaw > yaw0 * 1.03 && maxBeta < 25) ? "PASS (rotates, catchable)" : (maxBeta >= 25 ? "CHECK (spins)" : "CHECK (no rotation)"));
}

static void PrintTyre() {
    TyreModel tm; tm.Init(gP.front.tyre);
    printf("[tyre curve] rho: ");
    for (double r : {0.25, 0.5, 0.75, 1.0, 1.5, 2.0, 3.0, 5.0}) printf("%.2f=%.3f  ", r, tm.Curve(r));
    printf("\n");
}

// Wall impacts: straight 14 m wide road with 1 m concrete walls 7.6 m either side of the centreline
// (4 m pieces, like the generated tracks). The car is aimed at the right wall at speed and angle and
// keeps its throttle on (worst case: it keeps pushing into the wall). Pass = never behind the wall,
// no launch / roll-over, and it loses speed.
static Track MakeWallTrack() {
    Track tr; tr.name = "wall test";
    // closed loop: 3 km straight up x = 0, return leg far away at x = 800
    std::vector<V3> c;
    for (double z = -1000; z < 2000; z += 2) c.push_back({0, 0, z});
    for (double x = 0; x < 800; x += 2) c.push_back({x, 0, 2000});
    for (double z = 2000; z > -1000; z -= 2) c.push_back({800, 0, z});
    for (double x = 800; x > 0; x -= 2) c.push_back({x, 0, -1000});
    for (auto& p : c) tr.pts.push_back(TrackPoint{p, 7.0, 0, 0, 0, 0, {}, {}});
    for (double z = -300; z < 1500; z += 4)
        for (int sd = -1; sd <= 1; sd += 2) tr.walls.push_back(Wall{sd * 7.6, z, sd * 7.6, z + 4, 1.0});
    tr.Finalize();
    return tr;
}

static void TestWalls() {
    static Track tr = MakeWallTrack();
    const double speeds[] = {30, 60, 100, 160}, angles[] = {10, 30, 60};
    int fails = 0, n = 0;
    for (double kmh : speeds) for (double ang : angles) {
        Car c; c.Init(gP, &tr);
        c.Reset({4.0, 0, 0}, ang * kDeg); // heading right of +z by ang -> toward the x = +7.6 wall
        double v0 = kmh / 3.6;
        c.vel = c.Fwd() * v0;
        for (int k = 0; k < 4; k++) c.w[k].omega = v0 / (k < 2 ? gP.front.tyre.radius : gP.rear.tyre.radius);
        CarInput in; in.throttle = 0.5;
        double maxBehind = -1e9, maxY = c.pos.y, maxVy = 0, minUp = 1; bool hit = false;
        for (int i = 0; i < 3000; i++) {
            AutoShift(c, in);
            c.Step(in, DT);
            V3 f = c.Fwd(); f.y = 0; f = Norm(f); V3 r{f.z, 0, -f.x};
            for (int sx = -1; sx <= 1; sx += 2) for (int sz = -1; sz <= 1; sz += 2) {
                V3 k = c.pos + f * (2.51 * sz) + r * (1.02 * sx);
                maxBehind = std::max(maxBehind, std::fabs(k.x) - 7.6); // > 0 = corner beyond a wall line
            }
            maxY = std::max(maxY, c.pos.y); maxVy = std::max(maxVy, c.vel.y); minUp = std::min(minUp, c.Up().y);
            hit = hit || c.tel.wallHits > 0;
        }
        double vEnd = Len(c.vel) * 3.6;
        bool ok = maxBehind < 0.05 && std::fabs(c.pos.x) < 7.6 - 0.9 && maxY - 0.42 < 0.25 && minUp > 0.8 && hit;
        n++; if (!ok) fails++;
        printf("  %3.0f km/h %2.0f deg: hits %d (%.0f km/h normal), deepest corner %+.3f m vs wall, end x %+.2f, rise %.2f m, vy %.2f, min up %.2f, %3.0f km/h after 3 s -> %s\n",
               kmh, ang, c.tel.wallHits, c.tel.lastImpact * 3.6, maxBehind, c.pos.x, maxY - 0.42, maxVy, minUp, vEnd, ok ? "ok" : "FAIL");
    }
    printf("[walls] %d/%d impacts contained (never behind the wall, no launch) -> %s\n", n - fails, n, fails ? "FAIL" : "PASS");
}

// ---------------------------------------------------------------------------------------------
// Feel / catchability tests (M3)
// ---------------------------------------------------------------------------------------------
static double Beta(const Car& c) { return std::atan2(Dot(c.vel, c.Right()), std::max(1.0, Dot(c.vel, c.Fwd()))) / kDeg; }
static double Yaw(const Car& c) { return Dot(c.angVel, c.Up()) / kDeg; }
static double RearRho(const Car& c) { return std::max(c.w[RL].rho, c.w[RR].rho); }

// Hold a steady right-hand corner at `kmh` with a steering ramp up to `steer` and a speed PI on the
// throttle (part throttle, like a mid-corner balance), for `secs`.
static void SteadyCorner(Car& c, double kmh, double steer, double secs) {
    CarInput in; double integ = 0;
    for (int i = 0; i < (int)(secs / DT); i++) {
        double err = kmh - Driver::Kmh(c); integ = Clamp(integ + err * DT, -5.0, 5.0);
        in.throttle = Clamp(0.3 + err * 0.15 + integ * 0.4, 0.0, 1.0); in.brake = 0;
        in.steer = std::min(steer, in.steer + DT * 0.15);
        AutoShift(c, in); c.Step(in, DT);
    }
}

// Balance: steady corners at a steering angle whose kinematic (low-speed) lateral acceleration would be
// 1.0 g; yaw rate vs the kinematic yaw rate v * delta / L. < 1 = understeer (the car needs more lock than
// the geometry), > 1 = oversteer. A GT3 is set up near neutral-to-mild-understeer, more stable at speed.
static void TestBalance() {
    printf("[balance] steady yaw / kinematic yaw at the steering of a 1 g kinematic corner:");
    bool ok = true;
    for (double kmh : {100.0, 180.0, 250.0}) {
        Car c = NewCar(); Accelerate(c, kmh);
        double v = kmh / 3.6, delta = gP.wheelbase * 9.81 / (v * v);           // road-wheel angle (rad)
        double steer = delta / kDeg * gP.steerRatio / (gP.wheelRotation / 2);
        SteadyCorner(c, kmh, steer, 4.0);
        CarInput in; in.steer = steer; double yaw = 0, lat = 0, integ = 0;
        for (int i = 0; i < 1000; i++) {
            double err = kmh - Driver::Kmh(c); integ = Clamp(integ + err * DT, -5.0, 5.0);
            in.throttle = Clamp(0.3 + err * 0.15 + integ * 0.4, 0.0, 1.0);
            AutoShift(c, in); c.Step(in, DT); yaw += c.angVel.y; lat += c.tel.latG;
        }
        yaw /= 1000; lat /= 1000;
        double kin = Driver::Kmh(c) / 3.6 * delta / gP.wheelbase, ratio = yaw / kin;
        printf(" %3.0f km/h %.2f (%.2f g, %.1f deg wheel)", kmh, ratio, lat, steer * gP.wheelRotation / 2);
        if (kmh > 200 && ratio > 1.25) ok = false;
    }
    printf(" -> %s\n", ok ? "PASS" : "CHECK (twitchy at speed)");
}

// (a) Power oversteer on corner exit: steady 2nd-gear corner at ~1.1 g, then full throttle.
//  open loop: steering held, nobody reacts -> how fast does it get away (yaw accel, time from rear
//             slip onset to 10 deg / 20 deg body slip)?
//  driver:    a modest driver reacts 0.20 s after the rear lets go: counter-steers with the slide and
//             eases to half throttle -> is it caught (max body slip, back under 5 deg)?
static void TestPowerOversteer(int tc) {
    for (int mode = 0; mode < 2; mode++) {
        Car c = NewCar(); c.SetAssists(gP.absLevel, tc);
        Accelerate(c, 110);                                 // into 2nd gear, then settle at 85 km/h
        const double steer0 = 0.22;
        SteadyCorner(c, 85, steer0, 5.0);
        double lat0 = c.tel.latG, beta0 = Beta(c), yaw0 = Yaw(c);
        CarInput in; in.steer = steer0;
        double t = 0, tOnset = -1, t10 = -1, t20 = -1, maxBeta = 0, maxYawAcc = 0, prevYaw = yaw0, tReact = -1, tBack = -1;
        double yawF = yaw0;
        for (int i = 0; i < 6000; i++) {
            in.throttle = 1;
            if (mode == 1 && tReact >= 0 && t >= tReact) { // driver: counter-steer with the slide, ease the throttle
                double b = Beta(c);
                in.steer = Clamp(steer0 * 0.5 + 0.05 * b - 0.004 * (Yaw(c) - 15), -1.0, 1.0);
                in.throttle = Clamp(0.5 - 0.04 * (std::fabs(b) - 5), 0.2, 0.6);
            }
            AutoShift(c, in); c.Step(in, DT); t += DT;
            if (gTrace == "po" && mode == 0 && i % 50 == 0)
                printf("  t=%.2f beta=%.1f yaw=%.1f kRL=%.3f kRR=%.3f aRL=%.1f aRR=%.1f rhoR=%.2f tc=%.2f gear=%d rpm=%.0f tq=%.1f\n", t, Beta(c), Yaw(c),
                       c.w[RL].kappa, c.w[RR].kappa, c.w[RL].alphaDeg, c.w[RR].alphaDeg, RearRho(c), c.tel.tcCut, c.gear, c.tel.rpm, c.tel.steerTorqueNm);
            double b = std::fabs(Beta(c));
            yawF += (Yaw(c) - yawF) * 0.1;                     // 10 ms smoothing for the derivative
            maxYawAcc = std::max(maxYawAcc, (yawF - prevYaw) / DT); prevYaw = yawF;
            if (tOnset < 0 && RearRho(c) > 1.0) { tOnset = t; tReact = t + 0.20; }
            if (t10 < 0 && b > 10) t10 = t;
            if (t20 < 0 && b > 20) t20 = t;
            maxBeta = std::max(maxBeta, b);
            if (mode == 1 && tReact >= 0 && t > tReact + 0.3 && tBack < 0 && b < 5 && std::fabs(Yaw(c)) < 40) tBack = t;
        }
        if (mode == 0)
            printf("[power oversteer TC%d, open loop] %.0f km/h %.2f g corner (beta %.1f, yaw %.1f deg/s) -> full throttle: rear slip onset at %.2f s, "
                   "beta 10 deg %+.2f s / 20 deg %+.2f s after onset, peak yaw accel %.0f deg/s^2, max beta %.0f deg -> %s\n",
                   tc, 85.0, lat0, beta0, yaw0, tOnset, t10 >= 0 ? t10 - tOnset : -1.0, t20 >= 0 ? t20 - tOnset : -1.0, maxYawAcc, maxBeta,
                   tc ? (maxBeta < 8 ? "PASS (TC holds it)" : "CHECK") : (tOnset < 0 || t10 < 0 || t10 - tOnset > 0.45 ? "PASS (progressive)" : "CHECK (snappy)"));
        else
            printf("[power oversteer TC%d, driver reacts after 0.20 s] max beta %.1f deg, back under 5 deg at %+.2f s after onset -> %s\n",
                   tc, maxBeta, tBack >= 0 && tOnset >= 0 ? tBack - tOnset : -1.0, (maxBeta < 30 && (tBack >= 0 || maxBeta < 5)) ? "PASS (caught)" : "CHECK (spun)");
    }
}

// (b) Trail braking: turn in at 150 km/h with and without 40 % brake held into the corner.
static void TestTrailBrake() {
    double yawPk[2], betaPk[2], latPk[2];
    for (int mode = 0; mode < 2; mode++) {
        Car c = NewCar(); Accelerate(c, 150);
        CarInput in; double t = 0; yawPk[mode] = betaPk[mode] = latPk[mode] = 0;
        for (int i = 0; i < 1500; i++) {
            in.throttle = 0; in.brake = mode ? (t < 1.2 ? 0.4 : 0.0) : 0.0;
            in.steer = std::min(0.11, t * 0.25);
            AutoShift(c, in); c.Step(in, DT); t += DT;
            if (t < 1.2) { yawPk[mode] = std::max(yawPk[mode], Yaw(c)); betaPk[mode] = std::max(betaPk[mode], std::fabs(Beta(c))); latPk[mode] = std::max(latPk[mode], std::fabs(c.tel.latG)); }
        }
    }
    printf("[trail braking 150 km/h, 22 deg wheel] peak yaw %.1f deg/s lifted vs %.1f deg/s on 40%% brake (+%.0f%%), max beta %.1f vs %.1f deg -> %s\n",
           yawPk[0], yawPk[1], (yawPk[1] / std::max(1e-6, yawPk[0]) - 1) * 100, betaPk[0], betaPk[1],
           (yawPk[1] > yawPk[0] * 1.02 && betaPk[1] < 10) ? "PASS (rotates, stays catchable)" : "CHECK");
}

// (c) Turn-in stability: from a straight at 80 / 150 / 220 km/h the wheel is turned (0.25 s ramp) to the lock of
//     a steady ~85 % of the limit corner, three ways: holding speed (throttle PI), lifting off (throttle 0 at
//     turn-in) and trail braking (brake 35 % at turn-in, released linearly over 1.2 s). Over the first 2.5 s:
//     rear / front slip angle ratio (axle means, while the fronts carry > 1 deg), peak rear combined slip,
//     body slip and the yaw overshoot (peak yaw rate over its 2-2.5 s mean). A stable GT3: the rear runs
//     less slip angle than the front through turn-in, trail braking rotates it a bit more but never past the
//     front, no yaw overshoot to speak of.
struct TurnInRes { double ratio = 0, rhoR = 0, beta = 0, over = 0, lat = 0, yawSS = 0, kappaR = 0; };
static double SteerForG(double kmh, double g) {   // steady lock for a target lateral g (a few corrections)
    const double v = kmh / 3.6;
    double steer = std::atan(gP.wheelbase * g * 9.81 / (v * v)) / kDeg * gP.steerRatio / (gP.wheelRotation / 2) * 1.6;
    for (int it = 0; it < 4; it++) {
        Car c = NewCar(); Accelerate(c, kmh);
        SteadyCorner(c, kmh, steer, 4.0);
        double lat = std::fabs(c.tel.latG);
        if (lat < 0.2) break;
        steer *= Clamp(g / lat, 0.7, 1.4);
    }
    return steer;
}
static TurnInRes TurnIn(double kmh, double steer, int mode) {   // mode 0 hold, 1 lift, 2 trail brake
    Car c = NewCar(); Accelerate(c, kmh);
    CarInput in; double integ = 0;
    for (int i = 0; i < 500; i++) {   // settle at speed
        double err = kmh - Driver::Kmh(c); integ = Clamp(integ + err * DT, -5.0, 5.0);
        in.throttle = Clamp(0.3 + err * 0.15 + integ * 0.4, 0.0, 1.0); in.steer = 0; AutoShift(c, in); c.Step(in, DT);
    }
    TurnInRes r; double t = 0, pk = 0, ss = 0; int nss = 0;
    for (int i = 0; i < 2500; i++) {
        in.steer = steer * std::min(1.0, t / 0.25);
        if (mode == 0) { double err = kmh - Driver::Kmh(c); integ = Clamp(integ + err * DT, -5.0, 5.0); in.throttle = Clamp(0.3 + err * 0.15 + integ * 0.4, 0.0, 1.0); in.brake = 0; }
        else if (mode == 1) { in.throttle = 0; in.brake = 0; }
        else { in.throttle = 0; in.brake = 0.35 * std::max(0.0, 1 - t / 1.2); }
        AutoShift(c, in); c.Step(in, DT); t += DT;
        double aF = 0.5 * (std::fabs(c.w[FL].alphaDeg) + std::fabs(c.w[FR].alphaDeg)), aR = 0.5 * (std::fabs(c.w[RL].alphaDeg) + std::fabs(c.w[RR].alphaDeg));
        if (aF > 1.0) r.ratio = std::max(r.ratio, aR / aF);
        r.rhoR = std::max(r.rhoR, RearRho(c)); r.beta = std::max(r.beta, std::fabs(Beta(c)));
        r.kappaR = std::min(r.kappaR, std::min(c.w[RL].kappa, c.w[RR].kappa));
        pk = std::max(pk, std::fabs(Yaw(c)));
        if (t > 2.0) { ss += std::fabs(Yaw(c)); nss++; }
        r.lat = std::max(r.lat, std::fabs(c.tel.latG));
        if (gTrace == "turnin2" && i % 50 == 0) printf("   m%d t=%.2f v=%.0f yaw=%.1f beta=%.2f lat=%.2f aF=%.2f aR=%.2f rhoF=%.2f rhoR=%.2f fzF=%.0f/%.0f fzR=%.0f/%.0f roll=%.2f\n", mode, t, Driver::Kmh(c), Yaw(c), Beta(c), c.tel.latG, aF, aR, 0.5*(c.w[FL].rho+c.w[FR].rho), RearRho(c), c.w[FL].fz, c.w[FR].fz, c.w[RL].fz, c.w[RR].fz, (c.w[FR].travel-c.w[FL].travel)*1000);
    }
    r.yawSS = nss ? ss / nss : 0; r.over = r.yawSS > 0 ? pk / r.yawSS - 1 : 0;
    return r;
}
static void TestTurnIn() {
    const double sp[3] = {80, 150, 220}, gt[3] = {1.3, 1.5, 1.7};   // ~85-90 % of the steady limit at each speed
    int fails = 0;
    for (int k = 0; k < 3; k++) {
        double steer = SteerForG(sp[k], gt[k]);
        printf("[turn-in %3.0f km/h, %.0f deg wheel (%.2f g steady)]", sp[k], steer * gP.wheelRotation / 2, gt[k]);
        const char* nm[3] = {"hold", "lift", "trail brake"};
        for (int m = 0; m < 3; m++) {
            TurnInRes r = TurnIn(sp[k], steer, m);
            // limits: the rear runs clearly less slip angle than the front (ratio < 0.90; trail braking may rotate it
            // a little more: < 1.12), the rear stays well under its combined-slip peak (rho < 0.80; trail braking
            // < 0.95), body slip < 3.5 deg (trail braking < 4.5), yaw-rate overshoot < 45 % (at 220 km/h with a
            // 0.25 s wheel ramp, load sensitivity alone makes ~30 %). Before this pass trail braking spun the car
            // at 150 and 220 km/h (rear rho 2.7 / 2.0, beta 16 / 13 deg).
            bool ok = r.ratio < (m == 2 ? 1.12 : 0.90) && r.rhoR < (m == 2 ? 0.95 : 0.80) && r.beta < (m == 2 ? 4.5 : 3.5) && r.over < 0.45;
            fails += !ok;
            printf(" %s: aR/aF %.2f, rear rho %.2f, kappaR %.3f, beta %.1f deg, yaw overshoot %.0f%% (%.1f deg/s), peak %.2f g%s", nm[m], r.ratio, r.rhoR, r.kappaR, r.beta, r.over * 100, r.yawSS, r.lat, ok ? "" : " <-");
            printf(m < 2 ? " |" : "\n");
        }
    }
    printf("[turn-in] %s\n", fails ? "FAIL (rear too loose on turn-in)" : "PASS (rear stays planted, trail braking rotates it progressively)");
}

// Straight test road (4 km up +z, return leg far away) with an optional crest and optional kerbs.
static Track MakeStraight(double crestH, double crestL, double kerbW, double kerbH, double halfW = 7.0) {
    Track tr; tr.name = "straight";
    std::vector<V3> c;
    for (double z = -1000; z < 3500; z += 2) c.push_back({0, crestH * std::exp(-std::pow((z - 1500) / std::max(1.0, crestL), 2)), z});
    for (double x = 0; x < 800; x += 2) c.push_back({x, 0, 3500});
    for (double z = 3500; z > -1000; z -= 2) c.push_back({800, 0, z});
    for (double x = 800; x > 0; x -= 2) c.push_back({x, 0, -1000});
    for (auto& p : c) {
        TrackPoint q{p, halfW, 0, kerbW, kerbW, 0, {}, {}}; q.surfL = q.surfR = SURF_GRASS; q.kerbH = kerbH;
        tr.pts.push_back(q);
    }
    tr.Finalize();
    return tr;
}

// (c) High-speed stability: 260 km/h over a crest (~0.4 g unload) with a small steering input (a kink),
//     once flat out and once lifting at the crest. Must not step out.
static void TestCrest() {
    static Track tr = MakeStraight(3.0, 90.0, 0, 0.025, 15.0); // wide: the open-loop kink drifts the car ~7 m across
    for (int lift = 0; lift < 2; lift++) {
        Car c; c.Init(gP, &tr); c.Reset({0, 0, 0}, 0); c.SetTyreTemps(gP.front.tyre.optTemp);
        double v0 = 260 / 3.6; c.vel = c.Fwd() * v0;
        for (int k = 0; k < 4; k++) c.w[k].omega = v0 / (k < 2 ? gP.front.tyre.radius : gP.rear.tyre.radius);
        c.gear = 6;
        CarInput in; double maxBeta = 0, maxYaw = 0, minFzR = 1e9, z = 0;
        for (int i = 0; i < 30000 && (z = c.pos.z) < 2000; i++) {
            bool kink = z > 1380 && z < 1560;                 // ~2.5 s of 3 deg wheel through the crest
            in.steer = kink ? 3.0 / (gP.wheelRotation / 2) : Clamp(-c.angVel.y * 0.3 - c.pos.x * 0.002, -0.05, 0.05);
            in.throttle = lift && z > 1460 && z < 1560 ? 0.0 : 1.0;
            AutoShift(c, in); c.Step(in, DT);
            if (z > 1300 && z < 1800) {
                maxBeta = std::max(maxBeta, std::fabs(Beta(c))); maxYaw = std::max(maxYaw, std::fabs(Yaw(c)));
                minFzR = std::min(minFzR, c.w[RL].fz + c.w[RR].fz);
            }
        }
        printf("[crest 260 km/h + 3 deg kink%s] max beta %.2f deg, max yaw %.1f deg/s, min rear load %.0f N, %.0f km/h after -> %s\n",
               lift ? ", lift at the crest" : ", flat out", maxBeta, maxYaw, minFzR, Driver::Kmh(c), maxBeta < 2.0 ? "PASS (stable)" : "CHECK");
    }
}

// (d) Kerbs: right-hand wheels along a kerb at speed (flat ridged kerb, then a sausage-type crown),
//     path-following driver. Rideable = no launch, body barely rises, wheels keep contact, car tracks.
static void TestKerbs() {
    struct K { const char* name; double w, h, kmh; } ks[] = {{"flat 25 mm", 1.2, 0.025, 150}, {"flat 25 mm", 1.2, 0.025, 220},
                                                             {"sausage 70 mm", 0.45, 0.07, 120}, {"sausage 70 mm", 0.45, 0.07, 180}};
    int fails = 0;
    for (auto& k : ks) {
        Track tr = MakeStraight(0, 1, k.w, k.h);
        Car c; c.Init(gP, &tr); c.Reset({0, 0, 0}, 0); c.SetTyreTemps(gP.front.tyre.optTemp);
        double v0 = k.kmh / 3.6; c.vel = c.Fwd() * v0;
        for (int j = 0; j < 4; j++) c.w[j].omega = v0 / (j < 2 ? gP.front.tyre.radius : gP.rear.tyre.radius);
        c.gear = k.kmh > 170 ? 5 : 3;
        const double tOn = 7.0 + k.w * 0.55 - gP.front.track / 2; // right wheels at ~55 % across the kerb
        CarInput in; double y0 = c.pos.y, maxRise = 0, maxVy = 0, maxBeta = 0, maxAir = 0, air[4] = {}, maxRoll = 0, maxDev = 0, maxFz = 0;
        int hint = -1; double tqLp = 0, tqVar = 0, re = 0, im = 0, tt = 0; int nT = 0;
        for (int i = 0; i < 40000 && c.pos.z < 650; i++) {
            GroundHit g = tr.Query(c.pos.x, c.pos.z, hint); hint = g.seg;
            double tgt = c.pos.z > 80 && c.pos.z < 620 ? tOn : 0.0;
            V3 f = c.Fwd(); double head = std::atan2(f.x, f.z);
            in.steer = Clamp(-(g.t - tgt) * 0.02 - head * 1.2 - c.angVel.y * 0.05, -0.15, 0.15);
            double err = k.kmh - Driver::Kmh(c); in.throttle = Clamp(0.4 + err * 0.1, 0.0, 1.0);
            AutoShift(c, in); c.Step(in, DT);
            if (c.pos.z > 250 && c.pos.z < 600) {
                maxRise = std::max(maxRise, c.pos.y - y0); maxVy = std::max(maxVy, std::fabs(c.vel.y));
                maxBeta = std::max(maxBeta, std::fabs(Beta(c))); maxDev = std::max(maxDev, std::fabs(g.t - tOn));
                maxRoll = std::max(maxRoll, std::fabs(std::asin(Clamp(c.Right().y, -1.0, 1.0)) / kDeg));
                for (int j = 0; j < 4; j++) { air[j] = c.w[j].contact ? 0 : air[j] + DT; maxAir = std::max(maxAir, air[j]); maxFz = std::max(maxFz, c.w[j].fz); }
                // steering-torque texture: high-passed (> ~10 Hz), and how much of it sits at the ridge rhythm
                tqLp += (c.tel.steerTorqueNm - tqLp) * 0.06; double x = c.tel.steerTorqueNm - tqLp;
                tt += 2 * kPi * c.tel.speed / kKerbRidgePitch * DT; re += x * std::cos(tt); im += x * std::sin(tt); tqVar += x * x; nT++;
            }
        }
        bool ok = maxRise < (k.h > 0.05 ? 0.06 : 0.03) && maxAir < (k.h > 0.05 ? 0.06 : 0.02) && maxBeta < 2.0 && maxDev < 0.6;
        fails += !ok;
        double rms = std::sqrt(tqVar / std::max(1, nT)), atRidge = nT ? 2 * (re * re + im * im) / ((double)nT * nT) / std::max(1e-12, tqVar / nT) : 0;
        printf("  %-14s %3.0f km/h: body rise %.1f mm, |vy| %.2f m/s, roll %.2f deg, longest wheel airtime %.0f ms, peak tyre load %.0f N, max beta %.2f deg, line dev %.2f m; wheel torque texture %.2f Nm RMS, %.0f%% at the %.0f Hz ridge rhythm -> %s\n",
               k.name, k.kmh, maxRise * 1000, maxVy, maxRoll, maxAir * 1000, maxFz, maxBeta, maxDev, rms, atRidge * 100, k.kmh / 3.6 / kKerbRidgePitch, ok ? "ok" : "CHECK");
    }
    printf("[kerbs] %s\n", fails ? "CHECK" : "PASS (rideable, no launches)");
}

// FFB: steering ramp at constant speed (100 km/h). Steering-wheel torque (physics) and the MyFFB-style
// output stage vs front combined slip. The rim should build weight, peak BEFORE the front grip peak
// (pneumatic trail collapsing) and drop ~10-25 % past it: the "going light" understeer cue.
static void TestFfb() {
    Car c = NewCar(); Accelerate(c, 100);
    Ffb ffb; FfbSettings fs; fs.enabled = true;
    CarInput in; double steer = 0, integ = 0;
    double pkT = 0, pkRho = 0, pkFy = 0, pkFyRho = 0, tAtGripPk = 0, minAfter = 1e9;
    double bins[12] = {}; int nb[12] = {};
    double out = 0;
    for (int i = 0; i < 40000; i++) {
        double err = 100 - Driver::Kmh(c); integ = Clamp(integ + err * DT, -5.0, 5.0);
        in.throttle = Clamp(0.3 + err * 0.15 + integ * 0.4, 0.0, 1.0);
        steer += DT * 0.02; in.steer = steer;
        AutoShift(c, in); c.Step(in, DT);
        double damp; out = ffb.Tick(fs, c, steer * gP.wheelRotation / 2, 0, gP.wheelRotation, true, DT, &damp);
        double rho = 0.5 * (c.w[FL].rho + c.w[FR].rho), T = std::fabs(c.tel.steerTorqueNm), fy = std::fabs(c.w[FL].fy + c.w[FR].fy);
        int b = (int)(rho / 0.15); if (b < 12) { bins[b] += T; nb[b]++; }
        if (T > pkT) { pkT = T; pkRho = rho; }
        if (fy > pkFy) { pkFy = fy; pkFyRho = rho; tAtGripPk = T; }
        if (rho > 1.15 && rho < 1.6) minAfter = std::min(minAfter, T);
        if (rho > 1.7 || std::fabs(Beta(c)) > 12) break;
    }
    printf("[ffb skidpad ramp 100 km/h] wheel torque vs front rho: ");
    for (int b = 0; b < 12; b++) if (nb[b]) printf("%.2f:%.1f ", (b + 0.5) * 0.15, bins[b] / nb[b]);
    printf("Nm\n  torque peak %.1f Nm at rho %.2f; front grip peak at rho %.2f (torque there %.1f Nm, -%.0f%%); past the peak (rho 1.15-1.6) min %.1f Nm (-%.0f%%); FFB out %.2f -> %s\n",
           pkT, pkRho, pkFyRho, tAtGripPk, (1 - tAtGripPk / pkT) * 100, minAfter, (1 - minAfter / pkT) * 100, out,
           (pkRho < pkFyRho && (1 - minAfter / pkT) > 0.08 && (1 - minAfter / pkT) < 0.35) ? "PASS (goes light before the limit)" : "CHECK");
}

// FFB counter-steer cue: during a power slide (TC off, steering held) the rack torque must pull the rim
// toward the slide (counter-steer direction = left in a right-hander).
// Measured where it matters: once the slide is on (beta 5 / 10 / 15 deg), what does the rim do if the
// driver relaxes their grip and the wheel comes back to centre? (copy of the car, steering at 0 for 40 ms)
// It must keep pulling left, i.e. on toward counter-steer, not centre itself or push into the turn.
static void TestFfbCounterSteer() {
    Car c = NewCar(); c.SetAssists(gP.absLevel, 0); Accelerate(c, 110);
    SteadyCorner(c, 85, 0.22, 5.0);
    double tq0 = c.tel.steerTorqueNm; CarInput in; in.steer = 0.22; in.throttle = 1;
    double at[3] = {5, 10, 15}, held[3] = {}, centred[3] = {}; int k = 0;
    for (int i = 0; i < 3000 && k < 3; i++) {
        AutoShift(c, in); c.Step(in, DT);
        if (std::fabs(Beta(c)) > at[k]) {
            held[k] = c.tel.steerTorqueNm;
            Car c2 = c; CarInput in2 = in; in2.steer = 0;
            for (int j = 0; j < 40; j++) c2.Step(in2, DT);
            centred[k++] = c2.tel.steerTorqueNm;
        }
    }
    printf("[ffb counter-steer] corner %+.1f Nm (+ = pushes right). Sliding at beta 5/10/15 deg: lock held %+.1f/%+.1f/%+.1f Nm, wheel centred %+.1f/%+.1f/%+.1f Nm -> %s\n",
           tq0, held[0], held[1], held[2], centred[0], centred[1], centred[2],
           (k == 3 && centred[0] < -2 && centred[1] < -2 && centred[2] < -2) ? "PASS (rim pulls into the counter-steer)" : "CHECK");
}

// Tyre transient: how far the car travels before the front slip angle answers a +6 deg steering-wheel step
// (63 % of its 60 ms value), from straight running (small slip) and from a front slide (rho > 1), for this
// tyre model and for the same car with a constant relaxation length (the old model). The relaxation length
// now follows the tyre's local cornering stiffness and load: about the same on centre, clearly shorter once
// sliding, so a slide answers the counter-steer sooner.
static double SlipResponse(const CarParams& cp, bool slide, double* rho) {
    CarParams keep = gP; gP = cp;
    Car c = NewCar(); Accelerate(c, 100);
    double base = 0; CarInput in;
    if (slide) { SteadyCorner(c, 100, 0.42, 3.0); base = 0.42; }
    else for (int i = 0; i < 300; i++) { in.throttle = 0.3; in.steer = 0; c.Step(in, DT); }
    if (rho) *rho = 0.5 * (c.w[FL].rho + c.w[FR].rho);
    const double a0 = c.w[FL].alphaDeg, v = c.tel.speed;
    std::vector<double> a; in.throttle = slide ? c.tel.throttle : 0.3;
    for (int i = 0; i < 60; i++) { in.steer = base + 0.03; c.Step(in, DT); a.push_back(c.w[FL].alphaDeg); }
    double target = a0 + 0.63 * (a.back() - a0), t63 = 0.06;
    for (size_t i = 0; i < a.size(); i++) if ((a.back() > a0) ? a[i] >= target : a[i] <= target) { t63 = (i + 1) * DT; break; }
    gP = keep;
    return t63 * v;
}
static void TestTyreTransient() {
    CarParams old = gP;
    for (TyreParams* t : {&old.front.tyre, &old.rear.tyre}) { t->relaxMinFrac = 1; t->relaxLoadExp = 0; }
    double r0, r1, s0 = SlipResponse(gP, false, &r0), s1 = SlipResponse(gP, true, &r1), o0 = SlipResponse(old, false, nullptr), o1 = SlipResponse(old, true, nullptr);
    bool ok = s0 > 0.7 * o0 && s0 < 1.3 * o0 && s1 < 0.9 * o1;
    printf("[tyre transient] front slip answers a steering step after %.2f m on centre (rho %.2f; constant-relaxation model %.2f m) and %.2f m in a front slide (rho %.2f; constant model %.2f m, %+.0f%%) -> %s\n",
           s0, r0, o0, s1, r1, o1, (s1 / o1 - 1) * 100, ok ? "PASS (as stable on centre, quicker in a slide)" : "CHECK");
}

// FFB effect layers: each event layer fires at the right moment with a sane size, and the whole stack stays
// safe at the worst case (every layer slider at its maximum, gain 1.5): never past the output limit, never
// faster than the slew limit, fades to zero when the sim stops, exactly zero when FFB is disabled.
static void TestFfbLayers() {
    // (1) worst case on a kerb with shifts and ABS
    static Track tr = MakeStraight(0, 1, 1.2, 0.025);
    Car c; c.Init(gP, &tr); c.Reset({0, 0, 0}, 0); c.SetTyreTemps(gP.front.tyre.optTemp);
    double v0 = 150 / 3.6; c.vel = c.Fwd() * v0;
    for (int j = 0; j < 4; j++) c.w[j].omega = v0 / (j < 2 ? gP.front.tyre.radius : gP.rear.tyre.radius);
    c.gear = 3;
    Ffb ffb; FfbSettings fs; fs.gain = 1.5; fs.roadTexture = 3; fs.kerbs = 2; fs.slips = 3; fs.abs = 2; fs.lockups = 2; fs.wheelspin = 2;
    fs.gearShift = 2; fs.impacts = 2; fs.engine = 2; fs.road = 3;
    double maxOut = 0, maxStep = 0, prev = 0, pk[5] = {}; int hint = -1;
    const double tOn = 7.0 + 1.2 * 0.55 - gP.front.track / 2;
    CarInput in;
    for (int i = 0; i < 12000; i++) {
        GroundHit g = tr.Query(c.pos.x, c.pos.z, hint); hint = g.seg;
        double tgt = c.pos.z > 60 ? tOn : 0.0; V3 f = c.Fwd();
        in.steer = Clamp(-(g.t - tgt) * 0.02 - std::atan2(f.x, f.z) * 1.2 - c.angVel.y * 0.05, -0.15, 0.15);
        bool braking = i > 8000;
        in.throttle = braking ? 0 : 1; in.brake = braking ? 1 : 0;
        in.shiftUp = !braking && c.tel.rpm > 7000 && c.gear < 6; in.shiftDown = braking && c.tel.rpm < 4000 && c.gear > 2 && (i % 200) == 0;
        c.Step(in, DT);
        if (i == 9000) { c.tel.wallHits++; c.tel.lastImpact = 12; }   // a wall hit (event only)
        double damp, out = ffb.Tick(fs, c, in.steer * gP.wheelRotation / 2, 0, gP.wheelRotation, true, DT, &damp);
        maxOut = std::max(maxOut, std::fabs(out)); if (i) maxStep = std::max(maxStep, std::fabs(out - prev)); prev = out;
        FfbStatus st = ffb.Status();
        const double lay[5] = {st.kerb, st.absFx, st.gear, st.impact, st.engine};
        for (int k = 0; k < 5; k++) pk[k] = std::max(pk[k], std::fabs(lay[k]) / 2.0);   // per unit slider
    }
    // sim stops: fade to zero; FFB disabled: exactly zero
    double after = 0; for (int i = 0; i < 300; i++) { double damp; after = ffb.Tick(fs, c, 0, 0, gP.wheelRotation, false, DT, &damp); }
    FfbSettings off = fs; off.enabled = false; double damp; double dis = ffb.Tick(off, c, 0, 0, gP.wheelRotation, true, DT, &damp);
    bool ok = maxOut <= fs.masterLimit + 1e-9 && maxStep <= 0.05 + 1e-9 && std::fabs(after) < 0.01 && dis == 0.0 &&
              pk[0] > 0.02 && pk[1] > 0.02 && pk[2] > 0.02 && pk[3] > 0.05 && pk[4] > 0.001 && pk[4] < 0.02;
    printf("[ffb layers] peaks per unit slider: kerb %.3f, ABS %.3f, gearshift %.3f, impact %.3f, engine %.4f; worst case (all layers max, gain 1.5): out max %.2f (limit %.2f), max step %.3f/ms (slew 0.05); 0.3 s after stop %.4f, disabled %.1f -> %s\n",
           pk[0], pk[1], pk[2], pk[3], pk[4], maxOut, fs.masterLimit, maxStep, after, dis, ok ? "PASS (events present, always within limits, zero on stop)" : "CHECK");
}

// Tyre warm-up: cold (35 C) car, repeated 1.4 g corners + straights; grip factor over "laps".
static void TestThermal() {
    Car c; c.Init(gP, nullptr); c.Reset({0, 0, 0}, 0); c.SetTyreTemps(35);
    printf("[tyre thermal] cold %.3f grip", c.w[FL].gripT);
    Accelerate(c, 140);
    for (int lap = 1; lap <= 4; lap++) {
        // a "lap": 100 s alternating 4 s of hard cornering and 6 s of straight at ~200 km/h
        for (int seg = 0; seg < 10; seg++) { SteadyCorner(c, 140, 0.12, 4.0); CarInput in; in.steer = 0;
            for (int i = 0; i < 6000; i++) { in.throttle = Driver::Kmh(c) < 200 ? 1 : 0.3; in.steer = Clamp(-c.angVel.y * 0.5, -0.1, 0.1); AutoShift(c, in); c.Step(in, DT); } }
        printf(" | lap %d: FL %.0f/%.0f C %.2f bar x%.3f, RL %.0f/%.0f C x%.3f", lap, c.w[FL].tempSurf, c.w[FL].tempCore, c.w[FL].pressure, c.w[FL].gripT,
               c.w[RL].tempSurf, c.w[RL].tempCore, c.w[RL].gripT);
    }
    printf("\n");
}

// ---- M7 track surface ----
// Surface map determinism: two independent loads (and a rebuild) give bit-identical maps; sampling is
// stable across the lap seam.
static void TestSurfaceDeterminism() {
    static Track a, b; std::string err;
    if (!LoadTrack(DataDir() + "tracks\\bathurst\\", a, err) || !LoadTrack(DataDir() + "tracks\\bathurst\\", b, err)) { printf("[surface map] %s\n", err.c_str()); return; }
    uint32_t ha = a.surf.Hash(), hb = b.surf.Hash();
    SurfaceMap c; SurfaceConfig sc; // rebuild with an explicit (different) seed must differ; same seed equal
    sc.seed = 2; c.Build(a, a.line, sc); uint32_t hc = c.Hash();
    double maxJump = 0;
    for (double t = -5; t <= 5; t += 0.5) {
        RoadSample p = a.surf.Sample(a.length - 0.01, t), q = a.surf.Sample(0.01, t);
        maxJump = std::max(maxJump, std::fabs(p.grip - q.grip));
    }
    bool same = true;
    for (int k = 0; k < 2000; k++) { double s = k * 3.1, t = std::fmod(k * 0.37, 12.0) - 6; if (a.surf.Bump(s, t, s, t) != b.surf.Bump(s, t, s, t)) same = false; }
    bool ok = ha == hb && hc != ha && same && maxJump < 0.03 && a.surf.Rows() > 10000;
    printf("[surface map] %d rows x %d cols, hash %08x / %08x (reload), seed 2 -> %08x, bumps identical %s, lap-seam grip jump %.4f, line: %s -> %s\n",
           a.surf.Rows(), SurfaceMap::kCols, ha, hb, hc, same ? "yes" : "NO", maxJump, a.lineNote.c_str(), ok ? "PASS" : "FAIL");
}

// Grip multipliers per surface type (targets: rubbered +2..3 %, dusty -5..8 %, paint -10..15 %, kerb as before)
// and micro-bump amplitudes per section (old Mountain surface bumpier than Conrod; braking zones rippled).
static void TestSurfaceGrip() {
    static Track t; std::string err;
    if (!LoadTrack(DataDir() + "tracks\\bathurst\\", t, err)) { printf("[surface grip] %s\n", err.c_str()); return; }
    double gMax[RS_COUNT], gMin[RS_COUNT]; int cnt[RS_COUNT] = {};
    for (int k = 0; k < RS_COUNT; k++) { gMax[k] = 0; gMin[k] = 9; }
    double rubPk = 1, dustPk = 1, paintPk = 1;
    for (double s = 0; s < t.length; s += 1.0) {
        int i = (int)(s / t.length * t.pts.size()) % (int)t.pts.size(); double hw = t.pts[i].halfWidth;
        for (double tt = -hw; tt <= hw; tt += 0.05) {
            RoadSample r = t.surf.Sample(s, tt);
            cnt[r.type]++; gMax[r.type] = std::max(gMax[r.type], r.grip); gMin[r.type] = std::min(gMin[r.type], r.grip);
            if (r.rubber > 0.95 && r.patch < 0.01 && r.paint == 0) rubPk = std::max(rubPk, r.grip);
            if (r.dust > 0.95 && r.patch < 0.01 && r.paint == 0) dustPk = std::min(dustPk, r.grip);
            if (r.paint > 0.99 && r.dust < 0.01 && r.rubber < 0.01 && r.patch < 0.01) paintPk = std::min(paintPk, r.grip);
        }
    }
    printf("[surface grip] types:");
    for (int k = 0; k < RS_COUNT; k++) printf(" %s %.1f%% (x%.3f..%.3f)", RoadTypeName(k), 100.0 * cnt[k] / std::max(1, cnt[0] + cnt[1] + cnt[2] + cnt[3] + cnt[4] + cnt[5] + cnt[6]), cnt[k] ? gMin[k] : 0, cnt[k] ? gMax[k] : 0);
    bool ok = rubPk > 1.019 && rubPk < 1.031 && dustPk > 0.919 && dustPk < 0.951 && paintPk > 0.849 && paintPk < 0.901 && GetSurface(SURF_KERB).grip == 0.95;
    printf("\n[surface grip] rubbered x%.3f, dusty x%.3f, paint x%.3f, kerb x%.2f -> %s\n", rubPk, dustPk, paintPk, GetSurface(SURF_KERB).grip, ok ? "PASS" : "FAIL");
    // micro-bumps: RMS on the racing line by surface age, and in braking zones
    double e[3] = {}, m[3] = {}; double maxAbs = 0;
    for (double s = 0; s < t.length; s += 0.05) {
        int i = (int)(s / t.length * t.pts.size()) % (int)t.pts.size();
        V3 p = t.At(s, t.line[i]);
        RoadSample r = t.surf.Sample(s, t.line[i]);
        double h = t.surf.Bump(s, t.line[i], p.x, p.z);
        maxAbs = std::max(maxAbs, std::fabs(h));
        int cls = r.brake > 0.3 ? 2 : (r.age > 0.7 ? 1 : (r.age < 0.45 ? 0 : -1));
        if (cls >= 0) { e[cls] += h * h; m[cls]++; }
    }
    for (int k = 0; k < 3; k++) e[k] = m[k] > 0 ? std::sqrt(e[k] / m[k]) * 1000 : 0;
    bool ok2 = e[1] > e[0] * 1.3 && e[2] > e[0] && maxAbs < 0.008 && m[0] > 0 && m[1] > 0 && m[2] > 0;
    printf("[surface bumps] RMS on the line: smooth/new %.2f mm, old (Mountain) %.2f mm, braking ripples %.2f mm, max |h| %.1f mm -> %s\n",
           e[0], e[1], e[2], maxAbs * 1000, ok2 ? "PASS" : "FAIL");
}

// G envelope of one autopilot lap (the last one): per-corner lateral peaks, per-zone braking peaks,
// acceleration by gear, vertical g over the crests/compressions, body roll/pitch from the suspension.
// Accelerations are the chassis acceleration at the CoG, low-passed at ~8 Hz (what a driver's body
// feels as "g", not tyre/kerb vibration).
struct GStats {
    struct Ev { double s = 0, kmh = 0, pk = 0, kmhIn = 0; };
    std::vector<Ev> corners, brakes;
    double accelByGear[8] = {}, kmhByGear[8] = {};
    double vMin[4] = {9, 9, 9, 9}, vMax[4] = {-9, -9, -9, -9}, vS[4][2] = {};   // skyline, dipper, conrod hump, whole lap
    double rollMax = 0, rollAtG = 0, pitchDive = 0, pitchSquat = 0;
    double lat = 0, lon = 0, vert = 1; V3 prevV; bool have = false;
    bool inC = false, inB = false; Ev cur, curB;
    void Tick(const Car& c, double s, double dt) {
        if (have) {
            V3 a = (c.vel - prevV) / dt;
            double k = 1 - std::exp(-dt * 2 * kPi * 8);
            lat += k * (Dot(a, c.Right()) / 9.81 - lat);
            lon += k * (Dot(a, c.Fwd()) / 9.81 - lon);
            vert += k * (Dot(a, c.Up()) / 9.81 + c.Up().y - vert);
        }
        prevV = c.vel; have = true;
        const double kmh = c.tel.speed * 3.6;
        const double al = std::fabs(lat);
        if (!inC && al > 0.9) { inC = true; cur = Ev{}; }
        if (inC) { if (al > cur.pk) { cur.pk = al; cur.s = s; cur.kmh = kmh; } if (al < 0.6) { inC = false; corners.push_back(cur); } }
        if (!inB && lon < -0.8) { inB = true; curB = Ev{}; curB.kmhIn = kmh; }
        if (inB) { if (-lon > curB.pk) { curB.pk = -lon; curB.s = s; curB.kmh = kmh; } if (lon > -0.4) { inB = false; brakes.push_back(curB); } }
        if (c.tel.throttle > 0.95 && c.gear >= 1 && c.gear <= 6 && lon > accelByGear[c.gear]) { accelByGear[c.gear] = lon; kmhByGear[c.gear] = kmh; }
        const double win[3][2] = {{3240, 3450}, {3450, 3700}, {4550, 4900}};
        for (int i = 0; i < 4; i++) {
            if (i < 3 && (s < win[i][0] || s > win[i][1])) continue;
            if (vert < vMin[i]) { vMin[i] = vert; vS[i][0] = s; }
            if (vert > vMax[i]) { vMax[i] = vert; vS[i][1] = s; }
        }
        const CarParams& p = c.Params();
        double roll = std::atan(((c.w[FR].travel + c.w[RR].travel) - (c.w[FL].travel + c.w[RL].travel)) * 0.5 / (0.5 * (p.front.track + p.rear.track))) / kDeg;
        double pitch = std::atan(((c.w[FL].travel + c.w[FR].travel) - (c.w[RL].travel + c.w[RR].travel)) * 0.5 / p.wheelbase) / kDeg;
        if (std::fabs(roll) > rollMax) { rollMax = std::fabs(roll); rollAtG = al; }
        pitchDive = std::max(pitchDive, pitch); pitchSquat = std::min(pitchSquat, pitch);
    }
    void Print() const {
        printf("[lap G] lateral, per corner (s m @ km/h: peak g):");
        for (size_t i = 0; i < corners.size(); i++) printf("%s %.0f@%.0f:%.2f", i ? "," : "", corners[i].s, corners[i].kmh, corners[i].pk);
        printf("\n");
        double slow = 0, mid = 0, fast = 0; int ns = 0, nm = 0, nf = 0;
        for (auto& e : corners) { if (e.kmh < 120) { slow += e.pk; ns++; } else if (e.kmh < 180) { mid += e.pk; nm++; } else { fast += e.pk; nf++; } }
        double pkS = 0, pkM = 0, pkF = 0;
        for (auto& e : corners) (e.kmh < 120 ? pkS : e.kmh < 180 ? pkM : pkF) = std::max(e.kmh < 120 ? pkS : e.kmh < 180 ? pkM : pkF, e.pk);
        printf("[lap G] lateral: slow (<120 km/h) avg %.2f / max %.2f g (%d), medium avg %.2f / max %.2f g (%d), fast (>180) avg %.2f / max %.2f g (%d)\n",
               ns ? slow / ns : 0, pkS, ns, nm ? mid / nm : 0, pkM, nm, nf ? fast / nf : 0, pkF, nf);
        printf("[lap G] braking, per zone (entry km/h -> peak g @ km/h):");
        for (size_t i = 0; i < brakes.size(); i++) if (brakes[i].kmhIn > 60) printf("%s %.0f->%.2f@%.0f", i ? "," : "", brakes[i].kmhIn, brakes[i].pk, brakes[i].kmh);
        printf("\n[lap G] accel by gear (peak g @ km/h):");
        for (int g = 1; g <= 6; g++) printf(" %d:%.2f@%.0f", g, accelByGear[g], kmhByGear[g]);
        const char* nm2[4] = {"Skyline", "Dipper", "Conrod hump", "whole lap"};
        printf("\n[lap G] vertical (1 = at rest):");
        for (int i = 0; i < 4; i++) printf(" %s %.2f (s %.0f) .. %.2f (s %.0f)%s", nm2[i], vMin[i], vS[i][0], vMax[i], vS[i][1], i < 3 ? ";" : "");
        printf("\n[lap G] body (suspension): max roll %.2f deg (at %.2f g), dive %.2f deg, squat %.2f deg\n", rollMax, rollAtG, pitchDive, -pitchSquat);
    }
};

// Headless autopilot laps of a real track (same Autopilot and recovery rules as APEXSIM -autodrive, no
// window, runs ~20x real time): lap times, wall hits, resets, physics cost per tick.
static void TestLap(const std::string& trackName, int laps) {
    static Track tr; std::string err;
    if (!LoadTrack(DataDir() + "tracks\\" + trackName + "\\", tr, err)) { printf("[lap] %s\n", err.c_str()); return; }
    Car c; c.Init(gP, &tr); c.Reset(tr.startPos, tr.startYaw);
    Autopilot ap; ap.Build(tr, c);
    double t = 0, lapStart = 0, lastS = -1, stuck = 0, progS = 0, progT = 0, cost = 0;
    bool halfway = false; int done = 0, resets = 0, wallsAtLap = 0;
    double best = 0; std::vector<double> times;
    LARGE_INTEGER f, a, b; QueryPerformanceFrequency(&f);
    double lp8 = 0, lp400 = 0, prevTq = 0, rq[2] = {}, rn[2] = {}, hfE = 0, allE = 0;
    // FFB effect layers on the same lap (default settings, wheel "running"): road texture RMS by section,
    // kerb layer, output limits and slew, and the high-frequency residue of the layers (aliasing check)
    Ffb ffb; FfbSettings fs; double fxq[2] = {}, outq[2] = {}, kerbPk = 0, kerbQ = 0, kerbN = 0, maxOut = 0, maxSlew = 0, prevOut = 0;
    double fxLp400 = 0, fxHf = 0, fxAll = 0; int ffbN = 0;
    // camera vibration source (sim.cpp's ChassisVib) by section: pitch / heave RMS
    ChassisVib vib; double vq[2][2] = {}, vn[2] = {}, vaq[2][2] = {}, bq[2][2] = {}, bvq[3] = {}, bvn[3] = {};
    AudioFrame af;   // body rumble source for the audio (AudioFrame::bodyVib)
    std::vector<double> vAct(tr.pts.size(), 0), vTgt(tr.pts.size(), 0), eLat(tr.pts.size(), 0); // last lap trace (-trace lapv)
    static GStats gs; gs = GStats{};
    while (done < laps && t < 200.0 * laps) {
        CarInput in = ap.Drive(c, CarInput{});
        QueryPerformanceCounter(&a); c.Step(in, DT); QueryPerformanceCounter(&b);
        cost += double(b.QuadPart - a.QuadPart) / f.QuadPart; t += DT;
        GroundHit g = tr.Query(c.pos.x, c.pos.z, c.w[0].hint);
        { // road texture in the rim torque (straight-ish running above 100 km/h, so cornering load changes don't count)
            double tq = c.tel.steerTorqueNm;
            lp8 += (tq - lp8) * (DT / (1 / (2 * kPi * 8) + DT)); lp400 += (tq - lp400) * (DT / (1 / (2 * kPi * 400) + DT));
            double hp = tq - lp8, hf = tq - lp400;
            if (c.tel.speed > 28 && std::fabs(c.tel.latG) < 0.4 && done >= 1) {
                double age = tr.surf.AgeAt(g.s); int k = age > 0.7 ? 1 : (age < 0.45 ? 0 : -1);
                if (k >= 0) { rq[k] += hp * hp; rn[k]++; }
                hfE += hf * hf; allE += hp * hp;
            }
            prevTq = tq;
            double damp; double out = ffb.Tick(fs, c, 0, 0, gP.wheelRotation, true, DT, &damp);
            FfbStatus fst = ffb.Status();
            if (ffbN++ > 0) maxSlew = std::max(maxSlew, std::fabs(out - prevOut));
            prevOut = out; maxOut = std::max(maxOut, std::fabs(out));
            fxLp400 += (fst.effects - fxLp400) * (DT / (1 / (2 * kPi * 400) + DT));
            if (done >= 1) { double h4 = fst.effects - fxLp400; fxHf += h4 * h4; fxAll += fst.effects * fst.effects; }
            if (c.tel.speed > 28 && std::fabs(c.tel.latG) < 0.4 && done >= 1) {
                double age = tr.surf.AgeAt(g.s); int k = age > 0.7 ? 1 : (age < 0.45 ? 0 : -1);
                if (k >= 0) { fxq[k] += fst.tex * fst.tex; outq[k] += hp * hp; }
            }
            if (done >= 1 && (c.w[FL].surface == SURF_KERB || c.w[FR].surface == SURF_KERB) && c.tel.speed > 15) {
                double kv = fst.tex + fst.kerb; kerbQ += kv * kv; kerbN++; kerbPk = std::max(kerbPk, std::fabs(kv));
            }
            vib.Step(c.vel, c.angVel, c.rot, V3{gP.eyeX, gP.eyeY, gP.eyeZ}, DT, false);
            { double fsw[4]; for (int k = 0; k < 4; k++) fsw[k] = c.w[k].fsAvg; vib.StepWheels(fsw, DT, false); }
            AudioFrameFromCar(c, in.throttle, af, DT);
            if (done >= 1 && c.tel.speed > 15) {
                bool kerbNow = c.w[FL].surface == SURF_KERB || c.w[FR].surface == SURF_KERB || c.w[RL].surface == SURF_KERB || c.w[RR].surface == SURF_KERB;
                double age = tr.surf.AgeAt(g.s); int k = kerbNow ? 2 : (age > 0.7 ? 1 : (age < 0.45 ? 0 : -1));
                if (k >= 0 && (k == 2 || (c.tel.speed > 28 && std::fabs(c.tel.latG) < 0.4))) { bvq[k] += af.bodyVib; bvn[k]++; }
            }
            if (c.tel.speed > 28 && std::fabs(c.tel.latG) < 0.4 && done >= 1) {
                double age = tr.surf.AgeAt(g.s); int k = age > 0.7 ? 1 : (age < 0.45 ? 0 : -1);
                if (k >= 0) { vq[k][0] += vib.pitch * vib.pitch; vq[k][1] += vib.heave * vib.heave; vn[k]++; vaq[k][0] += vib.cH.aRms; vaq[k][1] += vib.cP.aRms; bq[k][0] += vib.buzzP * vib.buzzP; bq[k][1] += vib.buzzH * vib.buzzH; }
            }
        }
        if (g.seg >= 0) { vAct[g.seg] = c.tel.speed; vTgt[g.seg] = ap.target; eLat[g.seg] = ap.lineErr; }
        if (done == laps - 1) gs.Tick(c, g.s, DT);
        static int hitsSeen = 0;
        if (c.tel.wallHits != hitsSeen) {
            hitsSeen = c.tel.wallHits;
            if (gTrace == "lap") printf("    wall hit at s=%.0f t=%+.1f, %.0f km/h, normal %.0f km/h, target %.0f km/h\n", g.s, g.t, c.tel.speed * 3.6, c.tel.lastImpact * 3.6, ap.target * 3.6);
        }
        // recovery (as the sim): flipped, stuck or no progress -> back onto the centreline
        stuck = c.tel.speed < 2 && t - lapStart > 8 ? stuck + DT : 0;
        double dsP = std::remainder(g.s - progS, tr.length);
        if (dsP > 15 || dsP < -15) { progS = g.s; progT = t; }
        if (c.Up().y < 0.3 || stuck > 3 || t - progT > 8) {
            V3 fw; V3 p = tr.At(g.s, 0, &fw); c.Reset(p, std::atan2(fw.x, fw.z)); resets++; progT = t; stuck = 0; // (as the sim: the stuck timer restarts after a recovery)
        }
        if (lastS >= 0) {
            if (g.s > tr.length * 0.45 && g.s < tr.length * 0.55) halfway = true;
            if (lastS > tr.length - 60 && g.s < 60) {
                if (halfway) {
                    double lap = t - lapStart; times.push_back(lap); done++;
                    printf("  lap %d: %d:%06.3f  wall hits %d  resets %d  tyres surf/core/carcass FL %.0f/%.0f/%.0f RR %.0f/%.0f/%.0f C, %.2f/%.2f bar, grip x%.3f/%.3f\n",
                           done, (int)(lap / 60), lap - 60 * (int)(lap / 60), c.tel.wallHits - wallsAtLap, resets,
                           c.w[FL].tempSurf, c.w[FL].tempCore, c.w[FL].tempCarcass, c.w[RR].tempSurf, c.w[RR].tempCore, c.w[RR].tempCarcass,
                           c.w[FL].pressure, c.w[RR].pressure, c.w[FL].gripT, c.w[RR].gripT);
                    wallsAtLap = c.tel.wallHits;
                    if (done > 1 && (best == 0 || lap < best)) best = lap;
                }
                lapStart = t; halfway = false;
            }
        }
        lastS = g.s;
    }
    printf("[lap %s] best flying lap %d:%06.3f (real GT3 2:01-2:05), predicted %.2f s at the autopilot margin, %.2f s at full grip, air %.2f kg/m3, wall hits %d, resets %d, physics %.3f ms/tick\n",
           trackName.c_str(), (int)(best / 60), best - 60 * (int)(best / 60), ap.predictedLap, ap.predictedFullLap, c.AirDensity(), c.tel.wallHits, resets, cost / (t / DT) * 1000);
    gs.Print();
    if (gTrace == "lap") ap.DumpProfile("lap_profile.csv");
    if (gTrace == "lapv") { FILE* q = fopen("lap_trace.csv", "w"); if (q) { for (size_t i = 0; i < vAct.size(); i++) fprintf(q, "%.1f,%.2f,%.2f,%.3f\n", tr.pts[i].s, vAct[i], vTgt[i], eLat[i]); fclose(q); } ap.DumpProfile("lap_profile.csv"); }
    if (rn[0] > 0 && rn[1] > 0) {
        double sm = std::sqrt(rq[0] / rn[0]), old = std::sqrt(rq[1] / rn[1]), hfFrac = allE > 0 ? std::sqrt(hfE / allE) : 0;
        bool ok = old > 0.05 && old < 1.5 && old > sm && hfFrac < 0.2;
        printf("[road texture FFB] rim torque > 8 Hz RMS: smooth sections %.3f Nm, old Mountain surface %.3f Nm; > 400 Hz residue %.1f%% -> %s\n",
               sm, old, hfFrac * 100, ok ? "PASS (noticeable, not noisy)" : "CHECK");
        // effect layers: normalised units (1 = refNm of steering torque before gain); "eq. Nm" = x refNm, the
        // same scale as the steering torque above; "rim Nm" = at the default gain on a 9 Nm base (MOZA R9)
        double tS = std::sqrt(fxq[0] / rn[0]), tO = std::sqrt(fxq[1] / rn[1]), kR = kerbN > 0 ? std::sqrt(kerbQ / kerbN) : 0;
        double rim = fs.gain * 9.0, hf2 = fxAll > 0 ? std::sqrt(fxHf / fxAll) : 0;
        bool ok2 = tS > 0.02 && tO > 1.4 * tS && tO < 0.2 && kR > tO && maxOut <= fs.masterLimit + 1e-9 && maxSlew <= 0.05 + 1e-9 && hf2 < 0.10;
        printf("[ffb road texture layer] RMS smooth %.3f (%.2f eq. Nm, %.2f Nm at the rim), Mountain %.3f (%.2f eq. Nm, %.2f rim Nm), on kerbs %.3f (peak %.2f); "
               "out max %.2f (limit %.2f), max step %.3f/ms (slew 0.05), layers > 400 Hz %.1f%% -> %s\n",
               tS, tS * fs.refNm, tS * rim, tO, tO * fs.refNm, tO * rim, kR, kerbPk, maxOut, fs.masterLimit, maxSlew, hf2 * 100,
               ok2 ? "PASS (alive, busier on the old surface, within limits, no aliasing)" : "CHECK");
        if (vn[0] > 0 && vn[1] > 0) {
            double pS = std::sqrt(vq[0][0] / vn[0]), pO = std::sqrt(vq[1][0] / vn[1]), hS = std::sqrt(vq[0][1] / vn[0]), hO = std::sqrt(vq[1][1] / vn[1]);
            double bPS = std::sqrt(bq[0][0] / vn[0]), bPO = std::sqrt(bq[1][0] / vn[1]), bHS = std::sqrt(bq[0][1] / vn[0]), bHO = std::sqrt(bq[1][1] / vn[1]);
            printf("[camera buzz] structure-borne (15-45 Hz wheel forces) RMS: smooth %.4f deg / %.3f mm, Mountain %.4f deg / %.3f mm; audio body rumble source %.3f / %.3f m/s2, on kerbs %.3f\n",
                   bPS, bHS * 1000, bPO, bHO * 1000, bvn[0] ? bvq[0] / bvn[0] : 0.0, bvn[1] ? bvq[1] / bvn[1] : 0.0, bvn[2] ? bvq[2] / bvn[2] : 0.0);
            // (the view shows the heave; the nod is low-passed at 5 Hz for the view, camera_motion.h)
            bool ok3 = pS + bPS > 0.002 && pO + bPO > pS + bPS && hO + bHO > 1.2 * (hS + bHS);
            printf("[camera vibration] seat accel (4-25 Hz) RMS vertical %.2f / %.2f m/s2, pitch %.1f / %.1f rad/s2; head nod / heave RMS at speed: smooth %.4f deg / %.3f mm, Mountain %.4f deg / %.3f mm -> %s\n",
                   std::sqrt(vaq[0][0] / vn[0]), std::sqrt(vaq[1][0] / vn[1]), std::sqrt(vaq[0][1] / vn[0]), std::sqrt(vaq[1][1] / vn[1]),
                   pS, hS * 1000, pO, hO * 1000, ok3 ? "PASS (living buzz, Mountain busier)" : "CHECK");
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Camera motion (the view as main.cpp composes it, src/sim/camera_motion.h): high-frequency content of the
// view's rotation and translation over an autopilot lap of Bathurst, in corners and over kerbs. HF = a
// 4th-order Butterworth high-pass at 8 Hz of the camera's world orientation (integrated body-frame angle
// increments, pitch / yaw / roll) and of the eye position. Rotational jitter is what is uncomfortable on
// triple screens (the whole 150+ degree image shakes); a little translational buzz reads as the road.
// ---------------------------------------------------------------------------------------------
struct HfBiquad {   // RBJ high-pass, direct form I
    double b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, x1 = 0, x2 = 0, y1 = 0, y2 = 0;
    void Set(double f, double fs, double Q) {
        const double w = 2 * kPi * f / fs, cw = std::cos(w), al = std::sin(w) / (2 * Q), a0 = 1 + al;
        b0 = (1 + cw) / 2 / a0; b1 = -(1 + cw) / a0; b2 = (1 + cw) / 2 / a0; a1 = -2 * cw / a0; a2 = (1 - al) / a0;
    }
    double Tick(double x) { double y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2; x2 = x1; x1 = x; y2 = y1; y1 = y; return y; }
};
struct Hp8 {        // 4th-order Butterworth HP (Q 0.541, 1.307)
    HfBiquad a, b; bool init = false;
    double Tick(double x) { if (!init) { a.Set(8.0, 1000, 0.5412); b.Set(8.0, 1000, 1.3066); init = true; } return b.Tick(a.Tick(x)); }
};
struct CamTrack {   // follows one camera variant: HF angle (deg) and HF position (mm) per tick
    Hp8 r[3], p[3]; Quat prevQ; bool have = false; double ang[3] = {}, origin[3] = {};
    double rotDeg = 0, posMm = 0, rotV[3] = {};
    void Tick(const Quat& q, const V3& eye) {
        if (!have) { prevQ = q; have = true; origin[0] = eye.x; origin[1] = eye.y; origin[2] = eye.z; }
        Quat d = prevQ.Conj() * q; prevQ = q;
        const double sg = d.w < 0 ? -2.0 : 2.0;
        ang[0] += sg * d.x; ang[1] += sg * d.y; ang[2] += sg * d.z;
        double s2 = 0, t2 = 0; const double e[3] = {eye.x - origin[0], eye.y - origin[1], eye.z - origin[2]};
        for (int k = 0; k < 3; k++) { rotV[k] = r[k].Tick(ang[k]) / kDeg; s2 += rotV[k] * rotV[k]; double y = p[k].Tick(e[k]) * 1000; t2 += y * y; }
        rotDeg = std::sqrt(s2); posMm = std::sqrt(t2);
    }
};
struct CamAcc {     // RMS + peak over a window class
    double r2 = 0, p2 = 0, rPk = 0, pPk = 0; long n = 0;
    void Add(const CamTrack& t) { r2 += t.rotDeg * t.rotDeg; p2 += t.posMm * t.posMm; rPk = std::max(rPk, t.rotDeg); pPk = std::max(pPk, t.posMm); n++; }
    double Rr() const { return n ? std::sqrt(r2 / n) : 0; }
    double Pr() const { return n ? std::sqrt(p2 / n) : 0; }
};
struct CamHfResult { double cornerRot = 0, cornerPos = 0, kerbRot = 0, kerbRotPk = 0, kerbPos = 0; };

// variants: 0 = full (default settings), 1 = rigid (physics only), 2 = body visibility only, 3 = head only, 4 = vibration only
static CamHfResult TestCameraMotion(bool print) {
    static Track tr; std::string err;
    if (tr.pts.empty() && !LoadTrack(DataDir() + "tracks\\bathurst\\", tr, err)) { printf("[camera] %s\n", err.c_str()); return {}; }
    Car c; c.Init(gP, &tr); c.Reset(tr.startPos, tr.startYaw);
    Autopilot ap; ap.Build(tr, c);
    HeadMotion head; ChassisVib vib; BodyAttitude body; GazeStab stab;
    const double trkAvg = 0.5 * (gP.front.track + gP.rear.track);
    CamMotionSettings set[5];
    set[1].rigid = true;
    set[2].headMotion = 0; set[2].camShake = 0;
    set[3].bodyMotion = 1; set[3].camShake = 0;
    set[4].bodyMotion = 1; set[4].headMotion = 0;
    const V3 eyeC{gP.eyeX, gP.eyeY, gP.eyeZ};
    const V3 eyeL{gP.eyeX, gP.eyeY - 0.136, gP.eyeZ - 0.01};
    CamTrack trk[5];
    // windows: 0 Hell Corner, 1 Forrest's Elbow, 2 the Chase, 3 all corners (|lat| > 1.2 g), 4 kerbs (any wheel, + 0.3 s)
    CamAcc acc[5][5];
    const double win[3][2] = {{330, 480}, {3870, 3990}, {5480, 5700}};
    double t = 0, lastS = -1, latLp = 0, kerbHold = 0; bool halfway = false; int done = 0;
    // spectrum of the full camera's HF rotation in the corners (which frequencies make the jitter)
    const int nF = 14; double fq[nF], re[nF] = {}, im[nF] = {}; long nSpec = 0;
    for (int k = 0; k < nF; k++) fq[k] = 8.0 + 4.0 * k;
    while (done < 2 && t < 400) {
        CarInput in = ap.Drive(c, CarInput{});
        c.Step(in, DT); t += DT;
        GroundHit g = tr.Query(c.pos.x, c.pos.z, c.w[0].hint);
        head.Step(c.vel, c.angVel, c.rot, eyeC, DT, false);
        vib.Step(c.vel, c.angVel, c.rot, eyeC, DT, false);
        { double fsw[4]; for (int k = 0; k < 4; k++) fsw[k] = c.w[k].fsAvg; vib.StepWheels(fsw, DT, false); }
        { double trv[4]; for (int k = 0; k < 4; k++) trv[k] = c.w[k].travel; body.Step(trv, trkAvg, gP.wheelbase, DT); }
        stab.Step(c.angVel, c.rot, DT, false);
        CamMotionIn ci; ci.pos = c.pos; ci.rot = c.rot; ci.bodyRoll = body.roll; ci.bodyPitch = body.pitch; ci.stabPitch = stab.pitch; ci.stabRoll = stab.roll;
        ci.headD = head.d; ci.vibPitch = vib.pitchLf; ci.vibRoll = vib.rollLf; ci.vibHeave = vib.heave + vib.buzzH;
        for (int v = 0; v < 5; v++) {
            CamMotionOut o = ComposeCameraMotion(ci, set[v], gP);
            trk[v].Tick(o.headRot, o.pos + o.rot.Rot(eyeL + o.hm));
        }
        latLp += (c.tel.latG - latLp) * 0.02;
        bool kerb = false; for (int k = 0; k < 4; k++) kerb |= c.w[k].surface == SURF_KERB;
        kerbHold = kerb ? 0.3 : std::max(0.0, kerbHold - DT);
        if (done == 1) {
            bool inW[5] = {false, false, false, std::fabs(latLp) > 1.2, kerbHold > 0};
            for (int w = 0; w < 3; w++) inW[w] = g.s > win[w][0] && g.s < win[w][1];
            for (int w = 0; w < 5; w++) if (inW[w]) for (int v = 0; v < 5; v++) acc[w][v].Add(trk[v]);
            if (gTrace == "camcsv" && g.s > 3700 && g.s < 4000) {
                static FILE* q = fopen("cam_trace.csv", "w");
                const V3 wb = c.rot.InvRot(c.angVel);
                if (q) fprintf(q, "%.3f,%.1f,%.2f,%.3f,%.4f,%.4f,%.4f,%.1f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.5f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%.4f,%d%d%d%d,%.3f,%.3f\n",
                              t, g.s, c.tel.speed * 3.6, c.tel.latG, wb.x, wb.y, wb.z, c.w[0].fz, c.w[1].fz, c.w[2].fz, c.w[3].fz,
                              c.w[0].alphaDeg, c.w[1].alphaDeg, c.w[2].alphaDeg, c.w[3].alphaDeg, c.w[0].travel, c.w[1].travel, c.w[2].travel, c.w[3].travel,
                              c.w[0].rho, c.w[1].rho, c.w[2].rho, c.w[3].rho, c.w[0].surface, c.w[1].surface, c.w[2].surface, c.w[3].surface, in.steer, trk[0].rotV[2]);
            }
            if (inW[3] && !inW[4]) {
                nSpec++;
                for (int k = 0; k < nF; k++) { double ph = 2 * kPi * fq[k] * t, x = trk[0].rotV[0] + trk[0].rotV[2]; re[k] += x * std::cos(ph); im[k] += x * std::sin(ph); }
            }
        }
        if (lastS >= 0) {
            if (g.s > tr.length * 0.45 && g.s < tr.length * 0.55) halfway = true;
            if (lastS > tr.length - 60 && g.s < 60) { if (halfway) done++; halfway = false; }
        }
        lastS = g.s;
    }
    CamHfResult res;
    res.cornerRot = acc[3][0].Rr(); res.cornerPos = acc[3][0].Pr(); res.kerbRot = acc[4][0].Rr(); res.kerbRotPk = acc[4][0].rPk; res.kerbPos = acc[4][0].Pr();
    if (print) {
        const char* wn[5] = {"Hell Corner", "Forrest's Elbow", "the Chase", "all corners >1.2 g", "kerbs"};
        const char* vn[5] = {"full", "rigid", "body", "head", "vib"};
        printf("[camera HF > 8 Hz] rotation RMS / peak (deg), translation RMS / peak (mm); variants: full view, rigid (physics only), body visibility only, head only, vibration only\n");
        for (int w = 0; w < 5; w++) {
            printf("  %-19s", wn[w]);
            for (int v = 0; v < 5; v++) printf(" %s %.4f/%.3f deg %.2f/%.1f mm%s", vn[v], acc[w][v].Rr(), acc[w][v].rPk, acc[w][v].Pr(), acc[w][v].pPk, v < 4 ? " |" : "\n");
        }
        printf("  corner rotation spectrum (pitch+roll, rel. amplitude):");
        double mx = 1e-12; for (int k = 0; k < nF; k++) mx = std::max(mx, std::hypot(re[k], im[k]));
        for (int k = 0; k < nF; k++) printf(" %.0fHz:%.2f", fq[k], std::hypot(re[k], im[k]) / mx);
        printf(" (n %ld)\n", nSpec);
    }
    return res;
}

// Bake the minimum-lap-time racing line for this car into data/tracks/<track>/line.csv.
static void BakeLine(const std::string& trackName) {
    static Track tr; std::string err;
    std::string dir = DataDir() + "tracks\\" + trackName + "\\";
    if (!LoadTrack(dir, tr, err)) { printf("[bakeline] %s\n", err.c_str()); return; }
    Car c; c.Init(gP, &tr);
    Autopilot ap; std::vector<double> o, v;
    LARGE_INTEGER f, a, b; QueryPerformanceFrequency(&f); QueryPerformanceCounter(&a);
    double T = ap.Optimise(tr, c, o, v);
    QueryPerformanceCounter(&b);
    bool ok = SaveRacingLine(dir + "line.csv", tr, o, v, T);
    printf("[bakeline %s] predicted %.2f s at full grip, %.1f s to optimise, %s %sline.csv\n", trackName.c_str(), T, double(b.QuadPart - a.QuadPart) / f.QuadPart, ok ? "wrote" : "FAILED to write", dir.c_str());
}

// Keyboard / gamepad fallback, driven headlessly: the autopilot plays a human on a pad. Its wanted steering
// goes through a 120 ms reaction delay and a 1/64 thumb resolution onto a stick (relative to the
// speed-dependent lock the assist allows), the pedals are digital keys (on/off at 50 % / 20 %) through the
// same ramps as the keyboard, gears from the AutoShifter. Everything else (car, track, recovery) as TestLap.
static void TestPadLap(const std::string& trackName, int laps, bool digitalPedals) {
    static Track tr; std::string err;
    if (!LoadTrack(DataDir() + "tracks\\" + trackName + "\\", tr, err)) { printf("[pad lap] %s\n", err.c_str()); return; }
    Car c; c.Init(gP, &tr); c.Reset(tr.startPos, tr.startYaw);
    // the pad / keyboard "human" keeps the pre-M7 driver: 0.69 mu0 margin on the plain minimum-curvature line: 120 ms late, 1/64 stick, on/off keys
    Autopilot ap; ap.marginScale = 0.69 / Autopilot::kMarginLat; ap.minCurvature = true; ap.Build(tr, c);
    DriveAssists as; VirtualSteer vs; AutoShifter sh;
    double t = 0, lapStart = 0, lastS = -1, progS = 0, progT = 0, stuck = 0, thr = 0, brk = 0, best = 0;
    bool halfway = false; int done = 0, resets = 0, wallsAtLap = 0;
    std::vector<double> delay(120, 0.0); size_t di = 0;
    double maxSteerRate = 0, prevSteer = 0;
    while (done < laps && t < 220.0 * laps) {
        CarInput want = ap.Drive(c, CarInput{});
        double lim = VirtualSteer::Limit(c, as.steerSpeedSens);
        double stick = std::round(Clamp(want.steer / std::max(lim, 0.05), -1.0, 1.0) * 64) / 64;
        delay[di] = stick; di = (di + 1) % delay.size();
        double stickNow = delay[di];
        CarInput in;
        in.steer = vs.Update(stickNow, 2, c, as, DT);
        maxSteerRate = std::max(maxSteerRate, std::fabs(in.steer - prevSteer) / DT); prevSteer = in.steer;
        if (digitalPedals) {
            double kT = want.throttle > 0.5 ? 1 : 0, kB = want.brake > 0.2 ? 1 : 0;
            thr += Clamp(kT - thr, -DT * 6, DT * 4); brk += Clamp(kB - brk, -DT * 8, DT * 10);
            in.throttle = thr; in.brake = brk;
        } else { in.throttle = want.throttle; in.brake = want.brake; }
        sh.Update(c, in, DT);
        c.Step(in, DT); t += DT;
        GroundHit g = tr.Query(c.pos.x, c.pos.z, c.w[0].hint);
        stuck = c.tel.speed < 2 && t - lapStart > 8 ? stuck + DT : 0;
        double dsP = std::remainder(g.s - progS, tr.length);
        if (dsP > 15 || dsP < -15) { progS = g.s; progT = t; }
        if (c.Up().y < 0.3 || stuck > 3 || t - progT > 8) {
            printf("    pad reset at s=%.0f v=%.0f km/h gear %d stuck %.1f up %.2f\n", g.s, c.tel.speed * 3.6, c.gear, stuck, c.Up().y);
            V3 fw; V3 p = tr.At(g.s, 0, &fw); c.Reset(p, std::atan2(fw.x, fw.z)); resets++; progT = t; stuck = 0; vs.Reset();
        }
        if (lastS >= 0) {
            if (g.s > tr.length * 0.45 && g.s < tr.length * 0.55) halfway = true;
            if (lastS > tr.length - 60 && g.s < 60) {
                if (halfway) {
                    double lap = t - lapStart; done++;
                    printf("  pad lap %d: %d:%06.3f  wall hits %d  resets %d  gear %d\n", done, (int)(lap / 60), lap - 60 * (int)(lap / 60), c.tel.wallHits - wallsAtLap, resets, c.gear);
                    wallsAtLap = c.tel.wallHits;
                    if (done > 1 && (best == 0 || lap < best)) best = lap;
                }
                lapStart = t; halfway = false;
            }
        }
        lastS = g.s;
    }
    bool pass = done >= laps && resets == 0 && best > 0 && best < 150;
    printf("[pad lap %s, %s pedals] best flying lap %d:%06.3f, wall hits %d, resets %d, max steer rate %.2f lock/s -> %s\n",
           trackName.c_str(), digitalPedals ? "keyboard" : "analog trigger", (int)(best / 60), best - 60 * (int)(best / 60), c.tel.wallHits, resets, maxSteerRate,
           pass ? "PASS" : "CHECK");
}

int main(int argc, char** argv) {
    setvbuf(stdout, nullptr, _IONBF, 0); // progress visible when piped / redirected
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        if (a == "-trace" && i + 1 < argc) gTrace = argv[++i];
        else if (a == "-pedal" && i + 1 < argc) gBrakePedal = atof(argv[++i]);
        else if (a == "-lap" && i + 1 < argc) gLapTrack = argv[++i];
        else if (a == "-laps" && i + 1 < argc) gLaps = atoi(argv[++i]);
        else if (a == "-pad") gPadOnly = true;
        else if (a == "-bakeline" && i + 1 < argc) { gBake = argv[++i]; }
        else gP.Load(a);
    }
    printf("APEXSIM physics test - %s, %.0f kg\n", gP.name.c_str(), gP.mass);
    if (gPadOnly) { TestPadLap(gLapTrack.empty() ? "bathurst" : gLapTrack, 2, false); TestPadLap(gLapTrack.empty() ? "bathurst" : gLapTrack, 2, true); return 0; }
    if (!gBake.empty()) { BakeLine(gBake); return 0; }
    if (gTrace == "layers") { TestFfbLayers(); TestTyreTransient(); return 0; }
    if (!gLapTrack.empty()) { TestLap(gLapTrack, gLaps); return 0; }
    if (gTrace == "camera" || gTrace == "camcsv") { TestCameraMotion(true); return 0; }
    if (gTrace == "turnin2") { TurnIn(220, SteerForG(220, 1.9), 0); return 0; }
    if (gTrace == "turnin") { TestTurnIn(); TestTrailBrake(); TestLiftOff(); TestStepSteer(); TestBalance(); return 0; }
    PrintTyre();
    TestStandstill();
    TestAccel();
    TestBraking();
    TestSkidpad(100);
    TestSkidpad(200);
    TestStepSteer();
    TestBalance();
    TestLiftOff();
    TestWalls();
    printf("--- feel / catchability (M3) ---\n");
    TestPowerOversteer(0);
    TestPowerOversteer(gP.tcLevel);
    TestTrailBrake();
    TestTurnIn();
    TestCrest();
    TestKerbs();
    TestFfb();
    TestFfbCounterSteer();
    TestFfbLayers();
    TestTyreTransient();
    TestThermal();
    printf("--- track surface (M7) ---\n");
    TestSurfaceDeterminism();
    TestSurfaceGrip();
    TestLap("bathurst", 3);
    {   // camera: no rotational jitter. Budget: 0.02 deg RMS above 8 Hz in corners is ~1 px on a 7680 px triple
        // (~45 px/deg) and about what the rigid chassis itself carries; the old view measured 0.124 deg
        // (peaks 0.58). Kerbs: 0.04 deg RMS / 0.10 deg peak (old 0.12 / 0.35).
        CamHfResult r = TestCameraMotion(true);
        bool ok = r.cornerRot > 0 && r.cornerRot < 0.02 && r.kerbRot < 0.04 && r.kerbRotPk < 0.10 && r.cornerPos < 1.0;
        printf("[camera HF] corners %.4f deg RMS (limit 0.02), %.2f mm; kerbs %.4f deg RMS / %.3f peak (limits 0.04 / 0.10), %.2f mm -> %s\n",
               r.cornerRot, r.cornerPos, r.kerbRot, r.kerbRotPk, r.kerbPos, ok ? "PASS (smooth view: low-frequency rotation only)" : "FAIL");
    }
    printf("--- keyboard / gamepad fallback (M5) ---\n");
    TestPadLap("bathurst", 2, false);
    TestPadLap("bathurst", 2, true);
    return 0;
}
