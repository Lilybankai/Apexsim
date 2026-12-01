// Headless physics validation: runs scripted manoeuvres on an infinite flat asphalt plane and prints
// results against GT3 targets. Usage: physics_test.exe [car.ini]
#include <cstdio>
#include <cmath>
#include <string>
#include "../src/physics/car.h"

static const double DT = 0.001;
static CarParams gP;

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

static Car NewCar() { Car c; c.Init(gP, nullptr); c.Reset({0, 0, 0}, 0); return c; }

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
    double peak = 0, dist = 0, t = 0; double v0 = Driver::Kmh(c);
    int absTicks = 0, ticks = 0;
    double g150 = 0, g80 = 0;
    while (Driver::Kmh(c) > 1 && t < 15) {
        in.steer = Clamp(-c.angVel.y * 0.5, -0.1, 0.1);
        AutoShift(c, in);
        c.Step(in, DT); t += DT; dist += Dot(c.vel, c.Fwd()) * DT;
        double v = Driver::Kmh(c);
        peak = std::max(peak, -c.tel.longG);
        if (v < 150 && g150 == 0) g150 = -c.tel.longG;
        if (v < 80 && g80 == 0) g80 = -c.tel.longG;
        absTicks += c.tel.absActive; ticks++;
    }
    printf("[braking %.0f-0, ABS %d] peak %.2f g (target 1.9-2.2), at 150 %.2f g, at 80 %.2f g, distance %.1f m, ABS active %.0f%% -> %s\n",
           v0, gP.absLevel, peak, g150, g80, dist, 100.0 * absTicks / std::max(1, ticks), (peak > 1.8 && peak < 2.4) ? "PASS" : "CHECK");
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

int main(int argc, char** argv) {
    if (argc > 1) gP.Load(argv[1]);
    printf("APEXSIM physics test - %s, %.0f kg\n", gP.name.c_str(), gP.mass);
    PrintTyre();
    TestStandstill();
    TestAccel();
    TestBraking();
    TestSkidpad(100);
    TestSkidpad(200);
    TestStepSteer();
    TestLiftOff();
    return 0;
}
