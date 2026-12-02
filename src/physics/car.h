#pragma once
#include "car_params.h"
#include "tyre.h"
#include "../track/track.h"

struct CarInput {
    double steer = 0;     // -1..1 (fraction of half the car's lock-to-lock rotation, + = right)
    double throttle = 0;  // 0..1
    double brake = 0;     // 0..1
    double clutch = 0;    // 0..1 (1 = pedal fully pressed / disengaged)
    bool shiftUp = false, shiftDown = false; // edge-triggered (one step = one shift)
};

enum { FL = 0, FR = 1, RL = 2, RR = 3 };

struct Wheel {
    // fixed
    V3 hp;              // body-frame wheel centre at zero travel
    int side = 1;       // -1 left, +1 right
    bool front = true;
    // suspension
    double travel = 0, travelVel = 0, vUp = 0, suspForce = 0;
    // rotation / tyre
    double omega = 0, spin = 0, deflX = 0, deflY = 0;
    double steer = 0;            // road-wheel steer angle (rad, + = right), incl. toe
    double camberG = 0;          // deg to the ground
    double fz = 0, fx = 0, fy = 0, mz = 0, rho = 0, kappa = 0, alphaDeg = 0, mu = 0;
    double slipSpeed = 0;        // contact-patch sliding speed (m/s) for audio/FFB
    double brakeTq = 0, absMul = 1, roadTq = 0, absPrevSlip = 0;
    // tyre thermal model (3 nodes, deg C) + pressure (bar, follows the carcass/air temperature)
    double tempSurf = 35, tempCore = 35, tempCarcass = 35, pressure = 1.40, gripT = 1.0;
    double heatAcc = 0;          // sliding friction energy this tick (J), from the substeps
    int surface = SURF_ASPHALT, hint = -1;
    // surface map at the contact (asphalt only): grip multiplier applied, road type, roughness 0.5..1.8,
    // transverse-joint crossings (audio thump), depth 0..1 of the last joint
    double gripMul = 1, roadRough = 1, seamDepth = 0; int roadType = 0, seamHits = 0; bool onSeam = false;
    double pen = 0;
    bool contact = false;
    // transient tyre state: relaxation-length scale from the last tyre evaluation (1 = parameter value), the
    // lengths the deflection states were last integrated with, carcass stiffness factor (thermal model)
    double relax = 1, sigX = 0, sigY = 0, stiff = 1;
    // tyre envelope over bumps: longitudinal slope of the road under the contact patch (micro-bumps, joints,
    // kerb ridges and edges, beyond the smooth track normal) and the force it produces at the hub (N, + fwd)
    double slopeX = 0, fxBump = 0, stopF = 0;
    // tick averages of the 4 kHz substeps (the 1 kHz FFB / camera / audio read these: no aliasing)
    double penAvg = 0, fzAvg = 0, fsAvg = 0, penAcc = 0, fzAcc = 0, fsAcc = 0;
};

struct CarTelemetry {
    double speed = 0;          // m/s
    double rpm = 0;
    int gear = 0;              // -1 R, 0 N, 1..6
    double throttle = 0, brake = 0, clutch = 0, steer = 0;
    double latG = 0, longG = 0, vertG = 0;
    double steerTorqueNm = 0;  // at the steering wheel (+ = pushes the wheel right)
    double rackMoment = 0;     // Nm about the kingpins (sum)
    double downforceF = 0, downforceR = 0, drag = 0;
    double tcCut = 0;          // 0..1 how much torque TC is removing
    bool absActive = false, tcActive = false, limiter = false;
    double engineTorque = 0, wheelTorque = 0;
    double boost = 0;          // turbo boost 0..1 (spools with throttle and rpm)
    double thrEff = 0;         // throttle the engine actually gets (after TC cut, limiter, shift cut / blip)
    bool shifting = false, shiftingUp = false; // inside a sequential shift (ignition cut on up, blip on down)
    int gearChanges = 0;       // completed gear changes since start (audio clunk trigger)
    int wallHits = 0;          // wall impacts since reset (normal speed > 1 m/s)
    double lastImpact = 0;     // m/s normal speed of the last impact
    bool wallContact = false;  // touching a wall this tick
};

class Car {
public:
    void Init(const CarParams& p, const Track* track);
    void Reset(const V3& pos, double yaw);       // places car on the ground at rest
    void Step(const CarInput& in, double dt);    // dt = one physics tick (runs substeps)
    void SetAssists(int abs, int tc) { p_.absLevel = abs; p_.tcLevel = tc; }
    void SetTyreTemps(double c);                 // all tyre nodes to c (Init: 35 C, i.e. cold-ish)

    const CarParams& Params() const { return p_; }
    // air density at the venue (track.ini air_density, else the car's sea-level default)
    double AirDensity() const { return track_ && track_->airDensity > 0 ? track_->airDensity : p_.airDensity; }
    // engine output vs sea level: the turbos' wastegates hold most of the boost at altitude
    double PowerDensityFactor() const { return 1 - (1 - p_.turboAltitudeComp) * (1 - AirDensity() / 1.20); }
    CarParams& MutParams() { return p_; }        // live tuning (call ReInit after)
    void ReInit();                               // re-derive tyre curves/statics after param edits

    // state
    V3 pos, vel, angVel;   // world (CoG); angVel in world frame
    Quat rot;              // body -> world
    Wheel w[4];
    CarTelemetry tel;
    double engineOmega = 0;
    int gear = 1;
    double steerWheelDeg = 0;

    V3 Fwd() const { return rot.Rot({0, 0, 1}); }
    V3 Up() const { return rot.Rot({0, 1, 0}); }
    V3 Right() const { return rot.Rot({1, 0, 0}); }

private:
    void Substep(const CarInput& in, double h);
    void WallCollide(double h);
    void Thermal(double dt);
    double EngineTorque(double omega, double throttle) const;
    void Shifts(const CarInput& in);

    CarParams p_;
    const Track* track_ = nullptr;
    TyreModel tyreF_, tyreR_;
    double sprungMass_ = 0, staticLoad_[4] = {};
    // drivetrain state
    double brakeP_ = 0;
    double boost_ = 0, tcCut_ = 0, shiftTimer_ = 0, clutchRamp_ = 1, lastDriveTq_ = 0;
    int pendingGear_ = 1; bool shiftIsUp_ = true;
    bool prevUp_ = false, prevDown_ = false;
    V3 prevVel_; bool havePrev_ = false;
    double wallHitLatch_ = 0;
};
