#pragma once
// Car definition. Defaults = 2026 BMW M4 GT3 EVO: public figures where known (dimensions, tyre sizes,
// engine layout, gearbox) and GT3 class-typical estimates for everything else.
// All overridable from data/cars/<car>/car.ini.
#include <string>

struct TyreParams {
    double radius = 0.34;          // m (unloaded)
    double width = 0.30;           // m
    double mu0 = 1.76;             // peak friction coefficient at reference load
    double fz0 = 3500;             // N reference load
    double loadSens = 0.17;        // mu drop per unit of (Fz/Fz0 - 1): slicks lose ~15 % from 3.5 to 6.5 kN
    double muXScale = 1.00;        // longitudinal peak vs lateral (GT3 braking ~= cornering g at speed)
    double peakSlipAngleDeg = 7.0; // lateral peak
    double peakSlipRatio = 0.09;   // longitudinal peak
    double shapeC = 1.45;          // Magic-Formula C (sets sliding friction ~= sin(C*pi/2) of peak)
    double shapeE = -0.5;          // curvature: <0 = more linear build-up, broad plateau after peak
    double relaxLat = 0.35;        // m, lateral relaxation length
    double relaxLong = 0.15;       // m, longitudinal relaxation length
    double vertK = 320000;         // N/m, carcass vertical stiffness
    double vertC = 1500;           // Ns/m
    double rollRes = 0.012;        // rolling resistance coefficient
    double pneuTrail = 0.020;      // m, pneumatic trail at zero slip (vs 0.04 mechanical: rim goes ~20 % light at the limit)
    double inertia = 1.25;         // kg m^2 (wheel + tyre + disc + hub)
    double optTemp = 85;           // deg C, centre of the grip window
    double tempWindow = 35;        // deg C either side of optTemp until the (small) full grip loss
    double tempGripLoss = 0.04;    // grip lost at/beyond the edge of the window (mild on purpose)
    double coldPressure = 1.40;    // bar, set cold (ambient); ~1.9 bar hot
    double optPressure = 1.90;     // bar hot target; +-0.3 bar costs ~1.5 %
    // transient / shape refinements
    double peakSlipLoadExp = 0.10; // peak slip angle ~ (Fz/Fz0)^exp (C_alpha grows less than linearly with load)
    double relaxMinFrac = 0.40;    // relaxation length once sliding vs at small slip (follows C_alpha / k_y)
    double relaxLoadExp = 0.5;     // relaxation length ~ (Fz/Fz0)^exp
    double camberStiff = 0.07;     // camber thrust as equivalent slip: C_gamma / C_alpha (slicks: small)
    double trailLoadExp = 0.5;     // pneumatic trail ~ contact patch length ~ (Fz/Fz0)^exp
    double trailFadeExp = 2.0;     // trail ~ 1 - rho^exp: lower = the rim goes light earlier before the peak
    double envelopeHalf = 0.07;    // m, half the contact patch length: the tyre envelope over bumps / ridges
};

struct AxleParams {
    double track = 1.70;          // m (contact patch centres)
    double unsprungMass = 45;     // kg per corner
    double springRate = 180000;   // N/m wheel rate
    // GT3 dampers hold the aero platform: low-speed ~0.5 (bump) / ~0.8 (rebound) of critical per corner,
    // high-speed slopes ~0.25 / 0.45 (soft enough in bump to ride kerbs). Softer values let the car
    // pogo in pitch under ABS braking (load swinging +-15 % at 3 Hz).
    double bumpSlow = 7000, bumpFast = 3500;        // Ns/m below / above knee
    double reboundSlow = 12000, reboundFast = 6500; // Ns/m
    double damperKnee = 0.10;     // m/s
    double arbRate = 120000;      // N/m (wheel-rate equivalent, applied to travel difference)
    double bumpStopGap = 0.035;   // m of bump travel before bump stop
    double bumpStopRate = 900000; // N/m (progressive)
    double droopTravel = 0.08;    // m of rebound travel available
    double rollCentre = 0.05;     // m above ground
    double antiTan = 0.055;       // side-view link angle (tan): front ~25 % anti-dive, rear ~35 % anti-squat
    double staticCamberDeg = -3.5;
    double camberGainDegPerM = -25; // camber change per m of bump travel
    double toeDeg = 0.0;          // + = toe-in
    // Nm per wheel at 100% pedal and a 50 % balance bar, i.e. the caliper / disc torque per unit line pressure.
    // Front 6-piston on 390 mm discs vs rear 4-piston on 380 mm (M4 GT3 EVO): front 5000 / rear 3550, so the
    // driver's 57 % balance bar (a pressure split, as in the car) gives ~65 % of the brake TORQUE at the front.
    // Before, 4500 / 4500 made 57 % a torque split: the rear got 43 % while it carries only ~30-38 % of the
    // load under 1.3-2 g of braking, so any brake held into a corner locked up the rear's lateral grip first
    // (physics_test turn-in: trail braking at 150 km/h spun the car, body slip 31 deg). Total torque per unit
    // pedal is unchanged (~36 m/s^2), so pedal feel and the ABS are as before.
    double brakeMaxTorque = 5000;
    TyreParams tyre;
};

struct CarParams {
    std::string name = "BMW M4 GT3 EVO (2026)";
    // ---- chassis ----
    double mass = 1420;           // kg incl. driver + ~55 L fuel
    double wheelbase = 2.917;     // m (public)
    double frontWeight = 0.475;   // static front weight fraction
    double cogHeight = 0.43;      // m above ground
    // kg m^2. Yaw: 2700 = a dynamic index Iz / (m a b) of ~0.9, typical of a long (5.02 m) front-mid-engined GT
    // car with the fuel cell ahead of the rear axle and the wing / diffuser / splitter at the ends (2300 was 0.76,
    // a nervous mid-engine figure).
    double inertiaPitch = 2100, inertiaYaw = 2700, inertiaRoll = 520;
    AxleParams front, rear;
    // ---- aero ----
    // GT3 aero: L/D ~3.2 with cdA 1.12 -> ~680 kg downforce at 200 km/h (sea level), ~620 kg at
    // Bathurst's 1.10 kg/m^3. 3.2 was the low end of the class.
    double clA = 3.6;             // downforce coefficient * area (m^2)
    double aeroBalance = 0.44;    // fraction of downforce on front axle
    double cdA = 1.12;            // drag coefficient * area (m^2)
    double airDensity = 1.20;     // kg/m^3 sea-level default; a track overrides it (track.ini air_density)
    double rideHeightSens = 4.0;  // downforce gain per m of lower ride height (relative)
    // ---- steering ----
    double steerRatio = 11.0;     // steering wheel deg per road-wheel deg
    double wheelRotation = 400;   // lock-to-lock steering wheel rotation (deg)
    double casterDeg = 7.0;
    double mechTrail = 0.040;     // m (from caster)
    double scrubRadius = 0.010;   // m
    double hubLever = 0.065;      // m, kingpin offset at hub height: bump / kerb-edge impact forces act at the hub
    double kpiJacking = 0.020;    // m/rad: self-centering from KPI/caster with load
    double powerAssist = 0.65;    // fraction of rack torque removed by power steering
    double ackermann = 0.10;      // 0 = parallel, 1 = full Ackermann
    // ---- engine (P58 3.0 twin-turbo I6, BoP ~550 hp) ----
    double idleRpm = 1500, limiterRpm = 7400, shiftRpm = 7200;
    double engineInertia = 0.16;  // kg m^2 (crank + flywheel + clutch)
    double turboLag = 0.12;       // s
    double turboShare = 0.30;     // fraction of torque that depends on boost
    double turboAltitudeComp = 0.8; // fraction of the air-density loss the turbos make up (0 = NA engine)
    double engineBrakeNm = 70;    // Nm at limiter, closed throttle
    double powerScale = 1.0;      // BoP knob
    // torque curve: rpm -> Nm (full throttle)
    static constexpr int kCurveN = 9;
    double curveRpm[kCurveN] = {1000, 2000, 3000, 4000, 5000, 6000, 6500, 7000, 7500};
    double curveNm[kCurveN]  = { 300,  470,  600,  660,  665,  640,  610,  560,  500};
    // ---- drivetrain (Xtrac 6-speed sequential) ----
    double finalDrive = 3.00;
    static constexpr int kGears = 6;
    double gear[kGears] = {3.03, 2.28, 1.82, 1.52, 1.30, 1.12};
    double reverseGear = 3.0;
    double drivelineEff = 0.92;
    double clutchMaxTorque = 1100; // Nm
    double shiftTime = 0.050;      // s ignition cut / gear change
    double lsdPreload = 60;        // Nm
    double lsdPowerRamp = 0.35;    // locking torque per Nm input (power side)
    double lsdCoastRamp = 0.50;    // (coast side)
    // ---- brakes / assists ----
    double brakeBias = 0.57;       // front fraction
    int absLevel = 4;              // 0 = off, 1..12 (higher = more intervention)
    int tcLevel = 4;               // 0 = off, 1..12
    // ---- driver eye point relative to CoG (body frame) ----
    double eyeX = -0.37, eyeY = 0.58, eyeZ = -0.30;

    CarParams() {
        // rear axle differs from the front defaults
        rear.track = 1.66; rear.unsprungMass = 50; rear.springRate = 170000;
        rear.bumpSlow = 7200; rear.bumpFast = 3600; rear.reboundSlow = 12500; rear.reboundFast = 6800;
        rear.arbRate = 60000; rear.rollCentre = 0.10; rear.antiTan = 0.050; rear.staticCamberDeg = -2.8; rear.camberGainDegPerM = -20;
        rear.toeDeg = 0.20; rear.brakeMaxTorque = 3550;   // rear toe-in 0.2 deg per wheel (GT3 stability setting)
        rear.tyre.radius = 0.355; rear.tyre.width = 0.31; rear.tyre.inertia = 1.4;
        // The rear slick is the bigger tyre (Michelin 31/71-18 vs 30/68-18; Pirelli 325/705 vs 325/680 on a 13" vs
        // 12.5" rim): a longer, wider contact patch and more air volume. It is rated for more load (reference
        // load 3800 vs 3500 N, so the heavier, aero-loaded rear loses less friction to load sensitivity) and
        // its carcass is a little stiffer laterally (peak slip angle 6.8 vs 7.0 deg). Before, both axles had the
        // front tyre: the rear ran 83-87 % of the front's slip angle on turn-in, now ~75-80 %.
        rear.tyre.fz0 = 3800; rear.tyre.peakSlipAngleDeg = 6.8;
        front.toeDeg = -0.05;
    }
    void Load(const std::string& iniPath);  // missing keys keep defaults
    void Save(const std::string& iniPath) const;
    double FrontAxleZ() const { return wheelbase * (1 - frontWeight); } // CoG -> front axle
    double RearAxleZ() const { return -wheelbase * frontWeight; }
};
