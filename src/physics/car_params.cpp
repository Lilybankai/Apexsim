#include "car_params.h"
#include "../core/ini.h"

static void BindTyre(Ini& ini, const std::string& s, TyreParams& t, bool load) {
    ini.Bind(s, "radius", t.radius, load); ini.Bind(s, "width", t.width, load);
    ini.Bind(s, "mu0", t.mu0, load); ini.Bind(s, "fz0", t.fz0, load); ini.Bind(s, "loadSens", t.loadSens, load);
    ini.Bind(s, "muXScale", t.muXScale, load);
    ini.Bind(s, "peakSlipAngleDeg", t.peakSlipAngleDeg, load); ini.Bind(s, "peakSlipRatio", t.peakSlipRatio, load);
    ini.Bind(s, "shapeC", t.shapeC, load); ini.Bind(s, "shapeE", t.shapeE, load);
    ini.Bind(s, "relaxLat", t.relaxLat, load); ini.Bind(s, "relaxLong", t.relaxLong, load);
    ini.Bind(s, "vertK", t.vertK, load); ini.Bind(s, "vertC", t.vertC, load);
    ini.Bind(s, "rollRes", t.rollRes, load); ini.Bind(s, "pneuTrail", t.pneuTrail, load);
    ini.Bind(s, "inertia", t.inertia, load); ini.Bind(s, "optTemp", t.optTemp, load);
    ini.Bind(s, "tempWindow", t.tempWindow, load); ini.Bind(s, "tempGripLoss", t.tempGripLoss, load);
    ini.Bind(s, "coldPressure", t.coldPressure, load); ini.Bind(s, "optPressure", t.optPressure, load);
    ini.Bind(s, "peakSlipLoadExp", t.peakSlipLoadExp, load); ini.Bind(s, "relaxMinFrac", t.relaxMinFrac, load);
    ini.Bind(s, "relaxLoadExp", t.relaxLoadExp, load); ini.Bind(s, "camberStiff", t.camberStiff, load);
    ini.Bind(s, "envelopeHalf", t.envelopeHalf, load);
    ini.Bind(s, "trailLoadExp", t.trailLoadExp, load); ini.Bind(s, "trailFadeExp", t.trailFadeExp, load);
}
static void BindAxle(Ini& ini, const std::string& s, AxleParams& a, bool load) {
    ini.Bind(s, "track", a.track, load); ini.Bind(s, "unsprungMass", a.unsprungMass, load);
    ini.Bind(s, "springRate", a.springRate, load);
    ini.Bind(s, "bumpSlow", a.bumpSlow, load); ini.Bind(s, "bumpFast", a.bumpFast, load);
    ini.Bind(s, "reboundSlow", a.reboundSlow, load); ini.Bind(s, "reboundFast", a.reboundFast, load);
    ini.Bind(s, "damperKnee", a.damperKnee, load); ini.Bind(s, "arbRate", a.arbRate, load);
    ini.Bind(s, "bumpStopGap", a.bumpStopGap, load); ini.Bind(s, "bumpStopRate", a.bumpStopRate, load);
    ini.Bind(s, "droopTravel", a.droopTravel, load); ini.Bind(s, "rollCentre", a.rollCentre, load); ini.Bind(s, "antiTan", a.antiTan, load);
    ini.Bind(s, "staticCamberDeg", a.staticCamberDeg, load); ini.Bind(s, "camberGainDegPerM", a.camberGainDegPerM, load);
    ini.Bind(s, "toeDeg", a.toeDeg, load); ini.Bind(s, "brakeMaxTorque", a.brakeMaxTorque, load);
    BindTyre(ini, s + ".tyre", a.tyre, load);
}
static void BindAll(Ini& ini, CarParams& c, bool load) {
    const char* s = "chassis";
    ini.Bind(s, "mass", c.mass, load); ini.Bind(s, "wheelbase", c.wheelbase, load);
    ini.Bind(s, "frontWeight", c.frontWeight, load); ini.Bind(s, "cogHeight", c.cogHeight, load);
    ini.Bind(s, "inertiaPitch", c.inertiaPitch, load); ini.Bind(s, "inertiaYaw", c.inertiaYaw, load); ini.Bind(s, "inertiaRoll", c.inertiaRoll, load);
    BindAxle(ini, "front", c.front, load); BindAxle(ini, "rear", c.rear, load);
    s = "aero";
    ini.Bind(s, "clA", c.clA, load); ini.Bind(s, "balance", c.aeroBalance, load); ini.Bind(s, "cdA", c.cdA, load);
    ini.Bind(s, "airDensity", c.airDensity, load); ini.Bind(s, "rideHeightSens", c.rideHeightSens, load);
    s = "steering";
    ini.Bind(s, "ratio", c.steerRatio, load); ini.Bind(s, "rotation", c.wheelRotation, load);
    ini.Bind(s, "casterDeg", c.casterDeg, load); ini.Bind(s, "mechTrail", c.mechTrail, load);
    ini.Bind(s, "scrubRadius", c.scrubRadius, load); ini.Bind(s, "hubLever", c.hubLever, load); ini.Bind(s, "kpiJacking", c.kpiJacking, load);
    ini.Bind(s, "powerAssist", c.powerAssist, load); ini.Bind(s, "ackermann", c.ackermann, load);
    s = "engine";
    ini.Bind(s, "idleRpm", c.idleRpm, load); ini.Bind(s, "limiterRpm", c.limiterRpm, load); ini.Bind(s, "shiftRpm", c.shiftRpm, load);
    ini.Bind(s, "inertia", c.engineInertia, load); ini.Bind(s, "turboLag", c.turboLag, load); ini.Bind(s, "turboShare", c.turboShare, load);
    ini.Bind(s, "turboAltitudeComp", c.turboAltitudeComp, load);
    ini.Bind(s, "engineBrakeNm", c.engineBrakeNm, load); ini.Bind(s, "powerScale", c.powerScale, load);
    for (int i = 0; i < CarParams::kCurveN; i++) {
        ini.Bind(s, "rpm" + std::to_string(i), c.curveRpm[i], load);
        ini.Bind(s, "nm" + std::to_string(i), c.curveNm[i], load);
    }
    s = "drivetrain";
    ini.Bind(s, "finalDrive", c.finalDrive, load);
    for (int i = 0; i < CarParams::kGears; i++) ini.Bind(s, "gear" + std::to_string(i + 1), c.gear[i], load);
    ini.Bind(s, "reverse", c.reverseGear, load); ini.Bind(s, "efficiency", c.drivelineEff, load);
    ini.Bind(s, "clutchMaxTorque", c.clutchMaxTorque, load); ini.Bind(s, "shiftTime", c.shiftTime, load);
    ini.Bind(s, "lsdPreload", c.lsdPreload, load); ini.Bind(s, "lsdPowerRamp", c.lsdPowerRamp, load); ini.Bind(s, "lsdCoastRamp", c.lsdCoastRamp, load);
    s = "assists";
    ini.Bind(s, "brakeBias", c.brakeBias, load); ini.Bind(s, "absLevel", c.absLevel, load); ini.Bind(s, "tcLevel", c.tcLevel, load);
    s = "driver";
    ini.Bind(s, "eyeX", c.eyeX, load); ini.Bind(s, "eyeY", c.eyeY, load); ini.Bind(s, "eyeZ", c.eyeZ, load);
}

void CarParams::Load(const std::string& p) { Ini ini; if (ini.Load(p)) BindAll(ini, *this, true); }
void CarParams::Save(const std::string& p) const { Ini ini; BindAll(ini, const_cast<CarParams&>(*this), false); ini.Save(p); }
