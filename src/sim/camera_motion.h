#pragma once
// Cockpit camera composition (shared by the renderer in main.cpp and physics_test, so what is measured is
// exactly what is drawn): body roll / pitch visibility, gaze stabilisation, head motion and camera vibration
// on top of the interpolated car pose. The inputs are produced at 1 kHz in the sim thread (head_motion.h).
//
// Frequency budget (physics_test "camera HF" checks it): the view's ROTATION carries only low-frequency
// motion (lean, dive / squat, head roll and nod, a damped kerb rock: below ~5 Hz); the fast part of the
// ride (road texture, joints, kerb ridges, wheel hop, the structure-borne buzz) is shown as a small
// TRANSLATION of the eye. Rotational jitter is what is uncomfortable on wide / triple screens, and a real
// driver's eyes cancel it (vestibulo-ocular reflex); a little translational buzz reads as the road.
#include "../core/mathx.h"
#include "../physics/car_params.h"
#include <cmath>

struct CamMotionSettings {
    double bodyMotion = 2.0, headMotion = 1, headLat = 1, headLon = 1, headVert = 1, camShake = 0.35;
    bool rigid = false;   // -motionshots comparison frame: none of it
};
struct CamMotionIn {
    V3 pos; Quat rot;               // car pose (CoG, body -> world)
    double bodyRoll = 0, bodyPitch = 0;   // head_motion.h BodyAttitude (rad, low-passed suspension roll / pitch)
    double stabPitch = 0, stabRoll = 0;   // head_motion.h GazeStab (rad)
    V3 headD;                       // head_motion.h HeadMotion::d
    double vibPitch = 0, vibRoll = 0;     // ChassisVib pitchLf / rollLf (deg, < 5 Hz)
    double vibHeave = 0;            // ChassisVib heave + structure-borne buzz (m)
};
struct CamMotionOut {
    V3 pos; Quat rot;               // car pose as drawn (with the body roll / pitch visibility)
    V3 hm;                          // head offset in the car frame (m), added to the eye point
    Quat headRot;                   // view orientation (world), before view pitch / look to apex
    double headRollDeg = 0, headPitchDeg = 0, bodyRollDeg = 0, bodyPitchDeg = 0, physRollDeg = 0, physPitchDeg = 0;
};

inline CamMotionOut ComposeCameraMotion(const CamMotionIn& in, const CamMotionSettings& s, const CarParams& cp) {
    CamMotionOut o; o.pos = in.pos; o.rot = in.rot;
    auto soft = [](double x, double L) { return L * std::tanh(x / L); };
    {   // body roll / pitch visibility: the extra (gain - 1) x the low-passed suspension attitude, car and view
        // together, about a pivot near the roll centre under the CoG; soft-limited (kerbs)
        const double kb = (s.rigid ? 1.0 : Clamp(s.bodyMotion, 0.0, 5.0)) - 1;
        const double rollZ = in.bodyRoll, pitchX = in.bodyPitch;
        const double eR = 2.0 * kDeg * std::tanh(kb * rollZ / (2.0 * kDeg)), eP = 1.5 * kDeg * std::tanh(kb * pitchX / (1.5 * kDeg));
        o.bodyRollDeg = (rollZ + eR) / kDeg; o.bodyPitchDeg = (pitchX + eP) / kDeg; o.physRollDeg = rollZ / kDeg; o.physPitchDeg = pitchX / kDeg;
        if (std::fabs(eR) + std::fabs(eP) > 1e-7) {
            const Quat E = Quat::AxisAngle({1, 0, 0}, eP) * Quat::AxisAngle({0, 0, 1}, eR);
            const V3 P{0, 0.08 - cp.cogHeight, 0};
            o.pos = o.pos + o.rot.Rot(P - E.Rot(P));
            o.rot = o.rot * E;
        }
    }
    // head motion (spring-damper head driven by the g at the eye): sway rolls the head toward the outside of
    // the corner, surge nods it (dive / squat), a compression nods it slightly. Soft limits 7 cm sway / surge,
    // 5 cm heave, 4 deg roll, 5 deg pitch.
    const double hmAll = s.rigid ? 0.0 : Clamp(s.headMotion, 0.0, 2.5);
    const V3 hd{in.headD.x * Clamp(s.headLat, 0.0, 2.5) * hmAll, in.headD.y * Clamp(s.headVert, 0.0, 2.5) * hmAll, in.headD.z * Clamp(s.headLon, 0.0, 2.5) * hmAll};
    o.headRollDeg = soft(-48 * hd.x, 4.0); o.headPitchDeg = soft(60 * hd.z - 40 * hd.y, 5.0);
    o.hm = V3{soft(hd.x, 0.07), soft(hd.y, 0.05), soft(hd.z, 0.07)};
    o.headRot = o.rot;
    if (!s.rigid) o.headRot = o.headRot * Quat::AxisAngle({1, 0, 0}, in.stabPitch) * Quat::AxisAngle({0, 0, 1}, in.stabRoll);
    o.headRot = o.headRot * Quat::AxisAngle({1, 0, 0}, o.headPitchDeg * kDeg) * Quat::AxisAngle({0, 0, 1}, o.headRollDeg * kDeg);
    // camera vibration (slider 0..2, default 0.35): the seat / neck response to the chassis' 4-25 Hz motion and
    // the structure-borne buzz as eye heave (x 8 x slider: 2.8x physical at the default, soft-limited to
    // 2.5 mm so a kerb strike is a short thud, not a jolt), and the < 5 Hz part of the head nod / roll as a
    // small rotation (x 2 x slider, soft-limited to 0.15 deg).
    if (s.camShake > 0 && !s.rigid) {
        const double c = Clamp(s.camShake, 0.0, 2.0);
        o.hm.y += soft(8.0 * c * in.vibHeave, 0.0025);
        o.headRot = o.headRot * Quat::AxisAngle({1, 0, 0}, soft(2.0 * c * in.vibPitch, 0.15) * kDeg) * Quat::AxisAngle({0, 0, 1}, soft(2.0 * c * in.vibRoll, 0.15) * kDeg);
    }
    return o;
}
