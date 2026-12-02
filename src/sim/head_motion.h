#pragma once
// Driver head motion for a static rig (the view is the only motion cue). Runs in the 1 kHz sim thread, so
// the result is as smooth as the physics and is interpolated for rendering like the car pose.
//
// Input: the specific force at the driver's eye (what an accelerometer on the helmet would read, body
// frame: x right, y up, z forward), i.e. the eye point's acceleration (CoG acceleration + rotational terms:
// a kerb strike that rolls the car tosses the head sideways) minus gravity.
// Each axis is one channel: a 15 Hz pre-filter, a high-pass (sustained g gives a held offset that slowly
// recentres instead of a permanently shifted view) and a spring-damper "neck" (head mass on a damped
// spring, a few Hz) whose static gain is the head displacement per m/s^2 at strength 1:
//   lateral       2.5 cm at 2 g, 1.6 Hz, zeta 0.70, recentres with tau 3.5 s
//   longitudinal  3.0 cm at 2 g, 1.8 Hz, zeta 0.65, tau 3.5 s
//   vertical      3.5 cm per g change, 2.5 Hz, zeta 0.45 (a little bob), tau 1.2 s (gradients drift away)
// The outputs are unit-strength displacements (m). The renderer scales them by the player's channel
// strengths, derives the head rotations (roll from sway, pitch from surge and heave) and soft-limits them.
#include "../core/mathx.h"
#include <cmath>

struct HeadMotion {
    struct Ch {
        double fn, zeta, k, tauHp;           // natural frequency (Hz), damping ratio, static gain (m per m/s^2), high-pass tau (s)
        double pre = 0, lp = 0, x = 0, v = 0; // pre-filtered input, its slow average (high-pass), spring state
        bool init = false;
        double Step(double f, double dt) {
            if (!init) { pre = lp = f; init = true; }
            pre += (f - pre) * (1 - std::exp(-dt * 2 * kPi * 15));
            lp += (pre - lp) * (dt / (tauHp + dt));
            const double target = -k * (pre - lp);   // the head lags the car: pushed opposite to the force
            const double w = 2 * kPi * fn;
            // semi-implicit Euler (stable at 1 kHz for these frequencies)
            v += (w * w * (target - x) - 2 * zeta * w * v) * dt;
            x += v * dt;
            return x;
        }
    };
    Ch lat{1.6, 0.70, 0.025 / 19.62, 3.5}, lon{1.8, 0.65, 0.030 / 19.62, 3.5}, vert{2.5, 0.45, 0.035 / 9.81, 1.2};
    V3 prevVEye; bool have = false;
    V3 d;   // head displacement relative to the chassis at strength 1 (body frame, m)

    void Reset() { lat = Ch{lat.fn, lat.zeta, lat.k, lat.tauHp}; lon = Ch{lon.fn, lon.zeta, lon.k, lon.tauHp}; vert = Ch{vert.fn, vert.zeta, vert.k, vert.tauHp}; have = false; d = {}; }
    // pos/vel/angVel/rot: car state (world; angVel world frame, rot body->world); eye: eye point relative to the CoG (body frame)
    void Step(const V3& vel, const V3& angVel, const Quat& rot, const V3& eye, double dt, bool paused) {
        const V3 vEye = vel + Cross(angVel, rot.Rot(eye));
        if (!have || paused) { prevVEye = vEye; have = true; if (paused) return; }
        V3 a = (vEye - prevVEye) / dt;
        prevVEye = vEye;
        // specific force (body frame). Clamped: a reset / teleport or a wall hit must not fling the head.
        V3 f = rot.InvRot(a - V3{0, -9.81, 0});
        const double lim = 6 * 9.81;
        f = V3{Clamp(f.x, -lim, lim), Clamp(f.y, -lim + 9.81, lim + 9.81), Clamp(f.z, -lim, lim)};
        d.x = lat.Step(f.x, dt);
        d.y = vert.Step(f.y, dt);
        d.z = lon.Step(f.z, dt);
    }
};

// Chassis vibration for the camera (replaces the old noise carrier). Physically driven: the input is the
// acceleration the driver's seat receives from the chassis at 1 kHz (vertical specific force at the eye,
// pitch and roll angular acceleration), band-passed 4-25 Hz, i.e. the part of the car's motion felt as
// vibration rather than as load (that is head_motion above). The chassis is moved by the suspension and
// tyre forces of all four wheels, so this is the road (surface map micro-bumps, joints, braking ripples),
// kerb ridges and edges, bumps, wheel hop (~17 Hz unsprung resonance) and the gearshift shunt, exactly as
// the body receives them: a fine buzz on smooth Conrod, busier on the old Mountain surface.
// The head is a mass on the seat and neck: a damped resonator per axis (heave 6 Hz, pitch / roll 9 Hz,
// zeta 0.35) turns the accelerations into head displacement (m) and nod / roll (deg) relative to the car.
// The renderer scales them (Settings > Motion > Camera vibration; 1 = these physical amplitudes x the
// visibility gain in main.cpp). 25 Hz is the top on purpose: the view is sampled at the display rate, and
// anything faster would alias into a slow wobble.
struct ChassisVib {
    struct Biquad {   // RBJ, direct form I
        double b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, x1 = 0, x2 = 0, y1 = 0, y2 = 0;
        void Set(bool high, double f, double fs) {
            const double w = 2 * kPi * f / fs, cw = std::cos(w), al = std::sin(w) / (2 * 0.7071), a0 = 1 + al;
            if (high) { b0 = (1 + cw) / 2; b1 = -(1 + cw); b2 = (1 + cw) / 2; } else { b0 = (1 - cw) / 2; b1 = 1 - cw; b2 = (1 - cw) / 2; }
            b0 /= a0; b1 /= a0; b2 /= a0; a1 = -2 * cw / a0; a2 = (1 - al) / a0;
        }
        double Tick(double x) { double y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2; x2 = x1; x1 = x; y2 = y1; y1 = y; return y; }
    };
    struct Ch {   // band-pass (2nd-order HP 4 Hz, 2nd-order LP 25 Hz) -> resonator (fn, zeta)
        Biquad hp, lp; double fn, zeta, x = 0, v = 0, aRms = 0; bool init = false;
        double Step(double a, double dt) {
            if (!init) { hp.Set(true, 4.0, 1.0 / dt); lp.Set(false, 25.0, 1.0 / dt); init = true; }
            const double ab = lp.Tick(hp.Tick(a));
            aRms += (ab * ab - aRms) * (dt / 0.2);
            const double w = 2 * kPi * fn;
            v += (-ab - w * w * x - 2 * zeta * w * v) * dt;   // semi-implicit: stable at 1 kHz for these fn
            x += v * dt;
            return x;
        }
    };
    Ch cH{{}, {}, 6.0, 0.35}, cP{{}, {}, 9.0, 0.35}, cR{{}, {}, 9.0, 0.35};
    // Structure-borne buzz: the tub is not rigid. The suspension pickups pass the high-frequency part of the
    // wheel forces (15-45 Hz: texture, joints, ripples, kerb ridges, wheel hop) into the structure and the
    // seat; a rigid-body chassis cannot carry that, so it is taken from the suspension forces directly
    // (tick-averaged over the 4 kHz substeps). Heave = all four, pitch = front - rear, roll = left - right,
    // as seat acceleration through an effective local mass (m/s^2), shown as displacement with a fixed
    // 12 Hz scale (felt vibration ~ acceleration, so texture reads as clearly as a long bump).
    static inline double kBuzzMass = 350.0;
    struct BandHi { Biquad hp, lp, hp2; bool init = false; double rms = 0;
        double Tick(double x, double dt) {
            if (!init) { hp.Set(true, 15.0, 1.0 / dt); hp2.Set(true, 15.0, 1.0 / dt); lp.Set(false, 45.0, 1.0 / dt); init = true; }
            double y = lp.Tick(hp2.Tick(hp.Tick(x))); rms += (y * y - rms) * (dt / 0.2); return y;
        }
    };
    BandHi zH, zP, zR;
    double buzzH = 0, buzzP = 0, buzzR = 0;   // m, deg, deg (at the 12 Hz display scale)
    void StepWheels(const double fs[4], double dt, bool paused) {
        if (paused) return;
        const double w0 = 2 * kPi * 12.0, k = 1.0 / (kBuzzMass * w0 * w0);
        buzzH = k * zH.Tick(fs[0] + fs[1] + fs[2] + fs[3], dt);
        buzzP = k * zP.Tick((fs[0] + fs[1]) - (fs[2] + fs[3]), dt) / 1.4 / kDeg;   // over ~half the wheelbase
        buzzR = k * zR.Tick((fs[0] + fs[2]) - (fs[1] + fs[3]), dt) / 0.85 / kDeg;  // over ~half the track
    }
    V3 prevV, prevW; bool have = false;
    double pitch = 0, roll = 0, heave = 0;   // head nod (deg, + = nose down), roll (deg), heave (m) vs the car
    // What the view gets as ROTATION: the nod / roll above low-passed at 5 Hz (2nd order). The eyes stabilise
    // gaze against head rotation (vestibulo-ocular reflex, gain ~1 well past 10 Hz), so a driver does not see
    // the world shake in rotation at the seat / neck resonance; on a fixed screen every bit of rotational
    // vibration we draw would be retinal slip a real driver never gets (and on triples the whole 150+ degree
    // image shakes). The fast part stays in the translation (heave) and in the rim / seat / sound.
    Biquad lpP, lpR; double pitchLf = 0, rollLf = 0;
    void Reset() { cH = Ch{{}, {}, 6.0, 0.35}; cP = Ch{{}, {}, 9.0, 0.35}; cR = Ch{{}, {}, 9.0, 0.35}; have = false; pitch = roll = heave = 0;
                   zH = BandHi{}; zP = BandHi{}; zR = BandHi{}; buzzH = buzzP = buzzR = 0; lpP = Biquad{}; lpR = Biquad{}; pitchLf = rollLf = 0; lpInit = false; }
    bool lpInit = false;
    // vel / angVel: world (CoG); rot: body -> world; eye: eye point relative to the CoG (body frame)
    void Step(const V3& vel, const V3& angVel, const Quat& rot, const V3& eye, double dt, bool paused) {
        if (paused) { have = false; return; }
        const V3 vEye = vel + Cross(angVel, rot.Rot(eye)), wb = rot.InvRot(angVel);
        if (!have) { prevV = vEye; prevW = wb; have = true; return; }
        const V3 a = rot.InvRot((vEye - prevV) / dt), al = (wb - prevW) / dt;
        prevV = vEye; prevW = wb;
        const double lim = 60;   // clamp: a reset / wall hit must not fling the view (m/s^2, rad/s^2 x 10)
        heave = cH.Step(Clamp(a.y, -lim, lim), dt);
        pitch = cP.Step(Clamp(al.x, -lim * 10, lim * 10), dt) / kDeg;
        roll = cR.Step(Clamp(al.z, -lim * 10, lim * 10), dt) / kDeg;
        if (!lpInit) { lpP.Set(false, 5.0, 1.0 / dt); lpR.Set(false, 5.0, 1.0 / dt); lpInit = true; }
        pitchLf = lpP.Tick(pitch); rollLf = lpR.Tick(roll);
    }
};

// Body roll / pitch as seen (the "visibility" gain in camera_motion.h scales it): the sprung mass' attitude
// relative to the wheels, from the suspension travels, low-passed at 2.5 Hz (2nd order, critically damped).
// Raw travel is not body motion: it also carries every wheel movement under a still body (road texture,
// joints, kerb ridges, the ~17 Hz wheel hop), and scaled x2.5 that became a visible rotational shake. The
// body's own roll / pitch modes are ~2-3 Hz, so the low-pass keeps the lean into a corner, the dive and the
// squat, and a kerb strike still rocks the car once, as a damped thud.
struct BodyAttitude {
    double roll = 0, pitch = 0;       // rad (+ roll = rolled left, + pitch = nose down), low-passed
    double r1 = 0, r2 = 0, p1 = 0, p2 = 0; bool init = false;
    void Reset() { init = false; roll = pitch = r1 = r2 = p1 = p2 = 0; }
    void Step(const double travel[4], double trackAvg, double wheelbase, double dt) {
        const double rz = -std::atan(((travel[1] + travel[3]) - (travel[0] + travel[2])) * 0.5 / trackAvg);
        const double px = std::atan(((travel[0] + travel[1]) - (travel[2] + travel[3])) * 0.5 / wheelbase);
        if (!init) { r1 = r2 = rz; p1 = p2 = px; init = true; }
        const double a = 1 - std::exp(-dt * 2 * kPi * 2.5 * 1.554);   // two cascaded 1st-order stages: -3 dB at 2.5 Hz
        r1 += (rz - r1) * a; r2 += (r1 - r2) * a; p1 += (px - p1) * a; p2 += (p1 - p2) * a;
        roll = r2; pitch = p2;
    }
};

// Gaze stabilisation of the chassis' own fast rotation (the vestibulo-ocular reflex, see ChassisVib): the
// view is counter-rotated by the part of the car's pitch / roll above ~5 Hz (2nd-order Butterworth high-pass
// of the integrated body-frame angle; a ramp or a steady roll rate passes with no error, so the view still
// follows every lean, crest and kerb rock). The cockpit keeps its physical vibration relative to the
// view (it is drawn with the car), the world outside stays steady, as it does for a real driver.
// Clamped to +-0.3 deg: a wall hit or a reset still moves the view with the car.
struct GazeStab {
    ChassisVib::Biquad hx[1], hz[1]; double ax = 0, az = 0, pitch = 0, roll = 0; bool init = false;
    void Reset() { init = false; ax = az = pitch = roll = 0; hx[0] = ChassisVib::Biquad{}; hz[0] = ChassisVib::Biquad{}; }
    // angVel: world; rot: body -> world
    void Step(const V3& angVel, const Quat& rot, double dt, bool paused) {
        if (paused) return;
        if (!init) { hx[0].Set(true, 5.0, 1.0 / dt); hz[0].Set(true, 5.0, 1.0 / dt); init = true; }
        const V3 wb = rot.InvRot(angVel);
        ax += wb.x * dt; az += wb.z * dt;
        const double lim = 0.3 * kDeg;
        pitch = Clamp(-hx[0].Tick(ax), -lim, lim); roll = Clamp(-hz[0].Tick(az), -lim, lim);
    }
};
