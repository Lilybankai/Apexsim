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
