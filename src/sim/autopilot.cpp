// Racing-line autopilot (testing / lap-time validation). Used by the sim thread (-autodrive) and by
// tools/physics_test.exe -lap (headless laps of a real track, no window).
#include "autopilot.h"
#include <cstdio>
#include "../track/racing_line.h"

// Racing line + speed profile (autopilot / lap-time validation). The line is the track's (Track::line).
void Autopilot::Build(const Track& t, const Car& car) {
    track_ = &t;
    const CarParams& p = car.Params();
    const int n = (int)t.pts.size();
    // ---- line: the track's racing line (baked optimised line, else minimum curvature; the surface map
    // rubbers in the same one) ----
    std::vector<double> o = t.line;
    if ((int)o.size() != n || minCurvature) { std::vector<double> lo, hi; RacingLineBounds(t, lo, hi); MinCurvatureLine(t, lo, hi, o); }
    // ---- vehicle constants for the speed profile ----
    const double rho = car.AirDensity();
    mu0_ = p.front.tyre.mu0; ka_ = 0.5 * rho * p.clA / p.mass; kd_ = 0.5 * rho * p.cdA / p.mass;
    double pMax = 0; // peak engine power (W) from the torque curve, at this venue's air density
    for (int j = 0; j < CarParams::kCurveN; j++) pMax = std::max(pMax, p.curveNm[j] * p.powerScale * car.PowerDensityFactor() * p.curveRpm[j] * 2 * kPi / 60);
    pWheel_ = pMax * p.drivelineEff * 0.93; mass_ = p.mass; // shift losses, below-peak rpm between shifts
    // Effective friction (incl. load sensitivity) is ~0.81 x mu0 at 100 km/h and ~0.75 x mu0 at 200 km/h
    // in physics_test; the autopilot keeps a margin below that so small tracking errors don't end in the wall.
    lineOff_ = o;
    predictedLap = Solve(o, kMarginLat * marginScale * mu0_, kMarginLong * marginScale * mu0_, vProfile_, &lineK_);
    std::vector<double> vFull; // the same line at the grip physics_test measures (no driver margin), for the log
    predictedFullLap = Solve(o, kFullLat * mu0_, kFullLong * mu0_, vFull, nullptr);
    line_.resize(n);
    for (int i = 0; i < n; i++) line_[i] = t.pts[i].p + t.pts[i].right * o[i];
}

// Quasi-steady-state speed profile along the line with offsets o: per-point limit from lateral grip incl.
// downforce and vertical curvature (crests unload the car, compressions load it), then backward (braking)
// and forward (power/traction) passes that share grip with the cornering load (friction ellipse) and
// include gradient and drag. Returns the lap time.
double Autopilot::Solve(const std::vector<double>& o, double muLat, double muLong, std::vector<double>& v, std::vector<double>* kOut) const {
    const Track& t = *track_;
    const int n = (int)t.pts.size();
    const double ds = t.length / n, G = 9.81, ka = ka_, kd = kd_;
    std::vector<double> k0, k(n), kv(n), grade(n), bk(n);
    LineCurvature(t, o, 4, k0); // +-8 m
    for (int i = 0; i < n; i++) {
        const int hv = 8; // vertical curvature over +-16 m
        double y0 = t.pts[(i - hv + n) % n].p.y, y1 = t.pts[i].p.y, y2 = t.pts[(i + hv) % n].p.y;
        kv[i] = (y2 - 2 * y1 + y0) / ((hv * ds) * (hv * ds));
        grade[i] = (t.pts[(i + 1) % n].p.y - t.pts[(i - 1 + n) % n].p.y) / (2 * ds);
    }
    // camber toward the inside of the corner helps (g sin), off-camber costs grip: signed by the turn direction
    for (int i = 0; i < n; i++) bk[i] = std::sin(t.pts[i].bank) * (k0[i] >= 0 ? 1.0 : -1.0);
    { // windowed |k| (max) and vertical curvature (mean)
        std::vector<double> kw(n), kvw(n);
        for (int i = 0; i < n; i++) {
            double kk = 0, kvv = 0;
            for (int j = -2; j <= 2; j++) { kk = std::max(kk, std::fabs(k0[(i + j + n) % n])); kvv += kv[(i + j + n) % n] / 5; }
            kw[i] = kk; kvw[i] = kvv;
        }
        k = kw; kv = kvw;
    }
    if (kOut) *kOut = k;
    v.assign(n, 88.0);
    for (int i = 0; i < n; i++) {
        double den = k[i] - muLat * (ka + kv[i]);
        v[i] = den > 1e-6 ? std::min(88.0, std::sqrt(std::max(0.1, muLat + bk[i]) * G / den)) : 88.0;
    }
    auto normalG = [&](int i, double vv) { return std::max(0.0, G + vv * vv * (ka + kv[i])); };
    auto longAvail = [&](int i, double vv, double mu) { // longitudinal grip left after cornering (friction ellipse)
        double latMax = muLat * normalG(i, vv) + G * bk[i], lat = vv * vv * k[i];
        double r = latMax > 0 ? Clamp(lat / latMax, 0.0, 1.0) : 1.0;
        return mu * normalG(i, vv) * std::sqrt(1 - r * r);
    };
    for (int pass = 0; pass < 3; pass++) {
        for (int ii = 2 * n; ii > 0; ii--) { // braking (backward), twice round the loop so it wraps
            int i = ii % n, nx = (i + 1) % n;
            double vv = v[nx];
            double dec = longAvail(nx, vv, muLong) * 0.92 + kd * vv * vv + G * grade[nx];
            v[i] = std::min(v[i], std::sqrt(std::max(0.0, vv * vv + 2 * std::max(1.0, dec) * ds)));
        }
        for (int ii = 1; ii <= 2 * n; ii++) { // acceleration (forward)
            int i = ii % n, pv = (i - 1 + n) % n;
            double vv = std::max(3.0, v[pv]);
            double trac = longAvail(pv, vv, muLong) * 0.55; // rear-drive: ~55 % of the car's weight is on the driven axle
            double acc = std::min(trac, pWheel_ / (mass_ * vv)) - kd * vv * vv - G * grade[pv] - 0.012 * G;
            v[i] = std::min(v[i], std::sqrt(std::max(1.0, v[pv] * v[pv] + 2 * acc * ds)));
        }
    }
    double T = 0; for (int i = 0; i < n; i++) T += ds / std::max(1.0, 0.5 * (v[i] + v[(i + 1) % n]));
    return T;
}

// Minimum-lap-time refinement of the line (offline: physics_test -bakeline). Starts from the minimum-
// curvature line and does coordinate descent on smooth lateral bumps (raised cosine, +-W samples) at
// control points every C samples, accepting a bump when the quasi-steady-state lap time (at full measured
// grip) drops. Bumps are smooth and a bump that would leave the bounds is rejected rather than clamped, so the
// line stays a sum of smooth shapes the driver can follow (clamping left kinks: 16 wall hits in a test).
double Autopilot::Optimise(const Track& t, const Car& car, std::vector<double>& out, std::vector<double>& vOut, int sweeps) {
    Build(t, car);
    const int n = (int)t.pts.size();
    std::vector<double> lo, hi, o; RacingLineBounds(t, lo, hi);
    MinCurvatureLine(t, lo, hi, o);
    const double muL = kFullLat * mu0_, muG = kFullLong * mu0_;
    std::vector<double> v;
    double best = Solve(o, muL, muG, v, nullptr), start = best;
    const int C = 10, W = 20; // control points every 20 m, bumps +-40 m
    std::vector<double> bump(2 * W + 1);
    for (int j = -W; j <= W; j++) bump[j + W] = 0.5 * (1 + std::cos(kPi * j / (W + 1)));
    std::vector<double> trial;
    for (double step : {0.6, 0.3, 0.15}) {
        for (int sw = 0; sw < sweeps; sw++) {
            int accepted = 0;
            for (int c = 0; c < n; c += C) {
                for (double sg : {1.0, -1.0}) {
                    trial = o;
                    bool inside = true;
                    for (int j = -W; j <= W && inside; j++) { int i = (c + j + n) % n; trial[i] = trial[i] + sg * step * bump[j + W]; if (trial[i] < lo[i] - 1e-3 || trial[i] > hi[i] + 1e-3) inside = false; }
                    if (!inside) continue; // reject instead of clamping: clamped bumps leave kinks the driver cannot follow
                    double T = Solve(trial, muL, muG, v, nullptr);
                    if (T < best - 1e-5) { best = T; o.swap(trial); accepted++; break; }
                }
            }
            printf("  line opt: step %.2f m sweep %d: %.3f s (%d bumps accepted)\n", step, sw + 1, best, accepted);
            if (!accepted) break;
        }
    }
    best = Solve(o, muL, muG, vOut, nullptr);
    printf("  line opt: min-curvature %.3f s -> optimised %.3f s (QSS at full grip)\n", start, best);
    out = o;
    return best;
}

bool Autopilot::DumpProfile(const char* path) const {
    if (vProfile_.empty()) return false;
    FILE* f = fopen(path, "w"); if (!f) return false;
    fprintf(f, "# predicted lap %.2f s (at full measured grip %.2f s)\n# s,offset,absK,v_kmh,y\n", predictedLap, predictedFullLap);
    for (size_t i = 0; i < vProfile_.size(); i++)
        fprintf(f, "%.1f,%.2f,%.5f,%.1f,%.1f\n", track_->pts[i].s, lineOff_[i], lineK_[i], vProfile_[i] * 3.6, track_->pts[i].p.y);
    fclose(f); return true;
}

// Autopilot (testing / lap-time validation): follows the racing line with curvature feed-forward plus a
// preview correction of lateral/heading error, speed from the profile, automatic shifting.
CarInput Autopilot::Drive(const Car& c, const CarInput& base) {
    CarInput ci = base;
    GroundHit g = track_->Query(c.pos.x, c.pos.z, c.w[0].hint);
    double v = std::max(0.0, Dot(c.vel, c.Fwd()));
    const CarParams& p = c.Params();
    int n = (int)track_->pts.size();
    double step = track_->length / n;
    auto idx = [&](double s) { int i = (int)std::floor(s / step); return (i % n + n) % n; };
    // ---- steering ----
    // nearest point on the racing line polyline (the line's own stations, not the centreline's: on the
    // inside of a corner they are bunched up, on the outside spread out)
    int i0 = idx(g.s);
    int bj = i0; double bu = 0, bd = 1e18;
    for (int k = -10; k <= 10; k++) {
        int j = (i0 + k + n) % n; const V3& A = line_[j]; const V3& B = line_[(j + 1) % n];
        double dx = B.x - A.x, dz = B.z - A.z, L2 = dx * dx + dz * dz;
        double u = L2 > 0 ? Clamp(((c.pos.x - A.x) * dx + (c.pos.z - A.z) * dz) / L2, 0.0, 1.0) : 0.0;
        double ex = c.pos.x - (A.x + dx * u), ez = c.pos.z - (A.z + dz * u), d = ex * ex + ez * ez;
        if (d < bd) { bd = d; bj = j; bu = u; }
    }
    const V3& LA = line_[bj]; const V3& LB = line_[(bj + 1) % n];
    // heading: the polyline's tangent interpolated along the segment (a per-segment heading steps at every
    // station, k x 2 m, which through the preview distance became a steering sawtooth at station rate)
    auto tang = [&](int j) { const V3& P = line_[(j - 1 + n) % n]; const V3& Q = line_[(j + 1) % n]; return Norm(V3{Q.x - P.x, 0, Q.z - P.z}); };
    V3 lp = LA + (LB - LA) * bu, ldir = Norm(tang(bj) * (1 - bu) + tang((bj + 1) % n) * bu);
    V3 lr{ldir.z, 0, -ldir.x};
    double e = Dot(c.pos - lp, lr);                        // + = right of the line
    double sLine = track_->pts[bj].s + bu * step;          // station of the nearest line point
    V3 vh = Len(V3{c.vel.x, 0, c.vel.z}) > 2 ? Norm(V3{c.vel.x, 0, c.vel.z}) : Norm(V3{c.Fwd().x, 0, c.Fwd().z});
    double psi = std::asin(Clamp(Cross(ldir, vh).y, -1.0, 1.0)); // + = heading right of the line
    double Tp = 0.45 + 0.004 * v;                          // preview time
    double L = std::max(4.0, v * Tp);
    double ePred = e + L * std::sin(psi);
    double kffSigned = 0;
    { // signed line curvature a little ahead (steering + tyre lag), interpolated between the line's stations:
      // taken from whole stations it stepped every 2 m, which at 85 km/h was a 12 Hz sawtooth of up to
      // a quarter of the lock in tight corners (Forrest's Elbow) and shook the whole car
        auto kAt = [&](double s0) {
            int a = idx(s0 - 8), b = idx(s0), cc = idx(s0 + 8);
            double ha = std::atan2(line_[b].x - line_[a].x, line_[b].z - line_[a].z), hb = std::atan2(line_[cc].x - line_[b].x, line_[cc].z - line_[b].z);
            double dl = Len(V3{line_[b].x - line_[a].x, 0, line_[b].z - line_[a].z}) + Len(V3{line_[cc].x - line_[b].x, 0, line_[cc].z - line_[b].z});
            return std::remainder(hb - ha, 2 * kPi) / std::max(1.0, 0.5 * dl); // arc length along the line itself
        };
        const double sk = sLine + v * 0.12, fr = sk / step - std::floor(sk / step);
        kffSigned = kAt(sk) * (1 - fr) + kAt(sk + step) * fr;
    }
    double kcmd = kffSigned - 2 * ePred / (L * L);
    // road-wheel angle: kinematic + understeer allowance that grows with lateral acceleration
    double delta = std::atan(kcmd * p.wheelbase) * (1 + 0.00010 * v * v) / kDeg;
    // yaw-rate feedback: if the car rotates less than the line needs (understeer near the limit), add lock
    double rDes = v * kcmd, rAct = Dot(c.angVel, c.Up());
    delta += Clamp(0.15 * (rDes - rAct), -0.06, 0.06) / kDeg;
    lineErr = e;
    ci.steer = Clamp(delta * p.steerRatio / (p.wheelRotation / 2), -1.0, 1.0);
    // ---- speed ----
    // tyre temperature: cold (or overheated) tyres have less grip -> the profile speeds scale with sqrt(mu)
    double gT = 0.25 * (c.w[0].gripT + c.w[1].gripT + c.w[2].gripT + c.w[3].gripT);
    double vScale = std::sqrt(Clamp(gT, 0.85, 1.0));
    double vt = vProfile_[idx(g.s + v * 0.15)] * vScale;
    double vAhead = vProfile_[idx(g.s + std::max(6.0, v * 0.6))] * vScale, dAhead = std::max(6.0, v * 0.6);
    double aReq = (vAhead * vAhead - v * v) / (2 * dAhead);  // decel the profile asks for over the next ~0.6 s
    bool off = g.surface >= SURF_GRASS && g.surface != SURF_DIRT;
    if (off) vt = std::min(vt, 25.0);                        // off track: rejoin gently
    double ev = vt - v;
    double brake = 0;
    // pedal -> decel is ~37 m/s^2 per unit pedal until the tyres saturate (ABS takes over beyond that)
    if (aReq < -1.0 || ev < -1.0) brake = Clamp(std::max(-aReq / 30.0, 0.0) + std::max(0.0, -(ev + 1.0) * 0.20), 0.0, 1.0);
    ci.brake = brake;
    ci.throttle = brake > 0.02 ? 0.0 : Clamp((ev + 0.4) * 1.0, 0.0, 1.0); // full throttle until within ~0.6 m/s of the target
    target = vt;
    // shifting
    ci.shiftUp = ci.shiftDown = false;
    if (hold_ > 0) hold_--;
    else if (c.tel.rpm > p.shiftRpm && c.gear < CarParams::kGears && c.gear >= 1 && std::max(c.w[RL].kappa, c.w[RR].kappa) < 0.15) { ci.shiftUp = true; hold_ = 200; }
    else if (c.gear > 1 && c.tel.rpm < 4200) { ci.shiftDown = true; hold_ = 200; }
    else if (c.gear == 0) { ci.shiftUp = true; hold_ = 200; }
    return ci;
}
