#include "sim.h"
#include <timeapi.h>
#include <cmath>
#include <cstdio>

double QpcSeconds() {
    static double inv = [] { LARGE_INTEGER f; QueryPerformanceFrequency(&f); return 1.0 / (double)f.QuadPart; }();
    LARGE_INTEGER c; QueryPerformanceCounter(&c); return c.QuadPart * inv;
}

void Sim::Start(HWND hwnd, const Track* track, const CarParams& cp, const AppSettings& s) {
    hwnd_ = hwnd; track_ = track; carParams_ = cp; set_ = s;
    run_ = true;
    th_ = std::thread([this] { Run(); });
}

void Sim::Stop() { run_ = false; if (th_.joinable()) th_.join(); }

void Sim::SetSettings(const AppSettings& s) {
    std::lock_guard<std::mutex> g(setM_);
    // keep bindings that detection may have changed since the UI last read them
    ControlsConfig keep = set_.ctl;
    set_ = s;
    if (bindingsChanged_) set_.ctl = keep;
    setDirty_ = true;
}
AppSettings Sim::GetSettings() { std::lock_guard<std::mutex> g(setM_); bindingsChanged_ = false; return set_; }
SimStatus Sim::Status() { std::lock_guard<std::mutex> g(stM_); return st_; }

void Sim::Push(const RenderState& r) {
    std::lock_guard<std::mutex> g(rsM_);
    ring_.push_back(r);
    while (ring_.size() > 96) ring_.pop_front();
}

RenderState Sim::Sample() {
    std::lock_guard<std::mutex> g(rsM_);
    if (ring_.empty()) return {};
    double t = QpcSeconds() - 0.004; // render ~4 ms behind real time -> always have two samples
    if (t >= ring_.back().time) return ring_.back();
    if (t <= ring_.front().time) return ring_.front();
    size_t i = ring_.size() - 1;
    while (i > 0 && ring_[i - 1].time > t) i--;
    const RenderState& a = ring_[i - 1]; const RenderState& b = ring_[i];
    double u = (t - a.time) / std::max(1e-9, b.time - a.time);
    RenderState r = b;
    r.pos = a.pos + (b.pos - a.pos) * u;
    r.rot = Slerp(a.rot, b.rot, u);
    r.steerWheelDeg = Lerp(a.steerWheelDeg, b.steerWheelDeg, u);
    for (int k = 0; k < 4; k++) {
        r.travel[k] = Lerp(a.travel[k], b.travel[k], u);
        r.steer[k] = Lerp(a.steer[k], b.steer[k], u);
        double ds = std::remainder(b.spin[k] - a.spin[k], 2 * kPi);
        r.spin[k] = a.spin[k] + ds * u;
    }
    r.accelLocal = a.accelLocal + (b.accelLocal - a.accelLocal) * u;
    return r;
}

// Racing line + speed profile (autopilot / lap-time validation).
// Line: minimum-curvature lateral offsets within the road (minus a car-width margin), solved by
// Gauss-Seidel relaxation coarse-to-fine (strides 32..1 samples) so long corners converge quickly.
// Speed: per-point limit from lateral grip incl. downforce and vertical curvature (crests unload the
// car, compressions load it), then backward (braking) and forward (power/traction) passes that share
// grip with the cornering load (friction ellipse) and include gradient and drag.
void Sim::BuildSpeedProfile() {
    const Track& t = *track_;
    const CarParams& p = car_.Params();
    const int n = (int)t.pts.size();
    const double ds = t.length / n, G = 9.81;
    // ---- line ----
    std::vector<double> lo(n), hi(n), o(n, 0.0);
    for (int i = 0; i < n; i++) {
        const TrackPoint& q = t.pts[i];
        // car half width (1.02) + margin; more where a wall is close to the edge (a tracking error there is a hit)
        const double mL = 1.30 + (q.wallL - q.halfWidth < 2.0 ? 0.45 : 0.0), mR = 1.30 + (q.wallR - q.halfWidth < 2.0 ? 0.45 : 0.0);
        lo[i] = -(q.halfWidth - mL + 0.4 * q.kerbL); hi[i] = q.halfWidth - mR + 0.4 * q.kerbR;
        if (lo[i] > hi[i]) lo[i] = hi[i] = 0;
    }
    { // erode + smooth the bounds (+-20 m) so a line riding the edge doesn't inherit width steps as curvature
        const int R = 10;
        std::vector<double> l2(n), h2(n);
        for (int i = 0; i < n; i++) {
            double a = -1e9, b = 1e9;
            for (int k = -R; k <= R; k++) { a = std::max(a, lo[(i + k + n) % n]); b = std::min(b, hi[(i + k + n) % n]); }
            l2[i] = a; h2[i] = b;
        }
        for (int i = 0; i < n; i++) {
            double a = 0, b = 0;
            for (int k = -R; k <= R; k++) { a += l2[(i + k + n) % n]; b += h2[(i + k + n) % n]; }
            lo[i] = std::max(lo[i], a / (2 * R + 1)); hi[i] = std::min(hi[i], b / (2 * R + 1));
            if (lo[i] > hi[i]) lo[i] = hi[i] = 0.5 * (lo[i] + hi[i]);
        }
    }
    auto P = [&](int i, double d = 0) { i = (i % n + n) % n; return t.pts[i].p + t.pts[i].right * (o[i] + d); };
    // Menger curvature of three points in the ground plane (sign irrelevant here, consistent is enough)
    auto menger = [](const V3& a, const V3& b, const V3& c) {
        double ux = b.x - a.x, uz = b.z - a.z, vx = c.x - b.x, vz = c.z - b.z;
        double d = std::sqrt((ux * ux + uz * uz) * (vx * vx + vz * vz) * ((c.x - a.x) * (c.x - a.x) + (c.z - a.z) * (c.z - a.z)));
        return d > 1e-12 ? 2 * (ux * vz - uz * vx) / d : 0.0;
    };
    // K1999-style relaxation: move each point laterally until its curvature is the mean of its neighbours'
    // (-> piecewise-constant curvature, i.e. the min-curvature line). Uses true geometric curvature, so
    // there is no bias toward the inside of corners (summing raw second differences of points placed at
    // fixed centreline stations rewards bunching them up on the inside). Coarse-to-fine strides 32..1.
    for (int stride = 32; stride >= 1; stride /= 2) {
        if (stride < 32) // interpolate the points this level adds from the coarser level
            for (int i = stride; i < n; i += 2 * stride) o[i] = Clamp(0.5 * (o[i - stride] + o[(i + stride) % n]), lo[i], hi[i]);
        const int iters = stride >= 4 ? 400 : 200;
        for (int it = 0; it < iters; it++)
            for (int i = 0; i < n; i += stride) {
                V3 pp = P(i - 2 * stride), pv = P(i - stride), pc = P(i), nx = P(i + stride), nn = P(i + 2 * stride);
                double kt = 0.5 * (menger(pp, pv, pc) + menger(pc, nx, nn));
                double k0 = menger(pv, pc, nx), dk = (menger(pv, P(i, 0.01), nx) - k0) / 0.01;
                if (std::fabs(dk) > 1e-9) o[i] = Clamp(o[i] + 0.9 * (kt - k0) / dk, lo[i], hi[i]);
            }
    }
    line_.resize(n); lineOff_ = o;
    for (int i = 0; i < n; i++) line_[i] = P(i);
    // ---- curvatures along the line ----
    std::vector<double> k(n), kv(n), grade(n);
    const int h = 4; // +-8 m
    for (int i = 0; i < n; i++) {
        V3 a = line_[(i - h + n) % n], b = line_[i], c = line_[(i + h) % n];
        double ha = std::atan2(b.x - a.x, b.z - a.z), hb = std::atan2(c.x - b.x, c.z - b.z);
        double dl = 0.5 * (Len(V3{b.x - a.x, 0, b.z - a.z}) + Len(V3{c.x - b.x, 0, c.z - b.z}));
        k[i] = std::remainder(hb - ha, 2 * kPi) / std::max(0.5, dl);
        const int hv = 8; // vertical curvature over +-16 m (DEM-derived profile is smooth at that scale)
        double y0 = t.pts[(i - hv + n) % n].p.y, y1 = t.pts[i].p.y, y2 = t.pts[(i + hv) % n].p.y;
        kv[i] = (y2 - 2 * y1 + y0) / ((hv * ds) * (hv * ds));
        grade[i] = (t.pts[(i + 1) % n].p.y - t.pts[(i - 1 + n) % n].p.y) / (2 * ds);
    }
    // ---- speed limits ----
    // ~93 % of what physics_test measures (1.44 at 100 km/h, 1.36 at 200 km/h incl. aero): the margin a
    // driver keeps so small tracking errors don't end in the wall
    const double muLat = 1.24, muLong = 1.28, ka = 0.5 * p.airDensity * p.clA / p.mass, kd = 0.5 * p.airDensity * p.cdA / p.mass;
    double pMax = 0; // peak engine power (W) from the torque curve
    for (int j = 0; j < CarParams::kCurveN; j++) pMax = std::max(pMax, p.curveNm[j] * p.powerScale * p.curveRpm[j] * 2 * kPi / 60);
    const double pWheel = pMax * p.drivelineEff * 0.93; // shift losses, below-peak rpm between shifts
    std::vector<double> v(n), kw(n), kvw(n); // windowed |k| (max) and vertical curvature (mean), from the raw arrays
    for (int i = 0; i < n; i++) {
        double kk = 0, kvv = 0;
        for (int j = -2; j <= 2; j++) { kk = std::max(kk, std::fabs(k[(i + j + n) % n])); kvv += kv[(i + j + n) % n] / 5; }
        double den = kk - muLat * (ka + kvv);
        v[i] = den > 1e-6 ? std::min(88.0, std::sqrt(muLat * G / den)) : 88.0;
        kw[i] = kk; kvw[i] = kvv;
    }
    k = kw; kv = kvw;
    auto normalG = [&](int i, double vv) { return std::max(0.0, G + vv * vv * (ka + kv[i])); }; // vertical load per unit mass
    auto longAvail = [&](int i, double vv, double mu) { // longitudinal grip left after cornering (friction ellipse)
        double latMax = muLat * normalG(i, vv), lat = vv * vv * k[i];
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
            double acc = std::min(trac, pWheel / (p.mass * vv)) - kd * vv * vv - G * grade[pv] - 0.012 * G;
            v[i] = std::min(v[i], std::sqrt(std::max(1.0, v[pv] * v[pv] + 2 * acc * ds)));
        }
    }
    vProfile_ = v; lineK_ = k;
    // predicted lap time (for the log)
    double T = 0; for (int i = 0; i < n; i++) T += ds / std::max(1.0, 0.5 * (v[i] + v[(i + 1) % n]));
    predictedLap_ = T;
}

bool Sim::DumpProfile(const char* path) const {
    if (vProfile_.empty()) return false;
    FILE* f = fopen(path, "w"); if (!f) return false;
    fprintf(f, "# predicted lap %.2f s\n# s,offset,absK,v_kmh,y\n", predictedLap_);
    for (size_t i = 0; i < vProfile_.size(); i++)
        fprintf(f, "%.1f,%.2f,%.5f,%.1f,%.1f\n", track_->pts[i].s, lineOff_[i], lineK_[i], vProfile_[i] * 3.6, track_->pts[i].p.y);
    fclose(f); return true;
}

// Autopilot (testing / lap-time validation): follows the racing line with curvature feed-forward plus a
// preview correction of lateral/heading error, speed from the profile, automatic shifting.
CarInput Sim::Autopilot(const CarInput& base) {
    CarInput ci = base;
    const Car& c = car_;
    GroundHit g = track_->Query(c.pos.x, c.pos.z, c.w[0].hint);
    double v = std::max(0.0, Dot(c.vel, c.Fwd()));
    const CarParams& p = c.Params();
    int n = (int)track_->pts.size();
    if (vProfile_.size() != (size_t)n) BuildSpeedProfile();
    double step = track_->length / n;
    auto idx = [&](double s) { int i = (int)std::floor(s / step); return (i % n + n) % n; };
    // ---- steering ----
    int i0 = idx(g.s), i1 = (i0 + 1) % n;
    V3 lp = line_[i0], ldir = Norm(V3{line_[i1].x - line_[(i0 - 1 + n) % n].x, 0, line_[i1].z - line_[(i0 - 1 + n) % n].z});
    V3 lr{ldir.z, 0, -ldir.x};
    double e = Dot(c.pos - lp, lr);                        // + = right of the line
    V3 vh = Len(V3{c.vel.x, 0, c.vel.z}) > 2 ? Norm(V3{c.vel.x, 0, c.vel.z}) : Norm(V3{c.Fwd().x, 0, c.Fwd().z});
    double psi = std::asin(Clamp(Cross(ldir, vh).y, -1.0, 1.0)); // + = heading right of the line
    double Tp = 0.45 + 0.004 * v;                          // preview time
    double L = std::max(4.0, v * Tp);
    double ePred = e + L * std::sin(psi);
    double kffSigned = 0;
    { // signed line curvature a little ahead (steering + tyre lag)
        int a = idx(g.s + v * 0.12 - 8), b = idx(g.s + v * 0.12), cc = idx(g.s + v * 0.12 + 8);
        double ha = std::atan2(line_[b].x - line_[a].x, line_[b].z - line_[a].z), hb = std::atan2(line_[cc].x - line_[b].x, line_[cc].z - line_[b].z);
        kffSigned = std::remainder(hb - ha, 2 * kPi) / 16.0;
    }
    double kcmd = kffSigned - 2 * ePred / (L * L);
    // road-wheel angle: kinematic + understeer allowance that grows with lateral acceleration
    double delta = std::atan(kcmd * p.wheelbase) * (1 + 0.00010 * v * v) / kDeg;
    // yaw-rate feedback: if the car rotates less than the line needs (understeer near the limit), add lock
    double rDes = v * kcmd, rAct = Dot(c.angVel, c.Up());
    delta += Clamp(0.15 * (rDes - rAct), -0.06, 0.06) / kDeg;
    lineErr_ = e;
    ci.steer = Clamp(delta * p.steerRatio / (p.wheelRotation / 2), -1.0, 1.0);
    // ---- speed ----
    double vt = vProfile_[idx(g.s + v * 0.15)];
    double vAhead = vProfile_[idx(g.s + std::max(6.0, v * 0.6))], dAhead = std::max(6.0, v * 0.6);
    double aReq = (vAhead * vAhead - v * v) / (2 * dAhead);  // decel the profile asks for over the next ~0.6 s
    bool off = g.surface >= SURF_GRASS && g.surface != SURF_DIRT;
    if (off) vt = std::min(vt, 25.0);                        // off track: rejoin gently
    double ev = vt - v;
    double brake = 0;
    // pedal -> decel is ~37 m/s^2 per unit pedal until the tyres saturate (ABS takes over beyond that)
    if (aReq < -1.0 || ev < -1.0) brake = Clamp(std::max(-aReq / 30.0, 0.0) + std::max(0.0, -(ev + 1.0) * 0.20), 0.0, 1.0);
    ci.brake = brake;
    ci.throttle = brake > 0.02 ? 0.0 : Clamp((ev + 1.2) * 0.4, 0.0, 1.0);
    autoTarget_ = vt;
    // shifting
    static int hold = 0;
    ci.shiftUp = ci.shiftDown = false;
    if (hold > 0) hold--;
    else if (c.tel.rpm > p.shiftRpm && c.gear < CarParams::kGears && c.gear >= 1 && std::max(c.w[RL].kappa, c.w[RR].kappa) < 0.15) { ci.shiftUp = true; hold = 200; }
    else if (c.gear > 1 && c.tel.rpm < 4200) { ci.shiftDown = true; hold = 200; }
    else if (c.gear == 0) { ci.shiftUp = true; hold = 200; }
    return ci;
}

void Sim::Run() {
    timeBeginPeriod(1);
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
    HANDLE timer = CreateWaitableTimerExW(nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
    if (!timer) timer = CreateWaitableTimerW(nullptr, FALSE, nullptr);

    AppSettings s; CarParams cp;
    { std::lock_guard<std::mutex> g(setM_); s = set_; cp = carParams_; }
    input_.Init(hwnd_);
    // first run: steering = X axis of the force-feedback wheel
    if (!s.ctl.steer.Valid() && input_.HaveFfb()) {
        s.ctl.steer.device = input_.FfbName(); s.ctl.steer.axis = 0; s.ctl.steer.rest = 0; s.ctl.steer.full = 32767;
        std::lock_guard<std::mutex> g(setM_); set_.ctl = s.ctl; bindingsChanged_ = true;
    }
    cp.brakeBias = s.brakeBias;
    car_.Init(cp, track_);
    car_.SetAssists(s.absLevel, s.tcLevel);
    car_.Reset(track_->startPos, track_->startYaw);

    const double dt = 0.001;
    double t0 = QpcSeconds();
    long long steps = 0;
    double rateT = t0; int rateN = 0; double physAcc = 0;
    bool prevReset = false, pAbsU = false, pAbsD = false, pTcU = false, pTcD = false;
    double lastS = -1; bool halfway = false; double lapStart = 0;
    double flipTimer = 0, stuckTimer = 0, behindTimer = 0, progS = 0, progT = 0;
    V3 prevVel; bool havePrev = false; V3 accS;

    while (run_) {
        LARGE_INTEGER due; due.QuadPart = -5000; // 0.5 ms; we catch up on the clock below
        if (timer) { SetWaitableTimer(timer, &due, 0, nullptr, nullptr, FALSE); WaitForSingleObject(timer, 5); } else Sleep(1);
        double now = QpcSeconds();
        long long target = (long long)((now - t0) / dt);
        if (target - steps > 8) steps = target - 1; // fell behind (debugger, hitch): don't spiral
        while (steps < target) {
            steps++;
            double c0 = QpcSeconds();
            // ---- settings / commands ----
            {
                std::lock_guard<std::mutex> g(setM_);
                if (setDirty_) {
                    s = set_; setDirty_ = false;
                    car_.SetAssists(s.absLevel, s.tcLevel);
                    car_.MutParams().brakeBias = s.brakeBias;
                }
                if (carDirty_) {
                    carDirty_ = false;
                    CarParams np = carParams_; np.absLevel = s.absLevel; np.tcLevel = s.tcLevel; np.brakeBias = s.brakeBias;
                    car_.MutParams() = np; car_.ReInit();
                }
            }
            if (rescanReq_.exchange(false)) input_.Rescan();
            {
                std::lock_guard<std::mutex> g(cmdM_);
                if (detectReq_ != Input::Detect::None) { input_.StartDetect(detectReq_); detectReq_ = Input::Detect::None; }
            }
            double carRot = car_.Params().wheelRotation;
            InputFrame in = input_.Poll(dt, s.ctl, carRot);
            detecting_ = input_.Detecting();
            {
                ControlsConfig c = s.ctl;
                if (input_.DetectFinished(c)) {
                    s.ctl = c;
                    std::lock_guard<std::mutex> g(setM_); set_.ctl = c; bindingsChanged_ = true;
                }
            }
            // edge-triggered buttons
            bool doReset = resetReq_.exchange(false) || (in.reset && !prevReset);
            prevReset = in.reset;
            auto edge = [](bool now, bool& prev) { bool e = now && !prev; prev = now; return e; };
            int absL = s.absLevel, tcL = s.tcLevel;
            if (edge(in.absUp, pAbsU)) absL = std::min(12, absL + 1);
            if (edge(in.absDown, pAbsD)) absL = std::max(0, absL - 1);
            if (edge(in.tcUp, pTcU)) tcL = std::min(12, tcL + 1);
            if (edge(in.tcDown, pTcD)) tcL = std::max(0, tcL - 1);
            if (absL != s.absLevel || tcL != s.tcLevel) {
                s.absLevel = absL; s.tcLevel = tcL; car_.SetAssists(absL, tcL);
                std::lock_guard<std::mutex> g(setM_); set_.absLevel = absL; set_.tcLevel = tcL; bindingsChanged_ = true;
            }

            if (doReset) {
                car_.Reset(track_->startPos, track_->startYaw);
                lastS = -1; halfway = false; lapStart = simTime_;
                std::lock_guard<std::mutex> g(stM_); st_.lapValid = false;
            }

            CarInput ci;
            ci.steer = Clamp(in.steerDeg / (carRot / 2), -1.0, 1.0);
            ci.throttle = in.throttle; ci.brake = in.brake; ci.clutch = in.clutch;
            ci.shiftUp = in.shiftUp; ci.shiftDown = in.shiftDown;
            if (autodrive_) ci = Autopilot(ci);
            bool paused = paused_;
            if (!paused) { car_.Step(ci, dt); simTime_ += dt; }

            GroundHit gh = track_->Query(car_.pos.x, car_.pos.z, car_.w[0].hint);
            // Recovery: put the car back on the track centre where it is (counted, lap invalidated) when it
            // is flipped (2 s), on the far side of a wall (0.5 s; walls are one-sided so this should not
            // happen), or - autopilot only - stuck (< 2 m/s for 3 s) or making no progress (< 15 m in 8 s).
            if (!paused) {
                bool flipped = car_.Up().y < 0.3;
                const TrackPoint& tp = track_->pts[gh.seg >= 0 ? gh.seg : 0];
                bool behind = gh.seg >= 0 && std::fabs(gh.t) > (gh.t > 0 ? tp.wallR : tp.wallL) + 1.2;
                flipTimer = flipped ? flipTimer + dt : 0;
                behindTimer = behind ? behindTimer + dt : 0;
                stuckTimer = autodrive_ && car_.tel.speed < 2.0 && simTime_ - lapStart > 8 ? stuckTimer + dt : 0;
                double ds = std::remainder(gh.s - progS, track_->length);
                if (ds > 15 || ds < -15) { progS = gh.s; progT = simTime_; }
                bool noProgress = autodrive_ && simTime_ - progT > 8;
                if (flipTimer > 2 || behindTimer > 0.5 || stuckTimer > 3 || noProgress) {
                    V3 fw; V3 p = track_->At(gh.s, 0, &fw);
                    car_.Reset(p, std::atan2(fw.x, fw.z));
                    flipTimer = behindTimer = stuckTimer = 0; progS = gh.s; progT = simTime_;
                    std::lock_guard<std::mutex> g(stM_); st_.resets++; st_.lapValid = false;
                }
            }

            // ---- lap timing ----
            double sNow = gh.s;
            if (lastS >= 0) {
                if (sNow > track_->length * 0.45 && sNow < track_->length * 0.55) halfway = true;
                if (lastS > track_->length - 60 && sNow < 60) { // crossed the line
                    if (halfway) {
                        double lap = simTime_ - lapStart;
                        std::lock_guard<std::mutex> g(stM_);
                        st_.lastLap = lap; st_.laps++;
                        if (st_.lapValid && (st_.bestLap <= 0 || lap < st_.bestLap)) st_.bestLap = lap;
                        st_.lapValid = true;
                    }
                    lapStart = simTime_; halfway = false; // a crossing without a full lap restarts the timer
                }
            } else lapStart = simTime_;
            lastS = sNow;

            // ---- force feedback ----
            double damp = 0;
            bool running = !paused && in.haveWheel;
            if (pulseReq_.exchange(false)) ffb_.TestPulse();
            if (calibReq_.exchange(false)) ffb_.Calibrate(in.steerDeg);
            double force = ffb_.Tick(s.ffb, car_, in.steerDeg, in.steerVelDps, carRot, running, dt, &damp);
            if (int cr = ffb_.TakeCalibResult()) {
                calibResult_ = cr;
                if (cr == 1 || cr == -1) { std::lock_guard<std::mutex> g(setM_); set_.ffb.dirSign = cr; s.ffb.dirSign = cr; bindingsChanged_ = true; }
            }
            if (input_.HaveFfb()) { input_.SetForce(force); input_.SetDamper(damp); }

            // ---- render snapshot ----
            RenderState r;
            r.time = QpcSeconds(); r.pos = car_.pos; r.rot = car_.rot; r.steerWheelDeg = car_.steerWheelDeg;
            for (int k = 0; k < 4; k++) { r.travel[k] = car_.w[k].travel; r.spin[k] = car_.w[k].spin; r.steer[k] = car_.w[k].steer; }
            if (havePrev && !paused) {
                V3 a = car_.rot.InvRot((car_.vel - prevVel) / dt);
                accS += (a - accS) * 0.02;
            }
            prevVel = car_.vel; havePrev = true;
            r.accelLocal = accS;
            Push(r);

            physAcc += QpcSeconds() - c0; rateN++;
            if (now - rateT >= 0.25 || rateN % 16 == 0) {
                std::lock_guard<std::mutex> g(stM_);
                st_.tel = car_.tel; st_.ffb = ffb_.Status(); st_.in = in;
                st_.lapTime = simTime_ - lapStart; st_.trackS = sNow; st_.trackT = gh.t; st_.predictedLap = predictedLap_; st_.autoTarget = autoTarget_; st_.lineErr = lineErr_;
                st_.absLevel = s.absLevel; st_.tcLevel = s.tcLevel; st_.paused = paused;
                st_.ffbDevice = input_.FfbName(); st_.haveFfb = input_.HaveFfb();
                for (int k = 0; k < 4; k++) {
                    const Wheel& w = car_.w[k];
                    st_.fz[k] = w.fz; st_.slipAngle[k] = w.alphaDeg; st_.slipRatio[k] = w.kappa; st_.rho[k] = w.rho;
                    st_.travelMm[k] = w.travel * 1000; st_.camber[k] = w.camberG; st_.surface[k] = w.surface;
                }
                if (now - rateT >= 0.25) {
                    st_.loopHz = rateN / (now - rateT); st_.physMs = physAcc / rateN * 1000;
                    rateT = now; rateN = 0; physAcc = 0;
                }
            }
        }
    }
    input_.StopForces();
    input_.Shutdown();
    if (timer) CloseHandle(timer);
    timeEndPeriod(1);
}
