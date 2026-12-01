#include "sim.h"
#include <timeapi.h>
#include <cmath>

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

// Speed profile along the centreline: corner limit from curvature (with downforce), then a backward
// pass for braking and a forward pass for traction-limited acceleration.
void Sim::BuildSpeedProfile() {
    const Track& t = *track_;
    const CarParams& p = car_.Params();
    int n = (int)t.pts.size();
    const double mu = 1.30, G = 9.81, ka = 0.5 * p.airDensity * p.clA / p.mass, aBrake = 12.5, aAcc = 7.0;
    std::vector<double> v(n);
    for (int i = 0; i < n; i++) {
        double kk = 0;
        for (int k = -3; k <= 3; k++) kk = std::max(kk, std::fabs(t.curv[(i + k + n) % n]));
        v[i] = kk > mu * ka + 1e-6 ? std::min(85.0, std::sqrt(mu * G / (kk - mu * ka))) : 85.0;
    }
    double ds = t.length / n;
    for (int pass = 0; pass < 2; pass++) {
        for (int i = n - 1; i >= 0; i--) v[i] = std::min(v[i], std::sqrt(v[(i + 1) % n] * v[(i + 1) % n] + 2 * aBrake * ds));
        for (int i = 0; i < n; i++) v[i] = std::min(v[i], std::sqrt(v[(i - 1 + n) % n] * v[(i - 1 + n) % n] + 2 * aAcc * ds));
    }
    vProfile_ = v;
}

// Simple autopilot (testing / lap-time validation): pure pursuit on the centreline, speed from a
// curvature + braking look-ahead, automatic shifting. Drives the centreline, so it is not a fast line.
CarInput Sim::Autopilot(const CarInput& base) {
    CarInput ci = base;
    const Car& c = car_;
    GroundHit g = track_->Query(c.pos.x, c.pos.z, c.w[0].hint);
    double v = std::max(0.0, Dot(c.vel, c.Fwd()));
    const CarParams& p = c.Params();
    // steering
    double Ld = 7 + 0.35 * v;
    V3 tgt = track_->At(g.s + Ld, 0);
    V3 d = tgt - c.pos;
    double lx = Dot(d, c.Right()), lz = Dot(d, c.Fwd());
    double k = 2 * lx / std::max(1.0, lx * lx + lz * lz);
    // feed-forward from the track curvature at the look-ahead point + understeer allowance
    int n0 = (int)track_->pts.size();
    double kff = track_->curv[(int)((g.s + Ld * 0.5) / (track_->length / n0)) % n0];
    double delta = std::atan((k + 0.3 * kff) * p.wheelbase * (1 + 0.0012 * v * v / 10)) / kDeg;
    ci.steer = Clamp(delta * p.steerRatio / (p.wheelRotation / 2), -1.0, 1.0);
    // speed target from the precomputed profile, looked up slightly ahead
    int n = (int)track_->pts.size();
    if (vProfile_.size() != (size_t)n) BuildSpeedProfile();
    double step = track_->length / n;
    double vt = vProfile_[(int)((g.s + v * 0.25) / step) % n];
    if (g.surface >= SURF_GRASS) vt = std::min(vt, 20.0); // off track: rejoin gently
    double e = vt - v;
    ci.throttle = e > 0 ? Clamp(e * 0.25, 0.0, 1.0) : 0.0;
    ci.brake = e < -1.5 ? Clamp(-e * 0.12, 0.0, 1.0) : 0.0;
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
    double flipTimer = 0;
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

            // flipped / stuck -> reset after 2 s
            if (car_.Up().y < 0.3) { flipTimer += dt; if (flipTimer > 2) { car_.Reset(track_->startPos, track_->startYaw); flipTimer = 0; } }
            else flipTimer = 0;

            // ---- lap timing ----
            GroundHit gh = track_->Query(car_.pos.x, car_.pos.z, car_.w[0].hint);
            double sNow = gh.s;
            if (lastS >= 0) {
                if (sNow > track_->length * 0.45 && sNow < track_->length * 0.55) halfway = true;
                if (lastS > track_->length - 60 && sNow < 60 && halfway) {
                    double lap = simTime_ - lapStart;
                    std::lock_guard<std::mutex> g(stM_);
                    st_.lastLap = lap; st_.laps++;
                    if (st_.lapValid && (st_.bestLap <= 0 || lap < st_.bestLap)) st_.bestLap = lap;
                    st_.lapValid = true;
                    lapStart = simTime_; halfway = false;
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
                st_.lapTime = simTime_ - lapStart; st_.trackS = sNow; st_.trackT = gh.t;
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
