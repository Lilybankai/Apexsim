#include "sim.h"
#include "../audio/audio_frame.h"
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
    r.headD = a.headD + (b.headD - a.headD) * u;
    r.vibPitch = Lerp(a.vibPitch, b.vibPitch, u); r.vibRoll = Lerp(a.vibRoll, b.vibRoll, u); r.vibHeave = Lerp(a.vibHeave, b.vibHeave, u);
    r.bodyRoll = Lerp(a.bodyRoll, b.bodyRoll, u); r.bodyPitch = Lerp(a.bodyPitch, b.bodyPitch, u);
    r.stabPitch = Lerp(a.stabPitch, b.stabPitch, u); r.stabRoll = Lerp(a.stabRoll, b.stabRoll, u);
    return r;
}


// Personal best on disk: "time\nbinSize\nn\nt0 t1 ...": lap time at every bin of track distance (delta trace).
static bool LoadBest(const std::string& path, double& t, std::vector<float>& trace) {
    if (path.empty()) return false;
    FILE* f = fopen(path.c_str(), "r"); if (!f) return false;
    double bin = 0; int n = 0; bool ok = fscanf(f, "%lf %lf %d", &t, &bin, &n) == 3 && t > 0 && n > 0 && n < 100000;
    trace.clear();
    for (int i = 0; ok && i < n; i++) { float x; if (fscanf(f, "%f", &x) != 1) { ok = false; break; } trace.push_back(x); }
    fclose(f);
    if (!ok) { t = 0; trace.clear(); }
    return ok;
}
static void SaveBest(const std::string& path, double t, const std::vector<float>& trace, double bin) {
    if (path.empty()) return;
    std::string tmp = path + ".tmp";
    FILE* f = fopen(tmp.c_str(), "w"); if (!f) return;
    fprintf(f, "%.4f %.1f %d\n", t, bin, (int)trace.size());
    for (size_t i = 0; i < trace.size(); i++) fprintf(f, "%.3f%c", trace[i], (i % 16 == 15) ? '\n' : ' ');
    fprintf(f, "\n"); fclose(f);
    MoveFileExA(tmp.c_str(), path.c_str(), MOVEFILE_REPLACE_EXISTING);
}

void Sim::Run() {
    timeBeginPeriod(1);
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
    HANDLE timer = CreateWaitableTimerExW(nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
    if (!timer) timer = CreateWaitableTimerW(nullptr, FALSE, nullptr);

    AppSettings s; CarParams cp;
    { std::lock_guard<std::mutex> g(setM_); s = set_; cp = carParams_; }
    input_.SetPassive(passiveInput_);
    input_.Init(hwnd_);
    // first run: steering = X axis of the force-feedback wheel
    if (!s.ctl.steer.Valid() && input_.FfbWheelPresent()) {
        s.ctl.steer.device = input_.FfbName(); s.ctl.steer.axis = 0; s.ctl.steer.rest = 0; s.ctl.steer.full = 32767;
        std::lock_guard<std::mutex> g(setM_); set_.ctl = s.ctl; bindingsChanged_ = true;
    }
    cp.brakeBias = s.brakeBias;
    car_.Init(cp, track_);
    car_.SetAssists(s.absLevel, s.tcLevel);
    car_.Reset(track_->startPos, track_->startYaw);
    if (startS_ >= 0) { V3 fw; V3 p = track_->At(startS_, 0, &fw); car_.Reset(p, std::atan2(fw.x, fw.z)); }

    const double dt = 0.001;
    double t0 = QpcSeconds();
    long long steps = 0;
    double rateT = t0; int rateN = 0; double physAcc = 0;
    bool prevReset = false, pAbsU = false, pAbsD = false, pTcU = false, pTcD = false;
    double lastS = -1; bool halfway = false; double lapStart = 0;
    double flipTimer = 0, stuckTimer = 0, behindTimer = 0, progS = 0, progT = 0;
    V3 prevVel; bool havePrev = false; V3 accS;
    // lap experience: personal best + delta trace, track limits
    const double kBin = 10.0;
    const int nBins = std::max(1, (int)std::ceil(track_->length / kBin));
    double pb = 0; std::vector<float> pbTrace, curTrace(nBins, -1.f);
    if (!LoadBest(bestFile_, pb, pbTrace) || (int)pbTrace.size() != nBins) { if ((int)pbTrace.size() != nBins) { pbTrace.clear(); } }
    { std::lock_guard<std::mutex> g(stM_); st_.pbLap = pb; }
    double offT = 0; bool cutThisLap = false;
    int lastSource = 2;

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

            bool restart = restartReq_.exchange(false);
            if (doReset || restart) {
                car_.Reset(track_->startPos, track_->startYaw);
                vsteer_.Reset(); ashift_.Reset(); head_.Reset(); vib_.Reset(); body_.Reset(); stab_.Reset();
                lastS = -1; halfway = false; lapStart = simTime_;
                std::fill(curTrace.begin(), curTrace.end(), -1.f); cutThisLap = false; offT = 0;
                std::lock_guard<std::mutex> g(stM_);
                // a reset to the grid starts a fresh timed lap from the line (standing start)
                st_.lapValid = true;
                if (restart) { st_.laps = 0; st_.lastLap = 0; st_.bestLap = 0; st_.cuts = 0; st_.resets = 0; st_.newPb = false; }
            }

            CarInput ci;
            if (in.haveWheel) ci.steer = Clamp(in.steerDeg / (carRot / 2), -1.0, 1.0);
            else {
                if (in.source == 2 || in.source == 3) lastSource = in.source;
                ci.steer = vsteer_.Update(in.steerTarget, in.source ? in.source : lastSource, car_, s.assist, dt);
                in.steerDeg = ci.steer * carRot / 2;
            }
            ci.throttle = in.throttle; ci.brake = in.brake; ci.clutch = in.clutch;
            ci.shiftUp = in.shiftUp; ci.shiftDown = in.shiftDown;
            bool autoShift = s.assist.autoShift == 1 || (s.assist.autoShift == 2 && !in.wheelBound);
            if (autoShift && !autodrive_ && !paused_) ashift_.Update(car_, ci, dt);
            if (autodrive_) {
                if (!ap_.Built(*track_)) ap_.Build(*track_, car_);
                ci = ap_.Drive(car_, ci);
            }
            bool paused = paused_;
            if (!paused) { car_.Step(ci, dt); simTime_ += dt; }
            if (audio_) { AudioFrameFromCar(car_, ci.throttle, af_, dt); af_.paused = paused; audio_->Push(af_); }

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
                    car_.Reset(p, std::atan2(fw.x, fw.z)); head_.Reset(); vib_.Reset(); body_.Reset(); stab_.Reset();
                    flipTimer = behindTimer = stuckTimer = 0; progS = gh.s; progT = simTime_;
                    std::lock_guard<std::mutex> g(stM_); st_.resets++; st_.lapValid = false;
                }
            }

            // ---- track limits: all four wheels beyond the white line + kerb (standard GT3 rule) ----
            if (!paused) {
                int out = 0;
                for (int k = 0; k < 4; k++) {
                    V3 wp = car_.pos + car_.rot.Rot(car_.w[k].hp);
                    GroundHit wh = track_->Query(wp.x, wp.z, car_.w[k].hint);
                    if (wh.seg < 0) { out++; continue; }
                    const TrackPoint& tp = track_->pts[wh.seg];
                    double edge = tp.halfWidth + (wh.t > 0 ? tp.kerbR : tp.kerbL);
                    if (std::fabs(wh.t) > edge + 0.16) out++;   // tyre centre beyond the edge by ~half a tread
                }
                offT = out == 4 ? offT + dt : 0;
                if (offT > 0.05 && !cutThisLap && lastS >= 0) {
                    cutThisLap = true;
                    std::lock_guard<std::mutex> g(stM_); st_.lapValid = false; st_.cuts++;
                }
            }
            // ---- lap timing + delta ----
            double sNow = gh.s;
            double lapT = simTime_ - lapStart;
            if (lastS >= 0) {
                if (sNow > track_->length * 0.45 && sNow < track_->length * 0.55) halfway = true;
                int bin = Clamp((int)(sNow / kBin), 0, nBins - 1);
                if (std::fabs(sNow - lastS) < 50 && curTrace[bin] < 0 && (halfway || sNow < track_->length * 0.5)) curTrace[bin] = (float)lapT;
                if (lastS > track_->length - 60 && sNow < 60) { // crossed the line
                    if (halfway) {
                        double lap = lapT;
                        std::lock_guard<std::mutex> g(stM_);
                        st_.lastLap = lap; st_.laps++;
                        st_.lastLapValid = st_.lapValid;
                        st_.newPb = false;
                        if (st_.lapValid && (st_.bestLap <= 0 || lap < st_.bestLap)) st_.bestLap = lap;
                        if (st_.lapValid && !autodrive_ && (pb <= 0 || lap < pb)) {
                            // fill bins the car skipped (fast / resets) by interpolation, then save
                            std::vector<float> tr = curTrace; float prev = 0; int prevI = -1;
                            for (int i = 0; i < nBins; i++) if (tr[i] >= 0) {
                                for (int j = prevI + 1; j < i; j++) tr[j] = prev + (tr[i] - prev) * (float)(j - prevI) / (float)(i - prevI);
                                prev = tr[i]; prevI = i;
                            }
                            for (int j = prevI + 1; j < nBins; j++) tr[j] = prev + ((float)lap - prev) * (float)(j - prevI) / (float)(nBins - prevI);
                            pb = lap; pbTrace = tr; st_.pbLap = pb; st_.newPb = true;
                            SaveBest(bestFile_, pb, pbTrace, kBin);
                        }
                        st_.lapValid = true;
                    }
                    lapStart = simTime_; halfway = false; // a crossing without a full lap restarts the timer
                    std::fill(curTrace.begin(), curTrace.end(), -1.f); cutThisLap = false;
                    lapT = 0;
                }
            } else lapStart = simTime_;
            lastS = sNow;
            double delta = 0; bool haveDelta = false;
            if (!pbTrace.empty() && (halfway || sNow < track_->length * 0.5)) {
                double fb = Clamp(sNow / kBin, 0.0, nBins - 1.0); int b0 = (int)fb, b1 = std::min(b0 + 1, nBins - 1);
                double ref = pbTrace[b0] + (pbTrace[b1] - pbTrace[b0]) * (fb - b0);
                delta = lapT - ref; haveDelta = std::fabs(delta) < 60;
            }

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
            // timestamp = the wall-clock time this tick is due (t0 + steps x dt), not the time it was computed:
            // after a late wake-up the loop runs 2-3 ticks back to back within ~50 us, and stamping them "now"
            // squeezed 2-3 ms of motion into 50 us, so the interpolated pose jumped by up to a millisecond of
            // travel (6 cm at 220 km/h, 0.06 deg at 60 deg/s of yaw): a judder that is worst while cornering.
            r.time = t0 + steps * dt; r.pos = car_.pos; r.rot = car_.rot; r.steerWheelDeg = car_.steerWheelDeg;
            for (int k = 0; k < 4; k++) { r.travel[k] = car_.w[k].travel; r.spin[k] = car_.w[k].spin; r.steer[k] = car_.w[k].steer; }
            if (havePrev && !paused) {
                V3 a = car_.rot.InvRot((car_.vel - prevVel) / dt);
                accS += (a - accS) * 0.02;
            }
            prevVel = car_.vel; havePrev = true;
            r.accelLocal = accS;
            head_.Step(car_.vel, car_.angVel, car_.rot, V3{cp.eyeX, cp.eyeY, cp.eyeZ}, dt, paused);
            r.headD = head_.d;
            // camera vibration source: high-passed suspension velocity (road texture, kerb ridges, bumps)
            {
                double e = 0;
                for (int k = 0; k < 4; k++) {
                    double tv = car_.w[k].travelVel;
                    tvLp_[k] += (tv - tvLp_[k]) * 0.06;          // ~10 Hz low-pass; the rest is "texture"
                    e += (tv - tvLp_[k]) * (tv - tvLp_[k]);
                }
                vibE_ += (e / 4 - vibE_) * 0.02;                 // ~50 ms energy envelope
                r.vibRoad = std::sqrt(vibE_);
            }
            {   // physically driven camera vibration (head_motion.h ChassisVib)
                vib_.Step(car_.vel, car_.angVel, car_.rot, V3{cp.eyeX, cp.eyeY, cp.eyeZ}, dt, paused);
                double fsw[4]; for (int k = 0; k < 4; k++) fsw[k] = car_.w[k].fsAvg;
                vib_.StepWheels(fsw, dt, paused);
                r.vibPitch = vib_.pitchLf; r.vibRoll = vib_.rollLf; r.vibHeave = vib_.heave + vib_.buzzH;
                double trv[4]; for (int k = 0; k < 4; k++) trv[k] = car_.w[k].travel;
                if (!paused) body_.Step(trv, 0.5 * (car_.Params().front.track + car_.Params().rear.track), car_.Params().wheelbase, dt);
                stab_.Step(car_.angVel, car_.rot, dt, paused);
                r.bodyRoll = body_.roll; r.bodyPitch = body_.pitch; r.stabPitch = stab_.pitch; r.stabRoll = stab_.roll;
            }
            r.rpm = car_.tel.rpm; r.throttle = car_.tel.thrEff; r.speed = car_.tel.speed;
            Push(r);

            physAcc += QpcSeconds() - c0; rateN++;
            if (now - rateT >= 0.25 || rateN % 16 == 0) {
                std::lock_guard<std::mutex> g(stM_);
                st_.tel = car_.tel; st_.ffb = ffb_.Status(); st_.in = in;
                st_.lapTime = simTime_ - lapStart; st_.trackS = sNow; st_.trackT = gh.t; st_.predictedLap = ap_.predictedLap; st_.predictedFullLap = ap_.predictedFullLap;
                st_.autoTarget = ap_.target; st_.lineErr = ap_.lineErr;
                st_.absLevel = s.absLevel; st_.tcLevel = s.tcLevel; st_.paused = paused;
                st_.delta = delta; st_.haveDelta = haveDelta; st_.offTrackT = offT;
                st_.steerLimit = vsteer_.LockLimit(); st_.autoShiftOn = autoShift;
                st_.ffbDevice = input_.FfbName(); st_.haveFfb = input_.FfbWheelPresent(); st_.ffbState = (int)input_.GetFfbState();
                for (int k = 0; k < 4; k++) {
                    const Wheel& w = car_.w[k];
                    st_.fz[k] = w.fz; st_.slipAngle[k] = w.alphaDeg; st_.slipRatio[k] = w.kappa; st_.rho[k] = w.rho;
                    st_.travelMm[k] = w.travel * 1000; st_.camber[k] = w.camberG; st_.surface[k] = w.surface;
                    st_.tempSurf[k] = w.tempSurf; st_.tempCore[k] = w.tempCore; st_.pressure[k] = w.pressure; st_.gripT[k] = w.gripT;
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
