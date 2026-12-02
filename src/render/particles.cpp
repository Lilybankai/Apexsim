#include "particles.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace {
enum { T_DUST = 0, T_SMOKE = 1, T_MOTE = 2 };
const V3 kWind{0.8 * 1.6, 0.0, 0.6 * 1.6};     // m/s, the renderer's wind direction (CbFrame wind) at a light breeze
const double kExposure = 1.0 / 100.0;           // streak length = relative velocity x this (matches the motion blur)
const double kMoteBox = 14.0, kMoteH = 5.0;     // motes live in a box around the eye (half size, height)
}

void Particles::Emit(const P& p) {
    if ((int)pool_.size() < maxP_) { pool_.push_back(p); return; }
    // full: replace the oldest-looking one (cheap: a random slot) so new effects still appear
    if (!pool_.empty()) pool_[rng_ % pool_.size()] = p;
}

void Particles::Update(Renderer& r, const RenderState& s, const CarParams& cp, const SimStatus& st) {
    const Quality& q = r.GetQuality();
    maxP_ = q.particleMax;
    const double t = s.time;
    double dt = lastT_ < 0 ? 0.0 : Clamp(t - lastT_, 0.0, 0.05);
    lastT_ = t;
    const V3 eye = r.Frame().views.empty() ? s.pos : r.Frame().views[0].eye;
    // car velocity from the interpolated pose (smoothed; a reset jumps: ignore steps > 120 m/s)
    if (havePos_ && dt > 1e-4) {
        V3 v = (s.pos - lastPos_) / dt;
        if (Len(v) < 120) vel_ = vel_ + (v - vel_) * std::min(1.0, dt / 0.05);
    }
    if (dt > 1e-4 || !havePos_) { lastPos_ = s.pos; havePos_ = true; }
    const double speed = Len(vel_);
    if (maxP_ <= 0) { pool_.clear(); motes_.clear(); r.SetParticles(nullptr, 0); return; }

    // ---- simulate ----
    for (size_t i = 0; i < pool_.size();) {
        P& p = pool_[i];
        p.age += (float)dt;
        if (p.age >= p.life) { p = pool_.back(); pool_.pop_back(); continue; }
        // drag toward the wind, a little buoyancy (smoke rises, dust settles slowly)
        double k = 1 - std::exp(-p.drag * dt);
        p.vel = p.vel + (kWind - p.vel) * k;
        p.vel.y += p.rise * dt;
        p.pos = p.pos + p.vel * dt;
        if (p.pos.y < p.groundY + 0.05) { p.pos.y = p.groundY + 0.05; if (p.vel.y < 0) p.vel.y = 0; }
        i++;
    }

    // ---- wheels: dust off the road, smoke when sliding ----
    if (dt > 0) {
        for (int w = 0; w < 4; w++) {
            const bool front = w < 2; const AxleParams& a = front ? cp.front : cp.rear;
            const double side = (w == 0 || w == 2) ? -1 : 1;
            const V3 cpos = s.pos + s.rot.Rot(V3{side * a.track * 0.5, -cp.cogHeight + 0.03, front ? cp.FrontAxleZ() : cp.RearAxleZ()});
            // APEXSIM_PARTTEST (inspection shots only): 1 = the left wheels run on dirt, 2 = the rear wheels lock / spin
            static const int partTest = [] { const char* e = std::getenv("APEXSIM_PARTTEST"); return e ? std::atoi(e) : 0; }();
            const bool loaded = st.fz[w] > 300;
            int surf = st.surface[w];
            if (partTest == 1 && (w == 0 || w == 2)) surf = SURF_DIRT;
            const double groundY = cpos.y - 0.03;
            // dust (grass / gravel / dirt)
            double rate = 0;
            if (loaded && speed > 2 && (surf == SURF_GRASS || surf == SURF_GRAVEL || surf == SURF_DIRT))
                rate = surf == SURF_GRASS ? 18 + 0.9 * speed : 40 + 2.2 * speed;
            emitAcc_[w][0] += rate * dt * (q.particleMax >= 2000 ? 1.0 : 0.6);
            while (emitAcc_[w][0] >= 1) {
                emitAcc_[w][0] -= 1;
                P p; p.type = T_DUST;
                p.pos = cpos + V3{R(-0.15f, 0.15f), R(0.0f, 0.2f), R(-0.15f, 0.15f)} - vel_ * (U() * dt);
                // thrown up and back, carried along a bit with the car (the tyre drags the air)
                p.vel = vel_ * R(0.15f, 0.45f) + V3{R(-1.5f, 1.5f), R(0.6f, 2.6f), R(-1.5f, 1.5f)} + s.rot.Rot({side * R(0.5f, 3.5f), 0, 0});
                p.r0 = R(0.15f, 0.35f); p.r1 = surf == SURF_GRASS ? R(0.9f, 1.8f) : R(1.4f, 3.2f);
                p.life = surf == SURF_GRASS ? R(1.0f, 2.0f) : R(2.0f, 4.0f);
                p.age = 0; p.opacity = surf == SURF_GRASS ? 0.2f : 0.3f; p.groundY = (float)groundY;
                p.tint = surf == SURF_GRASS ? 0.0f : (surf == SURF_GRAVEL ? 0.5f : 1.0f);
                p.drag = 1.6f; p.rise = -0.15f;
                Emit(p);
            }
            // tyre smoke (asphalt / kerb): lock-ups, wheelspin, big slides
            double slip = 0;
            if (loaded && speed > 3 && (surf == SURF_ASPHALT || surf == SURF_KERB)) {
                const double sr = std::fabs(st.slipRatio[w]), sa = std::fabs(st.slipAngle[w]);
                slip = Clamp((sr - 0.16) * 4.0, 0.0, 1.0) + Clamp((sa - 9.0) / 8.0, 0.0, 1.0);
            }
            if (partTest == 2 && w >= 2 && speed > 3) slip = 1.0;
            emitAcc_[w][1] += 70 * std::min(slip, 1.5) * dt;
            while (emitAcc_[w][1] >= 1) {
                emitAcc_[w][1] -= 1;
                P p; p.type = T_SMOKE;
                p.pos = cpos + V3{R(-0.12f, 0.12f), R(0.0f, 0.15f), R(-0.12f, 0.12f)} - vel_ * (U() * dt);
                p.vel = vel_ * R(0.25f, 0.55f) + V3{R(-0.8f, 0.8f), R(0.3f, 1.2f), R(-0.8f, 0.8f)};
                p.r0 = R(0.2f, 0.35f); p.r1 = R(1.8f, 3.4f); p.life = R(2.0f, 3.5f); p.age = 0;
                p.opacity = 0.30f; p.groundY = (float)groundY; p.tint = U(); p.drag = 1.2f; p.rise = 0.35f;
                Emit(p);
            }
        }
        // ---- dust drifting in the wind along the track edges ahead (faint, big, low) ----
        if (track_ && !track_->pts.empty()) {
            edgeAcc_ += dt * (q.particleMax >= 2000 ? 5.0 : 2.5) * Clamp(0.3 + speed / 40, 0.3, 1.5);
            while (edgeAcc_ >= 1) {
                edgeAcc_ -= 1;
                const double ahead = R(25, 160);
                GroundHit g0 = track_->Query(s.pos.x, s.pos.z);
                if (g0.seg < 0) break;
                // ahead along the car's direction of travel on the track
                V3 fw; track_->At(g0.s, 0, &fw);
                const double dir = Dot(fw, s.rot.Rot({0, 0, 1})) >= 0 ? 1 : -1;
                double sAt = g0.s + dir * ahead; if (sAt < 0) sAt += track_->length; if (sAt >= track_->length) sAt -= track_->length;
                GroundHit gc = track_->Query(track_->At(sAt, 0).x, track_->At(sAt, 0).z, g0.seg);
                const TrackPoint& tp = track_->pts[gc.seg >= 0 ? gc.seg : 0];
                const int sd = U() < 0.5f ? -1 : 1;
                const int surf = sd < 0 ? tp.surfL : tp.surfR;
                const double edge = tp.halfWidth + (sd < 0 ? tp.kerbL : tp.kerbR), wall = sd < 0 ? tp.wallL : tp.wallR;
                const double off = edge + R(0.3f, (float)std::max(0.6, std::min(7.0, wall - edge - 0.3)));
                V3 qp = track_->At(sAt, sd * off);
                GroundHit gq = track_->Query(qp.x, qp.z, gc.seg);
                P p; p.type = T_DUST;
                p.pos = V3{qp.x, gq.h + R(0.2f, 0.8f), qp.z};
                p.vel = kWind + V3{R(-0.4f, 0.4f), R(0.05f, 0.3f), R(-0.4f, 0.4f)};
                p.r0 = R(0.8f, 1.5f); p.r1 = R(2.5f, 4.5f); p.life = R(3.0f, 6.0f); p.age = 0;
                p.opacity = surf == SURF_GRASS ? 0.05f : 0.09f; p.groundY = (float)gq.h;
                p.tint = surf == SURF_GRASS ? 0.0f : 1.0f; p.drag = 0.8f; p.rise = 0.02f;
                Emit(p);
            }
        }
    }

    // ---- floating particulates around the eye (wrap around a box that follows the eye) ----
    const int nm = q.motes;
    auto inCar = [&](const V3& wpos) {
        V3 d = wpos - s.pos; V3 l{Dot(d, s.rot.Rot({1, 0, 0})), Dot(d, s.rot.Rot({0, 1, 0})), Dot(d, s.rot.Rot({0, 0, 1}))};
        return std::fabs(l.x) < 1.1 && l.y > -0.6 && l.y < 0.95 && l.z > -2.5 && l.z < 2.5;
    };
    if ((int)motes_.size() != nm) {
        motes_.resize(nm);
        for (auto& m : motes_) m = eye + V3{R(-1, 1) * kMoteBox, R(-0.3f, 1.0f) * kMoteH, R(-1, 1) * kMoteBox};
    }
    for (auto& m : motes_) {
        m = m + (kWind * 0.8 + V3{0, 0.05 * std::sin(t * 0.7 + m.x), 0}) * dt;
        V3 d = m - eye;
        bool wrapped = false;
        auto wrap = [&](double& c, double half) { if (c > half) { c -= 2 * half; wrapped = true; } else if (c < -half) { c += 2 * half; wrapped = true; } };
        wrap(d.x, kMoteBox); wrap(d.z, kMoteBox);
        if (d.y < -kMoteH * 0.4 || d.y > kMoteH) { d.y = R(-0.3f, 1.0f) * kMoteH; wrapped = true; }
        if (wrapped) { d.y = R(-0.3f, 1.0f) * kMoteH; }
        m = eye + d;
    }

    // ---- GPU list: 3 float4 per particle (pos, radius | opacity, type, tint, ground y | streak xyz, -) ----
    gpu_.clear();
    gpu_.reserve((pool_.size() + motes_.size()) * 12);
    auto push = [&](const V3& p, double rad, double op, int type, double tint, double gy, const V3& streak) {
        const float v[12] = {(float)p.x, (float)p.y, (float)p.z, (float)rad, (float)op, (float)type, (float)tint, (float)gy,
                             (float)streak.x, (float)streak.y, (float)streak.z, 0};
        gpu_.insert(gpu_.end(), v, v + 12);
    };
    for (const P& p : pool_) {
        const double f = p.age / p.life;
        const double rad = p.r0 + (p.r1 - p.r0) * std::sqrt(f);
        const double op = p.opacity * Smoothstep(0.0, 0.08, f) * (1 - Smoothstep(0.45, 1.0, f));
        push(p.pos, rad, op, p.type, p.tint, p.groundY, (p.vel - vel_) * kExposure);
    }
    for (const V3& m : motes_) {
        if (inCar(m)) continue;
        push(m, 0.004, 0.9, T_MOTE, 0, -1e4, (kWind * 0.8 - vel_) * kExposure);
    }
    r.SetParticles(gpu_.empty() ? nullptr : gpu_.data(), (int)(gpu_.size() / 12));
}
