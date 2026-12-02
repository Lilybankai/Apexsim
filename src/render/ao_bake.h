#pragma once
// Per-vertex ambient occlusion / sky visibility baker (CPU, multithreaded): a uniform grid of triangles and
// 3D-DDA any-hit rays. Shared by the procedural cockpit and the glTF car model.
#include "mesh.h"
#include <vector>
#include <thread>
#include <atomic>
#include <algorithm>
#include <cmath>

namespace aobake {

// ---------------------------------------------------------------------------------------------
// AO / sky-visibility baker: uniform grid of triangles, 3D-DDA any-hit rays.
class AoBaker {
public:
    void Add(const MeshCPU& m) {
        for (size_t k = 0; k + 2 < m.i.size(); k += 3) {
            const F3 &a = m.v[m.i[k]].p, &b = m.v[m.i[k + 1]].p, &c = m.v[m.i[k + 2]].p;
            Tri t; t.a = a; t.e1 = {b.x - a.x, b.y - a.y, b.z - a.z}; t.e2 = {c.x - a.x, c.y - a.y, c.z - a.z};
            tris_.push_back(t);
        }
    }
    void Build(double cell) {
        mn_ = {1e9f, 1e9f, 1e9f}; F3 mx{-1e9f, -1e9f, -1e9f};
        auto grow = [&](F3 p) { mn_.x = std::min(mn_.x, p.x); mn_.y = std::min(mn_.y, p.y); mn_.z = std::min(mn_.z, p.z); mx.x = std::max(mx.x, p.x); mx.y = std::max(mx.y, p.y); mx.z = std::max(mx.z, p.z); };
        for (auto& t : tris_) { grow(t.a); grow({t.a.x + t.e1.x, t.a.y + t.e1.y, t.a.z + t.e1.z}); grow({t.a.x + t.e2.x, t.a.y + t.e2.y, t.a.z + t.e2.z}); }
        mn_ = {mn_.x - 0.01f, mn_.y - 0.01f, mn_.z - 0.01f};
        cell_ = (float)cell;
        n_[0] = std::max(1, (int)std::ceil((mx.x + 0.01f - mn_.x) / cell_));
        n_[1] = std::max(1, (int)std::ceil((mx.y + 0.01f - mn_.y) / cell_));
        n_[2] = std::max(1, (int)std::ceil((mx.z + 0.01f - mn_.z) / cell_));
        size_t nc = (size_t)n_[0] * n_[1] * n_[2];
        std::vector<uint32_t> cnt(nc + 1, 0);
        auto range = [&](const Tri& t, int lo[3], int hi[3]) {
            float bx[2][3] = {{1e9f, 1e9f, 1e9f}, {-1e9f, -1e9f, -1e9f}};
            F3 v[3] = {t.a, {t.a.x + t.e1.x, t.a.y + t.e1.y, t.a.z + t.e1.z}, {t.a.x + t.e2.x, t.a.y + t.e2.y, t.a.z + t.e2.z}};
            for (auto& q : v) { float c[3] = {q.x, q.y, q.z}; for (int a = 0; a < 3; a++) { bx[0][a] = std::min(bx[0][a], c[a]); bx[1][a] = std::max(bx[1][a], c[a]); } }
            float o[3] = {mn_.x, mn_.y, mn_.z};
            for (int a = 0; a < 3; a++) { lo[a] = std::clamp((int)((bx[0][a] - o[a]) / cell_), 0, n_[a] - 1); hi[a] = std::clamp((int)((bx[1][a] - o[a]) / cell_), 0, n_[a] - 1); }
        };
        for (auto& t : tris_) {
            int lo[3], hi[3]; range(t, lo, hi);
            for (int z = lo[2]; z <= hi[2]; z++) for (int y = lo[1]; y <= hi[1]; y++) for (int x = lo[0]; x <= hi[0]; x++) cnt[Cell(x, y, z) + 1]++;
        }
        for (size_t c = 0; c < nc; c++) cnt[c + 1] += cnt[c];
        start_ = cnt;
        list_.resize(cnt[nc]);
        std::vector<uint32_t> fill(cnt.begin(), cnt.end() - 1);
        for (uint32_t ti = 0; ti < tris_.size(); ti++) {
            int lo[3], hi[3]; range(tris_[ti], lo, hi);
            for (int z = lo[2]; z <= hi[2]; z++) for (int y = lo[1]; y <= hi[1]; y++) for (int x = lo[0]; x <= hi[0]; x++) list_[fill[Cell(x, y, z)]++] = ti;
        }
    }
    // Returns the hit distance (or tmax if nothing hit up to tmax).
    float Trace(F3 o, F3 d, float tmax, std::vector<uint32_t>& mail, uint32_t stamp) const {
        float org[3] = {o.x, o.y, o.z}, dir[3] = {d.x, d.y, d.z}, gmn[3] = {mn_.x, mn_.y, mn_.z};
        int c[3], step[3]; float tMax[3], tDel[3];
        for (int a = 0; a < 3; a++) {
            c[a] = (int)std::floor((org[a] - gmn[a]) / cell_);
            if (c[a] < 0 || c[a] >= n_[a]) return tmax;
            if (dir[a] > 1e-9f) { step[a] = 1; tMax[a] = (gmn[a] + (c[a] + 1) * cell_ - org[a]) / dir[a]; tDel[a] = cell_ / dir[a]; }
            else if (dir[a] < -1e-9f) { step[a] = -1; tMax[a] = (gmn[a] + c[a] * cell_ - org[a]) / dir[a]; tDel[a] = -cell_ / dir[a]; }
            else { step[a] = 0; tMax[a] = 1e30f; tDel[a] = 1e30f; }
        }
        float best = tmax;
        for (;;) {
            size_t cell = Cell(c[0], c[1], c[2]);
            for (uint32_t k = start_[cell]; k < start_[cell + 1]; k++) {
                uint32_t ti = list_[k];
                if (mail[ti] == stamp) continue;
                mail[ti] = stamp;
                float t = Hit(tris_[ti], o, d);
                if (t > 0 && t < best) best = t;
            }
            int a = tMax[0] < tMax[1] ? (tMax[0] < tMax[2] ? 0 : 2) : (tMax[1] < tMax[2] ? 1 : 2);
            if (tMax[a] > best) break;
            c[a] += step[a];
            if (c[a] < 0 || c[a] >= n_[a]) break;
            tMax[a] += tDel[a];
        }
        return best;
    }
    size_t TriCount() const { return tris_.size(); }

private:
    struct Tri { F3 a, e1, e2; };
    size_t Cell(int x, int y, int z) const { return ((size_t)z * n_[1] + y) * n_[0] + x; }
    static float Hit(const Tri& t, F3 o, F3 d) {
        F3 p{d.y * t.e2.z - d.z * t.e2.y, d.z * t.e2.x - d.x * t.e2.z, d.x * t.e2.y - d.y * t.e2.x};
        float det = t.e1.x * p.x + t.e1.y * p.y + t.e1.z * p.z;
        if (std::fabs(det) < 1e-12f) return -1;
        float inv = 1 / det;
        F3 s{o.x - t.a.x, o.y - t.a.y, o.z - t.a.z};
        float u = (s.x * p.x + s.y * p.y + s.z * p.z) * inv;
        if (u < 0 || u > 1) return -1;
        F3 q{s.y * t.e1.z - s.z * t.e1.y, s.z * t.e1.x - s.x * t.e1.z, s.x * t.e1.y - s.y * t.e1.x};
        float v = (d.x * q.x + d.y * q.y + d.z * q.z) * inv;
        if (v < 0 || u + v > 1) return -1;
        return (t.e2.x * q.x + t.e2.y * q.y + t.e2.z * q.z) * inv;
    }
    std::vector<Tri> tris_;
    std::vector<uint32_t> start_, list_;
    F3 mn_; float cell_ = 0.05f; int n_[3] = {1, 1, 1};
};

// Bake per-vertex local AO (col.a *= ao) and sky visibility (aux, unless aux < 0) for the given meshes.
inline void BakeAO(const AoBaker& bk, std::vector<MeshCPU*> meshes, int rays, float localR, float skyR, bool writeSky) {
    struct Job { MeshCPU* m; size_t v; };
    std::vector<Job> jobs;
    for (MeshCPU* m : meshes) for (size_t i = 0; i < m->v.size(); i++) jobs.push_back({m, i});
    std::vector<F3> dirs(rays);
    for (int k = 0; k < rays; k++) {   // Hammersley, cosine weighted (tangent space, z = normal)
        uint32_t b = (uint32_t)k; b = (b << 16) | (b >> 16); b = ((b & 0x55555555u) << 1) | ((b & 0xAAAAAAAAu) >> 1);
        b = ((b & 0x33333333u) << 2) | ((b & 0xCCCCCCCCu) >> 2); b = ((b & 0x0F0F0F0Fu) << 4) | ((b & 0xF0F0F0F0u) >> 4); b = ((b & 0x00FF00FFu) << 8) | ((b & 0xFF00FF00u) >> 8);
        double u1 = (k + 0.5) / rays, u2 = b * 2.3283064365386963e-10;
        double r = std::sqrt(u1), ph = 2 * kPi * u2;
        dirs[k] = {(float)(r * std::cos(ph)), (float)(r * std::sin(ph)), (float)std::sqrt(std::max(0.0, 1 - u1))};
    }
    std::atomic<size_t> next{0};
    int nt = std::clamp((int)std::thread::hardware_concurrency(), 1, 16);
    auto work = [&]() {
        std::vector<uint32_t> mail(bk.TriCount() + 1, 0);
        uint32_t stamp = 0;
        for (;;) {
            size_t j0 = next.fetch_add(256);
            if (j0 >= jobs.size()) break;
            for (size_t j = j0; j < std::min(jobs.size(), j0 + 256); j++) {
                Vertex& vx = jobs[j].m->v[jobs[j].v];
                V3 n{vx.n.x, vx.n.y, vx.n.z};
                if (Len(n) < 0.5) continue;
                n = Norm(n);
                V3 t = Norm(Cross(n, std::fabs(n.y) < 0.9 ? V3{0, 1, 0} : V3{1, 0, 0})), b = Cross(n, t);
                double rot = (std::fmod(jobs[j].v * 0.6180339887, 1.0)) * 2 * kPi;
                double cr = std::cos(rot), sr = std::sin(rot);
                F3 o{(float)(vx.p.x + n.x * 0.003), (float)(vx.p.y + n.y * 0.003), (float)(vx.p.z + n.z * 0.003)};
                double occ = 0, sky = 0;
                for (int k = 0; k < rays; k++) {
                    double dx = dirs[k].x * cr - dirs[k].y * sr, dy = dirs[k].x * sr + dirs[k].y * cr;
                    V3 d = t * dx + b * dy + n * (double)dirs[k].z;
                    F3 df{(float)d.x, (float)d.y, (float)d.z};
                    if (++stamp == 0) { std::fill(mail.begin(), mail.end(), 0); stamp = 1; }
                    float h = bk.Trace(o, df, skyR, mail, stamp);
                    if (h < localR) occ += 1.0 - 0.6 * (h / localR);   // nearer hits occlude more
                    if (h >= skyR) sky += 1;
                }
                occ /= rays; sky /= rays;
                double ao = Clamp(1.0 - 1.05 * occ, 0.12, 1.0);
                float a0 = ((vx.col >> 24) & 255) / 255.f;
                uint32_t a = (uint32_t)Clamp(a0 * ao * 255.0 + 0.5, 0.0, 255.0);
                vx.col = (vx.col & 0x00FFFFFFu) | (a << 24);
                if (writeSky && vx.aux >= 0) vx.aux = (float)sky;
            }
        }
    };
    std::vector<std::thread> th;
    for (int i = 0; i < nt; i++) th.emplace_back(work);
    for (auto& x : th) x.join();
}

}  // namespace aobake
