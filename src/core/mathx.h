#pragma once
// Small math library.
// Convention everywhere (physics + render): left-handed, X = right, Y = up, Z = forward.
// With this convention a positive rotation about +Y (yaw) turns +Z toward +X (i.e. turns right).
#include <cmath>
#include <algorithm>

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

template <class T> inline T Clamp(T v, T lo, T hi) { return v < lo ? lo : (v > hi ? hi : v); }
template <class T> inline T Lerp(T a, T b, double t) { return a + (b - a) * t; }
inline double Sgn(double v) { return v > 0 ? 1.0 : (v < 0 ? -1.0 : 0.0); }
inline double Smoothstep(double e0, double e1, double x) { double t = Clamp((x - e0) / (e1 - e0), 0.0, 1.0); return t * t * (3 - 2 * t); }

struct V3 {
    double x = 0, y = 0, z = 0;
    V3() = default;
    constexpr V3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}
    V3 operator+(const V3& b) const { return {x + b.x, y + b.y, z + b.z}; }
    V3 operator-(const V3& b) const { return {x - b.x, y - b.y, z - b.z}; }
    V3 operator-() const { return {-x, -y, -z}; }
    V3 operator*(double s) const { return {x * s, y * s, z * s}; }
    V3 operator/(double s) const { return {x / s, y / s, z / s}; }
    V3& operator+=(const V3& b) { x += b.x; y += b.y; z += b.z; return *this; }
    V3& operator-=(const V3& b) { x -= b.x; y -= b.y; z -= b.z; return *this; }
    V3& operator*=(double s) { x *= s; y *= s; z *= s; return *this; }
};
inline V3 operator*(double s, const V3& v) { return v * s; }
inline double Dot(const V3& a, const V3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 Cross(const V3& a, const V3& b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline double Len(const V3& v) { return std::sqrt(Dot(v, v)); }
inline V3 Norm(const V3& v) { double l = Len(v); return l > 1e-12 ? v / l : V3{0, 0, 0}; }

struct Quat {
    double w = 1, x = 0, y = 0, z = 0;
    static Quat AxisAngle(const V3& a, double ang) { V3 n = Norm(a); double s = std::sin(ang / 2); return {std::cos(ang / 2), n.x * s, n.y * s, n.z * s}; }
    Quat operator*(const Quat& b) const {
        return {w * b.w - x * b.x - y * b.y - z * b.z,
                w * b.x + x * b.w + y * b.z - z * b.y,
                w * b.y - x * b.z + y * b.w + z * b.x,
                w * b.z + x * b.y - y * b.x + z * b.w};
    }
    Quat Conj() const { return {w, -x, -y, -z}; }
    // rotate vector (body -> world)
    V3 Rot(const V3& v) const {
        V3 q{x, y, z};
        V3 t = Cross(q, v) * 2.0;
        return v + t * w + Cross(q, t);
    }
    V3 InvRot(const V3& v) const { return Conj().Rot(v); }
    void Normalize() { double l = std::sqrt(w * w + x * x + y * y + z * z); w /= l; x /= l; y /= l; z /= l; }
};
// NOTE on handedness: Rot() uses the standard Hamilton formula with our Cross(). Because Cross()
// is the same formula in either handedness, a quaternion about +Y with positive angle maps +Z to +X
// when interpreted with our "Cross(Y,Z) = X" convention. All code uses Rot()/Cross() consistently.

inline Quat Slerp(Quat a, Quat b, double t) {
    double d = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
    if (d < 0) { b = {-b.w, -b.x, -b.y, -b.z}; d = -d; }
    if (d > 0.9995) {
        Quat r{a.w + (b.w - a.w) * t, a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t};
        r.Normalize(); return r;
    }
    double th = std::acos(d), s = std::sin(th);
    double wa = std::sin((1 - t) * th) / s, wb = std::sin(t * th) / s;
    return {a.w * wa + b.w * wb, a.x * wa + b.x * wb, a.y * wa + b.y * wb, a.z * wa + b.z * wb};
}

// ---- float types for rendering ----
struct F3 { float x = 0, y = 0, z = 0; F3() = default; constexpr F3(float a, float b, float c) : x(a), y(b), z(c) {} F3(const V3& v) : x((float)v.x), y((float)v.y), z((float)v.z) {} };
struct F4 { float x = 0, y = 0, z = 0, w = 0; };

// Row-major 4x4, row-vector convention (v * M), like DirectXMath. Uploaded transposed-free with
// HLSL "row_major" matrices.
struct M4 {
    float m[4][4] = {};
    static M4 Identity() { M4 r; for (int i = 0; i < 4; i++) r.m[i][i] = 1; return r; }
    M4 operator*(const M4& b) const {
        M4 r;
        for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) {
            float s = 0; for (int k = 0; k < 4; k++) s += m[i][k] * b.m[k][j]; r.m[i][j] = s;
        }
        return r;
    }
    // Rigid transform from rotation (body->world) + translation.
    static M4 FromRT(const Quat& q, const V3& t) {
        V3 X = q.Rot({1, 0, 0}), Y = q.Rot({0, 1, 0}), Z = q.Rot({0, 0, 1});
        M4 r = Identity();
        r.m[0][0] = (float)X.x; r.m[0][1] = (float)X.y; r.m[0][2] = (float)X.z;
        r.m[1][0] = (float)Y.x; r.m[1][1] = (float)Y.y; r.m[1][2] = (float)Y.z;
        r.m[2][0] = (float)Z.x; r.m[2][1] = (float)Z.y; r.m[2][2] = (float)Z.z;
        r.m[3][0] = (float)t.x; r.m[3][1] = (float)t.y; r.m[3][2] = (float)t.z;
        return r;
    }
    static M4 Translate(float x, float y, float z) { M4 r = Identity(); r.m[3][0] = x; r.m[3][1] = y; r.m[3][2] = z; return r; }
    static M4 Scale(float x, float y, float z) { M4 r = Identity(); r.m[0][0] = x; r.m[1][1] = y; r.m[2][2] = z; return r; }
};

// Inverse of a rigid transform built by FromRT (world->view).
inline M4 RigidInverse(const Quat& q, const V3& t) {
    Quat qi = q.Conj();
    V3 ti = qi.Rot(-t);
    return M4::FromRT(qi, ti);
}
