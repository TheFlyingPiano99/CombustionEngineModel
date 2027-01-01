#pragma once
#include <algorithm>
#include <array>
#include <cmath>

namespace SimulatorSandbox {

// Column vectors, column-major matrices, and (x, y, z, w) quaternions.
// A product A * B applies B first, then A.
namespace common::linearalgebra {
    struct Vec3 {
        float x = 0, y = 0, z = 0;

        Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
        Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
        Vec3 operator-() const { return {-x, -y, -z}; }
        Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
        Vec3& operator+=(const Vec3& o) { return *this = *this + o; }
        Vec3& operator-=(const Vec3& o) { return *this = *this - o; }
    };

    inline float dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
    inline Vec3 cross(const Vec3& a, const Vec3& b) {
        return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
    }
    inline float length(const Vec3& a) { return std::sqrt(dot(a, a)); }
    inline Vec3 normalize(const Vec3& a, const Vec3& fallback = {0, 1, 0}) {
        const float l = length(a);
        return l > 1e-9f ? a * (1 / l) : fallback;
    }
    inline Vec3 lerp(const Vec3& a, const Vec3& b, float t) { return a + (b - a) * t; }

    struct Quat {
        float x = 0, y = 0, z = 0, w = 1;

        Quat operator*(const Quat& o) const {
            return {w * o.x + x * o.w + y * o.z - z * o.y, w * o.y - x * o.z + y * o.w + z * o.x,
                    w * o.z + x * o.y - y * o.x + z * o.w, w * o.w - x * o.x - y * o.y - z * o.z};
        }
        Vec3 operator*(const Vec3& v) const {
            const Vec3 u{x, y, z};
            const Vec3 t = cross(u, v) * 2;
            return v + t * w + cross(u, t);
        }
        Quat conjugate() const { return {-x, -y, -z, w}; }
    };

    inline Quat normalize(const Quat& q) {
        const float l = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
        return l > 1e-12f ? Quat{q.x / l, q.y / l, q.z / l, q.w / l} : Quat{};
    }

    inline Quat axisAngle(const Vec3& axis, float angle) {
        const Vec3 a = normalize(axis);
        const float s = std::sin(0.5f * angle);
        return {a.x * s, a.y * s, a.z * s, std::cos(0.5f * angle)};
    }
    inline Quat rotateX(float angle) { return axisAngle({1, 0, 0}, angle); }
    inline Quat rotateY(float angle) { return axisAngle({0, 1, 0}, angle); }
    inline Quat rotateZ(float angle) { return axisAngle({0, 0, 1}, angle); }

    // The shortest rotation turning direction a into direction b.
    inline Quat fromTo(const Vec3& from, const Vec3& to) {
        const Vec3 a = normalize(from), b = normalize(to);
        const float c = dot(a, b);
        if (c < -0.999999f) {
            Vec3 axis = cross({1, 0, 0}, a);
            if (length(axis) < 1e-6f) {
                axis = cross({0, 1, 0}, a);
            }
            return axisAngle(axis, 3.14159265f);
        }
        const Vec3 v = cross(a, b);
        return normalize(Quat{v.x, v.y, v.z, 1 + c});
    }

    inline Quat slerp(Quat a, Quat b, float t) {
        float c = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
        if (c < 0) {
            b = {-b.x, -b.y, -b.z, -b.w};
            c = -c;
        }
        if (c > 0.9995f) {
            return normalize(Quat{a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t,
                                  a.w + (b.w - a.w) * t});
        }
        const float angle = std::acos(std::clamp(c, -1.0f, 1.0f));
        const float s = std::sin(angle);
        const float wa = std::sin((1 - t) * angle) / s, wb = std::sin(t * angle) / s;
        return {a.x * wa + b.x * wb, a.y * wa + b.y * wb, a.z * wa + b.z * wb, a.w * wa + b.w * wb};
    }

    // Rigid transform: rotation then translation, without scale.
    struct Transform {
        Vec3 translation;
        Quat rotation;

        Vec3 operator*(const Vec3& p) const { return rotation * p + translation; }
        Transform operator*(const Transform& child) const {
            return {rotation * child.translation + translation, normalize(rotation * child.rotation)};
        }
        Transform inverse() const {
            const Quat r = rotation.conjugate();
            return {r * -translation, r};
        }
    };

    namespace detail {
        template<int N>
        constexpr std::array<float, N * N> multiply(const std::array<float, N * N>& a,
                                                    const std::array<float, N * N>& b) {
            std::array<float, N * N> product{};
            for (int c = 0; c < N; ++c) {
                for (int row = 0; row < N; ++row) {
                    for (int k = 0; k < N; ++k) {
                        product[c * N + row] += a[k * N + row] * b[c * N + k];
                    }
                }
            }
            return product;
        }
    }

    struct Mat3 {
        std::array<float, 9> m{1, 0, 0, 0, 1, 0, 0, 0, 1};

        // Like quaternion-vector multiplication, this expects a unit quaternion.
        static constexpr Mat3 from(const Quat& q) {
            const float xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
            const float xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z, wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
            return {{1 - 2 * (yy + zz), 2 * (xy + wz), 2 * (xz - wy),
                     2 * (xy - wz), 1 - 2 * (xx + zz), 2 * (yz + wx),
                     2 * (xz + wy), 2 * (yz - wx), 1 - 2 * (xx + yy)}};
        }
        constexpr Mat3 operator*(const Mat3& o) const { return {detail::multiply<3>(m, o.m)}; }
        constexpr Vec3 operator*(const Vec3& v) const {
            return {m[0] * v.x + m[3] * v.y + m[6] * v.z,
                    m[1] * v.x + m[4] * v.y + m[7] * v.z,
                    m[2] * v.x + m[5] * v.y + m[8] * v.z};
        }
        constexpr Mat3 transpose() const {
            return {{m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]}};
        }
    };

    struct Mat4 {
        std::array<float, 16> m{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};

        static constexpr Mat4 from(const Transform& t) {
            const auto r = Mat3::from(t.rotation).m;
            return {{r[0], r[1], r[2], 0, r[3], r[4], r[5], 0, r[6], r[7], r[8], 0,
                     t.translation.x, t.translation.y, t.translation.z, 1}};
        }
        constexpr Mat4 operator*(const Mat4& o) const { return {detail::multiply<4>(m, o.m)}; }
        Vec3 point(const Vec3& p) const {
            return {m[0] * p.x + m[4] * p.y + m[8] * p.z + m[12], m[1] * p.x + m[5] * p.y + m[9] * p.z + m[13],
                    m[2] * p.x + m[6] * p.y + m[10] * p.z + m[14]};
        }
        Vec3 direction(const Vec3& d) const {
            return {m[0] * d.x + m[4] * d.y + m[8] * d.z, m[1] * d.x + m[5] * d.y + m[9] * d.z,
                    m[2] * d.x + m[6] * d.y + m[10] * d.z};
        }
    };
}

namespace linearalgebra = common::linearalgebra;

} // namespace SimulatorSandbox
