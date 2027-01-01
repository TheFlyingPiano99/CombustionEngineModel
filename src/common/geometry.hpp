#pragma once
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <numbers>

namespace SimulatorSandbox {

inline constexpr float PI = std::numbers::pi_v<float>;
inline constexpr float DEG2RAD = PI / 180.f, RAD2DEG = 180.f / PI;

struct Vector2 { float x, y; };
struct Vector3 { float x, y, z; };
struct Vector4 { float x, y, z, w; };
using Quaternion = Vector4;

constexpr Vector2 Vector2Add(Vector2 a, Vector2 b) { return {a.x+b.x,a.y+b.y}; }
constexpr Vector2 Vector2Subtract(Vector2 a, Vector2 b) { return {a.x-b.x,a.y-b.y}; }
constexpr Vector2 Vector2Scale(Vector2 a, float k) { return {a.x*k,a.y*k}; }
constexpr Vector2 Vector2Negate(Vector2 a) { return {-a.x,-a.y}; }
constexpr Vector2 Vector2Min(Vector2 a, Vector2 b) { return {std::min(a.x,b.x),std::min(a.y,b.y)}; }
constexpr Vector2 Vector2Max(Vector2 a, Vector2 b) { return {std::max(a.x,b.x),std::max(a.y,b.y)}; }
constexpr Vector2 Vector2Lerp(Vector2 a, Vector2 b, float t) { return Vector2Add(a,Vector2Scale(Vector2Subtract(b,a),t)); }
constexpr float Vector2DotProduct(Vector2 a, Vector2 b) { return a.x*b.x+a.y*b.y; }
constexpr float Vector2LengthSqr(Vector2 a) { return Vector2DotProduct(a,a); }
constexpr float Vector2DistanceSqr(Vector2 a, Vector2 b) { return Vector2LengthSqr(Vector2Subtract(a,b)); }
inline float Vector2Length(Vector2 a) { return std::sqrt(Vector2LengthSqr(a)); }
inline float Vector2Distance(Vector2 a, Vector2 b) { return std::sqrt(Vector2DistanceSqr(a,b)); }
inline Vector2 Vector2Normalize(Vector2 a) {
    const float len = Vector2Length(a);
    return len > 0 ? Vector2Scale(a,1/len) : Vector2{};
}
inline float Vector2Angle(Vector2 a, Vector2 b) { return std::atan2(a.x*b.y-a.y*b.x,Vector2DotProduct(a,b)); }
inline Vector2 Vector2Rotate(Vector2 a, float angle) {
    const float c = std::cos(angle), s = std::sin(angle);
    return {c*a.x-s*a.y,s*a.x+c*a.y};
}

constexpr Vector3 Vector3Add(Vector3 a, Vector3 b) { return {a.x+b.x,a.y+b.y,a.z+b.z}; }
constexpr Vector3 Vector3Subtract(Vector3 a, Vector3 b) { return {a.x-b.x,a.y-b.y,a.z-b.z}; }
constexpr Vector3 Vector3Scale(Vector3 a, float k) { return {a.x*k,a.y*k,a.z*k}; }
constexpr Vector3 Vector3Negate(Vector3 a) { return {-a.x,-a.y,-a.z}; }
constexpr Vector3 Vector3Multiply(Vector3 a, Vector3 b) { return {a.x*b.x,a.y*b.y,a.z*b.z}; }
constexpr Vector3 Vector3Divide(Vector3 a, Vector3 b) { return {a.x/b.x,a.y/b.y,a.z/b.z}; }
constexpr Vector3 Vector3Min(Vector3 a, Vector3 b) { return {std::min(a.x,b.x),std::min(a.y,b.y),std::min(a.z,b.z)}; }
constexpr Vector3 Vector3Max(Vector3 a, Vector3 b) { return {std::max(a.x,b.x),std::max(a.y,b.y),std::max(a.z,b.z)}; }
constexpr Vector3 Vector3Lerp(Vector3 a, Vector3 b, float t) { return Vector3Add(a,Vector3Scale(Vector3Subtract(b,a),t)); }
constexpr float Vector3DotProduct(Vector3 a, Vector3 b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
constexpr Vector3 Vector3CrossProduct(Vector3 a, Vector3 b) {
    return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};
}
constexpr float Vector3LengthSqr(Vector3 a) { return Vector3DotProduct(a,a); }
constexpr float Vector3DistanceSqr(Vector3 a, Vector3 b) { return Vector3LengthSqr(Vector3Subtract(a,b)); }
inline float Vector3Length(Vector3 a) { return std::sqrt(Vector3LengthSqr(a)); }
inline float Vector3Distance(Vector3 a, Vector3 b) { return std::sqrt(Vector3DistanceSqr(a,b)); }
inline Vector3 Vector3Normalize(Vector3 a) {
    const float len = Vector3Length(a);
    return len > 0 ? Vector3Scale(a,1/len) : Vector3{};
}
inline Vector3 Vector3Perpendicular(Vector3 a) {
    const float x = std::abs(a.x), y = std::abs(a.y), z = std::abs(a.z);
    if (x <= y && x <= z) return {0,a.z,-a.y};
    if (y <= z) return {-a.z,0,a.x};
    return {a.y,-a.x,0};
}

constexpr Vector4 Vector4Add(Vector4 a, Vector4 b) { return {a.x+b.x,a.y+b.y,a.z+b.z,a.w+b.w}; }
constexpr Vector4 Vector4Subtract(Vector4 a, Vector4 b) { return {a.x-b.x,a.y-b.y,a.z-b.z,a.w-b.w}; }
constexpr Vector4 Vector4Scale(Vector4 a, float k) { return {a.x*k,a.y*k,a.z*k,a.w*k}; }
constexpr Vector4 Vector4Lerp(Vector4 a, Vector4 b, float t) { return Vector4Add(a,Vector4Scale(Vector4Subtract(b,a),t)); }
inline bool closeComponent(float a, float b) {
    return std::abs(a-b) <= 1e-6f*std::max({1.f,std::abs(a),std::abs(b)});
}
inline bool Vector3Equals(Vector3 a, Vector3 b) {
    return closeComponent(a.x,b.x) && closeComponent(a.y,b.y) && closeComponent(a.z,b.z);
}
inline bool Vector4Equals(Vector4 a, Vector4 b) {
    return Vector3Equals({a.x,a.y,a.z},{b.x,b.y,b.z}) && closeComponent(a.w,b.w);
}

// Matrices have named fields in row order. GLSL uniform blocks use column order.
struct Matrix {
    float m0, m4, m8, m12;
    float m1, m5, m9, m13;
    float m2, m6, m10, m14;
    float m3, m7, m11, m15;
};
struct float16 { float v[16]; };
constexpr Matrix MatrixTranspose(Matrix a) {
    return {a.m0,a.m1,a.m2,a.m3, a.m4,a.m5,a.m6,a.m7, a.m8,a.m9,a.m10,a.m11, a.m12,a.m13,a.m14,a.m15};
}
constexpr float16 MatrixToFloatV(Matrix a) { return std::bit_cast<float16>(MatrixTranspose(a)); }
constexpr Matrix MatrixTranslate(float x, float y, float z) {
    return {1,0,0,x, 0,1,0,y, 0,0,1,z, 0,0,0,1};
}
constexpr Matrix MatrixIdentity() { return MatrixTranslate(0,0,0); }
constexpr Vector4 QuaternionTransform(Vector4 p, Matrix m) {
    return {m.m0*p.x+m.m4*p.y+m.m8*p.z+m.m12*p.w,
            m.m1*p.x+m.m5*p.y+m.m9*p.z+m.m13*p.w,
            m.m2*p.x+m.m6*p.y+m.m10*p.z+m.m14*p.w,
            m.m3*p.x+m.m7*p.y+m.m11*p.z+m.m15*p.w};
}
constexpr Vector3 Vector3Transform(Vector3 p, Matrix m) {
    const auto v = QuaternionTransform({p.x,p.y,p.z,1},m);
    return {v.x,v.y,v.z};
}
// Composition follows the scene graph's application order, first a and then b.
constexpr Matrix MatrixMultiply(Matrix a, Matrix b) {
    auto columns = std::bit_cast<std::array<Vector4,4>>(MatrixTranspose(a));
    for (auto& v : columns) v = QuaternionTransform(v,b);
    return MatrixTranspose(std::bit_cast<Matrix>(columns));
}
inline Matrix MatrixRotateX(float angle) {
    const float c = std::cos(angle), s = std::sin(angle);
    return {1,0,0,0, 0,c,-s,0, 0,s,c,0, 0,0,0,1};
}
inline Matrix MatrixRotateY(float angle) {
    const float c = std::cos(angle), s = std::sin(angle);
    return {c,0,s,0, 0,1,0,0, -s,0,c,0, 0,0,0,1};
}
inline Matrix MatrixRotateZ(float angle) {
    const float c = std::cos(angle), s = std::sin(angle);
    return {c,-s,0,0, s,c,0,0, 0,0,1,0, 0,0,0,1};
}
inline Matrix MatrixRotateXYZ(Vector3 r) {
    return MatrixMultiply(MatrixMultiply(MatrixRotateZ(r.z),MatrixRotateY(r.y)),MatrixRotateX(r.x));
}
inline Matrix MatrixRotate(Vector3 axis, float angle) {
    const auto [x,y,z] = Vector3Normalize(axis);
    const float c = std::cos(angle), s = std::sin(angle), t = 1-c;
    return {c+t*x*x,t*x*y-s*z,t*x*z+s*y,0,
            t*x*y+s*z,c+t*y*y,t*y*z-s*x,0,
            t*x*z-s*y,t*y*z+s*x,c+t*z*z,0, 0,0,0,1};
}
inline Vector3 Vector3RotateByAxisAngle(Vector3 v, Vector3 axis, float angle) {
    return Vector3Transform(v,MatrixRotate(axis,angle));
}
inline Matrix MatrixLookAt(Vector3 eye, Vector3 target, Vector3 up) {
    const auto z = Vector3Normalize(Vector3Subtract(eye,target));
    const auto x = Vector3Normalize(Vector3CrossProduct(up,z));
    const auto y = Vector3CrossProduct(z,x);
    return {x.x,x.y,x.z,-Vector3DotProduct(x,eye),
            y.x,y.y,y.z,-Vector3DotProduct(y,eye),
            z.x,z.y,z.z,-Vector3DotProduct(z,eye), 0,0,0,1};
}
inline Matrix MatrixPerspective(double fov, double aspect, double n, double f) {
    const double scale = 1/std::tan(fov/2);
    return {float(scale/aspect),0,0,0, 0,float(scale),0,0,
            0,0,float((f+n)/(n-f)),float(2*f*n/(n-f)), 0,0,-1,0};
}
inline Matrix MatrixOrtho(double l, double r, double b, double t, double n, double f) {
    return {float(2/(r-l)),0,0,float((r+l)/(l-r)), 0,float(2/(t-b)),0,float((t+b)/(b-t)),
            0,0,float(2/(n-f)),float((f+n)/(n-f)), 0,0,0,1};
}

inline Quaternion QuaternionInvert(Quaternion q) {
    const float norm = q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
    return norm > 0 ? Vector4Scale({-q.x,-q.y,-q.z,q.w},1/norm) : q;
}
inline Quaternion QuaternionFromVector3ToVector3(Vector3 a, Vector3 b) {
    a = Vector3Normalize(a);
    b = Vector3Normalize(b);
    auto v = Vector3CrossProduct(a,b);
    const float w = 1+Vector3DotProduct(a,b);
    if (w < 1e-6f) {
        v = Vector3Normalize(Vector3Perpendicular(a));
        return {v.x,v.y,v.z,0};
    }
    return Vector4Scale({v.x,v.y,v.z,w},1/std::sqrt(Vector3LengthSqr(v)+w*w));
}
inline Matrix QuaternionToMatrix(Quaternion q) {
    const auto [x,y,z,w] = q;
    return {1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w),0,
            2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w),0,
            2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y),0, 0,0,0,1};
}
inline Vector3 Vector3RotateByQuaternion(Vector3 v, Quaternion q) {
    return Vector3Transform(v,QuaternionToMatrix(q));
}
inline Quaternion QuaternionFromMatrix(Matrix m) {
    // Solve for the largest component first to avoid division by a small number.
    const std::array diagonal{1+m.m0-m.m5-m.m10,1-m.m0+m.m5-m.m10,
                              1-m.m0-m.m5+m.m10,1+m.m0+m.m5+m.m10};
    const auto largest = std::max_element(diagonal.begin(),diagonal.end());
    const float v = .5f*std::sqrt(*largest), k = .25f/v;
    switch (largest-diagonal.begin()) {
    case 0: return {v,k*(m.m4+m.m1),k*(m.m8+m.m2),k*(m.m6-m.m9)};
    case 1: return {k*(m.m4+m.m1),v,k*(m.m9+m.m6),k*(m.m8-m.m2)};
    case 2: return {k*(m.m8+m.m2),k*(m.m9+m.m6),v,k*(m.m1-m.m4)};
    default: return {k*(m.m6-m.m9),k*(m.m8-m.m2),k*(m.m1-m.m4),v};
    }
}

} // namespace SimulatorSandbox
