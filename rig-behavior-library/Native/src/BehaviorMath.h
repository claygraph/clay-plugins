/**
 * @file BehaviorMath.h
 * @brief Standalone C++20 3D math primitives for clay.rig.behavior_library.
 *
 * Binary-compatible with ClayVec3, ClayQuat, and ClayTransform in clay_abi.h
 * with zero internal host dependencies.
 *
 * Licensed under the MIT License.
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <type_traits>

namespace clay::ext::behavior_library {

inline constexpr float kMathPi = 3.14159265358979323846f;
inline constexpr float kMathHalfPi = kMathPi * 0.5f;
inline constexpr float kMathTwoPi = kMathPi * 2.0f;
inline constexpr float kMathEpsilon = 1.0e-5f;

inline constexpr float DegreesToRadians(float degrees) {
    return degrees * (kMathPi / 180.0f);
}

inline constexpr float RadiansToDegrees(float radians) {
    return radians * (180.0f / kMathPi);
}

inline bool IsFinite(float value) { return std::isfinite(value); }
inline bool IsFinite(double value) { return std::isfinite(value); }

inline float Clamp01(float value) {
    return IsFinite(value) ? std::clamp(value, 0.0f, 1.0f) : 0.0f;
}

inline double Clamp01(double value) {
    return IsFinite(value) ? std::clamp(value, 0.0, 1.0) : 0.0;
}

template <typename T>
constexpr T Clamp01(T value) {
    return std::clamp(value, T{0}, T{1});
}

struct Vec3 {
    float x = 0.0f, y = 0.0f, z = 0.0f;

    constexpr Vec3() = default;
    constexpr Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}

    constexpr Vec3 operator+() const { return *this; }
    constexpr Vec3 operator-() const { return {-x, -y, -z}; }
    constexpr Vec3 operator+(Vec3 r) const { return {x + r.x, y + r.y, z + r.z}; }
    constexpr Vec3 operator-(Vec3 r) const { return {x - r.x, y - r.y, z - r.z}; }
    constexpr Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
    constexpr Vec3 operator*(Vec3 r) const { return {x * r.x, y * r.y, z * r.z}; }
    constexpr Vec3 operator/(float s) const { return {x / s, y / s, z / s}; }
    constexpr Vec3 operator/(Vec3 r) const { return {x / r.x, y / r.y, z / r.z}; }

    Vec3& operator+=(Vec3 r) { x += r.x; y += r.y; z += r.z; return *this; }
    Vec3& operator-=(Vec3 r) { x -= r.x; y -= r.y; z -= r.z; return *this; }
    Vec3& operator*=(float s) { x *= s; y *= s; z *= s; return *this; }
    Vec3& operator/=(float s) { x /= s; y /= s; z /= s; return *this; }

    constexpr bool operator==(Vec3 r) const { return x == r.x && y == r.y && z == r.z; }
    constexpr bool operator!=(Vec3 r) const { return !(*this == r); }

    constexpr float dot(Vec3 r) const { return x * r.x + y * r.y + z * r.z; }
    constexpr Vec3 cross(Vec3 r) const {
        return {y * r.z - z * r.y, z * r.x - x * r.z, x * r.y - y * r.x};
    }
    constexpr float lengthSq() const { return x * x + y * y + z * z; }
    float length() const { return std::sqrt(lengthSq()); }
    Vec3 normalized() const {
        const float len = length();
        return (len > 1e-8f) ? (*this) / len : Vec3{};
    }
    Vec3& normalize() {
        const float len = length();
        if (len > 1e-8f) { x /= len; y /= len; z /= len; }
        return *this;
    }
    float distance(Vec3 r) const { return (*this - r).length(); }
    float distanceSqr(Vec3 r) const { return (*this - r).lengthSq(); }
    static Vec3 lerp(Vec3 a, Vec3 b, float t) { return a + (b - a) * t; }
};

inline Vec3 operator*(float s, Vec3 v) { return v * s; }

inline bool IsFinite(Vec3 value) {
    return IsFinite(value.x) && IsFinite(value.y) && IsFinite(value.z);
}

inline Vec3 NormalizeOr(Vec3 value, Vec3 fallback, float epsilon = 1.0e-6f) {
    const float lengthSq = value.lengthSq();
    if (lengthSq > epsilon * epsilon)
        return value / std::sqrt(lengthSq);
    const float fallbackLengthSq = fallback.lengthSq();
    if (fallbackLengthSq > epsilon * epsilon)
        return fallback / std::sqrt(fallbackLengthSq);
    return {};
}

inline Vec3 NormalizeOr(Vec3 value,
                        Vec3 fallback,
                        Vec3 defaultValue,
                        float epsilon = 1.0e-6f) {
    const Vec3 normalized = NormalizeOr(value, fallback, epsilon);
    if (normalized.lengthSq() > epsilon * epsilon)
        return normalized;
    return NormalizeOr(defaultValue, {}, epsilon);
}

inline Vec3 NormalizeOr(Vec3 value) {
    return NormalizeOr(value, {0.0f, 1.0f, 0.0f}, {0.0f, 1.0f, 0.0f});
}

inline Vec3 ProjectOnPlane(Vec3 value, Vec3 planeNormal) {
    return value - planeNormal * value.dot(planeNormal);
}

struct Mat4 {
    float m[16] = {
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    };

    static constexpr Mat4 identity() { return {}; }
};

struct Quat {
    float x = 0.0f, y = 0.0f, z = 0.0f, w = 1.0f;

    constexpr Quat() = default;
    constexpr Quat(float x_, float y_, float z_, float w_)
        : x(x_), y(y_), z(z_), w(w_) {}

    static constexpr Quat identity() { return {0.0f, 0.0f, 0.0f, 1.0f}; }

    Quat conjugated() const { return {-x, -y, -z, w}; }
    float dot(Quat r) const { return x * r.x + y * r.y + z * r.z + w * r.w; }

    Quat normalized() const {
        const float len = std::sqrt(dot(*this));
        return (len > 1e-8f) ? Quat{x / len, y / len, z / len, w / len} : identity();
    }

    Quat operator*(Quat r) const {
        return {
            w * r.x + x * r.w + y * r.z - z * r.y,
            w * r.y - x * r.z + y * r.w + z * r.x,
            w * r.z + x * r.y - y * r.x + z * r.w,
            w * r.w - x * r.x - y * r.y - z * r.z
        };
    }

    static Quat fromAxisAngle(Vec3 axis, float angleRad) {
        const float halfAngle = angleRad * 0.5f;
        float s = std::sin(halfAngle);
        const float len = axis.length();
        if (len < 1e-8f)
            return identity();
        s /= len;
        return {axis.x * s, axis.y * s, axis.z * s, std::cos(halfAngle)};
    }

    static Quat fromEulerXYZ(Vec3 radians) {
        return ((fromAxisAngle({0.0f, 0.0f, 1.0f}, radians.z) *
                 fromAxisAngle({0.0f, 1.0f, 0.0f}, radians.y)) *
                fromAxisAngle({1.0f, 0.0f, 0.0f}, radians.x))
            .normalized();
    }

    static Quat slerpUnit(Quat a, Quat b, float t) {
        float d = a.dot(b);
        if (d < 0.0f) {
            b = {-b.x, -b.y, -b.z, -b.w};
            d = -d;
        }
        d = std::clamp(d, -1.0f, 1.0f);
        if (d > 0.9995f) {
            return Quat{
                a.x + t * (b.x - a.x),
                a.y + t * (b.y - a.y),
                a.z + t * (b.z - a.z),
                a.w + t * (b.w - a.w)
            }.normalized();
        }
        const float theta = std::acos(d);
        const float sinTheta = std::sin(theta);
        const float wa = std::sin((1.0f - t) * theta) / sinTheta;
        const float wb = std::sin(t * theta) / sinTheta;
        return Quat{
            wa * a.x + wb * b.x,
            wa * a.y + wb * b.y,
            wa * a.z + wb * b.z,
            wa * a.w + wb * b.w
        }.normalized();
    }

    static Quat slerp(Quat a, Quat b, float t) {
        return slerpUnit(a.normalized(), b.normalized(), t);
    }

    static Quat fromMatrix(const Mat4& matrix) {
        const float tr = matrix.m[0] + matrix.m[5] + matrix.m[10];
        Quat q;
        if (tr > 0.0f) {
            const float s = std::sqrt(tr + 1.0f) * 2.0f;
            q.w = 0.25f * s;
            q.x = (matrix.m[6] - matrix.m[9]) / s;
            q.y = (matrix.m[8] - matrix.m[2]) / s;
            q.z = (matrix.m[1] - matrix.m[4]) / s;
        } else if ((matrix.m[0] > matrix.m[5]) && (matrix.m[0] > matrix.m[10])) {
            const float s = std::sqrt(1.0f + matrix.m[0] - matrix.m[5] - matrix.m[10]) * 2.0f;
            q.w = (matrix.m[6] - matrix.m[9]) / s;
            q.x = 0.25f * s;
            q.y = (matrix.m[1] + matrix.m[4]) / s;
            q.z = (matrix.m[8] + matrix.m[2]) / s;
        } else if (matrix.m[5] > matrix.m[10]) {
            const float s = std::sqrt(1.0f + matrix.m[5] - matrix.m[0] - matrix.m[10]) * 2.0f;
            q.w = (matrix.m[8] - matrix.m[2]) / s;
            q.x = (matrix.m[1] + matrix.m[4]) / s;
            q.y = 0.25f * s;
            q.z = (matrix.m[6] + matrix.m[9]) / s;
        } else {
            const float s = std::sqrt(1.0f + matrix.m[10] - matrix.m[0] - matrix.m[5]) * 2.0f;
            q.w = (matrix.m[1] - matrix.m[4]) / s;
            q.x = (matrix.m[8] + matrix.m[2]) / s;
            q.y = (matrix.m[6] + matrix.m[9]) / s;
            q.z = 0.25f * s;
        }
        return q.normalized();
    }
};

inline bool IsFinite(Quat value) {
    return IsFinite(value.x) && IsFinite(value.y) &&
           IsFinite(value.z) && IsFinite(value.w);
}

inline Vec3 Rotate(Quat q, Vec3 value) {
    q = q.normalized();
    const Vec3 u{q.x, q.y, q.z};
    return value +
           u.cross(value) * (2.0f * q.w) +
           u.cross(u.cross(value)) * 2.0f;
}

inline Quat FromToRotation(Vec3 from, Vec3 to) {
    const float fromLength = from.length();
    const float toLength = to.length();
    if (fromLength <= kMathEpsilon || toLength <= kMathEpsilon)
        return Quat::identity();

    from /= fromLength;
    to /= toLength;
    const float dot = std::clamp(from.dot(to), -1.0f, 1.0f);
    if (dot > 0.999999f)
        return Quat::identity();
    if (dot < -0.999999f) {
        Vec3 axis = Vec3{1.0f, 0.0f, 0.0f}.cross(from);
        if (axis.lengthSq() <= kMathEpsilon * kMathEpsilon)
            axis = Vec3{0.0f, 1.0f, 0.0f}.cross(from);
        return Quat::fromAxisAngle(axis, kMathPi).normalized();
    }
    const Vec3 cross = from.cross(to);
    return Quat{cross.x, cross.y, cross.z, 1.0f + dot}.normalized();
}

inline float SignedAngle(Vec3 from, Vec3 to, Vec3 axis) {
    from = ProjectOnPlane(from, axis).normalized();
    to = ProjectOnPlane(to, axis).normalized();
    if (from.lengthSq() <= kMathEpsilon * kMathEpsilon ||
        to.lengthSq() <= kMathEpsilon * kMathEpsilon ||
        axis.lengthSq() <= kMathEpsilon * kMathEpsilon) {
        return 0.0f;
    }
    axis = axis.normalized();
    const float sinValue = axis.dot(from.cross(to));
    const float cosValue = std::clamp(from.dot(to), -1.0f, 1.0f);
    return std::atan2(sinValue, cosValue);
}

struct Transform {
    Vec3 position{0.0f, 0.0f, 0.0f};
    Quat rotation{0.0f, 0.0f, 0.0f, 1.0f};
    Vec3 scale{1.0f, 1.0f, 1.0f};
};

inline bool IsFinite(const Transform& value) {
    return IsFinite(value.position) &&
           IsFinite(value.rotation) &&
           IsFinite(value.scale);
}

inline Transform CombineTransforms(const Transform& parent,
                                   const Transform& child) {
    Transform result;
    result.position =
        parent.position + Rotate(parent.rotation, parent.scale * child.position);
    result.rotation = (parent.rotation * child.rotation).normalized();
    result.scale = parent.scale * child.scale;
    return result;
}

inline Transform ToLocalTransform(const Transform& parent,
                                  const Transform& object) {
    const Quat inverse = parent.rotation.normalized().conjugated();
    Transform result;
    result.position =
        Rotate(inverse, object.position - parent.position) / parent.scale;
    result.rotation = (inverse * object.rotation).normalized();
    result.scale = object.scale / parent.scale;
    return result;
}

inline Transform BlendTransforms(const Transform& a,
                                 const Transform& b,
                                 float t) {
    Transform result;
    result.position = Vec3::lerp(a.position, b.position, t);
    result.rotation = Quat::slerp(a.rotation, b.rotation, t).normalized();
    result.scale = Vec3::lerp(a.scale, b.scale, t);
    return result;
}

static_assert(std::is_standard_layout_v<Vec3> && sizeof(Vec3) == 12);
static_assert(std::is_standard_layout_v<Quat> && sizeof(Quat) == 16);
static_assert(std::is_standard_layout_v<Transform> && sizeof(Transform) == 40);

} // namespace clay::ext::behavior_library
