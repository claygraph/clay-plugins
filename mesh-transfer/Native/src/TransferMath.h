#pragma once

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace clay::transfer {

using Vec2 = clay::ext::Vec2;
using Vec3 = clay::ext::Vec3;
using Vec4 = clay::ext::Vec4;
using Quat = clay::ext::Quat;
using Mat4 = clay::ext::Mat4;
using BoundingBox3 = clay::ext::BBox3;
using Ray = clay::ext::Ray;
using Color4 = clay::ext::Color4;

inline bool IsFinite(Vec3 v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

inline bool IsFinite(Vec2 v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y);
}

inline Vec3 SafeNormalize(Vec3 v, Vec3 fallback = Vec3::Zero()) noexcept {
    const float lenSq = v.LengthSq();
    if (lenSq > 1.0e-24f) {
        return v / std::sqrt(lenSq);
    }
    return fallback;
}

inline Vec3 Rotate(const Quat& q, Vec3 v) noexcept {
    return q.Rotate(v);
}

inline Quat FromToRotation(Vec3 from, Vec3 to) noexcept {
    return Quat::FromToRotation(from, to);
}

inline float DistanceSqToPoint(const BoundingBox3& box, Vec3 p) noexcept {
    if (!box.IsValid()) {
        return std::numeric_limits<float>::infinity();
    }
    const float dx = p.x < box.min.x ? (box.min.x - p.x) : (p.x > box.max.x ? (p.x - box.max.x) : 0.0f);
    const float dy = p.y < box.min.y ? (box.min.y - p.y) : (p.y > box.max.y ? (p.y - box.max.y) : 0.0f);
    const float dz = p.z < box.min.z ? (box.min.z - p.z) : (p.z > box.max.z ? (p.z - box.max.z) : 0.0f);
    return dx * dx + dy * dy + dz * dz;
}

} // namespace clay::transfer
