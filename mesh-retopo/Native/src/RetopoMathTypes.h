#pragma once

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <span>

namespace clay::retopo {

using clay::ext::Color4;
using clay::ext::Cross;
using clay::ext::DegToRad;
using clay::ext::Distance;
using clay::ext::DistanceSq;
using clay::ext::Dot;
using clay::ext::kPi;
using clay::ext::Length;
using clay::ext::LengthSq;
using clay::ext::Lerp;
using clay::ext::Mat4;
using clay::ext::Quat;
using clay::ext::RadToDeg;
using clay::ext::Ray;
using clay::ext::Vec2;
using clay::ext::Vec3;
using clay::ext::Vec4;
using BoundingBox3 = clay::ext::BBox3;

struct ColorRGBA8 {
    uint8_t r = 255;
    uint8_t g = 255;
    uint8_t b = 255;
    uint8_t a = 255;

    constexpr bool operator==(const ColorRGBA8& other) const noexcept = default;
};

inline constexpr Color4 ToColor4(const ColorRGBA8& c) noexcept {
    return {
        static_cast<float>(c.r) / 255.0f,
        static_cast<float>(c.g) / 255.0f,
        static_cast<float>(c.b) / 255.0f,
        static_cast<float>(c.a) / 255.0f,
    };
}

inline constexpr ClayColorRgba8 ToClayRgba8(const ColorRGBA8& c) noexcept {
    return {c.r, c.g, c.b, c.a};
}

struct RayHit {
    bool hit = false;
    float distance = 0.0f;
};

inline BoundingBox3 TransformBoundingBox(const BoundingBox3& local, const Mat4& xform) noexcept {
    return local.Transformed(xform);
}

inline BoundingBox3 TransformBoundingBox(const Mat4& xform, const BoundingBox3& local) noexcept {
    return local.Transformed(xform);
}

inline RayHit RayIntersectsBox(const Ray& ray, const BoundingBox3& box) noexcept {
    float tmin = 0.0f;
    float tmax = 0.0f;
    if (!ray.IntersectBBox(box, tmin, tmax))
        return {};
    return {true, tmin};
}

inline bool IsFinite(float v) noexcept { return std::isfinite(v); }
inline bool IsFinite(const Vec2& v) noexcept { return std::isfinite(v.x) && std::isfinite(v.y); }
inline bool IsFinite(const Vec3& v) noexcept { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }

inline float Cross2D(const Vec2& a, const Vec2& b) noexcept {
    return a.x * b.y - a.y * b.x;
}

inline float Cross2D(const Vec2& a, const Vec2& b, const Vec2& c) noexcept {
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

inline Vec3 NormalizeOr(const Vec3& v, const Vec3& fallback = {0.0f, 1.0f, 0.0f}) noexcept {
    const float lenSq = v.LengthSq();
    return (std::isfinite(lenSq) && lenSq > 1.0e-12f) ? (v / std::sqrt(lenSq)) : fallback;
}

inline Vec3 NormalizeOr(const Vec3& v, const Vec3& fallback1, const Vec3& fallback2) noexcept {
    const float lenSq = v.LengthSq();
    if (std::isfinite(lenSq) && lenSq > 1.0e-12f)
        return v / std::sqrt(lenSq);
    const float fb1Sq = fallback1.LengthSq();
    if (std::isfinite(fb1Sq) && fb1Sq > 1.0e-12f)
        return fallback1 / std::sqrt(fb1Sq);
    return fallback2;
}

inline Vec3 ProjectOnPlane(const Vec3& v, const Vec3& normal) noexcept {
    return v - normal * v.Dot(normal);
}

struct VertexId {
    uint32_t value = CLAY_INVALID_INDEX;
    constexpr bool IsValid() const noexcept { return value != CLAY_INVALID_INDEX; }
    constexpr bool operator==(const VertexId& o) const noexcept = default;
    constexpr auto operator<=>(const VertexId& o) const noexcept = default;
};

struct EdgeId {
    uint32_t value = CLAY_INVALID_INDEX;
    constexpr bool IsValid() const noexcept { return value != CLAY_INVALID_INDEX; }
    constexpr bool operator==(const EdgeId& o) const noexcept = default;
    constexpr auto operator<=>(const EdgeId& o) const noexcept = default;
};

struct FaceId {
    uint32_t value = CLAY_INVALID_INDEX;
    constexpr bool IsValid() const noexcept { return value != CLAY_INVALID_INDEX; }
    constexpr bool operator==(const FaceId& o) const noexcept = default;
    constexpr auto operator<=>(const FaceId& o) const noexcept = default;
};

enum class CameraProjection : uint8_t {
    Perspective = 0,
    Orthographic = 1,
};

struct CameraState {
    Vec3 position{0.0f, 0.0f, 5.0f};
    Vec3 target{0.0f, 0.0f, 0.0f};
    Vec3 up{0.0f, 1.0f, 0.0f};
    float fovy = 45.0f;
    float nearClip = 0.05f;
    float farClip = 1000.0f;
    CameraProjection projection = CameraProjection::Perspective;

    // Optional bit-exact host matrices captured from ClayViewportCamera.
    bool hasExplicitMatrices = false;
    Mat4 explicitView = Mat4::Identity();
    Mat4 explicitProj = Mat4::Identity();

    Mat4 getViewMatrix() const noexcept {
        if (hasExplicitMatrices)
            return explicitView;
        return Mat4::LookAt(position, target, up);
    }

    Mat4 getProjectionMatrix(float aspect) const noexcept {
        if (hasExplicitMatrices)
            return explicitProj;
        const float safeAspect = std::max(aspect, 1.0e-4f);
        if (projection == CameraProjection::Orthographic) {
            const float top = std::max(fovy, 1.0e-5f);
            const float right = top * safeAspect;
            return Mat4::Ortho(-right, right, -top, top, nearClip, farClip);
        }
        return Mat4::Perspective(DegToRad(fovy), safeAspect, nearClip, farClip);
    }
};

class SelectionProjector {
public:
    Vec3 camPos{0.0f, 0.0f, 5.0f};
    Vec3 camForward{0.0f, 0.0f, -1.0f};

    SelectionProjector(const CameraState& camera, int viewportWidth, int viewportHeight) noexcept
        : camPos(camera.position),
          camForward((camera.target - camera.position).Normalized()),
          width_(static_cast<float>(std::max(1, viewportWidth))),
          height_(static_cast<float>(std::max(1, viewportHeight))),
          view_(camera.getViewMatrix()),
          proj_(camera.getProjectionMatrix(width_ / height_)),
          vp_(proj_ * view_),
          ortho_(camera.projection == CameraProjection::Orthographic),
          nearClip_(std::max(camera.nearClip, 1.0e-4f)) {}

    bool IsInFront(const Vec3& world) const noexcept {
        const Vec4 viewPos = view_ * Vec4{world.x, world.y, world.z, 1.0f};
        if (ortho_)
            return true;
        return -viewPos.z > nearClip_;
    }

    Vec2 ToScreen(const Vec3& world) const noexcept {
        const Vec4 clip = vp_ * Vec4{world.x, world.y, world.z, 1.0f};
        if (std::fabs(clip.w) <= 1.0e-12f)
            return {-1.0e6f, -1.0e6f};
        const float ndcX = clip.x / clip.w;
        const float ndcY = clip.y / clip.w;
        return {
            (ndcX + 1.0f) * 0.5f * width_,
            (1.0f - ndcY) * 0.5f * height_,
        };
    }

private:
    float width_ = 1.0f;
    float height_ = 1.0f;
    Mat4 view_;
    Mat4 proj_;
    Mat4 vp_;
    bool ortho_ = false;
    float nearClip_ = 0.05f;
};

} // namespace clay::retopo

namespace std {
template <>
struct hash<clay::retopo::VertexId> {
    size_t operator()(const clay::retopo::VertexId& id) const noexcept {
        return std::hash<uint32_t>{}(id.value);
    }
};
template <>
struct hash<clay::retopo::EdgeId> {
    size_t operator()(const clay::retopo::EdgeId& id) const noexcept {
        return std::hash<uint32_t>{}(id.value);
    }
};
template <>
struct hash<clay::retopo::FaceId> {
    size_t operator()(const clay::retopo::FaceId& id) const noexcept {
        return std::hash<uint32_t>{}(id.value);
    }
};
} // namespace std
