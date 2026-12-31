#pragma once

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace clay::sculpting {

using clay::ext::BBox3;
using clay::ext::Color4;
using clay::ext::Cross;
using clay::ext::Distance;
using clay::ext::DistanceSq;
using clay::ext::Dot;
using clay::ext::Length;
using clay::ext::LengthSq;
using clay::ext::Mat4;
using clay::ext::Normalized;
using clay::ext::Ray;
using clay::ext::Vec2;
using clay::ext::Vec3;
using clay::ext::Vec4;

inline constexpr float kPi = clay::ext::kPi;
inline constexpr float kMinBrushSize = 10.0f;
inline constexpr float kMaxBrushSize = 600.0f;
inline constexpr const char* kBrushSurfaceChannel = "tools.brush.surface";

inline Vec3 ProjectOnPlane(const Vec3& v, const Vec3& normal) noexcept {
    return v - normal * v.Dot(normal);
}

inline Vec3 ExtractScale(const Mat4& m) noexcept {
    return {m.Col0().Length(), m.Col1().Length(), m.Col2().Length()};
}

inline Mat4 NormalMatrix(const Mat4& worldTransform) noexcept {
    return worldTransform.Inverse().Transpose();
}

inline bool HasValidCamera(const ClayViewportCamera& camera) noexcept {
    return camera.viewport_width > 0.0f && camera.viewport_height > 0.0f &&
           std::isfinite(camera.viewport_width) && std::isfinite(camera.viewport_height);
}

inline float CalculateBrushFalloff(float normalizedDist, float hardness) noexcept {
    if (normalizedDist >= 1.0f) return 0.0f;
    if (normalizedDist <= 0.0f) return 1.0f;
    const float power = std::max(0.1f, 2.0f - hardness * 1.5f);
    const float t = 1.0f - normalizedDist * normalizedDist;
    return std::pow(t, power);
}

inline float DefaultBrushRadiusPixels(float selectionDiameterPixels,
                                      float viewportExtentPixels) noexcept {
    const float desired =
        (std::isfinite(selectionDiameterPixels) && selectionDiameterPixels > 0.0f)
            ? selectionDiameterPixels * 0.06f
            : viewportExtentPixels * 0.05f;
    return (std::isfinite(desired) && desired > 0.0f)
               ? std::clamp(desired, 24.0f, 96.0f)
               : 50.0f;
}

inline void ExtractCameraAxes(const ClayViewportCamera& camera,
                              Vec3& outRight,
                              Vec3& outUp,
                              Vec3& outForward) noexcept {
    outRight = Vec3(camera.camera_right).Normalized();
    outUp = Vec3(camera.camera_up).Normalized();
    outForward = Vec3(camera.camera_forward).Normalized();
    if (outRight.LengthSq() <= 1.0e-12f || outUp.LengthSq() <= 1.0e-12f ||
        outForward.LengthSq() <= 1.0e-12f) {
        const float* vm = camera.view_matrix.m;
        outRight = Vec3{vm[0], vm[4], vm[8]}.Normalized(Vec3::UnitX());
        outUp = Vec3{vm[1], vm[5], vm[9]}.Normalized(Vec3::UnitY());
        outForward = Vec3{-vm[2], -vm[6], -vm[10]}.Normalized(Vec3{0.0f, 0.0f, -1.0f});
    }
}

inline float BrushWorldUnitsPerPixel(const ClayViewportCamera& camera,
                                     const Vec3& worldPoint) noexcept {
    if (!HasValidCamera(camera))
        return 0.0f;

    const float projScaleY = std::fabs(camera.projection_matrix.m[5]);
    if (!std::isfinite(projScaleY) || projScaleY <= 1.0e-8f)
        return 0.0f;

    float halfHeight = 0.0f;
    if (camera.is_orthographic != CLAY_FALSE) {
        halfHeight = (camera.ortho_height > 0.0f && std::isfinite(camera.ortho_height))
                         ? (camera.ortho_height * 0.5f)
                         : (1.0f / projScaleY);
    } else {
        Vec3 right, up, forward;
        ExtractCameraAxes(camera, right, up, forward);
        const Vec3 camPos(camera.camera_position);
        const float depth = (worldPoint - camPos).Dot(forward);
        if (!std::isfinite(depth) || depth <= 0.0f)
            return 0.0f;
        halfHeight = depth / projScaleY;
    }

    const float scale = (2.0f * halfHeight) / camera.viewport_height;
    return (std::isfinite(scale) && scale > 0.0f) ? scale : 0.0f;
}

inline void DrawBrushSurfaceRing(const clay::ext::OverlayDrawer& drawer,
                                 const Vec3& hitPoint,
                                 const Vec3& hitNormal,
                                 float worldRadius,
                                 const char* ownerId) noexcept {
    if (!drawer.Valid() || !std::isfinite(worldRadius) || worldRadius <= 0.0f)
        return;

    constexpr size_t kSegments = 64u;
    constexpr float kLineWidthPx = 4.0f;
    constexpr float kSurfaceOffset = 0.002f;
    const Color4 color{1.0f, 1.0f, 1.0f, 200.0f / 255.0f};

    Vec3 normal = hitNormal.Normalized(Vec3::UnitY());
    Vec3 up = Vec3::UnitY();
    if (std::fabs(normal.Dot(up)) > 0.99f)
        up = Vec3::UnitX();

    const Vec3 tangent = normal.Cross(up).Normalized();
    const Vec3 bitangent = normal.Cross(tangent).Normalized();
    const Vec3 center = hitPoint + normal * kSurfaceOffset;

    std::array<ClayVec3, kSegments> ring{};
    for (size_t i = 0u; i < kSegments; ++i) {
        const float angle = (static_cast<float>(i) / static_cast<float>(kSegments)) * kPi * 2.0f;
        const Vec3 p = center + tangent * (std::cos(angle) * worldRadius)
                              + bitangent * (std::sin(angle) * worldRadius);
        ring[i] = p;
    }
    drawer.Polyline(kBrushSurfaceChannel, ring, /*closed=*/true, color, kLineWidthPx, ownerId);
}

} // namespace clay::sculpting
