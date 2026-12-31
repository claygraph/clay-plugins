#include "RetopoPreviewHelpers.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace clay::retopo {
namespace ModelingToolPreview {

void SubmitColoredLines(const clay::ext::OverlayDrawer& drawer,
                        const char* channel,
                        std::span<const Vec3> vertices,
                        std::span<const ColorRGBA8> colors,
                        float lineWidthPx,
                        const char* ownerId,
                        float /*clipDepthBias*/) {
    if (!drawer.Valid() || vertices.size() < 2u || colors.size() < vertices.size())
        return;
    for (size_t i = 0; i + 1u < vertices.size(); i += 2u) {
        drawer.Line(channel,
                    vertices[i],
                    vertices[i + 1u],
                    ToColor4(colors[i]),
                    lineWidthPx,
                    ownerId);
    }
}

void SubmitColoredTriangles(const clay::ext::OverlayDrawer& drawer,
                            const char* channel,
                            std::span<const Vec3> vertices,
                            std::span<const ColorRGBA8> colors,
                            const char* ownerId,
                            float clipDepthBias) {
    if (!drawer.Valid() || vertices.size() < 3u || colors.size() < vertices.size())
        return;
    const size_t triVertCount = (vertices.size() / 3u) * 3u;
    std::vector<ClayOverlayTriangleVertex> triVerts;
    triVerts.reserve(triVertCount);
    for (size_t i = 0; i < triVertCount; ++i) {
        ClayOverlayTriangleVertex v{};
        v.position = vertices[i];
        v.normal = {0.0f, 0.0f, 0.0f}; // Zero normal -> unlit flat overlay color in bridge
        v.color = ToColor4(colors[i]);
        triVerts.push_back(v);
    }
    drawer.Triangles(channel, triVerts, false, clipDepthBias, ownerId);
}

void SubmitScreenFilledRect(const clay::ext::OverlayDrawer& drawer,
                            const char* channel,
                            Vec2 minPx,
                            Vec2 maxPx,
                            ColorRGBA8 color,
                            const char* ownerId) {
    const ClayColor4 col = ToColor4(color);
    const ClayVec3 p0{minPx.x, minPx.y, 0.0f};
    const ClayVec3 p1{maxPx.x, minPx.y, 0.0f};
    const ClayVec3 p2{maxPx.x, maxPx.y, 0.0f};
    const ClayVec3 p3{minPx.x, maxPx.y, 0.0f};
    const ClayVec3 zero{0.0f, 0.0f, 0.0f};
    const std::array<ClayOverlayTriangleVertex, 6> tris{{
        {p0, zero, col}, {p1, zero, col}, {p2, zero, col},
        {p0, zero, col}, {p2, zero, col}, {p3, zero, col},
    }};
    drawer.Triangles(channel, tris, false, 0.0f, ownerId);
}

void SubmitScreenRectOutline(const clay::ext::OverlayDrawer& drawer,
                             const char* channel,
                             Vec2 minPx,
                             Vec2 maxPx,
                             ColorRGBA8 color,
                             float thicknessPx,
                             const char* ownerId) {
    const Color4 col = ToColor4(color);
    const Vec3 p0{minPx.x, minPx.y, 0.0f};
    const Vec3 p1{maxPx.x, minPx.y, 0.0f};
    const Vec3 p2{maxPx.x, maxPx.y, 0.0f};
    const Vec3 p3{minPx.x, maxPx.y, 0.0f};
    drawer.Line(channel, p0, p1, col, thicknessPx, ownerId);
    drawer.Line(channel, p1, p2, col, thicknessPx, ownerId);
    drawer.Line(channel, p2, p3, col, thicknessPx, ownerId);
    drawer.Line(channel, p3, p0, col, thicknessPx, ownerId);
}

void SubmitScreenFilledCircle(const clay::ext::OverlayDrawer& drawer,
                              const char* channel,
                              Vec2 centerPx,
                              float radiusPx,
                              ColorRGBA8 color,
                              const char* ownerId) {
    const ClayColor4 col = ToColor4(color);
    const ClayVec3 zero{0.0f, 0.0f, 0.0f};
    const ClayVec3 c{centerPx.x, centerPx.y, 0.0f};
    std::vector<ClayOverlayTriangleVertex> tris;
    tris.reserve(static_cast<size_t>(kCircleSegments) * 3u);
    for (int i = 0; i < kCircleSegments; ++i) {
        const float a0 = static_cast<float>(i) / static_cast<float>(kCircleSegments) * kPi * 2.0f;
        const float a1 = static_cast<float>(i + 1) / static_cast<float>(kCircleSegments) * kPi * 2.0f;
        const ClayVec3 p0{centerPx.x + std::cos(a0) * radiusPx, centerPx.y + std::sin(a0) * radiusPx, 0.0f};
        const ClayVec3 p1{centerPx.x + std::cos(a1) * radiusPx, centerPx.y + std::sin(a1) * radiusPx, 0.0f};
        tris.push_back({c, zero, col});
        tris.push_back({p0, zero, col});
        tris.push_back({p1, zero, col});
    }
    drawer.Triangles(channel, tris, false, 0.0f, ownerId);
}

Mat4 ViewProjectionForWorld(const ClayViewportCamera& view) noexcept {
    if (!HasViewportCamera(view)) {
        return ViewProjectionForScreen(
            std::max(1, static_cast<int>(view.viewport_width)),
            std::max(1, static_cast<int>(view.viewport_height)));
    }
    return Mat4(view.projection_matrix) * Mat4(view.view_matrix);
}

Mat4 ViewProjectionForScreen(int viewportWidth, int viewportHeight) noexcept {
    const float w = static_cast<float>(std::max(1, viewportWidth));
    const float h = static_cast<float>(std::max(1, viewportHeight));
    Mat4 matrix = Mat4::Identity();
    matrix.m[0] = 2.0f / w;
    matrix.m[5] = -2.0f / h;
    matrix.m[10] = -1.0f;
    matrix.m[12] = -1.0f;
    matrix.m[13] = 1.0f;
    return matrix;
}

} // namespace ModelingToolPreview

namespace ModelingToolPlacement {

Vec2 ToViewportLocal(const ClayViewportCamera& view, Vec2 screenPos) noexcept {
    return {screenPos.x - view.viewport_x,
            screenPos.y - view.viewport_y};
}

Vec2 ToViewportScreen(const ClayViewportCamera& view, Vec2 localPos) noexcept {
    return {localPos.x + view.viewport_x,
            localPos.y + view.viewport_y};
}

Ray GetInteractiveRay(const ClayViewportCamera& view, Vec2 screenPos) noexcept {
    if (!HasViewportCamera(view))
        return {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, -1.0f}};

    const Vec2 local = ToViewportLocal(view, screenPos);
    const float ndcX = (2.0f * local.x) / view.viewport_width - 1.0f;
    const float ndcY = 1.0f - (2.0f * local.y) / view.viewport_height;

    const Mat4 invVp = (Mat4(view.projection_matrix) * Mat4(view.view_matrix)).Inverse();
    const Vec3 nearPt = invVp.TransformPoint({ndcX, ndcY, -1.0f});
    const Vec3 farPt = invVp.TransformPoint({ndcX, ndcY, 1.0f});
    const Vec3 dir = NormalizeOr(farPt - nearPt, {0.0f, 0.0f, -1.0f});
    if (view.is_orthographic != CLAY_FALSE)
        return {nearPt, dir};
    return {Vec3(view.camera_position), dir};
}

Vec3 CameraFacingDragPlaneNormal(const ClayViewportCamera& view) noexcept {
    if (!HasViewportCamera(view))
        return {0.0f, 0.0f, -1.0f};
    const Mat4 V(view.view_matrix);
    return NormalizeOr({-V.m[2], -V.m[6], -V.m[10]}, {0.0f, 0.0f, -1.0f});
}

bool ProjectScreenToDragPlane(const ClayViewportCamera& view,
                              Vec2 screenPos,
                              Vec3 planePoint,
                              Vec3 planeNormal,
                              Vec3& outWorld) noexcept {
    if (planeNormal.LengthSq() <= 1.0e-12f)
        return false;
    planeNormal = planeNormal.Normalized();
    const Ray ray = GetInteractiveRay(view, screenPos);
    const float denom = ray.direction.Dot(planeNormal);
    if (std::fabs(denom) <= 1.0e-6f)
        return false;
    const float t = (planePoint - ray.origin).Dot(planeNormal) / denom;
    if (!std::isfinite(t))
        return false;
    outWorld = ray.origin + ray.direction * t;
    return IsFinite(outWorld);
}

} // namespace ModelingToolPlacement
} // namespace clay::retopo
