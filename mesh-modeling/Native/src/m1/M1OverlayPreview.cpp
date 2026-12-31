#include "m1/M1OverlayPreview.h"

#include <algorithm>
#include <cmath>

namespace clay::mesh_modeling::m1 {

bool RegisterM1OverlayChannels(const clay::ext::HostContext& host,
                               clay::ext::OverlayRegistry& registry,
                               std::string& outError) {
    {
        clay::ext::OverlayChannelSpec ch;
        ch.channelId = kBridgePreviewChannel;
        ch.phase = CLAY_OVERLAY_PHASE_OVERLAY;
        ch.depthMode = CLAY_OVERLAY_DEPTH_ALWAYS;
        ch.blendMode = CLAY_OVERLAY_BLEND_ALPHA;
        ch.respectIsolation = false;
        ch.maxLines = 4096u;
        ch.maxTriangles = 4096u;
        if (!registry.RegisterChannel(host, ch, outError))
            return false;
    }
    {
        clay::ext::OverlayChannelSpec ch;
        ch.channelId = kMirrorPreviewChannel;
        ch.phase = CLAY_OVERLAY_PHASE_OVERLAY;
        ch.depthMode = CLAY_OVERLAY_DEPTH_SCENE;
        ch.blendMode = CLAY_OVERLAY_BLEND_ALPHA;
        ch.respectIsolation = false;
        ch.maxLines = 65536u;
        ch.maxTriangles = 65536u;
        if (!registry.RegisterChannel(host, ch, outError))
            return false;
    }
    {
        clay::ext::OverlayChannelSpec ch;
        ch.channelId = kMirrorGizmoChannel;
        ch.phase = CLAY_OVERLAY_PHASE_OVERLAY;
        ch.depthMode = CLAY_OVERLAY_DEPTH_ALWAYS;
        ch.blendMode = CLAY_OVERLAY_BLEND_ALPHA;
        ch.respectIsolation = false;
        ch.maxLines = 128u;
        ch.maxTriangles = 128u;
        if (!registry.RegisterChannel(host, ch, outError))
            return false;
    }
    {
        clay::ext::OverlayChannelSpec ch;
        ch.channelId = kBevelGestureHudChannel;
        ch.phase = CLAY_OVERLAY_PHASE_SCREEN_SPACE;
        ch.depthMode = CLAY_OVERLAY_DEPTH_ALWAYS;
        ch.blendMode = CLAY_OVERLAY_BLEND_ALPHA;
        ch.respectIsolation = false;
        ch.maxLines = 8u;
        ch.maxPoints = 8u;
        if (!registry.RegisterChannel(host, ch, outError))
            return false;
    }
    {
        clay::ext::OverlayChannelSpec ch;
        ch.channelId = kSelectionBoxChannel;
        ch.phase = CLAY_OVERLAY_PHASE_SCREEN_SPACE;
        ch.depthMode = CLAY_OVERLAY_DEPTH_ALWAYS;
        ch.blendMode = CLAY_OVERLAY_BLEND_ALPHA;
        ch.respectIsolation = false;
        ch.maxLines = 16u;
        ch.maxTriangles = 16u;
        if (!registry.RegisterChannel(host, ch, outError))
            return false;
    }
    return true;
}

void SubmitColoredLines(const clay::ext::OverlayDrawer& drawer,
                        const char* channel,
                        const std::vector<Vec3>& vertices,
                        Color4 color,
                        float lineWidthPx,
                        const char* ownerId) {
    if (!drawer.Valid() || !channel || vertices.size() < 2u)
        return;
    for (size_t i = 0; i + 1u < vertices.size(); i += 2u) {
        drawer.Line(channel, vertices[i], vertices[i + 1u], color, lineWidthPx, ownerId);
    }
}

void SubmitColoredLines(const clay::ext::OverlayDrawer& drawer,
                        const char* channel,
                        const std::vector<Vec3>& vertices,
                        const std::vector<Color4>& colors,
                        float lineWidthPx,
                        const char* ownerId) {
    if (!drawer.Valid() || !channel || vertices.size() < 2u)
        return;
    const size_t count = (std::min)(vertices.size(), colors.size());
    for (size_t i = 0; i + 1u < count; i += 2u) {
        drawer.Line(channel, vertices[i], vertices[i + 1u], colors[i], lineWidthPx, ownerId);
    }
}

void SubmitColoredTriangles(const clay::ext::OverlayDrawer& drawer,
                            const char* channel,
                            const std::vector<Vec3>& vertices,
                            Color4 color,
                            const char* ownerId,
                            bool doubleSided) {
    if (!drawer.Valid() || !channel || vertices.size() < 3u)
        return;
    const size_t triCount = vertices.size() / 3u;
    std::vector<ClayOverlayTriangleVertex> triVerts;
    triVerts.reserve(triCount * (doubleSided ? 6u : 3u));
    const ClayColor4 rgba = color;
    for (size_t t = 0; t < triCount; ++t) {
        const Vec3 a = vertices[t * 3u + 0u];
        const Vec3 b = vertices[t * 3u + 1u];
        const Vec3 c = vertices[t * 3u + 2u];
        const Vec3 n = NormalizeOr((b - a).Cross(c - a), {0.0f, 1.0f, 0.0f});
        triVerts.push_back({a, n, rgba});
        triVerts.push_back({b, n, rgba});
        triVerts.push_back({c, n, rgba});
        if (doubleSided) {
            const Vec3 negN = -n;
            triVerts.push_back({c, negN, rgba});
            triVerts.push_back({b, negN, rgba});
            triVerts.push_back({a, negN, rgba});
        }
    }
    drawer.Triangles(channel, triVerts, false, 0.0f, ownerId);
}

bool ProjectWorldToViewportLocal(const ClayViewportCamera& camera,
                                 Vec3 worldPos,
                                 Vec2& outLocalPx) noexcept {
    if (camera.viewport_width <= 0.0f || camera.viewport_height <= 0.0f)
        return false;
    const Mat4 vp = Mat4(camera.view_projection_matrix);

    const float x = vp.m[0] * worldPos.x + vp.m[4] * worldPos.y + vp.m[8] * worldPos.z + vp.m[12];
    const float y = vp.m[1] * worldPos.x + vp.m[5] * worldPos.y + vp.m[9] * worldPos.z + vp.m[13];
    const float z = vp.m[2] * worldPos.x + vp.m[6] * worldPos.y + vp.m[10] * worldPos.z + vp.m[14];
    const float w = vp.m[3] * worldPos.x + vp.m[7] * worldPos.y + vp.m[11] * worldPos.z + vp.m[15];
    if (w <= 1e-6f || !std::isfinite(w))
        return false;

    const float ndcX = x / w;
    const float ndcY = y / w;
    const float ndcZ = z / w;
    if (!std::isfinite(ndcX) || !std::isfinite(ndcY) || ndcZ < -1.0f || ndcZ > 1.0f)
        return false;

    outLocalPx.x = (ndcX + 1.0f) * 0.5f * camera.viewport_width;
    outLocalPx.y = (1.0f - ndcY) * 0.5f * camera.viewport_height;
    return true;
}

float ComputeGizmoWorldSize(const ClayViewportCamera& camera, Vec3 pivotWorld) noexcept {
    if (camera.viewport_width <= 0.0f || camera.viewport_height <= 0.0f)
        return 1.0f;
    if (camera.is_orthographic != CLAY_FALSE) {
        if (camera.ortho_height > 1e-6f)
            return (std::max)(0.05f, camera.ortho_height * 0.14f);
        const float projY = std::fabs(camera.projection_matrix.m[5]);
        if (projY > 1e-6f)
            return (std::max)(0.05f, (2.0f / projY) * 0.14f);
    }
    const Vec3 camPos(camera.camera_position);
    const float dist = (pivotWorld - camPos).Length();
    const float projY = std::fabs(camera.projection_matrix.m[5]);
    const float tanHalfFov = projY > 1e-5f ? (1.0f / projY) : 0.41421356f;
    const float worldPerView = dist * tanHalfFov * 2.0f;
    return (std::max)(0.05f, worldPerView * 0.14f);
}

float DistancePointToSegment2D(Vec2 p, Vec2 a, Vec2 b) noexcept {
    const Vec2 ab = b - a;
    const float lenSq = ab.LengthSq();
    if (lenSq <= 1e-8f)
        return (p - a).Length();
    const float t = std::clamp((p - a).Dot(ab) / lenSq, 0.0f, 1.0f);
    const Vec2 proj = a + ab * t;
    return (p - proj).Length();
}

bool PickWorldSegment2D(const ClayViewportCamera& camera,
                        Vec2 cursorLocalPx,
                        Vec3 worldStart,
                        Vec3 worldEnd,
                        float pickRadiusPx) noexcept {
    Vec2 s0{}, s1{};
    if (!ProjectWorldToViewportLocal(camera, worldStart, s0) ||
        !ProjectWorldToViewportLocal(camera, worldEnd, s1)) {
        return false;
    }
    return DistancePointToSegment2D(cursorLocalPx, s0, s1) <= pickRadiusPx;
}

} // namespace clay::mesh_modeling::m1
