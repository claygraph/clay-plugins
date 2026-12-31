#pragma once

#include "RetopoHostContext.h"
#include "RetopoMathTypes.h"

#include <span>
#include <string>
#include <vector>

namespace clay::retopo {

namespace ModelingToolPreview {

inline constexpr int kCircleSegments = 20;
inline constexpr float kPreviewPointRadius = 5.0f;
inline constexpr float kPreviewPointSmallRadius = 4.0f;

inline constexpr ColorRGBA8 kMeshPreviewFill{118, 178, 255, 76};
inline constexpr ColorRGBA8 kMeshPreviewWire{224, 240, 255, 224};

inline constexpr ColorRGBA8 kPreviewPointFreeFill{245, 245, 245, 240};
inline constexpr ColorRGBA8 kPreviewPointFreeOutline{30, 30, 30, 255};
inline constexpr ColorRGBA8 kPreviewPointWeldedFill{255, 198, 72, 245};
inline constexpr ColorRGBA8 kPreviewPointWeldedOutline{45, 30, 8, 255};
inline constexpr ColorRGBA8 kPreviewPointActiveFill{110, 228, 255, 250};
inline constexpr ColorRGBA8 kPreviewPointActiveOutline{15, 50, 70, 255};
inline constexpr ColorRGBA8 kPreviewPointHoverFill{255, 232, 128, 250};
inline constexpr ColorRGBA8 kPreviewPointHoverOutline{48, 36, 8, 255};
inline constexpr ColorRGBA8 kPreviewPointWeldTargetFill{96, 242, 176, 250};
inline constexpr ColorRGBA8 kPreviewPointWeldTargetOutline{14, 52, 36, 255};
inline constexpr ColorRGBA8 kPreviewPointInvalidFill{255, 92, 92, 245};
inline constexpr ColorRGBA8 kPreviewPointInvalidOutline{60, 12, 12, 255};

enum class PreviewPointState {
    Free = 0,
    Welded,
    Active,
    Hovered,
    WeldTarget,
    Invalid,
};

void SubmitColoredLines(const clay::ext::OverlayDrawer& drawer,
                        const char* channel,
                        std::span<const Vec3> vertices,
                        std::span<const ColorRGBA8> colors,
                        float lineWidthPx,
                        const char* ownerId,
                        float clipDepthBias = 0.0f);

void SubmitColoredTriangles(const clay::ext::OverlayDrawer& drawer,
                            const char* channel,
                            std::span<const Vec3> vertices,
                            std::span<const ColorRGBA8> colors,
                            const char* ownerId,
                            float clipDepthBias = 0.0f);

void SubmitScreenFilledRect(const clay::ext::OverlayDrawer& drawer,
                            const char* channel,
                            Vec2 minPx,
                            Vec2 maxPx,
                            ColorRGBA8 color,
                            const char* ownerId);

void SubmitScreenRectOutline(const clay::ext::OverlayDrawer& drawer,
                             const char* channel,
                             Vec2 minPx,
                             Vec2 maxPx,
                             ColorRGBA8 color,
                             float thicknessPx,
                             const char* ownerId);

void SubmitScreenFilledCircle(const clay::ext::OverlayDrawer& drawer,
                              const char* channel,
                              Vec2 centerPx,
                              float radiusPx,
                              ColorRGBA8 color,
                              const char* ownerId);

Mat4 ViewProjectionForWorld(const ClayViewportCamera& view) noexcept;
Mat4 ViewProjectionForScreen(int viewportWidth, int viewportHeight) noexcept;

} // namespace ModelingToolPreview

namespace ModelingToolPlacement {

Ray GetInteractiveRay(const ClayViewportCamera& view, Vec2 screenPos) noexcept;
Vec3 CameraFacingDragPlaneNormal(const ClayViewportCamera& view) noexcept;
bool ProjectScreenToDragPlane(const ClayViewportCamera& view,
                              Vec2 screenPos,
                              Vec3 planePoint,
                              Vec3 planeNormal,
                              Vec3& outWorld) noexcept;
Vec2 ToViewportLocal(const ClayViewportCamera& view, Vec2 screenPos) noexcept;
Vec2 ToViewportScreen(const ClayViewportCamera& view, Vec2 localPos) noexcept;

} // namespace ModelingToolPlacement

} // namespace clay::retopo
