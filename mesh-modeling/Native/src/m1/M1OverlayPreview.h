#pragma once

#include "m1/M1Common.h"

#include <string>
#include <vector>

namespace clay::mesh_modeling::m1 {

namespace OverlayColors {
inline constexpr Color4 kMeshPreviewFill{110.0f / 255.0f, 200.0f / 255.0f, 255.0f / 255.0f, 80.0f / 255.0f};
inline constexpr Color4 kMeshPreviewWire{160.0f / 255.0f, 225.0f / 255.0f, 255.0f / 255.0f, 220.0f / 255.0f};
inline constexpr Color4 kEdgeAColor{0.0f, 200.0f / 255.0f, 1.0f, 1.0f};
inline constexpr Color4 kEdgeBColor{1.0f, 100.0f / 255.0f, 200.0f / 255.0f, 1.0f};
inline constexpr Color4 kMirrorPlaneFill{100.0f / 255.0f, 150.0f / 255.0f, 1.0f, 50.0f / 255.0f};
inline constexpr Color4 kMirrorPlaneBorder{100.0f / 255.0f, 150.0f / 255.0f, 1.0f, 200.0f / 255.0f};
inline constexpr Color4 kAxisX{230.0f / 255.0f, 70.0f / 255.0f, 70.0f / 255.0f, 1.0f};
inline constexpr Color4 kAxisY{70.0f / 255.0f, 220.0f / 255.0f, 90.0f / 255.0f, 1.0f};
inline constexpr Color4 kAxisZ{75.0f / 255.0f, 135.0f / 255.0f, 245.0f / 255.0f, 1.0f};
inline constexpr Color4 kAxisHover{1.0f, 235.0f / 255.0f, 95.0f / 255.0f, 1.0f};
} // namespace OverlayColors

inline constexpr const char* kBridgePreviewChannel = "mesh.bridge.preview";
inline constexpr const char* kMirrorPreviewChannel = "mesh.mirror.preview";
inline constexpr const char* kMirrorGizmoChannel = "mesh.mirror.gizmo";
inline constexpr const char* kBevelGestureHudChannel = "bevel.gestureHud";
inline constexpr const char* kSelectionBoxChannel = "mesh.modeling.selectionBox";

bool RegisterM1OverlayChannels(const clay::ext::HostContext& host,
                               clay::ext::OverlayRegistry& registry,
                               std::string& outError);

void SubmitColoredLines(const clay::ext::OverlayDrawer& drawer,
                        const char* channel,
                        const std::vector<Vec3>& vertices,
                        Color4 color,
                        float lineWidthPx = 2.0f,
                        const char* ownerId = nullptr);

void SubmitColoredLines(const clay::ext::OverlayDrawer& drawer,
                        const char* channel,
                        const std::vector<Vec3>& vertices,
                        const std::vector<Color4>& colors,
                        float lineWidthPx = 2.0f,
                        const char* ownerId = nullptr);

void SubmitColoredTriangles(const clay::ext::OverlayDrawer& drawer,
                            const char* channel,
                            const std::vector<Vec3>& vertices,
                            Color4 color,
                            const char* ownerId = nullptr,
                            bool doubleSided = false);

// Projects a world position into viewport-local logical pixel coordinates using ClayViewportCamera.
bool ProjectWorldToViewportLocal(const ClayViewportCamera& camera,
                                 Vec3 worldPos,
                                 Vec2& outLocalPx) noexcept;

// Computes a screen-consistent world-space gizmo scale at `pivotWorld`.
float ComputeGizmoWorldSize(const ClayViewportCamera& camera, Vec3 pivotWorld) noexcept;

// Distance from 2D point `p` to line segment `a`-`b` in pixels.
float DistancePointToSegment2D(Vec2 p, Vec2 a, Vec2 b) noexcept;

// Picks a 3D world-space directional arrow segment in viewport-local pixel space.
bool PickWorldSegment2D(const ClayViewportCamera& camera,
                        Vec2 cursorLocalPx,
                        Vec3 worldStart,
                        Vec3 worldEnd,
                        float pickRadiusPx = 14.0f) noexcept;

} // namespace clay::mesh_modeling::m1
