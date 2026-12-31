#pragma once

#include "RetopoHostContext.h"
#include "tool/RetopoTypes.h"

#include <span>
#include <string>
#include <vector>

namespace clay::retopo {

class RetopoSurfaceProjector;

inline constexpr float kRetopoSliceMinDragPixels = 8.0f;

struct RetopoSliceOptions {
    std::string excludedObjectId;
    std::span<const std::string> referenceObjectIds;
    bool frontmostOnly = true;
    const RetopoSurfaceProjector* visibilityProjector = nullptr;
};

std::vector<std::vector<SurfacePoint>> BuildRetopoSliceLoops(
    const ClayViewportCamera& viewport,
    Vec2 startScreen,
    Vec2 endScreen,
    Vec2 startLocal,
    Vec2 endLocal,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight,
    const RetopoSettings& settings,
    const RetopoSliceOptions& options,
    ClayCommandContext* cmdCtx = nullptr);

std::vector<std::vector<SurfacePoint>> BuildRetopoSliceLoops(
    const ClayViewportCamera& viewport,
    Vec2 startScreen,
    Vec2 endScreen,
    Vec2 startLocal,
    Vec2 endLocal,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight,
    const RetopoSettings& settings,
    const std::string& excludedObjectId,
    ClayCommandContext* cmdCtx = nullptr);

} // namespace clay::retopo
