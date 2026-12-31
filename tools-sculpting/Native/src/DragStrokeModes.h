#pragma once

#include "MeshSnapshot.h"
#include "SculptMath.h"
#include "SurfaceSlideSolver.h"
#include <clay_ext/clay_ext.hpp>

#include <cstdint>
#include <memory>
#include <vector>

namespace clay::sculpting {

enum class DragBrushMode {
    Grab,
    Slide
};

enum class DragFalloffType {
    Surface,
    World
};

using DragSlideSolverSettings = SurfaceSlideSolverSettings;

struct DragStrokeSettings {
    DragFalloffType falloffType = DragFalloffType::Surface;
    float hardness = 0.5f;
    DragSlideSolverSettings slideSolver;
};

class IDragStrokeMode {
public:
    virtual ~IDragStrokeMode() = default;

    virtual const char* StrokeName() const noexcept = 0;

    virtual bool Begin(const clay::ext::HostContext& hostCtx,
                       const clay::ext::ToolHost& toolHost,
                       const ClayViewportCamera& camera,
                       MeshSnapshot& snapshot,
                       const Mat4& worldTransform,
                       const Mat4& invWorldTransform,
                       const BrushHitResult& brushHit,
                       const DragStrokeSettings& settings) = 0;

    virtual void ApplyMove(const clay::ext::HostContext& hostCtx,
                           const clay::ext::ToolHost& toolHost,
                           float deltaX,
                           float deltaY,
                           float totalDeltaX,
                           float totalDeltaY) = 0;

    virtual void CollectCommitData(std::vector<uint32_t>& outStableIds,
                                   std::vector<Vec3>& outBeforePositions,
                                   std::vector<Vec3>& outAfterPositions) const = 0;

    virtual SurfaceSlideWalkStats WalkStats() const noexcept { return {}; }
    virtual bool Empty() const noexcept = 0;
    virtual void Clear() = 0;
};

std::unique_ptr<IDragStrokeMode> CreateDragStrokeMode(DragBrushMode mode);

} // namespace clay::sculpting
