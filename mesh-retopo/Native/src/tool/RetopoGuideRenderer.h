#pragma once

#include "RetopoHostContext.h"
#include "meshing/RetopoMeshing.h"
#include "tool/RetopoTypes.h"

#include <cstdint>
#include <optional>
#include <span>
#include <unordered_map>
#include <vector>

namespace clay::retopo {

class RetopoGuideModel;
class RetopoStrokeBuilder;
class RetopoSurfaceProjector;

class RetopoGuideRenderer {
public:
    ~RetopoGuideRenderer();

    void Clear();
    void MarkDirty();

    void BuildGuides(const clay::ext::OverlayDrawer& drawer,
                     const ClayViewportCamera& view,
                     const RetopoGuideModel& guides,
                     const RetopoStrokeBuilder& strokes,
                     const RetopoSurfaceProjector& projector,
                     const HoverState& hover,
                     int activeSegmentId,
                     const std::vector<Vec3>& boundaryPreviewPoints,
                     const RetopoMeshSettings& meshSettings,
                     const CameraState& camera,
                     int viewportWidth,
                     int viewportHeight,
                     float clipDepthBias = 0.0f,
                     std::span<const int> selectedGuides = {},
                     const std::unordered_map<int, int>* resolvedCounts = nullptr,
                     std::optional<ColorRGBA8> activeStrokeColorOverride = std::nullopt);

    void BuildOverlay(const clay::ext::OverlayDrawer& drawer,
                      const RetopoGuideModel& guides,
                      const RetopoStrokeBuilder& strokes,
                      const HoverState& hover,
                      int activeAnchorId,
                      const std::vector<Vec3>& boundaryCandidatePoints,
                      MeshingGuideView activePatchView,
                      const std::optional<SurfacePoint>& symmetryLinePreselectPoint,
                      const CameraState& camera,
                      int viewportWidth,
                      int viewportHeight,
                      float clipDepthBias = 0.0f,
                      std::span<const StrokeMergeIndicator> mergeIndicators = {},
                      std::span<const RetopoMeshPole> poles = {},
                      int activePolePatchId = -1);

private:
    void ReleaseRetainedResources();

    bool staticGuidesDirty_ = true;
    bool highlightGuidesDirty_ = true;
    ClayOverlayResourceHandle retainedGuideLines_ = CLAY_INVALID_HANDLE;
    ClayOverlayResourceHandle retainedSamplePoints_ = CLAY_INVALID_HANDLE;
    ClayOverlayResourceHandle retainedHighlightLines_ = CLAY_INVALID_HANDLE;
    uint64_t retainedGeometryRevision_ = 1u;
    uint64_t retainedHighlightRevision_ = 1u;
    std::vector<Vec3> retainedGuideLineVerts_;
    std::vector<ColorRGBA8> retainedGuideLineColors_;
    std::vector<Vec3> retainedSamplePointVerts_;
    std::vector<Vec3> retainedHighlightLineVerts_;
    std::vector<ColorRGBA8> retainedHighlightLineColors_;
    std::vector<int> retainedSelectedGuides_;
    int retainedHighlightActiveSegmentId_ = -1;
    int retainedHighlightHoverSegmentId_ = -1;
    bool retainedHighlightHoverLine_ = false;
    bool retainedHighlightDeleteModifier_ = false;
    RetopoSolverMode retainedSolverMode_ = RetopoSolverMode::ManualPatch;
    std::vector<Vec3> lineScratch_;
    std::vector<ColorRGBA8> lineColorScratch_;
    std::vector<Vec3> sampleDotScratch_;
    std::vector<ColorRGBA8> sampleDotColorScratch_;
    std::vector<Vec3> overlayFillScratch_;
    std::vector<ColorRGBA8> overlayFillColorScratch_;
    std::vector<Vec3> overlayLineScratch_;
    std::vector<ColorRGBA8> overlayLineColorScratch_;
    std::vector<Vec3> suppressedMarkerFillScratch_;
    std::vector<ColorRGBA8> suppressedMarkerFillColorScratch_;
    std::vector<Vec3> suppressedMarkerLineScratch_;
    std::vector<ColorRGBA8> suppressedMarkerLineColorScratch_;
};

} // namespace clay::retopo
