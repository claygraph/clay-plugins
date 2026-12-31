#pragma once

#include "tool/RetopoTypes.h"

#include <vector>

namespace clay::retopo {

class RetopoGuideModel;
class RetopoGuidePicker;
class RetopoSurfaceProjector;
struct RetopoSymmetrySettings;

class RetopoStrokeBuilder {
public:
    explicit RetopoStrokeBuilder(const RetopoSettings& settings);

    const std::vector<StrokeSample>& Samples() const { return stroke_; }

    bool HasMoved() const { return drawMoved_; }
    void Clear();
    void Begin(Vec2 localStart);
    void MarkMove(Vec2 local);
    void AppendSurfaceSample(const StrokeSample& sample) {
        stroke_.push_back(sample);
        ++strokeVersion_;
    }

    bool AppendSample(Vec2 screen,
                      bool force,
                      bool allowSegmentSnap,
                      RetopoGuideModel& guides,
                      const RetopoSurfaceProjector& projector,
                      const RetopoGuidePicker& picker,
                      const CameraState& camera,
                      int viewportWidth,
                      int viewportHeight,
                      const RetopoSymmetrySettings* symmetry = nullptr);

    bool TryInsertAnchorFromClick(Vec2 localScreen,
                                  RetopoGuideModel& guides);

    bool Finalize(RetopoGuideModel& guides,
                  const RetopoSurfaceProjector& projector,
                  const CameraState& camera,
                  int viewportWidth,
                  int viewportHeight);

    std::vector<Vec3> BuildPreviewRenderPoints(
        const RetopoSurfaceProjector& projector,
        const CameraState& camera,
        int viewportWidth,
        int viewportHeight) const;

    std::vector<StrokeMergeIndicator> ComputeMergeIndicators(
        const RetopoGuideModel& guides,
        const RetopoSurfaceProjector& projector,
        const RetopoGuidePicker& picker,
        const CameraState& camera,
        int viewportWidth,
        int viewportHeight) const;

private:
    bool ApplySloppyStrokeRepair(
        std::vector<StrokeSample>& samples,
        RetopoGuideModel& guides,
        const RetopoSurfaceProjector& projector,
        const CameraState& camera,
        int viewportWidth,
        int viewportHeight,
        bool& mergedIntoExisting) const;
    void SplitSelfIntersections(
        std::vector<StrokeSample>& samples,
        const CameraState& camera,
        int viewportWidth,
        int viewportHeight) const;
    std::vector<StrokeSample> PrepareStrokeSamples(
        const std::vector<StrokeSample>& samples,
        const RetopoSurfaceProjector& projector,
        const CameraState& camera,
        int viewportWidth,
        int viewportHeight,
        bool reprojectToSurface) const;
    std::vector<StrokeSample> CoalesceStrokeSnapRuns(
        const std::vector<StrokeSample>& samples) const;
    std::vector<StrokeSample> SmoothStrokeSamples(
        const std::vector<StrokeSample>& samples,
        const RetopoSurfaceProjector& projector,
        const CameraState& camera,
        int viewportWidth,
        int viewportHeight,
        bool reprojectToSurface = true) const;
    std::vector<StrokeSample> SimplifyStrokeSamples(
        const std::vector<StrokeSample>& samples) const;
    bool InsertStrokeIntersections(std::vector<StrokeSample>& samples,
                                   RetopoGuideModel& guides,
                                   const RetopoSurfaceProjector& projector,
                                   const CameraState& camera,
                                   int viewportWidth,
                                   int viewportHeight) const;
    bool BuildStrokeSegments(std::vector<StrokeSample>& samples,
                             RetopoGuideModel& guides) const;

    const RetopoSettings& settings_;
    std::vector<StrokeSample> stroke_;
    Vec2 drawStartScreen_ = {0.0f, 0.0f};
    bool drawMoved_ = false;
    uint64_t strokeVersion_ = 0;
    mutable uint64_t previewCacheVersion_ = 0;
    mutable std::vector<Vec3> previewCachePoints_;
};

} // namespace clay::retopo
