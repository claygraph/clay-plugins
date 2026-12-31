#pragma once

#include "tool/RetopoTypes.h"

#include <algorithm>
#include <optional>

namespace clay::retopo {

class RetopoGuideModel;
class RetopoSurfaceProjector;

class RetopoGuidePicker {
public:
    static float AnchorRadiusPixels(float configuredPixels) {
        return std::max(32.0f, configuredPixels);
    }

    std::vector<int> PickSegmentsInRectangle(
        const RetopoGuideModel& guides,
        const RetopoSurfaceProjector& surfaceProjector,
        Vec2 first,
        Vec2 last,
        const CameraState& camera,
        int viewportWidth,
        int viewportHeight) const;

    int PickAnchor(const RetopoGuideModel& guides,
                   const RetopoSurfaceProjector& surfaceProjector,
                   Vec2 screen,
                   const CameraState& camera,
                   int viewportWidth,
                   int viewportHeight,
                   float thresholdPixels,
                   bool patchGraphOnly = false) const;

    int PickAnchorExcluding(const RetopoGuideModel& guides,
                            const RetopoSurfaceProjector& surfaceProjector,
                            Vec2 screen,
                            const CameraState& camera,
                            int viewportWidth,
                            int viewportHeight,
                            float thresholdPixels,
                            int excludedAnchorId,
                            bool patchGraphOnly = false) const;

    int PickBoundaryVertexAnchor(const RetopoGuideModel& guides,
                                 const RetopoSurfaceProjector& surfaceProjector,
                                 Vec2 screen,
                                 const CameraState& camera,
                                 int viewportWidth,
                                 int viewportHeight,
                                 float thresholdPixels) const;

    std::optional<SegmentHit> PickSegment(
        const RetopoGuideModel& guides,
        const RetopoSurfaceProjector& surfaceProjector,
        Vec2 screen,
        const CameraState& camera,
        int viewportWidth,
        int viewportHeight,
        float thresholdPixels,
        bool patchGraphOnly = false) const;

    std::optional<SegmentHit> PickSegmentExcludingAnchor(
        const RetopoGuideModel& guides,
        const RetopoSurfaceProjector& surfaceProjector,
        Vec2 screen,
        const CameraState& camera,
        int viewportWidth,
        int viewportHeight,
        float thresholdPixels,
        int excludedAnchorId,
        bool patchGraphOnly = false) const;

    void UpdateHover(const RetopoGuideModel& guides,
                     const RetopoSurfaceProjector& surfaceProjector,
                     HoverState& hover,
                     Vec2 screen,
                     const CameraState& camera,
                     int viewportWidth,
                     int viewportHeight,
                     float thresholdPixels,
                     bool segmentLinePreview,
                     bool deletePreview = false,
                     bool patchGraphOnly = false) const;
};

} // namespace clay::retopo
