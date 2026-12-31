#pragma once

#include "tool/RetopoTypes.h"

#include <vector>

namespace clay::retopo {

class RetopoGuideModel;
class RetopoSurfaceProjector;

class RetopoCurveProcessor {
public:
    static std::vector<Vec3> BuildSmoothedRenderPoints(
        const std::vector<SurfacePoint>& controls,
        const RetopoSettings& settings);

    static int DesiredNudgeControlCount(const Segment& segment,
                                        const RetopoSettings& settings);

    static SurfacePoint SampleSegmentForNudge(
        const Segment& segment,
        float t,
        const RetopoSurfaceProjector& projector);

    static float PrepareSegmentForNudge(RetopoGuideModel& guides,
                                        Segment& segment,
                                        const SurfacePoint& startPoint,
                                        float segmentT,
                                        const RetopoSurfaceProjector& projector,
                                        const RetopoSettings& settings);
};

} // namespace clay::retopo
