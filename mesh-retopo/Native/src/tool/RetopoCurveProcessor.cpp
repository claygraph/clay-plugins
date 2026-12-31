#include "tool/RetopoCurveProcessor.h"

#include "tool/RetopoConstants.h"
#include "tool/RetopoGeometry.h"
#include "tool/RetopoGuideModel.h"
#include "tool/RetopoSurfaceProjector.h"

#include <algorithm>
#include <cmath>

namespace clay::retopo {

std::vector<Vec3> RetopoCurveProcessor::BuildSmoothedRenderPoints(
    const std::vector<SurfacePoint>& controls,
    const RetopoSettings& settings) {
    std::vector<Vec3> result;
    if (controls.empty())
        return result;
    if (controls.size() == 1u) {
        result.push_back(controls.front().world);
        return result;
    }

    float controlLength = 0.0f;
    for (size_t i = 1; i < controls.size(); ++i)
        controlLength += Distance(controls[i - 1].world, controls[i].world);
    const float spacing = std::max(kMinSegmentLength, std::clamp(
        settings.sampleSpacing, controlLength / 4096.0f, controlLength / 64.0f));
    const float stepTolerance = std::min(kMinSegmentLength, spacing * 0.001f);
    const bool closed =
        controls.size() > 3u &&
        Distance(controls.front().world, controls.back().world) <= spacing * 0.5f;
    std::vector<Vec3> dense;
    dense.reserve(controls.size() * 8u);
    for (size_t i = 0; i + 1u < controls.size(); ++i) {
        const Vec3 previous =
            (i == 0u)
                ? (closed ? controls[controls.size() - 2u].world
                          : controls[i].world)
                : controls[i - 1u].world;
        const Vec3 p0 = controls[i].world;
        const Vec3 p1 = controls[i + 1u].world;
        const Vec3 next =
            (i + 2u < controls.size())
                ? controls[i + 2u].world
                : (closed ? controls[1u].world
                          : controls[i + 1u].world);
        const Vec3 chord = p1 - p0;
        Vec3 tangent0 =
            (i == 0u && !closed) ? chord * 0.5f : (p1 - previous) * 0.5f;
        Vec3 tangent1 =
            (i + 2u >= controls.size() && !closed) ? chord * 0.5f
                                                   : (next - p0) * 0.5f;
        tangent0 = ClampCurveTangentToChord(tangent0, chord);
        tangent1 = ClampCurveTangentToChord(tangent1, chord);

        const float length = std::max(Distance(p0, p1), spacing);
        const int steps =
            std::clamp(static_cast<int>(std::ceil(length / spacing)) * 4,
                       4,
                       96);
        for (int s = 0; s < steps; ++s) {
            const float t = static_cast<float>(s) / static_cast<float>(steps);
            dense.push_back(HermitePoint(p0, tangent0, p1, tangent1, t));
        }
    }
    dense.push_back(controls.back().world);

    result.reserve(dense.size());
    result.push_back(dense.front());
    float carry = 0.0f;
    Vec3 previous = dense.front();
    for (size_t i = 1u; i < dense.size(); ++i) {
        Vec3 current = dense[i];
        float segmentLength = Distance(previous, current);
        if (segmentLength <= stepTolerance) {
            previous = current;
            continue;
        }

        while (carry + segmentLength >= spacing) {
            const float t = (spacing - carry) / segmentLength;
            const Vec3 point = Lerp(previous, current, t);
            result.push_back(point);
            previous = point;
            segmentLength = Distance(previous, current);
            carry = 0.0f;
            if (segmentLength <= stepTolerance)
                break;
        }
        carry += segmentLength;
        previous = current;
    }

    if (Distance(result.back(), dense.back()) > spacing * 0.25f)
        result.push_back(dense.back());
    else
        result.back() = dense.back();

    return result;
}

int RetopoCurveProcessor::DesiredNudgeControlCount(
    const Segment& segment,
    const RetopoSettings& settings) {
    float length = PolylineLength(segment.renderPoints);
    if (length <= kMinSegmentLength && segment.controls.size() >= 2u) {
        length =
            Distance(segment.controls.front().world, segment.controls.back().world);
    }

    const float controlSpacing = std::max(settings.sampleSpacing * 4.0f, 0.01f);
    int desired = static_cast<int>(std::ceil(length / controlSpacing)) + 1;
    desired = std::clamp(desired, 5, 25);
    if ((desired & 1) == 0)
        ++desired;
    return desired;
}

SurfacePoint RetopoCurveProcessor::SampleSegmentForNudge(
    const Segment& segment,
    float t,
    const RetopoSurfaceProjector& projector) {
    if (segment.controls.empty())
        return {};

    if (segment.controls.size() == 1u)
        return segment.controls.front();

    const float controlScaled =
        RetopoClamp01(t) * static_cast<float>(segment.controls.size() - 1u);
    const size_t controlIndex =
        std::min(segment.controls.size() - 2u,
                 static_cast<size_t>(std::floor(controlScaled)));
    const float localT = controlScaled - static_cast<float>(controlIndex);
    SurfacePoint fallback =
        LerpSurfacePoint(segment.controls[controlIndex],
                         segment.controls[controlIndex + 1u],
                         localT);

    if (segment.renderPoints.size() >= 2u) {
        const float renderScaled =
            RetopoClamp01(t) * static_cast<float>(segment.renderPoints.size() - 1u);
        const size_t renderIndex =
            std::min(segment.renderPoints.size() - 2u,
                     static_cast<size_t>(std::floor(renderScaled)));
        const float renderT = renderScaled - static_cast<float>(renderIndex);
        fallback.world =
            Lerp(segment.renderPoints[renderIndex],
                       segment.renderPoints[renderIndex + 1u],
                       renderT);
    }

    return projector.ProjectWorldLocallyToSurface(fallback.world, fallback);
}

float RetopoCurveProcessor::PrepareSegmentForNudge(
    RetopoGuideModel& guides,
    Segment& segment,
    const SurfacePoint& startPoint,
    float segmentT,
    const RetopoSurfaceProjector& projector,
    const RetopoSettings& settings) {
    guides.EnsureSegmentEndpointControls(segment);
    guides.RebuildSegment(segment);

    const int desiredCount = DesiredNudgeControlCount(segment, settings);
    const size_t workingCount = static_cast<size_t>(desiredCount);
    const size_t protectedIndex =
        NearestInteriorControlIndex(workingCount, segmentT);
    const float protectedT =
        static_cast<float>(protectedIndex) /
        static_cast<float>(workingCount - 1u);

    std::vector<SurfacePoint> controls;
    controls.reserve(workingCount);
    for (size_t i = 0; i < workingCount; ++i) {
        const float t =
            static_cast<float>(i) / static_cast<float>(workingCount - 1u);
        if (i == protectedIndex) {
            controls.push_back(
                projector.ProjectWorldLocallyToSurface(startPoint.world, startPoint));
        } else {
            controls.push_back(SampleSegmentForNudge(segment, t, projector));
        }
    }

    segment.controls = std::move(controls);
    guides.EnsureSegmentEndpointControls(segment);
    guides.RebuildSegment(segment);
    return protectedT;
}

} // namespace clay::retopo
