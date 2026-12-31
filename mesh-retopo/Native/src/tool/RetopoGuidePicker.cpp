#include "tool/RetopoGuidePicker.h"

#include "RetopoPreviewHelpers.h"
#include "tool/RetopoGeometry.h"
#include "tool/RetopoGuideModel.h"
#include "tool/RetopoSurfaceProjector.h"

#include <algorithm>
#include <cmath>

namespace clay::retopo {

std::vector<int> RetopoGuidePicker::PickSegmentsInRectangle(
    const RetopoGuideModel& guides,
    const RetopoSurfaceProjector& surfaceProjector,
    Vec2 first, Vec2 last, const CameraState& camera,
    int viewportWidth, int viewportHeight) const {
    const Vec2 minimum{std::min(first.x, last.x), std::min(first.y, last.y)};
    const Vec2 maximum{std::max(first.x, last.x), std::max(first.y, last.y)};
    SelectionProjector projector(camera, viewportWidth, viewportHeight);
    const Vec3 forward = (camera.target - camera.position).Normalized();
    constexpr float nearDepth = 1e-4f;
    auto clipAxis = [](float origin, float direction, float low, float high, float& enter, float& exit) {
        if (std::abs(direction) < 1e-7f) return origin >= low && origin <= high;
        float a = (low - origin) / direction, b = (high - origin) / direction;
        if (a > b) std::swap(a, b);
        enter = std::max(enter, a);
        exit = std::min(exit, b);
        return enter <= exit;
    };
    std::vector<int> selected;
    for (const auto& segment : guides.Segments()) {
        if (!segment.patchGraph || segment.boundary || segment.renderPoints.size() < 2) continue;
        const auto& points = segment.renderPoints;
        const float length = PolylineLength(points);
        float travelled = 0;
        for (size_t i = 1; i < points.size(); ++i) {
            const float before = travelled, span = Distance(points[i - 1], points[i]);
            travelled += span;
            const float da = (points[i - 1] - camera.position).Dot(forward);
            const float db = (points[i] - camera.position).Dot(forward);
            if (da < nearDepth && db < nearDepth) continue;
            float nearA = 0, nearB = 1;
            if (da < nearDepth) nearA = (nearDepth - da) / (db - da);
            if (db < nearDepth) nearB = (nearDepth - da) / (db - da);
            const Vec3 worldA = Lerp(points[i - 1], points[i], nearA);
            const Vec3 worldB = Lerp(points[i - 1], points[i], nearB);
            const Vec2 a = projector.ToScreen(worldA), b = projector.ToScreen(worldB);
            float enter = 0, exit = 1;
            if (!clipAxis(a.x, b.x - a.x, minimum.x, maximum.x, enter, exit) ||
                !clipAxis(a.y, b.y - a.y, minimum.y, maximum.y, enter, exit)) continue;
            bool visible = false;
            for (float t : {enter, (enter + exit) * 0.5f, exit}) {
                const float worldT = ScreenSegmentWorldParameter(camera, worldA, worldB, t);
                SurfacePoint frame = SampleSurfaceControlFrame(
                    segment.controls,
                    length > 0 ? (before + span * (nearA + (nearB - nearA) * worldT)) / length : 0);
                frame.world = Lerp(worldA, worldB, worldT);
                if (surfaceProjector.IsWorldPointVisible(frame.world, camera, &frame)) {
                    visible = true;
                    break;
                }
            }
            if (visible) {
                selected.push_back(segment.id);
                break;
            }
        }
    }
    std::sort(selected.begin(), selected.end());
    return selected;
}

int RetopoGuidePicker::PickAnchor(
    const RetopoGuideModel& guides,
    const RetopoSurfaceProjector& surfaceProjector,
    Vec2 screen,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight,
    float thresholdPixels,
    bool patchGraphOnly) const {
    return PickAnchorExcluding(
        guides,
        surfaceProjector,
        screen,
        camera,
        viewportWidth,
        viewportHeight,
        thresholdPixels,
        -1,
        patchGraphOnly);
}

int RetopoGuidePicker::PickAnchorExcluding(
    const RetopoGuideModel& guides,
    const RetopoSurfaceProjector& surfaceProjector,
    Vec2 screen,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight,
    float thresholdPixels,
    int excludedAnchorId,
    bool patchGraphOnly) const {
    if (guides.Anchors().empty())
        return -1;

    SelectionProjector projector(camera, viewportWidth, viewportHeight);
    const float thresholdSq = thresholdPixels * thresholdPixels;
    const MeshingGuideView meshingView = guides.GetMeshingView();
    struct Candidate {
        int anchorId = -1;
        float distanceSq = 0.0f;
        SurfacePoint point;
    };
    std::vector<Candidate> candidates;
    for (const Anchor& anchor : guides.Anchors()) {
        if (anchor.id == excludedAnchorId)
            continue;
        if (patchGraphOnly && !guides.AnchorParticipatesInPatchGraph(anchor.id))
            continue;
        const SurfacePoint anchorPoint =
            ResolveAnchorSurfacePoint(meshingView, anchor);
        if (!projector.IsInFront(anchorPoint.world))
            continue;
        const Vec2 projected = projector.ToScreen(anchorPoint.world);
        const float distanceSq = (screen - projected).LengthSq();
        if (distanceSq > thresholdSq)
            continue;
        candidates.push_back({anchor.id, distanceSq, anchorPoint});
    }
    std::sort(candidates.begin(), candidates.end(),
              [](const Candidate& a, const Candidate& b) { return a.distanceSq < b.distanceSq; });
    for (const Candidate& c : candidates) {
        if (surfaceProjector.IsWorldPointVisible(
                c.point.world,
                camera,
                &c.point,
                ModelingToolPreview::kPreviewPointRadius + 1.0f)) {
            return c.anchorId;
        }
    }
    return -1;
}

int RetopoGuidePicker::PickBoundaryVertexAnchor(
    const RetopoGuideModel& guides,
    const RetopoSurfaceProjector& surfaceProjector,
    Vec2 screen,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight,
    float thresholdPixels) const {
    if (guides.Anchors().empty())
        return -1;

    SelectionProjector projector(camera, viewportWidth, viewportHeight);
    const float thresholdSq = thresholdPixels * thresholdPixels;
    const MeshingGuideView meshingView = guides.GetMeshingView();
    struct Candidate {
        int anchorId = -1;
        float distanceSq = 0.0f;
        SurfacePoint point;
    };
    std::vector<Candidate> candidates;
    for (const Anchor& anchor : guides.Anchors()) {
        if (!anchor.boundary || !anchor.boundaryVertex.IsValid())
            continue;
        const SurfacePoint anchorPoint =
            ResolveAnchorSurfacePoint(meshingView, anchor);
        if (!projector.IsInFront(anchorPoint.world))
            continue;
        const Vec2 projected = projector.ToScreen(anchorPoint.world);
        const float distanceSq = (screen - projected).LengthSq();
        if (distanceSq > thresholdSq)
            continue;
        candidates.push_back({anchor.id, distanceSq, anchorPoint});
    }
    std::sort(candidates.begin(), candidates.end(),
              [](const Candidate& a, const Candidate& b) { return a.distanceSq < b.distanceSq; });
    for (const Candidate& c : candidates) {
        if (surfaceProjector.IsWorldPointVisible(
                c.point.world,
                camera,
                &c.point,
                ModelingToolPreview::kPreviewPointRadius + 1.0f)) {
            return c.anchorId;
        }
    }
    return -1;
}

std::optional<SegmentHit> RetopoGuidePicker::PickSegment(
    const RetopoGuideModel& guides,
    const RetopoSurfaceProjector& surfaceProjector,
    Vec2 screen,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight,
    float thresholdPixels,
    bool patchGraphOnly) const {
    return PickSegmentExcludingAnchor(
        guides,
        surfaceProjector,
        screen,
        camera,
        viewportWidth,
        viewportHeight,
        thresholdPixels,
        -1,
        patchGraphOnly);
}

std::optional<SegmentHit> RetopoGuidePicker::PickSegmentExcludingAnchor(
    const RetopoGuideModel& guides,
    const RetopoSurfaceProjector& surfaceProjector,
    Vec2 screen,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight,
    float thresholdPixels,
    int excludedAnchorId,
    bool patchGraphOnly) const {
    SelectionProjector projector(camera, viewportWidth, viewportHeight);
    struct SegCandidate {
        SegmentHit hit;
        const Segment* segment = nullptr;
        float arcFraction = 0.0f;
    };
    std::vector<SegCandidate> candidates;

    for (const Segment& segment : guides.Segments()) {
        if (patchGraphOnly && !segment.patchGraph)
            continue;
        if (!SegmentRenderable(segment))
            continue;
        if (excludedAnchorId >= 0 &&
            (segment.anchorA == excludedAnchorId ||
             segment.anchorB == excludedAnchorId)) {
            continue;
        }

        const std::vector<Vec3>& points = segment.renderPoints;
        const float length = PolylineLength(points);
        float travelled = 0.0f;
        for (size_t i = 0; i + 1u < points.size(); ++i) {
            const float before = travelled;
            const float spanLength = Distance(points[i], points[i + 1u]);
            travelled += spanLength;
            if (!projector.IsInFront(points[i]) ||
                !projector.IsInFront(points[i + 1u])) {
                continue;
            }

            const Vec2 a = projector.ToScreen(points[i]);
            const Vec2 b = projector.ToScreen(points[i + 1u]);
            float localT = 0.0f;
            const float distance =
                DistancePointSegment2D(screen, a, b, &localT);
            if (distance > thresholdPixels)
                continue;

            const Vec2 candidateScreen = Lerp(a, b, localT);
            const float worldT = ScreenSegmentWorldParameter(camera, points[i], points[i + 1u], localT);
            const Vec3 candidateWorld =
                Lerp(points[i], points[i + 1u], worldT);
            SegmentHit hit;
            hit.segmentId = segment.id;
            hit.distancePixels = distance;
            hit.screen = candidateScreen;
            hit.world = candidateWorld;
            hit.renderIndex = static_cast<int>(i);
            hit.renderT = worldT;
            hit.segmentT = (static_cast<float>(i) + worldT) /
                           static_cast<float>(points.size() - 1u);
            const float arcFraction =
                length > 0.0f ? (before + spanLength * worldT) / length : 0.0f;
            candidates.push_back({hit, &segment, arcFraction});
        }
    }

    std::sort(candidates.begin(), candidates.end(),
              [](const SegCandidate& a, const SegCandidate& b) {
                  return a.hit.distancePixels < b.hit.distancePixels;
              });
    for (const SegCandidate& c : candidates) {
        SurfacePoint candidateFrame =
            SampleSurfaceControlFrame(c.segment->controls, c.arcFraction);
        candidateFrame.world = c.hit.world;
        if (surfaceProjector.IsWorldPointVisible(
                c.hit.world,
                camera,
                &candidateFrame)) {
            return c.hit;
        }
    }
    return std::nullopt;
}

void RetopoGuidePicker::UpdateHover(
    const RetopoGuideModel& guides,
    const RetopoSurfaceProjector& surfaceProjector,
    HoverState& hover,
    Vec2 screen,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight,
    float thresholdPixels,
    bool segmentLinePreview,
    bool deletePreview,
    bool patchGraphOnly) const {
    hover.segmentLine = segmentLinePreview;
    hover.deleteModifier = deletePreview;
    hover.anchorId =
        PickAnchor(guides,
                   surfaceProjector,
                   screen,
                   camera,
                   viewportWidth,
                   viewportHeight,
                   deletePreview ? thresholdPixels : AnchorRadiusPixels(thresholdPixels),
                   patchGraphOnly);
    hover.segmentId = -1;
    hover.hasSegmentHit = false;
    if (hover.anchorId < 0) {
        const std::optional<SegmentHit> hit =
            PickSegment(guides,
                        surfaceProjector,
                        screen,
                        camera,
                        viewportWidth,
                        viewportHeight,
                        thresholdPixels,
                        patchGraphOnly);
        if (hit) {
            hover.segmentId = hit->segmentId;
            hover.segmentHit = *hit;
            hover.hasSegmentHit = true;
        }
    }
}

} // namespace clay::retopo
