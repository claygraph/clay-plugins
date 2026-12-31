#include "tool/RetopoBoundarySpanGesture.h"

#include "tool/RetopoGeometry.h"
#include "tool/RetopoGuideModel.h"
#include "tool/RetopoGuidePicker.h"
#include "tool/RetopoSurfaceProjector.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace clay::retopo {

namespace {

constexpr float kBoundaryDragSampleSpacingPixels = 2.0f;
constexpr float kBoundaryRoleDecisionRatio = 0.58f;
constexpr float kBoundaryRoleAlignment = 0.55f;

bool BoundarySegmentHoverFollowsMotion(
    const RetopoGuideModel& guides,
    const RetopoSurfaceProjector& surfaceProjector,
    Vec2 previousLocal,
    Vec2 local,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight,
    float thresholdPixels) {
    const Vec2 motion = local - previousLocal;
    const float motionLengthSq = motion.LengthSq();
    if (motionLengthSq <= 1.0e-4f)
        return false;

    const Vec2 motionDir = motion / std::sqrt(motionLengthSq);
    SelectionProjector projector(camera,
                                 std::max(1, viewportWidth),
                                 std::max(1, viewportHeight));
    const float thresholdSq = thresholdPixels * thresholdPixels;

    for (const Segment& segment : guides.Segments()) {
        if (!segment.boundary || !SegmentRenderable(segment))
            continue;

        const std::vector<Vec3>& points = segment.renderPoints;
        for (size_t i = 0; i + 1u < points.size(); ++i) {
            if (!projector.IsInFront(points[i]) ||
                !projector.IsInFront(points[i + 1u])) {
                continue;
            }

            const Vec2 a = projector.ToScreen(points[i]);
            const Vec2 b = projector.ToScreen(points[i + 1u]);
            float localT = 0.0f;
            const float distance =
                DistancePointSegment2D(local, a, b, &localT);
            if (distance * distance > thresholdSq)
                continue;

            const Vec2 segmentScreen = b - a;
            const float segmentLengthSq = segmentScreen.LengthSq();
            if (segmentLengthSq <= 1.0e-4f)
                continue;

            const Vec2 segmentDir =
                segmentScreen / std::sqrt(segmentLengthSq);
            if (std::fabs(motionDir.Dot(segmentDir)) < kBoundaryRoleAlignment)
                continue;

            const Vec3 candidateWorld =
                Lerp(points[i], points[i + 1u], localT);
            if (!surfaceProjector.IsWorldPointVisible(candidateWorld,
                                                      camera)) {
                continue;
            }

            return true;
        }
    }

    return false;
}

} // namespace

void RetopoBoundarySpanGesture::Clear() {
    before_ = {};
    startAnchorId_ = -1;
    active_ = false;
    requiresBoundaryDragIntent_ = false;
    role_ = Role::Undecided;
    roleTravelPixels_ = 0.0f;
    boundaryRoleTravelPixels_ = 0.0f;
    previewPoints_.clear();
    candidatePoints_.clear();
    candidateControls_.clear();
    dragPoints_.clear();
}

bool RetopoBoundarySpanGesture::Begin(
    RetopoGuideModel& guides,
    const RetopoGuidePicker& picker,
    const RetopoSurfaceProjector& projector,
    Vec2 local,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight,
    float snapPixels,
    HoverState& hover,
    bool allowPatchGraphStart) {
    const int anchorId = picker.PickBoundaryVertexAnchor(guides,
                                                         projector,
                                                         local,
                                                         camera,
                                                         viewportWidth,
                                                         viewportHeight,
                                                         snapPixels);
    if (anchorId < 0)
        return false;
    if (!allowPatchGraphStart &&
        guides.AnchorParticipatesInPatchGraph(anchorId)) {
        return false;
    }

    Clear();
    before_ = guides.CaptureSnapshot();
    startAnchorId_ = anchorId;
    active_ = true;
    requiresBoundaryDragIntent_ = allowPatchGraphStart;
    role_ = requiresBoundaryDragIntent_ ? Role::Undecided : Role::Boundary;
    dragPoints_.push_back(local);
    hover.Clear();
    hover.anchorId = anchorId;
    return true;
}

void RetopoBoundarySpanGesture::Update(
    const RetopoGuideModel& guides,
    const RetopoGuidePicker& picker,
    const RetopoSurfaceProjector& projector,
    Vec2 local,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight,
    float snapPixels,
    HoverState& hover) {
    if (!active_)
        return;

    const bool shouldRecordSample =
        dragPoints_.empty() ||
        Distance(dragPoints_.back(), local) >= kBoundaryDragSampleSpacingPixels;
    const Vec2 previousLocal = dragPoints_.empty() ? local : dragPoints_.back();
    if (shouldRecordSample) {
        dragPoints_.push_back(local);
        RecordDualRoleSample(guides,
                             projector,
                             previousLocal,
                             local,
                             camera,
                             viewportWidth,
                             viewportHeight,
                             snapPixels);
    }

    previewPoints_.clear();
    candidatePoints_.clear();
    candidateControls_.clear();
    hover.Clear();

    const Anchor* start = guides.FindAnchor(startAnchorId_);
    if (!start)
        return;

    if (role_ == Role::Boundary) {
        previewPoints_.push_back(start->point.world);
        Vec3 cursorWorld = start->point.world;
        const std::optional<Vec3> delta =
            projector.ViewPlaneDragDelta(
                projector.ToViewportScreen(dragPoints_.front()),
                projector.ToViewportScreen(local),
                start->point.world,
                projector.CameraFacingDragPlaneNormal());
        if (delta)
            cursorWorld += *delta;
        previewPoints_.push_back(cursorWorld);
    }

    if (role_ == Role::Stroke)
        return;

    const int endAnchorId = picker.PickBoundaryVertexAnchor(guides,
                                                            projector,
                                                            local,
                                                            camera,
                                                            viewportWidth,
                                                            viewportHeight,
                                                            snapPixels);
    if (endAnchorId < 0)
        return;

    const Anchor* end = guides.FindAnchor(endAnchorId);
    if (!end)
        return;

    hover.anchorId = endAnchorId;
    std::vector<SurfacePoint> controls;
    if (!guides.BuildBoundaryPathControls(startAnchorId_,
                                          endAnchorId,
                                          controls)) {
        return;
    }

    candidateControls_ = std::move(controls);
    if (role_ != Role::Boundary)
        return;

    candidatePoints_.push_back(end->point.world);
}

void RetopoBoundarySpanGesture::RecordDualRoleSample(
    const RetopoGuideModel& guides,
    const RetopoSurfaceProjector& projector,
    Vec2 previousLocal,
    Vec2 local,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight,
    float snapPixels) {
    if (!requiresBoundaryDragIntent_ || role_ != Role::Undecided)
        return;

    const float boundaryThreshold =
        std::max(6.0f, std::min(snapPixels * 0.5f, 14.0f));
    const float sampleTravel = Distance(previousLocal, local);
    if (sampleTravel <= 1.0e-4f)
        return;

    roleTravelPixels_ += sampleTravel;
    if (BoundarySegmentHoverFollowsMotion(guides,
                                          projector,
                                          previousLocal,
                                          local,
                                          camera,
                                          viewportWidth,
                                          viewportHeight,
                                          boundaryThreshold)) {
        boundaryRoleTravelPixels_ += sampleTravel;
    }

    const float hitRatio =
        boundaryRoleTravelPixels_ / std::max(1.0f, roleTravelPixels_);
    const float decisionTravel =
        std::max(18.0f, std::min(snapPixels * 1.25f, 34.0f));
    if (roleTravelPixels_ < decisionTravel)
        return;

    role_ = hitRatio >= kBoundaryRoleDecisionRatio
        ? Role::Boundary
        : Role::Stroke;
}

std::optional<RetopoEditCommit> RetopoBoundarySpanGesture::Finish(
    RetopoGuideModel& guides,
    const RetopoGuidePicker& picker,
    const RetopoSurfaceProjector& projector,
    Vec2 local,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight,
    float snapPixels) {
    if (!active_)
        return std::nullopt;

    const int endAnchorId = picker.PickBoundaryVertexAnchor(guides,
                                                            projector,
                                                            local,
                                                            camera,
                                                            viewportWidth,
                                                            viewportHeight,
                                                            snapPixels);
    if (endAnchorId < 0)
        return std::nullopt;

    if (guides.PromoteBoundarySpan(startAnchorId_, endAnchorId) < 0)
        return std::nullopt;

    RetopoEditCommit commit;
    commit.before = before_;
    commit.changed = !guides.SnapshotEquals(before_, guides.CaptureSnapshot());
    commit.actionName = "Promote Retopo Boundary Span";
    return commit;
}

void RetopoBoundarySpanGesture::Cancel(RetopoGuideModel& guides,
                                       HoverState& hover) {
    if (active_)
        guides.RestoreSnapshot(before_);
    Clear();
    hover.Clear();
}

} // namespace clay::retopo
