#pragma once

#include "RetopoMeshIndex.h"
#include "RetopoSurfaceSlideSolver.h"
#include "tool/RetopoTypes.h"

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace clay::retopo {

class RetopoGuideModel;
class RetopoGuidePicker;
class RetopoSurfaceProjector;

class RetopoEditController {
public:
    explicit RetopoEditController(const RetopoSettings& settings);

    int ActiveAnchorId() const { return activeAnchorId_; }
    int ActiveSegmentId() const { return activeSegmentId_; }
    const std::string& AnchorDragSurfaceId() const { return anchorDrag_.surfaceObjectId; }
    const std::string& SegmentNudgeSurfaceId() const { return segmentNudge_.surfaceObjectId; }

    void Clear();
    bool CancelGuideEdit(RetopoGuideModel& guides);

    bool BeginAnchorDrag(int anchorId,
                         RetopoGuideModel& guides,
                         const std::shared_ptr<const RetopoMeshIndex>& surfaceMesh);
    void UpdateAnchorDrag(Vec2 screen,
                          RetopoGuideModel& guides,
                          const RetopoSurfaceProjector& projector,
                          const RetopoGuidePicker& picker,
                          const CameraState& camera,
                          int viewportWidth,
                          int viewportHeight,
                          HoverState& hover,
                          const std::shared_ptr<const RetopoMeshIndex>& surfaceMesh);
    RetopoEditCommit FinishAnchorDrag(RetopoGuideModel& guides);

    bool BeginSegmentNudge(int segmentId,
                           Vec2 startScreen,
                           const SurfacePoint& startPoint,
                           float segmentT,
                           RetopoGuideModel& guides,
                           const RetopoSurfaceProjector& projector,
                           const std::shared_ptr<const RetopoMeshIndex>& surfaceMesh,
                           const CameraState& camera,
                           int viewportHeight);
    void UpdateSegmentNudge(Vec2 screen,
                            RetopoGuideModel& guides,
                            const RetopoSurfaceProjector& projector,
                            const std::shared_ptr<const RetopoMeshIndex>& surfaceMesh);
    RetopoEditCommit FinishSegmentNudge(RetopoGuideModel& guides);

private:
    struct AnchorSegmentSlideState {
        int segmentId = -1;
        bool movingAtStart = true;
        int fixedAnchorId = -1;
        Segment originalSegment;
        SurfaceSlideSolver solver;
        std::vector<SurfaceSlideParticleInput> particles;
        std::vector<SurfaceSlideEdgeInput> edges;
        std::vector<int> supportFaces;
        std::vector<SurfaceSlideParticleOutput> outputs;
        std::shared_ptr<const RetopoMeshIndex> surfaceIndex;
        std::string surfaceObjectId;
        Mat4 surfaceToWorld;
        Mat4 worldToSurface;
        Vec3 originalMovingLocal = {};
        bool hasSolver = false;
        bool energyDeformation = false;
    };

    struct AnchorDragState {
        int anchorId = -1;
        std::string surfaceObjectId;
        RetopoMeshStamp surfaceStamp;
        std::vector<AnchorSegmentSlideState> segments;
        Snapshot before;
        int snapAnchorId = -1;
        SegmentHit snapSegmentHit;
        bool snapSegment = false;
        bool changed = false;
    };

    struct SegmentNudgeState {
        int segmentId = -1;
        RetopoMeshStamp surfaceStamp;
        Vec2 startScreen = {0.0f, 0.0f};
        SurfacePoint startPoint;
        float centerT = 0.5f;
        Segment originalSegment;
        Snapshot before;
        SurfaceSlideSolver solver;
        std::vector<SurfaceSlideParticleInput> particles;
        std::vector<SurfaceSlideEdgeInput> edges;
        std::vector<int> supportFaces;
        std::vector<SurfaceSlideParticleOutput> outputs;
        std::shared_ptr<const RetopoMeshIndex> surfaceIndex;
        std::string surfaceObjectId;
        Mat4 surfaceToWorld;
        Mat4 worldToSurface;
        Vec3 worldRight = {1.0f, 0.0f, 0.0f};
        Vec3 worldUp = {0.0f, 1.0f, 0.0f};
        float worldPerPixel = 0.01f;
        bool changed = false;
    };

    bool BuildAnchorSegmentSlide(
        RetopoGuideModel& guides,
        const Segment& original,
        int movingAnchorId,
        const std::shared_ptr<const RetopoMeshIndex>& surfaceMesh,
        bool allowMovingPointObjectMismatch,
        AnchorSegmentSlideState& out);
    void ApplyAnchorSegmentSlide(RetopoGuideModel& guides,
                                 AnchorSegmentSlideState& state,
                                 const SurfacePoint& draggedPoint);

    const RetopoSettings& settings_;
    AnchorDragState anchorDrag_;
    SegmentNudgeState segmentNudge_;
    int activeAnchorId_ = -1;
    int activeSegmentId_ = -1;
};

} // namespace clay::retopo
