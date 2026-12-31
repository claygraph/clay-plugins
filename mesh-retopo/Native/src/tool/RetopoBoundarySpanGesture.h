#pragma once

#include "tool/RetopoTypes.h"

#include <optional>
#include <vector>

namespace clay::retopo {

class RetopoGuideModel;
class RetopoGuidePicker;
class RetopoSurfaceProjector;

class RetopoBoundarySpanGesture {
private:
    enum class Role {
        Undecided,
        Boundary,
        Stroke,
    };

public:
    const std::vector<Vec3>& PreviewPoints() const { return previewPoints_; }
    const std::vector<Vec3>& CandidatePoints() const { return candidatePoints_; }
    bool HasCandidate() const { return !candidatePoints_.empty(); }
    bool IsBoundaryRoleActive() const { return role_ == Role::Boundary; }

    void Clear();

    bool Begin(RetopoGuideModel& guides,
               const RetopoGuidePicker& picker,
               const RetopoSurfaceProjector& projector,
               Vec2 local,
               const CameraState& camera,
               int viewportWidth,
               int viewportHeight,
               float snapPixels,
               HoverState& hover,
               bool allowPatchGraphStart = false);

    void Update(const RetopoGuideModel& guides,
                const RetopoGuidePicker& picker,
                const RetopoSurfaceProjector& projector,
                Vec2 local,
                const CameraState& camera,
                int viewportWidth,
                int viewportHeight,
                float snapPixels,
                HoverState& hover);

    std::optional<RetopoEditCommit> Finish(
        RetopoGuideModel& guides,
        const RetopoGuidePicker& picker,
        const RetopoSurfaceProjector& projector,
        Vec2 local,
        const CameraState& camera,
        int viewportWidth,
        int viewportHeight,
        float snapPixels);

    void Cancel(RetopoGuideModel& guides, HoverState& hover);

private:
    void RecordDualRoleSample(const RetopoGuideModel& guides,
                              const RetopoSurfaceProjector& projector,
                              Vec2 previousLocal,
                              Vec2 local,
                              const CameraState& camera,
                              int viewportWidth,
                              int viewportHeight,
                              float snapPixels);

    Snapshot before_;
    int startAnchorId_ = -1;
    bool active_ = false;
    bool requiresBoundaryDragIntent_ = false;
    Role role_ = Role::Undecided;
    float roleTravelPixels_ = 0.0f;
    float boundaryRoleTravelPixels_ = 0.0f;
    std::vector<Vec3> previewPoints_;
    std::vector<Vec3> candidatePoints_;
    std::vector<SurfacePoint> candidateControls_;
    std::vector<Vec2> dragPoints_;
};

} // namespace clay::retopo
