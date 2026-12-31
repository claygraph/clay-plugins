#pragma once

#include "tool/RetopoTypes.h"

#include <optional>

namespace clay::retopo {

class RetopoGuideModel {
public:
    explicit RetopoGuideModel(const RetopoSettings& settings);

    const std::vector<Anchor>& Anchors() const { return anchors_; }
    const std::vector<Segment>& Segments() const { return segments_; }
    const std::vector<PatchFace>& Faces() const { return faces_; }

    MeshingGuideView GetMeshingView() const;

    void Clear();
    void ClearUserGuides();
    void SetBoundaryConstraints(const std::vector<BoundaryConstraint>& constraints);
    void ClearBoundaryConstraints();
    bool HasUserCurves() const;

    Snapshot CaptureSnapshot() const;
    void RestoreSnapshot(const Snapshot& snapshot);
    bool SnapshotEquals(const Snapshot& a, const Snapshot& b) const;

    Anchor* FindAnchor(int id);
    const Anchor* FindAnchor(int id) const;
    Segment* FindSegment(int id);
    const Segment* FindSegment(int id) const;
    PatchFace* FindFace(int id);
    const PatchFace* FindFace(int id) const;
    bool AnchorParticipatesInPatchGraph(int anchorId) const;
    bool SetPatchSuppressed(int faceId, bool suppressed);
    bool SetPatchSuppressedByAnchorCycle(const std::vector<int>& anchors,
                                         bool suppressed);
    void ApplySuppressedPatchStates(std::vector<PatchFace>& faces) const;
    void ApplyPatchOverrides(std::vector<PatchFace>& faces) const;
    bool SetPatchPoleTarget(int faceId, std::optional<Vec3> targetWorld);
    bool SetPatchPoleTargetByAnchorCycle(const std::vector<int>& anchors,
                                         std::optional<Vec3> targetWorld);
    bool CyclePatchPattern(int faceId, int delta = 1);
    bool CyclePatchPatternByAnchorCycle(const std::vector<int>& anchors,
                                        int delta = 1);
    int ToggleAnchorCornerState(int anchorId);
    bool IsLoopCapped(int loopId) const;
    bool ToggleLoopCap(int loopId);
    const std::vector<int>& CappedLoopIds() const { return cappedLoopIds_; }
    std::vector<int> SegmentIdsForLoop(int loopId) const;

    int EnsureAnchorForSample(const StrokeSample& sample,
                              bool corner,
                              bool intersection);
    int SplitSegmentAtPoint(int segmentId,
                            const SurfacePoint& point,
                            float segmentT,
                            bool intersection);
    int AddSegment(int anchorA,
                   int anchorB,
                   std::vector<SurfacePoint> controls,
                   bool boundary = false,
                   EdgeId boundaryEdge = {},
                   float boundaryT0 = 0.0f,
                   float boundaryT1 = 1.0f,
                   bool patchGraph = true);
    int PromoteBoundarySpan(int anchorA, int anchorB);
    bool BuildBoundaryPathControls(int anchorA,
                                   int anchorB,
                                   std::vector<SurfacePoint>& controls) const;
    bool BuildBoundaryPathControls(const SurfacePoint& a,
                                   const SurfacePoint& b,
                                   std::vector<SurfacePoint>& controls) const;
    bool DeleteAnchorById(int anchorId);
    bool DeleteSegmentById(int segmentId);
    void MergeAnchorIntoAnchor(int sourceAnchorId, int targetAnchorId);
    void PopLastSegment();

    void RebuildAllSegments();
    void RebuildSegment(Segment& segment) const;
    void EnsureSegmentEndpointControls(Segment& segment) const;
    void BeginTopologyRebuildBatch();
    void EndTopologyRebuildBatch();

private:
    int CreateAnchor(const SurfacePoint& point,
                     bool corner,
                     bool intersection,
                     bool snapped);
    void ClearBoundaryConstraints(bool rebuildFaces);
    void RemoveInvalidSegments();
    void RemoveOrphanAnchors();
    void RebuildTopologyFaces();
    void RememberSuppressedPatch(const PatchFace& face);

    const RetopoSettings& settings_;
    std::vector<Anchor> anchors_;
    std::vector<Segment> segments_;
    std::vector<PatchFace> faces_;
    std::vector<AnchorSegmentOrder> anchorSegmentOrders_;
    std::vector<std::vector<int>> suppressedPatchAnchorCycles_;
    std::vector<int> cappedLoopIds_;
    int nextAnchorId_ = 1;
    int nextSegmentId_ = 1;
    int nextFaceId_ = 1;
    int topologyRebuildBatchDepth_ = 0;
    bool topologyRebuildPending_ = false;
};

} // namespace clay::retopo
