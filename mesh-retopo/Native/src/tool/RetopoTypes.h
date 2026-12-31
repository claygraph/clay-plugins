#pragma once

#include "RetopoMathTypes.h"

#include <span>
#include <string>
#include <vector>

namespace clay::retopo {

struct SurfacePoint {
    Vec3 world = {0.0f, 0.0f, 0.0f};
    Vec3 normal = {0.0f, 1.0f, 0.0f};
    bool hasNormal = false;
    std::string objectId;
    FaceId faceId;
    VertexId boundaryVertex;
    EdgeId boundaryEdge;
    float boundaryEdgeT = 0.0f;
};

struct Anchor {
    int id = -1;
    SurfacePoint point;
    bool corner = true;
    bool intersection = false;
    bool snapped = false;
    bool boundary = false;
    VertexId boundaryVertex;
    EdgeId boundaryEdge;
    float boundaryEdgeT = 0.0f;
};

struct Segment {
    int id = -1;
    int anchorA = -1;
    int anchorB = -1;
    bool closed = false;
    bool boundary = false;
    bool patchGraph = true;
    // In Field Guided mode, true = Hard Edge constraint (embedded as an exact
    // output mesh edge); false = soft Flow Guide (biases the cross-field direction).
    bool hardEdge = true;
    // Closed-stroke provenance survives splitting and adjoining patch creation.
    // It is not a separate meshing primitive: all resulting arcs are shared
    // boundaries in the same directed curve network.
    int loopId = 0;
    // Zero follows global spacing; positive values prescribe output mesh edges.
    int divisions = 0;
    // Invocation-local provenance for resolved counts after surface splitting.
    // This is derived data, excluded from USD.
    int sourceSegmentId = 0;
    // Corner flags on the two incoming halfedges (-1: infer from the turn,
    // 0: continue a logical side, 1: end a logical side).
    int cornerA = -1;
    int cornerB = -1;
    EdgeId boundaryEdge;
    float boundaryT0 = 0.0f;
    float boundaryT1 = 1.0f;
    std::vector<SurfacePoint> controls;
    std::vector<Vec3> renderPoints;
};

struct PatchFace {
    int id = -1;
    std::vector<int> anchors;
    std::vector<int> segments;
    std::vector<size_t> cornerIndices;
    float area = 0.0f;
    bool suppressed = false;
    // Artist-selected valid pattern candidate index (cycled with Tab).
    int patternIndex = 0;
    // Soft Pole Target: steers the patch's primary interior pole toward this
    // world-space surface point while keeping the patch boundary and quad validity intact.
    bool hasPoleTarget = false;
    Vec3 poleTargetWorld = {0.0f, 0.0f, 0.0f};
};

struct AnchorSegmentOrder {
    int anchorId = -1;
    std::vector<int> segmentIds;
};

struct StrokeSample {
    SurfacePoint point;
    Vec2 screen = {0.0f, 0.0f};
    int snapAnchor = -1;
    int snapSegment = -1;
    float snapSegmentT = 0.0f;
    bool intersection = false;
    bool symmetryLine = false;
};

struct BoundaryConstraint {
    SurfacePoint a;
    SurfacePoint b;
    VertexId vertexA;
    VertexId vertexB;
    EdgeId edge;
};

struct SegmentHit {
    int segmentId = -1;
    Vec3 world = {0.0f, 0.0f, 0.0f};
    Vec2 screen = {0.0f, 0.0f};
    float distancePixels = 0.0f;
    float segmentT = 0.0f;
    int renderIndex = -1;
    float renderT = 0.0f;
};

enum class StrokeMergeKind {
    SnapEndpointToAnchor,
    CloseNearMissTJunction,
    MergeParallelSegment,
    CloseSelfLoop,
};

struct StrokeMergeIndicator {
    StrokeMergeKind kind = StrokeMergeKind::SnapEndpointToAnchor;
    bool isStartEndpoint = false;
    Vec3 fromWorld = {0.0f, 0.0f, 0.0f};
    Vec3 targetWorld = {0.0f, 0.0f, 0.0f};
    SurfacePoint targetPoint;
    int targetAnchorId = -1;
    int targetSegmentId = -1;
    float targetSegmentT = 0.0f;
};

struct Snapshot {
    std::vector<Anchor> anchors;
    std::vector<Segment> segments;
    std::vector<PatchFace> faces;
    std::vector<AnchorSegmentOrder> anchorSegmentOrders;
    std::vector<std::vector<int>> suppressedPatchAnchorCycles;
    // Explicit quad-cap overrides for terminal loops participating in an annulus/tube.
    std::vector<int> cappedLoopIds;
    int nextAnchorId = 1;
    int nextSegmentId = 1;
    int nextFaceId = 1;
};

struct RetopoEditCommit {
    Snapshot before;
    bool changed = false;
    std::string actionName;
};

enum class RetopoResolutionMode {
    Uniform = 0,
    AdaptiveError = 1,
};

enum class RetopoSolverMode {
    ManualPatch = 0,
    FieldGuided = 1,
};

struct RetopoSettings {
    float sampleSpacing = 0.05f;
    float snapPixels = 24.0f;
    float nudgeFalloffDistance = 0.0f;
    float drawFilterPixels = 7.0f;
    float simplifyToleranceScale = 4.0f;
    float strokeSmoothStrength = 0.95f;
    float cornerAngleDegrees = 48.0f;
    float maxSegmentCurvatureDegrees = 90.0f;
    float depthBiasMultiplier = 1.0f;
    int strokeSmoothIterations = 8;
    bool autoSpacing = true;
    RetopoResolutionMode resolutionMode = RetopoResolutionMode::Uniform;
    float surfaceError = 0.005f;
    float minEdgeLength = 0.0f;
    float maxEdgeLength = 0.0f;
    RetopoSolverMode solverMode = RetopoSolverMode::ManualPatch;
    float adaptiveDensity = 0.65f;
    float guideStrength = 0.85f;
};

struct HoverState {
    int anchorId = -1;
    int segmentId = -1;
    SegmentHit segmentHit;
    bool hasSegmentHit = false;
    bool segmentLine = false;
    bool deleteModifier = false;
    int polePatchId = -1;
    int poleValence = 0;
    Vec3 poleWorld = {0.0f, 0.0f, 0.0f};
    bool poleIsPinned = false;

    void Clear() {
        anchorId = -1;
        segmentId = -1;
        segmentHit = {};
        hasSegmentHit = false;
        segmentLine = false;
        deleteModifier = false;
        polePatchId = -1;
        poleValence = 0;
        poleWorld = {0.0f, 0.0f, 0.0f};
        poleIsPinned = false;
    }
};

struct RetopoBranchBridge {
    int                       loopA = 0;
    int                       loopB = 0;
    std::vector<SurfacePoint> path;
};

struct MeshingGuideView {
    std::span<const Anchor> anchors;
    std::span<const Segment> segments;
    std::span<const PatchFace> faces;

    bool empty() const {
        return anchors.empty() && segments.empty() && faces.empty();
    }
};

} // namespace clay::retopo
