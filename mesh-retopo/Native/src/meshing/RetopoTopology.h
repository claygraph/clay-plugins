#pragma once

#include "tool/RetopoTypes.h"

#include <utility>
#include <vector>

namespace clay::retopo {

struct RetopoCurveVertex {
    SurfacePoint point;
    int          anchorId = -1; // Authored/shared junction, or -1 for a dense curve sample.
};

// Indices address this immutable compiled network, never scene/runtime IDs.
// Each halfedge owns its left patch; its twin owns the opposite side.
struct RetopoHalfedge {
    int  segmentId  = -1;
    int  fromAnchor = -1;
    int  toAnchor   = -1;
    int  twin       = -1;
    int  next       = -1;
    int  halfchain  = -1;
    int  patchId    = -1;
    bool corner     = false;
    int  fromVertex = -1;
    int  toVertex   = -1;
};

struct RetopoHalfchain {
    int              twin       = -1;
    int              boundaryId = -1;
    int              patchId    = -1;
    std::vector<int> halfedges;
};

struct RetopoBoundaryNetwork {
    std::vector<RetopoCurveVertex> vertices;
    std::vector<RetopoHalfedge>    halfedges;
    std::vector<RetopoHalfchain>   halfchains;
    // One canonical curve per opposing halfchain pair. Patch cycles reference
    // these identities, so sampling/count reconciliation and welding have one
    // owner even at T-junctions and shared intermediate tube rings.
    Snapshot    meshing;
    std::string error;
};

RetopoBoundaryNetwork BuildRetopoBoundaryNetwork(MeshingGuideView guides);

// Split geometric crossings into shared network vertices, including generated
// cylinder-tool curves crossing ordinary guides. Runs only at cold rebuilds.
struct RetopoSurfaceCrossing {
    int          segmentA = -1, segmentB = -1;
    float        parameterA = 0, parameterB = 0;
    SurfacePoint point;
};
bool SplitRetopoNetworkIntersections(Snapshot& network, std::string& error,
                                     std::span<const RetopoSurfaceCrossing> surfaceCrossings   = {},
                                     bool                                   findWorldCrossings = true);

std::vector<int> CanonicalRetopoCycle(const std::vector<int>& cycle);

std::vector<AnchorSegmentOrder> BuildRetopoAnchorSegmentOrders(std::span<const Anchor>             anchors,
                                                               std::span<const Segment>            segments,
                                                               std::span<const AnchorSegmentOrder> previousOrders);

// Walk oriented patch boundaries between designated boundary anchors. Return
// interior-facing open boundaries, including the final boundary anchor. Their
// segments omit only the closing edge; retain this directed ownership when
// adding that edge rather than rediscovering from its approximate tangent.
std::vector<PatchFace> FindRetopoOpenPatchBoundaries(std::span<const Anchor> anchors, std::span<const Segment> segments,
                                                     std::span<const AnchorSegmentOrder> anchorSegmentOrders,
                                                     std::span<const int>                boundaryAnchorIds);

bool FinalizeRetopoPatchFace(std::span<const Anchor> anchors, std::span<const Segment> segments, PatchFace& face);

// Thin candidates bypass only the display-space area ratio. They require
// a source-disk and directed-side proof before becoming owned patch faces.
std::vector<PatchFace> BuildRetopoPatchFaces(std::span<const Anchor> anchors, std::span<const Segment> segments,
                                             std::span<const AnchorSegmentOrder> anchorSegmentOrders,
                                             std::span<const PatchFace> previousFaces, int& nextFaceId,
                                             bool includeThinCandidates = false);

std::vector<PatchFace> BuildRetopoPatchFaces(std::span<const Anchor> anchors, std::span<const Segment> segments,
                                             std::span<const PatchFace> previousFaces, int& nextFaceId);

} // namespace clay::retopo
