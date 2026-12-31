#pragma once

#include "CutPathPlanner.h"

#include <vector>

namespace clay::mesh_modeling::m2 {

struct EdgeLoopResult {
    std::vector<CutEdgePoint> points;
    bool isLoop = false;
    bool valid = false;
};

struct NearestEdgeHit {
    bool hit = false;
    uint32_t denseFace = kInvalidId;
    uint32_t v1 = kInvalidId;
    uint32_t v2 = kInvalidId;
    float t = 0.5f;
    Vec3 worldPoint;
    float distance = std::numeric_limits<float>::max();
};

// Find nearest edge on a hit face to a world-space hit point
NearestEdgeHit FindNearestEdgeOnFace(const M2MeshSnapshot& mesh,
                                     uint32_t denseFace,
                                     Vec3 worldHitPoint);

// Compute a full edge loop (quad opposite edge + n-gon directional continuation)
// starting from seed edge (startV1, startV2) at parameter startT.
EdgeLoopResult ComputeEdgeLoop(const M2MeshSnapshot& mesh,
                               uint32_t startV1,
                               uint32_t startV2,
                               float startT,
                               EdgeLoopPlacementMode placementMode = EdgeLoopPlacementMode::Proportional,
                               bool respectLockedEdges = true);

// Compute partial loop slice from seedPoint along the edge loop containing it,
// stopping at targetEdgeKey (picking shorter path if closed loop).
bool ComputePartialEdgeLoop(const M2MeshSnapshot& mesh,
                            const CutEdgePoint& seedPoint,
                            uint64_t targetEdgeKey,
                            EdgeLoopPlacementMode placementMode,
                            std::vector<CutEdgePoint>& outPath);

// Compute view-aligned plane cut paths for an empty-space screen drag [screenA -> screenB]
struct ScreenSliceResult {
    std::vector<std::vector<CutEdgePoint>> paths;
    std::vector<bool> loops;
};

ScreenSliceResult ComputeScreenSlice(const M2MeshSnapshot& mesh,
                                     const ClayViewportCamera& cam,
                                     Vec2 screenA,
                                     Vec2 screenB);

} // namespace clay::mesh_modeling::m2
