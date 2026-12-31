#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace clay::retopo {

struct GuidedRetopoGuidePolyline {
    std::vector<float> points;  // 3 * P world-space polyline points
    std::vector<float> normals; // Optional 3 * P unit normals (empty if unavailable)
    bool               closed   = false;
    bool               hardEdge = false; // true = orientation + position + crease lock; false = soft flow comb
};

struct GuidedInstantMeshesParams {
    float baseEdgeLength    = 0.05f; // Desired FINAL output quad edge length
    float adaptiveDensity   = 0.0f;  // [0, 1]: 0 = strictly uniform grid; >0 = curvature + thickness adaptive
    float guideStrength     = 0.85f; // [0.05, 1]: soft Flow Guide attraction weight
    float creaseAngle       = -1.0f; // <0 disables automatic angle creases; Hard Edges still lock creases
    int   smoothIterations  = 4;     // Post-extraction smoothing & BVH reprojection iterations
    bool  pureQuad          = true;
    bool  extrinsic         = true;
    bool  alignToBoundaries = true;
    bool  deterministic     = true;
};

struct GuidedInstantMeshesResult {
    std::vector<float>            vertices; // Flat x,y,z triplets
    std::vector<std::vector<int>> faces;    // Pure quads (or quads+tris if !pureQuad)
    int  quadCount = 0;
    int  triCount  = 0;
    bool success   = false;
    std::string error;
};

// Full Field-Guided Instant Meshes pipeline (4-RoSy + 4-PoSy + graph/face extraction)
// supporting Flow Guides (soft CQ), Hard Edges (strict CQ + CO + crease lock),
// and smooth per-vertex curvature + tubular-thickness adaptive sizing S(v).
GuidedInstantMeshesResult RunGuidedInstantMeshesRaw(
    const float* vertData, size_t numVerts,
    const std::vector<std::vector<int>>& faces,
    const std::vector<GuidedRetopoGuidePolyline>& guides,
    const GuidedInstantMeshesParams& params);

} // namespace clay::retopo
