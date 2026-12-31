#pragma once

#include "M2Common.h"

#include <cstdint>
#include <vector>

namespace clay::mesh_modeling::m2 {

enum class CutMode {
    SingleCut,
    MultipleCut
};

enum class CutPlacementMode {
    Proportional,
    Distance,
    Snap
};

enum class EdgeLoopPlacementMode {
    Proportional,
    MatchDistance
};

struct CutEdgePoint {
    uint32_t v1 = kInvalidId; // dense vertex index
    uint32_t v2 = kInvalidId; // dense vertex index
    float t = 0.0f;           // [0, 1] from v1 toward v2

    bool Valid() const noexcept {
        return v1 != kInvalidId && v2 != kInvalidId && v1 != v2 && std::isfinite(t);
    }

    uint64_t EdgeKey() const noexcept { return PackEdgeKey(v1, v2); }
};

struct CutSettings {
    CutMode mode = CutMode::SingleCut;
    CutPlacementMode placement = CutPlacementMode::Proportional;
    int32_t magnets = 1;
    int32_t divisions = 2;

    bool IsSnapMode() const noexcept {
        return mode == CutMode::SingleCut && placement == CutPlacementMode::Snap;
    }

    EdgeLoopPlacementMode GetLoopPlacementMode() const noexcept {
        return (mode == CutMode::SingleCut && placement == CutPlacementMode::Distance)
            ? EdgeLoopPlacementMode::MatchDistance
            : EdgeLoopPlacementMode::Proportional;
    }
};

// Pure topology & geometry helpers over M2MeshSnapshot
Vec3 CutEdgePointLocalPos(const M2MeshSnapshot& mesh, const CutEdgePoint& ep) noexcept;
Vec3 CutEdgePointWorldPos(const M2MeshSnapshot& mesh, const CutEdgePoint& ep) noexcept;
bool CutEdgePointsEqual(const CutEdgePoint& a, const CutEdgePoint& b, float eps = 1e-4f) noexcept;
bool CutPointTouchesVertex(const CutEdgePoint& ep, uint32_t& outDenseVert, float eps = 1e-3f) noexcept;
bool CutPointsShareFace(const M2MeshSnapshot& mesh, const CutEdgePoint& a, const CutEdgePoint& b,
                        uint32_t* outSharedFace = nullptr) noexcept;
bool CutPointsShareEdge(const M2MeshSnapshot& mesh, const CutEdgePoint& a, const CutEdgePoint& b) noexcept;
bool IsCutPointLocked(const M2MeshSnapshot& mesh, const CutEdgePoint& ep) noexcept;

// Orient crossing edge to match previous edge across face ring (so v1 stays on same side of strip)
bool OrientCutCrossing(const CutEdgePoint& previous,
                       std::span<const uint32_t> faceVerts,
                       CutEdgePoint& crossing) noexcept;

// Snap parameter t along an edge to magnet slots (1..magnets)/(magnets+1)
float SnapEdgeParam(float t, int32_t magnets) noexcept;

// Plan a multi-face cut path from `from` to `to` across mesh surface via dual-graph Dijkstra
bool PlanCutPath(const M2MeshSnapshot& mesh,
                 const CutEdgePoint& from,
                 const CutEdgePoint& to,
                 const CutSettings& settings,
                 bool closingLoop,
                 std::vector<CutEdgePoint>& outPath);

// Validate whether a manual point is usable relative to existing ghost points
bool IsDuplicateCutPoint(const M2MeshSnapshot& mesh,
                         const std::vector<CutEdgePoint>& placedPoints,
                         const CutEdgePoint& candidate,
                         int ignoreIndex = -1) noexcept;

bool PathWouldDuplicateExistingPoint(const std::vector<CutEdgePoint>& placedPoints,
                                     const std::vector<CutEdgePoint>& path) noexcept;

bool IsImpossibleDirectCut(const M2MeshSnapshot& mesh,
                           const CutEdgePoint& a,
                           const CutEdgePoint& b) noexcept;

} // namespace clay::mesh_modeling::m2
