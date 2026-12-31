#pragma once

#include <clay_ext/clay_ext.hpp>

#include <cstdint>
#include <optional>
#include <span>
#include <unordered_map>
#include <utility>
#include <vector>

namespace clay::selection_tools {

inline constexpr int kNoDenseIndex = -1;

class MeshTopologyCache {
public:
    bool Load(const clay::ext::MeshEditSession& session);

    bool IsValid() const noexcept { return valid_; }

    size_t VertexCount() const noexcept { return vertexIds_.size(); }
    size_t EdgeCount() const noexcept { return edgeIds_.size(); }
    size_t FaceCount() const noexcept { return faceIds_.size(); }

    std::optional<int> DenseVertex(uint32_t stableId) const noexcept;
    std::optional<int> DenseEdge(uint32_t stableId) const noexcept;
    std::optional<int> DenseFace(uint32_t stableId) const noexcept;

    uint32_t VertexIdAt(int dense) const noexcept;
    uint32_t EdgeIdAt(int dense) const noexcept;
    uint32_t FaceIdAt(int dense) const noexcept;

    bool TryVertexPosition(int denseVertex, clay::ext::Vec3& out) const noexcept;
    std::optional<std::pair<int, int>> EdgeVerticesDense(int denseEdge) const noexcept;
    std::span<const int> EdgeFacesDense(int denseEdge) const noexcept;
    std::span<const int> VertexEdgesDense(int denseVertex) const noexcept;
    std::span<const int> VertexFacesDense(int denseVertex) const noexcept;
    std::span<const int> FaceVerticesDense(int denseFace) const noexcept;
    std::span<const int> FaceEdgesDense(int denseFace) const noexcept;
    std::vector<int> AdjacentFacesDense(int denseFace) const;

    std::optional<clay::ext::Vec3> EdgeCenterDense(int denseEdge) const noexcept;
    std::optional<clay::ext::Vec3> FaceCenterDense(int denseFace) const noexcept;
    int FindDenseEdgeBetween(int denseA, int denseB) const noexcept;

    // --- Loop & Path Selection Algorithms ---
    int GetOppositeEdge(int denseFace, int denseEdge) const noexcept;
    int ClosestFaceEdge(int denseFace, clay::ext::Vec3 localHitPoint) const noexcept;

    std::vector<int> ComputeEdgeLoop(int startDenseEdge) const;
    std::vector<int> ComputeEdgeLoopBetween(int startDenseEdge, int endDenseEdge) const;
    std::vector<int> ComputeEdgeRing(int startDenseEdge) const;
    std::vector<int> ComputeEdgeRingBetween(int startDenseEdge, int endDenseEdge) const;
    std::vector<int> ComputeFaceLoop(int startDenseFace, int dirDenseEdge) const;
    std::vector<int> ComputeVertexLoopFromEdge(int denseV1, int denseV2) const;
    std::vector<int> ComputeVertexLoop(int startDenseVertex) const;

    std::vector<int> ShortestVertexPath(int startDenseVert, int endDenseVert) const;
    std::vector<int> ShortestEdgePath(int startDenseEdge, int endDenseEdge) const;
    std::vector<int> ShortestFacePath(int startDenseFace, int endDenseFace) const;

private:
    bool valid_ = false;
    std::vector<uint32_t> vertexIds_;
    std::vector<clay::ext::Vec3> vertexPositions_;
    std::vector<uint32_t> edgeIds_;
    std::vector<std::pair<int, int>> edgeVertices_;
    std::vector<std::vector<int>> edgeFaces_;
    std::vector<uint32_t> faceIds_;
    std::vector<std::vector<int>> faceVertices_;
    std::vector<std::vector<int>> faceEdges_;
    std::vector<std::vector<int>> vertexEdges_;
    std::vector<std::vector<int>> vertexFaces_;

    std::unordered_map<uint32_t, int> vertexToDense_;
    std::unordered_map<uint32_t, int> edgeToDense_;
    std::unordered_map<uint32_t, int> faceToDense_;
};

// Screen-space pick-walk helpers
enum class PickWalkDirection {
    Up,
    Down,
    Left,
    Right
};

struct PickWalkProjector {
    clay::ext::Mat4 world = clay::ext::Mat4::Identity();
    clay::ext::Mat4 viewProj = clay::ext::Mat4::Identity();
    float viewportX = 0.0f;
    float viewportY = 0.0f;
    float viewportW = 1280.0f;
    float viewportH = 720.0f;
    bool valid = false;

    bool useCameraParams = false;
    clay::ext::Vec3 camPos{0.0f, 0.0f, 0.0f};
    clay::ext::Vec3 camRight{1.0f, 0.0f, 0.0f};
    clay::ext::Vec3 camUp{0.0f, 1.0f, 0.0f};
    clay::ext::Vec3 camForward{0.0f, 0.0f, -1.0f};
    bool isOrtho = false;
    float fovYRadians = 0.78539816339f;
    float orthoHalfHeight = 1.0f;

    bool ConfigureFromCamera(const ClayViewportCamera& camera) noexcept;
    void ConfigureFallbackTopXZ() noexcept;
    std::optional<clay::ext::Vec2> ProjectLocal(clay::ext::Vec3 localPos) const noexcept;
};

int PickWalkVertexDense(const MeshTopologyCache& topo,
                        const PickWalkProjector& proj,
                        clay::ext::Vec2 screenDir,
                        int denseVertex);

int PickWalkEdgeDense(const MeshTopologyCache& topo,
                      const PickWalkProjector& proj,
                      clay::ext::Vec2 screenDir,
                      int denseEdge);

int PickWalkFaceDense(const MeshTopologyCache& topo,
                      const PickWalkProjector& proj,
                      clay::ext::Vec2 screenDir,
                      int denseFace);

int PickWalkCurvePoint(std::span<const clay::ext::Vec3> localPoints,
                       const std::vector<int32_t>& curveVertexCounts,
                       bool closed,
                       const PickWalkProjector& proj,
                       clay::ext::Vec2 screenDir,
                       int seed);

} // namespace clay::selection_tools
