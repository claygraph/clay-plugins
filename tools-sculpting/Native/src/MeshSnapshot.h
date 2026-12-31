#pragma once

#include "SculptMath.h"
#include <clay_ext/clay_ext.hpp>

#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace clay::sculpting {

struct VertexInBrush {
    int index = -1;     // Dense vertex index [0..VertexCount-1]
    float falloff = 0.0f;
    float distance = 0.0f;
};

struct BrushHitResult {
    Vec3 hitPoint;
    Vec3 hitNormal;
    float worldRadius = 0.0f;
    float worldPerPixel = 0.0f;
    int faceIndex = -1; // Dense face index
};

struct BrushQueryScratch {
    std::vector<VertexInBrush> vertices;
    std::vector<int> candidates;
    std::vector<std::pair<int, float>> geodesicSeeds;
    std::unordered_map<int, float> geodesicDistances;
    std::vector<std::pair<float, int>> geodesicQueue;
};

struct SculptSmoothScratch {
    struct Entry {
        int vertex = -1;
        float falloff = 0.0f;
        bool movable = false;
    };
    std::unordered_map<int, size_t> slotByVertex;
    std::vector<Entry> entries;
    std::vector<Vec3> pass1Positions;
};

class MeshSnapshot {
public:
    static bool Capture(const clay::ext::HostContext& hostCtx,
                        const std::string& primPath,
                        MeshSnapshot& out);

    // Pure-C++ constructor for unit tests and offline geodesic queries without a host context.
    static bool FromIndexed(std::span<const Vec3> positions,
                            std::span<const uint32_t> faceVertexCounts,
                            std::span<const uint32_t> faceVertexIndices,
                            MeshSnapshot& out);

    void Clear();

    bool IsValid() const noexcept {
        return !originalPositions_.empty() &&
               originalPositions_.size() == stableVertexIds_.size() &&
               !faceOffsets_.empty();
    }

    const std::string& PrimPath() const noexcept { return primPath_; }
    size_t VertexCount() const noexcept { return originalPositions_.size(); }
    size_t FaceCount() const noexcept {
        return faceOffsets_.empty() ? 0u : faceOffsets_.size() - 1u;
    }

    const std::vector<uint32_t>& StableVertexIds() const noexcept { return stableVertexIds_; }
    uint32_t StableVertexId(int denseVertex) const noexcept {
        return (denseVertex >= 0 && static_cast<size_t>(denseVertex) < stableVertexIds_.size())
                   ? stableVertexIds_[static_cast<size_t>(denseVertex)]
                   : CLAY_INVALID_INDEX;
    }

    const std::vector<Vec3>& OriginalPositions() const noexcept { return originalPositions_; }
    const std::vector<Vec3>& CurrentPositions() const noexcept { return currentPositions_; }
    std::vector<Vec3>& MutableCurrentPositions() noexcept { return currentPositions_; }

    bool TryReadOriginalPosition(int denseVertex, Vec3& out) const noexcept {
        if (denseVertex < 0 || static_cast<size_t>(denseVertex) >= originalPositions_.size())
            return false;
        out = originalPositions_[static_cast<size_t>(denseVertex)];
        return true;
    }

    bool TryReadCurrentPosition(int denseVertex, Vec3& out) const noexcept {
        if (denseVertex < 0 || static_cast<size_t>(denseVertex) >= currentPositions_.size())
            return false;
        out = currentPositions_[static_cast<size_t>(denseVertex)];
        return true;
    }

    std::span<const int> FaceVertices(int denseFace) const noexcept {
        if (denseFace < 0 || static_cast<size_t>(denseFace) >= FaceCount())
            return {};
        const size_t begin = faceOffsets_[static_cast<size_t>(denseFace)];
        const size_t end = faceOffsets_[static_cast<size_t>(denseFace) + 1u];
        return {faceVertices_.data() + begin, end - begin};
    }

    std::span<const int> VertexNeighbors(int denseVertex) const noexcept {
        if (denseVertex < 0 || static_cast<size_t>(denseVertex) + 1u >= vertexNeighborOffsets_.size())
            return {};
        const size_t begin = vertexNeighborOffsets_[static_cast<size_t>(denseVertex)];
        const size_t end = vertexNeighborOffsets_[static_cast<size_t>(denseVertex) + 1u];
        return {vertexNeighbors_.data() + begin, end - begin};
    }

    std::span<const int> VertexFaces(int denseVertex) const noexcept {
        if (denseVertex < 0 || static_cast<size_t>(denseVertex) + 1u >= vertexFaceOffsets_.size())
            return {};
        const size_t begin = vertexFaceOffsets_[static_cast<size_t>(denseVertex)];
        const size_t end = vertexFaceOffsets_[static_cast<size_t>(denseVertex) + 1u];
        return {vertexFaces_.data() + begin, end - begin};
    }

    std::span<const int> AdjacentFaces(int denseFace) const noexcept {
        if (denseFace < 0 || static_cast<size_t>(denseFace) + 1u >= faceNeighborOffsets_.size())
            return {};
        const size_t begin = faceNeighborOffsets_[static_cast<size_t>(denseFace)];
        const size_t end = faceNeighborOffsets_[static_cast<size_t>(denseFace) + 1u];
        return {faceNeighbors_.data() + begin, end - begin};
    }

    const std::vector<int>& TriIndices() const noexcept { return triIndices_; }
    const std::vector<int>& TriToFace() const noexcept { return triToFace_; }

    std::pair<int, int> FaceTriangleRange(int denseFace) const noexcept {
        if (denseFace < 0 || static_cast<size_t>(denseFace) >= faceTriOffset_.size())
            return {-1, 0};
        return {faceTriOffset_[static_cast<size_t>(denseFace)],
                faceTriCount_[static_cast<size_t>(denseFace)]};
    }

    Vec3 FaceLocalNormal(int denseFace) const noexcept {
        if (denseFace < 0 || static_cast<size_t>(denseFace) >= faceNormals_.size())
            return {};
        return faceNormals_[static_cast<size_t>(denseFace)];
    }

    bool IsBoundaryVertex(int denseVertex) const noexcept {
        return denseVertex >= 0 &&
               static_cast<size_t>(denseVertex) < isBoundaryVertex_.size() &&
               isBoundaryVertex_[static_cast<size_t>(denseVertex)] != 0u;
    }

    bool IsBoundaryEdge(int denseA, int denseB) const noexcept;

    bool RaycastBrush(float screenX,
                      float screenY,
                      const ClayViewportCamera& camera,
                      const clay::ext::ToolHost& host,
                      const Mat4& worldTransform,
                      const Mat4& invWorldTransform,
                      float brushSize,
                      BrushHitResult& outHit,
                      const Vec3* overrideRayOrigin = nullptr,
                      const Vec3* overrideRayDir = nullptr) const;

    void QueryLocalSphereVertices(const Vec3& localCenter,
                                  float localRadius,
                                  std::vector<int>& outVertices) const;

    void QueryLocalSphereFaces(const Vec3& localCenter,
                               float localRadius,
                               std::vector<int>& outFaces) const;

    void FindVerticesInBrushEuclidean(const Mat4& worldTransform,
                                      const Mat4& invWorldTransform,
                                      const Vec3& hitPointWorld,
                                      float worldRadius,
                                      float hardness,
                                      bool useOriginalPositions,
                                      BrushQueryScratch& scratch,
                                      std::vector<VertexInBrush>& outVertices) const;

    void FindVerticesInBrushGeodesic(const Mat4& worldTransform,
                                     const Vec3& hitPointWorld,
                                     int hitFaceIndex,
                                     float worldRadius,
                                     float hardness,
                                     bool useOriginalPositions,
                                     BrushQueryScratch& scratch,
                                     std::vector<VertexInBrush>& outVertices) const;

    void ComputeVertexWorldNormals(const Mat4& worldTransform,
                                   std::span<const int> denseVertices,
                                   std::unordered_map<int, Vec3>& outNormals,
                                   bool useOriginalPositions = true) const;

    void ComputeSculptSmoothPositions(std::span<const VertexInBrush> vertsInBrush,
                                      float strength,
                                      std::vector<int>& outDirtyVertices,
                                      std::vector<Vec3>& outPositions,
                                      SculptSmoothScratch& scratch) const;

    bool ComputeRelaxedVertexPosition(int denseVertex,
                                      float falloff,
                                      float strength,
                                      bool reprojectToPinnedSurface,
                                      Vec3& outLocalPos,
                                      std::vector<int>* faceQueryScratch = nullptr) const;

private:
    struct CellKey {
        int32_t x = 0;
        int32_t y = 0;
        int32_t z = 0;
        bool operator==(const CellKey& o) const noexcept {
            return x == o.x && y == o.y && z == o.z;
        }
    };

    struct CellKeyHash {
        size_t operator()(const CellKey& k) const noexcept {
            uint64_t h = static_cast<uint64_t>(static_cast<uint32_t>(k.x)) * 73856093ull;
            h ^= static_cast<uint64_t>(static_cast<uint32_t>(k.y)) * 19349663ull;
            h ^= static_cast<uint64_t>(static_cast<uint32_t>(k.z)) * 83492791ull;
            return static_cast<size_t>(h);
        }
    };

    void BuildTopologyAndGrid(std::span<const uint32_t> faceCounts,
                              std::span<const uint32_t> faceIndices);

    std::optional<Vec3> ComputeLocalVertexNormal(int denseVertex,
                                                 const std::vector<Vec3>& positions) const noexcept;

    bool TryProjectRelaxedPositionToSurface(int denseVertex,
                                            const Vec3& cur,
                                            const Vec3& target,
                                            float localEdgeScale,
                                            const Vec3* referenceNormal,
                                            std::vector<int>& candidateFaces,
                                            Vec3& outPos) const;

    std::string primPath_;
    std::vector<uint32_t> stableVertexIds_;
    std::vector<Vec3> originalPositions_;
    std::vector<Vec3> currentPositions_;

    std::vector<size_t> faceOffsets_;
    std::vector<int> faceVertices_;
    std::vector<int> triIndices_;
    std::vector<int> triToFace_;
    std::vector<int> faceTriOffset_;
    std::vector<int> faceTriCount_;
    std::vector<Vec3> faceNormals_;

    std::vector<size_t> vertexNeighborOffsets_;
    std::vector<int> vertexNeighbors_;
    std::vector<size_t> vertexFaceOffsets_;
    std::vector<int> vertexFaces_;
    std::vector<size_t> faceNeighborOffsets_;
    std::vector<int> faceNeighbors_;
    std::vector<uint8_t> isBoundaryVertex_;
    std::unordered_set<uint64_t> boundaryEdges_;

    // Local-space spatial hash grid built on originalPositions_.
    float gridCellSize_ = 0.1f;
    std::unordered_map<CellKey, std::vector<int>, CellKeyHash> vertexGrid_;
    std::unordered_map<CellKey, std::vector<int>, CellKeyHash> faceGrid_;
    std::vector<int> largeFaces_;

    clay::ext::SpatialBvh bvh_;
};

} // namespace clay::sculpting
