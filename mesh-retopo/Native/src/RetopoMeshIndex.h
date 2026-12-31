#pragma once

#include "RetopoHostContext.h"
#include "RetopoMathTypes.h"

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace clay::retopo {

struct RetopoMeshStamp {
    uint64_t topologyRevision = 0u;
    uint64_t positionRevision = 0u;
    uint64_t transformRevision = 0u;
    uint64_t primRevision = 0u;

    bool operator==(const RetopoMeshStamp& o) const noexcept = default;
};

struct RetopoSurfaceHit {
    bool hit = false;
    std::string objectId;
    Vec3 worldPos;
    Vec3 normal{0.0f, 1.0f, 0.0f};
    bool hasNormal = false;
    float distance = 0.0f;
    int denseFace = -1;
    FaceId faceId;
};

class RetopoMeshIndex {
public:
    bool Build(std::string primPath,
               const clay::ext::MeshIndexedSnapshot& snapshot,
               const Mat4& worldTransform,
               RetopoMeshStamp stamp,
               clay::ext::SpatialBvh bvh = {});

    bool IsValid() const noexcept { return valid_; }
    const std::string& ObjectId() const noexcept { return objectId_; }
    const RetopoMeshStamp& Stamp() const noexcept { return stamp_; }
    const Mat4& WorldTransform() const noexcept { return worldTransform_; }
    const Mat4& InverseWorldTransform() const noexcept { return inverseWorldTransform_; }
    const Mat4& NormalMatrix() const noexcept { return normalMatrix_; }
    const BoundingBox3& LocalBounds() const noexcept { return localBounds_; }
    const BoundingBox3& WorldBounds() const noexcept { return worldBounds_; }

    size_t VertexCount() const noexcept { return positions_.size() / 3u; }
    size_t FaceCount() const noexcept { return faceOffsets_.size() > 0u ? faceOffsets_.size() - 1u : 0u; }
    size_t EdgeCount() const noexcept { return edges_.size(); }
    size_t TriangleCount() const noexcept { return triIndices_.size() / 3u; }

    std::span<const float> Positions() const noexcept { return positions_; }
    std::span<const int> TriIndices() const noexcept { return triIndices_; }
    std::span<const int> TriToFace() const noexcept { return triToFace_; }
    std::span<const Vec3> FaceCenters() const noexcept { return faceCenters_; }
    std::span<const FaceId> DenseFaceIds() const noexcept { return denseFaceIds_; }
    std::span<const VertexId> DenseVertexIds() const noexcept { return denseVertexIds_; }
    std::span<const Vec3> CornerNormals() const noexcept { return cornerNormals_; }

    float MaxFaceReach() const noexcept { return maxFaceReach_; }

    std::pair<int, int> FaceTriangleRange(int denseFace) const noexcept {
        if (denseFace < 0 || static_cast<size_t>(denseFace) >= faceTriRanges_.size())
            return {0, 0};
        return faceTriRanges_[static_cast<size_t>(denseFace)];
    }

    std::span<const int> FaceVerticesDense(int denseFace) const noexcept {
        if (denseFace < 0 || static_cast<size_t>(denseFace + 1) >= faceOffsets_.size())
            return {};
        const uint32_t begin = faceOffsets_[static_cast<size_t>(denseFace)];
        const uint32_t end = faceOffsets_[static_cast<size_t>(denseFace + 1)];
        return {faceVertices_.data() + begin, end - begin};
    }

    std::optional<Vec3> FaceNormalDense(int denseFace) const noexcept {
        if (denseFace < 0 || static_cast<size_t>(denseFace) >= faceNormals_.size())
            return std::nullopt;
        const Vec3& n = faceNormals_[static_cast<size_t>(denseFace)];
        if (n.LengthSq() <= 1.0e-12f)
            return std::nullopt;
        return n;
    }

    std::span<const int> AdjacentFacesDense(int denseFace) const noexcept {
        if (denseFace < 0 || static_cast<size_t>(denseFace + 1) >= adjFaceOffsets_.size())
            return {};
        const uint32_t begin = adjFaceOffsets_[static_cast<size_t>(denseFace)];
        const uint32_t end = adjFaceOffsets_[static_cast<size_t>(denseFace + 1)];
        return {adjFaces_.data() + begin, end - begin};
    }

    std::span<const int> VertexFacesDense(int denseVertex) const noexcept {
        if (denseVertex < 0 || static_cast<size_t>(denseVertex + 1) >= vertFaceOffsets_.size())
            return {};
        const uint32_t begin = vertFaceOffsets_[static_cast<size_t>(denseVertex)];
        const uint32_t end = vertFaceOffsets_[static_cast<size_t>(denseVertex + 1)];
        return {vertFaces_.data() + begin, end - begin};
    }

    std::span<const int> VertexEdgesDense(int denseVertex) const noexcept {
        if (denseVertex < 0 || static_cast<size_t>(denseVertex + 1) >= vertEdgeOffsets_.size())
            return {};
        const uint32_t begin = vertEdgeOffsets_[static_cast<size_t>(denseVertex)];
        const uint32_t end = vertEdgeOffsets_[static_cast<size_t>(denseVertex + 1)];
        return {vertEdges_.data() + begin, end - begin};
    }

    std::optional<std::pair<int, int>> EdgeVerticesDense(int denseEdge) const noexcept {
        if (denseEdge < 0 || static_cast<size_t>(denseEdge) >= edges_.size())
            return std::nullopt;
        return edges_[static_cast<size_t>(denseEdge)];
    }

    std::optional<int> DenseFace(FaceId id) const noexcept {
        if (!id.IsValid())
            return std::nullopt;
        const auto it = faceIdToDense_.find(id.value);
        if (it == faceIdToDense_.end())
            return std::nullopt;
        return it->second;
    }

    FaceId FaceIdAt(int denseFace) const noexcept {
        if (denseFace < 0 || static_cast<size_t>(denseFace) >= denseFaceIds_.size())
            return {};
        return denseFaceIds_[static_cast<size_t>(denseFace)];
    }

    std::optional<int> DenseVertex(VertexId id) const noexcept {
        if (!id.IsValid())
            return std::nullopt;
        const auto it = vertexIdToDense_.find(id.value);
        if (it == vertexIdToDense_.end())
            return std::nullopt;
        return it->second;
    }

    VertexId VertexIdAt(int denseVertex) const noexcept {
        if (denseVertex < 0 || static_cast<size_t>(denseVertex) >= denseVertexIds_.size())
            return {};
        return denseVertexIds_[static_cast<size_t>(denseVertex)];
    }

    void QueryLocalSphereFacesDense(const Vec3& localCenter,
                                    float radius,
                                    std::vector<int>& outFaces) const;

    std::optional<RetopoSurfaceHit> RaycastWorld(const Ray& worldRay,
                                                 bool frontFaceOnly = false) const;
    std::optional<RetopoSurfaceHit> ClosestPointWorld(const Vec3& worldPoint,
                                                      float maxWorldDistance = std::numeric_limits<float>::max()) const;

private:
    std::optional<RetopoSurfaceHit> RaycastLocalFallback(const Ray& localRay,
                                                         bool frontFaceOnly) const;

    bool valid_ = false;
    std::string objectId_;
    RetopoMeshStamp stamp_;
    Mat4 worldTransform_ = Mat4::Identity();
    Mat4 inverseWorldTransform_ = Mat4::Identity();
    Mat4 normalMatrix_ = Mat4::Identity();
    BoundingBox3 localBounds_;
    BoundingBox3 worldBounds_;

    std::vector<float> positions_;
    std::vector<uint32_t> faceOffsets_;
    std::vector<int> faceVertices_;
    std::vector<int> triIndices_;
    std::vector<int> triToFace_;
    std::vector<std::pair<int, int>> faceTriRanges_;
    std::vector<Vec3> faceCenters_;
    std::vector<float> faceRadii_;
    std::vector<Vec3> faceNormals_;
    std::vector<Vec3> cornerNormals_;
    float maxFaceReach_ = 0.0f;

    std::vector<FaceId> denseFaceIds_;
    std::vector<VertexId> denseVertexIds_;
    std::unordered_map<uint32_t, int> faceIdToDense_;
    std::unordered_map<uint32_t, int> vertexIdToDense_;

    std::vector<uint32_t> adjFaceOffsets_;
    std::vector<int> adjFaces_;
    std::vector<uint32_t> vertFaceOffsets_;
    std::vector<int> vertFaces_;
    std::vector<std::pair<int, int>> edges_;
    std::vector<uint32_t> vertEdgeOffsets_;
    std::vector<int> vertEdges_;

    clay::ext::SpatialBvh bvh_;
};

class RetopoMeshCache {
public:
    std::shared_ptr<const RetopoMeshIndex> Acquire(const std::string& primPath,
                                                   ClayCommandContext* ctx = nullptr,
                                                   bool evaluated = true,
                                                   bool acquireBvh = true);

    std::vector<std::shared_ptr<const RetopoMeshIndex>> CollectVisibleMeshes(
        ClayCommandContext* ctx = nullptr,
        const std::vector<std::string>& allowedIds = {},
        const std::string& excludedId = {},
        bool evaluated = true,
        bool acquireBvh = true);

    void Clear();

    static RetopoMeshStamp QueryStamp(const std::string& primPath,
                                      ClayCommandContext* ctx = nullptr);

private:
    struct Entry {
        std::shared_ptr<RetopoMeshIndex> index;
        bool evaluated = true;
        bool hasBvh = false;
    };
    std::unordered_map<std::string, Entry> entries_;
};

RetopoMeshCache& GetRetopoMeshCache();

struct RetopoSurfaceTriangle {
    int faceIndex = -1;
    std::array<int, 3> triangle{-1, -1, -1};
};

struct RetopoTriangleSurfacePoint {
    Vec3 point{};
    Vec3 barycentric{};
    Vec3 normal{0.0f, 1.0f, 0.0f};
    float distance = 0.0f;
    int triangleIndex = -1;
    int faceIndex = -1;
    std::array<int, 3> triangle{-1, -1, -1};
};

// Pure-geometry indexed triangle surface with O(log N) exact closest-point BVH.
class RetopoTriangleSurface {
public:
    bool Build(std::span<const float> worldVerts,
               const std::vector<std::vector<int>>& polygons);

    size_t TriangleCount() const noexcept { return triangles_.size(); }

    const RetopoSurfaceTriangle* Triangle(int index) const noexcept {
        if (index < 0 || static_cast<size_t>(index) >= triangles_.size())
            return nullptr;
        return &triangles_[static_cast<size_t>(index)];
    }

    std::optional<RetopoTriangleSurfacePoint> FindClosestPoint(Vec3 query) const;

private:
    struct BvhNode {
        BoundingBox3 bounds;
        int left = -1;
        int right = -1;
        int first = 0;
        int count = 0;
    };

    int BuildNode(int first, int count);
    void QueryNode(int nodeIdx,
                   const Vec3& query,
                   double& bestDistSq,
                   RetopoTriangleSurfacePoint& bestHit,
                   bool& found) const;

    std::vector<Vec3> verts_;
    std::vector<RetopoSurfaceTriangle> triangles_;
    std::vector<Vec3> triNormals_;
    std::vector<BoundingBox3> triBounds_;
    std::vector<Vec3> triCentroids_;
    std::vector<int> triOrder_;
    std::vector<BvhNode> nodes_;
};

} // namespace clay::retopo
