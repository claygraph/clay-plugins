#pragma once

#include "TransferMath.h"
#include "TransferTriangulation.h"

#include <array>
#include <cstddef>
#include <limits>
#include <optional>
#include <span>
#include <vector>

namespace clay::transfer {

struct IndexedTriangle {
    int faceIndex = -1;
    MeshTriangleIndices vertices{-1, -1, -1};
    std::array<Vec3, 3> positions{};
    Vec3 normal{0.0f, 1.0f, 0.0f};
    BoundingBox3 bounds{};
    Vec3 centroid{};
};

struct TriangleSurfacePoint {
    Vec3 point{};
    Vec3 normal{0.0f, 1.0f, 0.0f};
    Vec3 barycentric{1.0f, 0.0f, 0.0f};
    float distance = 0.0f;
    int triangleIndex = -1;
    int faceIndex = -1;
    MeshTriangleIndices triangle{-1, -1, -1};
};

class TriangleSurfaceIndex {
public:
    bool Build(std::span<const float> vertices,
               const std::vector<std::vector<int>>& faces);

    bool IsBuilt() const noexcept { return !nodes_.empty() && !triangles_.empty(); }
    size_t TriangleCount() const noexcept { return triangles_.size(); }
    const IndexedTriangle& Triangle(size_t index) const noexcept { return triangles_[index]; }
    std::span<const IndexedTriangle> Triangles() const noexcept { return triangles_; }

    std::optional<TriangleSurfacePoint> Raycast(const Ray& ray) const;
    std::optional<TriangleSurfacePoint> FindClosestPoint(
        Vec3 query,
        float maxDistance = std::numeric_limits<float>::max()) const;

private:
    struct BvhNode {
        BoundingBox3 bounds{};
        int left = -1;
        int right = -1;
        int first = 0;
        int count = 0;
    };

    int BuildNode(std::vector<int>& order, int begin, int end);

    std::vector<IndexedTriangle> triangles_;
    std::vector<int> orderedIndices_;
    std::vector<BvhNode> nodes_;
};

} // namespace clay::transfer
