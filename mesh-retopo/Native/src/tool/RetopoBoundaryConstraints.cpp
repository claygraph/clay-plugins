#include "tool/RetopoBoundaryConstraints.h"

#include "RetopoMeshIndex.h"

#include <algorithm>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>

namespace clay::retopo {
namespace {

uint64_t UndirectedEdgeKey(int a, int b) noexcept {
    const uint32_t lo = static_cast<uint32_t>(std::min(a, b));
    const uint32_t hi = static_cast<uint32_t>(std::max(a, b));
    return (static_cast<uint64_t>(lo) << 32u) | hi;
}

bool ReadLocalPosition(std::span<const float> positions, int denseVertex, Vec3& out) noexcept {
    if (denseVertex < 0)
        return false;
    const size_t offset = static_cast<size_t>(denseVertex) * 3u;
    if (offset + 2u >= positions.size())
        return false;
    out = {positions[offset], positions[offset + 1u], positions[offset + 2u]};
    return IsFinite(out);
}

} // namespace

std::vector<BoundaryConstraint> ExtractBoundaryConstraints(
    const RetopoMeshIndex& mesh, const std::vector<FaceId>& excludedFaces) {
    std::vector<BoundaryConstraint> constraints;
    if (!mesh.IsValid() || mesh.EdgeCount() == 0u || mesh.FaceCount() == 0u)
        return constraints;

    std::unordered_set<uint32_t> excluded;
    excluded.reserve(excludedFaces.size());
    for (FaceId f : excludedFaces) {
        if (f.IsValid())
            excluded.insert(f.value);
    }

    std::unordered_map<uint64_t, size_t> incidentCounts;
    incidentCounts.reserve(mesh.EdgeCount());
    for (size_t f = 0; f < mesh.FaceCount(); ++f) {
        const FaceId faceId = mesh.FaceIdAt(static_cast<int>(f));
        if (faceId.IsValid() && excluded.contains(faceId.value))
            continue;
        const std::span<const int> verts = mesh.FaceVerticesDense(static_cast<int>(f));
        if (verts.size() < 3u)
            continue;
        for (size_t i = 0; i < verts.size(); ++i) {
            const int va = verts[i];
            const int vb = verts[(i + 1u) % verts.size()];
            if (va == vb || va < 0 || vb < 0)
                continue;
            ++incidentCounts[UndirectedEdgeKey(va, vb)];
        }
    }

    const Mat4& world = mesh.WorldTransform();
    const std::span<const float> positions = mesh.Positions();
    constraints.reserve(mesh.EdgeCount());

    for (size_t e = 0; e < mesh.EdgeCount(); ++e) {
        const auto edgeVerts = mesh.EdgeVerticesDense(static_cast<int>(e));
        if (!edgeVerts)
            continue;
        const auto it = incidentCounts.find(UndirectedEdgeKey(edgeVerts->first, edgeVerts->second));
        if (it == incidentCounts.end() || it->second != 1u)
            continue;

        Vec3 localA;
        Vec3 localB;
        if (!ReadLocalPosition(positions, edgeVerts->first, localA) ||
            !ReadLocalPosition(positions, edgeVerts->second, localB)) {
            continue;
        }

        const Vec3 worldA = world.TransformPoint(localA);
        const Vec3 worldB = world.TransformPoint(localB);
        const float length = Distance(worldA, worldB);
        if (length <= 1.0e-6f)
            continue;

        const VertexId vertexA = mesh.VertexIdAt(edgeVerts->first);
        const VertexId vertexB = mesh.VertexIdAt(edgeVerts->second);
        const EdgeId edgeId{static_cast<uint32_t>(e)};

        BoundaryConstraint constraint;
        constraint.a.world = worldA;
        constraint.a.hasNormal = false;
        constraint.a.objectId = mesh.ObjectId();
        constraint.a.boundaryVertex = vertexA;
        constraint.a.boundaryEdge = edgeId;
        constraint.a.boundaryEdgeT = 0.0f;

        constraint.b.world = worldB;
        constraint.b.hasNormal = false;
        constraint.b.objectId = mesh.ObjectId();
        constraint.b.boundaryVertex = vertexB;
        constraint.b.boundaryEdge = edgeId;
        constraint.b.boundaryEdgeT = 1.0f;

        constraint.vertexA = vertexA;
        constraint.vertexB = vertexB;
        constraint.edge = edgeId;
        constraints.push_back(constraint);
    }

    return constraints;
}

} // namespace clay::retopo
