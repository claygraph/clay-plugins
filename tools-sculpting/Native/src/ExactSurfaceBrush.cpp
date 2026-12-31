#include "ExactSurfaceBrush.h"

#include <geometrycentral/surface/exact_geodesics.h>
#include <geometrycentral/surface/surface_mesh_factories.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <tuple>
#include <utility>
#include <vector>

namespace clay::sculpting {

namespace {

namespace gcs = geometrycentral::surface;

struct ClosestTrianglePoint {
    std::array<double, 3> barycentric{1.0, 0.0, 0.0};
    float distanceSq = std::numeric_limits<float>::infinity();
};

float ConservativeLocalRadius(const Mat4& invTransform, float worldRadius) noexcept {
    if (!std::isfinite(worldRadius) || worldRadius <= 0.0f)
        return -1.0f;

    const Vec3 columnX = invTransform.TransformVector({1.0f, 0.0f, 0.0f});
    const Vec3 columnY = invTransform.TransformVector({0.0f, 1.0f, 0.0f});
    const Vec3 columnZ = invTransform.TransformVector({0.0f, 0.0f, 1.0f});

    const float matrixOneNorm = std::max({
        std::fabs(columnX.x) + std::fabs(columnX.y) + std::fabs(columnX.z),
        std::fabs(columnY.x) + std::fabs(columnY.y) + std::fabs(columnY.z),
        std::fabs(columnZ.x) + std::fabs(columnZ.y) + std::fabs(columnZ.z)
    });
    const float matrixInfinityNorm = std::max({
        std::fabs(columnX.x) + std::fabs(columnY.x) + std::fabs(columnZ.x),
        std::fabs(columnX.y) + std::fabs(columnY.y) + std::fabs(columnZ.y),
        std::fabs(columnX.z) + std::fabs(columnY.z) + std::fabs(columnZ.z)
    });
    const float inverseNormBound = std::sqrt(matrixOneNorm * matrixInfinityNorm);
    if (!std::isfinite(inverseNormBound) || inverseNormBound <= 0.0f)
        return -1.0f;
    return worldRadius * inverseNormBound;
}

ClosestTrianglePoint ClosestPointOnTriangle(const Vec3& point,
                                            const Vec3& a,
                                            const Vec3& b,
                                            const Vec3& c) noexcept {
    ClosestTrianglePoint result;
    const Vec3 ab = b - a;
    const Vec3 ac = c - a;
    const Vec3 ap = point - a;
    const float d1 = ab.Dot(ap);
    const float d2 = ac.Dot(ap);
    if (d1 <= 0.0f && d2 <= 0.0f) {
        result.distanceSq = DistanceSq(point, a);
        return result;
    }

    const Vec3 bp = point - b;
    const float d3 = ab.Dot(bp);
    const float d4 = ac.Dot(bp);
    if (d3 >= 0.0f && d4 <= d3) {
        result.barycentric = {0.0, 1.0, 0.0};
        result.distanceSq = DistanceSq(point, b);
        return result;
    }

    const float vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) {
        const float v = d1 / (d1 - d3);
        const Vec3 closest = a + ab * v;
        result.barycentric = {1.0 - v, v, 0.0};
        result.distanceSq = DistanceSq(point, closest);
        return result;
    }

    const Vec3 cp = point - c;
    const float d5 = ab.Dot(cp);
    const float d6 = ac.Dot(cp);
    if (d6 >= 0.0f && d5 <= d6) {
        result.barycentric = {0.0, 0.0, 1.0};
        result.distanceSq = DistanceSq(point, c);
        return result;
    }

    const float vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
        const float w = d2 / (d2 - d6);
        const Vec3 closest = a + ac * w;
        result.barycentric = {1.0 - w, 0.0, w};
        result.distanceSq = DistanceSq(point, closest);
        return result;
    }

    const float va = d3 * d6 - d5 * d4;
    if (va <= 0.0f && d4 - d3 >= 0.0f && d5 - d6 >= 0.0f) {
        const Vec3 bc = c - b;
        const float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        const Vec3 closest = b + bc * w;
        result.barycentric = {0.0, 1.0 - w, w};
        result.distanceSq = DistanceSq(point, closest);
        return result;
    }

    const float denominator = va + vb + vc;
    if (std::fabs(denominator) <= 1.0e-20f)
        return result;
    const float inverseDenominator = 1.0f / denominator;
    const float v = vb * inverseDenominator;
    const float w = vc * inverseDenominator;
    const float u = 1.0f - v - w;
    const Vec3 closest = a * u + b * v + c * w;
    result.barycentric = {u, v, w};
    result.distanceSq = DistanceSq(point, closest);
    return result;
}

bool CollectConnectedPatchFaces(const MeshSnapshot& snapshot,
                                const Vec3& localHitPoint,
                                float localRadius,
                                int hitFaceIndex,
                                std::vector<int>& connectedFaces) {
    connectedFaces.clear();
    if (hitFaceIndex < 0 || static_cast<size_t>(hitFaceIndex) >= snapshot.FaceCount())
        return false;

    std::vector<int> candidates;
    snapshot.QueryLocalSphereFaces(localHitPoint, localRadius, candidates);

    std::vector<uint8_t> candidateMask(snapshot.FaceCount(), 0u);
    for (int face : candidates) {
        if (face >= 0 && static_cast<size_t>(face) < snapshot.FaceCount())
            candidateMask[static_cast<size_t>(face)] = 1u;
    }
    candidateMask[static_cast<size_t>(hitFaceIndex)] = 1u;

    std::vector<uint8_t> visited(snapshot.FaceCount(), 0u);
    std::vector<int> queue;
    queue.push_back(hitFaceIndex);
    visited[static_cast<size_t>(hitFaceIndex)] = 1u;
    for (size_t cursor = 0; cursor < queue.size(); ++cursor) {
        const int face = queue[cursor];
        connectedFaces.push_back(face);
        for (int adjacent : snapshot.AdjacentFaces(face)) {
            if (adjacent < 0 ||
                static_cast<size_t>(adjacent) >= snapshot.FaceCount() ||
                candidateMask[static_cast<size_t>(adjacent)] == 0u ||
                visited[static_cast<size_t>(adjacent)] != 0u) {
                continue;
            }
            visited[static_cast<size_t>(adjacent)] = 1u;
            queue.push_back(adjacent);
        }
    }
    return !connectedFaces.empty();
}

gcs::SurfacePoint BuildSourcePoint(
    gcs::SurfaceMesh& mesh,
    size_t sourceFace,
    const std::array<size_t, 3>& sourceVertices,
    const std::array<double, 3>& barycentric) {
    constexpr double kBoundaryTolerance = 1.0e-8;
    for (size_t corner = 0; corner < 3u; ++corner) {
        if (barycentric[corner] >= 1.0 - kBoundaryTolerance)
            return gcs::SurfacePoint(mesh.vertex(sourceVertices[corner]));
    }

    const gcs::Face face = mesh.face(sourceFace);
    for (size_t opposite = 0; opposite < 3u; ++opposite) {
        if (barycentric[opposite] > kBoundaryTolerance)
            continue;
        const size_t first = (opposite + 1u) % 3u;
        const size_t second = (opposite + 2u) % 3u;
        const double edgeWeight = barycentric[first] + barycentric[second];
        if (edgeWeight <= kBoundaryTolerance)
            break;

        for (gcs::Halfedge halfedge : face.adjacentHalfedges()) {
            const size_t tail = halfedge.tailVertex().getIndex();
            const size_t tip = halfedge.tipVertex().getIndex();
            if (tail == sourceVertices[first] && tip == sourceVertices[second]) {
                return gcs::SurfacePoint(halfedge, barycentric[second] / edgeWeight);
            }
            if (tail == sourceVertices[second] && tip == sourceVertices[first]) {
                return gcs::SurfacePoint(halfedge, barycentric[first] / edgeWeight);
            }
        }
    }

    return gcs::SurfacePoint(
        face,
        geometrycentral::Vector3{barycentric[0], barycentric[1], barycentric[2]});
}

} // namespace

bool FindVerticesInBrushExactGeodesic(
    const MeshSnapshot& snapshot,
    const Mat4& worldTransform,
    const Mat4& invWorldTransform,
    const Vec3& hitPointWorld,
    int hitFaceIndex,
    float worldRadius,
    float hardness,
    std::vector<VertexInBrush>& outVertices) {
    outVertices.clear();
    if (!snapshot.IsValid() || !std::isfinite(worldRadius) || worldRadius <= 0.0f)
        return false;

    const std::vector<int>& triangles = snapshot.TriIndices();
    if (triangles.empty())
        return false;

    const float localRadius = ConservativeLocalRadius(invWorldTransform, worldRadius);
    if (localRadius <= 0.0f)
        return false;
    const Vec3 localHitPoint = invWorldTransform.TransformPoint(hitPointWorld);

    std::vector<int> patchFaces;
    if (!CollectConnectedPatchFaces(snapshot, localHitPoint, localRadius, hitFaceIndex, patchFaces))
        return false;

    std::vector<int> denseToLocal(snapshot.VertexCount(), -1);
    std::vector<int> localToDense;
    std::vector<geometrycentral::Vector3> worldPositions;
    std::vector<std::vector<size_t>> patchTriangles;
    patchTriangles.reserve(patchFaces.size() * 2u);

    size_t sourceFace = std::numeric_limits<size_t>::max();
    std::array<size_t, 3> sourceVertices{};
    std::array<double, 3> sourceBarycentric{1.0, 0.0, 0.0};
    float sourceDistanceSq = std::numeric_limits<float>::infinity();

    const auto mapVertex = [&](int denseVertex) -> std::optional<size_t> {
        if (denseVertex < 0 || static_cast<size_t>(denseVertex) >= snapshot.VertexCount())
            return std::nullopt;
        int& mapped = denseToLocal[static_cast<size_t>(denseVertex)];
        if (mapped >= 0)
            return static_cast<size_t>(mapped);

        Vec3 localPosition;
        if (!snapshot.TryReadOriginalPosition(denseVertex, localPosition))
            return std::nullopt;
        const Vec3 worldPosition = worldTransform.TransformPoint(localPosition);
        mapped = static_cast<int>(localToDense.size());
        localToDense.push_back(denseVertex);
        worldPositions.push_back({worldPosition.x, worldPosition.y, worldPosition.z});
        return static_cast<size_t>(mapped);
    };

    for (int denseFace : patchFaces) {
        const auto [triangleOffset, triangleCount] = snapshot.FaceTriangleRange(denseFace);
        for (int triangleIndex = triangleOffset;
             triangleIndex < triangleOffset + triangleCount;
             ++triangleIndex) {
            const size_t base = static_cast<size_t>(triangleIndex) * 3u;
            if (triangleIndex < 0 || base + 2u >= triangles.size())
                continue;

            const int denseA = triangles[base];
            const int denseB = triangles[base + 1u];
            const int denseC = triangles[base + 2u];
            Vec3 localA, localB, localC;
            if (!snapshot.TryReadOriginalPosition(denseA, localA) ||
                !snapshot.TryReadOriginalPosition(denseB, localB) ||
                !snapshot.TryReadOriginalPosition(denseC, localC)) {
                continue;
            }
            const Vec3 worldA = worldTransform.TransformPoint(localA);
            const Vec3 worldB = worldTransform.TransformPoint(localB);
            const Vec3 worldC = worldTransform.TransformPoint(localC);
            if ((worldB - worldA).Cross(worldC - worldA).LengthSq() <= 1.0e-16f)
                continue;

            const std::optional<size_t> localAIndex = mapVertex(denseA);
            const std::optional<size_t> localBIndex = mapVertex(denseB);
            const std::optional<size_t> localCIndex = mapVertex(denseC);
            if (!localAIndex || !localBIndex || !localCIndex)
                continue;

            const size_t localFace = patchTriangles.size();
            patchTriangles.push_back({*localAIndex, *localBIndex, *localCIndex});
            if (denseFace != hitFaceIndex)
                continue;

            const ClosestTrianglePoint source =
                ClosestPointOnTriangle(hitPointWorld, worldA, worldB, worldC);
            if (source.distanceSq < sourceDistanceSq) {
                sourceDistanceSq = source.distanceSq;
                sourceFace = localFace;
                sourceVertices = {*localAIndex, *localBIndex, *localCIndex};
                sourceBarycentric = source.barycentric;
            }
        }
    }

    if (patchTriangles.empty() || sourceFace == std::numeric_limits<size_t>::max())
        return false;

    try {
        std::unique_ptr<gcs::SurfaceMesh> geodesicMesh;
        std::unique_ptr<gcs::VertexPositionGeometry> geometry;
        std::tie(geodesicMesh, geometry) =
            gcs::makeSurfaceMeshAndGeometry(patchTriangles, worldPositions);
        if (!geodesicMesh || !geometry ||
            !geodesicMesh->isTriangular() ||
            sourceFace >= geodesicMesh->nFaces()) {
            return false;
        }

        const gcs::SurfacePoint source = BuildSourcePoint(
            *geodesicMesh, sourceFace, sourceVertices, sourceBarycentric);
        gcs::GeodesicAlgorithmExact solver(*geodesicMesh, *geometry);
        const double tolerance = std::max(1.0e-7, static_cast<double>(worldRadius) * 1.0e-6);
        solver.propagate(source, static_cast<double>(worldRadius) + tolerance);

        outVertices.reserve(localToDense.size());
        for (size_t localVertex = 0; localVertex < localToDense.size(); ++localVertex) {
            const double distance = solver.getDistance(geodesicMesh->vertex(localVertex));
            if (!std::isfinite(distance) ||
                distance > static_cast<double>(worldRadius) + tolerance) {
                continue;
            }
            const float brushDistance =
                static_cast<float>(std::min(distance, static_cast<double>(worldRadius)));
            outVertices.push_back({
                localToDense[localVertex],
                CalculateBrushFalloff(brushDistance / worldRadius, hardness),
                brushDistance
            });
        }
        std::sort(
            outVertices.begin(),
            outVertices.end(),
            [](const VertexInBrush& a, const VertexInBrush& b) {
                return a.index < b.index;
            });
        return true;
    } catch (...) {
        outVertices.clear();
        return false;
    }
}

} // namespace clay::sculpting
