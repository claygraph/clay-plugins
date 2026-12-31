#include "MeshSnapshot.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <unordered_map>
#include <utility>

namespace clay::sculpting {

namespace {

uint64_t UndirectedEdgeKey(int a, int b) noexcept {
    const uint32_t lo = static_cast<uint32_t>(std::min(a, b));
    const uint32_t hi = static_cast<uint32_t>(std::max(a, b));
    return (static_cast<uint64_t>(lo) << 32u) | static_cast<uint64_t>(hi);
}

int32_t GridCoord(float v, float invCellSize) noexcept {
    return static_cast<int32_t>(std::floor(v * invCellSize));
}

float LocalQueryRadiusForWorldRadius(const Mat4& transform, float worldRadius) noexcept {
    if (!std::isfinite(worldRadius) || worldRadius <= 0.0f)
        return -1.0f;
    const Vec3 scale = ExtractScale(transform);
    const float minScale = std::min({std::fabs(scale.x), std::fabs(scale.y), std::fabs(scale.z)});
    if (!std::isfinite(minScale) || minScale <= 1.0e-6f)
        return -1.0f;
    return worldRadius / minScale;
}

Vec3 ClosestPointOnTriangle3D(const Vec3& point,
                              const Vec3& a,
                              const Vec3& b,
                              const Vec3& c) noexcept {
    const Vec3 ab = b - a;
    const Vec3 ac = c - a;
    const Vec3 ap = point - a;
    const float d1 = ab.Dot(ap);
    const float d2 = ac.Dot(ap);
    if (d1 <= 0.0f && d2 <= 0.0f)
        return a;

    const Vec3 bp = point - b;
    const float d3 = ab.Dot(bp);
    const float d4 = ac.Dot(bp);
    if (d3 >= 0.0f && d4 <= d3)
        return b;

    const float vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) {
        const float v = d1 / (d1 - d3);
        return a + ab * v;
    }

    const Vec3 cp = point - c;
    const float d5 = ab.Dot(cp);
    const float d6 = ac.Dot(cp);
    if (d6 >= 0.0f && d5 <= d6)
        return c;

    const float vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
        const float w = d2 / (d2 - d6);
        return a + ac * w;
    }

    const float va = d3 * d6 - d5 * d4;
    if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) {
        const float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return b + (c - b) * w;
    }

    const float denom = va + vb + vc;
    if (std::fabs(denom) <= 1.0e-12f)
        return a;
    const float invDenom = 1.0f / denom;
    const float v = vb * invDenom;
    const float w = vc * invDenom;
    return a + ab * v + ac * w;
}

} // namespace

void MeshSnapshot::Clear() {
    primPath_.clear();
    stableVertexIds_.clear();
    originalPositions_.clear();
    currentPositions_.clear();
    faceOffsets_.clear();
    faceVertices_.clear();
    triIndices_.clear();
    triToFace_.clear();
    faceTriOffset_.clear();
    faceTriCount_.clear();
    faceNormals_.clear();
    vertexNeighborOffsets_.clear();
    vertexNeighbors_.clear();
    vertexFaceOffsets_.clear();
    vertexFaces_.clear();
    faceNeighborOffsets_.clear();
    faceNeighbors_.clear();
    isBoundaryVertex_.clear();
    boundaryEdges_.clear();
    gridCellSize_ = 0.1f;
    vertexGrid_.clear();
    faceGrid_.clear();
    largeFaces_.clear();
    bvh_.Release();
}

bool MeshSnapshot::Capture(const clay::ext::HostContext& hostCtx,
                           const std::string& primPath,
                           MeshSnapshot& out) {
    out.Clear();
    if (primPath.empty())
        return false;

    clay::ext::MeshEdit meshEdit(hostCtx);
    clay::ext::Spatial spatial(hostCtx);
    if (!meshEdit.Available() || !spatial.Available())
        return false;

    const auto topoRes = meshEdit.ReadMeshTopology(primPath.c_str(), /*evaluated=*/false, nullptr);
    if (!topoRes.Ok())
        return false;
    const clay::ext::MeshIndexedSnapshot& snap = topoRes.Value();
    if (snap.Empty())
        return false;

    auto bvhRes = spatial.AcquireBvh(
        nullptr, primPath.c_str(), CLAY_SPATIAL_REST, /*worldSpace=*/false);
    if (!bvhRes.Ok() || !bvhRes.Value().Valid())
        return false;

    out.primPath_ = primPath;
    out.originalPositions_ = snap.positions;
    out.currentPositions_ = out.originalPositions_;
    if (snap.denseVertexIds.size() == snap.positions.size()) {
        out.stableVertexIds_ = snap.denseVertexIds;
    } else {
        out.stableVertexIds_.resize(snap.positions.size());
        for (size_t i = 0; i < snap.positions.size(); ++i)
            out.stableVertexIds_[i] = static_cast<uint32_t>(i);
    }
    out.bvh_ = std::move(bvhRes.Value());

    out.BuildTopologyAndGrid(snap.faceVertexCounts, snap.faceVertexIndices);
    return out.IsValid();
}

bool MeshSnapshot::FromIndexed(std::span<const Vec3> positions,
                               std::span<const uint32_t> faceVertexCounts,
                               std::span<const uint32_t> faceVertexIndices,
                               MeshSnapshot& out) {
    out.Clear();
    if (positions.empty() || faceVertexCounts.empty())
        return false;

    out.originalPositions_.assign(positions.begin(), positions.end());
    out.currentPositions_ = out.originalPositions_;
    out.stableVertexIds_.resize(positions.size());
    for (size_t i = 0; i < positions.size(); ++i)
        out.stableVertexIds_[i] = static_cast<uint32_t>(i);

    out.BuildTopologyAndGrid(faceVertexCounts, faceVertexIndices);
    return out.IsValid();
}

void MeshSnapshot::BuildTopologyAndGrid(std::span<const uint32_t> faceCounts,
                                        std::span<const uint32_t> faceIndices) {
    const size_t vertCount = originalPositions_.size();
    const size_t faceCount = faceCounts.size();

    faceOffsets_.resize(faceCount + 1u, 0u);
    faceVertices_.reserve(faceIndices.size());
    faceTriOffset_.resize(faceCount, 0);
    faceTriCount_.resize(faceCount, 0);
    faceNormals_.assign(faceCount, Vec3{});

    std::vector<std::vector<int>> vFaces(vertCount);
    std::vector<std::vector<int>> vNeighbors(vertCount);
    std::unordered_map<uint64_t, std::vector<int>> edgeToFaces;
    edgeToFaces.reserve(faceIndices.size());

    double edgeLenSum = 0.0;
    size_t edgeLenCount = 0u;

    size_t cursor = 0u;
    for (size_t f = 0; f < faceCount; ++f) {
        faceOffsets_[f] = faceVertices_.size();
        const uint32_t count = faceCounts[f];
        const size_t available =
            (cursor <= faceIndices.size()) ? (faceIndices.size() - cursor) : 0u;
        const size_t n = std::min<size_t>(count, available);

        const size_t faceStart = faceVertices_.size();
        for (size_t k = 0; k < n; ++k) {
            const uint32_t vi = faceIndices[cursor + k];
            if (vi < vertCount) {
                faceVertices_.push_back(static_cast<int>(vi));
            }
        }
        cursor += n;

        const size_t validN = faceVertices_.size() - faceStart;
        faceTriOffset_[f] = static_cast<int>(triToFace_.size());
        if (validN >= 3u) {
            const int v0 = faceVertices_[faceStart];
            const Vec3& p0 = originalPositions_[static_cast<size_t>(v0)];
            const Vec3& p1 = originalPositions_[static_cast<size_t>(faceVertices_[faceStart + 1u])];
            const Vec3& p2 = originalPositions_[static_cast<size_t>(faceVertices_[faceStart + 2u])];
            const Vec3 fn = (p1 - p0).Cross(p2 - p0);
            if (fn.LengthSq() > 1.0e-12f)
                faceNormals_[f] = fn.Normalized();

            for (size_t k = 1u; k + 1u < validN; ++k) {
                triIndices_.push_back(v0);
                triIndices_.push_back(faceVertices_[faceStart + k]);
                triIndices_.push_back(faceVertices_[faceStart + k + 1u]);
                triToFace_.push_back(static_cast<int>(f));
            }
            faceTriCount_[f] = static_cast<int>(validN - 2u);

            for (size_t k = 0; k < validN; ++k) {
                const int a = faceVertices_[faceStart + k];
                const int b = faceVertices_[faceStart + ((k + 1u) % validN)];
                vFaces[static_cast<size_t>(a)].push_back(static_cast<int>(f));
                if (a != b) {
                    vNeighbors[static_cast<size_t>(a)].push_back(b);
                    vNeighbors[static_cast<size_t>(b)].push_back(a);
                    const uint64_t key = UndirectedEdgeKey(a, b);
                    auto& list = edgeToFaces[key];
                    if (list.empty()) {
                        edgeLenSum += static_cast<double>(
                            Distance(originalPositions_[static_cast<size_t>(a)],
                                     originalPositions_[static_cast<size_t>(b)]));
                        ++edgeLenCount;
                    }
                    list.push_back(static_cast<int>(f));
                }
            }
        }
    }
    faceOffsets_[faceCount] = faceVertices_.size();

    // Flatten vertexNeighbors_ (deduplicated).
    vertexNeighborOffsets_.resize(vertCount + 1u, 0u);
    vertexNeighbors_.reserve(edgeLenCount * 2u);
    for (size_t v = 0; v < vertCount; ++v) {
        vertexNeighborOffsets_[v] = vertexNeighbors_.size();
        auto& nb = vNeighbors[v];
        std::sort(nb.begin(), nb.end());
        nb.erase(std::unique(nb.begin(), nb.end()), nb.end());
        vertexNeighbors_.insert(vertexNeighbors_.end(), nb.begin(), nb.end());
    }
    vertexNeighborOffsets_[vertCount] = vertexNeighbors_.size();

    // Flatten vertexFaces_ (deduplicated).
    vertexFaceOffsets_.resize(vertCount + 1u, 0u);
    vertexFaces_.reserve(faceVertices_.size());
    for (size_t v = 0; v < vertCount; ++v) {
        vertexFaceOffsets_[v] = vertexFaces_.size();
        auto& vf = vFaces[v];
        std::sort(vf.begin(), vf.end());
        vf.erase(std::unique(vf.begin(), vf.end()), vf.end());
        vertexFaces_.insert(vertexFaces_.end(), vf.begin(), vf.end());
    }
    vertexFaceOffsets_[vertCount] = vertexFaces_.size();

    // Build faceNeighbors_ and boundary vertex/edge tables from undirected edges.
    isBoundaryVertex_.assign(vertCount, 0u);
    boundaryEdges_.clear();
    std::vector<std::vector<int>> fNeighbors(faceCount);
    for (const auto& [edgeKey, faces] : edgeToFaces) {
        if (faces.size() == 1u) {
            boundaryEdges_.insert(edgeKey);
            const int a = static_cast<int>(edgeKey >> 32u);
            const int b = static_cast<int>(edgeKey & 0xFFFFFFFFu);
            if (a >= 0 && static_cast<size_t>(a) < vertCount)
                isBoundaryVertex_[static_cast<size_t>(a)] = 1u;
            if (b >= 0 && static_cast<size_t>(b) < vertCount)
                isBoundaryVertex_[static_cast<size_t>(b)] = 1u;
            continue;
        }
        if (faces.size() < 2u)
            continue;
        for (size_t i = 0; i < faces.size(); ++i) {
            for (size_t j = 0; j < faces.size(); ++j) {
                if (i != j && faces[i] != faces[j]) {
                    fNeighbors[static_cast<size_t>(faces[i])].push_back(faces[j]);
                }
            }
        }
    }
    faceNeighborOffsets_.resize(faceCount + 1u, 0u);
    faceNeighbors_.reserve(faceCount * 4u);
    for (size_t f = 0; f < faceCount; ++f) {
        faceNeighborOffsets_[f] = faceNeighbors_.size();
        auto& fn = fNeighbors[f];
        std::sort(fn.begin(), fn.end());
        fn.erase(std::unique(fn.begin(), fn.end()), fn.end());
        faceNeighbors_.insert(faceNeighbors_.end(), fn.begin(), fn.end());
    }
    faceNeighborOffsets_[faceCount] = faceNeighbors_.size();

    // Build spatial hash grids for vertices and faces.
    Vec3 minPt = originalPositions_[0];
    Vec3 maxPt = originalPositions_[0];
    for (const Vec3& p : originalPositions_) {
        minPt = clay::ext::Min(minPt, p);
        maxPt = clay::ext::Max(maxPt, p);
    }
    const float diag = (maxPt - minPt).Length();
    const float avgEdge =
        edgeLenCount > 0u ? static_cast<float>(edgeLenSum / static_cast<double>(edgeLenCount)) : 0.01f;
    gridCellSize_ = std::max({avgEdge * 2.0f, diag / 32.0f, 1.0e-4f});
    const float invCell = 1.0f / gridCellSize_;

    vertexGrid_.reserve(vertCount);
    for (size_t v = 0; v < vertCount; ++v) {
        const Vec3& p = originalPositions_[v];
        const CellKey key{GridCoord(p.x, invCell), GridCoord(p.y, invCell), GridCoord(p.z, invCell)};
        vertexGrid_[key].push_back(static_cast<int>(v));
    }

    faceGrid_.reserve(faceCount);
    for (size_t f = 0; f < faceCount; ++f) {
        const auto fv = FaceVertices(static_cast<int>(f));
        if (fv.size() < 3u)
            continue;
        Vec3 fMin = originalPositions_[static_cast<size_t>(fv[0])];
        Vec3 fMax = fMin;
        for (size_t k = 1u; k < fv.size(); ++k) {
            const Vec3& p = originalPositions_[static_cast<size_t>(fv[k])];
            fMin = clay::ext::Min(fMin, p);
            fMax = clay::ext::Max(fMax, p);
        }
        const int32_t x0 = GridCoord(fMin.x, invCell);
        const int32_t y0 = GridCoord(fMin.y, invCell);
        const int32_t z0 = GridCoord(fMin.z, invCell);
        const int32_t x1 = GridCoord(fMax.x, invCell);
        const int32_t y1 = GridCoord(fMax.y, invCell);
        const int32_t z1 = GridCoord(fMax.z, invCell);
        const int64_t span = static_cast<int64_t>(x1 - x0 + 1) *
                             static_cast<int64_t>(y1 - y0 + 1) *
                             static_cast<int64_t>(z1 - z0 + 1);
        if (span <= 0 || span > 64) {
            largeFaces_.push_back(static_cast<int>(f));
            continue;
        }
        for (int32_t z = z0; z <= z1; ++z) {
            for (int32_t y = y0; y <= y1; ++y) {
                for (int32_t x = x0; x <= x1; ++x) {
                    faceGrid_[CellKey{x, y, z}].push_back(static_cast<int>(f));
                }
            }
        }
    }
}

bool MeshSnapshot::RaycastBrush(float screenX,
                                float screenY,
                                const ClayViewportCamera& camera,
                                const clay::ext::ToolHost& host,
                                const Mat4& worldTransform,
                                const Mat4& invWorldTransform,
                                float brushSize,
                                BrushHitResult& outHit,
                                const Vec3* overrideRayOrigin,
                                const Vec3* overrideRayDir) const {
    if (!bvh_.Valid() || !HasValidCamera(camera))
        return false;

    Ray worldRay{};
    if (overrideRayOrigin && overrideRayDir && overrideRayDir->LengthSq() > 1.0e-12f) {
        worldRay.origin = *overrideRayOrigin;
        worldRay.direction = overrideRayDir->Normalized();
    } else {
        if (!host.ScreenToRay(camera, screenX, screenY, worldRay))
            return false;
        worldRay.direction = worldRay.direction.Normalized();
        if (worldRay.direction.LengthSq() <= 1.0e-12f)
            return false;
    }

    const Ray localRay{
        invWorldTransform.TransformPoint(worldRay.origin),
        invWorldTransform.TransformVector(worldRay.direction).Normalized()
    };
    if (localRay.direction.LengthSq() <= 1.0e-12f)
        return false;

    const auto hitRes = bvh_.Raycast(localRay);
    if (!hitRes.Ok() || !hitRes.Value().hit)
        return false;
    const clay::ext::SpatialHit& surfaceHit = hitRes.Value();

    const Vec3 worldHitPoint = worldTransform.TransformPoint(surfaceHit.point);
    const float worldPerPixel = BrushWorldUnitsPerPixel(camera, worldHitPoint);
    if (worldPerPixel <= 0.0f)
        return false;

    Vec3 worldNormal = NormalMatrix(worldTransform).TransformVector(surfaceHit.normal).Normalized();
    if (worldNormal.LengthSq() <= 1.0e-12f) {
        worldNormal = (Vec3(camera.camera_position) - worldHitPoint).Normalized(Vec3::UnitY());
    }

    outHit.hitPoint = worldHitPoint;
    outHit.hitNormal = worldNormal;
    outHit.worldPerPixel = worldPerPixel;
    outHit.worldRadius = brushSize * worldPerPixel;
    outHit.faceIndex = surfaceHit.faceIndex;
    return true;
}

void MeshSnapshot::QueryLocalSphereVertices(const Vec3& localCenter,
                                            float localRadius,
                                            std::vector<int>& outVertices) const {
    outVertices.clear();
    if (!std::isfinite(localRadius) || localRadius <= 0.0f || originalPositions_.empty())
        return;

    const float invCell = 1.0f / gridCellSize_;
    const int32_t x0 = GridCoord(localCenter.x - localRadius, invCell);
    const int32_t y0 = GridCoord(localCenter.y - localRadius, invCell);
    const int32_t z0 = GridCoord(localCenter.z - localRadius, invCell);
    const int32_t x1 = GridCoord(localCenter.x + localRadius, invCell);
    const int32_t y1 = GridCoord(localCenter.y + localRadius, invCell);
    const int32_t z1 = GridCoord(localCenter.z + localRadius, invCell);

    const int64_t cellCount = static_cast<int64_t>(x1 - x0 + 1) *
                              static_cast<int64_t>(y1 - y0 + 1) *
                              static_cast<int64_t>(z1 - z0 + 1);
    const float rSq = localRadius * localRadius;
    if (cellCount <= 0 || cellCount > 4096) {
        outVertices.reserve(std::min<size_t>(originalPositions_.size(), 256u));
        for (size_t v = 0; v < originalPositions_.size(); ++v) {
            if (DistanceSq(originalPositions_[v], localCenter) <= rSq)
                outVertices.push_back(static_cast<int>(v));
        }
        return;
    }

    for (int32_t z = z0; z <= z1; ++z) {
        for (int32_t y = y0; y <= y1; ++y) {
            for (int32_t x = x0; x <= x1; ++x) {
                const auto it = vertexGrid_.find(CellKey{x, y, z});
                if (it == vertexGrid_.end())
                    continue;
                for (int v : it->second) {
                    if (DistanceSq(originalPositions_[static_cast<size_t>(v)], localCenter) <= rSq)
                        outVertices.push_back(v);
                }
            }
        }
    }
}

void MeshSnapshot::QueryLocalSphereFaces(const Vec3& localCenter,
                                         float localRadius,
                                         std::vector<int>& outFaces) const {
    outFaces.clear();
    if (!std::isfinite(localRadius) || localRadius <= 0.0f || FaceCount() == 0u)
        return;

    const float invCell = 1.0f / gridCellSize_;
    const int32_t x0 = GridCoord(localCenter.x - localRadius, invCell);
    const int32_t y0 = GridCoord(localCenter.y - localRadius, invCell);
    const int32_t z0 = GridCoord(localCenter.z - localRadius, invCell);
    const int32_t x1 = GridCoord(localCenter.x + localRadius, invCell);
    const int32_t y1 = GridCoord(localCenter.y + localRadius, invCell);
    const int32_t z1 = GridCoord(localCenter.z + localRadius, invCell);

    const int64_t cellCount = static_cast<int64_t>(x1 - x0 + 1) *
                              static_cast<int64_t>(y1 - y0 + 1) *
                              static_cast<int64_t>(z1 - z0 + 1);
    if (cellCount <= 0 || cellCount > 4096) {
        outFaces.reserve(FaceCount());
        for (size_t f = 0; f < FaceCount(); ++f)
            outFaces.push_back(static_cast<int>(f));
        return;
    }

    for (int f : largeFaces_)
        outFaces.push_back(f);

    for (int32_t z = z0; z <= z1; ++z) {
        for (int32_t y = y0; y <= y1; ++y) {
            for (int32_t x = x0; x <= x1; ++x) {
                const auto it = faceGrid_.find(CellKey{x, y, z});
                if (it == faceGrid_.end())
                    continue;
                outFaces.insert(outFaces.end(), it->second.begin(), it->second.end());
            }
        }
    }

    std::sort(outFaces.begin(), outFaces.end());
    outFaces.erase(std::unique(outFaces.begin(), outFaces.end()), outFaces.end());
}

void MeshSnapshot::FindVerticesInBrushEuclidean(const Mat4& worldTransform,
                                                const Mat4& invWorldTransform,
                                                const Vec3& hitPointWorld,
                                                float worldRadius,
                                                float hardness,
                                                bool useOriginalPositions,
                                                BrushQueryScratch& scratch,
                                                std::vector<VertexInBrush>& outVertices) const {
    outVertices.clear();
    if (!std::isfinite(worldRadius) || worldRadius <= 0.0f)
        return;

    const std::vector<Vec3>& positions =
        useOriginalPositions ? originalPositions_ : currentPositions_;
    if (positions.empty())
        return;

    const float worldRadiusSq = worldRadius * worldRadius;
    const auto appendIfInBrush = [&](int vi) {
        if (vi < 0 || static_cast<size_t>(vi) >= positions.size())
            return;
        const Vec3 worldPos = worldTransform.TransformPoint(positions[static_cast<size_t>(vi)]);
        const float distSq = DistanceSq(worldPos, hitPointWorld);
        if (distSq > worldRadiusSq)
            return;
        const float dist = std::sqrt(distSq);
        outVertices.push_back({vi, CalculateBrushFalloff(dist / worldRadius, hardness), dist});
    };

    if (useOriginalPositions) {
        const float localRadius = LocalQueryRadiusForWorldRadius(worldTransform, worldRadius);
        if (localRadius > 0.0f) {
            const Vec3 localHit = invWorldTransform.TransformPoint(hitPointWorld);
            QueryLocalSphereVertices(localHit, localRadius, scratch.candidates);
            outVertices.reserve(scratch.candidates.size());
            for (int vi : scratch.candidates)
                appendIfInBrush(vi);
            return;
        }
    }

    outVertices.reserve(std::min<size_t>(positions.size(), 128u));
    for (size_t v = 0; v < positions.size(); ++v)
        appendIfInBrush(static_cast<int>(v));
}

void MeshSnapshot::FindVerticesInBrushGeodesic(const Mat4& worldTransform,
                                               const Vec3& hitPointWorld,
                                               int hitFaceIndex,
                                               float worldRadius,
                                               float hardness,
                                               bool useOriginalPositions,
                                               BrushQueryScratch& scratch,
                                               std::vector<VertexInBrush>& outVertices) const {
    outVertices.clear();
    if (!std::isfinite(worldRadius) || worldRadius <= 0.0f ||
        hitFaceIndex < 0 || static_cast<size_t>(hitFaceIndex) >= FaceCount()) {
        return;
    }

    const std::vector<Vec3>& positions =
        useOriginalPositions ? originalPositions_ : currentPositions_;
    if (positions.empty())
        return;

    scratch.geodesicSeeds.clear();
    const auto hitFace = FaceVertices(hitFaceIndex);
    scratch.geodesicSeeds.reserve(hitFace.size());
    for (int vi : hitFace) {
        if (vi < 0 || static_cast<size_t>(vi) >= positions.size())
            continue;
        const Vec3 wp = worldTransform.TransformPoint(positions[static_cast<size_t>(vi)]);
        const float dist = Distance(wp, hitPointWorld);
        if (dist <= worldRadius)
            scratch.geodesicSeeds.push_back({vi, dist});
    }

    if (scratch.geodesicSeeds.empty())
        return;

    auto& distances = scratch.geodesicDistances;
    auto& queue = scratch.geodesicQueue;
    distances.clear();
    queue.clear();
    distances.reserve(256u);

    using PQEntry = std::pair<float, int>;
    const std::greater<PQEntry> compare;
    const auto pushQueue = [&](PQEntry entry) {
        queue.push_back(entry);
        std::push_heap(queue.begin(), queue.end(), compare);
    };
    const auto popQueue = [&]() -> PQEntry {
        std::pop_heap(queue.begin(), queue.end(), compare);
        const PQEntry entry = queue.back();
        queue.pop_back();
        return entry;
    };

    for (const auto& [vi, d0] : scratch.geodesicSeeds) {
        auto it = distances.find(vi);
        if (it == distances.end() || d0 < it->second) {
            distances[vi] = d0;
            pushQueue({d0, vi});
        }
    }

    while (!queue.empty()) {
        const auto [d, v] = popQueue();
        auto it = distances.find(v);
        if (it != distances.end() && d > it->second)
            continue;
        if (d >= worldRadius)
            continue;

        const Vec3 vPos = worldTransform.TransformPoint(positions[static_cast<size_t>(v)]);
        for (int n : VertexNeighbors(v)) {
            if (n < 0 || static_cast<size_t>(n) >= positions.size())
                continue;
            const Vec3 nPos = worldTransform.TransformPoint(positions[static_cast<size_t>(n)]);
            const float newDist = d + Distance(vPos, nPos);
            if (newDist > worldRadius)
                continue;

            auto nit = distances.find(n);
            if (nit == distances.end() || newDist < nit->second) {
                distances[n] = newDist;
                pushQueue({newDist, n});
            }
        }
    }

    outVertices.reserve(distances.size());
    for (const auto& [vi, dist] : distances) {
        outVertices.push_back({vi, CalculateBrushFalloff(dist / worldRadius, hardness), dist});
    }
}

bool MeshSnapshot::IsBoundaryEdge(int denseA, int denseB) const noexcept {
    if (denseA < 0 || denseB < 0 || denseA == denseB)
        return false;
    return boundaryEdges_.find(UndirectedEdgeKey(denseA, denseB)) != boundaryEdges_.end();
}

namespace {

constexpr float kBoundaryCornerCosThreshold = -0.5f;
constexpr float kSurfaceProjectionNormalMinDot = 0.1f;
constexpr float kSculptTaubinLambda = 0.50f;
constexpr float kSculptTaubinMu = -0.35f;

struct LaplacianStepInfo {
    Vec3 delta{};
    Vec3 boundaryTangent{};
    float maxNeighborEdgeLen = 0.0f;
    bool isBoundary = false;
    bool hasBoundaryTangent = false;
};

template <typename ReadPosFn>
bool ComputeLaplacianStep(int vi,
                          const MeshSnapshot& snapshot,
                          ReadPosFn&& readPos,
                          LaplacianStepInfo& outInfo,
                          bool allowBoundaryCornerCheck = true) {
    outInfo = {};
    Vec3 cur;
    if (!readPos(vi, cur))
        return false;

    const auto neighbors = snapshot.VertexNeighbors(vi);
    if (neighbors.empty())
        return false;

    if (snapshot.IsBoundaryVertex(vi)) {
        int b0 = -1;
        int b1 = -1;
        int boundaryCount = 0;
        for (int ni : neighbors) {
            Vec3 nPos;
            if (readPos(ni, nPos)) {
                outInfo.maxNeighborEdgeLen =
                    std::max(outInfo.maxNeighborEdgeLen, Distance(cur, nPos));
            }
            if (!snapshot.IsBoundaryEdge(vi, ni))
                continue;
            if (boundaryCount == 0) b0 = ni;
            else if (boundaryCount == 1) b1 = ni;
            ++boundaryCount;
        }
        if (boundaryCount != 2)
            return false;

        Vec3 p0;
        Vec3 p1;
        if (!readPos(b0, p0) || !readPos(b1, p1))
            return false;

        if (allowBoundaryCornerCheck) {
            const Vec3 e0 = p0 - cur;
            const Vec3 e1 = p1 - cur;
            const float len0Sq = e0.LengthSq();
            const float len1Sq = e1.LengthSq();
            if (len0Sq <= 1.0e-12f || len1Sq <= 1.0e-12f)
                return false;
            const float cosTheta = e0.Dot(e1) / std::sqrt(len0Sq * len1Sq);
            if (cosTheta > kBoundaryCornerCosThreshold)
                return false;
        }

        outInfo.isBoundary = true;
        outInfo.delta = (p0 + p1) * 0.5f - cur;
        const Vec3 chord = p1 - p0;
        const float chordLenSq = chord.LengthSq();
        if (chordLenSq > 1.0e-12f) {
            outInfo.boundaryTangent = chord * (1.0f / std::sqrt(chordLenSq));
            outInfo.hasBoundaryTangent = true;
        }
        return true;
    }

    Vec3 sum{};
    size_t count = 0u;
    for (int ni : neighbors) {
        Vec3 nPos;
        if (!readPos(ni, nPos))
            continue;
        sum += nPos;
        outInfo.maxNeighborEdgeLen =
            std::max(outInfo.maxNeighborEdgeLen, Distance(cur, nPos));
        ++count;
    }
    if (count == 0u)
        return false;

    outInfo.isBoundary = false;
    outInfo.delta = sum * (1.0f / static_cast<float>(count)) - cur;
    return true;
}

std::optional<Vec3> FaceNormalFromPositions(const std::vector<Vec3>& positions,
                                            std::span<const int> face) noexcept {
    if (face.size() < 3u)
        return std::nullopt;
    const auto readPos = [&](int vi, Vec3& out) -> bool {
        if (vi < 0 || static_cast<size_t>(vi) >= positions.size())
            return false;
        out = positions[static_cast<size_t>(vi)];
        return true;
    };
    Vec3 p0, p1, p2;
    if (!readPos(face[0], p0))
        return std::nullopt;
    Vec3 accum{};
    for (size_t i = 1u; i + 1u < face.size(); ++i) {
        if (!readPos(face[i], p1) || !readPos(face[i + 1u], p2))
            continue;
        accum += (p1 - p0).Cross(p2 - p0);
    }
    if (accum.LengthSq() > 1.0e-12f)
        return accum.Normalized();
    return std::nullopt;
}

} // namespace

std::optional<Vec3> MeshSnapshot::ComputeLocalVertexNormal(
    int denseVertex,
    const std::vector<Vec3>& positions) const noexcept {
    if (denseVertex < 0 || static_cast<size_t>(denseVertex) >= positions.size())
        return std::nullopt;

    const auto readPos = [&](int vi, Vec3& out) -> bool {
        if (vi < 0 || static_cast<size_t>(vi) >= positions.size())
            return false;
        out = positions[static_cast<size_t>(vi)];
        return true;
    };

    Vec3 normalSum{};
    for (int faceIndex : VertexFaces(denseVertex)) {
        const auto face = FaceVertices(faceIndex);
        const size_t n = face.size();
        if (n < 3u)
            continue;

        std::optional<Vec3> faceNormal;
        for (size_t c = 0u; c < n; ++c) {
            if (face[c] != denseVertex)
                continue;
            const int prevV = face[(c + n - 1u) % n];
            const int nextV = face[(c + 1u) % n];
            Vec3 pCur, pPrev, pNext;
            if (readPos(denseVertex, pCur) &&
                readPos(prevV, pPrev) &&
                readPos(nextV, pNext)) {
                const Vec3 cross = (pNext - pCur).Cross(pPrev - pCur);
                if (cross.LengthSq() > 1.0e-12f)
                    faceNormal = cross.Normalized();
            }
            break;
        }
        if (!faceNormal)
            faceNormal = FaceNormalFromPositions(positions, face);
        if (faceNormal)
            normalSum += *faceNormal;
    }

    if (normalSum.LengthSq() > 1.0e-12f)
        return normalSum.Normalized();

    for (int faceIndex : VertexFaces(denseVertex)) {
        const Vec3 fn = FaceLocalNormal(faceIndex);
        if (fn.LengthSq() > 1.0e-12f)
            normalSum += fn;
    }
    if (normalSum.LengthSq() > 1.0e-12f)
        return normalSum.Normalized();

    return std::nullopt;
}

void MeshSnapshot::ComputeVertexWorldNormals(const Mat4& worldTransform,
                                             std::span<const int> denseVertices,
                                             std::unordered_map<int, Vec3>& outNormals,
                                             bool useOriginalPositions) const {
    outNormals.clear();
    if (denseVertices.empty())
        return;

    const std::vector<Vec3>& positions =
        useOriginalPositions ? originalPositions_ : currentPositions_;
    outNormals.reserve(denseVertices.size());
    const Mat4 normalMat = NormalMatrix(worldTransform);
    for (int vi : denseVertices) {
        if (vi < 0 || static_cast<size_t>(vi) >= positions.size())
            continue;
        if (outNormals.find(vi) != outNormals.end())
            continue;

        Vec3 localNormal{};
        if (useOriginalPositions) {
            for (int faceIndex : VertexFaces(vi)) {
                const Vec3 fn = FaceLocalNormal(faceIndex);
                if (fn.LengthSq() > 1.0e-12f)
                    localNormal += fn;
            }
        } else {
            if (const auto computed = ComputeLocalVertexNormal(vi, positions))
                localNormal = *computed;
        }
        const Vec3 worldNormal = normalMat.TransformVector(localNormal);
        const float len = worldNormal.Length();
        if (len > 1.0e-7f)
            outNormals.emplace(vi, worldNormal * (1.0f / len));
    }
}

bool MeshSnapshot::TryProjectRelaxedPositionToSurface(int denseVertex,
                                                      const Vec3& cur,
                                                      const Vec3& target,
                                                      float localEdgeScale,
                                                      const Vec3* referenceNormal,
                                                      std::vector<int>& candidateFaces,
                                                      Vec3& outPos) const {
    if (denseVertex < 0 || static_cast<size_t>(denseVertex) >= originalPositions_.size() ||
        triIndices_.empty()) {
        return false;
    }

    const size_t faceCount = FaceCount();
    const auto evaluateFace = [&](int denseFace,
                                  bool requireNormalMatch,
                                  bool& found,
                                  float& bestDistanceSq,
                                  Vec3& bestPoint) {
        if (denseFace < 0 || static_cast<size_t>(denseFace) >= faceCount)
            return;
        if (requireNormalMatch && referenceNormal) {
            const Vec3 fn = FaceLocalNormal(denseFace);
            if (fn.LengthSq() <= 1.0e-12f ||
                fn.Dot(*referenceNormal) <= kSurfaceProjectionNormalMinDot) {
                return;
            }
        }

        const auto [triOffset, triCount] = FaceTriangleRange(denseFace);
        if (triOffset < 0 || triCount <= 0)
            return;
        for (int sourceTri = triOffset; sourceTri < triOffset + triCount; ++sourceTri) {
            const size_t ti = static_cast<size_t>(sourceTri) * 3u;
            if (ti + 2u >= triIndices_.size())
                continue;
            const int ia = triIndices_[ti + 0u];
            const int ib = triIndices_[ti + 1u];
            const int ic = triIndices_[ti + 2u];
            Vec3 a, b, c;
            if (!TryReadOriginalPosition(ia, a) ||
                !TryReadOriginalPosition(ib, b) ||
                !TryReadOriginalPosition(ic, c)) {
                continue;
            }
            if ((b - a).Cross(c - a).LengthSq() <= 1.0e-12f)
                continue;
            const Vec3 candidate = ClosestPointOnTriangle3D(target, a, b, c);
            const float distSq = DistanceSq(target, candidate);
            if (!found || distSq < bestDistanceSq) {
                found = true;
                bestDistanceSq = distSq;
                bestPoint = candidate;
            }
        }
    };

    const float searchRadius = std::max({
        Distance(cur, target) * 2.5f,
        localEdgeScale * 1.25f,
        1.0e-4f
    });
    candidateFaces.clear();
    QueryLocalSphereFaces(target, searchRadius, candidateFaces);

    bool found = false;
    float bestDistanceSq = std::numeric_limits<float>::infinity();
    Vec3 bestPoint{};

    // Prefer normal-compatible local faces around the target so vertices glide
    // smoothly across multiple rings without snapping to opposite-facing walls.
    if (referenceNormal) {
        for (int denseFace : candidateFaces)
            evaluateFace(denseFace, true, found, bestDistanceSq, bestPoint);
        if (!found) {
            for (int denseFace : VertexFaces(denseVertex)) {
                evaluateFace(denseFace, true, found, bestDistanceSq, bestPoint);
                for (int adjacent : AdjacentFaces(denseFace))
                    evaluateFace(adjacent, true, found, bestDistanceSq, bestPoint);
            }
        }
    }

    if (!found) {
        for (int denseFace : candidateFaces)
            evaluateFace(denseFace, false, found, bestDistanceSq, bestPoint);
    }
    if (!found) {
        for (int denseFace : VertexFaces(denseVertex))
            evaluateFace(denseFace, false, found, bestDistanceSq, bestPoint);
    }

    if (!found)
        return false;
    outPos = bestPoint;
    return true;
}

void MeshSnapshot::ComputeSculptSmoothPositions(std::span<const VertexInBrush> vertsInBrush,
                                                float strength,
                                                std::vector<int>& outDirtyVertices,
                                                std::vector<Vec3>& outPositions,
                                                SculptSmoothScratch& scratch) const {
    outDirtyVertices.clear();
    outPositions.clear();
    scratch.slotByVertex.clear();
    scratch.entries.clear();
    scratch.pass1Positions.clear();

    const size_t vertexCount = currentPositions_.size();
    if (vertsInBrush.empty() || !std::isfinite(strength) || strength <= 0.0f || vertexCount == 0u)
        return;

    const float clampedStrength = std::clamp(strength, 0.0f, 1.0f);
    scratch.slotByVertex.reserve(vertsInBrush.size());
    scratch.entries.reserve(vertsInBrush.size());
    for (const VertexInBrush& vib : vertsInBrush) {
        if (vib.index < 0 ||
            static_cast<size_t>(vib.index) >= vertexCount ||
            !std::isfinite(vib.falloff) ||
            vib.falloff <= 0.0f) {
            continue;
        }
        const float clampedFalloff = std::clamp(vib.falloff, 0.0f, 1.0f);
        const auto [it, inserted] =
            scratch.slotByVertex.emplace(vib.index, scratch.entries.size());
        if (inserted) {
            scratch.entries.push_back({vib.index, clampedFalloff, false});
        } else if (clampedFalloff > scratch.entries[it->second].falloff) {
            scratch.entries[it->second].falloff = clampedFalloff;
        }
    }

    if (scratch.entries.empty())
        return;

    const auto readCurrent = [&](int idx, Vec3& out) -> bool {
        return TryReadCurrentPosition(idx, out);
    };

    // Pass 1: forward smoothing step using full 1-ring mesh neighbors.
    scratch.pass1Positions.resize(scratch.entries.size());
    for (size_t slot = 0u; slot < scratch.entries.size(); ++slot) {
        auto& entry = scratch.entries[slot];
        Vec3 p0;
        if (!readCurrent(entry.vertex, p0))
            continue;

        LaplacianStepInfo step;
        if (ComputeLaplacianStep(entry.vertex, *this, readCurrent, step, true)) {
            entry.movable = true;
            scratch.pass1Positions[slot] = p0 + step.delta * kSculptTaubinLambda;
        } else {
            entry.movable = false;
            scratch.pass1Positions[slot] = p0;
        }
    }

    const auto readPass1 = [&](int idx, Vec3& out) -> bool {
        const auto it = scratch.slotByVertex.find(idx);
        if (it != scratch.slotByVertex.end()) {
            out = scratch.pass1Positions[it->second];
            return true;
        }
        return TryReadCurrentPosition(idx, out);
    };

    // Pass 2: non-expansive Taubin damping step (-0.35), blended smoothly by
    // strength * falloff so low-curvature base forms preserve volume while
    // bumps, spikes, and creases flatten cleanly without sideways snapping.
    outDirtyVertices.reserve(scratch.entries.size());
    outPositions.reserve(scratch.entries.size());
    for (size_t slot = 0u; slot < scratch.entries.size(); ++slot) {
        const auto& entry = scratch.entries[slot];
        if (!entry.movable)
            continue;

        Vec3 p0;
        if (!readCurrent(entry.vertex, p0))
            continue;

        const Vec3 p1 = scratch.pass1Positions[slot];
        Vec3 p2 = p1;
        LaplacianStepInfo step1;
        if (ComputeLaplacianStep(entry.vertex, *this, readPass1, step1, false)) {
            p2 = p1 + step1.delta * kSculptTaubinMu;
        }

        const float blend = std::clamp(clampedStrength * entry.falloff, 0.0f, 1.0f);
        const Vec3 finalPos = p0 + (p2 - p0) * blend;
        if (!std::isfinite(finalPos.x) ||
            !std::isfinite(finalPos.y) ||
            !std::isfinite(finalPos.z)) {
            continue;
        }
        if (DistanceSq(finalPos, p0) <= 1.0e-14f)
            continue;

        outDirtyVertices.push_back(entry.vertex);
        outPositions.push_back(finalPos);
    }
}

bool MeshSnapshot::ComputeRelaxedVertexPosition(int denseVertex,
                                                float falloff,
                                                float strength,
                                                bool reprojectToPinnedSurface,
                                                Vec3& outLocalPos,
                                                std::vector<int>* faceQueryScratch) const {
    if (denseVertex < 0 || static_cast<size_t>(denseVertex) >= currentPositions_.size())
        return false;

    const float factor = std::clamp(strength * falloff * 0.2f, 0.0f, 1.0f);
    if (!std::isfinite(factor) || factor <= 0.0f)
        return false;

    const auto readCurrent = [&](int idx, Vec3& out) -> bool {
        return TryReadCurrentPosition(idx, out);
    };

    Vec3 cur;
    if (!readCurrent(denseVertex, cur))
        return false;

    LaplacianStepInfo step;
    if (!ComputeLaplacianStep(denseVertex, *this, readCurrent, step, true))
        return false;

    Vec3 delta = step.delta;
    std::optional<Vec3> localNormal;
    if (reprojectToPinnedSurface) {
        localNormal = ComputeLocalVertexNormal(denseVertex, currentPositions_);
        if (step.isBoundary) {
            // Equalize spacing along curved open borders without radial collapse.
            if (step.hasBoundaryTangent)
                delta = step.boundaryTangent * delta.Dot(step.boundaryTangent);
        } else if (localNormal) {
            // Strip normal displacement before reprojecting so peaks/curves do
            // not snap sideways onto arbitrary 1-ring triangle diagonals.
            delta = delta - (*localNormal) * delta.Dot(*localNormal);
        }
    }

    const Vec3 target = cur + delta * factor;
    if (!std::isfinite(target.x) ||
        !std::isfinite(target.y) ||
        !std::isfinite(target.z)) {
        return false;
    }

    if (reprojectToPinnedSurface) {
        std::vector<int> localScratch;
        std::vector<int>& scratch = faceQueryScratch ? *faceQueryScratch : localScratch;
        Vec3 projected;
        if (TryProjectRelaxedPositionToSurface(
                denseVertex,
                cur,
                target,
                step.maxNeighborEdgeLen,
                localNormal ? &(*localNormal) : nullptr,
                scratch,
                projected)) {
            outLocalPos = projected;
            return true;
        }
    }

    outLocalPos = target;
    return true;
}

} // namespace clay::sculpting
