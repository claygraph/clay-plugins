#include "RetopoMeshIndex.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_set>

namespace clay::retopo {
namespace {

uint64_t UndirectedEdgeKey(int a, int b) noexcept {
    const uint32_t lo = static_cast<uint32_t>(std::min(a, b));
    const uint32_t hi = static_cast<uint32_t>(std::max(a, b));
    return (static_cast<uint64_t>(lo) << 32u) | hi;
}

bool RayTriangleIntersect(const Ray& ray,
                          const Vec3& v0,
                          const Vec3& v1,
                          const Vec3& v2,
                          bool frontFaceOnly,
                          float& outT,
                          float& outU,
                          float& outV,
                          Vec3& outNormal) noexcept {
    const Vec3 e1 = v1 - v0;
    const Vec3 e2 = v2 - v0;
    const Vec3 pvec = ray.direction.Cross(e2);
    const float det = e1.Dot(pvec);
    if (frontFaceOnly) {
        if (det <= 1.0e-12f)
            return false;
    } else {
        if (std::fabs(det) <= 1.0e-12f)
            return false;
    }
    const float invDet = 1.0f / det;
    const Vec3 tvec = ray.origin - v0;
    const float u = tvec.Dot(pvec) * invDet;
    if (u < -1.0e-6f || u > 1.0f + 1.0e-6f)
        return false;
    const Vec3 qvec = tvec.Cross(e1);
    const float v = ray.direction.Dot(qvec) * invDet;
    if (v < -1.0e-6f || u + v > 1.0f + 1.0e-6f)
        return false;
    const float t = e2.Dot(qvec) * invDet;
    if (t < 0.0f)
        return false;
    outT = t;
    outU = u;
    outV = v;
    const Vec3 n = e1.Cross(e2);
    outNormal = n.LengthSq() > 1.0e-12f ? n.Normalized() : Vec3{0.0f, 1.0f, 0.0f};
    return true;
}

Vec3 ClosestPointOnTriangleLocal(const Vec3& p,
                                 const Vec3& a,
                                 const Vec3& b,
                                 const Vec3& c) noexcept {
    const Vec3 ab = b - a;
    const Vec3 ac = c - a;
    const Vec3 ap = p - a;
    const float d1 = ab.Dot(ap);
    const float d2 = ac.Dot(ap);
    if (d1 <= 0.0f && d2 <= 0.0f) return a;

    const Vec3 bp = p - b;
    const float d3 = ab.Dot(bp);
    const float d4 = ac.Dot(bp);
    if (d3 >= 0.0f && d4 <= d3) return b;

    const float vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) {
        const float v = d1 / std::max(d1 - d3, 1.0e-12f);
        return a + ab * v;
    }

    const Vec3 cp = p - c;
    const float d5 = ab.Dot(cp);
    const float d6 = ac.Dot(cp);
    if (d6 >= 0.0f && d5 <= d6) return c;

    const float vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
        const float w = d2 / std::max(d2 - d6, 1.0e-12f);
        return a + ac * w;
    }

    const float va = d3 * d6 - d5 * d4;
    if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) {
        const float w = (d4 - d3) / std::max((d4 - d3) + (d5 - d6), 1.0e-12f);
        return b + (c - b) * w;
    }

    const float denom = 1.0f / std::max(va + vb + vc, 1.0e-12f);
    const float v = vb * denom;
    const float w = vc * denom;
    return a + ab * v + ac * w;
}

} // namespace

bool RetopoMeshIndex::Build(std::string primPath,
                            const clay::ext::MeshIndexedSnapshot& snapshot,
                            const Mat4& worldTransform,
                            RetopoMeshStamp stamp,
                            clay::ext::SpatialBvh bvh) {
    valid_ = false;
    objectId_ = std::move(primPath);
    stamp_ = stamp;
    worldTransform_ = worldTransform;
    inverseWorldTransform_ = worldTransform.Inverse();
    normalMatrix_ = inverseWorldTransform_.Transpose();
    bvh_ = std::move(bvh);

    const size_t vCount = snapshot.positions.size();
    const size_t fCount = snapshot.faceVertexCounts.size();
    if (vCount == 0u || fCount == 0u)
        return false;

    positions_.resize(vCount * 3u);
    localBounds_ = {};
    for (size_t i = 0; i < vCount; ++i) {
        const Vec3 p = snapshot.positions[i];
        positions_[i * 3u + 0u] = p.x;
        positions_[i * 3u + 1u] = p.y;
        positions_[i * 3u + 2u] = p.z;
        localBounds_.Expand(p);
    }
    worldBounds_ = TransformBoundingBox(localBounds_, worldTransform_);

    denseVertexIds_.resize(vCount);
    vertexIdToDense_.clear();
    vertexIdToDense_.reserve(vCount);
    for (size_t i = 0; i < vCount; ++i) {
        const VertexId id{i < snapshot.denseVertexIds.size()
                              ? snapshot.denseVertexIds[i]
                              : static_cast<uint32_t>(i)};
        denseVertexIds_[i] = id;
        vertexIdToDense_[id.value] = static_cast<int>(i);
    }

    denseFaceIds_.resize(fCount);
    faceIdToDense_.clear();
    faceIdToDense_.reserve(fCount);
    for (size_t i = 0; i < fCount; ++i) {
        const FaceId id{i < snapshot.denseFaceIds.size()
                            ? snapshot.denseFaceIds[i]
                            : static_cast<uint32_t>(i)};
        denseFaceIds_[i] = id;
        faceIdToDense_[id.value] = static_cast<int>(i);
    }

    cornerNormals_ = snapshot.cornerNormals;

    faceOffsets_.resize(fCount + 1u, 0u);
    faceVertices_.clear();
    faceVertices_.reserve(snapshot.faceVertexIndices.size());
    triIndices_.clear();
    triIndices_.reserve(snapshot.faceVertexIndices.size() * 2u);
    triToFace_.clear();
    faceTriRanges_.resize(fCount, {0, 0});
    faceCenters_.resize(fCount);
    faceRadii_.resize(fCount, 0.0f);
    faceNormals_.resize(fCount, {0.0f, 1.0f, 0.0f});
    maxFaceReach_ = 0.0f;

    std::vector<std::vector<int>> vFaces(vCount);
    std::unordered_map<uint64_t, std::vector<int>> edgeToFaces;
    edgeToFaces.reserve(fCount * 2u);
    std::unordered_map<uint64_t, int> edgeKeyToIndex;
    edgeKeyToIndex.reserve(fCount * 2u);
    edges_.clear();

    size_t cursor = 0u;
    for (size_t f = 0; f < fCount; ++f) {
        const uint32_t cnt = snapshot.faceVertexCounts[f];
        faceOffsets_[f] = static_cast<uint32_t>(faceVertices_.size());
        if (cursor + cnt > snapshot.faceVertexIndices.size())
            break;

        Vec3 center{};
        int validVerts = 0;
        for (uint32_t k = 0; k < cnt; ++k) {
            const int v = static_cast<int>(snapshot.faceVertexIndices[cursor + k]);
            faceVertices_.push_back(v);
            if (v >= 0 && static_cast<size_t>(v) < vCount) {
                vFaces[static_cast<size_t>(v)].push_back(static_cast<int>(f));
                center += Vec3{positions_[static_cast<size_t>(v) * 3u],
                               positions_[static_cast<size_t>(v) * 3u + 1u],
                               positions_[static_cast<size_t>(v) * 3u + 2u]};
                ++validVerts;
            }
        }
        if (validVerts > 0)
            center /= static_cast<float>(validVerts);
        faceCenters_[f] = center;

        float radius = 0.0f;
        for (uint32_t k = 0; k < cnt; ++k) {
            const int v = static_cast<int>(snapshot.faceVertexIndices[cursor + k]);
            if (v >= 0 && static_cast<size_t>(v) < vCount) {
                const Vec3 pv{positions_[static_cast<size_t>(v) * 3u],
                              positions_[static_cast<size_t>(v) * 3u + 1u],
                              positions_[static_cast<size_t>(v) * 3u + 2u]};
                radius = std::max(radius, Distance(pv, center));
            }
        }
        faceRadii_[f] = radius;
        maxFaceReach_ = std::max(maxFaceReach_, radius);

        const int triStart = static_cast<int>(triToFace_.size());
        int triCount = 0;
        Vec3 nAccum{};
        if (cnt >= 3u) {
            const int v0 = static_cast<int>(snapshot.faceVertexIndices[cursor]);
            const Vec3 p0 = (v0 >= 0 && static_cast<size_t>(v0) < vCount)
                ? Vec3{positions_[static_cast<size_t>(v0) * 3u],
                       positions_[static_cast<size_t>(v0) * 3u + 1u],
                       positions_[static_cast<size_t>(v0) * 3u + 2u]}
                : Vec3{};
            for (uint32_t k = 1u; k + 1u < cnt; ++k) {
                const int va = static_cast<int>(snapshot.faceVertexIndices[cursor + k]);
                const int vb = static_cast<int>(snapshot.faceVertexIndices[cursor + k + 1u]);
                if (v0 < 0 || va < 0 || vb < 0 ||
                    static_cast<size_t>(v0) >= vCount ||
                    static_cast<size_t>(va) >= vCount ||
                    static_cast<size_t>(vb) >= vCount) {
                    continue;
                }
                triIndices_.push_back(v0);
                triIndices_.push_back(va);
                triIndices_.push_back(vb);
                triToFace_.push_back(static_cast<int>(f));
                ++triCount;

                const Vec3 pa{positions_[static_cast<size_t>(va) * 3u],
                              positions_[static_cast<size_t>(va) * 3u + 1u],
                              positions_[static_cast<size_t>(va) * 3u + 2u]};
                const Vec3 pb{positions_[static_cast<size_t>(vb) * 3u],
                              positions_[static_cast<size_t>(vb) * 3u + 1u],
                              positions_[static_cast<size_t>(vb) * 3u + 2u]};
                nAccum += (pa - p0).Cross(pb - p0);
            }
        }
        faceTriRanges_[f] = {triStart, triCount};
        faceNormals_[f] = nAccum.LengthSq() > 1.0e-12f ? nAccum.Normalized() : Vec3{0.0f, 1.0f, 0.0f};

        for (uint32_t k = 0; k < cnt; ++k) {
            const int va = static_cast<int>(snapshot.faceVertexIndices[cursor + k]);
            const int vb = static_cast<int>(snapshot.faceVertexIndices[cursor + ((k + 1u) % cnt)]);
            if (va == vb || va < 0 || vb < 0 ||
                static_cast<size_t>(va) >= vCount ||
                static_cast<size_t>(vb) >= vCount) {
                continue;
            }
            const uint64_t key = UndirectedEdgeKey(va, vb);
            edgeToFaces[key].push_back(static_cast<int>(f));
            if (edgeKeyToIndex.find(key) == edgeKeyToIndex.end()) {
                const int eIdx = static_cast<int>(edges_.size());
                edgeKeyToIndex.emplace(key, eIdx);
                edges_.emplace_back(std::min(va, vb), std::max(va, vb));
            }
        }
        cursor += cnt;
    }
    faceOffsets_[fCount] = static_cast<uint32_t>(faceVertices_.size());

    // Build CSR vertex -> faces
    vertFaceOffsets_.resize(vCount + 1u, 0u);
    vertFaces_.clear();
    for (size_t v = 0; v < vCount; ++v) {
        vertFaceOffsets_[v] = static_cast<uint32_t>(vertFaces_.size());
        auto& list = vFaces[v];
        std::sort(list.begin(), list.end());
        list.erase(std::unique(list.begin(), list.end()), list.end());
        vertFaces_.insert(vertFaces_.end(), list.begin(), list.end());
    }
    vertFaceOffsets_[vCount] = static_cast<uint32_t>(vertFaces_.size());

    // Build CSR vertex -> edges
    std::vector<std::vector<int>> vEdges(vCount);
    for (size_t e = 0; e < edges_.size(); ++e) {
        vEdges[static_cast<size_t>(edges_[e].first)].push_back(static_cast<int>(e));
        vEdges[static_cast<size_t>(edges_[e].second)].push_back(static_cast<int>(e));
    }
    vertEdgeOffsets_.resize(vCount + 1u, 0u);
    vertEdges_.clear();
    for (size_t v = 0; v < vCount; ++v) {
        vertEdgeOffsets_[v] = static_cast<uint32_t>(vertEdges_.size());
        vertEdges_.insert(vertEdges_.end(), vEdges[v].begin(), vEdges[v].end());
    }
    vertEdgeOffsets_[vCount] = static_cast<uint32_t>(vertEdges_.size());

    // Build CSR face -> adjacent faces (sharing an edge)
    std::vector<std::vector<int>> fAdj(fCount);
    for (const auto& [key, incident] : edgeToFaces) {
        (void)key;
        if (incident.size() < 2u)
            continue;
        for (size_t i = 0; i < incident.size(); ++i) {
            for (size_t j = i + 1u; j < incident.size(); ++j) {
                if (incident[i] != incident[j]) {
                    fAdj[static_cast<size_t>(incident[i])].push_back(incident[j]);
                    fAdj[static_cast<size_t>(incident[j])].push_back(incident[i]);
                }
            }
        }
    }
    adjFaceOffsets_.resize(fCount + 1u, 0u);
    adjFaces_.clear();
    for (size_t f = 0; f < fCount; ++f) {
        adjFaceOffsets_[f] = static_cast<uint32_t>(adjFaces_.size());
        auto& list = fAdj[f];
        std::sort(list.begin(), list.end());
        list.erase(std::unique(list.begin(), list.end()), list.end());
        adjFaces_.insert(adjFaces_.end(), list.begin(), list.end());
    }
    adjFaceOffsets_[fCount] = static_cast<uint32_t>(adjFaces_.size());

    valid_ = !triIndices_.empty();
    return valid_;
}

void RetopoMeshIndex::QueryLocalSphereFacesDense(const Vec3& localCenter,
                                                 float radius,
                                                 std::vector<int>& outFaces) const {
    outFaces.clear();
    if (!valid_ || radius < 0.0f)
        return;
    const size_t fCount = FaceCount();
    for (size_t f = 0; f < fCount; ++f) {
        const float limit = radius + faceRadii_[f];
        if (DistanceSq(faceCenters_[f], localCenter) <= limit * limit)
            outFaces.push_back(static_cast<int>(f));
    }
}

std::optional<RetopoSurfaceHit> RetopoMeshIndex::RaycastLocalFallback(
    const Ray& localRay,
    bool frontFaceOnly) const {
    float bestT = std::numeric_limits<float>::infinity();
    float bestU = 0.0f;
    float bestV = 0.0f;
    Vec3 bestV0{};
    Vec3 bestV1{};
    Vec3 bestV2{};
    int bestFace = -1;
    Vec3 bestNormal{0.0f, 1.0f, 0.0f};

    const size_t triCount = TriangleCount();
    for (size_t t = 0; t < triCount; ++t) {
        const int i0 = triIndices_[t * 3u + 0u];
        const int i1 = triIndices_[t * 3u + 1u];
        const int i2 = triIndices_[t * 3u + 2u];
        const Vec3 v0{positions_[static_cast<size_t>(i0) * 3u],
                      positions_[static_cast<size_t>(i0) * 3u + 1u],
                      positions_[static_cast<size_t>(i0) * 3u + 2u]};
        const Vec3 v1{positions_[static_cast<size_t>(i1) * 3u],
                      positions_[static_cast<size_t>(i1) * 3u + 1u],
                      positions_[static_cast<size_t>(i1) * 3u + 2u]};
        const Vec3 v2{positions_[static_cast<size_t>(i2) * 3u],
                      positions_[static_cast<size_t>(i2) * 3u + 1u],
                      positions_[static_cast<size_t>(i2) * 3u + 2u]};
        float hitT = 0.0f;
        float hitU = 0.0f;
        float hitV = 0.0f;
        Vec3 n;
        if (RayTriangleIntersect(localRay, v0, v1, v2, frontFaceOnly, hitT, hitU, hitV, n) && hitT < bestT) {
            bestT = hitT;
            bestU = hitU;
            bestV = hitV;
            bestV0 = v0;
            bestV1 = v1;
            bestV2 = v2;
            bestFace = triToFace_[t];
            bestNormal = n;
        }
    }
    if (bestFace < 0)
        return std::nullopt;

    double cu = std::max(0.0, static_cast<double>(bestU));
    double cv = std::max(0.0, static_cast<double>(bestV));
    double cw = std::max(0.0, 1.0 - static_cast<double>(bestU) - static_cast<double>(bestV));
    const double bSum = cu + cv + cw;
    if (bSum > 0.0) {
        cu /= bSum;
        cv /= bSum;
        cw /= bSum;
    } else {
        cw = 1.0;
        cu = 0.0;
        cv = 0.0;
    }
    const Vec3 localPt{
        static_cast<float>(static_cast<double>(bestV0.x) * cw +
                           static_cast<double>(bestV1.x) * cu +
                           static_cast<double>(bestV2.x) * cv),
        static_cast<float>(static_cast<double>(bestV0.y) * cw +
                           static_cast<double>(bestV1.y) * cu +
                           static_cast<double>(bestV2.y) * cv),
        static_cast<float>(static_cast<double>(bestV0.z) * cw +
                           static_cast<double>(bestV1.z) * cu +
                           static_cast<double>(bestV2.z) * cv),
    };
    RetopoSurfaceHit hit;
    hit.hit = true;
    hit.objectId = objectId_;
    hit.worldPos = worldTransform_.TransformPoint(localPt);
    const Vec3 wn = normalMatrix_.TransformVector(bestNormal);
    hit.hasNormal = wn.LengthSq() > 1.0e-12f;
    hit.normal = hit.hasNormal ? wn.Normalized() : Vec3{0.0f, 1.0f, 0.0f};
    hit.denseFace = bestFace;
    hit.faceId = FaceIdAt(bestFace);
    return hit;
}

std::optional<RetopoSurfaceHit> RetopoMeshIndex::RaycastWorld(const Ray& worldRay,
                                                              bool frontFaceOnly) const {
    if (!valid_)
        return std::nullopt;
    if (!RayIntersectsBox(worldRay, worldBounds_).hit)
        return std::nullopt;

    const Vec3 localOrigin = inverseWorldTransform_.TransformPoint(worldRay.origin);
    Vec3 localDir = inverseWorldTransform_.TransformVector(worldRay.direction);
    const float dirLen = localDir.Length();
    if (dirLen <= 1.0e-12f)
        return std::nullopt;
    localDir /= dirLen;
    const Ray localRay{localOrigin, localDir};

    if (bvh_ && !frontFaceOnly) {
        auto bvhHitRes = bvh_.Raycast(localRay);
        if (bvhHitRes && bvhHitRes->hit) {
            const auto& bvhHit = *bvhHitRes;
            const Vec3 worldPt = worldTransform_.TransformPoint(bvhHit.point);
            const float worldDist = (worldPt - worldRay.origin).Dot(worldRay.direction);
            if (worldDist >= -1.0e-4f) {
                RetopoSurfaceHit hit;
                hit.hit = true;
                hit.objectId = objectId_;
                hit.worldPos = worldPt;
                const Vec3 wn = normalMatrix_.TransformVector(bvhHit.normal);
                hit.hasNormal = wn.LengthSq() > 1.0e-12f;
                hit.normal = hit.hasNormal ? wn.Normalized() : Vec3{0.0f, 1.0f, 0.0f};
                hit.distance = std::max(0.0f, worldDist);
                hit.denseFace = bvhHit.faceIndex;
                hit.faceId = bvhHit.faceId != CLAY_INVALID_INDEX
                    ? FaceId{bvhHit.faceId}
                    : FaceIdAt(bvhHit.faceIndex);
                return hit;
            }
        }
        return std::nullopt;
    }

    auto hit = RaycastLocalFallback(localRay, frontFaceOnly);
    if (hit) {
        hit->distance = std::max(0.0f, (hit->worldPos - worldRay.origin).Dot(worldRay.direction));
    }
    return hit;
}

std::optional<RetopoSurfaceHit> RetopoMeshIndex::ClosestPointWorld(
    const Vec3& worldPoint,
    float maxWorldDistance) const {
    if (!valid_)
        return std::nullopt;
    const Vec3 localPt = inverseWorldTransform_.TransformPoint(worldPoint);

    if (bvh_) {
        auto bvhHitRes = bvh_.ClosestPoint(localPt);
        if (bvhHitRes && bvhHitRes->hit) {
            const auto& bvhHit = *bvhHitRes;
            const Vec3 hitWorld = worldTransform_.TransformPoint(bvhHit.point);
            const float dist = Distance(hitWorld, worldPoint);
            if (dist <= maxWorldDistance) {
                RetopoSurfaceHit out;
                out.hit = true;
                out.objectId = objectId_;
                out.worldPos = hitWorld;
                const Vec3 wn = normalMatrix_.TransformVector(bvhHit.normal);
                out.hasNormal = wn.LengthSq() > 1.0e-12f;
                out.normal = out.hasNormal ? wn.Normalized() : Vec3{0.0f, 1.0f, 0.0f};
                out.distance = dist;
                out.denseFace = bvhHit.faceIndex;
                out.faceId = bvhHit.faceId != CLAY_INVALID_INDEX
                    ? FaceId{bvhHit.faceId}
                    : FaceIdAt(bvhHit.faceIndex);
                return out;
            }
        }
        return std::nullopt;
    }

    float bestDistSq = maxWorldDistance < std::numeric_limits<float>::max() * 0.5f
        ? maxWorldDistance * maxWorldDistance
        : std::numeric_limits<float>::infinity();
    int bestFace = -1;
    Vec3 bestWorld{};
    Vec3 bestNormal{0.0f, 1.0f, 0.0f};

    const size_t triCount = TriangleCount();
    for (size_t t = 0; t < triCount; ++t) {
        const int i0 = triIndices_[t * 3u + 0u];
        const int i1 = triIndices_[t * 3u + 1u];
        const int i2 = triIndices_[t * 3u + 2u];
        const Vec3 v0{positions_[static_cast<size_t>(i0) * 3u],
                      positions_[static_cast<size_t>(i0) * 3u + 1u],
                      positions_[static_cast<size_t>(i0) * 3u + 2u]};
        const Vec3 v1{positions_[static_cast<size_t>(i1) * 3u],
                      positions_[static_cast<size_t>(i1) * 3u + 1u],
                      positions_[static_cast<size_t>(i1) * 3u + 2u]};
        const Vec3 v2{positions_[static_cast<size_t>(i2) * 3u],
                      positions_[static_cast<size_t>(i2) * 3u + 1u],
                      positions_[static_cast<size_t>(i2) * 3u + 2u]};
        const Vec3 closestLocal = ClosestPointOnTriangleLocal(localPt, v0, v1, v2);
        const Vec3 closestWorld = worldTransform_.TransformPoint(closestLocal);
        const float dSq = DistanceSq(closestWorld, worldPoint);
        if (dSq < bestDistSq) {
            bestDistSq = dSq;
            bestFace = triToFace_[t];
            bestWorld = closestWorld;
            const Vec3 ln = (v1 - v0).Cross(v2 - v0);
            const Vec3 wn = normalMatrix_.TransformVector(ln);
            bestNormal = wn.LengthSq() > 1.0e-12f ? wn.Normalized() : Vec3{0.0f, 1.0f, 0.0f};
        }
    }
    if (bestFace < 0)
        return std::nullopt;
    RetopoSurfaceHit out;
    out.hit = true;
    out.objectId = objectId_;
    out.worldPos = bestWorld;
    out.normal = bestNormal;
    out.hasNormal = true;
    out.distance = std::sqrt(bestDistSq);
    out.denseFace = bestFace;
    out.faceId = FaceIdAt(bestFace);
    return out;
}

RetopoMeshStamp RetopoMeshCache::QueryStamp(const std::string& primPath,
                                            ClayCommandContext* ctx) {
    RetopoMeshStamp stamp;
    const auto scene = GetRetopoHost().Scene();
    if (!scene.Available() || primPath.empty())
        return stamp;
    if (auto rev = scene.GetPrimRevision(ctx, primPath.c_str())) {
        stamp.topologyRevision = rev->meshTopology;
        stamp.positionRevision = rev->meshPositions;
        stamp.transformRevision = rev->worldTransform;
        stamp.primRevision = rev->identity;
    }
    return stamp;
}

std::shared_ptr<const RetopoMeshIndex> RetopoMeshCache::Acquire(
    const std::string& primPath,
    ClayCommandContext* ctx,
    bool evaluated,
    bool acquireBvh) {
    if (primPath.empty())
        return {};

    const auto scene = GetRetopoHost().Scene();
    const auto meshEdit = GetRetopoHost().MeshEdit();
    if (!scene.Available() || !meshEdit)
        return {};

    auto handleRes = scene.FindPrim(ctx, primPath.c_str());
    if (!handleRes) {
        entries_.erase(primPath);
        return {};
    }
    auto typeIdRes = scene.GetPrimTypeId(ctx, *handleRes);
    if (!typeIdRes || *typeIdRes != "mesh") {
        entries_.erase(primPath);
        return {};
    }

    const RetopoMeshStamp stamp = QueryStamp(primPath, ctx);
    auto worldRes = scene.GetWorldMatrix(ctx, primPath.c_str(), true);
    const Mat4 worldMat = worldRes ? *worldRes : Mat4::Identity();

    const auto it = entries_.find(primPath);
    if (it != entries_.end() && it->second.index &&
        it->second.evaluated == evaluated &&
        (!acquireBvh || it->second.hasBvh) &&
        it->second.index->Stamp() == stamp &&
        it->second.index->WorldTransform() == worldMat) {
        return it->second.index;
    }

    auto snapRes = meshEdit.ReadMeshTopology(primPath.c_str(), evaluated, ctx);
    if (!snapRes || snapRes->Empty()) {
        entries_.erase(primPath);
        return {};
    }
    const clay::ext::MeshIndexedSnapshot& snapshot = *snapRes;

    RetopoMeshStamp effectiveStamp = stamp;
    if (effectiveStamp.topologyRevision == 0u)
        effectiveStamp.topologyRevision = snapshot.topologyRevision;
    if (effectiveStamp.positionRevision == 0u)
        effectiveStamp.positionRevision = snapshot.positionRevision;

    clay::ext::SpatialBvh bvh;
    if (acquireBvh) {
        const auto spatial = GetRetopoHost().Spatial();
        if (spatial.Available()) {
            if (auto bvhRes = spatial.AcquireBvh(
                    ctx,
                    primPath.c_str(),
                    evaluated ? CLAY_SPATIAL_EVALUATED : CLAY_SPATIAL_REST,
                    false)) {
                bvh = std::move(*bvhRes);
            }
        }
    }

    auto index = std::make_shared<RetopoMeshIndex>();
    if (!index->Build(primPath, snapshot, worldMat, effectiveStamp, std::move(bvh))) {
        entries_.erase(primPath);
        return {};
    }

    Entry& entry = entries_[primPath];
    entry.index = index;
    entry.evaluated = evaluated;
    entry.hasBvh = acquireBvh;
    return index;
}

std::vector<std::shared_ptr<const RetopoMeshIndex>> RetopoMeshCache::CollectVisibleMeshes(
    ClayCommandContext* ctx,
    const std::vector<std::string>& allowedIds,
    const std::string& excludedId,
    bool evaluated,
    bool acquireBvh) {
    std::vector<std::shared_ptr<const RetopoMeshIndex>> result;
    const auto scene = GetRetopoHost().Scene();
    if (!scene.Available())
        return result;

    std::vector<std::string> candidatePaths;
    if (!allowedIds.empty()) {
        candidatePaths = allowedIds;
    } else if (auto listed = scene.ListPrimsOfType(ctx, "mesh")) {
        candidatePaths = std::move(*listed);
    }

    result.reserve(candidatePaths.size());
    for (const std::string& path : candidatePaths) {
        if (path.empty() || (!excludedId.empty() && path == excludedId))
            continue;
        if (!scene.IsVisibleInHierarchy(ctx, path.c_str()))
            continue;
        if (auto idx = Acquire(path, ctx, evaluated, acquireBvh))
            result.push_back(std::move(idx));
    }
    return result;
}

void RetopoMeshCache::Clear() {
    entries_.clear();
}

RetopoMeshCache& GetRetopoMeshCache() {
    static RetopoMeshCache cache;
    return cache;
}

namespace {

bool PointInTriangle2D(double px, double py,
                       double ax, double ay,
                       double bx, double by,
                       double cx, double cy) noexcept {
    const double c1 = (bx - ax) * (py - ay) - (by - ay) * (px - ax);
    const double c2 = (cx - bx) * (py - by) - (cy - by) * (px - bx);
    const double c3 = (ax - cx) * (py - cy) - (ay - cy) * (px - cx);
    return c1 >= -1.0e-12 && c2 >= -1.0e-12 && c3 >= -1.0e-12;
}

void TriangulatePolygonEarClip(std::span<const Vec3> verts,
                               const std::vector<int>& poly,
                               std::vector<std::array<int, 3>>& outTris) {
    outTris.clear();
    const size_t n = poly.size();
    if (n < 3u)
        return;
    for (int v : poly) {
        if (v < 0 || static_cast<size_t>(v) >= verts.size())
            return;
    }
    if (n == 3u) {
        outTris.push_back({poly[0], poly[1], poly[2]});
        return;
    }
    if (n == 4u) {
        const Vec3& p0 = verts[static_cast<size_t>(poly[0])];
        const Vec3& p1 = verts[static_cast<size_t>(poly[1])];
        const Vec3& p2 = verts[static_cast<size_t>(poly[2])];
        const Vec3& p3 = verts[static_cast<size_t>(poly[3])];
        const Vec3 n02a = (p1 - p0).Cross(p2 - p0);
        const Vec3 n02b = (p2 - p0).Cross(p3 - p0);
        const Vec3 n13a = (p2 - p1).Cross(p3 - p1);
        const Vec3 n13b = (p3 - p1).Cross(p0 - p1);
        const float minArea02 = std::min(n02a.LengthSq(), n02b.LengthSq());
        const float minArea13 = std::min(n13a.LengthSq(), n13b.LengthSq());
        const bool ok02 = n02a.Dot(n02b) >= 0.0f;
        const bool ok13 = n13a.Dot(n13b) >= 0.0f;
        if (ok13 && (!ok02 || minArea13 > minArea02)) {
            outTris.push_back({poly[1], poly[2], poly[3]});
            outTris.push_back({poly[1], poly[3], poly[0]});
        } else {
            outTris.push_back({poly[0], poly[1], poly[2]});
            outTris.push_back({poly[0], poly[2], poly[3]});
        }
        return;
    }

    // Newell normal for projection plane.
    Vec3 normal{};
    for (size_t i = 0; i < n; ++i) {
        const Vec3& a = verts[static_cast<size_t>(poly[i])];
        const Vec3& b = verts[static_cast<size_t>(poly[(i + 1u) % n])];
        normal.x += (a.y - b.y) * (a.z + b.z);
        normal.y += (a.z - b.z) * (a.x + b.x);
        normal.z += (a.x - b.x) * (a.y + b.y);
    }
    if (normal.LengthSq() <= 1.0e-18f) {
        for (size_t i = 1u; i + 1u < n; ++i)
            outTris.push_back({poly[0], poly[i], poly[i + 1u]});
        return;
    }
    normal = normal.Normalized();
    const Vec3 ref = std::fabs(normal.y) < 0.9f ? Vec3{0.0f, 1.0f, 0.0f} : Vec3{1.0f, 0.0f, 0.0f};
    const Vec3 uAxis = ref.Cross(normal).Normalized();
    const Vec3 vAxis = normal.Cross(uAxis).Normalized();
    const Vec3 origin = verts[static_cast<size_t>(poly[0])];

    struct Vert2D {
        int id;
        double x;
        double y;
    };
    std::vector<Vert2D> ring;
    ring.reserve(n);
    for (int v : poly) {
        const Vec3 d = verts[static_cast<size_t>(v)] - origin;
        ring.push_back({v, static_cast<double>(d.Dot(uAxis)), static_cast<double>(d.Dot(vAxis))});
    }

    double area2 = 0.0;
    for (size_t i = 0; i < ring.size(); ++i) {
        const auto& a = ring[i];
        const auto& b = ring[(i + 1u) % ring.size()];
        area2 += a.x * b.y - b.x * a.y;
    }
    const double windingSign = area2 >= 0.0 ? 1.0 : -1.0;

    while (ring.size() > 3u) {
        bool clipped = false;
        const size_t m = ring.size();
        for (size_t i = 0; i < m; ++i) {
            const auto& prev = ring[(i + m - 1u) % m];
            const auto& curr = ring[i];
            const auto& next = ring[(i + 1u) % m];
            const double ax = prev.x * windingSign, ay = prev.y;
            const double bx = curr.x * windingSign, by = curr.y;
            const double cx = next.x * windingSign, cy = next.y;
            const double cross = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
            if (cross <= 1.0e-12)
                continue;

            bool containsOther = false;
            for (size_t j = 0; j < m; ++j) {
                if (j == i || j == (i + m - 1u) % m || j == (i + 1u) % m)
                    continue;
                if (PointInTriangle2D(ring[j].x * windingSign, ring[j].y, ax, ay, bx, by, cx, cy)) {
                    containsOther = true;
                    break;
                }
            }
            if (containsOther)
                continue;

            outTris.push_back({prev.id, curr.id, next.id});
            ring.erase(ring.begin() + static_cast<std::ptrdiff_t>(i));
            clipped = true;
            break;
        }
        if (!clipped) {
            for (size_t i = 1u; i + 1u < ring.size(); ++i)
                outTris.push_back({ring[0].id, ring[i].id, ring[i + 1u].id});
            return;
        }
    }
    if (ring.size() == 3u)
        outTris.push_back({ring[0].id, ring[1].id, ring[2].id});
}

double PointBoxDistSq(const Vec3& p, const BoundingBox3& b) noexcept {
    double d2 = 0.0;
    for (int axis = 0; axis < 3; ++axis) {
        const double v = static_cast<double>(p[axis]);
        const double lo = static_cast<double>(b.min[axis]);
        const double hi = static_cast<double>(b.max[axis]);
        if (v < lo) {
            const double diff = lo - v;
            d2 += diff * diff;
        } else if (v > hi) {
            const double diff = v - hi;
            d2 += diff * diff;
        }
    }
    return d2;
}

void ClosestPointOnTriangleExact(const Vec3& p,
                                 const Vec3& a,
                                 const Vec3& b,
                                 const Vec3& c,
                                 Vec3& outPoint,
                                 Vec3& outBary,
                                 double& outDistSq) noexcept {
    const double abx = double(b.x) - a.x, aby = double(b.y) - a.y, abz = double(b.z) - a.z;
    const double acx = double(c.x) - a.x, acy = double(c.y) - a.y, acz = double(c.z) - a.z;
    const double apx = double(p.x) - a.x, apy = double(p.y) - a.y, apz = double(p.z) - a.z;
    const double d1 = abx * apx + aby * apy + abz * apz;
    const double d2 = acx * apx + acy * apy + acz * apz;
    double w0 = 0.0, w1 = 0.0, w2 = 0.0;
    if (d1 <= 0.0 && d2 <= 0.0) {
        w0 = 1.0;
    } else {
        const double bpx = double(p.x) - b.x, bpy = double(p.y) - b.y, bpz = double(p.z) - b.z;
        const double d3 = abx * bpx + aby * bpy + abz * bpz;
        const double d4 = acx * bpx + acy * bpy + acz * bpz;
        if (d3 >= 0.0 && d4 <= d3) {
            w1 = 1.0;
        } else {
            const double vc = d1 * d4 - d3 * d2;
            if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
                const double v = d1 / std::max(d1 - d3, 1.0e-30);
                w0 = 1.0 - v;
                w1 = v;
            } else {
                const double cpx = double(p.x) - c.x, cpy = double(p.y) - c.y, cpz = double(p.z) - c.z;
                const double d5 = abx * cpx + aby * cpy + abz * cpz;
                const double d6 = acx * cpx + acy * cpy + acz * cpz;
                if (d6 >= 0.0 && d5 <= d6) {
                    w2 = 1.0;
                } else {
                    const double vb = d5 * d2 - d1 * d6;
                    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
                        const double w = d2 / std::max(d2 - d6, 1.0e-30);
                        w0 = 1.0 - w;
                        w2 = w;
                    } else {
                        const double va = d3 * d6 - d5 * d4;
                        if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
                            const double w = (d4 - d3) / std::max((d4 - d3) + (d5 - d6), 1.0e-30);
                            w1 = 1.0 - w;
                            w2 = w;
                        } else {
                            const double denom = 1.0 / std::max(va + vb + vc, 1.0e-30);
                            w1 = vb * denom;
                            w2 = vc * denom;
                            w0 = 1.0 - w1 - w2;
                        }
                    }
                }
            }
        }
    }
    const double qx = a.x * w0 + b.x * w1 + c.x * w2;
    const double qy = a.y * w0 + b.y * w1 + c.y * w2;
    const double qz = a.z * w0 + b.z * w1 + c.z * w2;
    const double dx = qx - p.x, dy = qy - p.y, dz = qz - p.z;
    outPoint = {static_cast<float>(qx), static_cast<float>(qy), static_cast<float>(qz)};
    outBary = {static_cast<float>(w0), static_cast<float>(w1), static_cast<float>(w2)};
    outDistSq = dx * dx + dy * dy + dz * dz;
}

} // namespace

bool RetopoTriangleSurface::Build(std::span<const float> worldVerts,
                                  const std::vector<std::vector<int>>& polygons) {
    verts_.clear();
    triangles_.clear();
    triNormals_.clear();
    triBounds_.clear();
    triCentroids_.clear();
    triOrder_.clear();
    nodes_.clear();

    const size_t vCount = worldVerts.size() / 3u;
    if (vCount < 3u || polygons.empty())
        return false;

    verts_.resize(vCount);
    for (size_t i = 0; i < vCount; ++i) {
        verts_[i] = {worldVerts[i * 3u + 0u], worldVerts[i * 3u + 1u], worldVerts[i * 3u + 2u]};
        if (!IsFinite(verts_[i]))
            return false;
    }

    triangles_.reserve(polygons.size() * 2u);
    std::vector<std::array<int, 3>> faceTris;
    for (size_t fi = 0; fi < polygons.size(); ++fi) {
        TriangulatePolygonEarClip(verts_, polygons[fi], faceTris);
        for (const auto& t : faceTris) {
            const Vec3& a = verts_[static_cast<size_t>(t[0])];
            const Vec3& b = verts_[static_cast<size_t>(t[1])];
            const Vec3& c = verts_[static_cast<size_t>(t[2])];
            const Vec3 cross = (b - a).Cross(c - a);
            if (cross.LengthSq() <= 1.0e-18f)
                continue;
            triangles_.push_back({static_cast<int>(fi), t});
            triNormals_.push_back(cross.Normalized());
            BoundingBox3 box;
            box.Expand(a);
            box.Expand(b);
            box.Expand(c);
            triBounds_.push_back(box);
            triCentroids_.push_back((a + b + c) * (1.0f / 3.0f));
        }
    }

    if (triangles_.empty())
        return false;

    triOrder_.resize(triangles_.size());
    for (size_t i = 0; i < triangles_.size(); ++i)
        triOrder_[i] = static_cast<int>(i);
    nodes_.reserve(triangles_.size() * 2u);
    BuildNode(0, static_cast<int>(triangles_.size()));
    return true;
}

int RetopoTriangleSurface::BuildNode(int first, int count) {
    const int nodeIdx = static_cast<int>(nodes_.size());
    nodes_.push_back({});
    BoundingBox3 box;
    BoundingBox3 centroidBox;
    for (int i = 0; i < count; ++i) {
        const int ti = triOrder_[static_cast<size_t>(first + i)];
        box.Expand(triBounds_[static_cast<size_t>(ti)]);
        centroidBox.Expand(triCentroids_[static_cast<size_t>(ti)]);
    }
    nodes_[static_cast<size_t>(nodeIdx)].bounds = box;

    if (count <= 8) {
        nodes_[static_cast<size_t>(nodeIdx)].first = first;
        nodes_[static_cast<size_t>(nodeIdx)].count = count;
        return nodeIdx;
    }

    const Vec3 extent = centroidBox.Extent();
    int axis = 0;
    if (extent.y > extent.x && extent.y >= extent.z)
        axis = 1;
    else if (extent.z > extent.x && extent.z >= extent.y)
        axis = 2;

    const int mid = first + count / 2;
    std::nth_element(triOrder_.begin() + first,
                     triOrder_.begin() + mid,
                     triOrder_.begin() + first + count,
                     [&](int a, int b) {
                         return triCentroids_[static_cast<size_t>(a)][axis] <
                                triCentroids_[static_cast<size_t>(b)][axis];
                     });

    const int leftIdx = BuildNode(first, mid - first);
    const int rightIdx = BuildNode(mid, first + count - mid);
    nodes_[static_cast<size_t>(nodeIdx)].left = leftIdx;
    nodes_[static_cast<size_t>(nodeIdx)].right = rightIdx;
    return nodeIdx;
}

void RetopoTriangleSurface::QueryNode(int nodeIdx,
                                      const Vec3& query,
                                      double& bestDistSq,
                                      RetopoTriangleSurfacePoint& bestHit,
                                      bool& found) const {
    const BvhNode& node = nodes_[static_cast<size_t>(nodeIdx)];
    if (PointBoxDistSq(query, node.bounds) >= bestDistSq)
        return;

    if (node.left < 0 && node.right < 0) {
        for (int i = 0; i < node.count; ++i) {
            const int ti = triOrder_[static_cast<size_t>(node.first + i)];
            const RetopoSurfaceTriangle& st = triangles_[static_cast<size_t>(ti)];
            Vec3 pt{}, bary{};
            double d2 = 0.0;
            ClosestPointOnTriangleExact(query,
                                        verts_[static_cast<size_t>(st.triangle[0])],
                                        verts_[static_cast<size_t>(st.triangle[1])],
                                        verts_[static_cast<size_t>(st.triangle[2])],
                                        pt, bary, d2);
            if (d2 < bestDistSq) {
                bestDistSq = d2;
                bestHit.point = pt;
                bestHit.barycentric = bary;
                bestHit.normal = triNormals_[static_cast<size_t>(ti)];
                bestHit.distance = static_cast<float>(std::sqrt(d2));
                bestHit.triangleIndex = ti;
                bestHit.faceIndex = st.faceIndex;
                bestHit.triangle = st.triangle;
                found = true;
            }
        }
        return;
    }

    const double dLeft = node.left >= 0 ? PointBoxDistSq(query, nodes_[static_cast<size_t>(node.left)].bounds)
                                        : std::numeric_limits<double>::infinity();
    const double dRight = node.right >= 0 ? PointBoxDistSq(query, nodes_[static_cast<size_t>(node.right)].bounds)
                                          : std::numeric_limits<double>::infinity();
    if (dLeft <= dRight) {
        if (node.left >= 0 && dLeft < bestDistSq)
            QueryNode(node.left, query, bestDistSq, bestHit, found);
        if (node.right >= 0 && dRight < bestDistSq)
            QueryNode(node.right, query, bestDistSq, bestHit, found);
    } else {
        if (node.right >= 0 && dRight < bestDistSq)
            QueryNode(node.right, query, bestDistSq, bestHit, found);
        if (node.left >= 0 && dLeft < bestDistSq)
            QueryNode(node.left, query, bestDistSq, bestHit, found);
    }
}

std::optional<RetopoTriangleSurfacePoint> RetopoTriangleSurface::FindClosestPoint(Vec3 query) const {
    if (nodes_.empty() || !IsFinite(query))
        return std::nullopt;
    double bestDistSq = std::numeric_limits<double>::infinity();
    RetopoTriangleSurfacePoint bestHit;
    bool found = false;
    QueryNode(0, query, bestDistSq, bestHit, found);
    if (!found)
        return std::nullopt;
    return bestHit;
}

} // namespace clay::retopo
