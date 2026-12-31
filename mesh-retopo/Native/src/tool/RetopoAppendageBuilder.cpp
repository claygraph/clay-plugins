#include "tool/RetopoAppendageBuilder.h"

#include "RetopoMeshIndex.h"
#include "tool/RetopoConstants.h"
#include "tool/RetopoGeometry.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <span>
#include <unordered_map>
#include <unordered_set>

namespace clay::retopo {
namespace {

constexpr float kAppendageEpsilon = 1.0e-5f;

bool ReadDensePos(std::span<const float> positions, int denseVert, Vec3& out) {
    if (denseVert < 0)
        return false;
    const size_t offset = static_cast<size_t>(denseVert) * 3u;
    if (offset + 2u >= positions.size())
        return false;
    out = {positions[offset], positions[offset + 1u], positions[offset + 2u]};
    return IsFinite(out);
}

Vec3 FaceLocalNormal(const RetopoMeshIndex& index, int denseFace, std::span<const float> positions) {
    if (const std::optional<Vec3> n = index.FaceNormalDense(denseFace)) {
        if (n->LengthSq() > 1.0e-12f)
            return n->Normalized();
    }
    const std::span<const int> face = index.FaceVerticesDense(denseFace);
    if (face.size() < 3u)
        return {0.0f, 1.0f, 0.0f};
    Vec3 a;
    if (!ReadDensePos(positions, face[0], a))
        return {0.0f, 1.0f, 0.0f};
    for (size_t i = 1u; i + 1u < face.size(); ++i) {
        Vec3 b;
        Vec3 c;
        if (!ReadDensePos(positions, face[i], b) || !ReadDensePos(positions, face[i + 1u], c))
            continue;
        Vec3 n = (b - a).Cross(c - a);
        if (n.LengthSq() > 1.0e-12f)
            return n.Normalized();
    }
    return {0.0f, 1.0f, 0.0f};
}

Vec3 FaceLocalCenter(const RetopoMeshIndex& index, int denseFace, std::span<const float> positions) {
    const std::span<const Vec3> centers = index.FaceCenters();
    if (denseFace >= 0 && static_cast<size_t>(denseFace) < centers.size())
        return centers[static_cast<size_t>(denseFace)];
    const std::span<const int> face = index.FaceVerticesDense(denseFace);
    if (face.empty())
        return {};
    Vec3 sum{};
    int  count = 0;
    for (int v : face) {
        Vec3 p;
        if (ReadDensePos(positions, v, p)) {
            sum += p;
            ++count;
        }
    }
    return count > 0 ? sum * (1.0f / static_cast<float>(count)) : Vec3{};
}

int FindClosestLocalFace(const RetopoMeshIndex& index, std::span<const float> positions, Vec3 localPoint,
                         Vec3 localNormal, bool hasNormal, int hintFace) {
    const int faceCount = static_cast<int>(index.FaceCount());
    if (faceCount <= 0)
        return -1;

    auto scoreFace = [&](int denseFace) -> float {
        if (denseFace < 0 || denseFace >= faceCount)
            return std::numeric_limits<float>::max();
        if (hasNormal) {
            const Vec3 fn = FaceLocalNormal(index, denseFace, positions);
            if (fn.Dot(localNormal) < -0.25f)
                return std::numeric_limits<float>::max();
        }
        return DistanceSq(FaceLocalCenter(index, denseFace, positions), localPoint);
    };

    // Fast local BFS from hintFace first so closely adjacent fingers never hijack the seed.
    if (hintFace >= 0 && hintFace < faceCount) {
        std::vector<int>        frontier{hintFace};
        std::unordered_set<int> visited{hintFace};
        int                     bestFace = hintFace;
        float                   bestDist = scoreFace(hintFace);
        for (int ring = 0; ring < 5 && !frontier.empty(); ++ring) {
            std::vector<int> next;
            for (int f : frontier) {
                for (int nb : index.AdjacentFacesDense(f)) {
                    if (!visited.insert(nb).second)
                        continue;
                    const float d = scoreFace(nb);
                    if (d < bestDist) {
                        bestDist = d;
                        bestFace = nb;
                    }
                    next.push_back(nb);
                }
            }
            frontier = std::move(next);
        }
        if (bestDist < std::numeric_limits<float>::max() * 0.5f) {
            const float reach = std::max(index.MaxFaceReach() * 3.0f, 1.0e-3f);
            if (bestDist <= reach * reach * 4.0f)
                return bestFace;
        }
    }

    int   bestFace = -1;
    float bestDist = std::numeric_limits<float>::max();
    for (int f = 0; f < faceCount; ++f) {
        const float d = scoreFace(f);
        if (d < bestDist) {
            bestDist = d;
            bestFace = f;
        }
    }
    if (bestFace < 0 && hasNormal) {
        for (int f = 0; f < faceCount; ++f) {
            const float d = DistanceSq(FaceLocalCenter(index, f, positions), localPoint);
            if (d < bestDist) {
                bestDist = d;
                bestFace = f;
            }
        }
    }
    return bestFace;
}

struct FacePlaneCrossing {
    int   vertA = -1;
    int   vertB = -1;
    Vec3  localPoint{};
    float t = 0.0f;
};

// Classify vertices strictly with symbolic perturbation (d >= 0 vs d < 0) so
// exact vertex plane hits never stall or bifurcate a manifold walk.
void CollectFacePlaneCrossings(const RetopoMeshIndex& index, int denseFace, std::span<const float> positions,
                               Vec3 planeOrigin, Vec3 planeNormal, std::vector<FacePlaneCrossing>& out) {
    out.clear();
    const std::span<const int> verts = index.FaceVerticesDense(denseFace);
    const size_t               n     = verts.size();
    if (n < 3u)
        return;

    std::vector<Vec3>  pts(n);
    std::vector<float> dists(n);
    for (size_t i = 0; i < n; ++i) {
        if (!ReadDensePos(positions, verts[i], pts[i]))
            return;
        dists[i] = (pts[i] - planeOrigin).Dot(planeNormal);
    }

    for (size_t i = 0; i < n; ++i) {
        const size_t next = (i + 1u) % n;
        const bool   posA = dists[i] >= 0.0f;
        const bool   posB = dists[next] >= 0.0f;
        if (posA == posB)
            continue;
        const float denom = dists[i] - dists[next];
        const float t     = std::fabs(denom) > 1.0e-12f ? std::clamp(dists[i] / denom, 0.0f, 1.0f) : 0.0f;
        out.push_back({verts[i], verts[next], Lerp(pts[i], pts[next], t), t});
    }
}

bool FaceContainsUndirectedEdge(const RetopoMeshIndex& index, int denseFace, int a, int b) {
    const std::span<const int> verts = index.FaceVerticesDense(denseFace);
    const size_t               n     = verts.size();
    for (size_t i = 0; i < n; ++i) {
        const int u = verts[i];
        const int v = verts[(i + 1u) % n];
        if ((u == a && v == b) || (u == b && v == a))
            return true;
    }
    return false;
}

int NeighborAcrossEdge(const RetopoMeshIndex& index, int denseFace, int a, int b) {
    for (int nb : index.AdjacentFacesDense(denseFace)) {
        if (nb != denseFace && FaceContainsUndirectedEdge(index, nb, a, b))
            return nb;
    }
    return -1;
}

struct WalkedRing {
    RetopoAppendageRing ring;
    int                 seedFace = -1;
    bool                closed   = false;
};

std::optional<WalkedRing> WalkManifoldSliceRing(const RetopoMeshIndex& index, std::span<const float> positions,
                                                const Mat4& localToWorld, const Mat4& worldToLocal,
                                                const Mat4& normalMatrix, const std::string& objectId, int seedFace,
                                                Vec3 worldOrigin, Vec3 worldPlaneNormal, float maxWalkRadiusLocal,
                                                float spineT) {
    if (seedFace < 0 || seedFace >= static_cast<int>(index.FaceCount()) || worldPlaneNormal.LengthSq() <= 1.0e-12f)
        return std::nullopt;

    const Vec3 localOrigin = worldToLocal.TransformPoint(worldOrigin);
    // Transform world plane normal into local space via transpose of localToWorld's linear 3x3:
    // since plane equation is (M * p_local - p_world) . n_world = 0,
    // n_local = M^T * n_world preserves exact orthogonality under non-uniform scale.
    const Vec3 axisX = localToWorld.TransformVector({1.0f, 0.0f, 0.0f});
    const Vec3 axisY = localToWorld.TransformVector({0.0f, 1.0f, 0.0f});
    const Vec3 axisZ = localToWorld.TransformVector({0.0f, 0.0f, 1.0f});
    Vec3       localNormal{axisX.Dot(worldPlaneNormal), axisY.Dot(worldPlaneNormal), axisZ.Dot(worldPlaneNormal)};
    if (localNormal.LengthSq() <= 1.0e-12f)
        return std::nullopt;
    localNormal = localNormal.Normalized();

    std::vector<FacePlaneCrossing> crossings;
    int                            startFace = seedFace;
    CollectFacePlaneCrossings(index, startFace, positions, localOrigin, localNormal, crossings);
    if (crossings.size() < 2u) {
        // Search up to 3 rings around seedFace for the nearest crossed face.
        std::vector<int>        frontier{seedFace};
        std::unordered_set<int> visited{seedFace};
        int                     bestFace = -1;
        float                   bestDist = std::numeric_limits<float>::max();
        for (int ring = 0; ring < 3 && !frontier.empty() && bestFace < 0; ++ring) {
            std::vector<int> next;
            for (int f : frontier) {
                for (int nb : index.AdjacentFacesDense(f)) {
                    if (!visited.insert(nb).second)
                        continue;
                    CollectFacePlaneCrossings(index, nb, positions, localOrigin, localNormal, crossings);
                    if (crossings.size() >= 2u) {
                        const float d = DistanceSq(FaceLocalCenter(index, nb, positions), localOrigin);
                        if (d < bestDist) {
                            bestDist = d;
                            bestFace = nb;
                        }
                    }
                    next.push_back(nb);
                }
            }
            frontier = std::move(next);
        }
        if (bestFace < 0)
            return std::nullopt;
        startFace = bestFace;
        CollectFacePlaneCrossings(index, startFace, positions, localOrigin, localNormal, crossings);
        if (crossings.size() < 2u)
            return std::nullopt;
    }

    const float maxRadSq =
        maxWalkRadiusLocal > 0.0f ? (maxWalkRadiusLocal * maxWalkRadiusLocal) : std::numeric_limits<float>::max();

    struct RawStep {
        Vec3 localPos;
        int  denseFace = -1;
    };
    std::vector<RawStep> steps;
    steps.reserve(128u);

    const FacePlaneCrossing entryStart = crossings[0];
    FacePlaneCrossing       exitEdge   = crossings[1];
    steps.push_back({entryStart.localPoint, startFace});
    steps.push_back({exitEdge.localPoint, startFace});

    int                 currFace = startFace;
    int                 edgeA    = exitEdge.vertA;
    int                 edgeB    = exitEdge.vertB;
    Vec3                entryPos = exitEdge.localPoint;
    bool                closed   = false;
    constexpr int       kMaxWalkSteps = 4096;
    std::unordered_set<int> visitedFaces;
    visitedFaces.reserve(128u);

    for (int iter = 0; iter < kMaxWalkSteps; ++iter) {
        const int nextFace = NeighborAcrossEdge(index, currFace, edgeA, edgeB);
        if (nextFace < 0)
            break;
        if (nextFace == startFace) {
            closed = true;
            break;
        }
        if (!visitedFaces.insert(nextFace).second)
            break;

        CollectFacePlaneCrossings(index, nextFace, positions, localOrigin, localNormal, crossings);
        if (crossings.size() < 2u)
            break;

        int   bestIdx  = -1;
        float bestDist = std::numeric_limits<float>::max();
        for (size_t i = 0; i < crossings.size(); ++i) {
            const bool sameEdge = (crossings[i].vertA == edgeA && crossings[i].vertB == edgeB) ||
                                  (crossings[i].vertA == edgeB && crossings[i].vertB == edgeA);
            if (sameEdge)
                continue;
            const float d = DistanceSq(crossings[i].localPoint, entryPos);
            if (d < bestDist) {
                bestDist = d;
                bestIdx  = static_cast<int>(i);
            }
        }
        if (bestIdx < 0)
            break;

        const FacePlaneCrossing& nextExit = crossings[static_cast<size_t>(bestIdx)];
        if (DistanceSq(nextExit.localPoint, localOrigin) > maxRadSq)
            return std::nullopt;

        steps.push_back({nextExit.localPoint, nextFace});
        currFace = nextFace;
        edgeA    = nextExit.vertA;
        edgeB    = nextExit.vertB;
        entryPos = nextExit.localPoint;
    }

    if (!closed || steps.size() < 3u)
        return std::nullopt;

    std::vector<SurfacePoint> ringPts;
    ringPts.reserve(steps.size());
    for (const RawStep& step : steps) {
        const Vec3 worldPos = localToWorld.TransformPoint(step.localPos);
        if (!IsFinite(worldPos))
            continue;
        if (!ringPts.empty() && DistanceSq(ringPts.back().world, worldPos) <= 1.0e-10f)
            continue;
        SurfacePoint sp;
        sp.world       = worldPos;
        const Vec3 fn  = FaceLocalNormal(index, step.denseFace, positions);
        Vec3       wn  = normalMatrix.TransformVector(fn);
        if (wn.LengthSq() > 1.0e-12f) {
            sp.normal    = wn.Normalized();
            sp.hasNormal = true;
        }
        sp.objectId = objectId;
        sp.faceId   = index.FaceIdAt(step.denseFace);
        ringPts.push_back(std::move(sp));
    }
    while (ringPts.size() > 2u && DistanceSq(ringPts.front().world, ringPts.back().world) <= 1.0e-10f)
        ringPts.pop_back();
    if (ringPts.size() < 3u)
        return std::nullopt;

    float perimeter = 0.0f;
    Vec3  weightedSum{};
    for (size_t i = 0; i < ringPts.size(); ++i) {
        const Vec3& a   = ringPts[i].world;
        const Vec3& b   = ringPts[(i + 1u) % ringPts.size()].world;
        const float len = Distance(a, b);
        perimeter += len;
        weightedSum += (a + b) * (0.5f * len);
    }
    if (perimeter <= kAppendageEpsilon)
        return std::nullopt;
    const Vec3 centroid = weightedSum * (1.0f / perimeter);

    const Vec3 unitPlaneNormal = worldPlaneNormal.Normalized();
    double     signedArea      = 0.0;
    for (size_t i = 0; i < ringPts.size(); ++i) {
        const Vec3 a = ringPts[i].world - centroid;
        const Vec3 b = ringPts[(i + 1u) % ringPts.size()].world - centroid;
        signedArea += static_cast<double>(a.Cross(b).Dot(unitPlaneNormal));
    }
    if (signedArea < 0.0)
        std::reverse(ringPts.begin(), ringPts.end());

    size_t bestStart = 0;
    float  bestDist  = std::numeric_limits<float>::max();
    for (size_t i = 0; i < ringPts.size(); ++i) {
        const float d = DistanceSq(ringPts[i].world, worldOrigin);
        if (d < bestDist) {
            bestDist  = d;
            bestStart = i;
        }
    }
    if (bestStart > 0)
        std::rotate(ringPts.begin(), ringPts.begin() + static_cast<ptrdiff_t>(bestStart), ringPts.end());

    WalkedRing out;
    out.seedFace             = startFace;
    out.closed               = true;
    out.ring.points          = std::move(ringPts);
    out.ring.centroid        = centroid;
    out.ring.planeNormal     = unitPlaneNormal;
    out.ring.perimeter       = perimeter;
    out.ring.effectiveRadius = perimeter / (2.0f * kPi);
    out.ring.spineT          = spineT;
    return out;
}

std::vector<SurfacePoint> ResampleSpineStroke(std::span<const SurfacePoint> raw, int targetCount) {
    if (raw.size() < 2u || targetCount < 2)
        return {};
    std::vector<float> cum(raw.size(), 0.0f);
    for (size_t i = 1u; i < raw.size(); ++i)
        cum[i] = cum[i - 1u] + Distance(raw[i - 1u].world, raw[i].world);
    const float total = cum.back();
    if (total <= kAppendageEpsilon)
        return {};

    std::vector<SurfacePoint> out;
    out.reserve(static_cast<size_t>(targetCount));
    size_t cursor = 0;
    for (int k = 0; k < targetCount; ++k) {
        const float target = total * (static_cast<float>(k) / static_cast<float>(targetCount - 1));
        while (cursor + 2u < raw.size() && cum[cursor + 1u] < target)
            ++cursor;
        const float span = cum[cursor + 1u] - cum[cursor];
        const float frac = span > 1.0e-7f ? std::clamp((target - cum[cursor]) / span, 0.0f, 1.0f) : 0.0f;
        SurfacePoint sp  = frac < 0.5f ? raw[cursor] : raw[cursor + 1u];
        sp.world         = Lerp(raw[cursor].world, raw[cursor + 1u].world, frac);
        if (raw[cursor].hasNormal && raw[cursor + 1u].hasNormal) {
            Vec3 n = Lerp(raw[cursor].normal, raw[cursor + 1u].normal, frac);
            if (n.LengthSq() > 1.0e-12f) {
                sp.normal    = n.Normalized();
                sp.hasNormal = true;
            }
        }
        out.push_back(std::move(sp));
    }
    return out;
}

Vec3 SpineTangentAt(const std::vector<SurfacePoint>& pts, size_t i) {
    const size_t n = pts.size();
    if (n < 2u)
        return {0.0f, 1.0f, 0.0f};
    const size_t prev = i > 0 ? i - 1u : 0u;
    const size_t next = i + 1u < n ? i + 1u : n - 1u;
    Vec3         t    = pts[next].world - pts[prev].world;
    if (t.LengthSq() <= 1.0e-12f && i + 1u < n)
        t = pts[i + 1u].world - pts[i].world;
    if (t.LengthSq() <= 1.0e-12f && i > 0)
        t = pts[i].world - pts[i - 1u].world;
    return t.LengthSq() > 1.0e-12f ? t.Normalized() : Vec3{0.0f, 1.0f, 0.0f};
}

bool RingsAreContinuous(const RetopoAppendageRing& a, const RetopoAppendageRing& b, float spineStep,
                        float bifurcationRatio) {
    const float minP = std::max(std::min(a.perimeter, b.perimeter), 1.0e-5f);
    const float maxP = std::max(a.perimeter, b.perimeter);
    if (maxP / minP > bifurcationRatio)
        return false;
    const float maxR = std::max(a.effectiveRadius, b.effectiveRadius);
    if (Distance(a.centroid, b.centroid) > 2.2f * maxR + 2.5f * spineStep)
        return false;
    if (a.planeNormal.Dot(b.planeNormal) < 0.2f)
        return false;
    return true;
}

bool RingsCrossOrOverlap(const RetopoAppendageRing& a, const RetopoAppendageRing& b) {
    bool hasPos = false;
    bool hasNeg = false;
    const float eps = std::max(std::min(a.effectiveRadius, b.effectiveRadius) * 0.04f, 1.0e-4f);
    for (const SurfacePoint& p : b.points) {
        const float d = (p.world - a.centroid).Dot(a.planeNormal);
        if (d > eps)
            hasPos = true;
        else if (d < -eps)
            hasNeg = true;
        if (hasPos && hasNeg)
            return true;
    }
    return false;
}

} // namespace

RetopoAppendageResult BuildRetopoAppendageRings(std::span<const SurfacePoint> spineStroke,
                                                const RetopoAppendageOptions& options,
                                                ClayCommandContext*           cmdCtx) {
    RetopoAppendageResult result;
    if (spineStroke.size() < 2u) {
        result.status = "Draw a longer spine stroke along an appendage.";
        return result;
    }

    std::unordered_map<std::string, int> objectCounts;
    for (const SurfacePoint& p : spineStroke) {
        if (!p.objectId.empty() && p.objectId != options.excludedObjectId)
            ++objectCounts[p.objectId];
    }
    std::string targetObjectId;
    int         bestCount = 0;
    for (const auto& [id, count] : objectCounts) {
        if (count > bestCount) {
            bestCount      = count;
            targetObjectId = id;
        }
    }
    if (targetObjectId.empty()) {
        result.status = "Spine stroke must lie on a reference mesh.";
        return result;
    }

    std::shared_ptr<const RetopoMeshIndex> index =
        GetRetopoMeshCache().Acquire(targetObjectId, cmdCtx, true, false);
    if (!index || !index->IsValid()) {
        result.status = "Reference mesh for spine stroke is unavailable.";
        return result;
    }
    if (index->FaceCount() == 0u || index->VertexCount() == 0u) {
        result.status = "Reference mesh has no indexed surface faces.";
        return result;
    }

    const std::span<const float> positions = index->Positions();
    if (positions.size() < index->VertexCount() * 3u) {
        result.status = "Reference mesh vertex buffer is incomplete.";
        return result;
    }

    const Mat4 localToWorld = index->WorldTransform();
    const Mat4 worldToLocal = index->InverseWorldTransform();
    const Mat4 normalMatrix = index->NormalMatrix();

    std::vector<SurfacePoint> filtered;
    filtered.reserve(spineStroke.size());
    for (const SurfacePoint& p : spineStroke) {
        if (p.objectId == targetObjectId && IsFinite(p.world))
            filtered.push_back(p);
    }
    if (filtered.size() < 2u) {
        result.status = "Spine stroke needs at least two surface points.";
        return result;
    }

    float strokeLength = 0.0f;
    for (size_t i = 1u; i < filtered.size(); ++i)
        strokeLength += Distance(filtered[i - 1u].world, filtered[i].world);
    if (strokeLength <= kAppendageEpsilon) {
        result.status = "Spine stroke is too short to extract appendage rings.";
        return result;
    }

    const BoundingBox3 worldBounds = index->WorldBounds();
    const float        meshDiag    = worldBounds.IsValid() ? std::max(worldBounds.Extent().Length(), 1.0e-3f) : 1.0f;
    const Vec3  unitScaleX      = worldToLocal.TransformVector({1.0f, 0.0f, 0.0f});
    const Vec3  unitScaleY      = worldToLocal.TransformVector({0.0f, 1.0f, 0.0f});
    const Vec3  unitScaleZ      = worldToLocal.TransformVector({0.0f, 0.0f, 1.0f});
    const float worldToLocalMag = std::max({unitScaleX.Length(), unitScaleY.Length(), unitScaleZ.Length(), 1.0e-5f});
    const float maxWalkRadiusLocal = std::min(meshDiag * 0.45f, std::max(strokeLength * 2.5f, meshDiag * 0.18f)) *
                                     worldToLocalMag;

    // Pass 1: Dense probe along the spine stroke.
    const int probeCount = std::clamp(static_cast<int>(std::round(strokeLength /
                                       std::max(options.meshSettings.edgeLength * 0.45f, strokeLength / 32.0f))),
                                      10, 40);
    const std::vector<SurfacePoint> probes = ResampleSpineStroke(filtered, probeCount);
    if (probes.size() < 2u)
        return result;
    const float probeStep = strokeLength / static_cast<float>(probes.size() - 1u);

    auto probeSliceAt = [&](const SurfacePoint& sp, Vec3 planeNormal, float spineT, int& hintFace,
                            float radiusCapLocal) -> std::optional<WalkedRing> {
        int seedFace = -1;
        if (sp.faceId.IsValid()) {
            if (const std::optional<int> dense = index->DenseFace(sp.faceId))
                seedFace = *dense;
        }
        if (seedFace < 0) {
            const Vec3 localPos = worldToLocal.TransformPoint(sp.world);
            Vec3       localNrm = sp.hasNormal ? worldToLocal.TransformVector(sp.normal) : Vec3{};
            const bool hasNrm   = sp.hasNormal && localNrm.LengthSq() > 1.0e-12f;
            if (hasNrm)
                localNrm = localNrm.Normalized();
            seedFace = FindClosestLocalFace(*index, positions, localPos, localNrm, hasNrm, hintFace);
        }
        if (seedFace < 0)
            return std::nullopt;
        auto walked = WalkManifoldSliceRing(*index, positions, localToWorld, worldToLocal, normalMatrix,
                                            targetObjectId, seedFace, sp.world, planeNormal, radiusCapLocal, spineT);
        if (walked)
            hintFace = walked->seedFace;
        else
            hintFace = seedFace;
        return walked;
    };

    std::vector<std::optional<WalkedRing>> pass1(probes.size());
    int                                    hintFace = -1;
    for (size_t i = 0; i < probes.size(); ++i) {
        const Vec3  tan = SpineTangentAt(probes, i);
        const float t   = static_cast<float>(i) / static_cast<float>(probes.size() - 1u);
        pass1[i]        = probeSliceAt(probes[i], tan, t, hintFace, maxWalkRadiusLocal);
    }

    struct Run {
        size_t start        = 0;
        size_t end          = 0;
        float  medianRadius = 0.0f;
        size_t count() const { return end - start + 1u; }
    };
    std::vector<Run> runs;
    size_t           cursor = 0;
    while (cursor < probes.size()) {
        if (!pass1[cursor]) {
            ++cursor;
            continue;
        }
        size_t end = cursor;
        while (end + 1u < probes.size() && pass1[end + 1u] &&
               RingsAreContinuous(pass1[end]->ring, pass1[end + 1u]->ring, probeStep, options.bifurcationRatio)) {
            ++end;
        }
        std::vector<float> radii;
        radii.reserve(end - cursor + 1u);
        for (size_t k = cursor; k <= end; ++k)
            radii.push_back(pass1[k]->ring.effectiveRadius);
        std::sort(radii.begin(), radii.end());
        runs.push_back({cursor, end, radii[radii.size() / 2u]});
        cursor = end + 1u;
    }

    if (runs.empty()) {
        result.status = "Could not find closed cross-section rings along the spine stroke.";
        return result;
    }

    Run bestRun = runs.front();
    for (const Run& r : runs) {
        if (r.count() > bestRun.count() + 1u ||
            (r.count() + 1u >= bestRun.count() && r.count() >= bestRun.count() && r.medianRadius < bestRun.medianRadius)) {
            bestRun = r;
        }
    }

    struct Station {
        SurfacePoint probe;
        WalkedRing   walked;
    };
    std::vector<Station> stations;
    stations.reserve(bestRun.count() + 2u);
    for (size_t k = bestRun.start; k <= bestRun.end; ++k)
        stations.push_back({probes[k], *pass1[k]});

    auto refineBoundary = [&](const SurfacePoint& goodProbe, const WalkedRing& goodRing, const SurfacePoint& badProbe,
                              float goodT, float badT) -> std::optional<Station> {
        SurfacePoint loP    = goodProbe;
        SurfacePoint hiP    = badProbe;
        float        loT    = goodT;
        float        hiT    = badT;
        std::optional<Station> best;
        int          localHint = goodRing.seedFace;
        const float  cap       = goodRing.ring.effectiveRadius * options.bifurcationRatio * 2.2f * worldToLocalMag;
        for (int step = 0; step < 4; ++step) {
            SurfacePoint midP = loP;
            midP.world        = Lerp(loP.world, hiP.world, 0.5f);
            midP.faceId       = {};
            if (loP.hasNormal && hiP.hasNormal) {
                Vec3 n = Lerp(loP.normal, hiP.normal, 0.5f);
                if (n.LengthSq() > 1.0e-12f) {
                    midP.normal    = n.Normalized();
                    midP.hasNormal = true;
                }
            }
            const float midT = 0.5f * (loT + hiT);
            auto        cand = probeSliceAt(midP, goodRing.ring.planeNormal, midT, localHint, cap);
            if (cand && RingsAreContinuous(goodRing.ring, cand->ring, probeStep, options.bifurcationRatio)) {
                best = Station{midP, *cand};
                loP  = midP;
                loT  = midT;
            } else {
                hiP = midP;
                hiT = midT;
            }
        }
        return best;
    };

    if (bestRun.start > 0u) {
        const bool jumped = pass1[bestRun.start - 1u].has_value();
        result.truncatedAtStart = jumped;
        if (auto refined = refineBoundary(probes[bestRun.start], *pass1[bestRun.start], probes[bestRun.start - 1u],
                                          pass1[bestRun.start]->ring.spineT,
                                          static_cast<float>(bestRun.start - 1u) / static_cast<float>(probes.size() - 1u))) {
            stations.insert(stations.begin(), std::move(*refined));
        }
    }
    if (bestRun.end + 1u < probes.size()) {
        const bool jumped = pass1[bestRun.end + 1u].has_value();
        result.truncatedAtEnd = jumped;
        if (auto refined = refineBoundary(probes[bestRun.end], *pass1[bestRun.end], probes[bestRun.end + 1u],
                                          pass1[bestRun.end]->ring.spineT,
                                          static_cast<float>(bestRun.end + 1u) / static_cast<float>(probes.size() - 1u))) {
            stations.push_back(std::move(*refined));
        }
    }

    if (stations.empty())
        return result;

    // Pass 2: Smooth medial centerline & re-slice orthogonal to the true centerline tangent.
    std::vector<Vec3> center(stations.size());
    for (size_t i = 0; i < stations.size(); ++i)
        center[i] = stations[i].walked.ring.centroid;

    if (center.size() >= 3u) {
        for (int pass = 0; pass < 4; ++pass) {
            std::vector<Vec3> next = center;
            for (size_t i = 1u; i + 1u < center.size(); ++i)
                next[i] = center[i - 1u] * 0.25f + center[i] * 0.5f + center[i + 1u] * 0.25f;
            center = std::move(next);
        }
    }
    result.centerline = center;

    if (stations.size() >= 2u) {
        for (size_t i = 0; i < stations.size(); ++i) {
            const size_t prev = i > 0 ? i - 1u : 0u;
            const size_t next = i + 1u < stations.size() ? i + 1u : stations.size() - 1u;
            Vec3         axis = center[next] - center[prev];
            if (axis.LengthSq() <= 1.0e-12f)
                continue;
            axis = axis.Normalized();
            int         localHint = stations[i].walked.seedFace;
            const float localCap =
                std::max(stations[i].walked.ring.effectiveRadius * options.bifurcationRatio * 2.2f, 1.0e-3f) *
                worldToLocalMag;
            if (auto resliced = probeSliceAt(stations[i].probe, axis, stations[i].walked.ring.spineT, localHint,
                                             localCap)) {
                if (RingsAreContinuous(stations[i].walked.ring, resliced->ring, probeStep, options.bifurcationRatio)) {
                    stations[i].walked = std::move(*resliced);
                }
            }
        }
        for (size_t i = 0; i < stations.size(); ++i)
            result.centerline[i] = stations[i].walked.ring.centroid;
    }

    if (stations.size() == 1u) {
        result.rings.push_back(std::move(stations.front().walked.ring));
        return result;
    }

    // Curvature-adaptive structural ring selection along the medial centerline.
    const size_t       m = stations.size();
    std::vector<float> sArc(m, 0.0f);
    std::vector<float> rad(m, 0.0f);
    for (size_t i = 0; i < m; ++i) {
        rad[i] = std::max(stations[i].walked.ring.effectiveRadius, 1.0e-5f);
        if (i > 0u)
            sArc[i] = sArc[i - 1u] + Distance(stations[i - 1u].walked.ring.centroid, stations[i].walked.ring.centroid);
    }
    const float totalAxisLen = sArc.back();
    if (totalAxisLen <= kAppendageEpsilon) {
        result.rings.push_back(std::move(stations.front().walked.ring));
        return result;
    }

    if (m >= 3u) {
        for (int pass = 0; pass < 3; ++pass) {
            std::vector<float> smoothRad = rad;
            for (size_t i = 1u; i + 1u < m; ++i)
                smoothRad[i] = 0.25f * rad[i - 1u] + 0.5f * rad[i] + 0.25f * rad[i + 1u];
            rad = std::move(smoothRad);
        }
    }

    std::vector<double> kAxial(m, 0.0);
    for (size_t i = 1u; i + 1u < m; ++i) {
        const Vec3   d0   = stations[i].walked.ring.centroid - stations[i - 1u].walked.ring.centroid;
        const Vec3   d1   = stations[i + 1u].walked.ring.centroid - stations[i].walked.ring.centroid;
        const double l0   = static_cast<double>(d0.Length());
        const double l1   = static_cast<double>(d1.Length());
        const double ds   = 0.5 * (l0 + l1);
        double       kBnd = 0.0;
        if (l0 > 1.0e-6 && l1 > 1.0e-6 && ds > 1.0e-6) {
            const double dot = std::clamp(static_cast<double>(d0.Dot(d1)) / (l0 * l1), -1.0, 1.0);
            kBnd             = std::acos(dot) / ds;
        }
        double kProf = 0.0;
        if (l0 > 1.0e-6 && l1 > 1.0e-6 && ds > 1.0e-6) {
            const double slope0 = std::atan2(static_cast<double>(rad[i] - rad[i - 1u]), l0);
            const double slope1 = std::atan2(static_cast<double>(rad[i + 1u] - rad[i]), l1);
            kProf               = 0.5 * std::abs(slope1 - slope0) / ds;
        }
        kAxial[i] = std::max(kBnd, kProf);
    }
    kAxial[0]      = m > 1u ? kAxial[1] : 0.0;
    kAxial[m - 1u] = m > 1u ? kAxial[m - 2u] : 0.0;
    if (m >= 3u) {
        for (int pass = 0; pass < 3; ++pass) {
            std::vector<double> smoothK = kAxial;
            for (size_t i = 1u; i + 1u < m; ++i)
                smoothK[i] = 0.25 * kAxial[i - 1u] + 0.5 * kAxial[i] + 0.25 * kAxial[i + 1u];
            kAxial = std::move(smoothK);
        }
    }

    const bool   adaptive = options.meshSettings.resolutionMode == RetopoResolutionMode::AdaptiveError;
    const double eps      = std::max(static_cast<double>(options.meshSettings.surfaceError), 1.0e-6);
    const double baseEdge = std::max(static_cast<double>(options.meshSettings.edgeLength), 1.0e-5);
    const double minEdge  = options.meshSettings.minEdgeLength > 0.0f
                                ? static_cast<double>(options.meshSettings.minEdgeLength)
                                : std::max(1.5 * eps, 0.12 * baseEdge);

    std::vector<double> cumDensity(m, 0.0);
    for (size_t i = 0; i + 1u < m; ++i) {
        const double ds   = static_cast<double>(sArc[i + 1u] - sArc[i]);
        const double rMid = 0.5 * (rad[i] + rad[i + 1u]);
        const double kMid = 0.5 * (kAxial[i] + kAxial[i + 1u]);
        double       ringSpacing;
        if (adaptive) {
            const double hSag  = kMid > 1.0e-5 ? std::sqrt(8.0 * eps / kMid) : rMid * 2.4;
            const double hAng  = kMid > 1.0e-5 ? (0.65 / kMid) : rMid * 2.4;
            const double minSp = std::max(0.95 * rMid, 2.5 * minEdge);
            const double maxSp = std::max(2.4 * rMid, minSp);
            ringSpacing        = std::clamp(2.0 * std::min(hSag, hAng), minSp, maxSp);
        } else {
            const double hBend = kMid > 1.0e-5 ? (0.70 / kMid) : 1.0e9;
            const double nomSp = std::max(baseEdge * 2.5, rMid * 1.4);
            const double minSp = std::max(0.95 * rMid, baseEdge * 1.5);
            ringSpacing        = std::clamp(std::min(nomSp, hBend), minSp, std::max(nomSp, minSp));
        }
        cumDensity[i + 1u] = cumDensity[i] + ds / std::max(ringSpacing, 1.0e-5);
    }

    const int maxSpans = std::max(1, options.maxRings - 1);
    const int numSpans = std::clamp(static_cast<int>(std::round(cumDensity.back())), 1, maxSpans);

    std::vector<size_t> chosenIndices;
    chosenIndices.reserve(static_cast<size_t>(numSpans) + 1u);
    chosenIndices.push_back(0u);
    for (int s = 1; s < numSpans; ++s) {
        const double target = cumDensity.back() * (static_cast<double>(s) / static_cast<double>(numSpans));
        const auto   it     = std::lower_bound(cumDensity.begin(), cumDensity.end(), target);
        size_t       idx    = static_cast<size_t>(std::distance(cumDensity.begin(), it));
        if (idx >= m - 1u)
            idx = m - 2u;
        if (idx > chosenIndices.back())
            chosenIndices.push_back(idx);
    }
    if (chosenIndices.back() != m - 1u)
        chosenIndices.push_back(m - 1u);

    std::vector<size_t> cleanIndices;
    cleanIndices.reserve(chosenIndices.size());
    for (size_t k = 0; k < chosenIndices.size(); ++k) {
        const size_t idx = chosenIndices[k];
        if (cleanIndices.empty()) {
            cleanIndices.push_back(idx);
            continue;
        }
        const auto& prevRing = stations[cleanIndices.back()].walked.ring;
        const auto& currRing = stations[idx].walked.ring;
        const float minSep   = std::max(0.28f * std::min(prevRing.effectiveRadius, currRing.effectiveRadius), 1.0e-4f);
        const bool  isLast   = (k + 1u == chosenIndices.size());
        const bool  tooClose = Distance(prevRing.centroid, currRing.centroid) < minSep ||
                              RingsCrossOrOverlap(prevRing, currRing);
        if (tooClose) {
            if (isLast && cleanIndices.size() > 1u)
                cleanIndices.back() = idx;
            continue;
        }
        cleanIndices.push_back(idx);
    }

    result.rings.reserve(cleanIndices.size());
    for (size_t idx : cleanIndices)
        result.rings.push_back(stations[idx].walked.ring);

    auto faceHasOpenBoundaryEdge = [&](int denseFace) -> bool {
        const std::span<const int> fv = index->FaceVerticesDense(denseFace);
        if (fv.size() < 3u)
            return false;
        for (size_t i = 0; i < fv.size(); ++i) {
            const int va = fv[i];
            const int vb = fv[(i + 1u) % fv.size()];
            if (NeighborAcrossEdge(*index, denseFace, va, vb) < 0)
                return true;
        }
        return false;
    };

    auto nearOpenMeshBorder = [&](int seedFace, const Vec3& ringCentroid, const Vec3& outwardDir, float rEnd) -> bool {
        if (seedFace < 0)
            return false;
        std::unordered_set<int> visited;
        std::vector<int>        frontier{seedFace};
        visited.insert(seedFace);
        for (int ring = 0; ring <= 2 && !frontier.empty(); ++ring) {
            std::vector<int> next;
            for (int f : frontier) {
                if (faceHasOpenBoundaryEdge(f)) {
                    const Vec3 fcWorld = localToWorld.TransformPoint(FaceLocalCenter(*index, f, positions));
                    if ((fcWorld - ringCentroid).Dot(outwardDir) > -0.35f * rEnd)
                        return true;
                }
                if (ring < 2) {
                    for (int nb : index->AdjacentFacesDense(f)) {
                        if (visited.insert(nb).second)
                            next.push_back(nb);
                    }
                }
            }
            frontier = std::move(next);
        }
        return false;
    };

    auto detectTipCap = [&](const Station& endStation, Vec3 outwardDir, bool truncatedByBifurcation) -> bool {
        if (truncatedByBifurcation || outwardDir.LengthSq() <= 1.0e-12f)
            return false;
        outwardDir = outwardDir.Normalized();
        const float rEnd = std::max(endStation.walked.ring.effectiveRadius, 1.0e-4f);
        const Vec3 probeWorld = endStation.walked.ring.centroid + outwardDir * (rEnd * 1.15f);
        const Vec3 localPos   = worldToLocal.TransformPoint(probeWorld);
        int        hint       = endStation.walked.seedFace;
        const int  nearFace   = FindClosestLocalFace(*index, positions, localPos, {}, false, hint);
        if (nearFace < 0)
            return false;
        if (nearOpenMeshBorder(nearFace, endStation.walked.ring.centroid, outwardDir, rEnd))
            return false;
        const Vec3 nearCenterWorld = localToWorld.TransformPoint(FaceLocalCenter(*index, nearFace, positions));
        const float forwardAdvance = (nearCenterWorld - endStation.walked.ring.centroid).Dot(outwardDir);
        if (forwardAdvance < rEnd * 0.85f)
            return true;
        SurfacePoint aheadSp = endStation.probe;
        aheadSp.world        = nearCenterWorld;
        aheadSp.faceId       = index->FaceIdAt(nearFace);
        const float capRad   = rEnd * 1.8f * worldToLocalMag;
        auto        ahead    = probeSliceAt(aheadSp, outwardDir, 1.0f, hint, capRad);
        if (!ahead)
            return !nearOpenMeshBorder(hint, endStation.walked.ring.centroid, outwardDir, rEnd);
        return ahead->ring.effectiveRadius < rEnd * 0.55f;
    };

    if (!result.rings.empty()) {
        const Vec3 startOut = (result.rings.size() >= 2u)
                                  ? (result.rings.front().centroid - result.rings[1].centroid)
                                  : (result.rings.front().planeNormal * -1.0f);
        const Vec3 endOut   = (result.rings.size() >= 2u)
                                  ? (result.rings.back().centroid - result.rings[result.rings.size() - 2u].centroid)
                                  : result.rings.back().planeNormal;
        result.rings.front().autoCap = detectTipCap(stations[cleanIndices.front()], startOut, result.truncatedAtStart);
        if (result.rings.size() >= 2u)
            result.rings.back().autoCap = detectTipCap(stations[cleanIndices.back()], endOut, result.truncatedAtEnd);
    }

    return result;
}

} // namespace clay::retopo
