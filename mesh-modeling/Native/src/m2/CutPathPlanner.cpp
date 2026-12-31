#include "CutPathPlanner.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <unordered_set>

namespace clay::mesh_modeling::m2 {

Vec3 CutEdgePointLocalPos(const M2MeshSnapshot& mesh, const CutEdgePoint& ep) noexcept {
    if (!ep.Valid() || ep.v1 >= mesh.VertexCount() || ep.v2 >= mesh.VertexCount())
        return {};
    return Lerp(mesh.localPositions[ep.v1], mesh.localPositions[ep.v2], ep.t);
}

Vec3 CutEdgePointWorldPos(const M2MeshSnapshot& mesh, const CutEdgePoint& ep) noexcept {
    if (!ep.Valid() || ep.v1 >= mesh.VertexCount() || ep.v2 >= mesh.VertexCount())
        return {};
    return Lerp(mesh.worldPositions[ep.v1], mesh.worldPositions[ep.v2], ep.t);
}

bool CutPointTouchesVertex(const CutEdgePoint& ep, uint32_t& outDenseVert, float eps) noexcept {
    if (!ep.Valid()) return false;
    if (ep.t <= eps) { outDenseVert = ep.v1; return true; }
    if (ep.t >= 1.0f - eps) { outDenseVert = ep.v2; return true; }
    return false;
}

bool CutEdgePointsEqual(const CutEdgePoint& a, const CutEdgePoint& b, float eps) noexcept {
    if (!a.Valid() || !b.Valid()) return false;
    uint32_t va = kInvalidId, vb = kInvalidId;
    if (CutPointTouchesVertex(a, va, eps) && CutPointTouchesVertex(b, vb, eps))
        return va == vb;
    if (a.v1 == b.v1 && a.v2 == b.v2)
        return std::fabs(a.t - b.t) <= eps;
    if (a.v1 == b.v2 && a.v2 == b.v1)
        return std::fabs(a.t - (1.0f - b.t)) <= eps;
    return false;
}

bool IsCutPointLocked(const M2MeshSnapshot& mesh, const CutEdgePoint& ep) noexcept {
    if (!ep.Valid()) return false;
    return mesh.IsEdgeLockedDense(ep.v1, ep.v2);
}

namespace {

std::vector<uint32_t> CollectIncidentFaces(const M2MeshSnapshot& mesh, const CutEdgePoint& ep) {
    std::vector<uint32_t> faces;
    if (!ep.Valid()) return faces;
    uint32_t v = kInvalidId;
    if (CutPointTouchesVertex(ep, v, 1e-3f)) {
        if (v < mesh.vertexFaces.size()) {
            for (uint32_t f : mesh.vertexFaces[v]) {
                if (mesh.IsFaceVisibleDense(f))
                    faces.push_back(f);
            }
        }
    } else {
        for (uint32_t f : mesh.FacesOfEdgeDense(ep.v1, ep.v2)) {
            if (mesh.IsFaceVisibleDense(f))
                faces.push_back(f);
        }
    }
    return faces;
}

bool FaceHasVertex(std::span<const uint32_t> faceVerts, uint32_t v) noexcept {
    return std::find(faceVerts.begin(), faceVerts.end(), v) != faceVerts.end();
}

bool FaceHasEdge(std::span<const uint32_t> faceVerts, uint32_t a, uint32_t b) noexcept {
    const size_t n = faceVerts.size();
    for (size_t i = 0; i < n; ++i) {
        const uint32_t u = faceVerts[i];
        const uint32_t v = faceVerts[(i + 1u) % n];
        if ((u == a && v == b) || (u == b && v == a)) return true;
    }
    return false;
}

bool PointOnFace(const M2MeshSnapshot& mesh, uint32_t denseFace, const CutEdgePoint& ep) noexcept {
    if (denseFace >= mesh.FaceCount()) return false;
    const auto& ring = mesh.faces[denseFace];
    uint32_t v = kInvalidId;
    if (CutPointTouchesVertex(ep, v, 1e-3f))
        return FaceHasVertex(ring, v);
    return FaceHasEdge(ring, ep.v1, ep.v2);
}

} // namespace

bool CutPointsShareFace(const M2MeshSnapshot& mesh, const CutEdgePoint& a, const CutEdgePoint& b,
                        uint32_t* outSharedFace) noexcept {
    const auto facesA = CollectIncidentFaces(mesh, a);
    for (uint32_t f : facesA) {
        if (PointOnFace(mesh, f, b)) {
            if (outSharedFace) *outSharedFace = f;
            return true;
        }
    }
    return false;
}

bool CutPointsShareEdge(const M2MeshSnapshot& mesh, const CutEdgePoint& a, const CutEdgePoint& b) noexcept {
    if (!a.Valid() || !b.Valid()) return false;
    uint32_t va = kInvalidId, vb = kInvalidId;
    const bool aVert = CutPointTouchesVertex(a, va, 1e-3f);
    const bool bVert = CutPointTouchesVertex(b, vb, 1e-3f);
    if (aVert && bVert) {
        if (va == vb) return true;
        return mesh.HasEdgeDense(va, vb);
    }
    if (aVert) {
        return va == b.v1 || va == b.v2;
    }
    if (bVert) {
        return vb == a.v1 || vb == a.v2;
    }
    return a.EdgeKey() == b.EdgeKey();
}

bool IsImpossibleDirectCut(const M2MeshSnapshot& mesh,
                           const CutEdgePoint& a,
                           const CutEdgePoint& b) noexcept {
    if (CutEdgePointsEqual(a, b)) return true;
    if (CutPointsShareEdge(mesh, a, b)) return true;
    return false;
}

bool IsDuplicateCutPoint(const M2MeshSnapshot& mesh,
                         const std::vector<CutEdgePoint>& placedPoints,
                         const CutEdgePoint& candidate,
                         int ignoreIndex) noexcept {
    if (!candidate.Valid()) return true;
    if (ignoreIndex == -1 && placedPoints.size() >= 3u &&
        CutEdgePointsEqual(candidate, placedPoints.front())) {
        return false;
    }
    const Vec3 candLocal = CutEdgePointLocalPos(mesh, candidate);
    for (size_t i = 0; i < placedPoints.size(); ++i) {
        if (static_cast<int>(i) == ignoreIndex) continue;
        if (CutEdgePointsEqual(placedPoints[i], candidate)) return true;
        const Vec3 placedLocal = CutEdgePointLocalPos(mesh, placedPoints[i]);
        if (Distance(candLocal, placedLocal) < 1e-4f) return true;
    }
    return false;
}

bool PathWouldDuplicateExistingPoint(const std::vector<CutEdgePoint>& placedPoints,
                                     const std::vector<CutEdgePoint>& path) noexcept {
    if (path.size() < 2u)
        return true;
    for (size_t pathIdx = 1u; pathIdx < path.size(); ++pathIdx) {
        const bool finalPoint = (pathIdx + 1u == path.size());
        for (size_t existingIdx = 0u; existingIdx < placedPoints.size(); ++existingIdx) {
            if (!CutEdgePointsEqual(path[pathIdx], placedPoints[existingIdx]))
                continue;
            if (finalPoint && existingIdx == 0u && placedPoints.size() >= 3u)
                continue;
            return true;
        }
    }
    return false;
}

bool OrientCutCrossing(const CutEdgePoint& previous,
                       std::span<const uint32_t> faceVerts,
                       CutEdgePoint& crossing) noexcept {
    const size_t n = faceVerts.size();
    if (n < 3u || !previous.Valid() || !crossing.Valid())
        return false;

    int prevForwardDir = 0; // +1 if v1->v2 follows face winding, -1 if opposite
    int crossForwardDir = 0;
    for (size_t i = 0; i < n; ++i) {
        const uint32_t a = faceVerts[i];
        const uint32_t b = faceVerts[(i + 1u) % n];
        if (a == previous.v1 && b == previous.v2) prevForwardDir = 1;
        else if (a == previous.v2 && b == previous.v1) prevForwardDir = -1;
        if (a == crossing.v1 && b == crossing.v2) crossForwardDir = 1;
        else if (a == crossing.v2 && b == crossing.v1) crossForwardDir = -1;
    }
    if (prevForwardDir == 0 || crossForwardDir == 0)
        return false;

    // For opposite edges of a face ring, v1->v2 on the opposite edge runs in the
    // reverse cyclic order around the face perimeter relative to the entry edge.
    if (crossForwardDir == prevForwardDir) {
        std::swap(crossing.v1, crossing.v2);
        crossing.t = 1.0f - crossing.t;
    }
    return true;
}

float SnapEdgeParam(float t, int32_t magnets) noexcept {
    const int32_t m = std::clamp(magnets, 1, 10);
    const float divs = static_cast<float>(m + 1);
    const float slot = std::clamp(std::round(t * divs), 1.0f, static_cast<float>(m));
    return slot / divs;
}

bool PlanCutPath(const M2MeshSnapshot& mesh,
                 const CutEdgePoint& from,
                 const CutEdgePoint& to,
                 const CutSettings& settings,
                 bool closingLoop,
                 std::vector<CutEdgePoint>& outPath) {
    outPath.clear();
    if (!mesh.Valid() || !from.Valid() || !to.Valid())
        return false;
    if (CutEdgePointsEqual(from, to))
        return false;

    const auto segmentIsUsable = [&](const CutEdgePoint& a, const CutEdgePoint& b, bool finalSeg) -> bool {
        if (CutEdgePointsEqual(a, b)) return false;
        if (IsCutPointLocked(mesh, a) || IsCutPointLocked(mesh, b)) return false;
        uint32_t sharedFace = kInvalidId;
        if (!CutPointsShareFace(mesh, a, b, &sharedFace)) return false;
        if (CutPointsShareEdge(mesh, a, b) && !(finalSeg && closingLoop)) return false;
        return true;
    };

    const bool snapPath = settings.IsSnapMode();
    const int32_t snapMagnets = std::clamp(settings.magnets, 1, 10);
    const float snapDivisions = static_cast<float>(snapMagnets + 1);
    const bool alignPath = !snapPath && !closingLoop &&
        from.t > 0.001f && from.t < 0.999f &&
        to.t > 0.001f && to.t < 0.999f;
    const bool referenceFirst = from.t < 0.5f || (from.t == 0.5f && from.v1 < from.v2);
    const float seedEdgeLenWorld =
        Distance(mesh.worldPositions[from.v2], mesh.worldPositions[from.v1]);
    const float seedDistance = seedEdgeLenWorld * std::min(from.t, 1.0f - from.t);

    // Direct single-face cut: keep exact picked endpoint (matches HEAD CutPathPlanner).
    uint32_t directFace = kInvalidId;
    if (CutPointsShareFace(mesh, from, to, &directFace)) {
        if (segmentIsUsable(from, to, true)) {
            outPath.push_back(from);
            outPath.push_back(to);
            return true;
        }
        return false;
    }

    // Dual-graph Dijkstra across mesh faces from any face incident to `from` to any face incident to `to`
    const auto startFaces = CollectIncidentFaces(mesh, from);
    const auto goalFacesVec = CollectIncidentFaces(mesh, to);
    if (startFaces.empty() || goalFacesVec.empty())
        return false;

    std::unordered_set<uint32_t> goalFaces(goalFacesVec.begin(), goalFacesVec.end());

    const Vec3 fromLocal = CutEdgePointLocalPos(mesh, from);
    const Vec3 toLocal = CutEdgePointLocalPos(mesh, to);
    const float chordLen = std::max(1e-5f, Distance(fromLocal, toLocal));

    auto makeCrossingPoint = [&](uint64_t eKey, CutEdgePoint& outEp, Vec3& outLocal) -> bool {
        const auto [a, b] = UnpackEdgeKey(eKey);
        if (a >= mesh.VertexCount() || b >= mesh.VertexCount()) return false;
        const Vec3 pa = mesh.localPositions[a];
        const Vec3 pb = mesh.localPositions[b];
        const Vec3 d1 = toLocal - fromLocal;
        const Vec3 d2 = pb - pa;
        const Vec3 r = fromLocal - pa;
        const float aa = d1.Dot(d1);
        const float ee = d2.Dot(d2);
        const float ff = d2.Dot(r);
        float tEdge = 0.0f;
        if (ee > 1e-8f) {
            if (aa <= 1e-8f) {
                tEdge = std::clamp(ff / ee, 0.0f, 1.0f);
            } else {
                const float c = d1.Dot(r);
                const float bDot = d1.Dot(d2);
                const float denom = aa * ee - bDot * bDot;
                float s = 0.0f;
                if (denom > 1e-8f)
                    s = std::clamp((bDot * ff - c * ee) / denom, 0.0f, 1.0f);
                tEdge = std::clamp((bDot * s + ff) / ee, 0.0f, 1.0f);
            }
        }
        tEdge = std::clamp(tEdge, 0.001f, 0.999f);
        outEp = CutEdgePoint{a, b, tEdge};
        outLocal = Lerp(pa, pb, tEdge);
        return true;
    };

    const uint32_t faceCount = mesh.FaceCount();
    std::vector<float> dist(faceCount, std::numeric_limits<float>::max());
    std::vector<int32_t> prevFace(faceCount, -1);
    std::vector<uint64_t> prevEdge(faceCount, kNoEdgeKey);

    struct QueueEntry {
        float cost = 0.0f;
        uint32_t face = 0u;
        bool operator>(const QueueEntry& o) const noexcept { return cost > o.cost; }
    };
    std::priority_queue<QueueEntry, std::vector<QueueEntry>, std::greater<QueueEntry>> pq;

    for (uint32_t sf : startFaces) {
        if (sf >= faceCount || !mesh.IsFaceVisibleDense(sf)) continue;
        dist[sf] = 0.0f;
        pq.push({0.0f, sf});
    }

    uint32_t reachedGoal = kInvalidId;
    while (!pq.empty()) {
        const QueueEntry cur = pq.top();
        pq.pop();
        if (cur.cost > dist[cur.face] + 1e-6f) continue;
        if (goalFaces.contains(cur.face)) {
            reachedGoal = cur.face;
            break;
        }

        const auto& ring = mesh.faces[cur.face];
        const size_t m = ring.size();
        for (size_t k = 0; k < m; ++k) {
            const uint32_t u = ring[k];
            const uint32_t v = ring[(k + 1u) % m];
            const uint64_t eKey = PackEdgeKey(u, v);
            if (mesh.lockedDenseEdges.contains(eKey)) continue;

            const auto adjFaces = mesh.FacesOfEdgeDense(u, v);
            for (uint32_t nf : adjFaces) {
                if (nf == cur.face || nf >= faceCount || !mesh.IsFaceVisibleDense(nf)) continue;
                CutEdgePoint ep;
                Vec3 crossLocal;
                if (!makeCrossingPoint(eKey, ep, crossLocal)) continue;
                const float offLine = std::sqrt(PointToSegmentDistSq3D(crossLocal, fromLocal, toLocal)) / chordLen;
                const float nextCost = cur.cost + 1.0f + offLine * 8.0f;
                if (nextCost >= dist[nf]) continue;
                dist[nf] = nextCost;
                prevFace[nf] = static_cast<int32_t>(cur.face);
                prevEdge[nf] = eKey;
                pq.push({nextCost, nf});
            }
        }
    }

    if (reachedGoal == kInvalidId)
        return false;

    std::vector<uint32_t> facePath;
    for (int32_t f = static_cast<int32_t>(reachedGoal); f >= 0; f = prevFace[static_cast<size_t>(f)]) {
        facePath.push_back(static_cast<uint32_t>(f));
    }
    std::reverse(facePath.begin(), facePath.end());
    if (facePath.empty())
        return false;

    outPath.reserve(facePath.size() + 1u);
    outPath.push_back(from);

    for (size_t i = 1u; i <= facePath.size(); ++i) {
        const bool finalPoint = (i == facePath.size());
        const uint64_t eKey = finalPoint ? to.EdgeKey() : prevEdge[facePath[i]];
        if (eKey == kNoEdgeKey)
            return false;

        CutEdgePoint crossingPoint;
        Vec3 crossingPos;
        if (finalPoint) {
            crossingPoint = to;
        } else if (!makeCrossingPoint(eKey, crossingPoint, crossingPos)) {
            return false;
        }

        if (alignPath) {
            const auto& face = mesh.faces[facePath[i - 1u]];
            if (!OrientCutCrossing(outPath.back(), face, crossingPoint))
                return false;
            crossingPoint.t = from.t;
            if (settings.GetLoopPlacementMode() == EdgeLoopPlacementMode::MatchDistance) {
                const float len = Distance(mesh.worldPositions[crossingPoint.v2],
                    mesh.worldPositions[crossingPoint.v1]);
                if (!std::isfinite(len) || len <= seedDistance || len <= 1e-8f)
                    return false;
                const float fraction = seedDistance / len;
                crossingPoint.t = referenceFirst ? fraction : (1.0f - fraction);
            }
        } else if (snapPath && !finalPoint) {
            const float anchor = std::clamp(
                std::round(crossingPoint.t * snapDivisions), 1.0f, snapDivisions - 1.0f);
            crossingPoint.t = anchor / snapDivisions;
        }

        if (!CutEdgePointsEqual(outPath.back(), crossingPoint))
            outPath.push_back(crossingPoint);
    }

    if (outPath.size() < 2u)
        return false;
    for (size_t i = 0; i + 1u < outPath.size(); ++i) {
        const bool finalSeg = (i + 2u == outPath.size());
        if (!segmentIsUsable(outPath[i], outPath[i + 1u], finalSeg)) {
            outPath.clear();
            return false;
        }
    }
    return true;
}

} // namespace clay::mesh_modeling::m2
