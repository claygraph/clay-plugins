#include "CutLoopPreview.h"

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <unordered_map>
#include <unordered_set>

namespace clay::mesh_modeling::m2 {

namespace {

bool PointsNear(Vec3 a, Vec3 b) noexcept {
    constexpr float kTolSq = 1e-8f;
    return DistanceSq(a, b) <= kTolSq;
}

float SegmentSegmentDistanceSq(Vec3 p1, Vec3 q1, Vec3 p2, Vec3 q2) noexcept {
    constexpr float kEpsilon = 1e-8f;
    const Vec3 d1 = q1 - p1;
    const Vec3 d2 = q2 - p2;
    const Vec3 r = p1 - p2;
    const float a = d1.Dot(d1);
    const float e = d2.Dot(d2);
    const float f = d2.Dot(r);

    float s = 0.0f;
    float t = 0.0f;
    if (a <= kEpsilon && e <= kEpsilon)
        return DistanceSq(p1, p2);

    if (a <= kEpsilon) {
        t = std::clamp(f / e, 0.0f, 1.0f);
    } else {
        const float c = d1.Dot(r);
        if (e <= kEpsilon) {
            s = std::clamp(-c / a, 0.0f, 1.0f);
        } else {
            const float b = d1.Dot(d2);
            const float denom = a * e - b * b;
            if (denom > kEpsilon)
                s = std::clamp((b * f - c * e) / denom, 0.0f, 1.0f);
            t = (b * s + f) / e;
            if (t < 0.0f) {
                t = 0.0f;
                s = std::clamp(-c / a, 0.0f, 1.0f);
            } else if (t > 1.0f) {
                t = 1.0f;
                s = std::clamp((b - c) / a, 0.0f, 1.0f);
            }
        }
    }

    const Vec3 c1 = p1 + d1 * s;
    const Vec3 c2 = p2 + d2 * t;
    return DistanceSq(c1, c2);
}

bool ProposedSegmentTouchesPath(const M2MeshSnapshot& mesh,
                                const std::vector<CutEdgePoint>& points,
                                const CutEdgePoint& currentPoint,
                                const CutEdgePoint& nextPoint) noexcept {
    if (points.size() < 2u)
        return false;
    const Vec3 curPos = CutEdgePointLocalPos(mesh, currentPoint);
    const Vec3 nxtPos = CutEdgePointLocalPos(mesh, nextPoint);
    constexpr float kTouchDistSq = 1e-8f;
    for (size_t i = 0; i + 1u < points.size(); ++i) {
        const Vec3 segA = CutEdgePointLocalPos(mesh, points[i]);
        const Vec3 segB = CutEdgePointLocalPos(mesh, points[i + 1u]);
        if (PointsNear(segA, curPos) || PointsNear(segB, curPos))
            continue;
        if (SegmentSegmentDistanceSq(curPos, nxtPos, segA, segB) <= kTouchDistSq)
            return true;
    }
    return false;
}

bool FindEdgeInFace(uint32_t currentV1,
                    uint32_t currentV2,
                    const std::vector<uint32_t>& face,
                    size_t& outEdgeStart,
                    bool& outMatchesWinding) noexcept {
    for (size_t i = 0; i < face.size(); ++i) {
        const uint32_t a = face[i];
        const uint32_t b = face[(i + 1u) % face.size()];
        if (a == currentV1 && b == currentV2) {
            outEdgeStart = i;
            outMatchesWinding = true;
            return true;
        }
        if (a == currentV2 && b == currentV1) {
            outEdgeStart = i;
            outMatchesWinding = false;
            return true;
        }
    }
    return false;
}

Vec3 FaceCenterLocal(const M2MeshSnapshot& mesh, const std::vector<uint32_t>& face) noexcept {
    if (face.empty())
        return {};
    Vec3 sum{};
    for (uint32_t v : face)
        sum += mesh.localPositions[v];
    return sum * (1.0f / static_cast<float>(face.size()));
}

Vec3 DirectionTowardFaceInterior(Vec3 edgeA,
                                 Vec3 edgeB,
                                 Vec3 edgePoint,
                                 Vec3 faceCenter,
                                 Vec3 fallback) noexcept {
    const Vec3 centerVec = faceCenter - edgePoint;
    const Vec3 centerDir = NormalizeOr(centerVec, fallback);
    const Vec3 edgeDir = NormalizeOr(edgeB - edgeA, {0.0f, 0.0f, 0.0f});
    const Vec3 interiorDir = centerVec - edgeDir * centerVec.Dot(edgeDir);
    return NormalizeOr(interiorDir, centerDir);
}

float ClosestSegmentTToRay(Vec3 rayOrigin,
                           Vec3 rayDirection,
                           Vec3 segmentA,
                           Vec3 segmentB) noexcept {
    const Vec3 segment = segmentB - segmentA;
    const Vec3 originToA = segmentA - rayOrigin;
    const float segLenSq = segment.LengthSq();
    if (segLenSq <= 1e-12f)
        return 0.0f;
    const float along = segment.Dot(rayDirection);
    const Vec3 segPerp = segment - rayDirection * along;
    const Vec3 aPerp = originToA - rayDirection * originToA.Dot(rayDirection);
    const float denom = segPerp.LengthSq();
    if (denom <= 1e-12f)
        return 0.5f;
    return std::clamp(-segPerp.Dot(aPerp) / denom, 0.0f, 1.0f);
}

struct ContinuationEdgeResult {
    uint64_t key = kNoEdgeKey;
    uint32_t v1 = kInvalidId;
    uint32_t v2 = kInvalidId;
    float t = 0.5f;
    Vec3 direction{};
};

bool FindOppositeEdgeInQuad(uint32_t currentV1,
                            uint32_t currentV2,
                            const std::vector<uint32_t>& face,
                            ContinuationEdgeResult& out) noexcept {
    if (face.size() != 4u)
        return false;
    size_t edgeStart = 0u;
    bool matchesWinding = true;
    if (!FindEdgeInFace(currentV1, currentV2, face, edgeStart, matchesWinding))
        return false;
    const size_t oppIdx = (edgeStart + 2u) % 4u;
    const uint32_t ov1 = face[oppIdx];
    const uint32_t ov2 = face[(oppIdx + 1u) % 4u];
    out.key = PackEdgeKey(ov1, ov2);
    if (matchesWinding) {
        out.v1 = ov2;
        out.v2 = ov1;
    } else {
        out.v1 = ov1;
        out.v2 = ov2;
    }
    return true;
}

bool FindContinuationEdgeInNgon(const M2MeshSnapshot& mesh,
                                uint32_t currentV1,
                                uint32_t currentV2,
                                float currentT,
                                const std::vector<uint32_t>& face,
                                Vec3 incomingDirection,
                                ContinuationEdgeResult& out) noexcept {
    if (face.size() < 5u)
        return false;
    size_t edgeStart = 0u;
    bool matchesWinding = true;
    if (!FindEdgeInFace(currentV1, currentV2, face, edgeStart, matchesWinding))
        return false;

    const Vec3 entryA = mesh.localPositions[currentV1];
    const Vec3 entryB = mesh.localPositions[currentV2];
    const Vec3 entryPt = Lerp(entryA, entryB, std::clamp(currentT, 0.0f, 1.0f));
    const Vec3 center = FaceCenterLocal(mesh, face);
    const Vec3 centerDir = DirectionTowardFaceInterior(entryA, entryB, entryPt, center, incomingDirection);

    Vec3 desiredDir = NormalizeOr(incomingDirection, centerDir);
    if (desiredDir.Dot(centerDir) < 0.05f)
        desiredDir = centerDir;
    else
        desiredDir = NormalizeOr(desiredDir + centerDir * 0.35f, centerDir);

    float bestScore = std::numeric_limits<float>::max();
    bool found = false;
    ContinuationEdgeResult best;

    for (size_t i = 0; i < face.size(); ++i) {
        if (i == edgeStart)
            continue;
        const uint32_t a = face[i];
        const uint32_t b = face[(i + 1u) % face.size()];
        const Vec3 edgeA = mesh.localPositions[a];
        const Vec3 edgeB = mesh.localPositions[b];

        const float candT = ClosestSegmentTToRay(entryPt, desiredDir, edgeA, edgeB);
        const Vec3 candPt = Lerp(edgeA, edgeB, candT);
        const Vec3 toCand = candPt - entryPt;
        const float forward = toCand.Dot(desiredDir);
        if (forward <= 1e-5f)
            continue;

        const Vec3 perp = toCand - desiredDir * forward;
        const float score = perp.LengthSq() / std::max(forward, 1e-4f);
        if (score >= bestScore)
            continue;

        bestScore = score;
        found = true;
        best.key = PackEdgeKey(a, b);
        if (matchesWinding) {
            best.v1 = b;
            best.v2 = a;
        } else {
            best.v1 = a;
            best.v2 = b;
        }
        best.t = currentT;
        const float exitT = matchesWinding ? (1.0f - currentT) : currentT;
        const Vec3 exitPt = Lerp(edgeA, edgeB, exitT);
        best.direction = NormalizeOr(exitPt - entryPt, desiredDir);
    }

    if (!found)
        return false;
    out = best;
    return true;
}

} // namespace

NearestEdgeHit FindNearestEdgeOnFace(const M2MeshSnapshot& mesh,
                                     uint32_t denseFace,
                                     Vec3 worldHitPoint) {
    NearestEdgeHit best{};
    if (denseFace >= mesh.FaceCount())
        return best;

    std::vector<uint32_t> facesToCheck;
    facesToCheck.push_back(denseFace);
    const auto& hitRing = mesh.faces[denseFace];
    for (size_t i = 0; i < hitRing.size(); ++i) {
        const uint32_t u = hitRing[i];
        const uint32_t v = hitRing[(i + 1u) % hitRing.size()];
        for (uint32_t adj : mesh.FacesOfEdgeDense(u, v)) {
            if (adj != denseFace &&
                mesh.IsFaceVisibleDense(adj) &&
                std::find(facesToCheck.begin(), facesToCheck.end(), adj) == facesToCheck.end()) {
                facesToCheck.push_back(adj);
            }
        }
    }

    const Vec3 localHitPoint = mesh.invWorldTransform.TransformPoint(worldHitPoint);
    float bestDist = std::numeric_limits<float>::max();
    std::vector<uint64_t> checkedEdges;

    for (uint32_t f : facesToCheck) {
        const auto& ring = mesh.faces[f];
        const size_t n = ring.size();
        if (n < 3u)
            continue;
        for (size_t i = 0; i < n; ++i) {
            const uint32_t a = ring[i];
            const uint32_t b = ring[(i + 1u) % n];
            const uint64_t key = PackEdgeKey(a, b);
            if (std::find(checkedEdges.begin(), checkedEdges.end(), key) != checkedEdges.end())
                continue;
            checkedEdges.push_back(key);

            const Vec3 p1 = mesh.localPositions[a];
            const Vec3 p2 = mesh.localPositions[b];
            const float edgeLen = Distance(p1, p2);
            if (edgeLen < 0.0001f)
                continue;
            const Vec3 edgeDir = (p2 - p1) * (1.0f / edgeLen);
            float t = (localHitPoint - p1).Dot(edgeDir) / edgeLen;
            t = std::clamp(t, 0.01f, 0.99f);
            const Vec3 closestLocal = p1 + edgeDir * (t * edgeLen);
            const float dist = Distance(localHitPoint, closestLocal);
            if (dist >= bestDist)
                continue;

            bestDist = dist;
            const auto [canonA, canonB] = UnpackEdgeKey(key);
            const float canonT = (a < b) ? t : (1.0f - t);
            best.hit = true;
            best.denseFace = f;
            best.v1 = canonA;
            best.v2 = canonB;
            best.t = canonT;
            best.worldPoint = Lerp(mesh.worldPositions[canonA], mesh.worldPositions[canonB], canonT);
            best.distance = dist;
        }
    }
    return best;
}

EdgeLoopResult ComputeEdgeLoop(const M2MeshSnapshot& mesh,
                               uint32_t startV1In,
                               uint32_t startV2In,
                               float startTIn,
                               EdgeLoopPlacementMode placementMode,
                               bool respectLockedEdges) {
    EdgeLoopResult result{};
    if (!mesh.Valid() || startV1In >= mesh.VertexCount() || startV2In >= mesh.VertexCount() ||
        startV1In == startV2In) {
        return result;
    }

    const uint64_t startEdgeKey = PackEdgeKey(startV1In, startV2In);
    if (respectLockedEdges && mesh.lockedDenseEdges.contains(startEdgeKey))
        return result;

    const auto [canonV1, canonV2] = UnpackEdgeKey(startEdgeKey);
    const float clampedInputT = std::clamp(startTIn, 0.0f, 1.0f);
    const float canonT = (startV1In <= startV2In) ? clampedInputT : (1.0f - clampedInputT);

    const auto allAdjFaces = mesh.FacesOfEdgeDense(canonV1, canonV2);
    std::vector<uint32_t> faces;
    faces.reserve(allAdjFaces.size());
    for (uint32_t f : allAdjFaces) {
        if (mesh.IsFaceVisibleDense(f))
            faces.push_back(f);
    }
    if (faces.empty()) {
        result.points.push_back(CutEdgePoint{canonV1, canonV2, canonT});
        return result;
    }

    const auto& firstFace = mesh.faces[faces[0]];
    uint32_t startV1 = canonV1;
    uint32_t startV2 = canonV2;
    float startT = canonT;
    for (size_t i = 0; i < firstFace.size(); ++i) {
        const uint32_t a = firstFace[i];
        const uint32_t b = firstFace[(i + 1u) % firstFace.size()];
        if (a == canonV1 && b == canonV2) {
            startV1 = canonV1;
            startV2 = canonV2;
            startT = canonT;
            break;
        }
        if (a == canonV2 && b == canonV1) {
            startV1 = canonV2;
            startV2 = canonV1;
            startT = 1.0f - canonT;
            break;
        }
    }

    result.points.push_back(CutEdgePoint{startV1, startV2, startT});

    const bool matchDistance = (placementMode == EdgeLoopPlacementMode::MatchDistance);
    const bool canonicalReferenceFirst = (canonT <= 0.5f);
    const bool referenceFirst = ((startV1 == canonV1) == canonicalReferenceFirst);
    float seedDistance = 0.0f;
    if (matchDistance) {
        const float len = Distance(mesh.worldPositions[startV2], mesh.worldPositions[startV1]);
        if (!std::isfinite(len) || len <= 1e-8f)
            return result;
        seedDistance = len * (referenceFirst ? startT : (1.0f - startT));
    }

    std::unordered_set<uint64_t> visitedEdges;
    visitedEdges.insert(startEdgeKey);

    for (int direction = 0; direction < 2; ++direction) {
        if (direction == 1 && faces.size() < 2u)
            break;

        uint32_t currentV1 = (direction == 0) ? startV1 : startV2;
        uint32_t currentV2 = (direction == 0) ? startV2 : startV1;
        uint32_t currentFaceIndex = faces[static_cast<size_t>(direction)];
        float currentT = (direction == 0) ? startT : (1.0f - startT);

        Vec3 incomingDirection{};
        {
            const auto& firstTravFace = mesh.faces[currentFaceIndex];
            const Vec3 entryA = mesh.localPositions[currentV1];
            const Vec3 entryB = mesh.localPositions[currentV2];
            const Vec3 entryPt = Lerp(entryA, entryB, std::clamp(currentT, 0.0f, 1.0f));
            const Vec3 center = FaceCenterLocal(mesh, firstTravFace);
            incomingDirection = DirectionTowardFaceInterior(entryA, entryB, entryPt, center, incomingDirection);
        }

        constexpr size_t kMaxSteps = 65536u;
        for (size_t step = 0; step < kMaxSteps; ++step) {
            const auto& face = mesh.faces[currentFaceIndex];
            ContinuationEdgeResult continuation;
            bool hasContinuation = false;
            if (face.size() == 4u) {
                if (FindOppositeEdgeInQuad(currentV1, currentV2, face, continuation)) {
                    continuation.t = currentT;
                    hasContinuation = true;
                    const Vec3 entryPos = CutEdgePointLocalPos(mesh, {currentV1, currentV2, currentT});
                    const Vec3 exitPos = CutEdgePointLocalPos(mesh, {continuation.v1, continuation.v2, continuation.t});
                    continuation.direction = NormalizeOr(exitPos - entryPos, incomingDirection);
                }
            } else if (face.size() > 4u) {
                hasContinuation = FindContinuationEdgeInNgon(
                    mesh, currentV1, currentV2, currentT, face, incomingDirection, continuation);
            }
            if (!hasContinuation)
                break;

            if (respectLockedEdges && mesh.lockedDenseEdges.contains(continuation.key))
                break;

            if (matchDistance) {
                const float len = Distance(mesh.worldPositions[continuation.v2], mesh.worldPositions[continuation.v1]);
                if (!std::isfinite(len) || len <= seedDistance || len <= 1e-8f)
                    break;
                const float fraction = seedDistance / len;
                const bool fromFirst = (direction == 0) ? referenceFirst : !referenceFirst;
                continuation.t = fromFirst ? fraction : (1.0f - fraction);
                const Vec3 entryPos = CutEdgePointLocalPos(mesh, {currentV1, currentV2, currentT});
                const Vec3 exitPos = CutEdgePointLocalPos(mesh, {continuation.v1, continuation.v2, continuation.t});
                continuation.direction = NormalizeOr(exitPos - entryPos, incomingDirection);
            }

            if (visitedEdges.contains(continuation.key)) {
                if (continuation.key == startEdgeKey)
                    result.isLoop = true;
                break;
            }

            const CutEdgePoint point{continuation.v1, continuation.v2, continuation.t};
            if (ProposedSegmentTouchesPath(mesh, result.points, {currentV1, currentV2, currentT}, point))
                break;

            visitedEdges.insert(continuation.key);
            if (direction == 0)
                result.points.push_back(point);
            else
                result.points.insert(result.points.begin(), point);

            uint32_t nextFace = kInvalidId;
            for (uint32_t adjFace : mesh.FacesOfEdgeDense(continuation.v1, continuation.v2)) {
                if (adjFace != currentFaceIndex && mesh.IsFaceVisibleDense(adjFace)) {
                    nextFace = adjFace;
                    break;
                }
            }
            if (nextFace == kInvalidId)
                break;

            currentV1 = continuation.v1;
            currentV2 = continuation.v2;
            currentT = continuation.t;
            incomingDirection = continuation.direction;
            currentFaceIndex = nextFace;
        }
    }

    result.valid = result.points.size() >= 2u;
    return result;
}

bool ComputePartialEdgeLoop(const M2MeshSnapshot& mesh,
                            const CutEdgePoint& seedPoint,
                            uint64_t targetEdgeKey,
                            EdgeLoopPlacementMode placementMode,
                            std::vector<CutEdgePoint>& outPath) {
    outPath.clear();
    if (!seedPoint.Valid() || targetEdgeKey == kNoEdgeKey || targetEdgeKey == seedPoint.EdgeKey())
        return false;

    const EdgeLoopResult full = ComputeEdgeLoop(
        mesh, seedPoint.v1, seedPoint.v2, seedPoint.t, placementMode, true);
    if (!full.valid || full.points.size() < 2u)
        return false;

    const size_t n = full.points.size();
    const uint64_t seedKey = seedPoint.EdgeKey();
    size_t seedIdx = n;
    size_t targetIdx = n;
    for (size_t i = 0; i < n; ++i) {
        const uint64_t k = full.points[i].EdgeKey();
        if (k == seedKey) seedIdx = i;
        if (k == targetEdgeKey) targetIdx = i;
    }
    if (seedIdx >= n || targetIdx >= n || seedIdx == targetIdx)
        return false;

    if (!full.isLoop) {
        if (seedIdx < targetIdx) {
            for (size_t i = seedIdx; i <= targetIdx; ++i)
                outPath.push_back(full.points[i]);
        } else {
            for (size_t i = seedIdx + 1u; i-- > targetIdx;)
                outPath.push_back(full.points[i]);
        }
    } else {
        const size_t fwdSteps = (targetIdx + n - seedIdx) % n;
        const size_t bwdSteps = (seedIdx + n - targetIdx) % n;
        if (fwdSteps <= bwdSteps) {
            for (size_t s = 0; s <= fwdSteps; ++s)
                outPath.push_back(full.points[(seedIdx + s) % n]);
        } else {
            for (size_t s = 0; s <= bwdSteps; ++s)
                outPath.push_back(full.points[(seedIdx + n - s) % n]);
        }
    }

    if (outPath.size() < 2u) {
        outPath.clear();
        return false;
    }
    outPath.front() = seedPoint;
    for (size_t i = 0; i + 1u < outPath.size(); ++i) {
        if (!CutPointsShareFace(mesh, outPath[i], outPath[i + 1u]) ||
            CutPointsShareEdge(mesh, outPath[i], outPath[i + 1u])) {
            outPath.clear();
            return false;
        }
    }
    return true;
}

ScreenSliceResult ComputeScreenSlice(const M2MeshSnapshot& mesh,
                                     const ClayViewportCamera& cam,
                                     Vec2 screenA,
                                     Vec2 screenB) {
    ScreenSliceResult result{};
    if (!mesh.Valid() || DistanceSq(screenA, screenB) < 25.0f)
        return result;

    Ray rayA, rayB;
    if (!ScreenToRay(cam, screenA.x, screenA.y, rayA) ||
        !ScreenToRay(cam, screenB.x, screenB.y, rayB)) {
        return result;
    }

    const Vec3 rayOriginDelta = rayB.origin - rayA.origin;
    Vec3 planeNormal = rayOriginDelta.LengthSq() > 1e-10f
        ? rayOriginDelta.Cross(rayA.direction).Normalized()
        : rayA.direction.Cross(rayB.direction).Normalized();
    if (planeNormal.LengthSq() < 1e-10f)
        return result;
    const Vec3 planePoint = rayA.origin;

    const uint32_t vCount = mesh.VertexCount();
    std::vector<float> signedDist(vCount, 0.0f);
    float positionScale = 1.0f;
    for (uint32_t i = 0; i < vCount; ++i) {
        const Vec3 w = mesh.worldPositions[i];
        positionScale = std::max(positionScale, std::max({std::fabs(w.x), std::fabs(w.y), std::fabs(w.z)}));
        signedDist[i] = (w - planePoint).Dot(planeNormal);
    }
    const float planeEps = positionScale * 1.0e-6f;

    struct FaceSeg {
        CutEdgePoint a;
        CutEdgePoint b;
        bool used = false;
    };
    std::vector<FaceSeg> segments;
    std::unordered_map<uint64_t, std::vector<size_t>> edgeToSegs;

    for (uint32_t f = 0; f < mesh.FaceCount(); ++f) {
        if (!mesh.IsFaceVisibleDense(f))
            continue;
        const auto& ring = mesh.faces[f];
        const size_t n = ring.size();
        if (n < 3u)
            continue;

        std::vector<int> signs(n, 0);
        for (size_t i = 0; i < n; ++i) {
            if (signedDist[ring[i]] > planeEps) signs[i] = 1;
            else if (signedDist[ring[i]] < -planeEps) signs[i] = -1;
        }

        std::vector<CutEdgePoint> hits;
        auto appendUnique = [&](CutEdgePoint pt) {
            for (const auto& existing : hits) {
                if (CutEdgePointsEqual(existing, pt))
                    return;
            }
            hits.push_back(pt);
        };

        for (size_t i = 0; i < n; ++i) {
            const size_t next = (i + 1u) % n;
            const uint32_t u = ring[i];
            const uint32_t v = ring[next];
            if (mesh.IsEdgeLockedDense(u, v))
                continue;

            if (signs[i] == 0) {
                int prevSign = 0, nextSign = 0;
                for (size_t step = 1; step < n; ++step) {
                    const int s = signs[(i + n - step) % n];
                    if (s != 0) { prevSign = s; break; }
                }
                for (size_t step = 1; step < n; ++step) {
                    const int s = signs[(i + step) % n];
                    if (s != 0) { nextSign = s; break; }
                }
                if (prevSign * nextSign < 0)
                    appendUnique(CutEdgePoint{u, v, 0.0f});
            }

            if (signs[i] * signs[next] < 0) {
                const float t = std::clamp(signedDist[u] / (signedDist[u] - signedDist[v]), 0.0f, 1.0f);
                appendUnique(CutEdgePoint{u, v, t});
            }
        }

        if (hits.size() >= 2u && hits.size() % 2u == 0u) {
            for (size_t i = 0; i + 1u < hits.size(); i += 2u) {
                if (CutEdgePointsEqual(hits[i], hits[i + 1u]))
                    continue;
                const size_t segIdx = segments.size();
                segments.push_back({hits[i], hits[i + 1u], false});
                edgeToSegs[hits[i].EdgeKey()].push_back(segIdx);
                edgeToSegs[hits[i + 1u].EdgeKey()].push_back(segIdx);
            }
        }
    }

    if (segments.empty())
        return result;

    for (size_t i = 0; i < segments.size(); ++i) {
        if (segments[i].used)
            continue;
        segments[i].used = true;
        std::deque<CutEdgePoint> chain;
        chain.push_back(segments[i].a);
        chain.push_back(segments[i].b);

        auto extend = [&](bool atBack) {
            while (true) {
                const uint64_t tipKey = atBack ? chain.back().EdgeKey() : chain.front().EdgeKey();
                const auto it = edgeToSegs.find(tipKey);
                if (it == edgeToSegs.end())
                    break;
                bool extended = false;
                for (size_t sIdx : it->second) {
                    if (segments[sIdx].used)
                        continue;
                    CutEdgePoint nextPt;
                    if (segments[sIdx].a.EdgeKey() == tipKey) nextPt = segments[sIdx].b;
                    else if (segments[sIdx].b.EdgeKey() == tipKey) nextPt = segments[sIdx].a;
                    else continue;
                    segments[sIdx].used = true;
                    if (atBack) chain.push_back(nextPt);
                    else chain.push_front(nextPt);
                    extended = true;
                    break;
                }
                if (!extended)
                    break;
            }
        };

        extend(true);
        extend(false);

        bool closed = false;
        if (chain.size() >= 4u && CutEdgePointsEqual(chain.front(), chain.back())) {
            chain.pop_back();
            closed = true;
        }
        if (chain.size() >= 2u) {
            result.paths.emplace_back(chain.begin(), chain.end());
            result.loops.push_back(closed);
        }
    }

    return result;
}

} // namespace clay::mesh_modeling::m2
