#include "MeshTopologyUtil.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <queue>
#include <unordered_set>

namespace clay::selection_tools {

using clay::ext::Mat4;
using clay::ext::MeshEditSession;
using clay::ext::Vec2;
using clay::ext::Vec3;
using clay::ext::kPi;

namespace {

constexpr int kMaxLoopWalkSteps = 100000;
constexpr float kBoundaryStopDot = 0.2588190451f; // cos(75 deg)
constexpr float kInteriorStopDot = 0.4226182617f; // cos(65 deg)
constexpr float kQuadLoopStopDot = -0.5f;         // cos(120 deg)
constexpr float kDihedralDiffWeight = 1.5f;
constexpr float kDegenerateDihedralFallbackCost = 0.05f;
constexpr float kFaceSharingPenalty = 1.2f;
constexpr float kMaxIrregularPairCost = 1.25f;
constexpr size_t kMaxPairwiseMatchingValence = 64u;

bool TryGetEdgeDirection(const MeshTopologyCache& topo,
                         int fromVert,
                         int toVert,
                         Vec3& outDirection) noexcept {
    Vec3 from;
    Vec3 to;
    if (!topo.TryVertexPosition(fromVert, from) ||
        !topo.TryVertexPosition(toVert, to)) {
        return false;
    }
    const Vec3 delta = to - from;
    const float lengthSq = delta.LengthSq();
    if (lengthSq <= 1e-12f)
        return false;
    outDirection = delta / std::sqrt(lengthSq);
    return true;
}

int OtherEdgeVertex(const MeshTopologyCache& topo, int denseEdge, int vertex) noexcept {
    const auto endpoints = topo.EdgeVerticesDense(denseEdge);
    if (!endpoints) return kNoDenseIndex;
    if (endpoints->first == vertex) return endpoints->second;
    if (endpoints->second == vertex) return endpoints->first;
    return kNoDenseIndex;
}

bool IsBoundaryEdge(const MeshTopologyCache& topo, int denseEdge) noexcept {
    return topo.EdgeFacesDense(denseEdge).size() == 1u;
}

bool EdgesShareFace(const MeshTopologyCache& topo, int edgeA, int edgeB) noexcept {
    const auto facesA = topo.EdgeFacesDense(edgeA);
    const auto facesB = topo.EdgeFacesDense(edgeB);
    for (int fa : facesA) {
        for (int fb : facesB) {
            if (fa == fb)
                return true;
        }
    }
    return false;
}

bool DenseEdgesShareVertex(const MeshTopologyCache& topo, int a, int b) noexcept {
    const auto av = topo.EdgeVerticesDense(a);
    const auto bv = topo.EdgeVerticesDense(b);
    if (!av || !bv) return false;
    return av->first == bv->first || av->first == bv->second ||
           av->second == bv->first || av->second == bv->second;
}

struct Valence4OppositeResult {
    int edge = kNoDenseIndex;
    bool allQuads = false;
};

struct PairScore {
    int tier = 0;
    float cost = 0.0f;
};

struct RankedEdgePair {
    int tier = 0;
    float cost = 0.0f;
    int firstIdx = -1;
    int secondIdx = -1;
    int minEdge = kNoDenseIndex;
    int maxEdge = kNoDenseIndex;
};

bool PairIsBetter(const RankedEdgePair& a, const RankedEdgePair& b) noexcept {
    if (a.tier != b.tier) return a.tier < b.tier;
    if (a.cost != b.cost) return a.cost < b.cost;
    if (a.minEdge != b.minEdge) return a.minEdge < b.minEdge;
    return a.maxEdge < b.maxEdge;
}

class EdgeLoopMatcher {
public:
    explicit EdgeLoopMatcher(const MeshTopologyCache& topo) : topo_(topo) {}

    bool EdgesInSameFaceFan(int vertex, int edgeA, int edgeB) const {
        const auto facesA = topo_.EdgeFacesDense(edgeA);
        const auto facesB = topo_.EdgeFacesDense(edgeB);
        if (facesA.empty() || facesB.empty())
            return true;

        for (int fa : facesA) {
            for (int fb : facesB) {
                if (fa == fb)
                    return true;
            }
        }

        const auto incidentEdges = topo_.VertexEdgesDense(vertex);
        std::vector<int> stack(facesA.begin(), facesA.end());
        std::vector<int> visited(facesA.begin(), facesA.end());

        auto contains = [](const std::vector<int>& list, int value) {
            return std::find(list.begin(), list.end(), value) != list.end();
        };
        auto isTarget = [&](int face) {
            return std::find(facesB.begin(), facesB.end(), face) != facesB.end();
        };

        while (!stack.empty()) {
            const int currentFace = stack.back();
            stack.pop_back();
            for (int edge : incidentEdges) {
                const auto edgeFaces = topo_.EdgeFacesDense(edge);
                if (std::find(edgeFaces.begin(), edgeFaces.end(), currentFace) == edgeFaces.end())
                    continue;
                for (int nextFace : edgeFaces) {
                    if (isTarget(nextFace))
                        return true;
                    if (!contains(visited, nextFace)) {
                        visited.push_back(nextFace);
                        stack.push_back(nextFace);
                    }
                }
            }
        }
        return false;
    }

    int MatchedContinuation(int vertex, int incomingEdge) {
        const auto incident = topo_.VertexEdgesDense(vertex);
        const size_t valence = incident.size();
        if (valence < 2u)
            return kNoDenseIndex;

        if (valence == 4u && !IsBoundaryEdge(topo_, incomingEdge)) {
            const Valence4OppositeResult opp = FindValence4Opposite(incomingEdge, vertex);
            if (opp.edge != kNoDenseIndex) {
                return EvaluatePair(vertex, incomingEdge, opp.edge).has_value()
                    ? opp.edge
                    : kNoDenseIndex;
            }
        }

        if (valence <= kMaxPairwiseMatchingValence) {
            std::vector<RankedEdgePair> pairs;
            pairs.reserve((valence * (valence - 1u)) / 2u);
            for (size_t i = 0; i < valence; ++i) {
                const int ei = incident[i];
                for (size_t j = i + 1u; j < valence; ++j) {
                    const int ej = incident[j];
                    const std::optional<PairScore> score = EvaluatePair(vertex, ei, ej);
                    if (!score) continue;
                    pairs.push_back({
                        score->tier,
                        score->cost,
                        static_cast<int>(i),
                        static_cast<int>(j),
                        std::min(ei, ej),
                        std::max(ei, ej),
                    });
                }
            }
            if (pairs.empty())
                return kNoDenseIndex;

            std::sort(pairs.begin(), pairs.end(), PairIsBetter);

            std::array<bool, kMaxPairwiseMatchingValence> used{};
            for (const RankedEdgePair& pair : pairs) {
                if (used[static_cast<size_t>(pair.firstIdx)] ||
                    used[static_cast<size_t>(pair.secondIdx)]) {
                    continue;
                }
                used[static_cast<size_t>(pair.firstIdx)] = true;
                used[static_cast<size_t>(pair.secondIdx)] = true;
                const int ea = incident[static_cast<size_t>(pair.firstIdx)];
                const int eb = incident[static_cast<size_t>(pair.secondIdx)];
                if (ea == incomingEdge) return eb;
                if (eb == incomingEdge) return ea;
            }
            return kNoDenseIndex;
        }

        const int bestPartner = BestPartner(vertex, incomingEdge);
        if (bestPartner == kNoDenseIndex)
            return kNoDenseIndex;
        return BestPartner(vertex, bestPartner) == incomingEdge
            ? bestPartner
            : kNoDenseIndex;
    }

private:
    std::optional<Vec3> FaceNormal(int denseFace) {
        const auto cached = faceNormalCache_.find(denseFace);
        if (cached != faceNormalCache_.end())
            return cached->second;

        const auto verts = topo_.FaceVerticesDense(denseFace);
        const size_t n = verts.size();
        if (n < 3u) {
            faceNormalCache_.emplace(denseFace, std::nullopt);
            return std::nullopt;
        }

        Vec3 normal{0.0f, 0.0f, 0.0f};
        float maxEdgeLenSq = 0.0f;
        for (size_t i = 0; i < n; ++i) {
            Vec3 p0, p1;
            if (!topo_.TryVertexPosition(verts[i], p0) ||
                !topo_.TryVertexPosition(verts[(i + 1u) % n], p1)) {
                faceNormalCache_.emplace(denseFace, std::nullopt);
                return std::nullopt;
            }
            normal.x += (p0.y - p1.y) * (p0.z + p1.z);
            normal.y += (p0.z - p1.z) * (p0.x + p1.x);
            normal.z += (p0.x - p1.x) * (p0.y + p1.y);
            maxEdgeLenSq = std::max(maxEdgeLenSq, (p1 - p0).LengthSq());
        }

        const float length = normal.Length();
        if (length <= 1e-12f || length <= 1e-4f * maxEdgeLenSq) {
            faceNormalCache_.emplace(denseFace, std::nullopt);
            return std::nullopt;
        }

        const Vec3 unitNormal = normal / length;
        faceNormalCache_.emplace(denseFace, unitNormal);
        return unitNormal;
    }

    int EdgeWindingInFace(int denseFace, int u, int v) const noexcept {
        const auto verts = topo_.FaceVerticesDense(denseFace);
        const size_t n = verts.size();
        for (size_t i = 0; i < n; ++i) {
            const int a = verts[i];
            const int b = verts[(i + 1u) % n];
            if (a == u && b == v) return 1;
            if (a == v && b == u) return -1;
        }
        return 0;
    }

    std::optional<float> EdgeDihedral(int denseEdge) {
        const auto cached = edgeDihedralCache_.find(denseEdge);
        if (cached != edgeDihedralCache_.end())
            return cached->second;

        const auto faces = topo_.EdgeFacesDense(denseEdge);
        if (faces.size() != 2u) {
            edgeDihedralCache_.emplace(denseEdge, std::nullopt);
            return std::nullopt;
        }

        const auto n0 = FaceNormal(faces[0]);
        const auto n1 = FaceNormal(faces[1]);
        const auto endpoints = topo_.EdgeVerticesDense(denseEdge);
        if (!n0 || !n1 || !endpoints) {
            edgeDihedralCache_.emplace(denseEdge, std::nullopt);
            return std::nullopt;
        }

        const int dir0 = EdgeWindingInFace(faces[0], endpoints->first, endpoints->second);
        const int dir1 = EdgeWindingInFace(faces[1], endpoints->first, endpoints->second);
        if (dir0 == 0 || dir1 == 0 || dir0 == dir1) {
            edgeDihedralCache_.emplace(denseEdge, std::nullopt);
            return std::nullopt;
        }

        const int fromVert = dir0 > 0 ? endpoints->first : endpoints->second;
        const int toVert = dir0 > 0 ? endpoints->second : endpoints->first;
        Vec3 edgeDir;
        if (!TryGetEdgeDirection(topo_, fromVert, toVert, edgeDir)) {
            edgeDihedralCache_.emplace(denseEdge, std::nullopt);
            return std::nullopt;
        }

        const float cosAngle = std::clamp(n0->Dot(*n1), -1.0f, 1.0f);
        const float sinAngle = n0->Cross(*n1).Dot(edgeDir);
        const float dihedral = std::atan2(sinAngle, cosAngle);
        edgeDihedralCache_.emplace(denseEdge, dihedral);
        return dihedral;
    }

    Valence4OppositeResult FindValence4Opposite(int denseEdge, int vertex) const noexcept {
        if (IsBoundaryEdge(topo_, denseEdge))
            return {};
        const auto incident = topo_.VertexEdgesDense(vertex);
        if (incident.size() != 4u)
            return {};
        for (int edge : incident) {
            if (topo_.EdgeFacesDense(edge).size() != 2u)
                return {};
        }

        int oppositeEdge = kNoDenseIndex;
        int oppositeCount = 0;
        for (int edge : incident) {
            if (edge == denseEdge) continue;
            if (!EdgesShareFace(topo_, denseEdge, edge)) {
                oppositeEdge = edge;
                ++oppositeCount;
            }
        }
        if (oppositeCount != 1)
            return {};

        std::array<int, 4> uniqueFaces{};
        size_t uniqueFaceCount = 0u;
        bool allQuads = true;
        for (int edge : incident) {
            for (int face : topo_.EdgeFacesDense(edge)) {
                bool seen = false;
                for (size_t i = 0; i < uniqueFaceCount; ++i) {
                    if (uniqueFaces[i] == face) { seen = true; break; }
                }
                if (seen) continue;
                if (uniqueFaceCount >= 4u) { allQuads = false; break; }
                uniqueFaces[uniqueFaceCount++] = face;
                if (topo_.FaceVerticesDense(face).size() != 4u)
                    allQuads = false;
            }
        }
        if (uniqueFaceCount != 4u)
            allQuads = false;
        return {oppositeEdge, allQuads};
    }

    std::optional<PairScore> EvaluatePair(int vertex, int edgeA, int edgeB) {
        if (edgeA == edgeB) return std::nullopt;
        const size_t facesACount = topo_.EdgeFacesDense(edgeA).size();
        const size_t facesBCount = topo_.EdgeFacesDense(edgeB).size();
        const bool boundaryA = (facesACount == 1u);
        const bool boundaryB = (facesBCount == 1u);
        if (boundaryA != boundaryB) return std::nullopt;
        if ((facesACount == 0u) != (facesBCount == 0u)) return std::nullopt;

        const bool inSameFan = (facesACount == 0u) || EdgesInSameFaceFan(vertex, edgeA, edgeB);
        if (boundaryA && !inSameFan) return std::nullopt;

        const int otherA = OtherEdgeVertex(topo_, edgeA, vertex);
        const int otherB = OtherEdgeVertex(topo_, edgeB, vertex);
        if (otherA < 0 || otherB < 0) return std::nullopt;

        Vec3 dirIn, dirOut;
        if (!TryGetEdgeDirection(topo_, otherA, vertex, dirIn) ||
            !TryGetEdgeDirection(topo_, vertex, otherB, dirOut)) {
            return std::nullopt;
        }

        const float dot = std::clamp(dirIn.Dot(dirOut), -1.0f, 1.0f);

        const Valence4OppositeResult opp = FindValence4Opposite(edgeA, vertex);
        if (opp.edge != kNoDenseIndex) {
            if (edgeB != opp.edge) return std::nullopt;
            const float minDot = opp.allQuads ? kQuadLoopStopDot : kBoundaryStopDot;
            if (dot < minDot) return std::nullopt;
            const float turn = std::acos(dot);
            return PairScore{0, turn * (opp.allQuads ? 0.5f : 1.0f)};
        }

        const float minDot = boundaryA ? kBoundaryStopDot : kInteriorStopDot;
        if (dot < minDot) return std::nullopt;

        const float turn = std::acos(dot);
        float dihedralCost = 0.0f;
        if (!boundaryA && facesACount == 2u && facesBCount == 2u) {
            const auto phiA = EdgeDihedral(edgeA);
            const auto phiB = EdgeDihedral(edgeB);
            if (phiA && phiB) {
                float diff = std::fabs(*phiB - *phiA);
                if (diff > kPi) diff = 2.0f * kPi - diff;
                dihedralCost = kDihedralDiffWeight * diff;
            } else if (phiA.has_value() != phiB.has_value()) {
                dihedralCost = kDegenerateDihedralFallbackCost;
            }
        }

        float faceShareCost = 0.0f;
        if (!boundaryA &&
            topo_.VertexEdgesDense(vertex).size() >= 4u &&
            EdgesShareFace(topo_, edgeA, edgeB)) {
            faceShareCost = kFaceSharingPenalty;
        }

        const float totalCost = turn + dihedralCost + faceShareCost;
        if (!boundaryA && totalCost > kMaxIrregularPairCost)
            return std::nullopt;
        return PairScore{inSameFan ? 0 : 1, totalCost};
    }

    int BestPartner(int vertex, int edge) {
        int bestEdge = kNoDenseIndex;
        PairScore bestScore{std::numeric_limits<int>::max(), std::numeric_limits<float>::max()};
        for (int candidate : topo_.VertexEdgesDense(vertex)) {
            if (candidate == edge) continue;
            const auto score = EvaluatePair(vertex, edge, candidate);
            if (!score) continue;
            if (bestEdge == kNoDenseIndex ||
                score->tier < bestScore.tier ||
                (score->tier == bestScore.tier && score->cost < bestScore.cost) ||
                (score->tier == bestScore.tier && score->cost == bestScore.cost && candidate < bestEdge)) {
                bestEdge = candidate;
                bestScore = *score;
            }
        }
        return bestEdge;
    }

    const MeshTopologyCache& topo_;
    std::unordered_map<int, std::optional<Vec3>> faceNormalCache_;
    std::unordered_map<int, std::optional<float>> edgeDihedralCache_;
};

std::vector<int> CircularSegment(const std::vector<int>& orderedEdges,
                                 size_t from,
                                 size_t to) {
    std::vector<int> result;
    if (orderedEdges.empty() || from >= orderedEdges.size() || to >= orderedEdges.size())
        return result;
    size_t current = from;
    while (true) {
        result.push_back(orderedEdges[current]);
        if (current == to) break;
        current = (current + 1u) % orderedEdges.size();
    }
    return result;
}

bool OrderedEdgesFormClosedChain(const MeshTopologyCache& topo,
                                 const std::vector<int>& orderedEdges) noexcept {
    return orderedEdges.size() >= 3u &&
           DenseEdgesShareVertex(topo, orderedEdges.front(), orderedEdges.back());
}

std::vector<int> ExtractEdgeSegment(const MeshTopologyCache& topo,
                                    const std::vector<int>& orderedEdges,
                                    int startEdge,
                                    int endEdge) {
    const auto startIt = std::find(orderedEdges.begin(), orderedEdges.end(), startEdge);
    const auto endIt = std::find(orderedEdges.begin(), orderedEdges.end(), endEdge);
    if (startIt == orderedEdges.end() || endIt == orderedEdges.end()) return {};
    if (startIt == endIt) return {startEdge};

    const size_t start = static_cast<size_t>(startIt - orderedEdges.begin());
    const size_t end = static_cast<size_t>(endIt - orderedEdges.begin());

    if (!OrderedEdgesFormClosedChain(topo, orderedEdges)) {
        const size_t first = std::min(start, end);
        const size_t last = std::max(start, end);
        return std::vector<int>(
            orderedEdges.begin() + static_cast<std::ptrdiff_t>(first),
            orderedEdges.begin() + static_cast<std::ptrdiff_t>(last + 1u));
    }

    std::vector<int> forward = CircularSegment(orderedEdges, start, end);
    std::vector<int> backward = CircularSegment(orderedEdges, end, start);
    std::reverse(backward.begin(), backward.end());
    return forward.size() <= backward.size() ? std::move(forward) : std::move(backward);
}

struct PickWalkBest {
    int denseIndex = kNoDenseIndex;
    float directionalDot = -std::numeric_limits<float>::max();
    float distanceSq = std::numeric_limits<float>::max();
};

bool ConsiderWalkScreenCandidate(Vec2 direction,
                                 Vec2 sourceScreen,
                                 Vec2 candidateScreen,
                                 int candidateDense,
                                 PickWalkBest& best) noexcept {
    const Vec2 delta = candidateScreen - sourceScreen;
    const float distanceSq = delta.LengthSq();
    if (distanceSq <= 1.0e-8f)
        return false;

    constexpr float kMinDirectionalDot = 0.70710678118f;
    const float directionalDot = delta.Dot(direction) / std::sqrt(distanceSq);
    if (directionalDot + 1.0e-6f < kMinDirectionalDot)
        return false;

    constexpr float kDotTieEpsilon = 1.0e-5f;
    const bool betterDirection = directionalDot > best.directionalDot + kDotTieEpsilon;
    const bool equalDirectionCloser =
        std::fabs(directionalDot - best.directionalDot) <= kDotTieEpsilon &&
        distanceSq < best.distanceSq;
    if (betterDirection || equalDirectionCloser) {
        best.denseIndex = candidateDense;
        best.directionalDot = directionalDot;
        best.distanceSq = distanceSq;
        return true;
    }
    return false;
}

} // namespace

bool MeshTopologyCache::Load(const MeshEditSession& session) {
    valid_ = false;
    vertexIds_.clear();
    vertexPositions_.clear();
    edgeIds_.clear();
    edgeVertices_.clear();
    edgeFaces_.clear();
    faceIds_.clear();
    faceVertices_.clear();
    faceEdges_.clear();
    vertexEdges_.clear();
    vertexFaces_.clear();
    vertexToDense_.clear();
    edgeToDense_.clear();
    faceToDense_.clear();

    if (!session)
        return false;

    // 1. Vertices & Positions
    auto posRes = session.GetPositions();
    if (!posRes)
        return false;
    vertexIds_ = std::move(posRes->vertexIds);
    vertexPositions_ = std::move(posRes->positions);
    vertexPositions_.resize(vertexIds_.size());
    vertexToDense_.reserve(vertexIds_.size());
    for (size_t i = 0; i < vertexIds_.size(); ++i) {
        vertexToDense_[vertexIds_[i]] = static_cast<int>(i);
    }
    vertexEdges_.resize(vertexIds_.size());
    vertexFaces_.resize(vertexIds_.size());

    // 2. Faces
    faceIds_ = session.GetAliveElements(CLAY_MESH_ELEM_FACE);
    faceToDense_.reserve(faceIds_.size());
    faceVertices_.resize(faceIds_.size());
    faceEdges_.resize(faceIds_.size());
    for (size_t i = 0; i < faceIds_.size(); ++i)
        faceToDense_[faceIds_[i]] = static_cast<int>(i);

    // 3. Edges
    edgeIds_ = session.GetAliveElements(CLAY_MESH_ELEM_EDGE);
    edgeToDense_.reserve(edgeIds_.size());
    edgeVertices_.resize(edgeIds_.size(), {kNoDenseIndex, kNoDenseIndex});
    edgeFaces_.resize(edgeIds_.size());
    for (size_t i = 0; i < edgeIds_.size(); ++i)
        edgeToDense_[edgeIds_[i]] = static_cast<int>(i);

    for (size_t i = 0; i < edgeIds_.size(); ++i) {
        const uint32_t edgeId = edgeIds_[i];
        if (auto ev = session.GetEdgeVertices(edgeId)) {
            const auto da = DenseVertex(ev->a);
            const auto db = DenseVertex(ev->b);
            if (da && db) {
                edgeVertices_[i] = {*da, *db};
                vertexEdges_[static_cast<size_t>(*da)].push_back(static_cast<int>(i));
                if (*db != *da)
                    vertexEdges_[static_cast<size_t>(*db)].push_back(static_cast<int>(i));
            }
        }
        const std::vector<uint32_t> eFaces = session.GetEdgeFaces(edgeId);
        edgeFaces_[i].reserve(eFaces.size());
        for (uint32_t fid : eFaces) {
            if (const auto df = DenseFace(fid))
                edgeFaces_[i].push_back(*df);
        }
    }

    for (size_t i = 0; i < faceIds_.size(); ++i) {
        const uint32_t faceId = faceIds_[i];
        const std::vector<uint32_t> fVerts = session.GetFaceVertices(faceId);
        faceVertices_[i].reserve(fVerts.size());
        for (uint32_t vid : fVerts) {
            if (const auto dv = DenseVertex(vid)) {
                faceVertices_[i].push_back(*dv);
                vertexFaces_[static_cast<size_t>(*dv)].push_back(static_cast<int>(i));
            }
        }
        const std::vector<uint32_t> fEdges = session.GetFaceEdges(faceId);
        if (!fEdges.empty()) {
            faceEdges_[i].reserve(fEdges.size());
            for (uint32_t eid : fEdges) {
                if (const auto de = DenseEdge(eid))
                    faceEdges_[i].push_back(*de);
            }
        } else {
            const auto& fv = faceVertices_[i];
            for (size_t k = 0; k < fv.size(); ++k) {
                const int de = FindDenseEdgeBetween(fv[k], fv[(k + 1u) % fv.size()]);
                if (de != kNoDenseIndex)
                    faceEdges_[i].push_back(de);
            }
        }
    }

    for (auto& vf : vertexFaces_) {
        std::sort(vf.begin(), vf.end());
        vf.erase(std::unique(vf.begin(), vf.end()), vf.end());
    }

    valid_ = true;
    return true;
}

std::optional<int> MeshTopologyCache::DenseVertex(uint32_t stableId) const noexcept {
    const auto it = vertexToDense_.find(stableId);
    return it == vertexToDense_.end() ? std::nullopt : std::optional<int>(it->second);
}

std::optional<int> MeshTopologyCache::DenseEdge(uint32_t stableId) const noexcept {
    const auto it = edgeToDense_.find(stableId);
    return it == edgeToDense_.end() ? std::nullopt : std::optional<int>(it->second);
}

std::optional<int> MeshTopologyCache::DenseFace(uint32_t stableId) const noexcept {
    const auto it = faceToDense_.find(stableId);
    return it == faceToDense_.end() ? std::nullopt : std::optional<int>(it->second);
}

uint32_t MeshTopologyCache::VertexIdAt(int dense) const noexcept {
    return (dense >= 0 && static_cast<size_t>(dense) < vertexIds_.size())
        ? vertexIds_[static_cast<size_t>(dense)]
        : CLAY_INVALID_INDEX;
}

uint32_t MeshTopologyCache::EdgeIdAt(int dense) const noexcept {
    return (dense >= 0 && static_cast<size_t>(dense) < edgeIds_.size())
        ? edgeIds_[static_cast<size_t>(dense)]
        : CLAY_INVALID_INDEX;
}

uint32_t MeshTopologyCache::FaceIdAt(int dense) const noexcept {
    return (dense >= 0 && static_cast<size_t>(dense) < faceIds_.size())
        ? faceIds_[static_cast<size_t>(dense)]
        : CLAY_INVALID_INDEX;
}

bool MeshTopologyCache::TryVertexPosition(int denseVertex, Vec3& out) const noexcept {
    if (denseVertex < 0 || static_cast<size_t>(denseVertex) >= vertexPositions_.size())
        return false;
    out = vertexPositions_[static_cast<size_t>(denseVertex)];
    return true;
}

std::optional<std::pair<int, int>> MeshTopologyCache::EdgeVerticesDense(int denseEdge) const noexcept {
    if (denseEdge < 0 || static_cast<size_t>(denseEdge) >= edgeVertices_.size())
        return std::nullopt;
    const auto p = edgeVertices_[static_cast<size_t>(denseEdge)];
    if (p.first < 0 || p.second < 0)
        return std::nullopt;
    return p;
}

std::span<const int> MeshTopologyCache::EdgeFacesDense(int denseEdge) const noexcept {
    if (denseEdge < 0 || static_cast<size_t>(denseEdge) >= edgeFaces_.size())
        return {};
    return edgeFaces_[static_cast<size_t>(denseEdge)];
}

std::span<const int> MeshTopologyCache::VertexEdgesDense(int denseVertex) const noexcept {
    if (denseVertex < 0 || static_cast<size_t>(denseVertex) >= vertexEdges_.size())
        return {};
    return vertexEdges_[static_cast<size_t>(denseVertex)];
}

std::span<const int> MeshTopologyCache::VertexFacesDense(int denseVertex) const noexcept {
    if (denseVertex < 0 || static_cast<size_t>(denseVertex) >= vertexFaces_.size())
        return {};
    return vertexFaces_[static_cast<size_t>(denseVertex)];
}

std::span<const int> MeshTopologyCache::FaceVerticesDense(int denseFace) const noexcept {
    if (denseFace < 0 || static_cast<size_t>(denseFace) >= faceVertices_.size())
        return {};
    return faceVertices_[static_cast<size_t>(denseFace)];
}

std::span<const int> MeshTopologyCache::FaceEdgesDense(int denseFace) const noexcept {
    if (denseFace < 0 || static_cast<size_t>(denseFace) >= faceEdges_.size())
        return {};
    return faceEdges_[static_cast<size_t>(denseFace)];
}

std::vector<int> MeshTopologyCache::AdjacentFacesDense(int denseFace) const {
    std::vector<int> neighbors;
    for (int edge : FaceEdgesDense(denseFace)) {
        for (int face : EdgeFacesDense(edge)) {
            if (face != denseFace &&
                std::find(neighbors.begin(), neighbors.end(), face) == neighbors.end()) {
                neighbors.push_back(face);
            }
        }
    }
    return neighbors;
}

std::optional<Vec3> MeshTopologyCache::EdgeCenterDense(int denseEdge) const noexcept {
    const auto ends = EdgeVerticesDense(denseEdge);
    if (!ends) return std::nullopt;
    Vec3 a, b;
    if (!TryVertexPosition(ends->first, a) || !TryVertexPosition(ends->second, b))
        return std::nullopt;
    return (a + b) * 0.5f;
}

std::optional<Vec3> MeshTopologyCache::FaceCenterDense(int denseFace) const noexcept {
    const auto verts = FaceVerticesDense(denseFace);
    if (verts.empty()) return std::nullopt;
    Vec3 sum{};
    for (int v : verts) {
        Vec3 p;
        if (!TryVertexPosition(v, p)) return std::nullopt;
        sum = sum + p;
    }
    return sum / static_cast<float>(verts.size());
}

int MeshTopologyCache::FindDenseEdgeBetween(int denseA, int denseB) const noexcept {
    for (int edge : VertexEdgesDense(denseA)) {
        const auto ends = EdgeVerticesDense(edge);
        if (!ends) continue;
        if ((ends->first == denseA && ends->second == denseB) ||
            (ends->first == denseB && ends->second == denseA)) {
            return edge;
        }
    }
    return kNoDenseIndex;
}

int MeshTopologyCache::GetOppositeEdge(int denseFace, int denseEdge) const noexcept {
    const auto face = FaceVerticesDense(denseFace);
    if (face.size() != 4u) return kNoDenseIndex;
    const auto ends = EdgeVerticesDense(denseEdge);
    if (!ends) return kNoDenseIndex;

    for (size_t i = 0; i < face.size(); ++i) {
        const int v0 = face[i];
        const int v1 = face[(i + 1u) % face.size()];
        if ((v0 == ends->first && v1 == ends->second) ||
            (v0 == ends->second && v1 == ends->first)) {
            return FindDenseEdgeBetween(face[(i + 2u) % face.size()],
                                        face[(i + 3u) % face.size()]);
        }
    }
    return kNoDenseIndex;
}

int MeshTopologyCache::ClosestFaceEdge(int denseFace, Vec3 localHitPoint) const noexcept {
    float bestDist = std::numeric_limits<float>::max();
    int bestEdge = kNoDenseIndex;
    for (int edge : FaceEdgesDense(denseFace)) {
        const auto mid = EdgeCenterDense(edge);
        if (!mid) continue;
        const float dist = clay::ext::Distance(*mid, localHitPoint);
        if (dist < bestDist) {
            bestDist = dist;
            bestEdge = edge;
        }
    }
    return bestEdge;
}

std::vector<int> MeshTopologyCache::ComputeEdgeLoop(int startDenseEdge) const {
    const auto endpoints = EdgeVerticesDense(startDenseEdge);
    if (!endpoints) return {};
    if (endpoints->first == endpoints->second) return {startDenseEdge};

    EdgeLoopMatcher matcher(*this);
    const int startBackVert = endpoints->first;
    const int startFrontVert = endpoints->second;

    std::unordered_set<int> visitedVertices;
    visitedVertices.insert(startBackVert);
    visitedVertices.insert(startFrontVert);

    std::vector<int> forward;
    bool closedLoop = false;
    int currentEdge = startDenseEdge;
    int currentVert = startFrontVert;
    for (int safety = 0; safety < kMaxLoopWalkSteps; ++safety) {
        const int nextEdge = matcher.MatchedContinuation(currentVert, currentEdge);
        if (nextEdge == kNoDenseIndex) break;
        if (nextEdge == startDenseEdge) {
            closedLoop = true;
            break;
        }
        const int nextVert = OtherEdgeVertex(*this, nextEdge, currentVert);
        if (nextVert < 0) break;
        if (nextVert == startBackVert) {
            if (matcher.MatchedContinuation(startBackVert, nextEdge) == startDenseEdge) {
                forward.push_back(nextEdge);
                closedLoop = true;
            }
            break;
        }
        if (!visitedVertices.insert(nextVert).second) break;
        forward.push_back(nextEdge);
        currentEdge = nextEdge;
        currentVert = nextVert;
    }

    if (closedLoop) {
        std::vector<int> result;
        result.reserve(1u + forward.size());
        result.push_back(startDenseEdge);
        result.insert(result.end(), forward.begin(), forward.end());
        return result;
    }

    const int forwardTipVert = currentVert;
    const int forwardTipEdge = currentEdge;

    std::vector<int> backward;
    currentEdge = startDenseEdge;
    currentVert = startBackVert;
    for (int safety = 0; safety < kMaxLoopWalkSteps; ++safety) {
        const int nextEdge = matcher.MatchedContinuation(currentVert, currentEdge);
        if (nextEdge == kNoDenseIndex || nextEdge == startDenseEdge) break;
        const int nextVert = OtherEdgeVertex(*this, nextEdge, currentVert);
        if (nextVert < 0) break;

        if (nextVert == forwardTipVert &&
            nextEdge != forwardTipEdge &&
            (!forward.empty() || !backward.empty())) {
            const size_t tipFaces = EdgeFacesDense(forwardTipEdge).size();
            const size_t nextFaces = EdgeFacesDense(nextEdge).size();
            const bool tipBoundary = (tipFaces == 1u);
            const bool nextBoundary = (nextFaces == 1u);
            const bool domainMatch =
                (tipBoundary == nextBoundary) && ((tipFaces == 0u) == (nextFaces == 0u));
            const bool fanOk =
                !tipBoundary || matcher.EdgesInSameFaceFan(forwardTipVert, forwardTipEdge, nextEdge);
            const int tipPrevVert = OtherEdgeVertex(*this, forwardTipEdge, forwardTipVert);
            Vec3 tipInDir, nextOutDir;
            if (domainMatch && fanOk && tipPrevVert >= 0 &&
                TryGetEdgeDirection(*this, tipPrevVert, forwardTipVert, tipInDir) &&
                TryGetEdgeDirection(*this, forwardTipVert, currentVert, nextOutDir) &&
                tipInDir.Dot(nextOutDir) >= kBoundaryStopDot) {
                backward.push_back(nextEdge);
            }
            break;
        }

        if (!visitedVertices.insert(nextVert).second) break;
        backward.push_back(nextEdge);
        currentEdge = nextEdge;
        currentVert = nextVert;
    }

    std::vector<int> result;
    result.reserve(backward.size() + 1u + forward.size());
    result.insert(result.end(), backward.rbegin(), backward.rend());
    result.push_back(startDenseEdge);
    result.insert(result.end(), forward.begin(), forward.end());
    return result;
}

std::vector<int> MeshTopologyCache::ComputeEdgeLoopBetween(int startDenseEdge, int endDenseEdge) const {
    const std::vector<int> loop = ComputeEdgeLoop(startDenseEdge);
    return ExtractEdgeSegment(*this, loop, startDenseEdge, endDenseEdge);
}

std::vector<int> MeshTopologyCache::ComputeEdgeRing(int startDenseEdge) const {
    if (!EdgeVerticesDense(startDenseEdge)) return {};
    auto walkDir = [&](int prevFace) {
        std::vector<int> out;
        int currentFace = prevFace;
        int currentCrossing = startDenseEdge;
        for (int safety = 0; safety < kMaxLoopWalkSteps; ++safety) {
            int nextFace = kNoDenseIndex;
            for (int face : EdgeFacesDense(currentCrossing)) {
                if (face != currentFace) { nextFace = face; break; }
            }
            if (nextFace < 0 || FaceVerticesDense(nextFace).size() != 4u) break;
            const int exitEdge = GetOppositeEdge(nextFace, currentCrossing);
            if (exitEdge == kNoDenseIndex || exitEdge == startDenseEdge) break;
            out.push_back(exitEdge);
            currentFace = nextFace;
            currentCrossing = exitEdge;
        }
        return out;
    };

    std::vector<int> result{startDenseEdge};
    const auto faces = EdgeFacesDense(startDenseEdge);
    if (faces.empty()) return result;
    const auto forward = walkDir(kNoDenseIndex);
    result.insert(result.end(), forward.begin(), forward.end());
    if (faces.size() > 1u) {
        const auto backward = walkDir(faces[0]);
        result.insert(result.begin(), backward.rbegin(), backward.rend());
    }
    return result;
}

std::vector<int> MeshTopologyCache::ComputeEdgeRingBetween(int startDenseEdge, int endDenseEdge) const {
    const std::vector<int> ring = ComputeEdgeRing(startDenseEdge);
    return ExtractEdgeSegment(*this, ring, startDenseEdge, endDenseEdge);
}

std::vector<int> MeshTopologyCache::ComputeFaceLoop(int startDenseFace, int dirDenseEdge) const {
    if (FaceVerticesDense(startDenseFace).size() != 4u)
        return {startDenseFace};
    const int oppositeEdge = GetOppositeEdge(startDenseFace, dirDenseEdge);
    if (oppositeEdge == kNoDenseIndex)
        return {startDenseFace};

    auto walkDir = [&](int crossingEdge) {
        std::vector<int> out;
        int currentFace = startDenseFace;
        int currentCrossing = crossingEdge;
        for (int safety = 0; safety < kMaxLoopWalkSteps; ++safety) {
            int nextFace = kNoDenseIndex;
            for (int face : EdgeFacesDense(currentCrossing)) {
                if (face != currentFace) { nextFace = face; break; }
            }
            if (nextFace < 0 || nextFace == startDenseFace || FaceVerticesDense(nextFace).size() != 4u)
                break;
            const int exitEdge = GetOppositeEdge(nextFace, currentCrossing);
            if (exitEdge == kNoDenseIndex) break;
            out.push_back(nextFace);
            currentFace = nextFace;
            currentCrossing = exitEdge;
        }
        return out;
    };

    std::vector<int> result;
    const auto backward = walkDir(dirDenseEdge);
    result.insert(result.end(), backward.rbegin(), backward.rend());
    result.push_back(startDenseFace);
    const auto forward = walkDir(oppositeEdge);
    result.insert(result.end(), forward.begin(), forward.end());
    return result;
}

std::vector<int> MeshTopologyCache::ComputeVertexLoopFromEdge(int denseV1, int denseV2) const {
    const int startEdge = FindDenseEdgeBetween(denseV1, denseV2);
    if (startEdge == kNoDenseIndex) return {denseV1, denseV2};
    const std::vector<int> edgeLoop = ComputeEdgeLoop(startEdge);
    if (edgeLoop.empty()) return {denseV1, denseV2};

    size_t startIndex = 0;
    bool found = false;
    for (size_t i = 0; i < edgeLoop.size(); ++i) {
        if (edgeLoop[i] == startEdge) { startIndex = i; found = true; break; }
    }
    if (!found) return {denseV1, denseV2};

    std::vector<int> vertices{denseV1, denseV2};
    int current = denseV2;
    for (size_t i = 1; i < edgeLoop.size(); ++i) {
        const size_t idx = (startIndex + i) % edgeLoop.size();
        const auto ends = EdgeVerticesDense(edgeLoop[idx]);
        if (!ends) break;
        if (ends->first == current) { current = ends->second; vertices.push_back(current); }
        else if (ends->second == current) { current = ends->first; vertices.push_back(current); }
        else break;
    }

    if (vertices.size() < edgeLoop.size() + 1u) {
        int backCurrent = denseV1;
        for (size_t i = 1; i < edgeLoop.size(); ++i) {
            const size_t idx = (startIndex + edgeLoop.size() - i) % edgeLoop.size();
            const auto ends = EdgeVerticesDense(edgeLoop[idx]);
            if (!ends) break;
            if (ends->first == backCurrent) { backCurrent = ends->second; vertices.insert(vertices.begin(), backCurrent); }
            else if (ends->second == backCurrent) { backCurrent = ends->first; vertices.insert(vertices.begin(), backCurrent); }
            else break;
        }
    }

    if (vertices.size() > 2u && vertices.front() == vertices.back())
        vertices.pop_back();
    return vertices;
}

std::vector<int> MeshTopologyCache::ComputeVertexLoop(int startDenseVertex) const {
    const auto vertexEdges = VertexEdgesDense(startDenseVertex);
    if (vertexEdges.empty())
        return {startDenseVertex};

    std::vector<int> bestLoop;
    for (int edge : vertexEdges) {
        const std::vector<int> edgeLoop = ComputeEdgeLoop(edge);
        if (edgeLoop.empty()) continue;

        std::vector<int> vertices;
        const auto firstEdge = EdgeVerticesDense(edgeLoop[0]);
        if (!firstEdge) continue;

        if (edgeLoop.size() == 1u) {
            vertices = {firstEdge->first, firstEdge->second};
        } else {
            const auto secondEdge = EdgeVerticesDense(edgeLoop[1]);
            if (!secondEdge) continue;
            if (firstEdge->second == secondEdge->first || firstEdge->second == secondEdge->second) {
                vertices.push_back(firstEdge->first);
                vertices.push_back(firstEdge->second);
            } else {
                vertices.push_back(firstEdge->second);
                vertices.push_back(firstEdge->first);
            }
            for (size_t i = 1; i < edgeLoop.size(); ++i) {
                const auto ends = EdgeVerticesDense(edgeLoop[i]);
                if (!ends) break;
                const int prev = vertices.back();
                if (ends->first == prev) vertices.push_back(ends->second);
                else if (ends->second == prev) vertices.push_back(ends->first);
                else break;
            }
        }
        if (vertices.size() > bestLoop.size())
            bestLoop = std::move(vertices);
    }

    if (bestLoop.empty())
        bestLoop.push_back(startDenseVertex);
    return bestLoop;
}

std::vector<int> MeshTopologyCache::ShortestVertexPath(int startDenseVert, int endDenseVert) const {
    if (startDenseVert == endDenseVert) return {startDenseVert};
    std::unordered_map<int, int> parent;
    parent[startDenseVert] = kNoDenseIndex;
    std::queue<int> q;
    q.push(startDenseVert);
    while (!q.empty()) {
        const int v = q.front();
        q.pop();
        if (v == endDenseVert) break;
        for (int edge : VertexEdgesDense(v)) {
            const int nb = OtherEdgeVertex(*this, edge, v);
            if (nb >= 0 && parent.find(nb) == parent.end()) {
                parent[nb] = v;
                q.push(nb);
            }
        }
    }
    if (parent.find(endDenseVert) == parent.end()) return {};
    std::vector<int> path;
    for (int v = endDenseVert; v != kNoDenseIndex; v = parent[v])
        path.push_back(v);
    std::reverse(path.begin(), path.end());
    return path;
}

std::vector<int> MeshTopologyCache::ShortestEdgePath(int startDenseEdge, int endDenseEdge) const {
    if (startDenseEdge == endDenseEdge) return {startDenseEdge};
    std::unordered_map<int, int> parent;
    parent[startDenseEdge] = kNoDenseIndex;
    std::queue<int> q;
    q.push(startDenseEdge);
    while (!q.empty()) {
        const int edge = q.front();
        q.pop();
        if (edge == endDenseEdge) break;
        const auto ends = EdgeVerticesDense(edge);
        if (!ends) continue;
        for (int v : {ends->first, ends->second}) {
            for (int nb : VertexEdgesDense(v)) {
                if (nb != edge && parent.find(nb) == parent.end()) {
                    parent[nb] = edge;
                    q.push(nb);
                }
            }
        }
    }
    if (parent.find(endDenseEdge) == parent.end()) return {};
    std::vector<int> path;
    for (int e = endDenseEdge; e != kNoDenseIndex; e = parent[e])
        path.push_back(e);
    std::reverse(path.begin(), path.end());
    return path;
}

std::vector<int> MeshTopologyCache::ShortestFacePath(int startDenseFace, int endDenseFace) const {
    if (startDenseFace == endDenseFace) return {startDenseFace};
    std::unordered_map<int, int> parent;
    parent[startDenseFace] = kNoDenseIndex;
    std::queue<int> q;
    q.push(startDenseFace);
    while (!q.empty()) {
        const int face = q.front();
        q.pop();
        if (face == endDenseFace) break;
        for (int nb : AdjacentFacesDense(face)) {
            if (parent.find(nb) == parent.end()) {
                parent[nb] = face;
                q.push(nb);
            }
        }
    }
    if (parent.find(endDenseFace) == parent.end()) return {};
    std::vector<int> path;
    for (int f = endDenseFace; f != kNoDenseIndex; f = parent[f])
        path.push_back(f);
    std::reverse(path.begin(), path.end());
    return path;
}

bool PickWalkProjector::ConfigureFromCamera(const ClayViewportCamera& camera) noexcept {
    if (camera.viewport_width <= 0.0f || camera.viewport_height <= 0.0f)
        return false;
    const Vec3 pos(camera.camera_position);
    Vec3 fwd(camera.camera_forward);
    if (fwd.LengthSq() <= 1e-12f)
        return false;
    fwd = fwd.Normalized();
    Vec3 up(camera.camera_up);
    if (up.LengthSq() <= 1e-12f)
        up = {0.0f, 1.0f, 0.0f};
    Vec3 right(camera.camera_right);
    if (right.LengthSq() <= 1e-12f) {
        right = fwd.Cross(up);
        if (right.LengthSq() <= 1e-12f) {
            const Vec3 fallbackUp = std::fabs(fwd.y) > 0.9f ? Vec3{1.0f, 0.0f, 0.0f} : Vec3{0.0f, 1.0f, 0.0f};
            right = fwd.Cross(fallbackUp);
        }
    }
    right = right.Normalized();
    const Vec3 orthoUp = right.Cross(fwd).Normalized();

    const bool ortho = (camera.is_orthographic != CLAY_FALSE);
    const float halfOrtho = (camera.ortho_height > 0.0f) ? (camera.ortho_height * 0.5f) : 1.0f;
    const float fovRad = (std::isfinite(camera.fov_y_radians) && camera.fov_y_radians > 1e-4f && camera.fov_y_radians < kPi)
        ? camera.fov_y_radians
        : (kPi * 0.25f);

    viewportX = camera.viewport_x;
    viewportY = camera.viewport_y;
    viewportW = camera.viewport_width;
    viewportH = camera.viewport_height;
    viewProj = Mat4(camera.view_projection_matrix);
    camPos = pos;
    camRight = right;
    camUp = orthoUp;
    camForward = fwd;
    isOrtho = ortho;
    fovYRadians = fovRad;
    orthoHalfHeight = std::max(1e-6f, halfOrtho);
    useCameraParams = true;
    valid = true;
    return true;
}

void PickWalkProjector::ConfigureFallbackTopXZ() noexcept {
    viewportX = 0.0f;
    viewportY = 0.0f;
    viewportW = 800.0f;
    viewportH = 800.0f;
    camPos = {0.0f, 10.0f, 0.0f};
    camRight = {1.0f, 0.0f, 0.0f};
    camUp = {0.0f, 0.0f, -1.0f};
    camForward = {0.0f, -1.0f, 0.0f};
    isOrtho = true;
    orthoHalfHeight = 5.0f;
    useCameraParams = true;
    valid = true;
}

std::optional<Vec2> PickWalkProjector::ProjectLocal(Vec3 localPos) const noexcept {
    const Vec3 worldPos = world.TransformPoint(localPos);
    if (!valid) {
        return Vec2{worldPos.x, -worldPos.y};
    }
    if (useCameraParams) {
        const Vec3 rel = worldPos - camPos;
        const float z = rel.Dot(camForward);
        const float x = rel.Dot(camRight);
        const float y = rel.Dot(camUp);
        const float aspect = viewportW / std::max(1.0f, viewportH);
        float halfH = orthoHalfHeight;
        if (!isOrtho) {
            if (!std::isfinite(z) || z <= 1e-6f)
                return std::nullopt;
            halfH = z * std::tan(fovYRadians * 0.5f);
        }
        if (!std::isfinite(halfH) || halfH <= 1e-9f)
            return std::nullopt;
        const float halfW = halfH * aspect;
        if (!std::isfinite(halfW) || halfW <= 1e-9f)
            return std::nullopt;
        const float ndcX = x / halfW;
        const float ndcY = y / halfH;
        const Vec2 screen{
            viewportX + (ndcX * 0.5f + 0.5f) * viewportW,
            viewportY + (0.5f - ndcY * 0.5f) * viewportH,
        };
        if (!std::isfinite(screen.x) || !std::isfinite(screen.y))
            return std::nullopt;
        return screen;
    }
    const float cx = viewProj.m[0] * worldPos.x + viewProj.m[4] * worldPos.y + viewProj.m[8] * worldPos.z + viewProj.m[12];
    const float cy = viewProj.m[1] * worldPos.x + viewProj.m[5] * worldPos.y + viewProj.m[9] * worldPos.z + viewProj.m[13];
    const float cw = viewProj.m[3] * worldPos.x + viewProj.m[7] * worldPos.y + viewProj.m[11] * worldPos.z + viewProj.m[15];
    if (cw <= 1e-6f)
        return std::nullopt;
    const Vec2 screen{
        (cx / cw * 0.5f + 0.5f) * viewportW,
        (0.5f - cy / cw * 0.5f) * viewportH,
    };
    if (!std::isfinite(screen.x) || !std::isfinite(screen.y))
        return std::nullopt;
    return screen;
}

int PickWalkVertexDense(const MeshTopologyCache& topo,
                        const PickWalkProjector& proj,
                        Vec2 screenDir,
                        int denseVertex) {
    Vec3 srcLocal;
    if (!topo.TryVertexPosition(denseVertex, srcLocal))
        return denseVertex;
    const auto srcScreen = proj.ProjectLocal(srcLocal);
    if (!srcScreen) return denseVertex;

    PickWalkBest best;
    for (int denseEdge : topo.VertexEdgesDense(denseVertex)) {
        const int cand = OtherEdgeVertex(topo, denseEdge, denseVertex);
        if (cand < 0 || cand == denseVertex) continue;
        Vec3 candLocal;
        if (!topo.TryVertexPosition(cand, candLocal)) continue;
        if (const auto candScreen = proj.ProjectLocal(candLocal))
            ConsiderWalkScreenCandidate(screenDir, *srcScreen, *candScreen, cand, best);
    }
    return best.denseIndex >= 0 ? best.denseIndex : denseVertex;
}

int PickWalkEdgeDense(const MeshTopologyCache& topo,
                      const PickWalkProjector& proj,
                      Vec2 screenDir,
                      int denseEdge) {
    const auto srcLocal = topo.EdgeCenterDense(denseEdge);
    if (!srcLocal) return denseEdge;
    const auto srcScreen = proj.ProjectLocal(*srcLocal);
    if (!srcScreen) return denseEdge;

    std::vector<int> candidates;
    auto addCand = [&](int cand) {
        if (cand < 0 || cand == denseEdge) return;
        if (std::find(candidates.begin(), candidates.end(), cand) == candidates.end())
            candidates.push_back(cand);
    };
    if (const auto ends = topo.EdgeVerticesDense(denseEdge)) {
        for (int e : topo.VertexEdgesDense(ends->first)) addCand(e);
        for (int e : topo.VertexEdgesDense(ends->second)) addCand(e);
    }
    for (int f : topo.EdgeFacesDense(denseEdge))
        addCand(topo.GetOppositeEdge(f, denseEdge));

    PickWalkBest best;
    for (int cand : candidates) {
        const auto candLocal = topo.EdgeCenterDense(cand);
        if (!candLocal) continue;
        if (const auto candScreen = proj.ProjectLocal(*candLocal))
            ConsiderWalkScreenCandidate(screenDir, *srcScreen, *candScreen, cand, best);
    }
    return best.denseIndex >= 0 ? best.denseIndex : denseEdge;
}

int PickWalkFaceDense(const MeshTopologyCache& topo,
                      const PickWalkProjector& proj,
                      Vec2 screenDir,
                      int denseFace) {
    const auto srcLocal = topo.FaceCenterDense(denseFace);
    if (!srcLocal) return denseFace;
    const auto srcScreen = proj.ProjectLocal(*srcLocal);
    if (!srcScreen) return denseFace;

    PickWalkBest best;
    for (int cand : topo.AdjacentFacesDense(denseFace)) {
        if (cand == denseFace) continue;
        const auto candLocal = topo.FaceCenterDense(cand);
        if (!candLocal) continue;
        if (const auto candScreen = proj.ProjectLocal(*candLocal))
            ConsiderWalkScreenCandidate(screenDir, *srcScreen, *candScreen, cand, best);
    }
    return best.denseIndex >= 0 ? best.denseIndex : denseFace;
}

int PickWalkCurvePoint(std::span<const Vec3> localPoints,
                       const std::vector<int32_t>& curveVertexCounts,
                       bool closed,
                       const PickWalkProjector& proj,
                       Vec2 screenDir,
                       int seed) {
    if (seed < 0 || static_cast<size_t>(seed) >= localPoints.size())
        return seed;
    const auto srcScreen = proj.ProjectLocal(localPoints[static_cast<size_t>(seed)]);
    if (!srcScreen) return seed;

    int begin = 0;
    int end = static_cast<int>(localPoints.size());
    for (int32_t count : curveVertexCounts) {
        end = begin + static_cast<int>(count);
        if (seed < end) break;
        begin = end;
    }

    PickWalkBest best;
    for (int step : {-1, 1}) {
        int neighbor = seed + step;
        if (neighbor < begin || neighbor >= end) {
            if (!closed) continue;
            neighbor = neighbor < begin ? end - 1 : begin;
        }
        if (neighbor < 0 || static_cast<size_t>(neighbor) >= localPoints.size())
            continue;
        if (const auto candScreen = proj.ProjectLocal(localPoints[static_cast<size_t>(neighbor)]))
            ConsiderWalkScreenCandidate(screenDir, *srcScreen, *candScreen, neighbor, best);
    }
    return best.denseIndex >= 0 ? best.denseIndex : seed;
}

} // namespace clay::selection_tools
