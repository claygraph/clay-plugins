#include "m1/M1InternalTools.h"

#include <Eigen/Dense>
#include <Eigen/LU>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <queue>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace clay::mesh_modeling::m1 {

namespace {

enum class RelaxFalloffMode {
    Pinned = 0,
    Free = 1,
    Geodesic = 2
};

struct RelaxSettings {
    float amount = 1.0f;
    int32_t iterations = 5;
    bool constrainToSurface = true;
    bool pinBorders = true;
    RelaxFalloffMode falloff = RelaxFalloffMode::Pinned;
    float falloffDistance = 1.0f;

    bool operator==(const RelaxSettings&) const = default;
};

const char* RelaxFalloffLabel(RelaxFalloffMode m) noexcept {
    switch (m) {
        case RelaxFalloffMode::Free: return "Free";
        case RelaxFalloffMode::Geodesic: return "Geodesic";
        case RelaxFalloffMode::Pinned:
        default: return "Pinned";
    }
}

const char* RelaxFalloffToken(RelaxFalloffMode m) noexcept {
    switch (m) {
        case RelaxFalloffMode::Free: return "free";
        case RelaxFalloffMode::Geodesic: return "geodesic";
        case RelaxFalloffMode::Pinned:
        default: return "pinned";
    }
}

RelaxFalloffMode RelaxFalloffFromString(std::string_view s) noexcept {
    if (s == "Free" || s == "free") return RelaxFalloffMode::Free;
    if (s == "Geodesic" || s == "geodesic") return RelaxFalloffMode::Geodesic;
    return RelaxFalloffMode::Pinned;
}

inline Vec3 ToVec3(const Eigen::Vector3d& p) noexcept {
    return {static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())};
}

inline bool EqualVec3Exact(Vec3 a, Vec3 b) noexcept {
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

inline float SmoothstepFalloff(float distance, float radius) noexcept {
    if (!(radius > 0.0f) || distance >= radius)
        return 0.0f;
    if (distance <= 0.0f)
        return 1.0f;
    const float t = std::clamp(1.0f - distance / radius, 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

bool ExtractWorldAffine(const Mat4& world,
                        Eigen::Matrix3d& outLinear,
                        Eigen::Matrix3d& outInverse,
                        Eigen::Vector3d& outOrigin) {
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            outLinear(r, c) = static_cast<double>(world.m[c * 4 + r]);
    outOrigin = Eigen::Vector3d(world.m[12], world.m[13], world.m[14]);
    if (!outLinear.allFinite() || !outOrigin.allFinite())
        return false;
    const Eigen::FullPivLU<Eigen::Matrix3d> lu(outLinear);
    if (!lu.isInvertible())
        return false;
    outInverse = lu.inverse();
    return outInverse.allFinite();
}

std::vector<uint8_t> ComputeEditableMask(const clay::ext::MeshIndexedSnapshot& snap,
                                         const std::vector<uint8_t>& visible) {
    const size_t nVerts = snap.denseVertexIds.size();
    if (visible.size() != nVerts)
        return std::vector<uint8_t>(nVerts, 1u);

    bool anyHidden = false;
    for (uint8_t v : visible) {
        if (v == 0u) {
            anyHidden = true;
            break;
        }
    }
    if (!anyHidden)
        return std::vector<uint8_t>(nVerts, 1u);

    std::vector<uint8_t> editable = visible;
    size_t cursor = 0u;
    for (uint32_t cnt : snap.faceVertexCounts) {
        bool faceHasHidden = false;
        for (uint32_t k = 0; k < cnt; ++k) {
            const uint32_t dv = snap.faceVertexIndices[cursor + k];
            if (dv < nVerts && visible[dv] == 0u) {
                faceHasHidden = true;
                break;
            }
        }
        if (faceHasHidden) {
            for (uint32_t k = 0; k < cnt; ++k) {
                const uint32_t dv = snap.faceVertexIndices[cursor + k];
                if (dv < nVerts)
                    editable[dv] = 0u;
            }
        }
        cursor += cnt;
    }
    return editable;
}

Eigen::Vector3d ClosestTrianglePoint(const Eigen::Vector3d& p,
                                     const Eigen::Vector3d& a,
                                     const Eigen::Vector3d& b,
                                     const Eigen::Vector3d& c) noexcept {
    const Eigen::Vector3d ab = b - a;
    const Eigen::Vector3d ac = c - a;
    const Eigen::Vector3d ap = p - a;
    const double d1 = ab.dot(ap);
    const double d2 = ac.dot(ap);
    if (d1 <= 0.0 && d2 <= 0.0) return a;

    const Eigen::Vector3d bp = p - b;
    const double d3 = ab.dot(bp);
    const double d4 = ac.dot(bp);
    if (d3 >= 0.0 && d4 <= d3) return b;

    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0)
        return a + ab * (d1 / (d1 - d3));

    const Eigen::Vector3d cp = p - c;
    const double d5 = ab.dot(cp);
    const double d6 = ac.dot(cp);
    if (d6 >= 0.0 && d5 <= d6) return c;

    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0)
        return a + ac * (d2 / (d2 - d6));

    const double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && d4 >= d3 && d5 >= d6)
        return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));

    return a + ab * (vb / (va + vb + vc)) + ac * (vc / (va + vb + vc));
}

// Projects relaxed vertices onto the immutable original baseline surface captured on activation.
class LocalSurfaceProjector {
public:
    void Build(const IndexedTopology& topo, const std::vector<Vec3>& positions) {
        triangles_.clear();
        neighbors_.clear();
        vertexOffsets_.assign(positions.size() + 1u, 0u);
        vertexTriangles_.clear();

        auto pushTriIfValid = [&](int32_t v0, int32_t v1, int32_t v2) {
            if (v0 < 0 || v1 < 0 || v2 < 0 ||
                static_cast<size_t>(v0) >= positions.size() ||
                static_cast<size_t>(v1) >= positions.size() ||
                static_cast<size_t>(v2) >= positions.size()) {
                return;
            }
            const Eigen::Vector3d p0(positions[static_cast<size_t>(v0)].x,
                                     positions[static_cast<size_t>(v0)].y,
                                     positions[static_cast<size_t>(v0)].z);
            const Eigen::Vector3d p1(positions[static_cast<size_t>(v1)].x,
                                     positions[static_cast<size_t>(v1)].y,
                                     positions[static_cast<size_t>(v1)].z);
            const Eigen::Vector3d p2(positions[static_cast<size_t>(v2)].x,
                                     positions[static_cast<size_t>(v2)].y,
                                     positions[static_cast<size_t>(v2)].z);
            const Eigen::Vector3d ab = p1 - p0;
            const Eigen::Vector3d ac = p2 - p0;
            if (ab.cross(ac).squaredNorm() <= 1e-24 * ab.squaredNorm() * ac.squaredNorm())
                return;
            triangles_.push_back({v0, v1, v2});
            ++vertexOffsets_[static_cast<size_t>(v0) + 1u];
            ++vertexOffsets_[static_cast<size_t>(v1) + 1u];
            ++vertexOffsets_[static_cast<size_t>(v2) + 1u];
        };

        for (size_t f = 0; f < topo.faceVertexCounts.size(); ++f) {
            const uint32_t cnt = topo.faceVertexCounts[f];
            if (cnt < 3u) continue;
            const uint32_t off = topo.faceOffsets[f];
            if (off + cnt > topo.faceVertexIndices.size()) continue;
            if (cnt == 3u) {
                pushTriIfValid(static_cast<int32_t>(topo.faceVertexIndices[off + 0u]),
                               static_cast<int32_t>(topo.faceVertexIndices[off + 1u]),
                               static_cast<int32_t>(topo.faceVertexIndices[off + 2u]));
            } else if (cnt == 4u) {
                const int32_t i0 = static_cast<int32_t>(topo.faceVertexIndices[off + 0u]);
                const int32_t i1 = static_cast<int32_t>(topo.faceVertexIndices[off + 1u]);
                const int32_t i2 = static_cast<int32_t>(topo.faceVertexIndices[off + 2u]);
                const int32_t i3 = static_cast<int32_t>(topo.faceVertexIndices[off + 3u]);
                const Vec3 p0 = positions[static_cast<size_t>(i0)];
                const Vec3 p1 = positions[static_cast<size_t>(i1)];
                const Vec3 p2 = positions[static_cast<size_t>(i2)];
                const Vec3 p3 = positions[static_cast<size_t>(i3)];
                const Vec3 nA = (p1 - p0).Cross(p2 - p0);
                const Vec3 nB = (p2 - p0).Cross(p3 - p0);
                const float scoreAC = nA.Dot(nB);
                const Vec3 nC = (p1 - p0).Cross(p3 - p0);
                const Vec3 nD = (p2 - p1).Cross(p3 - p1);
                const float scoreBD = nC.Dot(nD);
                if (scoreAC >= scoreBD) {
                    pushTriIfValid(i0, i1, i2);
                    pushTriIfValid(i0, i2, i3);
                } else {
                    pushTriIfValid(i0, i1, i3);
                    pushTriIfValid(i1, i2, i3);
                }
            } else {
                const int32_t v0 = static_cast<int32_t>(topo.faceVertexIndices[off]);
                for (uint32_t k = 1u; k + 1u < cnt; ++k) {
                    pushTriIfValid(v0,
                                   static_cast<int32_t>(topo.faceVertexIndices[off + k]),
                                   static_cast<int32_t>(topo.faceVertexIndices[off + k + 1u]));
                }
            }
        }

        for (size_t i = 1u; i < vertexOffsets_.size(); ++i)
            vertexOffsets_[i] += vertexOffsets_[i - 1u];
        vertexTriangles_.resize(vertexOffsets_.back());
        auto cursor = vertexOffsets_;
        for (size_t i = 0; i < triangles_.size(); ++i) {
            for (int32_t v : triangles_[i])
                vertexTriangles_[cursor[static_cast<size_t>(v)]++] = static_cast<int32_t>(i);
        }

        neighbors_.assign(triangles_.size(), {-1, -1, -1});
        struct EdgeRef { int32_t triangle; int32_t side; int32_t count; };
        std::unordered_map<uint64_t, EdgeRef> edges;
        edges.reserve(triangles_.size() * 2u);
        for (size_t i = 0; i < triangles_.size(); ++i) {
            for (int32_t side = 0; side < 3; ++side) {
                const auto& t = triangles_[i];
                const uint64_t ek = PackDenseEdgeKey(t[static_cast<size_t>(side)],
                                                     t[static_cast<size_t>((side + 1) % 3)]);
                auto [it, inserted] = edges.emplace(ek, EdgeRef{static_cast<int32_t>(i), side, 1});
                if (inserted) continue;
                auto& edge = it->second;
                if (edge.count == 1) {
                    neighbors_[i][static_cast<size_t>(side)] = edge.triangle;
                    neighbors_[static_cast<size_t>(edge.triangle)][static_cast<size_t>(edge.side)] =
                        static_cast<int32_t>(i);
                } else if (edge.count == 2) {
                    const int32_t other =
                        neighbors_[static_cast<size_t>(edge.triangle)][static_cast<size_t>(edge.side)];
                    if (other >= 0) {
                        for (int32_t& nb : neighbors_[static_cast<size_t>(other)]) {
                            if (nb == edge.triangle) nb = -1;
                        }
                    }
                    neighbors_[static_cast<size_t>(edge.triangle)][static_cast<size_t>(edge.side)] = -1;
                }
                ++edge.count;
            }
        }

        visited_.assign(triangles_.size(), 0u);
        queue_.reserve(triangles_.size());
        generation_ = 0u;
    }

    bool Project(int32_t sourceVertex,
                 Vec3 target,
                 const std::vector<Vec3>& positions,
                 Vec3& outProjected) {
        if (sourceVertex < 0 ||
            static_cast<size_t>(sourceVertex) + 1u >= vertexOffsets_.size() ||
            positions.size() + 1u != vertexOffsets_.size() ||
            !IsFiniteVec3(target)) {
            return false;
        }
        const Eigen::Vector3d goal(target.x, target.y, target.z);
        Eigen::Vector3d bestPoint = goal;
        double bestDistance = std::numeric_limits<double>::infinity();
        int32_t bestTriangle = -1;

        auto closest = [&](int32_t triIdx) -> Eigen::Vector3d {
            const auto& t = triangles_[static_cast<size_t>(triIdx)];
            const Vec3& a = positions[static_cast<size_t>(t[0])];
            const Vec3& b = positions[static_cast<size_t>(t[1])];
            const Vec3& c = positions[static_cast<size_t>(t[2])];
            return ClosestTrianglePoint(goal,
                                        Eigen::Vector3d(a.x, a.y, a.z),
                                        Eigen::Vector3d(b.x, b.y, b.z),
                                        Eigen::Vector3d(c.x, c.y, c.z));
        };

        for (size_t i = vertexOffsets_[static_cast<size_t>(sourceVertex)];
             i < vertexOffsets_[static_cast<size_t>(sourceVertex) + 1u]; ++i) {
            const int32_t triIdx = vertexTriangles_[i];
            const Eigen::Vector3d p = closest(triIdx);
            const double distSq = (p - goal).squaredNorm();
            if (distSq < bestDistance) {
                bestDistance = distSq;
                bestPoint = p;
                bestTriangle = triIdx;
            }
        }
        if (bestTriangle < 0)
            return false;

        if (++generation_ == 0u) {
            std::fill(visited_.begin(), visited_.end(), 0u);
            generation_ = 1u;
        }
        queue_.clear();
        queue_.push_back(bestTriangle);
        visited_[static_cast<size_t>(bestTriangle)] = generation_;

        for (size_t head = 0u; head < queue_.size(); ++head) {
            const int32_t triIdx = queue_[head];
            const double distSq = (closest(triIdx) - goal).squaredNorm();
            const double tol = 1e-12 * (std::max)(bestDistance, 1e-30);
            if (distSq > bestDistance + tol)
                continue;
            for (int32_t nb : neighbors_[static_cast<size_t>(triIdx)]) {
                if (nb < 0 || visited_[static_cast<size_t>(nb)] == generation_)
                    continue;
                visited_[static_cast<size_t>(nb)] = generation_;
                const Eigen::Vector3d p = closest(nb);
                const double nextDistSq = (p - goal).squaredNorm();
                if (nextDistSq > bestDistance + tol)
                    continue;
                if (nextDistSq < bestDistance) {
                    bestDistance = nextDistSq;
                    bestPoint = p;
                }
                queue_.push_back(nb);
            }
        }

        const Vec3 proj = ToVec3(bestPoint);
        if (!IsFiniteVec3(proj))
            return false;
        outProjected = proj;
        return true;
    }

private:
    std::vector<std::array<int32_t, 3>> triangles_;
    std::vector<std::array<int32_t, 3>> neighbors_;
    std::vector<size_t> vertexOffsets_;
    std::vector<int32_t> vertexTriangles_;
    std::vector<uint32_t> visited_;
    std::vector<int32_t> queue_;
    uint32_t generation_ = 0u;
};

void RunWorldEdgeDijkstra(const std::vector<int32_t>& seeds,
                          float maxDist,
                          const std::vector<std::vector<int32_t>>& neighbors,
                          const std::vector<uint8_t>& editableMask,
                          const std::vector<Vec3>& worldPos,
                          std::vector<float>& outDistances,
                          std::vector<int32_t>& outTouched) {
    outDistances.assign(worldPos.size(), std::numeric_limits<float>::infinity());
    outTouched.clear();

    using Entry = std::pair<float, int32_t>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> pq;
    for (int32_t s : seeds) {
        if (s < 0 || static_cast<size_t>(s) >= worldPos.size())
            continue;
        if (outDistances[static_cast<size_t>(s)] > 0.0f) {
            outDistances[static_cast<size_t>(s)] = 0.0f;
            pq.emplace(0.0f, s);
        }
    }
    while (!pq.empty()) {
        const auto [d, u] = pq.top();
        pq.pop();
        if (d > outDistances[static_cast<size_t>(u)])
            continue;
        outTouched.push_back(u);
        for (int32_t v : neighbors[static_cast<size_t>(u)]) {
            if (v < 0 || static_cast<size_t>(v) >= worldPos.size() ||
                editableMask[static_cast<size_t>(v)] == 0u) {
                continue;
            }
            const float step = clay::ext::Distance(worldPos[static_cast<size_t>(u)], worldPos[static_cast<size_t>(v)]);
            const float nd = d + step;
            if (nd <= maxDist && nd < outDistances[static_cast<size_t>(v)]) {
                outDistances[static_cast<size_t>(v)] = nd;
                pq.emplace(nd, v);
            }
        }
    }
}

struct RelaxPlanData {
    std::vector<uint32_t> vertices;
    std::vector<int32_t> denseVertices;
    std::vector<Vec3> sourceLocal;
    std::vector<float> weights;
    std::vector<uint8_t> pinned;
    std::vector<Vec3> stencilPos;
    std::vector<std::vector<size_t>> stencilNeighbors;
};

struct RelaxOpState {
    clay::ext::HostContext host{nullptr, nullptr};
    std::string meshPath;

    IndexedTopology topo;
    std::vector<uint8_t> editableMask;
    std::vector<Vec3> allWorldPos;
    Eigen::Matrix3d linearWorld = Eigen::Matrix3d::Identity();
    Eigen::Matrix3d inverseLinearWorld = Eigen::Matrix3d::Identity();
    Eigen::Vector3d originWorld = Eigen::Vector3d::Zero();
    LocalSurfaceProjector projector;

    std::vector<uint32_t> primaryVertIds;
    std::vector<int32_t> primaryDenseVerts;

    RelaxSettings settings;

    RelaxPlanData plan;
    std::vector<Vec3> targetsWorld;

    std::vector<uint32_t> writtenVertIds;
    std::vector<Vec3> writtenSourceLocal;

    std::vector<uint32_t> currentAffectedIds;
    std::vector<Vec3> currentBeforeLocal;
    std::vector<Vec3> currentAfterLocal;

    bool softHeatmapPublished = false;

    ~RelaxOpState() {
        ClearSoftSelectionHeatmap();
    }

    bool PreparePlan(const RelaxSettings& s, RelaxPlanData& outPlan) const {
        outPlan = {};
        if (primaryDenseVerts.empty() || !std::isfinite(s.falloffDistance) || s.falloffDistance < 0.0f)
            return false;

        std::vector<std::pair<int32_t, float>> influenced;
        if (s.falloff == RelaxFalloffMode::Geodesic && s.falloffDistance > 0.0f) {
            std::vector<float> distances;
            std::vector<int32_t> touched;
            RunWorldEdgeDijkstra(primaryDenseVerts, s.falloffDistance, topo.vertexNeighbors,
                                 editableMask, allWorldPos, distances, touched);
            for (int32_t dv : touched) {
                const float w = SmoothstepFalloff(distances[static_cast<size_t>(dv)], s.falloffDistance);
                if (w > 0.0f)
                    influenced.emplace_back(dv, w);
            }
            std::sort(influenced.begin(), influenced.end(), [&](const auto& a, const auto& b) {
                return topo.denseVertexIds[static_cast<size_t>(a.first)] <
                       topo.denseVertexIds[static_cast<size_t>(b.first)];
            });
        } else {
            influenced.reserve(primaryDenseVerts.size());
            for (int32_t dv : primaryDenseVerts)
                influenced.emplace_back(dv, 1.0f);
        }

        const size_t affectedCount = influenced.size();
        outPlan.vertices.reserve(affectedCount);
        outPlan.denseVertices.reserve(affectedCount);
        outPlan.sourceLocal.reserve(affectedCount);
        outPlan.weights.reserve(affectedCount);
        outPlan.pinned.reserve(affectedCount);
        outPlan.stencilPos.reserve(affectedCount * 2u);

        std::unordered_map<int32_t, size_t> slotByDense;
        slotByDense.reserve(affectedCount * 2u);

        for (const auto& [dv, w] : influenced) {
            const uint32_t vid = topo.denseVertexIds[static_cast<size_t>(dv)];
            slotByDense.emplace(dv, outPlan.vertices.size());
            outPlan.vertices.push_back(vid);
            outPlan.denseVertices.push_back(dv);
            outPlan.sourceLocal.push_back(topo.positions[static_cast<size_t>(dv)]);
            const auto& nbs = topo.vertexNeighbors[static_cast<size_t>(dv)];
            bool selBorder = false;
            if (s.falloff == RelaxFalloffMode::Pinned) {
                for (int32_t nb : nbs) {
                    if (!std::binary_search(primaryVertIds.begin(), primaryVertIds.end(),
                                            topo.denseVertexIds[static_cast<size_t>(nb)])) {
                        selBorder = true;
                        break;
                    }
                }
            }
            const bool isPinned = selBorder || (s.pinBorders && topo.isBorderVertex[static_cast<size_t>(dv)] != 0u);
            outPlan.pinned.push_back(isPinned ? 1u : 0u);
            outPlan.weights.push_back(isPinned ? 0.0f : w);
            outPlan.stencilPos.push_back(allWorldPos[static_cast<size_t>(dv)]);
        }

        outPlan.stencilNeighbors.resize(affectedCount);
        for (size_t i = 0; i < affectedCount; ++i) {
            for (int32_t nb : topo.vertexNeighbors[static_cast<size_t>(outPlan.denseVertices[i])]) {
                const auto [it, inserted] = slotByDense.emplace(nb, outPlan.stencilPos.size());
                if (inserted)
                    outPlan.stencilPos.push_back(allWorldPos[static_cast<size_t>(nb)]);
                outPlan.stencilNeighbors[i].push_back(it->second);
            }
            std::sort(outPlan.stencilNeighbors[i].begin(), outPlan.stencilNeighbors[i].end());
        }
        return true;
    }

    static bool BuildTargets(const RelaxPlanData& p, int32_t iterations, std::vector<Vec3>& outTargets) {
        const size_t affectedCount = p.vertices.size();
        const int32_t iters = std::clamp(iterations, 1, 100);
        std::vector<Vec3> current = p.stencilPos;
        std::vector<Vec3> next = current;

        for (int32_t iter = 0; iter < iters; ++iter) {
            for (double factor : {0.5, -0.53}) {
                for (size_t i = 0; i < affectedCount; ++i) {
                    next[i] = current[i];
                    if (p.pinned[i] != 0u || p.stencilNeighbors[i].empty())
                        continue;
                    double sx = 0.0, sy = 0.0, sz = 0.0;
                    for (size_t nb : p.stencilNeighbors[i]) {
                        sx += current[nb].x;
                        sy += current[nb].y;
                        sz += current[nb].z;
                    }
                    const double deg = static_cast<double>(p.stencilNeighbors[i].size());
                    next[i] = {
                        static_cast<float>(current[i].x + factor * (sx / deg - current[i].x)),
                        static_cast<float>(current[i].y + factor * (sy / deg - current[i].y)),
                        static_cast<float>(current[i].z + factor * (sz / deg - current[i].z)),
                    };
                    if (!IsFiniteVec3(next[i]))
                        return false;
                }
                current.swap(next);
            }
        }
        outTargets.assign(current.begin(), current.begin() + static_cast<std::ptrdiff_t>(affectedCount));
        return true;
    }

    bool Evaluate(const RelaxPlanData& p,
                  const RelaxSettings& s,
                  const std::vector<Vec3>& targets,
                  std::vector<Vec3>& outFinalLocal) {
        const size_t affectedCount = p.vertices.size();
        if (targets.size() != affectedCount)
            return false;
        outFinalLocal = p.sourceLocal;
        for (size_t i = 0; i < affectedCount; ++i) {
            const Vec3 start = p.stencilPos[i];
            const Vec3 target = targets[i];
            const double w = static_cast<double>(s.amount) * static_cast<double>(p.weights[i]);
            if (w == 0.0 || EqualVec3Exact(start, target))
                continue;
            const Vec3 blendedWorld{
                static_cast<float>(start.x + (static_cast<double>(target.x) - start.x) * w),
                static_cast<float>(start.y + (static_cast<double>(target.y) - start.y) * w),
                static_cast<float>(start.z + (static_cast<double>(target.z) - start.z) * w),
            };
            if (!IsFiniteVec3(blendedWorld))
                return false;
            const Eigen::Vector3d lp =
                inverseLinearWorld * (Eigen::Vector3d(blendedWorld.x, blendedWorld.y, blendedWorld.z) - originWorld);
            Vec3 localTarget = ToVec3(lp);
            if (!IsFiniteVec3(localTarget))
                return false;
            if (s.constrainToSurface) {
                Vec3 projected = localTarget;
                if (projector.Project(p.denseVertices[i], localTarget, topo.positions, projected) &&
                    IsFiniteVec3(projected)) {
                    localTarget = projected;
                }
            }
            outFinalLocal[i] = localTarget;
        }
        return true;
    }

    void UpdateSoftSelectionHeatmap() {
        clay::ext::Selection sel(host);
        if (!sel) return;
        if (settings.falloff != RelaxFalloffMode::Geodesic) {
            ClearSoftSelectionHeatmap();
            return;
        }
        sel.SetSoftSelectionWeights(plan.vertices, plan.weights, meshPath.c_str());
        softHeatmapPublished = true;
    }

    void ClearSoftSelectionHeatmap() {
        if (!softHeatmapPublished) return;
        softHeatmapPublished = false;
        clay::ext::Selection sel(host);
        if (sel)
            sel.SetSoftSelectionWeights({}, {}, meshPath.c_str());
    }

    bool WritePreview(const RelaxPlanData& nextPlan,
                      const RelaxSettings& nextSettings,
                      const std::vector<Vec3>& nextTargets,
                      bool finalize) {
        std::vector<Vec3> evaluatedLocal;
        if (!Evaluate(nextPlan, nextSettings, nextTargets, evaluatedLocal))
            return false;

        std::vector<uint32_t> writeIds = nextPlan.vertices;
        std::vector<Vec3> writePos = evaluatedLocal;
        writePos.reserve(nextPlan.vertices.size() + writtenVertIds.size());

        for (size_t i = 0, j = 0; i < writtenVertIds.size(); ++i) {
            while (j < nextPlan.vertices.size() && nextPlan.vertices[j] < writtenVertIds[i])
                ++j;
            if (j < nextPlan.vertices.size() && nextPlan.vertices[j] == writtenVertIds[i])
                continue;
            writeIds.push_back(writtenVertIds[i]);
            writePos.push_back(writtenSourceLocal[i]);
        }

        if (!writeIds.empty()) {
            clay::ext::MeshEdit meshEdit(host);
            if (!meshEdit) return false;
            auto sessionRes = meshEdit.BeginEdit(
                meshPath.c_str(), "Relax",
                finalize ? CLAY_MESH_EDIT_INTENT_FINALIZE_DEFORM : CLAY_MESH_EDIT_INTENT_INTERACTIVE_DEFORM,
                finalize ? CLAY_MESH_RENDER_FINAL_POSITIONS : CLAY_MESH_RENDER_INTERACTIVE_POSITIONS);
            if (!sessionRes) return false;
            auto& session = sessionRes.Value();
            if (!session.SetVertexPositionsSparse(writeIds, writePos).Ok() || !session.Commit().Ok())
                return false;
        }

        currentAffectedIds = nextPlan.vertices;
        currentBeforeLocal = nextPlan.sourceLocal;
        currentAfterLocal = std::move(evaluatedLocal);
        writtenVertIds = nextPlan.vertices;
        writtenSourceLocal = nextPlan.sourceLocal;
        return true;
    }

    bool RestoreAllSource(bool finalize) {
        ClearSoftSelectionHeatmap();
        if (writtenVertIds.empty()) return true;
        clay::ext::MeshEdit meshEdit(host);
        if (!meshEdit) return false;
        auto sessionRes = meshEdit.BeginEdit(
            meshPath.c_str(), "Relax",
            finalize ? CLAY_MESH_EDIT_INTENT_FINALIZE_DEFORM : CLAY_MESH_EDIT_INTENT_INTERACTIVE_DEFORM,
            finalize ? CLAY_MESH_RENDER_FINAL_POSITIONS : CLAY_MESH_RENDER_INTERACTIVE_POSITIONS);
        if (!sessionRes) return false;
        auto& session = sessionRes.Value();
        const bool ok = session.SetVertexPositionsSparse(writtenVertIds, writtenSourceLocal).Ok() &&
                        session.Commit().Ok();
        writtenVertIds.clear();
        writtenSourceLocal.clear();
        return ok;
    }
};

struct RelaxToolState {
    bool startedOp = false;
};

} // namespace

bool RegisterRelaxTool(const clay::ext::HostContext& host,
                       clay::ext::ToolsRegistry& registry,
                       std::string& outError) {
    clay::ext::ViewportToolSpec<RelaxToolState> spec;
    spec.toolId = "relax";
    spec.displayName = "Relax";
    spec.category = "MeshEditing";
    spec.domainId = "scene3d";
    spec.order = 211;
    spec.flags = CLAY_TOOL_FLAG_REQUIRES_OBJECT |
                 CLAY_TOOL_FLAG_REQUIRES_COMPONENT_SELECTION |
                 CLAY_TOOL_FLAG_STANDARD_APPLY_CANCEL_FOOTER |
                 CLAY_TOOL_FLAG_PARTICIPATES_IN_EDIT_OPERATIONS |
                 CLAY_TOOL_FLAG_SOURCE_MESH_EDITING;
    spec.contextualHelpBody =
        "Smooths selected vertices using volume-preserving Taubin relaxation with optional surface projection and geodesic falloff.";

    spec.onActivate = [host](RelaxToolState& st, const clay::ext::ToolHost& toolHost) {
        st.startedOp = false;
        GetModelingHost().hotState.lastToolId = "relax";
        if (toolHost.IsEditOperationActive() && !toolHost.AcceptEditOperation())
            return;

        clay::ext::Selection sel(host);
        clay::ext::MeshEdit meshEdit(host);
        clay::ext::Scene scene(host);
        if (!sel || !meshEdit) {
            toolHost.ActivateTool("select");
            return;
        }

        const std::string meshPath = sel.ActiveObject();
        const ClaySelectionMode mode = sel.Mode();
        if (meshPath.empty()) {
            toolHost.SetStatus("No editable mesh selected.", CLAY_SEVERITY_WARNING);
            toolHost.ActivateTool("select");
            return;
        }
        if (auto editRes = meshEdit.EnsureMeshEditable(meshPath.c_str()); !editRes) {
            const std::string msg = ExtractReadableError(editRes.Message());
            toolHost.SetStatus(msg.empty() ? "No editable mesh selected." : msg.c_str(), CLAY_SEVERITY_WARNING);
            toolHost.ActivateTool("select");
            return;
        }

        Mat4 world = Mat4::Identity();
        if (scene) {
            if (auto w = scene.GetWorldMatrix(nullptr, meshPath.c_str()))
                world = *w;
        }

        Eigen::Matrix3d linear, inverse;
        Eigen::Vector3d origin;
        if (!ExtractWorldAffine(world, linear, inverse, origin)) {
            toolHost.SetStatus("Relax requires a finite, invertible object transform.", CLAY_SEVERITY_WARNING);
            toolHost.ActivateTool("select");
            return;
        }

        auto snapRes = meshEdit.ReadMeshTopology(meshPath.c_str(), false);
        if (!snapRes || snapRes->Empty()) {
            toolHost.SetStatus(snapRes.Message().empty() ? "Active mesh has no geometry." : snapRes.Message().c_str(),
                               CLAY_SEVERITY_WARNING);
            toolHost.ActivateTool("select");
            return;
        }
        const auto& snap = *snapRes;

        auto opState = std::make_shared<RelaxOpState>();
        opState->host = host;
        opState->meshPath = meshPath;
        opState->linearWorld = linear;
        opState->inverseLinearWorld = inverse;
        opState->originWorld = origin;
        opState->topo = BuildIndexedTopology(snap);
        const std::vector<uint8_t> visible =
            ReadVertexVisibility(host, meshPath, opState->topo.denseVertexIds);
        opState->editableMask = ComputeEditableMask(snap, visible);

        const size_t n = opState->topo.positions.size();
        opState->allWorldPos.resize(n);
        for (size_t v = 0; v < n; ++v) {
            const Vec3 lp = opState->topo.positions[v];
            const Eigen::Vector3d wp = linear * Eigen::Vector3d(lp.x, lp.y, lp.z) + origin;
            opState->allWorldPos[v] = ToVec3(wp);
            if (!IsFiniteVec3(opState->allWorldPos[v])) {
                toolHost.SetStatus("Relax requires finite vertex positions.", CLAY_SEVERITY_WARNING);
                toolHost.ActivateTool("select");
                return;
            }
        }
        opState->projector.Build(opState->topo, opState->topo.positions);

        const auto selectedDense = CollectSelectedDenseVertices(host, meshPath, opState->topo, mode);
        if (selectedDense.empty()) {
            toolHost.SetStatus("Select mesh vertices to relax.", CLAY_SEVERITY_WARNING);
            toolHost.ActivateTool("select");
            return;
        }

        std::vector<std::pair<uint32_t, int32_t>> selectedPairs;
        selectedPairs.reserve(selectedDense.size());
        for (int32_t dv : selectedDense) {
            if (dv < 0 || static_cast<size_t>(dv) >= n)
                continue;
            if (opState->editableMask[static_cast<size_t>(dv)] == 0u) {
                toolHost.SetStatus("Relax includes a vertex outside the editable component isolation.",
                                   CLAY_SEVERITY_WARNING);
                toolHost.ActivateTool("select");
                return;
            }
            selectedPairs.emplace_back(opState->topo.denseVertexIds[static_cast<size_t>(dv)], dv);
        }
        std::sort(selectedPairs.begin(), selectedPairs.end());
        selectedPairs.erase(std::unique(selectedPairs.begin(), selectedPairs.end()), selectedPairs.end());
        if (selectedPairs.empty()) {
            toolHost.SetStatus("Select mesh vertices to relax.", CLAY_SEVERITY_WARNING);
            toolHost.ActivateTool("select");
            return;
        }

        Eigen::Vector3d centerAccum = Eigen::Vector3d::Zero();
        opState->primaryVertIds.reserve(selectedPairs.size());
        opState->primaryDenseVerts.reserve(selectedPairs.size());
        for (const auto& [vid, dv] : selectedPairs) {
            opState->primaryVertIds.push_back(vid);
            opState->primaryDenseVerts.push_back(dv);
            const Vec3 wp = opState->allWorldPos[static_cast<size_t>(dv)];
            centerAccum += Eigen::Vector3d(wp.x, wp.y, wp.z);
        }
        centerAccum /= static_cast<double>(selectedPairs.size());
        const Vec3 pivotWorld = ToVec3(centerAccum);

        clay::ext::EditOpSpec opSpec;
        opSpec.name = "Relax";
        opSpec.commitCommandId = "mesh.relax";
        opSpec.ownerPrimPath = opState->meshPath;
        opSpec.sourcePivotWorld = pivotWorld;
        opSpec.sourcePlaneWorld = Quat::Identity();
        opSpec.sourceNormalWorld = Quat::Identity();

        opSpec.onBegin = [opState](const clay::ext::ToolHost&) -> bool {
            RelaxPlanData nextPlan;
            std::vector<Vec3> nextTargets;
            if (!opState->PreparePlan(opState->settings, nextPlan) ||
                !RelaxOpState::BuildTargets(nextPlan, opState->settings.iterations, nextTargets) ||
                !opState->WritePreview(nextPlan, opState->settings, nextTargets, false)) {
                return false;
            }
            opState->plan = std::move(nextPlan);
            opState->targetsWorld = std::move(nextTargets);
            opState->UpdateSoftSelectionHeatmap();
            return true;
        };

        opSpec.onAccept = [opState](const clay::ext::ToolHost&) -> bool {
            opState->ClearSoftSelectionHeatmap();

            bool anyChanged = false;
            for (size_t i = 0; i < opState->currentBeforeLocal.size() && i < opState->currentAfterLocal.size(); ++i) {
                if (!EqualVec3Exact(opState->currentAfterLocal[i], opState->currentBeforeLocal[i])) {
                    anyChanged = true;
                    break;
                }
            }
            if (!anyChanged) {
                (void)opState->RestoreAllSource(true);
                return true;
            }
            clay::ext::MeshEdit me(opState->host);
            if (!me) return false;
            return me.CommitVertexDeformStroke(
                opState->meshPath.c_str(), "Relax",
                opState->currentAffectedIds,
                opState->currentBeforeLocal,
                opState->currentAfterLocal).Ok();
        };

        opSpec.onCancelPreview = [opState](const clay::ext::ToolHost&) {
            (void)opState->RestoreAllSource(true);
        };

        opSpec.describeCommit = [opState](clay::ext::EditOpCommitData& out) {
            out.commandId = "mesh.relax";
            Json args = Json::Object({
                {"meshId", opState->meshPath},
                {"vertexIds", JsonUint32Array(opState->primaryVertIds)},
                {"amount", static_cast<double>(opState->settings.amount)},
                {"iterations", static_cast<int64_t>(opState->settings.iterations)},
                {"pinBorders", opState->settings.pinBorders},
                {"constrainToSurface", opState->settings.constrainToSurface},
                {"falloff", RelaxFalloffToken(opState->settings.falloff)},
                {"falloffDistance", static_cast<double>(opState->settings.falloffDistance)}
            });
            out.argsJson = args.Dump();
        };

        opSpec.collectOptions = [opState](std::vector<clay::ext::ToolOptionValue>& opts) {
            opts.push_back(MakeFloatSliderOption(
                "amount", "Amount", opState->settings.amount, 0.0f, 1.0f, 1.0f,
                "0 restores the original positions; 1 applies the full relaxation, tapered by falloff.",
                CLAY_TOOL_OPT_FLAG_NO_PERSIST));
            opts.push_back(MakeIntDragOption(
                "iterations", "Iterations", opState->settings.iterations, 1, 100, 5,
                "Paired neighbor-smoothing passes, recomputed from the original mesh.",
                CLAY_TOOL_OPT_FLAG_NO_PERSIST));
            {
                auto opt = MakeToggleOption(
                    "constrainToSurface", "Constrain to Surface", opState->settings.constrainToSurface,
                    "Keep relaxed vertices on connected original surface triangles. Disable to smooth the mesh's shape.",
                    CLAY_TOOL_OPT_FLAG_HAS_DEFAULT | CLAY_TOOL_OPT_FLAG_NO_PERSIST);
                opt.defaultValue = 1.0f;
                opts.push_back(std::move(opt));
            }
            {
                auto opt = MakeToggleOption(
                    "pinBorders", "Pin Mesh Borders", opState->settings.pinBorders,
                    "Keep vertices on physical open mesh borders fixed, including vertices reached by falloff.",
                    CLAY_TOOL_OPT_FLAG_HAS_DEFAULT | CLAY_TOOL_OPT_FLAG_NO_PERSIST);
                opt.defaultValue = 1.0f;
                opts.push_back(std::move(opt));
            }
            opts.push_back(MakeLabelOption("selectionBorderFalloff", "Selection Border Falloff"));
            {
                auto opt = MakeEnumOption(
                    "falloff", "", RelaxFalloffLabel(opState->settings.falloff),
                    {"Pinned", "Free", "Geodesic"}, true,
                    "Geodesic spreads relaxation along attached geometry using the transform tools' smooth falloff.",
                    CLAY_TOOL_OPT_FLAG_HAS_DEFAULT | CLAY_TOOL_OPT_FLAG_NO_PERSIST);
                opt.defaultValue = 0.0f;
                opt.enumTooltips = {
                    "Keep selected vertices on the selection border fixed so relaxation stays inside the selection.",
                    "Allow selected border vertices to move freely against unselected neighbors.",
                    "Spread relaxation beyond the selection along attached mesh edges using smooth falloff."
                };
                opts.push_back(std::move(opt));
            }
            if (opState->settings.falloff == RelaxFalloffMode::Geodesic) {
                opts.push_back(MakeFloatDragMinOption(
                    "falloffDistance", "Distance", opState->settings.falloffDistance, 0.0f, 1.0f, 0.02f,
                    "Influence distance along original mesh edges in world-space stage units. The viewport colors show relative influence.",
                    CLAY_TOOL_OPT_FLAG_NO_PERSIST));
            }
        };

        opSpec.onOptionChanged = [opState](const std::string& id, const ClayToolOptionDesc& val,
                                           bool committed, const clay::ext::ToolHost&) {
            if (committed)
                return;
            RelaxSettings next = opState->settings;
            if (id == "amount" && std::isfinite(val.float_value)) {
                next.amount = std::clamp(val.float_value, 0.0f, 1.0f);
            } else if (id == "iterations") {
                next.iterations = std::clamp(val.int_value, 1, 100);
            } else if (id == "constrainToSurface") {
                next.constrainToSurface = (val.bool_value != CLAY_FALSE);
            } else if (id == "pinBorders") {
                next.pinBorders = (val.bool_value != CLAY_FALSE);
            } else if (id == "falloff" && val.string_value) {
                next.falloff = RelaxFalloffFromString(val.string_value);
            } else if (id == "falloffDistance" && std::isfinite(val.float_value)) {
                next.falloffDistance = (std::max)(0.0f, val.float_value);
            } else {
                return;
            }
            if (next == opState->settings)
                return;

            const bool influenceChanged =
                next.falloff != opState->settings.falloff ||
                next.falloffDistance != opState->settings.falloffDistance ||
                next.pinBorders != opState->settings.pinBorders;
            RelaxPlanData replacementPlan;
            if (influenceChanged && !opState->PreparePlan(next, replacementPlan))
                return;
            const RelaxPlanData& activePlan = influenceChanged ? replacementPlan : opState->plan;

            const bool targetsChanged = influenceChanged || next.iterations != opState->settings.iterations;
            std::vector<Vec3> replacementTargets;
            if (targetsChanged && !RelaxOpState::BuildTargets(activePlan, next.iterations, replacementTargets))
                return;
            const std::vector<Vec3>& activeTargets = targetsChanged ? replacementTargets : opState->targetsWorld;

            if (!opState->WritePreview(activePlan, next, activeTargets, false))
                return;

            opState->settings = next;
            if (influenceChanged) opState->plan = std::move(replacementPlan);
            if (targetsChanged) opState->targetsWorld = std::move(replacementTargets);
            if (influenceChanged) opState->UpdateSoftSelectionHeatmap();
        };

        std::string opErr;
        if (!toolHost.BeginEditOperation(std::move(opSpec), &opErr)) {
            if (!opErr.empty()) toolHost.SetStatus(opErr.c_str(), CLAY_SEVERITY_WARNING);
            toolHost.ActivateTool("select");
            return;
        }
        st.startedOp = true;
    };

    spec.canDeactivate = [host](const RelaxToolState&) -> bool {
        return AcceptActiveEditOperationIfNeeded(host);
    };

    spec.onDeactivate = [](RelaxToolState& st, const clay::ext::ToolHost& toolHost) {
        if (toolHost.IsEditOperationActive())
            (void)toolHost.AcceptEditOperation();
        st.startedOp = false;
    };

    spec.onUpdate = [](RelaxToolState& st, const clay::ext::ToolHost& toolHost) {
        if (st.startedOp && !toolHost.IsEditOperationActive()) {
            st.startedOp = false;
            toolHost.ActivateTool("select");
        }
    };

    spec.onKeyDown = [](RelaxToolState&, ClayKeyCode key, uint32_t,
                        const ClayViewportCamera&,
                        const clay::ext::ToolHost& toolHost) -> bool {
        if (key == CLAY_KEY_ESCAPE) {
            (void)toolHost.InvokeStandardToolAction("cancel");
            return true;
        }
        if (key == CLAY_KEY_ENTER || key == CLAY_KEY_KP_ENTER) {
            (void)toolHost.InvokeStandardToolAction("apply");
            return true;
        }
        return false;
    };

    return registry.RegisterTool(host, std::move(spec), outError);
}

} // namespace clay::mesh_modeling::m1
