#include "commands/ModelingCommands.h"
#include "commands/ModelingCommandHelpers.h"
#include "m1/M1ToolsRegistration.h"

#include <clay_ext/clay_ext.hpp>

#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <set>
#include <span>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace clay::mesh_modeling {
namespace {

using clay::ext::CommandOutcome;
using clay::ext::CommandSpec;
using clay::ext::HostContext;
using clay::ext::MeshEdit;
using clay::ext::MeshEditSession;
using clay::ext::MeshExtrudeOutcome;
using clay::ext::MeshIndexedSnapshot;
using clay::ext::MeshKernels;
using clay::ext::Scene;
using clay::ext::Selection;

constexpr int kMaxExtrudeDivisions = 64;

Vec3 ProjectToPlane(Vec3 value, Vec3 normal) noexcept {
    return value - normal * value.Dot(normal);
}

void BuildTangentBasis(Vec3 normal, Vec3& outU, Vec3& outV) noexcept {
    normal = NormalizeOr(normal, {0.0f, 1.0f, 0.0f});
    const Vec3 ref = (std::fabs(normal.y) < 0.9f) ? Vec3{0.0f, 1.0f, 0.0f} : Vec3{1.0f, 0.0f, 0.0f};
    outU = NormalizeOr(ref.Cross(normal), {1.0f, 0.0f, 0.0f});
    outV = NormalizeOr(normal.Cross(outU), {0.0f, 0.0f, 1.0f});
}

float Cross2(Vec2 a, Vec2 b) noexcept {
    return a.Cross(b);
}

float LocalInsetAmountForWorldDistance(float worldAmount,
                                       Vec3 localDirection,
                                       const Mat4& meshTransform) noexcept {
    const float lenSq = localDirection.LengthSq();
    if (lenSq <= 1.0e-12f)
        return worldAmount;
    const Vec3 localUnit = localDirection * (1.0f / std::sqrt(lenSq));
    const float worldScale = meshTransform.TransformVector(localUnit).Length();
    return worldScale > 1.0e-8f ? (worldAmount / worldScale) : worldAmount;
}

struct SnapshotMeshView {
    std::vector<Vec3> positions;
    std::vector<uint32_t> denseVertexIds;
    std::vector<uint32_t> denseFaceIds;
    std::vector<std::vector<int>> faces;
    std::vector<std::vector<int>> vertexFaces;
    std::vector<std::vector<int>> vertexNeighbors;
    std::unordered_map<uint32_t, int> denseVertexById;
    std::unordered_map<uint32_t, int> denseFaceById;

    static SnapshotMeshView Build(const MeshIndexedSnapshot& snap) {
        SnapshotMeshView view;
        const size_t nv = snap.positions.size();
        const size_t nf = snap.faceVertexCounts.size();
        view.positions = snap.positions;
        view.denseVertexIds = snap.denseVertexIds;
        view.denseFaceIds = snap.denseFaceIds;
        view.denseVertexById = BuildDenseVertexMap(snap);
        view.denseFaceById = BuildDenseFaceMap(snap);

        view.faces.resize(nf);
        view.vertexFaces.resize(nv);
        view.vertexNeighbors.resize(nv);

        size_t cursor = 0u;
        for (size_t f = 0; f < nf; ++f) {
            const uint32_t cnt = snap.faceVertexCounts[f];
            if (cursor + cnt > snap.faceVertexIndices.size())
                break;
            auto& loop = view.faces[f];
            loop.reserve(cnt);
            for (uint32_t k = 0; k < cnt; ++k) {
                const int dv = static_cast<int>(snap.faceVertexIndices[cursor + k]);
                loop.push_back(dv);
                if (dv >= 0 && static_cast<size_t>(dv) < nv)
                    view.vertexFaces[static_cast<size_t>(dv)].push_back(static_cast<int>(f));
            }
            for (size_t k = 0; k < loop.size(); ++k) {
                const int a = loop[k];
                const int b = loop[(k + 1u) % loop.size()];
                if (a >= 0 && b >= 0 && static_cast<size_t>(a) < nv && static_cast<size_t>(b) < nv) {
                    view.vertexNeighbors[static_cast<size_t>(a)].push_back(b);
                    view.vertexNeighbors[static_cast<size_t>(b)].push_back(a);
                }
            }
            cursor += cnt;
        }
        for (auto& nb : view.vertexNeighbors) {
            std::sort(nb.begin(), nb.end());
            nb.erase(std::unique(nb.begin(), nb.end()), nb.end());
        }
        return view;
    }

    Vec3 FaceCenter(int df) const noexcept {
        if (df < 0 || static_cast<size_t>(df) >= faces.size())
            return {};
        const auto& loop = faces[static_cast<size_t>(df)];
        if (loop.empty())
            return {};
        Vec3 c{};
        for (int dv : loop)
            c += positions[static_cast<size_t>(dv)];
        return c / static_cast<float>(loop.size());
    }

    Vec3 FaceNormal(int df, Vec3 fallback = {0.0f, 1.0f, 0.0f}) const noexcept {
        if (df < 0 || static_cast<size_t>(df) >= faces.size())
            return NormalizeOr(fallback, {0.0f, 1.0f, 0.0f});
        const auto& loop = faces[static_cast<size_t>(df)];
        if (loop.size() < 3u)
            return NormalizeOr(fallback, {0.0f, 1.0f, 0.0f});
        Vec3 n{};
        for (size_t i = 0; i < loop.size(); ++i) {
            const Vec3 cur = positions[static_cast<size_t>(loop[i])];
            const Vec3 nxt = positions[static_cast<size_t>(loop[(i + 1u) % loop.size()])];
            n.x += (cur.y - nxt.y) * (cur.z + nxt.z);
            n.y += (cur.z - nxt.z) * (cur.x + nxt.x);
            n.z += (cur.x - nxt.x) * (cur.y + nxt.y);
        }
        return NormalizeOr(n, fallback);
    }

    Vec3 VertexNormal(int dv, Vec3 fallback) const noexcept {
        if (dv < 0 || static_cast<size_t>(dv) >= vertexFaces.size())
            return NormalizeOr(fallback, {0.0f, 1.0f, 0.0f});
        Vec3 n{};
        int count = 0;
        for (int df : vertexFaces[static_cast<size_t>(dv)]) {
            n += FaceNormal(df, fallback);
            ++count;
        }
        return count > 0 ? NormalizeOr(n / static_cast<float>(count), fallback)
                         : NormalizeOr(fallback, {0.0f, 1.0f, 0.0f});
    }

    Vec3 SelectedVertexFaceNormal(int dv, const std::unordered_set<int>& selectedFaceSet, Vec3 fallback) const noexcept {
        if (dv < 0 || static_cast<size_t>(dv) >= vertexFaces.size())
            return NormalizeOr(fallback, {0.0f, 1.0f, 0.0f});
        Vec3 n{};
        int count = 0;
        for (int df : vertexFaces[static_cast<size_t>(dv)]) {
            if (selectedFaceSet.count(df) == 0u)
                continue;
            n += FaceNormal(df, fallback);
            ++count;
        }
        return count > 0 ? NormalizeOr(n / static_cast<float>(count), fallback)
                         : NormalizeOr(fallback, {0.0f, 1.0f, 0.0f});
    }
};

struct BoundaryEdgeInfo {
    int a = -1;
    int b = -1;
    int face = -1;
    int count = 0;
};

struct BoundaryInsetLine {
    int a = -1;
    int b = -1;
    Vec3 inward{};
};

Vec3 FallbackBoundaryInsetDirection(const std::vector<BoundaryInsetLine>& lines,
                                    Vec3 fallbackNormal) noexcept {
    Vec3 avg{};
    for (const auto& line : lines)
        avg += ProjectToPlane(line.inward, fallbackNormal);
    return NormalizeOr(avg, {0.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f});
}

Vec3 ComputeBoundaryInsetDirection(const SnapshotMeshView& mesh,
                                   int dv,
                                   const std::vector<BoundaryInsetLine>& lines,
                                   Vec3 vertexNormal) noexcept {
    constexpr float kMaxMiterLength = 8.0f;
    if (lines.empty())
        return {};
    const Vec3 fallback = FallbackBoundaryInsetDirection(lines, vertexNormal);
    if (lines.size() != 2u)
        return fallback;

    const Vec3 origin = mesh.positions[static_cast<size_t>(dv)];
    Vec3 tangentU, tangentV;
    BuildTangentBasis(vertexNormal, tangentU, tangentV);

    auto to2D = [&](Vec3 p) -> Vec2 {
        const Vec3 rel = p - origin;
        return {rel.Dot(tangentU), rel.Dot(tangentV)};
    };

    Vec2 linePoint[2];
    Vec2 lineDir[2];
    for (int i = 0; i < 2; ++i) {
        const BoundaryInsetLine& line = lines[static_cast<size_t>(i)];
        const Vec3 pa = mesh.positions[static_cast<size_t>(line.a)] + line.inward;
        const Vec3 pb = mesh.positions[static_cast<size_t>(line.b)] + line.inward;
        linePoint[i] = to2D(pa);
        lineDir[i] = to2D(pb) - to2D(pa);
    }

    const float denom = Cross2(lineDir[0], lineDir[1]);
    if (std::fabs(denom) < 1.0e-6f)
        return fallback;

    const Vec2 pointDelta = linePoint[1] - linePoint[0];
    const float t = Cross2(pointDelta, lineDir[1]) / denom;
    const Vec2 hit = linePoint[0] + lineDir[0] * t;
    Vec3 direction = tangentU * hit.x + tangentV * hit.y;
    if (direction.Dot(fallback) <= 0.0f)
        return fallback;
    const float len = direction.Length();
    if (len > kMaxMiterLength)
        direction *= (kMaxMiterLength / len);
    return direction;
}

std::unordered_map<int, Vec3> ComputeSurfaceInsetDirections(
    const SnapshotMeshView& mesh,
    const std::vector<int>& denseFaces,
    const std::set<int>& selectedVerts,
    Vec3 patchNormal,
    bool useBiharmonicSolver) {
    std::unordered_map<uint64_t, BoundaryEdgeInfo> edgeInfos;
    edgeInfos.reserve(denseFaces.size() * 4u);
    std::unordered_map<int, Vec3> patchVertexNormals;
    patchVertexNormals.reserve(selectedVerts.size());

    for (int df : denseFaces) {
        const auto& loop = mesh.faces[static_cast<size_t>(df)];
        const Vec3 fn = NormalizeOr(mesh.FaceNormal(df, patchNormal), patchNormal);
        for (int dv : loop)
            patchVertexNormals[dv] += fn;
        for (size_t i = 0; i < loop.size(); ++i) {
            const int a = loop[i];
            const int b = loop[(i + 1u) % loop.size()];
            const uint64_t key = MakeEdgeKey(static_cast<uint32_t>(a), static_cast<uint32_t>(b));
            auto& info = edgeInfos[key];
            if (info.count == 0) {
                info.a = a;
                info.b = b;
                info.face = df;
            }
            ++info.count;
        }
    }
    for (auto& [dv, n] : patchVertexNormals) {
        (void)dv;
        n = NormalizeOr(n, patchNormal);
    }
    auto getPatchVertNormal = [&](int dv) -> Vec3 {
        const auto it = patchVertexNormals.find(dv);
        return it != patchVertexNormals.end() ? it->second : NormalizeOr(patchNormal, {0.0f, 1.0f, 0.0f});
    };

    std::unordered_map<int, std::vector<BoundaryInsetLine>> boundaryLinesByVertex;
    boundaryLinesByVertex.reserve(selectedVerts.size());
    for (const auto& [key, info] : edgeInfos) {
        (void)key;
        if (info.count != 1)
            continue;
        const Vec3 pa = mesh.positions[static_cast<size_t>(info.a)];
        const Vec3 pb = mesh.positions[static_cast<size_t>(info.b)];
        const Vec3 edgeDir = NormalizeOr(pb - pa, {1.0f, 0.0f, 0.0f});
        const Vec3 fn = NormalizeOr(mesh.FaceNormal(info.face, patchNormal), patchNormal);
        Vec3 inward = NormalizeOr(fn.Cross(edgeDir), {0.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f});
        const Vec3 towardFace = ProjectToPlane(mesh.FaceCenter(info.face) - ((pa + pb) * 0.5f), fn);
        if (towardFace.LengthSq() > 1.0e-12f && inward.Dot(towardFace) < 0.0f)
            inward = -inward;
        const BoundaryInsetLine line{info.a, info.b, inward};
        boundaryLinesByVertex[info.a].push_back(line);
        boundaryLinesByVertex[info.b].push_back(line);
    }

    std::unordered_set<int> selectedSet(selectedVerts.begin(), selectedVerts.end());
    std::unordered_map<int, Vec3> directions;
    directions.reserve(selectedVerts.size());
    for (int dv : selectedVerts)
        directions[dv] = {};
    for (const auto& [dv, lines] : boundaryLinesByVertex)
        directions[dv] = ComputeBoundaryInsetDirection(mesh, dv, lines, getPatchVertNormal(dv));

    auto relaxInterior = [&]() {
        constexpr int kRelaxIterations = 48;
        for (int iter = 0; iter < kRelaxIterations; ++iter) {
            std::unordered_map<int, Vec3> next = directions;
            for (int dv : selectedVerts) {
                if (boundaryLinesByVertex.find(dv) != boundaryLinesByVertex.end())
                    continue;
                Vec3 sum{};
                int count = 0;
                for (int nb : mesh.vertexNeighbors[static_cast<size_t>(dv)]) {
                    if (selectedSet.find(nb) == selectedSet.end())
                        continue;
                    const auto it = directions.find(nb);
                    if (it == directions.end())
                        continue;
                    sum += it->second;
                    ++count;
                }
                if (count > 0)
                    next[dv] = ProjectToPlane(sum / static_cast<float>(count), getPatchVertNormal(dv));
            }
            directions = std::move(next);
        }
    };

    if (!useBiharmonicSolver) {
        relaxInterior();
        return directions;
    }

    std::unordered_map<int, int> vertToLocal;
    std::vector<int> localToVert;
    localToVert.reserve(selectedVerts.size());
    for (int dv : selectedVerts) {
        vertToLocal[dv] = static_cast<int>(localToVert.size());
        localToVert.push_back(dv);
    }
    std::vector<int> localToFree(localToVert.size(), -1);
    std::vector<int> freeToLocal;
    freeToLocal.reserve(localToVert.size());
    for (size_t loc = 0; loc < localToVert.size(); ++loc) {
        if (boundaryLinesByVertex.find(localToVert[loc]) != boundaryLinesByVertex.end())
            continue;
        localToFree[loc] = static_cast<int>(freeToLocal.size());
        freeToLocal.push_back(static_cast<int>(loc));
    }
    if (freeToLocal.empty())
        return directions;

    using SparseMatrix = Eigen::SparseMatrix<double, Eigen::ColMajor>;
    using Triplet = Eigen::Triplet<double>;
    std::vector<Triplet> lapTrips;
    lapTrips.reserve(localToVert.size() * 7u);
    for (size_t loc = 0; loc < localToVert.size(); ++loc) {
        const int dv = localToVert[loc];
        int degree = 0;
        for (int nb : mesh.vertexNeighbors[static_cast<size_t>(dv)]) {
            const auto it = vertToLocal.find(nb);
            if (it == vertToLocal.end())
                continue;
            lapTrips.emplace_back(static_cast<int>(loc), it->second, -1.0);
            ++degree;
        }
        lapTrips.emplace_back(static_cast<int>(loc), static_cast<int>(loc), static_cast<double>(std::max(1, degree)));
    }
    SparseMatrix laplacian(static_cast<int>(localToVert.size()), static_cast<int>(localToVert.size()));
    laplacian.setFromTriplets(lapTrips.begin(), lapTrips.end());
    SparseMatrix biharmonic = laplacian * laplacian;
    biharmonic.makeCompressed();

    SparseMatrix freeSystem(static_cast<int>(freeToLocal.size()), static_cast<int>(freeToLocal.size()));
    {
        std::vector<Triplet> freeTrips;
        freeTrips.reserve(freeToLocal.size() * 12u);
        for (int locCol = 0; locCol < biharmonic.outerSize(); ++locCol) {
            const int freeCol = localToFree[static_cast<size_t>(locCol)];
            if (freeCol < 0)
                continue;
            for (SparseMatrix::InnerIterator it(biharmonic, locCol); it; ++it) {
                const int freeRow = localToFree[static_cast<size_t>(it.row())];
                if (freeRow >= 0)
                    freeTrips.emplace_back(freeRow, freeCol, it.value());
            }
        }
        freeSystem.setFromTriplets(freeTrips.begin(), freeTrips.end());
        for (int i = 0; i < freeSystem.rows(); ++i)
            freeSystem.coeffRef(i, i) += 1.0e-8;
        freeSystem.makeCompressed();
    }

    Eigen::SimplicialLDLT<SparseMatrix> solver;
    solver.compute(freeSystem);
    if (solver.info() != Eigen::Success) {
        relaxInterior();
        return directions;
    }

    Eigen::VectorXd rhsX = Eigen::VectorXd::Zero(static_cast<int>(freeToLocal.size()));
    Eigen::VectorXd rhsY = Eigen::VectorXd::Zero(static_cast<int>(freeToLocal.size()));
    Eigen::VectorXd rhsZ = Eigen::VectorXd::Zero(static_cast<int>(freeToLocal.size()));
    for (const auto& [dv, lines] : boundaryLinesByVertex) {
        (void)lines;
        const auto itLoc = vertToLocal.find(dv);
        if (itLoc == vertToLocal.end())
            continue;
        const Vec3 bv = directions[dv];
        for (SparseMatrix::InnerIterator it(biharmonic, itLoc->second); it; ++it) {
            const int freeRow = localToFree[static_cast<size_t>(it.row())];
            if (freeRow < 0)
                continue;
            rhsX[freeRow] -= it.value() * static_cast<double>(bv.x);
            rhsY[freeRow] -= it.value() * static_cast<double>(bv.y);
            rhsZ[freeRow] -= it.value() * static_cast<double>(bv.z);
        }
    }

    const Eigen::VectorXd solX = solver.solve(rhsX);
    const bool okX = (solver.info() == Eigen::Success);
    const Eigen::VectorXd solY = solver.solve(rhsY);
    const bool okY = (solver.info() == Eigen::Success);
    const Eigen::VectorXd solZ = solver.solve(rhsZ);
    const bool okZ = (solver.info() == Eigen::Success);
    if (!okX || !okY || !okZ) {
        relaxInterior();
        return directions;
    }

    for (size_t fi = 0; fi < freeToLocal.size(); ++fi) {
        const int dv = localToVert[static_cast<size_t>(freeToLocal[fi])];
        const Vec3 dir{
            static_cast<float>(solX[static_cast<int>(fi)]),
            static_cast<float>(solY[static_cast<int>(fi)]),
            static_cast<float>(solZ[static_cast<int>(fi)]),
        };
        directions[dv] = ProjectToPlane(dir, getPatchVertNormal(dv));
    }
    return directions;
}

struct ExtrudeEvidence {
    std::vector<int> newVerts;
    std::vector<uint32_t> newVertexIds;
    std::vector<int> newFaces;
    std::vector<uint32_t> newFaceIds;
    std::vector<uint32_t> createdVertexSourceIds;
    std::vector<float> extrusionFactors;
    std::vector<Vec3> originalPositions;
    std::vector<Vec3> vertexNormals;
    std::vector<Vec3> faceNormals;
    std::vector<Vec3> insetDirections;
    std::vector<Vec3> centersLocal;
    Vec3 centerLocal{};
    Vec3 normalLocal{0.0f, 1.0f, 0.0f};
    std::vector<size_t> groupBounds;

    Json ToJson(const std::string& meshId) const {
        return Json::Object({
            {"meshId", meshId},
            {"changed", true},
            {"newVerts", JsonIntArray(newVerts)},
            {"newVertexIds", JsonUint32Array(newVertexIds)},
            {"newFaces", JsonIntArray(newFaces)},
            {"newFaceIds", JsonUint32Array(newFaceIds)},
            {"createdVertexSourceIds", JsonUint32Array(createdVertexSourceIds)},
            {"extrusionFactors", JsonFloatArray(extrusionFactors)},
            {"originalPositions", JsonVec3Array(originalPositions)},
            {"vertexNormals", JsonVec3Array(vertexNormals)},
            {"faceNormals", JsonVec3Array(faceNormals)},
            {"insetDirections", JsonVec3Array(insetDirections)},
            {"centersLocal", JsonVec3Array(centersLocal)},
            {"centerLocal", centerLocal},
            {"normalLocal", normalLocal},
        });
    }
};

bool EvaluatePlacementOverride(const ExtrudeEvidence& evidence,
                               const ExtrudeFrontPlacementData& placement,
                               bool expectEdge,
                               std::vector<Vec3>& outPositions) {
    if (placement.isEdge != expectEdge ||
        placement.elementIds.empty() ||
        placement.elementIds.size() != placement.frontPositions.size()) {
        return false;
    }
    for (const ClayVec3& p : placement.frontPositions) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            return false;
    }

    const size_t n = evidence.createdVertexSourceIds.size();
    if (n == 0u ||
        evidence.extrusionFactors.size() != n ||
        evidence.originalPositions.size() != n) {
        return false;
    }

    std::vector<size_t> capIndices;
    for (size_t i = 0; i < n; ++i) {
        if (evidence.extrusionFactors[i] >= 1.0f - 1.0e-6f)
            capIndices.push_back(i);
    }
    if (capIndices.size() != placement.elementIds.size())
        return false;

    outPositions.resize(n);

    bool exactOrder = true;
    for (size_t k = 0; k < capIndices.size(); ++k) {
        if (evidence.createdVertexSourceIds[capIndices[k]] != placement.elementIds[k]) {
            exactOrder = false;
            break;
        }
    }

    if (exactOrder) {
        std::vector<size_t> bounds = evidence.groupBounds;
        if (bounds.empty())
            bounds.push_back(n);

        size_t groupStart = 0u;
        size_t capCursor = 0u;
        for (size_t groupEnd : bounds) {
            std::unordered_map<uint32_t, Vec3> groupFrontBySrc;
            while (capCursor < capIndices.size() && capIndices[capCursor] < groupEnd) {
                groupFrontBySrc[placement.elementIds[capCursor]] = Vec3(placement.frontPositions[capCursor]);
                ++capCursor;
            }
            for (size_t i = groupStart; i < groupEnd && i < n; ++i) {
                const auto it = groupFrontBySrc.find(evidence.createdVertexSourceIds[i]);
                if (it == groupFrontBySrc.end())
                    return false;
                const float f = std::clamp(evidence.extrusionFactors[i], 0.0f, 1.0f);
                const Vec3 orig = evidence.originalPositions[i];
                outPositions[i] = orig + (it->second - orig) * f;
            }
            groupStart = groupEnd;
        }
        return true;
    }

    if (!evidence.groupBounds.empty() && evidence.groupBounds.size() > 1u)
        return false;

    std::unordered_map<uint32_t, Vec3> frontBySrc;
    frontBySrc.reserve(placement.elementIds.size());
    for (size_t k = 0; k < placement.elementIds.size(); ++k) {
        if (!frontBySrc.emplace(placement.elementIds[k], Vec3(placement.frontPositions[k])).second)
            return false;
    }
    std::unordered_set<uint32_t> used;
    for (size_t i = 0; i < n; ++i) {
        const auto it = frontBySrc.find(evidence.createdVertexSourceIds[i]);
        if (it == frontBySrc.end())
            return false;
        used.insert(evidence.createdVertexSourceIds[i]);
        const float f = std::clamp(evidence.extrusionFactors[i], 0.0f, 1.0f);
        const Vec3 orig = evidence.originalPositions[i];
        outPositions[i] = orig + (it->second - orig) * f;
    }
    return used.size() == frontBySrc.size();
}

bool BuildFaceExtrudeEvidence(const SnapshotMeshView& mesh,
                              const std::vector<int>& selectedDenseFaces,
                              bool separateGrouping,
                              int divisions,
                              ExtrudeEvidence& outEvidence) {
    outEvidence = {};
    if (selectedDenseFaces.empty())
        return false;

    const size_t ringCount = static_cast<size_t>(std::clamp(divisions, 0, kMaxExtrudeDivisions)) + 1u;

    auto computeSetCenter = [&](const std::vector<int>& dfs) -> Vec3 {
        Vec3 c{};
        for (int df : dfs) c += mesh.FaceCenter(df);
        return dfs.empty() ? Vec3{} : (c / static_cast<float>(dfs.size()));
    };
    auto computeSetNormal = [&](const std::vector<int>& dfs) -> Vec3 {
        Vec3 n{};
        for (int df : dfs) n += mesh.FaceNormal(df, {0.0f, 1.0f, 0.0f});
        return dfs.empty() ? Vec3{0.0f, 1.0f, 0.0f} : NormalizeOr(n / static_cast<float>(dfs.size()), {0.0f, 1.0f, 0.0f});
    };

    outEvidence.centerLocal = computeSetCenter(selectedDenseFaces);
    outEvidence.normalLocal = computeSetNormal(selectedDenseFaces);

    auto appendGroup = [&](const std::vector<int>& groupFaces) {
        const Vec3 groupCenter = computeSetCenter(groupFaces);
        const Vec3 groupNormal = computeSetNormal(groupFaces);

        std::unordered_set<int> groupFaceSet(groupFaces.begin(), groupFaces.end());
        std::vector<int> sourceVerts;
        std::unordered_set<int> seenVerts;
        for (int df : groupFaces) {
            for (int dv : mesh.faces[static_cast<size_t>(df)]) {
                if (seenVerts.insert(dv).second)
                    sourceVerts.push_back(dv);
            }
        }

        std::unordered_map<uint64_t, int> edgeCount;
        for (int df : groupFaces) {
            const auto& loop = mesh.faces[static_cast<size_t>(df)];
            for (size_t i = 0; i < loop.size(); ++i) {
                const uint64_t key = MakeEdgeKey(static_cast<uint32_t>(loop[i]),
                                                 static_cast<uint32_t>(loop[(i + 1u) % loop.size()]));
                ++edgeCount[key];
            }
        }
        std::unordered_set<int> boundaryVerts;
        for (int df : groupFaces) {
            const auto& loop = mesh.faces[static_cast<size_t>(df)];
            for (size_t i = 0; i < loop.size(); ++i) {
                const int a = loop[i];
                const int b = loop[(i + 1u) % loop.size()];
                const uint64_t key = MakeEdgeKey(static_cast<uint32_t>(a), static_cast<uint32_t>(b));
                if (edgeCount[key] == 1) {
                    boundaryVerts.insert(a);
                    boundaryVerts.insert(b);
                }
            }
        }

        const std::set<int> vertSet(sourceVerts.begin(), sourceVerts.end());
        const auto insetDirs = ComputeSurfaceInsetDirections(mesh, groupFaces, vertSet, groupNormal, false);

        for (size_t r = 0; r < ringCount; ++r) {
            const float factor = static_cast<float>(r + 1u) / static_cast<float>(ringCount);
            for (int dv : sourceVerts) {
                if (r + 1u != ringCount && boundaryVerts.find(dv) == boundaryVerts.end())
                    continue;
                const uint32_t sid = mesh.denseVertexIds[static_cast<size_t>(dv)];
                outEvidence.createdVertexSourceIds.push_back(sid);
                outEvidence.extrusionFactors.push_back(factor);
                outEvidence.originalPositions.push_back(mesh.positions[static_cast<size_t>(dv)]);
                outEvidence.centersLocal.push_back(groupCenter);
                outEvidence.vertexNormals.push_back(mesh.VertexNormal(dv, groupNormal));
                outEvidence.faceNormals.push_back(mesh.SelectedVertexFaceNormal(dv, groupFaceSet, groupNormal));
                const auto it = insetDirs.find(dv);
                outEvidence.insetDirections.push_back(it != insetDirs.end() ? it->second : Vec3{});
            }
        }
    };

    if (separateGrouping) {
        for (int df : selectedDenseFaces) {
            appendGroup({df});
            outEvidence.groupBounds.push_back(outEvidence.createdVertexSourceIds.size());
        }
    } else {
        appendGroup(selectedDenseFaces);
    }

    return !outEvidence.createdVertexSourceIds.empty();
}

// ============================================================================
// 1. mesh.extrudeFaces
// ============================================================================

CommandSpec BuildExtrudeFacesSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.extrudeFaces";
    spec.displayName = "Extrude Faces";
    spec.description = "Extrudes explicit stable faces on one mesh with fully declared placement parameters.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ALLOWED;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    spec.inputSchemaJson = Schema::Object({
        {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
        {"placementRef", Schema::String(
            "Optional process-local extrusion front profile payload. Absolute mesh-local cap points override "
            "distance, taper and inset placement; divisions still interpolate between source and front.", 1)},
        {"faceIds", Schema::StableIds("Stable face IDs to extrude.", 1u, 1000000u)},
        {"distance", Schema::Number("Extrusion distance in stage linear units.")},
        {"taper", Schema::Number("Non-negative cap scale factor.", 0.0)},
        {"inset", Schema::Number("Signed cap inset in stage linear units.")},
        {"divisions", Schema::Integer("Intermediate extrusion divisions.", 0.0, 64.0)},
        {"mode", Schema::Enum({"Average", "Normal", "Face"}, "Direction evaluation mode.")},
        {"grouping", Schema::Enum({"Connected", "Separate"},
            "Connected keeps shared cap vertices; Separate extrudes each face independently.")},
        {"selectNewVertices", Schema::Boolean("Whether the resulting cap vertices replace component selection.")},
    }, {"meshId", "faceIds", "distance", "taper", "inset", "divisions",
        "mode", "grouping", "selectNewVertices"},
       "One explicit mesh, stable faces, and complete extrusion parameters.", false).Dump();

    const Json intArray = Schema::Array(
        Schema::Integer("Dense or stable mesh component ID.", 0.0, Schema::kMaxStableId),
        "Ordered mesh component IDs.", 0u, 1000000u);
    const Json numberArray = Schema::Array(
        Schema::Number("Numeric sample."), "Ordered numeric samples.", 0u, 1000000u);
    const Json vec3Array = Schema::Array(
        Schema::Vec3("Three-component vector."), "Ordered three-component vectors.", 0u, 1000000u);

    spec.resultSchemaJson = Schema::MutationEvidence({
        {"newVerts", intArray},
        {"newVertexIds", intArray},
        {"newFaces", intArray},
        {"newFaceIds", intArray},
        {"createdVertexSourceIds", intArray},
        {"extrusionFactors", numberArray},
        {"originalPositions", vec3Array},
        {"vertexNormals", vec3Array},
        {"faceNormals", vec3Array},
        {"insetDirections", vec3Array},
        {"centersLocal", vec3Array},
        {"centerLocal", Schema::Vec3("Extrusion center in mesh-local space.")},
        {"normalLocal", Schema::Vec3("Extrusion normal in mesh-local space.")},
    }, {"newVerts", "newVertexIds", "newFaces", "newFaceIds",
        "createdVertexSourceIds", "extrusionFactors", "originalPositions",
        "vertexNormals", "faceNormals", "insetDirections", "centersLocal",
        "centerLocal", "normalLocal"}).Dump();

    spec.sampleInputJson = Json::Object({
        {"meshId", "/World/Body"},
        {"faceIds", Json::Array({12})},
        {"distance", 1.0},
        {"taper", 1.0},
        {"inset", 0.0},
        {"divisions", 0},
        {"mode", "Average"},
        {"grouping", "Connected"},
        {"selectNewVertices", false},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
        {"newVerts", Json::Array({8})},
        {"newVertexIds", Json::Array({20})},
        {"newFaces", Json::Array({6})},
        {"newFaceIds", Json::Array({18})},
        {"createdVertexSourceIds", Json::Array({4})},
        {"extrusionFactors", Json::Array({1.0})},
        {"originalPositions", Json::Array({Vec3{0.0f, 0.0f, 0.0f}})},
        {"vertexNormals", Json::Array({Vec3{0.0f, 1.0f, 0.0f}})},
        {"faceNormals", Json::Array({Vec3{0.0f, 1.0f, 0.0f}})},
        {"insetDirections", Json::Array({Vec3{1.0f, 0.0f, 0.0f}})},
        {"centersLocal", Json::Array({Vec3{0.0f, 0.0f, 0.0f}})},
        {"centerLocal", Vec3{0.0f, 0.0f, 0.0f}},
        {"normalLocal", Vec3{0.0f, 1.0f, 0.0f}},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        std::string placementRef;
        std::vector<uint32_t> rawFaceIds;
        double distanceD = 0.0;
        double taperD = 1.0;
        double insetD = 0.0;
        int divisions = 0;
        std::string modeStr;
        std::string groupingStr;
        bool selectNewVertices = true;
        const bool hasPlacementRef = args.Get("placementRef") && !args.Get("placementRef")->IsNull();

        if (!RequireString(args, "meshId", meshId, err) ||
            !OptionalString(args, "placementRef", placementRef, err) ||
            !RequireUint32Array(args, "faceIds", rawFaceIds, false, false, err) ||
            !RequireNumber(args, "distance", distanceD, err) ||
            !RequireNumber(args, "taper", taperD, err) ||
            !RequireNumber(args, "inset", insetD, err) ||
            !RequireInt(args, "divisions", divisions, err) ||
            !RequireString(args, "mode", modeStr, err) ||
            !RequireString(args, "grouping", groupingStr, err) ||
            !RequireBool(args, "selectNewVertices", selectNewVertices, err)) {
            return FailStructured(err);
        }
        if (taperD < 0.0)
            return FailStructured("invalid_argument", "/taper", "taper must be non-negative.");
        if (divisions < 0 || divisions > kMaxExtrudeDivisions)
            return FailStructured("invalid_argument", "/divisions", "divisions must be in [0, 64].");

        ClayMeshExtrudeMode extrudeMode = CLAY_MESH_EXTRUDE_AVERAGE;
        if (modeStr == "Average") extrudeMode = CLAY_MESH_EXTRUDE_AVERAGE;
        else if (modeStr == "Normal") extrudeMode = CLAY_MESH_EXTRUDE_NORMAL;
        else if (modeStr == "Face") extrudeMode = CLAY_MESH_EXTRUDE_FACE;
        else return FailStructured("invalid_argument", "/mode", "mode must be 'Average', 'Normal', or 'Face'.");

        ClayMeshExtrudeGrouping grouping = CLAY_MESH_EXTRUDE_GROUP_CONNECTED;
        if (groupingStr == "Connected") grouping = CLAY_MESH_EXTRUDE_GROUP_CONNECTED;
        else if (groupingStr == "Separate") grouping = CLAY_MESH_EXTRUDE_GROUP_SEPARATE;
        else return FailStructured("invalid_argument", "/grouping", "grouping must be 'Connected' or 'Separate'.");

        if (hasPlacementRef && placementRef.empty())
            return FailStructured("invalid_argument", "/placementRef", "placementRef must be non-empty.");

        ExtrudeFrontPlacementData placementData;
        if (hasPlacementRef && !ResolveExtrudeFrontPlacement(placementRef, placementData)) {
            return FailStructured("invalid_state", "/placementRef",
                                  "Missing, incompatible or incomplete extrusion front profile");
        }

        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        std::sort(rawFaceIds.begin(), rawFaceIds.end());
        rawFaceIds.erase(std::unique(rawFaceIds.begin(), rawFaceIds.end()), rawFaceIds.end());

        const MeshEdit meshEdit(host);
        const MeshKernels kernels(host);
        if (!kernels)
            return CommandOutcome::Fail("Host does not provide clay.mesh_kernels.");

        auto beforeRes = meshEdit.ReadMeshTopology(meshId.c_str(), false, ctx);
        if (!beforeRes)
            return CommandOutcome::Fail(beforeRes.Message().empty() ? "Could not read mesh." : beforeRes.Message());
        const MeshIndexedSnapshot& beforeSnap = beforeRes.Value();

        const SnapshotMeshView meshView = SnapshotMeshView::Build(beforeSnap);
        std::vector<int> selectedDenseFaces;
        selectedDenseFaces.reserve(rawFaceIds.size());
        for (uint32_t fid : rawFaceIds) {
            const auto it = meshView.denseFaceById.find(fid);
            if (it == meshView.denseFaceById.end() || it->second < 0)
                return CommandOutcome::Fail("Invalid or stale face ID: " + std::to_string(fid));
            selectedDenseFaces.push_back(it->second);
        }

        ExtrudeEvidence evidence;
        if (!BuildFaceExtrudeEvidence(meshView, selectedDenseFaces,
                                      grouping == CLAY_MESH_EXTRUDE_GROUP_SEPARATE,
                                      divisions, evidence)) {
            return CommandOutcome::Fail("Extrude failed");
        }

        std::vector<Vec3> overridePositions;
        if (hasPlacementRef) {
            if (!EvaluatePlacementOverride(evidence, placementData, false, overridePositions)) {
                return FailStructured("invalid_state", "/placementRef",
                                      "Missing, incompatible or incomplete extrusion front profile");
            }
        }

        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Extrude Faces",
            CLAY_MESH_EDIT_INTENT_TOPOLOGY,
            CLAY_MESH_RENDER_FULL_REBUILD, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        ClayMeshExtrudeParams params{};
        params.struct_size = sizeof(ClayMeshExtrudeParams);
        params.element_kind = static_cast<uint32_t>(CLAY_MESH_ELEM_FACE);
        params.element_ids = rawFaceIds.data();
        params.element_count = static_cast<uint64_t>(rawFaceIds.size());
        params.distance = static_cast<float>(distanceD);
        params.taper = static_cast<float>(taperD);
        params.inset = static_cast<float>(insetD);
        params.divisions = divisions;
        params.face_mode = static_cast<uint32_t>(extrudeMode);
        params.grouping = static_cast<uint32_t>(grouping);

        auto extRes = kernels.Extrude(session, params);
        if (!extRes)
            return CommandOutcome::Fail(extRes.Message().empty() ? "Extrude failed" : extRes.Message());
        const MeshExtrudeOutcome& outcome = extRes.Value();

        auto patchRes = session.GetLastPatchResult();
        const std::vector<uint32_t>& createdVerts = !outcome.elements.createdVertexIds.empty()
            ? outcome.elements.createdVertexIds
            : (patchRes ? patchRes.Value().createdVertexIds : std::vector<uint32_t>{});
        const std::vector<uint32_t>& createdFaces = !outcome.elements.createdFaceIds.empty()
            ? outcome.elements.createdFaceIds
            : (patchRes ? patchRes.Value().createdFaceIds : std::vector<uint32_t>{});

        if (hasPlacementRef) {
            if (createdVerts.size() != overridePositions.size()) {
                return FailStructured("invalid_state", "/placementRef",
                                      "Missing, incompatible or incomplete extrusion front profile");
            }
            if (auto setRes = session.SetVertexPositionsSparse(createdVerts, overridePositions); !setRes)
                return CommandOutcome::Fail(setRes.Message().empty() ? "Extrude placement override failed." : setRes.Message());
        }

        auto commitRes = session.Commit();
        if (!commitRes)
            return CommandOutcome::Fail(commitRes.Message().empty() ? "Extrude commit failed." : commitRes.Message());
        if (commitRes.Value().changed == CLAY_FALSE && outcome.result.summary.changed == CLAY_FALSE)
            return CommandOutcome::Fail("Extrude had no effect");

        const size_t createdVertCount = createdVerts.size();
        const size_t createdFaceCount = createdFaces.size();
        const size_t deletedVertCount = patchRes ? patchRes.Value().deletedVertexIds.size() : 0u;
        const size_t vertBase = beforeSnap.positions.size() >= deletedVertCount
            ? (beforeSnap.positions.size() - deletedVertCount)
            : 0u;
        const size_t faceBase = beforeSnap.faceVertexCounts.size();

        evidence.newVertexIds = createdVerts;
        evidence.newFaceIds = createdFaces;
        evidence.newVerts.resize(createdVertCount);
        for (size_t i = 0; i < createdVertCount; ++i)
            evidence.newVerts[i] = static_cast<int>(vertBase + i);
        evidence.newFaces.resize(createdFaceCount);
        for (size_t i = 0; i < createdFaceCount; ++i)
            evidence.newFaces[i] = static_cast<int>(faceBase + i);

        if (evidence.createdVertexSourceIds.size() != createdVertCount) {
            evidence.createdVertexSourceIds.resize(createdVertCount, 0u);
            evidence.extrusionFactors.resize(createdVertCount, 1.0f);
            evidence.originalPositions.resize(createdVertCount, evidence.centerLocal);
            evidence.vertexNormals.resize(createdVertCount, evidence.normalLocal);
            evidence.faceNormals.resize(createdVertCount, evidence.normalLocal);
            evidence.insetDirections.resize(createdVertCount, {});
            evidence.centersLocal.resize(createdVertCount, evidence.centerLocal);
        }

        if (selectNewVertices) {
            const std::vector<uint32_t>& capVerts = !outcome.elements.capVertexIds.empty()
                ? outcome.elements.capVertexIds
                : createdVerts;
            const Selection sel(host);
            if (sel) {
                sel.SetSelectedComponents(CLAY_SELECT_VERTEX, capVerts, CLAY_SEL_OP_REPLACE,
                                          meshId.c_str(), ctx);
            }
        }

        Json canonical = Json::Object({
            {"meshId", meshId},
            {"faceIds", JsonUint32Array(rawFaceIds)},
            {"distance", params.distance},
            {"taper", params.taper},
            {"inset", params.inset},
            {"divisions", divisions},
            {"mode", modeStr},
            {"grouping", groupingStr},
            {"selectNewVertices", selectNewVertices},
        });
        if (hasPlacementRef)
            canonical.Set("placementRef", placementRef);

        std::ostringstream ss;
        ss << "Extruded " << rawFaceIds.size() << " face" << (rawFaceIds.size() != 1u ? "s" : "");
        return OkResult(evidence.ToJson(meshId), canonical, ss.str());
    };

    return spec;
}

// ============================================================================
// 2. mesh.extrudeEdges
// ============================================================================

CommandSpec BuildExtrudeEdgesSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.extrudeEdges";
    spec.displayName = "Extrude Edges";
    spec.description = "Extrudes explicit boundary edge chains or loops into connected quad strips, preserving existing faces.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ALLOWED;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    spec.inputSchemaJson = Schema::Object({
        {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
        {"placementRef", Schema::String(
            "Optional process-local extrusion front profile payload. Absolute mesh-local cap points override "
            "distance, taper and inset placement; divisions still interpolate between source and front.", 1)},
        {"edgeIds", Schema::StableIds("Unique stable boundary edge IDs in result front order.", 1u, 1000000u)},
        {"distance", Schema::Number("Signed extrusion distance in stage linear units.")},
        {"taper", Schema::Number("Non-negative scale about each connected chain or loop center.", 0.0)},
        {"divisions", Schema::Integer("Intermediate strip divisions.", 0.0, 64.0)},
        {"direction", Schema::Enum({"Outward", "Normal"},
            "Outward follows the averaged outward surface tangent at each endpoint; Normal follows adjacent face normals.")},
        {"updateSelection", Schema::Boolean("Replace component selection with the new front edges.")},
    }, {"meshId", "edgeIds", "distance", "taper", "divisions", "direction", "updateSelection"},
       "One mesh and complete boundary-edge extrusion parameters.", false).Dump();

    const Json intArray = Schema::Array(
        Schema::Integer("Dense or stable mesh component ID.", 0.0, Schema::kMaxStableId),
        "Ordered mesh component IDs.", 0u, 1000000u);
    const Json numberArray = Schema::Array(
        Schema::Number("Numeric sample."), "Ordered numeric samples.", 0u, 1000000u);
    const Json vec3Array = Schema::Array(
        Schema::Vec3("Three-component vector."), "Ordered three-component vectors.", 0u, 1000000u);

    spec.resultSchemaJson = Schema::MutationEvidence({
        {"newVerts", intArray},
        {"newVertexIds", intArray},
        {"newFaces", intArray},
        {"newFaceIds", intArray},
        {"createdVertexSourceIds", intArray},
        {"extrusionFactors", numberArray},
        {"originalPositions", vec3Array},
        {"vertexNormals", vec3Array},
        {"faceNormals", vec3Array},
        {"insetDirections", vec3Array},
        {"centersLocal", vec3Array},
        {"centerLocal", Schema::Vec3("Extrusion center in mesh-local space.")},
        {"normalLocal", Schema::Vec3("Extrusion normal in mesh-local space.")},
        {"frontEdgeIds", Schema::StableIds("New front edges, parallel to the supplied edge IDs.", 1u, 1000000u)},
    }, {"newVerts", "newVertexIds", "newFaces", "newFaceIds",
        "createdVertexSourceIds", "extrusionFactors", "originalPositions",
        "vertexNormals", "faceNormals", "insetDirections", "centersLocal",
        "centerLocal", "normalLocal", "frontEdgeIds"}).Dump();

    const auto vec2Arr = [](Vec3 a, Vec3 b) {
        return Json::Array({a, b});
    };
    spec.sampleInputJson = Json::Object({
        {"meshId", "/World/Sheet"},
        {"edgeIds", Json::Array({0})},
        {"distance", 1.0},
        {"taper", 1.0},
        {"divisions", 0},
        {"direction", "Outward"},
        {"updateSelection", false},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Sheet"},
        {"changed", true},
        {"newVerts", Json::Array({4, 5})},
        {"newVertexIds", Json::Array({4, 5})},
        {"newFaces", Json::Array({1})},
        {"newFaceIds", Json::Array({1})},
        {"frontEdgeIds", Json::Array({5})},
        {"createdVertexSourceIds", Json::Array({0, 1})},
        {"extrusionFactors", Json::Array({1.0, 1.0})},
        {"originalPositions", vec2Arr({0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f})},
        {"vertexNormals", vec2Arr({0.0f, 0.0f, 1.0f}, {0.0f, 0.0f, 1.0f})},
        {"faceNormals", vec2Arr({0.0f, -1.0f, 0.0f}, {0.0f, -1.0f, 0.0f})},
        {"insetDirections", vec2Arr({0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f})},
        {"centersLocal", vec2Arr({0.5f, 0.0f, 0.0f}, {0.5f, 0.0f, 0.0f})},
        {"centerLocal", Vec3{0.5f, 0.0f, 0.0f}},
        {"normalLocal", Vec3{0.0f, -1.0f, 0.0f}},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        std::string placementRef;
        std::vector<uint32_t> edgeIds;
        double distanceD = 0.0;
        double taperD = 1.0;
        int divisions = 0;
        std::string directionStr;
        bool updateSelection = false;
        const bool hasPlacementRef = args.Get("placementRef") && !args.Get("placementRef")->IsNull();

        if (!RequireString(args, "meshId", meshId, err) ||
            !OptionalString(args, "placementRef", placementRef, err) ||
            !RequireUint32Array(args, "edgeIds", edgeIds, false, true, err) ||
            !RequireNumber(args, "distance", distanceD, err) ||
            !RequireNumber(args, "taper", taperD, err) ||
            !RequireInt(args, "divisions", divisions, err) ||
            !RequireString(args, "direction", directionStr, err) ||
            !RequireBool(args, "updateSelection", updateSelection, err)) {
            return FailStructured(err);
        }
        if (taperD < 0.0)
            return FailStructured("invalid_argument", "/taper", "taper must be non-negative.");
        if (divisions < 0 || divisions > kMaxExtrudeDivisions)
            return FailStructured("invalid_argument", "/divisions", "divisions must be in [0, 64].");

        ClayMeshEdgeExtrudeDirection dirMode = CLAY_MESH_EDGE_EXTRUDE_OUTWARD;
        if (directionStr == "Outward") dirMode = CLAY_MESH_EDGE_EXTRUDE_OUTWARD;
        else if (directionStr == "Normal") dirMode = CLAY_MESH_EDGE_EXTRUDE_NORMAL;
        else return FailStructured("invalid_argument", "/direction", "direction must be 'Outward' or 'Normal'.");

        if (hasPlacementRef && placementRef.empty())
            return FailStructured("invalid_argument", "/placementRef", "placementRef must be non-empty.");

        ExtrudeFrontPlacementData placementData;
        if (hasPlacementRef && !ResolveExtrudeFrontPlacement(placementRef, placementData)) {
            return FailStructured("invalid_state", "/placementRef",
                                  "Missing, incompatible or incomplete extrusion front profile");
        }

        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        const MeshEdit meshEdit(host);
        const MeshKernels kernels(host);
        if (!kernels)
            return CommandOutcome::Fail("Host does not provide clay.mesh_kernels.");

        auto beforeRes = meshEdit.ReadMeshTopology(meshId.c_str(), false, ctx);
        if (!beforeRes)
            return CommandOutcome::Fail(beforeRes.Message().empty() ? "Could not read mesh." : beforeRes.Message());
        const MeshIndexedSnapshot& beforeSnap = beforeRes.Value();
        const SnapshotMeshView meshView = SnapshotMeshView::Build(beforeSnap);

        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Extrude Edges",
            CLAY_MESH_EDIT_INTENT_TOPOLOGY,
            CLAY_MESH_RENDER_FULL_REBUILD, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        struct VertexData {
            Vec3 pos{};
            Vec3 outward{};
            Vec3 normal{};
            std::vector<uint32_t> neighbors;
            int incoming = 0;
            int outgoing = 0;
        };
        std::map<uint32_t, VertexData> vertices;

        for (uint32_t eid : edgeIds) {
            auto ev = session.GetEdgeVertices(eid);
            if (!ev)
                return FailStructured("invalid_state", "/edgeIds", "Extrude references a stale or duplicate edge ID");
            const uint32_t ea = ev.Value().a;
            const uint32_t eb = ev.Value().b;
            const std::vector<uint32_t> incFaces = session.GetEdgeFaces(eid);
            if (incFaces.size() != 1u)
                return FailStructured("invalid_state", "/edgeIds",
                                      "Edge extrusion requires boundary edges with exactly one adjacent face");
            const auto fit = meshView.denseFaceById.find(incFaces.front());
            if (fit == meshView.denseFaceById.end())
                return FailStructured("invalid_state", "/edgeIds", "Edge extrusion could not resolve adjacent face");
            const int df = fit->second;
            const auto& loop = meshView.faces[static_cast<size_t>(df)];
            const Vec3 fn = meshView.FaceNormal(df, {});
            if (fn.LengthSq() < 1.0e-12f)
                return FailStructured("invalid_state", "/edgeIds", "Edge extrusion requires a nondegenerate adjacent face");

            uint32_t orientedA = CLAY_INVALID_INDEX;
            uint32_t orientedB = CLAY_INVALID_INDEX;
            for (size_t c = 0; c < loop.size(); ++c) {
                const uint32_t id0 = meshView.denseVertexIds[static_cast<size_t>(loop[c])];
                const uint32_t id1 = meshView.denseVertexIds[static_cast<size_t>(loop[(c + 1u) % loop.size()])];
                if ((id0 == ea && id1 == eb) || (id0 == eb && id1 == ea)) {
                    orientedA = id0;
                    orientedB = id1;
                    break;
                }
            }
            if (orientedA == CLAY_INVALID_INDEX)
                return FailStructured("invalid_state", "/edgeIds", "Edge extrusion could not resolve source face winding");

            const Vec3 pa = meshView.positions[static_cast<size_t>(meshView.denseVertexById.at(orientedA))];
            const Vec3 pb = meshView.positions[static_cast<size_t>(meshView.denseVertexById.at(orientedB))];
            const Vec3 outward = NormalizeOr((pb - pa).Cross(fn), {});
            if (outward.LengthSq() < 1.0e-12f)
                return FailStructured("invalid_state", "/edgeIds", "Edge extrusion cannot extrude a zero-length edge");

            auto& va = vertices[orientedA];
            va.pos = pa;
            va.outward += outward;
            va.normal += fn;
            va.neighbors.push_back(orientedB);
            ++va.outgoing;

            auto& vb = vertices[orientedB];
            vb.pos = pb;
            vb.outward += outward;
            vb.normal += fn;
            vb.neighbors.push_back(orientedA);
            ++vb.incoming;
        }

        for (const auto& [vid, data] : vertices) {
            (void)vid;
            if (data.neighbors.size() > 2u || data.incoming > 1 || data.outgoing > 1) {
                return FailStructured("invalid_state", "/edgeIds",
                                      "Edge extrusion requires unbranched, consistently wound chains or loops");
            }
            if (data.normal.LengthSq() < 1.0e-12f || data.outward.LengthSq() < 1.0e-12f) {
                return FailStructured("invalid_state", "/edgeIds",
                                      "Edge extrusion directions cancel at a selected vertex");
            }
        }

        std::map<uint32_t, Vec3> chainCenters;
        for (const auto& [seed, data] : vertices) {
            (void)data;
            if (chainCenters.count(seed))
                continue;
            std::vector<uint32_t> comp{seed};
            chainCenters[seed] = {};
            Vec3 c{};
            for (size_t i = 0; i < comp.size(); ++i) {
                const uint32_t v = comp[i];
                c += vertices.at(v).pos;
                for (uint32_t nb : vertices.at(v).neighbors) {
                    if (!chainCenters.count(nb)) {
                        chainCenters[nb] = {};
                        comp.push_back(nb);
                    }
                }
            }
            c /= static_cast<float>(comp.size());
            for (uint32_t v : comp)
                chainCenters[v] = c;
        }

        ExtrudeEvidence evidence;
        std::vector<uint32_t> sortedSrcIds;
        std::vector<Vec3> srcPositions;
        std::vector<Vec3> srcNormals;
        std::vector<Vec3> srcOutwards;
        std::vector<Vec3> srcCenters;
        Vec3 totalCenter{};
        for (const auto& [vid, data] : vertices) {
            sortedSrcIds.push_back(vid);
            srcPositions.push_back(data.pos);
            srcNormals.push_back(NormalizeOr(data.normal, {0.0f, 1.0f, 0.0f}));
            srcOutwards.push_back(NormalizeOr(data.outward, {0.0f, 1.0f, 0.0f}));
            srcCenters.push_back(chainCenters.at(vid));
            totalCenter += data.pos;
        }
        evidence.centerLocal = sortedSrcIds.empty() ? Vec3{} : (totalCenter / static_cast<float>(sortedSrcIds.size()));

        const size_t rings = static_cast<size_t>(divisions) + 1u;
        const size_t count = sortedSrcIds.size();
        for (size_t r = 0; r < rings; ++r) {
            const float factor = static_cast<float>(r + 1u) / static_cast<float>(rings);
            for (size_t i = 0; i < count; ++i) {
                evidence.createdVertexSourceIds.push_back(sortedSrcIds[i]);
                evidence.extrusionFactors.push_back(factor);
                evidence.originalPositions.push_back(srcPositions[i]);
                evidence.vertexNormals.push_back(srcNormals[i]);
                evidence.faceNormals.push_back(srcOutwards[i]);
                evidence.insetDirections.push_back({});
                evidence.centersLocal.push_back(srcCenters[i]);
            }
        }
        const auto& dirVectors = (dirMode == CLAY_MESH_EDGE_EXTRUDE_NORMAL)
            ? evidence.vertexNormals : evidence.faceNormals;
        Vec3 avgDir{}, avgSurf{};
        for (const Vec3& v : dirVectors) avgDir += v;
        for (const Vec3& n : evidence.vertexNormals) avgSurf += n;
        evidence.normalLocal = NormalizeOr(avgDir, NormalizeOr(avgSurf, {0.0f, 1.0f, 0.0f}));

        std::vector<Vec3> overridePositions;
        if (hasPlacementRef) {
            if (!EvaluatePlacementOverride(evidence, placementData, true, overridePositions)) {
                return FailStructured("invalid_state", "/placementRef",
                                      "Missing, incompatible or incomplete extrusion front profile");
            }
        }

        ClayMeshExtrudeParams params{};
        params.struct_size = sizeof(ClayMeshExtrudeParams);
        params.element_kind = static_cast<uint32_t>(CLAY_MESH_ELEM_EDGE);
        params.element_ids = edgeIds.data();
        params.element_count = static_cast<uint64_t>(edgeIds.size());
        params.distance = static_cast<float>(distanceD);
        params.taper = static_cast<float>(taperD);
        params.divisions = divisions;
        params.edge_direction_mode = static_cast<uint32_t>(dirMode);

        auto extRes = kernels.Extrude(session, params);
        if (!extRes)
            return FailStructured("invalid_state", "/edgeIds",
                                  extRes.Message().empty() ? "Edge extrusion failed" : extRes.Message());
        const MeshExtrudeOutcome& outcome = extRes.Value();

        auto patchRes = session.GetLastPatchResult();
        const std::vector<uint32_t>& createdVerts = !outcome.elements.createdVertexIds.empty()
            ? outcome.elements.createdVertexIds
            : (patchRes ? patchRes.Value().createdVertexIds : std::vector<uint32_t>{});
        const std::vector<uint32_t>& createdFaces = !outcome.elements.createdFaceIds.empty()
            ? outcome.elements.createdFaceIds
            : (patchRes ? patchRes.Value().createdFaceIds : std::vector<uint32_t>{});
        const std::vector<uint32_t>& frontEdgeIds = outcome.elements.frontEdgeIds;

        if (hasPlacementRef) {
            if (createdVerts.size() != overridePositions.size()) {
                return FailStructured("invalid_state", "/placementRef",
                                      "Missing, incompatible or incomplete extrusion front profile");
            }
            if (auto setRes = session.SetVertexPositionsSparse(createdVerts, overridePositions); !setRes)
                return CommandOutcome::Fail(setRes.Message().empty() ? "Edge extrusion placement override failed." : setRes.Message());
        }

        if (frontEdgeIds.size() != edgeIds.size())
            return CommandOutcome::Fail("Edge extrusion could not resolve its front");

        auto commitRes = session.Commit();
        if (!commitRes)
            return CommandOutcome::Fail(commitRes.Message().empty() ? "Edge extrusion commit failed." : commitRes.Message());
        if (commitRes.Value().changed == CLAY_FALSE && outcome.result.summary.changed == CLAY_FALSE)
            return CommandOutcome::Fail("Edge extrusion had no effect");

        evidence.newVertexIds = createdVerts;
        evidence.newFaceIds = createdFaces;
        evidence.newVerts.resize(createdVerts.size());
        for (size_t i = 0; i < createdVerts.size(); ++i)
            evidence.newVerts[i] = static_cast<int>(beforeSnap.positions.size() + i);
        evidence.newFaces.resize(createdFaces.size());
        for (size_t i = 0; i < createdFaces.size(); ++i)
            evidence.newFaces[i] = static_cast<int>(beforeSnap.faceVertexCounts.size() + i);

        if (updateSelection) {
            const Selection sel(host);
            if (sel) {
                sel.SetSelectedComponents(CLAY_SELECT_EDGE, frontEdgeIds, CLAY_SEL_OP_REPLACE,
                                          meshId.c_str(), ctx);
            }
        }

        Json canonical = Json::Object({
            {"meshId", meshId},
            {"edgeIds", JsonUint32Array(edgeIds)},
            {"distance", distanceD},
            {"taper", taperD},
            {"divisions", divisions},
            {"direction", directionStr},
            {"updateSelection", updateSelection},
        });
        if (hasPlacementRef)
            canonical.Set("placementRef", placementRef);

        Json data = evidence.ToJson(meshId);
        data.Set("frontEdgeIds", JsonUint32Array(frontEdgeIds));
        return OkResult(data, canonical, "Extruded boundary edges");
    };

    return spec;
}

// ============================================================================
// 3. mesh.insetFaces (in-place biharmonic/relaxation vertex inset)
// ============================================================================

CommandSpec BuildInsetFacesSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.insetFaces";
    spec.displayName = "Inset Faces";
    spec.description = "Insets or outsets explicit stable faces on one dynamic mesh.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ALLOWED;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    spec.inputSchemaJson = Schema::Object({
        {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
        {"faceIds", Schema::StableIds("Stable face IDs to inset.", 1u, 1000000u)},
        {"amount", Schema::Number("Signed inset distance in stage linear units; negative values outset.")},
    }, {"meshId", "faceIds", "amount"},
       "One mesh, a non-empty stable-face set, and a signed inset amount.", false).Dump();

    spec.resultSchemaJson = Schema::MutationEvidence({
        {"vertices", Schema::Array(
            Schema::Integer("Affected dense vertex index.", 0.0, Schema::kMaxDenseIndex),
            "Dense vertices whose positions changed.", 1u, 1000000u)},
        {"amount", Schema::Number("Resolved signed inset amount.")},
    }, {"vertices", "amount"}).Dump();

    spec.sampleInputJson = Json::Object({
        {"meshId", "/World/Body"},
        {"faceIds", Json::Array({12, 13})},
        {"amount", 0.1},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
        {"vertices", Json::Array({4, 5})},
        {"amount", 0.1},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        std::vector<uint32_t> rawFaceIds;
        double amountD = 0.0;
        if (!RequireString(args, "meshId", meshId, err) ||
            !RequireUint32Array(args, "faceIds", rawFaceIds, false, false, err) ||
            !RequireNumber(args, "amount", amountD, err)) {
            return FailStructured(err);
        }

        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        const MeshEdit meshEdit(host);
        auto snapRes = meshEdit.ReadMeshTopology(meshId.c_str(), false, ctx);
        if (!snapRes)
            return CommandOutcome::Fail(snapRes.Message().empty() ? "Could not read mesh." : snapRes.Message());

        const SnapshotMeshView meshView = SnapshotMeshView::Build(snapRes.Value());
        std::set<int> denseFaceSet;
        for (uint32_t fid : rawFaceIds) {
            const auto it = meshView.denseFaceById.find(fid);
            if (it == meshView.denseFaceById.end() || it->second < 0)
                return CommandOutcome::Fail("Invalid or stale face ID: " + std::to_string(fid));
            denseFaceSet.insert(it->second);
        }
        if (denseFaceSet.empty())
            return CommandOutcome::Fail("faceIds must contain at least one stable face ID");

        std::vector<int> denseFaces(denseFaceSet.begin(), denseFaceSet.end());
        std::set<int> selectedVerts;
        Vec3 normalSum{};
        for (int df : denseFaces) {
            const auto& loop = meshView.faces[static_cast<size_t>(df)];
            selectedVerts.insert(loop.begin(), loop.end());
            normalSum += meshView.FaceNormal(df, {0.0f, 1.0f, 0.0f});
        }
        if (selectedVerts.empty())
            return CommandOutcome::Fail("Inset failed");

        const Vec3 patchNormal = NormalizeOr(normalSum / static_cast<float>(denseFaces.size()), {0.0f, 1.0f, 0.0f});
        const auto insetDirs = ComputeSurfaceInsetDirections(meshView, denseFaces, selectedVerts, patchNormal, true);

        Mat4 world = Mat4::Identity();
        {
            const Scene scene(host);
            if (scene.Available()) {
                if (auto wm = scene.GetWorldMatrix(ctx, meshId.c_str(), true))
                    world = wm.Value();
            }
        }

        const float amount = static_cast<float>(amountD);
        std::vector<int> denseVertIndices;
        std::vector<uint32_t> stableVertIds;
        std::vector<Vec3> movedPositions;
        denseVertIndices.reserve(selectedVerts.size());
        stableVertIds.reserve(selectedVerts.size());
        movedPositions.reserve(selectedVerts.size());
        bool anyMoved = false;

        for (int dv : selectedVerts) {
            denseVertIndices.push_back(dv);
            stableVertIds.push_back(meshView.denseVertexIds[static_cast<size_t>(dv)]);
            const Vec3 orig = meshView.positions[static_cast<size_t>(dv)];
            const auto it = insetDirs.find(dv);
            const Vec3 dir = (it != insetDirs.end() && it->second.LengthSq() > 1.0e-12f) ? it->second : Vec3{};
            const float localAmount = LocalInsetAmountForWorldDistance(amount, dir, world);
            const Vec3 moved = orig + dir * localAmount;
            if ((moved - orig).LengthSq() > 1.0e-14f)
                anyMoved = true;
            movedPositions.push_back(moved);
        }

        if (!anyMoved)
            return CommandOutcome::Fail("Inset had no effect");

        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Inset Faces",
            CLAY_MESH_EDIT_INTENT_GENERIC,
            CLAY_MESH_RENDER_FINAL_POSITIONS, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        if (auto setRes = session.SetVertexPositionsSparse(stableVertIds, movedPositions); !setRes)
            return CommandOutcome::Fail(setRes.Message().empty() ? "Inset failed" : setRes.Message());

        if (auto commitRes = session.Commit(); !commitRes)
            return CommandOutcome::Fail(commitRes.Message().empty() ? "Inset commit failed" : commitRes.Message());

        std::vector<uint32_t> canonicalFaceIds;
        canonicalFaceIds.reserve(denseFaces.size());
        for (int df : denseFaces)
            canonicalFaceIds.push_back(meshView.denseFaceIds[static_cast<size_t>(df)]);

        Json canonical = Json::Object({
            {"meshId", meshId},
            {"faceIds", JsonUint32Array(canonicalFaceIds)},
            {"amount", amount},
        });
        Json data = Json::Object({
            {"meshId", meshId},
            {"changed", true},
            {"vertices", JsonIntArray(denseVertIndices)},
            {"amount", amount},
        });
        std::ostringstream ss;
        ss << (amount >= 0.0f ? "Inset " : "Outset ")
           << denseFaces.size() << " face" << (denseFaces.size() != 1u ? "s" : "");
        return OkResult(data, canonical, ss.str());
    };

    return spec;
}

// ============================================================================
// 4 & 5. mesh.thickenFaces / mesh.solidShell
// ============================================================================

Json ThicknessInputSchema(bool shell) {
    const char* faceKey = shell ? "openingFaceIds" : "faceIds";
    return Schema::Object({
        {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
        {faceKey, Schema::StableIds(
            shell ? "Stable faces removed as openings; empty creates a sealed cavity."
                  : "Stable faces comprising complete detached open surface components.",
            shell ? 0u : 1u, 1000000u)},
        {"thickness", Schema::Number("Positive wall thickness in stage linear units.", 0.000001)},
        {"placement", Schema::Enum({"Positive", "Negative", "Centered"},
            "Material placement relative to oriented source face normals.")},
    }, {"meshId", faceKey, "thickness", "placement"},
       "Explicit target, surface/openings, thickness, and placement.", false);
}

Json ThicknessResultSchema() {
    const Json ids = Schema::Array(
        Schema::Integer("Stable mesh component ID.", 0.0, Schema::kMaxStableId),
        "Stable IDs in patch order.", 0u, 1000000u);
    return Schema::Object({
        {"meshId", Schema::PrimObjectId("Affected mesh ID.")},
        {"changed", Schema::Boolean("Whether topology changed.")},
        {"createdPointIds", ids},
        {"createdFaceIds", ids},
        {"deletedPointIds", ids},
        {"deletedFaceIds", ids},
        {"boundaryEdgeCount", Schema::Integer("Bridged boundary edges.", 0.0, Schema::kMaxCount)},
        {"warnings", Schema::Array(
            Schema::String("Non-fatal data caveat."), "Complete non-fatal caveats.", 0u, 1000u)},
    }, {"meshId", "changed", "createdPointIds", "createdFaceIds",
        "deletedPointIds", "deletedFaceIds", "boundaryEdgeCount", "warnings"},
       "Topology evidence for a thickness operation.", false);
}

CommandOutcome ExecuteThicknessCommand(const HostContext& host,
                                       ClayCommandContext* ctx,
                                       std::string_view argsJson,
                                       bool shell) {
    Json args;
    StructuredError err;
    if (!ParseArgsObject(argsJson, args, err))
        return FailStructured(err);

    const std::string faceKey = shell ? "openingFaceIds" : "faceIds";
    std::string meshId;
    std::vector<uint32_t> faceIds;
    double thicknessD = 0.0;
    std::string placementStr;
    if (!RequireString(args, "meshId", meshId, err) ||
        !RequireUint32Array(args, faceKey, faceIds, /*allowEmpty=*/shell, /*rejectDuplicates=*/false, err) ||
        !RequireNumber(args, "thickness", thicknessD, err) ||
        !RequireString(args, "placement", placementStr, err)) {
        return FailStructured(err);
    }
    if (thicknessD <= 0.0 || thicknessD > static_cast<double>(std::numeric_limits<float>::max()))
        return FailStructured("invalid_argument", "/thickness", "thickness must be finite and greater than zero");

    ClayMeshThicknessPlacement placement = CLAY_MESH_THICKNESS_POSITIVE;
    if (placementStr == "Positive") placement = CLAY_MESH_THICKNESS_POSITIVE;
    else if (placementStr == "Negative") placement = CLAY_MESH_THICKNESS_NEGATIVE;
    else if (placementStr == "Centered") placement = CLAY_MESH_THICKNESS_CENTERED;
    else return FailStructured("invalid_argument", "/placement", "placement must be Positive, Negative, or Centered");

    if (!EnsureEditableMesh(host, ctx, meshId, err))
        return FailStructured(err);

    std::sort(faceIds.begin(), faceIds.end());
    faceIds.erase(std::unique(faceIds.begin(), faceIds.end()), faceIds.end());

    const MeshEdit meshEdit(host);
    const MeshKernels kernels(host);
    if (!kernels)
        return CommandOutcome::Fail("Host does not provide clay.mesh_kernels.");

    auto beforeRes = meshEdit.ReadMeshTopology(meshId.c_str(), false, ctx);
    if (!beforeRes)
        return CommandOutcome::Fail(beforeRes.Message().empty() ? "Could not read mesh." : beforeRes.Message());
    const SnapshotMeshView meshView = SnapshotMeshView::Build(beforeRes.Value());

    std::unordered_set<int> argDenseFaces;
    for (uint32_t fid : faceIds) {
        const auto it = meshView.denseFaceById.find(fid);
        if (it == meshView.denseFaceById.end() || it->second < 0)
            return CommandOutcome::Fail("Invalid or stale face ID: " + std::to_string(fid));
        argDenseFaces.insert(it->second);
    }

    size_t boundaryEdgeCount = 0u;
    {
        std::unordered_map<uint64_t, int> edgeCounts;
        for (size_t df = 0; df < meshView.faces.size(); ++df) {
            const bool includeFace = shell ? (argDenseFaces.count(static_cast<int>(df)) == 0u)
                                           : (argDenseFaces.count(static_cast<int>(df)) != 0u);
            if (!includeFace)
                continue;
            const auto& loop = meshView.faces[df];
            for (size_t i = 0; i < loop.size(); ++i) {
                const uint64_t key = MakeEdgeKey(static_cast<uint32_t>(loop[i]),
                                                 static_cast<uint32_t>(loop[(i + 1u) % loop.size()]));
                ++edgeCounts[key];
            }
        }
        for (const auto& [k, cnt] : edgeCounts) {
            (void)k;
            if (cnt == 1)
                ++boundaryEdgeCount;
        }
    }

    auto sessionRes = meshEdit.BeginEdit(
        meshId.c_str(), shell ? "Solid Shell" : "Thicken",
        CLAY_MESH_EDIT_INTENT_TOPOLOGY,
        CLAY_MESH_RENDER_FULL_REBUILD, ctx);
    if (!sessionRes)
        return CommandOutcome::Fail(sessionRes.Message());
    MeshEditSession& session = sessionRes.Value();

    ClayMeshThickenParams params{};
    params.struct_size = sizeof(ClayMeshThickenParams);
    params.placement = static_cast<uint32_t>(placement);
    params.solid_shell = shell ? CLAY_TRUE : CLAY_FALSE;
    params.thickness = static_cast<float>(thicknessD);
    params.face_ids = faceIds.empty() ? nullptr : faceIds.data();
    params.face_count = static_cast<uint64_t>(faceIds.size());

    auto thickRes = kernels.Thicken(session, params);
    if (!thickRes)
        return CommandOutcome::Fail(thickRes.Message().empty() ? "Thickness operation failed." : thickRes.Message());

    auto patchRes = session.GetLastPatchResult();
    auto commitRes = session.Commit();
    if (!commitRes)
        return CommandOutcome::Fail(commitRes.Message().empty() ? "Thickness commit failed." : commitRes.Message());
    if (commitRes.Value().changed == CLAY_FALSE && thickRes.Value().summary.changed == CLAY_FALSE)
        return CommandOutcome::Fail("Thickness operation had no effect.");

    Json canonical = Json::Object({
        {"meshId", meshId},
        {faceKey, JsonUint32Array(faceIds)},
        {"thickness", params.thickness},
        {"placement", placementStr},
    });
    Json data = Json::Object({
        {"meshId", meshId},
        {"changed", true},
        {"createdPointIds", patchRes ? JsonUint32Array(patchRes.Value().createdVertexIds) : Json::Array()},
        {"createdFaceIds", patchRes ? JsonUint32Array(patchRes.Value().createdFaceIds) : Json::Array()},
        {"deletedPointIds", patchRes ? JsonUint32Array(patchRes.Value().deletedVertexIds) : Json::Array()},
        {"deletedFaceIds", patchRes ? JsonUint32Array(patchRes.Value().deletedFaceIds) : Json::Array()},
        {"boundaryEdgeCount", static_cast<uint64_t>(boundaryEdgeCount)},
        {"warnings", Json::Array()},
    });
    return OkResult(data, canonical,
                    shell ? "Created solid shell." : "Thickened surface.");
}

CommandSpec BuildThickenFacesSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.thickenFaces";
    spec.displayName = "Thicken";
    spec.description = "Converts explicit complete detached open surface components into closed volumes.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ALLOWED;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;
    spec.inputSchemaJson = ThicknessInputSchema(false).Dump();
    spec.resultSchemaJson = ThicknessResultSchema().Dump();
    spec.sampleInputJson = Json::Object({
        {"meshId", "/World/Body"},
        {"faceIds", Json::Array({0})},
        {"thickness", 0.1},
        {"placement", "Negative"},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
        {"createdPointIds", Json::Array({8})},
        {"createdFaceIds", Json::Array({6})},
        {"deletedPointIds", Json::Array()},
        {"deletedFaceIds", Json::Array()},
        {"boundaryEdgeCount", 4},
        {"warnings", Json::Array()},
    }).Dump();
    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) {
        return ExecuteThicknessCommand(host, ctx, argsJson, false);
    };
    return spec;
}

CommandSpec BuildSolidShellSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.solidShell";
    spec.displayName = "Solid Shell";
    spec.description = "Hollows one explicit closed two-manifold mesh and optionally removes faces as openings.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_REQUIRES_WHOLE_MESH;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;
    spec.inputSchemaJson = ThicknessInputSchema(true).Dump();
    spec.resultSchemaJson = ThicknessResultSchema().Dump();
    spec.sampleInputJson = Json::Object({
        {"meshId", "/World/Body"},
        {"openingFaceIds", Json::Array({5})},
        {"thickness", 0.1},
        {"placement", "Negative"},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
        {"createdPointIds", Json::Array({8})},
        {"createdFaceIds", Json::Array({6})},
        {"deletedPointIds", Json::Array()},
        {"deletedFaceIds", Json::Array({5})},
        {"boundaryEdgeCount", 4},
        {"warnings", Json::Array()},
    }).Dump();
    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) {
        return ExecuteThicknessCommand(host, ctx, argsJson, true);
    };
    return spec;
}

} // namespace

bool RegisterExtrudeInsetThicknessCommands(const HostContext& host,
                                           clay::ext::CommandRegistry& registry,
                                           std::string& outError) {
    CommandSpec specs[] = {
        BuildExtrudeFacesSpec(host),
        BuildExtrudeEdgesSpec(host),
        BuildInsetFacesSpec(host),
        BuildThickenFacesSpec(host),
        BuildSolidShellSpec(host),
    };
    for (auto& spec : specs) {
        if (!RegisterCommandSpec(host, registry, std::move(spec), outError))
            return false;
    }
    return true;
}

} // namespace clay::mesh_modeling
