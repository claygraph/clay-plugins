#include "m1/ExtrudeOperation.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <numeric>
#include <set>
#include <unordered_map>
#include <unordered_set>

namespace clay::mesh_modeling::m1 {

namespace {

const char* GroupingLabel(ExtrudeGroupingMode g) noexcept {
    return g == ExtrudeGroupingMode::Separate ? "Separate" : "Connected";
}

ExtrudeGroupingMode GroupingFromString(std::string_view s) noexcept {
    return s == "Separate" ? ExtrudeGroupingMode::Separate : ExtrudeGroupingMode::Connected;
}

Vec3 ComputePolygonNormal(const std::vector<Vec3>& pts) noexcept {
    if (pts.size() < 3u) return {};
    Vec3 accum{};
    const Vec3 origin = pts.front();
    for (size_t i = 1u; i + 1u < pts.size(); ++i)
        accum += (pts[i] - origin).Cross(pts[i + 1u] - origin);
    return NormalizeOr(accum, {});
}

Vec3 ProjectToPlane(const Vec3& v, const Vec3& unitNormal) noexcept {
    return v - unitNormal * v.Dot(unitNormal);
}

float LocalInsetAmountForWorldDistance(float worldAmount,
                                       const Vec3& localDirection,
                                       const Mat4& world) noexcept {
    const float lenSq = localDirection.LengthSq();
    if (lenSq <= 1e-12f)
        return worldAmount;
    const Vec3 localUnit = localDirection * (1.0f / std::sqrt(lenSq));
    const float worldScale = world.TransformVector(localUnit).Length();
    return worldScale > 1e-8f ? (worldAmount / worldScale) : worldAmount;
}

uint64_t PackUndirectedIdPair(uint32_t a, uint32_t b) noexcept {
    if (a > b) std::swap(a, b);
    return (static_cast<uint64_t>(a) << 32u) | static_cast<uint64_t>(b);
}

inline ClayMeshVertexRef ExistingVRef(uint32_t id) noexcept {
    return ClayMeshVertexRef{CLAY_FALSE, {0u, 0u, 0u}, id};
}

inline ClayMeshVertexRef CreatedVRef(uint32_t id) noexcept {
    return ClayMeshVertexRef{CLAY_TRUE, {0u, 0u, 0u}, id};
}

std::unordered_map<uint32_t, Vec3> ComputeFaceGroupInsetDirections(
    const std::vector<std::vector<uint32_t>>& loops,
    const std::unordered_map<uint32_t, Vec3>& posById,
    const Vec3& fallbackNormal) {
    struct EdgeInfo {
        uint32_t a = 0u;
        uint32_t b = 0u;
        size_t faceIdx = 0u;
        int count = 0;
    };
    struct BoundaryLine {
        Vec3 inward{};
    };

    std::unordered_map<uint64_t, EdgeInfo> edgeInfos;
    std::unordered_map<uint32_t, Vec3> vertNormals;
    std::unordered_map<uint32_t, std::unordered_set<uint32_t>> vertNeighbors;
    std::vector<Vec3> faceNormals(loops.size(), fallbackNormal);
    std::vector<Vec3> faceCenters(loops.size(), Vec3{});
    std::unordered_set<uint32_t> allVerts;

    for (size_t fi = 0; fi < loops.size(); ++fi) {
        const auto& loop = loops[fi];
        if (loop.size() < 3u) continue;
        std::vector<Vec3> pts;
        pts.reserve(loop.size());
        Vec3 center{};
        for (uint32_t sv : loop) {
            const Vec3 p = posById.at(sv);
            pts.push_back(p);
            center += p;
            allVerts.insert(sv);
        }
        center /= static_cast<float>(loop.size());
        faceCenters[fi] = center;
        const Vec3 fn = NormalizeOr(ComputePolygonNormal(pts), fallbackNormal);
        faceNormals[fi] = fn;
        for (uint32_t sv : loop)
            vertNormals[sv] += fn;

        for (size_t c = 0; c < loop.size(); ++c) {
            const uint32_t a = loop[c];
            const uint32_t b = loop[(c + 1u) % loop.size()];
            vertNeighbors[a].insert(b);
            vertNeighbors[b].insert(a);
            const uint64_t key = PackUndirectedIdPair(a, b);
            auto& info = edgeInfos[key];
            if (info.count == 0) {
                info.a = a;
                info.b = b;
                info.faceIdx = fi;
            }
            ++info.count;
        }
    }

    for (auto& [sv, n] : vertNormals)
        n = NormalizeOr(n, fallbackNormal);

    std::unordered_map<uint32_t, std::vector<BoundaryLine>> boundaryLinesByVert;
    for (const auto& [key, info] : edgeInfos) {
        (void)key;
        if (info.count != 1) continue;
        const Vec3 pa = posById.at(info.a);
        const Vec3 pb = posById.at(info.b);
        const Vec3 edgeDir = NormalizeOr(pb - pa, {1.0f, 0.0f, 0.0f});
        const Vec3 fn = faceNormals[info.faceIdx];
        Vec3 inward = NormalizeOr(fn.Cross(edgeDir), {});
        const Vec3 towardFace = ProjectToPlane(faceCenters[info.faceIdx] - (pa + pb) * 0.5f, fn);
        if (towardFace.LengthSq() > 1e-12f && inward.Dot(towardFace) < 0.0f)
            inward = -inward;
        boundaryLinesByVert[info.a].push_back({inward});
        boundaryLinesByVert[info.b].push_back({inward});
    }

    std::unordered_map<uint32_t, Vec3> directions;
    directions.reserve(allVerts.size());
    for (uint32_t sv : allVerts)
        directions[sv] = {};

    constexpr float kMaxMiterLength = 4.0f;
    for (const auto& [sv, lines] : boundaryLinesByVert) {
        const Vec3 vn = vertNormals.count(sv) ? vertNormals.at(sv) : fallbackNormal;
        Vec3 tangentU = NormalizeOr(ProjectToPlane({1.0f, 0.0f, 0.0f}, vn), {});
        if (tangentU.LengthSq() <= 1e-12f)
            tangentU = NormalizeOr(ProjectToPlane({0.0f, 1.0f, 0.0f}, vn), {1.0f, 0.0f, 0.0f});
        const Vec3 tangentV = NormalizeOr(vn.Cross(tangentU), {0.0f, 0.0f, 1.0f});

        std::vector<Vec2> normals2D;
        normals2D.reserve(lines.size());
        Vec2 sum2D{};
        for (const auto& line : lines) {
            const Vec3 proj = ProjectToPlane(line.inward, vn);
            if (proj.LengthSq() <= 1e-12f) continue;
            const Vec3 unitIn = proj.Normalized();
            const Vec2 n2{unitIn.Dot(tangentU), unitIn.Dot(tangentV)};
            const float n2Len = std::sqrt(n2.x * n2.x + n2.y * n2.y);
            if (n2Len <= 1e-6f) continue;
            const Vec2 unit2{n2.x / n2Len, n2.y / n2Len};
            normals2D.push_back(unit2);
            sum2D.x += unit2.x;
            sum2D.y += unit2.y;
        }
        if (normals2D.empty())
            continue;

        Vec2 sol2D{};
        bool solved = false;
        if (normals2D.size() == 1u) {
            sol2D = normals2D[0];
            solved = true;
        } else {
            double a00 = 0.0, a01 = 0.0, a11 = 0.0;
            double b0 = 0.0, b1 = 0.0;
            for (const Vec2& n2 : normals2D) {
                a00 += static_cast<double>(n2.x) * static_cast<double>(n2.x);
                a01 += static_cast<double>(n2.x) * static_cast<double>(n2.y);
                a11 += static_cast<double>(n2.y) * static_cast<double>(n2.y);
                b0 += static_cast<double>(n2.x);
                b1 += static_cast<double>(n2.y);
            }
            const double det = a00 * a11 - a01 * a01;
            if (std::fabs(det) > 1e-6) {
                sol2D.x = static_cast<float>((a11 * b0 - a01 * b1) / det);
                sol2D.y = static_cast<float>((-a01 * b0 + a00 * b1) / det);
                solved = std::isfinite(sol2D.x) && std::isfinite(sol2D.y);
            }
        }
        if (!solved) {
            const float sl = std::sqrt(sum2D.x * sum2D.x + sum2D.y * sum2D.y);
            if (sl > 1e-6f)
                sol2D = {sum2D.x / sl, sum2D.y / sl};
        }

        Vec3 dir = tangentU * sol2D.x + tangentV * sol2D.y;
        const float len = dir.Length();
        if (len > kMaxMiterLength)
            dir *= (kMaxMiterLength / len);
        directions[sv] = dir;
    }

    for (int iter = 0; iter < 48; ++iter) {
        std::unordered_map<uint32_t, Vec3> next = directions;
        for (uint32_t sv : allVerts) {
            if (boundaryLinesByVert.count(sv)) continue;
            Vec3 sum{};
            int count = 0;
            if (const auto nit = vertNeighbors.find(sv); nit != vertNeighbors.end()) {
                for (uint32_t nb : nit->second) {
                    if (const auto dit = directions.find(nb); dit != directions.end()) {
                        sum += dit->second;
                        ++count;
                    }
                }
            }
            if (count > 0) {
                const Vec3 vn = vertNormals.count(sv) ? vertNormals.at(sv) : fallbackNormal;
                next[sv] = ProjectToPlane(sum / static_cast<float>(count), vn);
            }
        }
        directions = std::move(next);
    }

    return directions;
}

using FrontKey = std::pair<uint32_t, uint32_t>;

struct FrontPoint {
    FrontKey key{0u, 0u};
    Vec3 point{};
    Vec3 insetDirection{};
    uint32_t frontVertexId = CLAY_INVALID_INDEX;
};

struct ExtrudeTopologyState {
    std::vector<uint32_t> newVertexIds;
    std::vector<uint32_t> newFaceIds;
    std::vector<uint32_t> createdVertexSourceIds;
    std::vector<float> extrusionFactors;
    std::vector<Vec3> originalPositions;
    std::vector<Vec3> insetDirections;
    std::vector<Vec3> centersLocal;
    Vec3 centerLocal{};
    Vec3 normalLocal{0.0f, 1.0f, 0.0f};
    std::vector<uint32_t> frontEdgeIds;

    bool IsValid() const noexcept {
        return !newVertexIds.empty() &&
               createdVertexSourceIds.size() == newVertexIds.size() &&
               extrusionFactors.size() == newVertexIds.size() &&
               originalPositions.size() == newVertexIds.size();
    }
};

struct ExtrudeStateSnapshot {
    Mat4 insetFrame = Mat4::Identity();
    ExtrudeGroupingMode grouping = ExtrudeGroupingMode::Connected;
    float inset = 0.0f;
    int32_t divisions = 0;
    ExtrudeTopologyState topology;
    std::vector<FrontPoint> front;
    std::vector<size_t> ringFront;
    std::vector<Vec3> positions;
    std::vector<FrontKey> vertexKeys;
    std::unordered_map<uint32_t, uint32_t> restoredBaseVerts;
};

struct ExtrudeOpState {
    clay::ext::HostContext host{nullptr, nullptr};
    std::string meshPath;
    ExtrudeSourceData source;
    ExtrudeEditFrame frame;

    Mat4 world = Mat4::Identity();
    Mat4 inverseWorld = Mat4::Identity();
    Mat4 insetFrame = Mat4::Identity();

    ExtrudeGroupingMode grouping = ExtrudeGroupingMode::Connected;
    float inset = 0.0f;
    int32_t divisions = 0;

    ExtrudeTopologyState topology;
    std::vector<FrontPoint> front;
    std::vector<size_t> ringFront;
    std::vector<Vec3> positions;
    std::vector<FrontKey> vertexKeys;
    std::unordered_map<uint32_t, uint32_t> restoredBaseVerts;

    std::vector<FrontPoint> gestureBeforeFront;
    std::vector<Vec3> gestureBeforePositions;
    Mat4 gestureBeforeInsetFrame = Mat4::Identity();
    bool gestureActive = false;

    bool paramScrubActive = false;
    std::vector<FrontPoint> paramBeforeFront;
    std::vector<Vec3> paramBeforePositions;
    Mat4 paramBeforeInsetFrame = Mat4::Identity();
    float paramBeforeInset = 0.0f;

    bool IsEdge() const noexcept { return source.isEdge; }
    const char* OpName() const noexcept { return IsEdge() ? "Extrude Edges" : "Extrude Faces"; }
    const char* CommandId() const noexcept { return IsEdge() ? "mesh.extrudeEdges" : "mesh.extrudeFaces"; }

    Mat4 ReadMeshWorldMatrix() const {
        clay::ext::Scene scene(host);
        if (scene) {
            if (auto w = scene.GetWorldMatrix(nullptr, meshPath.c_str()))
                return *w;
        }
        return Mat4::Identity();
    }

    Json BuildCommandArgs(float distance = 0.0f,
                          const std::string& placementRef = {}) const {
        Json args = Json::Object();
        args.Set("meshId", meshPath);
        args.Set("distance", static_cast<double>(distance));
        args.Set("taper", 1.0);
        args.Set("divisions", static_cast<int64_t>(divisions));
        if (!placementRef.empty())
            args.Set("placementRef", placementRef);
        if (IsEdge()) {
            args.Set("edgeIds", JsonUint32Array(source.edge.edgeIds));
            args.Set("direction", "Outward");
            args.Set("updateSelection", true);
        } else {
            args.Set("faceIds", JsonUint32Array(source.face.faceIds));
            args.Set("inset", static_cast<double>(inset));
            args.Set("mode", "Average");
            args.Set("grouping", GroupingLabel(grouping));
            args.Set("selectNewVertices", false);
        }
        return args;
    }

    bool ParseTopologyResultJson(const std::string& jsonText, ExtrudeTopologyState& outTopo) const {
        Json root;
        if (!Json::Parse(jsonText, root) || !root.IsObject())
            return false;
        outTopo = {};
        if (!ReadJsonUInt32Array(root, "newVertexIds", outTopo.newVertexIds))
            return false;
        (void)ReadJsonUInt32Array(root, "newFaceIds", outTopo.newFaceIds);
        if (!ReadJsonUInt32Array(root, "createdVertexSourceIds", outTopo.createdVertexSourceIds))
            return false;
        if (!ReadJsonFloatArray(root, "extrusionFactors", outTopo.extrusionFactors))
            return false;
        if (!ReadJsonVec3Array(root, "originalPositions", outTopo.originalPositions))
            return false;
        (void)ReadJsonVec3Array(root, "insetDirections", outTopo.insetDirections);
        (void)ReadJsonVec3Array(root, "centersLocal", outTopo.centersLocal);
        (void)ReadJsonVec3(root, "centerLocal", outTopo.centerLocal);
        (void)ReadJsonVec3(root, "normalLocal", outTopo.normalLocal);
        (void)ReadJsonUInt32Array(root, "frontEdgeIds", outTopo.frontEdgeIds);
        return outTopo.IsValid();
    }

    std::vector<FrontKey> ComputeVertexKeys(const ExtrudeTopologyState& topo,
                                            ExtrudeGroupingMode g,
                                            int32_t divs) const {
        std::vector<FrontKey> keys;
        const size_t n = topo.newVertexIds.size();
        keys.reserve(n);
        if (IsEdge() || g != ExtrudeGroupingMode::Separate || source.face.faceLoops.empty()) {
            for (size_t i = 0; i < n; ++i)
                keys.emplace_back(topo.createdVertexSourceIds[i], 0u);
            return keys;
        }
        const size_t rings = static_cast<size_t>(divs) + 1u;
        size_t group = 0u;
        size_t groupEnd = source.face.faceLoops[0].size() * rings;
        for (size_t i = 0; i < n; ++i) {
            if (i == groupEnd) {
                ++group;
                if (group >= source.face.faceLoops.size() || group >= source.face.faceIds.size())
                    break;
                groupEnd += source.face.faceLoops[group].size() * rings;
            }
            keys.emplace_back(topo.createdVertexSourceIds[i], source.face.faceIds[group]);
        }
        while (keys.size() < n)
            keys.emplace_back(topo.createdVertexSourceIds[keys.size()], 0u);
        return keys;
    }

    void BindFrontFromTopology(const std::vector<FrontPoint>& previous, bool regroup) {
        vertexKeys = ComputeVertexKeys(topology, grouping, divisions);
        std::map<FrontKey, FrontPoint> exact;
        struct SharedMean {
            Vec3 actualSum{};
            size_t count = 0u;
        };
        std::map<uint32_t, SharedMean> shared;
        for (const auto& fp : previous) {
            exact.emplace(fp.key, fp);
            auto& m = shared[fp.key.first];
            m.actualSum += fp.point + fp.insetDirection * inset;
            ++m.count;
        }

        front.clear();
        std::map<FrontKey, size_t> keyToFrontIdx;
        for (size_t i = 0; i < vertexKeys.size(); ++i) {
            if (topology.extrusionFactors[i] < 1.0f - 1e-6f)
                continue;

            Vec3 insetDir{};
            if (!IsEdge()) {
                Vec3 rawInset{};
                if (i < topology.insetDirections.size() && topology.insetDirections[i].LengthSq() > 1e-12f) {
                    rawInset = topology.insetDirections[i];
                } else if (i < topology.centersLocal.size()) {
                    rawInset = NormalizeOr(topology.centersLocal[i] - topology.originalPositions[i], {});
                } else {
                    rawInset = NormalizeOr(topology.centerLocal - topology.originalPositions[i], {});
                }
                const float localPerWorld = LocalInsetAmountForWorldDistance(1.0f, rawInset, world);
                const Vec3 sourceInset = rawInset * localPerWorld;
                const float sourceWorldLen = world.TransformVector(sourceInset).Length();
                const Vec3 rotated = insetFrame.TransformVector(sourceInset);
                const float rotatedWorldLen = world.TransformVector(rotated).Length();
                if (rotatedWorldLen > 1e-8f)
                    insetDir = rotated * (sourceWorldLen / rotatedWorldLen);
                else
                    insetDir = {};
            }

            FrontPoint fp{};
            fp.key = vertexKeys[i];
            fp.point = topology.originalPositions[i];
            fp.insetDirection = insetDir;
            fp.frontVertexId = topology.newVertexIds[i];

            if (!regroup) {
                if (const auto it = exact.find(fp.key); it != exact.end()) {
                    fp.point = it->second.point;
                    if (it->second.insetDirection.LengthSq() > 1e-12f)
                        fp.insetDirection = it->second.insetDirection;
                } else if (const auto sit = shared.find(fp.key.first); sit != shared.end() && sit->second.count > 0u) {
                    const Vec3 meanActual = sit->second.actualSum / static_cast<float>(sit->second.count);
                    fp.point = meanActual - fp.insetDirection * inset;
                }
            } else if (const auto sit = shared.find(fp.key.first); sit != shared.end() && sit->second.count > 0u) {
                const Vec3 meanActual = sit->second.actualSum / static_cast<float>(sit->second.count);
                fp.point = meanActual - fp.insetDirection * inset;
            }

            keyToFrontIdx[fp.key] = front.size();
            front.push_back(fp);
        }

        ringFront.assign(vertexKeys.size(), 0u);
        for (size_t i = 0; i < vertexKeys.size(); ++i) {
            if (const auto it = keyToFrontIdx.find(vertexKeys[i]); it != keyToFrontIdx.end())
                ringFront[i] = it->second;
        }
        positions.resize(topology.newVertexIds.size());
        EvaluateRingPositions();
    }

    void EvaluateRingPositions() {
        positions.resize(topology.newVertexIds.size());
        for (size_t i = 0; i < positions.size(); ++i) {
            if (ringFront[i] >= front.size()) {
                positions[i] = topology.originalPositions[i];
                continue;
            }
            const FrontPoint& fp = front[ringFront[i]];
            const Vec3 target = fp.point + fp.insetDirection * inset;
            positions[i] = clay::ext::Lerp(topology.originalPositions[i], target, topology.extrusionFactors[i]);
        }
    }

    bool WriteInteractivePositions() {
        clay::ext::MeshEdit meshEdit(host);
        if (!meshEdit || topology.newVertexIds.empty() || positions.size() != topology.newVertexIds.size())
            return false;
        auto sessionRes = meshEdit.BeginEdit(
            meshPath.c_str(), OpName(),
            CLAY_MESH_EDIT_INTENT_INTERACTIVE_DEFORM,
            CLAY_MESH_RENDER_INTERACTIVE_POSITIONS);
        if (!sessionRes) return false;
        auto& session = sessionRes.Value();
        return session.SetVertexPositionsSparse(topology.newVertexIds, positions).Ok() &&
               session.Commit().Ok();
    }

    void SyncFromLiveMesh() {
        clay::ext::MeshEdit meshEdit(host);
        if (!meshEdit || topology.newVertexIds.empty())
            return;
        auto sessionRes = meshEdit.BeginEdit(
            meshPath.c_str(), "SyncExtrude",
            CLAY_MESH_EDIT_INTENT_GENERIC,
            CLAY_MESH_RENDER_NONE);
        if (!sessionRes) return;
        auto posRes = sessionRes.Value().GetPositions();
        sessionRes.Value().Cancel();
        if (!posRes || posRes->vertexIds.empty()) return;

        std::unordered_map<uint32_t, Vec3> liveById;
        liveById.reserve(posRes->vertexIds.size());
        for (size_t i = 0; i < posRes->vertexIds.size(); ++i)
            liveById[posRes->vertexIds[i]] = posRes->positions[i];

        bool allAlive = true;
        for (size_t i = 0; i < topology.newVertexIds.size(); ++i) {
            if (const auto it = liveById.find(topology.newVertexIds[i]); it != liveById.end()) {
                positions[i] = it->second;
            } else {
                allAlive = false;
            }
        }
        if (allAlive) {
            for (FrontPoint& fp : front) {
                if (const auto it = liveById.find(fp.frontVertexId); it != liveById.end())
                    fp.point = it->second - fp.insetDirection * inset;
            }
        }
    }

    bool CommitStrokePositions(const std::vector<Vec3>& beforePos, const char* strokeName) {
        if (beforePos.size() != positions.size() || topology.newVertexIds.empty())
            return true;
        bool anyMoved = false;
        for (size_t i = 0; i < positions.size(); ++i) {
            if ((positions[i] - beforePos[i]).LengthSq() > 1e-12f) {
                anyMoved = true;
                break;
            }
        }
        if (!anyMoved) return true;

        clay::ext::MeshEdit meshEdit(host);
        if (!meshEdit) return false;
        return meshEdit.CommitVertexDeformStroke(
            meshPath.c_str(), strokeName ? strokeName : OpName(),
            topology.newVertexIds, beforePos, positions).Ok();
    }

    bool FinishPendingParamEdit() {
        if (!paramScrubActive) return true;
        const bool ok = CommitStrokePositions(paramBeforePositions, "Extrude Inset");
        if (ok) {
            paramScrubActive = false;
            paramBeforeFront.clear();
            paramBeforePositions.clear();
        }
        return ok;
    }

    void SelectFrontComponents() {
        clay::ext::Selection sel(host);
        if (!sel) return;
        if (IsEdge()) {
            if (!topology.frontEdgeIds.empty()) {
                sel.SetSelectedComponents(
                    CLAY_SELECT_EDGE, topology.frontEdgeIds,
                    CLAY_SEL_OP_REPLACE, meshPath.c_str());
            }
        } else {
            const auto& faces = !source.face.frontFaceOrder.empty()
                ? source.face.frontFaceOrder
                : source.face.faceIds;
            if (!faces.empty()) {
                sel.SetSelectedComponents(
                    CLAY_SELECT_FACE, faces,
                    CLAY_SEL_OP_REPLACE, meshPath.c_str());
            }
        }
    }

    ExtrudeFrontPlacementData BuildFrontPlacementPayload() const {
        ExtrudeFrontPlacementData data;
        data.isEdge = IsEdge();
        data.elementIds.reserve(front.size());
        data.frontPositions.reserve(front.size());
        for (const FrontPoint& fp : front) {
            data.elementIds.push_back(fp.key.first);
            data.frontPositions.push_back(fp.point + fp.insetDirection * inset);
        }
        return data;
    }

    bool RebuildFaceTopology(ExtrudeGroupingMode nextGrouping, int32_t nextDivisions,
                             const clay::ext::ToolHost& toolHost) {
        SyncFromLiveMesh();
        clay::ext::MeshEdit meshEdit(host);
        if (!meshEdit) return false;

        const std::vector<FrontPoint> previousFront = front;
        const bool regroup = (nextGrouping != grouping);
        const size_t rings = static_cast<size_t>(nextDivisions) + 1u;

        auto sessionRes = meshEdit.BeginEdit(
            meshPath.c_str(), "Extrude Topology",
            CLAY_MESH_EDIT_INTENT_TOPOLOGY,
            CLAY_MESH_RENDER_FULL_REBUILD);
        if (!sessionRes) return false;
        auto& session = sessionRes.Value();

        auto patch = meshEdit.CreatePatch();
        if (!patch) {
            session.Cancel();
            return false;
        }

        const auto isVertAlive = [&](uint32_t vid) -> bool {
            return session.IsAlive(CLAY_MESH_ELEM_VERTEX, vid);
        };
        const auto isFaceAlive = [&](uint32_t fid) -> bool {
            return session.IsAlive(CLAY_MESH_ELEM_FACE, fid);
        };
        const auto findLiveSource = [&](uint32_t sv) -> uint32_t {
            if (isVertAlive(sv))
                return sv;
            if (const auto it = restoredBaseVerts.find(sv);
                it != restoredBaseVerts.end() && isVertAlive(it->second)) {
                return it->second;
            }
            for (size_t i = 0; i < topology.createdVertexSourceIds.size() && i < topology.newVertexIds.size(); ++i) {
                if (topology.createdVertexSourceIds[i] == sv && isVertAlive(topology.newVertexIds[i]))
                    return topology.newVertexIds[i];
            }
            return sv;
        };

        std::unordered_set<uint32_t> capFaceSet(source.face.faceIds.begin(), source.face.faceIds.end());
        std::unordered_set<uint32_t> oldSideFaceSet(topology.newFaceIds.begin(), topology.newFaceIds.end());

        for (uint32_t fid : topology.newFaceIds) {
            if (isFaceAlive(fid))
                (void)patch.DeleteFace(fid);
        }
        for (uint32_t vid : topology.newVertexIds) {
            if (isVertAlive(vid))
                (void)patch.DeleteVertex(vid);
        }

        std::vector<uint32_t> newlyRestoredBaseSourceIds;
        std::unordered_map<uint32_t, uint32_t> newlyRestoredBaseRef;
        auto resolveBaseRef = [&](uint32_t sv) -> ClayMeshVertexRef {
            if (isVertAlive(sv))
                return ExistingVRef(sv);
            if (const auto it = restoredBaseVerts.find(sv);
                it != restoredBaseVerts.end() && isVertAlive(it->second)) {
                return ExistingVRef(it->second);
            }
            if (const auto nit = newlyRestoredBaseRef.find(sv); nit != newlyRestoredBaseRef.end())
                return CreatedVRef(nit->second);
            const Vec3 origPos = source.face.sourceVertexPositions.at(sv);
            const uint32_t liveSrc = findLiveSource(sv);
            const float oneWeight = 1.0f;
            const uint32_t ref = patch.AddVertex(
                origPos,
                std::span<const uint32_t>(&liveSrc, 1u),
                std::span<const float>(&oneWeight, 1u));
            newlyRestoredBaseSourceIds.push_back(sv);
            newlyRestoredBaseRef[sv] = ref;
            return CreatedVRef(ref);
        };

        ExtrudeTopologyState nextTopo;
        nextTopo.centerLocal = source.face.centerLocal;
        nextTopo.normalLocal = source.face.averageNormalLocal;

        if (nextGrouping == ExtrudeGroupingMode::Separate) {
            for (const auto& loop : source.face.faceLoops) {
                for (uint32_t sv : loop)
                    (void)resolveBaseRef(sv);
            }
        }

        std::unordered_set<uint32_t> nextBoundaryVerts;
        if (nextGrouping == ExtrudeGroupingMode::Separate) {
            for (size_t fi = 0; fi < source.face.faceIds.size(); ++fi) {
                const uint32_t faceId = source.face.faceIds[fi];
                const auto& loop = source.face.faceLoops[fi];
                const size_t k = loop.size();
                if (k < 3u) continue;

                Vec3 faceCenter{};
                std::vector<Vec3> facePts;
                facePts.reserve(k);
                for (uint32_t sv : loop) {
                    const Vec3 p = source.face.sourceVertexPositions.at(sv);
                    faceCenter += p;
                    facePts.push_back(p);
                    nextBoundaryVerts.insert(sv);
                }
                faceCenter /= static_cast<float>(k);
                const Vec3 faceNormal = NormalizeOr(ComputePolygonNormal(facePts), source.face.averageNormalLocal);
                const auto insetDirs = ComputeFaceGroupInsetDirections(
                    {loop}, source.face.sourceVertexPositions, faceNormal);

                std::vector<uint32_t> createdRefs(rings * k, CLAY_INVALID_INDEX);
                for (size_t r = 0; r < rings; ++r) {
                    const float factor = static_cast<float>(r + 1u) / static_cast<float>(rings);
                    for (size_t c = 0; c < k; ++c) {
                        const uint32_t sv = loop[c];
                        const Vec3 origPos = source.face.sourceVertexPositions.at(sv);
                        const uint32_t liveSrc = findLiveSource(sv);
                        const float oneWeight = 1.0f;
                        const uint32_t ref = patch.AddVertex(
                            origPos,
                            std::span<const uint32_t>(&liveSrc, 1u),
                            std::span<const float>(&oneWeight, 1u));
                        createdRefs[r * k + c] = ref;
                        nextTopo.createdVertexSourceIds.push_back(sv);
                        nextTopo.extrusionFactors.push_back(factor);
                        nextTopo.originalPositions.push_back(origPos);
                        nextTopo.centersLocal.push_back(faceCenter);
                        const auto dit = insetDirs.find(sv);
                        nextTopo.insetDirections.push_back(
                            dit != insetDirs.end() ? dit->second : NormalizeOr(faceCenter - origPos, {}));
                    }
                }

                for (size_t c = 0; c < k; ++c) {
                    const size_t cn = (c + 1u) % k;
                    for (size_t r = 0; r < rings; ++r) {
                        ClayMeshVertexRef q[4];
                        if (r == 0u) {
                            q[0] = resolveBaseRef(loop[c]);
                            q[1] = resolveBaseRef(loop[cn]);
                        } else {
                            q[0] = CreatedVRef(createdRefs[(r - 1u) * k + c]);
                            q[1] = CreatedVRef(createdRefs[(r - 1u) * k + cn]);
                        }
                        q[2] = CreatedVRef(createdRefs[r * k + cn]);
                        q[3] = CreatedVRef(createdRefs[r * k + c]);
                        (void)patch.CreateFace(q, faceId);
                    }
                }

                std::vector<ClayMeshVertexRef> cap(k);
                for (size_t c = 0; c < k; ++c)
                    cap[c] = CreatedVRef(createdRefs[(rings - 1u) * k + c]);
                (void)patch.ReplaceFace(faceId, cap, faceId);
            }
        } else {
            std::vector<uint32_t> uniqueSrcVerts;
            std::unordered_map<uint32_t, size_t> srcIndex;
            for (const auto& loop : source.face.faceLoops) {
                for (uint32_t sv : loop) {
                    if (srcIndex.emplace(sv, uniqueSrcVerts.size()).second)
                        uniqueSrcVerts.push_back(sv);
                }
            }

            struct DirEdge { uint32_t a; uint32_t b; uint32_t faceId; };
            std::map<std::pair<uint32_t, uint32_t>, int> edgeCounts;
            std::vector<DirEdge> allEdges;
            for (size_t fi = 0; fi < source.face.faceIds.size(); ++fi) {
                const auto& loop = source.face.faceLoops[fi];
                const size_t k = loop.size();
                for (size_t c = 0; c < k; ++c) {
                    const uint32_t a = loop[c];
                    const uint32_t b = loop[(c + 1u) % k];
                    const auto key = std::make_pair((std::min)(a, b), (std::max)(a, b));
                    edgeCounts[key]++;
                    allEdges.push_back({a, b, source.face.faceIds[fi]});
                }
            }
            for (const auto& de : allEdges) {
                const auto key = std::make_pair((std::min)(de.a, de.b), (std::max)(de.a, de.b));
                if (edgeCounts[key] == 1) {
                    nextBoundaryVerts.insert(de.a);
                    nextBoundaryVerts.insert(de.b);
                }
            }

            for (uint32_t sv : uniqueSrcVerts) {
                if (nextBoundaryVerts.count(sv))
                    (void)resolveBaseRef(sv);
            }

            const auto insetDirs = ComputeFaceGroupInsetDirections(
                source.face.faceLoops, source.face.sourceVertexPositions, source.face.averageNormalLocal);

            const size_t nv = uniqueSrcVerts.size();
            std::vector<uint32_t> createdRefs(rings * nv, CLAY_INVALID_INDEX);
            for (size_t r = 0; r < rings; ++r) {
                const float factor = static_cast<float>(r + 1u) / static_cast<float>(rings);
                for (size_t vi = 0; vi < nv; ++vi) {
                    const uint32_t sv = uniqueSrcVerts[vi];
                    if (r + 1u != rings && !nextBoundaryVerts.count(sv))
                        continue;
                    const Vec3 origPos = source.face.sourceVertexPositions.at(sv);
                    const uint32_t liveSrc = findLiveSource(sv);
                    const float oneWeight = 1.0f;
                    const uint32_t ref = patch.AddVertex(
                        origPos,
                        std::span<const uint32_t>(&liveSrc, 1u),
                        std::span<const float>(&oneWeight, 1u));
                    createdRefs[r * nv + vi] = ref;
                    nextTopo.createdVertexSourceIds.push_back(sv);
                    nextTopo.extrusionFactors.push_back(factor);
                    nextTopo.originalPositions.push_back(origPos);
                    nextTopo.centersLocal.push_back(source.face.centerLocal);
                    const auto dit = insetDirs.find(sv);
                    nextTopo.insetDirections.push_back(
                        dit != insetDirs.end() ? dit->second : NormalizeOr(source.face.centerLocal - origPos, {}));
                }
            }

            for (const auto& de : allEdges) {
                const auto key = std::make_pair((std::min)(de.a, de.b), (std::max)(de.a, de.b));
                if (edgeCounts[key] != 1) continue;
                const size_t ia = srcIndex.at(de.a);
                const size_t ib = srcIndex.at(de.b);
                for (size_t r = 0; r < rings; ++r) {
                    ClayMeshVertexRef q[4];
                    if (r == 0u) {
                        q[0] = resolveBaseRef(de.a);
                        q[1] = resolveBaseRef(de.b);
                    } else {
                        q[0] = CreatedVRef(createdRefs[(r - 1u) * nv + ia]);
                        q[1] = CreatedVRef(createdRefs[(r - 1u) * nv + ib]);
                    }
                    q[2] = CreatedVRef(createdRefs[r * nv + ib]);
                    q[3] = CreatedVRef(createdRefs[r * nv + ia]);
                    (void)patch.CreateFace(q, de.faceId);
                }
            }

            for (size_t fi = 0; fi < source.face.faceIds.size(); ++fi) {
                const auto& loop = source.face.faceLoops[fi];
                std::vector<ClayMeshVertexRef> cap;
                cap.reserve(loop.size());
                for (uint32_t sv : loop)
                    cap.push_back(CreatedVRef(createdRefs[(rings - 1u) * nv + srcIndex.at(sv)]));
                (void)patch.ReplaceFace(source.face.faceIds[fi], cap, source.face.faceIds[fi]);
            }

            auto hasOnlyExtrudeIncidentFaces = [&](uint32_t vid) -> bool {
                const auto inc = session.GetVertexFaces(vid);
                for (uint32_t fid : inc) {
                    if (!capFaceSet.count(fid) && !oldSideFaceSet.count(fid))
                        return false;
                }
                return true;
            };
            for (uint32_t sv : uniqueSrcVerts) {
                if (nextBoundaryVerts.count(sv)) continue;
                if (isVertAlive(sv) && hasOnlyExtrudeIncidentFaces(sv))
                    (void)patch.DeleteVertex(sv);
                if (const auto it = restoredBaseVerts.find(sv);
                    it != restoredBaseVerts.end() && isVertAlive(it->second) &&
                    hasOnlyExtrudeIncidentFaces(it->second)) {
                    (void)patch.DeleteVertex(it->second);
                }
            }
        }

        auto applyRes = session.ApplyPatch(patch);
        if (!applyRes) {
            session.Cancel();
            toolHost.SetStatus(applyRes.Message().empty() ? "Could not rebuild extrusion." : applyRes.Message().c_str(),
                               CLAY_SEVERITY_WARNING);
            return false;
        }
        auto patchRes = session.GetLastPatchResult();
        const size_t basePrefix = newlyRestoredBaseSourceIds.size();
        if (!patchRes ||
            patchRes->createdVertexIds.size() != basePrefix + nextTopo.createdVertexSourceIds.size()) {
            session.Cancel();
            return false;
        }

        const ExtrudeTopologyState savedTopo = topology;
        const ExtrudeGroupingMode savedGrouping = grouping;
        const int32_t savedDivisions = divisions;
        const std::vector<FrontPoint> savedFront = front;
        const std::vector<size_t> savedRingFront = ringFront;
        const std::vector<Vec3> savedPositions = positions;
        const std::vector<FrontKey> savedVertexKeys = vertexKeys;
        const auto savedRestoredBaseVerts = restoredBaseVerts;

        for (auto it = restoredBaseVerts.begin(); it != restoredBaseVerts.end(); ) {
            if (!session.IsAlive(CLAY_MESH_ELEM_VERTEX, it->second))
                it = restoredBaseVerts.erase(it);
            else
                ++it;
        }
        for (size_t i = 0; i < basePrefix; ++i)
            restoredBaseVerts[newlyRestoredBaseSourceIds[i]] = patchRes->createdVertexIds[i];

        nextTopo.newVertexIds.assign(
            patchRes->createdVertexIds.begin() + static_cast<std::ptrdiff_t>(basePrefix),
            patchRes->createdVertexIds.end());
        nextTopo.newFaceIds = std::move(patchRes->createdFaceIds);

        topology = std::move(nextTopo);
        grouping = nextGrouping;
        divisions = nextDivisions;
        BindFrontFromTopology(previousFront, regroup);

        (void)session.SetVertexPositionsSparse(topology.newVertexIds, positions);
        auto commitRes = session.Commit();
        if (!commitRes) {
            topology = savedTopo;
            grouping = savedGrouping;
            divisions = savedDivisions;
            front = savedFront;
            ringFront = savedRingFront;
            positions = savedPositions;
            vertexKeys = savedVertexKeys;
            restoredBaseVerts = savedRestoredBaseVerts;
            toolHost.SetStatus(commitRes.Message().empty() ? "Could not commit extrusion rebuild." : commitRes.Message().c_str(),
                               CLAY_SEVERITY_WARNING);
            return false;
        }
        SelectFrontComponents();
        return true;
    }

    std::vector<uint32_t> ResolveLiveFrontEdges() const {
        if (!IsEdge() || source.edge.strips.empty() || topology.newVertexIds.empty())
            return {};
        clay::ext::MeshEdit meshEdit(host);
        if (!meshEdit) return topology.frontEdgeIds;

        std::unordered_map<uint32_t, uint32_t> srcToFrontVert;
        for (const FrontPoint& fp : front)
            srcToFrontVert[fp.key.first] = fp.frontVertexId;

        auto sessionRes = meshEdit.BeginEdit(
            meshPath.c_str(), "ResolveExtrudeFrontEdges",
            CLAY_MESH_EDIT_INTENT_GENERIC, CLAY_MESH_RENDER_NONE);
        if (!sessionRes) return topology.frontEdgeIds;
        auto& session = sessionRes.Value();

        auto findEdgeBetween = [&](uint32_t va, uint32_t vb) -> uint32_t {
            const auto edges = session.GetVertexEdges(va);
            for (uint32_t eid : edges) {
                auto ev = session.GetEdgeVertices(eid);
                if (ev && ((ev->a == va && ev->b == vb) || (ev->a == vb && ev->b == va)))
                    return eid;
            }
            return CLAY_INVALID_INDEX;
        };

        std::unordered_map<uint32_t, uint32_t> stripEdgeToFront;
        for (const auto& strip : source.edge.strips) {
            const auto ia = srcToFrontVert.find(strip.a);
            const auto ib = srcToFrontVert.find(strip.b);
            if (ia == srcToFrontVert.end() || ib == srcToFrontVert.end())
                continue;
            const uint32_t fe = findEdgeBetween(ia->second, ib->second);
            if (fe != CLAY_INVALID_INDEX)
                stripEdgeToFront[strip.edgeId] = fe;
        }
        session.Cancel();

        std::vector<uint32_t> ordered;
        ordered.reserve(source.edge.edgeIds.size());
        for (uint32_t srcEdge : source.edge.edgeIds) {
            if (const auto it = stripEdgeToFront.find(srcEdge); it != stripEdgeToFront.end())
                ordered.push_back(it->second);
        }
        return ordered;
    }

    bool RebuildEdgeTopology(int32_t nextDivisions, const clay::ext::ToolHost& toolHost) {
        SyncFromLiveMesh();
        clay::ext::MeshEdit meshEdit(host);
        if (!meshEdit) return false;

        const std::vector<FrontPoint> previousFront = front;
        const size_t rings = static_cast<size_t>(nextDivisions) + 1u;
        const size_t srcCount = source.edge.sortedSourceVertices.size();
        if (srcCount == 0u || source.edge.strips.empty())
            return false;

        std::unordered_map<uint32_t, size_t> srcVertToIdx;
        srcVertToIdx.reserve(srcCount);
        for (size_t s = 0; s < srcCount; ++s)
            srcVertToIdx[source.edge.sortedSourceVertices[s]] = s;

        auto patch = meshEdit.CreatePatch();
        if (!patch) return false;

        for (uint32_t fid : topology.newFaceIds)
            (void)patch.DeleteFace(fid);
        for (uint32_t vid : topology.newVertexIds)
            (void)patch.DeleteVertex(vid);

        ExtrudeTopologyState nextTopo;
        nextTopo.centerLocal = source.edge.centerLocal;
        nextTopo.normalLocal = source.edge.averageFaceNormalLocal;

        std::vector<std::vector<uint32_t>> ringCreatedRefs(rings, std::vector<uint32_t>(srcCount, CLAY_INVALID_INDEX));
        for (size_t r = 0; r < rings; ++r) {
            const float factor = static_cast<float>(r + 1u) / static_cast<float>(rings);
            for (size_t s = 0; s < srcCount; ++s) {
                const uint32_t sv = source.edge.sortedSourceVertices[s];
                const Vec3 orig = source.edge.sourceVertexPositions[s];
                const uint32_t refId = patch.AddVertex(orig);
                if (refId == CLAY_INVALID_INDEX)
                    return false;
                ringCreatedRefs[r][s] = refId;
                nextTopo.createdVertexSourceIds.push_back(sv);
                nextTopo.extrusionFactors.push_back(factor);
                nextTopo.originalPositions.push_back(orig);
            }
        }

        for (const auto& strip : source.edge.strips) {
            const auto ia = srcVertToIdx.find(strip.a);
            const auto ib = srcVertToIdx.find(strip.b);
            if (ia == srcVertToIdx.end() || ib == srcVertToIdx.end())
                return false;
            const size_t sa = ia->second;
            const size_t sb = ib->second;
            for (size_t r = 0; r < rings; ++r) {
                ClayMeshVertexRef q[4];
                if (r == 0u) {
                    q[0] = ExistingVRef(strip.b);
                    q[1] = ExistingVRef(strip.a);
                } else {
                    q[0] = CreatedVRef(ringCreatedRefs[r - 1u][sb]);
                    q[1] = CreatedVRef(ringCreatedRefs[r - 1u][sa]);
                }
                q[2] = CreatedVRef(ringCreatedRefs[r][sa]);
                q[3] = CreatedVRef(ringCreatedRefs[r][sb]);
                if (!patch.CreateFace(q))
                    return false;
            }
        }

        auto sessionRes = meshEdit.BeginEdit(
            meshPath.c_str(), "Extrude Topology",
            CLAY_MESH_EDIT_INTENT_TOPOLOGY, CLAY_MESH_RENDER_FULL_REBUILD);
        if (!sessionRes) {
            toolHost.SetStatus(sessionRes.Message().empty() ? "Could not rebuild edge extrusion." : sessionRes.Message().c_str(),
                               CLAY_SEVERITY_WARNING);
            return false;
        }
        auto& session = sessionRes.Value();
        auto applyRes = session.ApplyPatch(patch);
        if (!applyRes) {
            session.Cancel();
            toolHost.SetStatus(applyRes.Message().empty() ? "Could not rebuild edge extrusion." : applyRes.Message().c_str(),
                               CLAY_SEVERITY_WARNING);
            return false;
        }
        auto patchRes = session.GetLastPatchResult();
        if (!patchRes ||
            patchRes->createdVertexIds.size() != nextTopo.createdVertexSourceIds.size()) {
            session.Cancel();
            toolHost.SetStatus("Edge extrusion rebuild returned mismatched vertex count.", CLAY_SEVERITY_WARNING);
            return false;
        }
        nextTopo.newVertexIds = std::move(patchRes->createdVertexIds);
        nextTopo.newFaceIds = std::move(patchRes->createdFaceIds);

        const ExtrudeTopologyState savedTopo = topology;
        const int32_t savedDivisions = divisions;
        const std::vector<FrontPoint> savedFront = front;
        const std::vector<size_t> savedRingFront = ringFront;
        const std::vector<Vec3> savedPositions = positions;
        const std::vector<FrontKey> savedVertexKeys = vertexKeys;

        topology = std::move(nextTopo);
        divisions = nextDivisions;
        BindFrontFromTopology(previousFront, false);

        (void)session.SetVertexPositionsSparse(topology.newVertexIds, positions);
        auto commitRes = session.Commit();
        if (!commitRes) {
            topology = savedTopo;
            divisions = savedDivisions;
            front = savedFront;
            ringFront = savedRingFront;
            positions = savedPositions;
            vertexKeys = savedVertexKeys;
            toolHost.SetStatus(commitRes.Message().empty() ? "Could not commit edge extrusion rebuild." : commitRes.Message().c_str(),
                               CLAY_SEVERITY_WARNING);
            return false;
        }
        topology.frontEdgeIds = ResolveLiveFrontEdges();
        SelectFrontComponents();
        return true;
    }
};

} // namespace

bool CaptureExtrudeSource(const clay::ext::HostContext& host,
                          const std::string& meshPath,
                          ClaySelectionMode mode,
                          ExtrudeSourceData& outSource,
                          ExtrudeEditFrame& outFrame,
                          std::string& outError) {
    outSource = {};
    outFrame = {};

    clay::ext::Selection sel(host);
    clay::ext::MeshEdit meshEdit(host);
    clay::ext::Scene scene(host);
    if (!sel || !meshEdit) {
        outError = "Mesh editing services unavailable.";
        return false;
    }

    auto snapRes = meshEdit.ReadMeshTopology(meshPath.c_str(), false);
    if (!snapRes || snapRes->Empty()) {
        outError = snapRes.Message().empty() ? "Active mesh has no geometry." : snapRes.Message();
        return false;
    }
    const IndexedTopology topo = BuildIndexedTopology(*snapRes);

    Mat4 world = Mat4::Identity();
    if (scene) {
        if (auto w = scene.GetWorldMatrix(nullptr, meshPath.c_str()))
            world = *w;
    }

    if (mode == CLAY_SELECT_FACE) {
        const auto selectedFaces = sel.SelectedComponents(CLAY_SELECT_FACE, meshPath.c_str());
        if (selectedFaces.empty()) {
            outError = "Select valid mesh faces to extrude.";
            return false;
        }

        outSource.isEdge = false;
        outSource.face.frontFaceOrder = selectedFaces;

        std::vector<uint32_t> sortedFaces = selectedFaces;
        std::sort(sortedFaces.begin(), sortedFaces.end());
        sortedFaces.erase(std::unique(sortedFaces.begin(), sortedFaces.end()), sortedFaces.end());

        Vec3 avgNormalLocal{};
        Vec3 centerAccum{};
        size_t centerCount = 0u;
        Vec3 hintEdgeWorld{};
        bool hasHintEdge = false;

        for (uint32_t fid : sortedFaces) {
            const int32_t df = topo.FindDenseFace(fid);
            if (df < 0 || static_cast<size_t>(df) >= topo.faceVertexCounts.size())
                continue;
            const uint32_t off = topo.faceOffsets[static_cast<size_t>(df)];
            const uint32_t cnt = topo.faceVertexCounts[static_cast<size_t>(df)];
            if (cnt < 3u || off + cnt > topo.faceVertexIndices.size())
                continue;

            std::vector<uint32_t> loop;
            std::vector<Vec3> pts;
            loop.reserve(cnt);
            pts.reserve(cnt);
            for (uint32_t k = 0; k < cnt; ++k) {
                const uint32_t dv = topo.faceVertexIndices[off + k];
                const uint32_t vid = topo.denseVertexIds[dv];
                const Vec3 p = topo.positions[dv];
                loop.push_back(vid);
                pts.push_back(p);
                if (outSource.face.sourceVertexPositions.emplace(vid, p).second) {
                    centerAccum += p;
                    ++centerCount;
                }
            }
            if (!hasHintEdge && pts.size() >= 2u) {
                const Vec3 ew = world.TransformVector(pts[1] - pts[0]);
                if (ew.LengthSq() > 1e-10f) {
                    hintEdgeWorld = ew.Normalized();
                    hasHintEdge = true;
                }
            }
            avgNormalLocal += ComputePolygonNormal(pts);
            outSource.face.faceIds.push_back(fid);
            outSource.face.faceLoops.push_back(std::move(loop));
        }

        if (outSource.face.faceIds.empty() || centerCount == 0u) {
            outError = "Select valid mesh faces to extrude.";
            return false;
        }

        outSource.face.centerLocal = centerAccum / static_cast<float>(centerCount);
        outSource.face.averageNormalLocal = NormalizeOr(avgNormalLocal, {0.0f, 1.0f, 0.0f});

        const Vec3 normalWorld = NormalizeOr(world.TransformVector(outSource.face.averageNormalLocal), {0.0f, 1.0f, 0.0f});
        outFrame.pivotWorld = world.TransformPoint(outSource.face.centerLocal);
        outFrame.planeWorld = BuildOrientationFromYNormal(normalWorld, hasHintEdge ? hintEdgeWorld : Vec3{1.0f, 0.0f, 0.0f});
        outFrame.normalWorld = outFrame.planeWorld;
        return true;
    }

    if (mode == CLAY_SELECT_EDGE) {
        const auto selectedEdges = sel.SelectedComponents(CLAY_SELECT_EDGE, meshPath.c_str());
        if (selectedEdges.empty()) {
            outError = "Select at least one boundary edge to extrude.";
            return false;
        }

        auto sessionRes = meshEdit.BeginEdit(
            meshPath.c_str(), "InspectEdgeExtrude",
            CLAY_MESH_EDIT_INTENT_GENERIC,
            CLAY_MESH_RENDER_NONE);
        if (!sessionRes) {
            outError = "Could not inspect selected edges.";
            return false;
        }
        auto& session = sessionRes.Value();

        struct VertAccum {
            Vec3 pos{};
            Vec3 normal{};
            Vec3 outward{};
            int incoming = 0;
            int outgoing = 0;
            std::vector<uint32_t> neighbors;
        };
        std::map<uint32_t, VertAccum> vertMap;
        std::unordered_set<uint32_t> uniqueEdges;
        outSource.isEdge = true;
        outSource.edge.edgeIds = selectedEdges;
        Vec3 hintEdgeWorld{};
        bool hasHintEdge = false;

        for (uint32_t eid : selectedEdges) {
            if (!uniqueEdges.insert(eid).second) {
                session.Cancel();
                outError = "Extrude references a stale or duplicate edge ID.";
                return false;
            }
            auto ev = session.GetEdgeVertices(eid);
            if (!ev) {
                session.Cancel();
                outError = "Extrude references a stale or invalid edge ID.";
                return false;
            }
            const int32_t da = topo.FindDenseVertex(ev->a);
            const int32_t db = topo.FindDenseVertex(ev->b);
            if (da < 0 || db < 0 || da == db) {
                session.Cancel();
                outError = "Extrude references invalid edge endpoints.";
                return false;
            }
            const uint64_t ek = PackDenseEdgeKey(da, db);
            const auto efIt = topo.edgeFaces.find(ek);
            if (efIt == topo.edgeFaces.end() || efIt->second.size() != 1u) {
                session.Cancel();
                outError = "Edge extrusion requires boundary edges with exactly one adjacent face.";
                return false;
            }

            const int32_t df = efIt->second.front();
            const uint32_t off = topo.faceOffsets[static_cast<size_t>(df)];
            const uint32_t cnt = topo.faceVertexCounts[static_cast<size_t>(df)];
            std::vector<Vec3> facePts;
            facePts.reserve(cnt);
            uint32_t orientedA = CLAY_INVALID_INDEX;
            uint32_t orientedB = CLAY_INVALID_INDEX;
            for (uint32_t k = 0; k < cnt; ++k) {
                const uint32_t dv0 = topo.faceVertexIndices[off + k];
                const uint32_t dv1 = topo.faceVertexIndices[off + ((k + 1u) % cnt)];
                facePts.push_back(topo.positions[dv0]);
                const uint32_t id0 = topo.denseVertexIds[dv0];
                const uint32_t id1 = topo.denseVertexIds[dv1];
                if ((id0 == ev->a && id1 == ev->b) || (id0 == ev->b && id1 == ev->a)) {
                    orientedA = id0;
                    orientedB = id1;
                }
            }
            if (orientedA == CLAY_INVALID_INDEX) {
                session.Cancel();
                outError = "Edge extrusion could not resolve source face winding.";
                return false;
            }
            const Vec3 fNormal = ComputePolygonNormal(facePts);
            if (fNormal.LengthSq() < 1e-12f) {
                session.Cancel();
                outError = "Edge extrusion requires a nondegenerate adjacent face.";
                return false;
            }

            const Vec3 pa = topo.positions[static_cast<size_t>(topo.FindDenseVertex(orientedA))];
            const Vec3 pb = topo.positions[static_cast<size_t>(topo.FindDenseVertex(orientedB))];
            const Vec3 outward = NormalizeOr((pb - pa).Cross(fNormal), {});
            if (outward.LengthSq() < 1e-12f) {
                session.Cancel();
                outError = "Edge extrusion cannot extrude a zero-length edge.";
                return false;
            }
            if (!hasHintEdge) {
                const Vec3 ew = world.TransformVector(pb - pa);
                if (ew.LengthSq() > 1e-10f) {
                    hintEdgeWorld = ew.Normalized();
                    hasHintEdge = true;
                }
            }

            outSource.edge.strips.push_back({eid, orientedA, orientedB});
            auto& va = vertMap[orientedA];
            va.pos = pa;
            va.normal += fNormal;
            va.outward += outward;
            va.neighbors.push_back(orientedB);
            ++va.outgoing;

            auto& vb = vertMap[orientedB];
            vb.pos = pb;
            vb.normal += fNormal;
            vb.outward += outward;
            vb.neighbors.push_back(orientedA);
            ++vb.incoming;
        }
        session.Cancel();

        Vec3 avgNormal{};
        Vec3 avgOutward{};
        Vec3 center{};
        for (const auto& [vid, acc] : vertMap) {
            if (acc.neighbors.size() > 2u || acc.incoming > 1 || acc.outgoing > 1) {
                outError = "Edge extrusion requires unbranched, consistently wound chains or loops.";
                return false;
            }
            if (acc.normal.LengthSq() < 1e-12f || acc.outward.LengthSq() < 1e-12f) {
                outError = "Edge extrusion directions cancel at a selected vertex.";
                return false;
            }
            outSource.edge.sortedSourceVertices.push_back(vid);
            outSource.edge.sourceVertexPositions.push_back(acc.pos);
            avgNormal += NormalizeOr(acc.normal, {});
            avgOutward += NormalizeOr(acc.outward, {});
            center += acc.pos;
        }
        if (outSource.edge.sortedSourceVertices.empty()) {
            outError = "Select boundary edges to extrude.";
            return false;
        }

        outSource.edge.centerLocal = center / static_cast<float>(outSource.edge.sortedSourceVertices.size());
        outSource.edge.averageFaceNormalLocal = NormalizeOr(avgNormal, {0.0f, 1.0f, 0.0f});
        outSource.edge.averageOutwardLocal = NormalizeOr(avgOutward, outSource.edge.averageFaceNormalLocal);

        const Vec3 normalWorld = NormalizeOr(
            world.TransformVector(outSource.edge.averageFaceNormalLocal), {0.0f, 1.0f, 0.0f});
        outFrame.pivotWorld = world.TransformPoint(outSource.edge.centerLocal);
        outFrame.planeWorld = BuildOrientationFromYNormal(normalWorld, hasHintEdge ? hintEdgeWorld : Vec3{1.0f, 0.0f, 0.0f});
        outFrame.normalWorld = outFrame.planeWorld;
        return true;
    }

    outError = "Select mesh faces or boundary edges to extrude.";
    return false;
}

bool StartExtrudeEditOperation(const clay::ext::HostContext& host,
                               const clay::ext::ToolHost& toolHost,
                               const std::string& meshPath,
                               ExtrudeSourceData source,
                               const ExtrudeEditFrame& frame,
                               std::string& outError) {
    auto state = std::make_shared<ExtrudeOpState>();
    state->host = host;
    state->meshPath = meshPath;
    state->source = std::move(source);
    state->frame = frame;

    clay::ext::EditOpSpec opSpec;
    opSpec.name = state->OpName();
    opSpec.commitCommandId = state->CommandId();
    opSpec.ownerPrimPath = state->meshPath;
    opSpec.sourcePivotWorld = frame.pivotWorld;
    opSpec.sourcePlaneWorld = frame.planeWorld;
    opSpec.sourceNormalWorld = frame.normalWorld;

    opSpec.onBegin = [state](const clay::ext::ToolHost& th) -> bool {
        state->world = state->ReadMeshWorldMatrix();
        state->inverseWorld = state->world.Inverse();
        state->insetFrame = Mat4::Identity();

        std::string resJson;
        std::string err;
        const std::string argsStr = state->BuildCommandArgs(0.0f).Dump();
        if (!th.ExecuteCommandJson(state->CommandId(), argsStr.c_str(), &resJson, &err)) {
            if (!err.empty()) th.SetStatus(err.c_str(), CLAY_SEVERITY_WARNING);
            return false;
        }
        if (!state->ParseTopologyResultJson(resJson, state->topology)) {
            th.SetStatus("Extrude command returned incomplete topology data.", CLAY_SEVERITY_WARNING);
            return false;
        }
        state->BindFrontFromTopology({}, false);
        state->WriteInteractivePositions();
        state->SelectFrontComponents();
        return !state->front.empty();
    };

    opSpec.onAccept = [state](const clay::ext::ToolHost&) -> bool {
        return state->FinishPendingParamEdit();
    };

    opSpec.onCancelPreview = [state](const clay::ext::ToolHost&) {
        if (!state->paramScrubActive) return;
        state->front = state->paramBeforeFront;
        state->positions = state->paramBeforePositions;
        state->insetFrame = state->paramBeforeInsetFrame;
        state->inset = state->paramBeforeInset;
        state->WriteInteractivePositions();
        state->paramScrubActive = false;
        state->paramBeforeFront.clear();
        state->paramBeforePositions.clear();
    };

    opSpec.describeCommit = [state](clay::ext::EditOpCommitData& out) {
        state->SyncFromLiveMesh();
        const std::string ref = StoreExtrudeFrontPlacement(state->BuildFrontPlacementPayload());
        out.commandId = state->CommandId();
        out.argsJson = state->BuildCommandArgs(0.0f, ref).Dump();

        Json data = Json::Object({
            {"meshId", state->meshPath},
            {"changed", true},
            {"newVertexIds", JsonUint32Array(state->topology.newVertexIds)},
            {"newFaceIds", JsonUint32Array(state->topology.newFaceIds)}
        });
        if (state->IsEdge()) {
            const std::vector<uint32_t> liveEdges = state->ResolveLiveFrontEdges();
            data.Set("frontEdgeIds", JsonUint32Array(liveEdges));
        }
        out.resultDataJson = data.Dump();
    };

    opSpec.collectOptions = [state](std::vector<clay::ext::ToolOptionValue>& opts) {
        if (!state->IsEdge()) {
            opts.push_back(MakeEnumOption(
                "grouping", "Faces", GroupingLabel(state->grouping),
                {"Connected", "Separate"}, true, {}, CLAY_TOOL_OPT_FLAG_NO_PERSIST));
            opts.push_back(MakeFloatFieldOption(
                "inset", "Inset", state->inset, 0.0f, 0.01f, {}, CLAY_TOOL_OPT_FLAG_NO_PERSIST));
        }
        opts.push_back(MakeIntDragOption(
            "divisions", "Divisions", state->divisions, 0, kMaxExtrudeDivisions, 0,
            {}, CLAY_TOOL_OPT_FLAG_NO_PERSIST));
    };

    opSpec.onOptionChanged = [state](const std::string& id, const ClayToolOptionDesc& val,
                                     bool committed, const clay::ext::ToolHost& th) {
        if (committed) {
            (void)state->FinishPendingParamEdit();
            return;
        }
        if (id == "inset" && !state->IsEdge() && std::isfinite(val.float_value)) {
            if (!state->paramScrubActive) {
                state->SyncFromLiveMesh();
                state->paramBeforeFront = state->front;
                state->paramBeforePositions = state->positions;
                state->paramBeforeInsetFrame = state->insetFrame;
                state->paramBeforeInset = state->inset;
                state->paramScrubActive = true;
            }
            state->inset = val.float_value;
            state->EvaluateRingPositions();
            state->WriteInteractivePositions();
        } else if (id == "divisions" || (id == "grouping" && !state->IsEdge())) {
            if (!state->FinishPendingParamEdit()) return;
            const int32_t nextDivs = (id == "divisions")
                ? std::clamp(val.int_value, 0, kMaxExtrudeDivisions)
                : state->divisions;
            const ExtrudeGroupingMode nextGroup = (id == "grouping" && val.string_value)
                ? GroupingFromString(val.string_value)
                : state->grouping;
            if (nextDivs == state->divisions && nextGroup == state->grouping)
                return;
            if (state->IsEdge())
                (void)state->RebuildEdgeTopology(nextDivs, th);
            else
                (void)state->RebuildFaceTopology(nextGroup, nextDivs, th);
        }
    };

    opSpec.captureComponentPoints = [state](std::vector<uint32_t>& vids,
                                            std::vector<ClayVec3>& worldPts) {
        if (state->front.empty()) return;
        state->world = state->ReadMeshWorldMatrix();
        state->inverseWorld = state->world.Inverse();
        state->SyncFromLiveMesh();

        vids.reserve(state->front.size());
        worldPts.reserve(state->front.size());
        for (const FrontPoint& fp : state->front) {
            vids.push_back(fp.frontVertexId);
            const Vec3 localActual = fp.point + fp.insetDirection * state->inset;
            worldPts.push_back(state->world.TransformPoint(localActual));
        }
    };

    opSpec.captureComponentBindings = [state](std::vector<ClayEditOpComponentBinding>& bindings,
                                              ClayEditOpFrameGrouping& grouping) {
        if (state->front.empty()) return;
        bindings.reserve(state->front.size());
        for (const FrontPoint& fp : state->front) {
            bindings.push_back(ClayEditOpComponentBinding{
                fp.frontVertexId,
                fp.key.first,
                fp.key.second
            });
        }
        grouping = (!state->IsEdge() && state->grouping == ExtrudeGroupingMode::Separate)
            ? CLAY_EDIT_OP_GROUP_PER_ELEMENT
            : CLAY_EDIT_OP_GROUP_CONNECTED;
    };

    opSpec.onTransformBegin = [state]() -> bool {
        if (!state->FinishPendingParamEdit()) return false;
        state->world = state->ReadMeshWorldMatrix();
        state->inverseWorld = state->world.Inverse();
        state->SyncFromLiveMesh();
        state->gestureBeforeFront = state->front;
        state->gestureBeforePositions = state->positions;
        state->gestureBeforeInsetFrame = state->insetFrame;
        state->gestureActive = true;
        return !state->front.empty();
    };

    opSpec.onTransformPreviewPoints = [state](Mat4 deltaWorld,
                                              std::span<const ClayVec3> pointsWorld,
                                              std::span<const ClayMat4> pointDeltasWorld) {
        if (!state->gestureActive) return;
        if (!pointsWorld.empty() && pointsWorld.size() != state->gestureBeforeFront.size())
            return;

        const Mat4 localDelta = state->inverseWorld * deltaWorld * state->world;
        state->insetFrame = localDelta * state->gestureBeforeInsetFrame;

        for (size_t i = 0; i < state->gestureBeforeFront.size(); ++i) {
            const FrontPoint& before = state->gestureBeforeFront[i];
            FrontPoint& cur = state->front[i];

            const Mat4 pointDelta = (pointDeltasWorld.size() == state->gestureBeforeFront.size())
                ? Mat4(pointDeltasWorld[i])
                : deltaWorld;
            const Mat4 pointLocal = state->inverseWorld * pointDelta * state->world;

            const Vec3 actualLocal = (pointsWorld.size() == state->gestureBeforeFront.size())
                ? state->inverseWorld.TransformPoint(Vec3(pointsWorld[i]))
                : localDelta.TransformPoint(before.point + before.insetDirection * state->inset);

            cur.insetDirection = pointLocal.TransformVector(before.insetDirection);
            const float beforeLen = state->world.TransformVector(before.insetDirection).Length();
            const float afterLen = state->world.TransformVector(cur.insetDirection).Length();
            if (afterLen > 1e-8f)
                cur.insetDirection *= (beforeLen / afterLen);
            else
                cur.insetDirection = {};
            cur.point = actualLocal - cur.insetDirection * state->inset;
        }
        state->EvaluateRingPositions();
        state->WriteInteractivePositions();
    };

    opSpec.onTransformPreview = [state](Mat4 deltaWorld) {
        if (!state->gestureActive) return;
        const Mat4 localDelta = state->inverseWorld * deltaWorld * state->world;
        state->insetFrame = localDelta * state->gestureBeforeInsetFrame;
        for (size_t i = 0; i < state->gestureBeforeFront.size(); ++i) {
            const FrontPoint& before = state->gestureBeforeFront[i];
            FrontPoint& cur = state->front[i];
            const Vec3 actualLocal = localDelta.TransformPoint(before.point + before.insetDirection * state->inset);
            cur.insetDirection = localDelta.TransformVector(before.insetDirection);
            const float beforeLen = state->world.TransformVector(before.insetDirection).Length();
            const float afterLen = state->world.TransformVector(cur.insetDirection).Length();
            if (afterLen > 1e-8f)
                cur.insetDirection *= (beforeLen / afterLen);
            else
                cur.insetDirection = {};
            cur.point = actualLocal - cur.insetDirection * state->inset;
        }
        state->EvaluateRingPositions();
        state->WriteInteractivePositions();
    };

    opSpec.onTransformCommit = [state](const std::string& name) -> bool {
        const bool ok = state->CommitStrokePositions(
            state->gestureBeforePositions,
            !name.empty() ? name.c_str() : "Transform Extrusion");
        state->gestureActive = false;
        state->gestureBeforeFront.clear();
        state->gestureBeforePositions.clear();
        return ok;
    };

    opSpec.onTransformCancel = [state]() {
        if (!state->gestureActive) return;
        state->front = state->gestureBeforeFront;
        state->positions = state->gestureBeforePositions;
        state->insetFrame = state->gestureBeforeInsetFrame;
        state->WriteInteractivePositions();
        state->gestureActive = false;
        state->gestureBeforeFront.clear();
        state->gestureBeforePositions.clear();
    };

    opSpec.captureStateSnapshot = [state]() -> std::shared_ptr<void> {
        auto snap = std::make_shared<ExtrudeStateSnapshot>();
        snap->insetFrame = state->insetFrame;
        snap->grouping = state->grouping;
        snap->inset = state->inset;
        snap->divisions = state->divisions;
        snap->topology = state->topology;
        snap->front = state->front;
        snap->ringFront = state->ringFront;
        snap->positions = state->positions;
        snap->vertexKeys = state->vertexKeys;
        snap->restoredBaseVerts = state->restoredBaseVerts;
        return snap;
    };

    opSpec.restoreStateSnapshot = [state](const std::shared_ptr<void>& rawSnap) {
        const auto snap = std::static_pointer_cast<const ExtrudeStateSnapshot>(rawSnap);
        if (!snap) return;
        state->insetFrame = snap->insetFrame;
        state->grouping = snap->grouping;
        state->inset = snap->inset;
        state->divisions = snap->divisions;
        state->topology = snap->topology;
        state->front = snap->front;
        state->ringFront = snap->ringFront;
        state->positions = snap->positions;
        state->vertexKeys = snap->vertexKeys;
        state->restoredBaseVerts = snap->restoredBaseVerts;
        state->paramScrubActive = false;
        state->gestureActive = false;
        if (state->IsEdge())
            state->topology.frontEdgeIds = state->ResolveLiveFrontEdges();
        state->SelectFrontComponents();
    };

    return toolHost.BeginEditOperation(std::move(opSpec), &outError);
}

} // namespace clay::mesh_modeling::m1
