#include "RetopoMeshCommands.h"

#include "RetopoDefinition.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <span>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace clay::retopo {
namespace {

using clay::ext::CommandOutcome;
using clay::ext::CommandRegistry;
using clay::ext::CommandSpec;
using clay::ext::HostContext;
using clay::ext::Json;
using clay::ext::MeshEdit;
using clay::ext::MeshEditSession;
using clay::ext::MeshIndexedSnapshot;
using clay::ext::MeshPatchBuilder;
using clay::ext::MeshTopologyData;
using clay::ext::Result;
using clay::ext::Scene;
using clay::ext::VariantValue;

struct RetopoBindingArgument {
    int                          index = -1;
    std::optional<std::uint32_t> vertex;
    std::optional<std::uint32_t> edge;
    std::optional<float>         t;
};

struct RetopoMeshArguments {
    Json                                              canonical = Json::Object({});
    std::vector<float>                                vertices;
    std::vector<std::vector<int>>                     faces;
    std::optional<std::vector<RetopoBindingArgument>> bindings;
    std::optional<std::string>                        meshId;
    std::optional<std::string>                        definitionId;
    std::optional<std::string>                        name;
};

CommandOutcome StructuredFail(std::string code, std::string path, std::string message) {
    return CommandOutcome::Fail(std::move(message), std::move(code), std::move(path));
}

bool DecodeRetopoMeshArguments(const Json& args,
                               RetopoMeshArguments& out,
                               std::string& errCode,
                               std::string& errPath,
                               std::string& errMsg) {
    if (!args.IsObject()) {
        errCode = "invalid_arguments";
        errPath = "";
        errMsg = "Arguments must be a JSON object.";
        return false;
    }
    static const std::set<std::string_view> kAllowed{
        "vertices", "faces", "bindings", "meshId", "definitionId", "name"
    };
    for (const auto& [k, ignored] : args.AsObject()) {
        (void)ignored;
        if (!kAllowed.contains(k)) {
            errCode = "unknown_property";
            errPath = "/" + k;
            errMsg = "Unexpected argument property.";
            return false;
        }
    }
    out.canonical = args;

    const Json* vertsVal = args.Get("vertices");
    if (!vertsVal || !vertsVal->IsArray() || vertsVal->AsArray().size() < 3u) {
        errCode = "invalid_argument";
        errPath = "/vertices";
        errMsg = "vertices array is required.";
        return false;
    }
    const auto& vertsArr = vertsVal->AsArray();
    out.vertices.reserve(vertsArr.size());
    for (size_t i = 0; i < vertsArr.size(); ++i) {
        float f = 0.0f;
        if (!DecodeFiniteFloat(vertsArr[i], f)) {
            errCode = "invalid_type";
            errPath = "/vertices/" + std::to_string(i);
            errMsg = "Expected finite number.";
            return false;
        }
        out.vertices.push_back(f);
    }

    const Json* facesVal = args.Get("faces");
    if (!facesVal || !facesVal->IsArray() || facesVal->AsArray().empty()) {
        errCode = "invalid_argument";
        errPath = "/faces";
        errMsg = "faces array is required.";
        return false;
    }
    const auto& facesArr = facesVal->AsArray();
    out.faces.reserve(facesArr.size());
    for (size_t fi = 0; fi < facesArr.size(); ++fi) {
        const Json& faceArr = facesArr[fi];
        if (!faceArr.IsArray() || faceArr.AsArray().size() < 3u) {
            errCode = "invalid_type";
            errPath = "/faces/" + std::to_string(fi);
            errMsg = "Each face needs at least 3 vertex indices.";
            return false;
        }
        const auto& faceItems = faceArr.AsArray();
        std::vector<int> indices;
        indices.reserve(faceItems.size());
        for (size_t ci = 0; ci < faceItems.size(); ++ci) {
            int idx = -1;
            if (!DecodeIntValue(faceItems[ci], idx) || idx < 0) {
                errCode = "invalid_type";
                errPath = "/faces/" + std::to_string(fi) + "/" + std::to_string(ci);
                errMsg = "Expected non-negative integer.";
                return false;
            }
            indices.push_back(idx);
        }
        out.faces.push_back(std::move(indices));
    }

    if (const Json* bindingsVal = args.Get("bindings")) {
        if (!bindingsVal->IsArray()) {
            errCode = "invalid_type";
            errPath = "/bindings";
            errMsg = "bindings must be an array.";
            return false;
        }
        const auto& bindingsArr = bindingsVal->AsArray();
        std::vector<RetopoBindingArgument> list;
        list.reserve(bindingsArr.size());
        static const std::set<std::string_view> kBindingKeys{"index", "vertex", "edge", "t"};
        for (size_t bi = 0; bi < bindingsArr.size(); ++bi) {
            const Json& item = bindingsArr[bi];
            const std::string bp = "/bindings/" + std::to_string(bi);
            if (!item.IsObject()) {
                errCode = "invalid_type";
                errPath = bp;
                errMsg = "Binding must be an object.";
                return false;
            }
            for (const auto& [k, ignored] : item.AsObject()) {
                (void)ignored;
                if (!kBindingKeys.contains(k)) {
                    errCode = "unknown_property";
                    errPath = bp + "/" + k;
                    errMsg = "Unexpected binding property.";
                    return false;
                }
            }
            RetopoBindingArgument b;
            const Json* idxVal = item.Get("index");
            if (!idxVal || !DecodeIntValue(*idxVal, b.index) || b.index < 0) {
                errCode = "invalid_argument";
                errPath = bp + "/index";
                errMsg = "Binding index must be a non-negative integer.";
                return false;
            }
            if (const Json* vVal = item.Get("vertex")) {
                uint32_t v = 0;
                if (!DecodeUInt32Value(*vVal, v)) {
                    errCode = "invalid_type";
                    errPath = bp + "/vertex";
                    errMsg = "Expected non-negative integer.";
                    return false;
                }
                b.vertex = v;
            }
            if (const Json* eVal = item.Get("edge")) {
                uint32_t e = 0;
                if (!DecodeUInt32Value(*eVal, e)) {
                    errCode = "invalid_type";
                    errPath = bp + "/edge";
                    errMsg = "Expected non-negative integer.";
                    return false;
                }
                b.edge = e;
            }
            if (const Json* tVal = item.Get("t")) {
                float t = 0.0f;
                if (!DecodeFiniteFloat(*tVal, t)) {
                    errCode = "invalid_type";
                    errPath = bp + "/t";
                    errMsg = "Expected finite number.";
                    return false;
                }
                b.t = t;
            }
            list.push_back(b);
        }
        out.bindings = std::move(list);
    }

    if (const Json* meshIdVal = args.Get("meshId")) {
        if (!meshIdVal->IsString() || meshIdVal->AsString().empty()) {
            errCode = "invalid_type";
            errPath = "/meshId";
            errMsg = "meshId must be a non-empty string.";
            return false;
        }
        out.meshId = meshIdVal->AsString();
    }
    if (const Json* defIdVal = args.Get("definitionId")) {
        if (!defIdVal->IsString() || defIdVal->AsString().empty()) {
            errCode = "invalid_type";
            errPath = "/definitionId";
            errMsg = "definitionId must be a non-empty string.";
            return false;
        }
        out.definitionId = defIdVal->AsString();
    }
    if (const Json* nameVal = args.Get("name")) {
        if (!nameVal->IsString() || nameVal->AsString().empty()) {
            errCode = "invalid_type";
            errPath = "/name";
            errMsg = "name must be a non-empty string.";
            return false;
        }
        out.name = nameVal->AsString();
    }
    return true;
}

bool ResolveVertexBindings(const RetopoMeshArguments& args,
                           int vertexCount,
                           std::vector<RetopoMeshVertexBinding>& out,
                           std::string& error) {
    out.assign(static_cast<size_t>(vertexCount), {});
    if (!args.bindings)
        return true;
    for (const RetopoBindingArgument& binding : *args.bindings) {
        if (binding.index < 0 || binding.index >= vertexCount) {
            error = "Retopo mesh binding references an invalid vertex.";
            return false;
        }
        RetopoMeshVertexBinding& resolved = out[static_cast<size_t>(binding.index)];
        if (binding.vertex)
            resolved.existingVertex = VertexId{*binding.vertex};
        if (binding.edge)
            resolved.boundaryEdge = EdgeId{*binding.edge};
        if (binding.t)
            resolved.boundaryEdgeT = std::clamp(*binding.t, 0.0f, 1.0f);
    }
    return true;
}

std::vector<Vec3> BuildWorldVertices(const std::vector<float>& vertices) {
    std::vector<Vec3> result;
    result.reserve(vertices.size() / 3u);
    for (size_t i = 0; i + 2u < vertices.size(); i += 3u)
        result.push_back({vertices[i], vertices[i + 1u], vertices[i + 2u]});
    return result;
}

std::vector<Vec3> ComputeAveragedCornerNormals(
    std::span<const Vec3> positions,
    std::span<const uint32_t> faceVertexCounts,
    std::span<const uint32_t> faceVertexIndices) {
    const size_t vCount = positions.size();
    std::vector<Vec3> vertNormals(vCount, Vec3{0.0f, 0.0f, 0.0f});

    size_t offset = 0u;
    for (uint32_t count : faceVertexCounts) {
        if (count >= 3u && offset + count <= faceVertexIndices.size()) {
            Vec3 faceNormal{0.0f, 0.0f, 0.0f};
            for (uint32_t j = 0; j < count; ++j) {
                const uint32_t i0 = faceVertexIndices[offset + j];
                const uint32_t i1 = faceVertexIndices[offset + ((j + 1u) % count)];
                if (i0 >= vCount || i1 >= vCount)
                    continue;
                const Vec3& p0 = positions[i0];
                const Vec3& p1 = positions[i1];
                faceNormal.x += (p0.y - p1.y) * (p0.z + p1.z);
                faceNormal.y += (p0.z - p1.z) * (p0.x + p1.x);
                faceNormal.z += (p0.x - p1.x) * (p0.y + p1.y);
            }
            for (uint32_t j = 0; j < count; ++j) {
                const uint32_t vi = faceVertexIndices[offset + j];
                if (vi < vCount)
                    vertNormals[vi] += faceNormal;
            }
        }
        offset += count;
    }

    for (Vec3& n : vertNormals) {
        if (n.LengthSq() > 1.0e-12f)
            n = n.Normalized();
        else
            n = {0.0f, 1.0f, 0.0f};
    }

    std::vector<Vec3> cornerNormals;
    cornerNormals.reserve(faceVertexIndices.size());
    for (uint32_t vi : faceVertexIndices) {
        cornerNormals.push_back((vi < vCount) ? vertNormals[vi] : Vec3{0.0f, 1.0f, 0.0f});
    }
    return cornerNormals;
}

uint64_t UndirectedEdgeKey(int a, int b) noexcept {
    const uint32_t lo = static_cast<uint32_t>(std::min(a, b));
    const uint32_t hi = static_cast<uint32_t>(std::max(a, b));
    return (static_cast<uint64_t>(lo) << 32u) | hi;
}

bool HasOwnedRetopoSubset(const Scene& scene,
                          ClayCommandContext* ctx,
                          const std::string& meshPath,
                          const std::string& subsetName) {
    const std::string subsetPath = meshPath + "/" + subsetName;
    auto usdType = scene.GetPrimUsdTypeName(ctx, subsetPath.c_str());
    if (!usdType || *usdType != "GeomSubset")
        return false;
    auto famVal = scene.ReadAttribute(ctx, subsetPath.c_str(), "familyName");
    return famVal && famVal->AsString() == "retopoBake";
}

bool AuthorRetopoBakeSubset(const Scene& scene,
                            ClayCommandContext* ctx,
                            const std::string& meshPath,
                            const std::string& definitionId,
                            std::vector<int32_t> faceIndices,
                            std::string& error) {
    if (auto res = scene.WriteAttribute(ctx, meshPath.c_str(), "subsetFamily:retopoBake:familyType",
                                        VariantValue::Token("unrestricted"), "token");
        !res) {
        error = res.Message();
        return false;
    }

    const std::string subsetName = RetopoBakeSubsetName(definitionId);
    const std::string subsetPath = meshPath + "/" + subsetName;
    if (!scene.GetPrimUsdTypeName(ctx, subsetPath.c_str()).Ok()) {
        if (auto res = scene.DefineTypedPrim(ctx, subsetPath.c_str(), "GeomSubset"); !res) {
            error = res.Message();
            return false;
        }
    }

    if (auto res = scene.WriteAttribute(ctx, subsetPath.c_str(), "elementType",
                                        VariantValue::Token("face"), "token");
        !res) {
        error = res.Message();
        return false;
    }
    if (auto res = scene.WriteAttribute(ctx, subsetPath.c_str(), "familyName",
                                        VariantValue::Token("retopoBake"), "token");
        !res) {
        error = res.Message();
        return false;
    }
    if (auto res = scene.WriteAttribute(ctx, subsetPath.c_str(), "indices",
                                        VariantValue::Int32Array(std::move(faceIndices)), "int[]");
        !res) {
        error = res.Message();
        return false;
    }
    return true;
}

constexpr ClayMeshVertexRef MakeVertexRef(ClayBool isCreated, uint32_t id) noexcept {
    return ClayMeshVertexRef{isCreated, {0u, 0u, 0u}, id};
}

struct RetopoBoundaryEdgeSplit {
    float             t = 0.0f;
    ClayMeshVertexRef ref = MakeVertexRef(CLAY_FALSE, 0u);
};

bool InsertBoundaryEdgeSplits(const RetopoMeshIndex& targetIndex,
                              EdgeId edge,
                              std::vector<RetopoBoundaryEdgeSplit> splits,
                              std::string& error,
                              const std::unordered_set<uint32_t>& excludedFaceIds,
                              std::map<uint32_t, std::vector<ClayMeshVertexRef>>& replacements) {
    if (!edge.IsValid() || splits.empty())
        return true;

    std::sort(splits.begin(), splits.end(),
              [](const RetopoBoundaryEdgeSplit& lhs, const RetopoBoundaryEdgeSplit& rhs) { return lhs.t < rhs.t; });
    splits.erase(std::unique(splits.begin(), splits.end(),
                             [](const RetopoBoundaryEdgeSplit& lhs, const RetopoBoundaryEdgeSplit& rhs) {
                                 return std::fabs(lhs.t - rhs.t) <= 1.0e-5f;
                             }),
                 splits.end());

    const auto edgeVerts = targetIndex.EdgeVerticesDense(static_cast<int>(edge.value));
    if (!edgeVerts) {
        error = "Retopo boundary edge no longer exists.";
        return false;
    }
    const int denseA = edgeVerts->first;
    const int denseB = edgeVerts->second;
    const VertexId vA = targetIndex.VertexIdAt(denseA);
    const VertexId vB = targetIndex.VertexIdAt(denseB);
    if (!vA.IsValid() || !vB.IsValid()) {
        error = "Retopo boundary edge no longer exists.";
        return false;
    }

    std::vector<int> incidentDenseFaces;
    for (int f : targetIndex.VertexFacesDense(denseA)) {
        const FaceId fid = targetIndex.FaceIdAt(f);
        if (fid.IsValid() && excludedFaceIds.contains(fid.value))
            continue;
        const auto fv = targetIndex.FaceVerticesDense(f);
        bool hasEdge = false;
        for (size_t i = 0; i < fv.size(); ++i) {
            const int u = fv[i];
            const int v = fv[(i + 1u) % fv.size()];
            if ((u == denseA && v == denseB) || (u == denseB && v == denseA)) {
                hasEdge = true;
                break;
            }
        }
        if (hasEdge)
            incidentDenseFaces.push_back(f);
    }

    if (incidentDenseFaces.size() != 1u) {
        error = "Retopo boundary split target is not a boundary edge.";
        return false;
    }

    const int targetDenseFace = incidentDenseFaces.front();
    const FaceId targetFaceId = targetIndex.FaceIdAt(targetDenseFace);
    auto& faceVertices = replacements[targetFaceId.value];
    if (faceVertices.empty()) {
        for (int dv : targetIndex.FaceVerticesDense(targetDenseFace)) {
            const VertexId vid = targetIndex.VertexIdAt(dv);
            faceVertices.push_back(MakeVertexRef(CLAY_FALSE, vid.value));
        }
    }
    if (faceVertices.size() < 3u) {
        error = "Retopo boundary split target face is invalid.";
        return false;
    }

    std::vector<ClayMeshVertexRef> newFace;
    newFace.reserve(faceVertices.size() + splits.size());
    bool inserted = false;
    for (size_t i = 0; i < faceVertices.size(); ++i) {
        const auto current = faceVertices[i];
        const auto next = faceVertices[(i + 1u) % faceVertices.size()];
        newFace.push_back(current);
        if (current.is_created != 0u || next.is_created != 0u)
            continue;
        if (current.id == vA.value && next.id == vB.value) {
            for (const RetopoBoundaryEdgeSplit& split : splits)
                newFace.push_back(split.ref);
            inserted = true;
        } else if (current.id == vB.value && next.id == vA.value) {
            for (auto it = splits.rbegin(); it != splits.rend(); ++it)
                newFace.push_back(it->ref);
            inserted = true;
        }
    }

    if (!inserted) {
        error = "Retopo boundary edge was not found on its adjacent face.";
        return false;
    }

    faceVertices = std::move(newFace);
    return true;
}

CommandOutcome AppendToExistingMesh(const Scene& scene,
                                    const MeshEdit& meshEdit,
                                    ClayCommandContext* ctx,
                                    const std::string& targetMeshId,
                                    const std::vector<Vec3>& worldVertices,
                                    const std::vector<RetopoMeshVertexBinding>& bindings,
                                    const std::vector<std::vector<int>>& faces,
                                    const RetopoMeshArguments& args) {
    auto beforeSnapRes = meshEdit.ReadMeshTopology(targetMeshId.c_str(), false, ctx);
    if (!beforeSnapRes || beforeSnapRes->Empty()) {
        return CommandOutcome::Fail(
            beforeSnapRes.Message().empty() ? "Retopo target mesh is not editable." : beforeSnapRes.Message());
    }
    const MeshIndexedSnapshot& beforeSnap = *beforeSnapRes;

    auto worldRes = scene.GetWorldMatrix(ctx, targetMeshId.c_str(), true);
    const Mat4 world = worldRes ? *worldRes : Mat4::Identity();
    const Mat4 worldInv = world.Inverse();

    RetopoMeshIndex targetIndex;
    if (!targetIndex.Build(targetMeshId, beforeSnap, world, {}))
        return CommandOutcome::Fail("Retopo target mesh has invalid geometry.");

    const std::vector<FaceId> owned = args.definitionId
        ? ReadRetopoBakedFaces(scene, ctx, targetMeshId, beforeSnap, *args.definitionId)
        : std::vector<FaceId>{};
    std::unordered_set<uint32_t> ownedSet;
    ownedSet.reserve(owned.size());
    for (FaceId f : owned) {
        if (f.IsValid())
            ownedSet.insert(f.value);
    }

    std::unordered_map<uint32_t, std::vector<Vec3>> priorFaceNormals;
    std::unordered_map<uint32_t, std::vector<uint32_t>> priorFaceVertIds;
    if (beforeSnap.cornerNormals.size() == beforeSnap.faceVertexIndices.size()) {
        size_t cornerOff = 0u;
        for (size_t fi = 0; fi < beforeSnap.faceVertexCounts.size(); ++fi) {
            const uint32_t cnt = beforeSnap.faceVertexCounts[fi];
            const uint32_t fid = fi < beforeSnap.denseFaceIds.size()
                ? beforeSnap.denseFaceIds[fi]
                : static_cast<uint32_t>(fi);
            if (cornerOff + cnt <= beforeSnap.cornerNormals.size()) {
                priorFaceNormals[fid].assign(
                    beforeSnap.cornerNormals.begin() + static_cast<ptrdiff_t>(cornerOff),
                    beforeSnap.cornerNormals.begin() + static_cast<ptrdiff_t>(cornerOff + cnt));
                std::vector<uint32_t> fVerts;
                fVerts.reserve(cnt);
                for (uint32_t j = 0; j < cnt; ++j) {
                    const uint32_t dv = beforeSnap.faceVertexIndices[cornerOff + j];
                    fVerts.push_back(dv < beforeSnap.denseVertexIds.size() ? beforeSnap.denseVertexIds[dv] : dv);
                }
                priorFaceVertIds[fid] = std::move(fVerts);
            }
            cornerOff += cnt;
        }
    }

    std::unordered_set<uint32_t> retainedFaceIds;
    retainedFaceIds.reserve(beforeSnap.denseFaceIds.size());
    for (uint32_t fid : beforeSnap.denseFaceIds) {
        if (!ownedSet.contains(fid))
            retainedFaceIds.insert(fid);
    }

    auto hasRetainedFace = [&](VertexId vertex) -> bool {
        const auto dense = targetIndex.DenseVertex(vertex);
        if (!dense)
            return false;
        for (int df : targetIndex.VertexFacesDense(*dense)) {
            const FaceId fid = targetIndex.FaceIdAt(df);
            if (!fid.IsValid() || !ownedSet.contains(fid.value))
                return true;
        }
        return false;
    };

    std::unordered_map<uint64_t, size_t> edgeIncidentCount;
    edgeIncidentCount.reserve(targetIndex.EdgeCount());
    for (size_t f = 0; f < targetIndex.FaceCount(); ++f) {
        const FaceId fid = targetIndex.FaceIdAt(static_cast<int>(f));
        if (fid.IsValid() && ownedSet.contains(fid.value))
            continue;
        const auto fv = targetIndex.FaceVerticesDense(static_cast<int>(f));
        for (size_t i = 0; i < fv.size(); ++i)
            ++edgeIncidentCount[UndirectedEdgeKey(fv[i], fv[(i + 1u) % fv.size()])];
    }

    std::set<int> boundaryDenseVerts;
    for (size_t e = 0; e < targetIndex.EdgeCount(); ++e) {
        const auto ev = targetIndex.EdgeVerticesDense(static_cast<int>(e));
        if (!ev)
            continue;
        const auto it = edgeIncidentCount.find(UndirectedEdgeKey(ev->first, ev->second));
        if (it != edgeIncidentCount.end() && it->second == 1u) {
            boundaryDenseVerts.insert(ev->first);
            boundaryDenseVerts.insert(ev->second);
        }
    }

    Vec3 minV = worldVertices.front();
    Vec3 maxV = worldVertices.front();
    for (Vec3 v : worldVertices) {
        minV.x = std::min(minV.x, v.x); minV.y = std::min(minV.y, v.y); minV.z = std::min(minV.z, v.z);
        maxV.x = std::max(maxV.x, v.x); maxV.y = std::max(maxV.y, v.y); maxV.z = std::max(maxV.z, v.z);
    }
    const float matchTolerance = std::max(1.0e-4f, (maxV - minV).Length() * 1.0e-5f);
    const float matchToleranceSq = matchTolerance * matchTolerance;
    const auto positions = targetIndex.Positions();

    auto findMatchingBoundaryVertex = [&](Vec3 worldPt) -> std::optional<VertexId> {
        VertexId best;
        float bestDistSq = matchToleranceSq;
        for (int dv : boundaryDenseVerts) {
            const size_t off = static_cast<size_t>(dv) * 3u;
            if (off + 2u >= positions.size())
                continue;
            const Vec3 local{positions[off], positions[off + 1u], positions[off + 2u]};
            const float dSq = DistanceSq(world.TransformPoint(local), worldPt);
            if (dSq > bestDistSq)
                continue;
            bestDistSq = dSq;
            best = targetIndex.VertexIdAt(dv);
        }
        return best.IsValid() ? std::optional<VertexId>(best) : std::nullopt;
    };

    auto editRes = meshEdit.BeginEdit(
        targetMeshId.c_str(),
        "Bake Retopo Mesh",
        CLAY_MESH_EDIT_INTENT_TOPOLOGY,
        CLAY_MESH_RENDER_FULL_REBUILD,
        ctx);
    if (!editRes) {
        return CommandOutcome::Fail(
            editRes.Message().empty() ? "Retopo target mesh is not editable." : editRes.Message());
    }
    MeshEditSession edit = std::move(*editRes);

    MeshPatchBuilder patch = meshEdit.CreatePatch();
    if (!patch) {
        edit.Cancel();
        return CommandOutcome::Fail("Failed to allocate mesh patch.");
    }

    for (FaceId face : owned)
        (void)patch.DeleteFace(face.value);

    std::vector<ClayMeshVertexRef> refs;
    refs.reserve(worldVertices.size());
    std::unordered_map<uint32_t, std::vector<RetopoBoundaryEdgeSplit>> edgeSplits;
    for (size_t i = 0; i < worldVertices.size(); ++i) {
        const Vec3 worldVertex = worldVertices[i];
        const RetopoMeshVertexBinding binding = i < bindings.size() ? bindings[i] : RetopoMeshVertexBinding{};
        if (binding.existingVertex.IsValid() &&
            edit.IsAlive(CLAY_MESH_ELEM_VERTEX, binding.existingVertex.value) &&
            hasRetainedFace(binding.existingVertex)) {
            refs.push_back(MakeVertexRef(CLAY_FALSE, binding.existingVertex.value));
            continue;
        }
        if (binding.boundaryEdge.IsValid() && binding.boundaryEdge.value < targetIndex.EdgeCount()) {
            const Vec3 local = worldInv.TransformPoint(worldVertex);
            const uint32_t created = patch.AddVertex(local);
            const ClayMeshVertexRef ref = MakeVertexRef(CLAY_TRUE, created);
            refs.push_back(ref);
            edgeSplits[binding.boundaryEdge.value].push_back({binding.boundaryEdgeT, ref});
            continue;
        }
        if (std::optional<VertexId> existing = findMatchingBoundaryVertex(worldVertex)) {
            refs.push_back(MakeVertexRef(CLAY_FALSE, existing->value));
            continue;
        }
        const Vec3 local = worldInv.TransformPoint(worldVertex);
        refs.push_back(MakeVertexRef(CLAY_TRUE, patch.AddVertex(local)));
    }

    std::string splitErr;
    std::map<uint32_t, std::vector<ClayMeshVertexRef>> replacements;
    for (auto& entry : edgeSplits) {
        if (!InsertBoundaryEdgeSplits(targetIndex, EdgeId{entry.first}, std::move(entry.second),
                                      splitErr, ownedSet, replacements)) {
            edit.Cancel();
            return CommandOutcome::Fail(splitErr);
        }
    }

    for (auto& [faceIdVal, verts] : replacements)
        (void)patch.ReplaceFace(faceIdVal, verts);

    std::unordered_set<uint32_t> retainedRefs;
    for (const ClayMeshVertexRef& ref : refs) {
        if (ref.is_created == 0u)
            retainedRefs.insert(ref.id);
    }

    std::unordered_set<uint32_t> oldVertices;
    for (FaceId face : owned) {
        if (const auto df = targetIndex.DenseFace(face)) {
            for (int dv : targetIndex.FaceVerticesDense(*df)) {
                const VertexId vid = targetIndex.VertexIdAt(dv);
                if (vid.IsValid())
                    oldVertices.insert(vid.value);
            }
        }
    }
    for (uint32_t vid : oldVertices) {
        if (!hasRetainedFace(VertexId{vid}) && !retainedRefs.contains(vid))
            (void)patch.DeleteVertex(vid);
    }

    for (const std::vector<int>& face : faces) {
        std::vector<ClayMeshVertexRef> faceRefs;
        faceRefs.reserve(face.size());
        bool duplicateRef = false;
        for (int index : face) {
            const ClayMeshVertexRef ref = refs[static_cast<size_t>(index)];
            for (const ClayMeshVertexRef& existing : faceRefs) {
                if (existing.is_created == ref.is_created && existing.id == ref.id) {
                    duplicateRef = true;
                    break;
                }
            }
            if (duplicateRef)
                break;
            faceRefs.push_back(ref);
        }
        if (duplicateRef || faceRefs.size() < 3u) {
            edit.Cancel();
            return CommandOutcome::Fail("Retopo boundary bindings collapse a preview face. The mesh was not changed.");
        }
        (void)patch.CreateFace(faceRefs);
    }

    if (auto patchRes = edit.ApplyPatch(patch); !patchRes) {
        edit.Cancel();
        return CommandOutcome::Fail(
            patchRes.Message().empty() ? "Retopo mesh extension failed." : patchRes.Message());
    }

    auto afterSnapRes = meshEdit.ReadMeshTopology(targetMeshId.c_str(), false, ctx);
    if (!afterSnapRes || afterSnapRes->Empty()) {
        edit.Cancel();
        return CommandOutcome::Fail(
            afterSnapRes.Message().empty() ? "Failed to read baked mesh state." : afterSnapRes.Message());
    }
    const MeshIndexedSnapshot& afterSnap = *afterSnapRes;

    std::vector<int32_t> createdFaceDenseIndices;
    std::unordered_set<uint32_t> createdFaceIdSet;
    for (size_t i = 0; i < afterSnap.denseFaceIds.size(); ++i) {
        const uint32_t fid = afterSnap.denseFaceIds[i];
        if (!retainedFaceIds.contains(fid)) {
            createdFaceDenseIndices.push_back(static_cast<int32_t>(i));
            createdFaceIdSet.insert(fid);
        }
    }

    std::vector<Vec3> finalNormals = ComputeAveragedCornerNormals(
        afterSnap.positions, afterSnap.faceVertexCounts, afterSnap.faceVertexIndices);
    size_t cornerOff = 0u;
    for (size_t fi = 0; fi < afterSnap.faceVertexCounts.size(); ++fi) {
        const uint32_t cnt = afterSnap.faceVertexCounts[fi];
        const uint32_t fid = fi < afterSnap.denseFaceIds.size()
            ? afterSnap.denseFaceIds[fi]
            : static_cast<uint32_t>(fi);
        if (!createdFaceIdSet.contains(fid)) {
            const auto normIt = priorFaceNormals.find(fid);
            if (normIt != priorFaceNormals.end() && cornerOff + cnt <= finalNormals.size()) {
                if (normIt->second.size() == cnt) {
                    for (uint32_t j = 0; j < cnt; ++j)
                        finalNormals[cornerOff + j] = normIt->second[j];
                } else if (const auto vIt = priorFaceVertIds.find(fid);
                           vIt != priorFaceVertIds.end() && vIt->second.size() == normIt->second.size()) {
                    for (uint32_t j = 0; j < cnt; ++j) {
                        const uint32_t dv = afterSnap.faceVertexIndices[cornerOff + j];
                        const uint32_t vid = dv < afterSnap.denseVertexIds.size() ? afterSnap.denseVertexIds[dv] : dv;
                        for (size_t k = 0; k < vIt->second.size(); ++k) {
                            if (vIt->second[k] == vid) {
                                finalNormals[cornerOff + j] = normIt->second[k];
                                break;
                            }
                        }
                    }
                }
            }
        }
        cornerOff += cnt;
    }

    const bool normalsApplied = edit.SetCornerNormals(finalNormals).Ok();

    if (args.definitionId) {
        if (auto subsetRes = edit.SetFaceSubset("retopoBake", RetopoBakeSubsetName(*args.definitionId).c_str(),
                                                createdFaceDenseIndices);
            !subsetRes) {
            edit.Cancel();
            return CommandOutcome::Fail(
                subsetRes.Message().empty() ? "Failed to author Retopo bake subset." : subsetRes.Message());
        }
    }

    auto commitRes = edit.Commit();
    if (!commitRes || commitRes->changed == 0u) {
        return CommandOutcome::Fail(
            commitRes.Message().empty() ? "Retopo bake had no effect." : commitRes.Message());
    }

    CommandOutcome out = CommandOutcome::OkJson(Json::Object({{"id", Json(targetMeshId)}}));
    out.canonicalParamsJson = args.canonical.Dump();
    out.statusMessage = normalsApplied
        ? "Baked Retopo patch."
        : "Baked Retopo patch, but average normals failed.";
    out.statusSeverity = normalsApplied ? CLAY_SEVERITY_INFO : CLAY_SEVERITY_WARNING;
    return out;
}

CommandOutcome ExecuteBakeRetopo(ClayCommandContext* ctx, std::string_view argsJson) {
    const Scene scene = GetRetopoHost().Scene();
    const MeshEdit meshEdit = GetRetopoHost().MeshEdit();
    if (!scene.Available() || !meshEdit)
        return CommandOutcome::Fail("Host scene/mesh_edit interfaces are unavailable.");

    Json parsedArgs;
    std::string parseErr;
    if (!ParseJson(argsJson.empty() ? "{}" : argsJson, parsedArgs, &parseErr)) {
        return StructuredFail("invalid_arguments", "",
                              parseErr.empty() ? "Failed to parse JSON arguments." : parseErr);
    }

    RetopoMeshArguments args;
    std::string errCode, errPath, errMsg;
    if (!DecodeRetopoMeshArguments(parsedArgs, args, errCode, errPath, errMsg))
        return StructuredFail(std::move(errCode), std::move(errPath), std::move(errMsg));

    if (args.vertices.empty() || args.vertices.size() % 3u != 0u || args.faces.empty())
        return CommandOutcome::Fail("Retopo mesh preview is empty.");

    const int vertexCount = static_cast<int>(args.vertices.size() / 3u);
    for (const std::vector<int>& face : args.faces) {
        for (int index : face) {
            if (index < 0 || index >= vertexCount)
                return CommandOutcome::Fail("Retopo mesh face references an invalid vertex.");
        }
    }

    std::vector<RetopoMeshVertexBinding> bindings;
    std::string bindingErr;
    if (!ResolveVertexBindings(args, vertexCount, bindings, bindingErr))
        return CommandOutcome::Fail(bindingErr);

    std::string targetMeshId = args.meshId.value_or("");
    if (args.definitionId) {
        auto defHandle = scene.FindPrim(ctx, args.definitionId->c_str());
        if (!defHandle) {
            return StructuredFail("invalid_argument", "/definitionId",
                                  "Retopo bake owner must be an existing Retopo Definition.");
        }
        auto defRegType = scene.GetPrimTypeId(ctx, *defHandle);
        if (!defRegType || *defRegType != "mesh.retopoDefinition") {
            return StructuredFail("invalid_argument", "/definitionId",
                                  "Retopo bake owner must be an existing Retopo Definition.");
        }

        const std::string subsetName = RetopoBakeSubsetName(*args.definitionId);
        std::vector<std::string> allMeshes;
        if (auto listed = scene.ListPrimsOfType(ctx, "mesh"))
            allMeshes = std::move(*listed);
        std::string ownedTarget;
        for (const std::string& meshPath : allMeshes) {
            if (!HasOwnedRetopoSubset(scene, ctx, meshPath, subsetName))
                continue;
            if (!ownedTarget.empty() && ownedTarget != meshPath)
                return CommandOutcome::Fail("Retopo definition owns multiple output meshes.");
            ownedTarget = meshPath;
        }
        if (!targetMeshId.empty() && !ownedTarget.empty() && targetMeshId != ownedTarget) {
            return StructuredFail("conflict", "/meshId",
                                  "Retopo definition already owns a different output mesh.");
        }
        if (targetMeshId.empty())
            targetMeshId = ownedTarget;
    }

    const std::vector<Vec3> worldVertices = BuildWorldVertices(args.vertices);
    if (!targetMeshId.empty()) {
        auto targetHandle = scene.FindPrim(ctx, targetMeshId.c_str());
        auto targetRegType = targetHandle ? scene.GetPrimTypeId(ctx, *targetHandle) : Result<std::string>::Fail(CLAY_ERR_NOT_FOUND);
        if (!targetHandle || !targetRegType || *targetRegType != "mesh") {
            return CommandOutcome::Fail("Retopo target mesh was not found.");
        }
        return AppendToExistingMesh(scene, meshEdit, ctx, targetMeshId, worldVertices, bindings, args.faces, args);
    }

    // Create a brand new mesh prim.
    std::vector<uint32_t> faceCounts;
    std::vector<uint32_t> faceIndices;
    faceCounts.reserve(args.faces.size());
    for (const std::vector<int>& f : args.faces) {
        faceCounts.push_back(static_cast<uint32_t>(f.size()));
        for (int idx : f)
            faceIndices.push_back(static_cast<uint32_t>(idx));
    }
    std::vector<Vec3> cornerNormals = ComputeAveragedCornerNormals(worldVertices, faceCounts, faceIndices);

    auto undoRes = scene.BeginUndoGroup(ctx, "Bake Retopo Mesh");
    if (!undoRes)
        return CommandOutcome::Fail(undoRes.Message().empty() ? "Failed to begin undo batch." : undoRes.Message());
    auto undoBatch = std::move(*undoRes);

    const std::string meshName = args.name.value_or("Retopo Mesh");
    auto createdRes = scene.CreatePrim(ctx, "mesh", "/World", meshName.c_str());
    if (!createdRes || createdRes->empty()) {
        undoBatch.Cancel();
        return CommandOutcome::Fail(
            createdRes.Message().empty() ? "Failed to add Retopo mesh object." : createdRes.Message());
    }
    const std::string createdId = std::move(*createdRes);

    auto editRes = meshEdit.BeginEdit(
        createdId.c_str(),
        "Bake Retopo Mesh",
        CLAY_MESH_EDIT_INTENT_REPLACEMENT,
        CLAY_MESH_RENDER_FULL_REBUILD,
        ctx);
    if (!editRes) {
        undoBatch.Cancel();
        return CommandOutcome::Fail(
            editRes.Message().empty() ? "Failed to open new Retopo mesh for authoring." : editRes.Message());
    }
    MeshEditSession edit = std::move(*editRes);

    MeshTopologyData topo;
    topo.positions = worldVertices;
    topo.faceVertexCounts = faceCounts;
    topo.faceVertexIndices = faceIndices;
    topo.cornerNormals = cornerNormals;

    if (auto repRes = edit.ReplaceTopology(topo); !repRes) {
        edit.Cancel();
        undoBatch.Cancel();
        return CommandOutcome::Fail(
            repRes.Message().empty() ? "Failed to build Retopo mesh object." : repRes.Message());
    }
    if (auto comRes = edit.Commit(); !comRes) {
        edit.Cancel();
        undoBatch.Cancel();
        return CommandOutcome::Fail(
            comRes.Message().empty() ? "Failed to commit Retopo mesh object." : comRes.Message());
    }

    if (args.definitionId) {
        std::vector<int32_t> allFaceIndices;
        allFaceIndices.reserve(faceCounts.size());
        for (size_t i = 0; i < faceCounts.size(); ++i)
            allFaceIndices.push_back(static_cast<int32_t>(i));
        std::string subsetErr;
        if (!AuthorRetopoBakeSubset(scene, ctx, createdId, *args.definitionId, std::move(allFaceIndices), subsetErr)) {
            undoBatch.Cancel();
            return CommandOutcome::Fail(subsetErr.empty() ? "Failed to author Retopo bake subset." : subsetErr);
        }
        // Hydrate the new GeomSubset into MeshObject via WritePrimvar.
        std::vector<Vec3> rawNormals;
        rawNormals.reserve(cornerNormals.size());
        for (const Vec3& n : cornerNormals)
            rawNormals.push_back(n);
        (void)scene.WritePrimvar(ctx, createdId.c_str(), "normals", CLAY_PRIMVAR_DOMAIN_FACE_VARYING,
                                 VariantValue::Vec3Array(std::move(rawNormals)), 1u);
    }

    (void)scene.SetVisibility(ctx, createdId.c_str(), true);

    if (auto commitRes = undoBatch.Commit(); !commitRes)
        return CommandOutcome::Fail(
            commitRes.Message().empty() ? "Failed to commit Retopo bake undo batch." : commitRes.Message());

    CommandOutcome out = CommandOutcome::OkJson(Json::Object({{"id", Json(createdId)}}));
    out.canonicalParamsJson = args.canonical.Dump();
    out.statusMessage = "Baked Retopo mesh.";
    out.statusSeverity = CLAY_SEVERITY_INFO;
    return out;
}

} // namespace

std::string RetopoBakeSubsetName(const std::string& definitionId) {
    std::string name = "definition_";
    constexpr char hex[] = "0123456789abcdef";
    for (unsigned char c : definitionId) {
        name += hex[c >> 4];
        name += hex[c & 15];
    }
    return name;
}

std::vector<FaceId> ReadRetopoBakedFaces(const Scene& scene,
                                         ClayCommandContext* ctx,
                                         const std::string& meshPrimPath,
                                         const MeshIndexedSnapshot& snapshot,
                                         const std::string& definitionId) {
    std::vector<FaceId> faces;
    if (meshPrimPath.empty() || definitionId.empty() || !scene.Available())
        return faces;

    const std::string subsetPath = meshPrimPath + "/" + RetopoBakeSubsetName(definitionId);
    auto usdType = scene.GetPrimUsdTypeName(ctx, subsetPath.c_str());
    if (!usdType || *usdType != "GeomSubset")
        return faces;

    auto famVal = scene.ReadAttribute(ctx, subsetPath.c_str(), "familyName");
    if (!famVal || famVal->AsString() != "retopoBake")
        return faces;

    auto indicesVal = scene.ReadAttribute(ctx, subsetPath.c_str(), "indices");
    if (!indicesVal || indicesVal->Type() != CLAY_VAL_INT32_ARRAY)
        return faces;

    const auto* indices = indicesVal->TryAs<std::vector<int32_t>>();
    if (!indices)
        return faces;

    faces.reserve(indices->size());
    for (int32_t index : *indices) {
        if (index >= 0 && static_cast<size_t>(index) < snapshot.denseFaceIds.size())
            faces.push_back(FaceId{snapshot.denseFaceIds[static_cast<size_t>(index)]});
    }
    return faces;
}

std::vector<FaceId> ReadRetopoBakedFaces(const RetopoMeshIndex& mesh,
                                         const std::string& definitionId,
                                         ClayCommandContext* ctx) {
    std::vector<FaceId> faces;
    if (!mesh.IsValid() || definitionId.empty())
        return faces;

    const Scene scene = GetRetopoHost().Scene();
    if (!scene.Available())
        return faces;

    const std::string subsetPath = mesh.ObjectId() + "/" + RetopoBakeSubsetName(definitionId);
    auto usdType = scene.GetPrimUsdTypeName(ctx, subsetPath.c_str());
    if (!usdType || *usdType != "GeomSubset")
        return faces;

    auto famVal = scene.ReadAttribute(ctx, subsetPath.c_str(), "familyName");
    if (!famVal || famVal->AsString() != "retopoBake")
        return faces;

    auto indicesVal = scene.ReadAttribute(ctx, subsetPath.c_str(), "indices");
    if (!indicesVal || indicesVal->Type() != CLAY_VAL_INT32_ARRAY)
        return faces;

    const auto* indices = indicesVal->TryAs<std::vector<int32_t>>();
    if (!indices)
        return faces;

    const auto denseIds = mesh.DenseFaceIds();
    faces.reserve(indices->size());
    for (int32_t index : *indices) {
        if (index >= 0 && static_cast<size_t>(index) < denseIds.size())
            faces.push_back(denseIds[static_cast<size_t>(index)]);
    }
    return faces;
}

Json MakeRetopoBakeMeshArgs(const RetopoMeshBuildResult& mesh, const std::string& name) {
    Json::ArrayType vertices;
    vertices.reserve(mesh.vertices.size() * 3u);
    for (const Vec3& vertex : mesh.vertices) {
        vertices.push_back(Json(vertex.x));
        vertices.push_back(Json(vertex.y));
        vertices.push_back(Json(vertex.z));
    }

    Json::ArrayType faces;
    faces.reserve(mesh.faces.size());
    for (const std::vector<int>& face : mesh.faces) {
        Json::ArrayType indices;
        indices.reserve(face.size());
        for (int index : face)
            indices.push_back(Json(index));
        faces.push_back(Json(std::move(indices)));
    }

    Json::ArrayType bindings;
    bindings.reserve(mesh.vertexBindings.size());
    for (size_t i = 0; i < mesh.vertexBindings.size(); ++i) {
        const RetopoMeshVertexBinding& binding = mesh.vertexBindings[i];
        if (!binding.HasBinding())
            continue;
        Json::ObjectType entry;
        entry["index"] = Json(static_cast<int64_t>(i));
        if (binding.existingVertex.IsValid())
            entry["vertex"] = Json(binding.existingVertex.value);
        if (binding.boundaryEdge.IsValid()) {
            entry["edge"] = Json(binding.boundaryEdge.value);
            entry["t"] = Json(binding.boundaryEdgeT);
        }
        bindings.push_back(Json(std::move(entry)));
    }

    Json args = Json::Object({
        {"name", Json(name)},
        {"vertices", Json(std::move(vertices))},
        {"faces", Json(std::move(faces))},
    });
    if (!bindings.empty())
        args.Set("bindings", Json(std::move(bindings)));
    return args;
}

bool RegisterRetopoMeshingCommands(const HostContext& host,
                                   CommandRegistry& registry,
                                   std::string& error) {
    CommandSpec spec;
    spec.id = "mesh.bakeRetopo";
    spec.displayName = "Bake Retopo Mesh";
    spec.description =
        "Bake explicit Retopo preview geometry, replacing only the owning definition's faces on repeat bakes.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isQuery = false;
    spec.isUndoable = true;
    spec.isRepeatable = false;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ARGUMENT_DEPENDENT;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    const Json bindingSchema = Json::Object({
        {"type", Json("object")},
        {"description", Json("Optional existing topology binding.")},
        {"properties", Json::Object({
            {"index", Json::Object({{"type", Json("integer")}, {"minimum", Json(0)}, {"maximum", Json(2147483647)}})},
            {"vertex", Json::Object({{"type", Json("integer")}, {"minimum", Json(0)}, {"maximum", Json(2147483647)}})},
            {"edge", Json::Object({{"type", Json("integer")}, {"minimum", Json(0)}, {"maximum", Json(2147483647)}})},
            {"t", Json::Object({{"type", Json("number")}, {"minimum", Json(0.0)}, {"maximum", Json(1.0)}})},
        })},
        {"required", Json::Array({Json("index")})},
        {"additionalProperties", Json(false)},
    });

    spec.inputSchemaJson = Json::Object({
        {"type", Json("object")},
        {"description", Json("Explicit Retopo geometry and target.")},
        {"properties", Json::Object({
            {"vertices", Json::Object({
                {"type", Json("array")},
                {"items", Json::Object({{"type", Json("number")}})},
                {"minItems", Json(3)},
                {"maxItems", Json(3145728)},
            })},
            {"faces", Json::Object({
                {"type", Json("array")},
                {"items", Json::Object({
                    {"type", Json("array")},
                    {"items", Json::Object({{"type", Json("integer")}, {"minimum", Json(0)}, {"maximum", Json(2147483647)}})},
                    {"minItems", Json(3)},
                    {"maxItems", Json(4096)},
                })},
                {"minItems", Json(1)},
                {"maxItems", Json(1048576)},
            })},
            {"bindings", Json::Object({
                {"type", Json("array")},
                {"items", bindingSchema},
                {"minItems", Json(0)},
                {"maxItems", Json(1048576)},
            })},
            {"definitionId", Json::Object({{"type", Json("string")}, {"minLength", Json(1)}})},
            {"meshId", Json::Object({{"type", Json("string")}, {"minLength", Json(1)}})},
            {"name", Json::Object({{"type", Json("string")}, {"minLength", Json(1)}})},
        })},
        {"required", Json::Array({Json("vertices"), Json("faces")})},
        {"additionalProperties", Json(false)},
    }).Dump();

    spec.resultSchemaJson = Json::Object({
        {"type", Json("object")},
        {"properties", Json::Object({
            {"id", Json::Object({{"type", Json("string")}, {"minLength", Json(1)}})},
        })},
        {"required", Json::Array({Json("id")})},
        {"additionalProperties", Json(false)},
    }).Dump();

    spec.sampleInputJson = Json::Object({
        {"name", Json("RetopoResult")},
        {"vertices", Json::Array({
            Json(0), Json(0), Json(0),
            Json(1), Json(0), Json(0),
            Json(0), Json(1), Json(0),
        })},
        {"faces", Json::Array({Json::Array({Json(0), Json(1), Json(2)})})},
    }).Dump();
    spec.sampleResultJson = Json::Object({{"id", Json("/World/RetopoResult")}}).Dump();

    spec.execute = [](ClayCommandContext* ctx, std::string_view argsJson) {
        return ExecuteBakeRetopo(ctx, argsJson);
    };
    spec.resolveIsolation = [host](ClayCommandContext* ctx,
                                   std::string_view argsJson,
                                   ClayCommandIsolationSink& sink) -> Result<void> {
        Json parsedArgs;
        std::string parseErr;
        if (!ParseJson(argsJson.empty() ? "{}" : argsJson, parsedArgs, &parseErr)) {
            return Result<void>::Fail(
                CLAY_ERR_INVALID_ARGUMENT,
                MakeStructuredErrorJson("invalid_json", "",
                    parseErr.empty() ? "Invalid JSON arguments." : parseErr));
        }
        RetopoMeshArguments args;
        std::string errCode, errPath, errMsg;
        if (!DecodeRetopoMeshArguments(parsedArgs, args, errCode, errPath, errMsg)) {
            return Result<void>::Fail(
                CLAY_ERR_INVALID_ARGUMENT,
                MakeStructuredErrorJson(errCode, errPath, errMsg));
        }
        std::string target = args.meshId.value_or("");
        if (args.definitionId) {
            const Scene scene(host);
            if (!scene.Available()) {
                return Result<void>::Fail(CLAY_ERR_UNSUPPORTED, "clay.scene unavailable.");
            }
            auto defHandle = scene.FindPrim(ctx, args.definitionId->c_str());
            auto defType = defHandle ? scene.GetPrimTypeId(ctx, *defHandle) : Result<std::string>::Fail(CLAY_ERR_NOT_FOUND);
            if (!defHandle || !defType || *defType != "mesh.retopoDefinition") {
                return Result<void>::Fail(
                    CLAY_ERR_INVALID_ARGUMENT,
                    MakeStructuredErrorJson(
                        "invalid_argument", "/definitionId",
                        "Retopo bake owner must be an existing Retopo Definition."));
            }
            if (sink.add_target)
                sink.add_target(sink.handle, args.definitionId->c_str(), "/definitionId");

            const std::string subsetName = RetopoBakeSubsetName(*args.definitionId);
            std::vector<std::string> allMeshes;
            if (auto listed = scene.ListPrimsOfType(ctx, "mesh"))
                allMeshes = std::move(*listed);
            for (const std::string& meshPath : allMeshes) {
                const std::string subsetPath = meshPath + "/" + subsetName;
                if (auto usdType = scene.GetPrimUsdTypeName(ctx, subsetPath.c_str());
                    usdType && *usdType == "GeomSubset") {
                    if (!target.empty() && target != meshPath) {
                        return Result<void>::Fail(
                            CLAY_ERR_INVALID_ARGUMENT,
                            MakeStructuredErrorJson(
                                "invalid_argument", "/meshId",
                                "Retopo bake target conflicts with existing definition ownership."));
                    }
                    target = meshPath;
                }
            }
        }
        if (sink.set_policy) {
            sink.set_policy(
                sink.handle,
                target.empty()
                    ? CLAY_COMMAND_ISOLATION_REQUIRES_EXIT_ISOLATION
                    : CLAY_COMMAND_ISOLATION_REQUIRES_WHOLE_MESH);
        }
        if (!target.empty() && sink.add_target)
            sink.add_target(sink.handle, target.c_str(), "/meshId");
        return Result<void>::Success();
    };

    auto regRes = registry.Register(host, std::move(spec));
    if (!regRes) {
        error = regRes.Message();
        return false;
    }
    return true;
}

} // namespace clay::retopo
