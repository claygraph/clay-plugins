#include "commands/ModelingCommands.h"
#include "commands/ModelingCommandHelpers.h"

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <optional>
#include <queue>
#include <set>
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
using clay::ext::MeshIndexedSnapshot;
using clay::ext::MeshKernels;
using clay::ext::MeshPatchBuilder;
using clay::ext::Scene;
using clay::ext::Selection;

Vec3 ComputeQuadNewellNormal(std::span<const Vec3> points) {
    Vec3 normal{};
    if (points.size() < 3u)
        return normal;
    for (size_t i = 0; i < points.size(); ++i) {
        const Vec3 cur = points[i];
        const Vec3 nxt = points[(i + 1u) % points.size()];
        normal.x += (cur.y - nxt.y) * (cur.z + nxt.z);
        normal.y += (cur.z - nxt.z) * (cur.x + nxt.x);
        normal.z += (cur.x - nxt.x) * (cur.y + nxt.y);
    }
    return normal.Length() > 1.0e-6f ? normal.Normalized() : Vec3{};
}

// ============================================================================
// 1. mesh.cutPath
// ============================================================================

CommandSpec BuildCutPathSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.cutPath";
    spec.displayName = "Cut Path";
    spec.description = "Cuts one mesh along explicit paths of stable edge split points.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ALLOWED;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    const Json edgePoint = Schema::Object({
        {"v1Id", Schema::Integer("Stable first edge vertex ID.", 0.0, Schema::kMaxStableId)},
        {"v2Id", Schema::Integer("Stable second edge vertex ID.", 0.0, Schema::kMaxStableId)},
        {"t", Schema::Number("Normalized split position.", 0.0, 1.0)},
    }, {"v1Id", "v2Id", "t"}, "One exact stable edge split point.", false);
    const Json pathSchema = Schema::Array(edgePoint, "Ordered split points in one cut path.", 2u, 1000000u);

    spec.inputSchemaJson = Schema::Object({
        {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
        {"paths", Schema::Array(pathSchema, "One or more ordered cut paths.", 1u, 1000000u)},
        {"loops", Schema::Array(Schema::Boolean("Whether the corresponding path closes."),
                                "Per-path closure flags in paths order.", 1u, 1000000u)},
    }, {"meshId", "paths", "loops"}, "Stable edge paths and one closure flag per path.", false).Dump();

    spec.resultSchemaJson = Schema::MutationEvidence({
        {"createdVertexIndices", Schema::Array(
            Schema::Integer("Created dense vertex index.", 0.0, Schema::kMaxDenseIndex),
            "Dense indices of created cut vertices.", 0u, 1000000u)},
        {"createdVertexIds", Schema::Array(
            Schema::Integer("Created stable vertex ID.", 0.0, Schema::kMaxStableId),
            "Stable IDs of created cut vertices.", 0u, 1000000u)},
        {"closedPaths", Schema::Array(
            Schema::Boolean("Whether the corresponding path closes."),
            "Resolved per-path closure flags.", 1u, 1000000u)},
    }, {"createdVertexIndices", "createdVertexIds", "closedPaths"}).Dump();

    spec.sampleInputJson = Json::Object({
        {"meshId", "/World/Body"},
        {"paths", Json::Array({
            Json::Array({
                Json::Object({{"v1Id", 4}, {"v2Id", 5}, {"t", 0.5}}),
                Json::Object({{"v1Id", 8}, {"v2Id", 9}, {"t", 0.5}}),
            }),
        })},
        {"loops", Json::Array({false})},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
        {"createdVertexIndices", Json::Array({12, 13})},
        {"createdVertexIds", Json::Array({20, 21})},
        {"closedPaths", Json::Array({false})},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        if (!RequireString(args, "meshId", meshId, err))
            return FailStructured(err);

        const Json* pathsVal = args.Get("paths");
        const Json* loopsVal = args.Get("loops");
        if (!pathsVal || !pathsVal->IsArray() || pathsVal->AsArray().empty())
            return FailStructured("invalid_argument", "/paths",
                                  "paths must contain at least one path with two stable edge points.");
        if (!loopsVal || !loopsVal->IsArray() || loopsVal->AsArray().size() != pathsVal->AsArray().size())
            return FailStructured("invalid_argument", "/loops",
                                  "loops must contain exactly one boolean per cut path.");

        const auto& pathsArr = pathsVal->AsArray();
        const auto& loopsArr = loopsVal->AsArray();

        std::vector<bool> loops;
        loops.reserve(loopsArr.size());
        Json::ArrayType loopJson;
        loopJson.reserve(loopsArr.size());
        for (size_t i = 0; i < loopsArr.size(); ++i) {
            if (!loopsArr[i].IsBool())
                return FailStructured("invalid_argument", "/loops/" + std::to_string(i),
                                      "loops entries must be booleans.");
            loops.push_back(loopsArr[i].AsBool());
            loopJson.emplace_back(loops.back());
        }

        std::vector<std::vector<ClayMeshEdgeSplitPoint>> parsedPaths;
        Json::ArrayType canonPaths;
        parsedPaths.reserve(pathsArr.size());
        canonPaths.reserve(pathsArr.size());

        for (size_t pi = 0; pi < pathsArr.size(); ++pi) {
            const Json& pv = pathsArr[pi];
            const std::string pPath = "/paths/" + std::to_string(pi);
            if (!pv.IsArray() || pv.AsArray().size() < 2u)
                return FailStructured("invalid_argument", pPath, "Need at least two cut points.");
            const auto& ptsArr = pv.AsArray();

            std::vector<ClayMeshEdgeSplitPoint> pts;
            Json::ArrayType canonPts;
            pts.reserve(ptsArr.size());
            canonPts.reserve(ptsArr.size());
            for (size_t qi = 0; qi < ptsArr.size(); ++qi) {
                const Json& qv = ptsArr[qi];
                const std::string qPath = pPath + "/" + std::to_string(qi);
                if (!qv.IsObject())
                    return FailStructured("invalid_argument", qPath, "Cut point must be an object.");
                const Json* v1Val = qv.Get("v1Id");
                const Json* v2Val = qv.Get("v2Id");
                uint32_t v1 = 0u, v2 = 0u;
                double tVal = 0.0;
                if (!v1Val || !ParseUint32Value(*v1Val, qPath + "/v1Id", v1, err) ||
                    !v2Val || !ParseUint32Value(*v2Val, qPath + "/v2Id", v2, err) ||
                    !RequireNumber(qv, "t", tVal, err)) {
                    if (err.Empty())
                        return FailStructured("invalid_argument", qPath, "Invalid cut point.");
                    return FailStructured(err);
                }
                if (v1 == v2)
                    return FailStructured("invalid_argument", qPath, "Edge endpoints must be distinct.");
                if (tVal < 0.0 || tVal > 1.0)
                    return FailStructured("invalid_argument", qPath + "/t", "t must be in [0, 1].");
                pts.push_back(ClayMeshEdgeSplitPoint{v1, v2, static_cast<float>(tVal)});
                canonPts.push_back(Json::Object({
                    {"v1Id", v1},
                    {"v2Id", v2},
                    {"t", tVal},
                }));
            }
            parsedPaths.push_back(std::move(pts));
            canonPaths.emplace_back(std::move(canonPts));
        }

        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        const MeshEdit meshEdit(host);
        const MeshKernels kernels(host);
        if (!kernels)
            return CommandOutcome::Fail("Host does not provide clay.mesh_kernels.");

        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Cut Path", CLAY_MESH_EDIT_INTENT_TOPOLOGY,
            CLAY_MESH_RENDER_QUEUED_FULL_REBUILD, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        for (const auto& path : parsedPaths) {
            for (const auto& pt : path) {
                uint32_t eid = CLAY_INVALID_INDEX;
                if (!session.IsAlive(CLAY_MESH_ELEM_VERTEX, pt.vertex_a) ||
                    !session.IsAlive(CLAY_MESH_ELEM_VERTEX, pt.vertex_b) ||
                    !SessionFindEdgeBetweenVertices(session, pt.vertex_a, pt.vertex_b, eid)) {
                    return CommandOutcome::Fail("Cut references an invalid or stale stable edge");
                }
            }
        }

        std::vector<uint32_t> createdVertexIds;
        bool anyChanged = false;
        std::vector<ClayMeshCutPath> cutPaths;
        cutPaths.reserve(parsedPaths.size());
        for (size_t pi = 0; pi < parsedPaths.size(); ++pi) {
            ClayMeshCutPath cp{};
            cp.struct_size = sizeof(ClayMeshCutPath);
            cp.loop = loops[pi] ? CLAY_TRUE : CLAY_FALSE;
            cp.points = parsedPaths[pi].data();
            cp.count = static_cast<uint64_t>(parsedPaths[pi].size());
            cutPaths.push_back(cp);
        }

        ClayMeshCutPathsParams cutParams{};
        cutParams.struct_size = sizeof(ClayMeshCutPathsParams);
        cutParams.paths = cutPaths.data();
        cutParams.path_count = static_cast<uint64_t>(cutPaths.size());

        auto cutRes = kernels.CutMesh(session, cutParams);
        if (!cutRes) {
            if (cutRes.Message() != "Cut had no effect")
                return CommandOutcome::Fail(cutRes.Message().empty() ? "Cut failed" : cutRes.Message());
        } else if (cutRes.Value().changed != CLAY_FALSE || cutRes.Value().summary.changed != CLAY_FALSE) {
            anyChanged = true;
            if (auto patchRes = session.GetLastPatchResult()) {
                createdVertexIds.insert(createdVertexIds.end(),
                                        patchRes.Value().createdVertexIds.begin(),
                                        patchRes.Value().createdVertexIds.end());
            }
        }

        Json canonical = Json::Object({
            {"meshId", meshId},
            {"paths", Json(std::move(canonPaths))},
            {"loops", Json(loopJson)},
        });

        if (!anyChanged) {
            session.Cancel();
            Json data = Json::Object({
                {"meshId", meshId},
                {"changed", false},
                {"createdVertexIndices", Json::Array()},
                {"createdVertexIds", Json::Array()},
                {"closedPaths", Json(std::move(loopJson))},
            });
            return OkResult(data, canonical, "Cut had no effect", CLAY_SEVERITY_INFO);
        }

        auto commitRes = session.Commit();
        if (!commitRes)
            return CommandOutcome::Fail(commitRes.Message());

        std::vector<int> createdVertexIndices;
        if (auto afterRes = meshEdit.ReadMeshTopology(meshId.c_str(), false, ctx)) {
            const auto vertMap = BuildDenseVertexMap(afterRes.Value());
            createdVertexIndices.reserve(createdVertexIds.size());
            for (uint32_t vid : createdVertexIds) {
                const auto it = vertMap.find(vid);
                if (it != vertMap.end())
                    createdVertexIndices.push_back(it->second);
            }
        }

        Json data = Json::Object({
            {"meshId", meshId},
            {"changed", true},
            {"createdVertexIndices", JsonIntArray(createdVertexIndices)},
            {"createdVertexIds", JsonUint32Array(createdVertexIds)},
            {"closedPaths", Json(std::move(loopJson))},
        });
        return OkResult(data, canonical, "Cut paths applied", CLAY_SEVERITY_INFO);
    };
    return spec;
}

// ============================================================================
// 2. mesh.insertEdgeLoop
// ============================================================================

CommandSpec BuildInsertEdgeLoopSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.insertEdgeLoop";
    spec.displayName = "Insert Edge Loop";
    spec.description = "Inserts an edge loop from one explicit stable mesh edge.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ALLOWED;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    spec.inputSchemaJson = Schema::Object({
        {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
        {"edgeVertexIds", Schema::Array(
            Schema::Integer("Stable edge vertex ID.", 0.0, Schema::kMaxStableId),
            "Two stable vertex IDs identifying the seed edge.", 2u, 2u)},
        {"t", Schema::Number("Normalized loop position along the seed edge.", 0.0, 1.0)},
    }, {"meshId", "edgeVertexIds", "t"}, "One explicit stable edge and normalized insertion position.", false).Dump();

    spec.resultSchemaJson = Schema::MutationEvidence({
        {"createdVertexIndices", Schema::Array(
            Schema::Integer("Created dense vertex index.", 0.0, Schema::kMaxDenseIndex),
            "Dense indices of inserted loop vertices.", 1u, 1000000u)},
        {"createdVertexIds", Schema::Array(
            Schema::Integer("Created stable vertex ID.", 0.0, Schema::kMaxStableId),
            "Stable IDs of inserted loop vertices.", 1u, 1000000u)},
        {"isLoop", Schema::Boolean("Whether the inserted path forms a closed loop.")},
    }, {"createdVertexIndices", "createdVertexIds", "isLoop"}).Dump();

    spec.sampleInputJson = Json::Object({
        {"meshId", "/World/Body"},
        {"edgeVertexIds", Json::Array({4, 5})},
        {"t", 0.5},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
        {"createdVertexIndices", Json::Array({12, 13})},
        {"createdVertexIds", Json::Array({20, 21})},
        {"isLoop", true},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        std::vector<uint32_t> edgeVertexIds;
        double tVal = 0.5;
        if (!RequireString(args, "meshId", meshId, err) ||
            !RequireUint32Array(args, "edgeVertexIds", edgeVertexIds, false, true, err) ||
            !RequireNumber(args, "t", tVal, err)) {
            return FailStructured(err);
        }
        if (edgeVertexIds.size() != 2u)
            return FailStructured("invalid_argument", "/edgeVertexIds",
                                  "edgeVertexIds must contain exactly two stable vertex IDs.");
        if (tVal < 0.0 || tVal > 1.0)
            return FailStructured("invalid_argument", "/t", "t must be a finite number from 0 to 1.");

        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        const MeshEdit meshEdit(host);
        const MeshKernels kernels(host);
        if (!kernels)
            return CommandOutcome::Fail("Host does not provide clay.mesh_kernels.");

        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Insert Edge Loop", CLAY_MESH_EDIT_INTENT_TOPOLOGY,
            CLAY_MESH_RENDER_FULL_REBUILD, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        const uint32_t va = edgeVertexIds[0];
        const uint32_t vb = edgeVertexIds[1];
        uint32_t seedEdgeId = CLAY_INVALID_INDEX;
        if (!session.IsAlive(CLAY_MESH_ELEM_VERTEX, va) ||
            !session.IsAlive(CLAY_MESH_ELEM_VERTEX, vb) ||
            !SessionFindEdgeBetweenVertices(session, va, vb, seedEdgeId)) {
            return CommandOutcome::Fail("edgeVertexIds is invalid or stale");
        }

        if (auto lockedRes = session.GetLockedEdges()) {
            const auto& lockedEdgeIds = lockedRes.Value().edgeIds;
            for (uint32_t lid : lockedEdgeIds) {
                if (lid == seedEdgeId)
                    return CommandOutcome::Fail("Seed edge is locked");
            }
            if (!lockedEdgeIds.empty()) {
                std::unordered_set<uint32_t> lockedSet(lockedEdgeIds.begin(), lockedEdgeIds.end());
                for (uint32_t re : session.FindEdgeRing(seedEdgeId)) {
                    if (lockedSet.contains(re))
                        return CommandOutcome::Fail("Edge loop crosses a locked edge");
                }
            }
        }

        ClayMeshInsertLoopParams params{};
        params.struct_size = sizeof(ClayMeshInsertLoopParams);
        params.start_edge_id = seedEdgeId;
        params.t = static_cast<float>(tVal);
        params.loop_count = 1u;

        auto loopRes = kernels.InsertLoop(session, params);
        if (!loopRes)
            return CommandOutcome::Fail(loopRes.Message().empty() ? "Could not insert edge loop" : loopRes.Message());

        auto patchRes = session.GetLastPatchResult();
        const std::vector<uint32_t> createdVertexIds = patchRes ? patchRes.Value().createdVertexIds : std::vector<uint32_t>{};

        bool isLoop = false;
        if (createdVertexIds.size() >= 3u) {
            uint32_t closeEdge = CLAY_INVALID_INDEX;
            isLoop = SessionFindEdgeBetweenVertices(
                session,
                createdVertexIds.front(),
                createdVertexIds.back(),
                closeEdge);
        }

        auto commitRes = session.Commit();
        if (!commitRes)
            return CommandOutcome::Fail(commitRes.Message());
        if (commitRes.Value().changed == CLAY_FALSE && loopRes.Value().summary.changed == CLAY_FALSE)
            return CommandOutcome::Fail("Insert edge loop had no effect");

        std::vector<int> createdVertexIndices;
        if (auto afterRes = meshEdit.ReadMeshTopology(meshId.c_str(), false, ctx)) {
            const auto vertMap = BuildDenseVertexMap(afterRes.Value());
            createdVertexIndices.reserve(createdVertexIds.size());
            for (uint32_t vid : createdVertexIds) {
                const auto it = vertMap.find(vid);
                if (it != vertMap.end())
                    createdVertexIndices.push_back(it->second);
            }
        }

        Json canonical = Json::Object({
            {"meshId", meshId},
            {"edgeVertexIds", JsonUint32Array(edgeVertexIds)},
            {"t", tVal},
        });
        Json data = Json::Object({
            {"meshId", meshId},
            {"changed", true},
            {"createdVertexIndices", JsonIntArray(createdVertexIndices)},
            {"createdVertexIds", JsonUint32Array(createdVertexIds)},
            {"isLoop", isLoop},
        });
        return OkResult(data, canonical, "Inserted edge loop", CLAY_SEVERITY_INFO);
    };
    return spec;
}

// ============================================================================
// 3. mesh.createQuad
// ============================================================================

CommandSpec BuildCreateQuadSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.createQuad";
    spec.displayName = "Create Quad";
    spec.description = "Creates one quad from four explicit existing vertices or new local positions.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ALLOWED;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    const Json point = Schema::OneOf({
        Schema::Object({
            {"kind", Schema::ConstString("existing")},
            {"vertexId", Schema::Integer("Stable existing vertex ID.", 0.0, Schema::kMaxStableId)},
        }, {"kind", "vertexId"}, "Reuse one existing stable vertex.", false),
        Schema::Object({
            {"kind", Schema::ConstString("new")},
            {"localPos", Schema::Vec3("New vertex position in mesh-local space.")},
        }, {"kind", "localPos"}, "Create one vertex at an exact local position.", false),
    }, "kind selects an existing stable vertex or a new local position.");

    spec.inputSchemaJson = Schema::Object({
        {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
        {"points", Schema::Array(point, "Four ordered quad corners.", 4u, 4u)},
        {"expectedNormal", Schema::Vec3("Expected world-space facing direction; zero preserves caller winding.")},
    }, {"meshId", "points", "expectedNormal"},
       "One mesh, exactly four explicit corners, and a winding direction.", false).Dump();

    spec.resultSchemaJson = Schema::MutationEvidence({
        {"createdVertexIds", Schema::Array(
            Schema::Integer("Created stable vertex ID.", 0.0, Schema::kMaxStableId),
            "New stable vertices created for position corners.", 0u, 4u)},
        {"createdFaceIds", Schema::Array(
            Schema::Integer("Created stable face ID.", 0.0, Schema::kMaxStableId),
            "The created quad face.", 1u, 1u)},
    }, {"createdVertexIds", "createdFaceIds"}).Dump();

    spec.sampleInputJson = Json::Object({
        {"meshId", "/World/Body"},
        {"points", Json::Array({
            Json::Object({{"kind", "new"}, {"localPos", Vec3{0, 0, 0}}}),
            Json::Object({{"kind", "new"}, {"localPos", Vec3{1, 0, 0}}}),
            Json::Object({{"kind", "new"}, {"localPos", Vec3{1, 1, 0}}}),
            Json::Object({{"kind", "new"}, {"localPos", Vec3{0, 1, 0}}}),
        })},
        {"expectedNormal", Vec3{0, 0, 1}},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
        {"createdVertexIds", Json::Array({20, 21, 22, 23})},
        {"createdFaceIds", Json::Array({14})},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        Vec3 rawExpectedNormal{};
        if (!RequireString(args, "meshId", meshId, err) ||
            !RequireVec3(args, "expectedNormal", rawExpectedNormal, err)) {
            return FailStructured(err);
        }
        std::optional<Vec3> expectedNormal;
        if (rawExpectedNormal.Length() > 1.0e-6f)
            expectedNormal = rawExpectedNormal.Normalized();

        const Json* pointsVal = args.Get("points");
        if (!pointsVal || !pointsVal->IsArray() || pointsVal->AsArray().size() != 4u)
            return FailStructured("invalid_argument", "/points", "CreateQuad requires exactly 4 points.");
        const auto& pointsArr = pointsVal->AsArray();

        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        const MeshEdit meshEdit(host);
        const Scene scene(host);

        Mat4 worldTransform = Mat4::Identity();
        if (scene.Available()) {
            if (auto wm = scene.GetWorldMatrix(ctx, meshId.c_str(), true))
                worldTransform = wm.Value();
        }

        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Create Quad", CLAY_MESH_EDIT_INTENT_TOPOLOGY,
            CLAY_MESH_RENDER_FULL_REBUILD, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        std::unordered_map<uint32_t, Vec3> posById;
        if (auto posRes = session.GetPositions()) {
            const auto& posData = posRes.Value();
            posById.reserve(posData.vertexIds.size());
            for (size_t i = 0; i < posData.vertexIds.size() && i < posData.positions.size(); ++i)
                posById.emplace(posData.vertexIds[i], posData.positions[i]);
        }

        MeshPatchBuilder patch = meshEdit.CreatePatch();
        if (!patch)
            return CommandOutcome::Fail("Failed to create mesh patch.");

        std::vector<ClayMeshVertexRef> refs;
        std::vector<std::optional<uint32_t>> cornerExisting;
        std::vector<Vec3> localPositions;
        refs.reserve(4u);
        cornerExisting.reserve(4u);
        localPositions.reserve(4u);

        for (size_t i = 0; i < 4u; ++i) {
            const Json& pt = pointsArr[i];
            const std::string pPath = "/points/" + std::to_string(i);
            std::string kind;
            if (!pt.IsObject() || !RequireString(pt, "kind", kind, err))
                return FailStructured("invalid_argument", pPath, "Quad point must be an object with kind.");
            if (kind == "existing") {
                const Json* vidVal = pt.Get("vertexId");
                if (!vidVal)
                    return FailStructured("missing_argument", pPath + "/vertexId", "Missing vertexId.");
                uint32_t vid = CLAY_INVALID_INDEX;
                if (!ParseUint32Value(*vidVal, pPath + "/vertexId", vid, err))
                    return FailStructured(err);
                if (!session.IsAlive(CLAY_MESH_ELEM_VERTEX, vid))
                    return CommandOutcome::Fail("Quad point contains a stale vertexId.");
                const auto pIt = posById.find(vid);
                localPositions.push_back(pIt != posById.end() ? pIt->second : Vec3{});
                refs.push_back(ClayMeshVertexRef{CLAY_FALSE, {0u, 0u, 0u}, vid});
                cornerExisting.push_back(vid);
            } else if (kind == "new") {
                Vec3 lp{};
                if (!RequireVec3(pt, "localPos", lp, err))
                    return FailStructured(err);
                const uint32_t created = patch.AddVertex(lp);
                if (created == CLAY_INVALID_INDEX)
                    return CommandOutcome::Fail("Failed to add vertex to quad patch.");
                localPositions.push_back(lp);
                refs.push_back(ClayMeshVertexRef{CLAY_TRUE, {0u, 0u, 0u}, created});
                cornerExisting.push_back(std::nullopt);
            } else {
                return FailStructured("invalid_argument", pPath + "/kind",
                                      "Quad point kind must be 'existing' or 'new'.");
            }
        }

        for (size_t i = 0; i < 4u; ++i) {
            for (size_t j = i + 1u; j < 4u; ++j) {
                if (refs[i].is_created == refs[j].is_created && refs[i].id == refs[j].id)
                    return CommandOutcome::Fail("Quad points collapse to duplicate vertices.");
            }
        }

        if (expectedNormal) {
            const Vec3 localNormal = ComputeQuadNewellNormal(localPositions);
            if (localNormal.Length() > 1.0e-6f) {
                const Vec3 worldNormal = worldTransform.TransformVector(localNormal).Normalized();
                if (worldNormal.Dot(*expectedNormal) < 0.0f) {
                    std::reverse(localPositions.begin(), localPositions.end());
                    std::reverse(refs.begin(), refs.end());
                    std::reverse(cornerExisting.begin(), cornerExisting.end());
                }
            }
        }

        uint32_t sourceFaceId = CLAY_INVALID_INDEX;
        for (const auto& existingId : cornerExisting) {
            if (!existingId) continue;
            const auto adjFaces = session.GetVertexFaces(*existingId);
            if (!adjFaces.empty()) {
                sourceFaceId = adjFaces.front();
                break;
            }
        }
        if (!patch.CreateFace(refs, sourceFaceId))
            return CommandOutcome::Fail("Failed to add quad face to patch.");

        auto applyRes = session.ApplyPatch(patch);
        if (!applyRes)
            return CommandOutcome::Fail(applyRes.Message().empty() ? "Create quad failed." : applyRes.Message());

        auto patchRes = session.GetLastPatchResult();
        auto commitRes = session.Commit();
        if (!commitRes)
            return CommandOutcome::Fail(commitRes.Message());
        if (commitRes.Value().changed == CLAY_FALSE && applyRes.Value().changed == CLAY_FALSE)
            return CommandOutcome::Fail("Create quad had no effect.");

        Json::ArrayType canonPts;
        canonPts.reserve(4u);
        for (size_t i = 0; i < 4u; ++i) {
            if (cornerExisting[i]) {
                canonPts.push_back(Json::Object({
                    {"kind", "existing"},
                    {"vertexId", *cornerExisting[i]},
                }));
            } else {
                canonPts.push_back(Json::Object({
                    {"kind", "new"},
                    {"localPos", localPositions[i]},
                }));
            }
        }

        Json canonical = Json::Object({
            {"meshId", meshId},
            {"points", Json(std::move(canonPts))},
            {"expectedNormal", expectedNormal.value_or(Vec3{})},
        });
        Json data = Json::Object({
            {"meshId", meshId},
            {"changed", true},
            {"createdVertexIds", patchRes ? JsonUint32Array(patchRes.Value().createdVertexIds) : Json::Array()},
            {"createdFaceIds", patchRes ? JsonUint32Array(patchRes.Value().createdFaceIds) : Json::Array()},
        });
        return OkResult(data, canonical, "Created quad.", CLAY_SEVERITY_INFO);
    };
    return spec;
}

// ============================================================================
// 4. mesh.deleteFaces
// ============================================================================

CommandSpec BuildDeleteFacesSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.deleteFaces";
    spec.displayName = "Delete Faces";
    spec.description = "Deletes explicit stable face IDs from one dynamic mesh.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ALLOWED;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    spec.inputSchemaJson = Schema::Object({
        {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
        {"faceIds", Schema::StableIds("Stable face IDs to delete.")},
    }, {"meshId", "faceIds"}, "One explicit mesh and a non-empty stable-face set.", false).Dump();

    spec.resultSchemaJson = Schema::MutationEvidence({
        {"removedFaceCount", Schema::Integer("Faces actually removed.", 0.0, Schema::kMaxCount)},
        {"skippedLockedFaceCount", Schema::Integer(
            "Requested faces skipped because they touch locked topology.", 0.0, Schema::kMaxCount)},
    }, {"removedFaceCount", "skippedLockedFaceCount"}).Dump();

    spec.sampleInputJson = Json::Object({
        {"meshId", "/World/Body"},
        {"faceIds", Json::Array({12, 13})},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
        {"removedFaceCount", 2},
        {"skippedLockedFaceCount", 0},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        std::vector<uint32_t> rawFaceIds;
        if (!RequireString(args, "meshId", meshId, err) ||
            !RequireUint32Array(args, "faceIds", rawFaceIds, false, false, err)) {
            return FailStructured(err);
        }

        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        const MeshEdit meshEdit(host);
        const MeshKernels kernels(host);
        if (!kernels)
            return CommandOutcome::Fail("Host does not provide clay.mesh_kernels.");

        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Delete Faces", CLAY_MESH_EDIT_INTENT_TOPOLOGY,
            CLAY_MESH_RENDER_QUEUED_FULL_REBUILD, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        std::set<uint32_t> uniqueFaces(rawFaceIds.begin(), rawFaceIds.end());
        std::vector<uint32_t> selectedFaces(uniqueFaces.begin(), uniqueFaces.end());
        for (uint32_t fid : selectedFaces) {
            if (!session.IsAlive(CLAY_MESH_ELEM_FACE, fid))
                return CommandOutcome::Fail("Invalid or stale face ID: " + std::to_string(fid));
        }

        std::unordered_set<uint32_t> lockedEdgeIds;
        if (auto lockedRes = session.GetLockedEdges())
            lockedEdgeIds.insert(lockedRes.Value().edgeIds.begin(), lockedRes.Value().edgeIds.end());

        std::vector<uint32_t> editableFaces;
        editableFaces.reserve(selectedFaces.size());
        for (uint32_t fid : selectedFaces) {
            bool touchesLocked = false;
            if (!lockedEdgeIds.empty()) {
                for (uint32_t eid : session.GetFaceEdges(fid)) {
                    if (lockedEdgeIds.contains(eid)) {
                        touchesLocked = true;
                        break;
                    }
                }
            }
            if (!touchesLocked)
                editableFaces.push_back(fid);
        }

        if (editableFaces.empty()) {
            session.Cancel();
            std::ostringstream ss;
            ss << "Deleted 0 faces (" << selectedFaces.size() << " boundary face"
               << (selectedFaces.size() != 1u ? "s" : "") << " skipped)";
            Json canonical = Json::Object({
                {"meshId", meshId},
                {"faceIds", JsonUint32Array(selectedFaces)},
            });
            Json data = Json::Object({
                {"meshId", meshId},
                {"changed", false},
                {"removedFaceCount", 0},
                {"skippedLockedFaceCount", static_cast<uint64_t>(selectedFaces.size())},
            });
            return OkResult(data, canonical, ss.str(), CLAY_SEVERITY_INFO);
        }

        ClayMeshDeleteParams delParams{};
        delParams.struct_size = sizeof(ClayMeshDeleteParams);
        delParams.element_kind = static_cast<uint32_t>(CLAY_MESH_ELEM_FACE);
        delParams.delete_orphaned_vertices = CLAY_TRUE;
        delParams.element_ids = editableFaces.data();
        delParams.element_count = static_cast<uint64_t>(editableFaces.size());

        auto delRes = kernels.DeleteElements(session, delParams);
        if (!delRes)
            return CommandOutcome::Fail(delRes.Message().empty() ? "Delete faces failed" : delRes.Message());

        auto patchRes = session.GetLastPatchResult();
        auto commitRes = session.Commit();
        if (!commitRes)
            return CommandOutcome::Fail(commitRes.Message());
        if (commitRes.Value().changed == CLAY_FALSE && delRes.Value().summary.changed == CLAY_FALSE)
            return CommandOutcome::Fail("Delete faces had no effect");

        const size_t actualRemoved = (patchRes && !patchRes.Value().deletedFaceIds.empty())
            ? patchRes.Value().deletedFaceIds.size()
            : editableFaces.size();
        const size_t skipped = selectedFaces.size() > actualRemoved ? selectedFaces.size() - actualRemoved : 0u;

        std::ostringstream ss;
        ss << "Deleted " << actualRemoved << " face" << (actualRemoved != 1u ? "s" : "");
        if (skipped > 0u)
            ss << " (" << skipped << " boundary face" << (skipped != 1u ? "s" : "") << " skipped)";

        Json canonical = Json::Object({
            {"meshId", meshId},
            {"faceIds", JsonUint32Array(editableFaces)},
        });
        Json data = Json::Object({
            {"meshId", meshId},
            {"changed", actualRemoved > 0u},
            {"removedFaceCount", static_cast<uint64_t>(actualRemoved)},
            {"skippedLockedFaceCount", static_cast<uint64_t>(skipped)},
        });
        return OkResult(data, canonical, ss.str(), CLAY_SEVERITY_INFO);
    };
    return spec;
}

// ============================================================================
// 5. mesh.dissolveEdges
// ============================================================================

CommandSpec BuildDissolveEdgesSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.dissolveEdges";
    spec.displayName = "Dissolve Edges";
    spec.description = "Dissolves explicit dense edge pairs on one dynamic mesh.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ALLOWED;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    spec.inputSchemaJson = Schema::Object({
        {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
        {"edges", Schema::DenseEdgePairs("Dense edge endpoint pairs to dissolve.")},
    }, {"meshId", "edges"}, "One explicit mesh and a non-empty edge set.", false).Dump();

    spec.resultSchemaJson = Schema::MutationEvidence({
        {"dissolvedEdgeCount", Schema::Integer("Edges actually dissolved.", 0.0, Schema::kMaxCount)},
        {"skippedLockedEdgeCount", Schema::Integer("Locked edges skipped.", 0.0, Schema::kMaxCount)},
    }, {"dissolvedEdgeCount", "skippedLockedEdgeCount"}).Dump();

    spec.sampleInputJson = Json::Object({
        {"meshId", "/World/Body"},
        {"edges", Json::Array({
            Json::Array({4, 5}),
            Json::Array({5, 6}),
        })},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
        {"dissolvedEdgeCount", 2},
        {"skippedLockedEdgeCount", 0},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        std::vector<std::pair<uint32_t, uint32_t>> denseEdges;
        if (!RequireString(args, "meshId", meshId, err))
            return FailStructured(err);
        const Json* edgesVal = args.Get("edges");
        if (!edgesVal)
            return FailStructured("missing_argument", "/edges", "edges must contain at least one edge pair.");
        if (!ParseDenseEdgeArray(*edgesVal, "/edges", denseEdges, false, err))
            return FailStructured(err);

        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        const MeshEdit meshEdit(host);
        const MeshKernels kernels(host);
        if (!kernels)
            return CommandOutcome::Fail("Host does not provide clay.mesh_kernels.");

        auto beforeRes = meshEdit.ReadMeshTopology(meshId.c_str(), false, ctx);
        if (!beforeRes)
            return CommandOutcome::Fail(beforeRes.Message());
        const MeshIndexedSnapshot& beforeSnap = beforeRes.Value();

        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Dissolve Edges", CLAY_MESH_EDIT_INTENT_TOPOLOGY,
            CLAY_MESH_RENDER_FULL_REBUILD, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        std::unordered_set<uint64_t> lockedDenseEdges;
        std::unordered_set<uint32_t> lockedDenseVerts;
        if (auto lockedRes = session.GetLockedEdges()) {
            for (const auto& pair : lockedRes.Value().denseVertexPairs) {
                lockedDenseEdges.insert(MakeEdgeKey(pair.a, pair.b));
                lockedDenseVerts.insert(pair.a);
                lockedDenseVerts.insert(pair.b);
            }
        }

        std::vector<uint64_t> allKeys;
        allKeys.reserve(denseEdges.size());
        std::vector<uint32_t> edgeIdsToDissolve;
        std::set<uint32_t> endpointVertexIds;
        size_t skippedLocked = 0u;

        for (const auto& [v1, v2] : denseEdges) {
            const uint64_t key = MakeEdgeKey(v1, v2);
            allKeys.push_back(key);
            if (lockedDenseEdges.contains(key)) {
                ++skippedLocked;
                continue;
            }
            if (v1 >= beforeSnap.denseVertexIds.size() || v2 >= beforeSnap.denseVertexIds.size())
                return CommandOutcome::Fail("Invalid edge index");
            if (lockedDenseVerts.contains(v1) || lockedDenseVerts.contains(v2)) {
                ++skippedLocked;
                continue;
            }
            const uint32_t sv1 = beforeSnap.denseVertexIds[v1];
            const uint32_t sv2 = beforeSnap.denseVertexIds[v2];
            uint32_t eid = CLAY_INVALID_INDEX;
            if (!SessionFindEdgeBetweenVertices(session, sv1, sv2, eid))
                return CommandOutcome::Fail("Edge does not exist on the target mesh");
            edgeIdsToDissolve.push_back(eid);
            endpointVertexIds.insert(sv1);
            endpointVertexIds.insert(sv2);
        }

        std::sort(allKeys.begin(), allKeys.end());
        allKeys.erase(std::unique(allKeys.begin(), allKeys.end()), allKeys.end());
        Json::ArrayType canonEdges;
        canonEdges.reserve(allKeys.size());
        for (uint64_t k : allKeys) {
            const auto [a, b] = UnpackEdgeKey(k);
            canonEdges.push_back(Json::Array({a, b}));
        }
        Json canonical = Json::Object({
            {"meshId", meshId},
            {"edges", Json(std::move(canonEdges))},
        });

        auto makeNoOp = [&]() -> CommandOutcome {
            session.Cancel();
            Json data = Json::Object({
                {"meshId", meshId},
                {"changed", false},
                {"dissolvedEdgeCount", 0},
                {"skippedLockedEdgeCount", static_cast<uint64_t>(skippedLocked)},
            });
            return OkResult(data, canonical, "Dissolved 0 edges", CLAY_SEVERITY_INFO);
        };

        if (edgeIdsToDissolve.empty())
            return makeNoOp();

        ClayMeshDissolveParams edgeParams{};
        edgeParams.struct_size = sizeof(ClayMeshDissolveParams);
        edgeParams.element_kind = static_cast<uint32_t>(CLAY_MESH_ELEM_EDGE);
        edgeParams.delete_orphaned_vertices = CLAY_FALSE;
        edgeParams.element_ids = edgeIdsToDissolve.data();
        edgeParams.element_count = static_cast<uint64_t>(edgeIdsToDissolve.size());

        auto disRes = kernels.Dissolve(session, edgeParams);
        if (!disRes || (disRes.Value().changed == CLAY_FALSE && disRes.Value().summary.changed == CLAY_FALSE))
            return makeNoOp();

        size_t dissolvedCount = 0u;
        for (uint32_t eid : edgeIdsToDissolve) {
            if (!session.IsAlive(CLAY_MESH_ELEM_EDGE, eid))
                ++dissolvedCount;
        }
        if (dissolvedCount == 0u)
            dissolvedCount = edgeIdsToDissolve.size();

        // Remove redundant degree-2 endpoints left behind by dissolving edges (exact parity with Core).
        {
            std::vector<uint32_t> redundantEndpoints;
            for (uint32_t vid : endpointVertexIds) {
                if (!session.IsAlive(CLAY_MESH_ELEM_VERTEX, vid))
                    continue;
                const auto neighbors = session.GetVertexNeighbors(vid);
                if (neighbors.size() != 2u)
                    continue;
                const auto incFaces = session.GetVertexFaces(vid);
                bool safe = !incFaces.empty();
                for (uint32_t fid : incFaces) {
                    if (session.GetFaceVertices(fid).size() <= 3u) {
                        safe = false;
                        break;
                    }
                }
                if (safe)
                    redundantEndpoints.push_back(vid);
            }
            if (!redundantEndpoints.empty()) {
                std::unordered_set<uint32_t> removeSet(redundantEndpoints.begin(), redundantEndpoints.end());
                std::unordered_set<uint32_t> checkedFaces;
                std::unordered_set<uint32_t> essential;
                for (uint32_t vid : redundantEndpoints) {
                    for (uint32_t fid : session.GetVertexFaces(vid)) {
                        if (!checkedFaces.insert(fid).second)
                            continue;
                        const auto fv = session.GetFaceVertices(fid);
                        size_t remCount = 0u;
                        for (uint32_t v : fv)
                            if (removeSet.contains(v)) ++remCount;
                        if (fv.size() < 3u + remCount) {
                            for (uint32_t v : fv)
                                essential.insert(v);
                        }
                    }
                }
                std::vector<uint32_t> finalRedundant;
                for (uint32_t vid : redundantEndpoints) {
                    if (!essential.contains(vid))
                        finalRedundant.push_back(vid);
                }
                if (!finalRedundant.empty()) {
                    ClayMeshDissolveParams vertParams{};
                    vertParams.struct_size = sizeof(ClayMeshDissolveParams);
                    vertParams.element_kind = static_cast<uint32_t>(CLAY_MESH_ELEM_VERTEX);
                    vertParams.delete_orphaned_vertices = CLAY_TRUE;
                    vertParams.element_ids = finalRedundant.data();
                    vertParams.element_count = static_cast<uint64_t>(finalRedundant.size());
                    (void)kernels.Dissolve(session, vertParams);
                }
            }
        }

        auto commitRes = session.Commit();
        if (!commitRes)
            return CommandOutcome::Fail(commitRes.Message());

        std::ostringstream ss;
        ss << "Dissolved " << dissolvedCount << " edges";
        Json data = Json::Object({
            {"meshId", meshId},
            {"changed", true},
            {"dissolvedEdgeCount", static_cast<uint64_t>(dissolvedCount)},
            {"skippedLockedEdgeCount", static_cast<uint64_t>(skippedLocked)},
        });
        return OkResult(data, canonical, ss.str(), CLAY_SEVERITY_INFO);
    };
    return spec;
}

// ============================================================================
// 6. mesh.dissolveVertices
// ============================================================================

CommandSpec BuildDissolveVerticesSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.dissolveVertices";
    spec.displayName = "Dissolve Vertices";
    spec.description = "Dissolves explicit stable vertex IDs on one dynamic mesh.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ALLOWED;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    spec.inputSchemaJson = Schema::Object({
        {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
        {"vertexIds", Schema::StableIds("Stable vertex IDs to dissolve.")},
    }, {"meshId", "vertexIds"}, "One explicit mesh and a non-empty stable-vertex set.", false).Dump();

    spec.resultSchemaJson = Schema::MutationEvidence({
        {"dissolvedVertexCount", Schema::Integer("Vertices actually dissolved.", 0.0, Schema::kMaxCount)},
        {"skippedLockedVertexCount", Schema::Integer(
            "Requested vertices skipped because they touch locked topology.", 0.0, Schema::kMaxCount)},
    }, {"dissolvedVertexCount", "skippedLockedVertexCount"}).Dump();

    spec.sampleInputJson = Json::Object({
        {"meshId", "/World/Body"},
        {"vertexIds", Json::Array({17, 18})},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
        {"dissolvedVertexCount", 2},
        {"skippedLockedVertexCount", 0},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        std::vector<uint32_t> rawVertexIds;
        if (!RequireString(args, "meshId", meshId, err) ||
            !RequireUint32Array(args, "vertexIds", rawVertexIds, false, false, err)) {
            return FailStructured(err);
        }

        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        const MeshEdit meshEdit(host);
        const MeshKernels kernels(host);
        if (!kernels)
            return CommandOutcome::Fail("Host does not provide clay.mesh_kernels.");

        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Dissolve Vertices", CLAY_MESH_EDIT_INTENT_TOPOLOGY,
            CLAY_MESH_RENDER_FULL_REBUILD, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        std::vector<uint32_t> uniqueVerts;
        uniqueVerts.reserve(rawVertexIds.size());
        std::unordered_set<uint32_t> seen;
        for (uint32_t vid : rawVertexIds) {
            if (!session.IsAlive(CLAY_MESH_ELEM_VERTEX, vid))
                return CommandOutcome::Fail("Invalid or stale vertex ID: " + std::to_string(vid));
            if (seen.insert(vid).second)
                uniqueVerts.push_back(vid);
        }

        std::unordered_set<uint32_t> lockedVertexIds;
        if (auto lockedRes = session.GetLockedEdges()) {
            for (uint32_t eid : lockedRes.Value().edgeIds) {
                if (auto ev = session.GetEdgeVertices(eid)) {
                    lockedVertexIds.insert(ev.Value().a);
                    lockedVertexIds.insert(ev.Value().b);
                }
            }
        }

        std::vector<uint32_t> editableVerts;
        editableVerts.reserve(uniqueVerts.size());
        size_t skippedLocked = 0u;
        for (uint32_t vid : uniqueVerts) {
            if (lockedVertexIds.contains(vid)) {
                ++skippedLocked;
                continue;
            }
            editableVerts.push_back(vid);
        }

        Json canonical = Json::Object({
            {"meshId", meshId},
            {"vertexIds", JsonUint32Array(uniqueVerts)},
        });

        auto makeNoOp = [&]() -> CommandOutcome {
            session.Cancel();
            Json data = Json::Object({
                {"meshId", meshId},
                {"changed", false},
                {"dissolvedVertexCount", 0},
                {"skippedLockedVertexCount", static_cast<uint64_t>(skippedLocked)},
            });
            return OkResult(data, canonical, "Dissolved 0 vertices", CLAY_SEVERITY_INFO);
        };

        if (editableVerts.empty())
            return makeNoOp();

        ClayMeshDissolveParams params{};
        params.struct_size = sizeof(ClayMeshDissolveParams);
        params.element_kind = static_cast<uint32_t>(CLAY_MESH_ELEM_VERTEX);
        params.delete_orphaned_vertices = CLAY_TRUE;
        params.element_ids = editableVerts.data();
        params.element_count = static_cast<uint64_t>(editableVerts.size());

        auto disRes = kernels.Dissolve(session, params);
        if (!disRes || (disRes.Value().changed == CLAY_FALSE && disRes.Value().summary.changed == CLAY_FALSE))
            return makeNoOp();

        auto patchRes = session.GetLastPatchResult();
        const size_t dissolvedCount = (patchRes && !patchRes.Value().deletedVertexIds.empty())
            ? patchRes.Value().deletedVertexIds.size()
            : editableVerts.size();

        auto commitRes = session.Commit();
        if (!commitRes)
            return CommandOutcome::Fail(commitRes.Message());

        std::ostringstream ss;
        ss << "Dissolved " << dissolvedCount << " vertices";
        Json data = Json::Object({
            {"meshId", meshId},
            {"changed", true},
            {"dissolvedVertexCount", static_cast<uint64_t>(dissolvedCount)},
            {"skippedLockedVertexCount", static_cast<uint64_t>(skippedLocked)},
        });
        return OkResult(data, canonical, ss.str(), CLAY_SEVERITY_INFO);
    };
    return spec;
}

// ============================================================================
// 7. mesh.duplicateFaces
// ============================================================================

CommandSpec BuildDuplicateFacesSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.duplicateFaces";
    spec.displayName = "Duplicate Faces";
    spec.description = "Copies explicit faces and their shared vertices into the same mesh.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ALLOWED;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    spec.inputSchemaJson = Schema::Object({
        {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
        {"faceIds", Schema::StableIds("Stable face IDs to duplicate.")},
    }, {"meshId", "faceIds"}, "One mesh and a non-empty face set.", false).Dump();

    spec.resultSchemaJson = Schema::MutationEvidence({
        {"createdVertexIds", Schema::Array(
            Schema::Integer("Stable vertex ID.", 0.0, Schema::kMaxStableId), {}, 0u, 1000000u)},
        {"createdFaceIds", Schema::Array(
            Schema::Integer("Stable face ID.", 0.0, Schema::kMaxStableId), {}, 0u, 1000000u)},
    }, {"createdVertexIds", "createdFaceIds"}).Dump();

    spec.sampleInputJson = Json::Object({
        {"meshId", "/World/Body"},
        {"faceIds", Json::Array({0})},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
        {"createdVertexIds", Json::Array({4, 5, 6, 7})},
        {"createdFaceIds", Json::Array({1})},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        std::vector<uint32_t> rawFaceIds;
        if (!RequireString(args, "meshId", meshId, err) ||
            !RequireUint32Array(args, "faceIds", rawFaceIds, false, false, err)) {
            return FailStructured(err);
        }

        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        const MeshEdit meshEdit(host);
        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Duplicate Faces", CLAY_MESH_EDIT_INTENT_TOPOLOGY,
            CLAY_MESH_RENDER_FULL_REBUILD, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        std::set<uint32_t> sortedFaces(rawFaceIds.begin(), rawFaceIds.end());
        if (sortedFaces.empty())
            return FailStructured("invalid_state", "/faceIds", "Select at least one face.");

        std::unordered_map<uint32_t, Vec3> posById;
        if (auto posRes = session.GetPositions()) {
            const auto& posData = posRes.Value();
            posById.reserve(posData.vertexIds.size());
            for (size_t i = 0; i < posData.vertexIds.size() && i < posData.positions.size(); ++i)
                posById.emplace(posData.vertexIds[i], posData.positions[i]);
        }

        MeshPatchBuilder patch = meshEdit.CreatePatch();
        if (!patch)
            return CommandOutcome::Fail("Failed to create duplicate patch.");

        std::map<uint32_t, uint32_t> copiedVertices;
        for (uint32_t fid : sortedFaces) {
            if (!session.IsAlive(CLAY_MESH_ELEM_FACE, fid))
                return FailStructured("unknown_target", "/faceIds", "A face ID is invalid or stale.");
            const auto verts = session.GetFaceVertices(fid);
            if (verts.size() < 3u)
                return FailStructured("invalid_state", "/faceIds", "Source face has fewer than 3 vertices.");

            std::vector<ClayMeshVertexRef> refs;
            std::vector<uint32_t> cornerSourceFaces;
            std::vector<uint32_t> cornerSourceIndices;
            refs.reserve(verts.size());
            cornerSourceFaces.reserve(verts.size());
            cornerSourceIndices.reserve(verts.size());

            for (size_t corner = 0; corner < verts.size(); ++corner) {
                const uint32_t vid = verts[corner];
                auto found = copiedVertices.find(vid);
                if (found == copiedVertices.end()) {
                    const auto pIt = posById.find(vid);
                    if (pIt == posById.end())
                        return FailStructured("invalid_state", "/faceIds", "A source vertex is missing.");
                    const uint32_t srcId = vid;
                    const float srcWeight = 1.0f;
                    const uint32_t idx = patch.AddVertex(
                        pIt->second,
                        std::span<const uint32_t>(&srcId, 1u),
                        std::span<const float>(&srcWeight, 1u));
                    if (idx == CLAY_INVALID_INDEX)
                        return CommandOutcome::Fail("Failed to add duplicated vertex.");
                    found = copiedVertices.emplace(vid, idx).first;
                }
                refs.push_back(ClayMeshVertexRef{CLAY_TRUE, {0u, 0u, 0u}, found->second});
                cornerSourceFaces.push_back(fid);
                cornerSourceIndices.push_back(static_cast<uint32_t>(corner));
            }
            if (!patch.CreateFace(refs, fid, cornerSourceFaces, cornerSourceIndices))
                return CommandOutcome::Fail("Failed to add duplicated face.");
        }

        auto applyRes = session.ApplyPatch(patch);
        if (!applyRes)
            return CommandOutcome::Fail(applyRes.Message().empty() ? "Duplicate faces failed." : applyRes.Message());

        auto patchRes = session.GetLastPatchResult();
        auto commitRes = session.Commit();
        if (!commitRes)
            return CommandOutcome::Fail(commitRes.Message());
        if (commitRes.Value().changed == CLAY_FALSE && applyRes.Value().changed == CLAY_FALSE)
            return CommandOutcome::Fail("Duplicate faces had no effect.");

        std::vector<uint32_t> canonFaces(sortedFaces.begin(), sortedFaces.end());
        Json canonical = Json::Object({
            {"meshId", meshId},
            {"faceIds", JsonUint32Array(canonFaces)},
        });
        Json data = Json::Object({
            {"meshId", meshId},
            {"changed", true},
            {"createdVertexIds", patchRes ? JsonUint32Array(patchRes.Value().createdVertexIds) : Json::Array()},
            {"createdFaceIds", patchRes ? JsonUint32Array(patchRes.Value().createdFaceIds) : Json::Array()},
        });
        return OkResult(data, canonical, "Faces duplicated.", CLAY_SEVERITY_INFO);
    };
    return spec;
}

// ============================================================================
// 8. mesh.mergeVertices
// ============================================================================

CommandSpec BuildMergeVerticesSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.mergeVertices";
    spec.displayName = "Merge Vertices";
    spec.description = "Merges explicit stable vertices into one declared target vertex.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ALLOWED;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    spec.inputSchemaJson = Schema::Object({
        {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
        {"vertexIds", Schema::StableIds("Stable vertices to merge; must include targetVertexId.", 2u)},
        {"targetVertexId", Schema::Integer("Stable surviving vertex ID.", 0.0, Schema::kMaxStableId)},
        {"preserveTargetPosition", Schema::Boolean(
            "Keep the target position instead of moving it to the set average.")},
        {"updateSelection", Schema::Boolean(
            "Replace component selection with the surviving target vertex.")},
    }, {"meshId", "vertexIds", "targetVertexId", "preserveTargetPosition", "updateSelection"},
       "One explicit merge set and surviving target.", false).Dump();

    spec.resultSchemaJson = Schema::MutationEvidence({
        {"targetVertexId", Schema::Integer("Stable surviving vertex ID.", 0.0, Schema::kMaxStableId)},
        {"mergedVertexCount", Schema::Integer(
            "Number of source vertices collapsed into the target.", 2.0, Schema::kMaxCount)},
        {"targetPosition", Schema::Vec3("Final target position in mesh-local space.")},
    }, {"targetVertexId", "mergedVertexCount", "targetPosition"}).Dump();

    spec.sampleInputJson = Json::Object({
        {"meshId", "/World/Body"},
        {"vertexIds", Json::Array({10, 11})},
        {"targetVertexId", 10},
        {"preserveTargetPosition", false},
        {"updateSelection", false},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
        {"targetVertexId", 10},
        {"mergedVertexCount", 2},
        {"targetPosition", Vec3{0.5f, 0.0f, 0.0f}},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        std::vector<uint32_t> rawVertexIds;
        bool preserveTargetPosition = false;
        bool updateSelection = true;
        if (!RequireString(args, "meshId", meshId, err) ||
            !RequireUint32Array(args, "vertexIds", rawVertexIds, false, false, err) ||
            !OptionalBool(args, "preserveTargetPosition", preserveTargetPosition, err) ||
            !OptionalBool(args, "updateSelection", updateSelection, err)) {
            return FailStructured(err);
        }
        const Json* targetVal = args.Get("targetVertexId");
        if (!targetVal)
            return FailStructured("missing_argument", "/targetVertexId", "targetVertexId is required.");
        uint32_t targetVertexId = CLAY_INVALID_INDEX;
        if (!ParseUint32Value(*targetVal, "/targetVertexId", targetVertexId, err))
            return FailStructured(err);

        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        const MeshEdit meshEdit(host);
        const MeshKernels kernels(host);
        if (!kernels)
            return CommandOutcome::Fail("Host does not provide clay.mesh_kernels.");

        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Merge Vertices", CLAY_MESH_EDIT_INTENT_TOPOLOGY,
            CLAY_MESH_RENDER_QUEUED_FULL_REBUILD, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        std::vector<uint32_t> uniqueVerts;
        uniqueVerts.reserve(rawVertexIds.size());
        std::unordered_set<uint32_t> seen;
        for (uint32_t vid : rawVertexIds) {
            if (!session.IsAlive(CLAY_MESH_ELEM_VERTEX, vid))
                return CommandOutcome::Fail("Invalid or stale vertex ID: " + std::to_string(vid));
            if (seen.insert(vid).second)
                uniqueVerts.push_back(vid);
        }
        if (uniqueVerts.size() < 2u)
            return CommandOutcome::Fail("vertexIds must contain at least two distinct stable vertex IDs");
        if (!session.IsAlive(CLAY_MESH_ELEM_VERTEX, targetVertexId))
            return CommandOutcome::Fail("targetVertexId is invalid or stale");
        if (std::find(uniqueVerts.begin(), uniqueVerts.end(), targetVertexId) == uniqueVerts.end())
            return CommandOutcome::Fail("Merge target must be included in the merge vertex set");

        ClayMeshMergeVerticesParams params{};
        params.struct_size = sizeof(ClayMeshMergeVerticesParams);
        params.target_vertex_id = targetVertexId;
        params.preserve_target_position = preserveTargetPosition ? CLAY_TRUE : CLAY_FALSE;
        params.distance_threshold = 0.0f;
        params.vertex_ids = uniqueVerts.data();
        params.vertex_count = static_cast<uint64_t>(uniqueVerts.size());

        auto mergeRes = kernels.MergeVertices(session, params);
        if (!mergeRes)
            return CommandOutcome::Fail(mergeRes.Message().empty() ? "Merge vertices failed" : mergeRes.Message());
        const ClayMeshKernelResult& kRes = mergeRes.Value();

        Vec3 targetPos{};
        if (kRes.has_target_position != CLAY_FALSE) {
            targetPos = Vec3(kRes.target_position);
        } else if (auto posRes = session.GetPositions()) {
            const auto& posData = posRes.Value();
            for (size_t i = 0; i < posData.vertexIds.size() && i < posData.positions.size(); ++i) {
                if (posData.vertexIds[i] == targetVertexId) {
                    targetPos = posData.positions[i];
                    break;
                }
            }
        }

        auto commitRes = session.Commit();
        if (!commitRes)
            return CommandOutcome::Fail(commitRes.Message());
        if (commitRes.Value().changed == CLAY_FALSE && kRes.summary.changed == CLAY_FALSE)
            return CommandOutcome::Fail("Merge vertices had no effect");

        const Selection sel(host);
        if (sel) {
            (void)sel.SetSelectedComponents(CLAY_SELECT_FACE, {}, CLAY_SEL_OP_REPLACE,
                                            meshId.c_str(), ctx);
            (void)sel.SetSelectedComponents(CLAY_SELECT_EDGE, {}, CLAY_SEL_OP_REPLACE,
                                            meshId.c_str(), ctx);
            (void)sel.SetSelectedComponents(CLAY_SELECT_UV, {}, CLAY_SEL_OP_REPLACE,
                                            meshId.c_str(), ctx);
            if (updateSelection) {
                const uint32_t selId = targetVertexId;
                (void)sel.SetSelectedComponents(CLAY_SELECT_VERTEX, std::span<const uint32_t>(&selId, 1u),
                                                CLAY_SEL_OP_REPLACE, meshId.c_str(), ctx);
            } else {
                (void)sel.SetSelectedComponents(CLAY_SELECT_VERTEX, {}, CLAY_SEL_OP_REPLACE,
                                                meshId.c_str(), ctx);
            }
        }

        Json canonical = Json::Object({
            {"meshId", meshId},
            {"vertexIds", JsonUint32Array(uniqueVerts)},
            {"targetVertexId", targetVertexId},
            {"preserveTargetPosition", preserveTargetPosition},
            {"updateSelection", updateSelection},
        });
        Json data = Json::Object({
            {"meshId", meshId},
            {"changed", true},
            {"targetVertexId", targetVertexId},
            {"mergedVertexCount", static_cast<uint64_t>(uniqueVerts.size())},
            {"targetPosition", targetPos},
        });
        return OkResult(data, canonical,
                        preserveTargetPosition ? "Merged vertices to target" : "Merged vertices to center",
                        CLAY_SEVERITY_INFO);
    };
    return spec;
}

// ============================================================================
// 9. mesh.mergeVerticesByThreshold
// ============================================================================

struct ThresholdClusterSummary {
    size_t mergedCandidates = 0u;
    size_t removedVertices = 0u;
    std::vector<uint32_t> clusterTargets;
};

ThresholdClusterSummary AnalyzeThresholdClusters(
    const std::vector<uint32_t>& scopeVerts,
    const std::unordered_map<uint32_t, Vec3>& posById,
    float threshold) {
    ThresholdClusterSummary out;
    const size_t n = scopeVerts.size();
    if (n < 2u)
        return out;

    const float threshSq = threshold * threshold;
    std::vector<size_t> parent(n);
    for (size_t i = 0; i < n; ++i) parent[i] = i;
    auto findRoot = [&](size_t x) {
        while (parent[x] != x) {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        return x;
    };
    auto unite = [&](size_t a, size_t b) {
        a = findRoot(a);
        b = findRoot(b);
        if (a != b) parent[b] = a;
    };

    std::vector<Vec3> pts(n);
    for (size_t i = 0; i < n; ++i) {
        const auto it = posById.find(scopeVerts[i]);
        pts[i] = (it != posById.end()) ? it->second : Vec3{};
    }

    const double cellSize = (threshold > 1.0e-7f) ? static_cast<double>(threshold) : 1.0e-6;
    struct CellKey {
        int64_t x, y, z;
        bool operator==(const CellKey& o) const = default;
    };
    struct CellHash {
        size_t operator()(const CellKey& k) const noexcept {
            size_t h = std::hash<int64_t>{}(k.x);
            h ^= std::hash<int64_t>{}(k.y) + 0x9e3779b97f4a7c15ULL + (h << 6u) + (h >> 2u);
            h ^= std::hash<int64_t>{}(k.z) + 0x9e3779b97f4a7c15ULL + (h << 6u) + (h >> 2u);
            return h;
        }
    };
    std::unordered_map<CellKey, std::vector<size_t>, CellHash> grid;
    grid.reserve(n);
    auto cellOf = [&](Vec3 p) -> CellKey {
        return {
            static_cast<int64_t>(std::floor(static_cast<double>(p.x) / cellSize)),
            static_cast<int64_t>(std::floor(static_cast<double>(p.y) / cellSize)),
            static_cast<int64_t>(std::floor(static_cast<double>(p.z) / cellSize)),
        };
    };
    for (size_t i = 0; i < n; ++i)
        grid[cellOf(pts[i])].push_back(i);

    for (size_t i = 0; i < n; ++i) {
        const CellKey c = cellOf(pts[i]);
        for (int dx = -1; dx <= 1; ++dx) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dz = -1; dz <= 1; ++dz) {
                    const auto it = grid.find(CellKey{c.x + dx, c.y + dy, c.z + dz});
                    if (it == grid.end()) continue;
                    for (size_t j : it->second) {
                        if (j <= i) continue;
                        if (clay::ext::DistanceSq(pts[i], pts[j]) <= threshSq)
                            unite(i, j);
                    }
                }
            }
        }
    }

    std::unordered_map<size_t, std::vector<uint32_t>> groups;
    for (size_t i = 0; i < n; ++i)
        groups[findRoot(i)].push_back(scopeVerts[i]);

    for (auto& [root, members] : groups) {
        (void)root;
        if (members.size() < 2u)
            continue;
        std::sort(members.begin(), members.end());
        out.clusterTargets.push_back(members.front());
        out.mergedCandidates += members.size();
        out.removedVertices += members.size() - 1u;
    }
    std::sort(out.clusterTargets.begin(), out.clusterTargets.end());
    return out;
}

CommandSpec BuildMergeVerticesByThresholdSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.mergeVerticesByThreshold";
    spec.displayName = "Merge Vertices By Threshold";
    spec.description = "Merges nearby vertices within an explicit whole-mesh or stable-vertex scope.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ARGUMENT_DEPENDENT;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;
    spec.resolveIsolation = &ResolveScopeIsolation;

    spec.inputSchemaJson = Schema::OneOf({
        Schema::Object({
            {"scope", Schema::ConstString("all")},
            {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
            {"threshold", Schema::Number("Maximum merge distance in stage linear units.", 0.0)},
            {"updateSelection", Schema::Boolean("Replace component selection with surviving cluster targets.")},
        }, {"scope", "meshId", "threshold", "updateSelection"},
           "Merge all alive vertices within the threshold.", false),
        Schema::Object({
            {"scope", Schema::ConstString("vertices")},
            {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
            {"vertexIds", Schema::StableIds("Stable vertices included in threshold clustering.", 2u)},
            {"threshold", Schema::Number("Maximum merge distance in stage linear units.", 0.0)},
            {"updateSelection", Schema::Boolean("Replace component selection with surviving cluster targets.")},
        }, {"scope", "meshId", "vertexIds", "threshold", "updateSelection"},
           "Merge only the explicit stable vertex set.", false),
    }, "scope selects the complete mesh or an explicit stable-vertex set.").Dump();

    spec.resultSchemaJson = Schema::MutationEvidence({
        {"threshold", Schema::Number("Resolved non-negative threshold.", 0.0)},
        {"scopedVertices", Schema::Integer("Vertices evaluated.", 0.0, Schema::kMaxCount)},
        {"mergedCandidates", Schema::Integer("Vertices assigned to merge clusters.", 0.0, Schema::kMaxCount)},
        {"removedVertices", Schema::Integer("Vertices removed.", 0.0, Schema::kMaxCount)},
        {"clusters", Schema::Integer("Merge clusters applied.", 0.0, Schema::kMaxCount)},
    }, {"threshold", "scopedVertices", "mergedCandidates", "removedVertices", "clusters"}).Dump();

    spec.sampleInputJson = Json::Object({
        {"scope", "vertices"},
        {"meshId", "/World/Body"},
        {"vertexIds", Json::Array({10, 11, 12, 13})},
        {"threshold", 0.01},
        {"updateSelection", false},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
        {"threshold", 0.01},
        {"scopedVertices", 4},
        {"mergedCandidates", 2},
        {"removedVertices", 1},
        {"clusters", 1},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        std::string scope;
        double thresholdD = 0.0;
        bool updateSelection = true;
        if (!RequireString(args, "meshId", meshId, err) ||
            !RequireString(args, "scope", scope, err) ||
            !RequireNumber(args, "threshold", thresholdD, err) ||
            !OptionalBool(args, "updateSelection", updateSelection, err)) {
            return FailStructured(err);
        }
        if (thresholdD < 0.0)
            return FailStructured("invalid_argument", "/threshold",
                                  "Merge threshold must be a non-negative number.");
        if (scope != "all" && scope != "vertices")
            return FailStructured("invalid_argument", "/scope", "scope must be 'all' or 'vertices'.");

        const bool scopeAll = (scope == "all");
        std::vector<uint32_t> scopeVertices;
        if (!scopeAll) {
            if (!RequireUint32Array(args, "vertexIds", scopeVertices, false, true, err))
                return FailStructured(err);
            if (scopeVertices.size() < 2u)
                return FailStructured("invalid_argument", "/vertexIds",
                                      "vertices scope requires at least two stable vertex IDs.");
        }

        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        const MeshEdit meshEdit(host);
        const MeshKernels kernels(host);
        if (!kernels)
            return CommandOutcome::Fail("Host does not provide clay.mesh_kernels.");

        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Merge Vertices By Threshold", CLAY_MESH_EDIT_INTENT_TOPOLOGY,
            CLAY_MESH_RENDER_QUEUED_FULL_REBUILD, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        if (scopeAll) {
            scopeVertices = session.GetAliveElements(CLAY_MESH_ELEM_VERTEX);
        } else {
            for (uint32_t vid : scopeVertices) {
                if (!session.IsAlive(CLAY_MESH_ELEM_VERTEX, vid))
                    return CommandOutcome::Fail("Invalid or stale vertex ID: " + std::to_string(vid));
            }
        }
        if (scopeVertices.size() < 2u)
            return CommandOutcome::Fail("No vertices are within the merge threshold.");

        std::unordered_map<uint32_t, Vec3> posById;
        if (auto posRes = session.GetPositions()) {
            const auto& posData = posRes.Value();
            posById.reserve(posData.vertexIds.size());
            for (size_t i = 0; i < posData.vertexIds.size() && i < posData.positions.size(); ++i)
                posById.emplace(posData.vertexIds[i], posData.positions[i]);
        }

        const float threshold = static_cast<float>(thresholdD);
        const ThresholdClusterSummary clusterInfo =
            AnalyzeThresholdClusters(scopeVertices, posById, threshold);
        if (clusterInfo.clusterTargets.empty())
            return CommandOutcome::Fail("No vertices are within the merge threshold.");

        ClayMeshMergeVerticesParams params{};
        params.struct_size = sizeof(ClayMeshMergeVerticesParams);
        params.target_vertex_id = CLAY_INVALID_INDEX;
        params.preserve_target_position = CLAY_FALSE;
        params.distance_threshold = threshold;
        params.vertex_ids = scopeVertices.data();
        params.vertex_count = static_cast<uint64_t>(scopeVertices.size());

        auto mergeRes = kernels.MergeVertices(session, params);
        if (!mergeRes)
            return CommandOutcome::Fail(mergeRes.Message().empty() ? "Merge threshold failed" : mergeRes.Message());

        auto patchRes = session.GetLastPatchResult();
        auto commitRes = session.Commit();
        if (!commitRes)
            return CommandOutcome::Fail(commitRes.Message());
        if (commitRes.Value().changed == CLAY_FALSE && mergeRes.Value().summary.changed == CLAY_FALSE)
            return CommandOutcome::Fail("Merge threshold had no effect");

        const size_t removedVertices = (patchRes && !patchRes.Value().deletedVertexIds.empty())
            ? patchRes.Value().deletedVertexIds.size()
            : clusterInfo.removedVertices;
        const size_t clusterCount = std::max<size_t>(1u, clusterInfo.clusterTargets.size());
        const size_t mergedCandidates = std::max(clusterInfo.mergedCandidates, removedVertices + clusterCount);

        const Selection sel(host);
        if (sel) {
            (void)sel.SetSelectedComponents(CLAY_SELECT_FACE, {}, CLAY_SEL_OP_REPLACE,
                                            meshId.c_str(), ctx);
            (void)sel.SetSelectedComponents(CLAY_SELECT_EDGE, {}, CLAY_SEL_OP_REPLACE,
                                            meshId.c_str(), ctx);
            (void)sel.SetSelectedComponents(CLAY_SELECT_UV, {}, CLAY_SEL_OP_REPLACE,
                                            meshId.c_str(), ctx);
            if (updateSelection) {
                (void)sel.SetSelectedComponents(CLAY_SELECT_VERTEX, clusterInfo.clusterTargets,
                                                CLAY_SEL_OP_REPLACE, meshId.c_str(), ctx);
            } else {
                (void)sel.SetSelectedComponents(CLAY_SELECT_VERTEX, {}, CLAY_SEL_OP_REPLACE,
                                                meshId.c_str(), ctx);
            }
        }

        Json canonical = Json::Object({
            {"meshId", meshId},
            {"scope", scopeAll ? "all" : "vertices"},
            {"threshold", threshold},
            {"updateSelection", updateSelection},
        });
        if (!scopeAll)
            canonical.Set("vertexIds", JsonUint32Array(scopeVertices));

        Json data = Json::Object({
            {"meshId", meshId},
            {"changed", true},
            {"threshold", threshold},
            {"scopedVertices", static_cast<uint64_t>(scopeVertices.size())},
            {"mergedCandidates", static_cast<uint64_t>(mergedCandidates)},
            {"removedVertices", static_cast<uint64_t>(removedVertices)},
            {"clusters", static_cast<uint64_t>(clusterCount)},
        });

        std::ostringstream message;
        message << "Merged " << removedVertices << " vertices across " << clusterCount
                << " cluster" << (clusterCount == 1u ? "" : "s");
        return OkResult(data, canonical, message.str(), CLAY_SEVERITY_INFO);
    };
    return spec;
}

} // namespace

bool RegisterCutDeleteDuplicateMergeCommands(const HostContext& host,
                                             clay::ext::CommandRegistry& registry,
                                             std::string& outError) {
    return RegisterCommandSpec(host, registry, BuildCutPathSpec(host), outError) &&
           RegisterCommandSpec(host, registry, BuildInsertEdgeLoopSpec(host), outError) &&
           RegisterCommandSpec(host, registry, BuildCreateQuadSpec(host), outError) &&
           RegisterCommandSpec(host, registry, BuildDeleteFacesSpec(host), outError) &&
           RegisterCommandSpec(host, registry, BuildDissolveEdgesSpec(host), outError) &&
           RegisterCommandSpec(host, registry, BuildDissolveVerticesSpec(host), outError) &&
           RegisterCommandSpec(host, registry, BuildDuplicateFacesSpec(host), outError) &&
           RegisterCommandSpec(host, registry, BuildMergeVerticesSpec(host), outError) &&
           RegisterCommandSpec(host, registry, BuildMergeVerticesByThresholdSpec(host), outError);
}

} // namespace clay::mesh_modeling
