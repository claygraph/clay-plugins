#include "commands/ModelingCommands.h"
#include "commands/ModelingCommandHelpers.h"

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <queue>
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
using clay::ext::MeshIndexedSnapshot;
using clay::ext::MeshKernels;
using clay::ext::MeshLockedEdgesData;
using clay::ext::MeshPatchBuilder;
using clay::ext::MeshPatchResultData;
using clay::ext::Result;
using clay::ext::Scene;
using clay::ext::Selection;
using clay::ext::SurfaceMesh;

// ============================================================================
// 1. mesh.bevel
// ============================================================================

CommandSpec BuildBevelSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.bevel";
    spec.displayName = "Bevel Edges";
    spec.description = "Bevels explicit stable mesh edges with a configurable width and profile.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_REQUIRES_WHOLE_MESH;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    spec.inputSchemaJson = Schema::Object({
        {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
        {"edgeIds", Schema::StableIds("Stable edge IDs to bevel.")},
        {"width", Schema::Number("Bevel width in stage linear units.", 0.0)},
        {"segments", Schema::Integer("Profile segments.", 1.0, 64.0)},
        {"profile", Schema::Number("Signed profile curvature.", -1.0, 1.0)},
        {"remeshPerimeter", Schema::Boolean(
            "Retriangulate and Delaunay-smooth surrounding faces around the bevel perimeter (defaults to false).")},
        {"renderUpdate", Schema::Enum({"full", "queued"}, "Render rebuild policy.")},
    }, {"meshId", "edgeIds", "width", "segments", "profile", "renderUpdate"}).Dump();

    const Json countSchema = Schema::Integer("Non-negative diagnostic count.", 0.0, Schema::kMaxCount);
    spec.resultSchemaJson = Schema::Object({
        {"meshId", Schema::PrimObjectId("Affected mesh ID.")},
        {"changed", Schema::Boolean("Whether mesh topology changed.")},
        {"selectedEdges", countSchema},
        {"affectedVertices", countSchema},
        {"rebuiltFaces", countSchema},
        {"stripFaces", countSchema},
        {"junctionFaces", countSchema},
        {"requestedWidth", Schema::Number("Requested width.", 0.0)},
        {"appliedWidth", Schema::Number("Minimum applied width.", 0.0)},
        {"maximumAppliedWidth", Schema::Number("Maximum applied width.", 0.0)},
        {"widthClamped", Schema::Boolean("Whether any width was clamped.")},
        {"components", countSchema},
        {"clampedComponents", countSchema},
    }, {"meshId", "changed", "selectedEdges", "affectedVertices", "rebuiltFaces",
        "stripFaces", "junctionFaces", "requestedWidth", "appliedWidth",
        "maximumAppliedWidth", "widthClamped", "components", "clampedComponents"}).Dump();

    spec.sampleInputJson = Json::Object({
        {"meshId", "/World/Body"},
        {"edgeIds", Json::Array({7, 8})},
        {"width", 0.05},
        {"segments", 2},
        {"profile", 0.5},
        {"renderUpdate", "full"},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
        {"selectedEdges", 2},
        {"affectedVertices", 4},
        {"rebuiltFaces", 3},
        {"stripFaces", 2},
        {"junctionFaces", 1},
        {"requestedWidth", 0.05},
        {"appliedWidth", 0.05},
        {"maximumAppliedWidth", 0.05},
        {"widthClamped", false},
        {"components", 1},
        {"clampedComponents", 0},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        std::vector<uint32_t> rawEdgeIds;
        double widthD = 0.0;
        int segments = 1;
        double profileD = 0.0;
        std::string renderUpdate = "queued";
        const bool hasRemeshPerimeter =
            args.Get("remeshPerimeter") != nullptr && !args.Get("remeshPerimeter")->IsNull();
        bool remeshPerimeter = false;

        if (!RequireString(args, "meshId", meshId, err) ||
            !RequireUint32Array(args, "edgeIds", rawEdgeIds, false, false, err) ||
            !RequireNumber(args, "width", widthD, err) ||
            !RequireInt(args, "segments", segments, err) ||
            !RequireNumber(args, "profile", profileD, err) ||
            !OptionalString(args, "renderUpdate", renderUpdate, err) ||
            !OptionalBool(args, "remeshPerimeter", remeshPerimeter, err)) {
            return FailStructured(err);
        }
        if (widthD < 0.0)
            return FailStructured("invalid_argument", "/width", "Bevel width must be non-negative.");
        if (segments < 1 || segments > 64)
            return FailStructured("invalid_argument", "/segments", "Bevel segments must be in [1, 64].");
        if (profileD < -1.0 || profileD > 1.0)
            return FailStructured("invalid_argument", "/profile", "Bevel profile must be in [-1, 1].");
        if (renderUpdate != "full" && renderUpdate != "queued")
            return FailStructured("invalid_argument", "/renderUpdate", "renderUpdate must be 'full' or 'queued'.");

        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        const MeshEdit meshEdit(host);
        const MeshKernels kernels(host);
        if (!kernels)
            return CommandOutcome::Fail("Host does not provide clay.mesh_kernels.");

        const ClayMeshRenderUpdateMode renderMode =
            (renderUpdate == "full") ? CLAY_MESH_RENDER_FULL_REBUILD : CLAY_MESH_RENDER_QUEUED_FULL_REBUILD;
        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Bevel Edges", CLAY_MESH_EDIT_INTENT_TOPOLOGY, renderMode, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        std::vector<uint32_t> validEdges;
        validEdges.reserve(rawEdgeIds.size());
        std::unordered_set<uint32_t> seenEdges;
        std::unordered_set<uint32_t> affectedVertices;
        std::unordered_set<uint32_t> incidentFaces;
        std::unordered_map<uint32_t, std::vector<uint32_t>> selectedAdj;

        for (uint32_t eid : rawEdgeIds) {
            if (!session.IsAlive(CLAY_MESH_ELEM_EDGE, eid))
                return CommandOutcome::Fail("Invalid or stale edge ID: " + std::to_string(eid));
            if (!seenEdges.insert(eid).second)
                continue;
            validEdges.push_back(eid);
            if (auto ev = session.GetEdgeVertices(eid)) {
                affectedVertices.insert(ev.Value().a);
                affectedVertices.insert(ev.Value().b);
                selectedAdj[ev.Value().a].push_back(ev.Value().b);
                selectedAdj[ev.Value().b].push_back(ev.Value().a);
            }
        }
        if (validEdges.empty())
            return CommandOutcome::Fail("Select one or more edges.");

        for (uint32_t v : affectedVertices) {
            for (uint32_t f : session.GetVertexFaces(v))
                incidentFaces.insert(f);
        }

        size_t componentCount = 0u;
        std::unordered_set<uint32_t> visitedVerts;
        for (uint32_t seed : affectedVertices) {
            if (!visitedVerts.insert(seed).second)
                continue;
            ++componentCount;
            std::queue<uint32_t> q;
            q.push(seed);
            while (!q.empty()) {
                const uint32_t cur = q.front();
                q.pop();
                const auto it = selectedAdj.find(cur);
                if (it == selectedAdj.end())
                    continue;
                for (uint32_t nb : it->second) {
                    if (visitedVerts.insert(nb).second)
                        q.push(nb);
                }
            }
        }

        ClayMeshBevelParams params{};
        params.struct_size = sizeof(ClayMeshBevelParams);
        params.edge_ids = validEdges.data();
        params.edge_count = static_cast<uint64_t>(validEdges.size());
        params.width = static_cast<float>(widthD);
        params.segments = segments;
        params.profile = static_cast<float>(profileD);
        params.remesh_perimeter = remeshPerimeter ? CLAY_TRUE : CLAY_FALSE;

        auto bevelRes = kernels.Bevel(session, params);
        if (!bevelRes)
            return CommandOutcome::Fail(bevelRes.Message().empty() ? "Bevel failed." : bevelRes.Message());
        const ClayMeshBevelResult& bevel = bevelRes.Value();

        auto patchRes = session.GetLastPatchResult();
        auto commitRes = session.Commit();
        if (!commitRes)
            return CommandOutcome::Fail(commitRes.Message());
        if (commitRes.Value().changed == CLAY_FALSE && bevel.summary.changed == CLAY_FALSE)
            return CommandOutcome::Fail("Bevel had no effect.");

        const size_t createdFaces = patchRes ? patchRes.Value().createdFaceIds.size() : 0u;
        const size_t expectedStrip = validEdges.size() * static_cast<size_t>(segments);
        const uint64_t stripFaces = (bevel.strip_face_count > 0u || bevel.junction_face_count > 0u)
            ? bevel.strip_face_count
            : static_cast<uint64_t>(std::min(createdFaces, expectedStrip));
        const uint64_t junctionFaces = (bevel.strip_face_count > 0u || bevel.junction_face_count > 0u)
            ? bevel.junction_face_count
            : static_cast<uint64_t>(createdFaces - std::min(createdFaces, expectedStrip));
        const uint64_t outAffectedVerts = bevel.affected_vertex_count > 0u
            ? bevel.affected_vertex_count
            : static_cast<uint64_t>(affectedVertices.size());
        const uint64_t outRebuiltFaces = bevel.rebuilt_face_count > 0u
            ? bevel.rebuilt_face_count
            : static_cast<uint64_t>(incidentFaces.size());
        const uint64_t outComponents = std::max<uint64_t>(
            1u, bevel.component_count > 0u ? bevel.component_count : static_cast<uint64_t>(componentCount));
        const uint64_t outClampedComponents = bevel.clamped_component_count;
        const double outRequestedWidth = bevel.requested_width > 0.0 ? bevel.requested_width : params.width;
        const double outAppliedWidth = (bevel.applied_width > 0.0 || params.width == 0.0f)
            ? bevel.applied_width
            : static_cast<double>(params.width);
        const double outMaxAppliedWidth = (bevel.maximum_applied_width > 0.0 || params.width == 0.0f)
            ? bevel.maximum_applied_width
            : outAppliedWidth;
        const bool outWidthClamped = bevel.width_clamped != CLAY_FALSE;

        Json canonical = Json::Object({
            {"meshId", meshId},
            {"edgeIds", JsonUint32Array(validEdges)},
            {"width", params.width},
            {"segments", segments},
            {"profile", params.profile},
            {"renderUpdate", renderUpdate},
        });
        if (hasRemeshPerimeter)
            canonical.Set("remeshPerimeter", remeshPerimeter);

        Json data = Json::Object({
            {"meshId", meshId},
            {"changed", true},
            {"selectedEdges", static_cast<uint64_t>(validEdges.size())},
            {"affectedVertices", outAffectedVerts},
            {"rebuiltFaces", outRebuiltFaces},
            {"stripFaces", stripFaces},
            {"junctionFaces", junctionFaces},
            {"requestedWidth", outRequestedWidth},
            {"appliedWidth", outAppliedWidth},
            {"maximumAppliedWidth", outMaxAppliedWidth},
            {"widthClamped", outWidthClamped},
            {"components", outComponents},
            {"clampedComponents", outClampedComponents},
        });

        std::ostringstream msg;
        msg << "Applied bevel: " << validEdges.size() << " edge"
            << (validEdges.size() == 1u ? "" : "s")
            << ", " << stripFaces << " strip face" << (stripFaces == 1u ? "" : "s")
            << ", " << junctionFaces << " junction face" << (junctionFaces == 1u ? "" : "s") << ".";
        return OkResult(data, canonical, msg.str(), CLAY_SEVERITY_INFO);
    };
    return spec;
}

// ============================================================================
// 2. mesh.bridge
// ============================================================================

CommandSpec BuildBridgeSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.bridge";
    spec.displayName = "Bridge Edges";
    spec.description = "Bridges explicit boundary-edge pairs on one dynamic mesh.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ALLOWED;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    const Json pairSchema = Schema::Object({
        {"edgeA", Schema::DenseEdgePair()},
        {"edgeB", Schema::DenseEdgePair()},
    }, {"edgeA", "edgeB"}, "One ordered pair of boundary edges.", false);

    spec.inputSchemaJson = Schema::Object({
        {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
        {"edgePairs", Schema::Array(pairSchema, "Boundary edge pairs to bridge.", 1u, 1000000u)},
        {"mode", Schema::Enum({"zipper", "patch"}, "Bridge construction mode.")},
        {"expandToConnected", Schema::Boolean(
            "Expand each seed pair along connected compatible boundaries.")},
    }, {"meshId", "edgePairs", "expandToConnected"},
       "One mesh and one or more exact boundary-edge pairs.", false).Dump();

    spec.resultSchemaJson = Schema::MutationEvidence({
        {"createdFaceIndices", Schema::Array(
            Schema::Integer("Created dense face index.", 0.0, Schema::kMaxDenseIndex),
            "Dense faces created by the bridge.", 1u, 1000000u)},
        {"createdFaceCount", Schema::Integer("Created bridge faces.", 1.0, Schema::kMaxCount)},
        {"newFaces", Schema::Array(
            Schema::Integer("Created dense face index.", 0.0, Schema::kMaxDenseIndex),
            "Dense faces created by the bridge.", 0u, 1000000u)},
    }, {"createdFaceIndices", "createdFaceCount"}).Dump();

    spec.sampleInputJson = Json::Object({
        {"meshId", "/World/Body"},
        {"edgePairs", Json::Array({
            Json::Object({
                {"edgeA", Json::Array({1, 2})},
                {"edgeB", Json::Array({8, 9})},
            }),
        })},
        {"expandToConnected", true},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
        {"createdFaceIndices", Json::Array({14, 15})},
        {"createdFaceCount", 2},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        bool expandToConnected = false;
        std::string modeName = "zipper";
        if (!RequireString(args, "meshId", meshId, err) ||
            !RequireBool(args, "expandToConnected", expandToConnected, err) ||
            !OptionalString(args, "mode", modeName, err)) {
            return FailStructured(err);
        }
        if (modeName != "zipper" && modeName != "patch")
            return FailStructured("invalid_argument", "/mode", "Bridge mode must be zipper or patch.");

        const Json* pairsVal = args.Get("edgePairs");
        if (!pairsVal || !pairsVal->IsArray() || pairsVal->AsArray().empty())
            return FailStructured("invalid_argument", "/edgePairs",
                                  "edgePairs must contain at least one boundary-edge pair.");

        struct DensePair {
            uint32_t a0 = 0u, a1 = 0u;
            uint32_t b0 = 0u, b1 = 0u;
        };
        const auto& pairsArr = pairsVal->AsArray();
        std::vector<DensePair> densePairs;
        densePairs.reserve(pairsArr.size());
        for (size_t i = 0; i < pairsArr.size(); ++i) {
            const Json& item = pairsArr[i];
            const std::string itemPath = "/edgePairs/" + std::to_string(i);
            if (!item.IsObject())
                return FailStructured("invalid_argument", itemPath, "Bridge edge pair must be an object.");
            const Json* eA = item.Get("edgeA");
            const Json* eB = item.Get("edgeB");
            if (!eA || !eB)
                return FailStructured("missing_argument", itemPath, "Bridge edge pair requires edgeA and edgeB.");
            DensePair dp;
            if (!ParseDenseEdgeValue(*eA, itemPath + "/edgeA", dp.a0, dp.a1, err) ||
                !ParseDenseEdgeValue(*eB, itemPath + "/edgeB", dp.b0, dp.b1, err)) {
                return FailStructured(err);
            }
            if (MakeEdgeKey(dp.a0, dp.a1) == MakeEdgeKey(dp.b0, dp.b1))
                return CommandOutcome::Fail("Bridge edges must be different.");
            densePairs.push_back(dp);
        }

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
            meshId.c_str(), "Bridge Edges", CLAY_MESH_EDIT_INTENT_TOPOLOGY,
            CLAY_MESH_RENDER_QUEUED_FULL_REBUILD, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        std::vector<ClayMeshEdgePair> stablePairs;
        stablePairs.reserve(densePairs.size());
        for (const DensePair& dp : densePairs) {
            if (dp.a0 >= beforeSnap.denseVertexIds.size() || dp.a1 >= beforeSnap.denseVertexIds.size() ||
                dp.b0 >= beforeSnap.denseVertexIds.size() || dp.b1 >= beforeSnap.denseVertexIds.size()) {
                return CommandOutcome::Fail("Bridge edge pair contains an out-of-range vertex index.");
            }
            uint32_t edgeA = CLAY_INVALID_INDEX;
            uint32_t edgeB = CLAY_INVALID_INDEX;
            if (!SessionFindEdgeBetweenVertices(session,
                                                beforeSnap.denseVertexIds[dp.a0],
                                                beforeSnap.denseVertexIds[dp.a1], edgeA) ||
                !SessionFindEdgeBetweenVertices(session,
                                                beforeSnap.denseVertexIds[dp.b0],
                                                beforeSnap.denseVertexIds[dp.b1], edgeB)) {
                return CommandOutcome::Fail("Bridge edge pair contains an invalid edge.");
            }
            if (session.GetEdgeFaces(edgeA).size() != 1u ||
                session.GetEdgeFaces(edgeB).size() != 1u) {
                return CommandOutcome::Fail("Bridge edges must be boundary edges.");
            }
            stablePairs.push_back({edgeA, edgeB});
        }

        ClayMeshBridgeParams bp{};
        bp.struct_size = sizeof(ClayMeshBridgeParams);
        bp.mode = static_cast<uint32_t>((modeName == "patch") ? CLAY_MESH_BRIDGE_PATCH : CLAY_MESH_BRIDGE_ZIPPER);
        bp.expand_to_connected = expandToConnected ? CLAY_TRUE : CLAY_FALSE;
        bp.edge_pairs = stablePairs.data();
        bp.pair_count = static_cast<uint64_t>(stablePairs.size());

        auto bridgeRes = kernels.Bridge(session, bp);
        if (!bridgeRes)
            return CommandOutcome::Fail(bridgeRes.Message().empty() ? "Bridge failed." : bridgeRes.Message());

        auto patchRes = session.GetLastPatchResult();
        auto commitRes = session.Commit();
        if (!commitRes)
            return CommandOutcome::Fail(commitRes.Message());
        if (commitRes.Value().changed == CLAY_FALSE && bridgeRes.Value().summary.changed == CLAY_FALSE)
            return CommandOutcome::Fail("Bridge had no effect.");

        auto afterRes = meshEdit.ReadMeshTopology(meshId.c_str(), false, ctx);
        std::vector<int> createdFaceIndices;
        if (afterRes) {
            const auto faceMap = BuildDenseFaceMap(afterRes.Value());
            if (patchRes) {
                createdFaceIndices.reserve(patchRes.Value().createdFaceIds.size());
                for (uint32_t fid : patchRes.Value().createdFaceIds) {
                    const auto it = faceMap.find(fid);
                    if (it != faceMap.end())
                        createdFaceIndices.push_back(it->second);
                }
            }
            if (createdFaceIndices.empty()) {
                const size_t beforeFaces = beforeSnap.faceVertexCounts.size();
                const size_t afterFaces = afterRes.Value().faceVertexCounts.size();
                for (size_t f = beforeFaces; f < afterFaces; ++f)
                    createdFaceIndices.push_back(static_cast<int>(f));
            }
        }
        if (createdFaceIndices.empty())
            return CommandOutcome::Fail("Bridge did not create any faces.");

        Json::ArrayType canonicalPairs;
        canonicalPairs.reserve(densePairs.size());
        for (const DensePair& dp : densePairs) {
            const auto [aLo, aHi] = std::minmax(dp.a0, dp.a1);
            const auto [bLo, bHi] = std::minmax(dp.b0, dp.b1);
            canonicalPairs.push_back(Json::Object({
                {"edgeA", Json::Array({aLo, aHi})},
                {"edgeB", Json::Array({bLo, bHi})},
            }));
        }

        Json canonical = Json::Object({
            {"meshId", meshId},
            {"edgePairs", Json(std::move(canonicalPairs))},
            {"mode", modeName},
            {"expandToConnected", expandToConnected},
        });
        Json data = Json::Object({
            {"meshId", meshId},
            {"changed", true},
            {"createdFaceIndices", JsonIntArray(createdFaceIndices)},
            {"createdFaceCount", static_cast<uint64_t>(createdFaceIndices.size())},
            {"newFaces", JsonIntArray(createdFaceIndices)},
        });
        return OkResult(
            data, canonical,
            "Bridge complete (" + std::to_string(createdFaceIndices.size()) + " faces).",
            CLAY_SEVERITY_INFO);
    };
    return spec;
}

// ============================================================================
// 3. mesh.fillHole
// ============================================================================

size_t TraceBoundaryLoopVertexCount(const MeshEditSession& session, uint32_t seedEdgeId) {
    auto ev0 = session.GetEdgeVertices(seedEdgeId);
    if (!ev0)
        return 3u;
    const uint32_t startA = ev0.Value().a;
    const uint32_t startB = ev0.Value().b;
    std::unordered_set<uint32_t> visitedVerts;
    std::unordered_set<uint32_t> visitedEdges;
    visitedVerts.insert(startA);
    visitedVerts.insert(startB);
    visitedEdges.insert(seedEdgeId);

    uint32_t current = startB;
    size_t steps = 0u;
    while (steps < 1000000u) {
        ++steps;
        uint32_t nextEdge = CLAY_INVALID_INDEX;
        uint32_t nextVert = CLAY_INVALID_INDEX;
        for (uint32_t eid : session.GetVertexEdges(current)) {
            if (visitedEdges.contains(eid))
                continue;
            if (session.GetEdgeFaces(eid).size() != 1u)
                continue;
            auto ev = session.GetEdgeVertices(eid);
            if (!ev)
                continue;
            nextEdge = eid;
            nextVert = (ev.Value().a == current) ? ev.Value().b : ev.Value().a;
            break;
        }
        if (nextEdge == CLAY_INVALID_INDEX)
            break;
        visitedEdges.insert(nextEdge);
        if (nextVert == startA)
            break;
        visitedVerts.insert(nextVert);
        current = nextVert;
    }
    return std::max<size_t>(3u, visitedVerts.size());
}

CommandSpec BuildFillHoleSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.fillHole";
    spec.displayName = "Fill Hole";
    spec.description = "Fills one explicitly identified mesh hole using a patch or grid strategy.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ALLOWED;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    spec.inputSchemaJson = Schema::OneOf({
        Schema::Object({
            {"mode", Schema::ConstString("patch")},
            {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
            {"edge", Schema::DenseEdgePair()},
            {"relaxIterations", Schema::Integer("Boundary relaxation iterations.", 0.0, 32.0)},
        }, {"mode", "meshId", "edge", "relaxIterations"},
           "Fill the boundary loop containing one seed edge.", false),
        Schema::Object({
            {"mode", Schema::ConstString("grid")},
            {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
            {"edges", Schema::DenseEdgePairs("Ordered boundary edges defining the grid-fill sides.")},
            {"span", Schema::Integer("Requested grid span.", 0.0, 1000000.0)},
            {"offset", Schema::Integer("Signed side alignment offset.", -1000000.0, 1000000.0)},
            {"followContour", Schema::Boolean("Follow the boundary contour while placing grid vertices.")},
        }, {"mode", "meshId", "edges", "span", "offset", "followContour"},
           "Grid-fill a hole from ordered boundary edges.", false),
    }, "mode selects one exact fill strategy.").Dump();

    const Json createdFacesSchema = Schema::Array(
        Schema::Integer("Created dense face index.", 0.0, Schema::kMaxDenseIndex),
        "Dense faces created by the fill.", 1u, 1000000u);

    spec.resultSchemaJson = Schema::OneOf({
        Schema::Object({
            {"mode", Schema::ConstString("patch")},
            {"meshId", Schema::PrimObjectId("Affected mesh ID.")},
            {"changed", Schema::Boolean("Whether topology changed.")},
            {"boundaryVertexCount", Schema::Integer("Vertices around the filled boundary.", 3.0, Schema::kMaxCount)},
            {"createdFaceIndices", createdFacesSchema},
            {"createdFaceCount", Schema::Integer("Created faces.", 1.0, Schema::kMaxCount)},
        }, {"mode", "meshId", "changed", "boundaryVertexCount", "createdFaceIndices", "createdFaceCount"},
           "Patch-fill evidence.", false),
        Schema::Object({
            {"mode", Schema::ConstString("grid")},
            {"meshId", Schema::PrimObjectId("Affected mesh ID.")},
            {"changed", Schema::Boolean("Whether topology changed.")},
            {"boundaryVertexCount", Schema::Integer("Vertices around the filled boundary.", 3.0, Schema::kMaxCount)},
            {"gridWidthQuads", Schema::Integer("Grid width in quads.", 1.0, Schema::kMaxCount)},
            {"gridHeightQuads", Schema::Integer("Grid height in quads.", 1.0, Schema::kMaxCount)},
            {"createdFaceIndices", createdFacesSchema},
            {"createdFaceCount", Schema::Integer("Created faces.", 1.0, Schema::kMaxCount)},
        }, {"mode", "meshId", "changed", "boundaryVertexCount", "gridWidthQuads", "gridHeightQuads",
            "createdFaceIndices", "createdFaceCount"}, "Grid-fill evidence.", false),
    }, "mode identifies the exact fill result.").Dump();

    spec.sampleInputJson = Json::Object({
        {"mode", "patch"},
        {"meshId", "/World/Body"},
        {"edge", Json::Array({4, 5})},
        {"relaxIterations", 2},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"mode", "patch"},
        {"meshId", "/World/Body"},
        {"changed", true},
        {"boundaryVertexCount", 4},
        {"createdFaceIndices", Json::Array({12, 13})},
        {"createdFaceCount", 2},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        std::string mode;
        if (!RequireString(args, "meshId", meshId, err) ||
            !RequireString(args, "mode", mode, err)) {
            return FailStructured(err);
        }
        if (mode != "patch" && mode != "grid")
            return FailStructured("invalid_argument", "/mode", "Fill mode must be 'patch' or 'grid'.");

        std::vector<std::pair<uint32_t, uint32_t>> selectedDenseEdges;
        int relaxIterations = 0;
        int span = 0;
        int offset = 0;
        bool followContour = true;

        if (mode == "patch") {
            const Json* edgeVal = args.Get("edge");
            if (!edgeVal)
                return FailStructured("missing_argument", "/edge", "edge must identify one dense boundary edge.");
            uint32_t a = 0u, b = 0u;
            if (!ParseDenseEdgeValue(*edgeVal, "/edge", a, b, err))
                return FailStructured(err);
            selectedDenseEdges.emplace_back(a, b);
            if (!OptionalInt(args, "relaxIterations", relaxIterations, err))
                return FailStructured(err);
            relaxIterations = std::clamp(relaxIterations, 0, 32);
        } else {
            const Json* edgesVal = args.Get("edges");
            if (!edgesVal)
                return FailStructured("missing_argument", "/edges",
                                      "edges must contain at least one dense boundary edge.");
            if (!ParseDenseEdgeArray(*edgesVal, "/edges", selectedDenseEdges, false, err))
                return FailStructured(err);
            if (!OptionalInt(args, "span", span, err) ||
                !OptionalInt(args, "offset", offset, err) ||
                !OptionalBool(args, "followContour", followContour, err)) {
                return FailStructured(err);
            }
            span = std::max(0, span);
        }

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
            meshId.c_str(), "Fill Hole", CLAY_MESH_EDIT_INTENT_TOPOLOGY,
            CLAY_MESH_RENDER_FULL_REBUILD, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        std::unordered_set<uint64_t> lockedDenseKeys;
        if (auto lockedRes = session.GetLockedEdges()) {
            for (const auto& pair : lockedRes.Value().denseVertexPairs)
                lockedDenseKeys.insert(MakeEdgeKey(pair.a, pair.b));
        }

        std::vector<uint32_t> boundaryEdgeIds;
        boundaryEdgeIds.reserve(selectedDenseEdges.size());
        for (const auto& [v1, v2] : selectedDenseEdges) {
            if (lockedDenseKeys.contains(MakeEdgeKey(v1, v2))) {
                if (mode == "grid")
                    return CommandOutcome::Fail("Grid fill selected edge is locked");
                continue;
            }
            if (v1 >= beforeSnap.denseVertexIds.size() || v2 >= beforeSnap.denseVertexIds.size())
                return CommandOutcome::Fail("Invalid edge index");
            uint32_t edgeId = CLAY_INVALID_INDEX;
            if (!SessionFindEdgeBetweenVertices(session,
                                                beforeSnap.denseVertexIds[v1],
                                                beforeSnap.denseVertexIds[v2], edgeId)) {
                continue;
            }
            if (session.GetEdgeFaces(edgeId).size() == 1u)
                boundaryEdgeIds.push_back(edgeId);
        }
        if (boundaryEdgeIds.empty())
            return CommandOutcome::Fail("No boundary edges selected to fill");

        const size_t boundaryVertexCount = TraceBoundaryLoopVertexCount(session, boundaryEdgeIds.front());

        Result<ClayMeshKernelResult> fillRes =
            Result<ClayMeshKernelResult>::Fail(CLAY_ERR_UNKNOWN, "Fill hole failed");
        if (mode == "grid") {
            ClayMeshGridFillParams gp{};
            gp.struct_size = sizeof(ClayMeshGridFillParams);
            gp.span = span;
            gp.offset = offset;
            gp.follow_contour = followContour ? CLAY_TRUE : CLAY_FALSE;
            gp.seed_edge_ids = boundaryEdgeIds.data();
            gp.seed_edge_count = static_cast<uint64_t>(boundaryEdgeIds.size());
            fillRes = kernels.GridFill(session, gp);
        } else {
            ClayMeshFillHoleParams fp{};
            fp.struct_size = sizeof(ClayMeshFillHoleParams);
            fp.seed_edge_id = boundaryEdgeIds.front();
            fp.relax_iterations = relaxIterations;
            fillRes = kernels.FillHole(session, fp);
        }
        if (!fillRes) {
            return CommandOutcome::Fail(fillRes.Message().empty()
                                            ? (mode == "grid" ? "Grid fill failed" : "Fill hole failed")
                                            : fillRes.Message());
        }

        auto patchRes = session.GetLastPatchResult();
        auto commitRes = session.Commit();
        if (!commitRes)
            return CommandOutcome::Fail(commitRes.Message());
        if (commitRes.Value().changed == CLAY_FALSE && fillRes.Value().summary.changed == CLAY_FALSE)
            return CommandOutcome::Fail("Fill hole had no effect");

        auto afterRes = meshEdit.ReadMeshTopology(meshId.c_str(), false, ctx);
        std::vector<int> createdFaceIndices;
        if (afterRes) {
            const auto faceMap = BuildDenseFaceMap(afterRes.Value());
            if (patchRes) {
                createdFaceIndices.reserve(patchRes.Value().createdFaceIds.size());
                for (uint32_t fid : patchRes.Value().createdFaceIds) {
                    const auto it = faceMap.find(fid);
                    if (it != faceMap.end())
                        createdFaceIndices.push_back(it->second);
                }
            }
            if (createdFaceIndices.empty()) {
                for (size_t f = beforeSnap.faceVertexCounts.size(); f < afterRes.Value().faceVertexCounts.size(); ++f)
                    createdFaceIndices.push_back(static_cast<int>(f));
            }
        }

        int gridWidthQuads = 1;
        int gridHeightQuads = 1;
        if (mode == "grid") {
            const int totalQuads = std::max(1, static_cast<int>(createdFaceIndices.size()));
            const int halfPerim = static_cast<int>(boundaryVertexCount / 2u);
            if (span > 0 && halfPerim > span && span * (halfPerim - span) == totalQuads) {
                gridWidthQuads = span;
                gridHeightQuads = halfPerim - span;
            } else {
                bool solved = false;
                for (int w = 1; w < halfPerim; ++w) {
                    const int h = halfPerim - w;
                    if (w * h == totalQuads) {
                        gridWidthQuads = w;
                        gridHeightQuads = h;
                        solved = true;
                        break;
                    }
                }
                if (!solved) {
                    gridWidthQuads = std::max(1, span > 0 ? span : 1);
                    gridHeightQuads = std::max(1, totalQuads / gridWidthQuads);
                }
            }
        }

        Json canonical = Json::Object({
            {"meshId", meshId},
            {"mode", mode},
        });
        if (mode == "grid") {
            Json::ArrayType canonEdges;
            canonEdges.reserve(selectedDenseEdges.size());
            for (const auto& [a, b] : selectedDenseEdges) {
                const auto [lo, hi] = std::minmax(a, b);
                canonEdges.push_back(Json::Array({lo, hi}));
            }
            canonical.Set("edges", Json(std::move(canonEdges)));
            canonical.Set("span", span);
            canonical.Set("offset", offset);
            canonical.Set("followContour", followContour);
        } else {
            const auto [lo, hi] = std::minmax(selectedDenseEdges.front().first,
                                              selectedDenseEdges.front().second);
            canonical.Set("edge", Json::Array({lo, hi}));
            canonical.Set("relaxIterations", relaxIterations);
        }

        Json data = Json::Object({
            {"mode", mode},
            {"meshId", meshId},
            {"changed", true},
            {"boundaryVertexCount", static_cast<uint64_t>(boundaryVertexCount)},
            {"createdFaceIndices", JsonIntArray(createdFaceIndices)},
            {"createdFaceCount", static_cast<uint64_t>(createdFaceIndices.size())},
        });
        std::ostringstream ss;
        if (mode == "grid") {
            data.Set("gridWidthQuads", gridWidthQuads);
            data.Set("gridHeightQuads", gridHeightQuads);
            ss << "Grid filled hole (" << gridWidthQuads << " x " << gridHeightQuads << " quads)";
        } else {
            ss << "Filled hole (" << boundaryVertexCount << " boundary vertices)";
        }
        return OkResult(data, canonical, ss.str(), CLAY_SEVERITY_INFO);
    };
    return spec;
}

// ============================================================================
// 4. mesh.createPoly
// ============================================================================

Vec3 ComputeNewellNormal(std::span<const Vec3> points) {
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

CommandSpec BuildCreatePolySpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.createPoly";
    spec.displayName = "Create Poly";
    spec.description =
        "Creates a named world-space n-gon object or appends one exact local-space face to a mesh.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ARGUMENT_DEPENDENT;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    spec.resolveIsolation = [](ClayCommandContext* /*ctx*/,
                               std::string_view argsJson,
                               ClayCommandIsolationSink& sink) -> Result<void> {
        Json obj;
        bool createObject = false;
        if (Json::Parse(argsJson, obj) && obj.IsObject())
            createObject = obj.String("mode") == "createObject";
        if (sink.set_policy) {
            sink.set_policy(sink.handle,
                            createObject ? CLAY_COMMAND_ISOLATION_REQUIRES_EXIT_ISOLATION
                                         : CLAY_COMMAND_ISOLATION_ALLOWED);
        }
        return Result<void>::Success();
    };

    const Json vec3 = Schema::Vec3("Three finite coordinate components.");
    const Json worldPoint = Schema::Object({
        {"kind", Schema::ConstString("world")},
        {"worldPos", vec3},
    }, {"kind", "worldPos"}, "One world-space polygon point.", false);
    const Json targetPoint = Schema::OneOf({
        Schema::Object({
            {"kind", Schema::ConstString("existing")},
            {"vertexId", Schema::Integer("Stable existing vertex ID.", 0.0, Schema::kMaxStableId)},
        }, {"kind", "vertexId"}, "Reuse one existing mesh vertex.", false),
        Schema::Object({
            {"kind", Schema::ConstString("newLocal")},
            {"localPos", vec3},
        }, {"kind", "localPos"}, "Create one local-space mesh vertex.", false),
    }, "kind selects an existing or new-local corner.");

    spec.inputSchemaJson = Schema::OneOf({
        Schema::Object({
            {"mode", Schema::ConstString("createObject")},
            {"name", Schema::String("Created object name.", 1, 256)},
            {"points", Schema::Array(worldPoint, "Ordered world-space corners.", 3u, 1048576u)},
            {"expectedNormal", vec3},
        }, {"mode", "name", "points", "expectedNormal"},
           "Create one named world-space polygon object.", false),
        Schema::Object({
            {"mode", Schema::ConstString("appendToMesh")},
            {"meshId", Schema::PrimObjectId("Target dynamic mesh ID.")},
            {"points", Schema::Array(targetPoint, "Ordered exact mesh-local corners.", 3u, 1048576u)},
            {"expectedNormal", vec3},
            {"renderUpdate", Schema::Enum({"full", "queued"}, "Render rebuild policy.")},
        }, {"mode", "meshId", "points", "expectedNormal", "renderUpdate"},
           "Append one face to an explicit dynamic mesh.", false),
    }, "mode selects object creation or mesh append.").Dump();

    spec.resultSchemaJson = Schema::OneOf({
        Schema::Object({
            {"mode", Schema::ConstString("createObject")},
            {"id", Schema::PrimObjectId("Created polygon object ID.")},
            {"name", Schema::String("Created object name.", 1, 256)},
            {"vertexCount", Schema::Integer("Created vertices.", 3.0, Schema::kMaxCount)},
            {"faceCount", Schema::Integer("Created faces.", 1.0, 1.0)},
            {"changed", Schema::Boolean("Whether the object was created.")},
        }, {"mode", "id", "name", "vertexCount", "faceCount", "changed"},
           "Created-object evidence.", false),
        Schema::Object({
            {"mode", Schema::ConstString("appendToMesh")},
            {"meshId", Schema::PrimObjectId("Updated target mesh ID.")},
            {"createdVertexIds", Schema::Array(
                Schema::Integer("Created stable vertex ID.", 0.0, Schema::kMaxStableId),
                "Stable IDs for newly created corners.", 0u, 1048576u)},
            {"createdFaceIds", Schema::Array(
                Schema::Integer("Created stable face ID.", 0.0, Schema::kMaxStableId),
                "The created face ID.", 1u, 1u)},
            {"changed", Schema::Boolean("Whether the face was appended.")},
        }, {"mode", "meshId", "createdVertexIds", "createdFaceIds", "changed"},
           "Updated-mesh evidence.", false),
    }, "mode identifies the exact result record.").Dump();

    spec.sampleInputJson = Json::Object({
        {"mode", "createObject"},
        {"name", "HeroPoly"},
        {"points", Json::Array({
            Json::Object({{"kind", "world"}, {"worldPos", Vec3{0, 0, 0}}}),
            Json::Object({{"kind", "world"}, {"worldPos", Vec3{1, 0, 0}}}),
            Json::Object({{"kind", "world"}, {"worldPos", Vec3{0, 1, 0}}}),
        })},
        {"expectedNormal", Vec3{0, 0, 1}},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"mode", "createObject"},
        {"id", "/World/HeroPoly"},
        {"name", "HeroPoly"},
        {"vertexCount", 3},
        {"faceCount", 1},
        {"changed", true},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string mode;
        if (!RequireString(args, "mode", mode, err))
            return FailStructured(err);
        if (mode != "createObject" && mode != "appendToMesh")
            return FailStructured("invalid_argument", "/mode", "mode must be createObject or appendToMesh.");

        Vec3 rawExpectedNormal{};
        if (!OptionalVec3(args, "expectedNormal", rawExpectedNormal, err))
            return FailStructured(err);
        std::optional<Vec3> expectedNormal;
        if (rawExpectedNormal.Length() > 1.0e-6f)
            expectedNormal = rawExpectedNormal.Normalized();

        const Json* pointsVal = args.Get("points");
        if (!pointsVal || !pointsVal->IsArray() || pointsVal->AsArray().size() < 3u)
            return FailStructured("invalid_argument", "/points", "Need at least three points to create a poly.");
        const auto& pointsArr = pointsVal->AsArray();

        const MeshEdit meshEdit(host);
        const MeshKernels kernels(host);
        const Scene scene(host);

        if (mode == "createObject") {
            std::string name;
            if (!RequireString(args, "name", name, err))
                return FailStructured(err);

            std::vector<Vec3> worldPositions;
            worldPositions.reserve(pointsArr.size());
            for (size_t i = 0; i < pointsArr.size(); ++i) {
                const Json& pt = pointsArr[i];
                const std::string pPath = "/points/" + std::to_string(i);
                std::string kind;
                if (!pt.IsObject() || !RequireString(pt, "kind", kind, err) || kind != "world")
                    return FailStructured("invalid_argument", pPath,
                                          "Create-object polygon points must be exact world points.");
                Vec3 wp;
                if (!RequireVec3(pt, "worldPos", wp, err))
                    return FailStructured(err);
                worldPositions.push_back(wp);
            }

            if (expectedNormal) {
                const Vec3 n = ComputeNewellNormal(worldPositions);
                if (n.Length() > 1.0e-6f && n.Dot(*expectedNormal) < 0.0f)
                    std::reverse(worldPositions.begin(), worldPositions.end());
            }

            SurfaceMesh surfMesh;
            surfMesh.positions = worldPositions;
            surfMesh.faceVertexCounts = {static_cast<uint32_t>(worldPositions.size())};
            surfMesh.faceVertexIndices.reserve(worldPositions.size());
            for (size_t i = 0; i < worldPositions.size(); ++i)
                surfMesh.faceVertexIndices.push_back(static_cast<uint32_t>(i));

            auto createRes = kernels.CreateMeshFromTopology(ctx, name.c_str(), nullptr, surfMesh);
            if (!createRes || createRes.Value().empty()) {
                return CommandOutcome::Fail(createRes.Message().empty()
                                                ? "Failed to create poly object."
                                                : createRes.Message());
            }
            const std::string& createdId = createRes.Value();

            const Selection sel(host);
            if (sel) {
                (void)sel.SetMode(CLAY_SELECT_OBJECT, nullptr, ctx);
                const char* pathPtr = createdId.c_str();
                (void)sel.SetSelectedObjects(std::span<const char* const>(&pathPtr, 1u),
                                             CLAY_SEL_OP_REPLACE, createdId.c_str(), ctx);
            }

            Json::ArrayType canonPts;
            canonPts.reserve(worldPositions.size());
            for (Vec3 wp : worldPositions) {
                canonPts.push_back(Json::Object({
                    {"kind", "world"},
                    {"worldPos", wp},
                }));
            }
            Json canonical = Json::Object({
                {"mode", "createObject"},
                {"name", name},
                {"points", Json(std::move(canonPts))},
                {"expectedNormal", expectedNormal.value_or(Vec3{})},
            });
            Json data = Json::Object({
                {"mode", "createObject"},
                {"id", createdId},
                {"name", name},
                {"vertexCount", static_cast<uint64_t>(worldPositions.size())},
                {"faceCount", 1},
                {"changed", true},
            });
            return OkResult(data, canonical, "Poly created.", CLAY_SEVERITY_INFO);
        }

        // mode == "appendToMesh"
        std::string meshId;
        std::string renderUpdate = "full";
        if (!RequireString(args, "meshId", meshId, err) ||
            !OptionalString(args, "renderUpdate", renderUpdate, err)) {
            return FailStructured(err);
        }
        if (renderUpdate != "full" && renderUpdate != "queued")
            return FailStructured("invalid_argument", "/renderUpdate", "renderUpdate must be 'full' or 'queued'.");

        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        Mat4 worldTransform = Mat4::Identity();
        if (scene.Available()) {
            if (auto wm = scene.GetWorldMatrix(ctx, meshId.c_str(), true))
                worldTransform = wm.Value();
        }

        const ClayMeshRenderUpdateMode renderMode =
            (renderUpdate == "queued") ? CLAY_MESH_RENDER_QUEUED_FULL_REBUILD : CLAY_MESH_RENDER_FULL_REBUILD;
        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Create Poly", CLAY_MESH_EDIT_INTENT_TOPOLOGY, renderMode, ctx);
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
            return CommandOutcome::Fail("Failed to create mesh patch builder.");

        std::vector<ClayMeshVertexRef> refs;
        std::vector<std::optional<uint32_t>> cornerExistingIds;
        std::vector<Vec3> localPositions;
        refs.reserve(pointsArr.size());
        cornerExistingIds.reserve(pointsArr.size());
        localPositions.reserve(pointsArr.size());

        for (size_t i = 0; i < pointsArr.size(); ++i) {
            const Json& pt = pointsArr[i];
            const std::string pPath = "/points/" + std::to_string(i);
            std::string kind;
            if (!pt.IsObject() || !RequireString(pt, "kind", kind, err))
                return FailStructured("invalid_argument", pPath, "Polygon point must be an object with kind.");

            if (kind == "existing") {
                const Json* vidVal = pt.Get("vertexId");
                if (!vidVal) {
                    return FailStructured("missing_argument", pPath + "/vertexId",
                                          "Existing polygon point is missing vertexId.");
                }
                uint32_t vid = CLAY_INVALID_INDEX;
                if (!ParseUint32Value(*vidVal, pPath + "/vertexId", vid, err))
                    return FailStructured(err);
                if (!session.IsAlive(CLAY_MESH_ELEM_VERTEX, vid))
                    return CommandOutcome::Fail("Polygon point contains a stale vertexId.");
                const auto pIt = posById.find(vid);
                localPositions.push_back(pIt != posById.end() ? pIt->second : Vec3{});
                refs.push_back(ClayMeshVertexRef{CLAY_FALSE, {0u, 0u, 0u}, vid});
                cornerExistingIds.push_back(vid);
            } else if (kind == "newLocal") {
                Vec3 lp{};
                if (!RequireVec3(pt, "localPos", lp, err))
                    return FailStructured(err);
                const uint32_t createdRef = patch.AddVertex(lp);
                if (createdRef == CLAY_INVALID_INDEX)
                    return CommandOutcome::Fail("Failed to add vertex to patch.");
                localPositions.push_back(lp);
                refs.push_back(ClayMeshVertexRef{CLAY_TRUE, {0u, 0u, 0u}, createdRef});
                cornerExistingIds.push_back(std::nullopt);
            } else {
                return FailStructured("invalid_argument", pPath + "/kind",
                                      "Polygon point kind is invalid for appendToMesh.");
            }
        }

        for (size_t i = 0; i < refs.size(); ++i) {
            for (size_t j = i + 1u; j < refs.size(); ++j) {
                if (refs[i].is_created == refs[j].is_created && refs[i].id == refs[j].id)
                    return CommandOutcome::Fail("Poly points collapse to duplicate vertices.");
            }
        }

        if (expectedNormal) {
            const Vec3 localNormal = ComputeNewellNormal(localPositions);
            if (localNormal.Length() > 1.0e-6f) {
                const Vec3 worldNormal = worldTransform.TransformVector(localNormal).Normalized();
                if (worldNormal.Dot(*expectedNormal) < 0.0f) {
                    std::reverse(localPositions.begin(), localPositions.end());
                    std::reverse(refs.begin(), refs.end());
                    std::reverse(cornerExistingIds.begin(), cornerExistingIds.end());
                }
            }
        }

        uint32_t sourceFaceId = CLAY_INVALID_INDEX;
        for (const auto& existingId : cornerExistingIds) {
            if (!existingId) continue;
            const auto adjFaces = session.GetVertexFaces(*existingId);
            if (!adjFaces.empty()) {
                sourceFaceId = adjFaces.front();
                break;
            }
        }
        if (!patch.CreateFace(refs, sourceFaceId))
            return CommandOutcome::Fail("Failed to add face to patch.");

        auto applyRes = session.ApplyPatch(patch);
        if (!applyRes)
            return CommandOutcome::Fail(applyRes.Message().empty() ? "Create poly failed." : applyRes.Message());

        auto patchRes = session.GetLastPatchResult();
        auto commitRes = session.Commit();
        if (!commitRes)
            return CommandOutcome::Fail(commitRes.Message());
        if (commitRes.Value().changed == CLAY_FALSE && applyRes.Value().changed == CLAY_FALSE)
            return CommandOutcome::Fail("Create poly had no effect.");

        Json::ArrayType canonPts;
        canonPts.reserve(localPositions.size());
        for (size_t i = 0; i < localPositions.size(); ++i) {
            if (cornerExistingIds[i]) {
                canonPts.push_back(Json::Object({
                    {"kind", "existing"},
                    {"vertexId", *cornerExistingIds[i]},
                }));
            } else {
                canonPts.push_back(Json::Object({
                    {"kind", "newLocal"},
                    {"localPos", localPositions[i]},
                }));
            }
        }

        Json canonical = Json::Object({
            {"mode", "appendToMesh"},
            {"meshId", meshId},
            {"points", Json(std::move(canonPts))},
            {"expectedNormal", expectedNormal.value_or(Vec3{})},
            {"renderUpdate", renderUpdate},
        });
        Json data = Json::Object({
            {"mode", "appendToMesh"},
            {"meshId", meshId},
            {"createdVertexIds", patchRes ? JsonUint32Array(patchRes.Value().createdVertexIds) : Json::Array()},
            {"createdFaceIds", patchRes ? JsonUint32Array(patchRes.Value().createdFaceIds) : Json::Array()},
            {"changed", true},
        });
        return OkResult(data, canonical, "Poly added to target mesh.", CLAY_SEVERITY_INFO);
    };
    return spec;
}

} // namespace

bool RegisterBevelBridgeFillPolyCommands(const HostContext& host,
                                         clay::ext::CommandRegistry& registry,
                                         std::string& outError) {
    return RegisterCommandSpec(host, registry, BuildBevelSpec(host), outError) &&
           RegisterCommandSpec(host, registry, BuildBridgeSpec(host), outError) &&
           RegisterCommandSpec(host, registry, BuildFillHoleSpec(host), outError) &&
           RegisterCommandSpec(host, registry, BuildCreatePolySpec(host), outError);
}

} // namespace clay::mesh_modeling
