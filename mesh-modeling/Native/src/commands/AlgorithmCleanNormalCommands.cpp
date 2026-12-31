#include "commands/ModelingCommands.h"
#include "commands/ModelingCommandHelpers.h"

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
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
using clay::ext::Result;

Json WholeOrFacesInputSchema(std::string allDescription,
                             std::string facesDescription) {
    return Schema::OneOf({
        Schema::Object({
            {"scope", Schema::ConstString("all")},
            {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
        }, {"scope", "meshId"}, std::move(allDescription), false),
        Schema::Object({
            {"scope", Schema::ConstString("faces")},
            {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
            {"faceIds", Schema::StableIds("Explicit stable face IDs.", 1u, 1000000u)},
        }, {"scope", "meshId", "faceIds"}, std::move(facesDescription), false),
    }, "The scope discriminator selects the complete mesh or explicit stable faces.");
}

Json NormalFaceInputSchema() {
    Json allFaces = Schema::Object({
        {"scope", Schema::ConstString("all")},
        {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
    }, {"scope", "meshId"}, "Edit every face on one mesh.", false);
    Json selectedFaces = Schema::Object({
        {"scope", Schema::ConstString("faces")},
        {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
        {"faceIds", Schema::StableIds("Stable face IDs to edit.", 1u, 1000000u)},
    }, {"scope", "meshId", "faceIds"},
       "Edit an explicit non-empty set of stable face IDs.", false);
    Json selectedEdges = Schema::Object({
        {"scope", Schema::ConstString("edges")},
        {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
        {"edgeIds", Schema::StableIds("Stable edge IDs whose incident faces will be edited.", 1u, 1000000u)},
    }, {"scope", "meshId", "edgeIds"},
       "Edit faces incident to an explicit non-empty set of stable edge IDs.", false);
    Json selectedVertices = Schema::Object({
        {"scope", Schema::ConstString("vertices")},
        {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
        {"vertexIds", Schema::StableIds("Stable vertex IDs whose incident faces will be edited.", 1u, 1000000u)},
    }, {"scope", "meshId", "vertexIds"},
       "Edit faces incident to an explicit non-empty set of stable vertex IDs.", false);
    return Schema::OneOf(
        {std::move(allFaces), std::move(selectedFaces), std::move(selectedEdges), std::move(selectedVertices)},
        "The scope discriminator selects all faces or converts explicit stable component IDs to incident faces.");
}

Json NormalMutationResultSchema() {
    return Schema::Object({
        {"meshId", Schema::PrimObjectId("Affected mesh ID.")},
        {"changed", Schema::Boolean("Whether authored mesh data changed.")},
    }, {"meshId", "changed"}, "Normal edit result evidence.", false);
}

bool ParseScopeAndFacesArg(const Json& args,
                           std::string& outMeshId,
                           bool& outAllFaces,
                           std::vector<uint32_t>& outFaceIds,
                           StructuredError& outError) {
    outFaceIds.clear();
    std::string scope;
    if (!RequireString(args, "scope", scope, outError) ||
        !RequireString(args, "meshId", outMeshId, outError)) {
        return false;
    }
    if (scope == "all") {
        outAllFaces = true;
        return true;
    }
    if (scope == "faces") {
        outAllFaces = false;
        return RequireUint32Array(args, "faceIds", outFaceIds, false, false, outError);
    }
    outError = {"invalid_argument", "/scope", "scope must be 'all' or 'faces'."};
    return false;
}

std::vector<uint32_t> DeduplicateSorted(std::vector<uint32_t> values) {
    std::sort(values.begin(), values.end());
    values.erase(std::unique(values.begin(), values.end()), values.end());
    return values;
}

// ============================================================================
// 1. mesh.clean
// ============================================================================

CommandSpec BuildCleanSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.clean";
    spec.displayName = "Clean Mesh";
    spec.description = "Remove selected degenerate mesh elements without welding vertices.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_REQUIRES_WHOLE_MESH;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    spec.inputSchemaJson = Schema::Object({
        {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
        {"removeZeroAreaFaces", Schema::Boolean("Delete faces below the scale-aware area tolerance.")},
        {"removeDuplicateFaces", Schema::Boolean("Delete safe duplicate faces.")},
        {"removeIsolatedVertices", Schema::Boolean("Delete vertices unreferenced after face cleanup.")},
        {"removeFloatingVertices", Schema::Boolean(
            "Dissolve vertices along interior edges shared by the same two faces, preserving both faces.")},
    }, {"meshId", "removeZeroAreaFaces", "removeDuplicateFaces", "removeIsolatedVertices"},
       "Explicit cleanup operations for one dynamic mesh.", false).Dump();

    spec.resultSchemaJson = Schema::MutationEvidence({
        {"removedFaceCount", Schema::Integer("Faces removed.", 0.0, Schema::kMaxCount)},
        {"removedVertexCount", Schema::Integer("Vertices removed.", 0.0, Schema::kMaxCount)},
        {"skippedLockedFaceCount", Schema::Integer("Candidates touching locked edges.", 0.0, Schema::kMaxCount)},
    }, {"removedFaceCount", "removedVertexCount", "skippedLockedFaceCount"}).Dump();

    spec.sampleInputJson = Json::Object({
        {"meshId", "/World/Body"},
        {"removeZeroAreaFaces", true},
        {"removeDuplicateFaces", false},
        {"removeIsolatedVertices", true},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
        {"removedFaceCount", 1},
        {"removedVertexCount", 1},
        {"skippedLockedFaceCount", 0},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        bool removeZero = false;
        bool removeDuplicates = false;
        bool removeIsolated = false;
        bool removeFloating = false;
        if (!RequireString(args, "meshId", meshId, err) ||
            !RequireBool(args, "removeZeroAreaFaces", removeZero, err) ||
            !RequireBool(args, "removeDuplicateFaces", removeDuplicates, err) ||
            !RequireBool(args, "removeIsolatedVertices", removeIsolated, err) ||
            !OptionalBool(args, "removeFloatingVertices", removeFloating, err)) {
            return FailStructured(err);
        }
        if (!removeZero && !removeDuplicates && !removeIsolated && !removeFloating)
            return CommandOutcome::Fail("Select at least one cleanup operation.");

        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        const MeshEdit meshEdit(host);
        const MeshKernels kernels(host);
        if (!kernels)
            return CommandOutcome::Fail("Host does not provide clay.mesh_kernels.");

        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Clean Mesh",
            CLAY_MESH_EDIT_INTENT_TOPOLOGY,
            CLAY_MESH_RENDER_QUEUED_FULL_REBUILD, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        ClayMeshCleanParams params{};
        params.struct_size = sizeof(ClayMeshCleanParams);
        params.remove_zero_area = removeZero ? CLAY_TRUE : CLAY_FALSE;
        params.remove_duplicates = removeDuplicates ? CLAY_TRUE : CLAY_FALSE;
        params.remove_isolated = removeIsolated ? CLAY_TRUE : CLAY_FALSE;
        params.remove_floating = removeFloating ? CLAY_TRUE : CLAY_FALSE;

        auto cleanRes = kernels.CleanMesh(session, params);
        if (!cleanRes)
            return CommandOutcome::Fail(cleanRes.Message().empty() ? "Mesh cleanup failed." : cleanRes.Message());

        const ClayMeshKernelResult& kRes = cleanRes.Value();
        const bool changed = (kRes.changed != CLAY_FALSE);
        if (changed) {
            auto commitRes = session.Commit();
            if (!commitRes)
                return CommandOutcome::Fail(commitRes.Message().empty() ? "Mesh cleanup commit failed." : commitRes.Message());
        } else {
            session.Cancel();
        }

        Json canonical = Json::Object({
            {"meshId", meshId},
            {"removeZeroAreaFaces", removeZero},
            {"removeDuplicateFaces", removeDuplicates},
            {"removeIsolatedVertices", removeIsolated},
            {"removeFloatingVertices", removeFloating},
        });
        Json data = Json::Object({
            {"meshId", meshId},
            {"changed", changed},
            {"removedFaceCount", kRes.removed_face_count},
            {"removedVertexCount", kRes.removed_vertex_count},
            {"skippedLockedFaceCount", kRes.skipped_locked_face_count},
        });
        return OkResult(data, canonical, "Cleaned mesh");
    };

    return spec;
}

// ============================================================================
// 2. mesh.retessellate
// ============================================================================

CommandSpec BuildRetessellateSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.retessellate";
    spec.displayName = "Retessellate";
    spec.description =
        "Adaptively retessellates planar and curved surfaces, preserving holes, creases, authored seams "
        "and exact selection boundary vertices and edges.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ARGUMENT_DEPENDENT;
    spec.resolveIsolation = &ResolveScopeIsolation;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    const auto branch = [](bool all) {
        Json::ObjectType props{
            {"scope", Schema::ConstString(all ? "all" : "faces")},
            {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
            {"triangleRatio", Schema::Number(
                "Soft triangle target relative to selected input triangles; defaults to 1 (100%). "
                "Values above one add detail. Overridden by maxEdgeLength.",
                0.01, 100.0)},
            {"maxEdgeLength", Schema::Number(
                "Maximum target edge length in mesh-local units; zero uses the triangle budget.", 0.0)},
            {"surfaceTolerance", Schema::Number(
                "Maximum surface deviation in mesh-local units; zero (default) "
                "chooses a density-relative surface error (0.01% of bounds when maxEdgeLength is explicit).",
                0.0)},
            {"creaseAngle", Schema::Number(
                "Hard crease threshold in degrees; defaults to 30. Use 180 to disable geometric crease detection.",
                0.0, 180.0)},
            {"gradation", Schema::Number(
                "Target edge-size growth per unit distance; defaults to 0.35.", 0.05, 1.0)},
            {"maxNewVertices", Schema::Integer("Maximum new vertices; defaults to 100000.", 1.0, 1000000.0)},
        };
        std::vector<std::string> req{"scope", "meshId"};
        if (!all) {
            props.emplace("faceIds", Schema::StableIds("Explicit stable face IDs.", 1u, 1000000u));
            req.push_back("faceIds");
        }
        return Schema::Object(
            std::move(props), std::move(req),
            all ? "Adaptively retessellate the complete surface."
                : "Retessellate explicit stable faces with fixed boundaries.",
            false);
    };

    spec.inputSchemaJson = Schema::OneOf(
        {branch(true), branch(false)}, "Explicit all-or-faces retessellation scope.").Dump();

    spec.resultSchemaJson = Schema::MutationEvidence({
        {"inputTriangleCount", Schema::Integer("Selected input triangulated count.", 0.0, Schema::kMaxCount)},
        {"targetTriangleCount", Schema::Integer("Soft triangle budget; zero with explicit maxEdgeLength.", 0.0, Schema::kMaxCount)},
        {"regionCount", Schema::Integer("Rebuilt planar and curved patches.", 0.0, Schema::kMaxCount)},
        {"triangleCount", Schema::Integer("Generated triangles.", 0.0, Schema::kMaxCount)},
        {"supportedRegionCount", Schema::Integer("Regions rebuilt with additional geometric surface supports.", 0.0, Schema::kMaxCount)},
        {"effectiveSurfaceTolerance", Schema::Number("Resolved maximum surface deviation in mesh-local units.", 0.0)},
        {"skippedFaceCount", Schema::Integer("Zero on success; unsupported geometry rejects the complete edit.", 0.0, Schema::kMaxCount)},
    }, {"inputTriangleCount", "targetTriangleCount", "regionCount", "triangleCount",
        "skippedFaceCount", "supportedRegionCount", "effectiveSurfaceTolerance"}).Dump();

    spec.sampleInputJson = Json::Object({
        {"scope", "all"},
        {"meshId", "/World/Body"},
        {"triangleRatio", 1.0},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
        {"inputTriangleCount", 120},
        {"targetTriangleCount", 120},
        {"regionCount", 6},
        {"triangleCount", 120},
        {"skippedFaceCount", 0},
        {"supportedRegionCount", 0},
        {"effectiveSurfaceTolerance", 0.001},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        bool allFaces = false;
        std::vector<uint32_t> rawFaceIds;
        if (!ParseScopeAndFacesArg(args, meshId, allFaces, rawFaceIds, err))
            return FailStructured(err);

        double triangleRatio = 1.0;
        double maxEdgeLength = 0.0;
        double surfaceTolerance = 0.0;
        double creaseAngle = 30.0;
        double gradation = 0.35;
        int maxNewVertices = 100000;
        const bool hasTriangleRatio = args.Get("triangleRatio") && !args.Get("triangleRatio")->IsNull();
        const bool hasMaxEdgeLength = args.Get("maxEdgeLength") && !args.Get("maxEdgeLength")->IsNull();
        const bool hasSurfaceTol = args.Get("surfaceTolerance") && !args.Get("surfaceTolerance")->IsNull();
        const bool hasCreaseAngle = args.Get("creaseAngle") && !args.Get("creaseAngle")->IsNull();
        const bool hasGradation = args.Get("gradation") && !args.Get("gradation")->IsNull();
        const bool hasMaxNewVerts = args.Get("maxNewVertices") && !args.Get("maxNewVertices")->IsNull();

        if (!OptionalNumber(args, "triangleRatio", triangleRatio, err) ||
            !OptionalNumber(args, "maxEdgeLength", maxEdgeLength, err) ||
            !OptionalNumber(args, "surfaceTolerance", surfaceTolerance, err) ||
            !OptionalNumber(args, "creaseAngle", creaseAngle, err) ||
            !OptionalNumber(args, "gradation", gradation, err) ||
            !OptionalInt(args, "maxNewVertices", maxNewVertices, err)) {
            return FailStructured(err);
        }
        if (triangleRatio < 0.01 || triangleRatio > 100.0)
            return FailStructured("invalid_argument", "/triangleRatio", "triangleRatio must be in [0.01, 100].");
        if (maxEdgeLength < 0.0)
            return FailStructured("invalid_argument", "/maxEdgeLength", "maxEdgeLength must be non-negative.");
        if (surfaceTolerance < 0.0)
            return FailStructured("invalid_argument", "/surfaceTolerance", "surfaceTolerance must be non-negative.");
        if (creaseAngle < 0.0 || creaseAngle > 180.0)
            return FailStructured("invalid_argument", "/creaseAngle", "creaseAngle must be in [0, 180].");
        if (gradation < 0.05 || gradation > 1.0)
            return FailStructured("invalid_argument", "/gradation", "gradation must be in [0.05, 1].");
        if (maxNewVertices < 1 || maxNewVertices > 1000000)
            return FailStructured("invalid_argument", "/maxNewVertices", "maxNewVertices must be in [1, 1000000].");

        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        const MeshEdit meshEdit(host);
        const MeshKernels kernels(host);
        if (!kernels)
            return CommandOutcome::Fail("Host does not provide clay.mesh_kernels.");

        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Retessellate",
            CLAY_MESH_EDIT_INTENT_TOPOLOGY,
            CLAY_MESH_RENDER_FULL_REBUILD, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        std::vector<uint32_t> faces;
        if (allFaces) {
            faces = session.GetAliveElements(CLAY_MESH_ELEM_FACE);
        } else {
            faces = DeduplicateSorted(std::move(rawFaceIds));
            for (uint32_t fid : faces) {
                if (!session.IsAlive(CLAY_MESH_ELEM_FACE, fid))
                    return CommandOutcome::Fail("Invalid face ID: " + std::to_string(fid));
            }
        }
        if (faces.empty())
            return CommandOutcome::Fail("No faces to retessellate.");

        ClayMeshRetessellateParams params{};
        params.struct_size = sizeof(ClayMeshRetessellateParams);
        params.max_new_vertices = static_cast<uint32_t>(maxNewVertices);
        params.face_ids = faces.data();
        params.face_count = static_cast<uint64_t>(faces.size());
        params.max_edge_length = static_cast<float>(maxEdgeLength);
        params.surface_tolerance = static_cast<float>(surfaceTolerance);
        params.gradation = static_cast<float>(gradation);
        params.crease_angle = static_cast<float>(creaseAngle);
        params.triangle_ratio = static_cast<float>(triangleRatio);

        auto retRes = kernels.Retessellate(session, params);
        if (!retRes)
            return CommandOutcome::Fail(retRes.Message().empty() ? "Retessellation failed." : retRes.Message());
        const ClayMeshRetessellateResult& r = retRes.Value();

        const bool changed = (r.summary.changed != CLAY_FALSE);
        if (changed) {
            auto commitRes = session.Commit();
            if (!commitRes)
                return CommandOutcome::Fail(commitRes.Message());
        } else {
            session.Cancel();
        }

        const double effectiveSurfaceTolerance = std::max(0.0, r.effective_surface_tolerance);
        std::string status = "Retessellated " + std::to_string(r.input_triangle_count) + " to " +
                             std::to_string(r.triangle_count) + " triangles";
        const bool constrained = r.target_triangle_count > 0u &&
            static_cast<double>(r.triangle_count) > static_cast<double>(r.target_triangle_count) * 1.35;
        if (r.target_triangle_count > 0u)
            status += " (target " + std::to_string(r.target_triangle_count) + ")";
        if (constrained)
            status += "; surface constraints limited coarsening";

        Json canonical = Json::Object({
            {"scope", allFaces ? "all" : "faces"},
            {"meshId", meshId},
        });
        if (!allFaces)
            canonical.Set("faceIds", JsonUint32Array(faces));
        if (hasTriangleRatio)
            canonical.Set("triangleRatio", triangleRatio);
        if (hasMaxEdgeLength)
            canonical.Set("maxEdgeLength", maxEdgeLength);
        if (hasSurfaceTol)
            canonical.Set("surfaceTolerance", surfaceTolerance);
        if (hasCreaseAngle)
            canonical.Set("creaseAngle", creaseAngle);
        if (hasGradation)
            canonical.Set("gradation", gradation);
        if (hasMaxNewVerts)
            canonical.Set("maxNewVertices", maxNewVertices);

        Json data = Json::Object({
            {"meshId", meshId},
            {"changed", changed},
            {"regionCount", r.region_count},
            {"triangleCount", r.triangle_count},
            {"inputTriangleCount", r.input_triangle_count},
            {"targetTriangleCount", r.target_triangle_count},
            {"skippedFaceCount", r.skipped_face_count},
            {"supportedRegionCount", r.supported_region_count},
            {"effectiveSurfaceTolerance", effectiveSurfaceTolerance},
        });
        return OkResult(data, canonical, std::move(status),
                        constrained ? CLAY_SEVERITY_WARNING : CLAY_SEVERITY_INFO);
    };

    return spec;
}

// ============================================================================
// 3. mesh.quadrangulate
// ============================================================================

CommandSpec BuildQuadrangulateSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.quadrangulate";
    spec.displayName = "Quadrangulate";
    spec.description = "Merges eligible triangle pairs on one explicit mesh into quads.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ARGUMENT_DEPENDENT;
    spec.resolveIsolation = &ResolveScopeIsolation;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    spec.inputSchemaJson = WholeOrFacesInputSchema(
        "Quadrangulate every eligible triangle on the mesh.",
        "Quadrangulate only the explicit stable faces.").Dump();
    spec.resultSchemaJson = Schema::MutationEvidence().Dump();

    spec.sampleInputJson = Json::Object({
        {"scope", "faces"},
        {"meshId", "/World/Body"},
        {"faceIds", Json::Array({12, 13})},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        bool allFaces = false;
        std::vector<uint32_t> rawFaceIds;
        if (!ParseScopeAndFacesArg(args, meshId, allFaces, rawFaceIds, err))
            return FailStructured(err);

        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        const MeshEdit meshEdit(host);
        const MeshKernels kernels(host);
        if (!kernels)
            return CommandOutcome::Fail("Host does not provide clay.mesh_kernels.");

        std::vector<uint32_t> workFaces;
        if (allFaces) {
            auto snapRes = meshEdit.ReadMeshTopology(meshId.c_str(), false, ctx);
            if (!snapRes)
                return CommandOutcome::Fail(snapRes.Message().empty() ? "Could not read mesh." : snapRes.Message());
            const MeshIndexedSnapshot& snap = snapRes.Value();
            for (size_t f = 0; f < snap.faceVertexCounts.size() && f < snap.denseFaceIds.size(); ++f) {
                if (snap.faceVertexCounts[f] == 3u)
                    workFaces.push_back(snap.denseFaceIds[f]);
            }
            if (workFaces.empty())
                return CommandOutcome::Fail("No triangles to quadrangulate");
        } else {
            workFaces = DeduplicateSorted(std::move(rawFaceIds));
            if (workFaces.empty())
                return CommandOutcome::Fail("No triangles to quadrangulate");
        }

        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Quadrangulate",
            CLAY_MESH_EDIT_INTENT_TOPOLOGY,
            CLAY_MESH_RENDER_FULL_REBUILD, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        if (!allFaces) {
            for (uint32_t fid : workFaces) {
                if (!session.IsAlive(CLAY_MESH_ELEM_FACE, fid))
                    return CommandOutcome::Fail("Invalid face ID");
            }
        }

        auto quadRes = kernels.Quadrangulate(session, workFaces, 180.0f);
        if (!quadRes)
            return CommandOutcome::Fail(quadRes.Message().empty() ? "No suitable triangle pairs found" : quadRes.Message());

        auto patchRes = session.GetLastPatchResult();
        auto commitRes = session.Commit();
        if (!commitRes)
            return CommandOutcome::Fail(commitRes.Message());
        if (commitRes.Value().changed == CLAY_FALSE && quadRes.Value().summary.changed == CLAY_FALSE)
            return CommandOutcome::Fail("Quadrangulate had no effect");

        const size_t pairCount = patchRes ? patchRes.Value().createdFaceIds.size() : 0u;
        std::ostringstream ss;
        ss << "Quadrangulated " << pairCount << " triangle pair" << (pairCount != 1u ? "s" : "");

        Json canonical = Json::Object({
            {"scope", allFaces ? "all" : "faces"},
            {"meshId", meshId},
        });
        if (!allFaces)
            canonical.Set("faceIds", JsonUint32Array(workFaces));

        Json data = Json::Object({
            {"meshId", meshId},
            {"changed", true},
        });
        return OkResult(data, canonical, ss.str());
    };

    return spec;
}

// ============================================================================
// 4. mesh.triangulate
// ============================================================================

CommandSpec BuildTriangulateSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.triangulate";
    spec.displayName = "Triangulate";
    spec.description = "Splits polygon faces on one explicit mesh into triangles.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ARGUMENT_DEPENDENT;
    spec.resolveIsolation = &ResolveScopeIsolation;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    spec.inputSchemaJson = WholeOrFacesInputSchema(
        "Triangulate every polygon face on the mesh.",
        "Triangulate only the explicit stable faces.").Dump();
    spec.resultSchemaJson = Schema::MutationEvidence().Dump();

    spec.sampleInputJson = Json::Object({
        {"scope", "all"},
        {"meshId", "/World/Body"},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        bool allFaces = false;
        std::vector<uint32_t> rawFaceIds;
        if (!ParseScopeAndFacesArg(args, meshId, allFaces, rawFaceIds, err))
            return FailStructured(err);

        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        const MeshEdit meshEdit(host);
        const MeshKernels kernels(host);
        if (!kernels)
            return CommandOutcome::Fail("Host does not provide clay.mesh_kernels.");

        std::vector<uint32_t> workFaces;
        if (allFaces) {
            auto snapRes = meshEdit.ReadMeshTopology(meshId.c_str(), false, ctx);
            if (!snapRes)
                return CommandOutcome::Fail(snapRes.Message().empty() ? "Could not read mesh." : snapRes.Message());
            const MeshIndexedSnapshot& snap = snapRes.Value();
            for (size_t f = 0; f < snap.faceVertexCounts.size() && f < snap.denseFaceIds.size(); ++f) {
                if (snap.faceVertexCounts[f] > 3u)
                    workFaces.push_back(snap.denseFaceIds[f]);
            }
            if (workFaces.empty())
                return CommandOutcome::Fail("No polygon faces to triangulate");
        } else {
            workFaces = DeduplicateSorted(std::move(rawFaceIds));
            if (workFaces.empty())
                return CommandOutcome::Fail("No faces to triangulate");
        }

        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Triangulate",
            CLAY_MESH_EDIT_INTENT_TOPOLOGY,
            CLAY_MESH_RENDER_FULL_REBUILD, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        if (!allFaces) {
            for (uint32_t fid : workFaces) {
                if (!session.IsAlive(CLAY_MESH_ELEM_FACE, fid))
                    return CommandOutcome::Fail("Invalid face ID");
            }
        }

        auto triRes = kernels.Triangulate(session, workFaces);
        if (!triRes)
            return CommandOutcome::Fail(triRes.Message().empty() ? "No polygon faces to triangulate" : triRes.Message());

        auto patchRes = session.GetLastPatchResult();
        auto commitRes = session.Commit();
        if (!commitRes)
            return CommandOutcome::Fail(commitRes.Message());
        if (commitRes.Value().changed == CLAY_FALSE && triRes.Value().summary.changed == CLAY_FALSE)
            return CommandOutcome::Fail("Triangulate had no effect");

        const size_t splitCount = std::max<size_t>(
            patchRes ? patchRes.Value().deletedFaceIds.size() : 0u,
            static_cast<size_t>(triRes.Value().summary.deleted_face_count));
        const size_t triCount = std::max<size_t>(
            patchRes ? patchRes.Value().createdFaceIds.size() : 0u,
            static_cast<size_t>(triRes.Value().summary.created_face_count));
        std::ostringstream ss;
        ss << "Triangulated " << splitCount << " face" << (splitCount != 1u ? "s" : "")
           << " into " << triCount << " triangles";

        Json canonical = Json::Object({
            {"scope", allFaces ? "all" : "faces"},
            {"meshId", meshId},
        });
        if (!allFaces)
            canonical.Set("faceIds", JsonUint32Array(workFaces));

        Json data = Json::Object({
            {"meshId", meshId},
            {"changed", true},
        });
        return OkResult(data, canonical, ss.str());
    };

    return spec;
}

// ============================================================================
// 5. mesh.smooth (Catmull-Clark smooth subdivision)
// ============================================================================

CommandSpec BuildSmoothSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.smooth";
    spec.displayName = "Smooth";
    spec.description = "Subdivides either every face or explicit stable faces on one mesh.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_REQUIRES_WHOLE_MESH;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    spec.inputSchemaJson = WholeOrFacesInputSchema(
        "Subdivide every face on the mesh.",
        "Subdivide only the explicit stable faces.").Dump();
    spec.resultSchemaJson = Schema::MutationEvidence().Dump();

    spec.sampleInputJson = Json::Object({
        {"scope", "all"},
        {"meshId", "/World/Body"},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        bool allFaces = false;
        std::vector<uint32_t> rawFaceIds;
        if (!ParseScopeAndFacesArg(args, meshId, allFaces, rawFaceIds, err))
            return FailStructured(err);

        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        const MeshEdit meshEdit(host);
        const MeshKernels kernels(host);
        if (!kernels)
            return CommandOutcome::Fail("Host does not provide clay.mesh_kernels.");

        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Smooth",
            CLAY_MESH_EDIT_INTENT_REPLACEMENT,
            CLAY_MESH_RENDER_FULL_REBUILD, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        auto countsRes = session.GetCounts();
        if (!countsRes || countsRes.Value().vertex_count == 0u || countsRes.Value().face_count == 0u)
            return CommandOutcome::Fail("Mesh has no faces to smooth.");

        std::vector<uint32_t> canonicalFaceIds;
        if (!allFaces)
            canonicalFaceIds = DeduplicateSorted(std::move(rawFaceIds));

        ClayMeshSubdivideParams params{};
        params.struct_size = sizeof(ClayMeshSubdivideParams);
        params.iterations = 1;
        params.smooth = CLAY_TRUE;
        params.face_ids = allFaces ? nullptr : canonicalFaceIds.data();
        params.face_count = allFaces ? 0u : static_cast<uint64_t>(canonicalFaceIds.size());

        auto subRes = kernels.Subdivide(session, params);
        if (!subRes)
            return CommandOutcome::Fail(subRes.Message().empty() ? "Smooth failed" : subRes.Message());

        auto commitRes = session.Commit();
        if (!commitRes)
            return CommandOutcome::Fail(commitRes.Message().empty() ? "Smooth commit failed" : commitRes.Message());

        Json canonical = Json::Object({
            {"scope", allFaces ? "all" : "faces"},
            {"meshId", meshId},
        });
        if (!allFaces)
            canonical.Set("faceIds", JsonUint32Array(canonicalFaceIds));

        Json data = Json::Object({
            {"meshId", meshId},
            {"changed", true},
        });
        return OkResult(data, canonical, "Mesh smoothed");
    };

    return spec;
}

// ============================================================================
// 6. mesh.mirror
// ============================================================================

CommandSpec BuildMirrorSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.mirror";
    spec.displayName = "Mirror";
    spec.description = "Mirrors one explicitly identified mesh across a local or world cardinal plane.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_REQUIRES_WHOLE_MESH;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    spec.inputSchemaJson = Schema::Object({
        {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
        {"space", Schema::Enum({"local", "world"},
            "Coordinate space for the plane and seam weld distance. Defaults to local.")},
        {"axis", Schema::Enum({"X", "Y", "Z"}, "Axis perpendicular to the mirror plane.")},
        {"direction", Schema::Enum({"positiveToNegative", "negativeToPositive"},
            "Source side copied across the mirror plane.")},
        {"mergeThreshold", Schema::Number(
            "Maximum center-seam weld distance in stage units.", 0.0, 1000000000.0)},
    }, {"meshId", "axis", "direction", "mergeThreshold"},
       "Mirrors about the origin of the selected coordinate space.", false).Dump();

    spec.resultSchemaJson = Schema::MutationEvidence({
        {"space", Schema::Enum({"local", "world"})},
        {"axis", Schema::Enum({"X", "Y", "Z"})},
        {"direction", Schema::Enum({"positiveToNegative", "negativeToPositive"})},
        {"mergeThreshold", Schema::Number({}, 0.0, 1000000000.0)},
        {"faceCount", Schema::Integer("Resulting face count.", 0.0, Schema::kMaxCount)},
        {"vertexCount", Schema::Integer("Resulting vertex count.", 0.0, Schema::kMaxCount)},
    }, {"space", "axis", "direction", "mergeThreshold", "faceCount", "vertexCount"}).Dump();

    spec.sampleInputJson = Json::Object({
        {"meshId", "/World/Body"},
        {"space", "world"},
        {"axis", "X"},
        {"direction", "positiveToNegative"},
        {"mergeThreshold", 0.001},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
        {"space", "world"},
        {"axis", "X"},
        {"direction", "positiveToNegative"},
        {"mergeThreshold", 0.001},
        {"faceCount", 2400},
        {"vertexCount", 1220},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        std::string space = "local";
        std::string axis;
        std::string direction;
        double mergeThresholdD = 0.0;
        const bool hasSpace = args.Get("space") && !args.Get("space")->IsNull();

        if (!RequireString(args, "meshId", meshId, err) ||
            !OptionalString(args, "space", space, err) ||
            !RequireString(args, "axis", axis, err) ||
            !RequireString(args, "direction", direction, err) ||
            !RequireNumber(args, "mergeThreshold", mergeThresholdD, err)) {
            return FailStructured(err);
        }
        if (space != "local" && space != "world")
            return FailStructured("invalid_argument", "/space", "space must be 'local' or 'world'.");
        int32_t axisIndex = -1;
        if (axis == "X") axisIndex = 0;
        else if (axis == "Y") axisIndex = 1;
        else if (axis == "Z") axisIndex = 2;
        else return FailStructured("invalid_argument", "/axis", "axis must be 'X', 'Y', or 'Z'.");

        if (direction != "positiveToNegative" && direction != "negativeToPositive") {
            return FailStructured("invalid_argument", "/direction",
                                  "direction must be 'positiveToNegative' or 'negativeToPositive'.");
        }
        const bool keepPositive = (direction == "positiveToNegative");
        if (mergeThresholdD < 0.0 || mergeThresholdD > 1000000000.0) {
            return FailStructured("invalid_argument", "/mergeThreshold",
                                  "mergeThreshold must be in [0, 1000000000].");
        }

        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        const MeshEdit meshEdit(host);
        const MeshKernels kernels(host);
        if (!kernels)
            return CommandOutcome::Fail("Host does not provide clay.mesh_kernels.");

        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Mirror",
            CLAY_MESH_EDIT_INTENT_REPLACEMENT,
            CLAY_MESH_RENDER_FULL_REBUILD, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        auto countsRes = session.GetCounts();
        if (!countsRes || countsRes.Value().vertex_count == 0u || countsRes.Value().face_count == 0u)
            return CommandOutcome::Fail("Mesh has no geometry to mirror.");

        ClayMeshMirrorParams params{};
        params.struct_size = sizeof(ClayMeshMirrorParams);
        params.axis = axisIndex;
        params.positive_to_negative = keepPositive ? CLAY_TRUE : CLAY_FALSE;
        params.world_space = (space == "world") ? CLAY_TRUE : CLAY_FALSE;
        params.merge_threshold = static_cast<float>(mergeThresholdD);

        auto mirRes = kernels.Mirror(session, params);
        if (!mirRes)
            return CommandOutcome::Fail(mirRes.Message().empty() ? "Mirror failed" : mirRes.Message());
        const ClayMeshKernelResult& kRes = mirRes.Value();

        auto commitRes = session.Commit();
        if (!commitRes)
            return CommandOutcome::Fail(commitRes.Message().empty() ? "Mirror commit failed" : commitRes.Message());

        Json canonical = Json::Object({
            {"meshId", meshId},
            {"axis", axis},
            {"direction", direction},
            {"mergeThreshold", mergeThresholdD},
        });
        if (hasSpace)
            canonical.Set("space", space);

        Json data = Json::Object({
            {"meshId", meshId},
            {"changed", true},
            {"space", space},
            {"axis", axis},
            {"direction", direction},
            {"mergeThreshold", static_cast<float>(mergeThresholdD)},
            {"faceCount", kRes.face_count},
            {"vertexCount", kRes.vertex_count},
        });
        return OkResult(data, canonical, "Mirrored mesh");
    };

    return spec;
}

// ============================================================================
// 7. mesh.remesh
// ============================================================================

CommandSpec BuildRemeshSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.remesh";
    spec.displayName = "Remesh";
    spec.description = "Performs isotropic remeshing on one explicitly identified mesh.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_REQUIRES_WHOLE_MESH;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    spec.inputSchemaJson = Schema::Object({
        {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
        {"targetLength", Schema::Number(
            "Target edge length in stage units.", 0.000001, 1000000000.0)},
        {"iterations", Schema::Integer("Exact remeshing iteration count.", 1.0, 1000.0)},
    }, {"meshId", "targetLength", "iterations"},
       "Complete isotropic-remeshing request.", false).Dump();

    spec.resultSchemaJson = Schema::MutationEvidence().Dump();

    spec.sampleInputJson = Json::Object({
        {"meshId", "/World/Body"},
        {"targetLength", 0.05},
        {"iterations", 5},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        double targetLengthD = 0.0;
        int iterations = 0;
        if (!RequireString(args, "meshId", meshId, err) ||
            !RequireNumber(args, "targetLength", targetLengthD, err) ||
            !RequireInt(args, "iterations", iterations, err)) {
            return FailStructured(err);
        }
        if (targetLengthD < 0.000001 || targetLengthD > 1000000000.0)
            return FailStructured("invalid_argument", "/targetLength", "targetLength must be in [0.000001, 1000000000].");
        if (iterations < 1 || iterations > 1000)
            return FailStructured("invalid_argument", "/iterations", "iterations must be in [1, 1000].");

        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        const MeshEdit meshEdit(host);
        const MeshKernels kernels(host);
        if (!kernels)
            return CommandOutcome::Fail("Host does not provide clay.mesh_kernels.");

        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Remesh",
            CLAY_MESH_EDIT_INTENT_REPLACEMENT,
            CLAY_MESH_RENDER_FULL_REBUILD, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        auto countsRes = session.GetCounts();
        if (!countsRes || countsRes.Value().vertex_count == 0u || countsRes.Value().face_count == 0u)
            return CommandOutcome::Fail("Mesh has no geometry to remesh.");

        ClayMeshRemeshParams params{};
        params.struct_size = sizeof(ClayMeshRemeshParams);
        params.target_edge_length = static_cast<float>(targetLengthD);
        params.iterations = iterations;
        params.use_projection = CLAY_TRUE;

        auto remeshRes = kernels.Remesh(session, params);
        if (!remeshRes)
            return CommandOutcome::Fail(remeshRes.Message().empty() ? "Remesh failed" : remeshRes.Message());
        const ClayMeshKernelResult& kRes = remeshRes.Value();

        auto commitRes = session.Commit();
        if (!commitRes)
            return CommandOutcome::Fail(commitRes.Message().empty() ? "Remesh commit failed" : commitRes.Message());

        const bool primvarsDiscarded = (kRes.primvars_discarded != CLAY_FALSE);
        const bool partitionDowngraded = (kRes.partition_downgraded != CLAY_FALSE);

        std::string status = primvarsDiscarded
            ? "Remeshed mesh; unmapped values and subset memberships were cleared; declarations and bindings retained."
            : "Remeshed mesh";
        ClayStatusSeverity severity = primvarsDiscarded ? CLAY_SEVERITY_WARNING : CLAY_SEVERITY_INFO;
        if (partitionDowngraded) {
            status += "; subset partitions changed to non-overlapping.";
            severity = CLAY_SEVERITY_WARNING;
        }

        Json canonical = Json::Object({
            {"meshId", meshId},
            {"targetLength", targetLengthD},
            {"iterations", iterations},
        });
        Json data = Json::Object({
            {"meshId", meshId},
            {"changed", true},
        });
        return OkResult(data, canonical, std::move(status), severity);
    };

    return spec;
}

// ============================================================================
// 8. mesh.reduce
// ============================================================================

CommandSpec BuildReduceSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.reduce";
    spec.displayName = "Reduce";
    spec.description = "Reduces one explicitly identified mesh to an exact face count or ratio.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_REQUIRES_WHOLE_MESH;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    Json faceCountInput = Schema::Object({
        {"mode", Schema::ConstString("faceCount")},
        {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
        {"targetFaceCount", Schema::Integer("Exact requested maximum face count.", 1.0, 1000000000.0)},
    }, {"mode", "meshId", "targetFaceCount"},
       "Reduce to an exact face count.", false);
    Json ratioInput = Schema::Object({
        {"mode", Schema::ConstString("ratio")},
        {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
        {"ratio", Schema::Number("Fraction of source faces to retain.", 0.000001, 1.0)},
    }, {"mode", "meshId", "ratio"},
       "Reduce to an exact fraction of source faces.", false);

    spec.inputSchemaJson = Schema::OneOf(
        {std::move(faceCountInput), std::move(ratioInput)},
        "The mode discriminator selects face-count or ratio reduction.").Dump();

    spec.resultSchemaJson = Schema::MutationEvidence({
        {"targetFaceCount", Schema::Integer("Resolved face-count target.", 1.0, 1000000000.0)},
    }, {"targetFaceCount"}).Dump();

    spec.sampleInputJson = Json::Object({
        {"mode", "ratio"},
        {"meshId", "/World/Body"},
        {"ratio", 0.5},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
        {"targetFaceCount", 1200},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string mode;
        std::string meshId;
        if (!RequireString(args, "mode", mode, err) ||
            !RequireString(args, "meshId", meshId, err)) {
            return FailStructured(err);
        }

        int requestedFaceCount = 0;
        double requestedRatio = 0.0;
        if (mode == "faceCount") {
            if (!RequireInt(args, "targetFaceCount", requestedFaceCount, err))
                return FailStructured(err);
            if (requestedFaceCount < 1 || requestedFaceCount > 1000000000) {
                return FailStructured("invalid_argument", "/targetFaceCount",
                                      "targetFaceCount must be in [1, 1000000000].");
            }
        } else if (mode == "ratio") {
            if (!RequireNumber(args, "ratio", requestedRatio, err))
                return FailStructured(err);
            if (requestedRatio < 0.000001 || requestedRatio > 1.0)
                return FailStructured("invalid_argument", "/ratio", "ratio must be in [0.000001, 1.0].");
        } else {
            return FailStructured("invalid_argument", "/mode", "mode must be 'faceCount' or 'ratio'.");
        }

        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        const MeshEdit meshEdit(host);
        const MeshKernels kernels(host);
        if (!kernels)
            return CommandOutcome::Fail("Host does not provide clay.mesh_kernels.");

        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Reduce",
            CLAY_MESH_EDIT_INTENT_REPLACEMENT,
            CLAY_MESH_RENDER_FULL_REBUILD, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        auto countsRes = session.GetCounts();
        if (!countsRes || countsRes.Value().vertex_count == 0u || countsRes.Value().face_count == 0u)
            return CommandOutcome::Fail("Mesh has no geometry to reduce.");

        const int targetFaces = (mode == "faceCount")
            ? requestedFaceCount
            : std::max(1, static_cast<int>(static_cast<double>(countsRes.Value().face_count) *
                                           static_cast<float>(requestedRatio)));

        ClayMeshReduceParams params{};
        params.struct_size = sizeof(ClayMeshReduceParams);
        params.target_face_count = targetFaces;
        params.preserve_boundary_edges = CLAY_TRUE;

        auto redRes = kernels.Reduce(session, params);
        if (!redRes)
            return CommandOutcome::Fail(redRes.Message().empty() ? "Reduce failed" : redRes.Message());

        auto commitRes = session.Commit();
        if (!commitRes)
            return CommandOutcome::Fail(commitRes.Message().empty() ? "Reduce commit failed" : commitRes.Message());

        Json canonical = Json::Object({
            {"mode", mode},
            {"meshId", meshId},
        });
        if (mode == "faceCount")
            canonical.Set("targetFaceCount", requestedFaceCount);
        else
            canonical.Set("ratio", requestedRatio);

        Json data = Json::Object({
            {"meshId", meshId},
            {"changed", true},
            {"targetFaceCount", targetFaces},
        });
        return OkResult(data, canonical, "Reduced mesh", CLAY_SEVERITY_INFO);
    };

    return spec;
}

// ============================================================================
// 9. mesh.retopologize
// ============================================================================

CommandSpec BuildRetopologizeSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.retopologize";
    spec.displayName = "Retopologize";
    spec.description = "Builds a deterministic field-aligned topology for one explicit dynamic mesh.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_REQUIRES_WHOLE_MESH;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    spec.inputSchemaJson = Schema::Object({
        {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
        {"targetFaceCount", Schema::Integer(
            "Requested result face count; zero selects the algorithm default.", 0.0, 1000000000.0)},
        {"creaseAngle", Schema::Number(
            "Feature-edge threshold in degrees; -1 disables crease detection.", -1.0, 180.0)},
        {"smoothIterations", Schema::Integer("Post-extraction smoothing iterations.", 0.0, 20.0)},
        {"alignToBoundaries", Schema::Boolean("Whether the orientation field follows open boundaries.")},
        {"pureQuad", Schema::Boolean("Whether extraction should produce only quads.")},
    }, {"meshId", "targetFaceCount", "creaseAngle", "smoothIterations",
        "alignToBoundaries", "pureQuad"},
       "Complete deterministic Instant Meshes retopology request.", false).Dump();

    spec.resultSchemaJson = Schema::MutationEvidence({
        {"faceCount", Schema::Integer("Resulting face count.", 0.0, Schema::kMaxCount)},
        {"quadCount", Schema::Integer("Resulting quad count.", 0.0, Schema::kMaxCount)},
        {"triangleCount", Schema::Integer("Resulting triangle count.", 0.0, Schema::kMaxCount)},
        {"primvarsDiscarded", Schema::Boolean(
            "Whether per-element primvar values were reset; declarations and constants remain.")},
    }, {"faceCount", "quadCount", "triangleCount", "primvarsDiscarded"}).Dump();

    spec.sampleInputJson = Json::Object({
        {"meshId", "/World/Body"},
        {"targetFaceCount", 2000},
        {"creaseAngle", 30.0},
        {"smoothIterations", 2},
        {"alignToBoundaries", true},
        {"pureQuad", true},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
        {"faceCount", 1984},
        {"quadCount", 1984},
        {"triangleCount", 0},
        {"primvarsDiscarded", false},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        int targetFaceCount = 0;
        double creaseAngleD = 30.0;
        int smoothIterations = 2;
        bool alignToBoundaries = true;
        bool pureQuad = true;

        if (!RequireString(args, "meshId", meshId, err) ||
            !RequireInt(args, "targetFaceCount", targetFaceCount, err) ||
            !RequireNumber(args, "creaseAngle", creaseAngleD, err) ||
            !RequireInt(args, "smoothIterations", smoothIterations, err) ||
            !RequireBool(args, "alignToBoundaries", alignToBoundaries, err) ||
            !RequireBool(args, "pureQuad", pureQuad, err)) {
            return FailStructured(err);
        }
        if (targetFaceCount < 0 || targetFaceCount > 1000000000)
            return FailStructured("invalid_argument", "/targetFaceCount", "targetFaceCount must be in [0, 1000000000].");
        if (creaseAngleD < -1.0 || creaseAngleD > 180.0)
            return FailStructured("invalid_argument", "/creaseAngle", "creaseAngle must be in [-1, 180].");
        if (smoothIterations < 0 || smoothIterations > 20)
            return FailStructured("invalid_argument", "/smoothIterations", "smoothIterations must be in [0, 20].");

        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        const MeshEdit meshEdit(host);
        const MeshKernels kernels(host);
        if (!kernels)
            return CommandOutcome::Fail("Host does not provide clay.mesh_kernels.");

        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Retopologize",
            CLAY_MESH_EDIT_INTENT_REPLACEMENT,
            CLAY_MESH_RENDER_FULL_REBUILD, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        auto countsRes = session.GetCounts();
        if (!countsRes || countsRes.Value().vertex_count == 0u || countsRes.Value().face_count == 0u)
            return CommandOutcome::Fail("Mesh has no geometry to retopologize.");

        ClayMeshRetopologizeParams params{};
        params.struct_size = sizeof(ClayMeshRetopologizeParams);
        params.target_face_count = targetFaceCount;
        params.crease_angle = static_cast<float>(creaseAngleD);
        params.smooth_iterations = smoothIterations;
        params.align_to_boundaries = alignToBoundaries ? CLAY_TRUE : CLAY_FALSE;
        params.pure_quad = pureQuad ? CLAY_TRUE : CLAY_FALSE;
        params.deterministic = CLAY_TRUE;

        auto retopoRes = kernels.Retopologize(session, params);
        if (!retopoRes)
            return CommandOutcome::Fail(retopoRes.Message().empty() ? "Instant Meshes retopology failed." : retopoRes.Message());
        const ClayMeshKernelResult& kRes = retopoRes.Value();

        auto commitRes = session.Commit();
        if (!commitRes)
            return CommandOutcome::Fail(commitRes.Message().empty() ? "Retopology commit failed." : commitRes.Message());

        const bool primvarsDiscarded = (kRes.primvars_discarded != CLAY_FALSE);
        const bool partitionDowngraded = (kRes.partition_downgraded != CLAY_FALSE);

        std::string status = primvarsDiscarded
            ? "Retopologized mesh; unmapped values and subset memberships were cleared; declarations and bindings retained."
            : "Retopologized mesh";
        ClayStatusSeverity severity = primvarsDiscarded ? CLAY_SEVERITY_WARNING : CLAY_SEVERITY_INFO;
        if (partitionDowngraded) {
            status += "; subset partitions changed to non-overlapping.";
            severity = CLAY_SEVERITY_WARNING;
        }

        Json canonical = Json::Object({
            {"meshId", meshId},
            {"targetFaceCount", targetFaceCount},
            {"creaseAngle", creaseAngleD},
            {"smoothIterations", smoothIterations},
            {"alignToBoundaries", alignToBoundaries},
            {"pureQuad", pureQuad},
        });
        Json data = Json::Object({
            {"meshId", meshId},
            {"changed", true},
            {"faceCount", kRes.face_count},
            {"quadCount", kRes.quad_count},
            {"triangleCount", kRes.triangle_count},
            {"primvarsDiscarded", primvarsDiscarded},
        });
        return OkResult(data, canonical, std::move(status), severity);
    };

    return spec;
}

// ============================================================================
// 10-15. Normal Commands (shared scoped helper + clear + recalculate)
// ============================================================================

bool ResolveNormalScopeFaces(const MeshEditSession& session,
                             const Json& args,
                             std::string& outMeshId,
                             bool& outAllFaces,
                             std::vector<uint32_t>& outFaceIds,
                             StructuredError& outError) {
    outFaceIds.clear();
    std::string scope;
    if (!RequireString(args, "scope", scope, outError) ||
        !RequireString(args, "meshId", outMeshId, outError)) {
        return false;
    }

    if (scope == "all") {
        outAllFaces = true;
        return true;
    }
    outAllFaces = false;

    std::set<uint32_t> resolved;
    if (scope == "faces") {
        std::vector<uint32_t> ids;
        if (!RequireUint32Array(args, "faceIds", ids, false, false, outError))
            return false;
        for (uint32_t fid : ids) {
            if (!session.IsAlive(CLAY_MESH_ELEM_FACE, fid)) {
                outError = {"", "", "Invalid face ID"};
                return false;
            }
            resolved.insert(fid);
        }
    } else if (scope == "edges") {
        std::vector<uint32_t> ids;
        if (!RequireUint32Array(args, "edgeIds", ids, false, false, outError))
            return false;
        for (uint32_t eid : ids) {
            if (!session.GetEdgeVertices(eid)) {
                outError = {"", "", "Invalid edge ID"};
                return false;
            }
            for (uint32_t fid : session.GetEdgeFaces(eid))
                resolved.insert(fid);
        }
    } else if (scope == "vertices") {
        std::vector<uint32_t> ids;
        if (!RequireUint32Array(args, "vertexIds", ids, false, false, outError))
            return false;
        for (uint32_t vid : ids) {
            if (!session.IsAlive(CLAY_MESH_ELEM_VERTEX, vid)) {
                outError = {"", "", "Invalid vertex ID"};
                return false;
            }
            for (uint32_t fid : session.GetVertexFaces(vid))
                resolved.insert(fid);
        }
    } else {
        outError = {"invalid_argument", "/scope",
                    "scope must be 'all', 'faces', 'edges', or 'vertices'."};
        return false;
    }

    outFaceIds.assign(resolved.begin(), resolved.end());
    return true;
}

CommandOutcome ExecuteScopedNormalOp(const HostContext& host,
                                     ClayCommandContext* ctx,
                                     std::string_view argsJson,
                                     bool isFlip,
                                     ClayMeshNormalOp op,
                                     const char* editName,
                                     const char* emptyFacesMessage,
                                     const char* verbPast) {
    Json args;
    StructuredError err;
    if (!ParseArgsObject(argsJson, args, err))
        return FailStructured(err);

    std::string meshId;
    if (!RequireString(args, "meshId", meshId, err))
        return FailStructured(err);
    if (!EnsureEditableMesh(host, ctx, meshId, err))
        return FailStructured(err);

    const MeshEdit meshEdit(host);
    const MeshKernels kernels(host);
    if (!kernels)
        return CommandOutcome::Fail("Host does not provide clay.mesh_kernels.");

    const ClayMeshEditIntent intent =
        (isFlip || op == CLAY_MESH_NORMALS_CONFORM)
            ? CLAY_MESH_EDIT_INTENT_TOPOLOGY
            : CLAY_MESH_EDIT_INTENT_GENERIC;

    auto sessionRes = meshEdit.BeginEdit(
        meshId.c_str(), editName, intent, CLAY_MESH_RENDER_FULL_REBUILD, ctx);
    if (!sessionRes)
        return CommandOutcome::Fail(sessionRes.Message());
    MeshEditSession& session = sessionRes.Value();

    bool allFaces = false;
    std::vector<uint32_t> faceIds;
    if (!ResolveNormalScopeFaces(session, args, meshId, allFaces, faceIds, err))
        return FailStructured(err);

    auto countsRes = session.GetCounts();
    const uint64_t totalFaces = countsRes ? countsRes.Value().face_count : 0u;
    if (allFaces) {
        if (totalFaces == 0u)
            return CommandOutcome::Fail(emptyFacesMessage);
    } else if (faceIds.empty()) {
        return CommandOutcome::Fail(emptyFacesMessage);
    }

    const std::span<const uint32_t> faceSpan = allFaces
        ? std::span<const uint32_t>{}
        : std::span<const uint32_t>(faceIds);

    Result<ClayMeshKernelResult> opRes =
        Result<ClayMeshKernelResult>::Fail(CLAY_ERR_UNKNOWN, "Normal edit failed");
    if (isFlip) {
        opRes = kernels.FlipNormals(session, faceSpan);
    } else {
        ClayMeshNormalsParams params{};
        params.struct_size = sizeof(ClayMeshNormalsParams);
        params.op = static_cast<uint32_t>(op);
        params.angle_degrees = 180.0f;
        params.face_ids = faceSpan.empty() ? nullptr : faceSpan.data();
        params.face_count = static_cast<uint64_t>(faceSpan.size());
        opRes = kernels.RecalculateNormals(session, params);
    }
    if (!opRes)
        return CommandOutcome::Fail(opRes.Message().empty() ? "Normal edit failed" : opRes.Message());

    const ClayMeshKernelResult& kRes = opRes.Value();
    const bool changed = (kRes.changed != CLAY_FALSE);
    const uint64_t flippedCount = kRes.flipped_face_count;

    if (changed) {
        auto commitRes = session.Commit();
        if (!commitRes)
            return CommandOutcome::Fail(commitRes.Message().empty() ? "Normal edit commit failed" : commitRes.Message());
    } else {
        session.Cancel();
    }

    Json canonical = Json::Object({
        {"scope", allFaces ? "all" : "faces"},
        {"meshId", meshId},
    });
    if (!allFaces)
        canonical.Set("faceIds", JsonUint32Array(faceIds));

    std::ostringstream ss;
    if (!isFlip && op == CLAY_MESH_NORMALS_CONFORM) {
        ss << "Conformed " << flippedCount << " face normal" << (flippedCount != 1u ? "s" : "");
    } else {
        const size_t count = allFaces ? static_cast<size_t>(totalFaces) : faceIds.size();
        ss << verbPast << " " << count << " face(s)";
    }

    Json data = Json::Object({
        {"meshId", meshId},
        {"changed", changed},
    });
    return OkResult(data, canonical, ss.str());
}

CommandSpec BuildFlipNormalsSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.flipNormals";
    spec.displayName = "Flip Normals";
    spec.description =
        "Flips winding for all faces or faces incident to explicit stable face, edge, or vertex IDs on one mesh.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_REQUIRES_WHOLE_MESH;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;
    spec.inputSchemaJson = NormalFaceInputSchema().Dump();
    spec.resultSchemaJson = NormalMutationResultSchema().Dump();
    spec.sampleInputJson = Json::Object({
        {"scope", "faces"},
        {"meshId", "/World/Body"},
        {"faceIds", Json::Array({12, 14})},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
    }).Dump();
    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) {
        return ExecuteScopedNormalOp(
            host, ctx, argsJson, true, CLAY_MESH_NORMALS_CONFORM,
            "Flip Normals", "No faces to flip", "Flipped normals on");
    };
    return spec;
}

CommandSpec BuildConformNormalsSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.conformNormals";
    spec.displayName = "Conform Normals";
    spec.description =
        "Conforms winding across every shell or shells containing faces resolved from explicit stable component IDs.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_REQUIRES_WHOLE_MESH;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;
    spec.inputSchemaJson = NormalFaceInputSchema().Dump();
    spec.resultSchemaJson = NormalMutationResultSchema().Dump();
    spec.sampleInputJson = Json::Object({
        {"scope", "faces"},
        {"meshId", "/World/Body"},
        {"faceIds", Json::Array({12})},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
    }).Dump();
    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) {
        return ExecuteScopedNormalOp(
            host, ctx, argsJson, false, CLAY_MESH_NORMALS_CONFORM,
            "Conform Normals", "No faces to conform", "Conformed");
    };
    return spec;
}

CommandSpec BuildSetNormalsAverageSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.setNormalsAverage";
    spec.displayName = "Average Normals";
    spec.description =
        "Authors averaged normals for all faces or faces incident to explicit stable face, edge, or vertex IDs on one mesh.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_REQUIRES_WHOLE_MESH;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;
    spec.inputSchemaJson = NormalFaceInputSchema().Dump();
    spec.resultSchemaJson = NormalMutationResultSchema().Dump();
    spec.sampleInputJson = Json::Object({
        {"scope", "all"},
        {"meshId", "/World/Body"},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
    }).Dump();
    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) {
        return ExecuteScopedNormalOp(
            host, ctx, argsJson, false, CLAY_MESH_NORMALS_AVERAGE,
            "Average Normals", "No faces to average normals", "Averaged normals on");
    };
    return spec;
}

CommandSpec BuildSetNormalsFlatSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.setNormalsFlat";
    spec.displayName = "Set to Face Normal";
    spec.description =
        "Authors flat normals for all faces or faces incident to explicit stable face, edge, or vertex IDs on one mesh.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_REQUIRES_WHOLE_MESH;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;
    spec.inputSchemaJson = NormalFaceInputSchema().Dump();
    spec.resultSchemaJson = NormalMutationResultSchema().Dump();
    spec.sampleInputJson = Json::Object({
        {"scope", "all"},
        {"meshId", "/World/Body"},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
    }).Dump();
    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) {
        return ExecuteScopedNormalOp(
            host, ctx, argsJson, false, CLAY_MESH_NORMALS_FLAT,
            "Set to Face Normal", "No faces to set to face normal", "Set flat normals on");
    };
    return spec;
}

CommandSpec BuildClearNormalsSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.clearNormals";
    spec.displayName = "Clear Normals";
    spec.description = "Removes stored authored normals from one explicit mesh.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_REQUIRES_WHOLE_MESH;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    spec.inputSchemaJson = Schema::Object({
        {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
    }, {"meshId"}, "Mesh whose authored normals will be removed.", false).Dump();
    spec.resultSchemaJson = NormalMutationResultSchema().Dump();

    spec.sampleInputJson = Json::Object({
        {"meshId", "/World/Body"},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        if (!RequireString(args, "meshId", meshId, err))
            return FailStructured(err);
        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        const MeshEdit meshEdit(host);
        const MeshKernels kernels(host);
        if (!kernels)
            return CommandOutcome::Fail("Host does not provide clay.mesh_kernels.");

        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Clear Normals",
            CLAY_MESH_EDIT_INTENT_GENERIC,
            CLAY_MESH_RENDER_FULL_REBUILD, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        ClayMeshNormalsParams params{};
        params.struct_size = sizeof(ClayMeshNormalsParams);
        params.op = static_cast<uint32_t>(CLAY_MESH_NORMALS_CLEAR);
        params.angle_degrees = 0.0f;

        auto clearRes = kernels.RecalculateNormals(session, params);
        if (!clearRes)
            return CommandOutcome::Fail(clearRes.Message().empty() ? "Clear normals failed" : clearRes.Message());

        const bool changed = (clearRes.Value().changed != CLAY_FALSE);
        if (changed) {
            auto commitRes = session.Commit();
            if (!commitRes)
                return CommandOutcome::Fail(commitRes.Message().empty() ? "Clear normals commit failed" : commitRes.Message());
        } else {
            session.Cancel();
        }

        Json canonical = Json::Object({{"meshId", meshId}});
        Json data = Json::Object({
            {"meshId", meshId},
            {"changed", changed},
        });
        return OkResult(data, canonical,
                        changed ? "Cleared normals - will regenerate from geometry"
                                : "Normals were already clear");
    };

    return spec;
}

CommandSpec BuildRecalculateNormalsSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.recalculateNormals";
    spec.displayName = "Recalculate Normals";
    spec.description = "Regenerates authored normals on one explicit mesh at an exact angle threshold.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_REQUIRES_WHOLE_MESH;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    spec.inputSchemaJson = Schema::Object({
        {"meshId", Schema::PrimObjectId("Explicit dynamic mesh ID.")},
        {"angleThreshold", Schema::Number("Auto-smooth threshold in degrees.", 0.0, 180.0)},
    }, {"meshId", "angleThreshold"},
       "Mesh and exact angle threshold for regenerated normals.", false).Dump();
    spec.resultSchemaJson = NormalMutationResultSchema().Dump();

    spec.sampleInputJson = Json::Object({
        {"meshId", "/World/Body"},
        {"angleThreshold", 30.0},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Body"},
        {"changed", true},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        double angleThreshold = 0.0;
        if (!RequireString(args, "meshId", meshId, err) ||
            !RequireNumber(args, "angleThreshold", angleThreshold, err)) {
            return FailStructured(err);
        }
        if (angleThreshold < 0.0 || angleThreshold > 180.0)
            return FailStructured("invalid_argument", "/angleThreshold", "angleThreshold must be in [0, 180].");
        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        const MeshEdit meshEdit(host);
        const MeshKernels kernels(host);
        if (!kernels)
            return CommandOutcome::Fail("Host does not provide clay.mesh_kernels.");

        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Recalculate Normals",
            CLAY_MESH_EDIT_INTENT_GENERIC,
            CLAY_MESH_RENDER_FULL_REBUILD, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        auto countsRes = session.GetCounts();
        if (!countsRes || countsRes.Value().face_count == 0u)
            return CommandOutcome::Fail("Mesh has no faces");

        ClayMeshNormalsParams params{};
        params.struct_size = sizeof(ClayMeshNormalsParams);
        params.op = static_cast<uint32_t>(CLAY_MESH_NORMALS_RECALCULATE);
        params.angle_degrees = static_cast<float>(angleThreshold);

        auto recalcRes = kernels.RecalculateNormals(session, params);
        if (!recalcRes)
            return CommandOutcome::Fail(recalcRes.Message().empty() ? "Recalculate normals failed" : recalcRes.Message());

        const bool changed = (recalcRes.Value().changed != CLAY_FALSE);
        if (changed) {
            auto commitRes = session.Commit();
            if (!commitRes)
                return CommandOutcome::Fail(commitRes.Message().empty() ? "Recalculate normals commit failed" : commitRes.Message());
        } else {
            session.Cancel();
        }

        Json canonical = Json::Object({
            {"meshId", meshId},
            {"angleThreshold", angleThreshold},
        });
        Json data = Json::Object({
            {"meshId", meshId},
            {"changed", changed},
        });
        return OkResult(
            data, canonical,
            changed ? ("Recalculated normals (angle threshold: " +
                       std::to_string(static_cast<int>(angleThreshold)) + " deg)")
                    : "Normals already match the requested recalculation");
    };

    return spec;
}

} // namespace

bool RegisterAlgorithmCleanNormalCommands(const HostContext& host,
                                          clay::ext::CommandRegistry& registry,
                                          std::string& outError) {
    CommandSpec specs[] = {
        BuildCleanSpec(host),
        BuildRetessellateSpec(host),
        BuildQuadrangulateSpec(host),
        BuildTriangulateSpec(host),
        BuildSmoothSpec(host),
        BuildMirrorSpec(host),
        BuildRemeshSpec(host),
        BuildReduceSpec(host),
        BuildRetopologizeSpec(host),
        BuildFlipNormalsSpec(host),
        BuildConformNormalsSpec(host),
        BuildSetNormalsAverageSpec(host),
        BuildSetNormalsFlatSpec(host),
        BuildClearNormalsSpec(host),
        BuildRecalculateNormalsSpec(host),
    };
    for (auto& spec : specs) {
        if (!RegisterCommandSpec(host, registry, std::move(spec), outError))
            return false;
    }
    return true;
}

bool RegisterAllModelingCommands(const HostContext& host,
                                 clay::ext::CommandRegistry& registry,
                                 std::string& outError) {
    return RegisterExtrudeInsetThicknessCommands(host, registry, outError) &&
           RegisterBevelBridgeFillPolyCommands(host, registry, outError) &&
           RegisterCutDeleteDuplicateMergeCommands(host, registry, outError) &&
           RegisterShapingSoftTransformCommands(host, registry, outError) &&
           RegisterAlgorithmCleanNormalCommands(host, registry, outError);
}

} // namespace clay::mesh_modeling
