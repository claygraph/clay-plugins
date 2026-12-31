#include "actions/ModelingActions.h"
#include "commands/ModelingCommandHelpers.h"

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace clay::mesh_modeling {
namespace {

using clay::ext::HostContext;
using clay::ext::Json;
using clay::ext::MeshEdit;
using clay::ext::MeshEditSession;
using clay::ext::Scene;
using clay::ext::UiActionParamSpec;
using clay::ext::UiActionProviderSpec;
using clay::ext::UiActionSpec;

constexpr const char* kMeshCleanerModalId = "mesh.cleaner";
constexpr const char* kRetessellateModalId = "mesh.retessellate.settings";
constexpr const char* kCombineMeshesModalId = "mesh.combine.skeletonChoice";

constexpr const char* kCategoryMesh = "Mesh";
constexpr const char* kCategoryCurves = "Curves";

constexpr const char* kGroupTopology = "Topology";
constexpr const char* kGroupShape = "Shape";
constexpr const char* kGroupSeparate = "Separate";
constexpr const char* kGroupWeld = "Weld";
constexpr const char* kGroupBooleans = "Booleans";
constexpr const char* kGroupNormals = "Normals";

struct MeshTargetInfo {
    std::string id;
    std::string name;
    bool isEditable = false;
};

struct CommandEntry {
    std::string id;
    Json args;
};

std::string ShortPrimName(std::string_view path) {
    if (path.empty())
        return {};
    const size_t slash = path.find_last_of('/');
    if (slash == std::string_view::npos || slash + 1u >= path.size())
        return std::string(path);
    return std::string(path.substr(slash + 1u));
}

bool QueryPrimMeshInfo(const HostContext& host,
                       std::string_view path,
                       MeshTargetInfo& outInfo) {
    if (path.empty())
        return false;
    const Scene scene(host);
    if (!scene.Available())
        return false;
    const std::string pathStr(path);
    auto rev = scene.GetPrimRevision(nullptr, pathStr.c_str());
    if (!rev || !rev.Value().isMesh)
        return false;
    outInfo.id = pathStr;
    outInfo.name = ShortPrimName(pathStr);
    outInfo.isEditable = rev.Value().isEditable;
    return true;
}

std::vector<MeshTargetInfo> CollectSelectedMeshes(const HostContext& host,
                                                  const ClayUiSelectionSnapshotView& snap) {
    std::vector<MeshTargetInfo> meshes;
    if (!snap.selected_prim_paths || snap.selected_count == 0u)
        return meshes;
    meshes.reserve(snap.selected_count);
    for (uint32_t i = 0; i < snap.selected_count; ++i) {
        const char* p = snap.selected_prim_paths[i];
        if (!p || !*p)
            continue;
        MeshTargetInfo info;
        if (QueryPrimMeshInfo(host, p, info))
            meshes.push_back(std::move(info));
    }
    return meshes;
}

bool HasMeshComponentSelection(const ClayUiSelectionSnapshotView& snap) noexcept {
    return snap.vertex_count > 0u || snap.edge_count > 0u || snap.face_count > 0u;
}

Json ParseDomainPayload(const ClayUiSelectionSnapshotView& snap) {
    Json payload = Json::Object();
    if (snap.domain_payload_json && *snap.domain_payload_json) {
        Json parsed;
        if (Json::Parse(snap.domain_payload_json, parsed) && parsed.IsObject())
            payload = std::move(parsed);
    }
    return payload;
}

Json DeferredStageSelectionArg(const char* kind) {
    return Json::Object({
        {"$clay.stageSelectionArgument", kind},
    });
}

Json DeferredCurrentStageComponentIds() {
    return DeferredStageSelectionArg("consumerIds");
}

Json DeferredCurrentStageTouchedFaceIds() {
    return DeferredStageSelectionArg("touchedFaceIds");
}

Json DeferredCurrentStageTouchedVertexIds() {
    return DeferredStageSelectionArg("touchedVertexIds");
}

Json DeferredCurrentStageFirstTouchedVertexId() {
    return DeferredStageSelectionArg("firstTouchedVertexId");
}

Json SingleMeshArgs(const std::string& meshId) {
    return Json::Object({
        {"meshId", meshId},
    });
}

Json MeshIdsArray(const std::vector<MeshTargetInfo>& meshes) {
    Json::ArrayType ids;
    ids.reserve(meshes.size());
    for (const auto& m : meshes)
        ids.emplace_back(m.id);
    return Json(std::move(ids));
}

Json CombineMeshArgs(const std::vector<MeshTargetInfo>& meshes) {
    return Json::Object({
        {"ids", MeshIdsArray(meshes)},
        {"name", "Combined"},
    });
}

Json MeshBooleanArgs(const std::vector<MeshTargetInfo>& meshes,
                     const MeshTargetInfo* activeMesh,
                     const char* operation) {
    const bool isUnion = (std::string_view(operation) == "union");
    bool activeInMeshes = false;
    if (activeMesh) {
        activeInMeshes = std::any_of(meshes.begin(), meshes.end(), [&](const MeshTargetInfo& m) {
            return m.id == activeMesh->id;
        });
    }

    Json::ArrayType ids;
    ids.reserve(meshes.size());
    if (!isUnion && activeMesh && activeInMeshes)
        ids.emplace_back(activeMesh->id);
    for (const auto& m : meshes) {
        if (!isUnion && activeMesh && m.id == activeMesh->id)
            continue;
        ids.emplace_back(m.id);
    }

    const MeshTargetInfo* nameSource = activeMesh ? activeMesh : (meshes.empty() ? nullptr : &meshes.front());
    return Json::Object({
        {"operation", operation},
        {"ids", Json(std::move(ids))},
        {"name", nameSource && !nameSource->name.empty()
                     ? (nameSource->name + "_" + operation)
                     : std::string("BooleanResult")},
    });
}

Json ResolveTouchedFaceIds(const HostContext& host,
                           const ClayUiSelectionSnapshotView& snap,
                           const std::string& meshId,
                           const Json& componentIds) {
    std::set<uint32_t> faceIds;
    const MeshEdit meshEdit(host);
    auto sessionRes = meshEdit.BeginEdit(
        meshId.c_str(), "InspectTouchedFaces",
        CLAY_MESH_EDIT_INTENT_GENERIC, CLAY_MESH_RENDER_NONE);
    if (sessionRes) {
        MeshEditSession& session = sessionRes.Value();
        for (const Json& v : componentIds.AsArray()) {
            if (!v.IsNumber() || v.AsDouble() < 0.0)
                continue;
            const uint32_t cid = static_cast<uint32_t>(std::llround(v.AsDouble()));
            if (snap.selection_mode == CLAY_SELECT_FACE) {
                if (session.IsAlive(CLAY_MESH_ELEM_FACE, cid))
                    faceIds.insert(cid);
            } else if (snap.selection_mode == CLAY_SELECT_EDGE) {
                for (uint32_t fid : session.GetEdgeFaces(cid))
                    faceIds.insert(fid);
            } else if (snap.selection_mode == CLAY_SELECT_VERTEX) {
                for (uint32_t fid : session.GetVertexFaces(cid))
                    faceIds.insert(fid);
            }
        }
        session.Cancel();
    }

    Json::ArrayType out;
    out.reserve(faceIds.size());
    for (uint32_t fid : faceIds)
        out.emplace_back(fid);
    return Json(std::move(out));
}

Json MeshComponentFaceArgs(const HostContext& host,
                           const ClayUiSelectionSnapshotView& snap,
                           const Json& domainPayload,
                           const std::string& meshId) {
    Json args = SingleMeshArgs(meshId);
    const Json* componentType = domainPayload.Get("componentType");
    const Json* componentIds = domainPayload.Get("consumerIds");
    if (!componentType || !componentType->IsString())
        return args;
    if (!componentIds) {
        args.Set("faceIds", DeferredCurrentStageTouchedFaceIds());
        return args;
    }
    if (!componentIds->IsArray() || componentIds->AsArray().empty())
        return args;
    args.Set("faceIds", ResolveTouchedFaceIds(host, snap, meshId, *componentIds));
    return args;
}

Json MergeVertexArgs(const ClayUiSelectionSnapshotView& snap,
                     const Json& domainPayload) {
    Json args = Json::Object({
        {"preserveTargetPosition", false},
        {"updateSelection", true},
    });
    if (const Json* meshId = domainPayload.Get("meshId"))
        args.Set("meshId", *meshId);

    if (snap.selection_mode == CLAY_SELECT_FACE || snap.selection_mode == CLAY_SELECT_EDGE) {
        args.Set("vertexIds", DeferredCurrentStageTouchedVertexIds());
        args.Set("targetVertexId", DeferredCurrentStageFirstTouchedVertexId());
    } else if (const Json* componentIds = domainPayload.Get("consumerIds")) {
        args.Set("vertexIds", *componentIds);
        if (componentIds->IsArray() && !componentIds->AsArray().empty())
            args.Set("targetVertexId", componentIds->AsArray().front());
    } else if (snap.selection_mode == CLAY_SELECT_VERTEX && snap.vertex_count > 0u) {
        args.Set("vertexIds", DeferredCurrentStageTouchedVertexIds());
        args.Set("targetVertexId", DeferredCurrentStageFirstTouchedVertexId());
    }
    return args;
}

Json CurveFromEdgeArgs(const ClayUiSelectionSnapshotView& snap,
                       const Json& domainPayload) {
    Json args = Json::Object({
        {"name", "EdgeCurve"},
    });
    if (const Json* meshId = domainPayload.Get("meshId"))
        args.Set("meshId", *meshId);
    if (const Json* componentIds = domainPayload.Get("consumerIds")) {
        args.Set("edgeIds", *componentIds);
    } else if (snap.selection_mode == CLAY_SELECT_EDGE && snap.edge_count > 0u) {
        args.Set("edgeIds", DeferredCurrentStageComponentIds());
    }
    return args;
}

Json FaceAlgorithmArgs(const std::string& meshId,
                       bool explicitFaces,
                       const Json* faceIds = nullptr) {
    Json args = Json::Object({
        {"meshId", meshId},
        {"scope", explicitFaces ? "faces" : "all"},
    });
    if (faceIds && faceIds->IsArray() && !faceIds->AsArray().empty())
        args.Set("faceIds", *faceIds);
    else if (explicitFaces)
        args.Set("faceIds", DeferredCurrentStageComponentIds());
    return args;
}

std::vector<CommandEntry> BuildFaceAlgorithmCommands(const ClayUiSelectionSnapshotView& snap,
                                                     const Json& domainPayload,
                                                     const std::vector<MeshTargetInfo>& meshes,
                                                     const MeshTargetInfo* activeMesh,
                                                     const char* commandId) {
    std::vector<CommandEntry> cmds;
    const Json* componentIds = domainPayload.Get("consumerIds");
    const bool explicitFaces = (snap.selection_mode == CLAY_SELECT_FACE && snap.face_count > 0u);
    if (explicitFaces) {
        if (activeMesh && std::any_of(meshes.begin(), meshes.end(), [&](const MeshTargetInfo& m) {
                return m.id == activeMesh->id;
            })) {
            cmds.push_back({commandId, FaceAlgorithmArgs(activeMesh->id, true, componentIds)});
        }
        return cmds;
    }
    cmds.reserve(meshes.size());
    for (const auto& m : meshes)
        cmds.push_back({commandId, FaceAlgorithmArgs(m.id, false)});
    return cmds;
}

std::vector<CommandEntry> BuildSeparateCommands(const HostContext& host,
                                                const ClayUiSelectionSnapshotView& snap,
                                                const Json& domainPayload,
                                                const std::vector<MeshTargetInfo>& meshes,
                                                const MeshTargetInfo* activeMesh) {
    if (HasMeshComponentSelection(snap) && snap.selection_mode != CLAY_SELECT_OBJECT) {
        if (activeMesh && activeMesh->isEditable) {
            return {{"mesh.separate", MeshComponentFaceArgs(host, snap, domainPayload, activeMesh->id)}};
        }
        return {};
    }
    std::vector<CommandEntry> cmds;
    cmds.reserve(meshes.size());
    for (const auto& m : meshes)
        cmds.push_back({"mesh.separate", SingleMeshArgs(m.id)});
    return cmds;
}

std::vector<CommandEntry> BuildNormalAlgorithmCommands(const ClayUiSelectionSnapshotView& snap,
                                                       const Json& domainPayload,
                                                       const std::vector<MeshTargetInfo>& meshes,
                                                       const MeshTargetInfo* activeMesh,
                                                       const char* commandId) {
    const Json* componentIds = domainPayload.Get("consumerIds");
    const bool explicitComponents =
        snap.selection_mode != CLAY_SELECT_OBJECT && HasMeshComponentSelection(snap);
    if (explicitComponents) {
        if (!activeMesh || std::none_of(meshes.begin(), meshes.end(), [&](const MeshTargetInfo& m) {
                return m.id == activeMesh->id;
            })) {
            return {};
        }
        const char* scope = nullptr;
        const char* idsKey = nullptr;
        switch (snap.selection_mode) {
            case CLAY_SELECT_FACE:
                scope = "faces";
                idsKey = "faceIds";
                break;
            case CLAY_SELECT_EDGE:
                scope = "edges";
                idsKey = "edgeIds";
                break;
            case CLAY_SELECT_VERTEX:
                scope = "vertices";
                idsKey = "vertexIds";
                break;
            default:
                break;
        }
        if (!scope || !idsKey)
            return {};
        Json args = Json::Object({
            {"meshId", activeMesh->id},
            {"scope", scope},
        });
        args.Set(idsKey, componentIds ? *componentIds : DeferredCurrentStageComponentIds());
        return {{commandId, std::move(args)}};
    }

    std::vector<CommandEntry> cmds;
    cmds.reserve(meshes.size());
    for (const auto& m : meshes)
        cmds.push_back({commandId, FaceAlgorithmArgs(m.id, false)});
    return cmds;
}

UiActionSpec MakeCommandAction(std::string id,
                               std::string label,
                               std::string category,
                               std::string group,
                               std::string description,
                               std::string commandId,
                               int32_t order,
                               bool enabled = true,
                               std::string disabledReason = {},
                               std::string argsJson = "{}") {
    UiActionSpec a;
    a.id = std::move(id);
    a.label = std::move(label);
    a.category = std::move(category);
    a.group = std::move(group);
    a.description = std::move(description);
    a.order = order;
    a.enabled = enabled;
    a.disabledReason = std::move(disabledReason);
    a.intentKind = CLAY_ACTION_INTENT_COMMAND;
    a.commandId = std::move(commandId);
    a.argsJson = std::move(argsJson);
    return a;
}

UiActionSpec MakeDeferredAction(std::string id,
                                std::string label,
                                std::string category,
                                std::string group,
                                std::string description,
                                std::string commandId,
                                int32_t order) {
    UiActionSpec a;
    a.id = std::move(id);
    a.label = std::move(label);
    a.category = std::move(category);
    a.group = std::move(group);
    a.description = std::move(description);
    a.order = order;
    a.enabled = true;
    a.intentKind = CLAY_ACTION_INTENT_DEFERRED_COMMAND_LIST;
    a.commandId = std::move(commandId);
    return a;
}

UiActionSpec MakeToolAction(std::string id,
                            std::string label,
                            std::string category,
                            std::string group,
                            std::string description,
                            std::string toolId,
                            int32_t order,
                            bool enabled = true,
                            std::string disabledReason = {}) {
    UiActionSpec a;
    a.id = std::move(id);
    a.label = std::move(label);
    a.category = std::move(category);
    a.group = std::move(group);
    a.description = std::move(description);
    a.order = order;
    a.enabled = enabled;
    a.disabledReason = std::move(disabledReason);
    a.intentKind = CLAY_ACTION_INTENT_TOOL;
    a.toolId = std::move(toolId);
    return a;
}

UiActionSpec MakeModalAction(std::string id,
                             std::string label,
                             std::string category,
                             std::string group,
                             std::string description,
                             std::string modalId,
                             int32_t order,
                             bool enabled = true,
                             std::string disabledReason = {},
                             std::string argsJson = "{}") {
    UiActionSpec a;
    a.id = std::move(id);
    a.label = std::move(label);
    a.category = std::move(category);
    a.group = std::move(group);
    a.description = std::move(description);
    a.order = order;
    a.enabled = enabled;
    a.disabledReason = std::move(disabledReason);
    a.intentKind = CLAY_ACTION_INTENT_MODAL;
    a.modalId = std::move(modalId);
    a.argsJson = std::move(argsJson);
    return a;
}

void AddBooleanNameParam(UiActionSpec& action, const Json& args) {
    const std::string defaultName = args.String("name", "BooleanResult");
    UiActionParamSpec p;
    p.id = "name";
    p.label = "Result Name";
    p.type = CLAY_ACTION_PARAM_STRING;
    p.defaultValueJson = Json(defaultName).Dump();
    p.required = true;
    p.section = "Output";
    p.tooltip = "Name of the resulting boolean mesh prim.";
    action.parameters.push_back(std::move(p));
}

void CollectModelingActions(const HostContext& host,
                            const ClayUiSelectionSnapshotView& snap,
                            std::vector<UiActionSpec>& out) {
    if (!snap.domain_id || std::string_view(snap.domain_id) != "stage")
        return;

    const std::vector<MeshTargetInfo> meshes = CollectSelectedMeshes(host, snap);
    MeshTargetInfo activeMeshInfo;
    const bool hasActiveMesh =
        snap.active_prim_path && *snap.active_prim_path &&
        QueryPrimMeshInfo(host, snap.active_prim_path, activeMeshInfo);
    const MeshTargetInfo* activeMesh = hasActiveMesh ? &activeMeshInfo : nullptr;

    if (!meshes.empty() || activeMesh != nullptr) {
        out.push_back(MakeModalAction(
            kMeshCleanerModalId, "Clean", kCategoryMesh, kGroupTopology,
            "Inspect and remove zero-area faces, safe duplicate faces, and isolated vertices from selected meshes.",
            kMeshCleanerModalId, 365));
    }
    if (meshes.empty())
        return;

    const Json domainPayload = ParseDomainPayload(snap);
    const bool componentSelection =
        HasMeshComponentSelection(snap) && snap.selection_mode != CLAY_SELECT_OBJECT;

    if (componentSelection) {
        out.push_back(MakeToolAction(
            "mesh.circularize.tool", "Circularize", kCategoryMesh, kGroupShape,
            "Blend selected vertices, edges or faces onto a fitted circle.",
            "circularize", 360));
        out.push_back(MakeToolAction(
            "mesh.straighten.tool", "Straighten", kCategoryMesh, kGroupShape,
            "Blend selected vertices, edges or faces onto a best-fit line.",
            "straighten", 361));
        out.push_back(MakeToolAction(
            "mesh.relax.tool", "Relax", kCategoryMesh, kGroupShape,
            "Smooth selected vertices, edges or faces without adding polygons.",
            "relax", 362));
        out.push_back(MakeToolAction(
            "mesh.redistribute.tool", "Redistribute", kCategoryMesh, kGroupShape,
            "Evenly space vertices along selected edge paths; keep endpoints and junctions fixed.",
            "redistribute", 363));
    }

    out.push_back(MakeDeferredAction(
        "mesh.quadrangulate", "Quadrangulate", kCategoryMesh, kGroupTopology,
        "Join eligible triangle pairs into quad faces. Other faces stay unchanged.",
        "mesh.quadrangulate", 240));
    out.push_back(MakeDeferredAction(
        "mesh.triangulate", "Triangulate", kCategoryMesh, kGroupTopology,
        "Split polygon faces into triangles. Existing triangles stay unchanged.",
        "mesh.triangulate", 241));
    out.push_back(MakeModalAction(
        kRetessellateModalId, "Retessellate", kCategoryMesh, kGroupTopology,
        "Rebuild planar regions with even triangles while preserving shape and seams.",
        kRetessellateModalId, 242));
    out.push_back(MakeDeferredAction(
        "mesh.smooth", "Subdivide & Smooth", kCategoryMesh, kGroupTopology,
        "Subdivide faces once and smooth the result.",
        "mesh.smooth", 250));

    out.push_back(MakeDeferredAction(
        "mesh.separate", "Separate", kCategoryMesh, kGroupSeparate,
        "Move selected faces into a new mesh and remove them from the original. "
        "With no component selection, separate all disconnected islands.",
        "mesh.separate", 260));
    out.push_back(MakeModalAction(
        "mesh.combine", "Combine", kCategoryMesh, kGroupSeparate,
        "Combine meshes without welding. Preserve weights and choose where to merge differing skeletons.",
        kCombineMeshesModalId, 270,
        meshes.size() > 1u,
        meshes.size() > 1u ? std::string{} : std::string("Select multiple meshes"),
        CombineMeshArgs(meshes).Dump()));

    const bool canCopyComponents = componentSelection && activeMesh && activeMesh->isEditable;
    const bool meshOnlyObjectSelection = (meshes.size() == static_cast<size_t>(snap.selected_count));

    if (canCopyComponents) {
        out.push_back(MakeCommandAction(
            "mesh.duplicateFaces", "Duplicate Faces", kCategoryMesh, kGroupSeparate,
            "Copy faces touched by the selected components into the same mesh.",
            "mesh.duplicateFaces", 274, true, {},
            MeshComponentFaceArgs(host, snap, domainPayload, activeMesh->id).Dump()));
    }

    if (componentSelection || meshOnlyObjectSelection) {
        if (componentSelection) {
            out.push_back(MakeCommandAction(
                "prim.duplicate", "Separate Copy", kCategoryMesh, kGroupSeparate,
                "Copy faces touched by the component selection into a new mesh. The original mesh is unchanged.",
                "mesh.copyToNew", 275,
                canCopyComponents,
                canCopyComponents ? std::string{} : std::string("No active dynamic mesh"),
                canCopyComponents
                    ? MeshComponentFaceArgs(host, snap, domainPayload, activeMesh->id).Dump()
                    : std::string("{}")));
        } else {
            out.push_back(MakeCommandAction(
                "prim.duplicate", "Separate Copy", kCategoryMesh, kGroupSeparate,
                "Duplicate the selected mesh objects. The originals are unchanged.",
                "scene.duplicateObjects", 275, true, {},
                Json::Object({{"ids", MeshIdsArray(meshes)}}).Dump()));
        }
    }

    const bool twoMeshes = (meshes.size() == 2u);
    {
        const Json unionArgs = MeshBooleanArgs(meshes, activeMesh, "union");
        UiActionSpec act = MakeCommandAction(
            "mesh.boolean.union", "Union", kCategoryMesh, kGroupBooleans,
            "Fuse selected meshes in selection order. Replaces the originals; mesh attributes may be lost.",
            "mesh.boolean", 280,
            meshes.size() >= 2u,
            meshes.size() >= 2u ? std::string{} : std::string("Select at least two meshes"),
            unionArgs.Dump());
        AddBooleanNameParam(act, unionArgs);
        out.push_back(std::move(act));
    }
    {
        const Json diffArgs = MeshBooleanArgs(meshes, activeMesh, "difference");
        UiActionSpec act = MakeCommandAction(
            "mesh.boolean.difference", "Difference", kCategoryMesh, kGroupBooleans,
            "Cut the second selected mesh out of the active mesh. Replaces both originals; mesh attributes may be lost.",
            "mesh.boolean", 281,
            twoMeshes,
            twoMeshes ? std::string{} : std::string("Select exactly two meshes"),
            diffArgs.Dump());
        AddBooleanNameParam(act, diffArgs);
        out.push_back(std::move(act));
    }
    {
        const Json interArgs = MeshBooleanArgs(meshes, activeMesh, "intersection");
        UiActionSpec act = MakeCommandAction(
            "mesh.boolean.intersect", "Intersect", kCategoryMesh, kGroupBooleans,
            "Keep only the volume shared by two mesh objects. Replaces both originals; mesh attributes may be lost.",
            "mesh.boolean", 282,
            twoMeshes,
            twoMeshes ? std::string{} : std::string("Select exactly two meshes"),
            interArgs.Dump());
        AddBooleanNameParam(act, interArgs);
        out.push_back(std::move(act));
    }

    const bool componentMeshContext =
        snap.selection_mode != CLAY_SELECT_OBJECT && (activeMesh != nullptr || meshes.size() == 1u);

    if (componentSelection && snap.selection_mode == CLAY_SELECT_EDGE) {
        out.push_back(MakeToolAction(
            "mesh.bevel.tool", "Bevel", kCategoryMesh, kGroupTopology,
            "Open the Bevel tool to round or chamfer the selected edges.",
            "bevel", 350));

        UiActionSpec curveFromEdge = MakeCommandAction(
            "curve.createFromEdge", "Curve from Edges", kCategoryCurves, {},
            "Create a linear curve from each connected chain of selected edges. The mesh is unchanged.",
            "curve.createFromMeshEdges", 351, true, {},
            CurveFromEdgeArgs(snap, domainPayload).Dump());
        UiActionParamSpec nameParam;
        nameParam.id = "name";
        nameParam.label = "Curve Name";
        nameParam.type = CLAY_ACTION_PARAM_STRING;
        nameParam.defaultValueJson = Json("EdgeCurve").Dump();
        nameParam.required = true;
        nameParam.section = "Output";
        nameParam.tooltip = "Base name for the created edge curve prims.";
        curveFromEdge.parameters.push_back(std::move(nameParam));
        out.push_back(std::move(curveFromEdge));
    }

    const bool mergeSelection =
        (snap.selection_mode == CLAY_SELECT_FACE && snap.face_count > 0u) ||
        (snap.selection_mode == CLAY_SELECT_EDGE && snap.edge_count > 0u) ||
        (snap.selection_mode == CLAY_SELECT_VERTEX && snap.vertex_count > 0u);
    if (mergeSelection) {
        const bool mergeEnabled = (snap.selection_mode != CLAY_SELECT_VERTEX || snap.vertex_count >= 2u);
        UiActionSpec mergeVertices = MakeCommandAction(
            "mesh.mergeVertices", "Merge Center", kCategoryMesh, kGroupWeld,
            "Weld the vertices of the selected components into one vertex at their average position.",
            "mesh.mergeVertices", 360,
            mergeEnabled,
            mergeEnabled ? std::string{} : std::string("Select at least two vertices"),
            MergeVertexArgs(snap, domainPayload).Dump());

        UiActionParamSpec preserveParam;
        preserveParam.id = "preserveTargetPosition";
        preserveParam.label = "Keep Target Position";
        preserveParam.type = CLAY_ACTION_PARAM_BOOL;
        preserveParam.defaultValueJson = "false";
        preserveParam.section = "Options";
        preserveParam.tooltip = "Weld into the first selected vertex's position instead of the set average.";
        mergeVertices.parameters.push_back(std::move(preserveParam));

        UiActionParamSpec selectParam;
        selectParam.id = "updateSelection";
        selectParam.label = "Select Merged Vertex";
        selectParam.type = CLAY_ACTION_PARAM_BOOL;
        selectParam.defaultValueJson = "true";
        selectParam.section = "Options";
        selectParam.tooltip = "Replace the current component selection with the surviving welded vertex.";
        mergeVertices.parameters.push_back(std::move(selectParam));

        out.push_back(std::move(mergeVertices));
    }

    if (componentMeshContext) {
        const bool threshEnabled =
            mergeSelection && (snap.selection_mode != CLAY_SELECT_VERTEX || snap.vertex_count >= 2u);
        out.push_back(MakeToolAction(
            "mesh.mergeThreshold", "Merge Threshold", kCategoryMesh, kGroupWeld,
            "Open Merge Threshold to weld vertices from selected vertices, edges or faces within a chosen distance.",
            "mergeThreshold", 361,
            threshEnabled,
            threshEnabled ? std::string{} : std::string("Select at least two vertices")));
    }

    if (snap.selection_mode == CLAY_SELECT_OBJECT || componentSelection) {
        out.push_back(MakeDeferredAction(
            "mesh.normalConform", "Conform", kCategoryMesh, kGroupNormals,
            "Make connected faces use consistent winding so their normals point the same way.",
            "mesh.conformNormals", 290));
        out.push_back(MakeDeferredAction(
            "mesh.normalFlip", "Flip", kCategoryMesh, kGroupNormals,
            "Reverse the selected faces so their normals point the opposite way.",
            "mesh.flipNormals", 291));
        out.push_back(MakeDeferredAction(
            "mesh.normalAverage", "Average", kCategoryMesh, kGroupNormals,
            "Create smooth shading by averaging normals across the selected region.",
            "mesh.setNormalsAverage", 292));
        out.push_back(MakeDeferredAction(
            "mesh.normalFlat", "Flat", kCategoryMesh, kGroupNormals,
            "Create faceted shading by giving each face its own normals.",
            "mesh.setNormalsFlat", 293));
    }
}

bool PrepareModelingCommands(const HostContext& host,
                             std::string_view actionId,
                             const ClayUiSelectionSnapshotView& snap,
                             std::string& outCommandsJson,
                             std::string& outError) {
    const std::vector<MeshTargetInfo> meshes = CollectSelectedMeshes(host, snap);
    MeshTargetInfo activeMeshInfo;
    const bool hasActiveMesh =
        snap.active_prim_path && *snap.active_prim_path &&
        QueryPrimMeshInfo(host, snap.active_prim_path, activeMeshInfo);
    const MeshTargetInfo* activeMesh = hasActiveMesh ? &activeMeshInfo : nullptr;
    const Json domainPayload = ParseDomainPayload(snap);

    std::vector<CommandEntry> cmds;
    if (actionId == "mesh.quadrangulate") {
        cmds = BuildFaceAlgorithmCommands(snap, domainPayload, meshes, activeMesh, "mesh.quadrangulate");
    } else if (actionId == "mesh.triangulate") {
        cmds = BuildFaceAlgorithmCommands(snap, domainPayload, meshes, activeMesh, "mesh.triangulate");
    } else if (actionId == "mesh.smooth") {
        cmds = BuildFaceAlgorithmCommands(snap, domainPayload, meshes, activeMesh, "mesh.smooth");
    } else if (actionId == "mesh.separate") {
        cmds = BuildSeparateCommands(host, snap, domainPayload, meshes, activeMesh);
    } else if (actionId == "mesh.normalConform") {
        cmds = BuildNormalAlgorithmCommands(snap, domainPayload, meshes, activeMesh, "mesh.conformNormals");
    } else if (actionId == "mesh.normalFlip") {
        cmds = BuildNormalAlgorithmCommands(snap, domainPayload, meshes, activeMesh, "mesh.flipNormals");
    } else if (actionId == "mesh.normalAverage") {
        cmds = BuildNormalAlgorithmCommands(snap, domainPayload, meshes, activeMesh, "mesh.setNormalsAverage");
    } else if (actionId == "mesh.normalFlat") {
        cmds = BuildNormalAlgorithmCommands(snap, domainPayload, meshes, activeMesh, "mesh.setNormalsFlat");
    } else {
        outError = "Unsupported prepared action ID.";
        return false;
    }

    if (cmds.empty()) {
        outError = "No eligible mesh targets.";
        return false;
    }

    Json::ArrayType items;
    items.reserve(cmds.size());
    for (auto& c : cmds) {
        items.push_back(Json::Object({
            {"id", std::move(c.id)},
            {"args", std::move(c.args)},
        }));
    }
    outCommandsJson = Json(std::move(items)).Dump();
    return true;
}

} // namespace

bool RegisterModelingActions(const HostContext& host,
                             clay::ext::UiRegistry& ui,
                             std::string& outError) {
    UiActionProviderSpec spec;
    spec.providerId = "clay.mesh_modeling.actions";
    spec.order = 200;
    spec.collect = [host](const ClayUiSelectionSnapshotView& snap, std::vector<UiActionSpec>& out) {
        CollectModelingActions(host, snap, out);
    };
    spec.preparedActionIds = {
        "mesh.quadrangulate",
        "mesh.triangulate",
        "mesh.smooth",
        "mesh.separate",
        "mesh.normalConform",
        "mesh.normalFlip",
        "mesh.normalAverage",
        "mesh.normalFlat",
    };
    spec.prepareCommands = [host](std::string_view actionId,
                                  const ClayUiSelectionSnapshotView& snap,
                                  std::string& outCommandsJson,
                                  std::string& outErrorMsg) -> bool {
        return PrepareModelingCommands(host, actionId, snap, outCommandsJson, outErrorMsg);
    };
    return ui.RegisterActionProvider(host, std::move(spec), outError);
}

} // namespace clay::mesh_modeling
