#include "SelectionCommands.h"

#include "MeshTopologyUtil.h"
#include "SelectionStateUtil.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <unordered_set>
#include <vector>

namespace clay::selection_tools {

using clay::ext::BasisCurvesData;
using clay::ext::CommandOutcome;
using clay::ext::CommandRegistry;
using clay::ext::CommandSpec;
using clay::ext::Curves;
using clay::ext::HostContext;
using clay::ext::Json;
using clay::ext::Mat4;
using clay::ext::MeshEdit;
using clay::ext::MeshEditSession;
using clay::ext::Result;
using clay::ext::Scene;
using clay::ext::Selection;
using clay::ext::Vec2;
using clay::ext::Vec3;
namespace schema = clay::ext::schema;

namespace {

std::mutex gCameraMutex;
bool gHasLastCamera = false;
ClayViewportCamera gLastCamera{};

constexpr int64_t kUInt32Max = 4294967295LL;
constexpr int64_t kMaxComponentCount = 1048576LL;

Json SchemaNull() {
    return Json::Object({{"type", "null"}});
}

Json SchemaConstString(std::string value) {
    return Json::Object({{"type", "string"}, {"const", std::move(value)}});
}

Json SchemaOneOf(std::initializer_list<Json> variants) {
    Json arr = Json::Array();
    for (const Json& v : variants) arr.Push(v);
    return Json::Object({{"oneOf", std::move(arr)}});
}

Json ComponentIdSchema(std::string_view desc = "Stable component ID.") {
    return schema::Int(0, kUInt32Max, desc);
}

Json SelectionAlgorithmResultSchema() {
    return schema::Object({
        {"meshId", schema::PrimPath("Resolved mesh target.")},
        {"componentType", schema::Enum({"face", "edge", "vertex"})},
        {"selectedIds", schema::Array(
            ComponentIdSchema(),
            "Complete resulting component selection.", 0, kMaxComponentCount)},
        {"selectedCount", schema::Int(0, kMaxComponentCount, "Number of selected components.")},
        {"changed", schema::Bool()},
    }, {"meshId", "componentType", "selectedIds", "selectedCount", "changed"});
}

CommandOutcome MakeOutcome(Json resultData,
                           Json canonicalParams,
                           std::vector<uint8_t> undoPayload = {},
                           ClayCommandUndoMode undoMode = CLAY_CMD_UNDO_PLUGIN_ONLY,
                           std::string statusMessage = {}) {
    CommandOutcome outcome = CommandOutcome::Ok(
        resultData.Dump(), std::move(undoPayload), undoMode);
    outcome.canonicalParamsJson = canonicalParams.Dump();
    if (!statusMessage.empty()) {
        outcome.statusMessage = std::move(statusMessage);
        outcome.statusSeverity = CLAY_SEVERITY_INFO;
    }
    return outcome;
}

Result<void> ApplyUndoPayload(const HostContext& host,
                              ClayCommandContext* ctx,
                              std::span<const uint8_t> payload,
                              bool isRedo) {
    if (payload.empty())
        return Result<void>::Success();
    SelectionSnapshotData before, after;
    ClaySelectionSnapshotHandle beforeToken = CLAY_INVALID_HANDLE;
    ClaySelectionSnapshotHandle afterToken = CLAY_INVALID_HANDLE;
    if (!DecodeUndoPair(payload, before, after, &beforeToken, &afterToken)) {
        return Result<void>::Fail(CLAY_ERR_INVALID_ARGUMENT, "Invalid selection undo payload.");
    }
    const Selection selection(host);
    if (!selection) {
        return Result<void>::Fail(CLAY_ERR_UNSUPPORTED, "Host does not provide clay.selection.");
    }
    const ClaySelectionSnapshotHandle targetToken = isRedo ? afterToken : beforeToken;
    if (targetToken != CLAY_INVALID_HANDLE && selection.Raw()->restore_snapshot &&
        selection.Raw()->restore_snapshot(ctx, targetToken) == CLAY_OK) {
        return Result<void>::Success();
    }
    if (!ApplySelectionSnapshot(selection, ctx, isRedo ? after : before)) {
        return Result<void>::Fail(
            CLAY_ERR_UNKNOWN,
            isRedo ? "Failed to redo selection state." : "Failed to undo selection state.");
    }
    return Result<void>::Success();
}

std::vector<uint8_t> FinalizeSnapshotUndo(const Selection& selection,
                                          ClayCommandContext* ctx,
                                          clay::ext::SelectionSnapshot& beforeSnap,
                                          const SelectionSnapshotData& before,
                                          const SelectionSnapshotData& after,
                                          bool changed) {
    if (!changed) {
        beforeSnap.Reset();
        return {};
    }
    ClaySelectionSnapshotHandle beforeToken = CLAY_INVALID_HANDLE;
    ClaySelectionSnapshotHandle afterToken = CLAY_INVALID_HANDLE;
    if (beforeSnap.Valid()) {
        clay::ext::SelectionSnapshot afterSnap = selection.CaptureSnapshot(ctx);
        if (afterSnap.Valid()) {
            beforeToken = beforeSnap.Release();
            afterToken = afterSnap.Release();
            TrackSnapshotToken(beforeToken);
            TrackSnapshotToken(afterToken);
        } else {
            beforeSnap.Reset();
        }
    }
    return EncodeUndoPair(before, after, beforeToken, afterToken);
}

bool ParseJsonArgsObject(std::string_view argsJson,
                         Json& outObj,
                         CommandOutcome& outFail) {
    std::string parseErr;
    const std::string_view src = argsJson.empty() ? std::string_view("{}") : argsJson;
    if (!Json::Parse(src, outObj, &parseErr) || !outObj.IsObject()) {
        outFail = CommandOutcome::Fail(
            parseErr.empty() ? "Command arguments must be a JSON object." : parseErr,
            "invalid_arguments", "/");
        return false;
    }
    return true;
}

bool RequireStringField(const Json& obj,
                        std::string_view key,
                        std::string& out,
                        CommandOutcome& outFail) {
    const Json* v = obj.Get(key);
    if (!v) {
        outFail = CommandOutcome::Fail(
            "Missing required string field '" + std::string(key) + "'.",
            "missing_required", "/" + std::string(key));
        return false;
    }
    if (!v->IsString()) {
        outFail = CommandOutcome::Fail(
            "Expected a string value.",
            "invalid_type", "/" + std::string(key));
        return false;
    }
    out = v->AsString();
    return true;
}

bool ValidateUniqueAndAliveComponents(const MeshEditSession& session,
                                      ClaySelectionMode mode,
                                      const std::vector<uint32_t>& rawIds,
                                      std::vector<uint32_t>& outIds,
                                      const std::string& pathRoot,
                                      CommandOutcome& outFail) {
    outIds.clear();
    outIds.reserve(rawIds.size());
    std::set<uint32_t> unique;
    const ClayMeshElementKind elemKind =
        (mode == CLAY_SELECT_FACE) ? CLAY_MESH_ELEM_FACE
        : (mode == CLAY_SELECT_EDGE) ? CLAY_MESH_ELEM_EDGE
                                     : CLAY_MESH_ELEM_VERTEX;
    for (size_t i = 0; i < rawIds.size(); ++i) {
        const uint32_t id = rawIds[i];
        if (!unique.insert(id).second) {
            outFail = CommandOutcome::Fail(
                "Component IDs must be unique.",
                "duplicate_target", pathRoot + "/" + std::to_string(i));
            return false;
        }
        if (id == CLAY_INVALID_INDEX || !session.IsAlive(elemKind, id)) {
            outFail = CommandOutcome::Fail(
                std::string("Component ID does not identify a live ") +
                    ComponentTypeToken(mode) + " on the target mesh.",
                "stale_component", pathRoot + "/" + std::to_string(i));
            return false;
        }
        outIds.push_back(id);
    }
    return true;
}

struct AlgorithmArgs {
    std::string meshId;
    std::string componentType;
    ClaySelectionMode mode = CLAY_SELECT_FACE;
    std::vector<uint32_t> seedIds;
    std::string operation;
    std::vector<uint32_t> baseIds;
    Json rawObject;
};

bool ParseAlgorithmArgs(std::string_view argsJson,
                        bool allowEmptySeeds,
                        bool edgeOrVertexOnly,
                        bool requireFloodFields,
                        AlgorithmArgs& out,
                        CommandOutcome& outFail) {
    if (!ParseJsonArgsObject(argsJson, out.rawObject, outFail))
        return false;
    if (!RequireStringField(out.rawObject, "meshId", out.meshId, outFail))
        return false;
    if (!RequireStringField(out.rawObject, "componentType", out.componentType, outFail))
        return false;
    if (!ParseComponentTypeToken(out.componentType, out.mode)) {
        outFail = CommandOutcome::Fail(
            "componentType must be face, edge, or vertex.",
            "invalid_enum", "/componentType");
        return false;
    }
    if (edgeOrVertexOnly && out.mode == CLAY_SELECT_FACE) {
        outFail = CommandOutcome::Fail(
            "selection.loop supports only edge or vertex componentType.",
            "invalid_enum", "/componentType");
        return false;
    }
    const Json* seedsVal = out.rawObject.Get("seedIds");
    if (!seedsVal) {
        outFail = CommandOutcome::Fail(
            "Missing required field 'seedIds'.",
            "missing_required", "/seedIds");
        return false;
    }
    std::string code, path, msg;
    if (!ParseStrictUInt32Array(*seedsVal, "/seedIds", out.seedIds, code, path, msg)) {
        outFail = CommandOutcome::Fail(std::move(msg), std::move(code), std::move(path));
        return false;
    }
    if (!allowEmptySeeds && out.seedIds.empty()) {
        outFail = CommandOutcome::Fail(
            "seedIds must contain at least one component ID.",
            "invalid_length", "/seedIds");
        return false;
    }
    if (requireFloodFields) {
        if (!RequireStringField(out.rawObject, "operation", out.operation, outFail))
            return false;
        if (out.operation != "replace" && out.operation != "add" &&
            out.operation != "subtract" && out.operation != "toggle") {
            outFail = CommandOutcome::Fail(
                "operation must be replace, add, subtract, or toggle.",
                "invalid_enum", "/operation");
            return false;
        }
        const Json* baseVal = out.rawObject.Get("baseIds");
        if (!baseVal) {
            outFail = CommandOutcome::Fail(
                "Missing required field 'baseIds'.",
                "missing_required", "/baseIds");
            return false;
        }
        if (!ParseStrictUInt32Array(*baseVal, "/baseIds", out.baseIds, code, path, msg)) {
            outFail = CommandOutcome::Fail(std::move(msg), std::move(code), std::move(path));
            return false;
        }
    }
    return true;
}

template <typename ComputeFn>
CommandOutcome RunSelectionAlgorithm(const HostContext& host,
                                     ClayCommandContext* ctx,
                                     std::string_view argsJson,
                                     bool allowEmptySeeds,
                                     bool edgeOrVertexOnly,
                                     bool requireFloodFields,
                                     ComputeFn&& computeSelectedIds) {
    AlgorithmArgs args;
    CommandOutcome fail;
    if (!ParseAlgorithmArgs(argsJson, allowEmptySeeds, edgeOrVertexOnly, requireFloodFields, args, fail))
        return fail;

    const Selection selection(host);
    const MeshEdit meshEdit(host);
    if (!selection || !meshEdit) {
        return CommandOutcome::Fail(
            "Required host interfaces (clay.selection / clay.mesh_edit) unavailable.",
            "unsupported");
    }

    auto sessionRes = meshEdit.BeginEdit(
        args.meshId.c_str(), "SelectionQuery",
        CLAY_MESH_EDIT_INTENT_GENERIC, CLAY_MESH_RENDER_NONE, ctx);
    if (!sessionRes || !sessionRes.Value()) {
        return CommandOutcome::Fail(
            "meshId does not identify an editable mesh.",
            "invalid_target", "/meshId");
    }
    MeshEditSession session = std::move(sessionRes.Value());

    std::vector<uint32_t> validatedSeeds;
    if (!ValidateUniqueAndAliveComponents(session, args.mode, args.seedIds, validatedSeeds, "/seedIds", fail))
        return fail;

    std::vector<uint32_t> validatedBase;
    if (!args.baseIds.empty() &&
        !ValidateUniqueAndAliveComponents(session, args.mode, args.baseIds, validatedBase, "/baseIds", fail)) {
        return fail;
    }

    MeshTopologyCache topo;
    if (!topo.Load(session)) {
        return CommandOutcome::Fail("Failed to read mesh topology for selection operation.");
    }
    session.Cancel();

    const SelectionSnapshotData before = CaptureSelectionSnapshot(selection, ctx);
    clay::ext::SelectionSnapshot beforeSnap = selection.CaptureSnapshot(ctx);

    std::vector<uint32_t> computed = computeSelectedIds(topo, args, validatedSeeds, validatedBase);
    std::sort(computed.begin(), computed.end());
    computed.erase(std::unique(computed.begin(), computed.end()), computed.end());

    SelectionSnapshotData target{};
    target.mode = args.mode;
    target.activeObject = args.meshId;
    target.selectedObjects = {args.meshId};
    target.selectedObjectOrder = {args.meshId};
    if (args.mode == CLAY_SELECT_FACE)
        target.selectedFaces = computed;
    else if (args.mode == CLAY_SELECT_EDGE)
        target.selectedEdges = computed;
    else
        target.selectedVertices = computed;

    if (!ApplySelectionSnapshot(selection, ctx, target)) {
        beforeSnap.Reset();
        return CommandOutcome::Fail("Failed to apply selection result.");
    }

    const SelectionSnapshotData after = CaptureSelectionSnapshot(selection, ctx);
    const bool changed = SelectionSnapshotsDiffer(before, after);
    std::vector<uint8_t> undoPayload =
        FinalizeSnapshotUndo(selection, ctx, beforeSnap, before, after, changed);

    const std::vector<uint32_t>& ids =
        (args.mode == CLAY_SELECT_FACE) ? after.selectedFaces
        : (args.mode == CLAY_SELECT_EDGE) ? after.selectedEdges
                                          : after.selectedVertices;
    Json result = Json::Object({
        {"meshId", args.meshId},
        {"componentType", args.componentType},
        {"selectedIds", UInt32ArrayToJson(ids)},
        {"selectedCount", static_cast<int64_t>(ids.size())},
        {"changed", changed},
    });
    return MakeOutcome(std::move(result), std::move(args.rawObject),
                       std::move(undoPayload), CLAY_CMD_UNDO_PLUGIN_ONLY);
}

std::vector<uint32_t> ApplyFloodOperation(const std::string& operation,
                                          const std::vector<uint32_t>& baseIds,
                                          const std::vector<uint32_t>& floodedIds) {
    if (operation == "replace" || operation.empty())
        return floodedIds;
    std::set<uint32_t> result(baseIds.begin(), baseIds.end());
    if (operation == "add") {
        result.insert(floodedIds.begin(), floodedIds.end());
    } else if (operation == "subtract") {
        for (uint32_t id : floodedIds) result.erase(id);
    } else if (operation == "toggle") {
        for (uint32_t id : floodedIds) {
            if (!result.erase(id)) result.insert(id);
        }
    }
    return std::vector<uint32_t>(result.begin(), result.end());
}

Vec2 PickWalkDirectionVector(PickWalkDirection dir) noexcept {
    switch (dir) {
        case PickWalkDirection::Up: return {0.0f, -1.0f};
        case PickWalkDirection::Down: return {0.0f, 1.0f};
        case PickWalkDirection::Left: return {-1.0f, 0.0f};
        case PickWalkDirection::Right: return {1.0f, 0.0f};
    }
    return {0.0f, -1.0f};
}

const char* PickWalkDirectionToken(PickWalkDirection dir) noexcept {
    switch (dir) {
        case PickWalkDirection::Up: return "up";
        case PickWalkDirection::Down: return "down";
        case PickWalkDirection::Left: return "left";
        case PickWalkDirection::Right: return "right";
    }
    return "up";
}

bool ParsePickWalkDirection(std::string_view token, PickWalkDirection& out) noexcept {
    if (token == "up") { out = PickWalkDirection::Up; return true; }
    if (token == "down") { out = PickWalkDirection::Down; return true; }
    if (token == "left") { out = PickWalkDirection::Left; return true; }
    if (token == "right") { out = PickWalkDirection::Right; return true; }
    return false;
}

bool RegisterOne(const HostContext& host,
                 CommandRegistry& registry,
                 CommandSpec spec,
                 std::string& error) {
    if (spec.isUndoable && !spec.undo) {
        spec.undo = [host](ClayCommandContext* ctx, std::span<const uint8_t> payload) {
            return ApplyUndoPayload(host, ctx, payload, false);
        };
        spec.redo = [host](ClayCommandContext* ctx, std::span<const uint8_t> payload) {
            return ApplyUndoPayload(host, ctx, payload, true);
        };
    }
    if (auto res = registry.Register(host, std::move(spec)); !res) {
        error = res.Error().message;
        return false;
    }
    return true;
}

bool LooksFlatInXZ(std::span<const Vec3> pts) noexcept {
    if (pts.size() < 2u) return false;
    float minY = pts[0].y, maxY = pts[0].y;
    float minZ = pts[0].z, maxZ = pts[0].z;
    for (const Vec3& p : pts) {
        minY = std::min(minY, p.y);
        maxY = std::max(maxY, p.y);
        minZ = std::min(minZ, p.z);
        maxZ = std::max(maxZ, p.z);
    }
    return (maxY - minY) <= 1e-4f && (maxZ - minZ) > 1e-4f;
}

} // namespace

void UpdateLastActiveViewportCamera(const ClayViewportCamera& camera) noexcept {
    if (camera.viewport_width <= 0.0f || camera.viewport_height <= 0.0f)
        return;
    std::lock_guard<std::mutex> lock(gCameraMutex);
    gLastCamera = camera;
    gHasLastCamera = true;
}

bool TryGetLastActiveViewportCamera(ClayViewportCamera& outCamera) noexcept {
    std::lock_guard<std::mutex> lock(gCameraMutex);
    if (!gHasLastCamera)
        return false;
    outCamera = gLastCamera;
    return true;
}

bool RegisterAllSelectionCommands(const HostContext& host,
                                  CommandRegistry& registry,
                                  std::string& error) {
    const std::string algoResultSchemaStr = SelectionAlgorithmResultSchema().Dump();

    // 1. selection.grow
    {
        CommandSpec spec;
        spec.id = "selection.grow";
        spec.displayName = "Grow Selection";
        spec.description = "Grows explicit mesh-component seeds by one topological adjacency step.";
        spec.category = "Selection";
        spec.mutationKind = CLAY_COMMAND_MUTATION;
        spec.isUndoable = true;
        spec.isRepeatable = true;
        spec.audienceFlags = CLAY_CMD_AUDIENCE_AGENT | CLAY_CMD_AUDIENCE_INTERACTIVE;
        spec.inputSchemaJson = schema::Object({
            {"meshId", schema::PrimPath("Mesh containing the components.")},
            {"componentType", schema::Enum({"face", "edge", "vertex"})},
            {"seedIds", schema::Array(ComponentIdSchema(), "Unique starting component IDs.", 1, kMaxComponentCount)},
        }, {"meshId", "componentType", "seedIds"}).Dump();
        spec.resultSchemaJson = algoResultSchemaStr;
        spec.sampleInputJson = Json::Object({
            {"meshId", "/World/Model"},
            {"componentType", "face"},
            {"seedIds", Json::Array({4, 7})},
        }).Dump();
        spec.sampleResultJson = Json::Object({
            {"meshId", "/World/Model"},
            {"componentType", "face"},
            {"selectedIds", Json::Array({4, 7, 8})},
            {"selectedCount", 3},
            {"changed", true},
        }).Dump();
        spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) {
            return RunSelectionAlgorithm(host, ctx, argsJson, false, false, false,
                [](const MeshTopologyCache& topo, const AlgorithmArgs& args,
                   const std::vector<uint32_t>& seeds, const std::vector<uint32_t>&) {
                    std::set<uint32_t> grown(seeds.begin(), seeds.end());
                    if (args.mode == CLAY_SELECT_FACE) {
                        for (uint32_t fid : seeds) {
                            const auto df = topo.DenseFace(fid);
                            if (!df) continue;
                            for (int v : topo.FaceVerticesDense(*df)) {
                                for (int adj : topo.VertexFacesDense(v))
                                    grown.insert(topo.FaceIdAt(adj));
                            }
                        }
                    } else if (args.mode == CLAY_SELECT_EDGE) {
                        for (uint32_t eid : seeds) {
                            const auto de = topo.DenseEdge(eid);
                            if (!de) continue;
                            const auto ends = topo.EdgeVerticesDense(*de);
                            if (!ends) continue;
                            for (int v : {ends->first, ends->second}) {
                                for (int adj : topo.VertexEdgesDense(v))
                                    grown.insert(topo.EdgeIdAt(adj));
                            }
                        }
                    } else {
                        for (uint32_t vid : seeds) {
                            const auto dv = topo.DenseVertex(vid);
                            if (!dv) continue;
                            for (int e : topo.VertexEdgesDense(*dv)) {
                                if (const auto ends = topo.EdgeVerticesDense(e)) {
                                    grown.insert(topo.VertexIdAt(ends->first));
                                    grown.insert(topo.VertexIdAt(ends->second));
                                }
                            }
                        }
                    }
                    return std::vector<uint32_t>(grown.begin(), grown.end());
                });
        };
        if (!RegisterOne(host, registry, std::move(spec), error)) return false;
    }

    // 2. selection.shrink
    {
        CommandSpec spec;
        spec.id = "selection.shrink";
        spec.displayName = "Shrink Selection";
        spec.description = "Shrinks explicit mesh-component seeds by removing their topological border.";
        spec.category = "Selection";
        spec.mutationKind = CLAY_COMMAND_MUTATION;
        spec.isUndoable = true;
        spec.isRepeatable = true;
        spec.audienceFlags = CLAY_CMD_AUDIENCE_AGENT | CLAY_CMD_AUDIENCE_INTERACTIVE;
        spec.inputSchemaJson = schema::Object({
            {"meshId", schema::PrimPath("Mesh containing the components.")},
            {"componentType", schema::Enum({"face", "edge", "vertex"})},
            {"seedIds", schema::Array(ComponentIdSchema(), "Unique starting component IDs.", 1, kMaxComponentCount)},
        }, {"meshId", "componentType", "seedIds"}).Dump();
        spec.resultSchemaJson = algoResultSchemaStr;
        spec.sampleInputJson = Json::Object({
            {"meshId", "/World/Model"},
            {"componentType", "face"},
            {"seedIds", Json::Array({4, 7, 8})},
        }).Dump();
        spec.sampleResultJson = Json::Object({
            {"meshId", "/World/Model"},
            {"componentType", "face"},
            {"selectedIds", Json::Array({7})},
            {"selectedCount", 1},
            {"changed", true},
        }).Dump();
        spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) {
            return RunSelectionAlgorithm(host, ctx, argsJson, false, false, false,
                [](const MeshTopologyCache& topo, const AlgorithmArgs& args,
                   const std::vector<uint32_t>& seeds, const std::vector<uint32_t>&) {
                    if (seeds.size() <= 1u) return seeds;
                    std::unordered_set<uint32_t> selected(seeds.begin(), seeds.end());
                    std::vector<uint32_t> shrunk;
                    if (args.mode == CLAY_SELECT_FACE) {
                        for (uint32_t fid : seeds) {
                            const auto df = topo.DenseFace(fid);
                            if (!df) continue;
                            bool isBoundary = false;
                            for (int v : topo.FaceVerticesDense(*df)) {
                                for (int adj : topo.VertexFacesDense(v)) {
                                    if (!selected.count(topo.FaceIdAt(adj))) {
                                        isBoundary = true;
                                        break;
                                    }
                                }
                                if (isBoundary) break;
                            }
                            if (!isBoundary) shrunk.push_back(fid);
                        }
                    } else if (args.mode == CLAY_SELECT_EDGE) {
                        for (uint32_t eid : seeds) {
                            const auto de = topo.DenseEdge(eid);
                            if (!de) continue;
                            const auto ends = topo.EdgeVerticesDense(*de);
                            if (!ends) continue;
                            bool isBoundary = false;
                            for (int v : {ends->first, ends->second}) {
                                for (int adj : topo.VertexEdgesDense(v)) {
                                    if (!selected.count(topo.EdgeIdAt(adj))) {
                                        isBoundary = true;
                                        break;
                                    }
                                }
                                if (isBoundary) break;
                            }
                            if (!isBoundary) shrunk.push_back(eid);
                        }
                    } else {
                        for (uint32_t vid : seeds) {
                            const auto dv = topo.DenseVertex(vid);
                            if (!dv) continue;
                            bool isBoundary = false;
                            for (int e : topo.VertexEdgesDense(*dv)) {
                                const auto ends = topo.EdgeVerticesDense(e);
                                if (!ends) continue;
                                const int other = ends->first == *dv ? ends->second : ends->first;
                                if (!selected.count(topo.VertexIdAt(other))) {
                                    isBoundary = true;
                                    break;
                                }
                            }
                            if (!isBoundary) shrunk.push_back(vid);
                        }
                    }
                    return shrunk;
                });
        };
        if (!RegisterOne(host, registry, std::move(spec), error)) return false;
    }

    // 3. selection.flood
    {
        CommandSpec spec;
        spec.id = "selection.flood";
        spec.displayName = "Flood Selection";
        spec.description = "Selects every topologically connected component reachable from explicit seeds.";
        spec.category = "Selection";
        spec.mutationKind = CLAY_COMMAND_MUTATION;
        spec.isUndoable = true;
        spec.isRepeatable = false;
        spec.audienceFlags = CLAY_CMD_AUDIENCE_AGENT | CLAY_CMD_AUDIENCE_INTERACTIVE;
        spec.inputSchemaJson = schema::Object({
            {"meshId", schema::PrimPath("Mesh containing the components.")},
            {"componentType", schema::Enum({"face", "edge", "vertex"})},
            {"seedIds", schema::Array(ComponentIdSchema(), "Unique connected-component seeds.", 1, kMaxComponentCount)},
            {"operation", schema::Enum({"replace", "add", "subtract", "toggle"}, "How the flooded components combine with baseIds.")},
            {"baseIds", schema::Array(ComponentIdSchema(), "Complete explicit selection before applying the flood.", 0, kMaxComponentCount)},
        }, {"meshId", "componentType", "seedIds", "operation", "baseIds"}).Dump();
        spec.resultSchemaJson = algoResultSchemaStr;
        spec.sampleInputJson = Json::Object({
            {"meshId", "/World/Model"},
            {"componentType", "vertex"},
            {"seedIds", Json::Array({12})},
            {"operation", "replace"},
            {"baseIds", Json::Array()},
        }).Dump();
        spec.sampleResultJson = Json::Object({
            {"meshId", "/World/Model"},
            {"componentType", "vertex"},
            {"selectedIds", Json::Array({12, 13, 14})},
            {"selectedCount", 3},
            {"changed", true},
        }).Dump();
        spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) {
            return RunSelectionAlgorithm(host, ctx, argsJson, false, false, true,
                [](const MeshTopologyCache& topo, const AlgorithmArgs& args,
                   const std::vector<uint32_t>& seeds, const std::vector<uint32_t>& baseIds) {
                    std::unordered_set<int> visited;
                    std::vector<int> queue;
                    std::vector<uint32_t> flooded;
                    if (args.mode == CLAY_SELECT_FACE) {
                        for (uint32_t fid : seeds) {
                            if (const auto df = topo.DenseFace(fid); df && visited.insert(*df).second)
                                queue.push_back(*df);
                        }
                        for (size_t head = 0; head < queue.size(); ++head) {
                            const int f = queue[head];
                            flooded.push_back(topo.FaceIdAt(f));
                            for (int v : topo.FaceVerticesDense(f)) {
                                for (int adj : topo.VertexFacesDense(v)) {
                                    if (visited.insert(adj).second)
                                        queue.push_back(adj);
                                }
                            }
                        }
                    } else if (args.mode == CLAY_SELECT_EDGE) {
                        for (uint32_t eid : seeds) {
                            if (const auto de = topo.DenseEdge(eid); de && visited.insert(*de).second)
                                queue.push_back(*de);
                        }
                        for (size_t head = 0; head < queue.size(); ++head) {
                            const int e = queue[head];
                            flooded.push_back(topo.EdgeIdAt(e));
                            if (const auto ends = topo.EdgeVerticesDense(e)) {
                                for (int v : {ends->first, ends->second}) {
                                    for (int adj : topo.VertexEdgesDense(v)) {
                                        if (visited.insert(adj).second)
                                            queue.push_back(adj);
                                    }
                                }
                            }
                        }
                    } else {
                        for (uint32_t vid : seeds) {
                            if (const auto dv = topo.DenseVertex(vid); dv && visited.insert(*dv).second)
                                queue.push_back(*dv);
                        }
                        for (size_t head = 0; head < queue.size(); ++head) {
                            const int v = queue[head];
                            flooded.push_back(topo.VertexIdAt(v));
                            for (int e : topo.VertexEdgesDense(v)) {
                                if (const auto ends = topo.EdgeVerticesDense(e)) {
                                    const int other = ends->first == v ? ends->second : ends->first;
                                    if (visited.insert(other).second)
                                        queue.push_back(other);
                                }
                            }
                        }
                    }
                    return ApplyFloodOperation(args.operation, baseIds, flooded);
                });
        };
        if (!RegisterOne(host, registry, std::move(spec), error)) return false;
    }

    // 4. selection.border
    {
        CommandSpec spec;
        spec.id = "selection.border";
        spec.displayName = "Boundary";
        spec.description = "Reduces explicit mesh-component seeds to their topological border.";
        spec.category = "Selection";
        spec.mutationKind = CLAY_COMMAND_MUTATION;
        spec.isUndoable = true;
        spec.isRepeatable = false;
        spec.audienceFlags = CLAY_CMD_AUDIENCE_AGENT | CLAY_CMD_AUDIENCE_INTERACTIVE;
        spec.inputSchemaJson = schema::Object({
            {"meshId", schema::PrimPath("Mesh containing the components.")},
            {"componentType", schema::Enum({"face", "edge", "vertex"})},
            {"seedIds", schema::Array(ComponentIdSchema(), "Unique region component IDs.", 1, kMaxComponentCount)},
        }, {"meshId", "componentType", "seedIds"}).Dump();
        spec.resultSchemaJson = algoResultSchemaStr;
        spec.sampleInputJson = Json::Object({
            {"meshId", "/World/Model"},
            {"componentType", "face"},
            {"seedIds", Json::Array({4, 7, 8})},
        }).Dump();
        spec.sampleResultJson = Json::Object({
            {"meshId", "/World/Model"},
            {"componentType", "face"},
            {"selectedIds", Json::Array({4, 8})},
            {"selectedCount", 2},
            {"changed", true},
        }).Dump();
        spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) {
            return RunSelectionAlgorithm(host, ctx, argsJson, false, false, false,
                [](const MeshTopologyCache& topo, const AlgorithmArgs& args,
                   const std::vector<uint32_t>& seeds, const std::vector<uint32_t>&) {
                    std::unordered_set<uint32_t> selected(seeds.begin(), seeds.end());
                    std::vector<uint32_t> border;
                    if (args.mode == CLAY_SELECT_FACE) {
                        for (uint32_t fid : seeds) {
                            const auto df = topo.DenseFace(fid);
                            if (!df) continue;
                            bool isBoundary = false;
                            for (int v : topo.FaceVerticesDense(*df)) {
                                for (int adj : topo.VertexFacesDense(v)) {
                                    if (!selected.count(topo.FaceIdAt(adj))) {
                                        isBoundary = true;
                                        break;
                                    }
                                }
                                if (isBoundary) break;
                            }
                            if (isBoundary) border.push_back(fid);
                        }
                    } else if (args.mode == CLAY_SELECT_EDGE) {
                        for (uint32_t eid : seeds) {
                            const auto de = topo.DenseEdge(eid);
                            if (!de) continue;
                            const auto ends = topo.EdgeVerticesDense(*de);
                            if (!ends) continue;
                            bool isBoundary = false;
                            for (int v : {ends->first, ends->second}) {
                                for (int adj : topo.VertexEdgesDense(v)) {
                                    if (!selected.count(topo.EdgeIdAt(adj))) {
                                        isBoundary = true;
                                        break;
                                    }
                                }
                                if (isBoundary) break;
                            }
                            if (isBoundary) border.push_back(eid);
                        }
                    } else {
                        for (uint32_t vid : seeds) {
                            const auto dv = topo.DenseVertex(vid);
                            if (!dv) continue;
                            bool isBoundary = false;
                            for (int e : topo.VertexEdgesDense(*dv)) {
                                const auto ends = topo.EdgeVerticesDense(e);
                                if (!ends) continue;
                                const int other = ends->first == *dv ? ends->second : ends->first;
                                if (!selected.count(topo.VertexIdAt(other))) {
                                    isBoundary = true;
                                    break;
                                }
                            }
                            if (isBoundary) border.push_back(vid);
                        }
                    }
                    return border;
                });
        };
        if (!RegisterOne(host, registry, std::move(spec), error)) return false;
    }

    // 5. selection.meshBorder
    {
        CommandSpec spec;
        spec.id = "selection.meshBorder";
        spec.displayName = "Border";
        spec.description =
            "Selects connected physical borders touched by the seeds, or all open borders if no seed touches a border.";
        spec.category = "Selection";
        spec.mutationKind = CLAY_COMMAND_MUTATION;
        spec.isUndoable = true;
        spec.isRepeatable = false;
        spec.audienceFlags = CLAY_CMD_AUDIENCE_AGENT | CLAY_CMD_AUDIENCE_INTERACTIVE;
        spec.inputSchemaJson = schema::Object({
            {"meshId", schema::PrimPath("Mesh whose physical border is queried.")},
            {"componentType", schema::Enum({"face", "edge", "vertex"})},
            {"seedIds", schema::Array(
                ComponentIdSchema(),
                "Seeds touching open borders select those connected borders; otherwise all physical borders are selected.",
                0, kMaxComponentCount)},
        }, {"meshId", "componentType", "seedIds"}).Dump();
        spec.resultSchemaJson = algoResultSchemaStr;
        spec.sampleInputJson = Json::Object({
            {"meshId", "/World/Model"},
            {"componentType", "edge"},
            {"seedIds", Json::Array()},
        }).Dump();
        spec.sampleResultJson = Json::Object({
            {"meshId", "/World/Model"},
            {"componentType", "edge"},
            {"selectedIds", Json::Array({3, 4})},
            {"selectedCount", 2},
            {"changed", true},
        }).Dump();
        spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) {
            return RunSelectionAlgorithm(host, ctx, argsJson, true, false, false,
                [](const MeshTopologyCache& topo, const AlgorithmArgs& args,
                   const std::vector<uint32_t>& seeds, const std::vector<uint32_t>&) {
                    std::unordered_set<int> boundary;
                    for (size_t i = 0; i < topo.EdgeCount(); ++i) {
                        const int de = static_cast<int>(i);
                        if (topo.EdgeFacesDense(de).size() == 1u)
                            boundary.insert(de);
                    }

                    std::unordered_set<int> resultEdges;
                    std::vector<int> queue;
                    auto seedEdge = [&](int de) {
                        if (boundary.count(de) && resultEdges.insert(de).second)
                            queue.push_back(de);
                    };

                    if (args.mode == CLAY_SELECT_EDGE) {
                        for (uint32_t eid : seeds) {
                            if (const auto de = topo.DenseEdge(eid)) seedEdge(*de);
                        }
                    } else if (args.mode == CLAY_SELECT_VERTEX) {
                        for (uint32_t vid : seeds) {
                            if (const auto dv = topo.DenseVertex(vid)) {
                                for (int de : topo.VertexEdgesDense(*dv)) seedEdge(de);
                            }
                        }
                    } else {
                        for (uint32_t fid : seeds) {
                            if (const auto df = topo.DenseFace(fid)) {
                                for (int de : topo.FaceEdgesDense(*df)) seedEdge(de);
                            }
                        }
                    }

                    if (queue.empty()) {
                        resultEdges = boundary;
                    } else {
                        for (size_t head = 0; head < queue.size(); ++head) {
                            const auto ends = topo.EdgeVerticesDense(queue[head]);
                            if (!ends) continue;
                            for (int v : {ends->first, ends->second}) {
                                for (int de : topo.VertexEdgesDense(v)) seedEdge(de);
                            }
                        }
                    }

                    std::set<uint32_t> out;
                    if (args.mode == CLAY_SELECT_EDGE) {
                        for (int de : resultEdges) out.insert(topo.EdgeIdAt(de));
                    } else if (args.mode == CLAY_SELECT_VERTEX) {
                        for (int de : resultEdges) {
                            if (const auto ends = topo.EdgeVerticesDense(de)) {
                                out.insert(topo.VertexIdAt(ends->first));
                                out.insert(topo.VertexIdAt(ends->second));
                            }
                        }
                    } else {
                        for (int de : resultEdges) {
                            for (int df : topo.EdgeFacesDense(de))
                                out.insert(topo.FaceIdAt(df));
                        }
                    }
                    return std::vector<uint32_t>(out.begin(), out.end());
                });
        };
        if (!RegisterOne(host, registry, std::move(spec), error)) return false;
    }

    // 6. selection.loop
    {
        CommandSpec spec;
        spec.id = "selection.loop";
        spec.displayName = "Loop";
        spec.description =
            "Expands explicit edge or vertex seeds along general loops or open traces using the double-click loop traversal.";
        spec.category = "Selection";
        spec.mutationKind = CLAY_COMMAND_MUTATION;
        spec.isUndoable = true;
        spec.isRepeatable = false;
        spec.audienceFlags = CLAY_CMD_AUDIENCE_AGENT | CLAY_CMD_AUDIENCE_INTERACTIVE;
        spec.inputSchemaJson = schema::Object({
            {"meshId", schema::PrimPath("Mesh containing the loop seeds.")},
            {"componentType", schema::Enum({"edge", "vertex"})},
            {"seedIds", schema::Array(
                ComponentIdSchema(),
                "Unique edge or vertex seeds. Adjacent vertex pairs define direction; isolated vertex seeds choose their longest loop.",
                1, kMaxComponentCount)},
        }, {"meshId", "componentType", "seedIds"}).Dump();
        spec.resultSchemaJson = algoResultSchemaStr;
        spec.sampleInputJson = Json::Object({
            {"meshId", "/World/Model"},
            {"componentType", "edge"},
            {"seedIds", Json::Array({3})},
        }).Dump();
        spec.sampleResultJson = Json::Object({
            {"meshId", "/World/Model"},
            {"componentType", "edge"},
            {"selectedIds", Json::Array({3, 4, 5})},
            {"selectedCount", 3},
            {"changed", true},
        }).Dump();
        spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) {
            return RunSelectionAlgorithm(host, ctx, argsJson, false, true, false,
                [](const MeshTopologyCache& topo, const AlgorithmArgs& args,
                   const std::vector<uint32_t>& seeds, const std::vector<uint32_t>&) {
                    std::set<uint32_t> out;
                    if (args.mode == CLAY_SELECT_EDGE) {
                        for (uint32_t seed : seeds) {
                            const auto de = topo.DenseEdge(seed);
                            if (!de) continue;
                            for (int e : topo.ComputeEdgeLoop(*de))
                                out.insert(topo.EdgeIdAt(e));
                        }
                    } else {
                        std::unordered_set<uint32_t> seedSet(seeds.begin(), seeds.end());
                        std::unordered_set<uint32_t> directed;
                        for (uint32_t seed : seeds) {
                            const auto a = topo.DenseVertex(seed);
                            if (!a) continue;
                            for (int edge : topo.VertexEdgesDense(*a)) {
                                const auto ends = topo.EdgeVerticesDense(edge);
                                if (!ends) continue;
                                const int b = ends->first == *a ? ends->second : ends->first;
                                const uint32_t bId = topo.VertexIdAt(b);
                                if (b <= *a || !seedSet.count(bId)) continue;
                                for (int v : topo.ComputeVertexLoopFromEdge(*a, b))
                                    out.insert(topo.VertexIdAt(v));
                                directed.insert(seed);
                                directed.insert(bId);
                            }
                        }
                        for (uint32_t seed : seeds) {
                            if (directed.count(seed)) continue;
                            if (const auto dv = topo.DenseVertex(seed)) {
                                for (int v : topo.ComputeVertexLoop(*dv))
                                    out.insert(topo.VertexIdAt(v));
                            }
                        }
                    }
                    return std::vector<uint32_t>(out.begin(), out.end());
                });
        };
        if (!RegisterOne(host, registry, std::move(spec), error)) return false;
    }

    // 7. selection.setObjects
    {
        CommandSpec spec;
        spec.id = "selection.setObjects";
        spec.displayName = "Set Selected Objects";
        spec.description = "Replaces the object selection with an explicit ordered set and optional active object.";
        spec.category = "Selection";
        spec.mutationKind = CLAY_COMMAND_MUTATION;
        spec.isUndoable = true;
        spec.isRepeatable = false;
        spec.inputSchemaJson = schema::Object({
            {"ids", schema::Array(schema::PrimPath(),
                "Complete replacement object selection in desired iteration order.", 0, 4096)},
            {"activeId", schema::PrimPath("Optional active object; when supplied it must also occur in ids.")},
        }, {"ids"}).Dump();
        spec.resultSchemaJson = schema::Object({
            {"ids", schema::Array(schema::PrimPath())},
            {"activeId", SchemaOneOf({schema::PrimPath(), SchemaNull()})},
            {"changed", schema::Bool()},
        }, {"ids", "activeId", "changed"}).Dump();
        spec.sampleInputJson = Json::Object({
            {"ids", Json::Array({"/World/Castle/TowerNW", "/World/Castle/TowerNE"})},
            {"activeId", "/World/Castle/TowerNW"},
        }).Dump();
        spec.sampleResultJson = Json::Object({
            {"ids", Json::Array({"/World/Castle/TowerNE", "/World/Castle/TowerNW"})},
            {"activeId", "/World/Castle/TowerNW"},
            {"changed", true},
        }).Dump();
        spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) {
            Json obj;
            CommandOutcome fail;
            if (!ParseJsonArgsObject(argsJson, obj, fail))
                return fail;
            const Json* idsVal = obj.Get("ids");
            if (!idsVal) {
                return CommandOutcome::Fail("Missing required field 'ids'.", "missing_required", "/ids");
            }
            std::vector<std::string> ids;
            std::string code, path, msg;
            if (!ParseStringArray(*idsVal, "/ids", ids, code, path, msg))
                return CommandOutcome::Fail(std::move(msg), std::move(code), std::move(path));

            std::optional<std::string> optActiveId;
            if (const Json* activeVal = obj.Get("activeId")) {
                if (!activeVal->IsNull()) {
                    if (!activeVal->IsString()) {
                        return CommandOutcome::Fail("activeId must be a string.", "invalid_type", "/activeId");
                    }
                    optActiveId = activeVal->AsString();
                }
            }

            const Scene scene(host);
            const Selection selection(host);
            if (!scene || !selection) {
                return CommandOutcome::Fail(
                    "Required host services (clay.scene / clay.selection) unavailable.", "unsupported");
            }

            std::set<std::string> uniqueIds;
            for (size_t i = 0; i < ids.size(); ++i) {
                if (!scene.FindPrim(ctx, ids[i].c_str())) {
                    return CommandOutcome::Fail(
                        "Selection target does not exist.",
                        "unknown_target", "/ids/" + std::to_string(i));
                }
                if (!uniqueIds.insert(ids[i]).second) {
                    return CommandOutcome::Fail(
                        "Selection target IDs must be unique.",
                        "duplicate_target", "/ids/" + std::to_string(i));
                }
            }

            std::string activeId;
            if (optActiveId) {
                activeId = *optActiveId;
                if (!uniqueIds.count(activeId)) {
                    return CommandOutcome::Fail(
                        "activeId must also occur in ids.",
                        "invalid_target", "/activeId");
                }
            } else if (!ids.empty()) {
                activeId = ids.front();
            }

            const SelectionSnapshotData before = CaptureSelectionSnapshot(selection, ctx);
            clay::ext::SelectionSnapshot beforeSnap = selection.CaptureSnapshot(ctx);
            if (before.mode != CLAY_SELECT_OBJECT)
                selection.SetMode(CLAY_SELECT_OBJECT, nullptr, ctx);

            std::vector<const char*> orderedPtrs;
            orderedPtrs.reserve(ids.size());
            for (const std::string& id : ids) {
                if (id != activeId)
                    orderedPtrs.push_back(id.c_str());
            }
            if (!activeId.empty())
                orderedPtrs.push_back(activeId.c_str());
            selection.SetSelectedObjects(
                std::span<const char* const>(orderedPtrs.data(), orderedPtrs.size()),
                CLAY_SEL_OP_REPLACE,
                activeId.empty() ? nullptr : activeId.c_str(), ctx);

            const SelectionSnapshotData after = CaptureSelectionSnapshot(selection, ctx);
            const bool changed = SelectionSnapshotsDiffer(before, after);
            std::vector<uint8_t> undoPayload =
                FinalizeSnapshotUndo(selection, ctx, beforeSnap, before, after, changed);

            Json canonical = Json::Object({
                {"ids", StringArrayToJson(ids)},
                {"activeId", activeId.empty() ? Json::Null() : Json(activeId)},
            });
            Json res = Json::Object({
                {"ids", StringArrayToJson(after.selectedObjects)},
                {"activeId", after.activeObject.empty() ? Json::Null() : Json(after.activeObject)},
                {"changed", changed},
            });
            return MakeOutcome(
                std::move(res), std::move(canonical),
                std::move(undoPayload), CLAY_CMD_UNDO_PLUGIN_ONLY,
                changed ? FormatSelectionStatusForScene(after, host, ctx) : "Selection unchanged");
        };
        if (!RegisterOne(host, registry, std::move(spec), error)) return false;
    }

    // 8. selection.setComponents
    {
        const Json compArray = schema::Array(
            ComponentIdSchema("Stable mesh component ID."),
            "Bounded component IDs to edit.", 0, 65536);
        CommandSpec spec;
        spec.id = "selection.setComponents";
        spec.displayName = "Set Selected Components";
        spec.description = "Applies an explicit replace, add, or subtract edit to one mesh component selection.";
        spec.category = "Selection";
        spec.mutationKind = CLAY_COMMAND_MUTATION;
        spec.isUndoable = true;
        spec.isRepeatable = false;
        spec.inputSchemaJson = schema::Object({
            {"meshId", schema::PrimPath("Explicit mesh object ID.")},
            {"componentType", schema::Enum({"face", "edge", "vertex"})},
            {"consumerIds", compArray},
            {"operation", schema::Enum({"replace", "add", "subtract"})},
        }, {"meshId", "componentType", "consumerIds", "operation"},
           "Explicit mesh component selection edit.").Dump();
        spec.resultSchemaJson = schema::Object({
            {"meshId", schema::PrimPath()},
            {"componentType", schema::Enum({"face", "edge", "vertex"})},
            {"operation", schema::Enum({"replace", "add", "subtract"})},
            {"selectedComponentIds", compArray},
            {"changed", schema::Bool()},
        }, {"meshId", "componentType", "operation", "selectedComponentIds", "changed"},
           "Authoritative selected IDs after the edit.").Dump();
        spec.sampleInputJson = Json::Object({
            {"meshId", "/World/Body"},
            {"componentType", "face"},
            {"consumerIds", Json::Array({12, 18})},
            {"operation", "replace"},
        }).Dump();
        spec.sampleResultJson = Json::Object({
            {"meshId", "/World/Body"},
            {"componentType", "face"},
            {"operation", "replace"},
            {"selectedComponentIds", Json::Array({12, 18})},
            {"changed", true},
        }).Dump();
        spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) {
            Json obj;
            CommandOutcome fail;
            if (!ParseJsonArgsObject(argsJson, obj, fail))
                return fail;

            std::string meshId, componentType, operation;
            if (!RequireStringField(obj, "meshId", meshId, fail) ||
                !RequireStringField(obj, "componentType", componentType, fail) ||
                !RequireStringField(obj, "operation", operation, fail)) {
                return fail;
            }
            ClaySelectionMode mode = CLAY_SELECT_FACE;
            if (!ParseComponentTypeToken(componentType, mode)) {
                return CommandOutcome::Fail(
                    "componentType must be face, edge, or vertex.",
                    "invalid_enum", "/componentType");
            }
            if (operation != "replace" && operation != "add" && operation != "subtract") {
                return CommandOutcome::Fail(
                    "operation must be replace, add, or subtract.",
                    "invalid_enum", "/operation");
            }
            const Json* idsVal = obj.Get("consumerIds");
            if (!idsVal) {
                return CommandOutcome::Fail(
                    "Missing required field 'consumerIds'.",
                    "missing_required", "/consumerIds");
            }
            std::vector<uint32_t> rawIds;
            std::string code, path, msg;
            if (!ParseStrictUInt32Array(*idsVal, "/consumerIds", rawIds, code, path, msg))
                return CommandOutcome::Fail(std::move(msg), std::move(code), std::move(path));

            const Selection selection(host);
            const MeshEdit meshEdit(host);
            if (!selection || !meshEdit)
                return CommandOutcome::Fail("Required host interfaces unavailable.", "unsupported");

            auto sessionRes = meshEdit.BeginEdit(
                meshId.c_str(), "ValidateComponentIds",
                CLAY_MESH_EDIT_INTENT_GENERIC, CLAY_MESH_RENDER_NONE, ctx);
            if (!sessionRes || !sessionRes.Value()) {
                return CommandOutcome::Fail(
                    "Target must be an existing dynamic mesh object.",
                    "invalid_target", "/meshId");
            }
            MeshEditSession session = std::move(sessionRes.Value());

            std::vector<uint32_t> validatedIds;
            if (!ValidateUniqueAndAliveComponents(session, mode, rawIds, validatedIds, "/componentIds", fail))
                return fail;
            session.Cancel();

            const SelectionSnapshotData before = CaptureSelectionSnapshot(selection, ctx);
            clay::ext::SelectionSnapshot beforeSnap = selection.CaptureSnapshot(ctx);
            const bool needsModeChange =
                (before.mode != mode) || (before.activeObject != meshId);
            if (needsModeChange && !selection.SetMode(mode, meshId.c_str(), ctx)) {
                beforeSnap.Reset();
                return CommandOutcome::Fail(
                    "The target mesh cannot enter component selection mode.",
                    "invalid_target", "/meshId");
            }

            const ClaySelectionOp op =
                (operation == "add") ? CLAY_SEL_OP_ADD
                : (operation == "subtract") ? CLAY_SEL_OP_REMOVE
                                            : CLAY_SEL_OP_REPLACE;
            selection.SetSelectedComponents(mode, validatedIds, op, meshId.c_str(), ctx);

            const SelectionSnapshotData after = CaptureSelectionSnapshot(selection, ctx);
            const bool changed = SelectionSnapshotsDiffer(before, after);
            std::vector<uint8_t> undoPayload =
                FinalizeSnapshotUndo(selection, ctx, beforeSnap, before, after, changed);

            const std::vector<uint32_t>& postIds =
                (mode == CLAY_SELECT_FACE) ? after.selectedFaces
                : (mode == CLAY_SELECT_EDGE) ? after.selectedEdges
                                             : after.selectedVertices;
            Json canonical = Json::Object({
                {"meshId", meshId},
                {"componentType", componentType},
                {"consumerIds", UInt32ArrayToJson(validatedIds)},
                {"operation", operation},
            });
            Json res = Json::Object({
                {"meshId", meshId},
                {"componentType", componentType},
                {"operation", operation},
                {"selectedComponentIds", UInt32ArrayToJson(postIds)},
                {"changed", changed},
            });
            return MakeOutcome(
                std::move(res), std::move(canonical),
                std::move(undoPayload), CLAY_CMD_UNDO_PLUGIN_ONLY,
                changed ? FormatSelectionStatusForScene(after, host, ctx) : "Selection unchanged");
        };
        if (!RegisterOne(host, registry, std::move(spec), error)) return false;
    }

    // 9. selection.setState
    {
        const Json compactIds = schema::Array(
            SchemaOneOf({
                ComponentIdSchema(),
                schema::String("Compact inclusive ID range (for example, 12-18).", 3, 64)}),
            "Optional compact component IDs.", 0, 64);
        CommandSpec spec;
        spec.id = "selection.setState";
        spec.displayName = "Set Selection State";
        spec.description = "Sets the canonical object/component selection state from explicit JSON.";
        spec.category = "Selection";
        spec.mutationKind = CLAY_COMMAND_MUTATION;
        spec.isUndoable = true;
        spec.isRepeatable = false;
        spec.audienceFlags = CLAY_CMD_AUDIENCE_INTERNAL;
        spec.inputSchemaJson = schema::Object({
            {"payloadKind", SchemaConstString("selection.state")},
            {"payloadRef", schema::String("Lifetime-bound typed SelectionState payload reference.", 1, 512)},
            {"mode", schema::Enum({"Object", "Face", "Edge", "Vertex"})},
            {"activeObject", schema::String("Active object ID, or empty when none.", 0, 4096)},
            {"objectCount", schema::Int(0, 1000000, "Selected object count.")},
            {"faceCount", schema::Int(0, 1000000, "Selected face count.")},
            {"edgeCount", schema::Int(0, 1000000, "Selected edge count.")},
            {"vertexCount", schema::Int(0, 1000000, "Selected vertex count.")},
            {"uvVertexCount", schema::Int(0, 1000000, "Selected UV vertex count.")},
            {"subSelectionCount", schema::Int(0, 1000000, "Sub-selection count.")},
            {"selectedObjectIds", schema::Array(schema::PrimPath(), "Optional selected object IDs.", 0, 64)},
            {"selectedFaceIds", compactIds},
            {"selectedEdgeIds", compactIds},
            {"selectedVertexIds", compactIds},
            {"selectedUvVertexIds", compactIds},
            {"payloadTransfer", schema::Bool()},
            {"actionName", schema::String("Optional history label.", 1, 256)},
        }, {"payloadKind", "payloadRef", "mode", "activeObject",
            "objectCount", "faceCount", "edgeCount", "vertexCount",
            "uvVertexCount", "subSelectionCount"},
           "Typed lifetime-bound selection state used by history and transaction replay.").Dump();
        spec.resultSchemaJson = schema::Object({
            {"mode", schema::Enum({"Object", "Face", "Edge", "Vertex"})},
            {"activeObjectId", SchemaOneOf({schema::PrimPath(), SchemaNull()})},
            {"objectIds", schema::Array(schema::PrimPath())},
            {"faceCount", schema::Int(0, kMaxComponentCount, "Selected face count.")},
            {"edgeCount", schema::Int(0, kMaxComponentCount, "Selected edge count.")},
            {"vertexCount", schema::Int(0, kMaxComponentCount, "Selected vertex count.")},
            {"changed", schema::Bool()},
        }, {"mode", "activeObjectId", "objectIds", "faceCount", "edgeCount", "vertexCount", "changed"}).Dump();
        spec.sampleInputJson = Json::Object({
            {"payloadKind", "selection.state"},
            {"payloadRef", "clay-payload://history/42"},
            {"mode", "Vertex"},
            {"activeObject", "/World/Body"},
            {"objectCount", 1},
            {"faceCount", 0},
            {"edgeCount", 0},
            {"vertexCount", 12},
            {"uvVertexCount", 0},
            {"subSelectionCount", 0},
            {"payloadTransfer", true},
            {"actionName", "Restore Selection"},
        }).Dump();
        spec.sampleResultJson = Json::Object({
            {"mode", "Vertex"},
            {"activeObjectId", "/World/Body"},
            {"objectIds", Json::Array({"/World/Body"})},
            {"faceCount", 0},
            {"edgeCount", 0},
            {"vertexCount", 12},
            {"changed", true},
        }).Dump();
        spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) {
            Json obj;
            CommandOutcome fail;
            if (!ParseJsonArgsObject(argsJson, obj, fail))
                return fail;

            std::string payloadRef;
            if (!RequireStringField(obj, "payloadRef", payloadRef, fail))
                return fail;
            if (payloadRef.empty()) {
                return CommandOutcome::Fail(
                    "selection.setState requires a non-empty payload reference.",
                    "invalid_payload_ref", "/payloadRef");
            }
            if (const Json* kindVal = obj.Get("payloadKind")) {
                if (!kindVal->IsString() || kindVal->AsString() != "selection.state") {
                    return CommandOutcome::Fail(
                        "payloadKind must be 'selection.state'.",
                        "invalid_payload_ref", "/payloadKind");
                }
            }

            if (const Json* transferVal = obj.Get("payloadTransfer")) {
                if (!transferVal->IsBool()) {
                    return CommandOutcome::Fail(
                        "payloadTransfer must be a boolean.",
                        "invalid_type", "/payloadTransfer");
                }
            }

            std::optional<std::string> actionName;
            if (const Json* nameVal = obj.Get("actionName"); nameVal && !nameVal->IsNull()) {
                if (!nameVal->IsString()) {
                    return CommandOutcome::Fail(
                        "actionName must be a string.",
                        "invalid_type", "/actionName");
                }
                if (!nameVal->AsString().empty())
                    actionName = nameVal->AsString();
            }

            const Selection selection(host);
            if (!selection) {
                return CommandOutcome::Fail("Host does not provide clay.selection.", "unsupported");
            }

            // Prefer zero-serialization host payload resolution (preserves full object &
            // component chronology, large sparse component sets, and skeleton sub-selections).
            if (selection.Raw()->apply_state_payload) {
                auto applied = selection.ApplyStatePayload(ctx, argsJson);
                if (!applied) {
                    return CommandOutcome::Fail(
                        applied.Message().empty()
                            ? "selection.setState payloadRef is no longer available."
                            : applied.Message(),
                        "invalid_payload_ref", "/payloadRef");
                }
                CommandOutcome outcome = CommandOutcome::Ok(
                    std::move(applied->resultJson), {}, CLAY_CMD_UNDO_HOST_ONLY);
                outcome.canonicalParamsJson = std::move(applied->canonicalParamsJson);
                if (!applied->statusMessage.empty()) {
                    outcome.statusMessage = std::move(applied->statusMessage);
                    outcome.statusSeverity = CLAY_SEVERITY_INFO;
                }
                if (actionName)
                    outcome.undoLabel = *actionName;
                return outcome;
            }

            // Reconstruct inline selection state when all counts match explicit inline arrays
            // and no opaque sub-selection payload is required; otherwise report unresolved payloadRef.
            auto readInt = [&](const char* key) -> int64_t {
                const Json* v = obj.Get(key);
                return (v && v->IsNumber()) ? v->AsInt() : 0;
            };
            auto readStr = [&](const char* key, const char* defVal) -> std::string {
                const Json* v = obj.Get(key);
                return (v && v->IsString()) ? v->AsString() : std::string(defVal);
            };
            const int64_t expectedObjects = readInt("objectCount");
            const int64_t expectedFaces = readInt("faceCount");
            const int64_t expectedEdges = readInt("edgeCount");
            const int64_t expectedVerts = readInt("vertexCount");
            const int64_t expectedUvs = readInt("uvVertexCount");
            const int64_t expectedSubs = readInt("subSelectionCount");

            SelectionSnapshotData target{};
            if (!ParseSelectionModeName(readStr("mode", "Object"), target.mode)) {
                return CommandOutcome::Fail(
                    "mode must be Object, Face, Edge, or Vertex.", "invalid_enum", "/mode");
            }
            target.activeObject = readStr("activeObject", "");

            if (const Json* arr = obj.Get("selectedObjectIds"); arr && arr->IsArray()) {
                target.selectedObjectOrder = obj.StringArray("selectedObjectIds");
                target.selectedObjects = target.selectedObjectOrder;
                std::sort(target.selectedObjects.begin(), target.selectedObjects.end());
                target.selectedObjects.erase(
                    std::unique(target.selectedObjects.begin(), target.selectedObjects.end()),
                    target.selectedObjects.end());
            } else if (expectedObjects == 1 && !target.activeObject.empty()) {
                target.selectedObjects = {target.activeObject};
                target.selectedObjectOrder = {target.activeObject};
            }

            bool inlineComplete = (expectedSubs == 0) &&
                (static_cast<int64_t>(target.selectedObjects.size()) == expectedObjects);

            auto parseCompField = [&](const char* key, int64_t expectedCount, std::vector<uint32_t>& dst) {
                if (expectedCount == 0) return;
                const Json* arr = obj.Get(key);
                if (!arr || !ParseCompactIdArray(*arr, dst) ||
                    static_cast<int64_t>(dst.size()) != expectedCount) {
                    inlineComplete = false;
                }
            };
            parseCompField("selectedFaceIds", expectedFaces, target.selectedFaces);
            parseCompField("selectedEdgeIds", expectedEdges, target.selectedEdges);
            parseCompField("selectedVertexIds", expectedVerts, target.selectedVertices);
            parseCompField("selectedUvVertexIds", expectedUvs, target.selectedUvVertices);

            if (!inlineComplete) {
                return CommandOutcome::Fail(
                    "selection.setState payloadRef is no longer available or requires host payload resolution.",
                    "invalid_payload_ref", "/payloadRef");
            }

            const SelectionSnapshotData before = CaptureSelectionSnapshot(selection, ctx);
            clay::ext::SelectionSnapshot beforeSnap = selection.CaptureSnapshot(ctx);
            if (!ApplySelectionSnapshot(selection, ctx, target)) {
                beforeSnap.Reset();
                return CommandOutcome::Fail("Failed to apply selection state.");
            }

            const SelectionSnapshotData after = CaptureSelectionSnapshot(selection, ctx);
            const bool changed = SelectionSnapshotsDiffer(before, after);
            std::vector<uint8_t> undoPayload =
                FinalizeSnapshotUndo(selection, ctx, beforeSnap, before, after, changed);

            Json canonical = obj;
            canonical.Set("mode", SelectionModeName(after.mode));
            canonical.Set("activeObject", after.activeObject);
            canonical.Set("objectCount", static_cast<int64_t>(after.selectedObjects.size()));
            canonical.Set("faceCount", static_cast<int64_t>(after.selectedFaces.size()));
            canonical.Set("edgeCount", static_cast<int64_t>(after.selectedEdges.size()));
            canonical.Set("vertexCount", static_cast<int64_t>(after.selectedVertices.size()));
            canonical.Set("uvVertexCount", static_cast<int64_t>(after.selectedUvVertices.size()));
            if (actionName)
                canonical.Set("actionName", *actionName);

            return MakeOutcome(
                BuildSelectionSummaryJson(after, changed),
                std::move(canonical),
                std::move(undoPayload),
                CLAY_CMD_UNDO_PLUGIN_ONLY,
                changed ? FormatSelectionStatusForScene(after, host, ctx) : "Selection unchanged");
        };
        if (!RegisterOne(host, registry, std::move(spec), error)) return false;
    }

    // 10. selection.clear
    {
        CommandSpec spec;
        spec.id = "selection.clear";
        spec.displayName = "Clear Selection";
        spec.description = "Clears all object, component, and sub-object selection and returns to Object mode.";
        spec.category = "Selection";
        spec.mutationKind = CLAY_COMMAND_MUTATION;
        spec.isUndoable = true;
        spec.isRepeatable = false;
        spec.inputSchemaJson = schema::Object({}, {},
            "Clears the complete scene selection and returns to object mode.").Dump();
        spec.resultSchemaJson = schema::Object({
            {"mode", SchemaConstString("Object")},
            {"ids", schema::Array(schema::PrimPath())},
            {"activeId", SchemaNull()},
            {"changed", schema::Bool()},
        }, {"mode", "ids", "activeId", "changed"}).Dump();
        spec.sampleInputJson = "{}";
        spec.sampleResultJson = Json::Object({
            {"mode", "Object"},
            {"ids", Json::Array()},
            {"activeId", Json::Null()},
            {"changed", true},
        }).Dump();
        spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) {
            Json obj;
            CommandOutcome fail;
            if (!ParseJsonArgsObject(argsJson, obj, fail))
                return fail;
            if (!obj.AsObject().empty()) {
                return CommandOutcome::Fail("selection.clear takes no arguments.", "unexpected_property", "/");
            }

            const Selection selection(host);
            if (!selection)
                return CommandOutcome::Fail("Host does not provide clay.selection.", "unsupported");

            const SelectionSnapshotData before = CaptureSelectionSnapshot(selection, ctx);
            clay::ext::SelectionSnapshot beforeSnap = selection.CaptureSnapshot(ctx);
            SelectionSnapshotData empty{};
            empty.mode = CLAY_SELECT_OBJECT;
            ApplySelectionSnapshot(selection, ctx, empty);
            selection.ClearHover(ctx);

            const SelectionSnapshotData after = CaptureSelectionSnapshot(selection, ctx);
            const bool changed = SelectionSnapshotsDiffer(before, after);
            std::vector<uint8_t> undoPayload =
                FinalizeSnapshotUndo(selection, ctx, beforeSnap, before, after, changed);

            Json res = Json::Object({
                {"mode", "Object"},
                {"ids", Json::Array()},
                {"activeId", Json::Null()},
                {"changed", changed},
            });
            return MakeOutcome(std::move(res), Json::Object(), std::move(undoPayload), CLAY_CMD_UNDO_PLUGIN_ONLY);
        };
        if (!RegisterOne(host, registry, std::move(spec), error)) return false;
    }

    // 11. selection.setMode (NOT undoable)
    {
        CommandSpec spec;
        spec.id = "selection.setMode";
        spec.displayName = "Set Selection Mode";
        spec.description = "Sets Object, Face, Edge, or Vertex selection mode with explicit canonical params.";
        spec.category = "Selection";
        spec.mutationKind = CLAY_COMMAND_MUTATION;
        spec.isUndoable = false;
        spec.isRepeatable = false;
        spec.inputSchemaJson = schema::Object({
            {"mode", schema::Enum({"Object", "Face", "Edge", "Vertex"})},
            {"targetObjectId", schema::PrimPath("Required when mode is Face, Edge, or Vertex.")},
        }, {"mode"}).Dump();
        spec.resultSchemaJson = schema::Object({
            {"mode", schema::Enum({"Object", "Face", "Edge", "Vertex"})},
            {"targetObjectId", SchemaOneOf({schema::PrimPath(), SchemaNull()})},
            {"changed", schema::Bool()},
        }, {"mode", "targetObjectId", "changed"}).Dump();
        spec.sampleInputJson = Json::Object({
            {"mode", "Vertex"},
            {"targetObjectId", "/World/Cube"},
        }).Dump();
        spec.sampleResultJson = Json::Object({
            {"mode", "Vertex"},
            {"targetObjectId", "/World/Cube"},
            {"changed", true},
        }).Dump();
        spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) {
            Json obj;
            CommandOutcome fail;
            if (!ParseJsonArgsObject(argsJson, obj, fail))
                return fail;

            std::string modeStr;
            if (!RequireStringField(obj, "mode", modeStr, fail))
                return fail;
            ClaySelectionMode reqMode = CLAY_SELECT_OBJECT;
            if (!ParseSelectionModeName(modeStr, reqMode)) {
                return CommandOutcome::Fail(
                    "mode must be Object, Face, Edge, or Vertex.", "invalid_enum", "/mode");
            }

            std::optional<std::string> targetObjectId;
            if (const Json* tgt = obj.Get("targetObjectId")) {
                if (!tgt->IsNull()) {
                    if (!tgt->IsString()) {
                        return CommandOutcome::Fail(
                            "targetObjectId must be a string.", "invalid_type", "/targetObjectId");
                    }
                    targetObjectId = tgt->AsString();
                }
            }
            if (reqMode != CLAY_SELECT_OBJECT && (!targetObjectId || targetObjectId->empty())) {
                return CommandOutcome::Fail(
                    "Component selection mode requires an explicit targetObjectId.",
                    "missing_required", "/targetObjectId");
            }

            const Selection selection(host);
            if (!selection)
                return CommandOutcome::Fail("Host does not provide clay.selection.", "unsupported");

            const SelectionSnapshotData before = CaptureSelectionSnapshot(selection, ctx);
            const char* tgtPtr = (reqMode == CLAY_SELECT_OBJECT) ? nullptr : targetObjectId->c_str();
            const bool applied = selection.SetMode(reqMode, tgtPtr, ctx);
            const SelectionSnapshotData after = CaptureSelectionSnapshot(selection, ctx);
            const bool changed = SelectionSnapshotsDiffer(before, after);

            const std::string canonicalTarget =
                after.mode == CLAY_SELECT_OBJECT
                    ? std::string{}
                    : (after.activeObject.empty() ? targetObjectId.value_or(std::string{}) : after.activeObject);

            const ClaySelectionMode canonicalMode = (applied || changed) ? after.mode : reqMode;
            Json canonical = Json::Object({
                {"mode", SelectionModeName(canonicalMode)},
            });
            if (canonicalMode != CLAY_SELECT_OBJECT) {
                canonical.Set("targetObjectId",
                              (applied || changed) ? canonicalTarget : targetObjectId.value_or(std::string{}));
            }

            Json res = Json::Object({
                {"mode", SelectionModeName(after.mode)},
                {"targetObjectId", after.mode == CLAY_SELECT_OBJECT ? Json::Null() : Json(canonicalTarget)},
                {"changed", changed},
            });
            return MakeOutcome(std::move(res), std::move(canonical), {}, CLAY_CMD_UNDO_HOST_ONLY);
        };
        if (!RegisterOne(host, registry, std::move(spec), error)) return false;
    }

    // 12. selection.selectParent
    {
        CommandSpec spec;
        spec.id = "selection.selectParent";
        spec.displayName = "Select Parent";
        spec.description = "Selects the resolved parent of one explicit prim.";
        spec.category = "Selection";
        spec.mutationKind = CLAY_COMMAND_MUTATION;
        spec.isUndoable = true;
        spec.isRepeatable = false;
        spec.audienceFlags = CLAY_CMD_AUDIENCE_AGENT | CLAY_CMD_AUDIENCE_INTERACTIVE;
        spec.inputSchemaJson = schema::Object({
            {"sourceObjectId", schema::PrimPath("Existing object whose immediate parent is selected.")},
        }, {"sourceObjectId"}).Dump();
        spec.resultSchemaJson = schema::Object({
            {"sourceObjectId", SchemaOneOf({schema::PrimPath(), SchemaNull()})},
            {"targetObjectId", SchemaOneOf({schema::PrimPath(), SchemaNull()})},
            {"changed", schema::Bool()},
        }, {"sourceObjectId", "targetObjectId", "changed"}).Dump();
        spec.sampleInputJson = Json::Object({
            {"sourceObjectId", "/World/Model/Mesh"},
        }).Dump();
        spec.sampleResultJson = Json::Object({
            {"sourceObjectId", "/World/Model/Mesh"},
            {"targetObjectId", "/World/Model"},
            {"changed", true},
        }).Dump();
        spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) {
            Json obj;
            CommandOutcome fail;
            if (!ParseJsonArgsObject(argsJson, obj, fail))
                return fail;

            std::string sourceId;
            if (!RequireStringField(obj, "sourceObjectId", sourceId, fail))
                return fail;

            const Scene scene(host);
            const Selection selection(host);
            if (!scene || !selection)
                return CommandOutcome::Fail("Required host services unavailable.", "unsupported");

            if (!scene.FindPrim(ctx, sourceId.c_str())) {
                return CommandOutcome::Fail(
                    "Source selection object not found: " + sourceId,
                    "unknown_target", "/sourceObjectId");
            }

            std::string parentPath;
            if (auto p = scene.GetParent(ctx, sourceId.c_str()))
                parentPath = *p;

            Json canonical = Json::Object({{"sourceObjectId", sourceId}});
            if (parentPath.empty()) {
                Json res = Json::Object({
                    {"sourceObjectId", sourceId},
                    {"targetObjectId", Json::Null()},
                    {"changed", false},
                });
                return MakeOutcome(std::move(res), std::move(canonical), {}, CLAY_CMD_UNDO_PLUGIN_ONLY);
            }

            const SelectionSnapshotData before = CaptureSelectionSnapshot(selection, ctx);
            clay::ext::SelectionSnapshot beforeSnap = selection.CaptureSnapshot(ctx);
            if (before.mode != CLAY_SELECT_OBJECT)
                selection.SetMode(CLAY_SELECT_OBJECT, nullptr, ctx);
            selection.ClearHover(ctx);
            const char* parentPtr = parentPath.c_str();
            selection.SetSelectedObjects(std::span<const char* const>(&parentPtr, 1u),
                                         CLAY_SEL_OP_REPLACE, parentPtr, ctx);

            const SelectionSnapshotData after = CaptureSelectionSnapshot(selection, ctx);
            const bool changed = SelectionSnapshotsDiffer(before, after);
            std::vector<uint8_t> undoPayload =
                FinalizeSnapshotUndo(selection, ctx, beforeSnap, before, after, changed);

            Json res = Json::Object({
                {"sourceObjectId", sourceId},
                {"targetObjectId", parentPath},
                {"changed", changed},
            });
            return MakeOutcome(std::move(res), std::move(canonical),
                               std::move(undoPayload), CLAY_CMD_UNDO_PLUGIN_ONLY);
        };
        if (!RegisterOne(host, registry, std::move(spec), error)) return false;
    }

    // 13. selection.walk
    {
        const Json compIds = schema::Array(
            ComponentIdSchema("Mesh stable component ID or curve control-point index."),
            "Bounded component IDs.", 1, 65536);
        CommandSpec spec;
        spec.id = "selection.walk";
        spec.displayName = "Walk Selection";
        spec.description =
            "Walks explicit seed components on one mesh or curve in a requested screen-space direction.";
        spec.category = "Selection";
        spec.mutationKind = CLAY_COMMAND_MUTATION;
        spec.isUndoable = true;
        spec.isRepeatable = false;
        spec.inputSchemaJson = schema::Object({
            {"objectId", schema::PrimPath("Explicit mesh or curve object ID.")},
            {"componentType", schema::Enum({"face", "edge", "vertex"})},
            {"seedIds", compIds},
            {"direction", schema::Enum({"up", "down", "left", "right"})},
        }, {"objectId", "componentType", "seedIds", "direction"},
           "Explicit component walk request.").Dump();
        spec.resultSchemaJson = schema::Object({
            {"objectId", schema::PrimPath()},
            {"componentType", schema::Enum({"face", "edge", "vertex"})},
            {"direction", schema::Enum({"up", "down", "left", "right"})},
            {"seedIds", compIds},
            {"selectedComponentIds", compIds},
            {"changed", schema::Bool()},
        }, {"objectId", "componentType", "direction", "seedIds", "selectedComponentIds", "changed"},
           "Authoritative walked component selection.").Dump();
        spec.sampleInputJson = Json::Object({
            {"objectId", "/World/Grid"},
            {"componentType", "vertex"},
            {"seedIds", Json::Array({4, 8})},
            {"direction", "right"},
        }).Dump();
        spec.sampleResultJson = Json::Object({
            {"objectId", "/World/Grid"},
            {"componentType", "vertex"},
            {"direction", "right"},
            {"seedIds", Json::Array({4, 8})},
            {"selectedComponentIds", Json::Array({5, 9})},
            {"changed", true},
        }).Dump();
        spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) {
            Json obj;
            CommandOutcome fail;
            if (!ParseJsonArgsObject(argsJson, obj, fail))
                return fail;

            std::string objectId, componentType, dirStr;
            if (!RequireStringField(obj, "objectId", objectId, fail) ||
                !RequireStringField(obj, "componentType", componentType, fail) ||
                !RequireStringField(obj, "direction", dirStr, fail)) {
                return fail;
            }
            ClaySelectionMode mode = CLAY_SELECT_VERTEX;
            if (!ParseComponentTypeToken(componentType, mode)) {
                return CommandOutcome::Fail(
                    "componentType must be face, edge, or vertex.",
                    "invalid_enum", "/componentType");
            }
            PickWalkDirection dir = PickWalkDirection::Up;
            if (!ParsePickWalkDirection(dirStr, dir)) {
                return CommandOutcome::Fail(
                    "direction must be up, down, left, or right.",
                    "invalid_enum", "/direction");
            }
            const Json* seedsVal = obj.Get("seedIds");
            if (!seedsVal) {
                return CommandOutcome::Fail(
                    "Missing required field 'seedIds'.",
                    "missing_required", "/seedIds");
            }
            std::vector<uint32_t> rawSeeds;
            std::string code, path, msg;
            if (!ParseStrictUInt32Array(*seedsVal, "/seedIds", rawSeeds, code, path, msg))
                return CommandOutcome::Fail(std::move(msg), std::move(code), std::move(path));
            if (rawSeeds.empty()) {
                return CommandOutcome::Fail(
                    "seedIds must contain at least one ID.",
                    "invalid_length", "/seedIds");
            }

            const Scene scene(host);
            const Selection selection(host);
            const MeshEdit meshEdit(host);
            const Curves curvesApi(host);
            if (!scene || !selection)
                return CommandOutcome::Fail("Required host services unavailable.", "unsupported");

            if (!scene.FindPrim(ctx, objectId.c_str())) {
                return CommandOutcome::Fail(
                    "Target must be a dynamic mesh, or an editable curve in vertex mode.",
                    "invalid_target", "/objectId");
            }

            PickWalkProjector projector;
            if (auto worldMat = scene.GetWorldMatrix(ctx, objectId.c_str()))
                projector.world = *worldMat;
            ClayViewportCamera lastCam{};
            const bool hasCam = TryGetLastActiveViewportCamera(lastCam) &&
                                projector.ConfigureFromCamera(lastCam);
            const Vec2 screenDir = PickWalkDirectionVector(dir);

            std::vector<uint32_t> validatedSeeds;
            std::vector<uint32_t> walkedIds;

            auto sessionRes = meshEdit
                ? meshEdit.BeginEdit(objectId.c_str(), "WalkSelectionQuery",
                                     CLAY_MESH_EDIT_INTENT_GENERIC, CLAY_MESH_RENDER_NONE, ctx)
                : Result<MeshEditSession>::Fail(CLAY_ERR_UNSUPPORTED, "mesh_edit unavailable");
            if (sessionRes && sessionRes.Value()) {
                MeshEditSession session = std::move(sessionRes.Value());
                if (!ValidateUniqueAndAliveComponents(session, mode, rawSeeds, validatedSeeds, "/seedIds", fail))
                    return fail;
                MeshTopologyCache topo;
                if (!topo.Load(session) || !topo.IsValid()) {
                    return CommandOutcome::Fail(
                        "Mesh component index is not ready.", "not_ready", "/objectId");
                }
                session.Cancel();

                if (!hasCam) {
                    std::vector<Vec3> samplePts;
                    samplePts.reserve(topo.VertexCount());
                    for (size_t i = 0; i < topo.VertexCount(); ++i) {
                        Vec3 p;
                        if (topo.TryVertexPosition(static_cast<int>(i), p))
                            samplePts.push_back(projector.world.TransformPoint(p));
                    }
                    if (LooksFlatInXZ(samplePts))
                        projector.ConfigureFallbackTopXZ();
                }

                walkedIds.reserve(validatedSeeds.size());
                if (mode == CLAY_SELECT_VERTEX) {
                    for (uint32_t sid : validatedSeeds) {
                        const auto dv = topo.DenseVertex(sid);
                        const int nextDense = dv ? PickWalkVertexDense(topo, projector, screenDir, *dv) : kNoDenseIndex;
                        const uint32_t nextId = topo.VertexIdAt(nextDense);
                        walkedIds.push_back(nextId != CLAY_INVALID_INDEX ? nextId : sid);
                    }
                } else if (mode == CLAY_SELECT_EDGE) {
                    for (uint32_t sid : validatedSeeds) {
                        const auto de = topo.DenseEdge(sid);
                        const int nextDense = de ? PickWalkEdgeDense(topo, projector, screenDir, *de) : kNoDenseIndex;
                        const uint32_t nextId = topo.EdgeIdAt(nextDense);
                        walkedIds.push_back(nextId != CLAY_INVALID_INDEX ? nextId : sid);
                    }
                } else {
                    for (uint32_t sid : validatedSeeds) {
                        const auto df = topo.DenseFace(sid);
                        const int nextDense = df ? PickWalkFaceDense(topo, projector, screenDir, *df) : kNoDenseIndex;
                        const uint32_t nextId = topo.FaceIdAt(nextDense);
                        walkedIds.push_back(nextId != CLAY_INVALID_INDEX ? nextId : sid);
                    }
                }
            } else {
                auto curveRes = (mode == CLAY_SELECT_VERTEX && curvesApi)
                    ? curvesApi.ReadBasisCurves(ctx, objectId.c_str())
                    : Result<BasisCurvesData>::Fail(CLAY_ERR_INVALID_ARGUMENT, "Not a curve");
                if (!curveRes || curveRes->points.empty()) {
                    return CommandOutcome::Fail(
                        "Target must be a dynamic mesh, or an editable curve in vertex mode.",
                        "invalid_target", "/objectId");
                }
                const BasisCurvesData& curves = curveRes.Value();
                for (size_t i = 0; i < rawSeeds.size(); ++i) {
                    if (rawSeeds[i] >= static_cast<uint32_t>(curves.points.size())) {
                        return CommandOutcome::Fail(
                            "Curve control-point index is out of range.",
                            "invalid_component", "/seedIds/" + std::to_string(i));
                    }
                }
                if (!hasCam) {
                    std::vector<Vec3> worldPts;
                    worldPts.reserve(curves.points.size());
                    for (const Vec3& p : curves.points)
                        worldPts.push_back(projector.world.TransformPoint(p));
                    if (LooksFlatInXZ(worldPts))
                        projector.ConfigureFallbackTopXZ();
                }

                validatedSeeds = rawSeeds;
                std::sort(validatedSeeds.begin(), validatedSeeds.end());
                validatedSeeds.erase(std::unique(validatedSeeds.begin(), validatedSeeds.end()),
                                     validatedSeeds.end());
                const bool closed = (curves.wrap == CLAY_CURVE_WRAP_PERIODIC);
                walkedIds.reserve(validatedSeeds.size());
                for (uint32_t sid : validatedSeeds) {
                    const int next = PickWalkCurvePoint(
                        curves.points, curves.curveVertexCounts, closed,
                        projector, screenDir, static_cast<int>(sid));
                    walkedIds.push_back(static_cast<uint32_t>(next));
                }
            }

            std::sort(walkedIds.begin(), walkedIds.end());
            walkedIds.erase(std::unique(walkedIds.begin(), walkedIds.end()), walkedIds.end());

            const SelectionSnapshotData before = CaptureSelectionSnapshot(selection, ctx);
            clay::ext::SelectionSnapshot beforeSnap = selection.CaptureSnapshot(ctx);
            const bool needsModeChange =
                (before.mode != mode) || (before.activeObject != objectId);
            if (needsModeChange && !selection.SetMode(mode, objectId.c_str(), ctx)) {
                beforeSnap.Reset();
                return CommandOutcome::Fail(
                    "The target cannot enter component selection mode.",
                    "invalid_target", "/objectId");
            }
            selection.SetSelectedComponents(mode, walkedIds, CLAY_SEL_OP_REPLACE, objectId.c_str(), ctx);

            const SelectionSnapshotData after = CaptureSelectionSnapshot(selection, ctx);
            const bool changed = SelectionSnapshotsDiffer(before, after);
            std::vector<uint8_t> undoPayload =
                FinalizeSnapshotUndo(selection, ctx, beforeSnap, before, after, changed);

            const std::vector<uint32_t>& postIds =
                (mode == CLAY_SELECT_FACE) ? after.selectedFaces
                : (mode == CLAY_SELECT_EDGE) ? after.selectedEdges
                                             : after.selectedVertices;
            Json canonical = Json::Object({
                {"objectId", objectId},
                {"componentType", componentType},
                {"seedIds", UInt32ArrayToJson(validatedSeeds)},
                {"direction", PickWalkDirectionToken(dir)},
            });
            Json res = Json::Object({
                {"objectId", objectId},
                {"componentType", componentType},
                {"direction", PickWalkDirectionToken(dir)},
                {"seedIds", UInt32ArrayToJson(validatedSeeds)},
                {"selectedComponentIds", UInt32ArrayToJson(postIds)},
                {"changed", changed},
            });
            return MakeOutcome(std::move(res), std::move(canonical),
                               std::move(undoPayload), CLAY_CMD_UNDO_PLUGIN_ONLY);
        };
        if (!RegisterOne(host, registry, std::move(spec), error)) return false;
    }

    return true;
}

} // namespace clay::selection_tools
