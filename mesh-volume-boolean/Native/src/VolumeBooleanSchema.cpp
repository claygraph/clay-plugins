#include "VolumeBooleanExtension.h"
#include "VolumeBooleanInputs.h"

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <functional>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>

namespace clay::volume_boolean {
namespace {

constexpr const char* kCommandId = "mesh.setBooleanInputs";
constexpr const char* kCommandName = "Set Boolean Inputs";
constexpr const char* kSchemaViewId = "clay.boolean.inputs";
constexpr const char* kMeshOpTypeId = "clay.volumeBoolean";
constexpr size_t kMaxInputs = 10'000;

std::string FieldName(std::string_view instance, std::string_view leaf) {
    std::string out;
    out.reserve(13u + instance.size() + 1u + leaf.size());
    out.append("clay:boolean:");
    out.append(instance);
    out.push_back(':');
    out.append(leaf);
    return out;
}

bool IsValidAbsolutePrimPath(std::string_view path) noexcept {
    if (path.size() < 2u || path.front() != '/' || path.back() == '/')
        return false;
    size_t pos = 1u;
    while (pos < path.size()) {
        const size_t slash = path.find('/', pos);
        const std::string_view segment =
            (slash == std::string_view::npos) ? path.substr(pos) : path.substr(pos, slash - pos);
        if (!clay::IsValidVolumeBooleanIdentifier(segment))
            return false;
        if (slash == std::string_view::npos)
            break;
        pos = slash + 1u;
    }
    return true;
}

bool ParseQualifiedSchemaInstance(std::string_view qualified, std::string_view& outInstance) noexcept {
    const size_t colon = qualified.find(':');
    if (colon == std::string_view::npos)
        return false;
    const std::string_view base = qualified.substr(0, colon);
    const std::string_view inst = qualified.substr(colon + 1u);
    if (base != clay::kVolumeBooleanSchema || !clay::IsValidVolumeBooleanIdentifier(inst))
        return false;
    outInstance = inst;
    return true;
}

std::string EncodeSetBooleanInputsArgs(
    std::string_view meshId,
    std::string_view schema,
    const std::vector<clay::VolumeBooleanInput>& inputs) {
    clay::ext::Json inputsArr = clay::ext::Json::Array();
    for (const auto& rec : inputs) {
        inputsArr.Push(clay::ext::Json::Object({
            {"id", rec.id},
            {"meshId", rec.meshId},
            {"operation", rec.operation},
            {"enabled", rec.enabled},
        }));
    }
    return clay::ext::Json::Object({
        {"meshId", meshId},
        {"schema", schema},
        {"inputs", std::move(inputsArr)},
    }).Dump();
}

// ============================================================================
// Stack storage state (for command authoring and undo/redo payloads)
// ============================================================================

struct StackPropertyState {
    std::vector<std::string> ids;
    std::vector<int32_t> slots;
    std::vector<std::string> operations;
    std::vector<uint8_t> enabled;
    std::vector<std::string> meshes;

    bool operator==(const StackPropertyState& other) const noexcept = default;
};

bool IsMeshPrim(const clay::ext::Scene& scene,
                ClayCommandContext* ctx,
                const std::string& primPath) {
    if (!IsValidAbsolutePrimPath(primPath))
        return false;
    auto handleRes = scene.FindPrim(ctx, primPath.c_str());
    if (!handleRes)
        return false;
    if (auto typeRes = scene.GetPrimTypeId(ctx, *handleRes); typeRes && *typeRes == "mesh")
        return true;
    return scene.HasSourceMesh(ctx, primPath.c_str());
}

bool ReadStackState(const clay::ext::Scene& scene,
                    ClayCommandContext* ctx,
                    const std::string& meshId,
                    std::string_view instance,
                    StackPropertyState& outState) {
    outState = {};
    auto enabledFlag = scene.ReadAttribute(ctx, meshId.c_str(), FieldName(instance, "enabled").c_str());
    auto idsVal = scene.ReadAttribute(ctx, meshId.c_str(), FieldName(instance, "inputIds").c_str());
    auto slotsVal = scene.ReadAttribute(ctx, meshId.c_str(), FieldName(instance, "inputSlots").c_str());
    auto opsVal = scene.ReadAttribute(ctx, meshId.c_str(), FieldName(instance, "operations").c_str());
    auto inputEnabledVal = scene.ReadAttribute(ctx, meshId.c_str(), FieldName(instance, "inputEnabled").c_str());
    auto targetsVal = scene.ReadRelationshipTargets(ctx, meshId.c_str(), FieldName(instance, "meshes").c_str());

    if (!enabledFlag || !idsVal || !slotsVal || !opsVal || !inputEnabledVal || !targetsVal)
        return false;

    if (idsVal->Type() != CLAY_VAL_STRING_ARRAY ||
        slotsVal->Type() != CLAY_VAL_INT32_ARRAY ||
        opsVal->Type() != CLAY_VAL_STRING_ARRAY ||
        inputEnabledVal->Type() != CLAY_VAL_BOOL_ARRAY) {
        return false;
    }

    outState.ids = idsVal->As<std::vector<std::string>>();
    outState.slots = slotsVal->As<std::vector<int32_t>>();
    outState.operations = opsVal->As<std::vector<std::string>>();
    outState.enabled = inputEnabledVal->As<std::vector<uint8_t>>();
    outState.meshes = std::move(*targetsVal);
    return true;
}

bool WriteStackStateAtomically(const clay::ext::Scene& scene,
                               ClayCommandContext* ctx,
                               const std::string& meshId,
                               std::string_view instance,
                               const StackPropertyState& state,
                               std::string& outError) {
    auto batchRes = scene.BeginUndoGroup(ctx, kCommandName);

    const bool ok =
        scene.WriteAttribute(
                 ctx,
                 meshId.c_str(),
                 FieldName(instance, "inputIds").c_str(),
                 clay::ext::VariantValue::StringArray(state.ids),
                 "token[]")
            .Ok() &&
        scene.WriteAttribute(
                 ctx,
                 meshId.c_str(),
                 FieldName(instance, "inputSlots").c_str(),
                 clay::ext::VariantValue::Int32Array(state.slots),
                 "int[]")
            .Ok() &&
        scene.WriteAttribute(
                 ctx,
                 meshId.c_str(),
                 FieldName(instance, "operations").c_str(),
                 clay::ext::VariantValue::StringArray(state.operations),
                 "token[]")
            .Ok() &&
        scene.WriteAttribute(
                 ctx,
                 meshId.c_str(),
                 FieldName(instance, "inputEnabled").c_str(),
                 clay::ext::VariantValue::BoolArray(state.enabled),
                 "bool[]")
            .Ok() &&
        scene.SetRelationshipTargets(
                 ctx,
                 meshId.c_str(),
                 FieldName(instance, "meshes").c_str(),
                 state.meshes)
            .Ok();

    if (!ok) {
        if (batchRes && batchRes->Active())
            batchRes->Cancel();
        outError = "Unable to author Boolean inputs; no changes were kept.";
        return false;
    }
    if (batchRes && batchRes->Active())
        (void)batchRes->Commit();
    return true;
}

struct DecodedInputsArgs {
    std::string meshId;
    std::string schema;
    std::vector<clay::VolumeBooleanInput> inputs;
};

bool DecodeSetBooleanInputsArgs(std::string_view argsJson,
                                DecodedInputsArgs& out,
                                std::string& outError) {
    out = {};
    clay::ext::Json root;
    if (!clay::ext::Json::Parse(argsJson, root) || !root.IsObject()) {
        outError = "Arguments must be a JSON object.";
        return false;
    }
    const auto* meshId = root.Get("meshId");
    const auto* schema = root.Get("schema");
    const auto* inputs = root.Get("inputs");
    if (!meshId || !meshId->IsString() || !schema || !schema->IsString() ||
        !inputs || !inputs->IsArray()) {
        outError = "Expected required fields 'meshId', 'schema', and 'inputs'.";
        return false;
    }
    if (root.Size() != 3u) {
        outError = "Unexpected extra properties in mesh.setBooleanInputs arguments.";
        return false;
    }
    out.meshId = meshId->AsString();
    out.schema = schema->AsString();
    const auto& arr = inputs->AsArray();
    out.inputs.reserve(arr.size());
    for (const clay::ext::Json& item : arr) {
        if (!item.IsObject() || item.Size() != 4u) {
            outError = "Each Boolean input record must contain exactly id, meshId, operation, and enabled.";
            return false;
        }
        const auto* id = item.Get("id");
        const auto* targetMesh = item.Get("meshId");
        const auto* op = item.Get("operation");
        const auto* enabled = item.Get("enabled");
        if (!id || !id->IsString() || !targetMesh || !targetMesh->IsString() ||
            !op || !op->IsString() || !enabled || !enabled->IsBool()) {
            outError = "Invalid field types in Boolean input record.";
            return false;
        }
        out.inputs.push_back({id->AsString(), targetMesh->AsString(), op->AsString(), enabled->AsBool()});
    }
    return true;
}

// ============================================================================
// Inspector view: BooleanStackView over clay.ui
// ============================================================================

struct BooleanInputDragPayload {
    uint64_t ownerHash = 0;
    int32_t index = -1;
};

constexpr const char* kDragDropType = "ClayBooleanInput";

void DrawBooleanStackView(const clay::ext::HostContext& host,
                          const clay::ext::InspectorContext& inspector) {
    const std::string_view primaryView = inspector.PrimaryPrimPath();
    const std::string_view rawSchemaView = inspector.SchemaInstanceName();
    if (primaryView.empty() || rawSchemaView.empty()) {
        inspector.DrawPropertyMessageBox(
            "boolean_unavailable", "Preparing Boolean inputs.", CLAY_SEVERITY_INFO);
        return;
    }

    const std::string primaryPath(primaryView);
    std::string qualifiedSchema;
    std::string instance;
    std::string_view parsedInstance;
    if (ParseQualifiedSchemaInstance(rawSchemaView, parsedInstance)) {
        qualifiedSchema = std::string(rawSchemaView);
        instance = std::string(parsedInstance);
    } else if (clay::IsValidVolumeBooleanIdentifier(rawSchemaView)) {
        instance = std::string(rawSchemaView);
        qualifiedSchema = std::string(clay::kVolumeBooleanSchema) + ":" + instance;
    } else {
        inspector.DrawPropertyMessageBox(
            "boolean_unavailable", "Preparing Boolean inputs.", CLAY_SEVERITY_INFO);
        return;
    }

    clay::ext::Scene scene(host);
    if (!scene.Available()) {
        inspector.DrawPropertyMessageBox(
            "boolean_unavailable", "Preparing Boolean inputs.", CLAY_SEVERITY_INFO);
        return;
    }

    StackPropertyState rawState;
    if (!ReadStackState(scene, nullptr, primaryPath, instance, rawState)) {
        inspector.DrawPropertyMessageBox(
            "boolean_unavailable", "Preparing Boolean inputs.", CLAY_SEVERITY_INFO);
        return;
    }

    std::vector<clay::VolumeBooleanInput> inputs;
    std::string diagnostic;
    if (!clay::AssembleVolumeBooleanInputs(
            rawState.ids,
            rawState.slots,
            rawState.operations,
            rawState.enabled,
            rawState.meshes,
            inputs,
            &diagnostic)) {
        inputs.clear();
    }

    if (!diagnostic.empty()) {
        inspector.DrawPropertyMessageBox(
            "boolean_invalid", diagnostic.c_str(), CLAY_SEVERITY_WARNING);
    }

    const auto commit = [&](const std::vector<clay::VolumeBooleanInput>& next) {
        const std::string argsJson = EncodeSetBooleanInputsArgs(primaryPath, qualifiedSchema, next);
        return inspector.ExecuteCommand(kCommandId, argsJson.c_str(), nullptr);
    };

    const clay::ext::UiBuilder ui = inspector.Ui();
    if (!ui.Valid())
        return;

    if (ui.Button("+ Add Input", -1.0f, 0.0f)) {
        auto next = inputs;
        size_t serial = 1u;
        std::string name;
        do {
            name = "input" + std::to_string(serial++);
        } while (std::any_of(next.begin(), next.end(),
                             [&](const auto& item) { return item.id == name; }));
        next.push_back({std::move(name), {}, "Union", true});
        (void)commit(next);
        return;
    }

    if (inputs.empty() && diagnostic.empty()) {
        ui.TextColored({0.62f, 0.65f, 0.70f, 1.0f}, "Add a mesh to begin the Boolean stack.");
        return;
    }

    const std::string ownerKey = primaryPath + "." + FieldName(instance, "enabled");
    const uint64_t ownerHash = static_cast<uint64_t>(std::hash<std::string>{}(ownerKey));

    int removeIndex = -1;
    int moveFrom = -1;
    int moveTo = -1;

    for (size_t i = 0; i < inputs.size(); ++i) {
        const auto& input = inputs[i];
        ui.Separator();
        ui.PushId(input.id.c_str());

        (void)ui.Button("::##move");
        {
            const BooleanInputDragPayload payload{ownerHash, static_cast<int32_t>(i)};
            const std::span<const uint8_t> bytes(
                reinterpret_cast<const uint8_t*>(&payload), sizeof(payload));
            const std::string preview = "Move input " + std::to_string(i + 1u);
            if (ui.BeginDragDropSource(kDragDropType, bytes, preview.c_str()))
                ui.EndDragDropSource();
        }
        if (ui.BeginDragDropTarget()) {
            std::vector<uint8_t> dropped;
            if (ui.AcceptDragDropPayload(kDragDropType, dropped) &&
                dropped.size() == sizeof(BooleanInputDragPayload)) {
                BooleanInputDragPayload drag{};
                std::memcpy(&drag, dropped.data(), sizeof(drag));
                if (drag.ownerHash == ownerHash && drag.index >= 0 &&
                    static_cast<size_t>(drag.index) < inputs.size() &&
                    static_cast<size_t>(drag.index) != i) {
                    moveFrom = drag.index;
                    moveTo = static_cast<int>(i);
                }
            }
            ui.EndDragDropTarget();
        }
        ui.Tooltip("Drag to reorder input");

        ui.SameLine();
        bool enabled = input.enabled;
        if (ui.Checkbox("##enabled", enabled)) {
            auto next = inputs;
            next[i].enabled = enabled;
            (void)commit(next);
        }

        ui.SameLine();
        for (const char* op : {"Union", "Difference", "Intersection", "Base"}) {
            if (ui.RadioButton(op, input.operation == op)) {
                auto next = inputs;
                next[i].operation = op;
                (void)commit(next);
            }
            ui.SameLine();
        }

        ui.BeginDisabled(i == 0u);
        if (ui.Button("^##up")) {
            moveFrom = static_cast<int>(i);
            moveTo = static_cast<int>(i) - 1;
        }
        ui.EndDisabled();

        ui.SameLine();
        ui.BeginDisabled(i + 1u >= inputs.size());
        if (ui.Button("v##down")) {
            moveFrom = static_cast<int>(i);
            moveTo = static_cast<int>(i) + 1;
        }
        ui.EndDisabled();

        ui.SameLine();
        if (ui.Button("X##remove"))
            removeIndex = static_cast<int>(i);

        ui.BeginDisabled(!input.enabled);
        std::string meshPath = input.meshId;
        clay::ext::InspectorRowOptions meshOpts;
        meshOpts.tooltip = "Select another mesh prim to combine in this Boolean stack.";
        if (inspector.PrimRefRow("Mesh", meshPath, "renderable.mesh", meshOpts)) {
            if (meshPath.empty() || meshPath != primaryPath) {
                auto next = inputs;
                next[i].meshId = std::move(meshPath);
                (void)commit(next);
            }
        }
        ui.EndDisabled();

        ui.PopId();
        ui.Spacing();
    }

    if (removeIndex >= 0 && static_cast<size_t>(removeIndex) < inputs.size()) {
        auto next = inputs;
        next.erase(next.begin() + removeIndex);
        (void)commit(next);
    } else if (moveFrom >= 0 && moveTo >= 0 && moveTo != moveFrom &&
               static_cast<size_t>(moveFrom) < inputs.size() &&
               static_cast<size_t>(moveTo) < inputs.size()) {
        auto next = inputs;
        auto item = std::move(next[static_cast<size_t>(moveFrom)]);
        next.erase(next.begin() + moveFrom);
        next.insert(next.begin() + moveTo, std::move(item));
        (void)commit(next);
    }
}

constexpr const char* kInputSchemaJson = R"json({
  "type": "object",
  "additionalProperties": false,
  "required": ["meshId", "schema", "inputs"],
  "properties": {
    "meshId": {
      "type": "string",
      "description": "Absolute USD prim path identifying a Clay Graph prim.",
      "minLength": 1
    },
    "schema": {
      "type": "string",
      "description": "Qualified ClayVolumeBooleanAPI instance on the mesh."
    },
    "inputs": {
      "type": "array",
      "description": "Exact ordered records; null and repeated mesh references are retained.",
      "minItems": 0,
      "maxItems": 10000,
      "items": {
        "type": "object",
        "additionalProperties": false,
        "required": ["id", "meshId", "operation", "enabled"],
        "properties": {
          "id": {
            "type": "string",
            "description": "Unique namespace-safe record identity."
          },
          "meshId": {
            "type": "string",
            "description": "Absolute mesh prim path, or empty for an unassigned input."
          },
          "operation": {
            "type": "string",
            "enum": ["Union", "Difference", "Intersection", "Base"]
          },
          "enabled": {
            "type": "boolean"
          }
        }
      }
    }
  }
})json";

constexpr const char* kResultSchemaJson = R"json({
  "type": "object",
  "additionalProperties": false,
  "required": ["meshId", "schema", "inputCount", "changed"],
  "properties": {
    "meshId": {
      "type": "string",
      "description": "Absolute USD prim path identifying a Clay Graph prim.",
      "minLength": 1
    },
    "schema": {
      "type": "string"
    },
    "inputCount": {
      "type": "integer",
      "minimum": 0,
      "maximum": 10000
    },
    "changed": {
      "type": "boolean"
    }
  }
})json";

constexpr const char* kExampleArgsJson =
    R"json({"meshId":"/World/Result","schema":"ClayVolumeBooleanAPI:boolean1","inputs":[]})json";

constexpr const char* kExampleResultJson =
    R"json({"meshId":"/World/Result","schema":"ClayVolumeBooleanAPI:boolean1","inputCount":0,"changed":true})json";

} // namespace

bool SchemaRegistration::Register(const clay::ext::HostContext& host, std::string& error) {
    // 1. Register USD relationship slot sync so deleting/renaming target prims updates inputSlots.
    clay::ext::RelationshipSlotSyncSpec slotSync;
    slotSync.schemaIdentifier = clay::kVolumeBooleanSchema;
    slotSync.relationshipName = "clay:boolean:__INSTANCE_NAME__:meshes";
    slotSync.slotsAttributeName = "clay:boolean:__INSTANCE_NAME__:inputSlots";
    if (auto res = schema_.RegisterRelationshipSlotSync(host, slotSync); !res) {
        error = res.Message();
        return false;
    }

    // 2. Register USD property authoring policy protecting the 5 correlated properties.
    clay::ext::UsdPropertyPolicySpec policy;
    policy.schemaIdentifier = clay::kVolumeBooleanSchema;
    policy.properties = {
        "clay:boolean:__INSTANCE_NAME__:inputIds",
        "clay:boolean:__INSTANCE_NAME__:inputSlots",
        "clay:boolean:__INSTANCE_NAME__:operations",
        "clay:boolean:__INSTANCE_NAME__:inputEnabled",
        "clay:boolean:__INSTANCE_NAME__:meshes",
    };
    policy.guidance =
        "Use the Boolean Stack controls or mesh.setBooleanInputs to edit correlated records atomically.";
    if (auto res = schema_.RegisterUsdPropertyPolicy(host, policy); !res) {
        error = res.Message();
        return false;
    }

    // 3. Register Quality section schema properties (voxelSize, bandwidth, smoothIterations).
    {
        clay::ext::SchemaPropertySpec voxel;
        voxel.schemaIdentifier = clay::kVolumeBooleanSchema;
        voxel.propertyId = "clay:boolean:__INSTANCE_NAME__:voxelSize";
        voxel.section = "Quality";
        voxel.displayOrder = 0;
        voxel.valueRole = CLAY_VALUE_ROLE_DISTANCE;
        voxel.minValue = 0.0;
        voxel.keyable = true;
        if (auto res = schema_.RegisterProperty(host, voxel); !res) {
            error = res.Message();
            return false;
        }
    }
    {
        clay::ext::SchemaPropertySpec bandwidth;
        bandwidth.schemaIdentifier = clay::kVolumeBooleanSchema;
        bandwidth.propertyId = "clay:boolean:__INSTANCE_NAME__:bandwidth";
        bandwidth.section = "Quality";
        bandwidth.displayOrder = 1;
        bandwidth.minValue = 2.0;
        bandwidth.maxValue = 8.0;
        bandwidth.keyable = true;
        if (auto res = schema_.RegisterProperty(host, bandwidth); !res) {
            error = res.Message();
            return false;
        }
    }
    {
        clay::ext::SchemaPropertySpec smooth;
        smooth.schemaIdentifier = clay::kVolumeBooleanSchema;
        smooth.propertyId = "clay:boolean:__INSTANCE_NAME__:smoothIterations";
        smooth.section = "Quality";
        smooth.displayOrder = 2;
        smooth.minValue = 0.0;
        smooth.maxValue = 20.0;
        smooth.keyable = true;
        smooth.stepped = true;
        if (auto res = schema_.RegisterProperty(host, smooth); !res) {
            error = res.Message();
            return false;
        }
    }

    // 4. Register atomic undoable command "mesh.setBooleanInputs".
    clay::ext::CommandSpec cmd;
    cmd.id = kCommandId;
    cmd.displayName = kCommandName;
    cmd.description =
        "Atomically replaces the ordered input records of one native Volume Boolean schema instance.";
    cmd.category = "Mesh";
    cmd.mutationKind = CLAY_COMMAND_MUTATION;
    cmd.isUndoable = true;
    cmd.isRepeatable = true;
    cmd.inputSchemaJson = kInputSchemaJson;
    cmd.resultSchemaJson = kResultSchemaJson;
    cmd.sampleInputJson = kExampleArgsJson;
    cmd.sampleResultJson = kExampleResultJson;
    cmd.execute = [this, host](ClayCommandContext* ctx, std::string_view argsJson) -> clay::ext::CommandOutcome {
        DecodedInputsArgs args;
        std::string decodeError;
        if (!DecodeSetBooleanInputsArgs(argsJson, args, decodeError))
            return clay::ext::CommandOutcome::Fail(std::move(decodeError));

        clay::ext::Scene scene(host);
        if (!scene.Available())
            return clay::ext::CommandOutcome::Fail("Host does not provide clay.scene.");

        std::string_view instance;
        if (!ParseQualifiedSchemaInstance(args.schema, instance) ||
            !IsMeshPrim(scene, ctx, args.meshId)) {
            return clay::ext::CommandOutcome::Fail(
                "Choose an applied Volume Boolean instance on a mesh.");
        }

        StackPropertyState prevState;
        if (!ReadStackState(scene, ctx, args.meshId, instance, prevState)) {
            return clay::ext::CommandOutcome::Fail(
                "Choose an applied Volume Boolean instance on a mesh.");
        }

        if (args.inputs.size() > kMaxInputs)
            return clay::ext::CommandOutcome::Fail("A Boolean stack supports at most 10000 inputs.");

        StackPropertyState nextState;
        nextState.ids.reserve(args.inputs.size());
        nextState.slots.reserve(args.inputs.size());
        nextState.operations.reserve(args.inputs.size());
        nextState.enabled.reserve(args.inputs.size());

        std::unordered_set<std::string_view> seenIds;
        for (const clay::VolumeBooleanInput& input : args.inputs) {
            if (!clay::IsValidVolumeBooleanIdentifier(input.id) ||
                !seenIds.insert(input.id).second ||
                !clay::IsVolumeBooleanOperation(input.operation)) {
                return clay::ext::CommandOutcome::Fail(
                    "Boolean input IDs must be unique identifiers and operations must be valid.");
            }
            int32_t slot = -1;
            if (!input.meshId.empty()) {
                if (input.meshId == args.meshId || !IsMeshPrim(scene, ctx, input.meshId)) {
                    return clay::ext::CommandOutcome::Fail(
                        "Boolean inputs must reference other mesh prims or be unassigned.");
                }
                const auto it = std::find(
                    nextState.meshes.begin(), nextState.meshes.end(), input.meshId);
                if (it == nextState.meshes.end()) {
                    slot = static_cast<int32_t>(nextState.meshes.size());
                    nextState.meshes.push_back(input.meshId);
                } else {
                    slot = static_cast<int32_t>(it - nextState.meshes.begin());
                }
            }
            nextState.ids.push_back(input.id);
            nextState.slots.push_back(slot);
            nextState.operations.push_back(input.operation);
            nextState.enabled.push_back(input.enabled ? 1u : 0u);
        }

        std::string writeError;
        if (!WriteStackStateAtomically(scene, ctx, args.meshId, instance, nextState, writeError))
            return clay::ext::CommandOutcome::Fail(std::move(writeError));

        commandsExecuted_.fetch_add(1u, std::memory_order_relaxed);
        const bool changed = (prevState != nextState);

        const clay::ext::Json result = clay::ext::Json::Object({
            {"meshId", args.meshId},
            {"schema", args.schema},
            {"inputCount", static_cast<int64_t>(args.inputs.size())},
            {"changed", changed},
        });
        return clay::ext::CommandOutcome::OkJson(
            result, {}, CLAY_CMD_UNDO_HOST_ONLY);
    };
    if (auto res = commands_.Register(host, std::move(cmd)); !res) {
        error = res.Message();
        return false;
    }

    // 5. Register custom inspector schema view ("clay.boolean.inputs") via clay.ui.
    clay::ext::SchemaViewSpec view;
    view.viewId = kSchemaViewId;
    view.schemaIdentifier = clay::kVolumeBooleanSchema;
    view.displayName = "Volume Boolean";
    view.kind = CLAY_SCHEMA_VIEW_APPLIED_API;
    view.order = 0;
    view.defaultOpen = true;
    view.consumerTypeId = kMeshOpTypeId;
    view.coveredProperties = {
        "clay:boolean:__INSTANCE_NAME__:inputIds",
        "clay:boolean:__INSTANCE_NAME__:inputSlots",
        "clay:boolean:__INSTANCE_NAME__:operations",
        "clay:boolean:__INSTANCE_NAME__:inputEnabled",
        "clay:boolean:__INSTANCE_NAME__:meshes",
    };
    view.isAvailable = [](std::string_view, std::span<const char* const>) { return true; };
    view.draw = [host](const clay::ext::InspectorContext& inspector) {
        DrawBooleanStackView(host, inspector);
    };
    if (!ui_.RegisterSchemaView(host, std::move(view), error))
        return false;

    return true;
}

void SchemaRegistration::Unregister() noexcept {
    ui_.Clear();
    commands_.Clear();
    schema_.Clear();
}

} // namespace clay::volume_boolean
