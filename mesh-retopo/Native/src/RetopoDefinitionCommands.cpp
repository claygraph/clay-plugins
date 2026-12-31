#include "RetopoDefinitionCommands.h"

#include "RetopoDefinition.h"

#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace clay::retopo {
namespace {

using clay::ext::CommandOutcome;
using clay::ext::CommandRegistry;
using clay::ext::CommandSpec;
using clay::ext::HostContext;
using clay::ext::Json;
using clay::ext::Scene;

enum class DefinitionMode {
    Create,
    Set,
    Get,
};

CommandOutcome StructuredFail(std::string code, std::string path, std::string message) {
    return CommandOutcome::Fail(std::move(message), std::move(code), std::move(path));
}

std::string MakeResultJson(const std::string& id,
                           const RetopoDefinition& definition,
                           bool changed) {
    return Json::Object({
               {"definitionId", Json(id)},
               {"definition", RetopoDefinitionValue(definition)},
               {"changed", Json(changed)},
           })
        .Dump();
}

Json MakeExampleDefinitionJson() {
    RetopoDefinition example;
    example.settings.sampleSpacing = 0.25f;
    example.settings.autoSpacing = false;
    for (Vec3 point : std::vector<Vec3>{{0, 0, 0}, {1, 0, 0}, {1, 0, 1}, {0, 0, 1}}) {
        Anchor anchor;
        anchor.id = example.guides.nextAnchorId++;
        anchor.point.world = point;
        anchor.point.normal = {0, 1, 0};
        anchor.point.hasNormal = true;
        example.guides.anchors.push_back(anchor);
    }
    for (int i = 0; i < 4; ++i) {
        Segment segment;
        segment.id = example.guides.nextSegmentId++;
        segment.anchorA = i + 1;
        segment.anchorB = (i + 1) % 4 + 1;
        segment.controls = {
            example.guides.anchors[static_cast<size_t>(i)].point,
            example.guides.anchors[static_cast<size_t>((i + 1) % 4)].point,
        };
        example.guides.segments.push_back(std::move(segment));
    }
    PatchFace face;
    face.id = example.guides.nextFaceId++;
    face.anchors = {1, 2, 3, 4};
    face.segments = {1, 2, 3, 4};
    face.cornerIndices = {0, 1, 2, 3};
    example.guides.faces.push_back(std::move(face));
    return RetopoDefinitionValue(example);
}

CommandOutcome ExecuteDefinitionCommand(DefinitionMode mode,
                                        ClayCommandContext* ctx,
                                        std::string_view argsJson) {
    const Scene scene = GetRetopoHost().Scene();
    if (!scene.Available())
        return CommandOutcome::Fail("Host does not provide clay.scene.");

    Json args;
    std::string parseErr;
    if (!ParseJson(argsJson.empty() ? "{}" : argsJson, args, &parseErr) || !args.IsObject()) {
        return StructuredFail("invalid_arguments", "$",
                              parseErr.empty() ? "Command arguments must be a JSON object." : parseErr);
    }

    const bool isQuery = (mode == DefinitionMode::Get);
    for (const auto& [k, ignored] : args.AsObject()) {
        (void)ignored;
        const bool allowed = (k == "definitionId") ||
                             (!isQuery && k == "definition") ||
                             (mode == DefinitionMode::Set && k == "expectedDefinition");
        if (!allowed) {
            return StructuredFail("unknown_property", "$." + k,
                                  "Unexpected property in Retopo definition command arguments.");
        }
    }

    const Json* idVal = args.Get("definitionId");
    if (!idVal || !idVal->IsString() || idVal->AsString().empty())
        return StructuredFail("missing_required_property", "$.definitionId", "definitionId is required.");

    const std::string definitionId = idVal->AsString();
    if (!IsValidAbsoluteUsdPrimPath(definitionId))
        return CommandOutcome::Fail("Retopo definition requires an absolute prim path in an open stage.");

    if (isQuery) {
        try {
            const RetopoDefinition def = ReadRetopoDefinition(scene, ctx, definitionId);
            return CommandOutcome::Ok(MakeResultJson(definitionId, def, false));
        } catch (const std::exception& e) {
            return CommandOutcome::Fail(e.what());
        }
    }

    RetopoDefinition definition;
    if (const Json* defVal = args.Get("definition")) {
        try {
            definition = DecodeRetopoDefinition(*defVal);
        } catch (const std::exception& e) {
            return StructuredFail("invalid_value", "$.definition", e.what());
        }
    } else if (mode == DefinitionMode::Set) {
        return StructuredFail("missing_required_property", "$.definition", "definition is required.");
    }

    std::optional<RetopoDefinition> expectedDefinition;
    if (mode == DefinitionMode::Set) {
        if (const Json* expVal = args.Get("expectedDefinition")) {
            try {
                expectedDefinition = DecodeRetopoDefinition(*expVal);
            } catch (const std::exception& e) {
                return StructuredFail("invalid_value", "$.expectedDefinition", e.what());
            }
        }
    }

    const auto existingUsdType = scene.GetPrimUsdTypeName(ctx, definitionId.c_str());
    const bool primExists = existingUsdType.Ok();
    if (mode == DefinitionMode::Create) {
        if (primExists)
            return CommandOutcome::Fail("Create requires an unused path; set requires a ClayRetopoDefinition.");
    } else {
        if (!primExists || *existingUsdType != "ClayRetopoDefinition")
            return CommandOutcome::Fail("Create requires an unused path; set requires a ClayRetopoDefinition.");
    }

    const std::string parentPath = UsdParentPath(definitionId);
    if (parentPath != "/") {
        if (!scene.GetPrimUsdTypeName(ctx, parentPath.c_str()).Ok())
            return CommandOutcome::Fail("Retopo definition parent does not exist.");
    }

    std::string editReason;
    if (!scene.CanEditPrimPath(ctx, definitionId.c_str(), &editReason)) {
        return CommandOutcome::Fail(
            editReason.empty() ? "Retopo definition is not editable in this layer." : editReason);
    }

    try {
        std::optional<RetopoDefinition> current;
        if (mode == DefinitionMode::Set) {
            current = ReadRetopoDefinition(scene, ctx, definitionId);
            if (expectedDefinition && !RetopoDefinitionsExactlyEqual(*current, *expectedDefinition)) {
                return StructuredFail(
                    "conflict", "$.expectedDefinition",
                    "Retopo definition changed outside this edit. Reload before editing.");
            }
            if (RetopoDefinitionsExactlyEqual(*current, definition))
                return CommandOutcome::Ok(MakeResultJson(definitionId, definition, false));
        }

        std::set<std::string> bindings{definition.outputMeshId};
        bindings.insert(definition.referenceMeshIds.begin(), definition.referenceMeshIds.end());
        for (const Anchor& a : definition.guides.anchors)
            bindings.insert(a.point.objectId);
        for (const Segment& s : definition.guides.segments) {
            for (const SurfacePoint& p : s.controls)
                bindings.insert(p.objectId);
        }

        for (const std::string& id : bindings) {
            if (id.empty())
                continue;
            if (!IsValidAbsoluteUsdPrimPath(id)) {
                return StructuredFail("invalid_value", "$.definition",
                                      "Retopo bindings require absolute mesh prim paths.");
            }
            if (auto boundUsdType = scene.GetPrimUsdTypeName(ctx, id.c_str())) {
                bool isMesh = (*boundUsdType == "Mesh");
                if (!isMesh) {
                    if (auto handle = scene.FindPrim(ctx, id.c_str())) {
                        if (auto regType = scene.GetPrimTypeId(ctx, *handle);
                            regType && *regType == "mesh") {
                            isMesh = true;
                        }
                    }
                }
                if (!isMesh) {
                    return StructuredFail("incompatible_target_type", "$.definition",
                                          "Retopo bindings must identify meshes.");
                }
            }
        }

        ValidateRetopoDefinition(definition);
        definition.meshSettings.edgeLength = definition.settings.sampleSpacing;
    } catch (const std::exception& e) {
        return CommandOutcome::Fail(e.what());
    }

    const char* batchLabel = (mode == DefinitionMode::Create)
        ? "Create Retopo Definition"
        : "Set Retopo Definition";

    auto undoRes = scene.BeginUndoGroup(ctx, batchLabel);
    if (!undoRes) {
        return CommandOutcome::Fail(
            undoRes.Message().empty() ? "Retopo definition requires idle scene history." : undoRes.Message());
    }
    auto undoBatch = std::move(*undoRes);

    try {
        if (mode == DefinitionMode::Create) {
            auto defineRes = scene.DefineTypedPrim(ctx, definitionId.c_str(), "ClayRetopoDefinition");
            if (!defineRes) {
                throw std::runtime_error(
                    defineRes.Message().empty() ? "Could not create Retopo Definition." : defineRes.Message());
            }
        }

        WriteRetopoDefinition(scene, ctx, definitionId, definition);
        const RetopoDefinition saved = ReadRetopoDefinition(scene, ctx, definitionId);

        auto commitRes = undoBatch.Commit();
        if (!commitRes) {
            throw std::runtime_error(
                commitRes.Message().empty() ? "Failed to commit Retopo definition undo batch." : commitRes.Message());
        }

        return CommandOutcome::Ok(MakeResultJson(definitionId, saved, true));
    } catch (const std::exception& e) {
        undoBatch.Cancel();
        return CommandOutcome::Fail(e.what());
    }
}

CommandSpec BuildDefinitionSpec(DefinitionMode mode) {
    const bool isQuery = (mode == DefinitionMode::Get);
    CommandSpec spec;
    spec.id = (mode == DefinitionMode::Create) ? "mesh.createRetopoDefinition"
            : (mode == DefinitionMode::Set)    ? "mesh.setRetopoDefinition"
                                               : "mesh.getRetopoDefinition";
    spec.displayName = (mode == DefinitionMode::Create) ? "Create Retopo Definition"
                     : (mode == DefinitionMode::Set)    ? "Set Retopo Definition"
                                                        : "Get Retopo Definition";
    spec.category = "Mesh Editing";
    spec.description = isQuery
        ? "Read one composed ClayRetopoDefinition guide authoring document."
        : "Author guide curves, patch topology, suppression, symmetry and meshing settings on one ClayRetopoDefinition.";
    spec.mutationKind = isQuery ? CLAY_COMMAND_QUERY : CLAY_COMMAND_MUTATION;
    spec.isQuery = isQuery;
    spec.isUndoable = !isQuery;
    spec.isRepeatable = false;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    Json::ObjectType inputProps;
    inputProps["definitionId"] = Json::Object({
        {"type", Json("string")},
        {"description", Json("Absolute ClayRetopoDefinition prim path.")},
        {"minLength", Json(1)},
        {"maxLength", Json(4096)},
    });
    Json::ArrayType inputReq{Json("definitionId")};
    if (!isQuery) {
        inputProps["definition"] = RetopoDefinitionSchema();
        if (mode == DefinitionMode::Set) {
            inputReq.push_back(Json("definition"));
            inputProps["expectedDefinition"] = RetopoDefinitionSchema();
        }
    }
    spec.inputSchemaJson = Json::Object({
        {"type", Json("object")},
        {"properties", Json(std::move(inputProps))},
        {"required", Json(std::move(inputReq))},
        {"additionalProperties", Json(false)},
    }).Dump();

    spec.resultSchemaJson = Json::Object({
        {"type", Json("object")},
        {"properties", Json::Object({
            {"definitionId", Json::Object({{"type", Json("string")}, {"minLength", Json(1)}})},
            {"definition", RetopoDefinitionSchema()},
            {"changed", Json::Object({{"type", Json("boolean")}})},
        })},
        {"required", Json::Array({Json("definitionId"), Json("definition"), Json("changed")})},
        {"additionalProperties", Json(false)},
    }).Dump();

    const Json exampleDoc = MakeExampleDefinitionJson();
    Json exampleArgs = Json::Object({{"definitionId", Json("/World/RetopoDefinition")}});
    if (!isQuery)
        exampleArgs.Set("definition", exampleDoc);
    spec.sampleInputJson = exampleArgs.Dump();
    spec.sampleResultJson = Json::Object({
        {"definitionId", Json("/World/RetopoDefinition")},
        {"definition", exampleDoc},
        {"changed", Json(!isQuery)},
    }).Dump();

    spec.execute = [mode](ClayCommandContext* ctx, std::string_view argsJson) {
        return ExecuteDefinitionCommand(mode, ctx, argsJson);
    };
    return spec;
}

} // namespace

bool RegisterRetopoDefinitionCommands(const HostContext& host,
                                      CommandRegistry& registry,
                                      std::string& error) {
    for (const DefinitionMode mode : {DefinitionMode::Create, DefinitionMode::Set, DefinitionMode::Get}) {
        auto regRes = registry.Register(host, BuildDefinitionSpec(mode));
        if (!regRes) {
            error = regRes.Message();
            return false;
        }
    }
    return true;
}

} // namespace clay::retopo
