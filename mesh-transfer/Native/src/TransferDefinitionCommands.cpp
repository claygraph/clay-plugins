#include "TransferDefinitionCommands.h"

#include "TransferDefinition.h"
#include "TransferJson.h"

#include <clay_ext/clay_ext.hpp>

#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>

namespace clay::transfer {
namespace {

enum class DefinitionMode { Create, Set, Get };

struct DefinitionArgs {
    std::string definitionId;
    TransferDefinition definition;
    std::optional<TransferDefinition> expectedDefinition;
};

bool DecodeDefinitionCommandArgs(DefinitionMode mode,
                                 std::string_view argsJson,
                                 DefinitionArgs& out,
                                 std::string& outErrorJson) {
    Json root;
    std::string parseErr;
    if (!Json::Parse(argsJson.empty() ? "{}" : argsJson, root, &parseErr) || !root.IsObject()) {
        outErrorJson = StructuredErrorJson(
            "invalid_json", "$",
            parseErr.empty() ? "Arguments must be a JSON object." : parseErr);
        return false;
    }

    std::set<std::string> allowed{"definitionId"};
    if (mode != DefinitionMode::Get) allowed.insert("definition");
    if (mode == DefinitionMode::Set) allowed.insert("expectedDefinition");
    for (const auto& [k, _] : root.AsObject()) {
        if (!allowed.contains(k)) {
            outErrorJson = StructuredErrorJson(
                "unexpected_property", "$." + k, "Unexpected argument property: " + k);
            return false;
        }
    }

    const Json* idVal = root.Get("definitionId");
    if (!idVal || !idVal->IsString() || idVal->AsString().empty()) {
        outErrorJson = StructuredErrorJson(
            "missing_required", "$.definitionId", "definitionId must be a non-empty string.");
        return false;
    }
    out.definitionId = idVal->AsString();

    if (mode == DefinitionMode::Get)
        return true;

    const Json* defVal = root.Get("definition");
    if (!defVal) {
        if (mode == DefinitionMode::Set) {
            outErrorJson = StructuredErrorJson(
                "missing_required", "$.definition", "definition is required for setTransferDefinition.");
            return false;
        }
        out.definition = TransferDefinition{};
    } else {
        try {
            out.definition = DecodeTransferDefinition(*defVal);
        } catch (const std::exception& e) {
            outErrorJson = StructuredErrorJson("invalid_value", "$.definition", e.what());
            return false;
        }
    }

    if (mode == DefinitionMode::Set) {
        if (const Json* expVal = root.Get("expectedDefinition")) {
            try {
                out.expectedDefinition = DecodeTransferDefinition(*expVal);
            } catch (const std::exception& e) {
                outErrorJson = StructuredErrorJson("invalid_value", "$.expectedDefinition", e.what());
                return false;
            }
        }
    }
    return true;
}

clay::ext::CommandOutcome ExecuteDefinitionCommand(
    const clay::ext::HostContext& host,
    DefinitionMode mode,
    ClayCommandContext* ctx,
    std::string_view argsJson) {
    DefinitionArgs args;
    std::string decodeErr;
    if (!DecodeDefinitionCommandArgs(mode, argsJson, args, decodeErr))
        return clay::ext::CommandOutcome::Fail(std::move(decodeErr));

    const clay::ext::Scene scene(host);
    if (!scene.Available())
        return clay::ext::CommandOutcome::Fail("Host does not provide clay.scene.");

    if (!IsAbsolutePrimPath(args.definitionId)) {
        return clay::ext::CommandOutcome::Fail(
            "Transfer definition requires an absolute prim path in an open stage.");
    }

    const auto makeResult = [&](const TransferDefinition& d) -> clay::ext::CommandOutcome {
        Json payload = Json::Object({
            {"definitionId", args.definitionId},
            {"definition", TransferDefinitionValue(d)},
        });
        return clay::ext::CommandOutcome::OkJson(payload);
    };

    if (mode == DefinitionMode::Get) {
        try {
            return makeResult(ReadTransferDefinition(scene, ctx, args.definitionId.c_str()));
        } catch (const std::exception& e) {
            return clay::ext::CommandOutcome::Fail(e.what());
        }
    }

    const auto existingUsdType = scene.GetPrimUsdTypeName(ctx, args.definitionId.c_str());
    const bool exists =
        scene.FindPrim(ctx, args.definitionId.c_str()).Ok() ||
        (existingUsdType && !existingUsdType.Value().empty());
    if (mode == DefinitionMode::Create) {
        if (exists) {
            return clay::ext::CommandOutcome::Fail(
                "Create requires an unused path; set requires a ClayTransferDefinition.");
        }
        const std::string parentPath = PrimPathParent(args.definitionId);
        if (parentPath != "/") {
            const auto parentUsdType = scene.GetPrimUsdTypeName(ctx, parentPath.c_str());
            if (!scene.FindPrim(ctx, parentPath.c_str()).Ok() &&
                (!parentUsdType || parentUsdType.Value().empty())) {
                return clay::ext::CommandOutcome::Fail(
                    "Transfer definition parent does not exist.");
            }
        }
    } else {
        if (!exists || !IsTransferDefinitionPrim(scene, ctx, args.definitionId.c_str())) {
            return clay::ext::CommandOutcome::Fail(
                "Create requires an unused path; set requires a ClayTransferDefinition.");
        }
    }

    std::string editErr;
    if (!scene.CanEditPrimPath(ctx, args.definitionId.c_str(), &editErr)) {
        return clay::ext::CommandOutcome::Fail(
            editErr.empty() ? "Transfer definition is not editable in this layer." : editErr);
    }

    if (mode == DefinitionMode::Set && args.expectedDefinition) {
        try {
            const TransferDefinition current = ReadTransferDefinition(scene, ctx, args.definitionId.c_str());
            if (TransferDefinitionValue(current).Dump() !=
                TransferDefinitionValue(*args.expectedDefinition).Dump()) {
                return clay::ext::CommandOutcome::Fail(StructuredErrorJson(
                    "conflict", "$.expectedDefinition",
                    "Transfer definition changed outside this edit. Reload before editing."));
            }
        } catch (const std::exception& e) {
            return clay::ext::CommandOutcome::Fail(e.what());
        }
    }

    for (const std::string& boundId : {args.definition.sourceMeshId, args.definition.targetMeshId}) {
        if (boundId.empty()) continue;
        if (!IsAbsolutePrimPath(boundId)) {
            return clay::ext::CommandOutcome::Fail(StructuredErrorJson(
                "invalid_value", "$.definition",
                "Transfer bindings require absolute mesh prim paths."));
        }
        if (scene.FindPrim(ctx, boundId.c_str()).Ok()) {
            const auto rev = scene.GetPrimRevision(ctx, boundId.c_str());
            if (!rev || !rev.Value().isMesh) {
                return clay::ext::CommandOutcome::Fail(StructuredErrorJson(
                    "incompatible_target_type", "$.definition",
                    "Transfer bindings must identify meshes."));
            }
        }
    }

    const char* batchLabel = (mode == DefinitionMode::Create)
        ? "Create Transfer Definition"
        : "Set Transfer Definition";
    auto undoRes = scene.BeginUndoGroup(ctx, batchLabel);
    if (!undoRes) {
        return clay::ext::CommandOutcome::Fail(
            undoRes.Message().empty()
                ? "Transfer definition requires idle scene history."
                : undoRes.Message());
    }
    clay::ext::UndoGroupScope undoBatch = std::move(undoRes.Value());

    try {
        if (mode == DefinitionMode::Create) {
            auto defineRes = scene.DefineTypedPrim(ctx, args.definitionId.c_str(), "ClayTransferDefinition");
            if (!defineRes) {
                throw std::runtime_error(
                    defineRes.Message().empty()
                        ? "Could not create Transfer Definition."
                        : defineRes.Message());
            }
        }
        WriteTransferDefinition(scene, ctx, args.definitionId.c_str(), args.definition);
        const TransferDefinition written = ReadTransferDefinition(scene, ctx, args.definitionId.c_str());
        auto commitRes = undoBatch.Commit();
        if (!commitRes) {
            return clay::ext::CommandOutcome::Fail(
                commitRes.Message().empty()
                    ? "Failed to commit Transfer Definition history batch."
                    : commitRes.Message());
        }
        return makeResult(written);
    } catch (const std::exception& e) {
        undoBatch.Cancel();
        return clay::ext::CommandOutcome::Fail(e.what());
    }
}

clay::ext::CommandSpec BuildDefinitionCommandSpec(const clay::ext::HostContext& host,
                                                  DefinitionMode mode) {
    const bool isQuery = (mode == DefinitionMode::Get);
    clay::ext::CommandSpec spec;
    spec.id = (mode == DefinitionMode::Create)
        ? "mesh.createTransferDefinition"
        : (mode == DefinitionMode::Set)
            ? "mesh.setTransferDefinition"
            : "mesh.getTransferDefinition";
    spec.displayName = (mode == DefinitionMode::Create)
        ? "Create Transfer Definition"
        : (mode == DefinitionMode::Set)
            ? "Set Transfer Definition"
            : "Get Transfer Definition";
    spec.description = isQuery
        ? "Read one composed ClayTransferDefinition authoring document."
        : "Author typed mesh bindings, surface landmarks, solve options and transfer configuration on one ClayTransferDefinition.";
    spec.category = "Mesh Editing";
    spec.mutationKind = isQuery ? CLAY_COMMAND_QUERY : CLAY_COMMAND_MUTATION;
    spec.isQuery = isQuery;
    spec.isUndoable = !isQuery;
    spec.isRepeatable = false;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ALLOWED;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    std::map<std::string, Json> inProps{
        {"definitionId", schema::PrimObjectId()},
    };
    std::vector<std::string> inReq{"definitionId"};
    if (!isQuery) {
        inProps["definition"] = TransferDefinitionSchema();
        if (mode == DefinitionMode::Set) {
            inReq.push_back("definition");
            inProps["expectedDefinition"] = TransferDefinitionSchema();
        }
    }
    spec.inputSchemaJson = schema::Object(std::move(inProps), std::move(inReq), {}, false).Dump();

    spec.resultSchemaJson = schema::Object({
        {"definitionId", schema::PrimObjectId()},
        {"definition", TransferDefinitionSchema()},
    }, {"definitionId", "definition"},
       "Complete composed definition including From/To relationships and mesh-local surface attachments; contains no mesh snapshots or computed solve products.",
       false).Dump();

    const Json defaultDoc = TransferDefinitionValue({});
    Json exArgs = Json::Object({
        {"definitionId", "/World/TransferDefinition"},
    });
    if (!isQuery)
        exArgs.Set("definition", defaultDoc);
    spec.sampleInputJson = exArgs.Dump();
    spec.sampleResultJson = Json::Object({
        {"definitionId", "/World/TransferDefinition"},
        {"definition", defaultDoc},
    }).Dump();

    spec.execute = [host, mode](ClayCommandContext* ctx, std::string_view argsJson) {
        return ExecuteDefinitionCommand(host, mode, ctx, argsJson);
    };
    return spec;
}

} // namespace

bool RegisterTransferDefinitionCommands(
    const clay::ext::HostContext& host,
    clay::ext::CommandRegistry& registry,
    std::string& outError) {
    for (const DefinitionMode mode : {DefinitionMode::Create, DefinitionMode::Set, DefinitionMode::Get}) {
        auto res = registry.Register(host, BuildDefinitionCommandSpec(host, mode));
        if (!res) {
            outError = res.Message();
            return false;
        }
    }
    return true;
}

} // namespace clay::transfer
