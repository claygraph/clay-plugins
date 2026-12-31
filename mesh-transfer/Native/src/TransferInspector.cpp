#include "TransferInspector.h"

#include "TransferDefinition.h"

#include <clay_ext/clay_ext.hpp>

#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace clay::transfer {
namespace {

using clay::ext::HostContext;
using clay::ext::InspectorContext;
using clay::ext::Scene;
using clay::ext::SchemaViewSpec;
using clay::ext::Selection;
using clay::ext::UiBuilder;
using clay::ext::UiRegistry;
using clay::ext::VariantValue;

std::vector<std::string> TransferDefinitionCoveredProperties() {
    return {
        "clay:transfer:*",
        "clay:transfer:alignMeshes",
        "clay:transfer:landmarks:ids",
        "clay:transfer:landmarks:sourceBarycentric",
        "clay:transfer:landmarks:sourceFaces",
        "clay:transfer:landmarks:sourceTriangles",
        "clay:transfer:landmarks:targetBarycentric",
        "clay:transfer:landmarks:targetFaces",
        "clay:transfer:landmarks:targetTriangles",
        "clay:transfer:landmarks:weights",
        "clay:transfer:previewDeformation",
        "clay:transfer:previewError",
        "clay:transfer:primvarConflict",
        "clay:transfer:primvars:conflicts",
        "clay:transfer:primvars:domains",
        "clay:transfer:primvars:names",
        "clay:transfer:primvars:targetNames",
        "clay:transfer:schemaVersion",
        "clay:transfer:solverOptions:allowUniformScale",
        "clay:transfer:solverOptions:graphNeighborCount",
        "clay:transfer:solverOptions:icpLevels",
        "clay:transfer:solverOptions:landmarkWeight",
        "clay:transfer:solverOptions:maximumDistanceFraction",
        "clay:transfer:solverOptions:maximumGraphNodes",
        "clay:transfer:solverOptions:maximumStretch",
        "clay:transfer:solverOptions:minimumNormalAgreement",
        "clay:transfer:solverOptions:nonRigidIterations",
        "clay:transfer:solverOptions:rigidityWeight",
        "clay:transfer:solverOptions:solveSpace",
        "clay:transfer:solverOptions:surfaceWeight",
        "clay:transfer:solverOptions:vertexInfluenceCount",
        "clay:transfer:sourceMesh",
        "clay:transfer:sourceTopology",
        "clay:transfer:targetMesh",
        "clay:transfer:targetTopology",
        "clay:transfer:textures:authoredOutputPaths",
        "clay:transfer:textures:outputPaths",
        "clay:transfer:textures:paddingPixels",
        "clay:transfer:textures:resolutionIndices",
        "clay:transfer:textures:selected",
        "clay:transfer:textures:targetKeys",
        "clay:transfer:transferNormals",
        "clay:transfer:transferPositions",
        "clay:transfer:transferPrimvars",
    };
}

} // namespace

bool RegisterTransferInspector(
    const HostContext& host,
    UiRegistry& uiRegistry,
    std::string& outError) {
    SchemaViewSpec view;
    view.viewId = "mesh.transferDefinition";
    view.schemaIdentifier = "ClayTransferDefinition";
    view.displayName = "Transfer Definition";
    view.kind = CLAY_SCHEMA_VIEW_TYPED;
    view.order = 100;
    view.defaultOpen = true;
    view.coveredProperties = TransferDefinitionCoveredProperties();

    view.isAvailable = [host](std::string_view primary, std::span<const char* const>) -> bool {
        if (primary.empty())
            return false;
        Selection selection(host);
        if (selection && selection.Mode(nullptr) != CLAY_SELECT_OBJECT)
            return false;
        Scene scene(host);
        if (!scene.Available())
            return false;
        const std::string pathStr(primary);
        return IsTransferDefinitionPrim(scene, nullptr, pathStr.c_str());
    };

    view.draw = [host](const InspectorContext& ctx) {
        if (!ctx.Valid() || ctx.PrimaryPrimPath().empty())
            return;
        Scene scene(host);
        if (!scene.Available())
            return;

        // Lightweight projection of saved authoring columns only: never decode
        // meshes, build surfaces, or run a solve while inspecting a definition.
        const std::string primary(ctx.PrimaryPrimPath());
        std::string landmarkCount = "-";
        std::string primvarCount = "-";
        std::string textureCount = "0";

        if (auto res = scene.ReadAttribute(nullptr, primary.c_str(), "clay:transfer:landmarks:ids");
            res && res.Value().Type() == CLAY_VAL_UINT64_ARRAY) {
            if (const auto* ids = res.Value().TryAs<std::vector<uint64_t>>()) {
                landmarkCount = std::to_string(ids->size());
            }
        }
        if (auto res = scene.ReadAttribute(nullptr, primary.c_str(), "clay:transfer:primvars:names");
            res && res.Value().Type() == CLAY_VAL_STRING_ARRAY) {
            if (const auto* names = res.Value().TryAs<std::vector<std::string>>()) {
                primvarCount = std::to_string(names->size());
            }
        }
        if (auto res = scene.ReadAttribute(nullptr, primary.c_str(), "clay:transfer:textures:selected");
            res && res.Value().Type() == CLAY_VAL_BOOL_ARRAY) {
            if (const auto* flags = res.Value().TryAs<std::vector<uint8_t>>()) {
                size_t selectedTextures = 0u;
                for (const uint8_t flag : *flags) {
                    if (flag != 0u)
                        ++selectedTextures;
                }
                textureCount = std::to_string(selectedTextures);
            }
        }

        const std::array<ClayStatsBarItem, 3> stats{{
            {static_cast<uint32_t>(sizeof(ClayStatsBarItem)), landmarkCount.c_str(), "Landmarks"},
            {static_cast<uint32_t>(sizeof(ClayStatsBarItem)), primvarCount.c_str(), "Primvar Transfers"},
            {static_cast<uint32_t>(sizeof(ClayStatsBarItem)), textureCount.c_str(), "Texture Transfers"},
        }};
        ctx.DrawStatsBar("transfer_definition_stats", stats, 3);

        const UiBuilder ui = ctx.Ui();
        if (!ui.Valid())
            return;
        ui.Spacing();
        if (ui.Button("Open Transfer Tool", -1.0f, 0.0f)) {
            (void)ctx.ExecuteCommand("tool.activate", "{\"toolId\":\"transfer\"}");
        }
    };

    return uiRegistry.RegisterSchemaView(host, std::move(view), outError);
}

} // namespace clay::transfer
