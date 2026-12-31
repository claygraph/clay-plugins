#include "RetopoPropertyEditor.h"

#include <clay_ext/clay_ext.hpp>

#include <array>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace clay::retopo {
namespace {

using clay::ext::HostContext;
using clay::ext::InspectorContext;
using clay::ext::Scene;
using clay::ext::SchemaViewSpec;
using clay::ext::Selection;
using clay::ext::UiActionProviderSpec;
using clay::ext::UiActionSpec;
using clay::ext::UiBuilder;
using clay::ext::UiRegistry;
using clay::ext::VariantValue;

bool IsRetopoDefinitionPrim(const Scene& scene,
                            ClayCommandContext* ctx,
                            const char* primPath) {
    if (!primPath || !*primPath)
        return false;
    if (auto handle = scene.FindPrim(ctx, primPath)) {
        if (auto typeId = scene.GetPrimTypeId(ctx, *handle);
            typeId && *typeId == "mesh.retopoDefinition") {
            return true;
        }
    }
    auto usdType = scene.GetPrimUsdTypeName(ctx, primPath);
    return usdType && *usdType == "ClayRetopoDefinition";
}

std::vector<std::string> RetopoDefinitionCoveredProperties() {
    return {
        "clay:retopo:*",
        "clay:retopo:schemaVersion",
        "clay:retopo:editMesh",
        "clay:retopo:outputMesh",
        "clay:retopo:referenceMeshes",
        "clay:retopo:nextAnchorId",
        "clay:retopo:nextSegmentId",
        "clay:retopo:nextFaceId",
        "clay:retopo:cappedLoopIds",
        "clay:retopo:anchors:ids",
        "clay:retopo:anchors:positions",
        "clay:retopo:anchors:normals",
        "clay:retopo:anchors:hasNormals",
        "clay:retopo:anchors:objects",
        "clay:retopo:anchors:objects:indices",
        "clay:retopo:anchors:snapped",
        "clay:retopo:anchors:intersections",
        "clay:retopo:anchors:corners",
        "clay:retopo:anchors:boundary",
        "clay:retopo:segments:ids",
        "clay:retopo:segments:anchorA",
        "clay:retopo:segments:anchorB",
        "clay:retopo:segments:closed",
        "clay:retopo:segments:boundary",
        "clay:retopo:segments:patchGraph",
        "clay:retopo:segments:divisions",
        "clay:retopo:segments:loopIds",
        "clay:retopo:segments:cornerA",
        "clay:retopo:segments:cornerB",
        "clay:retopo:segments:hardEdge",
        "clay:retopo:segments:controlCounts",
        "clay:retopo:controls:positions",
        "clay:retopo:controls:normals",
        "clay:retopo:controls:hasNormals",
        "clay:retopo:controls:objects",
        "clay:retopo:controls:objects:indices",
        "clay:retopo:faces:ids",
        "clay:retopo:faces:counts",
        "clay:retopo:faces:anchors",
        "clay:retopo:faces:segments",
        "clay:retopo:faces:cornerCounts",
        "clay:retopo:faces:corners",
        "clay:retopo:faces:suppressed",
        "clay:retopo:faces:patternIndices",
        "clay:retopo:faces:hasPoleTargets",
        "clay:retopo:faces:poleTargets",
        "clay:retopo:orders:anchors",
        "clay:retopo:orders:counts",
        "clay:retopo:orders:segments",
        "clay:retopo:suppressed:counts",
        "clay:retopo:suppressed:anchors",
        "clay:retopo:settings:autoSpacing",
        "clay:retopo:settings:sampleSpacing",
        "clay:retopo:settings:resolutionMode",
        "clay:retopo:settings:surfaceError",
        "clay:retopo:settings:minEdgeLength",
        "clay:retopo:settings:maxEdgeLength",
        "clay:retopo:settings:solverMode",
        "clay:retopo:settings:adaptiveDensity",
        "clay:retopo:settings:guideStrength",
        "clay:retopo:settings:snapPixels",
        "clay:retopo:settings:drawFilterPixels",
        "clay:retopo:settings:simplifyToleranceScale",
        "clay:retopo:settings:strokeSmoothIterations",
        "clay:retopo:settings:strokeSmoothStrength",
        "clay:retopo:settings:cornerAngleDegrees",
        "clay:retopo:settings:maxSegmentCurvatureDegrees",
        "clay:retopo:settings:depthBiasMultiplier",
        "clay:retopo:settings:nudgeFalloffDistance",
        "clay:retopo:mesh:relaxIterations",
        "clay:retopo:mesh:relaxStrength",
        "clay:retopo:symmetry:enabled",
        "clay:retopo:symmetry:axis",
        "clay:retopo:symmetry:direction",
    };
}

struct RetopoStatsCache {
    std::string primPath;
    bool valid = false;
    std::string anchors = "-";
    std::string guides = "-";
    std::string patches = "-";
    std::string references = "-";
};

} // namespace

bool RegisterRetopoPropertyEditor(const HostContext& host,
                                  UiRegistry& uiRegistry,
                                  std::string& outError) {
    auto cache = std::make_shared<RetopoStatsCache>();

    SchemaViewSpec view;
    view.viewId = "mesh.retopoDefinition";
    view.schemaIdentifier = "ClayRetopoDefinition";
    view.displayName = "Retopo Definition";
    view.kind = CLAY_SCHEMA_VIEW_TYPED;
    view.order = 100;
    view.defaultOpen = true;
    view.coveredProperties = RetopoDefinitionCoveredProperties();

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
        return IsRetopoDefinitionPrim(scene, nullptr, pathStr.c_str());
    };

    view.draw = [host, cache](const InspectorContext& ctx) {
        if (!ctx.Valid() || ctx.PrimaryPrimPath().empty())
            return;
        Scene scene(host);
        if (!scene.Available())
            return;

        const std::string primary(ctx.PrimaryPrimPath());
        cache->primPath = primary;
        cache->anchors = "0";
        cache->guides = "0";
        cache->patches = "0";
        cache->references = "0";

        if (auto val = scene.ReadAttribute(nullptr, primary.c_str(), "clay:retopo:anchors:ids");
            val && val->Type() == CLAY_VAL_INT32_ARRAY) {
            if (const auto* ids = val->TryAs<std::vector<int32_t>>())
                cache->anchors = std::to_string(ids->size());
        }
        if (auto val = scene.ReadAttribute(nullptr, primary.c_str(), "clay:retopo:segments:ids");
            val && val->Type() == CLAY_VAL_INT32_ARRAY) {
            if (const auto* ids = val->TryAs<std::vector<int32_t>>())
                cache->guides = std::to_string(ids->size());
        }
        if (auto val = scene.ReadAttribute(nullptr, primary.c_str(), "clay:retopo:faces:ids");
            val && val->Type() == CLAY_VAL_INT32_ARRAY) {
            if (const auto* ids = val->TryAs<std::vector<int32_t>>())
                cache->patches = std::to_string(ids->size());
        }
        if (auto refs = scene.ReadRelationshipTargets(nullptr, primary.c_str(), "clay:retopo:referenceMeshes")) {
            cache->references = std::to_string(refs->size());
        }
        cache->valid = true;

        const std::array<ClayStatsBarItem, 4> stats{{
            {static_cast<uint32_t>(sizeof(ClayStatsBarItem)), cache->anchors.c_str(), "Anchors"},
            {static_cast<uint32_t>(sizeof(ClayStatsBarItem)), cache->guides.c_str(), "Guides"},
            {static_cast<uint32_t>(sizeof(ClayStatsBarItem)), cache->patches.c_str(), "Patches"},
            {static_cast<uint32_t>(sizeof(ClayStatsBarItem)), cache->references.c_str(), "References"},
        }};
        ctx.DrawStatsBar("retopo_definition_stats", stats, 4);

        const UiBuilder ui = ctx.Ui();
        if (!ui.Valid())
            return;
        ui.Spacing();
        if (ui.Button("Open Retopo Tool", -1.0f, 0.0f)) {
            (void)ctx.ExecuteCommand("tool.activate", "{\"toolId\":\"retopo\"}");
        }
    };

    return uiRegistry.RegisterSchemaView(host, std::move(view), outError);
}

bool RegisterRetopoActions(const HostContext& host,
                           UiRegistry& uiRegistry,
                           std::string& outError) {
    UiActionProviderSpec provider;
    provider.providerId = "clay.retopo.actions";
    provider.order = 185;
    provider.collect = [host](const ClayUiSelectionSnapshotView& snap,
                              std::vector<UiActionSpec>& out) {
        if (!snap.domain_id || std::string_view(snap.domain_id) != "stage")
            return;
        if (snap.selection_mode != static_cast<uint32_t>(CLAY_SELECT_OBJECT))
            return;
        if (snap.selected_count == 0u || !snap.selected_prim_paths)
            return;

        Scene scene(host);
        if (!scene.Available())
            return;

        bool hasRetopoDefinition = false;
        for (uint32_t i = 0; i < snap.selected_count; ++i) {
            const char* path = snap.selected_prim_paths[i];
            if (path && *path && IsRetopoDefinitionPrim(scene, nullptr, path)) {
                hasRetopoDefinition = true;
                break;
            }
        }
        if (!hasRetopoDefinition)
            return;

        UiActionSpec action;
        action.id = "mesh.retopo.tool";
        action.label = "Retopo Tool";
        action.category = "Retopo";
        action.description =
            "Open the selected Retopo Definition to edit its guide curves and bake quad topology.";
        action.order = 185;
        action.surfaceMask = CLAY_ACTION_SURFACE_ALL;
        action.enabled = true;
        action.intentKind = CLAY_ACTION_INTENT_TOOL;
        action.toolId = "retopo";
        out.push_back(std::move(action));
    };

    return uiRegistry.RegisterActionProvider(host, std::move(provider), outError);
}

} // namespace clay::retopo
