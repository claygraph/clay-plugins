#include "SelectionActions.h"

#include "SelectionStateUtil.h"

#include <string>
#include <string_view>
#include <vector>

namespace clay::selection_tools {

using clay::ext::HostContext;
using clay::ext::Json;
using clay::ext::Scene;
using clay::ext::Selection;
using clay::ext::UiActionProviderSpec;
using clay::ext::UiActionSpec;
using clay::ext::UiRegistry;

namespace {

bool IsEditableMeshSelection(const HostContext& host,
                             const ClayUiSelectionSnapshotView& snapshot,
                             std::string& outMeshId,
                             ClaySelectionMode& outMode,
                             uint64_t& outCompCount) {
    outMeshId.clear();
    outMode = NormalizePrimarySelectionMode(static_cast<ClaySelectionMode>(snapshot.selection_mode));
    outCompCount = 0;

    if (outMode == CLAY_SELECT_OBJECT)
        return false;

    const char* activeId = snapshot.active_prim_path;
    if (!activeId || activeId[0] == '\0')
        return false;

    const Scene scene(host);
    if (!scene)
        return false;
    auto typeName = scene.GetPrimUsdTypeName(nullptr, activeId);
    if (!typeName || *typeName != "Mesh")
        return false;

    outMeshId = activeId;
    if (outMode == CLAY_SELECT_FACE)
        outCompCount = snapshot.face_count;
    else if (outMode == CLAY_SELECT_EDGE)
        outCompCount = snapshot.edge_count;
    else if (outMode == CLAY_SELECT_VERTEX)
        outCompCount = snapshot.vertex_count;
    return true;
}

UiActionSpec MakeSelectionAction(const char* id,
                                 const char* label,
                                 const char* description,
                                 int32_t order,
                                 bool enabled,
                                 const char* disabledReason,
                                 const char* commandId,
                                 uint32_t surfaceMask) {
    UiActionSpec a;
    a.id = id;
    a.label = label;
    a.category = "Selection";
    a.group = "Selection";
    a.description = description;
    a.order = order;
    a.surfaceMask = surfaceMask;
    a.enabled = enabled;
    a.disabledReason = enabled ? std::string{} : std::string(disabledReason ? disabledReason : "");
    a.intentKind = CLAY_ACTION_INTENT_COMMAND;
    a.commandId = commandId;
    return a;
}

} // namespace

bool RegisterSelectionActionProvider(const HostContext& host,
                                     UiRegistry& uiRegistry,
                                     std::string& error) {
    UiActionProviderSpec spec;
    spec.providerId = "clay.selection_tools.actions";
    spec.order = 120;
    spec.preparedActionIds = {
        "selection.grow",
        "selection.shrink",
        "selection.flood",
        "selection.border",
        "selection.meshBorder",
        "selection.loop",
        "selection.selectParent",
    };

    spec.collect = [host](const ClayUiSelectionSnapshotView& snapshot,
                          std::vector<UiActionSpec>& outActions) {
        const uint32_t kCompSurfaces = CLAY_ACTION_SURFACE_ALL;

        std::string meshId;
        ClaySelectionMode mode = CLAY_SELECT_OBJECT;
        uint64_t compCount = 0;
        if (IsEditableMeshSelection(host, snapshot, meshId, mode, compCount)) {
            const bool hasSeeds = compCount > 0;
            const char* needSeed = "Select at least one component first.";

            outActions.push_back(MakeSelectionAction(
                "selection.grow", "Grow Selection",
                "Expand selection to adjacent components.", 10,
                hasSeeds, needSeed, "selection.grow", kCompSurfaces));
            outActions.push_back(MakeSelectionAction(
                "selection.shrink", "Shrink Selection",
                "Contract selection by removing border components.", 20,
                hasSeeds, needSeed, "selection.shrink", kCompSurfaces));
            outActions.push_back(MakeSelectionAction(
                "selection.flood", "Flood Selection",
                "Select the entire connected component island.", 30,
                hasSeeds, needSeed, "selection.flood", kCompSurfaces));
            outActions.push_back(MakeSelectionAction(
                "selection.border", "Boundary",
                "Keep only the topological boundary of the current selection.", 40,
                hasSeeds, needSeed, "selection.border", kCompSurfaces));
            outActions.push_back(MakeSelectionAction(
                "selection.meshBorder", "Border",
                "Select open physical mesh borders.", 50,
                true, nullptr, "selection.meshBorder", kCompSurfaces));

            if (mode == CLAY_SELECT_EDGE || mode == CLAY_SELECT_VERTEX) {
                outActions.push_back(MakeSelectionAction(
                    "selection.loop", "Loop",
                    "Expand selected edges or vertices along their topological loop.", 60,
                    hasSeeds, needSeed, "selection.loop", kCompSurfaces));
            }
        }

        if (NormalizePrimarySelectionMode(static_cast<ClaySelectionMode>(snapshot.selection_mode)) == CLAY_SELECT_OBJECT &&
            snapshot.active_prim_path && snapshot.active_prim_path[0] != '\0') {
            const Scene scene(host);
            std::string parentPath;
            if (scene) {
                if (auto p = scene.GetParent(nullptr, snapshot.active_prim_path))
                    parentPath = *p;
            }
            outActions.push_back(MakeSelectionAction(
                "selection.selectParent", "Select Parent",
                "Select the parent prim in the scene hierarchy.", 70,
                !parentPath.empty(), "Active object has no parent.",
                "selection.selectParent", kCompSurfaces));
        }
    };

    spec.prepareCommands = [host](std::string_view actionId,
                                  const ClayUiSelectionSnapshotView& snapshot,
                                  std::string& outCommandsJson,
                                  std::string& outError) -> bool {
        if (actionId == "selection.selectParent") {
            const std::string active =
                (snapshot.active_prim_path && snapshot.active_prim_path[0] != '\0')
                    ? std::string(snapshot.active_prim_path) : std::string{};
            if (active.empty()) {
                outError = "No active object selected.";
                return false;
            }
            Json step = Json::Object({
                {"commandId", "selection.selectParent"},
                {"args", Json::Object({{"sourceObjectId", active}})},
            });
            Json arr = Json::Array();
            arr.Push(std::move(step));
            outCommandsJson = arr.Dump();
            return true;
        }

        std::string meshId;
        ClaySelectionMode mode = CLAY_SELECT_OBJECT;
        uint64_t compCount = 0;
        if (!IsEditableMeshSelection(host, snapshot, meshId, mode, compCount)) {
            outError = "Active component selection on an editable mesh is required.";
            return false;
        }

        const Selection selection(host);
        if (!selection) {
            outError = "Selection service unavailable.";
            return false;
        }

        const std::vector<uint32_t> seeds =
            selection.SelectedComponents(mode, meshId.c_str(), nullptr);
        if (actionId != "selection.meshBorder" && seeds.empty()) {
            outError = "Select at least one component first.";
            return false;
        }

        Json args = Json::Object({
            {"meshId", meshId},
            {"componentType", ComponentTypeToken(mode)},
            {"seedIds", UInt32ArrayToJson(seeds)},
        });
        if (actionId == "selection.flood") {
            args.Set("operation", "replace");
            args.Set("baseIds", UInt32ArrayToJson(seeds));
        }

        Json step = Json::Object({
            {"commandId", std::string(actionId)},
            {"args", std::move(args)},
        });
        Json arr = Json::Array();
        arr.Push(std::move(step));
        outCommandsJson = arr.Dump();
        return true;
    };

    return uiRegistry.RegisterActionProvider(host, std::move(spec), error);
}

} // namespace clay::selection_tools
