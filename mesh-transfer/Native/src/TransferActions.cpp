#include "TransferActions.h"

#include "TransferDefinition.h"

#include <clay_ext/clay_ext.hpp>

#include <string>
#include <string_view>
#include <vector>

namespace clay::transfer {

bool RegisterTransferActions(
    const clay::ext::HostContext& host,
    clay::ext::UiRegistry& uiRegistry,
    std::string& outError) {
    clay::ext::UiActionProviderSpec provider;
    provider.providerId = "clay.transfer.actions";
    provider.order = 190;
    provider.collect = [host](const ClayUiSelectionSnapshotView& snap,
                              std::vector<clay::ext::UiActionSpec>& out) {
        if (!snap.domain_id || std::string_view(snap.domain_id) != "stage")
            return;
        if (snap.selection_mode != static_cast<uint32_t>(CLAY_SELECT_OBJECT))
            return;
        if (snap.selected_count == 0u || !snap.selected_prim_paths)
            return;

        clay::ext::Scene scene(host);
        if (!scene.Available())
            return;

        bool hasTransferDefinition = false;
        for (uint32_t i = 0; i < snap.selected_count; ++i) {
            const char* path = snap.selected_prim_paths[i];
            if (path && *path && IsTransferDefinitionPrim(scene, nullptr, path)) {
                hasTransferDefinition = true;
                break;
            }
        }
        if (!hasTransferDefinition)
            return;

        clay::ext::UiActionSpec action;
        action.id = "mesh.transfer.tool";
        action.label = "Transfer Tool";
        action.category = "Transfer";
        action.description =
            "Open the selected Transfer Definition to edit its landmarks and transfer settings.";
        action.order = 190;
        action.surfaceMask = CLAY_ACTION_SURFACE_ALL;
        action.enabled = true;
        action.intentKind = CLAY_ACTION_INTENT_TOOL;
        action.toolId = "transfer";
        out.push_back(std::move(action));
    };

    return uiRegistry.RegisterActionProvider(host, std::move(provider), outError);
}

} // namespace clay::transfer
