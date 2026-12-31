#include "CurveActions.h"

#include "CurveMath.h"
#include "CurveOperations.h"

#include <string>
#include <string_view>
#include <vector>

namespace clay::curves {

bool RegisterCurveActions(const clay::ext::HostContext& host,
                          clay::ext::UiRegistry& uiRegistry,
                          std::string& outError) {
    clay::ext::UiActionProviderSpec provider;
    provider.providerId = "clay.curves.actions";
    provider.order = 170;
    provider.collect = [host](const ClayUiSelectionSnapshotView& snap,
                              std::vector<clay::ext::UiActionSpec>& out) {
        if (!snap.domain_id || std::string_view(snap.domain_id) != "stage")
            return;
        if (snap.selection_mode != static_cast<uint32_t>(CLAY_SELECT_OBJECT))
            return;
        if (snap.selected_count == 0u || !snap.selected_prim_paths)
            return;

        for (uint32_t i = 0; i < snap.selected_count; ++i) {
            const char* path = snap.selected_prim_paths[i];
            if (!path || !*path)
                return;
            CurveStateData curve;
            if (!ReadCurveFromScene(host, nullptr, path, curve) ||
                !curve.HasEditableControlPoints() ||
                curve.curveVertexCounts.size() > 1u) {
                return;
            }
        }

        clay::ext::UiActionSpec action;
        action.id = "curve.resample.action";
        action.label = "Resample";
        action.category = "Curves";
        action.description = "Resample, smooth, or convert the selected curves with a live preview.";
        action.order = 90;
        action.surfaceMask = CLAY_ACTION_SURFACE_ALL;
        action.enabled = true;
        action.intentKind = CLAY_ACTION_INTENT_TOOL;
        action.toolId = "curveResample";
        out.push_back(std::move(action));
    };

    return uiRegistry.RegisterActionProvider(host, std::move(provider), outError);
}

} // namespace clay::curves
