#include "SurfaceActions.h"

#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace clay::surface_modeling {
namespace {

using clay::ext::Json;

clay::ext::UiActionSpec MakeToolAction(std::string id,
                                       std::string label,
                                       std::string description,
                                       std::string toolId,
                                       int32_t order,
                                       bool enabled,
                                       std::string disabledReason = {}) {
    clay::ext::UiActionSpec action;
    action.id = std::move(id);
    action.label = std::move(label);
    action.description = std::move(description);
    action.category = "Curves";
    action.group = "Surface Generation";
    action.order = order;
    action.surfaceMask = CLAY_ACTION_SURFACE_ALL;
    action.enabled = enabled;
    action.disabledReason = enabled ? std::string{} : std::move(disabledReason);
    action.intentKind = CLAY_ACTION_INTENT_TOOL;
    action.toolId = std::move(toolId);
    return action;
}

void CollectSurfaceActions(const clay::ext::HostContext& host,
                           const ClayUiSelectionSnapshotView& snapshot,
                           std::vector<clay::ext::UiActionSpec>& output) {
    if (!snapshot.domain_id || std::string_view(snapshot.domain_id) != "stage" ||
        snapshot.selection_mode != CLAY_SELECT_OBJECT ||
        snapshot.selected_count == 0u || !snapshot.selected_prim_paths) {
        return;
    }

    clay::ext::Scene scene(host);
    clay::ext::Curves curvesApi(host);
    if (!scene)
        return;

    std::vector<std::string> curvePaths;
    curvePaths.reserve(snapshot.selected_count);
    for (uint32_t i = 0; i < snapshot.selected_count; ++i) {
        const char* path = snapshot.selected_prim_paths[i];
        if (!path || !*path)
            return;
        auto handleRes = scene.FindPrim(nullptr, path);
        if (!handleRes)
            return;
        auto typeRes = scene.GetPrimTypeId(nullptr, *handleRes);
        if (!typeRes || *typeRes != "curve")
            return;
        curvePaths.emplace_back(path);
    }

    const size_t count = curvePaths.size();
    output.push_back(MakeToolAction(
        "surface.revolve", "Revolve",
        "Open an editable Revolve preview with an automatically resolved axis from one selected curve.",
        "surfaceRevolve", 100,
        count == 1u, "Select exactly one curve"));

    output.push_back(MakeToolAction(
        "surface.loft", "Loft",
        "Open a Loft preview using the selected section-curve order.",
        "surfaceLoft", 110,
        count >= 2u, "Select two or more curves"));

    output.push_back(MakeToolAction(
        "surface.sweep", "Sweep",
        "Open a Sweep preview using one selected rail and an optional selected profile curve.",
        "surfaceSweep", 120,
        count >= 1u, "Select one or more curves"));

    bool closed = false;
    if (count == 1u && curvesApi) {
        if (auto curvesRes = curvesApi.ReadBasisCurves(nullptr, curvePaths.front().c_str()))
            closed = (curvesRes->wrap == CLAY_CURVE_WRAP_PERIODIC);
    }

    clay::ext::UiActionSpec patch;
    patch.id = "surface.patch";
    patch.label = "Patch";
    patch.description =
        "Build a mesh patch from the selected closed curve. The curve is unchanged.";
    patch.category = "Curves";
    patch.group = "Surface Generation";
    patch.order = 90;
    patch.surfaceMask = CLAY_ACTION_SURFACE_ALL;
    patch.enabled = closed;
    patch.disabledReason = closed ? "" : "Select exactly one closed curve";
    patch.intentKind = CLAY_ACTION_INTENT_COMMAND;
    patch.commandId = "mesh.patch";
    patch.argsJson = Json::Object({
        {"boundary", Json::Object({
            {"kind", "closedRail"},
            {"rail", Json::Object({
                {"kind", "curveObject"},
                {"curveId", curvePaths.front()},
            })},
        })},
    }).Dump();

    clay::ext::UiActionParamSpec topologyParam;
    topologyParam.id = "topology";
    topologyParam.label = "Topology";
    topologyParam.type = CLAY_ACTION_PARAM_ENUM;
    topologyParam.defaultValueJson = "\"automatic\"";
    topologyParam.enumOptions = {"automatic", "triangulated"};
    topologyParam.enumLabels = {"Automatic", "Triangulated"};
    topologyParam.section = "Surface";
    topologyParam.tooltip =
        "Automatic chooses the best patch topology for the closed boundary.";
    patch.parameters.push_back(std::move(topologyParam));

    clay::ext::UiActionParamSpec paramParam;
    paramParam.id = "parameterization";
    paramParam.label = "Parameterization";
    paramParam.type = CLAY_ACTION_PARAM_ENUM;
    paramParam.defaultValueJson = "\"automatic\"";
    paramParam.enumOptions = {"automatic", "bestFitPlane", "harmonicDisk"};
    paramParam.enumLabels = {"Automatic", "Best-Fit Plane", "Harmonic Disk"};
    paramParam.section = "Surface";
    paramParam.tooltip =
        "Parameter domain used to triangulate and fair the patch interior.";
    patch.parameters.push_back(std::move(paramParam));

    clay::ext::UiActionParamSpec fairingParam;
    fairingParam.id = "fairing.mode";
    fairingParam.label = "Fairing Mode";
    fairingParam.type = CLAY_ACTION_PARAM_ENUM;
    fairingParam.defaultValueJson = "\"thinPlate\"";
    fairingParam.enumOptions = {"thinPlate", "membrane", "membraneAndBending", "none"};
    fairingParam.enumLabels = {"Thin Plate", "Membrane", "Membrane & Bending", "None"};
    fairingParam.section = "Fairing";
    fairingParam.tooltip = "Energy minimized across interior patch vertices.";
    patch.parameters.push_back(std::move(fairingParam));

    clay::ext::UiActionParamSpec edgeLenParam;
    edgeLenParam.id = "resolution.targetEdgeLength";
    edgeLenParam.label = "Target Edge Length";
    edgeLenParam.type = CLAY_ACTION_PARAM_FLOAT;
    edgeLenParam.defaultValueJson = "0.0";
    edgeLenParam.minValueJson = "0.0";
    edgeLenParam.section = "Resolution";
    edgeLenParam.tooltip =
        "Interior triangle spacing in stage units; 0 derives spacing from boundary samples.";
    patch.parameters.push_back(std::move(edgeLenParam));

    output.push_back(std::move(patch));

    output.push_back(MakeToolAction(
        "surface.extrudeCurve", "Extrude Curve",
        "Open an editable planar extrusion preview from one closed curve.",
        "surfaceExtrudeCurve", 130,
        closed,
        count == 1u ? "Selected curve must be closed"
                    : "Select exactly one closed curve"));
}

} // namespace

bool RegisterSurfaceModelingActions(const clay::ext::HostContext& host,
                                    clay::ext::UiRegistry& ui,
                                    std::string& error) {
    clay::ext::UiActionProviderSpec provider;
    provider.providerId = "clay.surfaceModeling.actions";
    provider.order = 180;
    provider.collect = [host](const ClayUiSelectionSnapshotView& snapshot,
                              std::vector<clay::ext::UiActionSpec>& out) {
        CollectSurfaceActions(host, snapshot, out);
    };
    return ui.RegisterActionProvider(host, std::move(provider), error);
}

} // namespace clay::surface_modeling
