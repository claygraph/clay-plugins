#include "CurvePropertyEditor.h"

#include "CurveMath.h"
#include "CurveOperations.h"

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace clay::curves {
namespace {

using clay::ext::BasisCurvesData;
using clay::ext::Curves;
using clay::ext::HostContext;
using clay::ext::InspectorContext;
using clay::ext::Scene;
using clay::ext::SchemaViewSpec;
using clay::ext::Selection;
using clay::ext::UiBuilder;
using clay::ext::UiRegistry;
using clay::ext::UndoGroupScope;
using clay::ext::VariantValue;

void ApplyTokenAttributeToTargets(const Scene& scene,
                                  const InspectorContext& ctx,
                                  const char* attrName,
                                  const char* tokenValue,
                                  const char* undoLabel) {
    auto targets = ctx.TargetPrimPaths();
    std::vector<std::string> prims;
    if (!targets.empty()) {
        prims.reserve(targets.size());
        for (const char* p : targets) {
            if (p && *p) prims.emplace_back(p);
        }
    } else if (!ctx.PrimaryPrimPath().empty()) {
        prims.emplace_back(ctx.PrimaryPrimPath());
    }
    if (prims.empty()) return;

    auto batch = scene.BeginUndoGroup(nullptr, undoLabel);
    const VariantValue val = VariantValue::Token(tokenValue);
    for (const std::string& p : prims) {
        auto handle = scene.FindPrim(nullptr, p.c_str());
        if (!handle) continue;
        auto typeId = scene.GetPrimTypeId(nullptr, *handle);
        if (!typeId || *typeId != "curve") continue;
        (void)scene.WriteAttribute(nullptr, p.c_str(), attrName, val, "token");
    }
    if (batch && batch->Active())
        (void)batch->Commit();
}

} // namespace

bool RegisterCurveSchemaView(const HostContext& host,
                             UiRegistry& uiRegistry,
                             std::string& outError) {
    SchemaViewSpec view;
    view.viewId = "usd.basisCurves";
    view.schemaIdentifier = "BasisCurves";
    view.displayName = "Curve";
    view.kind = CLAY_SCHEMA_VIEW_TYPED;
    view.order = 100;
    view.defaultOpen = true;
    view.coveredProperties = {"type", "basis", "wrap"};

    view.isAvailable = [host](std::string_view primary, std::span<const char* const>) -> bool {
        if (primary.empty()) return false;
        Selection sel(host);
        if (sel) {
            if (sel.Mode(nullptr) != CLAY_SELECT_OBJECT)
                return false;
            if (sel.ActiveObject(nullptr) != primary)
                return false;
        }
        Scene scene(host);
        if (!scene) return false;
        const std::string pathStr(primary);
        auto handle = scene.FindPrim(nullptr, pathStr.c_str());
        if (!handle) return false;
        auto typeId = scene.GetPrimTypeId(nullptr, *handle);
        return typeId && *typeId == "curve";
    };

    view.draw = [host](const InspectorContext& ctx) {
        if (!ctx.Valid() || ctx.PrimaryPrimPath().empty())
            return;
        Scene scene(host);
        Curves curvesApi(host);
        if (!scene || !curvesApi)
            return;

        const std::string primary(ctx.PrimaryPrimPath());
        CurveStateData curve;
        auto rawRes = curvesApi.ReadBasisCurves(nullptr, primary.c_str());
        if (!ReadCurveFromScene(host, nullptr, primary, curve) || !rawRes) {
            return;
        }
        const BasisCurvesData& raw = rawRes.Value();

        const size_t points = curve.controlPoints.size();
        const size_t splines = curve.curveVertexCounts.empty()
            ? (points > 0u ? size_t{1} : size_t{0})
            : curve.curveVertexCounts.size();
        const std::string pointsStr = std::to_string(points);
        const std::string splinesStr = std::to_string(splines);
        const std::array<ClayStatsBarItem, 2> stats{{
            {sizeof(ClayStatsBarItem), pointsStr.c_str(), "Control Points"},
            {sizeof(ClayStatsBarItem), splinesStr.c_str(), "Splines"},
        }};
        ctx.DrawStatsBar("curve_statistics", stats, 2);

        const UiBuilder ui = ctx.Ui();
        if (!ui.Valid())
            return;
        ui.Tooltip("Retained curve topology. Control points include Bezier handles and exclude Catmull-Rom endpoint guide CVs. No curve resampling.");

        // BasisCurves.type
        constexpr std::array<const char*, 2> kTypeLabels = {"Linear", "Cubic"};
        constexpr std::array<const char*, 2> kTypeTokens = {"linear", "cubic"};
        int32_t typeIdx = (raw.curveType == CLAY_CURVE_TYPE_LINEAR) ? 0 : 1;
        if (ui.Combo("Type", typeIdx, kTypeLabels)) {
            if (typeIdx >= 0 && typeIdx < static_cast<int32_t>(kTypeTokens.size())) {
                ApplyTokenAttributeToTargets(scene, ctx, "type", kTypeTokens[static_cast<size_t>(typeIdx)], "Set Curve Type");
            }
        }
        ui.Tooltip("BasisCurves.type: linear segments or a cubic basis. Use the Curve tool to convert existing geometry between interpolation modes.");

        // BasisCurves.basis
        constexpr std::array<const char*, 3> kBasisLabels = {"Bezier", "B-spline", "Catmull-Rom"};
        constexpr std::array<const char*, 3> kBasisTokens = {"bezier", "bspline", "catmullRom"};
        int32_t basisIdx = (raw.basis == CLAY_CURVE_BASIS_BEZIER)
            ? 0
            : (raw.basis == CLAY_CURVE_BASIS_BSPLINE ? 1 : 2);
        if (ui.Combo("Basis", basisIdx, kBasisLabels)) {
            if (basisIdx >= 0 && basisIdx < static_cast<int32_t>(kBasisTokens.size())) {
                ApplyTokenAttributeToTargets(scene, ctx, "basis", kBasisTokens[static_cast<size_t>(basisIdx)], "Set Curve Basis");
            }
        }
        ui.Tooltip("BasisCurves.basis: the cubic evaluation basis; ignored for linear curves. Changing this token reinterprets the existing control points.");

        // BasisCurves.wrap
        constexpr std::array<const char*, 3> kWrapLabels = {"Open", "Closed", "Pinned"};
        constexpr std::array<const char*, 3> kWrapTokens = {"nonperiodic", "periodic", "pinned"};
        int32_t wrapIdx = (raw.wrap == CLAY_CURVE_WRAP_PERIODIC)
            ? 1
            : (raw.wrap == CLAY_CURVE_WRAP_PINNED ? 2 : 0);
        if (ui.Combo("Wrap", wrapIdx, kWrapLabels)) {
            if (wrapIdx >= 0 && wrapIdx < static_cast<int32_t>(kWrapTokens.size())) {
                ApplyTokenAttributeToTargets(scene, ctx, "wrap", kWrapTokens[static_cast<size_t>(wrapIdx)], "Set Curve Wrap");
            }
        }
        ui.Tooltip("BasisCurves.wrap: nonperiodic, periodic or pinned endpoints. Changing this token reinterprets the existing topology; use the Curve tool to merge endpoints.");
    };

    return uiRegistry.RegisterSchemaView(host, std::move(view), outError);
}

} // namespace clay::curves
