#include "CurveResampleTool.h"

#include "CurveMath.h"
#include "CurveOperations.h"

#include <algorithm>
#include <string>
#include <utility>
#include <vector>

namespace clay::curves {
namespace {

using clay::ext::HostContext;
using clay::ext::Json;
using clay::ext::Selection;
using clay::ext::ToolHost;
using clay::ext::ToolOptionValue;
using clay::ext::ToolsRegistry;
using clay::ext::ViewportToolSpec;

ToolOptionValue MakeLabel(std::string id, std::string label) {
    ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_LABEL;
    o.enabled = true;
    return o;
}

ToolOptionValue MakeToggle(std::string id, std::string label, bool val, std::string tooltip) {
    ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_TOGGLE;
    o.boolValue = val;
    o.tooltip = std::move(tooltip);
    o.enabled = true;
    return o;
}

ToolOptionValue MakeEnum(std::string id, std::string label, std::string val,
                         std::vector<std::string> choices, std::string tooltip) {
    ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_ENUM;
    o.stringValue = std::move(val);
    o.enumOptions = std::move(choices);
    o.tooltip = std::move(tooltip);
    o.enabled = true;
    return o;
}

ToolOptionValue MakeIntDrag(std::string id, std::string label, int val,
                            int minVal, int maxVal, int defaultVal, float speed,
                            std::string tooltip) {
    ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_INT;
    o.intValue = val;
    o.minValue = static_cast<float>(minVal);
    o.maxValue = static_cast<float>(maxVal);
    o.defaultValue = static_cast<float>(defaultVal);
    o.dragSpeed = speed;
    o.optionFlags = CLAY_TOOL_OPT_FLAG_HAS_DEFAULT;
    o.tooltip = std::move(tooltip);
    o.enabled = true;
    return o;
}

ToolOptionValue MakeFloatDrag(std::string id, std::string label, float val,
                              float minVal, float maxVal, float defaultVal, float speed,
                              std::string tooltip) {
    ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_FLOAT;
    o.floatValue = val;
    o.minValue = minVal;
    o.maxValue = maxVal;
    o.defaultValue = defaultVal;
    o.dragSpeed = speed;
    o.optionFlags = CLAY_TOOL_OPT_FLAG_HAS_DEFAULT;
    o.tooltip = std::move(tooltip);
    o.enabled = true;
    return o;
}

ToolOptionValue MakeButton(std::string id, std::string label, bool enabled, std::string tooltip) {
    ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_BUTTON;
    o.enabled = enabled;
    o.tooltip = std::move(tooltip);
    return o;
}

struct OriginalCurveState {
    std::string id;
    CurveStateData state;
};

struct CurveResampleToolState {
    HostContext host{};
    std::vector<OriginalCurveState> originals;
    bool active = false;
    bool resampleEnabled = true;
    int resampleMethod = 0; // 0 = Count, 1 = Density
    int count = 16;
    int minimumCount = 2;
    float density = 1.0f;
    bool smoothEnabled = false;
    int smoothIterations = 2;
    int interpolation = 1; // 0 = Linear, 1 = CatmullRom, 2 = Bezier
    std::string error;

    CurveResampleToolState() {
        const CurvesHotState hot = GetCurvesHotState();
        resampleEnabled = hot.resampleEnabled;
        resampleMethod = hot.resampleMethod;
        count = hot.resampleCount;
        density = hot.resampleDensity;
        smoothEnabled = hot.smoothEnabled;
        smoothIterations = hot.smoothIterations;
        interpolation = hot.resampleInterpolation;
    }

    ~CurveResampleToolState() {
        RestoreOriginals();
    }

    void SyncHotState() const noexcept {
        CurvesHotState hot = GetCurvesHotState();
        hot.resampleEnabled = resampleEnabled;
        hot.resampleMethod = resampleMethod;
        hot.resampleCount = count;
        hot.resampleDensity = density;
        hot.smoothEnabled = smoothEnabled;
        hot.smoothIterations = smoothIterations;
        hot.resampleInterpolation = interpolation;
        SetCurvesHotState(hot);
    }

    int MaximumCount() const noexcept {
        return interpolation == 2 ? (minimumCount == 3 ? 5461 : 5462) : 16384;
    }

    InterpolationType Interpolation() const noexcept {
        if (interpolation == 0) return InterpolationType::Linear;
        if (interpolation == 2) return InterpolationType::NativeBezier;
        return InterpolationType::CatmullRom;
    }

    CurveResampleOptions BuildOptions() const noexcept {
        CurveResampleOptions opts;
        opts.mode = !resampleEnabled
            ? CurveResampleMode::None
            : (resampleMethod == 0 ? CurveResampleMode::Count : CurveResampleMode::Density);
        opts.count = static_cast<size_t>(std::max(minimumCount, count));
        opts.density = density;
        opts.smoothIterations = smoothEnabled ? smoothIterations : 0;
        return opts;
    }

    void RestoreOriginals() {
        if (originals.empty() || !host.Valid()) return;
        for (const OriginalCurveState& orig : originals) {
            (void)ClearCurvePreviewInScene(host, nullptr, orig.id);
        }
    }

    void ApplyPreview() {
        RestoreOriginals();
        error.clear();
        if (!host.Valid()) return;

        const CurveResampleOptions opts = BuildOptions();
        const InterpolationType targetInterp = Interpolation();
        std::vector<std::pair<const OriginalCurveState*, CurveResamplePlan>> plans;
        plans.reserve(originals.size());

        for (const OriginalCurveState& orig : originals) {
            CurveStateData current;
            if (!ReadCurveFromScene(host, nullptr, orig.id, current)) {
                error = "A captured curve is no longer available.";
                RestoreOriginals();
                return;
            }
            CurveResamplePlan plan;
            if (!BuildCurveResamplePlan(current, opts, targetInterp, plan, &error)) {
                RestoreOriginals();
                return;
            }
            plans.emplace_back(&orig, std::move(plan));
        }

        for (auto& [orig, plan] : plans) {
            CurveStateData preview = orig->state;
            preview.controlPoints = std::move(plan.localPoints);
            preview.curveVertexCounts = {static_cast<int32_t>(preview.controlPoints.size())};
            preview.interpolation = targetInterp;
            preview.pinned = false;
            preview.endpointGuides.clear();
            (void)PreviewCurveInScene(host, nullptr, orig->id, preview);
        }
    }

    void Accept(const ToolHost& toolHost) {
        if (!active || !error.empty()) return;

        Json ids = Json::Array();
        for (const OriginalCurveState& orig : originals)
            ids.Push(orig.id);

        const CurveResampleOptions opts = BuildOptions();
        Json resample = Json::Object({
            {"mode", opts.mode == CurveResampleMode::None
                         ? "none"
                         : (opts.mode == CurveResampleMode::Count ? "count" : "density")},
        });
        if (opts.mode == CurveResampleMode::Count)
            resample.Set("count", static_cast<int64_t>(opts.count));
        else if (opts.mode == CurveResampleMode::Density)
            resample.Set("density", static_cast<double>(opts.density));

        const Json args = Json::Object({
            {"ids", std::move(ids)},
            {"resample", std::move(resample)},
            {"smoothIterations", opts.smoothIterations},
            {"interpolation", interpolation == 0 ? "Linear" : (interpolation == 2 ? "Bezier" : "CatmullRom")},
        });

        RestoreOriginals();
        std::string cmdErr;
        if (!toolHost.ExecuteCommandJson("curve.resample", args.Dump().c_str(), nullptr, &cmdErr)) {
            const std::string msg = cmdErr.empty() ? "Curve resampling failed." : cmdErr;
            ApplyPreview();
            error = msg;
            toolHost.SetStatus(error.c_str(), CLAY_SEVERITY_WARNING);
            return;
        }

        originals.clear();
        active = false;
        toolHost.ActivateTool("select");
    }

    void Cancel(const ToolHost& toolHost) {
        if (!active) return;
        RestoreOriginals();
        originals.clear();
        active = false;
        toolHost.ActivateTool("select");
    }
};

} // namespace

bool RegisterCurveResampleTool(const HostContext& host,
                               ToolsRegistry& tools,
                               std::string& outError) {
    ViewportToolSpec<CurveResampleToolState> spec;
    spec.toolId = "curveResample";
    spec.displayName = "Resample";
    spec.category = "Curves";
    spec.domainId = "scene3d";
    spec.order = 605;
    spec.flags = CLAY_TOOL_FLAG_REQUIRES_OBJECT | CLAY_TOOL_FLAG_STANDARD_APPLY_CANCEL_FOOTER;
    spec.contextualHelpBody =
        "Adjust resample count or density, Laplacian smoothing, and output interpolation. Press Enter to apply or Escape to cancel.";

    spec.onActivate = [host](CurveResampleToolState& st, const ToolHost& toolHost) {
        st.host = host;
        st.RestoreOriginals();
        st.originals.clear();
        st.error.clear();
        st.active = false;

        Selection sel(host);
        if (!sel) return;

        sel.SetMode(CLAY_SELECT_OBJECT, nullptr, nullptr);
        const std::vector<std::string> selected = sel.SelectedObjects(nullptr);
        for (const std::string& id : selected) {
            CurveStateData curve;
            if (!ReadCurveFromScene(host, nullptr, id, curve) ||
                !curve.HasEditableControlPoints() ||
                curve.curveVertexCounts.size() > 1u) {
                st.originals.clear();
                toolHost.SetStatus(
                    "Resample requires editable single-spline Linear, CatmullRom or Bezier curves.",
                    CLAY_SEVERITY_WARNING);
                return;
            }
            st.originals.push_back({id, std::move(curve)});
        }
        if (st.originals.empty()) {
            toolHost.SetStatus("Select one or more curves to resample.", CLAY_SEVERITY_WARNING);
            return;
        }

        st.resampleEnabled = true;
        st.resampleMethod = 0;
        const InterpolationType firstInterp = st.originals.front().state.interpolation;
        st.interpolation = firstInterp == InterpolationType::Linear
            ? 0
            : (firstInterp == InterpolationType::NativeBezier ? 2 : 1);
        const size_t firstPts = st.originals.front().state.controlPoints.size();
        st.count = static_cast<int>(st.interpolation == 2 ? (firstPts + 2u) / 3u : firstPts);
        st.minimumCount = 2;
        for (const OriginalCurveState& orig : st.originals) {
            if (orig.state.closed)
                st.minimumCount = 3;
        }
        st.count = std::clamp(st.count, st.minimumCount, st.MaximumCount());
        st.density = 1.0f;
        st.smoothEnabled = false;
        st.smoothIterations = 2;
        st.active = true;
        st.SyncHotState();
        st.ApplyPreview();
    };

    spec.onDeactivate = [](CurveResampleToolState& st, const ToolHost&) {
        st.RestoreOriginals();
        st.originals.clear();
        st.error.clear();
        st.active = false;
    };

    spec.onSceneWillChange = [](CurveResampleToolState& st) {
        st.originals.clear();
        st.error.clear();
        st.active = false;
    };

    spec.applyToolSession = [](CurveResampleToolState& st, const ToolHost& toolHost) {
        st.Accept(toolHost);
    };

    spec.cancelToolSession = [](CurveResampleToolState& st, const ToolHost& toolHost) {
        st.Cancel(toolHost);
    };

    spec.isActive = [](const CurveResampleToolState& st) -> bool {
        return st.active;
    };

    spec.onKeyDown = [](CurveResampleToolState& st, ClayKeyCode key, uint32_t,
                        const ClayViewportCamera&, const ToolHost& toolHost) -> bool {
        if (key == CLAY_KEY_ESCAPE) {
            st.Cancel(toolHost);
            return true;
        }
        if (key == CLAY_KEY_ENTER || key == CLAY_KEY_KP_ENTER) {
            st.Accept(toolHost);
            return true;
        }
        return false;
    };

    spec.collectOptions = [](const CurveResampleToolState& st, std::vector<ToolOptionValue>& options) {
        options.push_back(MakeLabel("section.resample", "Resample"));
        options.push_back(MakeToggle("resampleEnabled", "Enabled", st.resampleEnabled,
                                     "Redistribute control points by arc length."));
        if (st.resampleEnabled) {
            options.push_back(MakeEnum("resampleMethod", "Method",
                                       st.resampleMethod == 0 ? "Count" : "Density",
                                       {"Count", "Density"},
                                       "Choose an exact point count or a points-per-unit density."));
            if (st.resampleMethod == 0) {
                options.push_back(MakeIntDrag("count", "Count", st.count,
                                              st.minimumCount, st.MaximumCount(),
                                              std::max(16, st.minimumCount), 0.25f,
                                              "Exact output CV anchor count. Bezier handles are generated separately."));
            } else {
                options.push_back(MakeFloatDrag("density", "Points / Unit", st.density,
                                                0.001f, 1000.0f, 1.0f, 0.01f,
                                                "Target CV anchors per current stage unit. Bezier handles are generated separately."));
            }
        }

        options.push_back(MakeLabel("section.smooth", "Smooth"));
        options.push_back(MakeToggle("smoothEnabled", "Enabled", st.smoothEnabled,
                                     "Apply endpoint-preserving Laplacian smoothing."));
        if (st.smoothEnabled) {
            options.push_back(MakeIntDrag("smoothIterations", "Iterations", st.smoothIterations,
                                          1, 100, 2, 0.25f,
                                          "Number of smoothing passes."));
        }

        options.push_back(MakeLabel("section.output", "Output"));
        options.push_back(MakeEnum("interpolation", "Interpolation",
                                   st.interpolation == 0 ? "Linear" : (st.interpolation == 2 ? "Bezier" : "CatmullRom"),
                                   {"Linear", "CatmullRom", "Bezier"},
                                   "Choose Linear, CatmullRom or Bezier output interpolation."));

        if (!st.error.empty()) {
            options.push_back(MakeLabel("previewError", st.error));
        }

        options.push_back(MakeButton("cancel", "Cancel (Escape)", true,
                                     "Restore the selected curves and exit the tool."));
        options.push_back(MakeButton("apply", "Apply", st.active && st.error.empty(),
                                     "Commit the preview as one undoable curve operation."));
    };

    spec.onOptionChanged = [](CurveResampleToolState& st, std::string_view optionId,
                              const ClayToolOptionDesc& value, const ToolHost& toolHost) {
        if (optionId == "cancel") {
            st.Cancel(toolHost);
            return;
        }
        if (optionId == "apply") {
            st.Accept(toolHost);
            return;
        }
        if (!st.active) return;

        const std::string strVal = value.string_value ? std::string(value.string_value) : std::string{};
        if (optionId == "resampleEnabled") {
            st.resampleEnabled = value.bool_value != CLAY_FALSE;
        } else if (optionId == "resampleMethod") {
            st.resampleMethod = (strVal == "Density") ? 1 : 0;
        } else if (optionId == "count") {
            st.count = std::clamp(value.int_value, st.minimumCount, st.MaximumCount());
        } else if (optionId == "density") {
            st.density = std::clamp(value.float_value, 0.001f, 1000.0f);
        } else if (optionId == "smoothEnabled") {
            st.smoothEnabled = value.bool_value != CLAY_FALSE;
        } else if (optionId == "smoothIterations") {
            st.smoothIterations = std::clamp(value.int_value, 1, 100);
        } else if (optionId == "interpolation") {
            st.interpolation = (strVal == "Linear") ? 0 : (strVal == "Bezier" ? 2 : 1);
            st.count = std::clamp(st.count, st.minimumCount, st.MaximumCount());
        } else {
            return;
        }
        st.SyncHotState();
        st.ApplyPreview();
    };

    return tools.RegisterTool(host, std::move(spec), outError);
}

} // namespace clay::curves
