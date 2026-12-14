/**
 * @file CameraTargetTool.cpp
 * @brief Interactive Camera Focus Target viewport tool (clay.tools.camera_target).
 *
 * Raycasts scene geometry on viewport click and executes `camera.focusTarget`
 * for the active/selected camera, then returns to the previous active tool.
 *
 * Licensed under the MIT License.
 */
#include <clay_ext/extension.hpp>
#include <clay_ext/tools.hpp>

#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace {

std::string EscapeJsonString(std::string_view input) {
    std::string out;
    out.reserve(input.size() + 2);
    for (char c : input) {
        if (c == '\\' || c == '"')
            out.push_back('\\');
        out.push_back(c);
    }
    return out;
}

struct CameraTargetState {
    std::string cameraId;
    std::string previousToolId;
    bool pointerArmed = false;
};

void ReturnToPreviousTool(const CameraTargetState& st,
                          const clay::ext::ToolHostContext& host) {
    const std::string target =
        (!st.previousToolId.empty() && st.previousToolId != "cameraTarget")
            ? st.previousToolId
            : std::string("select");
    if (!host.ActivateTool(target.c_str()) && target != "select")
        host.ActivateTool("select");
}

class CameraTargetExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        clay::ext::ViewportToolSpec<CameraTargetState> spec;
        spec.toolId = "cameraTarget";
        spec.displayName = "Camera Target";
        spec.category = "Camera";
        spec.order = 900;
        spec.transient = true;
        spec.showsSelectionProperties = true;
        spec.staysActiveOnSelectionModeChange = true;
        spec.contextualHelpBody =
            "Click a surface or point in the viewport to set the selected camera focus target. "
            "Escape returns to the previous tool.";

        spec.onActivate = [](CameraTargetState& st, const clay::ext::ToolHostContext& toolHost) {
            st.cameraId = toolHost.FindSelectedPrimOfType("camera");
            st.pointerArmed = false;
            st.previousToolId = toolHost.GetPreviousToolId();
            if (st.previousToolId.empty() || st.previousToolId == "cameraTarget")
                st.previousToolId = "select";

            if (st.cameraId.empty()) {
                toolHost.SetStatus("Select a camera before picking a focus target.",
                                   CLAY_TOOL_STATUS_WARNING);
            } else {
                toolHost.SetStatus("Click a surface to set the camera focus target.",
                                   CLAY_TOOL_STATUS_INFO);
            }
        };

        spec.onDeactivate = [](CameraTargetState& st, const clay::ext::ToolHostContext&) {
            st.pointerArmed = false;
        };

        spec.onPointerDown = [](CameraTargetState& st,
                                const ClayToolPointerEvent&,
                                const clay::ext::ToolHostContext&) {
            st.pointerArmed = true;
            return true;
        };

        spec.onPointerUp = [](CameraTargetState& st,
                              const ClayToolPointerEvent& ev,
                              const clay::ext::ToolHostContext& toolHost) {
            if (!st.pointerArmed)
                return false;
            st.pointerArmed = false;

            if (st.cameraId.empty()) {
                toolHost.SetStatus("Select a camera before picking a focus target.",
                                   CLAY_TOOL_STATUS_WARNING);
                ReturnToPreviousTool(st, toolHost);
                return true;
            }

            ClayToolRaycastHit hit{};
            if (!ev.has_ray ||
                !toolHost.RaycastScene(ev.ray_origin, ev.ray_direction, hit) ||
                !std::isfinite(hit.distance) || hit.distance >= 1e20f) {
                toolHost.SetStatus("No mesh surface under cursor.", CLAY_TOOL_STATUS_WARNING);
                ReturnToPreviousTool(st, toolHost);
                return true;
            }

            std::ostringstream oss;
            oss << std::setprecision(9)
                << R"({"cameraId":")" << EscapeJsonString(st.cameraId)
                << R"(","targetPoint":[)"
                << hit.point.x << "," << hit.point.y << "," << hit.point.z << "]}";

            std::string cmdErr;
            if (!toolHost.ExecuteCommandJson("camera.focusTarget", oss.str().c_str(), nullptr, &cmdErr)) {
                toolHost.SetStatus(cmdErr.empty() ? "Failed to set camera focus target." : cmdErr.c_str(),
                                   CLAY_TOOL_STATUS_ERROR);
            } else {
                toolHost.SetStatus("Updated camera focus target.", CLAY_TOOL_STATUS_INFO);
            }

            ReturnToPreviousTool(st, toolHost);
            return true;
        };

        spec.onKeyDown = [](CameraTargetState& st,
                            int32_t keyCode,
                            const clay::ext::ToolHostContext& toolHost) {
            if (keyCode == CLAY_TOOL_KEY_ESCAPE) {
                ReturnToPreviousTool(st, toolHost);
                return true;
            }
            return false;
        };

        spec.collectOptions = [](const CameraTargetState&, std::vector<clay::ext::ToolOptionValue>& out) {
            clay::ext::ToolOptionValue help;
            help.id = "camera_target_instruction";
            help.label = "Click in viewport to select focus distance.";
            help.kind = CLAY_TOOL_OPT_LABEL;
            out.push_back(std::move(help));

            clay::ext::ToolOptionValue cancel;
            cancel.id = "camera_target_cancel";
            cancel.label = "Press Esc to cancel.";
            cancel.kind = CLAY_TOOL_OPT_LABEL;
            out.push_back(std::move(cancel));
        };

        if (!tools_.Register(host, std::move(spec), error))
            return false;
        host.LogInfo("Loaded clay.tools.camera_target.");
        return true;
    }

    void Shutdown() override { tools_.Clear(); }

private:
    clay::ext::ToolsRegistryHandle tools_;
};

} // namespace

CLAY_REGISTER_EXTENSION(CameraTargetExtension)
