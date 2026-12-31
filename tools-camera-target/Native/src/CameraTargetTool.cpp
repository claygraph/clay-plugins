/**
 * @file CameraTargetTool.cpp
 * @brief Interactive Camera Focus Target viewport tool (clay.tools.camera_target).
 *
 * Raycasts scene geometry on viewport click and executes `camera.focusTarget`
 * for the active/selected camera, then returns to the previous active tool.
 */
#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace {

struct CameraTargetState {
    std::string cameraId;
    std::string previousToolId;
    bool pointerArmed = false;
};

void ReturnToPreviousTool(const CameraTargetState& st,
                          const clay::ext::ToolHost& host) {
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
        spec.flags = CLAY_TOOL_FLAG_TRANSIENT |
                     CLAY_TOOL_FLAG_SHOWS_SELECTION_PROPERTIES |
                     CLAY_TOOL_FLAG_STAYS_ACTIVE_ON_SELECTION_MODE_CHG;
        spec.contextualHelpBody =
            "Click a surface or point in the viewport to set the selected camera focus target. "
            "Escape returns to the previous tool.";

        spec.onActivate = [this](CameraTargetState& st, const clay::ext::ToolHost& toolHost) {
            st.cameraId = toolHost.FindSelectedPrimOfType("camera");
            if (st.cameraId.empty() && !lastCameraId_.empty())
                st.cameraId = lastCameraId_;
            st.pointerArmed = false;
            st.previousToolId = toolHost.GetPreviousToolId();
            if (st.previousToolId.empty() || st.previousToolId == "cameraTarget")
                st.previousToolId = "select";

            if (st.cameraId.empty()) {
                toolHost.SetStatus("Select a camera before picking a focus target.",
                                   CLAY_SEVERITY_WARNING);
            } else {
                lastCameraId_ = st.cameraId;
                toolHost.SetStatus("Click a surface to set the camera focus target.",
                                   CLAY_SEVERITY_INFO);
            }
        };

        spec.onDeactivate = [](CameraTargetState& st, const clay::ext::ToolHost&) {
            st.pointerArmed = false;
        };

        spec.onPointerDown = [](CameraTargetState& st,
                                const ClayToolPointerEvent&,
                                const clay::ext::ToolHost&) {
            st.pointerArmed = true;
            return true;
        };

        spec.onPointerUp = [this](CameraTargetState& st,
                                  const ClayToolPointerEvent& ev,
                                  const clay::ext::ToolHost& toolHost) {
            if (!st.pointerArmed)
                return false;
            st.pointerArmed = false;

            if (st.cameraId.empty()) {
                toolHost.SetStatus("Select a camera before picking a focus target.",
                                   CLAY_SEVERITY_WARNING);
                ReturnToPreviousTool(st, toolHost);
                return true;
            }

            clay::ext::ToolRaycastHit hit;
            if (ev.has_ray == CLAY_FALSE ||
                !toolHost.RaycastScene(clay::ext::Ray(ev.ray), hit) ||
                !std::isfinite(hit.distance) || hit.distance >= 1e20f) {
                toolHost.SetStatus("No mesh surface under cursor.", CLAY_SEVERITY_WARNING);
                ReturnToPreviousTool(st, toolHost);
                return true;
            }

            const std::string argsJson = clay::ext::Json::Object({
                {"cameraId", st.cameraId},
                {"targetPoint", hit.point},
            }).Dump();

            std::string cmdErr;
            if (!toolHost.ExecuteCommandJson("camera.focusTarget", argsJson.c_str(), nullptr, &cmdErr)) {
                toolHost.SetStatus(
                    cmdErr.empty() ? "Failed to set camera focus target." : cmdErr.c_str(),
                    CLAY_SEVERITY_ERROR);
            } else {
                lastCameraId_ = st.cameraId;
                ++focusCount_;
                toolHost.SetStatus("Updated camera focus target.", CLAY_SEVERITY_INFO);
            }

            ReturnToPreviousTool(st, toolHost);
            return true;
        };

        spec.onKeyDown = [](CameraTargetState& st,
                            ClayKeyCode keyCode,
                            uint32_t /*modifiers*/,
                            const ClayViewportCamera& /*camera*/,
                            const clay::ext::ToolHost& toolHost) {
            if (keyCode == CLAY_KEY_ESCAPE) {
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

        if (!tools_.RegisterTool(host, std::move(spec), error))
            return false;
        host.LogInfo("Loaded clay.tools.camera_target.");
        return true;
    }

    void Shutdown() override { tools_.Clear(); }

    bool SerializeHotState(std::vector<uint8_t>& outBytes) override {
        const clay::ext::Json state = clay::ext::Json::Object({
            {"reloadCount", static_cast<int64_t>(reloadCount_ + 1u)},
            {"focusCount", static_cast<int64_t>(focusCount_)},
            {"lastCameraId", lastCameraId_},
        });
        const std::string text = state.Dump();
        outBytes.assign(text.begin(), text.end());
        return true;
    }

    bool DeserializeHotState(std::span<const uint8_t> bytes) override {
        if (bytes.empty())
            return true;
        clay::ext::Json parsed;
        if (!clay::ext::Json::Parse(
                std::string_view(reinterpret_cast<const char*>(bytes.data()), bytes.size()),
                parsed) ||
            !parsed.IsObject()) {
            return true;
        }
        reloadCount_ = static_cast<uint64_t>(std::max<int64_t>(0, parsed.Int("reloadCount", 0)));
        focusCount_ = static_cast<uint64_t>(std::max<int64_t>(0, parsed.Int("focusCount", 0)));
        lastCameraId_ = parsed.String("lastCameraId", "");
        return true;
    }

private:
    clay::ext::ToolsRegistry tools_;
    std::string lastCameraId_;
    uint64_t focusCount_ = 0u;
    uint64_t reloadCount_ = 0u;
};

} // namespace

CLAY_REGISTER_EXTENSION(CameraTargetExtension)
