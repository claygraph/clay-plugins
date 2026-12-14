/**
 * @file RigPickerPanel.cpp
 * @brief Official MIT dockable 2D Canvas Rig Picker panel (clay.rig.picker_ui).
 *
 * Demonstrates clean-room clay.ui.v1: themed C widget builder, interactive 2D
 * canvas hit-testing, menu registration, contextual action provider, and
 * hot-reload state serialization with zero ImGui C++ ABI linkage.
 *
 * Licensed under the MIT License.
 */
#include <clay_ext/extension.hpp>
#include <clay_ext/ui.hpp>

#include <array>
#include <cmath>
#include <string>
#include <vector>

namespace {

struct PickerNode {
    const char* id;
    const char* label;
    float normX;
    float normY;
    float radius;
    ClayVec4 color;
};

constexpr std::array<PickerNode, 7> kHumanoidNodes = {{
    {"head",    "Head",   0.50f, 0.14f, 16.0f, {0.95f, 0.80f, 0.25f, 1.0f}},
    {"chest",   "Chest",  0.50f, 0.34f, 18.0f, {0.35f, 0.78f, 0.95f, 1.0f}},
    {"pelvis",  "Hips",   0.50f, 0.56f, 20.0f, {0.95f, 0.55f, 0.25f, 1.0f}},
    {"hand_l",  "L Hand", 0.22f, 0.44f, 14.0f, {0.30f, 0.85f, 0.55f, 1.0f}},
    {"hand_r",  "R Hand", 0.78f, 0.44f, 14.0f, {0.88f, 0.35f, 0.45f, 1.0f}},
    {"foot_l",  "L Foot", 0.36f, 0.86f, 15.0f, {0.30f, 0.85f, 0.55f, 1.0f}},
    {"foot_r",  "R Foot", 0.64f, 0.86f, 15.0f, {0.88f, 0.35f, 0.45f, 1.0f}},
}};

class RigPickerUiExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        clay::ext::UiPanelSpec panel;
        panel.panelId = "clay.rig.picker_ui.panel";
        panel.displayName = "Rig Picker (MIT)";
        panel.windowMenuSection = "Extensions";
        panel.menuOrder = 210;
        panel.dockPreference = CLAY_UI_DOCK_RIGHT;
        panel.visibleByDefault = false;
        panel.draw = [this, host](const clay::ext::UiBuilder& ui) {
            ui.Text("Official MIT 2D Canvas Rig Picker (clay.ui.v1)");
            ui.TextColored({0.65f, 0.85f, 1.0f, 1.0f},
                           ("Active Control: " + activeControl_).c_str());
            if (ui.Button("Clear Selection")) {
                activeControl_ = "None";
            }
            ui.SameLine(8.0f);
            ui.Checkbox("Mirror Select", mirrorSelect_);
            ui.Separator();

            const auto canvas = ui.BeginCanvas("rig_picker_canvas", 0.0f, 260.0f,
                                               {0.11f, 0.12f, 0.15f, 1.0f});
            if (canvas.active) {
                auto nodePos = [&](size_t idx) -> ClayVec2 {
                    return {kHumanoidNodes[idx].normX * canvas.size.x,
                            kHumanoidNodes[idx].normY * canvas.size.y};
                };
                // Draw schematic rig links
                const ClayVec4 boneCol{0.42f, 0.48f, 0.56f, 0.85f};
                ui.CanvasLine(nodePos(0), nodePos(1), boneCol, 2.0f);
                ui.CanvasLine(nodePos(1), nodePos(2), boneCol, 2.0f);
                ui.CanvasLine(nodePos(1), nodePos(3), boneCol, 2.0f);
                ui.CanvasLine(nodePos(1), nodePos(4), boneCol, 2.0f);
                ui.CanvasLine(nodePos(2), nodePos(5), boneCol, 2.0f);
                ui.CanvasLine(nodePos(2), nodePos(6), boneCol, 2.0f);

                for (size_t i = 0; i < kHumanoidNodes.size(); ++i) {
                    const auto& n = kHumanoidNodes[i];
                    const ClayVec2 pos = nodePos(i);
                    const float dx = canvas.mouseLocal.x - pos.x;
                    const float dy = canvas.mouseLocal.y - pos.y;
                    const bool hit = canvas.hovered && (dx * dx + dy * dy <= n.radius * n.radius);
                    if (hit && canvas.clicked) {
                        activeControl_ = n.label;
                        ui_.PublishNotification(
                            host, "clay.rig.picker_ui.select", "Rig Picker",
                            ("Selected control: " + activeControl_).c_str());
                    }
                    const bool isSelected = activeControl_ == n.label;
                    ui.CanvasCircleFilled(pos, n.radius, n.color);
                    if (isSelected || hit) {
                        ui.CanvasCircle(pos, n.radius + 3.0f, {1.0f, 1.0f, 1.0f, 1.0f}, 2.0f);
                    }
                    ui.CanvasText({pos.x - 16.0f, pos.y + n.radius + 4.0f},
                                  {0.92f, 0.94f, 0.98f, 1.0f}, n.label);
                }
                ui.EndCanvas();
            }
        };
        if (!ui_.RegisterPanel(host, std::move(panel), error))
            return false;

        clay::ext::UiMenuItemSpec menu;
        menu.path = "Extensions/Rig Picker/Reset Active Control";
        menu.onClick = [this]() { activeControl_ = "None"; };
        if (!ui_.RegisterMenuItem(host, std::move(menu), error))
            return false;

        if (!ui_.RegisterActionProvider(
                host, "clay.rig.picker_ui.actions",
                [](std::span<const char* const>, std::vector<clay::ext::UiActionSpec>& out) {
                    clay::ext::UiActionSpec act;
                    act.id = "clay.rig.picker_ui.open";
                    act.label = "Inspect Extensions";
                    act.category = "Rigging";
                    act.commandId = "ext.list";
                    act.tooltip = "List loaded Clay Graph extensions.";
                    out.push_back(std::move(act));
                }, error)) {
            return false;
        }

        host.LogInfo("Loaded official MIT clay.rig.picker_ui.");
        return true;
    }

    void Shutdown() override { ui_.Clear(); }

    std::vector<uint8_t> SerializeHotState() override {
        return std::vector<uint8_t>(activeControl_.begin(), activeControl_.end());
    }

    void DeserializeHotState(std::span<const uint8_t> bytes) override {
        if (!bytes.empty())
            activeControl_.assign(reinterpret_cast<const char*>(bytes.data()), bytes.size());
    }

private:
    clay::ext::UiRegistryHandle ui_;
    std::string activeControl_ = "None";
    bool mirrorSelect_ = false;
};

} // namespace

CLAY_REGISTER_EXTENSION(RigPickerUiExtension)
