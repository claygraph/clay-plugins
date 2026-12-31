#include "tool/RetopoModals.h"

#include "RetopoHostContext.h"
#include "tool/RetopoTool.h"

#include <algorithm>
#include <memory>
#include <string>
#include <vector>

namespace clay::retopo {
namespace {

using clay::ext::ActionModalHost;
using clay::ext::ActionModalSpec;
using clay::ext::HostContext;
using clay::ext::Scene;
using clay::ext::UiBuilder;
using clay::ext::UiRegistry;

struct RetopoDefinitionModalState {
    int32_t selected = -1;
    std::vector<std::string> definitions;
};

} // namespace

bool RegisterRetopoModals(const HostContext& host,
                          UiRegistry& uiRegistry,
                          std::string& outError) {
    // 1. "retopo.definition" — recover when active Retopo Definition prim was deleted externally
    {
        auto state = std::make_shared<RetopoDefinitionModalState>();
        ActionModalSpec spec;
        spec.modalId = "retopo.definition";
        spec.title = "Retopo Definition";

        spec.onOpen = [host, state](const ClayActionModalOpenInfo&) {
            state->definitions.clear();
            Scene scene(host);
            if (scene.Available()) {
                if (auto listed = scene.ListPrimsOfType(nullptr, "mesh.retopoDefinition"))
                    state->definitions = std::move(*listed);
            }
            std::sort(state->definitions.begin(), state->definitions.end());
            state->selected = state->definitions.empty() ? -1 : 0;
        };

        spec.draw = [state](const UiBuilder& ui, const ActionModalHost& modalHost) {
            RetopoTool* tool = GetRetopoHost().activeTool;
            if (!tool || !tool->IsAwaitingDefinitionDecision()) {
                modalHost.Close();
                return;
            }

            const auto choose = [&](const std::string& choice) {
                tool->HandleModalChoice("definition_choice", choice, &modalHost);
                if (!tool->IsAwaitingDefinitionDecision())
                    modalHost.Close();
            };

            ui.DrawMessageBox(
                "definition_help",
                "The active Retopo definition no longer exists. Select another definition or create a fresh one to continue.",
                CLAY_SEVERITY_INFO);
            ui.Separator();
            ui.Text("Definition");
            if (state->definitions.empty()) {
                ui.DrawMessageBox(
                    "no_definitions",
                    "There are no Retopo definitions in this scene.",
                    CLAY_SEVERITY_INFO);
            } else {
                std::vector<const char*> items;
                items.reserve(state->definitions.size());
                for (const std::string& path : state->definitions)
                    items.push_back(path.c_str());
                if (state->selected < 0 || state->selected >= static_cast<int32_t>(items.size()))
                    state->selected = 0;
                (void)ui.Combo("Existing Definition", state->selected, items);
            }

            if (!tool->DefinitionRecoveryError().empty()) {
                ui.DrawMessageBox(
                    "definition_error",
                    tool->DefinitionRecoveryError().c_str(),
                    CLAY_SEVERITY_ERROR);
            }

            const Vec2 btnSize = ui.ModalFooterButtonSize(3);
            if (ui.Button("Cancel", btnSize.x, btnSize.y))
                choose("cancel");
            ui.SameLine();
            const bool validSelection =
                state->selected >= 0 &&
                state->selected < static_cast<int32_t>(state->definitions.size());
            ui.BeginDisabled(!validSelection);
            if (ui.Button("Open", btnSize.x, btnSize.y) && validSelection)
                choose(state->definitions[static_cast<size_t>(state->selected)]);
            ui.EndDisabled();
            ui.SameLine();
            if (ui.Button("Create New", btnSize.x, btnSize.y))
                choose("create");
        };

        spec.onClose = []() {
            if (RetopoTool* tool = GetRetopoHost().activeTool;
                tool && tool->IsAwaitingDefinitionDecision()) {
                tool->HandleModalChoice("definition_choice", "cancel", nullptr);
            }
        };

        if (!uiRegistry.RegisterActionModal(host, std::move(spec), outError))
            return false;
    }

    // 2. "retopo.launch" — prompt Edit Mesh vs Create New when activating Retopo on a selected mesh
    {
        ActionModalSpec spec;
        spec.modalId = "retopo.launch";
        spec.title = "Retopo";

        spec.draw = [](const UiBuilder& ui, const ActionModalHost& modalHost) {
            RetopoTool* tool = GetRetopoHost().activeTool;
            if (!tool || !tool->IsAwaitingLaunchDecision()) {
                modalHost.Close();
                return;
            }

            const auto choose = [&](const char* mode) {
                tool->HandleModalChoice("launch_mode", mode, &modalHost);
                if (!tool->IsAwaitingLaunchDecision())
                    modalHost.Close();
            };

            ui.Text("Edit selected mesh or create new?");
            const Vec2 btnSize = ui.ModalFooterButtonSize(3);
            if (ui.Button("Cancel", btnSize.x, btnSize.y))
                choose("cancel");
            ui.SameLine();
            if (ui.Button("Edit Mesh", btnSize.x, btnSize.y))
                choose("edit_mesh");
            ui.SameLine();
            if (ui.Button("Create New", btnSize.x, btnSize.y))
                choose("create_new");
        };

        spec.onClose = []() {
            if (RetopoTool* tool = GetRetopoHost().activeTool;
                tool && tool->IsAwaitingLaunchDecision()) {
                tool->HandleModalChoice("launch_mode", "cancel", nullptr);
            }
        };

        if (!uiRegistry.RegisterActionModal(host, std::move(spec), outError))
            return false;
    }

    return true;
}

} // namespace clay::retopo
