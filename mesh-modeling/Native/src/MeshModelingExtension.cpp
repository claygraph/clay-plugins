#include "actions/ModelingActions.h"
#include "commands/ModelingCommandHelpers.h"
#include "commands/ModelingCommands.h"
#include "m1/M1ToolsRegistration.h"
#include "m2/M2ToolsRegistration.h"

#include <clay_ext/clay_ext.hpp>

#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace clay::mesh_modeling {

class MeshModelingExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        ModelingPluginHost& pluginHost = GetModelingHost();
        ModelingHotState preservedHotState = std::move(pluginHost.hotState);
        pluginHost = {};
        pluginHost.host = host;
        pluginHost.scene = clay::ext::Scene(host);
        pluginHost.meshEdit = clay::ext::MeshEdit(host);
        pluginHost.kernels = clay::ext::MeshKernels(host);
        pluginHost.spatial = clay::ext::Spatial(host);
        pluginHost.selection = clay::ext::Selection(host);
        pluginHost.commands = clay::ext::Commands(host);
        pluginHost.hotState = std::move(preservedHotState);

        if (!RegisterAllModelingCommands(host, commands_, error)) {
            Shutdown();
            return false;
        }
        if (!RegisterModelingActions(host, ui_, error)) {
            Shutdown();
            return false;
        }
        if (!RegisterM1Tools(host, error)) {
            Shutdown();
            return false;
        }
        m1Registered_ = true;

        if (!RegisterM2ToolsAndModals(host, error)) {
            Shutdown();
            return false;
        }
        m2Registered_ = true;

        return true;
    }

    void Shutdown() override {
        if (m2Registered_) {
            UnregisterM2ToolsAndModals();
            m2Registered_ = false;
        }
        if (m1Registered_) {
            UnregisterM1Tools();
            m1Registered_ = false;
        }
        ui_.Clear();
        commands_.Clear();
        ModelingHotState preservedHotState = std::move(GetModelingHost().hotState);
        GetModelingHost() = {};
        GetModelingHost().hotState = std::move(preservedHotState);
    }

    bool SerializeHotState(std::vector<uint8_t>& outBytes) override {
        const ModelingHotState& state = GetModelingHost().hotState;
        const clay::ext::Json payload = clay::ext::Json::Object({
            {"schemaVersion", 1},
            {"reloadCount", static_cast<uint64_t>(state.reloadCount + 1u)},
            {"lastToolId", state.lastToolId},
            {"toolPrefs", state.toolPrefs.IsObject() ? state.toolPrefs : clay::ext::Json::Object()},
        });
        const std::string dumped = payload.Dump();
        outBytes.assign(dumped.begin(), dumped.end());
        return true;
    }

    bool DeserializeHotState(std::span<const uint8_t> bytes) override {
        if (bytes.empty()) {
            return true;
        }
        const std::string_view text(reinterpret_cast<const char*>(bytes.data()), bytes.size());
        clay::ext::Json parsed;
        if (!clay::ext::Json::Parse(text, parsed) || !parsed.IsObject()) {
            return false;
        }
        if (parsed.Int("schemaVersion", 0) != 1) {
            return false;
        }
        ModelingHotState& state = GetModelingHost().hotState;
        state.reloadCount = static_cast<uint64_t>(std::max<int64_t>(0, parsed.Int("reloadCount", 0)));
        state.lastToolId = parsed.String("lastToolId");
        if (const clay::ext::Json* prefs = parsed.Get("toolPrefs"); prefs && prefs->IsObject()) {
            state.toolPrefs = *prefs;
        } else {
            state.toolPrefs = clay::ext::Json::Object();
        }
        return true;
    }

private:
    clay::ext::CommandRegistry commands_;
    clay::ext::UiRegistry ui_;
    bool m1Registered_ = false;
    bool m2Registered_ = false;
};

} // namespace clay::mesh_modeling

CLAY_REGISTER_EXTENSION(clay::mesh_modeling::MeshModelingExtension)
