#include "VolumeBooleanExtension.h"
#include "VolumeBooleanProfileScopes.h"

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace clay::volume_boolean {

class ClayVolumeBooleanExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        clay::VolumeBooleanProfileScopes::Register();

        if (!schema_.Register(host, error)) {
            schema_.Unregister();
            return false;
        }
        if (!operation_.Register(host, error)) {
            operation_.Unregister();
            schema_.Unregister();
            return false;
        }
        return true;
    }

    void Shutdown() override {
        operation_.Unregister();
        schema_.Unregister();
    }

    bool SerializeHotState(std::vector<uint8_t>& outBytes) override {
        const clay::ext::Json state = clay::ext::Json::Object({
            {"reloadCount", static_cast<int64_t>(reloadCount_ + 1u)},
            {"evaluationsCount", static_cast<int64_t>(operation_.EvaluationsCount())},
            {"commandsExecuted", static_cast<int64_t>(schema_.CommandsExecuted())},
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
        operation_.SetEvaluationsCount(
            static_cast<uint64_t>(std::max<int64_t>(0, parsed.Int("evaluationsCount", 0))));
        schema_.SetCommandsExecuted(
            static_cast<uint64_t>(std::max<int64_t>(0, parsed.Int("commandsExecuted", 0))));
        return true;
    }

private:
    SchemaRegistration schema_;
    OperationRegistration operation_;
    uint64_t reloadCount_ = 0u;
};

} // namespace clay::volume_boolean

CLAY_REGISTER_EXTENSION(clay::volume_boolean::ClayVolumeBooleanExtension)
