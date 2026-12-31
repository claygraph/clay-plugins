#include "CreationActions.h"
#include "PrimitiveCommands.h"
#include "PrimitiveTools.h"

#include <clay_ext/clay_ext.hpp>

#include <memory>
#include <span>
#include <string>
#include <vector>

namespace clay::primitives {

class PrimitivesExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        hotState_ = std::make_shared<PrimitiveToolsHotState>();
        if (!RegisterPrimitiveCommands(host, commands_, error))
            return false;
        if (!RegisterPrimitiveCreationActions(host, ui_, error)) {
            commands_.Clear();
            return false;
        }
        if (!RegisterPrimitiveTools(host, tools_, hotState_, error)) {
            ui_.Clear();
            commands_.Clear();
            return false;
        }
        return true;
    }

    void Shutdown() override {
        tools_.Clear();
        ui_.Clear();
        commands_.Clear();
        hotState_.reset();
    }

    bool SerializeHotState(std::vector<uint8_t>& outBytes) override {
        return hotState_ ? hotState_->Serialize(outBytes) : true;
    }

    bool DeserializeHotState(std::span<const uint8_t> bytes) override {
        if (!hotState_)
            hotState_ = std::make_shared<PrimitiveToolsHotState>();
        return hotState_->Deserialize(bytes);
    }

private:
    std::shared_ptr<PrimitiveToolsHotState> hotState_;
    clay::ext::CommandRegistry commands_;
    clay::ext::UiRegistry ui_;
    clay::ext::ToolsRegistry tools_;
};

} // namespace clay::primitives

CLAY_REGISTER_EXTENSION(clay::primitives::PrimitivesExtension)
