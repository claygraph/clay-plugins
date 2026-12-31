#pragma once

#include <clay_ext/clay_ext.hpp>

#include <memory>
#include <string>

namespace clay::sculpting {

enum class SculptMode {
    Pull,
    Push,
    Smooth
};

struct SculptHotState {
    SculptMode mode = SculptMode::Pull;
    float strength = 0.05f;
    float relaxStrength = 0.5f;
    float hardness = 0.5f;
};

bool RegisterSculptTool(const clay::ext::HostContext& host,
                        clay::ext::ToolsRegistry& tools,
                        std::shared_ptr<SculptHotState> hotState,
                        int32_t order,
                        std::string& error);

} // namespace clay::sculpting
