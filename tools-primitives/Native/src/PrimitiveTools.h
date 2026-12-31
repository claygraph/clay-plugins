#pragma once

#include <clay_ext/clay_ext.hpp>

#include <map>
#include <memory>
#include <set>
#include <span>
#include <string>
#include <vector>

namespace clay::primitives {

struct PrimitiveToolsHotState {
    std::string activeToolId;
    std::map<std::string, std::map<std::string, float>> toolParams;
    std::set<std::string> pendingRestore;

    bool Serialize(std::vector<uint8_t>& outBytes) const;
    bool Deserialize(std::span<const uint8_t> bytes);
};

bool RegisterPrimitiveTools(const clay::ext::HostContext& host,
                            clay::ext::ToolsRegistry& toolsRegistry,
                            std::shared_ptr<PrimitiveToolsHotState> hotState,
                            std::string& outError);

} // namespace clay::primitives
