#pragma once

#include <clay_ext/clay_ext.hpp>

#include <string>

namespace clay::transfer {

bool RegisterTransferDefinitionCommands(
    const clay::ext::HostContext& host,
    clay::ext::CommandRegistry& registry,
    std::string& outError);

} // namespace clay::transfer
