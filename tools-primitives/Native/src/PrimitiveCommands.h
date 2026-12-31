#pragma once

#include <clay_ext/clay_ext.hpp>

#include <string>

namespace clay::primitives {

bool RegisterPrimitiveCommands(const clay::ext::HostContext& host,
                               clay::ext::CommandRegistry& registry,
                               std::string& outError);

} // namespace clay::primitives
