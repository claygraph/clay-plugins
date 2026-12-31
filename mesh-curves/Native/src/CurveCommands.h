#pragma once

#include <clay_ext/clay_ext.hpp>

#include <string>

namespace clay::curves {

bool RegisterCurveCommands(const clay::ext::HostContext& host,
                           clay::ext::CommandRegistry& registry,
                           std::string& outError);

} // namespace clay::curves
