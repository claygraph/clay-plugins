#pragma once

#include <clay_ext/clay_ext.hpp>

#include <string>

namespace clay::surface_modeling {

bool RegisterSurfaceModelingCommands(const clay::ext::HostContext& host,
                                     clay::ext::CommandRegistry& registry,
                                     std::string& error);

} // namespace clay::surface_modeling
