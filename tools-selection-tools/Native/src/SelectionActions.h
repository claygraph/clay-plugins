#pragma once

#include <clay_ext/clay_ext.hpp>

#include <string>

namespace clay::selection_tools {

bool RegisterSelectionActionProvider(const clay::ext::HostContext& host,
                                     clay::ext::UiRegistry& uiRegistry,
                                     std::string& error);

} // namespace clay::selection_tools
