#pragma once

#include <clay_ext/clay_ext.hpp>

#include <string>

namespace clay::selection_tools {

bool RegisterBrushTool(const clay::ext::HostContext& host,
                       clay::ext::ToolsRegistry& toolsRegistry,
                       std::string& error);

} // namespace clay::selection_tools
