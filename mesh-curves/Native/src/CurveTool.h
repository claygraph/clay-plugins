#pragma once

#include <clay_ext/clay_ext.hpp>

#include <string>

namespace clay::curves {

bool RegisterCurveCategoryAndTool(const clay::ext::HostContext& host,
                                  clay::ext::ToolsRegistry& tools,
                                  std::string& outError);

} // namespace clay::curves
