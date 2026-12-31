#pragma once

#include <clay_ext/clay_ext.hpp>

#include <string>

namespace clay::mesh_modeling {

bool RegisterM2ToolsAndModals(const clay::ext::HostContext& host, std::string& outError);
void UnregisterM2ToolsAndModals();

} // namespace clay::mesh_modeling
