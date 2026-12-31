#pragma once

#include <clay_ext/clay_ext.hpp>

#include <string>

namespace clay::mesh_modeling {

bool RegisterModelingActions(const clay::ext::HostContext& host,
                             clay::ext::UiRegistry& ui,
                             std::string& outError);

} // namespace clay::mesh_modeling
