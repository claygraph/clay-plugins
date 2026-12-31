#pragma once

#include <clay_ext/clay_ext.hpp>

#include <string>

namespace clay::surface_modeling {

bool RegisterSurfaceModelingActions(const clay::ext::HostContext& host,
                                    clay::ext::UiRegistry& ui,
                                    std::string& error);

} // namespace clay::surface_modeling
