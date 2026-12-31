#pragma once

#include <clay_ext/clay_ext.hpp>

#include <string>

namespace clay::retopo {

bool RegisterRetopoModals(const clay::ext::HostContext& host,
                          clay::ext::UiRegistry& uiRegistry,
                          std::string& outError);

} // namespace clay::retopo
