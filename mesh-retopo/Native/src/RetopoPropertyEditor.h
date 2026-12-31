#pragma once

#include <clay_ext/clay_ext.hpp>

#include <string>

namespace clay::retopo {

bool RegisterRetopoPropertyEditor(const clay::ext::HostContext& host,
                                  clay::ext::UiRegistry& uiRegistry,
                                  std::string& outError);

bool RegisterRetopoActions(const clay::ext::HostContext& host,
                           clay::ext::UiRegistry& uiRegistry,
                           std::string& outError);

} // namespace clay::retopo
