#pragma once

#include <clay_ext/clay_ext.hpp>

#include <string>

namespace clay::primitives {

bool RegisterPrimitiveCreationActions(const clay::ext::HostContext& host,
                                      clay::ext::UiRegistry& uiRegistry,
                                      std::string& outError);

} // namespace clay::primitives
