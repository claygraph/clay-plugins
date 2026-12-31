#pragma once

#include "RetopoHostContext.h"

#include <string>

namespace clay::retopo {

bool RegisterRetopoDefinitionCommands(const clay::ext::HostContext& host,
                                      clay::ext::CommandRegistry& registry,
                                      std::string& error);

} // namespace clay::retopo
