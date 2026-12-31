#pragma once

#include <clay_ext/clay_ext.hpp>

#include <string>

namespace clay::transfer {

bool RegisterTransferInspector(
    const clay::ext::HostContext& host,
    clay::ext::UiRegistry& uiRegistry,
    std::string& outError);

} // namespace clay::transfer
