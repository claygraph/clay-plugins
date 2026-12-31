#pragma once

#include <clay_ext/clay_ext.hpp>

#include <string>

namespace clay::selection_tools {

void UpdateLastActiveViewportCamera(const ClayViewportCamera& camera) noexcept;
bool TryGetLastActiveViewportCamera(ClayViewportCamera& outCamera) noexcept;

bool RegisterAllSelectionCommands(const clay::ext::HostContext& host,
                                  clay::ext::CommandRegistry& registry,
                                  std::string& error);

} // namespace clay::selection_tools
