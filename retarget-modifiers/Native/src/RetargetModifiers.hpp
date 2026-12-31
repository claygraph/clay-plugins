/**
 * @file RetargetModifiers.hpp
 * @brief Internal registration entrypoints for all 6 built-in plan-stage
 *        retarget modifiers in clay.retarget.modifiers.
 */
#pragma once

#include <clay_ext/clay_ext.hpp>

#include <string>

namespace clay::ext::retarget_modifiers {

bool RegisterFkRotationModifier(clay::ext::RetargetRegistry& registry,
                                const clay::ext::HostContext& host,
                                std::string& error);
bool RegisterFkChainModifier(clay::ext::RetargetRegistry& registry,
                             const clay::ext::HostContext& host,
                             std::string& error);
bool RegisterIkChainModifier(clay::ext::RetargetRegistry& registry,
                             const clay::ext::HostContext& host,
                             std::string& error);
bool RegisterPelvisModifier(clay::ext::RetargetRegistry& registry,
                            const clay::ext::HostContext& host,
                            std::string& error);
bool RegisterPelvisOffsetIkModifier(clay::ext::RetargetRegistry& registry,
                                    const clay::ext::HostContext& host,
                                    std::string& error);
bool RegisterPlantIkModifier(clay::ext::RetargetRegistry& registry,
                             const clay::ext::HostContext& host,
                             std::string& error);

} // namespace clay::ext::retarget_modifiers
