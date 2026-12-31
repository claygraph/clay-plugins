/**
 * @file StopMotionModifier.h
 * @brief Stepped-hold Animation Mixer modifier ("ClayStopMotionModifier") over
 *        clay.anim_modifier (Host ABI 1.0).
 */
#pragma once

#include <clay_ext/clay_ext.hpp>

#include <string>

namespace clay::ext::anim_modifiers {

bool RegisterStopMotionModifier(const clay::ext::HostContext& host,
                                clay::ext::AnimModifierRegistry& registry,
                                std::string& error);

} // namespace clay::ext::anim_modifiers
