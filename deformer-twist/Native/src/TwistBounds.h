#pragma once

#include <clay_ext/clay_ext.hpp>

#include <memory>

namespace clay_twist {

std::unique_ptr<clay::ext::BoundsEvaluator> CompileTwistBounds(
    const clay::ext::BoundsCompileHelper& helper);

} // namespace clay_twist
