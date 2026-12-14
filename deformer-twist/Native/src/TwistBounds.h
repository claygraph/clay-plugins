#pragma once

#include <clay_ext/deformer.hpp>

#include <memory>

namespace clay_twist {

std::unique_ptr<clay::ext::BoundsEvaluator> CompileTwistBounds(
    const clay::ext::BoundsCompileHelper& helper);

} // namespace clay_twist
