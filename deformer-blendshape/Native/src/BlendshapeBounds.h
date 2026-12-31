#pragma once

#include <clay_ext/clay_ext.hpp>

#include <memory>

namespace clay_blendshape {

std::unique_ptr<clay::ext::BoundsEvaluator> CompileBlendshapeBounds(
    const clay::ext::BoundsCompileHelper& ctx);

} // namespace clay_blendshape
