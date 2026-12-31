#pragma once

#include <clay_ext/clay_ext.hpp>

#include <memory>

namespace clay_skin {

std::unique_ptr<clay::ext::BoundsEvaluator> CompileSkinBounds(
    const clay::ext::BoundsCompileHelper& ctx);

} // namespace clay_skin
