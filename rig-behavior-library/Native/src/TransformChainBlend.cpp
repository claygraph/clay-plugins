#include "TransformChainBlend.h"

#include <cmath>

namespace clay::ext::behavior_library::TransformChainBlend {
namespace {

bool HasValidTransforms(const Transform* transforms, uint32_t count) {
    if (!transforms && count > 0)
        return false;
    for (uint32_t i = 0; i < count; ++i) {
        if (!IsFinite(transforms[i]))
            return false;
    }
    return true;
}

} // namespace

bool Solve(const Input& input, Output& output) {
    output = {};
    if (input.transformCount == 0) {
        return true;
    }
    if (!std::isfinite(input.weight) ||
        !input.sourceTransforms ||
        !input.targetTransforms ||
        !input.outputTransforms ||
        !HasValidTransforms(input.sourceTransforms, input.transformCount) ||
        !HasValidTransforms(input.targetTransforms, input.transformCount)) {
        return false;
    }

    const float weight = Clamp01(input.weight);
    for (uint32_t i = 0; i < input.transformCount; ++i) {
        input.outputTransforms[i] =
            BlendTransforms(input.sourceTransforms[i], input.targetTransforms[i], weight);
    }

    if (!HasValidTransforms(input.outputTransforms, input.transformCount))
        return false;

    output.transformCount = input.transformCount;
    return true;
}

} // namespace clay::ext::behavior_library::TransformChainBlend
