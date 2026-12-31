/// @file TransformChainBlend.h
#pragma once

#include "BehaviorMath.h"

#include <cstdint>

namespace clay::ext::behavior_library::TransformChainBlend {

inline constexpr const char* kSolveFunctionId =
    "clay.behavior_library.transform_chain_blend.solve";
inline constexpr uint32_t kSolveAbiVersion = 1u;

struct Input {
    const Transform* sourceTransforms = nullptr;
    const Transform* targetTransforms = nullptr;
    Transform* outputTransforms = nullptr;
    uint32_t transformCount = 0;
    float weight = 0.0f;
    uint32_t reserved = 0;
};

struct Output {
    uint32_t transformCount = 0;
    uint32_t reserved = 0;
};

bool Solve(const Input& input, Output& output);

} // namespace clay::ext::behavior_library::TransformChainBlend
