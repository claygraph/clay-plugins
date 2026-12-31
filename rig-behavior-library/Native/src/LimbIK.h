/// @file LimbIK.h
#pragma once

#include "BehaviorMath.h"

#include <cstdint>

namespace clay::ext::behavior_library::LimbIK {

inline constexpr const char* kSolveFunctionId =
    "clay.behavior_library.limb_ik.solve";
inline constexpr uint32_t kSolveAbiVersion = 1u;

struct Input {
    Transform rootParentObject;
    Transform endTargetObject;
    const Transform* fkLocalTransforms = nullptr;
    const Vec3* bendAxesLocal = nullptr;
    const float* restSegmentLengths = nullptr;
    Transform* outputLocalTransforms = nullptr;
    Transform* scratchObjectTransforms = nullptr;
    uint32_t jointCount = 0;
    float softIk = 0.0f;
    float stretch = 0.0f;
    uint32_t reserved = 0;
};

struct Output {
    uint32_t jointCount = 0;
    float solvedLength = 0.0f;
    uint32_t iterationCount = 0;
    uint32_t reserved = 0;
};

bool Solve(const Input& input, Output& output);

} // namespace clay::ext::behavior_library::LimbIK
