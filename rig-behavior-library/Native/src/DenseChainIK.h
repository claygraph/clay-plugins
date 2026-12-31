/// @file DenseChainIK.h
#pragma once

#include "BehaviorMath.h"

#include <cstdint>

namespace clay::ext::behavior_library::DenseChainIK {

inline constexpr const char* kSolveFunctionId =
    "clay.behavior_library.dense_chain_ik.solve";
inline constexpr uint32_t kSolveAbiVersion = 1u;

struct Input {
    Transform rootParentObject;
    Transform endTargetObject;
    const Transform* fkLocalTransforms = nullptr;
    const Vec3* preferredBendAxesLocal = nullptr;
    const float* restSegmentLengths = nullptr;
    Transform* outputLocalTransforms = nullptr;
    Transform* scratchObjectTransforms = nullptr;
    Vec3* scratchAngularLambdas = nullptr;
    uint32_t jointCount = 0;
    float softIk = 0.0f;
    float stretch = 0.0f;
    float bendStiffness = 0.25f;
    uint32_t iterationCount = 24;
    uint32_t reserved = 0;
};

struct Output {
    uint32_t jointCount = 0;
    float solvedLength = 0.0f;
    uint32_t iterationCount = 0;
    float maxConstraintError = 0.0f;
};

bool Solve(const Input& input, Output& output);

} // namespace clay::ext::behavior_library::DenseChainIK
