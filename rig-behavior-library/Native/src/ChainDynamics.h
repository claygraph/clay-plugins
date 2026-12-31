/// @file ChainDynamics.h
#pragma once

#include "BehaviorMath.h"

#include <cstdint>

namespace clay::ext::behavior_library::ChainDynamics {

inline constexpr const char* kSolveFunctionId =
    "clay.behavior_library.chain_dynamics.solve";
inline constexpr uint32_t kSolveAbiVersion = 5u;

struct Input {
    const Transform* targetObjectTransforms = nullptr;
    const int32_t* parentIndices = nullptr;
    const Transform* restLocalTransforms = nullptr;
    const float* bendStrengthWeights = nullptr;
    const float* attractionWeights = nullptr;
    const float* pinWeights = nullptr;
    Transform* previousObjectTransforms = nullptr;
    Transform* currentObjectTransforms = nullptr;
    Transform* renderObjectTransforms = nullptr;
    Vec3* linearVelocities = nullptr;
    Vec3* angularVelocities = nullptr;
    float* accumulatedDeltaTime = nullptr;
    Transform* outputObjectTransforms = nullptr;
    uint32_t jointCount = 0;
    float deltaTime = 1.0f / 60.0f;
    float bendStrength = 0.65f;
    float damping = 0.1f;
    float inertia = 1.0f;
    Vec3 gravity{0.0f, -9.81f, 0.0f};
    Vec3 wind{0.0f, 0.0f, 0.0f};
    float attraction = 0.5f;
    uint32_t iterationCount = 5;
    uint32_t reset = 0;
};

struct Output {
    uint32_t jointCount = 0;
    uint32_t iterationCount = 0;
    float maxConstraintError = 0.0f;
    uint32_t reserved = 0;
};

bool Solve(const Input& input, Output& output);

} // namespace clay::ext::behavior_library::ChainDynamics
