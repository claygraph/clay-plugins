/// @file SplineIK.h
#pragma once

#include "BehaviorMath.h"

#include <cstdint>

namespace clay::ext::behavior_library::SplineIK {

inline constexpr const char* kSolveFunctionId =
    "clay.behavior_library.spline_ik.solve";
inline constexpr uint32_t kSolveAbiVersion = 1u;

inline constexpr const char* kSolveInverseFunctionId =
    "clay.behavior_library.spline_ik.solve_inverse";
inline constexpr uint32_t kSolveInverseAbiVersion = 1u;

struct Input {
    Transform rootParentObject;
    const Transform* restObjectTransforms = nullptr;
    const Transform* restLocalTransforms = nullptr;
    const float* jointParameters = nullptr;
    const Transform* controlObjectTransforms = nullptr;
    const Transform* bindControlObjectTransforms = nullptr;
    const Vec3* controlEulerRotations = nullptr;
    const Vec3* bindControlEulerRotations = nullptr;
    const float* controlParameters = nullptr;
    Transform* outputLocalTransforms = nullptr;
    Transform* scratchObjectTransforms = nullptr;
    float* arcSampleParameters = nullptr;
    float* bindArcLengths = nullptr;
    float* currentArcLengths = nullptr;
    uint32_t jointCount = 0;
    uint32_t controlCount = 0;
    uint32_t arcSampleCapacity = 0;
    float stretch = 0.0f;
    uint32_t reserved = 0;
};

struct Output {
    uint32_t jointCount = 0;
    float solvedLength = 0.0f;
};

inline constexpr uint32_t kInverseFlagHierarchicalRotateOnly = 1u << 0;

struct InverseInput {
    const Transform* restObjectTransforms = nullptr;
    const float* jointParameters = nullptr;
    const Transform* posedObjectTransforms = nullptr;
    const Transform* bindControlObjectTransforms = nullptr;
    const float* controlParameters = nullptr;
    Transform* outputControlObjectTransforms = nullptr;
    uint32_t jointCount = 0;
    uint32_t controlCount = 0;
    float stretch = 0.0f;
    uint32_t flags = 0;
};

struct InverseOutput {
    uint32_t controlCount = 0;
    float maxJointError = 0.0f;
};

bool Solve(const Input& input, Output& output);
bool SolveInverse(const InverseInput& input, InverseOutput& output);

} // namespace clay::ext::behavior_library::SplineIK
