/// @file PoleAngleChain.h
#pragma once

#include "BehaviorMath.h"

#include <cstdint>

namespace clay::ext::behavior_library::PoleAngleChain {

inline constexpr const char* kSolveFunctionId =
    "clay.behavior_library.pole_angle_chain.solve";
inline constexpr uint32_t kSolveAbiVersion = 4u;

struct Input {
    Transform rootParentObject;
    const Transform* chainLocalTransforms = nullptr;
    Transform* outputChainLocalTransforms = nullptr;
    const Transform* endChildLocalTransforms = nullptr;
    Transform* outputEndChildLocalTransforms = nullptr;
    uint32_t chainCount = 0;
    uint32_t endChildCount = 0;
    Vec3 bindLimbAxisParentLocal{0.0f, 0.0f, 0.0f};
    Vec3 bindPoleAutoParentLocal{0.0f, 0.0f, 0.0f};
    Vec3 bindLimbAxisRootLocal{0.0f, 0.0f, 0.0f};
    Vec3 bindPoleRootLocal{0.0f, 0.0f, 0.0f};
    Vec3 bindLimbAxisEndLocal{0.0f, 0.0f, 0.0f};
    Vec3 bindPoleEndLocal{0.0f, 0.0f, 0.0f};
    Vec3 bindBinormalEndLocal{0.0f, 0.0f, 0.0f};
    float endWeight = 0.3f;
    float angleOffsetDegrees = 0.0f;
};

struct Output {
    uint32_t chainCount = 0;
    uint32_t endChildCount = 0;
    float appliedAngle = 0.0f;
    uint32_t reserved = 0;
};

bool Solve(const Input& input, Output& output);

} // namespace clay::ext::behavior_library::PoleAngleChain
