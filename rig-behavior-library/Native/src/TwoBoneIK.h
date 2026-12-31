/// @file TwoBoneIK.h
#pragma once

#include "BehaviorMath.h"

#include <cstdint>

namespace clay::ext::behavior_library::TwoBoneIK {

inline constexpr const char* kSolveFunctionId =
    "clay.behavior_library.two_bone_ik.solve";
inline constexpr uint32_t kSolveAbiVersion = 2u;

struct Input {
    Transform baseParentObject;
    Transform baseFkLocal;
    Transform hingeFkLocal;
    Transform tipFkLocal;
    Transform tipTargetObject;
    Vec3 hingeAxisLocal{0.0f, 0.0f, 1.0f};
    float softIk = 0.0f;
    float stretch = 0.0f;
    float upperLength = 0.0f;
    float lowerLength = 0.0f;
};

struct Output {
    Transform baseLocal;
    Transform hingeLocal;
    Transform tipLocal;
};

bool Solve(const Input& input, Output& output);

} // namespace clay::ext::behavior_library::TwoBoneIK
