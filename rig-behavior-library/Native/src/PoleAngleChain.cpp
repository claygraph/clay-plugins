#include "PoleAngleChain.h"

#include <algorithm>
#include <cmath>

namespace clay::ext::behavior_library::PoleAngleChain {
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

constexpr float kPoleAxisParallelDot = 0.9999f;

float NormalizeAngle(float angle) {
    while (angle > kMathPi)
        angle -= kMathTwoPi;
    while (angle < -kMathPi)
        angle += kMathTwoPi;
    return angle;
}

Vec3 NormalizedPlaneDirection(Vec3 direction,
                              Vec3 limbAxis,
                              Vec3 fallback) {
    Vec3 projected = ProjectOnPlane(direction, limbAxis);
    float lengthSq = projected.lengthSq();
    if (lengthSq > kMathEpsilon * kMathEpsilon)
        return projected / std::sqrt(lengthSq);

    projected = ProjectOnPlane(fallback, limbAxis);
    lengthSq = projected.lengthSq();
    if (lengthSq > kMathEpsilon * kMathEpsilon)
        return projected / std::sqrt(lengthSq);

    const Vec3 candidates[] = {
        {0.0f, 1.0f, 0.0f},
        {1.0f, 0.0f, 0.0f},
        {0.0f, 0.0f, 1.0f}
    };
    for (Vec3 candidate : candidates) {
        projected = ProjectOnPlane(candidate, limbAxis);
        lengthSq = projected.lengthSq();
        if (lengthSq > kMathEpsilon * kMathEpsilon)
            return projected / std::sqrt(lengthSq);
    }
    return {};
}

Vec3 ProjectedPlaneDirection(Vec3 direction, Vec3 limbAxis) {
    Vec3 projected = ProjectOnPlane(direction, limbAxis);
    const float lengthSq = projected.lengthSq();
    if (lengthSq <= kMathEpsilon * kMathEpsilon)
        return {};
    return projected / std::sqrt(lengthSq);
}

Vec3 TransportPoleDirection(Vec3 fromAxis, Vec3 toAxis, Vec3 poleDirection) {
    fromAxis = NormalizeOr(fromAxis, {});
    toAxis = NormalizeOr(toAxis, {});
    poleDirection = ProjectedPlaneDirection(poleDirection, fromAxis);
    if (fromAxis.lengthSq() <= kMathEpsilon * kMathEpsilon ||
        toAxis.lengthSq() <= kMathEpsilon * kMathEpsilon ||
        poleDirection.lengthSq() <= kMathEpsilon * kMathEpsilon) {
        return {};
    }

    const float dot = std::clamp(fromAxis.dot(toAxis), -1.0f, 1.0f);
    if (std::abs(dot) > kPoleAxisParallelDot)
        return ProjectedPlaneDirection(poleDirection, toAxis);

    return NormalizedPlaneDirection(Rotate(FromToRotation(fromAxis, toAxis),
                                          poleDirection),
                                    toAxis,
                                    poleDirection);
}

Vec3 PoleFromBinormal(Vec3 binormal, Vec3 limbAxis, Vec3 fallback) {
    return NormalizedPlaneDirection(binormal.cross(limbAxis),
                                    limbAxis,
                                    fallback);
}

Vec3 BlendPoleDirections(Vec3 rootPole,
                         Vec3 endPole,
                         Vec3 limbAxis,
                         float endWeight) {
    endWeight = Clamp01(endWeight);
    if (endWeight <= kMathEpsilon)
        return rootPole;
    if (endWeight >= 1.0f - kMathEpsilon)
        return endPole;

    const float rootWeight = 1.0f - endWeight;
    Vec3 blended = rootPole * rootWeight + endPole * endWeight;
    const float lengthSq = blended.lengthSq();
    if (lengthSq > kMathEpsilon * kMathEpsilon)
        return NormalizedPlaneDirection(blended, limbAxis, rootPole);

    const float angle = SignedAngle(rootPole, endPole, limbAxis);
    return NormalizedPlaneDirection(
        Rotate(Quat::fromAxisAngle(limbAxis, angle * endWeight), rootPole),
        limbAxis,
        rootPole);
}

} // namespace

bool Solve(const Input& input, Output& output) {
    output = {};
    if (!IsFinite(input.rootParentObject) ||
        !IsFinite(input.bindLimbAxisParentLocal) ||
        !IsFinite(input.bindPoleAutoParentLocal) ||
        !IsFinite(input.bindLimbAxisRootLocal) ||
        !IsFinite(input.bindPoleRootLocal) ||
        !IsFinite(input.bindLimbAxisEndLocal) ||
        !IsFinite(input.bindPoleEndLocal) ||
        !IsFinite(input.bindBinormalEndLocal) ||
        !std::isfinite(input.endWeight) ||
        !std::isfinite(input.angleOffsetDegrees) ||
        input.chainCount < 2 ||
        !input.chainLocalTransforms ||
        !input.outputChainLocalTransforms ||
        !HasValidTransforms(input.chainLocalTransforms, input.chainCount) ||
        !HasValidTransforms(input.endChildLocalTransforms,
                            input.endChildCount) ||
        (input.endChildCount > 0 &&
         !input.outputEndChildLocalTransforms)) {
        return false;
    }

    Transform* objectTransforms = input.outputChainLocalTransforms;
    objectTransforms[0] =
        CombineTransforms(input.rootParentObject, input.chainLocalTransforms[0]);
    for (uint32_t i = 1; i < input.chainCount; ++i) {
        objectTransforms[i] =
            CombineTransforms(objectTransforms[i - 1], input.chainLocalTransforms[i]);
    }

    const Transform startObject = objectTransforms[0];
    const Transform oldEndObject = objectTransforms[input.chainCount - 1];
    const Vec3 limb = oldEndObject.position - startObject.position;
    const float limbLength = limb.length();
    if (limbLength <= kMathEpsilon)
        return false;
    const Vec3 limbAxis = limb / limbLength;

    const Vec3 bindLimbAxisObject =
        Rotate(input.rootParentObject.rotation,
               input.bindLimbAxisParentLocal);
    const Vec3 bindPoleAutoObject =
        Rotate(input.rootParentObject.rotation,
               input.bindPoleAutoParentLocal);
    Vec3 autoPoleObject =
        TransportPoleDirection(bindLimbAxisObject,
                               limbAxis,
                               bindPoleAutoObject);
    autoPoleObject = NormalizedPlaneDirection(autoPoleObject,
                                              limbAxis,
                                              bindPoleAutoObject);
    if (autoPoleObject.lengthSq() <= kMathEpsilon * kMathEpsilon)
        return false;

    const Vec3 rootLimbAxisObject =
        Rotate(startObject.rotation, input.bindLimbAxisRootLocal);
    const Vec3 rootPoleObject =
        Rotate(startObject.rotation, input.bindPoleRootLocal);
    Vec3 referencePoleObject =
        TransportPoleDirection(rootLimbAxisObject,
                               limbAxis,
                               rootPoleObject);
    referencePoleObject = NormalizedPlaneDirection(referencePoleObject,
                                                  limbAxis,
                                                  autoPoleObject);
    if (referencePoleObject.lengthSq() <= kMathEpsilon * kMathEpsilon)
        return false;

    const Vec3 endLimbRaw =
        Rotate(oldEndObject.rotation, input.bindLimbAxisEndLocal);
    const Vec3 endPoleRaw =
        Rotate(oldEndObject.rotation, input.bindPoleEndLocal);
    const Vec3 endBinormalRaw =
        Rotate(oldEndObject.rotation, input.bindBinormalEndLocal);

    Vec3 endPoleObject =
        TransportPoleDirection(endLimbRaw, limbAxis, endPoleRaw);
    const Vec3 endBinormalObject =
        TransportPoleDirection(endLimbRaw, limbAxis, endBinormalRaw);
    if (endPoleObject.lengthSq() <= kMathEpsilon * kMathEpsilon) {
        endPoleObject =
            PoleFromBinormal(endBinormalObject, limbAxis, autoPoleObject);
    }
    endPoleObject = NormalizedPlaneDirection(endPoleObject,
                                             limbAxis,
                                             autoPoleObject);

    const Vec3 desiredPoleObject =
        BlendPoleDirections(autoPoleObject,
                            endPoleObject,
                            limbAxis,
                            input.endWeight);

    const float angleOffset = DegreesToRadians(input.angleOffsetDegrees);
    const float appliedAngle =
        NormalizeAngle(SignedAngle(referencePoleObject,
                                   desiredPoleObject,
                                   limbAxis) +
                       angleOffset);
    const Quat twist =
        Quat::fromAxisAngle(limbAxis, appliedAngle).normalized();

    for (uint32_t i = 0; i < input.chainCount; ++i) {
        Transform& object = objectTransforms[i];
        object.position =
            startObject.position +
            Rotate(twist, object.position - startObject.position);
        object.rotation = (twist * object.rotation).normalized();
    }

    objectTransforms[input.chainCount - 1].position = oldEndObject.position;
    objectTransforms[input.chainCount - 1].rotation = oldEndObject.rotation;
    const Transform newEndObject = objectTransforms[input.chainCount - 1];

    if (input.endChildCount > 0) {
        for (uint32_t i = 0; i < input.endChildCount; ++i) {
            const Transform oldChildObject =
                CombineTransforms(oldEndObject, input.endChildLocalTransforms[i]);
            input.outputEndChildLocalTransforms[i] =
                ToLocalTransform(newEndObject, oldChildObject);
        }
    }

    for (uint32_t i = input.chainCount - 1; i > 0; --i) {
        objectTransforms[i] =
            ToLocalTransform(objectTransforms[i - 1], objectTransforms[i]);
    }
    objectTransforms[0] = ToLocalTransform(input.rootParentObject, objectTransforms[0]);

    if (!HasValidTransforms(objectTransforms, input.chainCount) ||
        !HasValidTransforms(input.outputEndChildLocalTransforms,
                            input.endChildCount)) {
        return false;
    }

    output.chainCount = input.chainCount;
    output.endChildCount = input.endChildCount;
    output.appliedAngle = appliedAngle;
    return true;
}

} // namespace clay::ext::behavior_library::PoleAngleChain
