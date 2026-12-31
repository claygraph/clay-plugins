#include "LimbIK.h"

#include "TwoBoneIK.h"

#include <algorithm>
#include <cmath>

namespace clay::ext::behavior_library::LimbIK {
namespace {

constexpr uint32_t kTwoBoneJointCount = 3;
constexpr uint32_t kMaxIterations = 32;
constexpr float kMaxStepRadians = 0.25f;
constexpr float kMinSeedAngleRadians = 0.015f;
constexpr float kMaxSeedAngleRadians = 0.20f;
constexpr float kJacobianDampingScale = 0.05f;
constexpr float kStepErrorScale = 0.5f;
constexpr float kLengthToleranceScale = 1.0e-5f;
constexpr float kLengthToleranceFloor = 1.0e-4f;
constexpr float kAimAntiParallelDot = -0.9995f;

bool HasValidTransforms(const Transform* transforms, uint32_t count) {
    if (!transforms && count > 0)
        return false;
    for (uint32_t i = 0; i < count; ++i) {
        if (!IsFinite(transforms[i]))
            return false;
    }
    return true;
}

bool HasValidBendAxes(const Vec3* axes, uint32_t count) {
    if (!axes && count > 2)
        return false;
    for (uint32_t i = 1; i + 1 < count; ++i) {
        if (!IsFinite(axes[i]) ||
            axes[i].lengthSq() <= kMathEpsilon * kMathEpsilon) {
            return false;
        }
    }
    return true;
}

bool HasValidRestLengths(const float* lengths, uint32_t jointCount) {
    if (!lengths || jointCount < 2)
        return false;
    for (uint32_t i = 0; i + 1 < jointCount; ++i) {
        if (!std::isfinite(lengths[i]) || lengths[i] <= kMathEpsilon)
            return false;
    }
    return true;
}

float SignedBendSide(Vec3 parentVector, Vec3 childVector, Vec3 bendAxis) {
    return bendAxis.dot(parentVector.cross(childVector));
}

float SignedBendSideAfterRotation(Vec3 parentVector,
                                  Vec3 childVector,
                                  Vec3 bendAxis,
                                  float angle) {
    const Quat rotation = Quat::fromAxisAngle(bendAxis, angle).normalized();
    return SignedBendSide(parentVector,
                          Rotate(rotation, childVector),
                          bendAxis);
}

float RestMaxReach(const float* lengths, uint32_t jointCount) {
    float reach = 0.0f;
    for (uint32_t i = 0; i + 1 < jointCount; ++i)
        reach += std::max(lengths[i], 0.0f);
    return reach;
}

void CopyLocalsWithStretch(const Transform* source,
                           Transform* output,
                           uint32_t count,
                           float stretchFactor) {
    for (uint32_t i = 0; i < count; ++i) {
        output[i] = source[i];
        if (i > 0)
            output[i].position *= stretchFactor;
    }
}

void BuildObjectTransforms(const Transform& rootParentObject,
                           const Transform* localTransforms,
                           Transform* objectTransforms,
                           uint32_t count) {
    if (count == 0)
        return;

    objectTransforms[0] =
        CombineTransforms(rootParentObject, localTransforms[0]);
    for (uint32_t i = 1; i < count; ++i) {
        objectTransforms[i] =
            CombineTransforms(objectTransforms[i - 1], localTransforms[i]);
    }
}

struct ReachRange {
    float minReach = 0.0f;
    float maxReach = 0.0f;
};

ReachRange ComputeReachRange(const Transform* objectTransforms,
                             uint32_t jointCount) {
    float totalLength = 0.0f;
    float longestLength = 0.0f;
    for (uint32_t i = 1; i < jointCount; ++i) {
        const float length =
            (objectTransforms[i].position -
             objectTransforms[i - 1].position)
                .length();
        totalLength += length;
        longestLength = std::max(longestLength, length);
    }

    ReachRange range;
    range.maxReach = totalLength;
    range.minReach =
        std::max(0.0f, longestLength - (totalLength - longestLength));
    return range;
}

float SoftenedDistance(float distance, float maxReach, float softDistance) {
    if (softDistance <= kMathEpsilon)
        return std::min(distance, maxReach);

    const float softStart = std::max(kMathEpsilon, maxReach - softDistance);
    if (distance <= softStart)
        return distance;

    const float x = distance - softStart;
    const float softened =
        softStart + softDistance * (1.0f - std::exp(-x / softDistance));
    return std::min(softened, maxReach - kMathEpsilon);
}

float ClampedSolveDistance(float distance,
                           float minReach,
                           float maxReach,
                           float softDistance) {
    if (maxReach <= kMathEpsilon)
        return 0.0f;

    if (softDistance <= kMathEpsilon)
        return std::clamp(distance, minReach, maxReach);

    const float maxSolvedReach = std::max(minReach, maxReach - kMathEpsilon);
    return std::clamp(SoftenedDistance(distance, maxReach, softDistance),
                      minReach,
                      maxSolvedReach);
}

Vec3 StablePerpendicularAxis(Vec3 from, Vec3 fallbackAxis) {
    from = NormalizeOr(from, {});
    if (from.lengthSq() <= kMathEpsilon * kMathEpsilon)
        return {};

    Vec3 axis = ProjectOnPlane(fallbackAxis, from);
    float axisLengthSq = axis.lengthSq();
    if (axisLengthSq > kMathEpsilon * kMathEpsilon)
        return axis / std::sqrt(axisLengthSq);

    const Vec3 candidates[] = {
        {1.0f, 0.0f, 0.0f},
        {0.0f, 1.0f, 0.0f},
        {0.0f, 0.0f, 1.0f}
    };
    for (Vec3 candidate : candidates) {
        axis = ProjectOnPlane(candidate, from);
        axisLengthSq = axis.lengthSq();
        if (axisLengthSq > kMathEpsilon * kMathEpsilon)
            return axis / std::sqrt(axisLengthSq);
    }
    return {};
}

Quat StableAimRotation(Vec3 from, Vec3 to, Vec3 fallbackAxis) {
    const float fromLength = from.length();
    const float toLength = to.length();
    if (fromLength <= kMathEpsilon || toLength <= kMathEpsilon)
        return Quat::identity();

    from /= fromLength;
    to /= toLength;
    const float dot = std::clamp(from.dot(to), -1.0f, 1.0f);
    if (dot > 0.999999f)
        return Quat::identity();
    if (dot < kAimAntiParallelDot) {
        const Vec3 axis = StablePerpendicularAxis(from, fallbackAxis);
        const Quat halfTurn =
            Quat::fromAxisAngle(axis, kMathPi).normalized();
        const Quat correction = FromToRotation(Rotate(halfTurn, from), to);
        return (correction * halfTurn).normalized();
    }

    return FromToRotation(from, to);
}

Vec3 AimFallbackAxis(const Transform* objectTransforms,
                     const Vec3* bendAxesLocal,
                     uint32_t jointCount,
                     Vec3 limbVector) {
    for (uint32_t i = 1; i + 1 < jointCount; ++i) {
        const Vec3 axis = Rotate(objectTransforms[i].rotation, bendAxesLocal[i]);
        if (axis.lengthSq() > kMathEpsilon * kMathEpsilon)
            return axis;
    }
    return StablePerpendicularAxis(limbVector, {0.0f, 1.0f, 0.0f});
}

void ApplyLocalBend(Transform* localTransforms,
                    uint32_t jointIndex,
                    Vec3 bendAxisLocal,
                    float angle) {
    const Quat delta =
        Quat::fromAxisAngle(bendAxisLocal, angle).normalized();
    localTransforms[jointIndex].rotation =
        (localTransforms[jointIndex].rotation * delta).normalized();
}

bool ApplySingularPrebend(const Input& input,
                          float lengthError,
                          float maxReach,
                          float seedSign) {
    if (input.jointCount <= 3 ||
        lengthError <= kLengthToleranceFloor ||
        maxReach <= kMathEpsilon) {
        return false;
    }

    const float normalizedError = Clamp01(lengthError / maxReach);
    const float seedAngle =
        std::clamp(std::sqrt(normalizedError) * 0.35f,
                   kMinSeedAngleRadians,
                   kMaxSeedAngleRadians);
    const float denominator = static_cast<float>(input.jointCount - 1);
    bool applied = false;
    for (uint32_t i = 1; i + 1 < input.jointCount; ++i) {
        const float t = static_cast<float>(i) / denominator;
        const float weight = std::sin(kMathPi * t);
        if (weight <= kMathEpsilon)
            continue;
        ApplyLocalBend(input.outputLocalTransforms,
                       i,
                       input.bendAxesLocal[i],
                       seedAngle * seedSign * weight);
        applied = true;
    }
    return applied;
}

float MaxStepForLengthError(float lengthError, float maxReach) {
    if (maxReach <= kMathEpsilon)
        return kMaxStepRadians;

    const float normalizedError = Clamp01(std::abs(lengthError) / maxReach);
    return std::min(kMaxStepRadians,
                    std::sqrt(normalizedError) * kStepErrorScale);
}

float SingularSeedSign(const Input& input) {
    for (uint32_t i = 1; i + 1 < input.jointCount; ++i) {
        const Vec3 bendAxisObject =
            NormalizeOr(Rotate(input.scratchObjectTransforms[i].rotation,
                               input.bendAxesLocal[i]),
                        {});
        if (bendAxisObject.lengthSq() <= kMathEpsilon * kMathEpsilon)
            continue;

        const Vec3 parentVector =
            input.scratchObjectTransforms[i].position -
            input.scratchObjectTransforms[i - 1].position;
        const Vec3 childVector =
            input.scratchObjectTransforms[i + 1].position -
            input.scratchObjectTransforms[i].position;
        if (parentVector.lengthSq() <= kMathEpsilon * kMathEpsilon ||
            childVector.lengthSq() <= kMathEpsilon * kMathEpsilon) {
            continue;
        }

        const float positiveSide =
            SignedBendSideAfterRotation(parentVector,
                                        childVector,
                                        bendAxisObject,
                                        kMinSeedAngleRadians);
        const float negativeSide =
            SignedBendSideAfterRotation(parentVector,
                                        childVector,
                                        bendAxisObject,
                                        -kMinSeedAngleRadians);
        if (positiveSide > kMathEpsilon ||
            positiveSide >= negativeSide) {
            return 1.0f;
        }
        return -1.0f;
    }
    return 1.0f;
}

bool SolveLengthWithBendAxes(const Input& input,
                             float targetSolvedDistance,
                             float maxReach,
                             Output& output) {
    const float tolerance =
        std::max(kLengthToleranceFloor, maxReach * kLengthToleranceScale);
    const float damping =
        std::max(kLengthToleranceFloor, maxReach * kJacobianDampingScale);
    const float singularThreshold =
        std::max(kMathEpsilon, maxReach * maxReach * 1.0e-10f);
    bool seeded = false;

    for (uint32_t iteration = 0; iteration < kMaxIterations; ++iteration) {
        BuildObjectTransforms(input.rootParentObject,
                              input.outputLocalTransforms,
                              input.scratchObjectTransforms,
                              input.jointCount);

        const Vec3 rootPosition = input.scratchObjectTransforms[0].position;
        const Vec3 endPosition =
            input.scratchObjectTransforms[input.jointCount - 1].position;
        const Vec3 limbVector = endPosition - rootPosition;
        const float currentLength = limbVector.length();
        if (currentLength <= kMathEpsilon)
            return false;

        const float error = currentLength - targetSolvedDistance;
        const Vec3 limbDirection = limbVector / currentLength;
        output.solvedLength = currentLength;
        output.iterationCount = iteration;
        if (std::abs(error) <= tolerance)
            return true;

        float jacobianLengthSq = 0.0f;
        for (uint32_t i = 1; i + 1 < input.jointCount; ++i) {
            const Vec3 axisObject =
                NormalizeOr(Rotate(input.scratchObjectTransforms[i].rotation,
                                   input.bendAxesLocal[i]),
                            {});
            if (axisObject.lengthSq() <= kMathEpsilon * kMathEpsilon)
                continue;

            const Vec3 radius =
                endPosition - input.scratchObjectTransforms[i].position;
            const Vec3 derivative = axisObject.cross(radius);
            const float lengthDerivative =
                limbDirection.dot(derivative);
            jacobianLengthSq += lengthDerivative * lengthDerivative;
        }

        if (jacobianLengthSq <= singularThreshold) {
            if (!seeded &&
                ApplySingularPrebend(input,
                                     std::abs(error),
                                     maxReach,
                                     SingularSeedSign(input))) {
                seeded = true;
                continue;
            }
            break;
        }

        const float denominator =
            jacobianLengthSq + damping * damping;
        const float maxStep = MaxStepForLengthError(error, maxReach);
        for (uint32_t i = 1; i + 1 < input.jointCount; ++i) {
            const Vec3 axisObject =
                NormalizeOr(Rotate(input.scratchObjectTransforms[i].rotation,
                                   input.bendAxesLocal[i]),
                            {});
            if (axisObject.lengthSq() <= kMathEpsilon * kMathEpsilon)
                continue;

            const Vec3 radius =
                endPosition - input.scratchObjectTransforms[i].position;
            const Vec3 derivative = axisObject.cross(radius);
            const float lengthDerivative =
                limbDirection.dot(derivative);
            const float delta =
                std::clamp(-error * lengthDerivative / denominator,
                           -maxStep,
                           maxStep);
            if (std::abs(delta) > kMathEpsilon) {
                ApplyLocalBend(input.outputLocalTransforms,
                               i,
                               input.bendAxesLocal[i],
                               delta);
            }
        }
    }

    BuildObjectTransforms(input.rootParentObject,
                          input.outputLocalTransforms,
                          input.scratchObjectTransforms,
                          input.jointCount);
    output.solvedLength =
        (input.scratchObjectTransforms[input.jointCount - 1].position -
         input.scratchObjectTransforms[0].position)
            .length();
    return std::isfinite(output.solvedLength);
}

bool AimRootAndEndToTarget(const Input& input, Vec3 targetDirection) {
    BuildObjectTransforms(input.rootParentObject,
                          input.outputLocalTransforms,
                          input.scratchObjectTransforms,
                          input.jointCount);

    const Vec3 limbVector =
        input.scratchObjectTransforms[input.jointCount - 1].position -
        input.scratchObjectTransforms[0].position;
    if (limbVector.lengthSq() <= kMathEpsilon * kMathEpsilon)
        return false;

    const Vec3 fallbackAxis =
        AimFallbackAxis(input.scratchObjectTransforms,
                        input.bendAxesLocal,
                        input.jointCount,
                        limbVector);
    const Quat aimDelta =
        StableAimRotation(limbVector, targetDirection, fallbackAxis);

    Transform rootObject = input.scratchObjectTransforms[0];
    rootObject.rotation = (aimDelta * rootObject.rotation).normalized();
    input.outputLocalTransforms[0].rotation =
        ToLocalTransform(input.rootParentObject, rootObject).rotation;

    BuildObjectTransforms(input.rootParentObject,
                          input.outputLocalTransforms,
                          input.scratchObjectTransforms,
                          input.jointCount);
    input.outputLocalTransforms[input.jointCount - 1].rotation =
        ToLocalTransform(
            input.scratchObjectTransforms[input.jointCount - 2],
            input.endTargetObject)
            .rotation;
    return true;
}

} // namespace

bool Solve(const Input& input, Output& output) {
    output = {};
    if (!IsFinite(input.rootParentObject) ||
        !IsFinite(input.endTargetObject) ||
        !std::isfinite(input.softIk) ||
        !std::isfinite(input.stretch) ||
        input.jointCount < 2 ||
        !input.fkLocalTransforms ||
        !input.outputLocalTransforms ||
        !input.scratchObjectTransforms ||
        !HasValidTransforms(input.fkLocalTransforms, input.jointCount) ||
        !HasValidBendAxes(input.bendAxesLocal, input.jointCount) ||
        !HasValidRestLengths(input.restSegmentLengths, input.jointCount)) {
        return false;
    }

    const Transform fkRootObject =
        CombineTransforms(input.rootParentObject, input.fkLocalTransforms[0]);
    const Vec3 rootToTarget =
        input.endTargetObject.position - fkRootObject.position;
    const float targetDistance = rootToTarget.length();
    if (targetDistance <= kMathEpsilon)
        return false;

    const float restMaxReach =
        RestMaxReach(input.restSegmentLengths, input.jointCount);
    if (restMaxReach <= kMathEpsilon)
        return false;

    if (input.jointCount == kTwoBoneJointCount) {
        clay::ext::behavior_library::TwoBoneIK::Input twoBoneInput;
        twoBoneInput.baseParentObject = input.rootParentObject;
        twoBoneInput.baseFkLocal = input.fkLocalTransforms[0];
        twoBoneInput.hingeFkLocal = input.fkLocalTransforms[1];
        twoBoneInput.tipFkLocal = input.fkLocalTransforms[2];
        twoBoneInput.tipTargetObject = input.endTargetObject;
        twoBoneInput.hingeAxisLocal = input.bendAxesLocal[1];
        twoBoneInput.softIk = input.softIk;
        twoBoneInput.stretch = input.stretch;
        twoBoneInput.upperLength = input.restSegmentLengths[0];
        twoBoneInput.lowerLength = input.restSegmentLengths[1];

        clay::ext::behavior_library::TwoBoneIK::Output twoBoneOutput;
        if (!clay::ext::behavior_library::TwoBoneIK::Solve(twoBoneInput, twoBoneOutput))
            return false;

        input.outputLocalTransforms[0] = twoBoneOutput.baseLocal;
        input.outputLocalTransforms[1] = twoBoneOutput.hingeLocal;
        input.outputLocalTransforms[2] = twoBoneOutput.tipLocal;
        BuildObjectTransforms(input.rootParentObject,
                              input.outputLocalTransforms,
                              input.scratchObjectTransforms,
                              input.jointCount);
        output.jointCount = input.jointCount;
        output.solvedLength =
            (input.scratchObjectTransforms[2].position -
             input.scratchObjectTransforms[0].position)
                .length();
        output.iterationCount = 0;
        return std::isfinite(output.solvedLength);
    }

    const float stretch = Clamp01(input.stretch);
    float stretchFactor = 1.0f;
    if (stretch > kMathEpsilon && targetDistance > restMaxReach) {
        const float fullStretchFactor = targetDistance / restMaxReach;
        stretchFactor = 1.0f + (fullStretchFactor - 1.0f) * stretch;
    }
    CopyLocalsWithStretch(input.fkLocalTransforms,
                          input.outputLocalTransforms,
                          input.jointCount,
                          stretchFactor);
    BuildObjectTransforms(input.rootParentObject,
                          input.outputLocalTransforms,
                          input.scratchObjectTransforms,
                          input.jointCount);

    const ReachRange reachRange =
        ComputeReachRange(input.scratchObjectTransforms, input.jointCount);
    if (reachRange.maxReach <= kMathEpsilon)
        return false;

    const float softDistance =
        Clamp01(input.softIk) * restMaxReach * (1.0f - stretch);
    const float targetSolvedDistance =
        ClampedSolveDistance(targetDistance,
                             reachRange.minReach,
                             reachRange.maxReach,
                             softDistance);
    const Vec3 targetDirection = rootToTarget / targetDistance;
    if (!SolveLengthWithBendAxes(input,
                                 targetSolvedDistance,
                                 reachRange.maxReach,
                                 output)) {
        return false;
    }
    if (!AimRootAndEndToTarget(input, targetDirection)) {
        return false;
    }

    if (!HasValidTransforms(input.outputLocalTransforms, input.jointCount))
        return false;

    output.jointCount = input.jointCount;
    BuildObjectTransforms(input.rootParentObject,
                          input.outputLocalTransforms,
                          input.scratchObjectTransforms,
                          input.jointCount);
    output.solvedLength =
        (input.scratchObjectTransforms[input.jointCount - 1].position -
         input.scratchObjectTransforms[0].position)
            .length();
    return std::isfinite(output.solvedLength);
}

} // namespace clay::ext::behavior_library::LimbIK
