#include "ChainDynamics.h"

#include <algorithm>
#include <cmath>

namespace clay::ext::behavior_library::ChainDynamics {
namespace {

constexpr float kFixedSimulationDeltaTime = 1.0f / 120.0f;
constexpr float kMaxFrameDeltaTime = 1.0f / 15.0f;
constexpr uint32_t kMaxSubstepCount = 8u;
constexpr float kTimeEpsilon = 1.0e-6f;
constexpr float kConstraintEpsilon = 1.0e-6f;
constexpr float kMinInertia = 1.0e-4f;
constexpr float kMaxAngularCorrection = 0.75f;
constexpr float kMaxAttractionFollowRate = 24.0f;
constexpr float kMaxBendFollowRate = 48.0f;

bool HasValidTransforms(const Transform* transforms, uint32_t count) {
    if (!transforms && count > 0)
        return false;
    for (uint32_t i = 0; i < count; ++i) {
        if (!IsFinite(transforms[i]))
            return false;
    }
    return true;
}

bool HasValidVectors(const Vec3* values, uint32_t count) {
    if (!values && count > 0)
        return false;
    for (uint32_t i = 0; i < count; ++i) {
        if (!IsFinite(values[i]))
            return false;
    }
    return true;
}

bool HasValidWeights(const float* values, uint32_t count) {
    if (!values && count > 0)
        return false;
    for (uint32_t i = 0; i < count; ++i) {
        if (!std::isfinite(values[i]))
            return false;
    }
    return true;
}

bool HasValidTimeState(const float* accumulatedDeltaTime) {
    return accumulatedDeltaTime && std::isfinite(*accumulatedDeltaTime);
}

bool HasValidTopology(const int32_t* parents,
                      const Transform* restLocalTransforms,
                      uint32_t count) {
    if (!parents || !restLocalTransforms)
        return false;

    for (uint32_t i = 0; i < count; ++i) {
        const int32_t parent = parents[i];
        if (parent >= static_cast<int32_t>(i))
            return false;
        if (parent < -1)
            return false;
        if (!IsFinite(restLocalTransforms[i]))
            return false;
        if (parent >= 0 &&
            restLocalTransforms[i].position.lengthSq() <=
                kConstraintEpsilon * kConstraintEpsilon) {
            return false;
        }
    }
    return true;
}

float PositionSolveWeight(const Input& input, uint32_t index) {
    return 1.0f - Clamp01(input.pinWeights[index]);
}

float ControlToIterationStrength(float value,
                                 float maxFollowRate,
                                 uint32_t iterations) {
    const float normalized = Clamp01(value);
    if (normalized <= kConstraintEpsilon)
        return 0.0f;

    const float shaped = normalized * normalized;
    const float stepStrength =
        1.0f - std::exp(-shaped * maxFollowRate *
                        kFixedSimulationDeltaTime);
    const float iterationCount =
        static_cast<float>(std::max<uint32_t>(1u, iterations));
    return 1.0f - std::pow(1.0f - stepStrength, 1.0f / iterationCount);
}

Quat Negated(Quat value) {
    return {-value.x, -value.y, -value.z, -value.w};
}

Quat ShortestTarget(Quat current, Quat target) {
    current = current.normalized();
    target = target.normalized();
    if (current.dot(target) < 0.0f)
        target = Negated(target);
    return target;
}

Vec3 RotationVectorFromDelta(Quat delta) {
    delta = delta.normalized();
    if (delta.w < 0.0f)
        delta = Negated(delta);

    const Vec3 axisPart{delta.x, delta.y, delta.z};
    const float axisLength = axisPart.length();
    if (axisLength <= kConstraintEpsilon)
        return {};

    const float angle =
        2.0f * std::atan2(axisLength, std::clamp(delta.w, -1.0f, 1.0f));
    return axisPart * (angle / axisLength);
}

Vec3 RotationVectorBetween(Quat from, Quat to) {
    to = ShortestTarget(from, to);
    return RotationVectorFromDelta(to * from.normalized().conjugated());
}

void ApplyRotationVector(Transform& transform, Vec3 rotationVector) {
    float angle = rotationVector.length();
    if (angle <= kConstraintEpsilon)
        return;
    if (angle > kMaxAngularCorrection) {
        rotationVector *= kMaxAngularCorrection / angle;
        angle = kMaxAngularCorrection;
    }

    const Quat delta =
        Quat::fromAxisAngle(rotationVector / angle, angle).normalized();
    transform.rotation = (delta * transform.rotation).normalized();
}

Quat IntegrateRotation(Quat rotation, Vec3 angularVelocity, float deltaTime) {
    const float angularSpeed = angularVelocity.length();
    if (angularSpeed <= kConstraintEpsilon)
        return rotation.normalized();

    const float angle = angularSpeed * deltaTime;
    const Quat delta =
        Quat::fromAxisAngle(angularVelocity / angularSpeed, angle).normalized();
    return (delta * rotation).normalized();
}

Quat DesiredChildRotationFromTargetLocal(const Input& input,
                                         uint32_t parentIndex,
                                         uint32_t childIndex) {
    const Transform& parent = input.currentObjectTransforms[parentIndex];
    const Transform& targetParent = input.targetObjectTransforms[parentIndex];
    const Transform& targetChild = input.targetObjectTransforms[childIndex];
    const Quat targetLocalRotation =
        (targetParent.rotation.normalized().conjugated() *
         targetChild.rotation.normalized())
            .normalized();
    return (parent.rotation.normalized() * targetLocalRotation).normalized();
}

Vec3 AngularVelocityBetween(Quat previous, Quat current, float deltaTime) {
    if (deltaTime <= kTimeEpsilon)
        return {};
    return RotationVectorBetween(previous, current) / deltaTime;
}

Transform NormalizedTransform(Transform transform) {
    transform.rotation = transform.rotation.normalized();
    return transform;
}

void ResetState(const Input& input) {
    for (uint32_t i = 0; i < input.jointCount; ++i) {
        const Transform target = NormalizedTransform(input.targetObjectTransforms[i]);
        input.previousObjectTransforms[i] = target;
        input.currentObjectTransforms[i] = target;
        input.renderObjectTransforms[i] = target;
        input.outputObjectTransforms[i] = target;
        input.linearVelocities[i] = {};
        input.angularVelocities[i] = {};
    }
    *input.accumulatedDeltaTime = 0.0f;
}

void CopyCurrentToPrevious(const Input& input) {
    for (uint32_t i = 0; i < input.jointCount; ++i)
        input.previousObjectTransforms[i] = input.currentObjectTransforms[i];
}

void PinPositionsToTargets(const Input& input) {
    for (uint32_t i = 0; i < input.jointCount; ++i) {
        if (Clamp01(input.pinWeights[i]) <= kConstraintEpsilon)
            continue;
        input.currentObjectTransforms[i].position =
            input.targetObjectTransforms[i].position;
        input.linearVelocities[i] = {};
    }
}

void PredictBodies(const Input& input,
                   float deltaTime,
                   float inertia,
                   float damping) {
    const Vec3 acceleration = input.gravity + input.wind;
    const float velocityScale = std::max(0.0f, inertia) * (1.0f - damping);

    for (uint32_t i = 0; i < input.jointCount; ++i) {
        Transform& body = input.currentObjectTransforms[i];
        body.rotation = body.rotation.normalized();
        body.scale = input.targetObjectTransforms[i].scale;

        input.linearVelocities[i] =
            input.linearVelocities[i] * velocityScale + acceleration * deltaTime;
        input.angularVelocities[i] =
            input.angularVelocities[i] * velocityScale;

        const float positionWeight = PositionSolveWeight(input, i);
        if (positionWeight > kConstraintEpsilon)
            body.position += input.linearVelocities[i] * deltaTime *
                positionWeight;
        body.rotation =
            IntegrateRotation(body.rotation, input.angularVelocities[i], deltaTime);
    }
}

float SolveRigidLinkConstraint(const Input& input,
                               uint32_t childIndex,
                               float inverseInertia) {
    const int32_t parentValue = input.parentIndices[childIndex];
    if (parentValue < 0)
        return 0.0f;

    const uint32_t parentIndex = static_cast<uint32_t>(parentValue);
    Transform& parent = input.currentObjectTransforms[parentIndex];
    Transform& child = input.currentObjectTransforms[childIndex];

    const Vec3 parentLocalAnchor = input.restLocalTransforms[childIndex].position;
    const Vec3 parentAnchorOffset = Rotate(parent.rotation, parentLocalAnchor);
    const Vec3 parentAnchor = parent.position + parentAnchorOffset;
    const Vec3 constraint = child.position - parentAnchor;
    const float error = constraint.length();
    if (error <= kConstraintEpsilon)
        return error;

    const float parentPositionWeight = PositionSolveWeight(input, parentIndex);
    const float childPositionWeight = PositionSolveWeight(input, childIndex);
    const float parentAngularWeight =
        parentAnchorOffset.lengthSq() > kConstraintEpsilon * kConstraintEpsilon
            ? inverseInertia
            : 0.0f;
    const float weightSum =
        parentPositionWeight + childPositionWeight + parentAngularWeight;
    if (weightSum <= kConstraintEpsilon)
        return error;

    const Vec3 deltaLambda = -constraint / weightSum;

    child.position += deltaLambda * childPositionWeight;
    parent.position -= deltaLambda * parentPositionWeight;

    if (parentAngularWeight > 0.0f) {
        const float radiusLengthSq =
            std::max(parentAnchorOffset.lengthSq(), kConstraintEpsilon);
        const Vec3 desiredAnchorMove = -deltaLambda * parentAngularWeight;
        const Vec3 angularCorrection =
            parentAnchorOffset.cross(desiredAnchorMove) / radiusLengthSq;
        ApplyRotationVector(parent, angularCorrection);
    }

    return error;
}

float SolveOrientationConstraint(const Input& input,
                                 uint32_t childIndex,
                                 float strength,
                                 float inverseInertia) {
    const int32_t parentValue = input.parentIndices[childIndex];
    if (parentValue < 0)
        return 0.0f;

    const uint32_t parentIndex = static_cast<uint32_t>(parentValue);
    Transform& parent = input.currentObjectTransforms[parentIndex];
    Transform& child = input.currentObjectTransforms[childIndex];
    const Quat desiredChildRotation =
        DesiredChildRotationFromTargetLocal(input, parentIndex, childIndex);
    const Vec3 error =
        RotationVectorBetween(child.rotation, desiredChildRotation);
    const float errorLength = error.length();
    if (errorLength <= kConstraintEpsilon)
        return errorLength;

    strength = Clamp01(strength);
    if (strength <= kConstraintEpsilon)
        return errorLength;

    const float parentWeight = inverseInertia;
    const float childWeight = inverseInertia;
    const float weightSum = parentWeight + childWeight;
    if (weightSum <= kConstraintEpsilon)
        return errorLength;

    const Vec3 correction = error * (strength / weightSum);
    ApplyRotationVector(child, correction * childWeight);
    ApplyRotationVector(parent, -correction * parentWeight);
    return errorLength;
}

void ApplyAttractionMotors(const Input& input, float motorStrength) {
    if (motorStrength <= kConstraintEpsilon)
        return;

    for (uint32_t i = 0; i < input.jointCount; ++i) {
        const float weight =
            Clamp01(input.attractionWeights[i]) * motorStrength;
        if (weight <= kConstraintEpsilon)
            continue;

        const int32_t parentValue = input.parentIndices[i];
        Transform& body = input.currentObjectTransforms[i];
        const Quat desiredRotation =
            parentValue >= 0
                ? DesiredChildRotationFromTargetLocal(
                      input,
                      static_cast<uint32_t>(parentValue),
                      i)
                : input.targetObjectTransforms[i].rotation.normalized();
        const Vec3 rotationError =
            RotationVectorBetween(body.rotation, desiredRotation);
        ApplyRotationVector(body, rotationError * weight);
        body.scale = input.targetObjectTransforms[i].scale;
    }
}

float StepSimulation(const Input& input,
                     float deltaTime,
                     float bendStrength,
                     float damping,
                     float inertia,
                     float attraction,
                     uint32_t iterations) {
    CopyCurrentToPrevious(input);
    PredictBodies(input, deltaTime, inertia, damping);
    PinPositionsToTargets(input);

    const float inverseInertia = 1.0f / std::max(inertia, kMinInertia);
    const float attractionMotorStrength =
        ControlToIterationStrength(attraction,
                                   kMaxAttractionFollowRate,
                                   iterations);
    float maxConstraintError = 0.0f;
    for (uint32_t iteration = 0; iteration < iterations; ++iteration) {
        ApplyAttractionMotors(input, attractionMotorStrength);
        PinPositionsToTargets(input);
        for (uint32_t i = 0; i < input.jointCount; ++i) {
            maxConstraintError =
                std::max(maxConstraintError,
                         SolveRigidLinkConstraint(
                             input,
                             i,
                             inverseInertia));
            const float localBendStrength =
                bendStrength * Clamp01(input.bendStrengthWeights[i]);
            const float bendIterationStrength =
                ControlToIterationStrength(localBendStrength,
                                           kMaxBendFollowRate,
                                           iterations);
            maxConstraintError =
                std::max(maxConstraintError,
                         SolveOrientationConstraint(
                             input,
                             i,
                             bendIterationStrength,
                             inverseInertia));
        }
        PinPositionsToTargets(input);
    }

    for (uint32_t i = 0; i < input.jointCount; ++i) {
        input.currentObjectTransforms[i].rotation =
            input.currentObjectTransforms[i].rotation.normalized();
        input.linearVelocities[i] =
            (input.currentObjectTransforms[i].position -
             input.previousObjectTransforms[i].position) /
            deltaTime;
        input.angularVelocities[i] =
            AngularVelocityBetween(input.previousObjectTransforms[i].rotation,
                                   input.currentObjectTransforms[i].rotation,
                                   deltaTime);
    }
    return maxConstraintError;
}

void BuildRenderTransforms(const Input& input) {
    const float alpha =
        std::clamp(*input.accumulatedDeltaTime / kFixedSimulationDeltaTime,
                   0.0f,
                   1.0f);
    for (uint32_t i = 0; i < input.jointCount; ++i) {
        input.renderObjectTransforms[i] =
            BlendTransforms(input.previousObjectTransforms[i],
                            input.currentObjectTransforms[i],
                            alpha);
        input.outputObjectTransforms[i] = input.renderObjectTransforms[i];
    }
}

bool HasValidState(const Input& input) {
    return HasValidTransforms(input.previousObjectTransforms, input.jointCount) &&
           HasValidTransforms(input.currentObjectTransforms, input.jointCount) &&
           HasValidTransforms(input.renderObjectTransforms, input.jointCount) &&
           HasValidVectors(input.linearVelocities, input.jointCount) &&
           HasValidVectors(input.angularVelocities, input.jointCount) &&
           HasValidTimeState(input.accumulatedDeltaTime);
}

} // namespace

bool Solve(const Input& input, Output& output) {
    output = {};
    if (input.jointCount == 0)
        return true;
    if (!input.targetObjectTransforms ||
        !input.parentIndices ||
        !input.restLocalTransforms ||
        !input.bendStrengthWeights ||
        !input.attractionWeights ||
        !input.pinWeights ||
        !input.previousObjectTransforms ||
        !input.currentObjectTransforms ||
        !input.renderObjectTransforms ||
        !input.linearVelocities ||
        !input.angularVelocities ||
        !input.accumulatedDeltaTime ||
        !input.outputObjectTransforms ||
        !HasValidTransforms(input.targetObjectTransforms, input.jointCount) ||
        !HasValidTopology(input.parentIndices,
                          input.restLocalTransforms,
                          input.jointCount) ||
        !HasValidWeights(input.bendStrengthWeights, input.jointCount) ||
        !HasValidWeights(input.attractionWeights, input.jointCount) ||
        !HasValidWeights(input.pinWeights, input.jointCount) ||
        !IsFinite(input.gravity) ||
        !IsFinite(input.wind) ||
        !std::isfinite(input.deltaTime) ||
        input.deltaTime <= 0.0f ||
        !std::isfinite(input.bendStrength) ||
        !std::isfinite(input.damping) ||
        !std::isfinite(input.inertia) ||
        !std::isfinite(input.attraction)) {
        return false;
    }

    const bool reset = input.reset != 0u || !HasValidState(input);
    if (reset) {
        ResetState(input);
        output.jointCount = input.jointCount;
        return true;
    }

    const float bendStrength = Clamp01(input.bendStrength);
    const float damping = Clamp01(input.damping);
    const float inertia = std::max(0.0f, input.inertia);
    const float attraction = Clamp01(input.attraction);
    const uint32_t iterations = std::max<uint32_t>(1u, input.iterationCount);

    *input.accumulatedDeltaTime =
        std::min(*input.accumulatedDeltaTime +
                     std::clamp(input.deltaTime, 0.0f, kMaxFrameDeltaTime),
                 kFixedSimulationDeltaTime *
                     static_cast<float>(kMaxSubstepCount));

    uint32_t stepCount = 0;
    float maxConstraintError = 0.0f;
    while (*input.accumulatedDeltaTime + kTimeEpsilon >=
               kFixedSimulationDeltaTime &&
           stepCount < kMaxSubstepCount) {
        maxConstraintError =
            std::max(maxConstraintError,
                     StepSimulation(input,
                                    kFixedSimulationDeltaTime,
                                    bendStrength,
                                    damping,
                                    inertia,
                                    attraction,
                                    iterations));
        *input.accumulatedDeltaTime =
            std::max(0.0f,
                     *input.accumulatedDeltaTime - kFixedSimulationDeltaTime);
        ++stepCount;
    }

    BuildRenderTransforms(input);
    if (!HasValidTransforms(input.outputObjectTransforms, input.jointCount) ||
        !HasValidState(input)) {
        return false;
    }

    output.jointCount = input.jointCount;
    output.iterationCount = stepCount * iterations;
    output.maxConstraintError = maxConstraintError;
    return true;
}

} // namespace clay::ext::behavior_library::ChainDynamics
