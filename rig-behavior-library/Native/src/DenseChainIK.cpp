#include "DenseChainIK.h"

#include <algorithm>
#include <cmath>

namespace clay::ext::behavior_library::DenseChainIK {
namespace {

constexpr uint32_t kDefaultIterations = 24u;
constexpr uint32_t kMaxIterations = 128u;
constexpr uint32_t kMaxClosureIterations = 32u;
constexpr float kConstraintEpsilon = 1.0e-6f;
constexpr float kRodInertiaScale = 1.0f / 12.0f;
constexpr float kMaxAngularStep = 0.75f;
constexpr float kAimAntiParallelDot = -0.9995f;
constexpr float kComplianceScale = 0.25f;

bool HasValidTransforms(const Transform* transforms, uint32_t count) {
    if (!transforms && count > 0)
        return false;
    for (uint32_t i = 0; i < count; ++i) {
        if (!IsFinite(transforms[i]))
            return false;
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

float RestMaxReach(const float* lengths, uint32_t jointCount) {
    float reach = 0.0f;
    for (uint32_t i = 0; i + 1 < jointCount; ++i)
        reach += std::max(lengths[i], 0.0f);
    return reach;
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
            (objectTransforms[i].position - objectTransforms[i - 1].position)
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

Vec3 StablePerpendicularAxis(Vec3 axis, Vec3 preferred) {
    axis = NormalizeOr(axis, {});
    if (axis.lengthSq() <= kMathEpsilon * kMathEpsilon)
        return {0.0f, 1.0f, 0.0f};

    Vec3 perp = ProjectOnPlane(preferred, axis);
    float lenSq = perp.lengthSq();
    if (lenSq > kMathEpsilon * kMathEpsilon)
        return perp / std::sqrt(lenSq);

    const Vec3 candidates[] = {
        {0.0f, 1.0f, 0.0f},
        {1.0f, 0.0f, 0.0f},
        {0.0f, 0.0f, 1.0f}
    };
    for (Vec3 candidate : candidates) {
        perp = ProjectOnPlane(candidate, axis);
        lenSq = perp.lengthSq();
        if (lenSq > kMathEpsilon * kMathEpsilon)
            return perp / std::sqrt(lenSq);
    }
    return {0.0f, 1.0f, 0.0f};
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

Vec3 PreferredFallbackAxis(const Transform* objectTransforms,
                           const Vec3* preferredBendAxesLocal,
                           uint32_t jointCount,
                           Vec3 chord) {
    if (preferredBendAxesLocal) {
        for (uint32_t i = 1; i + 1 < jointCount; ++i) {
            const Vec3 localAxis = preferredBendAxesLocal[i];
            if (IsFinite(localAxis) &&
                localAxis.lengthSq() > kMathEpsilon * kMathEpsilon) {
                const Vec3 axisObj =
                    Rotate(objectTransforms[i].rotation, localAxis);
                if (axisObj.lengthSq() > kMathEpsilon * kMathEpsilon)
                    return axisObj;
            }
        }
    }
    return StablePerpendicularAxis(chord, {0.0f, 1.0f, 0.0f});
}

Quat Negated(Quat value) {
    return {-value.x, -value.y, -value.z, -value.w};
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
    from = from.normalized();
    to = to.normalized();
    if (from.dot(to) < 0.0f)
        to = Negated(to);
    return RotationVectorFromDelta(to * from.conjugated());
}

void ApplyRotationVector(Quat& rotation, Vec3 rotationVector) {
    float angle = rotationVector.length();
    if (angle <= kConstraintEpsilon)
        return;
    if (angle > kMaxAngularStep) {
        rotationVector *= kMaxAngularStep / angle;
        angle = kMaxAngularStep;
    }

    const Quat delta =
        Quat::fromAxisAngle(rotationVector / angle, angle).normalized();
    rotation = (delta * rotation).normalized();
}

float SegmentInverseInertia(Vec3 localOffset) {
    const float lengthSq = localOffset.lengthSq();
    return 1.0f / std::max(kRodInertiaScale * lengthSq,
                           kConstraintEpsilon * kConstraintEpsilon);
}

// Exact rigid-body XPBD positional attachment between an anchor on segment A
// and a fixed world/object pin position.
float SolvePinConstraint(Transform& body,
                         Vec3 localAnchor,
                         float inverseInertia,
                         Vec3 pinPosition) {
    const Vec3 lever = Rotate(body.rotation, localAnchor);
    const Vec3 anchorWorld = body.position + lever;
    const Vec3 delta = pinPosition - anchorWorld;
    const float error = delta.length();
    if (error <= kConstraintEpsilon)
        return error;

    const Vec3 normal = delta / error;
    const Vec3 leverCrossN = lever.cross(normal);
    const float generalizedWeight =
        1.0f + leverCrossN.lengthSq() * inverseInertia;
    if (generalizedWeight <= kConstraintEpsilon)
        return error;

    const Vec3 impulse = delta / generalizedWeight;
    body.position += impulse;
    ApplyRotationVector(body.rotation, lever.cross(impulse) * inverseInertia);
    return error;
}

// Exact rigid-body XPBD ball-socket joint constraint connecting segment A's
// tip anchor to segment B's base anchor.
float SolveBallSocketConstraint(Transform& bodyA,
                                Vec3 localAnchorA,
                                float invInertiaA,
                                Transform& bodyB,
                                Vec3 localAnchorB,
                                float invInertiaB) {
    const Vec3 leverA = Rotate(bodyA.rotation, localAnchorA);
    const Vec3 leverB = Rotate(bodyB.rotation, localAnchorB);
    const Vec3 posA = bodyA.position + leverA;
    const Vec3 posB = bodyB.position + leverB;
    const Vec3 delta = posB - posA;
    const float error = delta.length();
    if (error <= kConstraintEpsilon)
        return error;

    const Vec3 normal = delta / error;
    const float wA = 1.0f + leverA.cross(normal).lengthSq() * invInertiaA;
    const float wB = 1.0f + leverB.cross(normal).lengthSq() * invInertiaB;
    const float weightSum = wA + wB;
    if (weightSum <= kConstraintEpsilon)
        return error;

    const Vec3 impulse = delta * (-1.0f / weightSum);
    bodyA.position -= impulse;
    ApplyRotationVector(bodyA.rotation, leverA.cross(impulse) * (-invInertiaA));
    bodyB.position += impulse;
    ApplyRotationVector(bodyB.rotation, leverB.cross(impulse) * invInertiaB);
    return error;
}

// Scale-invariant XPBD angular constraint preserving the FK relative
// orientation between adjacent segments A and B.
void SolveRestAngularConstraint(Transform& bodyA,
                                float invInertiaA,
                                Transform& bodyB,
                                float invInertiaB,
                                Quat restLocalRotation,
                                float complianceRatio,
                                Vec3& accumulatedLambda) {
    const Quat desiredB = (bodyA.rotation * restLocalRotation).normalized();
    const Vec3 error = RotationVectorBetween(bodyB.rotation, desiredB);
    const float weightSum = invInertiaA + invInertiaB;
    if (weightSum <= kConstraintEpsilon)
        return;

    const float denom = 1.0f + complianceRatio;
    const Vec3 deltaLambda = (error - accumulatedLambda * complianceRatio) / denom;
    accumulatedLambda += deltaLambda;

    const float fracA = invInertiaA / weightSum;
    const float fracB = invInertiaB / weightSum;
    ApplyRotationVector(bodyA.rotation, deltaLambda * (-fracA));
    ApplyRotationVector(bodyB.rotation, deltaLambda * fracB);
}

void ExtractPureRotationLocals(const Input& input,
                               const Transform* segmentBodies,
                               float stretchFactor) {
    const uint32_t jointCount = input.jointCount;
    const uint32_t segmentCount = jointCount - 1u;

    for (uint32_t i = 0; i < jointCount; ++i) {
        input.outputLocalTransforms[i] = input.fkLocalTransforms[i];
        if (i > 0)
            input.outputLocalTransforms[i].position *= stretchFactor;
    }

    const Quat rootParentInv =
        input.rootParentObject.rotation.normalized().conjugated();
    input.outputLocalTransforms[0].rotation =
        (rootParentInv * segmentBodies[0].rotation.normalized()).normalized();

    for (uint32_t i = 1; i < segmentCount; ++i) {
        const Quat parentInv =
            segmentBodies[i - 1].rotation.normalized().conjugated();
        input.outputLocalTransforms[i].rotation =
            (parentInv * segmentBodies[i].rotation.normalized()).normalized();
    }

    const Quat lastParentInv =
        segmentBodies[segmentCount - 1].rotation.normalized().conjugated();
    input.outputLocalTransforms[jointCount - 1].rotation =
        (lastParentInv * input.endTargetObject.rotation.normalized())
            .normalized();
}

} // namespace

bool Solve(const Input& input, Output& output) {
    output = {};
    if (!IsFinite(input.rootParentObject) ||
        !IsFinite(input.endTargetObject) ||
        !std::isfinite(input.softIk) ||
        !std::isfinite(input.stretch) ||
        !std::isfinite(input.bendStiffness) ||
        input.jointCount < 2u ||
        !input.fkLocalTransforms ||
        !input.outputLocalTransforms ||
        !input.scratchObjectTransforms ||
        !input.scratchAngularLambdas ||
        !HasValidTransforms(input.fkLocalTransforms, input.jointCount) ||
        !HasValidRestLengths(input.restSegmentLengths, input.jointCount)) {
        return false;
    }

    const uint32_t jointCount = input.jointCount;
    const uint32_t segmentCount = jointCount - 1u;
    const float restMaxReach = RestMaxReach(input.restSegmentLengths, jointCount);
    if (restMaxReach <= kMathEpsilon)
        return false;

    const Transform fkRootObject =
        CombineTransforms(input.rootParentObject, input.fkLocalTransforms[0]);
    const Vec3 rootPos = fkRootObject.position;
    const Vec3 rootToTarget = input.endTargetObject.position - rootPos;
    const float targetDistance = rootToTarget.length();

    const float stretch = Clamp01(input.stretch);
    float stretchFactor = 1.0f;
    if (stretch > kMathEpsilon && targetDistance > restMaxReach) {
        const float fullStretchFactor = targetDistance / restMaxReach;
        stretchFactor = 1.0f + (fullStretchFactor - 1.0f) * stretch;
    }

    // Build stretched FK object transforms in scratchObjectTransforms.
    for (uint32_t i = 0; i < jointCount; ++i) {
        input.outputLocalTransforms[i] = input.fkLocalTransforms[i];
        if (i > 0)
            input.outputLocalTransforms[i].position *= stretchFactor;
    }
    BuildObjectTransforms(input.rootParentObject,
                          input.outputLocalTransforms,
                          input.scratchObjectTransforms,
                          jointCount);

    const ReachRange reachRange =
        ComputeReachRange(input.scratchObjectTransforms, jointCount);
    if (reachRange.maxReach <= kMathEpsilon)
        return false;

    const float softDistance =
        Clamp01(input.softIk) * restMaxReach * (1.0f - stretch);
    const float effectiveTargetDist =
        ClampedSolveDistance(targetDistance,
                             reachRange.minReach,
                             reachRange.maxReach,
                             softDistance);

    const Vec3 restChord =
        input.scratchObjectTransforms[jointCount - 1].position - rootPos;
    const float restChordLen = restChord.length();
    const Vec3 targetDir = targetDistance > kMathEpsilon
        ? (rootToTarget / targetDistance)
        : (restChordLen > kMathEpsilon
               ? (restChord / restChordLen)
               : Vec3{1.0f, 0.0f, 0.0f});
    const Vec3 effectiveTargetPos = rootPos + targetDir * effectiveTargetDist;

    // 2-joint trivial chain: single segment direct aim + tip match.
    if (jointCount == 2u) {
        const Vec3 fallback =
            PreferredFallbackAxis(input.scratchObjectTransforms,
                                  input.preferredBendAxesLocal,
                                  jointCount,
                                  restChord);
        const Quat aim = StableAimRotation(restChord, targetDir, fallback);
        const Quat rootRot =
            (aim * input.scratchObjectTransforms[0].rotation).normalized();
        input.outputLocalTransforms[0].rotation =
            (input.rootParentObject.rotation.normalized().conjugated() * rootRot)
                .normalized();
        input.outputLocalTransforms[1].rotation =
            (rootRot.conjugated() * input.endTargetObject.rotation.normalized())
                .normalized();
        BuildObjectTransforms(input.rootParentObject,
                              input.outputLocalTransforms,
                              input.scratchObjectTransforms,
                              jointCount);
        output.jointCount = jointCount;
        output.solvedLength =
            (input.scratchObjectTransforms[1].position -
             input.scratchObjectTransforms[0].position)
                .length();
        output.iterationCount = 0u;
        output.maxConstraintError = 0.0f;
        return HasValidTransforms(input.outputLocalTransforms, jointCount);
    }

    // Phase 1: Rotate the entire chain rigidly from the base to aim at target.
    const Vec3 fallbackAxis =
        PreferredFallbackAxis(input.scratchObjectTransforms,
                              input.preferredBendAxesLocal,
                              jointCount,
                              restChord);
    if (restChordLen > kMathEpsilon && effectiveTargetDist > kMathEpsilon) {
        const Quat rigidAim =
            StableAimRotation(restChord, targetDir, fallbackAxis);
        for (uint32_t i = 0; i < jointCount; ++i) {
            Transform& obj = input.scratchObjectTransforms[i];
            obj.position = rootPos + Rotate(rigidAim, obj.position - rootPos);
            obj.rotation = (rigidAim * obj.rotation).normalized();
        }
    }

    // Phase 2: Non-rigid axial squash/stretch so the tip hits effectiveTargetPos.
    // When extending beyond the rest chord toward full reach, smoothly uncoil the
    // transverse radius on a Pythagorean curve so helical chains straighten cleanly.
    float perpScale = 1.0f;
    if (effectiveTargetDist > restChordLen &&
        reachRange.maxReach > restChordLen + kMathEpsilon) {
        const float uncoil = Clamp01((effectiveTargetDist - restChordLen) /
                                     (reachRange.maxReach - restChordLen));
        perpScale = std::sqrt(std::max(0.0f, 1.0f - uncoil * uncoil));
    }

    float maxPerpSq = 0.0f;
    if (restChordLen > kMathEpsilon) {
        const float axialScale = effectiveTargetDist / restChordLen;
        for (uint32_t i = 0; i < jointCount; ++i) {
            const Vec3 rel = input.scratchObjectTransforms[i].position - rootPos;
            const float axial = rel.dot(targetDir);
            const Vec3 perp = (rel - targetDir * axial) * perpScale;
            maxPerpSq = std::max(maxPerpSq, perp.lengthSq());
            input.scratchObjectTransforms[i].position =
                rootPos + targetDir * (axial * axialScale) + perp;
        }
    } else {
        float cumulative = 0.0f;
        for (uint32_t i = 0; i < jointCount; ++i) {
            if (i > 0)
                cumulative += input.restSegmentLengths[i - 1] * stretchFactor;
            const float t = cumulative / reachRange.maxReach;
            input.scratchObjectTransforms[i].position =
                rootPos + targetDir * (t * effectiveTargetDist);
        }
    }
    input.scratchObjectTransforms[0].position = rootPos;
    input.scratchObjectTransforms[jointCount - 1].position = effectiveTargetPos;

    // Singularity guard for straight/collinear chains under compression:
    // apply a small deterministic transverse pre-bend so XPBD buckles smoothly
    // in the preferred bend plane instead of stalling on the collinear saddle.
    const float straightThreshold = reachRange.maxReach * 1.0e-3f;
    if (effectiveTargetDist < reachRange.maxReach * 0.9999f &&
        maxPerpSq <= straightThreshold * straightThreshold) {
        const Vec3 bendAxis =
            PreferredFallbackAxis(input.scratchObjectTransforms,
                                  input.preferredBendAxesLocal,
                                  jointCount,
                                  targetDir);
        const Vec3 buckleDir =
            StablePerpendicularAxis(targetDir, bendAxis.cross(targetDir));
        const float shortfall =
            std::max(0.0f, reachRange.maxReach - effectiveTargetDist);
        const float amplitude =
            std::max(reachRange.maxReach * 0.02f,
                     std::sqrt(shortfall * reachRange.maxReach) * 0.25f);
        const float denom = static_cast<float>(jointCount - 1u);
        for (uint32_t i = 1; i + 1 < jointCount; ++i) {
            const float t = static_cast<float>(i) / denom;
            input.scratchObjectTransforms[i].position +=
                buckleDir * (amplitude * std::sin(kMathPi * t));
        }
    }

    // Build midpoint-CoM rigid segment bodies in scratchObjectTransforms[0..segmentCount-1].
    // Each segment i is constructed from joint i and joint i+1 before overwriting slot i.
    for (uint32_t i = 0; i < segmentCount; ++i) {
        const Vec3 p0 = input.scratchObjectTransforms[i].position;
        const Vec3 p1 = input.scratchObjectTransforms[i + 1].position;
        const Vec3 chord = p1 - p0;
        const Vec3 localOffset = input.outputLocalTransforms[i + 1].position;
        Quat rot = input.scratchObjectTransforms[i].rotation.normalized();
        const Vec3 rotatedOffset = Rotate(rot, localOffset);
        if (chord.lengthSq() > kConstraintEpsilon * kConstraintEpsilon &&
            rotatedOffset.lengthSq() > kConstraintEpsilon * kConstraintEpsilon) {
            const Quat align = FromToRotation(rotatedOffset, chord);
            rot = (align * rot).normalized();
        }
        input.scratchObjectTransforms[i].position = (p0 + p1) * 0.5f;
        input.scratchObjectTransforms[i].rotation = rot;
        input.scratchObjectTransforms[i].scale = {1.0f, 1.0f, 1.0f};
    }

    // Phase 3: XPBD rigid-segment joint constraint solve.
    for (uint32_t i = 0; i < jointCount; ++i)
        input.scratchAngularLambdas[i] = {};

    const uint32_t mainIterations =
        input.iterationCount == 0u
            ? kDefaultIterations
            : std::min(input.iterationCount, kMaxIterations);
    const float stiffness = Clamp01(input.bendStiffness);
    const bool useAngularConstraint = stiffness > kConstraintEpsilon;
    const float complianceRatio =
        useAngularConstraint
            ? ((1.0f - stiffness) * (1.0f - stiffness)) /
                  std::max(stiffness * stiffness, 1.0e-4f) *
                  kComplianceScale
            : 0.0f;

    Transform* bodies = input.scratchObjectTransforms;
    const float positionTolerance =
        std::max(kConstraintEpsilon, reachRange.maxReach * 1.0e-5f);
    float lastMaxError = 0.0f;
    uint32_t executedIterations = 0u;

    auto runPositionalSweep = [&](bool forward) -> float {
        float maxError = 0.0f;
        if (forward) {
            const Vec3 d0 = input.outputLocalTransforms[1].position;
            maxError = std::max(
                maxError,
                SolvePinConstraint(bodies[0],
                                   d0 * -0.5f,
                                   SegmentInverseInertia(d0),
                                   rootPos));
            for (uint32_t i = 1; i < segmentCount; ++i) {
                const Vec3 dA = input.outputLocalTransforms[i].position;
                const Vec3 dB = input.outputLocalTransforms[i + 1].position;
                maxError = std::max(
                    maxError,
                    SolveBallSocketConstraint(bodies[i - 1],
                                              dA * 0.5f,
                                              SegmentInverseInertia(dA),
                                              bodies[i],
                                              dB * -0.5f,
                                              SegmentInverseInertia(dB)));
            }
            const Vec3 dLast = input.outputLocalTransforms[segmentCount].position;
            maxError = std::max(
                maxError,
                SolvePinConstraint(bodies[segmentCount - 1],
                                   dLast * 0.5f,
                                   SegmentInverseInertia(dLast),
                                   effectiveTargetPos));
        } else {
            const Vec3 dLast = input.outputLocalTransforms[segmentCount].position;
            maxError = std::max(
                maxError,
                SolvePinConstraint(bodies[segmentCount - 1],
                                   dLast * 0.5f,
                                   SegmentInverseInertia(dLast),
                                   effectiveTargetPos));
            for (uint32_t i = segmentCount - 1u; i >= 1u; --i) {
                const Vec3 dA = input.outputLocalTransforms[i].position;
                const Vec3 dB = input.outputLocalTransforms[i + 1].position;
                maxError = std::max(
                    maxError,
                    SolveBallSocketConstraint(bodies[i - 1],
                                              dA * 0.5f,
                                              SegmentInverseInertia(dA),
                                              bodies[i],
                                              dB * -0.5f,
                                              SegmentInverseInertia(dB)));
            }
            const Vec3 d0 = input.outputLocalTransforms[1].position;
            maxError = std::max(
                maxError,
                SolvePinConstraint(bodies[0],
                                   d0 * -0.5f,
                                   SegmentInverseInertia(d0),
                                   rootPos));
        }
        return maxError;
    };

    for (uint32_t iter = 0; iter < mainIterations; ++iter) {
        const bool forward = (iter & 1u) == 0u;
        lastMaxError = runPositionalSweep(forward);

        if (useAngularConstraint) {
            if (forward) {
                for (uint32_t i = 1; i < segmentCount; ++i) {
                    const Vec3 dA = input.outputLocalTransforms[i].position;
                    const Vec3 dB = input.outputLocalTransforms[i + 1].position;
                    SolveRestAngularConstraint(
                        bodies[i - 1],
                        SegmentInverseInertia(dA),
                        bodies[i],
                        SegmentInverseInertia(dB),
                        input.fkLocalTransforms[i].rotation.normalized(),
                        complianceRatio,
                        input.scratchAngularLambdas[i]);
                }
            } else {
                for (uint32_t i = segmentCount - 1u; i >= 1u; --i) {
                    const Vec3 dA = input.outputLocalTransforms[i].position;
                    const Vec3 dB = input.outputLocalTransforms[i + 1].position;
                    SolveRestAngularConstraint(
                        bodies[i - 1],
                        SegmentInverseInertia(dA),
                        bodies[i],
                        SegmentInverseInertia(dB),
                        input.fkLocalTransforms[i].rotation.normalized(),
                        complianceRatio,
                        input.scratchAngularLambdas[i]);
                }
            }
        }

        executedIterations = iter + 1u;
        if (!useAngularConstraint && lastMaxError <= positionTolerance)
            break;
    }

    // Exact-length chain closure: assemble continuous joint positions from the
    // XPBD-solved segment orientations (reusing outputLocalTransforms.position as
    // zero-allocation scratch), project to exact bone lengths + base/tip pins,
    // and apply minimal swing back onto the XPBD segment frames so twist/roll
    // from the constraint solve is preserved while landing accurately on target.
    input.outputLocalTransforms[0].position = rootPos;
    for (uint32_t i = 0; i < segmentCount; ++i) {
        const Vec3 localOffset = input.fkLocalTransforms[i + 1].position * stretchFactor;
        const Vec3 segVec = Rotate(bodies[i].rotation, localOffset);
        input.outputLocalTransforms[i + 1].position =
            input.outputLocalTransforms[i].position + segVec;
    }

    float tipError =
        (input.outputLocalTransforms[jointCount - 1].position - effectiveTargetPos)
            .length();
    if (tipError > positionTolerance) {
        for (uint32_t c = 0; c < kMaxClosureIterations && tipError > positionTolerance; ++c) {
            // Backward pass: pin tip to effectiveTargetPos.
            input.outputLocalTransforms[jointCount - 1].position = effectiveTargetPos;
            for (uint32_t i = segmentCount; i > 0u; --i) {
                const uint32_t seg = i - 1u;
                const float segLen =
                    (input.fkLocalTransforms[seg + 1].position * stretchFactor).length();
                const Vec3 delta =
                    input.outputLocalTransforms[seg].position -
                    input.outputLocalTransforms[seg + 1].position;
                const float dist = delta.length();
                Vec3 dir;
                if (dist > kConstraintEpsilon) {
                    dir = delta / dist;
                } else {
                    const Vec3 fallbackSeg = Rotate(
                        bodies[seg].rotation,
                        input.fkLocalTransforms[seg + 1].position);
                    dir = NormalizeOr(fallbackSeg * -1.0f, targetDir * -1.0f);
                }
                input.outputLocalTransforms[seg].position =
                    input.outputLocalTransforms[seg + 1].position + dir * segLen;
            }

            // Forward pass: pin base to rootPos.
            input.outputLocalTransforms[0].position = rootPos;
            for (uint32_t seg = 0; seg < segmentCount; ++seg) {
                const float segLen =
                    (input.fkLocalTransforms[seg + 1].position * stretchFactor).length();
                const Vec3 delta =
                    input.outputLocalTransforms[seg + 1].position -
                    input.outputLocalTransforms[seg].position;
                const float dist = delta.length();
                Vec3 dir;
                if (dist > kConstraintEpsilon) {
                    dir = delta / dist;
                } else {
                    const Vec3 fallbackSeg = Rotate(
                        bodies[seg].rotation,
                        input.fkLocalTransforms[seg + 1].position);
                    dir = NormalizeOr(fallbackSeg, targetDir);
                }
                input.outputLocalTransforms[seg + 1].position =
                    input.outputLocalTransforms[seg].position + dir * segLen;
            }

            tipError =
                (input.outputLocalTransforms[jointCount - 1].position -
                 effectiveTargetPos)
                    .length();
            ++executedIterations;
        }

        // Swing each XPBD body orientation minimally onto its closed segment chord.
        for (uint32_t seg = 0; seg < segmentCount; ++seg) {
            const Vec3 newChord =
                input.outputLocalTransforms[seg + 1].position -
                input.outputLocalTransforms[seg].position;
            const Vec3 oldChord = Rotate(
                bodies[seg].rotation,
                input.fkLocalTransforms[seg + 1].position * stretchFactor);
            if (newChord.lengthSq() > kConstraintEpsilon * kConstraintEpsilon &&
                oldChord.lengthSq() > kConstraintEpsilon * kConstraintEpsilon) {
                const Quat swing =
                    StableAimRotation(oldChord, newChord, fallbackAxis);
                bodies[seg].rotation = (swing * bodies[seg].rotation).normalized();
            }
        }
    }
    lastMaxError = tipError;

    // Phase 4: Extract pure-rotation local transforms and rebuild object pose.
    ExtractPureRotationLocals(input, bodies, stretchFactor);
    if (!HasValidTransforms(input.outputLocalTransforms, jointCount))
        return false;

    BuildObjectTransforms(input.rootParentObject,
                          input.outputLocalTransforms,
                          input.scratchObjectTransforms,
                          jointCount);

    output.jointCount = jointCount;
    output.solvedLength =
        (input.scratchObjectTransforms[jointCount - 1].position -
         input.scratchObjectTransforms[0].position)
            .length();
    output.iterationCount = executedIterations;
    output.maxConstraintError = lastMaxError;
    return std::isfinite(output.solvedLength);
}

} // namespace clay::ext::behavior_library::DenseChainIK
