/**
 * @file TwoBoneIKGeometry.h
 * @brief Pure analytical two-bone IK geometry helpers for clay.rig.behavior_library.
 *
 * Licensed under the MIT License.
 */
#pragma once

#include "BehaviorMath.h"

#include <algorithm>
#include <cmath>

namespace clay::ext::behavior_library::TwoBoneGeometry {

constexpr float kAimAntiParallelDot = -0.9995f;

inline float NormalizeAngle(float angle) {
    while (angle > kMathPi)
        angle -= kMathTwoPi;
    while (angle < -kMathPi)
        angle += kMathTwoPi;
    return angle;
}

inline float SignedBendSide(Vec3 upperVector, Vec3 lowerVector, Vec3 hingeAxis) {
    return hingeAxis.dot(upperVector.cross(lowerVector));
}

inline float SignedBendSideAfterRotation(Vec3 upperVector,
                                         Vec3 lowerVector,
                                         Vec3 hingeAxis,
                                         float angle) {
    const Quat rotation = Quat::fromAxisAngle(hingeAxis, angle).normalized();
    return SignedBendSide(upperVector, Rotate(rotation, lowerVector), hingeAxis);
}

inline float SoftenedDistance(float distance, float maxReach, float softDistance) {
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

inline float ClampedSolveDistance(float distance,
                                  float minReach,
                                  float maxReach,
                                  float softDistance) {
    if (softDistance <= kMathEpsilon)
        return std::clamp(distance, minReach, maxReach);
    const float maxSolvedReach = std::max(minReach, maxReach - kMathEpsilon);
    return std::clamp(SoftenedDistance(distance, maxReach, softDistance),
                      minReach,
                      maxSolvedReach);
}

inline Vec3 StablePerpendicularAxis(Vec3 from, Vec3 fallbackAxis) {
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

inline Quat StableAimRotation(Vec3 from, Vec3 to, Vec3 fallbackAxis) {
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
        const Quat halfTurn = Quat::fromAxisAngle(axis, kMathPi).normalized();
        const Quat correction = FromToRotation(Rotate(halfTurn, from), to);
        return (correction * halfTurn).normalized();
    }
    return FromToRotation(from, to);
}

inline bool SolveHingeAngle(Vec3 upperVector,
                            Vec3 lowerVector,
                            Vec3 hingeAxis,
                            float solvedDistance,
                            float& angle) {
    hingeAxis = NormalizeOr(hingeAxis, {});
    if (hingeAxis.lengthSq() <= kMathEpsilon * kMathEpsilon)
        return false;
    const float upperLengthSq = upperVector.lengthSq();
    const float lowerLengthSq = lowerVector.lengthSq();
    if (upperLengthSq <= kMathEpsilon * kMathEpsilon ||
        lowerLengthSq <= kMathEpsilon * kMathEpsilon) {
        return false;
    }

    const float requiredDot = std::clamp(
        (solvedDistance * solvedDistance - upperLengthSq - lowerLengthSq) * 0.5f,
        -std::sqrt(upperLengthSq * lowerLengthSq),
        std::sqrt(upperLengthSq * lowerLengthSq));
    const float upperAxis = upperVector.dot(hingeAxis);
    const float lowerAxis = lowerVector.dot(hingeAxis);
    const float constant = upperAxis * lowerAxis;
    const float cosineCoefficient = upperVector.dot(lowerVector) - constant;
    const float sineCoefficient = upperVector.dot(hingeAxis.cross(lowerVector));
    const float amplitude = std::sqrt(
        cosineCoefficient * cosineCoefficient + sineCoefficient * sineCoefficient);
    if (amplitude <= kMathEpsilon)
        return false;

    const float target = std::clamp((requiredDot - constant) / amplitude, -1.0f, 1.0f);
    const float phase = std::atan2(sineCoefficient, cosineCoefficient);
    const float offset = std::acos(target);
    const float first = NormalizeAngle(phase - offset);
    const float second = NormalizeAngle(phase + offset);

    const float firstSide =
        SignedBendSideAfterRotation(upperVector, lowerVector, hingeAxis, first);
    const float secondSide =
        SignedBendSideAfterRotation(upperVector, lowerVector, hingeAxis, second);
    const bool firstIsAuthoredSide = firstSide > kMathEpsilon;
    const bool secondIsAuthoredSide = secondSide > kMathEpsilon;
    if (firstIsAuthoredSide != secondIsAuthoredSide) {
        angle = firstIsAuthoredSide ? first : second;
    } else if (!firstIsAuthoredSide &&
               std::fabs(firstSide - secondSide) > kMathEpsilon) {
        angle = firstSide > secondSide ? first : second;
    } else if (std::fabs(first) < std::fabs(second)) {
        angle = first;
    } else if (std::fabs(second) < std::fabs(first)) {
        angle = second;
    } else {
        angle = first >= 0.0f ? first : second;
    }
    return std::isfinite(angle);
}

struct Solution {
    Quat aim;
    float hingeAngle = 0.0f;
    Vec3 knee;
    Vec3 tip;
};

inline bool Solve(Vec3 upper,
                  Vec3 lower,
                  Vec3 hingeAxis,
                  Vec3 target,
                  float softDistance,
                  Solution& result) {
    const float distance = target.length();
    const float a = upper.length();
    const float b = lower.length();
    if (distance <= kMathEpsilon || a <= kMathEpsilon || b <= kMathEpsilon)
        return false;
    const float solved =
        ClampedSolveDistance(distance, std::abs(a - b), a + b, softDistance);
    if (!SolveHingeAngle(upper, lower, hingeAxis, solved, result.hingeAngle))
        return false;
    const Vec3 before =
        upper + Rotate(Quat::fromAxisAngle(hingeAxis, result.hingeAngle).normalized(), lower);
    if (before.lengthSq() <= kMathEpsilon * kMathEpsilon)
        return false;
    result.aim = StableAimRotation(before, target / distance, hingeAxis);
    result.knee = Rotate(result.aim, upper);
    result.tip = Rotate(result.aim, before);
    return true;
}

} // namespace clay::ext::behavior_library::TwoBoneGeometry
