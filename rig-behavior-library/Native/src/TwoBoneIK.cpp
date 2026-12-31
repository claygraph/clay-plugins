#include "TwoBoneIK.h"
#include "TwoBoneIKGeometry.h"

#include <algorithm>
#include <cmath>

namespace clay::ext::behavior_library::TwoBoneIK {

bool Solve(const Input& input, Output& output) {
    const Transform baseParent = input.baseParentObject;
    Transform baseLocal = input.baseFkLocal;
    Transform hingeLocal = input.hingeFkLocal;
    Transform tipLocal = input.tipFkLocal;
    const Transform targetObject = input.tipTargetObject;
    const Vec3 hingeAxisLocal = input.hingeAxisLocal;

    if (!IsFinite(baseParent) ||
        !IsFinite(baseLocal) ||
        !IsFinite(hingeLocal) ||
        !IsFinite(tipLocal) ||
        !IsFinite(targetObject) ||
        !IsFinite(hingeAxisLocal)) {
        return false;
    }

    const float restUpperLength = std::max(input.upperLength, 0.0f);
    const float restLowerLength = std::max(input.lowerLength, 0.0f);
    if (restUpperLength <= kMathEpsilon ||
        restLowerLength <= kMathEpsilon) {
        return false;
    }

    const Transform fkBaseLocal = baseLocal;
    const Transform fkHingeLocal = hingeLocal;
    const Transform fkTipLocal = tipLocal;
    const Transform fkBaseObject = CombineTransforms(baseParent, fkBaseLocal);
    const Vec3 baseToTarget = targetObject.position - fkBaseObject.position;
    const float targetDistance = baseToTarget.length();
    if (targetDistance <= kMathEpsilon)
        return false;

    const float restMaxReach = restUpperLength + restLowerLength;
    if (restMaxReach <= kMathEpsilon)
        return false;

    const float stretch = Clamp01(input.stretch);
    float stretchFactor = 1.0f;
    if (stretch > kMathEpsilon && targetDistance > restMaxReach) {
        const float fullStretchFactor = targetDistance / restMaxReach;
        stretchFactor = 1.0f + (fullStretchFactor - 1.0f) * stretch;
        hingeLocal.position = fkHingeLocal.position * stretchFactor;
        tipLocal.position = fkTipLocal.position * stretchFactor;
    }

    Transform baseObject = CombineTransforms(baseParent, baseLocal);
    Transform hingeObject = CombineTransforms(baseObject, hingeLocal);
    Transform tipObject = CombineTransforms(hingeObject, tipLocal);
    const float effectiveUpperLength =
        (hingeObject.position - baseObject.position).length();
    const float effectiveLowerLength =
        (tipObject.position - hingeObject.position).length();
    if (effectiveUpperLength <= kMathEpsilon ||
        effectiveLowerLength <= kMathEpsilon) {
        return false;
    }

    const Vec3 upperVector = hingeObject.position - baseObject.position;
    const Vec3 lowerVector = tipObject.position - hingeObject.position;
    const Vec3 hingeAxisObject = NormalizeOr(Rotate(hingeObject.rotation, hingeAxisLocal), {});
    clay::ext::behavior_library::TwoBoneGeometry::Solution geometry;
    if (!clay::ext::behavior_library::TwoBoneGeometry::Solve(upperVector, lowerVector, hingeAxisObject,
            baseToTarget, Clamp01(input.softIk)*restMaxReach*(1.0f-stretch), geometry))
        return false;
    const Quat aimDelta=geometry.aim;
    const float hingeAngle=geometry.hingeAngle;
    baseObject.rotation = (aimDelta * baseObject.rotation).normalized();
    hingeObject = CombineTransforms(baseObject, hingeLocal);

    const Vec3 aimedHingeAxis = Rotate(aimDelta, hingeAxisObject);
    const Quat hingeDelta =
        Quat::fromAxisAngle(aimedHingeAxis, hingeAngle).normalized();
    hingeObject.rotation = (hingeDelta * hingeObject.rotation).normalized();

    Transform ikBaseLocal = baseLocal;
    ikBaseLocal.rotation = ToLocalTransform(baseParent, baseObject).rotation;

    Transform ikHingeLocal = hingeLocal;
    ikHingeLocal.rotation = ToLocalTransform(baseObject, hingeObject).rotation;

    Transform ikTipLocal = tipLocal;
    ikTipLocal.rotation =
        (hingeObject.rotation.normalized().conjugated() *
         targetObject.rotation.normalized())
            .normalized();

    if (!IsFinite(ikBaseLocal) ||
        !IsFinite(ikHingeLocal) ||
        !IsFinite(ikTipLocal)) {
        return false;
    }

    output.baseLocal = ikBaseLocal;
    output.hingeLocal = ikHingeLocal;
    output.tipLocal = ikTipLocal;
    return true;
}

} // namespace clay::ext::behavior_library::TwoBoneIK
