#include "SplineIK.h"

#include <algorithm>
#include <cmath>

namespace clay::ext::behavior_library::SplineIK {
namespace {

constexpr uint32_t kSamplesPerSegment = 8u;

bool HasValidTransforms(const Transform* transforms, uint32_t count) {
    if (!transforms && count > 0)
        return false;
    for (uint32_t i = 0; i < count; ++i) {
        if (!IsFinite(transforms[i]))
            return false;
    }
    return true;
}

bool HasValidParameters(const float* parameters, uint32_t count) {
    if (!parameters && count > 0)
        return false;
    for (uint32_t i = 0; i < count; ++i) {
        if (!std::isfinite(parameters[i]))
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

bool HasMonotonicParameters(const float* parameters, uint32_t count) {
    if (!HasValidParameters(parameters, count))
        return false;
    for (uint32_t i = 1; i < count; ++i) {
        if (parameters[i] + 1.0e-6f < parameters[i - 1u])
            return false;
    }
    return true;
}

uint32_t ArcSampleCount(uint32_t controlCount) {
    return controlCount < 2u
        ? 0u
        : (controlCount - 1u) * kSamplesPerSegment + 1u;
}

float RestChainLength(const Input& input) {
    float length = 0.0f;
    for (uint32_t i = 1; i < input.jointCount; ++i) {
        length += input.restObjectTransforms[i].position.distance(
            input.restObjectTransforms[i - 1u].position);
    }
    return length;
}

Quat ControlDeltaRotation(const Input& input, uint32_t controlIndex) {
    const Transform& control = input.controlObjectTransforms[controlIndex];
    const Transform& bind = input.bindControlObjectTransforms[controlIndex];
    return (control.rotation.normalized() *
            bind.rotation.normalized().conjugated())
        .normalized();
}

uint32_t CurveDegree(uint32_t count) {
    return count > 1u ? std::min<uint32_t>(3u, count - 1u) : 0u;
}

float ClampedUniformKnot(uint32_t knotIndex,
                         uint32_t count,
                         uint32_t degree) {
    if (knotIndex <= degree)
        return 0.0f;
    if (knotIndex >= count)
        return 1.0f;
    return static_cast<float>(knotIndex - degree) /
           static_cast<float>(count - degree);
}

uint32_t KnotSpanForParameter(uint32_t count,
                              uint32_t degree,
                              float parameter) {
    if (count < 2u)
        return 0u;
    const float p = Clamp01(parameter);
    if (p >= 1.0f)
        return count - 1u;
    for (uint32_t i = degree; i < count; ++i) {
        if (p < ClampedUniformKnot(i + 1u, count, degree))
            return i;
    }
    return count - 1u;
}

uint32_t ControlSegmentIndexForParameter(const float* parameters,
                                         uint32_t count,
                                         float parameter) {
    if (count < 2)
        return 0;
    const float p = Clamp01(parameter);
    for (uint32_t i = 0; i + 1u < count; ++i) {
        if (p <= parameters[i + 1u] || i + 2u == count)
            return i;
    }
    return count - 2u;
}

Vec3 ControlTangentFallback(const Transform* cvTransforms,
                            const float* parameters,
                            uint32_t count,
                            float parameter) {
    const uint32_t index =
        ControlSegmentIndexForParameter(parameters, count, parameter);
    Vec3 tangent = cvTransforms[index + 1u].position - cvTransforms[index].position;
    if (tangent.lengthSq() > kMathEpsilon * kMathEpsilon)
        return tangent;
    for (uint32_t i = 1u; i < count; ++i) {
        tangent = cvTransforms[i].position - cvTransforms[i - 1u].position;
        if (tangent.lengthSq() > kMathEpsilon * kMathEpsilon)
            return tangent;
    }
    return {0.0f, 0.0f, 1.0f};
}

Vec3 CurvePositionAtParameter(const Transform* cvTransforms,
                              const float* parameters,
                              uint32_t count,
                              float parameter) {
    (void)parameters;
    if (count == 0)
        return {};
    if (count == 1)
        return cvTransforms[0].position;

    const uint32_t degree = CurveDegree(count);
    const uint32_t span =
        KnotSpanForParameter(count, degree, parameter);
    const float p = Clamp01(parameter);
    Vec3 work[4] = {};
    for (uint32_t i = 0; i <= degree; ++i)
        work[i] = cvTransforms[span - degree + i].position;

    for (uint32_t r = 1u; r <= degree; ++r) {
        for (int j = static_cast<int>(degree);
             j >= static_cast<int>(r);
             --j) {
            const uint32_t knotIndex =
                span - degree + static_cast<uint32_t>(j);
            const float left =
                ClampedUniformKnot(knotIndex, count, degree);
            const float right =
                ClampedUniformKnot(knotIndex + degree - r + 1u,
                                   count,
                                   degree);
            const float alpha = right - left > kMathEpsilon
                ? std::clamp((p - left) / (right - left), 0.0f, 1.0f)
                : 0.0f;
            work[j] = work[j - 1] * (1.0f - alpha) + work[j] * alpha;
        }
    }
    return work[degree];
}

Vec3 CurveTangentAtParameter(const Transform* cvTransforms,
                             const float* parameters,
                             uint32_t count,
                             float parameter) {
    if (count < 2)
        return {0.0f, 0.0f, 1.0f};

    const float p = Clamp01(parameter);
    const uint32_t degree = CurveDegree(count);
    const uint32_t span = KnotSpanForParameter(count, degree, p);
    // Evaluate the derivative B-spline from adjacent control differences.
    // Differencing sampled positions loses direction near coincident endpoints
    // and amplifies absolute-coordinate roundoff into unstable guide frames.
    Vec3 work[3] = {};
    for (uint32_t i = 0; i < degree; ++i) {
        const uint32_t index = span - degree + i;
        const float width = ClampedUniformKnot(index + degree + 1u, count, degree) -
                            ClampedUniformKnot(index + 1u, count, degree);
        work[i] = (cvTransforms[index + 1u].position - cvTransforms[index].position) *
                  (static_cast<float>(degree) / width);
    }
    for (uint32_t r = 1u; r < degree; ++r) {
        for (int j = static_cast<int>(degree) - 1; j >= static_cast<int>(r); --j) {
            const uint32_t knot = span - degree + static_cast<uint32_t>(j) + 1u;
            const float left = ClampedUniformKnot(knot, count, degree);
            const float right = ClampedUniformKnot(knot + degree - r, count, degree);
            const float alpha = right - left > kMathEpsilon
                ? std::clamp((p - left) / (right - left), 0.0f, 1.0f) : 0.0f;
            work[j] = work[j - 1] * (1.0f - alpha) + work[j] * alpha;
        }
    }
    return NormalizeOr(work[degree - 1u],
                       ControlTangentFallback(cvTransforms, parameters, count, p),
                       {0.0f, 0.0f, 1.0f});
}

Vec3 CurveVectorAtParameter(const Vec3* values,
                            uint32_t count,
                            float parameter) {
    if (count == 0u)
        return {};
    if (count == 1u)
        return values[0];

    const uint32_t degree = CurveDegree(count);
    const uint32_t span = KnotSpanForParameter(count, degree, parameter);
    const float p = Clamp01(parameter);
    Vec3 work[4] = {};
    for (uint32_t i = 0; i <= degree; ++i)
        work[i] = values[span - degree + i];

    for (uint32_t r = 1u; r <= degree; ++r) {
        for (int j = static_cast<int>(degree);
             j >= static_cast<int>(r);
             --j) {
            const uint32_t knotIndex =
                span - degree + static_cast<uint32_t>(j);
            const float left =
                ClampedUniformKnot(knotIndex, count, degree);
            const float right =
                ClampedUniformKnot(knotIndex + degree - r + 1u,
                                   count,
                                   degree);
            const float alpha = right - left > kMathEpsilon
                ? std::clamp((p - left) / (right - left), 0.0f, 1.0f)
                : 0.0f;
            work[j] = work[j - 1] * (1.0f - alpha) + work[j] * alpha;
        }
    }
    return work[degree];
}

Quat EulerRotation(Vec3 euler) {
    return Quat::fromEulerXYZ(euler).normalized();
}

Quat LerpRotation(Quat a, Quat b, float t) {
    a = a.normalized();
    b = b.normalized();
    if (a.dot(b) < 0.0f)
        b = {-b.x, -b.y, -b.z, -b.w};
    return Quat{a.x + (b.x - a.x) * t,
                a.y + (b.y - a.y) * t,
                a.z + (b.z - a.z) * t,
                a.w + (b.w - a.w) * t}
        .normalized();
}

Quat CurveRotationAtParameter(const Transform* transforms,
                              uint32_t count,
                              float parameter) {
    if (count == 0u)
        return Quat::identity();
    if (count == 1u)
        return transforms[0].rotation.normalized();

    const uint32_t degree = CurveDegree(count);
    const uint32_t span = KnotSpanForParameter(count, degree, parameter);
    const float p = Clamp01(parameter);
    Quat work[4] = {};
    for (uint32_t i = 0; i <= degree; ++i)
        work[i] = transforms[span - degree + i].rotation.normalized();

    for (uint32_t r = 1u; r <= degree; ++r) {
        for (int j = static_cast<int>(degree);
             j >= static_cast<int>(r);
             --j) {
            const uint32_t knotIndex =
                span - degree + static_cast<uint32_t>(j);
            const float left =
                ClampedUniformKnot(knotIndex, count, degree);
            const float right =
                ClampedUniformKnot(knotIndex + degree - r + 1u,
                                   count,
                                   degree);
            const float alpha = right - left > kMathEpsilon
                ? std::clamp((p - left) / (right - left), 0.0f, 1.0f)
                : 0.0f;
            work[j] = LerpRotation(work[j - 1], work[j], alpha);
        }
    }
    return work[degree].normalized();
}

bool HasEulerRotationField(const Input& input) {
    return input.controlEulerRotations &&
           input.bindControlEulerRotations &&
           input.controlCount > 0u;
}

Vec3 EulerDeltaAtParameter(const Input& input, float parameter) {
    Vec3 deltas[4] = {};
    if (input.controlCount <= 4u) {
        for (uint32_t i = 0; i < input.controlCount; ++i) {
            deltas[i] =
                input.controlEulerRotations[i] -
                input.bindControlEulerRotations[i];
        }
        return CurveVectorAtParameter(deltas, input.controlCount, parameter);
    }

    const uint32_t degree = CurveDegree(input.controlCount);
    const uint32_t span =
        KnotSpanForParameter(input.controlCount, degree, parameter);
    Vec3 work[4] = {};
    for (uint32_t i = 0; i <= degree; ++i) {
        const uint32_t controlIndex = span - degree + i;
        work[i] =
            input.controlEulerRotations[controlIndex] -
            input.bindControlEulerRotations[controlIndex];
    }

    const float p = Clamp01(parameter);
    for (uint32_t r = 1u; r <= degree; ++r) {
        for (int j = static_cast<int>(degree);
             j >= static_cast<int>(r);
             --j) {
            const uint32_t knotIndex =
                span - degree + static_cast<uint32_t>(j);
            const float left =
                ClampedUniformKnot(knotIndex, input.controlCount, degree);
            const float right =
                ClampedUniformKnot(knotIndex + degree - r + 1u,
                                   input.controlCount,
                                   degree);
            const float alpha = right - left > kMathEpsilon
                ? std::clamp((p - left) / (right - left), 0.0f, 1.0f)
                : 0.0f;
            work[j] = work[j - 1] * (1.0f - alpha) + work[j] * alpha;
        }
    }
    return work[degree];
}

Quat BindGuideRotationAtParameter(const Input& input, float parameter) {
    return CurveRotationAtParameter(input.bindControlObjectTransforms,
                                    input.controlCount,
                                    parameter);
}

Quat CurrentGuideRotationAtParameter(const Input& input, float parameter) {
    if (!HasEulerRotationField(input)) {
        return CurveRotationAtParameter(input.controlObjectTransforms,
                                        input.controlCount,
                                        parameter);
    }

    return (BindGuideRotationAtParameter(input, parameter) *
            EulerRotation(EulerDeltaAtParameter(input, parameter)))
        .normalized();
}

Quat FrameRotationFromTangentAndGuide(Vec3 tangent, Quat guideRotation) {
    const Vec3 aim = NormalizeOr(tangent, {1.0f, 0.0f, 0.0f});
    auto projectedGuideAxis = [aim](Vec3 axis) {
        return axis - aim * axis.dot(aim);
    };

    // Near parallel guide axes amplify control/tangent roundoff into arbitrary
    // roll; use the alternate guide before
    // normalizing an ill-conditioned projection (about 0.06 degrees).
    constexpr float kMinGuideProjectionSq = 1.0e-6f;
    Vec3 up = projectedGuideAxis(Rotate(guideRotation, {0.0f, 1.0f, 0.0f}));
    if (up.lengthSq() <= kMinGuideProjectionSq)
        up = projectedGuideAxis(Rotate(guideRotation, {0.0f, 0.0f, 1.0f}));
    if (up.lengthSq() <= kMinGuideProjectionSq) {
        const Vec3 fallback =
            std::abs(aim.y) < 0.9f ? Vec3{0.0f, 1.0f, 0.0f}
                                   : Vec3{0.0f, 0.0f, 1.0f};
        up = projectedGuideAxis(fallback);
    }
    up = NormalizeOr(up, {0.0f, 1.0f, 0.0f});

    const Vec3 side = NormalizeOr(aim.cross(up), {0.0f, 0.0f, 1.0f});
    up = NormalizeOr(side.cross(aim), up);

    Mat4 basis = Mat4::identity();
    basis.m[0] = aim.x;
    basis.m[1] = aim.y;
    basis.m[2] = aim.z;
    basis.m[4] = up.x;
    basis.m[5] = up.y;
    basis.m[6] = up.z;
    basis.m[8] = side.x;
    basis.m[9] = side.y;
    basis.m[10] = side.z;
    return Quat::fromMatrix(basis).normalized();
}

Transform CurveFrameFromGuide(const Transform* cvTransforms,
                              const float* parameters,
                              uint32_t count,
                              float parameter,
                              Quat guideRotation) {
    const float p = Clamp01(parameter);
    Transform frame;
    frame.position = CurvePositionAtParameter(cvTransforms, parameters, count, p);
    frame.rotation = FrameRotationFromTangentAndGuide(
        CurveTangentAtParameter(cvTransforms, parameters, count, p),
        guideRotation);
    frame.scale = {1.0f, 1.0f, 1.0f};
    return frame;
}

bool BuildArcLengthTable(const Transform* cvTransforms,
                         const float* parameters,
                         uint32_t count,
                         float* sampleParameters,
                         float* arcLengths,
                         uint32_t sampleCount,
                         float& length) {
    length = 0.0f;
    if (count < 2u || sampleCount == 0u)
        return false;

    uint32_t writeIndex = 0u;
    sampleParameters[writeIndex] = 0.0f;
    arcLengths[writeIndex] = 0.0f;
    ++writeIndex;

    Vec3 previous = CurvePositionAtParameter(cvTransforms, parameters, count, 0.0f);
    for (uint32_t segment = 0; segment + 1u < count; ++segment) {
        for (uint32_t sample = 1u; sample <= kSamplesPerSegment; ++sample) {
            const float t = static_cast<float>(sample) /
                            static_cast<float>(kSamplesPerSegment);
            const float parameter =
                parameters[segment] +
                (parameters[segment + 1u] - parameters[segment]) * t;
            const Vec3 current = CurvePositionAtParameter(
                cvTransforms,
                parameters,
                count,
                parameter);
            length += current.distance(previous);
            if (writeIndex >= sampleCount)
                return false;
            sampleParameters[writeIndex] = std::clamp(parameter, 0.0f, 1.0f);
            arcLengths[writeIndex] = length;
            ++writeIndex;
            previous = current;
        }
    }
    return writeIndex == sampleCount && std::isfinite(length);
}

float ParameterAtDistance(const float* sampleParameters,
                          const float* arcLengths,
                          uint32_t sampleCount,
                          float targetDistance) {
    if (sampleCount < 2u || targetDistance <= 0.0f)
        return 0.0f;

    if (targetDistance >= arcLengths[sampleCount - 1u])
        return 1.0f;

    uint32_t lo = 1u;
    uint32_t hi = sampleCount - 1u;
    while (lo < hi) {
        const uint32_t mid = lo + (hi - lo) / 2u;
        if (arcLengths[mid] < targetDistance)
            lo = mid + 1u;
        else
            hi = mid;
    }

    const uint32_t upper = lo;
    const uint32_t lower = upper - 1u;
    const float span = arcLengths[upper] - arcLengths[lower];
    const float alpha = span > kMathEpsilon
        ? (targetDistance - arcLengths[lower]) / span
        : 0.0f;
    return std::clamp(sampleParameters[lower] +
                          (sampleParameters[upper] -
                           sampleParameters[lower]) *
                              alpha,
                      0.0f,
                      1.0f);
}

Transform BindCurveFrameAt(const Input& input,
                           float parameter,
                           uint32_t jointIndex) {
    (void)jointIndex;
    const float p = Clamp01(parameter);
    return CurveFrameFromGuide(input.bindControlObjectTransforms,
                               input.controlParameters,
                               input.controlCount,
                               p,
                               BindGuideRotationAtParameter(input, p));
}

Transform CurrentCurveFrameAt(const Input& input,
                              float currentParameter,
                              float bindParameter,
                              uint32_t jointIndex) {
    (void)bindParameter;
    (void)jointIndex;
    const float currentP = Clamp01(currentParameter);
    return CurveFrameFromGuide(input.controlObjectTransforms,
                               input.controlParameters,
                               input.controlCount,
                               currentP,
                               CurrentGuideRotationAtParameter(input,
                                                               currentP));
}

bool WriteScratchObjectsAsLocals(const Input& input) {
    for (uint32_t i = 0; i < input.jointCount; ++i) {
        const Transform parent =
            i == 0 ? input.rootParentObject : input.scratchObjectTransforms[i - 1u];
        Transform local =
            ToLocalTransform(parent, input.scratchObjectTransforms[i]);
        local.scale = input.restLocalTransforms[i].scale;
        if (!IsFinite(local))
            return false;
        input.outputLocalTransforms[i] = local;
    }
    return true;
}

bool SolveRestPose(const Input& input) {
    for (uint32_t i = 0; i < input.jointCount; ++i)
        input.scratchObjectTransforms[i] = input.restObjectTransforms[i];
    return WriteScratchObjectsAsLocals(input);
}

bool SolveRigidSingleControl(const Input& input) {
    const Transform& control = input.controlObjectTransforms[0];
    const Transform& bind = input.bindControlObjectTransforms[0];
    const Quat deltaRotation = ControlDeltaRotation(input, 0);
    for (uint32_t i = 0; i < input.jointCount; ++i) {
        Transform object = input.restObjectTransforms[i];
        object.position =
            control.position +
            Rotate(deltaRotation,
                   input.restObjectTransforms[i].position - bind.position);
        object.rotation =
            (deltaRotation *
             input.restObjectTransforms[i].rotation.normalized())
                .normalized();
        object.scale = input.restObjectTransforms[i].scale;
        input.scratchObjectTransforms[i] = object;
    }
    return WriteScratchObjectsAsLocals(input);
}

bool SolveNoStretch(const Input& input,
                    float restLength,
                    float bindCurveLength,
                    float currentCurveLength,
                    uint32_t arcSampleCount) {
    Transform parentObject = input.rootParentObject;
    for (uint32_t i = 0; i < input.jointCount; ++i) {
        const float restDistance =
            std::clamp(Clamp01(input.jointParameters[i]) * restLength,
                       0.0f,
                       restLength);
        const float bindParameter =
            ParameterAtDistance(input.arcSampleParameters,
                                input.bindArcLengths,
                                arcSampleCount,
                                std::min(restDistance, bindCurveLength));
        const float currentParameter =
            ParameterAtDistance(input.arcSampleParameters,
                                input.currentArcLengths,
                                arcSampleCount,
                                std::min(restDistance, currentCurveLength));
        const Transform bindFrame =
            BindCurveFrameAt(input, bindParameter, i);
        const Transform currentFrame =
            CurrentCurveFrameAt(input, currentParameter, bindParameter, i);
        const Transform bindOffset =
            ToLocalTransform(bindFrame, input.restObjectTransforms[i]);
        const Transform desiredObject =
            CombineTransforms(currentFrame, bindOffset);

        Transform local = input.restLocalTransforms[i];
        if (i == 0) {
            local = ToLocalTransform(input.rootParentObject, desiredObject);
            local.scale = input.restLocalTransforms[i].scale;
            parentObject = CombineTransforms(input.rootParentObject, local);
        } else {
            local.rotation =
                (parentObject.rotation.normalized().conjugated() *
                 desiredObject.rotation.normalized())
                    .normalized();
            local.scale = input.restLocalTransforms[i].scale;
            parentObject = CombineTransforms(parentObject, local);
        }

        if (!IsFinite(local) || !IsFinite(parentObject))
            return false;
        input.outputLocalTransforms[i] = local;
        input.scratchObjectTransforms[i] = parentObject;
    }
    return true;
}

bool BlendStretchSolve(const Input& input, float stretch) {
    Transform parentStretch = input.rootParentObject;
    for (uint32_t i = 0; i < input.jointCount; ++i) {
        const float parameter = Clamp01(input.jointParameters[i]);
        const Transform bindFrame = BindCurveFrameAt(input, parameter, i);
        const Transform currentFrame =
            CurrentCurveFrameAt(input, parameter, parameter, i);
        const Transform bindOffset =
            ToLocalTransform(bindFrame, input.restObjectTransforms[i]);
        const Transform stretchObject =
            CombineTransforms(currentFrame, bindOffset);
        Transform stretchLocal =
            ToLocalTransform(parentStretch, stretchObject);
        stretchLocal.scale = input.restLocalTransforms[i].scale;

        Transform blendedLocal =
            BlendTransforms(input.outputLocalTransforms[i],
                            stretchLocal,
                            stretch);
        blendedLocal.scale = input.restLocalTransforms[i].scale;
        if (!IsFinite(stretchLocal) || !IsFinite(blendedLocal))
            return false;
        input.outputLocalTransforms[i] = blendedLocal;
        parentStretch = stretchObject;
    }
    return true;
}

} // namespace

bool Solve(const Input& input, Output& output) {
    output = {};
    if (!IsFinite(input.rootParentObject) ||
        input.jointCount < 2u ||
        !HasValidTransforms(input.restObjectTransforms, input.jointCount) ||
        !HasValidTransforms(input.restLocalTransforms, input.jointCount) ||
        !HasValidParameters(input.jointParameters, input.jointCount) ||
        !HasValidTransforms(input.controlObjectTransforms, input.controlCount) ||
        !HasValidTransforms(input.bindControlObjectTransforms, input.controlCount) ||
        (input.controlEulerRotations &&
         !HasValidVectors(input.controlEulerRotations, input.controlCount)) ||
        (input.bindControlEulerRotations &&
         !HasValidVectors(input.bindControlEulerRotations, input.controlCount)) ||
        ((input.controlEulerRotations == nullptr) !=
         (input.bindControlEulerRotations == nullptr)) ||
        !HasMonotonicParameters(input.controlParameters, input.controlCount) ||
        !input.outputLocalTransforms ||
        !input.scratchObjectTransforms ||
        !std::isfinite(input.stretch)) {
        return false;
    }

    const float restLength = RestChainLength(input);
    if (restLength <= kMathEpsilon)
        return false;

    if (input.controlCount == 0u) {
        if (!SolveRestPose(input))
            return false;
        output.jointCount = input.jointCount;
        output.solvedLength = restLength;
        return true;
    }

    if (input.controlCount == 1u) {
        if (!SolveRigidSingleControl(input))
            return false;
        output.jointCount = input.jointCount;
        output.solvedLength = restLength;
        return true;
    }

    const uint32_t arcSampleCount = ArcSampleCount(input.controlCount);
    if (!input.arcSampleParameters ||
        !input.bindArcLengths ||
        !input.currentArcLengths ||
        input.arcSampleCapacity < arcSampleCount) {
        return false;
    }

    float bindCurveLength = 0.0f;
    float solvedLength = 0.0f;
    if (!BuildArcLengthTable(input.bindControlObjectTransforms,
                             input.controlParameters,
                             input.controlCount,
                             input.arcSampleParameters,
                             input.bindArcLengths,
                             arcSampleCount,
                             bindCurveLength) ||
        !BuildArcLengthTable(input.controlObjectTransforms,
                             input.controlParameters,
                             input.controlCount,
                             input.arcSampleParameters,
                             input.currentArcLengths,
                             arcSampleCount,
                             solvedLength)) {
        return false;
    }

    bindCurveLength = std::max(bindCurveLength, kMathEpsilon);
    solvedLength = std::max(solvedLength, kMathEpsilon);
    if (!SolveNoStretch(input,
                        restLength,
                        bindCurveLength,
                        solvedLength,
                        arcSampleCount))
        return false;

    const float stretch = Clamp01(input.stretch);
    if (stretch > kMathEpsilon &&
        !BlendStretchSolve(input, stretch)) {
        return false;
    }

    output.jointCount = input.jointCount;
    output.solvedLength = solvedLength;
    return true;
}

} // namespace clay::ext::behavior_library::SplineIK
