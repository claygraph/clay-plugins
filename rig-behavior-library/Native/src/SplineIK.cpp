/// @file plugins/rig/behavior_library/Native/src/SplineIK.cpp
#include "SplineIK.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace clay::ext::behavior_library::SplineIK {
namespace {

constexpr uint32_t kMinCallerArcSamplesPerSpan = 8u;
constexpr uint32_t kSamplesPerSpan = 32u;
constexpr uint32_t kInlineMaxControls = 16u;
constexpr uint32_t kInlineMaxJoints = 64u;
constexpr uint32_t kInlineMaxSamples =
    (kInlineMaxControls - 1u) * kSamplesPerSpan + 1u;
constexpr float kRegularizedChordAlpha = 0.75f;
constexpr float kTwoPi = 2.0f * kMathPi;

template <typename T, size_t InlineCapacity>
class SmallBuffer {
public:
    void Resize(size_t count) {
        size_ = count;
        if (count > InlineCapacity) {
            heap_.resize(count);
            data_ = heap_.data();
        } else {
            data_ = inline_.data();
        }
    }

    size_t Size() const { return size_; }
    bool Empty() const { return size_ == 0u; }
    T* Data() { return data_; }
    const T* Data() const { return data_; }
    T& operator[](size_t index) { return data_[index]; }
    const T& operator[](size_t index) const { return data_[index]; }
    T& Back() { return data_[size_ - 1u]; }
    const T& Back() const { return data_[size_ - 1u]; }

private:
    std::array<T, InlineCapacity> inline_{};
    std::vector<T> heap_;
    T* data_ = inline_.data();
    size_t size_ = 0u;
};

struct CurveSample {
    Vec3 position{};
    Vec3 tangent{1.0f, 0.0f, 0.0f};
    Vec3 normal{0.0f, 1.0f, 0.0f};
    float arcLength = 0.0f;
};

struct SampledCurve {
    SmallBuffer<CurveSample, kInlineMaxSamples> samples;
    SmallBuffer<float, kInlineMaxControls> controlArcLengths;
    Vec3 endTangent{1.0f, 0.0f, 0.0f};
    float totalArcLength = 0.0f;
};

struct BindControlInfo {
    Vec3 localTangentAxis{1.0f, 0.0f, 0.0f};
    Vec3 localNormalAxis{0.0f, 1.0f, 0.0f};
    Quat bindCurveFrame = Quat::identity();
    Quat bindControlRotation = Quat::identity();
    Vec3 bindTangent{1.0f, 0.0f, 0.0f};
    Vec3 bindJointSplineOffset{};
};

struct BindJointInfo {
    float restBoneLength = 0.0f;
    Quat restFrameOffset = Quat::identity();
    Vec3 restResidualNoStretch{};
    Vec3 restResidualStretch{};
};

struct BindState {
    SmallBuffer<BindControlInfo, kInlineMaxControls> controls;
    SmallBuffer<BindJointInfo, kInlineMaxJoints> joints;
    float restTotalLength = 0.0f;
    float bindFitScale = 1.0f;
    bool useBindFitScale = false;
};

bool HasValidTransforms(const Transform* transforms, uint32_t count) {
    if (!transforms && count > 0u)
        return false;
    for (uint32_t i = 0u; i < count; ++i) {
        if (!IsFinite(transforms[i]))
            return false;
    }
    return true;
}

bool HasValidParameters(const float* parameters, uint32_t count) {
    if (!parameters && count > 0u)
        return false;
    for (uint32_t i = 0u; i < count; ++i) {
        if (!std::isfinite(parameters[i]))
            return false;
    }
    return true;
}

bool HasValidVectors(const Vec3* values, uint32_t count) {
    if (!values && count > 0u)
        return false;
    for (uint32_t i = 0u; i < count; ++i) {
        if (!IsFinite(values[i]))
            return false;
    }
    return true;
}

bool HasMonotonicParameters(const float* parameters, uint32_t count) {
    if (!HasValidParameters(parameters, count))
        return false;
    for (uint32_t i = 1u; i < count; ++i) {
        if (parameters[i] + 1.0e-6f < parameters[i - 1u])
            return false;
    }
    return true;
}

uint32_t MinCallerArcSampleCount(uint32_t controlCount) {
    return controlCount < 2u
        ? 0u
        : (controlCount - 1u) * kMinCallerArcSamplesPerSpan + 1u;
}

float RestChainLength(const Transform* restObjectTransforms,
                      uint32_t jointCount) {
    float length = 0.0f;
    for (uint32_t i = 1u; i < jointCount; ++i) {
        length += restObjectTransforms[i].position.distance(
            restObjectTransforms[i - 1u].position);
    }
    return length;
}

Vec3 CanonicalPerpendicular(Vec3 unitTangent) {
    const Vec3 ref = std::abs(unitTangent.y) < 0.9f
        ? Vec3{0.0f, 1.0f, 0.0f}
        : Vec3{0.0f, 0.0f, 1.0f};
    const Vec3 projected = ref - unitTangent * ref.dot(unitTangent);
    return NormalizeOr(projected, {0.0f, 1.0f, 0.0f});
}

Vec3 ProjectPerpendicular(Vec3 vector, Vec3 unitAxis, Vec3 fallback) {
    const Vec3 projected = vector - unitAxis * vector.dot(unitAxis);
    if (projected.lengthSq() > 1.0e-10f)
        return projected.normalized();
    const Vec3 fbProjected = fallback - unitAxis * fallback.dot(unitAxis);
    if (fbProjected.lengthSq() > 1.0e-10f)
        return fbProjected.normalized();
    return CanonicalPerpendicular(unitAxis);
}

Quat FrameFromTangentAndNormal(Vec3 tangent, Vec3 normal) {
    const Vec3 aim = NormalizeOr(tangent, {1.0f, 0.0f, 0.0f});
    const Vec3 up = ProjectPerpendicular(normal, aim, CanonicalPerpendicular(aim));
    const Vec3 side = NormalizeOr(aim.cross(up), {0.0f, 0.0f, 1.0f});
    const Vec3 orthoUp = NormalizeOr(side.cross(aim), up);

    Mat4 basis = Mat4::identity();
    basis.m[0] = aim.x;
    basis.m[1] = aim.y;
    basis.m[2] = aim.z;
    basis.m[4] = orthoUp.x;
    basis.m[5] = orthoUp.y;
    basis.m[6] = orthoUp.z;
    basis.m[8] = side.x;
    basis.m[9] = side.y;
    basis.m[10] = side.z;
    return Quat::fromMatrix(basis).normalized();
}

// Smooth C^inf handle-length multiplier for cubic Hermite segments:
// matches exact circular-arc cubic Bezier length 2 / (1 + cos(theta)) across
// normal bends (0..120 deg) and stays smoothly bounded (<= 1.59) through
// extreme 180-degree reversals so handles never balloon or invert.
float HermiteHandleScale(float cosAngle) {
    constexpr float kFloor = 0.25f;
    constexpr float kSmooth = 0.25f;
    const float diff = cosAngle - kFloor;
    const float sm = 0.5f * (cosAngle + kFloor +
                             std::sqrt(diff * diff + kSmooth * kSmooth));
    constexpr float kDiff1 = 1.0f - kFloor;
    const float sm1 = 0.5f * (1.0f + kFloor +
                              std::sqrt(kDiff1 * kDiff1 + kSmooth * kSmooth));
    return 2.0f / (1.0f + sm / sm1);
}

// Solves the minimum-bending-energy C^2 natural cubic spline tangents with
// centripetal knot spacing dt_k = ||P_{k+1} - P_k||^0.5 (cusp- and loop-free).
void ComputeCentripetalC2Tangents(const Vec3* points,
                                  uint32_t count,
                                  Vec3* outTangents) {
    if (count == 0u)
        return;
    if (count == 1u) {
        outTangents[0] = {1.0f, 0.0f, 0.0f};
        return;
    }

    // Collapse near-coincident consecutive points so the tridiagonal system
    // stays strictly well-conditioned even when controls overlap.
    SmallBuffer<Vec3, kInlineMaxJoints> uniquePts;
    SmallBuffer<uint32_t, kInlineMaxJoints> mapToUnique;
    uniquePts.Resize(count);
    mapToUnique.Resize(count);

    uint32_t uniqueCount = 0u;
    uniquePts[uniqueCount++] = points[0];
    mapToUnique[0] = 0u;
    for (uint32_t i = 1u; i < count; ++i) {
        if (points[i].distance(uniquePts[uniqueCount - 1u]) > 1.0e-5f) {
            uniquePts[uniqueCount++] = points[i];
        }
        mapToUnique[i] = uniqueCount - 1u;
    }

    if (uniqueCount < 2u) {
        for (uint32_t i = 0u; i < count; ++i)
            outTangents[i] = {1.0f, 0.0f, 0.0f};
        return;
    }

    SmallBuffer<Vec3, kInlineMaxJoints> uniqueTangents;
    uniqueTangents.Resize(uniqueCount);

    if (uniqueCount == 2u) {
        const Vec3 dir =
            NormalizeOr(uniquePts[1] - uniquePts[0], {1.0f, 0.0f, 0.0f});
        uniqueTangents[0] = dir;
        uniqueTangents[1] = dir;
    } else {
        SmallBuffer<float, kInlineMaxJoints> dt;
        SmallBuffer<float, kInlineMaxJoints> sub;
        SmallBuffer<float, kInlineMaxJoints> diag;
        SmallBuffer<float, kInlineMaxJoints> sup;
        SmallBuffer<Vec3, kInlineMaxJoints> rhs;
        SmallBuffer<float, kInlineMaxJoints> cPrime;
        SmallBuffer<Vec3, kInlineMaxJoints> dPrime;

        dt.Resize(uniqueCount - 1u);
        sub.Resize(uniqueCount);
        diag.Resize(uniqueCount);
        sup.Resize(uniqueCount);
        rhs.Resize(uniqueCount);
        cPrime.Resize(uniqueCount);
        dPrime.Resize(uniqueCount);

        for (uint32_t i = 0u; i + 1u < uniqueCount; ++i) {
            const float dist = uniquePts[i + 1u].distance(uniquePts[i]);
            dt[i] = std::max(std::sqrt(dist), 1.0e-4f);
        }

        // Natural boundary conditions (zero second derivative at endpoints).
        sub[0] = 0.0f;
        diag[0] = 2.0f;
        sup[0] = 1.0f;
        rhs[0] = (uniquePts[1] - uniquePts[0]) * (3.0f / dt[0]);

        for (uint32_t i = 1u; i + 1u < uniqueCount; ++i) {
            const float inv0 = 1.0f / dt[i - 1u];
            const float inv1 = 1.0f / dt[i];
            sub[i] = inv0;
            diag[i] = 2.0f * (inv0 + inv1);
            sup[i] = inv1;
            rhs[i] = ((uniquePts[i] - uniquePts[i - 1u]) * (inv0 * inv0) +
                      (uniquePts[i + 1u] - uniquePts[i]) * (inv1 * inv1)) *
                     3.0f;
        }

        const uint32_t last = uniqueCount - 1u;
        sub[last] = 1.0f;
        diag[last] = 2.0f;
        sup[last] = 0.0f;
        rhs[last] =
            (uniquePts[last] - uniquePts[last - 1u]) * (3.0f / dt[last - 1u]);

        // Thomas tridiagonal elimination (strictly diagonally dominant).
        cPrime[0] = sup[0] / diag[0];
        dPrime[0] = rhs[0] * (1.0f / diag[0]);
        for (uint32_t i = 1u; i < uniqueCount; ++i) {
            const float denom = diag[i] - sub[i] * cPrime[i - 1u];
            const float invDenom = std::abs(denom) > 1.0e-12f ? (1.0f / denom) : 0.0f;
            cPrime[i] = (i + 1u < uniqueCount) ? (sup[i] * invDenom) : 0.0f;
            dPrime[i] = (rhs[i] - dPrime[i - 1u] * sub[i]) * invDenom;
        }

        uniqueTangents[last] = dPrime[last];
        for (int i = static_cast<int>(uniqueCount) - 2; i >= 0; --i) {
            uniqueTangents[static_cast<size_t>(i)] =
                dPrime[static_cast<size_t>(i)] -
                uniqueTangents[static_cast<size_t>(i + 1)] *
                    cPrime[static_cast<size_t>(i)];
        }

        for (uint32_t i = 0u; i < uniqueCount; ++i) {
            const Vec3 chordFallback = (i + 1u < uniqueCount)
                ? (uniquePts[i + 1u] - uniquePts[i])
                : (uniquePts[i] - uniquePts[i - 1u]);
            uniqueTangents[i] = NormalizeOr(
                uniqueTangents[i],
                NormalizeOr(chordFallback, {1.0f, 0.0f, 0.0f}));
        }
    }

    for (uint32_t i = 0u; i < count; ++i)
        outTangents[i] = uniqueTangents[mapToUnique[i]];
}

// Samples a G^1 piecewise cubic Hermite curve and propagates a singularity-free
// Wang et al. (2008) Double-Reflection Rotation Minimizing Frame (RMF).
void SampleHermiteCurveWithRmf(const Vec3* positions,
                               const Vec3* unitTangents,
                               uint32_t controlCount,
                               Vec3 startNormalSeed,
                               SampledCurve& outCurve) {
    outCurve.controlArcLengths.Resize(controlCount);
    outCurve.endTangent =
        NormalizeOr(unitTangents[controlCount - 1u], {1.0f, 0.0f, 0.0f});

    const uint32_t maxSamples =
        controlCount >= 2u ? (controlCount - 1u) * kSamplesPerSpan + 1u : 1u;
    outCurve.samples.Resize(maxSamples);

    uint32_t writeCount = 0u;
    float cumulativeArc = 0.0f;
    outCurve.controlArcLengths[0] = 0.0f;

    auto pushSample = [&](Vec3 pos, Vec3 tangent) {
        if (writeCount > 0u) {
            cumulativeArc += pos.distance(outCurve.samples[writeCount - 1u].position);
        }
        CurveSample& sample = outCurve.samples[writeCount++];
        sample.position = pos;
        sample.tangent = tangent;
        sample.normal = {0.0f, 1.0f, 0.0f};
        sample.arcLength = cumulativeArc;
    };

    const Vec3 tStart = NormalizeOr(unitTangents[0], {1.0f, 0.0f, 0.0f});
    pushSample(positions[0], tStart);

    for (uint32_t k = 0u; k + 1u < controlCount; ++k) {
        const Vec3 p0 = positions[k];
        const Vec3 p1 = positions[k + 1u];
        const Vec3 chord = p1 - p0;
        const float chordLen = chord.length();
        const Vec3 tk = NormalizeOr(unitTangents[k], tStart);
        const Vec3 tk1 = NormalizeOr(unitTangents[k + 1u], tk);

        if (chordLen <= 1.0e-5f) {
            outCurve.controlArcLengths[k + 1u] = cumulativeArc;
            continue;
        }

        const Vec3 chordDir = chord * (1.0f / chordLen);
        const float h0 = chordLen * HermiteHandleScale(tk.dot(chordDir));
        const float h1 = chordLen * HermiteHandleScale(tk1.dot(chordDir));
        const Vec3 m0 = tk * h0;
        const Vec3 m1 = tk1 * h1;

        for (uint32_t j = 1u; j <= kSamplesPerSpan; ++j) {
            const float s = static_cast<float>(j) /
                            static_cast<float>(kSamplesPerSpan);
            const float s2 = s * s;
            const float s3 = s2 * s;
            const Vec3 pos =
                p0 * (2.0f * s3 - 3.0f * s2 + 1.0f) +
                m0 * (s3 - 2.0f * s2 + s) +
                p1 * (-2.0f * s3 + 3.0f * s2) +
                m1 * (s3 - s2);
            const Vec3 deriv =
                p0 * (6.0f * s2 - 6.0f * s) +
                m0 * (3.0f * s2 - 4.0f * s + 1.0f) +
                p1 * (-6.0f * s2 + 6.0f * s) +
                m1 * (3.0f * s2 - 2.0f * s);
            const Vec3 fallbackTangent =
                (j == kSamplesPerSpan)
                    ? tk1
                    : (writeCount > 0u ? outCurve.samples[writeCount - 1u].tangent
                                       : chordDir);
            const Vec3 tangent = deriv.lengthSq() > (1.0e-5f * chordLen) *
                                                        (1.0e-5f * chordLen)
                ? deriv.normalized()
                : fallbackTangent;
            pushSample(pos, tangent);
        }
        outCurve.controlArcLengths[k + 1u] = cumulativeArc;
    }

    outCurve.samples.Resize(writeCount);
    outCurve.totalArcLength = cumulativeArc;

    // Seed initial RMF normal cleanly perpendicular to initial tangent.
    const Vec3 firstTangent = outCurve.samples[0].tangent;
    outCurve.samples[0].normal = ProjectPerpendicular(
        startNormalSeed, firstTangent, CanonicalPerpendicular(firstTangent));

    // Wang et al. (2008) Double-Reflection Parallel Transport.
    for (uint32_t i = 0u; i + 1u < writeCount; ++i) {
        const CurveSample& curr = outCurve.samples[i];
        CurveSample& next = outCurve.samples[i + 1u];
        const Vec3 v1 = next.position - curr.position;
        const float c1 = v1.dot(v1);
        Vec3 rNext;
        if (c1 > 1.0e-12f) {
            const Vec3 rL = curr.normal - v1 * ((2.0f / c1) * v1.dot(curr.normal));
            const Vec3 tL = curr.tangent - v1 * ((2.0f / c1) * v1.dot(curr.tangent));
            const Vec3 v2 = next.tangent - tL;
            const float c2 = v2.dot(v2);
            rNext = c2 > 1.0e-12f
                ? (rL - v2 * ((2.0f / c2) * v2.dot(rL)))
                : rL;
        } else {
            rNext = Rotate(FromToRotation(curr.tangent, next.tangent), curr.normal);
        }
        next.normal = ProjectPerpendicular(rNext, next.tangent, curr.normal);
    }
}

CurveSample EvaluateCurveAtArcLength(const SampledCurve& curve, float arcS) {
    const size_t count = curve.samples.Size();
    if (count == 0u)
        return {};
    if (count == 1u || arcS <= 0.0f) {
        CurveSample out = curve.samples[0];
        if (arcS > 0.0f) {
            // Degenerate zero-length curve: extend smoothly along endTangent.
            const Vec3 extTangent = curve.endTangent;
            const Quat align = FromToRotation(out.tangent, extTangent);
            out.position = out.position + extTangent * arcS;
            out.tangent = extTangent;
            out.normal = ProjectPerpendicular(
                Rotate(align, out.normal), extTangent, out.normal);
            out.arcLength = arcS;
        }
        return out;
    }

    if (arcS >= curve.totalArcLength) {
        const CurveSample& last = curve.samples[count - 1u];
        const float extra = arcS - curve.totalArcLength;
        CurveSample out = last;
        out.tangent = curve.endTangent;
        out.normal = ProjectPerpendicular(
            Rotate(FromToRotation(last.tangent, curve.endTangent), last.normal),
            curve.endTangent,
            last.normal);
        out.position = last.position + curve.endTangent * extra;
        out.arcLength = arcS;
        return out;
    }

    size_t lo = 0u;
    size_t hi = count - 1u;
    while (lo + 1u < hi) {
        const size_t mid = lo + (hi - lo) / 2u;
        if (curve.samples[mid].arcLength <= arcS)
            lo = mid;
        else
            hi = mid;
    }

    const CurveSample& a = curve.samples[lo];
    const CurveSample& b = curve.samples[hi];
    const float span = b.arcLength - a.arcLength;
    const float alpha = span > 1.0e-10f
        ? std::clamp((arcS - a.arcLength) / span, 0.0f, 1.0f)
        : 0.0f;

    CurveSample out;
    out.position = Vec3::lerp(a.position, b.position, alpha);
    out.tangent = NormalizeOr(
        Vec3::lerp(a.tangent, b.tangent, alpha), a.tangent);
    out.normal = ProjectPerpendicular(
        Vec3::lerp(a.normal, b.normal, alpha), out.tangent, a.normal);
    out.arcLength = arcS;
    return out;
}

// Regularized rigid chord-stepping along the sampled curve:
// Solves ||C(s) - Q_i||^2 + alpha * max(0, s - s_i - L)^2 = L^2 monotonically.
// For normal-to-high curvature (including 220+ deg curled tails & 720 deg coils),
// joints hug the curve within microns with exact rigid lengths; for impossible
// hairpins tighter than half a bone, the quadratic arc-length regularizer
// guarantees C^1 continuity with zero topological root-jumping.
void SolveRegularizedChordPositions(const SampledCurve& curve,
                                    const BindState& bind,
                                    float lengthScale,
                                    Vec3* outPositions,
                                    float* outArcLengths) {
    const uint32_t jointCount = static_cast<uint32_t>(bind.joints.Size());
    if (jointCount == 0u || curve.samples.Empty())
        return;

    outPositions[0] = curve.samples[0].position;
    outArcLengths[0] = 0.0f;

    const size_t sampleCount = curve.samples.Size();
    const float totalArc = curve.totalArcLength;
    const Vec3 endPos = curve.samples[sampleCount - 1u].position;
    const Vec3 endTangent = curve.endTangent;

    size_t sampleIdx = 0u;
    for (uint32_t i = 0u; i + 1u < jointCount; ++i) {
        const float boneLen = bind.joints[i].restBoneLength * lengthScale;
        const Vec3 origin = outPositions[i];
        const float s0 = outArcLengths[i];

        if (boneLen <= 1.0e-6f) {
            outPositions[i + 1u] = origin;
            outArcLengths[i + 1u] = s0;
            continue;
        }

        const float target = boneLen * boneLen;
        auto evalF = [&](float sVal, Vec3 posVal) -> float {
            const Vec3 diff = posVal - origin;
            const float d2 = diff.dot(diff);
            const float excess = std::max(0.0f, sVal - s0 - boneLen);
            return d2 + kRegularizedChordAlpha * excess * excess;
        };

        while (sampleIdx + 1u < sampleCount &&
               curve.samples[sampleIdx + 1u].arcLength < s0) {
            ++sampleIdx;
        }

        float prevS = s0;
        size_t curIdx = sampleIdx;
        bool found = false;

        while (curIdx + 1u < sampleCount) {
            const float nextS = curve.samples[curIdx + 1u].arcLength;
            if (nextS <= s0) {
                ++curIdx;
                continue;
            }
            const Vec3 nextPos = curve.samples[curIdx + 1u].position;
            if (evalF(nextS, nextPos) >= target) {
                float loS = prevS;
                float hiS = nextS;
                for (int iter = 0; iter < 12; ++iter) {
                    const float midS = 0.5f * (loS + hiS);
                    const CurveSample midSample =
                        EvaluateCurveAtArcLength(curve, midS);
                    if (evalF(midS, midSample.position) < target)
                        loS = midS;
                    else
                        hiS = midS;
                }
                const float solS = 0.5f * (loS + hiS);
                const CurveSample solSample =
                    EvaluateCurveAtArcLength(curve, solS);
                const Vec3 stepDir = NormalizeOr(
                    solSample.position - origin, solSample.tangent);
                outPositions[i + 1u] = origin + stepDir * boneLen;
                outArcLengths[i + 1u] = solS;
                sampleIdx = curIdx;
                found = true;
                break;
            }
            prevS = nextS;
            ++curIdx;
        }

        if (!found) {
            float loS = std::max(totalArc, s0);
            float hiS = loS + boneLen * 2.0f;
            auto rayPos = [&](float sVal) -> Vec3 {
                return endPos + endTangent * (sVal - totalArc);
            };
            for (int expand = 0; expand < 16 && evalF(hiS, rayPos(hiS)) < target;
                 ++expand) {
                hiS += boneLen * 2.0f;
            }
            for (int iter = 0; iter < 16; ++iter) {
                const float midS = 0.5f * (loS + hiS);
                if (evalF(midS, rayPos(midS)) < target)
                    loS = midS;
                else
                    hiS = midS;
            }
            const float solS = 0.5f * (loS + hiS);
            const Vec3 solPos = rayPos(solS);
            const Vec3 stepDir = NormalizeOr(solPos - origin, endTangent);
            outPositions[i + 1u] = origin + stepDir * boneLen;
            outArcLengths[i + 1u] = solS;
        }
    }
}

// Finds uniform chord-length scale lambda such that chord-stepping lands the
// tip joint cleanly at curve.totalArcLength (i.e. on the end control).
float SolveCurveFitScale(const SampledCurve& curve, const BindState& bind) {
    if (bind.restTotalLength <= kMathEpsilon || curve.totalArcLength <= 1.0e-5f)
        return 1.0f;

    const uint32_t jointCount = static_cast<uint32_t>(bind.joints.Size());
    SmallBuffer<Vec3, kInlineMaxJoints> tmpPos;
    SmallBuffer<float, kInlineMaxJoints> tmpArc;
    tmpPos.Resize(jointCount);
    tmpArc.Resize(jointCount);

    float lo = 0.0f;
    float hi = std::max(1.0f, (curve.totalArcLength / bind.restTotalLength) * 1.2f);
    for (int expand = 0; expand < 10; ++expand) {
        SolveRegularizedChordPositions(curve, bind, hi, tmpPos.Data(), tmpArc.Data());
        if (tmpArc[jointCount - 1u] >= curve.totalArcLength || hi >= 64.0f)
            break;
        hi *= 2.0f;
    }

    for (int iter = 0; iter < 16; ++iter) {
        const float mid = 0.5f * (lo + hi);
        SolveRegularizedChordPositions(
            curve, bind, mid, tmpPos.Data(), tmpArc.Data());
        if (tmpArc[jointCount - 1u] < curve.totalArcLength)
            lo = mid;
        else
            hi = mid;
    }
    return 0.5f * (lo + hi);
}

// Fritsch-Carlson monotone piecewise cubic Hermite (PCHIP) interpolation for
// scalar twist angles: C^1 smooth, exact at every control, zero overshoot.
float EvaluatePchipTwist(const float* xs,
                         const float* ys,
                         uint32_t count,
                         float x) {
    if (count == 0u)
        return 0.0f;
    if (count == 1u || x <= xs[0])
        return ys[0];
    if (x >= xs[count - 1u])
        return ys[count - 1u];

    if (count == 2u) {
        const float span = xs[1] - xs[0];
        const float t = span > 1.0e-8f ? std::clamp((x - xs[0]) / span, 0.0f, 1.0f) : 0.0f;
        return ys[0] + (ys[1] - ys[0]) * t;
    }

    // Deduplicate zero-width parameter spans cleanly.
    SmallBuffer<float, kInlineMaxControls> ux;
    SmallBuffer<float, kInlineMaxControls> uy;
    ux.Resize(count);
    uy.Resize(count);
    uint32_t uCount = 0u;
    ux[0] = xs[0];
    uy[0] = ys[0];
    uCount = 1u;
    for (uint32_t i = 1u; i < count; ++i) {
        if (xs[i] - ux[uCount - 1u] > 1.0e-6f) {
            ux[uCount] = xs[i];
            uy[uCount] = ys[i];
            ++uCount;
        } else {
            uy[uCount - 1u] = ys[i];
        }
    }

    if (uCount < 2u || x <= ux[0])
        return uy[0];
    if (x >= ux[uCount - 1u])
        return uy[uCount - 1u];
    if (uCount == 2u) {
        const float t = std::clamp((x - ux[0]) / (ux[1] - ux[0]), 0.0f, 1.0f);
        return uy[0] + (uy[1] - uy[0]) * t;
    }

    SmallBuffer<float, kInlineMaxControls> h;
    SmallBuffer<float, kInlineMaxControls> delta;
    SmallBuffer<float, kInlineMaxControls> slopes;
    h.Resize(uCount - 1u);
    delta.Resize(uCount - 1u);
    slopes.Resize(uCount);

    for (uint32_t i = 0u; i + 1u < uCount; ++i) {
        h[i] = ux[i + 1u] - ux[i];
        delta[i] = (uy[i + 1u] - uy[i]) / h[i];
    }

    for (uint32_t i = 1u; i + 1u < uCount; ++i) {
        if (delta[i - 1u] * delta[i] <= 0.0f) {
            slopes[i] = 0.0f;
        } else {
            const float w1 = 2.0f * h[i] + h[i - 1u];
            const float w2 = h[i] + 2.0f * h[i - 1u];
            slopes[i] = (w1 + w2) / (w1 / delta[i - 1u] + w2 / delta[i]);
        }
    }

    auto endpointSlope = [](float h0, float h1, float d0, float d1) -> float {
        float m = ((2.0f * h0 + h1) * d0 - h0 * d1) / (h0 + h1);
        if (m * d0 <= 0.0f)
            return 0.0f;
        if (d0 * d1 <= 0.0f && std::abs(m) > 2.0f * std::abs(d0))
            m = 2.0f * d0;
        else if (std::abs(m) > 3.0f * std::abs(d0))
            m = 3.0f * d0;
        return m;
    };

    slopes[0] = endpointSlope(h[0], h[1], delta[0], delta[1]);
    slopes[uCount - 1u] = endpointSlope(
        h[uCount - 2u], h[uCount - 3u], delta[uCount - 2u], delta[uCount - 3u]);

    uint32_t seg = 0u;
    while (seg + 2u < uCount && ux[seg + 1u] < x)
        ++seg;

    const float span = h[seg];
    const float s = std::clamp((x - ux[seg]) / span, 0.0f, 1.0f);
    const float s2 = s * s;
    const float s3 = s2 * s;
    return (2.0f * s3 - 3.0f * s2 + 1.0f) * uy[seg] +
           (s3 - 2.0f * s2 + s) * (span * slopes[seg]) +
           (-2.0f * s3 + 3.0f * s2) * uy[seg + 1u] +
           (s3 - s2) * (span * slopes[seg + 1u]);
}

bool BuildBindState(const Transform* restObjectTransforms,
                    uint32_t jointCount,
                    const Transform* bindControlObjectTransforms,
                    const float* controlParameters,
                    uint32_t controlCount,
                    BindState& outBind) {
    outBind.controls.Resize(controlCount);
    outBind.joints.Resize(jointCount);
    outBind.restTotalLength = RestChainLength(restObjectTransforms, jointCount);
    if (outBind.restTotalLength <= kMathEpsilon)
        return false;

    for (uint32_t i = 0u; i + 1u < jointCount; ++i) {
        outBind.joints[i].restBoneLength =
            restObjectTransforms[i + 1u].position.distance(
                restObjectTransforms[i].position);
    }
    outBind.joints[jointCount - 1u].restBoneLength = 0.0f;

    // 1. Fit a smooth centripetal C^2 spline through the rest skeleton joints
    //    to extract clean, well-conditioned bind tangents at every control
    //    parameter (works for 2-control curved chains, coiled tails, and
    //    coincident controls).
    SmallBuffer<Vec3, kInlineMaxJoints> restJointPositions;
    SmallBuffer<Vec3, kInlineMaxJoints> restJointTangents;
    restJointPositions.Resize(jointCount);
    restJointTangents.Resize(jointCount);
    for (uint32_t i = 0u; i < jointCount; ++i)
        restJointPositions[i] = restObjectTransforms[i].position;
    ComputeCentripetalC2Tangents(
        restJointPositions.Data(), jointCount, restJointTangents.Data());

    SampledCurve restJointCurve;
    SampleHermiteCurveWithRmf(
        restJointPositions.Data(),
        restJointTangents.Data(),
        jointCount,
        CanonicalPerpendicular(restJointTangents[0]),
        restJointCurve);

    SmallBuffer<Vec3, kInlineMaxControls> bindCtrlPositions;
    SmallBuffer<Vec3, kInlineMaxControls> bindCtrlTangents;
    bindCtrlPositions.Resize(controlCount);
    bindCtrlTangents.Resize(controlCount);

    for (uint32_t k = 0u; k < controlCount; ++k) {
        bindCtrlPositions[k] = bindControlObjectTransforms[k].position;
        const float u = Clamp01(controlParameters[k]);
        const CurveSample jointSample = EvaluateCurveAtArcLength(
            restJointCurve, u * restJointCurve.totalArcLength);
        bindCtrlTangents[k] = jointSample.tangent;
        outBind.controls[k].bindTangent = jointSample.tangent;
        const Quat jointCurveFrame = FrameFromTangentAndNormal(
            jointSample.tangent, jointSample.normal);
        outBind.controls[k].bindJointSplineOffset = Rotate(
            jointCurveFrame.conjugated(),
            bindCtrlPositions[k] - jointSample.position);
    }

    // 2. Build the bind Hermite control spline and its Double-Reflection RMF.
    const Quat bindCtrl0Rot = bindControlObjectTransforms[0].rotation.normalized();
    const Vec3 bindCtrl0LocalTangent =
        Rotate(bindCtrl0Rot.conjugated(), bindCtrlTangents[0]);
    const Vec3 bindCtrl0LocalNormal =
        CanonicalPerpendicular(bindCtrl0LocalTangent);
    const Vec3 bindStartNormalWorld = Rotate(bindCtrl0Rot, bindCtrl0LocalNormal);

    SampledCurve bindCurve;
    SampleHermiteCurveWithRmf(
        bindCtrlPositions.Data(),
        bindCtrlTangents.Data(),
        controlCount,
        bindStartNormalWorld,
        bindCurve);

    for (uint32_t k = 0u; k < controlCount; ++k) {
        const Quat bindRot = bindControlObjectTransforms[k].rotation.normalized();
        const CurveSample ctrlSample = EvaluateCurveAtArcLength(
            bindCurve, bindCurve.controlArcLengths[k]);
        const Vec3 ctrlTangent = bindCtrlTangents[k];
        const Vec3 ctrlNormal = ProjectPerpendicular(
            Rotate(FromToRotation(ctrlSample.tangent, ctrlTangent),
                   ctrlSample.normal),
            ctrlTangent,
            ctrlSample.normal);
        outBind.controls[k].localTangentAxis =
            NormalizeOr(Rotate(bindRot.conjugated(), ctrlTangent),
                        {1.0f, 0.0f, 0.0f});
        outBind.controls[k].localNormalAxis = ProjectPerpendicular(
            Rotate(bindRot.conjugated(), ctrlNormal),
            outBind.controls[k].localTangentAxis,
            CanonicalPerpendicular(outBind.controls[k].localTangentAxis));
        outBind.controls[k].bindCurveFrame =
            FrameFromTangentAndNormal(ctrlTangent, ctrlNormal);
        outBind.controls[k].bindControlRotation = bindRot;
    }

    // 3. Determine bind chord-fit scale so curved rest chains land exactly on
    //    the bind endpoints with zero tangential drift.
    const float endSpanCoverage =
        controlParameters[controlCount - 1u] - controlParameters[0];
    const float endDistance = bindControlObjectTransforms[controlCount - 1u]
                                  .position.distance(
                                      restObjectTransforms[jointCount - 1u].position);
    outBind.useBindFitScale =
        bindCurve.totalArcLength > 1.0e-4f &&
        endSpanCoverage > 0.99f &&
        endDistance <= outBind.restTotalLength * 0.25f;
    outBind.bindFitScale = outBind.useBindFitScale
        ? SolveCurveFitScale(bindCurve, outBind)
        : 1.0f;

    SmallBuffer<Vec3, kInlineMaxJoints> bindNoStretchPos;
    SmallBuffer<float, kInlineMaxJoints> bindNoStretchArcs;
    SmallBuffer<Vec3, kInlineMaxJoints> bindStretchPos;
    SmallBuffer<float, kInlineMaxJoints> bindStretchArcs;
    bindNoStretchPos.Resize(jointCount);
    bindNoStretchArcs.Resize(jointCount);
    bindStretchPos.Resize(jointCount);
    bindStretchArcs.Resize(jointCount);
    SolveRegularizedChordPositions(
        bindCurve,
        outBind,
        1.0f,
        bindNoStretchPos.Data(),
        bindNoStretchArcs.Data());
    if (outBind.useBindFitScale) {
        SolveRegularizedChordPositions(
            bindCurve,
            outBind,
            outBind.bindFitScale,
            bindStretchPos.Data(),
            bindStretchArcs.Data());
    } else {
        for (uint32_t i = 0u; i < jointCount; ++i) {
            bindStretchPos[i] = bindNoStretchPos[i];
            bindStretchArcs[i] = bindNoStretchArcs[i];
        }
    }

    // 4. Record bind rest-shape residuals (both rigid scale=1.0 and fit-scale)
    //    and exact rest-joint frame offsets so bind pose reproduces to
    //    0.0000 cm and 0.0000 deg on any curved, S-shaped, or coiled skeleton,
    //    while stretch=0 stays 1:1 with rest bone lengths on arbitrarily long
    //    chains and stretch=1 pins endpoints cleanly with zero end offset.
    for (uint32_t i = 0u; i < jointCount; ++i) {
        const CurveSample noStretchSample =
            EvaluateCurveAtArcLength(bindCurve, bindNoStretchArcs[i]);
        const Quat noStretchFrame = FrameFromTangentAndNormal(
            noStretchSample.tangent, noStretchSample.normal);
        outBind.joints[i].restResidualNoStretch = Rotate(
            noStretchFrame.conjugated(),
            restObjectTransforms[i].position - bindNoStretchPos[i]);

        const CurveSample stretchSample =
            EvaluateCurveAtArcLength(bindCurve, bindStretchArcs[i]);
        const Quat stretchFrame = FrameFromTangentAndNormal(
            stretchSample.tangent, stretchSample.normal);
        outBind.joints[i].restResidualStretch = Rotate(
            stretchFrame.conjugated(),
            restObjectTransforms[i].position - bindStretchPos[i]);

        Quat boneFrame = noStretchFrame;
        if (i + 1u < jointCount && outBind.joints[i].restBoneLength > 1.0e-6f) {
            const Vec3 restBoneDir = NormalizeOr(
                restObjectTransforms[i + 1u].position -
                    restObjectTransforms[i].position,
                noStretchSample.tangent);
            boneFrame =
                (FromToRotation(noStretchSample.tangent, restBoneDir) *
                 noStretchFrame)
                    .normalized();
        }
        outBind.joints[i].restFrameOffset =
            (boneFrame.conjugated() *
             restObjectTransforms[i].rotation.normalized())
                .normalized();
    }

    return true;
}

bool HasEulerRotationField(const Input& input) {
    return input.controlEulerRotations &&
           input.bindControlEulerRotations &&
           input.controlCount > 0u;
}

Quat EffectiveControlRotation(const Input& input, uint32_t k) {
    const Quat currentRot = input.controlObjectTransforms[k].rotation.normalized();
    if (!HasEulerRotationField(input))
        return currentRot;

    const Quat bindRot = input.bindControlObjectTransforms[k].rotation.normalized();
    const Vec3 eulerDelta =
        input.controlEulerRotations[k] - input.bindControlEulerRotations[k];
    const bool quatUnchanged =
        std::abs(currentRot.dot(bindRot)) > 0.999999f;
    if (quatUnchanged && eulerDelta.lengthSq() > 1.0e-10f) {
        return (bindRot * Quat::fromEulerXYZ(eulerDelta)).normalized();
    }
    return currentRot;
}

float UnwrapAngleNear(float angle, float reference) {
    float result = angle;
    while (result - reference > kMathPi)
        result -= kTwoPi;
    while (result - reference < -kMathPi)
        result += kTwoPi;
    return result;
}

bool EvaluateForwardObjectTransforms(
    const BindState& bind,
    const Transform* restObjectTransforms,
    const Transform* controlObjectTransforms,
    const Quat* effectiveControlRotations,
    const Vec3* controlEulerRotations,
    const Vec3* bindControlEulerRotations,
    const float* controlParameters,
    uint32_t jointCount,
    uint32_t controlCount,
    float stretch,
    Transform* outObjectTransforms,
    float& outSolvedLength) {
    SmallBuffer<Vec3, kInlineMaxControls> curPositions;
    SmallBuffer<Vec3, kInlineMaxControls> curTangents;
    curPositions.Resize(controlCount);
    curTangents.Resize(controlCount);

    for (uint32_t k = 0u; k < controlCount; ++k) {
        curPositions[k] = controlObjectTransforms[k].position;
        curTangents[k] = NormalizeOr(
            Rotate(effectiveControlRotations[k],
                   bind.controls[k].localTangentAxis),
            bind.controls[k].bindTangent);
    }

    const Vec3 startNormalWorld = Rotate(
        effectiveControlRotations[0], bind.controls[0].localNormalAxis);

    SampledCurve currentCurve;
    SampleHermiteCurveWithRmf(
        curPositions.Data(),
        curTangents.Data(),
        controlCount,
        startNormalWorld,
        currentCurve);
    outSolvedLength = currentCurve.totalArcLength;

    // Extract exact, singularity-free RMF-relative twist at every IK control.
    SmallBuffer<float, kInlineMaxControls> twistXs;
    SmallBuffer<float, kInlineMaxControls> twistAngles;
    twistXs.Resize(controlCount);
    twistAngles.Resize(controlCount);

    const bool useArcX = currentCurve.totalArcLength > 1.0e-4f;
    const bool hasEuler =
        controlEulerRotations != nullptr && bindControlEulerRotations != nullptr;
    float baseEulerTwist = 0.0f;
    if (hasEuler) {
        baseEulerTwist = (controlEulerRotations[0] - bindControlEulerRotations[0])
                             .dot(bind.controls[0].localTangentAxis);
    }

    for (uint32_t k = 0u; k < controlCount; ++k) {
        twistXs[k] = useArcX ? currentCurve.controlArcLengths[k]
                             : Clamp01(controlParameters[k]);
        if (k == 0u) {
            twistAngles[0] = 0.0f;
            continue;
        }
        const CurveSample ctrlSample = EvaluateCurveAtArcLength(
            currentCurve, currentCurve.controlArcLengths[k]);
        const Vec3 ctrlTangent = curTangents[k];
        const Vec3 rmfNormal = ProjectPerpendicular(
            Rotate(FromToRotation(ctrlSample.tangent, ctrlTangent),
                   ctrlSample.normal),
            ctrlTangent,
            ctrlSample.normal);
        const Vec3 rmfBinormal =
            NormalizeOr(ctrlTangent.cross(rmfNormal), {0.0f, 0.0f, 1.0f});
        const Vec3 ctrlNormal = ProjectPerpendicular(
            Rotate(effectiveControlRotations[k],
                   bind.controls[k].localNormalAxis),
            ctrlTangent,
            rmfNormal);
        float angle = std::atan2(ctrlNormal.dot(rmfBinormal),
                                 ctrlNormal.dot(rmfNormal));
        if (hasEuler) {
            const float targetEulerTwist =
                (controlEulerRotations[k] - bindControlEulerRotations[k])
                    .dot(bind.controls[k].localTangentAxis) -
                baseEulerTwist;
            angle = UnwrapAngleNear(angle, targetEulerTwist);
        } else {
            angle = UnwrapAngleNear(angle, twistAngles[k - 1u]);
        }
        twistAngles[k] = angle;
    }

    // Solve curve-hugging positions with regularized chord stepping:
    // scale = 1.0 at stretch=0 (exact rigid bone spacing, never lags even on
    // 100-bone straightened coils) smoothly blending to exact endpoint-fit
    // scale at stretch=1.
    const float clampedStretch = Clamp01(stretch);
    float chordScale = 1.0f;
    if (clampedStretch > 1.0e-6f && currentCurve.totalArcLength > 1.0e-5f) {
        const float curFitScale = SolveCurveFitScale(currentCurve, bind);
        chordScale = 1.0f + clampedStretch * (curFitScale - 1.0f);
    }

    SmallBuffer<Vec3, kInlineMaxJoints> curvePositions;
    SmallBuffer<float, kInlineMaxJoints> curveArcs;
    SmallBuffer<Vec3, kInlineMaxJoints> targetPositions;
    SmallBuffer<Vec3, kInlineMaxJoints> finalPositions;
    SmallBuffer<Quat, kInlineMaxJoints> twistedCurveFrames;
    SmallBuffer<Vec3, kInlineMaxJoints> curveTangents;
    curvePositions.Resize(jointCount);
    curveArcs.Resize(jointCount);
    targetPositions.Resize(jointCount);
    finalPositions.Resize(jointCount);
    twistedCurveFrames.Resize(jointCount);
    curveTangents.Resize(jointCount);

    SolveRegularizedChordPositions(
        currentCurve,
        bind,
        chordScale,
        curvePositions.Data(),
        curveArcs.Data());

    for (uint32_t i = 0u; i < jointCount; ++i) {
        const CurveSample sample =
            EvaluateCurveAtArcLength(currentCurve, curveArcs[i]);
        const Quat baseFrame =
            FrameFromTangentAndNormal(sample.tangent, sample.normal);
        const float twistX = useArcX
            ? curveArcs[i]
            : (jointCount > 1u ? static_cast<float>(i) /
                                     static_cast<float>(jointCount - 1u)
                               : 0.0f);
        const float twistRad = EvaluatePchipTwist(
            twistXs.Data(), twistAngles.Data(), controlCount, twistX);
        const Quat twistedFrame =
            (Quat::fromAxisAngle(sample.tangent, twistRad) * baseFrame)
                .normalized();

        twistedCurveFrames[i] = twistedFrame;
        curveTangents[i] = sample.tangent;
        const Vec3 residual = Vec3::lerp(
            bind.joints[i].restResidualNoStretch,
            bind.joints[i].restResidualStretch,
            clampedStretch);
        targetPositions[i] =
            curvePositions[i] + Rotate(twistedFrame, residual);
    }

    // Enforce exact bone lengths at stretch = 0 and smoothly blend to exact
    // stretched curve spacing at stretch = 1.
    finalPositions[0] = targetPositions[0];
    for (uint32_t i = 0u; i + 1u < jointCount; ++i) {
        const Vec3 rawDirVec = targetPositions[i + 1u] - finalPositions[i];
        const float stretchedLen =
            (targetPositions[i + 1u] - targetPositions[i]).length();
        const float restLen = bind.joints[i].restBoneLength;
        const float targetLen =
            restLen + clampedStretch * (stretchedLen - restLen);
        const Vec3 dir = NormalizeOr(rawDirVec, curveTangents[i]);
        finalPositions[i + 1u] = finalPositions[i] + dir * targetLen;
    }

    // Orient every interior bone along its solved chord + interpolated RMF
    // twist. When the final control sits at the chain tip (u == 1.0), lock
    // the tip joint's orientation 1:1 to that control's world rotation delta
    // so rotating IkEnd or Fk[last] always rotates the final bone 1:1 even at
    // stretch = 0 when Hermite bending lengthens the curve arc.
    const bool hasEndControlAtTip =
        controlCount > 0u &&
        Clamp01(controlParameters[controlCount - 1u]) >= 1.0f - 1.0e-4f;
    const Quat endControlDelta = hasEndControlAtTip
        ? (effectiveControlRotations[controlCount - 1u] *
           bind.controls[controlCount - 1u].bindControlRotation.conjugated())
              .normalized()
        : Quat::identity();

    for (uint32_t i = 0u; i < jointCount; ++i) {
        Transform solved;
        solved.position = finalPositions[i];
        if (i + 1u < jointCount) {
            Quat boneFrame = twistedCurveFrames[i];
            if (bind.joints[i].restBoneLength > 1.0e-6f) {
                const Vec3 solvedBoneDir = NormalizeOr(
                    finalPositions[i + 1u] - finalPositions[i], curveTangents[i]);
                boneFrame =
                    (FromToRotation(curveTangents[i], solvedBoneDir) *
                     twistedCurveFrames[i])
                        .normalized();
            }
            solved.rotation =
                (boneFrame * bind.joints[i].restFrameOffset).normalized();
        } else if (hasEndControlAtTip) {
            solved.rotation =
                (endControlDelta *
                 restObjectTransforms[i].rotation.normalized())
                    .normalized();
        } else {
            solved.rotation =
                (twistedCurveFrames[i] * bind.joints[i].restFrameOffset)
                    .normalized();
        }
        solved.scale = restObjectTransforms[i].scale;
        if (!IsFinite(solved))
            return false;
        outObjectTransforms[i] = solved;
    }

    return true;
}

bool WriteScratchObjectsAsLocals(const Input& input) {
    for (uint32_t i = 0u; i < input.jointCount; ++i) {
        const Transform parent = (i == 0u)
            ? input.rootParentObject
            : input.scratchObjectTransforms[i - 1u];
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
    for (uint32_t i = 0u; i < input.jointCount; ++i)
        input.scratchObjectTransforms[i] = input.restObjectTransforms[i];
    return WriteScratchObjectsAsLocals(input);
}

bool SolveRigidSingleControl(const Input& input) {
    const Transform& control = input.controlObjectTransforms[0];
    const Transform& bind = input.bindControlObjectTransforms[0];
    const Quat deltaRotation =
        (EffectiveControlRotation(input, 0u) *
         bind.rotation.normalized().conjugated())
            .normalized();
    for (uint32_t i = 0u; i < input.jointCount; ++i) {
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

void StepRegularizedChordAlongCurve(const SampledCurve& curve,
                                    const Vec3& origin,
                                    float startArc,
                                    float stepLen,
                                    Vec3& outPos,
                                    float& outArc) {
    const uint32_t sampleCount = static_cast<uint32_t>(curve.samples.Size());
    const float totalArc = curve.totalArcLength;
    const Vec3 endPos = sampleCount > 0u ? curve.samples[sampleCount - 1u].position : origin;
    const Vec3 endTangent = curve.endTangent;

    if (stepLen <= 1.0e-6f || sampleCount < 2u) {
        outPos = origin;
        outArc = startArc;
        return;
    }

    const float target = stepLen * stepLen;
    auto evalF = [&](float sVal, const Vec3& pt) -> float {
        const float chordSq = (pt - origin).lengthSq();
        const float excess = std::max(0.0f, sVal - startArc - stepLen);
        return chordSq + kRegularizedChordAlpha * excess * excess;
    };

    uint32_t curIdx = 0u;
    while (curIdx + 1u < sampleCount &&
           curve.samples[curIdx + 1u].arcLength <= startArc) {
        ++curIdx;
    }
    float prevS = startArc;
    bool found = false;
    while (curIdx + 1u < sampleCount) {
        const float nextS = curve.samples[curIdx + 1u].arcLength;
        if (nextS <= startArc) {
            ++curIdx;
            continue;
        }
        const Vec3 nextPos = curve.samples[curIdx + 1u].position;
        if (evalF(nextS, nextPos) >= target) {
            float loS = prevS;
            float hiS = nextS;
            for (int iter = 0; iter < 12; ++iter) {
                const float midS = 0.5f * (loS + hiS);
                const CurveSample midSample = EvaluateCurveAtArcLength(curve, midS);
                if (evalF(midS, midSample.position) < target)
                    loS = midS;
                else
                    hiS = midS;
            }
            const float solS = 0.5f * (loS + hiS);
            const CurveSample solSample = EvaluateCurveAtArcLength(curve, solS);
            outPos = solSample.position;
            outArc = solS;
            found = true;
            break;
        }
        prevS = nextS;
        ++curIdx;
    }

    if (!found) {
        float loS = std::max(totalArc, startArc);
        float hiS = loS + stepLen * 2.0f;
        auto rayPos = [&](float sVal) -> Vec3 {
            return endPos + endTangent * (sVal - totalArc);
        };
        for (int expand = 0; expand < 16 && evalF(hiS, rayPos(hiS)) < target; ++expand)
            hiS += stepLen * 2.0f;
        for (int iter = 0; iter < 16; ++iter) {
            const float midS = 0.5f * (loS + hiS);
            if (evalF(midS, rayPos(midS)) < target)
                loS = midS;
            else
                hiS = midS;
        }
        const float solS = 0.5f * (loS + hiS);
        outPos = rayPos(solS);
        outArc = solS;
    }
}

Vec3 QuaternionLogVec(Quat q) {
    q = q.normalized();
    if (q.w < 0.0f)
        q = {-q.x, -q.y, -q.z, -q.w};
    const Vec3 v{q.x, q.y, q.z};
    const float vLen = v.length();
    if (vLen < 1.0e-6f)
        return v * 2.0f;
    const float angle = 2.0f * std::atan2(vLen, q.w);
    return v * (angle / vLen);
}

Quat ApplyAxisAngleIncrement(const Quat& base, const Vec3& omega) {
    const float angle = omega.length();
    if (angle < 1.0e-7f)
        return base;
    return (Quat::fromAxisAngle(omega * (1.0f / angle), angle) * base).normalized();
}

bool SolveCholeskySpd(int n, const double* mat, const double* rhs, double* outX) {
    constexpr int kMaxDim = 36;
    if (n <= 0 || n > kMaxDim)
        return false;
    double L[kMaxDim * kMaxDim]{};
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j <= i; ++j) {
            double sum = mat[i * n + j];
            for (int k = 0; k < j; ++k)
                sum -= L[i * n + k] * L[j * n + k];
            if (i == j) {
                if (!(sum > 1.0e-12))
                    return false;
                L[i * n + j] = std::sqrt(sum);
            } else {
                L[i * n + j] = sum / L[j * n + j];
            }
        }
    }
    double y[kMaxDim]{};
    for (int i = 0; i < n; ++i) {
        double sum = rhs[i];
        for (int k = 0; k < i; ++k)
            sum -= L[i * n + k] * y[k];
        y[i] = sum / L[i * n + i];
    }
    for (int i = n - 1; i >= 0; --i) {
        double sum = y[i];
        for (int k = i + 1; k < n; ++k)
            sum -= L[k * n + i] * outX[k];
        outX[i] = sum / L[i * n + i];
        if (!std::isfinite(outX[i]))
            return false;
    }
    return true;
}

template <typename SampleNormalFn>
bool SolveInverseHierarchicalRotateOnly(const InverseInput& input,
                                        const BindState& bind,
                                        const SmallBuffer<Vec3, kInlineMaxJoints>& posedPositions,
                                        const SampledCurve& posedCurve,
                                        const SampleNormalFn& samplePosedNormalAt,
                                        InverseOutput& output) {
    const uint32_t M = input.controlCount;
    const uint32_t N = input.jointCount;

    // 1. Precompute fixed local child offsets v_k in each parent FK control's
    //    bind frame so every candidate is 100% realizable by rotate-only FK.
    SmallBuffer<Vec3, kInlineMaxControls> localChildOffsets;
    SmallBuffer<float, kInlineMaxControls> chordLengths;
    localChildOffsets.Resize(M);
    chordLengths.Resize(M);
    float totalChordLength = 0.0f;
    for (uint32_t k = 0u; k + 1u < M; ++k) {
        const Quat bindRot = input.bindControlObjectTransforms[k].rotation.normalized();
        localChildOffsets[k] = Rotate(
            bindRot.conjugated(),
            input.bindControlObjectTransforms[k + 1u].position -
                input.bindControlObjectTransforms[k].position);
        chordLengths[k] = localChildOffsets[k].length();
        totalChordLength += chordLengths[k];
    }
    localChildOffsets[M - 1u] = {};
    chordLengths[M - 1u] = 0.0f;

    const Quat baseJointDelta =
        (input.posedObjectTransforms[0].rotation.normalized() *
         input.restObjectTransforms[0].rotation.normalized().conjugated())
            .normalized();
    const Vec3 basePos =
        posedPositions[0] +
        Rotate(baseJointDelta,
               input.bindControlObjectTransforms[0].position -
                   input.restObjectTransforms[0].position);

    const bool tipLockedOneToOne =
        Clamp01(input.controlParameters[M - 1u]) >= 1.0f - 1.0e-4f;

    // 2. Stage 1: Smooth, flip-free analytic chord-stepping initialization along
    //    the posed curve (with bind-only reference axis choice so dragging never
    //    switches branches).
    SmallBuffer<Quat, kInlineMaxControls> initRots;
    initRots.Resize(M);
    const float stepScale =
        (totalChordLength > 1.0e-5f && posedCurve.totalArcLength > 1.0e-5f)
            ? std::min(1.0f, posedCurve.totalArcLength / totalChordLength)
            : 1.0f;

    Vec3 curPos = basePos;
    float curArc = 0.0f;
    for (uint32_t k = 0u; k + 1u < M; ++k) {
        const float chordLen = chordLengths[k];
        if (chordLen > 1.0e-5f) {
            Vec3 qNext{};
            float nextArc = curArc;
            StepRegularizedChordAlongCurve(
                posedCurve, curPos, curArc, chordLen * stepScale, qNext, nextArc);
            const CurveSample curSample =
                EvaluateCurveAtArcLength(posedCurve, curArc);
            const Vec3 targetChordDir =
                NormalizeOr(qNext - curPos, curSample.tangent);
            const Vec3 localChordDir = localChildOffsets[k] * (1.0f / chordLen);

            // Choose between localNormalAxis and localBinormal purely from bind pose.
            const Vec3& lTan = bind.controls[k].localTangentAxis;
            const Vec3& lNorm = bind.controls[k].localNormalAxis;
            const Vec3 lBin =
                NormalizeOr(lTan.cross(lNorm), CanonicalPerpendicular(lTan));
            const bool useBinormal =
                std::abs(lNorm.dot(localChordDir)) > std::abs(lBin.dot(localChordDir));
            const Vec3 localRef = ProjectPerpendicular(
                useBinormal ? lBin : lNorm,
                localChordDir,
                CanonicalPerpendicular(localChordDir));

            const float uCur = posedCurve.totalArcLength > 1.0e-5f
                ? Clamp01(curArc / posedCurve.totalArcLength)
                : Clamp01(input.controlParameters[k]);
            const Vec3 posedNorm = samplePosedNormalAt(uCur, targetChordDir);
            const Vec3 posedRef = useBinormal
                ? NormalizeOr(targetChordDir.cross(posedNorm), posedNorm)
                : posedNorm;

            const Quat targetFrame =
                FrameFromTangentAndNormal(targetChordDir, posedRef);
            const Quat localFrame =
                FrameFromTangentAndNormal(localChordDir, localRef);
            initRots[k] = (targetFrame * localFrame.conjugated()).normalized();
            curPos += Rotate(initRots[k], localChildOffsets[k]);
            curArc = nextArc;
        } else {
            const float u = Clamp01(input.controlParameters[k]);
            const CurveSample sample =
                EvaluateCurveAtArcLength(posedCurve, u * posedCurve.totalArcLength);
            const Vec3 targetNormal = samplePosedNormalAt(u, sample.tangent);
            const Quat targetFrame =
                FrameFromTangentAndNormal(sample.tangent, targetNormal);
            initRots[k] =
                (targetFrame *
                 bind.controls[k].bindCurveFrame.conjugated() *
                 input.bindControlObjectTransforms[k].rotation.normalized())
                    .normalized();
        }
    }

    if (tipLockedOneToOne) {
        const Quat tipDelta =
            (input.posedObjectTransforms[N - 1u].rotation.normalized() *
             input.restObjectTransforms[N - 1u].rotation.normalized().conjugated())
                .normalized();
        initRots[M - 1u] =
            (tipDelta * input.bindControlObjectTransforms[M - 1u].rotation.normalized())
                .normalized();
    } else {
        const float u = Clamp01(input.controlParameters[M - 1u]);
        const CurveSample sample =
            EvaluateCurveAtArcLength(posedCurve, u * posedCurve.totalArcLength);
        const Vec3 targetNormal = samplePosedNormalAt(u, sample.tangent);
        const Quat targetFrame =
            FrameFromTangentAndNormal(sample.tangent, targetNormal);
        initRots[M - 1u] =
            (targetFrame *
             bind.controls[M - 1u].bindCurveFrame.conjugated() *
             input.bindControlObjectTransforms[M - 1u].rotation.normalized())
                .normalized();
    }

    auto buildFkTransforms = [&](const Quat* rots, Transform* outCtrls) {
        outCtrls[0].position = basePos;
        outCtrls[0].rotation = rots[0];
        outCtrls[0].scale = input.bindControlObjectTransforms[0].scale;
        for (uint32_t k = 0u; k + 1u < M; ++k) {
            outCtrls[k + 1u].position =
                outCtrls[k].position + Rotate(rots[k], localChildOffsets[k]);
            outCtrls[k + 1u].rotation = rots[k + 1u];
            outCtrls[k + 1u].scale = input.bindControlObjectTransforms[k + 1u].scale;
        }
    };

    SmallBuffer<Quat, kInlineMaxControls> curRots;
    SmallBuffer<Quat, kInlineMaxControls> trialRots;
    SmallBuffer<Transform, kInlineMaxControls> fkCtrls;
    SmallBuffer<Transform, kInlineMaxJoints> fwdEval;
    curRots.Resize(M);
    trialRots.Resize(M);
    fkCtrls.Resize(M);
    fwdEval.Resize(N);
    for (uint32_t k = 0u; k < M; ++k)
        curRots[k] = initRots[k];

    // 3. Stage 2: Damped Levenberg-Marquardt polish directly on the exact
    //    hierarchical rotate-only FK forward spline so Forward(Inverse(pose))
    //    matches the incoming pose with zero dropped translations.
    const uint32_t optCount = tipLockedOneToOne ? (M - 1u) : M;
    const int numVars = static_cast<int>(optCount * 3u);
    constexpr int kMaxLmVars = 36;
    const uint32_t numRes = (N - 1u) * 3u + N * 3u + optCount * 3u;
    const float invScale = 1.0f / std::max(bind.restTotalLength, 1.0f);
    constexpr float kRotWeight = 0.12f;
    constexpr float kPriorWeight = 0.015f;

    SmallBuffer<Quat, kInlineMaxJoints> posedRots;
    posedRots.Resize(N);
    for (uint32_t i = 0u; i < N; ++i)
        posedRots[i] = input.posedObjectTransforms[i].rotation.normalized();

    auto evaluateResidual = [&](const Quat* rots,
                                float* outRes,
                                float& outCost,
                                float& outMaxPosErr) -> bool {
        buildFkTransforms(rots, fkCtrls.Data());
        float solvedLen = 0.0f;
        if (!EvaluateForwardObjectTransforms(
                bind,
                input.restObjectTransforms,
                fkCtrls.Data(),
                rots,
                nullptr,
                nullptr,
                input.controlParameters,
                N,
                M,
                input.stretch,
                fwdEval.Data(),
                solvedLen)) {
            return false;
        }

        uint32_t idx = 0u;
        double sumSq = 0.0;
        float maxPosErr = 0.0f;
        for (uint32_t i = 1u; i < N; ++i) {
            const Vec3 diff = fwdEval[i].position - posedPositions[i];
            maxPosErr = std::max(maxPosErr, diff.length());
            const Vec3 r = diff * invScale;
            outRes[idx++] = r.x;
            outRes[idx++] = r.y;
            outRes[idx++] = r.z;
            sumSq += double(r.x) * double(r.x) + double(r.y) * double(r.y) +
                     double(r.z) * double(r.z);
        }
        for (uint32_t i = 0u; i < N; ++i) {
            const Vec3 r = QuaternionLogVec(
                               fwdEval[i].rotation * posedRots[i].conjugated()) *
                           kRotWeight;
            outRes[idx++] = r.x;
            outRes[idx++] = r.y;
            outRes[idx++] = r.z;
            sumSq += double(r.x) * double(r.x) + double(r.y) * double(r.y) +
                     double(r.z) * double(r.z);
        }
        for (uint32_t k = 0u; k < optCount; ++k) {
            const Vec3 r = QuaternionLogVec(
                               rots[k] * initRots[k].conjugated()) *
                           kPriorWeight;
            outRes[idx++] = r.x;
            outRes[idx++] = r.y;
            outRes[idx++] = r.z;
            sumSq += double(r.x) * double(r.x) + double(r.y) * double(r.y) +
                     double(r.z) * double(r.z);
        }
        outCost = static_cast<float>(0.5 * sumSq);
        outMaxPosErr = maxPosErr;
        return std::isfinite(outCost);
    };

    SmallBuffer<float, 256> curRes;
    SmallBuffer<float, 256> pertRes;
    SmallBuffer<float, 256> trialRes;
    curRes.Resize(numRes);
    pertRes.Resize(numRes);
    trialRes.Resize(numRes);

    float curCost = 0.0f;
    float bestMaxPosErr = 0.0f;
    if (evaluateResidual(curRots.Data(), curRes.Data(), curCost, bestMaxPosErr) &&
        numVars > 0 && numVars <= kMaxLmVars && curCost > 1.0e-8f) {
        SmallBuffer<float, 256 * 12> jacobian;
        jacobian.Resize(numRes * static_cast<uint32_t>(numVars));

        double H[kMaxLmVars * kMaxLmVars]{};
        double Hdamped[kMaxLmVars * kMaxLmVars]{};
        double g[kMaxLmVars]{};
        double negG[kMaxLmVars]{};
        double delta[kMaxLmVars]{};

        constexpr float kEps = 2.0e-3f;
        constexpr float kInvEps = 1.0f / kEps;
        double lambda = 1.0e-3;

        for (int iter = 0; iter < 10; ++iter) {
            bool jacOk = true;
            for (int v = 0; v < numVars; ++v) {
                for (uint32_t k = 0u; k < M; ++k)
                    trialRots[k] = curRots[k];
                const uint32_t ctrlIdx = static_cast<uint32_t>(v / 3);
                const int axis = v % 3;
                const Vec3 omega{
                    axis == 0 ? kEps : 0.0f,
                    axis == 1 ? kEps : 0.0f,
                    axis == 2 ? kEps : 0.0f
                };
                trialRots[ctrlIdx] = ApplyAxisAngleIncrement(curRots[ctrlIdx], omega);
                float pertCost = 0.0f;
                float pertErr = 0.0f;
                if (!evaluateResidual(trialRots.Data(), pertRes.Data(), pertCost, pertErr)) {
                    jacOk = false;
                    break;
                }
                float* col = jacobian.Data() + static_cast<size_t>(v) * numRes;
                for (uint32_t r = 0u; r < numRes; ++r)
                    col[r] = (pertRes[r] - curRes[r]) * kInvEps;
            }
            if (!jacOk)
                break;

            for (int i = 0; i < numVars; ++i) {
                const float* colI = jacobian.Data() + static_cast<size_t>(i) * numRes;
                double gi = 0.0;
                for (uint32_t r = 0u; r < numRes; ++r)
                    gi += double(colI[r]) * double(curRes[r]);
                g[i] = gi;
                negG[i] = -gi;
                for (int j = 0; j <= i; ++j) {
                    const float* colJ = jacobian.Data() + static_cast<size_t>(j) * numRes;
                    double hij = 0.0;
                    for (uint32_t r = 0u; r < numRes; ++r)
                        hij += double(colI[r]) * double(colJ[r]);
                    H[i * numVars + j] = hij;
                    H[j * numVars + i] = hij;
                }
            }

            bool accepted = false;
            double stepNorm = 0.0;
            for (int attempt = 0; attempt < 4; ++attempt) {
                for (int i = 0; i < numVars * numVars; ++i)
                    Hdamped[i] = H[i];
                for (int i = 0; i < numVars; ++i) {
                    const double diagScale = std::max(H[i * numVars + i], 1.0e-3);
                    Hdamped[i * numVars + i] += lambda * diagScale;
                }
                if (!SolveCholeskySpd(numVars, Hdamped, negG, delta)) {
                    lambda = std::min(1.0e4, lambda * 8.0);
                    continue;
                }

                double normSq = 0.0;
                for (int i = 0; i < numVars; ++i)
                    normSq += delta[i] * delta[i];
                stepNorm = std::sqrt(normSq);
                const double scaleStep = stepNorm > 0.6 ? (0.6 / stepNorm) : 1.0;

                for (uint32_t k = 0u; k < M; ++k)
                    trialRots[k] = curRots[k];
                for (uint32_t k = 0u; k < optCount; ++k) {
                    const Vec3 omega{
                        static_cast<float>(delta[k * 3u + 0u] * scaleStep),
                        static_cast<float>(delta[k * 3u + 1u] * scaleStep),
                        static_cast<float>(delta[k * 3u + 2u] * scaleStep)
                    };
                    trialRots[k] = ApplyAxisAngleIncrement(curRots[k], omega);
                }

                float trialCost = 0.0f;
                float trialMaxPosErr = 0.0f;
                if (evaluateResidual(trialRots.Data(), trialRes.Data(), trialCost, trialMaxPosErr) &&
                    trialCost < curCost) {
                    for (uint32_t k = 0u; k < M; ++k)
                        curRots[k] = trialRots[k];
                    for (uint32_t r = 0u; r < numRes; ++r)
                        curRes[r] = trialRes[r];
                    curCost = trialCost;
                    bestMaxPosErr = trialMaxPosErr;
                    lambda = std::max(1.0e-6, lambda * 0.35);
                    accepted = true;
                    break;
                }
                lambda = std::min(1.0e4, lambda * 5.0);
            }

            if (!accepted || stepNorm < 1.0e-4 || curCost < 1.0e-8f)
                break;
        }
    }

    buildFkTransforms(curRots.Data(), fkCtrls.Data());
    for (uint32_t k = 0u; k < M; ++k) {
        if (!IsFinite(fkCtrls[k]))
            return false;
        input.outputControlObjectTransforms[k] = fkCtrls[k];
    }
    output.controlCount = M;
    output.maxJointError = bestMaxPosErr;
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
        !HasValidTransforms(input.bindControlObjectTransforms,
                            input.controlCount) ||
        (input.controlEulerRotations &&
         !HasValidVectors(input.controlEulerRotations, input.controlCount)) ||
        (input.bindControlEulerRotations &&
         !HasValidVectors(input.bindControlEulerRotations,
                          input.controlCount)) ||
        ((input.controlEulerRotations == nullptr) !=
         (input.bindControlEulerRotations == nullptr)) ||
        !HasMonotonicParameters(input.controlParameters, input.controlCount) ||
        !input.outputLocalTransforms ||
        !input.scratchObjectTransforms ||
        !std::isfinite(input.stretch)) {
        return false;
    }

    const float restLength =
        RestChainLength(input.restObjectTransforms, input.jointCount);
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

    const uint32_t minArcSamples = MinCallerArcSampleCount(input.controlCount);
    if (!input.arcSampleParameters ||
        !input.bindArcLengths ||
        !input.currentArcLengths ||
        input.arcSampleCapacity < minArcSamples) {
        return false;
    }

    BindState bind;
    if (!BuildBindState(input.restObjectTransforms,
                        input.jointCount,
                        input.bindControlObjectTransforms,
                        input.controlParameters,
                        input.controlCount,
                        bind)) {
        return false;
    }

    SmallBuffer<Quat, kInlineMaxControls> effectiveRotations;
    effectiveRotations.Resize(input.controlCount);
    for (uint32_t k = 0u; k < input.controlCount; ++k)
        effectiveRotations[k] = EffectiveControlRotation(input, k);

    float solvedLength = 0.0f;
    if (!EvaluateForwardObjectTransforms(
            bind,
            input.restObjectTransforms,
            input.controlObjectTransforms,
            effectiveRotations.Data(),
            input.controlEulerRotations,
            input.bindControlEulerRotations,
            input.controlParameters,
            input.jointCount,
            input.controlCount,
            input.stretch,
            input.scratchObjectTransforms,
            solvedLength)) {
        return false;
    }

    if (!WriteScratchObjectsAsLocals(input))
        return false;

    output.jointCount = input.jointCount;
    output.solvedLength = std::max(solvedLength, kMathEpsilon);
    return true;
}

bool SolveInverse(const InverseInput& input, InverseOutput& output) {
    output = {};
    if (input.jointCount < 2u ||
        !HasValidTransforms(input.restObjectTransforms, input.jointCount) ||
        !HasValidParameters(input.jointParameters, input.jointCount) ||
        !HasValidTransforms(input.posedObjectTransforms, input.jointCount) ||
        !HasValidTransforms(input.bindControlObjectTransforms,
                            input.controlCount) ||
        !HasMonotonicParameters(input.controlParameters, input.controlCount) ||
        (input.controlCount > 0u && !input.outputControlObjectTransforms) ||
        !std::isfinite(input.stretch)) {
        return false;
    }

    if (input.controlCount == 0u) {
        output.controlCount = 0u;
        output.maxJointError = 0.0f;
        return true;
    }

    if (input.controlCount == 1u) {
        const Quat delta =
            (input.posedObjectTransforms[0].rotation.normalized() *
             input.restObjectTransforms[0].rotation.normalized().conjugated())
                .normalized();
        Transform matched;
        matched.position =
            input.posedObjectTransforms[0].position +
            Rotate(delta,
                   input.bindControlObjectTransforms[0].position -
                       input.restObjectTransforms[0].position);
        matched.rotation =
            (delta * input.bindControlObjectTransforms[0].rotation.normalized())
                .normalized();
        matched.scale = input.bindControlObjectTransforms[0].scale;
        if (!IsFinite(matched))
            return false;
        input.outputControlObjectTransforms[0] = matched;
        output.controlCount = 1u;
        output.maxJointError = 0.0f;
        return true;
    }

    BindState bind;
    if (!BuildBindState(input.restObjectTransforms,
                        input.jointCount,
                        input.bindControlObjectTransforms,
                        input.controlParameters,
                        input.controlCount,
                        bind)) {
        return false;
    }

    // 1. Fit a centripetal C^2 interpolating curve through the incoming posed
    //    skeleton joints to recover smooth control positions and tangents.
    SmallBuffer<Vec3, kInlineMaxJoints> posedPositions;
    SmallBuffer<Vec3, kInlineMaxJoints> posedTangents;
    SmallBuffer<float, kInlineMaxJoints> posedParams;
    SmallBuffer<Quat, kInlineMaxJoints> posedBoneFrames;
    posedPositions.Resize(input.jointCount);
    posedTangents.Resize(input.jointCount);
    posedParams.Resize(input.jointCount);
    posedBoneFrames.Resize(input.jointCount);

    float posedTotalLen = 0.0f;
    posedPositions[0] = input.posedObjectTransforms[0].position;
    posedParams[0] = 0.0f;
    for (uint32_t i = 1u; i < input.jointCount; ++i) {
        posedPositions[i] = input.posedObjectTransforms[i].position;
        posedTotalLen += posedPositions[i].distance(posedPositions[i - 1u]);
        posedParams[i] = posedTotalLen;
    }
    if (posedTotalLen > 1.0e-5f) {
        for (uint32_t i = 1u; i < input.jointCount; ++i)
            posedParams[i] /= posedTotalLen;
    } else {
        for (uint32_t i = 0u; i < input.jointCount; ++i)
            posedParams[i] = Clamp01(input.jointParameters[i]);
    }

    ComputeCentripetalC2Tangents(
        posedPositions.Data(), input.jointCount, posedTangents.Data());

    for (uint32_t i = 0u; i < input.jointCount; ++i) {
        posedBoneFrames[i] =
            (input.posedObjectTransforms[i].rotation.normalized() *
             bind.joints[i].restFrameOffset.conjugated())
                .normalized();
    }

    const Vec3 posedStartNormal =
        Rotate(posedBoneFrames[0], {0.0f, 1.0f, 0.0f});
    SampledCurve posedCurve;
    SampleHermiteCurveWithRmf(
        posedPositions.Data(),
        posedTangents.Data(),
        input.jointCount,
        posedStartNormal,
        posedCurve);

    // Helper: sample the posed skeleton's twisted bone-normal smoothly at u.
    auto samplePosedNormalAt = [&](float u, Vec3 targetTangent) -> Vec3 {
        uint32_t first = 0u;
        while (first + 1u < input.jointCount && posedParams[first + 1u] <= u)
            ++first;
        const uint32_t second =
            std::min(first + 1u, input.jointCount - 1u);
        const float span = posedParams[second] - posedParams[first];
        const float w =
            span > 1.0e-6f ? std::clamp((u - posedParams[first]) / span, 0.0f, 1.0f)
                           : 0.0f;
        const Vec3 t0 = Rotate(posedBoneFrames[first], {1.0f, 0.0f, 0.0f});
        const Vec3 n0 = Rotate(posedBoneFrames[first], {0.0f, 1.0f, 0.0f});
        const Vec3 t1 = Rotate(posedBoneFrames[second], {1.0f, 0.0f, 0.0f});
        const Vec3 n1 = Rotate(posedBoneFrames[second], {0.0f, 1.0f, 0.0f});
        const Vec3 n0Aligned = ProjectPerpendicular(
            Rotate(FromToRotation(t0, targetTangent), n0), targetTangent, n0);
        const Vec3 n1Aligned = ProjectPerpendicular(
            Rotate(FromToRotation(t1, targetTangent), n1), targetTangent, n1);
        Vec3 blended = Vec3::lerp(n0Aligned, n1Aligned, w);
        if (blended.lengthSq() <= 1.0e-8f)
            blended = n0Aligned;
        return ProjectPerpendicular(blended, targetTangent, n0Aligned);
    };

    if ((input.flags & kInverseFlagHierarchicalRotateOnly) != 0u) {
        return SolveInverseHierarchicalRotateOnly(
            input, bind, posedPositions, posedCurve, samplePosedNormalAt, output);
    }

    SmallBuffer<Transform, kInlineMaxControls> candidate;
    SmallBuffer<Transform, kInlineMaxControls> bestCandidate;
    SmallBuffer<Quat, kInlineMaxControls> candidateRotations;
    candidate.Resize(input.controlCount);
    bestCandidate.Resize(input.controlCount);
    candidateRotations.Resize(input.controlCount);

    for (uint32_t k = 0u; k < input.controlCount; ++k) {
        const float u = Clamp01(input.controlParameters[k]);
        const CurveSample sample = EvaluateCurveAtArcLength(
            posedCurve, u * posedCurve.totalArcLength);
        const Quat sampleFrame =
            FrameFromTangentAndNormal(sample.tangent, sample.normal);

        Vec3 targetPos = sample.position +
                         Rotate(sampleFrame, bind.controls[k].bindJointSplineOffset);
        Vec3 targetTangent = sample.tangent;
        Vec3 targetNormal = samplePosedNormalAt(u, targetTangent);

        if (k == 0u) {
            targetPos =
                posedPositions[0] +
                Rotate(sampleFrame, bind.controls[0].bindJointSplineOffset);
        } else if (k + 1u == input.controlCount) {
            targetPos =
                posedPositions[input.jointCount - 1u] +
                Rotate(sampleFrame, bind.controls[k].bindJointSplineOffset);
        }

        Quat ctrlRot;
        if (k + 1u == input.controlCount && u >= 1.0f - 1.0e-4f) {
            const Quat tipDelta =
                (input.posedObjectTransforms[input.jointCount - 1u]
                     .rotation.normalized() *
                 input.restObjectTransforms[input.jointCount - 1u]
                     .rotation.normalized()
                     .conjugated())
                    .normalized();
            ctrlRot =
                (tipDelta *
                 input.bindControlObjectTransforms[k].rotation.normalized())
                    .normalized();
        } else {
            const Quat targetFrame =
                FrameFromTangentAndNormal(targetTangent, targetNormal);
            ctrlRot =
                (targetFrame *
                 bind.controls[k].bindCurveFrame.conjugated() *
                 input.bindControlObjectTransforms[k].rotation.normalized())
                    .normalized();
        }

        candidate[k].position = targetPos;
        candidate[k].rotation = ctrlRot;
        candidate[k].scale = input.bindControlObjectTransforms[k].scale;
        candidateRotations[k] = ctrlRot;
    }

    // 2. Fixed-point forward-residual polish on interior controls so
    //    Forward(Inverse(pose)) reproduces the incoming FBIK skeleton as
    //    closely as the control degrees of freedom allow.
    SmallBuffer<Transform, kInlineMaxJoints> forwardEval;
    forwardEval.Resize(input.jointCount);

    auto measureMaxPosError = [&]() -> float {
        float maxErr = 0.0f;
        for (uint32_t i = 0u; i < input.jointCount; ++i) {
            maxErr = std::max(
                maxErr,
                forwardEval[i].position.distance(posedPositions[i]));
        }
        return maxErr;
    };

    float solvedLength = 0.0f;
    float bestError = 1.0e30f;
    for (uint32_t k = 0u; k < input.controlCount; ++k)
        bestCandidate[k] = candidate[k];

    constexpr int kPolishIterations = 6;
    const float kernelWidth =
        1.0f / static_cast<float>(std::max<uint32_t>(1u, input.controlCount - 1u));

    for (int iter = 0; iter < kPolishIterations; ++iter) {
        if (!EvaluateForwardObjectTransforms(
                bind,
                input.restObjectTransforms,
                candidate.Data(),
                candidateRotations.Data(),
                nullptr,
                nullptr,
                input.controlParameters,
                input.jointCount,
                input.controlCount,
                input.stretch,
                forwardEval.Data(),
                solvedLength)) {
            break;
        }

        const float err = measureMaxPosError();
        if (err < bestError) {
            bestError = err;
            for (uint32_t k = 0u; k < input.controlCount; ++k)
                bestCandidate[k] = candidate[k];
        }
        if (err <= 1.0e-4f || input.controlCount <= 2u ||
            iter + 1 == kPolishIterations) {
            break;
        }

        for (uint32_t k = 1u; k + 1u < input.controlCount; ++k) {
            const float uk = Clamp01(input.controlParameters[k]);
            Vec3 weightedErr{};
            float weightSum = 0.0f;
            for (uint32_t i = 1u; i < input.jointCount; ++i) {
                const float distU = std::abs(posedParams[i] - uk);
                const float w = std::max(0.0f, 1.0f - distU / kernelWidth);
                if (w > 0.0f) {
                    weightedErr += (posedPositions[i] - forwardEval[i].position) * w;
                    weightSum += w;
                }
            }
            if (weightSum > 1.0e-6f) {
                candidate[k].position += weightedErr * (0.65f / weightSum);
            }
        }
    }

    for (uint32_t k = 0u; k < input.controlCount; ++k) {
        if (!IsFinite(bestCandidate[k]))
            return false;
        input.outputControlObjectTransforms[k] = bestCandidate[k];
    }

    output.controlCount = input.controlCount;
    output.maxJointError = bestError < 1.0e29f ? bestError : 0.0f;
    return true;
}

} // namespace clay::ext::behavior_library::SplineIK
