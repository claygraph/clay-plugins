/**
 * @file FkChainModifier.cpp
 * @brief Clean-room FK Chain retarget plan-stage modifier ("clay.retarget.fkChain").
 */
#include "RetargetMath.hpp"
#include "RetargetModifiers.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace clay::ext::retarget_modifiers {
namespace {

constexpr size_t kUnmapped = std::numeric_limits<size_t>::max();

struct MappingTable {
    std::vector<size_t> lower;
    std::vector<size_t> upper;
    std::vector<float> alpha;

    void Clear() {
        lower.clear();
        upper.clear();
        alpha.clear();
    }
};

struct FkChainState {
    bool prepared = false;
    bool hasLandmarks = false;
    uint32_t sourceCount = 0u;
    uint32_t targetCount = 0u;
    std::vector<int32_t> source;
    std::vector<int32_t> target;
    std::vector<int32_t> cachedLandmarks;
    std::vector<size_t> sourceOffsets;
    std::vector<size_t> targetOffsets;
    MappingTable continuousMap;
    MappingTable landmarkMap;
    std::vector<Quat> inverseSourceRest;
    std::vector<Quat> targetRest;
    std::vector<Quat> motion;
    Quat srcCommonRot = Quat::Identity();
    Quat tgtCommonRot = Quat::Identity();
    Quat sourceParent = Quat::Identity();
    Quat targetParent = Quat::Identity();
    std::vector<Transform> srcCommonScratch;
    std::vector<Transform> tgtCommonScratch;
};

bool ValidateChainIndices(std::span<const int32_t> parents,
                          std::span<const int32_t> joints,
                          std::string& error) {
    if (joints.empty()) {
        error = "A chain requires at least one joint.";
        return false;
    }
    for (int32_t joint : joints) {
        if (joint < 0 || static_cast<size_t>(joint) >= parents.size()) {
            error = "Chain joint is outside the skeleton.";
            return false;
        }
    }
    for (size_t i = 1u; i < joints.size(); ++i) {
        if (parents[static_cast<size_t>(joints[i])] != joints[i - 1u]) {
            error = "Chain must be contiguous and parent-first.";
            return false;
        }
    }
    return true;
}

std::vector<float> ComputeArcParameters(std::span<const Transform> restLocal,
                                        std::span<const Transform> commonRest,
                                        std::span<const int32_t> joints,
                                        std::span<const size_t> offsets) {
    std::vector<float> result(offsets.size(), 0.0f);
    if (result.size() == 1u) {
        result[0] = 1.0f;
        return result;
    }
    for (size_t i = 1u; i < offsets.size(); ++i) {
        // Compose in the previous active joint's frame to avoid precision loss
        // on short segments far from the common origin.
        Transform segment;
        for (size_t offset = offsets[i - 1u] + 1u; offset <= offsets[i]; ++offset)
            segment = CombineTransforms(segment, restLocal[static_cast<size_t>(joints[offset])]);
        const float length =
            (commonRest[static_cast<size_t>(joints[offsets[i - 1u]])].scale * segment.position).Length();
        result[i] = result[i - 1u] + length;
        if (!std::isfinite(result[i]) || result[i] <= result[i - 1u]) {
            for (size_t j = 1u; j < result.size(); ++j)
                result[j] = static_cast<float>(j) / static_cast<float>(result.size() - 1u);
            return result;
        }
    }
    const float length = result.back();
    for (float& value : result)
        value /= length;
    return result;
}

std::vector<float> ComputeSubSpanParameters(std::span<const Transform> restLocal,
                                            std::span<const Transform> commonRest,
                                            std::span<const int32_t> joints,
                                            std::span<const size_t> offsets,
                                            size_t startActive,
                                            size_t endActive) {
    const size_t n = endActive - startActive + 1u;
    std::vector<float> result(n, 0.0f);
    if (n <= 1u)
        return result;
    for (size_t i = 1u; i < n; ++i) {
        Transform segment;
        const size_t prevOff = offsets[startActive + i - 1u];
        const size_t curOff = offsets[startActive + i];
        for (size_t offset = prevOff + 1u; offset <= curOff; ++offset)
            segment = CombineTransforms(segment, restLocal[static_cast<size_t>(joints[offset])]);
        const float length =
            (commonRest[static_cast<size_t>(joints[prevOff])].scale * segment.position).Length();
        result[i] = result[i - 1u] + length;
        if (!std::isfinite(result[i]) || result[i] <= result[i - 1u]) {
            for (size_t j = 1u; j < n; ++j)
                result[j] = static_cast<float>(j) / static_cast<float>(n - 1u);
            return result;
        }
    }
    const float length = result.back();
    for (float& value : result)
        value /= length;
    result.front() = 0.0f;
    result.back() = 1.0f;
    return result;
}

void BuildContinuousMap(FkChainState& st,
                        std::span<const Transform> srcRest,
                        std::span<const Transform> srcCommonRest,
                        std::span<const Transform> tgtRest,
                        std::span<const Transform> tgtCommonRest) {
    const auto sourceT = ComputeArcParameters(srcRest, srcCommonRest, st.source, st.sourceOffsets);
    const auto targetT = ComputeArcParameters(tgtRest, tgtCommonRest, st.target, st.targetOffsets);
    st.continuousMap.lower.reserve(st.targetOffsets.size());
    st.continuousMap.upper.reserve(st.targetOffsets.size());
    st.continuousMap.alpha.reserve(st.targetOffsets.size());
    for (size_t i = 0u; i < st.targetOffsets.size(); ++i) {
        size_t hi = 0u;
        while (hi + 1u < sourceT.size() && sourceT[hi] < targetT[i])
            ++hi;
        const size_t lo = (hi == 0u) ? 0u : hi - 1u;
        st.continuousMap.lower.push_back(lo);
        st.continuousMap.upper.push_back(hi);
        st.continuousMap.alpha.push_back(
            hi == lo
                ? 0.0f
                : std::clamp((targetT[i] - sourceT[lo]) / (sourceT[hi] - sourceT[lo]),
                             0.0f, 1.0f));
    }
}

void BuildLandmarkMap(FkChainState& st,
                      std::span<const Transform> srcRest,
                      std::span<const Transform> srcCommonRest,
                      std::span<const Transform> tgtRest,
                      std::span<const Transform> tgtCommonRest,
                      std::span<const int32_t> rawLandmarks) {
    if (rawLandmarks.size() < 2u)
        return;

    std::vector<size_t> srcRawToActive(st.source.size(), kUnmapped);
    for (size_t a = 0u; a < st.sourceOffsets.size(); ++a)
        srcRawToActive[st.sourceOffsets[a]] = a;
    std::vector<size_t> tgtRawToActive(st.target.size(), kUnmapped);
    for (size_t a = 0u; a < st.targetOffsets.size(); ++a)
        tgtRawToActive[st.targetOffsets[a]] = a;

    std::vector<std::pair<size_t, size_t>> valid;
    valid.reserve(rawLandmarks.size() / 2u);
    for (size_t k = 0u; k + 1u < rawLandmarks.size(); k += 2u) {
        const int32_t srcRawInt = rawLandmarks[k];
        const int32_t tgtRawInt = rawLandmarks[k + 1u];
        if (srcRawInt < 0 || tgtRawInt < 0)
            continue;
        const size_t srcRaw = static_cast<size_t>(srcRawInt);
        const size_t tgtRaw = static_cast<size_t>(tgtRawInt);
        if (srcRaw >= st.source.size() || tgtRaw >= st.target.size())
            continue;
        const size_t sAct = srcRawToActive[srcRaw];
        const size_t tAct = tgtRawToActive[tgtRaw];
        if (sAct == kUnmapped || tAct == kUnmapped)
            continue;
        valid.emplace_back(sAct, tAct);
    }
    if (valid.empty())
        return;

    std::sort(valid.begin(), valid.end(), [](const auto& a, const auto& b) {
        return (a.second != b.second) ? (a.second < b.second) : (a.first < b.first);
    });

    std::vector<std::pair<size_t, size_t>> anchors;
    anchors.reserve(valid.size() + 2u);
    for (const auto& pair : valid) {
        if (!anchors.empty() &&
            (pair.first <= anchors.back().first || pair.second <= anchors.back().second)) {
            continue;
        }
        anchors.push_back(pair);
    }
    if (anchors.empty())
        return;

    if (anchors.front().first > 0u && anchors.front().second > 0u) {
        anchors.insert(anchors.begin(), {size_t(0), size_t(0)});
    }
    if (anchors.back().first + 1u < st.sourceOffsets.size() &&
        anchors.back().second + 1u < st.targetOffsets.size()) {
        anchors.emplace_back(st.sourceOffsets.size() - 1u, st.targetOffsets.size() - 1u);
    }

    st.landmarkMap.lower.assign(st.targetOffsets.size(), kUnmapped);
    st.landmarkMap.upper.assign(st.targetOffsets.size(), kUnmapped);
    st.landmarkMap.alpha.assign(st.targetOffsets.size(), 0.0f);

    for (const auto& [sIdx, tIdx] : anchors) {
        st.landmarkMap.lower[tIdx] = sIdx;
        st.landmarkMap.upper[tIdx] = sIdx;
        st.landmarkMap.alpha[tIdx] = 0.0f;
    }
    for (size_t k = 0u; k + 1u < anchors.size(); ++k) {
        const auto [s0, t0] = anchors[k];
        const auto [s1, t1] = anchors[k + 1u];
        if (t1 <= t0 + 1u)
            continue;
        const auto srcSubT = ComputeSubSpanParameters(
            srcRest, srcCommonRest, st.source, st.sourceOffsets, s0, s1);
        const auto tgtSubT = ComputeSubSpanParameters(
            tgtRest, tgtCommonRest, st.target, st.targetOffsets, t0, t1);
        for (size_t ti = 1u; ti < t1 - t0; ++ti) {
            const float u = tgtSubT[ti];
            size_t hi = 0u;
            while (hi + 1u < srcSubT.size() && srcSubT[hi] < u)
                ++hi;
            const size_t lo = (hi == 0u) ? 0u : hi - 1u;
            const float denom = srcSubT[hi] - srcSubT[lo];
            const float a = (hi == lo || denom <= 0.0f)
                ? 0.0f
                : std::clamp((u - srcSubT[lo]) / denom, 0.0f, 1.0f);
            st.landmarkMap.lower[t0 + ti] = s0 + lo;
            st.landmarkMap.upper[t0 + ti] = s0 + hi;
            st.landmarkMap.alpha[t0 + ti] = a;
        }
    }
    const auto [lastSrc, lastTgt] = anchors.back();
    for (size_t t = lastTgt + 1u; t < st.targetOffsets.size(); ++t) {
        st.landmarkMap.lower[t] = lastSrc;
        st.landmarkMap.upper[t] = lastSrc;
        st.landmarkMap.alpha[t] = 0.0f;
    }
    st.hasLandmarks = true;
}

bool SpanEqualsVector(std::span<const int32_t> a, const std::vector<int32_t>& b) noexcept {
    if (a.size() != b.size()) return false;
    return std::equal(a.begin(), a.end(), b.begin());
}

} // namespace

bool RegisterFkChainModifier(clay::ext::RetargetRegistry& registry,
                             const clay::ext::HostContext& host,
                             std::string& error) {
    clay::ext::RetargetModifierSpec<FkChainState> spec;
    spec.id = "clay.retarget.fkChain";
    spec.displayName = "FK Chain";
    spec.description = "Distributes articulated rotation motion across source and target joint chains by normalized arc length or anatomical landmarks.";
    spec.priority = 20;
    spec.stageMode = CLAY_RETARGET_STAGE_IN_PLAN;
    spec.params = {
        clay::ext::RetargetParamSpec{
            "rotationSpace", "Rotation Space", "",
            CLAY_RETARGET_PARAM_ENUM, CLAY_VAL_STRING, 0.0, 0.0, 1.0,
            "Global", {"Global", "Local"}},
        clay::ext::RetargetParamSpec{
            "chainMode", "Chain Mode", "",
            CLAY_RETARGET_PARAM_ENUM, CLAY_VAL_STRING, 0.0, 0.0, 2.0,
            "Auto", {"Auto", "Landmark", "Continuous"}},
    };
    spec.resetState = [](FkChainState& st) {
        st.prepared = false;
    };
    spec.evaluate = [](FkChainState& st,
                       clay::ext::RetargetEvalView& view,
                       std::string& err) -> bool {
        const auto boundSrc = view.BoundSourceIndices();
        const auto boundTgt = view.BoundTargetIndices();
        if (boundSrc.empty() && boundTgt.empty())
            return true;

        const float strength = view.Strength();
        if (!ValidateStrength(strength, err))
            return false;

        const std::string_view spaceStr = view.SettingString("rotationSpace", {});
        const bool isLocal = !spaceStr.empty()
            ? (spaceStr == "Local")
            : (view.SettingInt32("rotationSpace", 0) != 0);

        const std::string_view modeStr = view.SettingString("chainMode", {});
        const bool isContinuous = !modeStr.empty()
            ? (modeStr == "Continuous")
            : (view.SettingInt32("chainMode", 0) == 2);

        const auto rawLandmarks = view.SettingInt32Array("chainLandmarks");

        const auto srcPose = AsTransforms(view.SourcePoseLocal());
        auto tgtPose = AsMutableTransforms(view.TargetPoseLocal());
        const auto srcParents = view.SourceParents();
        const auto tgtParents = view.TargetParents();

        if (!st.prepared || view.ResetState() ||
            st.sourceCount != srcPose.size() || st.targetCount != tgtPose.size() ||
            !SpanEqualsVector(boundSrc, st.source) || !SpanEqualsVector(boundTgt, st.target) ||
            !SpanEqualsVector(rawLandmarks, st.cachedLandmarks)) {
            const auto srcRest = AsTransforms(view.SourceRestLocal());
            const auto tgtRest = AsTransforms(view.TargetRestLocal());
            if (srcParents.size() != srcPose.size() || tgtParents.size() != tgtPose.size() ||
                srcRest.size() != srcPose.size() || tgtRest.size() != tgtPose.size()) {
                err = "FK Chain requires calibrated source and target rest hierarchies.";
                return false;
            }
            if (!ValidateChainIndices(srcParents, boundSrc, err) ||
                !ValidateChainIndices(tgtParents, boundTgt, err)) {
                return false;
            }

            PreparedJointChain srcChain, tgtChain;
            if (!srcChain.Init(boundSrc, srcParents, view.SourceIgnored(), err) ||
                !tgtChain.Init(boundTgt, tgtParents, view.TargetIgnored(), err)) {
                return false;
            }

            const Quat srcCommonRot = ToQuat(view.SourceCommonRotation()).Normalized();
            const Quat tgtCommonRot = ToQuat(view.TargetCommonRotation()).Normalized();
            const auto srcCommonRest = ResolveCommonRest(
                srcParents, srcRest, srcCommonRot, view.SourceRestWorld(), st.srcCommonScratch);
            const auto tgtCommonRest = ResolveCommonRest(
                tgtParents, tgtRest, tgtCommonRot, view.TargetRestWorld(), st.tgtCommonScratch);

            st.source.assign(boundSrc.begin(), boundSrc.end());
            st.target.assign(boundTgt.begin(), boundTgt.end());
            st.cachedLandmarks.assign(rawLandmarks.begin(), rawLandmarks.end());
            st.sourceCount = static_cast<uint32_t>(srcPose.size());
            st.targetCount = static_cast<uint32_t>(tgtPose.size());
            st.sourceOffsets = srcChain.ActiveOffsets();
            st.targetOffsets = tgtChain.ActiveOffsets();
            st.srcCommonRot = srcCommonRot;
            st.tgtCommonRot = tgtCommonRot;
            st.sourceParent = ParentRestRotation(srcParents, srcCommonRest, srcCommonRot, st.source.front());
            st.targetParent = ParentRestRotation(tgtParents, tgtCommonRest, tgtCommonRot, st.target.front());

            st.inverseSourceRest.clear();
            st.targetRest.clear();
            st.continuousMap.Clear();
            st.landmarkMap.Clear();
            st.hasLandmarks = false;
            st.motion.clear();

            if (!st.sourceOffsets.empty() && !st.targetOffsets.empty()) {
                st.inverseSourceRest.reserve(st.sourceOffsets.size());
                for (size_t offset : st.sourceOffsets) {
                    st.inverseSourceRest.push_back(
                        srcCommonRest[static_cast<size_t>(st.source[offset])].rotation.Conjugate());
                }
                st.motion.resize(st.sourceOffsets.size());

                st.targetRest.reserve(st.targetOffsets.size());
                for (size_t offset : st.targetOffsets) {
                    st.targetRest.push_back(
                        tgtCommonRest[static_cast<size_t>(st.target[offset])].rotation);
                }

                BuildContinuousMap(st, srcRest, srcCommonRest, tgtRest, tgtCommonRest);
                BuildLandmarkMap(st, srcRest, srcCommonRest, tgtRest, tgtCommonRest, rawLandmarks);
            }
            st.prepared = true;
        }

        if (!isLocal &&
            (srcParents.size() != srcPose.size() || tgtParents.size() != tgtPose.size())) {
            err = "Chain pose does not match skeleton calibration.";
            return false;
        }

        if (strength == 0.0f || st.motion.empty() || st.targetOffsets.empty())
            return true;

        Quat accumulated = isLocal
            ? st.sourceParent
            : CommonPose(srcParents, st.srcCommonRot, srcPose,
                         srcParents[static_cast<size_t>(st.source.front())]).rotation;
        size_t active = 0u;
        for (size_t i = 0u; i < st.source.size(); ++i) {
            const size_t sj = static_cast<size_t>(st.source[i]);
            if (sj >= srcPose.size()) {
                err = "Source chain is outside the supplied pose.";
                return false;
            }
            Quat rot;
            if (!ValidateRotation(srcPose[sj].rotation, rot, err))
                return false;
            accumulated = (accumulated * rot).Normalized();
            if (active < st.sourceOffsets.size() && i == st.sourceOffsets[active]) {
                st.motion[active] = (accumulated * st.inverseSourceRest[active]).Normalized();
                ++active;
            }
        }

        const MappingTable& map = (!isContinuous && st.hasLandmarks)
            ? st.landmarkMap
            : st.continuousMap;
        Quat parent = isLocal
            ? st.targetParent
            : CommonPose(tgtParents, st.tgtCommonRot, tgtPose,
                         tgtParents[static_cast<size_t>(st.target.front())]).rotation;
        active = 0u;
        for (size_t i = 0u; i < st.target.size(); ++i) {
            const size_t tj = static_cast<size_t>(st.target[i]);
            if (tj >= tgtPose.size()) {
                err = "Target chain is outside the supplied pose.";
                return false;
            }
            if (active < st.targetOffsets.size() && i == st.targetOffsets[active]) {
                if (map.lower[active] != kUnmapped) {
                    const Quat motion = (map.lower[active] == map.upper[active])
                        ? st.motion[map.lower[active]]
                        : Quat::Slerp(st.motion[map.lower[active]],
                                      st.motion[map.upper[active]],
                                      map.alpha[active]);
                    const Quat desired = (motion * st.targetRest[active]).Normalized();
                    tgtPose[tj].rotation = Quat::Slerp(
                        tgtPose[tj].rotation,
                        (parent.Conjugate() * desired).Normalized(),
                        strength);
                    // Blend local articulation once, preserving the established
                    // FK strength contract rather than compensating child locals.
                    parent = desired;
                } else {
                    parent = (parent * tgtPose[tj].rotation).Normalized();
                }
                ++active;
            } else {
                parent = (parent * tgtPose[tj].rotation).Normalized();
            }
        }
        return true;
    };

    return registry.Register(host, std::move(spec), error);
}

} // namespace clay::ext::retarget_modifiers
