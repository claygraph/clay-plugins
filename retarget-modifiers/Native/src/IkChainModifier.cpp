/**
 * @file IkChainModifier.cpp
 * @brief Clean-room IK Chain retarget plan-stage modifier ("clay.retarget.ikChain").
 */
#include "RetargetMath.hpp"
#include "RetargetModifiers.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace clay::ext::retarget_modifiers {
namespace {

constexpr uint32_t kMinIterations = 1u;
constexpr uint32_t kMaxIterations = 128u;

struct IkChainState {
    bool prepared = false;
    uint32_t sourceCount = 0u;
    uint32_t targetCount = 0u;
    std::vector<int32_t> sourceChain;
    std::vector<int32_t> targetChain;
    std::optional<PreparedJointChain> targetPrepared;
    int32_t srcStart = -1;
    int32_t srcEnd = -1;
    float scale = 1.0f;
    Quat srcCommonRot = Quat::Identity();
    Quat invSrcEndCommonRestRot = Quat::Identity();
    Quat tgtEndCommonRestRot = Quat::Identity();
    Quat invTgtCommonFrameRot = Quat::Identity();
    std::vector<Vec3> compactAxes;
    std::vector<float> lengths;
    std::vector<Transform> physical;
    std::vector<Transform> expanded;
    std::vector<Transform> fk;
    std::vector<Transform> solved;
    std::vector<Transform> blended;
    std::vector<Transform> scratch;
    std::vector<Transform> srcCommonScratch;
    std::vector<Transform> tgtCommonScratch;
};

bool ValidateChain(std::span<const int32_t> parents,
                   std::span<const int32_t> joints,
                   const char* side,
                   std::string& error) {
    if (joints.size() < 2u) {
        error = std::string("IK Chain requires a ") + side + " chain with at least two joints.";
        return false;
    }
    for (size_t i = 0u; i < joints.size(); ++i) {
        if (joints[i] < 0 || static_cast<size_t>(joints[i]) >= parents.size()) {
            error = std::string("IK Chain ") + side + " joint is outside the skeleton.";
            return false;
        }
        if (i > 0u && parents[static_cast<size_t>(joints[i])] != joints[i - 1u]) {
            error = std::string("IK Chain ") + side + " chain must be contiguous and parent-first.";
            return false;
        }
    }
    return true;
}

bool SpanEqualsVector(std::span<const int32_t> a, const std::vector<int32_t>& b) noexcept {
    if (a.size() != b.size()) return false;
    return std::equal(a.begin(), a.end(), b.begin());
}

} // namespace

bool RegisterIkChainModifier(clay::ext::RetargetRegistry& registry,
                             const clay::ext::HostContext& host,
                             std::string& error) {
    clay::ext::RetargetModifierSpec<IkChainState> spec;
    spec.id = "clay.retarget.ikChain";
    spec.displayName = "IK Chain";
    spec.description = "Solves Standard limb IK or Dense XPBD chain IK from scaled source end-effector displacement and optional end rotation.";
    spec.priority = 30;
    spec.stageMode = CLAY_RETARGET_STAGE_IN_PLAN;
    spec.params = {
        clay::ext::RetargetParamSpec{
            "ikSolver", "IK Solver", "",
            CLAY_RETARGET_PARAM_ENUM, CLAY_VAL_STRING, 0.0, 0.0, 1.0,
            "Standard", {"Standard", "Dense"}},
        clay::ext::RetargetParamSpec{
            "softIk", "Soft IK", "",
            CLAY_RETARGET_PARAM_FLOAT, CLAY_VAL_FLOAT, 0.0, 0.0, 1.0, {}, {}},
        clay::ext::RetargetParamSpec{
            "stretch", "Stretch", "",
            CLAY_RETARGET_PARAM_FLOAT, CLAY_VAL_FLOAT, 0.0, 0.0, 1.0, {}, {}},
        clay::ext::RetargetParamSpec{
            "bendStiffness", "Bend Stiffness", "",
            CLAY_RETARGET_PARAM_FLOAT, CLAY_VAL_FLOAT, 0.25, 0.0, 1.0, {}, {}},
        clay::ext::RetargetParamSpec{
            "iterationCount", "Iterations", "",
            CLAY_RETARGET_PARAM_INT, CLAY_VAL_UINT32, 24.0, 1.0, 128.0, {}, {}},
        clay::ext::RetargetParamSpec{
            "matchEndRotation", "Match End Rotation", "",
            CLAY_RETARGET_PARAM_BOOL, CLAY_VAL_BOOL, 1.0, 0.0, 1.0, {}, {}},
    };
    spec.resetState = [](IkChainState& st) {
        st.prepared = false;
    };
    spec.evaluate = [](IkChainState& st,
                       clay::ext::RetargetEvalView& view,
                       std::string& err) -> bool {
        const auto boundSrc = view.BoundSourceIndices();
        const auto boundTgt = view.BoundTargetIndices();
        if (boundSrc.empty() && boundTgt.empty())
            return true;

        const float strength = view.Strength();
        if (!ValidateStrength(strength, err))
            return false;

        const float softIk = view.SettingFloat("softIk", 0.0f);
        const float stretch = view.SettingFloat("stretch", 0.0f);
        const float bendStiffness = view.SettingFloat("bendStiffness", 0.25f);
        const uint32_t iterationCount = view.SettingUInt32("iterationCount", 24u);
        const bool matchEndRotation = view.SettingBool("matchEndRotation", true);
        const std::string_view solverStr = view.SettingString("ikSolver", {});
        const bool denseMode = !solverStr.empty()
            ? (solverStr == "Dense")
            : (view.SettingInt32("ikSolver", 0) != 0);

        if (!std::isfinite(softIk) || !std::isfinite(stretch) || !std::isfinite(bendStiffness) ||
            softIk < 0.0f || softIk > 1.0f || stretch < 0.0f || stretch > 1.0f ||
            bendStiffness < 0.0f || bendStiffness > 1.0f ||
            iterationCount < kMinIterations || iterationCount > kMaxIterations) {
            err = "Invalid IK Chain solver parameters.";
            return false;
        }

        const auto srcPose = AsTransforms(view.SourcePoseLocal());
        auto tgtPose = AsMutableTransforms(view.TargetPoseLocal());
        const auto srcParents = view.SourceParents();
        const auto tgtParents = view.TargetParents();

        if (!st.prepared || view.ResetState() ||
            st.sourceCount != srcPose.size() || st.targetCount != tgtPose.size() ||
            !SpanEqualsVector(boundSrc, st.sourceChain) ||
            !SpanEqualsVector(boundTgt, st.targetChain)) {
            const auto srcRest = AsTransforms(view.SourceRestLocal());
            const auto tgtRest = AsTransforms(view.TargetRestLocal());
            if (srcParents.size() != srcPose.size() || tgtParents.size() != tgtPose.size() ||
                srcRest.size() != srcPose.size() || tgtRest.size() != tgtPose.size()) {
                err = "IK Chain requires calibrated source and target rest hierarchies.";
                return false;
            }
            if (!ValidateChain(srcParents, boundSrc, "source", err) ||
                !ValidateChain(tgtParents, boundTgt, "target", err)) {
                return false;
            }

            auto rawAxes = view.BendAxes();
            if (rawAxes.empty())
                rawAxes = view.SettingVec3Array("bendAxes");
            if (rawAxes.size() != boundTgt.size()) {
                err = "A bend axis is required for each target chain joint.";
                return false;
            }

            const auto tgtIgnored = view.TargetIgnored();
            std::vector<Vec3> normalizedAxes(rawAxes.size());
            for (size_t i = 0u; i < rawAxes.size(); ++i) {
                Vec3 axis = ToVec3(rawAxes[i]);
                if (IsJointIgnored(tgtIgnored, boundTgt[i]))
                    axis = {1.0f, 0.0f, 0.0f};
                if (!IsFinite(axis) || axis.LengthSq() < 1e-8f) {
                    err = "Bend axes must be finite and nonzero.";
                    return false;
                }
                axis /= axis.Length();
                normalizedAxes[i] = axis;
            }

            PreparedJointChain srcPrepared;
            if (!srcPrepared.Init(boundSrc, srcParents, view.SourceIgnored(), err))
                return false;
            st.targetPrepared.emplace();
            if (!st.targetPrepared->Init(boundTgt, tgtParents, tgtIgnored, err))
                return false;

            st.sourceChain.assign(boundSrc.begin(), boundSrc.end());
            st.targetChain.assign(boundTgt.begin(), boundTgt.end());
            st.sourceCount = static_cast<uint32_t>(srcPose.size());
            st.targetCount = static_cast<uint32_t>(tgtPose.size());
            st.compactAxes.clear();
            st.lengths.clear();
            st.fk.clear();

            const auto& srcOffsets = srcPrepared.SolveOffsets();
            const auto& tgtOffsets = st.targetPrepared->SolveOffsets();
            st.prepared = true;
            if (srcOffsets.size() < 2u || tgtOffsets.size() < 2u)
                return true;

            const Quat srcCommonRot = ToQuat(view.SourceCommonRotation()).Normalized();
            const Quat tgtCommonRot = ToQuat(view.TargetCommonRotation()).Normalized();
            const auto srcCommonRest = ResolveCommonRest(
                srcParents, srcRest, srcCommonRot, view.SourceRestWorld(), st.srcCommonScratch);
            const auto tgtCommonRest = ResolveCommonRest(
                tgtParents, tgtRest, tgtCommonRot, view.TargetRestWorld(), st.tgtCommonScratch);

            st.srcCommonRot = srcCommonRot;
            st.srcStart = st.sourceChain[srcOffsets.front()];
            st.srcEnd = st.sourceChain[srcOffsets.back()];
            const int32_t tgtStart = st.targetChain[tgtOffsets.front()];
            const int32_t tgtEnd = st.targetChain[tgtOffsets.back()];

            st.compactAxes.reserve(tgtOffsets.size());
            for (size_t offset : tgtOffsets)
                st.compactAxes.push_back(normalizedAxes[offset]);

            st.lengths.reserve(tgtOffsets.size() - 1u);
            for (size_t i = 1u; i < tgtOffsets.size(); ++i) {
                const float len = (tgtCommonRest[static_cast<size_t>(st.targetChain[tgtOffsets[i]])].position -
                                   tgtCommonRest[static_cast<size_t>(st.targetChain[tgtOffsets[i - 1u]])].position).Length();
                if (!std::isfinite(len) || len <= 0.0f)
                    return true;
                st.lengths.push_back(len);
            }

            const float srcRestChord =
                (srcCommonRest[static_cast<size_t>(st.srcEnd)].position -
                 srcCommonRest[static_cast<size_t>(st.srcStart)].position).Length();
            const float tgtRestChord =
                (tgtCommonRest[static_cast<size_t>(tgtEnd)].position -
                 tgtCommonRest[static_cast<size_t>(tgtStart)].position).Length();
            if (std::isfinite(srcRestChord) && std::isfinite(tgtRestChord) &&
                srcRestChord > 1e-6f && tgtRestChord > 1e-6f) {
                st.scale = tgtRestChord / srcRestChord;
            } else {
                float srcTotal = 0.0f, tgtTotal = 0.0f;
                for (size_t i = 1u; i < srcOffsets.size(); ++i) {
                    srcTotal += (srcCommonRest[static_cast<size_t>(st.sourceChain[srcOffsets[i]])].position -
                                 srcCommonRest[static_cast<size_t>(st.sourceChain[srcOffsets[i - 1u]])].position).Length();
                }
                for (float len : st.lengths)
                    tgtTotal += len;
                if (!std::isfinite(srcTotal) || !std::isfinite(tgtTotal) ||
                    srcTotal <= 1e-6f || tgtTotal <= 1e-6f) {
                    return true;
                }
                st.scale = tgtTotal / srcTotal;
            }
            if (!std::isfinite(st.scale) || st.scale <= 0.0f)
                return true;

            st.invSrcEndCommonRestRot = srcCommonRest[static_cast<size_t>(st.srcEnd)].rotation.Conjugate();
            st.tgtEndCommonRestRot = tgtCommonRest[static_cast<size_t>(tgtEnd)].rotation;
            st.invTgtCommonFrameRot = tgtCommonRot.Conjugate();

            st.physical.resize(st.targetChain.size());
            st.expanded.resize(st.targetChain.size());
            st.fk.resize(tgtOffsets.size());
            st.solved.resize(tgtOffsets.size());
            st.blended.resize(tgtOffsets.size());
            st.scratch.resize(tgtOffsets.size());
        }

        if (strength == 0.0f || st.fk.size() < 2u)
            return true;

        const Transform srcStartCommon = CommonPose(srcParents, st.srcCommonRot, srcPose, st.srcStart);
        const Transform srcEndCommon = CommonPose(srcParents, st.srcCommonRot, srcPose, st.srcEnd);
        const Vec3 srcVecCommon = srcEndCommon.position - srcStartCommon.position;
        const Vec3 tgtVecObj = Rotate(st.invTgtCommonFrameRot, srcVecCommon * st.scale);
        if (!IsFinite(tgtVecObj) || tgtVecObj.LengthSq() <= 1e-10f)
            return true;

        const Transform rootParent = ObjectPose(
            tgtParents, tgtPose, tgtParents[static_cast<size_t>(st.targetChain.front())]);
        for (size_t i = 0u; i < st.targetChain.size(); ++i)
            st.physical[i] = tgtPose[static_cast<size_t>(st.targetChain[i])];
        if (RetargetScaleCollapsed(rootParent.scale) ||
            std::any_of(st.physical.begin(), st.physical.end(),
                        [](const Transform& v) { return RetargetScaleCollapsed(v.scale); })) {
            return true;
        }

        st.targetPrepared->Pack(st.physical, st.fk);
        const Transform tgtStartObj = CombineTransforms(rootParent, st.fk[0]);
        Transform goal = tgtStartObj;
        for (size_t i = 1u; i < st.fk.size(); ++i)
            goal = CombineTransforms(goal, st.fk[i]);
        goal.position = tgtStartObj.position + tgtVecObj;
        if (matchEndRotation) {
            const Quat srcEndDelta = (srcEndCommon.rotation * st.invSrcEndCommonRestRot).Normalized();
            const Quat desiredEndCommon = (srcEndDelta * st.tgtEndCommonRestRot).Normalized();
            goal.rotation = (st.invTgtCommonFrameRot * desiredEndCommon).Normalized();
        }
        if (!IsFinite(goal))
            return true;

        const bool solvedOk = denseMode
            ? view.SolveDenseChainIk(
                  ToClayTransform(rootParent),
                  ToClayTransform(goal),
                  AsClayTransforms(st.fk),
                  AsClayVec3s(st.compactAxes),
                  st.lengths,
                  softIk,
                  stretch,
                  bendStiffness,
                  iterationCount,
                  AsMutableClayTransforms(st.solved),
                  AsMutableClayTransforms(st.scratch))
            : view.SolveLimbIk(
                  ToClayTransform(rootParent),
                  ToClayTransform(goal),
                  AsClayTransforms(st.fk),
                  AsClayVec3s(st.compactAxes),
                  st.lengths,
                  softIk,
                  stretch,
                  AsMutableClayTransforms(st.solved),
                  AsMutableClayTransforms(st.scratch));
        if (!solvedOk)
            return true;

        const std::span<const Transform> compactResult = [&]() -> std::span<const Transform> {
            if (strength >= 1.0f) return st.solved;
            for (size_t i = 0u; i < st.fk.size(); ++i)
                st.blended[i] = BlendTransforms(st.fk[i], st.solved[i], strength);
            return st.blended;
        }();

        st.targetPrepared->Expand(compactResult, st.physical, st.expanded);
        for (size_t i = 0u; i < st.targetChain.size(); ++i)
            tgtPose[static_cast<size_t>(st.targetChain[i])] = st.expanded[i];
        return true;
    };

    return registry.Register(host, std::move(spec), error);
}

} // namespace clay::ext::retarget_modifiers
