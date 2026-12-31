/**
 * @file FkRotationModifier.cpp
 * @brief Clean-room FK Rotation retarget plan-stage modifier ("clay.retarget.fkRotation").
 */
#include "RetargetMath.hpp"
#include "RetargetModifiers.hpp"

#include <string>
#include <string_view>
#include <vector>

namespace clay::ext::retarget_modifiers {
namespace {

struct FkRotationState {
    bool prepared = false;
    int32_t sourceJoint = -1;
    int32_t targetJoint = -1;
    uint32_t sourceCount = 0u;
    uint32_t targetCount = 0u;
    bool ignored = false;
    Quat srcCommonRot = Quat::Identity();
    Quat tgtCommonRot = Quat::Identity();
    Quat left = Quat::Identity();
    Quat right = Quat::Identity();
    Quat invSrcCommonRest = Quat::Identity();
    Quat tgtCommonRest = Quat::Identity();
    std::vector<Transform> srcCommonScratch;
    std::vector<Transform> tgtCommonScratch;
};

} // namespace

bool RegisterFkRotationModifier(clay::ext::RetargetRegistry& registry,
                                const clay::ext::HostContext& host,
                                std::string& error) {
    clay::ext::RetargetModifierSpec<FkRotationState> spec;
    spec.id = "clay.retarget.fkRotation";
    spec.displayName = "FK Rotation";
    spec.description = "Transfers single-joint articulation in the shared calibration frame while preserving translation and scale.";
    spec.priority = 10;
    spec.stageMode = CLAY_RETARGET_STAGE_IN_PLAN;
    spec.params = {
        clay::ext::RetargetParamSpec{
            "rotationSpace", "Rotation Space", "",
            CLAY_RETARGET_PARAM_ENUM, CLAY_VAL_STRING, 0.0, 0.0, 1.0,
            "Global", {"Global", "Local"}},
    };
    spec.resetState = [](FkRotationState& st) {
        st.prepared = false;
    };
    spec.evaluate = [](FkRotationState& st,
                       clay::ext::RetargetEvalView& view,
                       std::string& err) -> bool {
        const auto boundSrc = view.BoundSourceIndices();
        const auto boundTgt = view.BoundTargetIndices();
        if (boundSrc.empty() && boundTgt.empty())
            return true;

        const float strength = view.Strength();
        if (!ValidateStrength(strength, err))
            return false;
        if (boundSrc.size() != 1u || boundTgt.size() != 1u) {
            err = "Modifier requires one source and one target joint.";
            return false;
        }

        const std::string_view spaceStr = view.SettingString("rotationSpace", {});
        const bool isLocal = !spaceStr.empty()
            ? (spaceStr == "Local")
            : (view.SettingInt32("rotationSpace", 0) != 0);

        const auto srcPose = AsTransforms(view.SourcePoseLocal());
        auto tgtPose = AsMutableTransforms(view.TargetPoseLocal());
        const auto srcParents = view.SourceParents();
        const auto tgtParents = view.TargetParents();
        const int32_t s0 = boundSrc[0];
        const int32_t t0 = boundTgt[0];
        if (s0 < 0 || t0 < 0 ||
            static_cast<size_t>(s0) >= srcPose.size() ||
            static_cast<size_t>(t0) >= tgtPose.size()) {
            err = "FK joint is outside the supplied pose.";
            return false;
        }

        if (!st.prepared || view.ResetState() ||
            st.sourceJoint != s0 || st.targetJoint != t0 ||
            st.sourceCount != srcPose.size() || st.targetCount != tgtPose.size()) {
            const auto srcRest = AsTransforms(view.SourceRestLocal());
            const auto tgtRest = AsTransforms(view.TargetRestLocal());
            if (srcParents.size() != srcPose.size() || tgtParents.size() != tgtPose.size() ||
                srcRest.size() != srcPose.size() || tgtRest.size() != tgtPose.size()) {
                err = "FK Rotation requires calibrated source and target rest hierarchies.";
                return false;
            }
            const Quat srcCommonRot = ToQuat(view.SourceCommonRotation()).Normalized();
            const Quat tgtCommonRot = ToQuat(view.TargetCommonRotation()).Normalized();
            const auto srcCommonRest = ResolveCommonRest(
                srcParents, srcRest, srcCommonRot, view.SourceRestWorld(), st.srcCommonScratch);
            const auto tgtCommonRest = ResolveCommonRest(
                tgtParents, tgtRest, tgtCommonRot, view.TargetRestWorld(), st.tgtCommonScratch);

            st.sourceJoint = s0;
            st.targetJoint = t0;
            st.sourceCount = static_cast<uint32_t>(srcPose.size());
            st.targetCount = static_cast<uint32_t>(tgtPose.size());
            st.ignored = IsJointIgnored(view.SourceIgnored(), s0) ||
                         IsJointIgnored(view.TargetIgnored(), t0);
            st.srcCommonRot = srcCommonRot;
            st.tgtCommonRot = tgtCommonRot;

            const Quat srcParentRot = ParentRestRotation(srcParents, srcCommonRest, srcCommonRot, s0);
            const Quat tgtParentRot = ParentRestRotation(tgtParents, tgtCommonRest, tgtCommonRot, t0);
            st.left = (tgtParentRot.Conjugate() * srcParentRot).Normalized();
            st.right = (srcRest[static_cast<size_t>(s0)].rotation.Conjugate() *
                        st.left.Conjugate() *
                        tgtRest[static_cast<size_t>(t0)].rotation).Normalized();
            st.invSrcCommonRest = srcCommonRest[static_cast<size_t>(s0)].rotation.Conjugate();
            st.tgtCommonRest = tgtCommonRest[static_cast<size_t>(t0)].rotation;
            st.prepared = true;
        }

        if (!isLocal &&
            (srcParents.size() != srcPose.size() || tgtParents.size() != tgtPose.size())) {
            err = "FK pose does not match skeleton calibration.";
            return false;
        }

        if (strength == 0.0f || st.ignored)
            return true;

        Quat rotation;
        if (!ValidateRotation(srcPose[static_cast<size_t>(s0)].rotation, rotation, err))
            return false;

        if (isLocal) {
            tgtPose[static_cast<size_t>(t0)].rotation = Quat::Slerp(
                tgtPose[static_cast<size_t>(t0)].rotation,
                (st.left * rotation * st.right).Normalized(),
                strength);
            return true;
        }

        const Quat srcLive = CommonPose(srcParents, st.srcCommonRot, srcPose, s0).rotation;
        const Quat motion = (srcLive * st.invSrcCommonRest).Normalized();
        const Quat desired = (motion * st.tgtCommonRest).Normalized();
        const Quat liveParent = CommonPose(
            tgtParents, st.tgtCommonRot, tgtPose, tgtParents[static_cast<size_t>(t0)]).rotation;
        const Quat desiredLocal = (liveParent.Conjugate() * desired).Normalized();
        tgtPose[static_cast<size_t>(t0)].rotation = Quat::Slerp(
            tgtPose[static_cast<size_t>(t0)].rotation, desiredLocal, strength);
        return true;
    };

    return registry.Register(host, std::move(spec), error);
}

} // namespace clay::ext::retarget_modifiers
