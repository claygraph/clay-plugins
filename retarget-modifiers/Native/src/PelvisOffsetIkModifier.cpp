/**
 * @file PelvisOffsetIkModifier.cpp
 * @brief Clean-room Pelvis Offset IK retarget plan-stage modifier ("clay.retarget.pelvisOffsetIk").
 */
#include "RetargetMath.hpp"
#include "RetargetModifiers.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <string>
#include <unordered_set>
#include <vector>

namespace clay::ext::retarget_modifiers {
namespace {

struct RuntimePin {
    int32_t contact = -1;
    std::vector<int32_t> limb;
    std::optional<PreparedJointChain> chain;
    std::vector<Vec3> axes;
    std::vector<float> lengths;
    std::vector<Transform> physical;
    std::vector<Transform> expanded;
    std::vector<Transform> fk;
    std::vector<Transform> solved;
    std::vector<Transform> scratch;
    float weight = 1.0f;
    bool valid = true;
};

struct PelvisOffsetIkState {
    bool prepared = false;
    uint32_t targetCount = 0u;
    int32_t pelvis = -1;
    Quat tgtCommonRot = Quat::Identity();
    std::vector<RuntimePin> pins;
    std::vector<Transform> goals;
    std::vector<int32_t> cachedContacts;
    std::vector<int32_t> cachedLimbCounts;
    std::vector<int32_t> cachedLimbIndices;
    std::vector<Vec3> cachedBendAxes;
    std::vector<Transform> tgtCommonScratch;
};

bool SpanEqInt(std::span<const int32_t> a, const std::vector<int32_t>& b) noexcept {
    return a.size() == b.size() && std::equal(a.begin(), a.end(), b.begin());
}

bool SpanEqVec3(std::span<const ClayVec3> a, const std::vector<Vec3>& b) noexcept {
    if (a.size() != b.size()) return false;
    for (size_t i = 0u; i < a.size(); ++i) {
        if (a[i].x != b[i].x || a[i].y != b[i].y || a[i].z != b[i].z)
            return false;
    }
    return true;
}

Quat EulerXyzDegreesToQuat(Vec3 r) noexcept {
    constexpr float kRadians = 0.01745329251994329577f;
    return (Quat::FromAxisAngle({0.0f, 0.0f, 1.0f}, std::remainder(r.z, 360.0f) * kRadians) *
            Quat::FromAxisAngle({0.0f, 1.0f, 0.0f}, std::remainder(r.y, 360.0f) * kRadians) *
            Quat::FromAxisAngle({1.0f, 0.0f, 0.0f}, std::remainder(r.x, 360.0f) * kRadians))
        .Normalized();
}

} // namespace

bool RegisterPelvisOffsetIkModifier(clay::ext::RetargetRegistry& registry,
                                    const clay::ext::HostContext& host,
                                    std::string& error) {
    clay::ext::RetargetModifierSpec<PelvisOffsetIkState> spec;
    spec.id = "clay.retarget.pelvisOffsetIk";
    spec.displayName = "Pelvis Offset IK";
    spec.description = "Applies common-frame pelvis translation and Euler XYZ rotation offsets while preserving pinned limb contacts via IK.";
    spec.priority = 40;
    spec.stageMode = CLAY_RETARGET_STAGE_IN_PLAN;
    spec.params = {
        clay::ext::RetargetParamSpec{
            "translation", "Translation", "target units",
            CLAY_RETARGET_PARAM_VEC3, CLAY_VAL_VEC3F, 0.0, -1e9, 1e9, {}, {}},
        clay::ext::RetargetParamSpec{
            "rotation", "Rotation", "degrees",
            CLAY_RETARGET_PARAM_VEC3, CLAY_VAL_VEC3F, 0.0, -1e9, 1e9, {}, {}},
        clay::ext::RetargetParamSpec{
            "softIk", "Soft IK", "",
            CLAY_RETARGET_PARAM_FLOAT, CLAY_VAL_FLOAT, 0.0, 0.0, 1.0, {}, {}},
        clay::ext::RetargetParamSpec{
            "stretch", "Stretch", "",
            CLAY_RETARGET_PARAM_FLOAT, CLAY_VAL_FLOAT, 0.0, 0.0, 1.0, {}, {}},
    };
    spec.resetState = [](PelvisOffsetIkState& st) {
        st.prepared = false;
    };
    spec.evaluate = [](PelvisOffsetIkState& st,
                       clay::ext::RetargetEvalView& view,
                       std::string& err) -> bool {
        const auto boundSrc = view.BoundSourceIndices();
        const auto boundTgt = view.BoundTargetIndices();
        if (boundSrc.empty() && boundTgt.empty())
            return true;

        const float strength = view.Strength();
        if (!ValidateStrength(strength, err))
            return false;
        if (boundTgt.empty()) {
            err = "Pelvis Offset IK requires a target pelvis joint.";
            return false;
        }

        const Vec3 translation = ToVec3(view.SettingVec3("translation", {0.0f, 0.0f, 0.0f}));
        const Vec3 rotationDeg = ToVec3(view.SettingVec3("rotation", {0.0f, 0.0f, 0.0f}));
        const float softIk = view.SettingFloat("softIk", 0.0f);
        const float stretch = view.SettingFloat("stretch", 0.0f);
        if (!IsFinite(translation) || !IsFinite(rotationDeg) ||
            !std::isfinite(softIk) || !std::isfinite(stretch) ||
            softIk < 0.0f || softIk > 1.0f || stretch < 0.0f || stretch > 1.0f) {
            err = "Pelvis Offset IK needs finite offsets and IK settings between zero and one.";
            return false;
        }

        const auto pinContacts = view.SettingInt32Array("pinContacts");
        const auto pinWeights = view.SettingFloatArray("pinWeights");
        const auto pinLimbCounts = view.SettingInt32Array("pinLimbCounts");
        const auto pinLimbIndices = view.SettingInt32Array("pinLimbIndices");
        const auto pinBendAxes = view.SettingVec3Array("pinBendAxes");

        auto tgtPose = AsMutableTransforms(view.TargetPoseLocal());
        const auto tgtParents = view.TargetParents();
        const int32_t pelvis = boundTgt[0];
        if (pelvis < 0 || static_cast<size_t>(pelvis) >= tgtPose.size()) {
            err = "Pelvis joint is outside the target skeleton.";
            return false;
        }

        const bool topologyChanged =
            !st.prepared || view.ResetState() ||
            st.pelvis != pelvis || st.targetCount != tgtPose.size() ||
            !SpanEqInt(pinContacts, st.cachedContacts) ||
            !SpanEqInt(pinLimbCounts, st.cachedLimbCounts) ||
            !SpanEqInt(pinLimbIndices, st.cachedLimbIndices) ||
            !SpanEqVec3(pinBendAxes, st.cachedBendAxes);

        if (topologyChanged) {
            const auto tgtRest = AsTransforms(view.TargetRestLocal());
            if (tgtParents.size() != tgtPose.size() || tgtRest.size() != tgtPose.size()) {
                err = "Pelvis Offset IK requires calibrated target rest hierarchy.";
                return false;
            }
            const Quat tgtCommonRot = ToQuat(view.TargetCommonRotation()).Normalized();
            const auto tgtCommonRest = ResolveCommonRest(
                tgtParents, tgtRest, tgtCommonRot, view.TargetRestWorld(), st.tgtCommonScratch);
            const auto tgtIgnored = view.TargetIgnored();

            const size_t pinCount = pinContacts.size();
            if (pinWeights.size() != pinCount || pinLimbCounts.size() != pinCount ||
                pinBendAxes.size() != pinLimbIndices.size()) {
                err = "Invalid pelvis offset pin payload shape.";
                return false;
            }

            st.pins.clear();
            st.pins.reserve(pinCount);
            st.goals.resize(pinCount);
            std::unordered_set<int32_t> contacts, drivenJoints;

            size_t cursor = 0u;
            for (size_t i = 0u; i < pinCount; ++i) {
                const int32_t contact = pinContacts[i];
                const int32_t limbLen = pinLimbCounts[i];
                const float weight = pinWeights[i];
                if (limbLen < 2 || cursor + static_cast<size_t>(limbLen) > pinLimbIndices.size() ||
                    contact < 0 || static_cast<size_t>(contact) >= tgtPose.size() ||
                    !std::isfinite(weight) || weight < 0.0f || weight > 1.0f) {
                    err = "Each pin needs a valid contact, limb, bend axes and weight between zero and one.";
                    return false;
                }
                if (!contacts.insert(contact).second) {
                    err = "Pelvis Offset IK cannot pin the same contact twice.";
                    return false;
                }

                RuntimePin runtime;
                runtime.contact = contact;
                runtime.weight = weight;
                runtime.limb.assign(
                    pinLimbIndices.begin() + static_cast<std::ptrdiff_t>(cursor),
                    pinLimbIndices.begin() + static_cast<std::ptrdiff_t>(cursor + static_cast<size_t>(limbLen)));

                for (int32_t joint : runtime.limb) {
                    if (joint < 0 || static_cast<size_t>(joint) >= tgtPose.size()) {
                        err = "Pinned limb joint is outside the target skeleton.";
                        return false;
                    }
                    if (joint == pelvis) {
                        err = "A pinned limb cannot include the pelvis joint.";
                        return false;
                    }
                }
                for (int32_t joint : runtime.limb) {
                    if (!drivenJoints.insert(joint).second) {
                        err = "Pinned limbs cannot share driven joints.";
                        return false;
                    }
                }
                int32_t ancestor = contact;
                while (ancestor >= 0 && ancestor != runtime.limb.back())
                    ancestor = tgtParents[static_cast<size_t>(ancestor)];
                if (ancestor < 0) {
                    err = "Pin contact must descend from its limb tip.";
                    return false;
                }

                runtime.chain.emplace();
                if (!runtime.chain->Init(runtime.limb, tgtParents, tgtIgnored, err))
                    return false;

                std::vector<Vec3> normalizedAxes(static_cast<size_t>(limbLen));
                for (size_t j = 0u; j < static_cast<size_t>(limbLen); ++j) {
                    Vec3 axis = ToVec3(pinBendAxes[cursor + j]);
                    if (!IsFinite(axis) || axis.LengthSq() < 1e-8f) {
                        err = "Pin bend axes must be finite and nonzero.";
                        return false;
                    }
                    axis /= axis.Length();
                    normalizedAxes[j] = axis;
                }
                cursor += static_cast<size_t>(limbLen);

                const auto& offsets = runtime.chain->SolveOffsets();
                runtime.axes.reserve(offsets.size());
                for (size_t offset : offsets)
                    runtime.axes.push_back(normalizedAxes[offset]);
                for (size_t j = 1u; j < offsets.size(); ++j) {
                    const float len =
                        (tgtCommonRest[static_cast<size_t>(runtime.limb[offsets[j]])].position -
                         tgtCommonRest[static_cast<size_t>(runtime.limb[offsets[j - 1u]])].position).Length();
                    if (!std::isfinite(len) || len <= 0.0f)
                        break;
                    runtime.lengths.push_back(len);
                }
                if (offsets.size() < 2u || runtime.lengths.size() + 1u != offsets.size()) {
                    runtime.valid = false;
                } else {
                    runtime.physical.resize(runtime.limb.size());
                    runtime.expanded.resize(runtime.limb.size());
                    runtime.fk.resize(offsets.size());
                    runtime.solved.resize(offsets.size());
                    runtime.scratch.resize(offsets.size());
                }
                st.pins.push_back(std::move(runtime));
            }
            if (cursor != pinLimbIndices.size()) {
                err = "Pelvis Offset IK pin limb count mismatch.";
                return false;
            }

            st.pelvis = pelvis;
            st.targetCount = static_cast<uint32_t>(tgtPose.size());
            st.tgtCommonRot = tgtCommonRot;
            st.cachedContacts.assign(pinContacts.begin(), pinContacts.end());
            st.cachedLimbCounts.assign(pinLimbCounts.begin(), pinLimbCounts.end());
            st.cachedLimbIndices.assign(pinLimbIndices.begin(), pinLimbIndices.end());
            st.cachedBendAxes.resize(pinBendAxes.size());
            for (size_t i = 0u; i < pinBendAxes.size(); ++i)
                st.cachedBendAxes[i] = ToVec3(pinBendAxes[i]);
            st.prepared = true;
        } else {
            // Update dynamic pin weights in-place without re-preparing topology.
            if (pinWeights.size() == st.pins.size()) {
                for (size_t i = 0u; i < st.pins.size(); ++i) {
                    const float w = pinWeights[i];
                    if (!std::isfinite(w) || w < 0.0f || w > 1.0f) {
                        err = "Pin weights must be between zero and one.";
                        return false;
                    }
                    st.pins[i].weight = w;
                }
            }
        }

        if (strength == 0.0f)
            return true;

        const Quat rotation = EulerXyzDegreesToQuat(rotationDeg);

        for (size_t i = 0u; i < st.pins.size(); ++i) {
            if (st.pins[i].valid && st.pins[i].weight > 0.0f)
                st.goals[i] = ObjectPose(tgtParents, tgtPose, st.pins[i].contact);
        }

        const Transform commonParent = CommonPose(
            tgtParents, st.tgtCommonRot, tgtPose, tgtParents[static_cast<size_t>(st.pelvis)]);
        Transform commonPelvis = CommonPose(tgtParents, st.tgtCommonRot, tgtPose, st.pelvis);
        commonPelvis.position += translation * strength;
        commonPelvis.rotation =
            (Quat::Slerp(Quat::Identity(), rotation, strength) * commonPelvis.rotation).Normalized();
        if (!IsFinite(commonPelvis)) {
            err = "Pelvis Offset IK produced a nonfinite pelvis transform.";
            return false;
        }
        tgtPose[static_cast<size_t>(st.pelvis)] =
            RetargetLocalTransform(commonParent, commonPelvis, tgtPose[static_cast<size_t>(st.pelvis)]);

        for (size_t i = 0u; i < st.pins.size(); ++i) {
            auto& pin = st.pins[i];
            if (!pin.valid || pin.weight <= 0.0f)
                continue;
            const Transform currentContact = ObjectPose(tgtParents, tgtPose, pin.contact);
            const Transform currentTip = ObjectPose(tgtParents, tgtPose, pin.limb.back());
            const Transform tipToContact = RetargetLocalTransform(currentTip, currentContact);
            Transform pinnedTip = currentTip;
            pinnedTip.rotation = (st.goals[i].rotation * tipToContact.rotation.Conjugate()).Normalized();
            pinnedTip.position =
                st.goals[i].position - Rotate(pinnedTip.rotation, pinnedTip.scale * tipToContact.position);
            const Transform goal = BlendTransforms(currentTip, pinnedTip, pin.weight);
            if (!IsFinite(goal))
                continue;
            const Transform rootParent = ObjectPose(
                tgtParents, tgtPose, tgtParents[static_cast<size_t>(pin.limb.front())]);
            for (size_t j = 0u; j < pin.limb.size(); ++j)
                pin.physical[j] = tgtPose[static_cast<size_t>(pin.limb[j])];
            if (RetargetScaleCollapsed(rootParent.scale) ||
                std::any_of(pin.physical.begin(), pin.physical.end(),
                            [](const Transform& v) { return RetargetScaleCollapsed(v.scale); })) {
                continue;
            }
            pin.chain->Pack(pin.physical, pin.fk);
            if (!view.SolveLimbIk(
                    ToClayTransform(rootParent),
                    ToClayTransform(goal),
                    AsClayTransforms(pin.fk),
                    AsClayVec3s(pin.axes),
                    pin.lengths,
                    softIk,
                    stretch,
                    AsMutableClayTransforms(pin.solved),
                    AsMutableClayTransforms(pin.scratch))) {
                continue;
            }
            pin.chain->Expand(pin.solved, pin.physical, pin.expanded);
            for (size_t j = 0u; j < pin.limb.size(); ++j)
                tgtPose[static_cast<size_t>(pin.limb[j])] = pin.expanded[j];
        }
        return true;
    };

    return registry.Register(host, std::move(spec), error);
}

} // namespace clay::ext::retarget_modifiers
