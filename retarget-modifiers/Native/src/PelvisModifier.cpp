/**
 * @file PelvisModifier.cpp
 * @brief Clean-room Pelvis Transfer retarget plan-stage modifier ("clay.retarget.pelvis").
 */
#include "RetargetMath.hpp"
#include "RetargetModifiers.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <string_view>
#include <unordered_set>
#include <vector>

namespace clay::ext::retarget_modifiers {
namespace {

enum class PelvisGroundMode { Auto, Manual };
enum class PelvisParentMode { Auto, GroundProjected, RigidFollow, Off };

struct PelvisState {
    bool prepared = false;
    uint32_t sourceCount = 0u;
    uint32_t targetCount = 0u;
    int32_t sourceJoint = -1;
    int32_t targetJoint = -1;
    int32_t parentRoot = -1;
    int32_t sourceRoot = -1;
    Quat srcCommonRot = Quat::Identity();
    Quat tgtCommonRot = Quat::Identity();
    Transform sourceRest;
    Transform targetRest;
    Transform parentRootRest;
    Transform sourceRootRest;
    Vec3 parentRootOffset{};
    float ratio = 1.0f;
    float autoSourceGround = 0.0f;
    float targetGround = 0.0f;
    float targetPelvisHeight = 0.0f;
    float sourceFootRestSoleHeight = 0.0f;
    float autoSourceFootFloor = 0.0f;
    bool sourceRootHasVerticalMotion = false;
    bool rotatePelvis = true;
    std::vector<int32_t> sourceFootJoints;
    std::vector<Transform> srcCommonScratch;
    std::vector<Transform> tgtCommonScratch;
};

int32_t ResolveHighestNonIgnoredAncestor(std::span<const int32_t> parents,
                                         std::span<const ClayBool> ignored,
                                         int32_t joint) {
    std::vector<int32_t> ancestors;
    for (int32_t p = parents[static_cast<size_t>(joint)]; p >= 0; p = parents[static_cast<size_t>(p)])
        ancestors.push_back(p);
    for (auto it = ancestors.rbegin(); it != ancestors.rend(); ++it) {
        if (!IsJointIgnored(ignored, *it))
            return *it;
    }
    return -1;
}

float PelvisSmoothstep(float lo, float hi, float x) noexcept {
    if (hi <= lo + 1e-6f)
        return x >= hi ? 1.0f : 0.0f;
    const float u = std::clamp((x - lo) / (hi - lo), 0.0f, 1.0f);
    return u * u * (3.0f - 2.0f * u);
}

Quat YawOnly(Quat q) noexcept {
    q = q.Normalized();
    const Vec3 f = Rotate(q, {0.0f, 0.0f, 1.0f});
    const Vec3 l = Rotate(q, {1.0f, 0.0f, 0.0f});
    const float fLenSq = f.x * f.x + f.z * f.z;
    const float lLenSq = l.x * l.x + l.z * l.z;
    const float yaw = (fLenSq >= lLenSq)
        ? std::atan2(f.x, f.z)
        : std::atan2(-l.z, l.x);
    if (!std::isfinite(yaw))
        return Quat::Identity();
    return Quat::FromAxisAngle({0.0f, 1.0f, 0.0f}, yaw).Normalized();
}

float ComputeHeightRatio(float sourceHeight,
                         float targetHeight,
                         double sourceMetersPerUnit,
                         double targetMetersPerUnit) noexcept {
    if (sourceHeight > 0.0f && targetHeight > 0.0f) {
        const float ratio = targetHeight / sourceHeight;
        if (std::isfinite(ratio) && ratio > 0.0f)
            return ratio;
    }
    const float units = static_cast<float>(sourceMetersPerUnit / targetMetersPerUnit);
    return (std::isfinite(units) && units > 0.0f) ? units : 1.0f;
}

float ComputeAutoRootY(const PelvisState& st,
                       std::span<const int32_t> srcParents,
                       std::span<const Transform> srcPose,
                       const Vec3& blendedPos,
                       const Vec3& rotatedOffset,
                       PelvisGroundMode groundMode,
                       float manualSourceGround,
                       float targetHeightOffset,
                       float strength) noexcept {
    if (st.sourceRoot >= 0 && st.sourceRootHasVerticalMotion) {
        const float srcRootDeltaY =
            (CommonPose(srcParents, st.srcCommonRot, srcPose, st.sourceRoot).position.y -
             st.sourceRootRest.position.y) * st.ratio * strength;
        return st.parentRootRest.position.y + srcRootDeltaY;
    }
    if (st.sourceFootJoints.empty() ||
        !std::isfinite(st.targetPelvisHeight) ||
        st.targetPelvisHeight <= 1e-4f) {
        return blendedPos.y + rotatedOffset.y;
    }
    float minSourceFootY = std::numeric_limits<float>::infinity();
    for (int32_t j : st.sourceFootJoints) {
        const float y = CommonPose(srcParents, st.srcCommonRot, srcPose, j).position.y;
        if (std::isfinite(y))
            minSourceFootY = std::min(minSourceFootY, y);
    }
    if (!std::isfinite(minSourceFootY)) {
        return st.parentRootRest.position.y;
    }
    const float effectiveFootFloor = (groundMode == PelvisGroundMode::Auto)
        ? st.autoSourceFootFloor
        : (manualSourceGround + st.sourceFootRestSoleHeight);
    const float footClearanceY = (minSourceFootY - effectiveFootFloor) * st.ratio * strength;
    const float pelvisAnimDeltaY =
        blendedPos.y - (st.targetRest.position.y + targetHeightOffset * strength);
    const float deadzoneLo = 0.06f * st.targetPelvisHeight;
    const float deadzoneHi = 0.18f * st.targetPelvisHeight;

    float rootDeltaY = 0.0f;
    if (footClearanceY > deadzoneLo) {
        const float alpha = PelvisSmoothstep(deadzoneLo, deadzoneHi, footClearanceY);
        const float cappedRise = std::max(0.0f, std::min(footClearanceY, pelvisAnimDeltaY));
        rootDeltaY = alpha * cappedRise;
    } else if (footClearanceY < -deadzoneLo) {
        const float alpha = PelvisSmoothstep(deadzoneLo, deadzoneHi, -footClearanceY);
        const float cappedDrop = std::min(0.0f, std::max(footClearanceY, pelvisAnimDeltaY));
        rootDeltaY = alpha * cappedDrop;
    }
    return st.parentRootRest.position.y + rootDeltaY;
}

} // namespace

bool RegisterPelvisModifier(clay::ext::RetargetRegistry& registry,
                            const clay::ext::HostContext& host,
                            std::string& error) {
    clay::ext::RetargetModifierSpec<PelvisState> spec;
    spec.id = "clay.retarget.pelvis";
    spec.displayName = "Pelvis Transfer";
    spec.description = "Transfers height-scaled pelvis translation, ground alignment, orientation, and yaw-coupled parent hierarchy motion.";
    spec.priority = 5;
    spec.stageMode = CLAY_RETARGET_STAGE_IN_PLAN;
    spec.params = {
        clay::ext::RetargetParamSpec{
            "sourceGroundMode", "Source Ground Mode", "",
            CLAY_RETARGET_PARAM_ENUM, CLAY_VAL_STRING, 0.0, 0.0, 1.0,
            "Auto", {"Auto", "Manual"}},
        clay::ext::RetargetParamSpec{
            "sourceGroundHeight", "Source Ground Height", "source units",
            CLAY_RETARGET_PARAM_FLOAT, CLAY_VAL_FLOAT, 0.0, -1e9, 1e9, {}, {}},
        clay::ext::RetargetParamSpec{
            "targetPelvisHeightOffset", "Target Pelvis Height Offset", "target units",
            CLAY_RETARGET_PARAM_FLOAT, CLAY_VAL_FLOAT, 0.0, -1e9, 1e9, {}, {}},
        clay::ext::RetargetParamSpec{
            "parentHierarchyMode", "Parent Hierarchy Mode", "",
            CLAY_RETARGET_PARAM_ENUM, CLAY_VAL_STRING, 0.0, 0.0, 3.0,
            "Auto", {"Auto", "GroundProjected", "RigidFollow", "Off"}},
    };
    spec.resetState = [](PelvisState& st) {
        st.prepared = false;
    };
    spec.evaluate = [](PelvisState& st,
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

        PelvisGroundMode groundMode = PelvisGroundMode::Manual;
        if (view.Setting("sourceGroundMode") != nullptr) {
            const std::string_view modeStr = view.SettingString("sourceGroundMode", {});
            if (!modeStr.empty()) {
                groundMode = (modeStr == "Manual")
                    ? PelvisGroundMode::Manual
                    : PelvisGroundMode::Auto;
            } else {
                groundMode = (view.SettingInt32("sourceGroundMode", 0) != 0)
                    ? PelvisGroundMode::Manual
                    : PelvisGroundMode::Auto;
            }
        }

        PelvisParentMode parentMode = PelvisParentMode::Auto;
        if (view.Setting("parentHierarchyMode") != nullptr) {
            const std::string_view modeStr = view.SettingString("parentHierarchyMode", {});
            if (!modeStr.empty()) {
                if (modeStr == "GroundProjected")
                    parentMode = PelvisParentMode::GroundProjected;
                else if (modeStr == "RigidFollow")
                    parentMode = PelvisParentMode::RigidFollow;
                else if (modeStr == "Off")
                    parentMode = PelvisParentMode::Off;
                else
                    parentMode = PelvisParentMode::Auto;
            } else {
                const int32_t m = view.SettingInt32("parentHierarchyMode", 0);
                if (m == 1)
                    parentMode = PelvisParentMode::GroundProjected;
                else if (m == 2)
                    parentMode = PelvisParentMode::RigidFollow;
                else if (m == 3)
                    parentMode = PelvisParentMode::Off;
                else
                    parentMode = PelvisParentMode::Auto;
            }
        } else if (view.Setting("transformParentHierarchy") != nullptr) {
            parentMode = view.SettingBool("transformParentHierarchy", true)
                ? PelvisParentMode::RigidFollow
                : PelvisParentMode::Off;
        }

        const float sourceGroundHeight = view.SettingFloat("sourceGroundHeight", 0.0f);
        const float targetHeightOffset = view.SettingFloat("targetPelvisHeightOffset", 0.0f);
        if (!std::isfinite(sourceGroundHeight) || !std::isfinite(targetHeightOffset)) {
            err = "Ground height and pelvis height offset must be finite.";
            return false;
        }

        const auto srcPose = AsTransforms(view.SourcePoseLocal());
        auto tgtPose = AsMutableTransforms(view.TargetPoseLocal());
        const auto srcParents = view.SourceParents();
        const auto tgtParents = view.TargetParents();
        const int32_t s0 = boundSrc[0];
        const int32_t t0 = boundTgt[0];
        if (s0 < 0 || t0 < 0 ||
            static_cast<size_t>(s0) >= srcPose.size() ||
            static_cast<size_t>(t0) >= tgtPose.size()) {
            err = "Pelvis pose does not match calibration.";
            return false;
        }

        if (!st.prepared || view.ResetState() ||
            st.sourceJoint != s0 || st.targetJoint != t0 ||
            st.sourceCount != srcPose.size() || st.targetCount != tgtPose.size()) {
            const auto srcRest = AsTransforms(view.SourceRestLocal());
            const auto tgtRest = AsTransforms(view.TargetRestLocal());
            if (srcParents.size() != srcPose.size() || tgtParents.size() != tgtPose.size() ||
                srcRest.size() != srcPose.size() || tgtRest.size() != tgtPose.size()) {
                err = "Pelvis Transfer requires calibrated source and target rest hierarchies.";
                return false;
            }
            const Quat srcCommonRot = ToQuat(view.SourceCommonRotation()).Normalized();
            const Quat tgtCommonRot = ToQuat(view.TargetCommonRotation()).Normalized();
            const auto srcCommonRest = ResolveCommonRest(
                srcParents, srcRest, srcCommonRot, view.SourceRestWorld(), st.srcCommonScratch);
            const auto tgtCommonRest = ResolveCommonRest(
                tgtParents, tgtRest, tgtCommonRot, view.TargetRestWorld(), st.tgtCommonScratch);

            float srcMinY = 0.0f, srcMaxY = 0.0f;
            float tgtMinY = 0.0f, tgtMaxY = 0.0f;
            ComputeMinMaxCommonRestY(srcCommonRest, srcMinY, srcMaxY);
            ComputeMinMaxCommonRestY(tgtCommonRest, tgtMinY, tgtMaxY);

            st.sourceJoint = s0;
            st.targetJoint = t0;
            st.sourceCount = static_cast<uint32_t>(srcPose.size());
            st.targetCount = static_cast<uint32_t>(tgtPose.size());
            st.srcCommonRot = srcCommonRot;
            st.tgtCommonRot = tgtCommonRot;
            st.sourceRest = srcCommonRest[static_cast<size_t>(s0)];
            st.targetRest = tgtCommonRest[static_cast<size_t>(t0)];

            const float srcGroundRestY = view.Setting("sourceGroundRestY")
                ? view.SettingFloat("sourceGroundRestY", srcMinY)
                : srcMinY;
            const float tgtGroundRestY = view.Setting("targetGroundRestY")
                ? view.SettingFloat("targetGroundRestY", tgtMinY)
                : tgtMinY;
            const float srcPelvisHeight = view.Setting("sourcePelvisHeight")
                ? view.SettingFloat("sourcePelvisHeight", st.sourceRest.position.y - srcGroundRestY)
                : (st.sourceRest.position.y - srcGroundRestY);
            const float tgtPelvisHeight = view.Setting("targetPelvisHeight")
                ? view.SettingFloat("targetPelvisHeight", st.targetRest.position.y - tgtGroundRestY)
                : (st.targetRest.position.y - tgtGroundRestY);

            st.ratio = ComputeHeightRatio(
                srcPelvisHeight, tgtPelvisHeight,
                view.SourceMetersPerUnit(), view.TargetMetersPerUnit());
            st.autoSourceGround = view.Setting("autoSourceGround")
                ? view.SettingFloat("autoSourceGround", srcGroundRestY)
                : srcGroundRestY;
            if (!std::isfinite(st.ratio) || !std::isfinite(st.autoSourceGround)) {
                err = "Pelvis height ratio, ground and offset must be finite.";
                return false;
            }
            st.targetGround = tgtGroundRestY;
            st.targetPelvisHeight = tgtPelvisHeight;
            st.rotatePelvis = !IsJointIgnored(view.SourceIgnored(), s0) &&
                              !IsJointIgnored(view.TargetIgnored(), t0);

            // Highest non-ignored ancestor above target pelvis.
            st.parentRoot = ResolveHighestNonIgnoredAncestor(tgtParents, view.TargetIgnored(), t0);
            if (st.parentRoot >= 0) {
                st.parentRootRest = tgtCommonRest[static_cast<size_t>(st.parentRoot)];
                st.parentRootOffset = st.parentRootRest.position - st.targetRest.position;
            } else {
                st.parentRootRest = Transform{};
                st.parentRootOffset = Vec3{};
            }

            // Highest non-ignored ancestor above source pelvis.
            st.sourceRoot = ResolveHighestNonIgnoredAncestor(srcParents, view.SourceIgnored(), s0);
            if (st.sourceRoot >= 0) {
                st.sourceRootRest = srcCommonRest[static_cast<size_t>(st.sourceRoot)];
            } else {
                st.sourceRootRest = Transform{};
            }

            // Source foot joints for foot-envelope auto-root tracking.
            st.sourceFootJoints.clear();
            if (view.Setting("sourceFootJoints") != nullptr) {
                const auto footSpan = view.SettingInt32Array("sourceFootJoints");
                st.sourceFootJoints.reserve(footSpan.size());
                for (int32_t j : footSpan) {
                    if (j >= 0 && static_cast<size_t>(j) < srcPose.size())
                        st.sourceFootJoints.push_back(j);
                }
            } else if (std::isfinite(srcPelvisHeight) && srcPelvisHeight > 1e-4f) {
                std::unordered_set<int32_t> pelvisAncestors;
                for (int32_t p = s0; p >= 0; p = srcParents[static_cast<size_t>(p)])
                    pelvisAncestors.insert(p);
                const auto srcIgnored = view.SourceIgnored();
                const float thresholdY = st.sourceRest.position.y - 0.5f * srcPelvisHeight;
                for (size_t i = 0u; i < srcCommonRest.size(); ++i) {
                    const int32_t idx = static_cast<int32_t>(i);
                    if (IsJointIgnored(srcIgnored, idx) || pelvisAncestors.count(idx) != 0u)
                        continue;
                    const float y = srcCommonRest[i].position.y;
                    if (std::isfinite(y) && y <= thresholdY)
                        st.sourceFootJoints.push_back(idx);
                }
            }

            st.sourceFootRestSoleHeight = 0.0f;
            if (!st.sourceFootJoints.empty()) {
                float restMinFootY = std::numeric_limits<float>::infinity();
                for (int32_t j : st.sourceFootJoints) {
                    const float y = srcCommonRest[static_cast<size_t>(j)].position.y;
                    if (std::isfinite(y))
                        restMinFootY = std::min(restMinFootY, y);
                }
                if (std::isfinite(restMinFootY)) {
                    st.sourceFootRestSoleHeight = std::max(0.0f, restMinFootY - srcGroundRestY);
                }
            }

            const bool hasAutoSourceFootFloor = view.SettingBool("hasAutoSourceFootFloor", false);
            const float autoFootFloorVal = view.SettingFloat("autoSourceFootFloor", 0.0f);
            st.autoSourceFootFloor = (hasAutoSourceFootFloor && std::isfinite(autoFootFloorVal))
                ? autoFootFloorVal
                : (st.autoSourceGround + st.sourceFootRestSoleHeight);
            st.sourceRootHasVerticalMotion = view.SettingBool("sourceRootHasVerticalMotion", false);
            st.prepared = true;
        }

        if (strength == 0.0f)
            return true;

        const float effectiveSourceGround = (groundMode == PelvisGroundMode::Auto)
            ? st.autoSourceGround
            : sourceGroundHeight;
        const Transform motion = CommonPose(srcParents, st.srcCommonRot, srcPose, st.sourceJoint);
        Transform desired = st.targetRest;
        desired.position += (motion.position - st.sourceRest.position) * st.ratio;
        desired.position.y =
            st.targetGround + (motion.position.y - effectiveSourceGround) * st.ratio + targetHeightOffset;
        desired.rotation =
            (motion.rotation * st.sourceRest.rotation.Conjugate() * st.targetRest.rotation).Normalized();

        if (parentMode != PelvisParentMode::Off && st.parentRoot >= 0) {
            const Transform current = CommonPose(tgtParents, st.tgtCommonRot, tgtPose, st.targetJoint);
            const Vec3 blendedPos = clay::ext::Lerp(current.position, desired.position, strength);
            const Quat blendedRot = st.rotatePelvis
                ? Quat::Slerp(current.rotation, desired.rotation, strength)
                : current.rotation;
            const Quat yawDelta = st.rotatePelvis
                ? YawOnly((blendedRot * st.targetRest.rotation.Conjugate()).Normalized())
                : Quat::Identity();
            const Vec3 rotatedOffset = Rotate(yawDelta, st.parentRootOffset);

            Transform desiredRoot = st.parentRootRest;
            if (parentMode == PelvisParentMode::GroundProjected) {
                desiredRoot.position = {blendedPos.x + rotatedOffset.x,
                                        st.parentRootRest.position.y,
                                        blendedPos.z + rotatedOffset.z};
            } else if (parentMode == PelvisParentMode::RigidFollow) {
                desiredRoot.position = blendedPos + rotatedOffset;
            } else {
                // Auto: follow authored source root vertical motion when present; otherwise lock
                // root Y to the floor when feet are grounded (walk/crouch/hip-bob) and smoothly
                // track airborne/stair/fall vertical excursions capped by pelvis delta.
                desiredRoot.position = {blendedPos.x + rotatedOffset.x,
                                        ComputeAutoRootY(st, srcParents, srcPose, blendedPos, rotatedOffset,
                                                         groundMode, sourceGroundHeight,
                                                         targetHeightOffset, strength),
                                        blendedPos.z + rotatedOffset.z};
            }
            desiredRoot.rotation = (yawDelta * st.parentRootRest.rotation).Normalized();
            const Transform rootParent = CommonPose(
                tgtParents, st.tgtCommonRot, tgtPose, tgtParents[static_cast<size_t>(st.parentRoot)]);
            auto& rootLocal = tgtPose[static_cast<size_t>(st.parentRoot)];
            const Transform localRoot = RetargetLocalTransform(rootParent, desiredRoot, rootLocal);
            rootLocal.position = localRoot.position;
            rootLocal.rotation = localRoot.rotation;

            const Transform parent = CommonPose(
                tgtParents, st.tgtCommonRot, tgtPose, tgtParents[static_cast<size_t>(st.targetJoint)]);
            auto& result = tgtPose[static_cast<size_t>(st.targetJoint)];
            const Transform blendedPelvis{blendedPos, blendedRot, current.scale};
            const Transform local = RetargetLocalTransform(parent, blendedPelvis, result);
            result.position = local.position;
            if (st.rotatePelvis)
                result.rotation = local.rotation;
            return true;
        }

        const Transform parent = CommonPose(
            tgtParents, st.tgtCommonRot, tgtPose, tgtParents[static_cast<size_t>(st.targetJoint)]);
        auto& result = tgtPose[static_cast<size_t>(st.targetJoint)];
        const Transform local = RetargetLocalTransform(parent, desired, result);
        result.position = clay::ext::Lerp(result.position, local.position, strength);
        if (st.rotatePelvis)
            result.rotation = Quat::Slerp(result.rotation, local.rotation, strength);
        return true;
    };

    return registry.Register(host, std::move(spec), error);
}

} // namespace clay::ext::retarget_modifiers
