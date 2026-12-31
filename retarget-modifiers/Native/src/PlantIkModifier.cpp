/**
 * @file PlantIkModifier.cpp
 * @brief Clean-room Plant IK retarget plan-stage modifier ("clay.retarget.plantIk").
 *
 * Implements history-independent contact speed scanning with hysteresis,
 * ease-in/out blending, and bounded upstream anchor caching via clay.retarget.
 */
#include "RetargetMath.hpp"
#include "RetargetModifiers.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace clay::ext::retarget_modifiers {
namespace {

constexpr int32_t kUnsetCell = std::numeric_limits<int32_t>::min();

struct PlantIkState {
    // Prepared limb & calibration state.
    bool prepared = false;
    uint32_t sourceCount = 0u;
    uint32_t targetCount = 0u;
    int32_t sourceContact = -1;
    int32_t targetContact = -1;
    std::vector<int32_t> limb;
    std::optional<PreparedJointChain> chain;
    Quat srcCommonRot = Quat::Identity();
    std::vector<Vec3> compactAxes;
    std::vector<float> lengths;
    std::vector<Transform> physical;
    std::vector<Transform> expanded;
    std::vector<Transform> fk;
    std::vector<Transform> solved;
    std::vector<Transform> scratch;
    std::vector<Transform> anchorPose;
    std::vector<Transform> scratchSourcePose;
    std::vector<Transform> srcCommonScratch;
    std::vector<Transform> tgtCommonScratch;

    // Lazily populated contact grid (clip-derived, history-independent).
    bool analysisReady = false;
    double animStart = 0.0;
    double animEnd = 0.0;
    double step = 0.0;
    bool animLoop = false;
    int32_t cells = 1;
    float sourceHeight = 0.0f;
    float plantSpeed = -1.0f;
    float releaseSpeed = -1.0f;
    float minimumContact = 0.0f;
    float blendTime = 1.0f;
    bool wholeLoop = false;
    bool wholeLoopPlanted = false;
    std::vector<int32_t> begins;
    std::vector<int32_t> ends;
    std::vector<uint8_t> planted;
    std::vector<float> speeds;

    // 8-entry ring buffer for upstream anchor poses.
    std::array<double, 8> anchorTimes{};
    std::array<Vec3, 8> anchors{};
    size_t anchorCount = 0u;
    size_t nextAnchor = 0u;

    int32_t Key(int64_t index) const noexcept {
        return animLoop
            ? static_cast<int32_t>((index % cells + cells) % cells)
            : static_cast<int32_t>(std::clamp<int64_t>(index, 0, cells));
    }

    static float Ease(double t) noexcept {
        const float x = static_cast<float>(std::clamp(t, 0.0, 1.0));
        return x * x * (3.0f - 2.0f * x);
    }

    bool InitAnalysis(double start, double end, bool loop, float height, std::string& err) {
        if (!std::isfinite(height) || height <= 1e-6f) {
            err = "Contact analysis requires a valid joint and positive source height.";
            return false;
        }
        const double duration = std::max(0.0, end - start);
        const double rawCount = std::ceil(duration * 60.0);
        if (!std::isfinite(rawCount)) {
            err = "Clip has a nonfinite duration.";
            return false;
        }
        constexpr int32_t kMaxContactCells = 1000000;
        animStart = start;
        animEnd = start + duration;
        animLoop = loop;
        sourceHeight = height;
        cells = static_cast<int32_t>(
            std::clamp(rawCount, 1.0, static_cast<double>(kMaxContactCells)));
        step = duration / static_cast<double>(cells);
        begins.assign(static_cast<size_t>(cells) + 1u, kUnsetCell);
        ends.assign(static_cast<size_t>(cells) + 1u, 0);
        planted.assign(static_cast<size_t>(cells) + 1u, 0u);
        speeds.assign(static_cast<size_t>(cells) + 1u, std::numeric_limits<float>::quiet_NaN());
        plantSpeed = -1.0f;
        releaseSpeed = -1.0f;
        wholeLoop = false;
        wholeLoopPlanted = false;
        analysisReady = true;
        return true;
    }

    bool UpdateAnalysisSettings(float plant, float release, float minimum, float blend, std::string& err) {
        if (!std::isfinite(plant) || !std::isfinite(release) ||
            !std::isfinite(minimum) || !std::isfinite(blend) ||
            plant < 0.0f || release < plant || minimum < 0.0f || blend <= 0.0f) {
            err = "Invalid contact pin thresholds or blend duration.";
            return false;
        }
        minimumContact = minimum;
        blendTime = blend;
        if (plantSpeed == plant && releaseSpeed == release)
            return true;
        plantSpeed = plant;
        releaseSpeed = release;
        std::fill(begins.begin(), begins.end(), kUnsetCell);
        wholeLoop = false;
        wholeLoopPlanted = false;
        return true;
    }

    float SampleSpeed(int64_t index,
                      const clay::ext::RetargetEvalView& view,
                      std::span<const int32_t> srcParents) {
        const int32_t key = Key(index);
        if (!std::isnan(speeds[static_cast<size_t>(key)]))
            return speeds[static_cast<size_t>(key)];
        const double time = animStart + static_cast<double>(key) * step;
        double t[4];
        for (int k = 0; k < 4; ++k) {
            t[k] = time + (static_cast<double>(k) - 1.5) * step;
            if (!animLoop)
                t[k] = std::clamp(t[k], animStart, animEnd);
        }
        Vec3 pos[4]{};
        bool sampled[4]{false, false, false, false};
        auto samplePos = [&](double sampleTime) -> Vec3 {
            if (!view.EvaluateUpstreamAt(sampleTime, AsMutableClayTransforms(scratchSourcePose), {}))
                return {};
            return CommonPose(srcParents, srcCommonRot,
                              std::span<const Transform>(scratchSourcePose),
                              sourceContact).position;
        };
        float speed = 0.0f;
        int count = 0;
        for (int i = 0; i < 3; ++i) {
            if (t[i + 1] <= t[i]) continue;
            if (!sampled[i]) { pos[i] = samplePos(t[i]); sampled[i] = true; }
            if (!sampled[i + 1]) { pos[i + 1] = samplePos(t[i + 1]); sampled[i + 1] = true; }
            speed += (pos[i + 1] - pos[i]).Length() / static_cast<float>(t[i + 1] - t[i]) / sourceHeight;
            ++count;
        }
        return speeds[static_cast<size_t>(key)] =
            (count == 0) ? std::numeric_limits<float>::infinity() : speed / static_cast<float>(count);
    }

    bool EvaluateContact(double seconds,
                         const clay::ext::RetargetEvalView& view,
                         std::span<const int32_t> srcParents,
                         double& anchor,
                         float& weight,
                         bool& outActive,
                         std::string& err) {
        anchor = 0.0;
        weight = 0.0f;
        outActive = false;
        if (!std::isfinite(seconds)) {
            err = "Contact time must be finite.";
            return false;
        }
        if (step <= 0.0)
            return true;
        if (!animLoop)
            seconds = std::clamp(seconds, animStart, animEnd);
        const double raw = std::floor((seconds - animStart) / step);
        if (!std::isfinite(raw) || std::abs(raw) > 1e15) {
            err = "Contact time exceeds the supported range.";
            return false;
        }
        int64_t center = static_cast<int64_t>(raw);
        if (!animLoop)
            center = std::clamp<int64_t>(center, 0, cells);
        if (SampleSpeed(center, view, srcParents) > releaseSpeed)
            return true;

        const int32_t key = Key(center);
        int64_t first = center, last = center;
        bool isPlanted = SampleSpeed(center, view, srcParents) <= plantSpeed;
        bool whole = wholeLoop;
        if (whole) {
            first = 0;
            last = cells;
            isPlanted = wholeLoopPlanted;
        } else if (begins[static_cast<size_t>(key)] != kUnsetCell) {
            first = center + begins[static_cast<size_t>(key)];
            last = center + ends[static_cast<size_t>(key)];
            isPlanted = planted[static_cast<size_t>(key)] != 0u;
        } else {
            for (int32_t n = 0; n < cells; ++n) {
                if ((!animLoop && first <= 0) || SampleSpeed(first - 1, view, srcParents) > releaseSpeed)
                    break;
                --first;
                isPlanted |= SampleSpeed(first, view, srcParents) <= plantSpeed;
            }
            whole = animLoop && (center - first == cells);
            if (whole) {
                first = 0;
                last = cells;
            } else {
                for (int32_t n = 0; n < cells; ++n) {
                    if ((!animLoop && last >= cells) || SampleSpeed(last + 1, view, srcParents) > releaseSpeed)
                        break;
                    ++last;
                    isPlanted |= SampleSpeed(last, view, srcParents) <= plantSpeed;
                }
            }
            if (whole) {
                wholeLoop = true;
                wholeLoopPlanted = isPlanted;
            } else {
                for (int64_t i = first; i <= last; ++i) {
                    const int32_t k = Key(i);
                    begins[static_cast<size_t>(k)] = static_cast<int32_t>(first - i);
                    ends[static_cast<size_t>(k)] = static_cast<int32_t>(last - i);
                    planted[static_cast<size_t>(k)] = isPlanted ? 1u : 0u;
                }
            }
        }

        const double begin = animStart + static_cast<double>(first) * step;
        const double end = animStart + static_cast<double>(last) * step;
        if (!isPlanted || (end - begin) < static_cast<double>(minimumContact))
            return true;

        anchor = begin;
        const float enter = (!animLoop && first == 0) || whole
            ? 1.0f
            : Ease((seconds - begin) / static_cast<double>(blendTime));
        const float exit = (!animLoop && last == cells) || whole
            ? 1.0f
            : Ease((end - seconds) / static_cast<double>(blendTime));
        weight = std::min(enter, exit);
        outActive = weight > 0.0f;
        return true;
    }
};

bool LimbEquals(std::span<const int32_t> boundTgt, const std::vector<int32_t>& limb) noexcept {
    if (boundTgt.size() != limb.size() + 1u) return false;
    return std::equal(limb.begin(), limb.end(), boundTgt.begin() + 1);
}

} // namespace

bool RegisterPlantIkModifier(clay::ext::RetargetRegistry& registry,
                             const clay::ext::HostContext& host,
                             std::string& error) {
    clay::ext::RetargetModifierSpec<PlantIkState> spec;
    spec.id = "clay.retarget.plantIk";
    spec.displayName = "Plant IK";
    spec.description = "Pins ground-contacting limbs using clip-wide contact velocity hysteresis, smooth blending, and upstream anchor sampling.";
    spec.priority = 50;
    spec.stageMode = CLAY_RETARGET_STAGE_IN_PLAN;
    spec.params = {
        clay::ext::RetargetParamSpec{
            "plantSpeed", "Pin Speed", "body heights/s",
            CLAY_RETARGET_PARAM_FLOAT, CLAY_VAL_FLOAT, 0.08, 0.0, 1e9, {}, {}},
        clay::ext::RetargetParamSpec{
            "releaseSpeed", "Release Speed", "body heights/s",
            CLAY_RETARGET_PARAM_FLOAT, CLAY_VAL_FLOAT, 0.12, 0.0, 1e9, {}, {}},
        clay::ext::RetargetParamSpec{
            "minimumContact", "Minimum Contact", "s",
            CLAY_RETARGET_PARAM_FLOAT, CLAY_VAL_FLOAT, 0.08, 0.0, 1e9, {}, {}},
        clay::ext::RetargetParamSpec{
            "blendTime", "Blend Time", "s",
            CLAY_RETARGET_PARAM_FLOAT, CLAY_VAL_FLOAT, 0.08, 1e-6, 1e9, {}, {}},
        clay::ext::RetargetParamSpec{
            "softIk", "Soft IK", "",
            CLAY_RETARGET_PARAM_FLOAT, CLAY_VAL_FLOAT, 0.0, 0.0, 1.0, {}, {}},
        clay::ext::RetargetParamSpec{
            "stretch", "Stretch", "",
            CLAY_RETARGET_PARAM_FLOAT, CLAY_VAL_FLOAT, 0.0, 0.0, 1.0, {}, {}},
    };
    spec.resetState = [](PlantIkState& st) {
        // Invalidate upstream anchor cache while keeping source clip contact speeds.
        st.anchorCount = 0u;
        st.nextAnchor = 0u;
    };
    spec.evaluate = [](PlantIkState& st,
                       clay::ext::RetargetEvalView& view,
                       std::string& err) -> bool {
        const auto boundSrc = view.BoundSourceIndices();
        const auto boundTgt = view.BoundTargetIndices();
        if (boundSrc.empty() && boundTgt.empty())
            return true;

        const float strength = view.Strength();
        if (!ValidateStrength(strength, err))
            return false;
        if (boundSrc.size() != 1u || boundTgt.size() < 3u) {
            err = "Plant IK requires source contact, target contact, and a limb with at least two joints.";
            return false;
        }

        const float plantSpeed = view.SettingFloat("plantSpeed", 0.08f);
        const float releaseSpeed = view.SettingFloat("releaseSpeed", 0.12f);
        const float minimumContact = view.SettingFloat("minimumContact", 0.08f);
        const float blendTime = view.SettingFloat("blendTime", 0.08f);
        const float softIk = view.SettingFloat("softIk", 0.0f);
        const float stretch = view.SettingFloat("stretch", 0.0f);
        if (!std::isfinite(softIk) || !std::isfinite(stretch) ||
            softIk < 0.0f || softIk > 1.0f || stretch < 0.0f || stretch > 1.0f) {
            err = "Soft IK and stretch must be finite and between zero and one.";
            return false;
        }

        const auto srcPose = AsTransforms(view.SourcePoseLocal());
        auto tgtPose = AsMutableTransforms(view.TargetPoseLocal());
        const auto srcParents = view.SourceParents();
        const auto tgtParents = view.TargetParents();

        const int32_t srcContact = boundSrc[0];
        const int32_t tgtContact = boundTgt[0];
        if (srcContact < 0 || static_cast<size_t>(srcContact) >= srcPose.size() ||
            tgtContact < 0 || static_cast<size_t>(tgtContact) >= tgtPose.size()) {
            err = "Plant IK contact joint is outside the supplied pose.";
            return false;
        }

        if (view.ResetState()) {
            st.anchorCount = 0u;
            st.nextAnchor = 0u;
        }

        const double animStart = view.AnimationStartSeconds();
        const double animEnd = animStart + std::max(0.0, view.AnimationDurationSeconds());
        const bool animLoop = view.AnimationLoop();

        const bool topologyChanged =
            !st.prepared ||
            st.sourceContact != srcContact ||
            st.targetContact != tgtContact ||
            st.sourceCount != srcPose.size() ||
            st.targetCount != tgtPose.size() ||
            !LimbEquals(boundTgt, st.limb);

        if (topologyChanged) {
            const auto srcRest = AsTransforms(view.SourceRestLocal());
            const auto tgtRest = AsTransforms(view.TargetRestLocal());
            if (srcParents.size() != srcPose.size() || tgtParents.size() != tgtPose.size() ||
                srcRest.size() != srcPose.size() || tgtRest.size() != tgtPose.size()) {
                err = "Plant IK requires calibrated source and target rest hierarchies.";
                return false;
            }

            st.limb.assign(boundTgt.begin() + 1, boundTgt.end());
            for (size_t i = 0u; i < st.limb.size(); ++i) {
                if (st.limb[i] < 0 || static_cast<size_t>(st.limb[i]) >= tgtPose.size()) {
                    err = "Limb joint is outside the target skeleton.";
                    return false;
                }
                if (i > 0u && tgtParents[static_cast<size_t>(st.limb[i])] != st.limb[i - 1u]) {
                    err = "Plant IK limb must be contiguous and parent-first.";
                    return false;
                }
            }
            int32_t ancestor = tgtContact;
            while (ancestor >= 0 && ancestor != st.limb.back())
                ancestor = tgtParents[static_cast<size_t>(ancestor)];
            if (ancestor < 0) {
                err = "Contact must descend from the limb tip.";
                return false;
            }

            auto rawAxes = view.BendAxes();
            if (rawAxes.empty())
                rawAxes = view.SettingVec3Array("bendAxes");
            if (rawAxes.size() != st.limb.size()) {
                err = "A bend axis is required for each limb joint.";
                return false;
            }
            const auto tgtIgnored = view.TargetIgnored();
            std::vector<Vec3> normalizedAxes(rawAxes.size());
            for (size_t i = 0u; i < rawAxes.size(); ++i) {
                Vec3 axis = ToVec3(rawAxes[i]);
                if (IsJointIgnored(tgtIgnored, st.limb[i]))
                    axis = {1.0f, 0.0f, 0.0f};
                if (!IsFinite(axis) || axis.LengthSq() < 1e-8f) {
                    err = "Bend axes must be finite and nonzero.";
                    return false;
                }
                axis /= axis.Length();
                normalizedAxes[i] = axis;
            }

            st.chain.emplace();
            if (!st.chain->Init(st.limb, tgtParents, tgtIgnored, err))
                return false;

            const Quat srcCommonRot = ToQuat(view.SourceCommonRotation()).Normalized();
            const Quat tgtCommonRot = ToQuat(view.TargetCommonRotation()).Normalized();
            const auto srcCommonRest = ResolveCommonRest(
                srcParents, srcRest, srcCommonRot, view.SourceRestWorld(), st.srcCommonScratch);
            const auto tgtCommonRest = ResolveCommonRest(
                tgtParents, tgtRest, tgtCommonRot, view.TargetRestWorld(), st.tgtCommonScratch);

            float srcMinY = 0.0f, srcMaxY = 0.0f;
            ComputeMinMaxCommonRestY(srcCommonRest, srcMinY, srcMaxY);
            const float heightSpan = srcMaxY - srcMinY;

            st.sourceContact = srcContact;
            st.targetContact = tgtContact;
            st.sourceCount = static_cast<uint32_t>(srcPose.size());
            st.targetCount = static_cast<uint32_t>(tgtPose.size());
            st.srcCommonRot = srcCommonRot;
            st.scratchSourcePose.resize(srcPose.size());
            st.anchorPose.resize(tgtPose.size());
            st.anchorCount = 0u;
            st.nextAnchor = 0u;

            if (!st.InitAnalysis(animStart, animEnd, animLoop, heightSpan, err))
                return false;

            const auto& offsets = st.chain->SolveOffsets();
            st.compactAxes.clear();
            st.compactAxes.reserve(offsets.size());
            for (size_t offset : offsets)
                st.compactAxes.push_back(normalizedAxes[offset]);

            st.lengths.clear();
            st.fk.clear();
            bool validLengths = offsets.size() >= 2u;
            if (validLengths) {
                st.lengths.reserve(offsets.size() - 1u);
                for (size_t i = 1u; i < offsets.size(); ++i) {
                    const float len =
                        (tgtCommonRest[static_cast<size_t>(st.limb[offsets[i]])].position -
                         tgtCommonRest[static_cast<size_t>(st.limb[offsets[i - 1u]])].position).Length();
                    if (!std::isfinite(len) || len <= 0.0f) {
                        validLengths = false;
                        break;
                    }
                    st.lengths.push_back(len);
                }
            }
            if (validLengths) {
                st.fk.resize(offsets.size());
                st.solved.resize(offsets.size());
                st.scratch.resize(offsets.size());
                st.physical.resize(st.limb.size());
                st.expanded.resize(st.limb.size());
            }
            st.prepared = true;
        } else if (!st.analysisReady ||
                   st.animStart != animStart ||
                   st.animEnd != animEnd ||
                   st.animLoop != animLoop) {
            if (!st.InitAnalysis(animStart, animEnd, animLoop, st.sourceHeight, err))
                return false;
            st.anchorCount = 0u;
            st.nextAnchor = 0u;
        }

        if (!st.UpdateAnalysisSettings(plantSpeed, releaseSpeed, minimumContact, blendTime, err))
            return false;

        if (strength == 0.0f || st.fk.size() < 2u)
            return true;

        if (!view.HasUpstreamEvaluator()) {
            err = "Plant IK requires host upstream sampling support.";
            return false;
        }

        double anchorTime = 0.0;
        float weight = 0.0f;
        bool contactActive = false;
        if (!st.EvaluateContact(view.TimeSeconds(), view, srcParents, anchorTime, weight, contactActive, err))
            return false;
        if (!contactActive)
            return true;

        Vec3 anchor{};
        bool found = false;
        for (size_t i = 0u; i < st.anchorCount; ++i) {
            if (st.anchorTimes[i] == anchorTime) {
                anchor = st.anchors[i];
                found = true;
                break;
            }
        }
        if (!found) {
            if (!view.EvaluateUpstreamAt(anchorTime, {}, AsMutableClayTransforms(st.anchorPose)))
                return true;
            anchor = ObjectPose(tgtParents, std::span<const Transform>(st.anchorPose), st.targetContact).position;
            st.anchorTimes[st.nextAnchor] = anchorTime;
            st.anchors[st.nextAnchor] = anchor;
            st.nextAnchor = (st.nextAnchor + 1u) % st.anchors.size();
            st.anchorCount = std::min(st.anchorCount + 1u, st.anchors.size());
        }

        Transform goal = ObjectPose(tgtParents, tgtPose, st.limb.back());
        goal.position += (anchor - ObjectPose(tgtParents, tgtPose, st.targetContact).position) * (weight * strength);
        if (!IsFinite(goal))
            return true;

        const Transform parent = ObjectPose(
            tgtParents, tgtPose, tgtParents[static_cast<size_t>(st.limb.front())]);
        for (size_t i = 0u; i < st.limb.size(); ++i)
            st.physical[i] = tgtPose[static_cast<size_t>(st.limb[i])];
        if (RetargetScaleCollapsed(parent.scale) ||
            std::any_of(st.physical.begin(), st.physical.end(),
                        [](const Transform& v) { return RetargetScaleCollapsed(v.scale); })) {
            return true;
        }

        st.chain->Pack(st.physical, st.fk);
        if (!view.SolveLimbIk(
                ToClayTransform(parent),
                ToClayTransform(goal),
                AsClayTransforms(st.fk),
                AsClayVec3s(st.compactAxes),
                st.lengths,
                softIk,
                stretch,
                AsMutableClayTransforms(st.solved),
                AsMutableClayTransforms(st.scratch))) {
            return true;
        }

        st.chain->Expand(st.solved, st.physical, st.expanded);
        for (size_t i = 0u; i < st.limb.size(); ++i)
            tgtPose[static_cast<size_t>(st.limb[i])] = st.expanded[i];
        return true;
    };

    return registry.Register(host, std::move(spec), error);
}

} // namespace clay::ext::retarget_modifiers
