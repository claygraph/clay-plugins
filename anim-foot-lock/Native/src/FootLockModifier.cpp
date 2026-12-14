/**
 * @file FootLockModifier.cpp
 * @brief Official MIT velocity-gated foot lock Mixer modifier (clay.anim.foot_lock).
 *
 * Tracks world-space velocities of foot/ankle/toe joints across frames, pins
 * joints to a stable ground anchor while speed stays below the lock threshold,
 * and smoothly releases once speed exceeds the release threshold.
 *
 * Licensed under the MIT License.
 */
#include <clay_ext/anim_modifier.hpp>
#include <clay_ext/extension.hpp>
#include <clay_ext/math.hpp>

#include <algorithm>
#include <cctype>
#include <string>
#include <string_view>
#include <vector>

namespace {

bool ContainsCaseInsensitive(std::string_view hay, std::string_view needle) noexcept {
    if (needle.empty() || hay.size() < needle.size())
        return false;
    for (size_t i = 0; i + needle.size() <= hay.size(); ++i) {
        bool match = true;
        for (size_t j = 0; j < needle.size(); ++j) {
            if (std::tolower(static_cast<unsigned char>(hay[i + j])) !=
                std::tolower(static_cast<unsigned char>(needle[j]))) {
                match = false;
                break;
            }
        }
        if (match)
            return true;
    }
    return false;
}

bool IsFootJoint(std::string_view name) noexcept {
    return ContainsCaseInsensitive(name, "foot") ||
           ContainsCaseInsensitive(name, "ankle") ||
           ContainsCaseInsensitive(name, "toe");
}

struct FootJointLock {
    bool locked = false;
    float lockBlend = 0.0f;
    ClayVec3 anchorWorld{0.0f, 0.0f, 0.0f};
    ClayVec3 prevWorld{0.0f, 0.0f, 0.0f};
};

struct FootLockState {
    std::vector<FootJointLock> joints;
    bool initialized = false;
};

class FootLockExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        clay::ext::AnimModifierSpec<FootLockState> spec;
        spec.schemaName = "ClayFootLockModifier";
        spec.displayName = "Foot Lock";
        spec.category = "Motion";
        spec.requiresSequentialCache = true;
        spec.fields = {
            clay::ext::AnimModifierFieldSpec{
                "groundHeight", "Ground Height", CLAY_ANIM_FIELD_FLOAT, true, 0.0,
                false, {}, true, -100.0, true, 100.0},
            clay::ext::AnimModifierFieldSpec{
                "contactBand", "Contact Band", CLAY_ANIM_FIELD_FLOAT, true, 0.12,
                false, {}, true, 0.001, true, 5.0},
            clay::ext::AnimModifierFieldSpec{
                "lockSpeed", "Lock Speed", CLAY_ANIM_FIELD_FLOAT, true, 0.15,
                false, {}, true, 0.0, true, 10.0},
            clay::ext::AnimModifierFieldSpec{
                "releaseSpeed", "Release Speed", CLAY_ANIM_FIELD_FLOAT, true, 0.35,
                false, {}, true, 0.01, true, 20.0},
        };

        spec.evaluate = [](FootLockState& state,
                           clay::ext::AnimModifierEvalView& view,
                           std::string&) {
            auto pose = view.LocalPose();
            const auto parents = view.ParentIndices();
            const size_t n = pose.size();
            const float influence = std::clamp(view.Influence(), 0.0f, 1.0f);
            if (n == 0 || influence <= 0.0f)
                return true;

            std::vector<ClayTransform> world(n);
            for (size_t i = 0; i < n; ++i) {
                const int32_t p = (i < parents.size()) ? parents[i] : -1;
                if (p >= 0 && static_cast<size_t>(p) < i)
                    world[i] = clay::ext::math::Combine(world[static_cast<size_t>(p)], pose[i]);
                else
                    world[i] = pose[i];
            }

            if (view.ResetState() || !state.initialized || state.joints.size() != n) {
                state.joints.assign(n, FootJointLock{});
                for (size_t i = 0; i < n; ++i) {
                    state.joints[i].prevWorld = world[i].position;
                    state.joints[i].anchorWorld = world[i].position;
                }
                state.initialized = true;
                return true;
            }

            const float dt = std::max(1e-4f, static_cast<float>(view.DeltaTimeSeconds()));
            const float groundY = static_cast<float>(view.Number("groundHeight", 0.0));
            const float band = static_cast<float>(view.Number("contactBand", 0.12));
            const float lockSpeed = static_cast<float>(view.Number("lockSpeed", 0.15));
            const float releaseSpeed =
                std::max(lockSpeed + 0.01f, static_cast<float>(view.Number("releaseSpeed", 0.35)));
            const float blendStep = std::clamp(dt * 12.0f, 0.0f, 1.0f);

            for (size_t i = 0; i < n; ++i) {
                auto& jl = state.joints[i];
                const ClayVec3 curWorld = world[i].position;
                const float speed = clay::ext::math::Distance(curWorld, jl.prevWorld) / dt;
                jl.prevWorld = curWorld;

                if (!IsFootJoint(view.JointName(static_cast<uint32_t>(i))))
                    continue;

                const bool nearGround = curWorld.y <= groundY + band;
                if (!jl.locked) {
                    if (nearGround && speed <= lockSpeed) {
                        jl.locked = true;
                        jl.anchorWorld = curWorld;
                        jl.anchorWorld.y = std::max(jl.anchorWorld.y, groundY);
                    }
                } else {
                    if (!nearGround || speed >= releaseSpeed)
                        jl.locked = false;
                }

                const float targetBlend = jl.locked ? 1.0f : 0.0f;
                jl.lockBlend += (targetBlend - jl.lockBlend) * blendStep;

                const float eff = jl.lockBlend * influence;
                if (eff > 1e-4f) {
                    ClayTransform pinnedWorld = world[i];
                    pinnedWorld.position = clay::ext::math::Lerp(curWorld, jl.anchorWorld, eff);
                    const int32_t p = (i < parents.size()) ? parents[i] : -1;
                    if (p >= 0 && static_cast<size_t>(p) < n) {
                        pose[i] = clay::ext::math::ToLocal(world[static_cast<size_t>(p)], pinnedWorld);
                    } else {
                        pose[i] = pinnedWorld;
                    }
                }
            }
            return true;
        };

        if (!anim_.Register(host, std::move(spec), error))
            return false;
        host.LogInfo("Loaded official MIT clay.anim.foot_lock.");
        return true;
    }

    void Shutdown() override { anim_.Clear(); }

private:
    clay::ext::AnimModifierRegistryHandle anim_;
};

} // namespace

CLAY_REGISTER_EXTENSION(FootLockExtension)
