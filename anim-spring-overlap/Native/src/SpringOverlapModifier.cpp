/**
 * @file SpringOverlapModifier.cpp
 * @brief Official MIT second-order damped spring overlap Mixer modifier (clay.anim.spring_overlap).
 *
 * Applies stable semi-implicit Euler spring-damper inertia to joint positions
 * and rotations across sequential playback frames, automatically resetting
 * memory on timeline scrubs or joint-count changes.
 *
 * Licensed under the MIT License.
 */
#include <clay_ext/anim_modifier.hpp>
#include <clay_ext/extension.hpp>
#include <clay_ext/math.hpp>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace {

struct SpringOverlapState {
    std::vector<ClayVec3> simulatedPos;
    std::vector<ClayVec3> velocity;
    std::vector<ClayQuat> simulatedRot;
    bool initialized = false;
};

class SpringOverlapExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        clay::ext::AnimModifierSpec<SpringOverlapState> spec;
        spec.schemaName = "ClaySpringOverlapModifier";
        spec.displayName = "Spring Overlap";
        spec.category = "Secondary";
        spec.requiresSequentialCache = true;
        spec.fields = {
            clay::ext::AnimModifierFieldSpec{
                "stiffness", "Stiffness", CLAY_ANIM_FIELD_FLOAT, true, 120.0,
                false, {}, true, 1.0, true, 1000.0},
            clay::ext::AnimModifierFieldSpec{
                "damping", "Damping", CLAY_ANIM_FIELD_FLOAT, true, 14.0,
                false, {}, true, 0.1, true, 200.0},
            clay::ext::AnimModifierFieldSpec{
                "rotationLag", "Rotation Lag", CLAY_ANIM_FIELD_FLOAT, true, 0.35,
                false, {}, true, 0.0, true, 0.95},
            clay::ext::AnimModifierFieldSpec{
                "skipRoot", "Skip Root Joint", CLAY_ANIM_FIELD_BOOL, false, 1.0,
                true, {}, false, 0.0, false, 1.0},
        };

        spec.evaluate = [](SpringOverlapState& state,
                           clay::ext::AnimModifierEvalView& view,
                           std::string&) {
            auto pose = view.LocalPose();
            const auto parents = view.ParentIndices();
            const size_t n = pose.size();
            const float influence = std::clamp(view.Influence(), 0.0f, 1.0f);
            if (n == 0 || influence <= 0.0f)
                return true;

            if (view.ResetState() || !state.initialized || state.simulatedPos.size() != n) {
                state.simulatedPos.resize(n);
                state.velocity.assign(n, clay::ext::math::ZeroVec3());
                state.simulatedRot.resize(n);
                for (size_t i = 0; i < n; ++i) {
                    state.simulatedPos[i] = pose[i].position;
                    state.simulatedRot[i] = pose[i].rotation;
                }
                state.initialized = true;
                return true;
            }

            const float dt = std::clamp(
                static_cast<float>(view.DeltaTimeSeconds()), 1e-4f, 0.1f);
            const float stiffness =
                std::clamp(static_cast<float>(view.Number("stiffness", 120.0)), 1.0f, 1000.0f);
            const float damping =
                std::clamp(static_cast<float>(view.Number("damping", 14.0)), 0.1f, 200.0f);
            const float rotLag =
                std::clamp(static_cast<float>(view.Number("rotationLag", 0.35)), 0.0f, 0.95f);
            const bool skipRoot = view.Bool("skipRoot", true);

            // Substep for unconditional spring stability across variable frame rates.
            constexpr int kSubsteps = 4;
            const float subDt = dt / static_cast<float>(kSubsteps);
            const float rotFollow = 1.0f - std::pow(rotLag, dt * 60.0f);

            for (size_t i = 0; i < n; ++i) {
                const bool isRoot = (i < parents.size()) ? (parents[i] < 0) : (i == 0);
                if (skipRoot && isRoot) {
                    state.simulatedPos[i] = pose[i].position;
                    state.velocity[i] = clay::ext::math::ZeroVec3();
                    state.simulatedRot[i] = pose[i].rotation;
                    continue;
                }
                const ClayVec3 targetPos = pose[i].position;
                ClayVec3 pos = state.simulatedPos[i];
                ClayVec3 vel = state.velocity[i];
                for (int s = 0; s < kSubsteps; ++s) {
                    const ClayVec3 disp = clay::ext::math::Sub(targetPos, pos);
                    const ClayVec3 accel = clay::ext::math::Sub(
                        clay::ext::math::Mul(disp, stiffness),
                        clay::ext::math::Mul(vel, damping));
                    vel = clay::ext::math::Add(vel, clay::ext::math::Mul(accel, subDt));
                    pos = clay::ext::math::Add(pos, clay::ext::math::Mul(vel, subDt));
                }
                state.simulatedPos[i] = pos;
                state.velocity[i] = vel;
                state.simulatedRot[i] =
                    clay::ext::math::Slerp(state.simulatedRot[i], pose[i].rotation, rotFollow);

                pose[i].position = clay::ext::math::Lerp(pose[i].position, pos, influence);
                pose[i].rotation =
                    clay::ext::math::Slerp(pose[i].rotation, state.simulatedRot[i], influence);
            }
            return true;
        };

        if (!anim_.Register(host, std::move(spec), error))
            return false;
        host.LogInfo("Loaded official MIT clay.anim.spring_overlap.");
        return true;
    }

    void Shutdown() override { anim_.Clear(); }

private:
    clay::ext::AnimModifierRegistryHandle anim_;
};

} // namespace

CLAY_REGISTER_EXTENSION(SpringOverlapExtension)
