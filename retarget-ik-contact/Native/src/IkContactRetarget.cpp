/**
 * @file IkContactRetarget.cpp
 * @brief Official MIT retarget post-solve contact modifier (clay.retarget.ik_contact).
 *
 * Computes forward kinematics on the target skeleton, detects foot/toe/ankle
 * contact joints dipping below the configured ground plane, and applies an
 * analytical parent-chain lift / contact clamp in target-local space.
 *
 * Licensed under the MIT License.
 */
#include <clay_ext/extension.hpp>
#include <clay_ext/math.hpp>
#include <clay_ext/retarget.hpp>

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

bool IsFootContactJoint(std::string_view name) noexcept {
    return ContainsCaseInsensitive(name, "foot") ||
           ContainsCaseInsensitive(name, "ankle") ||
           ContainsCaseInsensitive(name, "toe");
}

class IkContactRetargetExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        clay::ext::RetargetModifierSpec spec;
        spec.id = "clay.retarget.ik_contact";
        spec.displayName = "IK Contact Preservation";
        spec.description =
            "Prevents foot/toe ground penetration and compensates pelvis/limb elevation after retarget evaluation.";
        spec.priority = 200;
        spec.params.push_back(clay::ext::RetargetParamSpec{
            "groundHeight", "Ground Height", "target units",
            CLAY_RETARGET_PARAM_FLOAT, 0.0, -1000.0, 1000.0});
        spec.params.push_back(clay::ext::RetargetParamSpec{
            "contactMargin", "Contact Margin", "target units",
            CLAY_RETARGET_PARAM_FLOAT, 0.0, 0.0, 10.0});
        spec.params.push_back(clay::ext::RetargetParamSpec{
            "pelvisCompensation", "Pelvis Compensation", "",
            CLAY_RETARGET_PARAM_FLOAT, 0.5, 0.0, 1.0});

        spec.evaluate = [](clay::ext::RetargetEvalView& view, std::string&) {
            auto target = view.TargetPoseLocal();
            const auto parents = view.TargetParents();
            const size_t n = target.size();
            const float strength = std::clamp(view.Strength(), 0.0f, 1.0f);
            if (n == 0 || strength <= 0.0f)
                return true;

            const float floorY = static_cast<float>(
                view.Param("groundHeight", 0.0) + view.Param("contactMargin", 0.0));
            const float pelvisComp = std::clamp(
                static_cast<float>(view.Param("pelvisCompensation", 0.5)), 0.0f, 1.0f);

            // Compute object-space FK transforms.
            std::vector<ClayTransform> world(n);
            for (size_t i = 0; i < n; ++i) {
                const int32_t p = (i < parents.size()) ? parents[i] : -1;
                if (p >= 0 && static_cast<size_t>(p) < i)
                    world[i] = clay::ext::math::Combine(world[static_cast<size_t>(p)], target[i]);
                else
                    world[i] = target[i];
            }

            // Detect deepest ground penetration across foot/toe contact joints.
            float maxPenetration = 0.0f;
            std::vector<size_t> penetratedFeet;
            for (size_t i = 0; i < n; ++i) {
                if (!IsFootContactJoint(view.TargetJointName(static_cast<uint32_t>(i))))
                    continue;
                if (world[i].position.y < floorY) {
                    const float pen = floorY - world[i].position.y;
                    maxPenetration = std::max(maxPenetration, pen);
                    penetratedFeet.push_back(i);
                }
            }
            if (penetratedFeet.empty())
                return true;

            // Optional pelvis lift absorbs part of the floor penetration cleanly.
            const float pelvisLift = maxPenetration * pelvisComp * strength;
            if (pelvisLift > 1e-6f) {
                for (size_t i = 0; i < n; ++i) {
                    const bool isRoot = (i < parents.size()) ? (parents[i] < 0) : (i == 0);
                    if (isRoot)
                        target[i].position.y += pelvisLift;
                }
                for (size_t i = 0; i < n; ++i) {
                    const int32_t p = (i < parents.size()) ? parents[i] : -1;
                    if (p >= 0 && static_cast<size_t>(p) < i)
                        world[i] = clay::ext::math::Combine(world[static_cast<size_t>(p)], target[i]);
                    else
                        world[i] = target[i];
                }
            }

            // Clamp any remaining foot penetration directly in parent-local space.
            for (size_t footIdx : penetratedFeet) {
                if (world[footIdx].position.y >= floorY)
                    continue;
                const float lift = (floorY - world[footIdx].position.y) * strength;
                ClayTransform desiredWorld = world[footIdx];
                desiredWorld.position.y += lift;
                const int32_t p = (footIdx < parents.size()) ? parents[footIdx] : -1;
                if (p >= 0 && static_cast<size_t>(p) < n) {
                    target[footIdx] =
                        clay::ext::math::ToLocal(world[static_cast<size_t>(p)], desiredWorld);
                } else {
                    target[footIdx] = desiredWorld;
                }
            }
            return true;
        };

        if (!retarget_.Register(host, std::move(spec), error))
            return false;
        host.LogInfo("Loaded official MIT clay.retarget.ik_contact.");
        return true;
    }

    void Shutdown() override { retarget_.Clear(); }

private:
    clay::ext::RetargetRegistryHandle retarget_;
};

} // namespace

CLAY_REGISTER_EXTENSION(IkContactRetargetExtension)
