/**
 * @file RbfPoseDriver.cpp
 * @brief Official MIT Gaussian RBF pose-space corrective rig solver (clay.rig.rbf_pose_driver).
 *
 * Exposes both:
 *  1) Native C# behavior function "clay.rig.rbf_pose_driver.solve" (up to 16 quaternion poses)
 *  2) Native rig pose solver "clay.rig.rbf_pose_driver" applying corrective local
 *     joint offsets driven by angular deviation of a driver joint from rest.
 *
 * Licensed under the MIT License.
 */
#include <clay_ext/extension.hpp>
#include <clay_ext/math.hpp>
#include <clay_ext/rig_solver.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

namespace {

constexpr uint32_t kMaxRbfPoses = 16u;

struct RbfSolveInput {
    ClayQuat queryRotation;
    ClayQuat targetRotations[kMaxRbfPoses];
    float radiiRadians[kMaxRbfPoses];
    uint32_t poseCount = 0;
    uint32_t normalizeWeights = 1;
};

struct RbfSolveOutput {
    float weights[kMaxRbfPoses]{};
    uint32_t poseCount = 0;
    uint32_t reserved0 = 0;
};

float QuatAngularDistance(ClayQuat a, ClayQuat b) noexcept {
    a = clay::ext::math::Normalize(a);
    b = clay::ext::math::Normalize(b);
    const float dot = std::abs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w);
    return 2.0f * std::acos(std::clamp(dot, 0.0f, 1.0f));
}

bool SolveGaussianRbf(const RbfSolveInput& in, RbfSolveOutput& out) noexcept {
    const uint32_t count = std::min(in.poseCount, kMaxRbfPoses);
    out = {};
    out.poseCount = count;
    float sum = 0.0f;
    for (uint32_t i = 0; i < count; ++i) {
        const float radius = std::max(in.radiiRadians[i], 1e-4f);
        const float dist = QuatAngularDistance(in.queryRotation, in.targetRotations[i]);
        const float ratio = dist / radius;
        const float w = std::exp(-ratio * ratio);
        out.weights[i] = w;
        sum += w;
    }
    if (in.normalizeWeights != 0 && sum > 1.0f) {
        const float inv = 1.0f / sum;
        for (uint32_t i = 0; i < count; ++i)
            out.weights[i] *= inv;
    }
    return true;
}

class RbfPoseDriverExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        clay::ext::BehaviorFunctionSpec<RbfSolveInput, RbfSolveOutput> fn;
        fn.stableId = "clay.rig.rbf_pose_driver.solve";
        fn.abiVersion = 1u;
        fn.invoke = &SolveGaussianRbf;
        if (!solvers_.RegisterBehaviorFunction(host, std::move(fn), error))
            return false;

        clay::ext::RigPoseSolverSpec poseSpec;
        poseSpec.solverId = "clay.rig.rbf_pose_driver";
        poseSpec.displayName = "RBF Pose Driver";
        poseSpec.description =
            "Drives corrective child joint offsets via Gaussian RBF activation from a driver joint's orientation.";
        poseSpec.evaluate = [](clay::ext::RigPoseEvalView& view, std::string&) {
            auto pose = view.LocalPose();
            const auto rest = view.RestLocal();
            if (pose.size() < 2 || rest.size() != pose.size() || view.Weight() <= 0.0f)
                return true;

            const uint32_t driverIdx = static_cast<uint32_t>(std::clamp<int64_t>(
                static_cast<int64_t>(view.Param("driverJointIndex", 0.0)),
                0, static_cast<int64_t>(pose.size() - 1)));
            const uint32_t drivenIdx = static_cast<uint32_t>(std::clamp<int64_t>(
                static_cast<int64_t>(view.Param("drivenJointIndex", 1.0)),
                0, static_cast<int64_t>(pose.size() - 1)));
            const float targetAngle = static_cast<float>(view.Param("targetAngleRadians", 1.5707963));
            const float radius = std::max(0.05f, static_cast<float>(view.Param("radiusRadians", 0.785398)));
            const float offsetX = static_cast<float>(view.Param("correctiveOffsetX", 0.0));
            const float offsetY = static_cast<float>(view.Param("correctiveOffsetY", 0.05));
            const float offsetZ = static_cast<float>(view.Param("correctiveOffsetZ", 0.0));

            const ClayQuat targetRot = clay::ext::math::Normalize(clay::ext::math::Mul(
                rest[driverIdx].rotation,
                clay::ext::math::FromAxisAngle({0.0f, 0.0f, 1.0f}, targetAngle)));
            const float dist = QuatAngularDistance(pose[driverIdx].rotation, targetRot);
            const float ratio = dist / radius;
            const float activation = std::exp(-ratio * ratio) * std::clamp(view.Weight(), 0.0f, 1.0f);

            pose[drivenIdx].position = clay::ext::math::Add(
                pose[drivenIdx].position,
                clay::ext::math::Mul({offsetX, offsetY, offsetZ}, activation));
            return true;
        };
        if (!solvers_.RegisterPoseSolver(host, std::move(poseSpec), error))
            return false;

        host.LogInfo("Loaded official MIT clay.rig.rbf_pose_driver.");
        return true;
    }

    void Shutdown() override { solvers_.Clear(); }

private:
    clay::ext::RigSolverRegistryHandle solvers_;
};

} // namespace

CLAY_REGISTER_EXTENSION(RbfPoseDriverExtension)
