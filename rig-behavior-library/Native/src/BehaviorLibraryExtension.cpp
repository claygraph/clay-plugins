/**
 * @file BehaviorLibraryExtension.cpp
 * @brief Public Host ABI 1.0 ("clay.rig_solver") registration for all 8 native
 *        rigging & kinematics behavior functions in clay.rig.behavior_library.
 */
#include "ChainDynamics.h"
#include "DenseChainIK.h"
#include "LimbIK.h"
#include "PoleAngleChain.h"
#include "SplineIK.h"
#include "TransformChainBlend.h"
#include "TwoBoneIK.h"

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <type_traits>

namespace {

namespace bl = clay::ext::behavior_library;

// Exact C# / native binary layout parity assertions.
static_assert(sizeof(bl::Vec3) == sizeof(ClayVec3));
static_assert(sizeof(bl::Quat) == sizeof(ClayQuat));
static_assert(sizeof(bl::Transform) == sizeof(ClayTransform));
static_assert(sizeof(bl::TwoBoneIK::Input) == 228);
static_assert(sizeof(bl::TwoBoneIK::Output) == 120);
static_assert(sizeof(bl::ChainDynamics::Input) == 160);
static_assert(sizeof(bl::ChainDynamics::Output) == 16);
static_assert(sizeof(bl::DenseChainIK::Input) == 152);
static_assert(sizeof(bl::DenseChainIK::Output) == 16);
static_assert(sizeof(bl::LimbIK::Input) == 136);
static_assert(sizeof(bl::LimbIK::Output) == 16);
static_assert(sizeof(bl::PoleAngleChain::Input) == 176);
static_assert(sizeof(bl::PoleAngleChain::Output) == 16);
static_assert(std::is_standard_layout_v<bl::SplineIK::Input>);
static_assert(std::is_standard_layout_v<bl::SplineIK::Output>);
static_assert(std::is_standard_layout_v<bl::SplineIK::InverseInput>);
static_assert(std::is_standard_layout_v<bl::SplineIK::InverseOutput>);
static_assert(sizeof(bl::SplineIK::Input) == 168);
static_assert(sizeof(bl::SplineIK::Output) == 8);
static_assert(sizeof(bl::SplineIK::InverseInput) == 64);
static_assert(sizeof(bl::SplineIK::InverseOutput) == 8);
static_assert(offsetof(bl::SplineIK::Input, rootParentObject) == 0);
static_assert(offsetof(bl::SplineIK::Input, restObjectTransforms) == 40);
static_assert(offsetof(bl::SplineIK::Input, restLocalTransforms) == 48);
static_assert(offsetof(bl::SplineIK::Input, jointParameters) == 56);
static_assert(offsetof(bl::SplineIK::Input, controlObjectTransforms) == 64);
static_assert(offsetof(bl::SplineIK::Input, bindControlObjectTransforms) == 72);
static_assert(offsetof(bl::SplineIK::Input, controlEulerRotations) == 80);
static_assert(offsetof(bl::SplineIK::Input, bindControlEulerRotations) == 88);
static_assert(offsetof(bl::SplineIK::Input, controlParameters) == 96);
static_assert(offsetof(bl::SplineIK::Input, outputLocalTransforms) == 104);
static_assert(offsetof(bl::SplineIK::Input, scratchObjectTransforms) == 112);
static_assert(offsetof(bl::SplineIK::Input, arcSampleParameters) == 120);
static_assert(offsetof(bl::SplineIK::Input, bindArcLengths) == 128);
static_assert(offsetof(bl::SplineIK::Input, currentArcLengths) == 136);
static_assert(offsetof(bl::SplineIK::Input, jointCount) == 144);
static_assert(offsetof(bl::SplineIK::Input, controlCount) == 148);
static_assert(offsetof(bl::SplineIK::Input, arcSampleCapacity) == 152);
static_assert(offsetof(bl::SplineIK::Input, stretch) == 156);
static_assert(offsetof(bl::SplineIK::Input, reserved) == 160);
static_assert(offsetof(bl::SplineIK::Output, jointCount) == 0);
static_assert(offsetof(bl::SplineIK::Output, solvedLength) == 4);
static_assert(offsetof(bl::SplineIK::InverseInput, restObjectTransforms) == 0);
static_assert(offsetof(bl::SplineIK::InverseInput, jointParameters) == 8);
static_assert(offsetof(bl::SplineIK::InverseInput, posedObjectTransforms) == 16);
static_assert(offsetof(bl::SplineIK::InverseInput, bindControlObjectTransforms) == 24);
static_assert(offsetof(bl::SplineIK::InverseInput, controlParameters) == 32);
static_assert(offsetof(bl::SplineIK::InverseInput, outputControlObjectTransforms) == 40);
static_assert(offsetof(bl::SplineIK::InverseInput, jointCount) == 48);
static_assert(offsetof(bl::SplineIK::InverseInput, controlCount) == 52);
static_assert(offsetof(bl::SplineIK::InverseInput, stretch) == 56);
static_assert(offsetof(bl::SplineIK::InverseInput, flags) == 60);
static_assert(offsetof(bl::SplineIK::InverseOutput, controlCount) == 0);
static_assert(offsetof(bl::SplineIK::InverseOutput, maxJointError) == 4);
static_assert(sizeof(bl::TransformChainBlend::Input) == 40);
static_assert(sizeof(bl::TransformChainBlend::Output) == 8);

template <typename InputT, typename OutputT, bool (*SolveFn)(const InputT&, OutputT&)>
bool RegisterSolver(clay::ext::RigSolverRegistry& registry,
                    const char* stableId,
                    uint32_t abiVersion,
                    std::atomic<uint64_t>& invocationCounter,
                    std::string& error) {
    clay::ext::BehaviorFunctionSpec<InputT, OutputT> fn;
    fn.stableId = stableId;
    fn.abiVersion = abiVersion;
    fn.invoke = [&invocationCounter](const InputT& in, OutputT& out) {
        invocationCounter.fetch_add(1u, std::memory_order_relaxed);
        return SolveFn(in, out);
    };
    return registry.RegisterBehaviorFunction(std::move(fn), error);
}

class BehaviorLibraryExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        solvers_ = clay::ext::RigSolverRegistry(host);

        if (!RegisterSolver<bl::TwoBoneIK::Input, bl::TwoBoneIK::Output, &bl::TwoBoneIK::Solve>(
                solvers_,
                bl::TwoBoneIK::kSolveFunctionId,
                bl::TwoBoneIK::kSolveAbiVersion,
                solveCount_,
                error)) {
            return false;
        }
        if (!RegisterSolver<bl::LimbIK::Input, bl::LimbIK::Output, &bl::LimbIK::Solve>(
                solvers_,
                bl::LimbIK::kSolveFunctionId,
                bl::LimbIK::kSolveAbiVersion,
                solveCount_,
                error)) {
            return false;
        }
        if (!RegisterSolver<bl::DenseChainIK::Input, bl::DenseChainIK::Output, &bl::DenseChainIK::Solve>(
                solvers_,
                bl::DenseChainIK::kSolveFunctionId,
                bl::DenseChainIK::kSolveAbiVersion,
                solveCount_,
                error)) {
            return false;
        }
        if (!RegisterSolver<bl::ChainDynamics::Input, bl::ChainDynamics::Output, &bl::ChainDynamics::Solve>(
                solvers_,
                bl::ChainDynamics::kSolveFunctionId,
                bl::ChainDynamics::kSolveAbiVersion,
                solveCount_,
                error)) {
            return false;
        }
        if (!RegisterSolver<bl::PoleAngleChain::Input, bl::PoleAngleChain::Output, &bl::PoleAngleChain::Solve>(
                solvers_,
                bl::PoleAngleChain::kSolveFunctionId,
                bl::PoleAngleChain::kSolveAbiVersion,
                solveCount_,
                error)) {
            return false;
        }
        if (!RegisterSolver<bl::SplineIK::Input, bl::SplineIK::Output, &bl::SplineIK::Solve>(
                solvers_,
                bl::SplineIK::kSolveFunctionId,
                bl::SplineIK::kSolveAbiVersion,
                solveCount_,
                error)) {
            return false;
        }
        if (!RegisterSolver<bl::SplineIK::InverseInput, bl::SplineIK::InverseOutput, &bl::SplineIK::SolveInverse>(
                solvers_,
                bl::SplineIK::kSolveInverseFunctionId,
                bl::SplineIK::kSolveInverseAbiVersion,
                solveCount_,
                error)) {
            return false;
        }
        if (!RegisterSolver<bl::TransformChainBlend::Input, bl::TransformChainBlend::Output, &bl::TransformChainBlend::Solve>(
                solvers_,
                bl::TransformChainBlend::kSolveFunctionId,
                bl::TransformChainBlend::kSolveAbiVersion,
                solveCount_,
                error)) {
            return false;
        }

        host.LogInfo("Loaded clay.rig.behavior_library (8 native rig behavior functions).", "rig.behavior_library");
        return true;
    }

    bool SerializeHotState(std::vector<uint8_t>& outBytes) override {
        const std::string payload = clay::ext::Json::Object({
            {"solveCount", solveCount_.load(std::memory_order_relaxed)},
            {"reloadGeneration", reloadGeneration_ + 1u},
        }).Dump();
        outBytes.assign(payload.begin(), payload.end());
        return true;
    }

    bool DeserializeHotState(std::span<const uint8_t> bytes) override {
        if (bytes.empty()) {
            return true;
        }
        const std::string_view text(reinterpret_cast<const char*>(bytes.data()), bytes.size());
        clay::ext::Json state;
        if (!clay::ext::Json::Parse(text, state) || !state.IsObject()) {
            return true;
        }
        solveCount_.store(
            static_cast<uint64_t>(std::max<int64_t>(0, state.Int("solveCount", 0))),
            std::memory_order_relaxed);
        reloadGeneration_ =
            static_cast<uint64_t>(std::max<int64_t>(0, state.Int("reloadGeneration", 0)));
        return true;
    }

    void Shutdown() override { solvers_.Clear(); }

private:
    clay::ext::RigSolverRegistry solvers_;
    std::atomic<uint64_t> solveCount_{0u};
    uint64_t reloadGeneration_ = 0u;
};

} // namespace

CLAY_REGISTER_EXTENSION(BehaviorLibraryExtension)
