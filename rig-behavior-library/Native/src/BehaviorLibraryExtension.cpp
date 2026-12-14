/**
 * @file BehaviorLibraryExtension.cpp
 * @brief Public Host ABI (clay.rig_solver.v1) registration for all 7 native
 *        rigging & kinematics solvers in clay.rig.behavior_library.
 *
 * Licensed under the MIT License.
 */
#include "ChainDynamics.h"
#include "DenseChainIK.h"
#include "LimbIK.h"
#include "PoleAngleChain.h"
#include "SplineIK.h"
#include "TransformChainBlend.h"
#include "TwoBoneIK.h"

#include <clay_ext/extension.hpp>
#include <clay_ext/rig_solver.hpp>

#include <cstddef>
#include <cstdint>
#include <string>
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
static_assert(sizeof(bl::SplineIK::Input) == 168);
static_assert(sizeof(bl::SplineIK::Output) == 8);
static_assert(sizeof(bl::TransformChainBlend::Input) == 40);
static_assert(sizeof(bl::TransformChainBlend::Output) == 8);

template <typename InputT, typename OutputT, bool (*SolveFn)(const InputT&, OutputT&)>
bool RegisterSolver(clay::ext::RigSolverRegistryHandle& handle,
                    const clay::ext::HostContext& host,
                    const char* stableId,
                    uint32_t abiVersion,
                    std::string& error) {
    clay::ext::BehaviorFunctionSpec<InputT, OutputT> fn;
    fn.stableId = stableId;
    fn.abiVersion = abiVersion;
    fn.invoke = [](const InputT& in, OutputT& out) noexcept {
        return SolveFn(in, out);
    };
    return handle.RegisterBehaviorFunction(host, std::move(fn), error);
}

class BehaviorLibraryExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        if (!RegisterSolver<bl::TwoBoneIK::Input, bl::TwoBoneIK::Output, &bl::TwoBoneIK::Solve>(
                solvers_, host,
                bl::TwoBoneIK::kSolveFunctionId,
                bl::TwoBoneIK::kSolveAbiVersion, error)) {
            return false;
        }
        if (!RegisterSolver<bl::LimbIK::Input, bl::LimbIK::Output, &bl::LimbIK::Solve>(
                solvers_, host,
                bl::LimbIK::kSolveFunctionId,
                bl::LimbIK::kSolveAbiVersion, error)) {
            return false;
        }
        if (!RegisterSolver<bl::DenseChainIK::Input, bl::DenseChainIK::Output, &bl::DenseChainIK::Solve>(
                solvers_, host,
                bl::DenseChainIK::kSolveFunctionId,
                bl::DenseChainIK::kSolveAbiVersion, error)) {
            return false;
        }
        if (!RegisterSolver<bl::ChainDynamics::Input, bl::ChainDynamics::Output, &bl::ChainDynamics::Solve>(
                solvers_, host,
                bl::ChainDynamics::kSolveFunctionId,
                bl::ChainDynamics::kSolveAbiVersion, error)) {
            return false;
        }
        if (!RegisterSolver<bl::PoleAngleChain::Input, bl::PoleAngleChain::Output, &bl::PoleAngleChain::Solve>(
                solvers_, host,
                bl::PoleAngleChain::kSolveFunctionId,
                bl::PoleAngleChain::kSolveAbiVersion, error)) {
            return false;
        }
        if (!RegisterSolver<bl::SplineIK::Input, bl::SplineIK::Output, &bl::SplineIK::Solve>(
                solvers_, host,
                bl::SplineIK::kSolveFunctionId,
                bl::SplineIK::kSolveAbiVersion, error)) {
            return false;
        }
        if (!RegisterSolver<bl::TransformChainBlend::Input, bl::TransformChainBlend::Output, &bl::TransformChainBlend::Solve>(
                solvers_, host,
                bl::TransformChainBlend::kSolveFunctionId,
                bl::TransformChainBlend::kSolveAbiVersion, error)) {
            return false;
        }

        host.LogInfo("Loaded clay.rig.behavior_library (7 native rig solvers).");
        return true;
    }

    void Shutdown() override { solvers_.Clear(); }

private:
    clay::ext::RigSolverRegistryHandle solvers_;
};

} // namespace

CLAY_REGISTER_EXTENSION(BehaviorLibraryExtension)
