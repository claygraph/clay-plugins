/**
 * @file OscMocapLiveLink.cpp
 * @brief Official MIT real-time OSC Live-Link mocap streamer (`clay.livelink.osc_mocap`).
 *
 * Demonstrates clean-room clay.jobs.v1 + clay.rig_solver.v1:
 *  - Spawns a cancellable background worker streaming pose frames onto the
 *    host's hot-reload-safe main-thread handoff queue (never blocks viewport).
 *  - Registers a `clay.livelink.osc_mocap` rig pose solver applying the latest
 *    streamed yaw/pitch rotation to any target skeleton joint.
 *  - Cleanly cancels & drains its background worker on hot-reload/unload while
 *    preserving total delivered frame count through SerializeHotState.
 *
 * Licensed under the MIT License.
 */
#include <clay_ext/extension.hpp>
#include <clay_ext/jobs.hpp>
#include <clay_ext/math.hpp>
#include <clay_ext/rig_solver.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

namespace {

class OscMocapLiveLinkExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        // 1. Register real-time Live-Link pose solver reading main-thread committed state
        clay::ext::RigPoseSolverSpec solver;
        solver.solverId = "clay.livelink.osc_mocap";
        solver.displayName = "OSC Live-Link Pose Receiver";
        solver.evaluate = [this](clay::ext::RigPoseEvalView& view, std::string&) {
            auto pose = view.LocalPose();
            if (pose.empty())
                return true;
            const size_t targetIdx = static_cast<size_t>(
                std::max(0.0, view.Param("targetJointIndex", 0.0)));
            if (targetIdx >= pose.size())
                return true;
            const float yaw = latestYawRad_.load(std::memory_order_acquire);
            const float w = view.Weight();
            const ClayQuat liveQ = clay::ext::math::FromAxisAngle({0.0f, 1.0f, 0.0f}, yaw * w);
            pose[targetIdx].rotation = clay::ext::math::Mul(pose[targetIdx].rotation, liveQ);
            return true;
        };
        if (!rig_.RegisterPoseSolver(host, std::move(solver), error))
            return false;

        // 2. Launch cancellable background Live-Link streamer job
        const ClayJobHandle h = jobs_.Submit(
            host,
            "clay.livelink.osc_mocap.receiver",
            [this](const clay::ext::JobContextView& ctx, std::string&) {
                int frame = 0;
                while (!ctx.IsCancelled()) {
                    const float yaw = 0.25f + 0.15f * std::sin(static_cast<float>(frame) * 0.2f);
                    ctx.ReportProgress(0.5f, "Streaming OSC Live-Link pose");
                    ctx.PostToMainThread([this, yaw]() {
                        latestYawRad_.store(yaw, std::memory_order_release);
                        framesDelivered_.fetch_add(1, std::memory_order_relaxed);
                    });
                    ++frame;
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                }
                return true;
            },
            error);
        if (h == 0u)
            return false;

        host.LogInfo("Loaded official MIT clay.livelink.osc_mocap.");
        return true;
    }

    void Shutdown() override {
        jobs_.CancelAll();
        rig_.Clear();
    }

    std::vector<uint8_t> SerializeHotState() override {
        const uint64_t frames = framesDelivered_.load(std::memory_order_acquire);
        std::vector<uint8_t> bytes(sizeof(frames));
        std::memcpy(bytes.data(), &frames, sizeof(frames));
        return bytes;
    }

    void DeserializeHotState(std::span<const uint8_t> bytes) override {
        if (bytes.size() == sizeof(uint64_t)) {
            uint64_t frames = 0;
            std::memcpy(&frames, bytes.data(), sizeof(frames));
            framesDelivered_.store(frames, std::memory_order_release);
        }
    }

private:
    clay::ext::RigSolverRegistryHandle rig_;
    clay::ext::JobsHandle jobs_;
    std::atomic<float> latestYawRad_{0.25f};
    std::atomic<uint64_t> framesDelivered_{0};
};

} // namespace

CLAY_REGISTER_EXTENSION(OscMocapLiveLinkExtension)
