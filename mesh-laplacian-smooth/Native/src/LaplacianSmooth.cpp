/**
 * @file LaplacianSmooth.cpp
 * @brief Canonical procedural mesh modifier (clay.mesh.laplacian_smooth).
 *
 * Implements iterative umbrella Laplacian vertex smoothing with optional
 * open-boundary preservation on top of the Clay Graph Extension SDK.
 */
#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace {

struct LaplacianSmoothTask {
    int iterations = 2;
    float smoothFactor = 0.5f;
    bool preserveBoundary = true;
};

uint64_t EdgeKey(uint32_t a, uint32_t b) noexcept {
    const uint32_t lo = std::min(a, b);
    const uint32_t hi = std::max(a, b);
    return (static_cast<uint64_t>(lo) << 32u) | static_cast<uint64_t>(hi);
}

void LaplacianSmooth(clay::ext::MeshOpBuffer& mesh,
                     int iterations,
                     float factor,
                     bool preserveBoundary) {
    if (mesh.Empty() || iterations <= 0 || factor <= 0.0f)
        return;

    const size_t n = mesh.positions.size();
    std::vector<std::vector<uint32_t>> neighbors(n);
    std::unordered_map<uint64_t, uint32_t> edgeUseCount;
    edgeUseCount.reserve(mesh.faceVertexIndices.size());

    size_t cursor = 0;
    for (uint32_t count : mesh.faceVertexCounts) {
        if (count >= 2u) {
            for (uint32_t k = 0; k < count; ++k) {
                const uint32_t a = mesh.faceVertexIndices[cursor + k];
                const uint32_t b = mesh.faceVertexIndices[cursor + ((k + 1u) % count)];
                if (a < n && b < n && a != b) {
                    neighbors[a].push_back(b);
                    neighbors[b].push_back(a);
                    ++edgeUseCount[EdgeKey(a, b)];
                }
            }
        }
        cursor += count;
    }

    // Deduplicate neighbor lists for uniform valence weighting.
    for (auto& nb : neighbors) {
        std::sort(nb.begin(), nb.end());
        nb.erase(std::unique(nb.begin(), nb.end()), nb.end());
    }

    std::vector<uint8_t> isBoundary(n, 0u);
    if (preserveBoundary) {
        for (const auto& [key, uses] : edgeUseCount) {
            if (uses == 1u) {
                const uint32_t a = static_cast<uint32_t>(key >> 32u);
                const uint32_t b = static_cast<uint32_t>(key & 0xFFFFFFFFu);
                if (a < n) isBoundary[a] = 1u;
                if (b < n) isBoundary[b] = 1u;
            }
        }
    }

    std::vector<clay::ext::Vec3> next(n);
    for (int iter = 0; iter < iterations; ++iter) {
        for (size_t i = 0; i < n; ++i) {
            if (neighbors[i].empty() || (preserveBoundary && isBoundary[i] != 0u)) {
                next[i] = mesh.positions[i];
                continue;
            }
            clay::ext::Vec3 sum = clay::ext::Vec3::Zero();
            for (uint32_t nb : neighbors[i])
                sum += mesh.positions[nb];
            const clay::ext::Vec3 avg = sum / static_cast<float>(neighbors[i].size());
            next[i] = clay::ext::Lerp(mesh.positions[i], avg, factor);
        }
        mesh.positions.swap(next);
    }
}

class LaplacianSmoothExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        clay::ext::MeshOpSpec<LaplacianSmoothTask> spec;
        spec.typeId = "clay.mesh.laplacian_smooth";
        spec.displayName = "Laplacian Smooth";
        spec.category = "Mesh";
        spec.prepare = [this](const clay::ext::MeshOpBuildView& build,
                              LaplacianSmoothTask& task) -> clay::ext::Result<void> {
            const auto params = build.Params();
            task.iterations = std::clamp(
                static_cast<int>(params.Int("iterations", defaultIterations_)), 0, 64);
            task.smoothFactor = std::clamp(
                static_cast<float>(params.Number("smoothFactor", defaultFactor_)), 0.0f, 1.0f);
            task.preserveBoundary = params.Bool("preserveBoundary", defaultPreserveBoundary_);
            return clay::ext::Result<void>::Success();
        };
        spec.execute = [this](const LaplacianSmoothTask& task,
                              const clay::ext::MeshOpTaskIo& io) -> clay::ext::Result<void> {
            auto meshRes = io.ReadInput();
            if (!meshRes) {
                return clay::ext::Result<void>::Fail(
                    meshRes.Status(),
                    meshRes.Message().empty() ? "Could not read input mesh." : meshRes.Message());
            }
            LaplacianSmooth(*meshRes, task.iterations, task.smoothFactor, task.preserveBoundary);
            evaluationsCount_.fetch_add(1u, std::memory_order_relaxed);
            return io.SetOutput(*meshRes);
        };
        if (auto res = meshOps_.Register(host, std::move(spec)); !res) {
            error = res.Message();
            return false;
        }

        host.LogInfo("Loaded clay.mesh.laplacian_smooth.");
        return true;
    }

    void Shutdown() override { meshOps_.Clear(); }

    bool SerializeHotState(std::vector<uint8_t>& outBytes) override {
        const clay::ext::Json state = clay::ext::Json::Object({
            {"reloadCount", static_cast<int64_t>(reloadCount_ + 1u)},
            {"evaluationsCount", static_cast<int64_t>(evaluationsCount_.load(std::memory_order_relaxed))},
            {"defaultIterations", defaultIterations_},
            {"defaultFactor", static_cast<double>(defaultFactor_)},
            {"defaultPreserveBoundary", defaultPreserveBoundary_},
        });
        const std::string text = state.Dump();
        outBytes.assign(text.begin(), text.end());
        return true;
    }

    bool DeserializeHotState(std::span<const uint8_t> bytes) override {
        if (bytes.empty())
            return true;
        clay::ext::Json parsed;
        if (!clay::ext::Json::Parse(
                std::string_view(reinterpret_cast<const char*>(bytes.data()), bytes.size()),
                parsed) ||
            !parsed.IsObject()) {
            return true;
        }
        reloadCount_ = static_cast<uint64_t>(std::max<int64_t>(0, parsed.Int("reloadCount", 0)));
        evaluationsCount_.store(
            static_cast<uint64_t>(std::max<int64_t>(0, parsed.Int("evaluationsCount", 0))),
            std::memory_order_relaxed);
        defaultIterations_ = std::clamp(static_cast<int>(parsed.Int("defaultIterations", 2)), 0, 64);
        defaultFactor_ = std::clamp(static_cast<float>(parsed.Double("defaultFactor", 0.5)), 0.0f, 1.0f);
        defaultPreserveBoundary_ = parsed.Bool("defaultPreserveBoundary", true);
        return true;
    }

private:
    clay::ext::MeshOpRegistry meshOps_;
    uint64_t reloadCount_ = 0u;
    std::atomic<uint64_t> evaluationsCount_{0u};
    int defaultIterations_ = 2;
    float defaultFactor_ = 0.5f;
    bool defaultPreserveBoundary_ = true;
};

} // namespace

CLAY_REGISTER_EXTENSION(LaplacianSmoothExtension)
