/**
 * @file LaplacianSmooth.cpp
 * @brief Canonical procedural mesh modifier (clay.mesh.laplacian_smooth).
 *
 * Demonstrates clean-room clay.mesh_op.v1: iterative umbrella Laplacian
 * smoothing with optional open-boundary preservation, compiled strictly
 * against sdk/include/clay_ext/.
 *
 * Licensed under the MIT License.
 */
#include <clay_ext/extension.hpp>
#include <clay_ext/math.hpp>
#include <clay_ext/mesh_op.hpp>

#include <algorithm>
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

void LaplacianSmooth(clay::ext::MeshBuffer& mesh,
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

    std::vector<ClayVec3> next(n);
    for (int iter = 0; iter < iterations; ++iter) {
        for (size_t i = 0; i < n; ++i) {
            if (neighbors[i].empty() || (preserveBoundary && isBoundary[i] != 0u)) {
                next[i] = mesh.positions[i];
                continue;
            }
            ClayVec3 sum{0.0f, 0.0f, 0.0f};
            for (uint32_t nb : neighbors[i])
                sum = clay::ext::math::Add(sum, mesh.positions[nb]);
            const ClayVec3 avg =
                clay::ext::math::Mul(sum, 1.0f / static_cast<float>(neighbors[i].size()));
            next[i] = clay::ext::math::Lerp(mesh.positions[i], avg, factor);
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
        spec.prepare = [](const clay::ext::MeshOpBuildView& build,
                          LaplacianSmoothTask& task,
                          std::string&) {
            const auto params = build.Params();
            task.iterations = std::clamp(static_cast<int>(params.Int("iterations", 2)), 0, 64);
            task.smoothFactor = std::clamp(static_cast<float>(params.Number("smoothFactor", 0.5)), 0.0f, 1.0f);
            task.preserveBoundary = params.Bool("preserveBoundary", true);
            return true;
        };
        spec.execute = [](const LaplacianSmoothTask& task,
                          const clay::ext::MeshOpTaskHandle& io,
                          std::string& err) {
            clay::ext::MeshBuffer mesh;
            if (!io.ReadInput(mesh)) {
                err = "Could not read input mesh.";
                return false;
            }
            LaplacianSmooth(mesh, task.iterations, task.smoothFactor, task.preserveBoundary);
            return io.SetOutput(mesh, err);
        };
        if (!meshOps_.Register(host, std::move(spec), error))
            return false;

        host.LogInfo("Loaded clay.mesh.laplacian_smooth.");
        return true;
    }

    void Shutdown() override { meshOps_.Clear(); }

private:
    clay::ext::MeshOpRegistryHandle meshOps_;
};

} // namespace

CLAY_REGISTER_EXTENSION(LaplacianSmoothExtension)
