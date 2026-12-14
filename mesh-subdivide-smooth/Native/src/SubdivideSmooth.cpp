/**
 * @file SubdivideSmooth.cpp
 * @brief Official MIT procedural mesh operator (clay.mesh.subdivide_smooth).
 *
 * Demonstrates clean-room clay.mesh_op.v1: midpoint quad subdivision +
 * iterative Laplacian smoothing compiled strictly against sdk/include/clay_ext/.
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

struct SubdivideSmoothTask {
    int subdivideLevels = 1;
    int smoothIterations = 2;
    float smoothFactor = 0.5f;
};

uint64_t EdgeKey(uint32_t a, uint32_t b) noexcept {
    const uint32_t lo = std::min(a, b);
    const uint32_t hi = std::max(a, b);
    return (static_cast<uint64_t>(lo) << 32u) | static_cast<uint64_t>(hi);
}

void SubdivideOnce(clay::ext::MeshBuffer& mesh) {
    if (mesh.Empty())
        return;

    clay::ext::MeshBuffer out;
    out.positions = mesh.positions;
    std::unordered_map<uint64_t, uint32_t> edgeMidpoint;
    edgeMidpoint.reserve(mesh.faceVertexIndices.size());

    auto getMidpoint = [&](uint32_t a, uint32_t b) -> uint32_t {
        const uint64_t key = EdgeKey(a, b);
        const auto it = edgeMidpoint.find(key);
        if (it != edgeMidpoint.end())
            return it->second;
        const ClayVec3 mid = clay::ext::math::Lerp(mesh.positions[a], mesh.positions[b], 0.5f);
        const uint32_t idx = static_cast<uint32_t>(out.positions.size());
        out.positions.push_back(mid);
        edgeMidpoint.emplace(key, idx);
        return idx;
    };

    size_t cursor = 0;
    for (uint32_t count : mesh.faceVertexCounts) {
        if (count < 3) {
            cursor += count;
            continue;
        }
        ClayVec3 centroid{0.0f, 0.0f, 0.0f};
        for (uint32_t k = 0; k < count; ++k)
            centroid = clay::ext::math::Add(centroid, mesh.positions[mesh.faceVertexIndices[cursor + k]]);
        centroid = clay::ext::math::Mul(centroid, 1.0f / static_cast<float>(count));
        const uint32_t faceCenter = static_cast<uint32_t>(out.positions.size());
        out.positions.push_back(centroid);

        std::vector<uint32_t> edgeMids(count);
        for (uint32_t k = 0; k < count; ++k) {
            const uint32_t a = mesh.faceVertexIndices[cursor + k];
            const uint32_t b = mesh.faceVertexIndices[cursor + ((k + 1u) % count)];
            edgeMids[k] = getMidpoint(a, b);
        }

        for (uint32_t k = 0; k < count; ++k) {
            const uint32_t corner = mesh.faceVertexIndices[cursor + k];
            const uint32_t prevMid = edgeMids[(k + count - 1u) % count];
            const uint32_t nextMid = edgeMids[k];
            out.faceVertexCounts.push_back(4u);
            out.faceVertexIndices.push_back(corner);
            out.faceVertexIndices.push_back(nextMid);
            out.faceVertexIndices.push_back(faceCenter);
            out.faceVertexIndices.push_back(prevMid);
        }
        cursor += count;
    }

    mesh = std::move(out);
}

void LaplacianSmooth(clay::ext::MeshBuffer& mesh, int iterations, float factor) {
    if (mesh.Empty() || iterations <= 0 || factor <= 0.0f)
        return;
    const size_t n = mesh.positions.size();
    std::vector<std::vector<uint32_t>> neighbors(n);
    size_t cursor = 0;
    for (uint32_t count : mesh.faceVertexCounts) {
        for (uint32_t k = 0; k < count; ++k) {
            const uint32_t a = mesh.faceVertexIndices[cursor + k];
            const uint32_t b = mesh.faceVertexIndices[cursor + ((k + 1u) % count)];
            if (a < n && b < n) {
                neighbors[a].push_back(b);
                neighbors[b].push_back(a);
            }
        }
        cursor += count;
    }

    std::vector<ClayVec3> next(n);
    for (int iter = 0; iter < iterations; ++iter) {
        for (size_t i = 0; i < n; ++i) {
            if (neighbors[i].empty()) {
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

class SubdivideSmoothExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        clay::ext::MeshOpSpec<SubdivideSmoothTask> spec;
        spec.typeId = "clay.mesh.subdivide_smooth";
        spec.displayName = "Subdivide & Smooth";
        spec.category = "Mesh";
        spec.prepare = [](const clay::ext::MeshOpBuildView& build,
                          SubdivideSmoothTask& task,
                          std::string&) {
            const auto params = build.Params();
            task.subdivideLevels = std::clamp(static_cast<int>(params.Int("subdivideLevels", 1)), 0, 3);
            task.smoothIterations = std::clamp(static_cast<int>(params.Int("smoothIterations", 2)), 0, 64);
            task.smoothFactor = std::clamp(static_cast<float>(params.Number("smoothFactor", 0.5)), 0.0f, 1.0f);
            return true;
        };
        spec.execute = [](const SubdivideSmoothTask& task,
                          const clay::ext::MeshOpTaskHandle& io,
                          std::string& err) {
            clay::ext::MeshBuffer mesh;
            if (!io.ReadInput(mesh)) {
                err = "Could not read input mesh.";
                return false;
            }
            for (int level = 0; level < task.subdivideLevels; ++level)
                SubdivideOnce(mesh);
            LaplacianSmooth(mesh, task.smoothIterations, task.smoothFactor);
            return io.SetOutput(mesh, err);
        };
        if (!meshOps_.Register(host, std::move(spec), error))
            return false;

        host.LogInfo("Loaded official MIT clay.mesh.subdivide_smooth.");
        return true;
    }

    void Shutdown() override { meshOps_.Clear(); }

private:
    clay::ext::MeshOpRegistryHandle meshOps_;
};

} // namespace

CLAY_REGISTER_EXTENSION(SubdivideSmoothExtension)
