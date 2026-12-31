#include "MeshOperatorsExtension.h"
#include "MeshOperatorSupport.h"

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace clay::mesh_operators {
namespace {

constexpr const char* kSchemaId = "ClayRemeshAPI";
constexpr const char* kTypeId = "clay.remesh";
constexpr const char* kDisplayName = "Remesh";
constexpr const char* kEnabledProperty = "clay:remesh:__INSTANCE_NAME__:enabled";

constexpr float kMinimumTargetEdgeLength = 0.001f;
constexpr double kEquilateralTriangleAreaFactor = 0.4330127018922193;
constexpr uint64_t kRejectEstimatedTriangles = 2'000'000ULL;
constexpr uint64_t kRejectTrianglePasses = 12'000'000ULL;

struct RemeshTask {
    float targetEdgeLength = kMinimumTargetEdgeLength;
    int32_t iterations = 5;
    bool useProjection = true;
};

struct RemeshCostEstimate {
    bool valid = false;
    double surfaceArea = 0.0;
    float effectiveTargetEdgeLength = 0.0f;
    uint64_t estimatedTriangles = 0u;
    uint64_t trianglePasses = 0u;
    float minSafeTargetEdgeLength = 0.0f;
};

double ComputeSurfaceArea(const clay::ext::MeshOpBuffer& mesh) noexcept {
    double area = 0.0;
    size_t cursor = 0u;
    for (uint32_t count : mesh.faceVertexCounts) {
        if (cursor + count > mesh.faceVertexIndices.size())
            break;
        if (count >= 3u) {
            const clay::ext::Vec3 a = PositionAt(mesh.positions, mesh.faceVertexIndices[cursor]);
            for (uint32_t i = 1u; i + 1u < count; ++i) {
                const clay::ext::Vec3 b = PositionAt(mesh.positions, mesh.faceVertexIndices[cursor + i]);
                const clay::ext::Vec3 c = PositionAt(mesh.positions, mesh.faceVertexIndices[cursor + i + 1u]);
                area += 0.5 * static_cast<double>(clay::ext::Cross(b - a, c - a).Length());
            }
        }
        cursor += count;
    }
    return area;
}

float MinTargetEdgeLengthForBudget(double surfaceArea, int32_t iterations) noexcept {
    if (!std::isfinite(surfaceArea) || surfaceArea <= 0.0)
        return 0.0f;
    const double byTriangleCount = std::sqrt(
        surfaceArea /
        (kEquilateralTriangleAreaFactor * static_cast<double>(kRejectEstimatedTriangles)));
    const double byTrianglePasses = std::sqrt(
        (surfaceArea * static_cast<double>(std::max<int32_t>(1, iterations))) /
        (kEquilateralTriangleAreaFactor * static_cast<double>(kRejectTrianglePasses)));
    return static_cast<float>(std::max(byTriangleCount, byTrianglePasses));
}

RemeshCostEstimate EstimateRemeshCost(const clay::ext::MeshOpBuffer& mesh,
                                      float targetEdgeLength,
                                      int32_t iterations) noexcept {
    RemeshCostEstimate estimate;
    estimate.surfaceArea = ComputeSurfaceArea(mesh);
    if (!std::isfinite(estimate.surfaceArea) || estimate.surfaceArea <= 0.0)
        return estimate;
    estimate.effectiveTargetEdgeLength = targetEdgeLength;
    if (!std::isfinite(estimate.effectiveTargetEdgeLength) ||
        estimate.effectiveTargetEdgeLength <= 0.0f) {
        return estimate;
    }
    const double triangleArea = kEquilateralTriangleAreaFactor *
        static_cast<double>(estimate.effectiveTargetEdgeLength) *
        static_cast<double>(estimate.effectiveTargetEdgeLength);
    const double triangleCount = std::ceil(estimate.surfaceArea / triangleArea);
    estimate.estimatedTriangles =
        (!std::isfinite(triangleCount) ||
         triangleCount > static_cast<double>(std::numeric_limits<uint64_t>::max()))
            ? std::numeric_limits<uint64_t>::max()
            : static_cast<uint64_t>(std::max(1.0, triangleCount));
    const uint64_t passes = static_cast<uint64_t>(std::max<int32_t>(1, iterations));
    estimate.trianglePasses = (estimate.estimatedTriangles >
                               std::numeric_limits<uint64_t>::max() / passes)
        ? std::numeric_limits<uint64_t>::max()
        : (estimate.estimatedTriangles * passes);
    estimate.minSafeTargetEdgeLength =
        MinTargetEdgeLengthForBudget(estimate.surfaceArea, iterations);
    estimate.valid = true;
    return estimate;
}

bool IsRejectedRemeshCost(const RemeshCostEstimate& estimate) noexcept {
    return estimate.valid &&
           (estimate.estimatedTriangles > kRejectEstimatedTriangles ||
            estimate.trianglePasses > kRejectTrianglePasses);
}

float ComputeAverageEdgeLength(const clay::ext::MeshIndexedSnapshot& snapshot) noexcept {
    std::set<std::pair<uint32_t, uint32_t>> edges;
    double totalLength = 0.0;
    size_t cursor = 0u;
    for (uint32_t count : snapshot.faceVertexCounts) {
        if (cursor + count > snapshot.faceVertexIndices.size())
            break;
        if (count >= 2u) {
            for (uint32_t i = 0u; i < count; ++i) {
                uint32_t a = snapshot.faceVertexIndices[cursor + i];
                uint32_t b = snapshot.faceVertexIndices[cursor + ((i + 1u) % count)];
                if (a >= snapshot.positions.size() || b >= snapshot.positions.size() || a == b)
                    continue;
                if (a > b)
                    std::swap(a, b);
                if (!edges.emplace(a, b).second)
                    continue;
                const clay::ext::Vec3& pa = snapshot.positions[a];
                const clay::ext::Vec3& pb = snapshot.positions[b];
                const double dx = static_cast<double>(pa.x) - static_cast<double>(pb.x);
                const double dy = static_cast<double>(pa.y) - static_cast<double>(pb.y);
                const double dz = static_cast<double>(pa.z) - static_cast<double>(pb.z);
                totalLength += std::sqrt(dx * dx + dy * dy + dz * dz);
            }
        }
        cursor += count;
    }
    if (edges.empty())
        return kMinimumTargetEdgeLength;
    const double avg = totalLength / static_cast<double>(edges.size());
    return std::isfinite(avg)
        ? std::max(kMinimumTargetEdgeLength, static_cast<float>(avg))
        : kMinimumTargetEdgeLength;
}

ClayBool CLAY_EXT_CALL CheckIoCancelled(void* userData) {
    const auto* io = static_cast<const clay::ext::MeshOpTaskIo*>(userData);
    return (io && io->IsCancelled()) ? CLAY_TRUE : CLAY_FALSE;
}

} // namespace

bool RegisterRemeshOperator(const clay::ext::HostContext& host,
                            const clay::ext::MeshEdit& meshEdit,
                            const clay::ext::MeshKernels& kernels,
                            clay::ext::SchemaRegistry& schemas,
                            clay::ext::MeshOpRegistry& meshOps,
                            std::string& error) {
    {
        clay::ext::SchemaPropertySpec edgeLength;
        edgeLength.schemaIdentifier = kSchemaId;
        edgeLength.propertyId = "clay:remesh:__INSTANCE_NAME__:targetEdgeLength";
        edgeLength.minValue = 0.001;
        edgeLength.valueRole = CLAY_VALUE_ROLE_DISTANCE;
        edgeLength.keyable = true;
        edgeLength.displayOrder = 0;
        if (auto res = schemas.RegisterProperty(host, edgeLength); !res) {
            error = res.Message();
            return false;
        }
    }
    {
        clay::ext::SchemaPropertySpec iterations;
        iterations.schemaIdentifier = kSchemaId;
        iterations.propertyId = "clay:remesh:__INSTANCE_NAME__:iterations";
        iterations.stepped = true;
        iterations.minValue = 1.0;
        iterations.maxValue = 20.0;
        iterations.keyable = true;
        iterations.displayOrder = 1;
        if (auto res = schemas.RegisterProperty(host, iterations); !res) {
            error = res.Message();
            return false;
        }
    }
    {
        clay::ext::SchemaPropertySpec useProjection;
        useProjection.schemaIdentifier = kSchemaId;
        useProjection.propertyId = "clay:remesh:__INSTANCE_NAME__:useProjection";
        useProjection.keyable = true;
        useProjection.displayOrder = 2;
        if (auto res = schemas.RegisterProperty(host, useProjection); !res) {
            error = res.Message();
            return false;
        }
    }

    clay::ext::MeshOpSpec<RemeshTask> spec;
    spec.typeId = kTypeId;
    spec.schemaIdentifier = kSchemaId;
    spec.displayName = kDisplayName;
    spec.category = "Mesh";
    spec.enabledProperty = kEnabledProperty;
    spec.onApply = [host, meshEdit](ClayCommandContext* ctx,
                                    std::string_view hostPathView,
                                    std::string_view instanceNameView) -> clay::ext::Result<void> {
        const std::string hostPath(hostPathView);
        auto snapRes = meshEdit.ReadMeshTopology(hostPath.c_str(), true, ctx);
        if (!snapRes)
            snapRes = meshEdit.ReadMeshTopology(hostPath.c_str(), false, ctx);
        if (!snapRes) {
            return clay::ext::Result<void>::Fail(
                CLAY_ERR_INVALID_ARGUMENT, "Remesh requires source mesh geometry.");
        }
        const float target = ComputeAverageEdgeLength(*snapRes);
        const clay::ext::Scene scene(host);
        if (!scene.Available()) {
            return clay::ext::Result<void>::Fail(
                CLAY_ERR_UNSUPPORTED, "clay.scene unavailable.");
        }
        const std::string attr =
            std::string("clay:remesh:") + std::string(instanceNameView) + ":targetEdgeLength";
        return scene.WriteAttribute(
            ctx, hostPath.c_str(), attr.c_str(),
            clay::ext::VariantValue::Float(target), nullptr, std::nullopt);
    };
    spec.prepare = [](const clay::ext::MeshOpBuildView& buildCtx,
                      RemeshTask& task) -> clay::ext::Result<void> {
        const auto params = buildCtx.Params();
        task.targetEdgeLength = static_cast<float>(
            params.Number("targetEdgeLength", kMinimumTargetEdgeLength));
        task.iterations = static_cast<int32_t>(std::clamp<int64_t>(
            params.Int("iterations", 5), 1, 20));
        task.useProjection = params.Bool("useProjection", true);
        return clay::ext::Result<void>::Success();
    };
    spec.execute = [kernels](const RemeshTask& task,
                             const clay::ext::MeshOpTaskIo& io) -> clay::ext::Result<void> {
        auto inputRes = io.ReadInput();
        if (!inputRes || inputRes->Empty()) {
            return clay::ext::Result<void>::Fail(
                CLAY_ERR_INVALID_ARGUMENT, "Input mesh has no valid faces.");
        }
        const clay::ext::MeshOpBuffer& input = *inputRes;

        // Bound both invalid authored values and valid but prohibitively
        // small lengths before handing the mesh to isotropic remeshing.
        const RemeshCostEstimate minimumCost = EstimateRemeshCost(
            input, kMinimumTargetEdgeLength, task.iterations);
        const float safeMinimum = std::max(
            kMinimumTargetEdgeLength,
            minimumCost.minSafeTargetEdgeLength * 1.001f);
        const float effectiveTargetEdgeLength = std::isfinite(task.targetEdgeLength)
            ? std::max(safeMinimum, task.targetEdgeLength)
            : safeMinimum;

        const RemeshCostEstimate estimate = EstimateRemeshCost(
            input, effectiveTargetEdgeLength, task.iterations);
        if (IsRejectedRemeshCost(estimate)) {
            char message[320];
            std::snprintf(
                message,
                sizeof(message),
                "Remesh skipped: estimated %llu triangles and %llu triangle-passes. "
                "Use target edge >= %.4f or reduce iterations.",
                static_cast<unsigned long long>(estimate.estimatedTriangles),
                static_cast<unsigned long long>(estimate.trianglePasses),
                estimate.minSafeTargetEdgeLength);
            return clay::ext::Result<void>::Fail(CLAY_ERR_OUT_OF_RANGE, message);
        }

        clay::ext::MeshOpBuffer welded;
        std::string weldErr;
        if (!ExtractWeldedRawMesh(input, welded, weldErr)) {
            return clay::ext::Result<void>::Fail(CLAY_ERR_INVALID_ARGUMENT, std::move(weldErr));
        }

        std::vector<ClayVec3> rawPositions;
        const ClayMeshKernelTopologyInput topoInput = MakeTopologyInput(welded, rawPositions);

        ClayMeshRemeshParams params{};
        params.struct_size = sizeof(ClayMeshRemeshParams);
        params.target_edge_length = effectiveTargetEdgeLength;
        params.iterations = task.iterations;
        params.use_projection = task.useProjection ? CLAY_TRUE : CLAY_FALSE;

        auto remeshedRes = kernels.RemeshTopology(
            topoInput, params, &CheckIoCancelled, const_cast<clay::ext::MeshOpTaskIo*>(&io));
        if (!remeshedRes) {
            return clay::ext::Result<void>::Fail(
                remeshedRes.Status(),
                remeshedRes.Message().empty() ? "PMP remeshing failed." : remeshedRes.Message());
        }

        clay::ext::MeshOpCorrespondenceMesh corr;
        corr.positions = std::move(remeshedRes->positions);
        corr.faceVertexCounts = std::move(remeshedRes->faceVertexCounts);
        corr.faceVertexIndices = std::move(remeshedRes->faceVertexIndices);
        corr.resetAttributes = true;
        corr.updateNormals = true;
        corr.recalculateSmoothNormals = false;
        return io.SetOutputWithCorrespondence(corr);
    };

    if (auto res = meshOps.Register(host, std::move(spec)); !res) {
        error = res.Message();
        return false;
    }
    return true;
}

} // namespace clay::mesh_operators
