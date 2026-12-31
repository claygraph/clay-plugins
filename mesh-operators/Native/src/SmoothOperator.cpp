#include "MeshOperatorsExtension.h"
#include "MeshOperatorSupport.h"

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace clay::mesh_operators {
namespace {

constexpr const char* kSchemaId = "ClaySmoothAPI";
constexpr const char* kTypeId = "clay.smooth";
constexpr const char* kDisplayName = "Smooth";
constexpr const char* kEnabledProperty = "clay:smooth:__INSTANCE_NAME__:enabled";

constexpr int32_t kMaxSmoothSubdivisionIterations = 6;
constexpr size_t kMaxSmoothSubdivisionFaces = 2'000'000u;

struct SmoothTask {
    int32_t iterations = 1;
};

} // namespace

bool RegisterSmoothOperator(const clay::ext::HostContext& host,
                            const clay::ext::MeshKernels& kernels,
                            clay::ext::SchemaRegistry& schemas,
                            clay::ext::MeshOpRegistry& meshOps,
                            std::string& error) {
    {
        clay::ext::SchemaPropertySpec iterations;
        iterations.schemaIdentifier = kSchemaId;
        iterations.propertyId = "clay:smooth:__INSTANCE_NAME__:iterations";
        iterations.displayName = "Iterations";
        iterations.widgetHint = CLAY_WIDGET_INT_DRAG;
        iterations.keyable = true;
        iterations.stepped = true;
        iterations.minValue = 1.0;
        iterations.maxValue = static_cast<double>(kMaxSmoothSubdivisionIterations);
        iterations.dragSpeed = 0.1;
        iterations.displayOrder = 0;
        if (auto res = schemas.RegisterProperty(host, iterations); !res) {
            error = res.Message();
            return false;
        }
    }

    clay::ext::MeshOpSpec<SmoothTask> spec;
    spec.typeId = kTypeId;
    spec.schemaIdentifier = kSchemaId;
    spec.displayName = kDisplayName;
    spec.category = "Mesh";
    spec.enabledProperty = kEnabledProperty;
    spec.prepare = [](const clay::ext::MeshOpBuildView& buildCtx,
                      SmoothTask& task) -> clay::ext::Result<void> {
        const auto params = buildCtx.Params();
        task.iterations = static_cast<int32_t>(std::clamp<int64_t>(
            params.Int("iterations", 1),
            1,
            kMaxSmoothSubdivisionIterations));
        return clay::ext::Result<void>::Success();
    };
    spec.execute = [kernels](const SmoothTask& task,
                             const clay::ext::MeshOpTaskIo& io) -> clay::ext::Result<void> {
        if (task.iterations < 1 || task.iterations > kMaxSmoothSubdivisionIterations) {
            return clay::ext::Result<void>::Fail(
                CLAY_ERR_OUT_OF_RANGE,
                "Smooth subdivision iterations must be between 1 and 6.");
        }

        for (int32_t iteration = 0; iteration < task.iterations; ++iteration) {
            if (io.IsCancelled()) {
                return clay::ext::Result<void>::Fail(
                    CLAY_ERR_CANCELLED, "Smooth subdivision cancelled.");
            }

            auto currentRes = io.ReadInput();
            if (!currentRes || currentRes->Empty()) {
                return clay::ext::Result<void>::Fail(
                    CLAY_ERR_INVALID_ARGUMENT,
                    "Smooth subdivision input mesh has no valid faces.");
            }
            const clay::ext::MeshOpBuffer& current = *currentRes;

            size_t estimatedFaces = 0u;
            for (uint32_t count : current.faceVertexCounts) {
                if (static_cast<size_t>(count) >
                    std::numeric_limits<size_t>::max() - estimatedFaces) {
                    return clay::ext::Result<void>::Fail(
                        CLAY_ERR_OUT_OF_RANGE,
                        "Smooth subdivision exceeds the output face budget.");
                }
                estimatedFaces += static_cast<size_t>(count);
            }
            if (estimatedFaces > kMaxSmoothSubdivisionFaces) {
                return clay::ext::Result<void>::Fail(
                    CLAY_ERR_OUT_OF_RANGE,
                    "Smooth subdivision exceeds the output face budget.");
            }

            std::vector<ClayVec3> rawPositions;
            const ClayMeshKernelTopologyInput topoInput = MakeTopologyInput(current, rawPositions);

            ClayMeshSubdivideParams params{};
            params.struct_size = sizeof(ClayMeshSubdivideParams);
            params.iterations = 1;
            params.smooth = CLAY_TRUE;

            auto subRes = kernels.SubdivideTopology(topoInput, params);
            if (!subRes || subRes->Empty()) {
                return clay::ext::Result<void>::Fail(
                    subRes ? CLAY_ERR_UNKNOWN : subRes.Status(),
                    subRes.Message().empty() ? "Smooth subdivision kernel failed." : subRes.Message());
            }
            if (subRes->faceVertexCounts.size() > kMaxSmoothSubdivisionFaces ||
                subRes->positions.size() > kMaxSmoothSubdivisionFaces * 2u) {
                return clay::ext::Result<void>::Fail(
                    CLAY_ERR_OUT_OF_RANGE,
                    "Smooth subdivision exceeds the output geometry budget.");
            }

            clay::ext::MeshOpCorrespondenceMesh corr;
            BuildCorrespondenceFromTopologyOutput(*subRes, corr);
            corr.resetAttributes = false;
            corr.updateNormals = true;
            corr.recalculateSmoothNormals = true;
            corr.smoothNormalAngleDegrees = 180.0f;
            if (auto outRes = io.SetOutputWithCorrespondence(corr); !outRes)
                return outRes;
        }
        return clay::ext::Result<void>::Success();
    };

    if (auto res = meshOps.Register(host, std::move(spec)); !res) {
        error = res.Message();
        return false;
    }
    return true;
}

} // namespace clay::mesh_operators
