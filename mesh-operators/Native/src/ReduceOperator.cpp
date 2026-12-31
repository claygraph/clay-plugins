#include "MeshOperatorsExtension.h"
#include "MeshOperatorSupport.h"

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace clay::mesh_operators {
namespace {

constexpr const char* kSchemaId = "ClayReduceAPI";
constexpr const char* kTypeId = "clay.reduce";
constexpr const char* kDisplayName = "Reduce";
constexpr const char* kEnabledProperty = "clay:reduce:__INSTANCE_NAME__:enabled";

struct ReduceTask {
    float reductionPercent = 0.5f;
    float normalDeviation = 0.0f;
    bool preserveBoundaryEdges = false;
    int32_t activeUvSetIndex = 0;
};

} // namespace

bool RegisterReduceOperator(const clay::ext::HostContext& host,
                            const clay::ext::MeshKernels& kernels,
                            clay::ext::SchemaRegistry& schemas,
                            clay::ext::MeshOpRegistry& meshOps,
                            std::string& error) {
    {
        clay::ext::SchemaPropertySpec reduction;
        reduction.schemaIdentifier = kSchemaId;
        reduction.propertyId = "clay:reduce:__INSTANCE_NAME__:reductionPercent";
        reduction.minValue = 0.0;
        reduction.maxValue = 0.99;
        reduction.keyable = true;
        reduction.displayOrder = 0;
        if (auto res = schemas.RegisterProperty(host, reduction); !res) {
            error = res.Message();
            return false;
        }
    }
    {
        clay::ext::SchemaPropertySpec normalDev;
        normalDev.schemaIdentifier = kSchemaId;
        normalDev.propertyId = "clay:reduce:__INSTANCE_NAME__:normalDeviation";
        normalDev.minValue = 0.0;
        normalDev.maxValue = 180.0;
        normalDev.valueRole = CLAY_VALUE_ROLE_ANGLE;
        normalDev.keyable = true;
        normalDev.displayOrder = 1;
        if (auto res = schemas.RegisterProperty(host, normalDev); !res) {
            error = res.Message();
            return false;
        }
    }
    {
        clay::ext::SchemaPropertySpec preserveBoundary;
        preserveBoundary.schemaIdentifier = kSchemaId;
        preserveBoundary.propertyId = "clay:reduce:__INSTANCE_NAME__:preserveBoundaryEdges";
        preserveBoundary.keyable = true;
        preserveBoundary.displayOrder = 2;
        if (auto res = schemas.RegisterProperty(host, preserveBoundary); !res) {
            error = res.Message();
            return false;
        }
    }

    clay::ext::MeshOpSpec<ReduceTask> spec;
    spec.typeId = kTypeId;
    spec.schemaIdentifier = kSchemaId;
    spec.displayName = kDisplayName;
    spec.category = "Mesh";
    spec.enabledProperty = kEnabledProperty;
    spec.prepare = [](const clay::ext::MeshOpBuildView& buildCtx,
                      ReduceTask& task) -> clay::ext::Result<void> {
        const auto params = buildCtx.Params();
        const float rawReduction = static_cast<float>(params.Number("reductionPercent", 0.5));
        const float rawNormalDev = static_cast<float>(params.Number("normalDeviation", 0.0));
        task.reductionPercent = std::isfinite(rawReduction)
            ? std::clamp(rawReduction, 0.0f, 0.99f)
            : 0.5f;
        task.normalDeviation = std::isfinite(rawNormalDev)
            ? std::clamp(rawNormalDev, 0.0f, 180.0f)
            : 0.0f;
        task.preserveBoundaryEdges = params.Bool("preserveBoundaryEdges", false);
        task.activeUvSetIndex = buildCtx.HostActiveUvSetIndex();
        return clay::ext::Result<void>::Success();
    };
    spec.execute = [kernels](const ReduceTask& task,
                             const clay::ext::MeshOpTaskIo& io) -> clay::ext::Result<void> {
        auto inputRes = io.ReadInput();
        if (!inputRes || inputRes->Empty()) {
            return clay::ext::Result<void>::Fail(
                CLAY_ERR_INVALID_ARGUMENT, "Reduce input mesh has no valid faces.");
        }
        const clay::ext::MeshOpBuffer& input = *inputRes;

        const size_t vertexCount = input.positions.size();
        const double targetDouble = std::round(
            static_cast<double>(vertexCount) *
            (1.0 - static_cast<double>(task.reductionPercent)));
        const int32_t targetVertexCount = static_cast<int32_t>(std::clamp<double>(
            targetDouble,
            4.0,
            static_cast<double>(std::numeric_limits<int32_t>::max())));

        clay::ext::MeshOpUvSetBuffer activeUv;
        std::vector<ClayVec2> rawUvValues;
        ClayMeshUvSetView uvView{};
        const ClayMeshUvSetView* uvPtr = nullptr;
        if (auto uvRes = io.ReadInputUvSet(task.activeUvSetIndex); uvRes && !uvRes->Empty()) {
            activeUv = std::move(*uvRes);
            rawUvValues.reserve(activeUv.values.size());
            for (const clay::ext::Vec2& uv : activeUv.values)
                rawUvValues.push_back(uv);
            uvView.struct_size = sizeof(ClayMeshUvSetView);
            uvView.name = activeUv.name.c_str();
            uvView.uv_values = rawUvValues.empty() ? nullptr : rawUvValues.data();
            uvView.uv_count = static_cast<uint64_t>(rawUvValues.size());
            uvView.face_vertex_counts =
                activeUv.faceVertexCounts.empty() ? nullptr : activeUv.faceVertexCounts.data();
            uvView.face_count = static_cast<uint64_t>(activeUv.faceVertexCounts.size());
            uvView.loop_uv_indices =
                activeUv.loopIndices.empty() ? nullptr : activeUv.loopIndices.data();
            uvView.loop_count = static_cast<uint64_t>(activeUv.loopIndices.size());
            uvPtr = &uvView;
        }

        std::vector<ClayVec3> rawPositions;
        const ClayMeshKernelTopologyInput topoInput = MakeTopologyInput(input, rawPositions, uvPtr);

        ClayMeshReduceParams params{};
        params.struct_size = sizeof(ClayMeshReduceParams);
        params.target_face_count = 0;
        params.target_vertex_count = targetVertexCount;
        params.normal_deviation = task.normalDeviation;
        params.preserve_boundary_edges = task.preserveBoundaryEdges ? CLAY_TRUE : CLAY_FALSE;

        auto decimatedRes = kernels.ReduceTopology(topoInput, params);
        if (!decimatedRes) {
            return clay::ext::Result<void>::Fail(
                decimatedRes.Status(),
                decimatedRes.Message().empty() ? "PMP decimation failed." : decimatedRes.Message());
        }

        clay::ext::MeshOpCorrespondenceMesh corr;
        BuildCorrespondenceFromTopologyOutput(*decimatedRes, corr);
        corr.resetAttributes = false;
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
