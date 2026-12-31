#include "MeshOperatorsExtension.h"
#include "MeshOperatorSupport.h"

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace clay::mesh_operators {
namespace {

constexpr const char* kSchemaId = "ClayMirrorAPI";
constexpr const char* kTypeId = "clay.mirror";
constexpr const char* kDisplayName = "Mirror";
constexpr const char* kEnabledProperty = "clay:mirror:__INSTANCE_NAME__:enabled";

struct MirrorTask {
    int32_t axis = 0;
    bool keepPositive = true;
    float mergeThreshold = 0.001f;
};

std::string NormalizeToken(std::string_view value) {
    std::string normalized;
    normalized.reserve(value.size());
    for (char ch : value) {
        if (ch == ' ' || ch == '_' || ch == '-')
            continue;
        normalized.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
    }
    return normalized;
}

int32_t AxisFromToken(std::string_view value) {
    const std::string normalized = NormalizeToken(value);
    if (normalized == "y")
        return 1;
    if (normalized == "z")
        return 2;
    return 0;
}

bool KeepPositiveFromDirectionToken(std::string_view value) {
    const std::string normalized = NormalizeToken(value);
    if (normalized == "neg" || normalized == "negtopos" ||
        normalized == "negativetopositive" || normalized == "to+" || normalized == "+") {
        return false;
    }
    return true;
}

void PopulateMirrorTransforms(const clay::ext::MeshOpBuffer& source,
                              const std::vector<uint8_t>& faceMirrored,
                              int32_t axis,
                              clay::ext::MeshOpCorrespondenceMesh& corr) {
    const clay::ext::Mat4 identity = clay::ext::Mat4::Identity();
    const clay::ext::Mat4 reflection = MakeReflectionMat4(axis);

    const size_t faceCount = corr.faceVertexCounts.size();
    corr.faceTransforms.assign(faceCount, identity);
    const size_t mirroredCount = std::min(faceMirrored.size(), faceCount);
    for (size_t face = 0u; face < mirroredCount; ++face) {
        if (faceMirrored[face] != 0u)
            corr.faceTransforms[face] = reflection;
    }

    const size_t outVertexCount = corr.positions.size();
    const size_t sourceVertexCount = source.positions.size();
    corr.vertexTransforms.assign(outVertexCount, identity);
    if (corr.vertexSourceOffsets.size() == outVertexCount + 1u) {
        for (size_t vertex = 0u; vertex < outVertexCount; ++vertex) {
            const uint32_t begin = corr.vertexSourceOffsets[vertex];
            const uint32_t end = corr.vertexSourceOffsets[vertex + 1u];
            double coordinate = 0.0;
            double weight = 0.0;
            for (uint32_t k = begin; k < end; ++k) {
                const int32_t srcIdx = corr.vertexSources[k].source_index;
                if (srcIdx < 0 || static_cast<size_t>(srcIdx) >= sourceVertexCount)
                    continue;
                const float w = corr.vertexSources[k].weight;
                coordinate += static_cast<double>(
                    AxisCoordinate(source.positions[static_cast<size_t>(srcIdx)], axis) * w);
                weight += static_cast<double>(w);
            }
            // Welded plane vertices retain the original instance. Corner payloads
            // still distinguish the original and reflected face instances.
            if (weight > 0.0 &&
                coordinate * static_cast<double>(AxisCoordinate(corr.positions[vertex], axis)) < 0.0) {
                corr.vertexTransforms[vertex] = reflection;
            }
        }
    }
}

} // namespace

bool RegisterMirrorOperator(const clay::ext::HostContext& host,
                            const clay::ext::MeshKernels& kernels,
                            clay::ext::SchemaRegistry& schemas,
                            clay::ext::MeshOpRegistry& meshOps,
                            std::string& error) {
    {
        clay::ext::SchemaPropertySpec axis;
        axis.schemaIdentifier = kSchemaId;
        axis.propertyId = "clay:mirror:__INSTANCE_NAME__:axis";
        axis.displayName = "Axis";
        axis.widgetHint = CLAY_WIDGET_COMBO;
        axis.keyable = true;
        axis.stepped = true;
        axis.displayOrder = 0;
        if (auto res = schemas.RegisterProperty(host, axis); !res) {
            error = res.Message();
            return false;
        }
    }
    {
        clay::ext::SchemaPropertySpec direction;
        direction.schemaIdentifier = kSchemaId;
        direction.propertyId = "clay:mirror:__INSTANCE_NAME__:direction";
        direction.displayName = "Direction";
        direction.widgetHint = CLAY_WIDGET_COMBO;
        direction.keyable = true;
        direction.stepped = true;
        direction.enumLabels = {"+ to -", "- to +"};
        direction.displayOrder = 1;
        if (auto res = schemas.RegisterProperty(host, direction); !res) {
            error = res.Message();
            return false;
        }
    }
    {
        clay::ext::SchemaPropertySpec threshold;
        threshold.schemaIdentifier = kSchemaId;
        threshold.propertyId = "clay:mirror:__INSTANCE_NAME__:mergeThreshold";
        threshold.displayName = "Merge Threshold";
        threshold.widgetHint = CLAY_WIDGET_FLOAT_DRAG;
        threshold.valueRole = CLAY_VALUE_ROLE_DISTANCE;
        threshold.keyable = true;
        threshold.minValue = 0.000001;
        threshold.maxValue = 0.1;
        threshold.dragSpeed = 0.0001;
        threshold.displayOrder = 2;
        if (auto res = schemas.RegisterProperty(host, threshold); !res) {
            error = res.Message();
            return false;
        }
    }

    clay::ext::MeshOpSpec<MirrorTask> spec;
    spec.typeId = kTypeId;
    spec.schemaIdentifier = kSchemaId;
    spec.displayName = kDisplayName;
    spec.category = "Mesh";
    spec.enabledProperty = kEnabledProperty;
    spec.prepare = [](const clay::ext::MeshOpBuildView& buildCtx,
                      MirrorTask& task) -> clay::ext::Result<void> {
        const auto params = buildCtx.Params();
        task.axis = AxisFromToken(params.String("axis", "X"));
        task.keepPositive = KeepPositiveFromDirectionToken(params.String("direction", "PosToNeg"));
        const float rawThreshold = static_cast<float>(params.Number("mergeThreshold", 0.001));
        task.mergeThreshold = std::isfinite(rawThreshold)
            ? std::max(1.0e-6f, rawThreshold)
            : 0.001f;
        return clay::ext::Result<void>::Success();
    };
    spec.execute = [kernels](const MirrorTask& task,
                             const clay::ext::MeshOpTaskIo& io) -> clay::ext::Result<void> {
        auto inputRes = io.ReadInput();
        if (!inputRes || inputRes->Empty()) {
            return clay::ext::Result<void>::Fail(
                CLAY_ERR_INVALID_ARGUMENT, "Mirror input mesh has no valid faces.");
        }
        const clay::ext::MeshOpBuffer& input = *inputRes;

        std::vector<ClayVec3> rawPositions;
        const ClayMeshKernelTopologyInput topoInput = MakeTopologyInput(input, rawPositions);

        ClayMeshMirrorParams params{};
        params.struct_size = sizeof(ClayMeshMirrorParams);
        params.axis = task.axis;
        params.positive_to_negative = task.keepPositive ? CLAY_TRUE : CLAY_FALSE;
        params.world_space = CLAY_FALSE;
        params.merge_threshold = task.mergeThreshold;

        auto mirrorRes = kernels.MirrorTopology(topoInput, params);
        if (!mirrorRes) {
            return clay::ext::Result<void>::Fail(
                mirrorRes.Status(),
                mirrorRes.Message().empty() ? "Mirror kernel failed." : mirrorRes.Message());
        }
        if (mirrorRes->Empty()) {
            return clay::ext::Result<void>::Fail(CLAY_ERR_UNKNOWN, "Mirror result is empty.");
        }

        clay::ext::MeshOpCorrespondenceMesh corr;
        const std::vector<uint8_t> faceMirrored = mirrorRes->faceMirrored;
        BuildCorrespondenceFromTopologyOutput(*mirrorRes, corr);
        PopulateMirrorTransforms(input, faceMirrored, task.axis, corr);
        return io.SetOutputWithCorrespondence(corr);
    };

    if (auto res = meshOps.Register(host, std::move(spec)); !res) {
        error = res.Message();
        return false;
    }
    return true;
}

} // namespace clay::mesh_operators
