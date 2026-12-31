#include "MeshOperatorsExtension.h"
#include "MeshOperatorSupport.h"

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace clay::mesh_operators {
namespace {

constexpr const char* kSchemaId = "ClayRetopoAPI";
constexpr const char* kTypeId = "clay.retopo";
constexpr const char* kDisplayName = "Retopo";
constexpr const char* kEnabledProperty = "clay:retopo:__INSTANCE_NAME__:enabled";

struct RetopoTask {
    int32_t targetFaceCount = 1;
    float creaseAngle = 30.0f;
    int32_t smoothIterations = 2;
    bool alignToBoundaries = true;
    bool pureQuad = true;
};

} // namespace

bool RegisterRetopoOperator(const clay::ext::HostContext& host,
                            const clay::ext::MeshEdit& meshEdit,
                            const clay::ext::MeshKernels& kernels,
                            clay::ext::SchemaRegistry& schemas,
                            clay::ext::MeshOpRegistry& meshOps,
                            std::string& error) {
    {
        clay::ext::SchemaPropertySpec targetFaces;
        targetFaces.schemaIdentifier = kSchemaId;
        targetFaces.propertyId = "clay:retopo:__INSTANCE_NAME__:targetFaceCount";
        targetFaces.stepped = true;
        targetFaces.minValue = 1.0;
        targetFaces.maxValue = 2147483647.0;
        targetFaces.keyable = true;
        targetFaces.displayOrder = 0;
        if (auto res = schemas.RegisterProperty(host, targetFaces); !res) {
            error = res.Message();
            return false;
        }
    }
    {
        clay::ext::SchemaPropertySpec creaseAngle;
        creaseAngle.schemaIdentifier = kSchemaId;
        creaseAngle.propertyId = "clay:retopo:__INSTANCE_NAME__:creaseAngle";
        creaseAngle.minValue = -1.0;
        creaseAngle.maxValue = 180.0;
        creaseAngle.valueRole = CLAY_VALUE_ROLE_ANGLE;
        creaseAngle.keyable = true;
        creaseAngle.displayOrder = 1;
        if (auto res = schemas.RegisterProperty(host, creaseAngle); !res) {
            error = res.Message();
            return false;
        }
    }
    {
        clay::ext::SchemaPropertySpec smoothIterations;
        smoothIterations.schemaIdentifier = kSchemaId;
        smoothIterations.propertyId = "clay:retopo:__INSTANCE_NAME__:smoothIterations";
        smoothIterations.stepped = true;
        smoothIterations.minValue = 0.0;
        smoothIterations.maxValue = 20.0;
        smoothIterations.keyable = true;
        smoothIterations.displayOrder = 2;
        if (auto res = schemas.RegisterProperty(host, smoothIterations); !res) {
            error = res.Message();
            return false;
        }
    }
    {
        clay::ext::SchemaPropertySpec alignBoundaries;
        alignBoundaries.schemaIdentifier = kSchemaId;
        alignBoundaries.propertyId = "clay:retopo:__INSTANCE_NAME__:alignToBoundaries";
        alignBoundaries.keyable = true;
        alignBoundaries.displayOrder = 3;
        if (auto res = schemas.RegisterProperty(host, alignBoundaries); !res) {
            error = res.Message();
            return false;
        }
    }
    {
        clay::ext::SchemaPropertySpec pureQuad;
        pureQuad.schemaIdentifier = kSchemaId;
        pureQuad.propertyId = "clay:retopo:__INSTANCE_NAME__:pureQuad";
        pureQuad.keyable = true;
        pureQuad.displayOrder = 4;
        if (auto res = schemas.RegisterProperty(host, pureQuad); !res) {
            error = res.Message();
            return false;
        }
    }

    clay::ext::MeshOpSpec<RetopoTask> spec;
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
                CLAY_ERR_INVALID_ARGUMENT, "Retopo requires source mesh geometry.");
        }
        const int32_t target = static_cast<int32_t>(std::clamp<size_t>(
            snapRes->faceVertexCounts.size() / 2u,
            1u,
            static_cast<size_t>(std::numeric_limits<int32_t>::max())));
        const clay::ext::Scene scene(host);
        if (!scene.Available()) {
            return clay::ext::Result<void>::Fail(
                CLAY_ERR_UNSUPPORTED, "clay.scene unavailable.");
        }
        const std::string attr =
            std::string("clay:retopo:") + std::string(instanceNameView) + ":targetFaceCount";
        return scene.WriteAttribute(
            ctx, hostPath.c_str(), attr.c_str(),
            clay::ext::VariantValue::Int32(target), nullptr, std::nullopt);
    };
    spec.prepare = [](const clay::ext::MeshOpBuildView& buildCtx,
                      RetopoTask& task) -> clay::ext::Result<void> {
        const auto params = buildCtx.Params();
        const float rawCrease = static_cast<float>(params.Number("creaseAngle", 30.0));
        task.targetFaceCount = static_cast<int32_t>(std::clamp<int64_t>(
            params.Int("targetFaceCount", 1),
            1,
            std::numeric_limits<int32_t>::max()));
        task.creaseAngle = std::isfinite(rawCrease)
            ? std::clamp(rawCrease, -1.0f, 180.0f)
            : 30.0f;
        task.smoothIterations = static_cast<int32_t>(std::clamp<int64_t>(
            params.Int("smoothIterations", 2), 0, 20));
        task.alignToBoundaries = params.Bool("alignToBoundaries", true);
        task.pureQuad = params.Bool("pureQuad", true);
        return clay::ext::Result<void>::Success();
    };
    spec.execute = [kernels](const RetopoTask& task,
                             const clay::ext::MeshOpTaskIo& io) -> clay::ext::Result<void> {
        auto inputRes = io.ReadInput();
        if (!inputRes || inputRes->Empty()) {
            return clay::ext::Result<void>::Fail(
                CLAY_ERR_INVALID_ARGUMENT, "Input mesh has no valid faces.");
        }

        clay::ext::MeshOpBuffer welded;
        std::string weldErr;
        if (!ExtractWeldedRawMesh(*inputRes, welded, weldErr)) {
            return clay::ext::Result<void>::Fail(CLAY_ERR_INVALID_ARGUMENT, std::move(weldErr));
        }

        std::vector<ClayVec3> rawPositions;
        const ClayMeshKernelTopologyInput topoInput = MakeTopologyInput(welded, rawPositions);

        ClayMeshRetopologizeParams params{};
        params.struct_size = sizeof(ClayMeshRetopologizeParams);
        params.target_face_count = task.targetFaceCount;
        params.crease_angle = task.creaseAngle;
        params.smooth_iterations = task.smoothIterations;
        params.align_to_boundaries = task.alignToBoundaries ? CLAY_TRUE : CLAY_FALSE;
        params.pure_quad = task.pureQuad ? CLAY_TRUE : CLAY_FALSE;
        params.deterministic = CLAY_TRUE;

        auto retopoRes = kernels.RetopologizeTopology(topoInput, params);
        if (!retopoRes) {
            return clay::ext::Result<void>::Fail(
                retopoRes.Status(),
                retopoRes.Message().empty() ? "Instant Meshes retopology failed." : retopoRes.Message());
        }

        clay::ext::MeshOpCorrespondenceMesh corr;
        corr.positions = std::move(retopoRes->positions);
        corr.faceVertexCounts = std::move(retopoRes->faceVertexCounts);
        corr.faceVertexIndices = std::move(retopoRes->faceVertexIndices);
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
