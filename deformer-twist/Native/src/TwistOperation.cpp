#include "TwistBounds.h"

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <atomic>
#include <cstring>
#include <string>
#include <vector>

namespace clay_twist {
namespace {

constexpr const char* kTwistSchemaId = "ClayTwistAPI";
constexpr const char* kTwistConsumerTypeId = "deform.twist";
constexpr const char* kTwistOperationId = "clay.twist";
constexpr const char* kDefaultTwistWeightPrimvar = "clay:twistWeight";

std::vector<clay::ext::StreamRef> TwistInputs(const std::string& primvarName) {
    return {
        {CLAY_DEFORM_STREAM_INPUT_POINTS, CLAY_DEFORM_SPACE_MESH_LOCAL, "inputPoints"},
        {CLAY_DEFORM_STREAM_REST_POINTS, CLAY_DEFORM_SPACE_MESH_LOCAL, "restPoints"},
        {CLAY_DEFORM_STREAM_TOPOLOGY, CLAY_DEFORM_SPACE_MESH_LOCAL, "topology"},
        {CLAY_DEFORM_STREAM_INPUT_NORMALS, CLAY_DEFORM_SPACE_MESH_LOCAL, "inputNormals"},
        {CLAY_DEFORM_STREAM_INPUT_TANGENT_FRAMES, CLAY_DEFORM_SPACE_MESH_LOCAL, "inputTangentFrames"},
        {CLAY_DEFORM_STREAM_PRIMVAR_BUFFER, CLAY_DEFORM_SPACE_MESH_LOCAL, primvarName},
        {CLAY_DEFORM_STREAM_OBJECT_TRANSFORM_BUFFER, CLAY_DEFORM_SPACE_WORLD, "axisTransform"},
        {CLAY_DEFORM_STREAM_PARAMETER_BLOCK, CLAY_DEFORM_SPACE_UNKNOWN, "twistParameters"},
    };
}

std::vector<clay::ext::StreamRef> TwistOutputs() {
    return {
        {CLAY_DEFORM_STREAM_EVALUATED_POINTS, CLAY_DEFORM_SPACE_MESH_LOCAL, "points"},
        {CLAY_DEFORM_STREAM_EVALUATED_NORMALS, CLAY_DEFORM_SPACE_MESH_LOCAL, "normals"},
        {CLAY_DEFORM_STREAM_EVALUATED_TANGENT_FRAMES, CLAY_DEFORM_SPACE_MESH_LOCAL, "tangentFrames"},
    };
}

std::vector<clay::ext::PrimvarRequirement> TwistPrimvars(const std::string& primvarName) {
    return {
        {primvarName, CLAY_PRIMVAR_DOMAIN_VERTEX, CLAY_DEFORM_VALUE_FLOAT, 1u, true, true},
    };
}

clay::ext::KernelSpec BuildTwistKernel(const std::string& shaderSpvPath,
                                       const std::string& primvarName) {
    clay::ext::KernelSpec k;
    k.adapter = CLAY_DEFORM_ADAPTER_VULKAN_COMPUTE;
    k.shaderSpvPath = shaderSpvPath;
    k.entryPoint = "main";
    k.workgroupSizeX = 64u;
    k.workgroupSizeY = 1u;
    k.workgroupSizeZ = 1u;
    k.dispatchMode = CLAY_DEFORM_DISPATCH_VERTEX_AND_CORNER;
    k.bindings = {
        {CLAY_DEFORM_STREAM_INPUT_POINTS, "inputPoints", 0u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_REST_POINTS, "restPoints", 1u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_PRIMVAR_BUFFER, primvarName, 5u, CLAY_DEFORM_ACCESS_READ, "twistWeights", 0u},
        {CLAY_DEFORM_STREAM_OBJECT_TRANSFORM_BUFFER, "axisTransform", 6u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_PARAMETER_BLOCK, "twistParameters", 7u, CLAY_DEFORM_ACCESS_READ, "twistAngleRadians", 0u},
        {CLAY_DEFORM_STREAM_EVALUATED_POINTS, "points", 8u, CLAY_DEFORM_ACCESS_WRITE, "", 0u},
        {CLAY_DEFORM_STREAM_TOPOLOGY, "topology", 2u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_INPUT_NORMALS, "inputNormals", 3u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_INPUT_TANGENT_FRAMES, "inputTangentFrames", 4u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_EVALUATED_NORMALS, "normals", 9u, CLAY_DEFORM_ACCESS_WRITE, "", 0u},
        {CLAY_DEFORM_STREAM_EVALUATED_TANGENT_FRAMES, "tangentFrames", 10u, CLAY_DEFORM_ACCESS_WRITE, "", 0u},
    };
    return k;
}

bool HasVertexPrimvar(const clay::ext::Scene& scene,
                      ClayCommandContext* ctx,
                      const char* primPath,
                      std::string_view name) {
    auto list = scene.ListPrimvars(ctx, primPath);
    if (!list)
        return false;
    for (const auto& pv : *list) {
        if (pv.name == name && pv.domain == CLAY_PRIMVAR_DOMAIN_VERTEX)
            return true;
    }
    return false;
}

class TwistDeformerExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        host_ = host;

        if (!host.ResolvePackagePath("Shaders/compiled/twist.comp.spv", spvPath_)) {
            error = "Missing compiled twist.comp.spv shader in clay.deformer.twist package.";
            return false;
        }

        clay::ext::KernelManifestSpec manifest;
        manifest.operationId = kTwistOperationId;
        manifest.operationVersion = 1;
        manifest.displayName = "Twist";
        manifest.kernel = BuildTwistKernel(spvPath_, kDefaultTwistWeightPrimvar);
        manifest.inputs = TwistInputs(kDefaultTwistWeightPrimvar);
        manifest.outputs = TwistOutputs();
        manifest.requiredPrimvars = TwistPrimvars(kDefaultTwistWeightPrimvar);
        manifest.resourceLayouts = {
            {CLAY_DEFORM_STREAM_TOPOLOGY, "topology",
             CLAY_DEFORM_CARDINALITY_FACE_VARYING_COUNT, 0u, static_cast<uint32_t>(sizeof(uint32_t)),
             true, false, false, CLAY_DEFORM_REFRESH_STATIC, CLAY_DEFORM_SHARE_LOCAL},
            {CLAY_DEFORM_STREAM_OBJECT_TRANSFORM_BUFFER, "axisTransform",
             CLAY_DEFORM_CARDINALITY_FIXED_COUNT, 1u, static_cast<uint32_t>(sizeof(float) * 16u),
             true, false, false, CLAY_DEFORM_REFRESH_STATIC, CLAY_DEFORM_SHARE_LOCAL},
            {CLAY_DEFORM_STREAM_PARAMETER_BLOCK, "twistParameters",
             CLAY_DEFORM_CARDINALITY_FIXED_COUNT, 1u, static_cast<uint32_t>(sizeof(float) * 8u),
             true, false, false, CLAY_DEFORM_REFRESH_DYNAMIC, CLAY_DEFORM_SHARE_LOCAL},
        };
        manifest.featureFlags = {"axisTransform", "weighted"};
        if (!deformers_.RegisterKernel(host, manifest, error))
            return false;

        {
            clay::ext::PayloadProviderSpec axisProvider;
            axisProvider.operationId = kTwistOperationId;
            axisProvider.operationVersion = 1;
            axisProvider.stream = CLAY_DEFORM_STREAM_OBJECT_TRANSFORM_BUFFER;
            axisProvider.name = "axisTransform";
            axisProvider.buildPayload = [](const ClayDeformerPayloadQuery& q,
                                           std::vector<uint8_t>& bytes,
                                           std::string&) {
                bytes.assign(static_cast<size_t>(q.slot_byte_size), 0u);
                const ClayMat4 identity = clay::ext::Mat4::Identity();
                if (bytes.size() >= sizeof(identity.m))
                    std::memcpy(bytes.data(), identity.m, sizeof(identity.m));
                return true;
            };
            if (!deformers_.RegisterPayloadProvider(host, std::move(axisProvider), error))
                return false;
        }

        {
            clay::ext::PayloadProviderSpec paramProvider;
            paramProvider.operationId = kTwistOperationId;
            paramProvider.operationVersion = 1;
            paramProvider.stream = CLAY_DEFORM_STREAM_PARAMETER_BLOCK;
            paramProvider.name = "twistParameters";
            paramProvider.buildPayload = [](const ClayDeformerPayloadQuery& q,
                                            std::vector<uint8_t>& bytes,
                                            std::string&) {
                bytes.assign(static_cast<size_t>(q.slot_byte_size), 0u);
                const size_t copyBytes = std::min(
                    bytes.size(), static_cast<size_t>(q.node_parameter_size));
                if (copyBytes > 0u && q.node_parameter_data)
                    std::memcpy(bytes.data(), q.node_parameter_data, copyBytes);
                return true;
            };
            if (!deformers_.RegisterPayloadProvider(host, std::move(paramProvider), error))
                return false;
        }

        clay::ext::SchemaPropertySpec angle;
        angle.schemaIdentifier = kTwistSchemaId;
        angle.propertyId = "clay:twist:__INSTANCE_NAME__:angleRadians";
        angle.minValue = -12.566370614359172;
        angle.maxValue = 12.566370614359172;
        angle.keyable = true;
        if (auto res = schemas_.RegisterProperty(host, angle); !res) {
            error = res.Message();
            return false;
        }

        clay::ext::SchemaPropertySpec weights;
        weights.schemaIdentifier = kTwistSchemaId;
        weights.propertyId = "clay:twist:__INSTANCE_NAME__:weightPrimvar";
        weights.displayOrder = 1;
        if (auto res = schemas_.RegisterProperty(host, weights); !res) {
            error = res.Message();
            return false;
        }

        clay::ext::SchemaConsumerSpec consumer;
        consumer.schemaIdentifier = kTwistSchemaId;
        consumer.typeId = kTwistConsumerTypeId;
        consumer.displayName = "Twist";
        consumer.category = "Deformer";
        consumer.enabledProperty = "clay:twist:__INSTANCE_NAME__:enabled";
        consumer.kind = CLAY_SCHEMA_CONSUMER_DEFORMER;
        consumer.onApply = [this](ClayCommandContext* ctx,
                                  std::string_view hostPath,
                                  std::string_view /*instanceName*/) -> clay::ext::Result<void> {
            const clay::ext::Scene scene(host_);
            const std::string pathStr(hostPath);
            if (!scene.HasSourceMesh(ctx, pathStr.c_str())) {
                return clay::ext::Result<void>::Fail(
                    CLAY_ERR_INVALID_ARGUMENT, "Twist requires source mesh geometry.");
            }
            if (HasVertexPrimvar(scene, ctx, pathStr.c_str(), kDefaultTwistWeightPrimvar))
                return clay::ext::Result<void>::Success();

            const clay::ext::Json args = clay::ext::Json::Object({
                {"meshId", pathStr},
                {"name", kDefaultTwistWeightPrimvar},
                {"componentCount", 1},
                {"role", "Generic"},
                {"transferPolicy", "Copy"},
                {"defaultValues", clay::ext::Json::Array({1})},
            });
            const clay::ext::Commands cmds(host_);
            auto res = cmds.ExecuteJson(ctx, "mesh.createVertexPrimvar", args);
            if (!res)
                return clay::ext::Result<void>::Fail(res.Status(), res.Message());
            return clay::ext::Result<void>::Success();
        };
        if (auto res = schemas_.RegisterConsumer(host, std::move(consumer)); !res) {
            error = res.Message();
            return false;
        }

        if (!deformers_.RegisterOperationBuilder(
                host, kTwistConsumerTypeId,
                [this](const clay::ext::ParamSnapshot& params,
                       const ClayDeformerBuildContext& /*buildCtx*/,
                       clay::ext::OperationSpec& op,
                       std::string& err) -> bool {
                    if (!params.IsComplete()) {
                        err = "Twist schema parameters are unavailable.";
                        return false;
                    }
                    std::string primvarName =
                        params.FindString("weightPrimvar").value_or(kDefaultTwistWeightPrimvar);
                    if (primvarName.empty())
                        primvarName = kDefaultTwistWeightPrimvar;
                    const float angleRadians =
                        static_cast<float>(params.FindNumber("angleRadians").value_or(0.0));

                    op.operationId = kTwistOperationId;
                    op.operationVersion = 1;
                    op.displayName = "Twist";
                    op.sourceSuffix = "twistInputs";
                    op.sourceDisplayName = "Twist Inputs";
                    op.nodeSuffix = "clayTwist";
                    op.inputs = TwistInputs(primvarName);
                    op.outputs = TwistOutputs();
                    op.requiredPrimvars = TwistPrimvars(primvarName);
                    op.kernels = {BuildTwistKernel(spvPath_, primvarName)};
                    op.parameterData.resize(sizeof(angleRadians));
                    std::memcpy(op.parameterData.data(), &angleRadians, sizeof(angleRadians));
                    op.dirtyDependencies =
                        CLAY_DEFORM_DIRTY_REST_POSITIONS |
                        CLAY_DEFORM_DIRTY_WEIGHTS |
                        CLAY_DEFORM_DIRTY_NODE_PARAMETERS;
                    op.boundsCompiler = &CompileTwistBounds;
                    operationsBuilt_.fetch_add(1u, std::memory_order_relaxed);
                    return true;
                },
                error)) {
            return false;
        }
        return true;
    }

    void Shutdown() override {
        deformers_.Clear();
        schemas_.Clear();
    }

    bool SerializeHotState(std::vector<uint8_t>& outBytes) override {
        clay::ext::Json state = clay::ext::Json::Object({
            {"reloadCount", static_cast<int64_t>(reloadCount_ + 1u)},
            {"operationsBuilt", static_cast<int64_t>(operationsBuilt_.load(std::memory_order_relaxed))},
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
        operationsBuilt_.store(
            static_cast<uint64_t>(std::max<int64_t>(0, parsed.Int("operationsBuilt", 0))),
            std::memory_order_relaxed);
        return true;
    }

private:
    clay::ext::HostContext host_;
    std::string spvPath_;
    clay::ext::DeformerRegistry deformers_;
    clay::ext::SchemaRegistry schemas_;
    uint64_t reloadCount_ = 0u;
    std::atomic<uint64_t> operationsBuilt_{0u};
};

} // namespace
} // namespace clay_twist

CLAY_REGISTER_EXTENSION(clay_twist::TwistDeformerExtension)
