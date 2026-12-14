#include "TwistBounds.h"

#include <clay_ext/commands.hpp>
#include <clay_ext/deformer.hpp>
#include <clay_ext/extension.hpp>
#include <clay_ext/scene.hpp>
#include <clay_ext/schema.hpp>

#include <algorithm>
#include <cstring>
#include <string>
#include <vector>

namespace clay_twist {
namespace {

constexpr const char* kTwistSchemaId = "ClayTwistAPI";
constexpr const char* kTwistConsumerTypeId = "deform.twist";
constexpr const char* kTwistOperationId = "clay.twist";
constexpr const char* kDefaultTwistWeightPrimvar = "clay:twistWeight";

std::string EscapeJsonString(std::string_view input) {
    std::string out;
    out.reserve(input.size() + 2);
    for (char c : input) {
        if (c == '\\' || c == '"')
            out.push_back('\\');
        out.push_back(c);
    }
    return out;
}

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
        {primvarName, CLAY_DEFORM_PRIMVAR_VERTEX, CLAY_DEFORM_VALUE_FLOAT, 1, true, true},
    };
}

clay::ext::KernelSpec BuildTwistKernel(const std::string& shaderSpvPath,
                                       const std::string& primvarName) {
    clay::ext::KernelSpec k;
    k.adapter = CLAY_DEFORM_ADAPTER_VULKAN_COMPUTE;
    k.shaderSpvPath = shaderSpvPath;
    k.entryPoint = "main";
    k.workgroupSizeX = 64;
    k.dispatchCardinality = CLAY_DEFORM_DISPATCH_VERTEX_AND_FACE_VARYING_COUNT;
    k.bindings = {
        {CLAY_DEFORM_STREAM_INPUT_POINTS, "inputPoints", 0, CLAY_DEFORM_ACCESS_READ},
        {CLAY_DEFORM_STREAM_REST_POINTS, "restPoints", 1, CLAY_DEFORM_ACCESS_READ},
        {CLAY_DEFORM_STREAM_PRIMVAR_BUFFER, primvarName, 5, CLAY_DEFORM_ACCESS_READ, "twistWeights"},
        {CLAY_DEFORM_STREAM_OBJECT_TRANSFORM_BUFFER, "axisTransform", 6, CLAY_DEFORM_ACCESS_READ},
        {CLAY_DEFORM_STREAM_PARAMETER_BLOCK, "twistParameters", 7, CLAY_DEFORM_ACCESS_READ, "twistAngleRadians"},
        {CLAY_DEFORM_STREAM_EVALUATED_POINTS, "points", 8, CLAY_DEFORM_ACCESS_WRITE},
        {CLAY_DEFORM_STREAM_TOPOLOGY, "topology", 2, CLAY_DEFORM_ACCESS_READ},
        {CLAY_DEFORM_STREAM_INPUT_NORMALS, "inputNormals", 3, CLAY_DEFORM_ACCESS_READ},
        {CLAY_DEFORM_STREAM_INPUT_TANGENT_FRAMES, "inputTangentFrames", 4, CLAY_DEFORM_ACCESS_READ},
        {CLAY_DEFORM_STREAM_EVALUATED_NORMALS, "normals", 9, CLAY_DEFORM_ACCESS_WRITE},
        {CLAY_DEFORM_STREAM_EVALUATED_TANGENT_FRAMES, "tangentFrames", 10, CLAY_DEFORM_ACCESS_WRITE},
    };
    return k;
}

class TwistDeformerExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        host_ = &host;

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
             CLAY_DEFORM_CARDINALITY_FACE_VARYING_COUNT, 0, sizeof(uint32_t),
             CLAY_DEFORM_REFRESH_STATIC, true},
            {CLAY_DEFORM_STREAM_OBJECT_TRANSFORM_BUFFER, "axisTransform",
             CLAY_DEFORM_CARDINALITY_FIXED_COUNT, 1, sizeof(float) * 16,
             CLAY_DEFORM_REFRESH_STATIC, true},
            {CLAY_DEFORM_STREAM_PARAMETER_BLOCK, "twistParameters",
             CLAY_DEFORM_CARDINALITY_FIXED_COUNT, 1, sizeof(float) * 8,
             CLAY_DEFORM_REFRESH_DYNAMIC, true},
        };
        manifest.featureFlags = {"axisTransform", "weighted"};
        if (!deformers_.RegisterKernel(host, manifest, error))
            return false;

        if (!deformers_.RegisterPayloadProvider(
                host, kTwistOperationId, 1,
                CLAY_DEFORM_STREAM_OBJECT_TRANSFORM_BUFFER, "axisTransform",
                [](const ClayDeformerPayloadQuery& q, std::vector<uint8_t>& bytes, std::string&) {
                    bytes.assign(static_cast<size_t>(q.slot_byte_size), 0);
                    if (bytes.size() >= sizeof(float) * 16) {
                        float* v = reinterpret_cast<float*>(bytes.data());
                        v[0] = 1.0f;
                        v[5] = 1.0f;
                        v[10] = 1.0f;
                        v[15] = 1.0f;
                    }
                    return true;
                },
                error)) {
            return false;
        }

        if (!deformers_.RegisterPayloadProvider(
                host, kTwistOperationId, 1,
                CLAY_DEFORM_STREAM_PARAMETER_BLOCK, "twistParameters",
                [](const ClayDeformerPayloadQuery& q, std::vector<uint8_t>& bytes, std::string&) {
                    bytes.assign(static_cast<size_t>(q.slot_byte_size), 0);
                    const size_t copyBytes = std::min(
                        bytes.size(), static_cast<size_t>(q.node_parameter_size));
                    if (copyBytes > 0 && q.node_parameter_data)
                        std::memcpy(bytes.data(), q.node_parameter_data, copyBytes);
                    return true;
                },
                error)) {
            return false;
        }

        clay::ext::SchemaPropertySpec angle;
        angle.schemaIdentifier = kTwistSchemaId;
        angle.propertyId = "clay:twist:__INSTANCE_NAME__:angleRadians";
        angle.minValue = -12.566370614359172;
        angle.maxValue = 12.566370614359172;
        angle.keyable = true;
        if (!schemas_.RegisterProperty(host, angle, error))
            return false;

        clay::ext::SchemaPropertySpec weights;
        weights.schemaIdentifier = kTwistSchemaId;
        weights.propertyId = "clay:twist:__INSTANCE_NAME__:weightPrimvar";
        weights.displayOrder = 1;
        if (!schemas_.RegisterProperty(host, weights, error))
            return false;

        clay::ext::SchemaConsumerSpec consumer;
        consumer.schemaIdentifier = kTwistSchemaId;
        consumer.typeId = kTwistConsumerTypeId;
        consumer.displayName = "Twist";
        consumer.category = "Deformer";
        consumer.enabledProperty = "clay:twist:__INSTANCE_NAME__:enabled";
        consumer.kind = CLAY_SCHEMA_CONSUMER_DEFORMER;
        consumer.onApply = [this](ClayCommandContext* ctx,
                                  std::string_view hostPath,
                                  std::string_view /*instanceName*/,
                                  std::string& err) -> bool {
            const clay::ext::Scene scene(*host_);
            const std::string pathStr(hostPath);
            if (!scene.HasSourceMesh(ctx, pathStr.c_str())) {
                err = "Twist requires source mesh geometry.";
                return false;
            }
            if (scene.HasVertexPrimvar(ctx, pathStr.c_str(), kDefaultTwistWeightPrimvar))
                return true;
            const std::string argsJson =
                std::string(R"({"meshId":")") + EscapeJsonString(pathStr) +
                R"(","name":")" + kDefaultTwistWeightPrimvar +
                R"(","componentCount":1,"role":"Generic","transferPolicy":"Copy","defaultValues":[1]})";
            return clay::ext::ExecuteCommand(
                *host_, ctx, "mesh.createVertexPrimvar", argsJson, nullptr, &err);
        };
        if (!schemas_.RegisterConsumer(host, std::move(consumer), error))
            return false;

        if (!deformers_.RegisterOperationBuilder(
                host, kTwistConsumerTypeId,
                [this](const clay::ext::ParamSnapshot& params,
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

private:
    const clay::ext::HostContext* host_ = nullptr;
    std::string spvPath_;
    clay::ext::DeformerRegistryHandle deformers_;
    clay::ext::SchemaRegistryHandle schemas_;
};

} // namespace
} // namespace clay_twist

CLAY_REGISTER_EXTENSION(clay_twist::TwistDeformerExtension)
