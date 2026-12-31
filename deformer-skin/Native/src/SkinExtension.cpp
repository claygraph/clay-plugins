#include "SkinBounds.h"

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {

constexpr const char* kSkinOperationId = "clay.skin.lbs";
constexpr int32_t kSkinOperationVersion = 1;
constexpr const char* kSkinDisplayName = "Linear Blend Skinning";
constexpr const char* kSkinShaderSpvPath = "Shaders/compiled/skin_lbs.comp.spv";

constexpr uint32_t kAllSkinningDirtyFlags =
    CLAY_DEFORM_DIRTY_REST_POSITIONS |
    CLAY_DEFORM_DIRTY_TOPOLOGY |
    CLAY_DEFORM_DIRTY_WEIGHTS |
    CLAY_DEFORM_DIRTY_POSE |
    CLAY_DEFORM_DIRTY_TIME |
    CLAY_DEFORM_DIRTY_BINDING;

ClaySchemaStatusLevel ToSchemaStatusLevel(ClayDeformerBindingStatusLevel level) noexcept {
    switch (level) {
        case CLAY_DEFORM_BINDING_RUNNING: return CLAY_SCHEMA_STATUS_RUNNING;
        case CLAY_DEFORM_BINDING_WARNING: return CLAY_SCHEMA_STATUS_WARNING;
        case CLAY_DEFORM_BINDING_DISABLED:
        default: return CLAY_SCHEMA_STATUS_DISABLED;
    }
}

clay::ext::Json NullableStringJson(std::string_view s) {
    return s.empty() ? clay::ext::Json::Null() : clay::ext::Json(s);
}

// ---------------------------------------------------------------------------
// Kernel & Stream Descriptor Builders
// ---------------------------------------------------------------------------

std::vector<clay::ext::StreamRef> SkinInputs() {
    return {
        {CLAY_DEFORM_STREAM_INPUT_POINTS, CLAY_DEFORM_SPACE_MESH_LOCAL, "inputPoints"},
        {CLAY_DEFORM_STREAM_REST_POINTS, CLAY_DEFORM_SPACE_MESH_LOCAL, "restPoints"},
        {CLAY_DEFORM_STREAM_TOPOLOGY, CLAY_DEFORM_SPACE_MESH_LOCAL, "topology"},
        {CLAY_DEFORM_STREAM_INPUT_NORMALS, CLAY_DEFORM_SPACE_MESH_LOCAL, "inputNormals"},
        {CLAY_DEFORM_STREAM_INPUT_TANGENT_FRAMES, CLAY_DEFORM_SPACE_MESH_LOCAL, "inputTangentFrames"},
        {CLAY_DEFORM_STREAM_PRIMVAR_BUFFER, CLAY_DEFORM_SPACE_MESH_LOCAL, "skel:jointIndices"},
        {CLAY_DEFORM_STREAM_PRIMVAR_BUFFER, CLAY_DEFORM_SPACE_MESH_LOCAL, "skel:jointWeights"},
        {CLAY_DEFORM_STREAM_COMPONENT_ATTRIBUTE_BUFFER, CLAY_DEFORM_SPACE_SKELETON_LOCAL, "geomBindTransform"},
        {CLAY_DEFORM_STREAM_OBJECT_TRANSFORM_BUFFER, CLAY_DEFORM_SPACE_MESH_LOCAL, "meshFromSkeleton"},
        {CLAY_DEFORM_STREAM_SKELETON_POSE_BUFFER, CLAY_DEFORM_SPACE_SKELETON_LOCAL, "jointTransforms"},
        {CLAY_DEFORM_STREAM_PARAMETER_BLOCK, CLAY_DEFORM_SPACE_UNKNOWN, "influenceCount"},
        {CLAY_DEFORM_STREAM_PARAMETER_BLOCK, CLAY_DEFORM_SPACE_UNKNOWN, "jointPalette"},
    };
}

std::vector<clay::ext::StreamRef> SkinOutputs() {
    return {
        {CLAY_DEFORM_STREAM_EVALUATED_POINTS, CLAY_DEFORM_SPACE_MESH_LOCAL, "points"},
        {CLAY_DEFORM_STREAM_EVALUATED_NORMALS, CLAY_DEFORM_SPACE_MESH_LOCAL, "normals"},
        {CLAY_DEFORM_STREAM_EVALUATED_TANGENT_FRAMES, CLAY_DEFORM_SPACE_MESH_LOCAL, "tangentFrames"},
    };
}

std::vector<clay::ext::PrimvarRequirement> SkinPrimvars() {
    return {
        {"skel:jointIndices", CLAY_PRIMVAR_DOMAIN_VERTEX, CLAY_DEFORM_VALUE_INT, 0u, true, false},
        {"skel:jointWeights", CLAY_PRIMVAR_DOMAIN_VERTEX, CLAY_DEFORM_VALUE_FLOAT, 0u, true, false},
    };
}

clay::ext::KernelSpec BuildSkinKernel() {
    clay::ext::KernelSpec kernel;
    kernel.adapter = CLAY_DEFORM_ADAPTER_VULKAN_COMPUTE;
    kernel.shaderSpvPath = kSkinShaderSpvPath;
    kernel.entryPoint = "main";
    kernel.workgroupSizeX = 64u;
    kernel.workgroupSizeY = 1u;
    kernel.workgroupSizeZ = 1u;
    kernel.dispatchMode = CLAY_DEFORM_DISPATCH_VERTEX_AND_CORNER;
    kernel.allowInPlace = false;
    kernel.bindings = {
        {CLAY_DEFORM_STREAM_INPUT_POINTS, "inputPoints", 0u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_REST_POINTS, "restPoints", 1u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_TOPOLOGY, "topology", 2u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_PRIMVAR_BUFFER, "skel:jointIndices", 5u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_PRIMVAR_BUFFER, "skel:jointWeights", 6u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_COMPONENT_ATTRIBUTE_BUFFER, "geomBindTransform", 7u, CLAY_DEFORM_ACCESS_READ, "geomBindXform", 0u},
        {CLAY_DEFORM_STREAM_SKELETON_POSE_BUFFER, "jointTransforms", 8u, CLAY_DEFORM_ACCESS_READ, "skinningXforms", 0u},
        {CLAY_DEFORM_STREAM_PARAMETER_BLOCK, "influenceCount", 9u, CLAY_DEFORM_ACCESS_READ, "numInfluencesPerComponent", 0u},
        {CLAY_DEFORM_STREAM_PARAMETER_BLOCK, "jointPalette", 14u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_EVALUATED_POINTS, "points", 10u, CLAY_DEFORM_ACCESS_WRITE, "", 0u},
        {CLAY_DEFORM_STREAM_OBJECT_TRANSFORM_BUFFER, "meshFromSkeleton", 11u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_INPUT_NORMALS, "inputNormals", 3u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_INPUT_TANGENT_FRAMES, "inputTangentFrames", 4u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_EVALUATED_NORMALS, "normals", 12u, CLAY_DEFORM_ACCESS_WRITE, "", 0u},
        {CLAY_DEFORM_STREAM_EVALUATED_TANGENT_FRAMES, "tangentFrames", 13u, CLAY_DEFORM_ACCESS_WRITE, "", 0u},
    };
    return kernel;
}

clay::ext::KernelManifestSpec MakeSkinKernelManifest() {
    clay::ext::KernelManifestSpec manifest;
    manifest.operationId = kSkinOperationId;
    manifest.operationVersion = kSkinOperationVersion;
    manifest.displayName = kSkinDisplayName;
    manifest.kernel = BuildSkinKernel();
    manifest.inputs = SkinInputs();
    manifest.outputs = SkinOutputs();
    manifest.requiredPrimvars = SkinPrimvars();
    manifest.resourceLayouts = {
        {CLAY_DEFORM_STREAM_PARAMETER_BLOCK, "jointPalette",
         CLAY_DEFORM_CARDINALITY_JOINT_PALETTE_COUNT, 0u, static_cast<uint32_t>(sizeof(int32_t)),
         true, false, false, CLAY_DEFORM_REFRESH_STATIC, CLAY_DEFORM_SHARE_LOCAL},
        {CLAY_DEFORM_STREAM_TOPOLOGY, "topology",
         CLAY_DEFORM_CARDINALITY_FACE_VARYING_COUNT, 0u, static_cast<uint32_t>(sizeof(uint32_t)),
         true, false, false, CLAY_DEFORM_REFRESH_STATIC, CLAY_DEFORM_SHARE_LOCAL},
        {CLAY_DEFORM_STREAM_COMPONENT_ATTRIBUTE_BUFFER, "geomBindTransform",
         CLAY_DEFORM_CARDINALITY_FIXED_COUNT, 1u, static_cast<uint32_t>(sizeof(float) * 16u),
         true, false, false, CLAY_DEFORM_REFRESH_STATIC, CLAY_DEFORM_SHARE_LOCAL},
        {CLAY_DEFORM_STREAM_OBJECT_TRANSFORM_BUFFER, "meshFromSkeleton",
         CLAY_DEFORM_CARDINALITY_FIXED_COUNT, 1u, static_cast<uint32_t>(sizeof(float) * 16u),
         true, false, false, CLAY_DEFORM_REFRESH_DYNAMIC, CLAY_DEFORM_SHARE_LOCAL},
        {CLAY_DEFORM_STREAM_SKELETON_POSE_BUFFER, "jointTransforms",
         CLAY_DEFORM_CARDINALITY_JOINT_COUNT, 0u, static_cast<uint32_t>(sizeof(float) * 16u),
         true, false, false, CLAY_DEFORM_REFRESH_POSE_ONLY, CLAY_DEFORM_SHARE_SKELETON},
        {CLAY_DEFORM_STREAM_PARAMETER_BLOCK, "influenceCount",
         CLAY_DEFORM_CARDINALITY_FIXED_COUNT, 1u, static_cast<uint32_t>(sizeof(uint32_t)),
         true, false, false, CLAY_DEFORM_REFRESH_STATIC, CLAY_DEFORM_SHARE_LOCAL},
    };
    manifest.featureFlags = {"usdSkel", "linearBlendSkinning"};
    return manifest;
}

void StoreBytesPadded(std::vector<uint8_t>& out, uint64_t slotBytes, const void* src, size_t srcBytes) {
    out.assign(static_cast<size_t>(slotBytes), 0u);
    if (!out.empty() && src && srcBytes > 0u)
        std::memcpy(out.data(), src, std::min(out.size(), srcBytes));
}

// ---------------------------------------------------------------------------
// Extension Implementation
// ---------------------------------------------------------------------------

class SkinDeformerExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        skelData_ = clay::ext::DeformerSkelData(host);
        if (!skelData_.Valid()) {
            error = "Host does not provide clay.deformer.skel_data.";
            return false;
        }

        if (!deformers_.RegisterKernel(host, MakeSkinKernelManifest(), error))
            return false;
        if (!RegisterPayloadProviders(host, error))
            return false;
        if (!RegisterCommands(host, error))
            return false;
        if (!RegisterUsdBindingAndOperation(host, error))
            return false;
        if (!RegisterSchemaAndUi(host, error))
            return false;
        return true;
    }

    void Shutdown() override {
        ui_.Clear();
        schema_.Clear();
        commands_.Clear();
        deformers_.Clear();
        skelData_ = {};
    }

    bool SerializeHotState(std::vector<uint8_t>& outBytes) override {
        clay::ext::Json state = clay::ext::Json::Object({
            {"reloadCount", static_cast<int64_t>(reloadCount_ + 1u)},
            {"operationsBuilt", static_cast<int64_t>(operationsBuilt_.load(std::memory_order_relaxed))},
            {"commandsExecuted", static_cast<int64_t>(commandsExecuted_.load(std::memory_order_relaxed))},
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
        commandsExecuted_.store(
            static_cast<uint64_t>(std::max<int64_t>(0, parsed.Int("commandsExecuted", 0))),
            std::memory_order_relaxed);
        return true;
    }

private:
    bool RegisterPayloadProviders(const clay::ext::HostContext& host, std::string& error) {
        const clay::ext::DeformerSkelData skelData = skelData_;

        // 1. geomBindTransform
        clay::ext::PayloadProviderSpec geomBind;
        geomBind.operationId = kSkinOperationId;
        geomBind.operationVersion = kSkinOperationVersion;
        geomBind.stream = CLAY_DEFORM_STREAM_COMPONENT_ATTRIBUTE_BUFFER;
        geomBind.name = "geomBindTransform";
        geomBind.buildPayload = [skelData](const ClayDeformerPayloadQuery& query,
                                           std::vector<uint8_t>& bytes,
                                           std::string& err) -> bool {
            clay::ext::UsdSkelSkinInfo info;
            const auto dq = clay::ext::DeformerSkelData::MakeQuery(
                query.mesh_prim_path, query.host_eval_ctx);
            if (!skelData.QuerySkinInfo(dq, info, &err)) {
                if (err.empty())
                    err = "Failed to read geomBindTransform.";
                return false;
            }
            const ClayMat4 rawMat = info.geomBindTransform;
            StoreBytesPadded(bytes, query.slot_byte_size, rawMat.m, sizeof(rawMat.m));
            return true;
        };
        geomBind.buildDependencyStamp = [skelData](const ClayDeformerPayloadQuery& query,
                                                   const ClayDeformerDependencyStampSink& sink) -> bool {
            if (sink.add_mesh_skinning_rev)
                sink.add_mesh_skinning_rev(sink.host_ctx);
            clay::ext::UsdSkelSkinInfo info;
            const auto dq = clay::ext::DeformerSkelData::MakeQuery(
                query.mesh_prim_path, query.host_eval_ctx);
            if (skelData.QuerySkinInfo(dq, info) && sink.add_supplemental)
                sink.add_supplemental(sink.host_ctx, info.geomBindSignature);
            return true;
        };
        if (!deformers_.RegisterPayloadProvider(host, std::move(geomBind), error))
            return false;

        // 2. jointTransforms (zero-copy shared buffer)
        clay::ext::PayloadProviderSpec jointTransforms;
        jointTransforms.operationId = kSkinOperationId;
        jointTransforms.operationVersion = kSkinOperationVersion;
        jointTransforms.stream = CLAY_DEFORM_STREAM_SKELETON_POSE_BUFFER;
        jointTransforms.name = "jointTransforms";
        jointTransforms.buildSharedBuffer = [skelData](const ClayDeformerPayloadQuery& query,
                                                       ClayDeformerSharedBufferView& outBuf,
                                                       std::string& err) -> bool {
            const auto dq = clay::ext::DeformerSkelData::MakeQuery(
                query.mesh_prim_path, query.host_eval_ctx);
            if (!skelData.AcquireSkinPoseBuffer(dq, outBuf, nullptr, &err)) {
                if (err.empty())
                    err = "Failed to acquire skin pose buffer.";
                return false;
            }
            return true;
        };
        jointTransforms.buildDependencyStamp = [skelData](const ClayDeformerPayloadQuery& query,
                                                          const ClayDeformerDependencyStampSink& sink) -> bool {
            ClaySkelPoseMeta meta{};
            const auto dq = clay::ext::DeformerSkelData::MakeQuery(
                query.mesh_prim_path, query.host_eval_ctx);
            if (!skelData.QuerySkinPoseMeta(dq, meta) || meta.valid == CLAY_FALSE)
                return true;
            if (sink.add_skeleton_aspect_rev) {
                sink.add_skeleton_aspect_rev(sink.host_ctx, CLAY_SKEL_REV_STRUCTURE);
                sink.add_skeleton_aspect_rev(sink.host_ctx, CLAY_SKEL_REV_BIND_POSE);
                sink.add_skeleton_aspect_rev(sink.host_ctx, CLAY_SKEL_REV_POSE_SOURCE);
                if (meta.pose_source_kind == CLAY_SKEL_POSE_SOURCE_REST)
                    sink.add_skeleton_aspect_rev(sink.host_ctx, CLAY_SKEL_REV_REST_POSE);
            }
            if (sink.add_supplemental) {
                sink.add_supplemental(sink.host_ctx, meta.identity);
                sink.add_supplemental(sink.host_ctx, meta.structure_revision);
                sink.add_supplemental(sink.host_ctx, meta.bind_revision);
                sink.add_supplemental(sink.host_ctx, meta.pose_revision);
                sink.add_supplemental(sink.host_ctx, static_cast<uint64_t>(meta.pose_source_kind));
                sink.add_supplemental(sink.host_ctx, meta.generation);
            }
            return true;
        };
        if (!deformers_.RegisterPayloadProvider(host, std::move(jointTransforms), error))
            return false;

        // 3. meshFromSkeleton
        clay::ext::PayloadProviderSpec meshFromSkeleton;
        meshFromSkeleton.operationId = kSkinOperationId;
        meshFromSkeleton.operationVersion = kSkinOperationVersion;
        meshFromSkeleton.stream = CLAY_DEFORM_STREAM_OBJECT_TRANSFORM_BUFFER;
        meshFromSkeleton.name = "meshFromSkeleton";
        meshFromSkeleton.buildPayload = [skelData](const ClayDeformerPayloadQuery& query,
                                                   std::vector<uint8_t>& bytes,
                                                   std::string& err) -> bool {
            clay::ext::Mat4 mat;
            const auto dq = clay::ext::DeformerSkelData::MakeQuery(
                query.mesh_prim_path, query.host_eval_ctx);
            if (!skelData.QuerySkinMeshFromSkeleton(dq, &mat, nullptr, nullptr, &err)) {
                if (err.empty())
                    err = "Failed to compute meshFromSkeleton transform.";
                return false;
            }
            const ClayMat4 rawMat = mat;
            StoreBytesPadded(bytes, query.slot_byte_size, rawMat.m, sizeof(rawMat.m));
            return true;
        };
        meshFromSkeleton.buildDependencyStamp = [skelData](const ClayDeformerPayloadQuery& query,
                                                           const ClayDeformerDependencyStampSink& sink) -> bool {
            if (sink.add_mesh_world_transform_rev)
                sink.add_mesh_world_transform_rev(sink.host_ctx);
            if (sink.add_skeleton_aspect_rev)
                sink.add_skeleton_aspect_rev(sink.host_ctx, CLAY_SKEL_REV_WORLD_POSE);
            uint64_t supplemental = 0u;
            bool hasSupplemental = false;
            const auto dq = clay::ext::DeformerSkelData::MakeQuery(
                query.mesh_prim_path, query.host_eval_ctx);
            if (skelData.QuerySkinMeshFromSkeleton(dq, nullptr, &supplemental, &hasSupplemental) &&
                hasSupplemental && sink.add_supplemental) {
                sink.add_supplemental(sink.host_ctx, supplemental);
            }
            return true;
        };
        if (!deformers_.RegisterPayloadProvider(host, std::move(meshFromSkeleton), error))
            return false;

        // 4. influenceCount
        clay::ext::PayloadProviderSpec influenceCount;
        influenceCount.operationId = kSkinOperationId;
        influenceCount.operationVersion = kSkinOperationVersion;
        influenceCount.stream = CLAY_DEFORM_STREAM_PARAMETER_BLOCK;
        influenceCount.name = "influenceCount";
        influenceCount.buildPayload = [skelData](const ClayDeformerPayloadQuery& query,
                                                 std::vector<uint8_t>& bytes,
                                                 std::string&) -> bool {
            int32_t resolved = std::max(0, query.influence_count);
            if (resolved <= 0) {
                ClaySkelPacketInfo pkt{};
                const auto dq = clay::ext::DeformerSkelData::MakeQuery(
                    query.mesh_prim_path, query.host_eval_ctx);
                if (skelData.QuerySkinPacket(dq, pkt))
                    resolved = std::max(0, pkt.resolved_influence_count);
            }
            const uint32_t count = static_cast<uint32_t>(resolved);
            StoreBytesPadded(bytes, query.slot_byte_size, &count, sizeof(count));
            return true;
        };
        influenceCount.buildDependencyStamp = [skelData](const ClayDeformerPayloadQuery& query,
                                                         const ClayDeformerDependencyStampSink& sink) -> bool {
            if (sink.add_mesh_skinning_rev)
                sink.add_mesh_skinning_rev(sink.host_ctx);
            if (sink.add_mesh_attributes_rev)
                sink.add_mesh_attributes_rev(sink.host_ctx);
            ClaySkelPacketInfo pkt{};
            const auto dq = clay::ext::DeformerSkelData::MakeQuery(
                query.mesh_prim_path, query.host_eval_ctx);
            if (skelData.QuerySkinPacket(dq, pkt) && pkt.has_packet != CLAY_FALSE && sink.add_supplemental) {
                sink.add_supplemental(sink.host_ctx, static_cast<uint64_t>(pkt.influence_count));
                sink.add_supplemental(sink.host_ctx, static_cast<uint64_t>(pkt.primvar_count));
                if (pkt.joint_indices_element_size >= 0)
                    sink.add_supplemental(sink.host_ctx, static_cast<uint64_t>(pkt.joint_indices_element_size));
                if (pkt.joint_weights_element_size >= 0)
                    sink.add_supplemental(sink.host_ctx, static_cast<uint64_t>(pkt.joint_weights_element_size));
            }
            return true;
        };
        if (!deformers_.RegisterPayloadProvider(host, std::move(influenceCount), error))
            return false;

        // 5. jointPalette
        clay::ext::PayloadProviderSpec jointPalette;
        jointPalette.operationId = kSkinOperationId;
        jointPalette.operationVersion = kSkinOperationVersion;
        jointPalette.stream = CLAY_DEFORM_STREAM_PARAMETER_BLOCK;
        jointPalette.name = "jointPalette";
        jointPalette.buildPayload = [skelData](const ClayDeformerPayloadQuery& query,
                                               std::vector<uint8_t>& bytes,
                                               std::string& err) -> bool {
            ClaySkelPacketInfo pkt{};
            const auto dq = clay::ext::DeformerSkelData::MakeQuery(
                query.mesh_prim_path, query.host_eval_ctx);
            if (!skelData.QuerySkinPacket(dq, pkt) || pkt.has_packet == CLAY_FALSE)
                return false;
            const uint64_t expectedBytes =
                static_cast<uint64_t>(pkt.joint_palette_count) * sizeof(int32_t);
            if (query.slot_byte_size != expectedBytes) {
                err = "Skin joint palette does not match the resource layout.";
                return false;
            }
            if (pkt.joint_palette_count == 0u) {
                bytes.clear();
                return true;
            }
            std::vector<int32_t> palette(pkt.joint_palette_count, -1);
            (void)skelData.QuerySkinPacket(dq, pkt, palette);
            bytes.resize(static_cast<size_t>(expectedBytes));
            std::memcpy(bytes.data(), palette.data(), bytes.size());
            return true;
        };
        jointPalette.buildDependencyStamp = [skelData](const ClayDeformerPayloadQuery& query,
                                                       const ClayDeformerDependencyStampSink& sink) -> bool {
            ClaySkelPacketInfo pkt{};
            const auto dq = clay::ext::DeformerSkelData::MakeQuery(
                query.mesh_prim_path, query.host_eval_ctx);
            if (!skelData.QuerySkinPacket(dq, pkt) || pkt.has_packet == CLAY_FALSE || !sink.add_supplemental)
                return true;
            sink.add_supplemental(sink.host_ctx, static_cast<uint64_t>(pkt.joint_palette_count));
            if (pkt.joint_palette_count > 0u) {
                std::vector<int32_t> palette(pkt.joint_palette_count, -1);
                (void)skelData.QuerySkinPacket(dq, pkt, palette);
                for (int32_t joint : palette)
                    sink.add_supplemental(sink.host_ctx, static_cast<uint64_t>(joint));
            }
            return true;
        };
        return deformers_.RegisterPayloadProvider(host, std::move(jointPalette), error);
    }

    bool RegisterCommands(const clay::ext::HostContext& host, std::string& error) {
        const clay::ext::DeformerSkelData skelData = skelData_;

        // rigging.skin.getState
        clay::ext::CommandSpec getState;
        getState.id = "rigging.skin.getState";
        getState.displayName = "Get Skin State";
        getState.description =
            "Returns standard USD skin-binding readiness and optional Clay execution and layer state for a mesh.";
        getState.category = "Rigging";
        getState.mutationKind = CLAY_COMMAND_QUERY;
        getState.isQuery = true;
        getState.isUndoable = false;
        getState.isRepeatable = false;
        getState.inputSchemaJson =
            R"({"type":"object","additionalProperties":false,"required":["hostId"],"properties":{"hostId":{"type":"string","minLength":1,"description":"Explicit mesh host prim path."}}})";
        getState.resultSchemaJson =
            R"({"type":"object","additionalProperties":false,"required":["hostId","hostIsMesh","executionEnabled","hasSkinLayerStack","skinEnabled","hasUsdSkelBinding","skeletonId","skeletonExists","skeletonIsUsdSkelSkeleton","hasJointIndices","jointIndicesElementSize","hasJointWeights","jointWeightsElementSize","hasGeomBindTransform","lockedJointIndices","meshSkelRootId","skeletonSkelRootId","sharedSkelRoot","ready","issues"],"properties":{)"
            R"("hostId":{"type":"string","minLength":1},)"
            R"("hostIsMesh":{"type":"boolean"},)"
            R"("executionEnabled":{"type":"boolean"},)"
            R"("hasSkinLayerStack":{"type":"boolean"},)"
            R"("skinEnabled":{"type":"boolean"},)"
            R"("hasUsdSkelBinding":{"type":"boolean"},)"
            R"("skeletonId":{"oneOf":[{"type":"string","minLength":1},{"type":"null"}]},)"
            R"("skeletonExists":{"type":"boolean"},)"
            R"("skeletonIsUsdSkelSkeleton":{"type":"boolean"},)"
            R"("hasJointIndices":{"type":"boolean"},)"
            R"("jointIndicesElementSize":{"type":"integer","minimum":0,"maximum":2147483647},)"
            R"("hasJointWeights":{"type":"boolean"},)"
            R"("jointWeightsElementSize":{"type":"integer","minimum":0,"maximum":2147483647},)"
            R"("hasGeomBindTransform":{"type":"boolean"},)"
            R"("lockedJointIndices":{"type":"array","minItems":0,"items":{"type":"integer","minimum":0,"maximum":2147483647}},)"
            R"("meshSkelRootId":{"oneOf":[{"type":"string","minLength":1},{"type":"null"}]},)"
            R"("skeletonSkelRootId":{"oneOf":[{"type":"string","minLength":1},{"type":"null"}]},)"
            R"("sharedSkelRoot":{"type":"boolean"},)"
            R"("ready":{"type":"boolean"},)"
            R"("issues":{"type":"array","items":{"type":"string"}}}})";
        getState.sampleInputJson =
            R"({"hostId":"/World/Character/Body"})";
        getState.sampleResultJson =
            R"({"hostId":"/World/Character/Body","hostIsMesh":true,"executionEnabled":true,"hasSkinLayerStack":true,"skinEnabled":true,"hasUsdSkelBinding":true,"skeletonId":"/World/Character/Skeleton","skeletonExists":true,"skeletonIsUsdSkelSkeleton":true,"hasJointIndices":true,"jointIndicesElementSize":4,"hasJointWeights":true,"jointWeightsElementSize":4,"hasGeomBindTransform":true,"lockedJointIndices":[],"meshSkelRootId":"/World/Character","skeletonSkelRootId":"/World/Character","sharedSkelRoot":true,"ready":true,"issues":[]})";
        getState.execute = [this, skelData](ClayCommandContext* ctx,
                                            std::string_view argsJson) -> clay::ext::CommandOutcome {
            clay::ext::Json obj;
            if (!clay::ext::Json::Parse(argsJson, obj) || !obj.IsObject()) {
                return clay::ext::CommandOutcome::Fail(
                    "Invalid JSON arguments.", "invalid_arguments", "");
            }
            const clay::ext::Json* hostVal = obj.Get("hostId");
            if (!hostVal || !hostVal->IsString() || hostVal->AsString().empty()) {
                return clay::ext::CommandOutcome::Fail(
                    "hostId must be a non-empty string.", "invalid_arguments", "/hostId");
            }
            const std::string hostId = hostVal->AsString();

            clay::ext::UsdSkelSkinInfo info;
            std::string err;
            const auto dq = clay::ext::DeformerSkelData::MakeQuery(hostId.c_str(), nullptr, ctx);
            if (!skelData.QuerySkinInfo(dq, info, &err)) {
                return clay::ext::CommandOutcome::Fail(err.empty() ? "No USD stage" : err);
            }
            if (!info.primExists)
                return clay::ext::CommandOutcome::Fail("Skin host mesh not found");

            commandsExecuted_.fetch_add(1u, std::memory_order_relaxed);

            const bool ready = info.isMesh && info.executionEnabled && info.skinEnabled &&
                info.hasSkelBindingApi && !info.skeletonPath.empty() && info.skeletonExists &&
                info.skeletonIsUsdSkel && info.hasJointIndices && info.hasJointWeights &&
                info.hasGeomBindTransform && info.sharedSkelRoot;

            clay::ext::Json issuesArr = clay::ext::Json::Array();
            const auto addIssue = [&](bool cond, const char* msg) {
                if (!cond) issuesArr.Push(msg);
            };
            addIssue(info.isMesh, "Host is not a UsdGeomMesh.");
            addIssue(info.executionEnabled, "The host execution stack is disabled.");
            addIssue(info.skinEnabled, "Clay skin execution is disabled.");
            addIssue(info.hasSkelBindingApi, "UsdSkelBindingAPI is absent.");
            addIssue(!info.skeletonPath.empty(), "Skeleton relationship has no target.");
            addIssue(info.skeletonExists, "Skeleton target does not exist.");
            addIssue(info.skeletonIsUsdSkel, "Skeleton target is not a UsdSkelSkeleton.");
            addIssue(info.hasJointIndices, "Joint indices primvar is absent.");
            addIssue(info.hasJointWeights, "Joint weights primvar is absent.");
            addIssue(info.hasGeomBindTransform, "Geom bind transform is absent.");
            addIssue(info.sharedSkelRoot, "Mesh and skeleton do not share a UsdSkelRoot.");

            clay::ext::Json lockedArr = clay::ext::Json::Array();
            for (int32_t j : info.lockedJointIndices)
                lockedArr.Push(j);

            const clay::ext::Json result = clay::ext::Json::Object({
                {"hostId", hostId},
                {"hostIsMesh", info.isMesh},
                {"executionEnabled", info.executionEnabled},
                {"hasSkinLayerStack", info.hasSkinLayerStack},
                {"skinEnabled", info.skinEnabled},
                {"hasUsdSkelBinding", info.hasSkelBindingApi},
                {"skeletonId", NullableStringJson(info.skeletonPath)},
                {"skeletonExists", info.skeletonExists},
                {"skeletonIsUsdSkelSkeleton", info.skeletonIsUsdSkel},
                {"hasJointIndices", info.hasJointIndices},
                {"jointIndicesElementSize", std::max(0, info.jointIndicesElementSize)},
                {"hasJointWeights", info.hasJointWeights},
                {"jointWeightsElementSize", std::max(0, info.jointWeightsElementSize)},
                {"hasGeomBindTransform", info.hasGeomBindTransform},
                {"lockedJointIndices", std::move(lockedArr)},
                {"meshSkelRootId", NullableStringJson(info.meshSkelRootPath)},
                {"skeletonSkelRootId", NullableStringJson(info.skeletonSkelRootPath)},
                {"sharedSkelRoot", info.sharedSkelRoot},
                {"ready", ready},
                {"issues", std::move(issuesArr)},
            });
            return clay::ext::CommandOutcome::OkJson(result);
        };
        if (auto res = commands_.Register(host, std::move(getState)); !res) {
            error = res.Message();
            return false;
        }

        // rigging.skin.setSkeleton
        clay::ext::CommandSpec setSkeleton;
        setSkeleton.id = "rigging.skin.setSkeleton";
        setSkeleton.displayName = "Set Skin Skeleton";
        setSkeleton.description =
            "Initializes a standard UsdSkel skin binding and assigns or clears its skeleton relationship.";
        setSkeleton.category = "Rigging";
        setSkeleton.mutationKind = CLAY_COMMAND_MUTATION;
        setSkeleton.isUndoable = true;
        setSkeleton.isRepeatable = true;
        setSkeleton.inputSchemaJson =
            R"({"type":"object","additionalProperties":false,"required":["hostId","skeletonId"],"properties":{"hostId":{"type":"string","minLength":1,"description":"Explicit mesh host prim path."},"skeletonId":{"oneOf":[{"type":"string","minLength":1,"description":"UsdSkelSkeleton prim path to bind."},{"type":"null","description":"Clear the skeleton relationship."}]}}})";
        setSkeleton.resultSchemaJson =
            R"({"type":"object","additionalProperties":false,"required":["hostId","skeletonId","changed"],"properties":{"hostId":{"type":"string","minLength":1},"skeletonId":{"oneOf":[{"type":"string","minLength":1},{"type":"null"}]},"changed":{"type":"boolean"}}})";
        setSkeleton.sampleInputJson =
            R"({"hostId":"/World/Character/Body","skeletonId":"/World/Character/Skeleton"})";
        setSkeleton.sampleResultJson =
            R"({"hostId":"/World/Character/Body","skeletonId":"/World/Character/Skeleton","changed":true})";
        setSkeleton.execute = [this, skelData](ClayCommandContext* ctx,
                                               std::string_view argsJson) -> clay::ext::CommandOutcome {
            clay::ext::Json obj;
            if (!clay::ext::Json::Parse(argsJson, obj) || !obj.IsObject()) {
                return clay::ext::CommandOutcome::Fail(
                    "Invalid JSON arguments.", "invalid_arguments", "");
            }
            const clay::ext::Json* hostVal = obj.Get("hostId");
            if (!hostVal || !hostVal->IsString() || hostVal->AsString().empty()) {
                return clay::ext::CommandOutcome::Fail(
                    "hostId must be a non-empty string.", "invalid_arguments", "/hostId");
            }
            const std::string hostId = hostVal->AsString();
            std::string skeletonId;
            if (const clay::ext::Json* skelVal = obj.Get("skeletonId")) {
                if (skelVal->IsString()) {
                    skeletonId = skelVal->AsString();
                } else if (!skelVal->IsNull()) {
                    return clay::ext::CommandOutcome::Fail(
                        "skeletonId must be a string or null.", "invalid_arguments", "/skeletonId");
                }
            }

            bool changed = false;
            std::string err;
            if (!skelData.SetSkinSkeleton(
                    ctx,
                    hostId.c_str(),
                    skeletonId.empty() ? nullptr : skeletonId.c_str(),
                    changed,
                    &err)) {
                return clay::ext::CommandOutcome::Fail(
                    err.empty() ? "Failed to set skin skeleton." : err);
            }
            commandsExecuted_.fetch_add(1u, std::memory_order_relaxed);

            const clay::ext::Json result = clay::ext::Json::Object({
                {"hostId", hostId},
                {"skeletonId", NullableStringJson(skeletonId)},
                {"changed", changed},
            });
            const clay::ext::Json canonical = clay::ext::Json::Object({
                {"hostId", hostId},
                {"skeletonId", NullableStringJson(skeletonId)},
            });
            clay::ext::CommandOutcome outcome = clay::ext::CommandOutcome::OkJson(result);
            outcome.canonicalParamsJson = canonical.Dump();
            return outcome;
        };
        if (auto res = commands_.Register(host, std::move(setSkeleton)); !res) {
            error = res.Message();
            return false;
        }
        return true;
    }

    bool RegisterUsdBindingAndOperation(const clay::ext::HostContext& host, std::string& error) {
        const clay::ext::DeformerSkelData skelData = skelData_;

        clay::ext::UsdBindingConsumerSpec binding;
        binding.schemaIdentifier = "SkelBindingAPI";
        binding.typeId = "usd.skel.skin";
        binding.displayName = "Skin";
        binding.enabledProperty = "clay:deformation:skinEnabled";
        binding.deformationSource = CLAY_SCHEMA_SOURCE_USD_SKEL_BINDING_API;
        binding.order = 20;
        binding.ownedProperties = {
            "primvars:skel:jointIndices",
            "primvars:skel:jointWeights",
            "primvars:skel:jointIndices:indices",
            "primvars:skel:jointWeights:indices",
            "primvars:skel:geomBindTransform",
            "clay:deformation:skinEnabled",
        };
        binding.ownedSchemas = {"ClaySkinLayerStackAPI"};
        binding.identify = [skelData](std::string_view hostPrimPath) -> std::string {
            const std::string pathStr(hostPrimPath);
            clay::ext::UsdSkelSkinInfo info;
            if (!skelData.QuerySkinInfo(
                    clay::ext::DeformerSkelData::MakeQuery(pathStr.c_str()), info)) {
                return {};
            }
            if (!info.primExists || !info.isMesh)
                return {};
            return info.jointWeightsAttrPath;
        };
        binding.getStatus = [skelData](std::string_view hostPrimPath,
                                       std::string_view) -> clay::ext::SchemaStatusResult {
            const std::string pathStr(hostPrimPath);
            clay::ext::UsdSkelSkinInfo info;
            (void)skelData.QuerySkinInfo(
                clay::ext::DeformerSkelData::MakeQuery(pathStr.c_str()), info);
            return {ToSchemaStatusLevel(info.statusLevel), info.statusMessage};
        };
        if (auto res = schema_.RegisterUsdBindingConsumer(host, std::move(binding)); !res) {
            error = res.Message();
            return false;
        }

        return deformers_.RegisterUsdOperationBuilder(
            host,
            CLAY_DEFORM_USD_SOURCE_SKEL_BINDING_API,
            [this, skelData](const ClayDeformerBuildContext& bctx,
                             clay::ext::OperationSpec& op,
                             std::string& err) -> bool {
                clay::ext::UsdSkelSkinInfo info;
                const auto dq = clay::ext::DeformerSkelData::MakeQuery(
                    bctx.host_prim_path, bctx.host_eval_ctx);
                if (!skelData.QuerySkinInfo(dq, info)) {
                    err = "Skin binding host mesh prim is unavailable.";
                    return false;
                }
                if (info.statusLevel != CLAY_DEFORM_BINDING_RUNNING) {
                    err = info.statusMessage;
                    return false;
                }
                op.operationId = kSkinOperationId;
                op.operationVersion = kSkinOperationVersion;
                op.displayName = kSkinDisplayName;
                op.sourceType = CLAY_DEFORM_SOURCE_USD_SKEL_BINDING_API;
                op.runtimePacketKind = CLAY_DEFORM_PACKET_USD_SKEL_SKINNING;
                op.sourceSuffix = "usdSkelBinding";
                op.sourceDisplayName = "UsdSkel Binding";
                op.nodeSuffix = "claySkinLbs";
                op.inputs = SkinInputs();
                op.outputs = SkinOutputs();
                op.requiredPrimvars = SkinPrimvars();
                op.kernels = {BuildSkinKernel()};
                op.dirtyDependencies = kAllSkinningDirtyFlags;
                op.boundsCompiler = [](const clay::ext::BoundsCompileHelper& helper) {
                    return clay_skin::CompileSkinBounds(helper);
                };
                operationsBuilt_.fetch_add(1u, std::memory_order_relaxed);
                return true;
            },
            error);
    }

    bool RegisterSchemaAndUi(const clay::ext::HostContext& host, std::string& error) {
        const clay::ext::DeformerSkelData skelData = skelData_;

        clay::ext::SchemaCategorySpec cat;
        cat.schemaIdentifier = "ClayDeformationStackAPI";
        cat.category = "Deformer";
        cat.displayName = "Deformation Execution";
        if (auto res = schema_.RegisterCategory(host, cat); !res) {
            error = res.Message();
            return false;
        }

        clay::ext::SchemaPropertySpec enabledProp;
        enabledProp.schemaIdentifier = "ClayDeformationStackAPI";
        enabledProp.propertyId = "clay:deformation:skinEnabled";
        enabledProp.displayOrder = 0;
        if (auto res = schema_.RegisterProperty(host, enabledProp); !res) {
            error = res.Message();
            return false;
        }

        clay::ext::SchemaViewSpec view;
        view.viewId = "usd.skel.skin";
        view.consumerTypeId = "usd.skel.skin";
        view.schemaIdentifier = "SkelBindingAPI";
        view.kind = CLAY_SCHEMA_VIEW_APPLIED_API;
        view.displayName = "Skin";
        view.coveredProperties = {
            "skel:skeleton",
            "skel:animationSource",
            "primvars:skel:jointIndices",
            "primvars:skel:jointIndices:indices",
            "primvars:skel:jointWeights",
            "primvars:skel:jointWeights:indices",
        };
        view.isAvailable = [skelData](std::string_view primary, std::span<const char* const>) -> bool {
            const std::string primStr(primary);
            clay::ext::UsdSkelSkinInfo info;
            return skelData.QuerySkinInfo(
                       clay::ext::DeformerSkelData::MakeQuery(primStr.c_str()), info) &&
                   info.primExists && info.isMesh;
        };
        view.draw = [skelData](const clay::ext::InspectorContext& inspector) {
            const std::string primaryPath(inspector.PrimaryPrimPath());
            clay::ext::UsdSkelSkinInfo info;
            if (!skelData.QuerySkinInfo(
                    clay::ext::DeformerSkelData::MakeQuery(primaryPath.c_str()), info) ||
                !info.primExists) {
                inspector.Ui().TextColored({0.95f, 0.35f, 0.35f, 1.0f}, "Skin host mesh is unavailable.");
                return;
            }

            const std::string vertStr = std::to_string(info.vertexCount);
            const std::string infStr = std::to_string(std::max(0, info.jointIndicesElementSize));
            const std::array<ClayStatsBarItem, 2> stats{{
                {sizeof(ClayStatsBarItem), vertStr.c_str(), "Vertices"},
                {sizeof(ClayStatsBarItem), infStr.c_str(), "Influences / Point"},
            }};
            inspector.DrawStatsBar("skin_binding_stats", stats, 2);

            if (info.statusLevel != CLAY_DEFORM_BINDING_RUNNING && !info.statusMessage.empty()) {
                inspector.DrawPropertyMessageBox(
                    "skin_binding_status", info.statusMessage.c_str(), CLAY_SEVERITY_WARNING);
            }
            if (info.skinningMethod != "classicLinear") {
                inspector.DrawPropertyMessageBox(
                    "skin_method_support",
                    "This skinning method is retained for interchange. Clay currently evaluates linear blend skinning.",
                    CLAY_SEVERITY_WARNING);
            }

            std::string currentSkeletonId = info.hasSkelBindingApi ? info.skeletonPath : std::string{};
            clay::ext::InspectorRowOptions skelOpts;
            skelOpts.tooltip =
                "Skeleton that supplies joints and bind transforms for this skinned mesh.\n"
                "Assign a compatible skeleton with complete skin-binding data.";
            if (inspector.PrimRefRow("Skeleton", currentSkeletonId, "rigging.skeleton", skelOpts)) {
                const auto targets = inspector.TargetPrimPaths();
                if (targets.empty()) {
                    const std::string args = clay::ext::Json::Object({
                        {"hostId", primaryPath},
                        {"skeletonId", NullableStringJson(currentSkeletonId)},
                    }).Dump();
                    (void)inspector.ExecuteCommand("rigging.skin.setSkeleton", args.c_str());
                } else {
                    for (const char* target : targets) {
                        if (!target || !*target) continue;
                        if (primaryPath != target) {
                            clay::ext::UsdSkelSkinInfo tinfo;
                            if (!skelData.QuerySkinInfo(
                                    clay::ext::DeformerSkelData::MakeQuery(target), tinfo) ||
                                !tinfo.isMesh || !tinfo.hasSkelBindingApi) {
                                continue;
                            }
                        }
                        const std::string args = clay::ext::Json::Object({
                            {"hostId", std::string(target)},
                            {"skeletonId", NullableStringJson(currentSkeletonId)},
                        }).Dump();
                        (void)inspector.ExecuteCommand("rigging.skin.setSkeleton", args.c_str());
                    }
                }
            }

            if (inspector.DrawPropertyRowButton("Weights", "open_skin_editor", "Open Skin Editor")) {
                const std::string args = clay::ext::Json::Object({
                    {"meshId", primaryPath},
                    {"active", true},
                }).Dump();
                (void)inspector.OpenEditor("skin_editor", "activate", args.c_str());
            }
        };
        return ui_.RegisterSchemaView(host, std::move(view), error);
    }

    clay::ext::DeformerSkelData skelData_;
    clay::ext::DeformerRegistry deformers_;
    clay::ext::CommandRegistry commands_;
    clay::ext::SchemaRegistry schema_;
    clay::ext::UiRegistry ui_;
    uint64_t reloadCount_ = 0u;
    std::atomic<uint64_t> operationsBuilt_{0u};
    std::atomic<uint64_t> commandsExecuted_{0u};
};

} // namespace

CLAY_REGISTER_EXTENSION(SkinDeformerExtension)
