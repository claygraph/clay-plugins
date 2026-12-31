#include "BlendshapeBounds.h"

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {

constexpr const char* kUsdBlendshapeOperationId = "clay.blendshape.usd";
constexpr int32_t kUsdBlendshapeOperationVersion = 1;
constexpr const char* kUsdBlendshapeDisplayName = "Blendshapes";
constexpr const char* kBlendshapeShaderSpvPath = "Shaders/compiled/blendshape.comp.spv";

constexpr const char* kPointDeltasName = "pointDeltas";
constexpr const char* kNormalDeltasName = "normalDeltas";
constexpr const char* kRangesName = "ranges";
constexpr const char* kWeightsName = "weights";
constexpr const char* kParametersName = "blendShapeParameters";
constexpr const char* kTargetPayloadCacheScope = "clay.blendshape.usd:packedTargets";

constexpr uint32_t kBaseBlendshapeDirtyFlags =
    CLAY_DEFORM_DIRTY_REST_POSITIONS |
    CLAY_DEFORM_DIRTY_TOPOLOGY |
    CLAY_DEFORM_DIRTY_WEIGHTS |
    CLAY_DEFORM_DIRTY_BINDING;

inline void HashCombine(uint64_t& seed, uint64_t v) noexcept {
    seed ^= v + 0x9e3779b97f4a7c15ull + (seed << 6) + (seed >> 2);
}

ClaySchemaStatusLevel ToSchemaStatusLevel(ClayDeformerBindingStatusLevel level) noexcept {
    switch (level) {
        case CLAY_DEFORM_BINDING_RUNNING: return CLAY_SCHEMA_STATUS_RUNNING;
        case CLAY_DEFORM_BINDING_WARNING: return CLAY_SCHEMA_STATUS_WARNING;
        case CLAY_DEFORM_BINDING_DISABLED:
        default: return CLAY_SCHEMA_STATUS_DISABLED;
    }
}

struct PackedTargetCache {
    std::vector<uint8_t> rangesBytes;
    std::vector<uint8_t> pointDeltaBytes;
    std::vector<uint8_t> normalDeltaBytes;
    std::string hostPath;
    uint64_t authoredRevision = 0u;
    uint64_t targetSignature = 0u;
    uint64_t vertexCount = 0u;
    uint64_t expectedDeltaCount = 0u;
    int32_t targetCount = 0;
    int32_t subShapeCount = 0;
    bool valid = false;

    bool Ensure(const clay::ext::DeformerBlendshapeData& bsData,
                const ClayDeformerPayloadQuery& query,
                std::string& error) {
        const std::string host = query.mesh_prim_path ? std::string(query.mesh_prim_path) : std::string{};
        const ClayBlendshapeDataQuery dq = clay::ext::DeformerBlendshapeData::MakeQuery(
            host.c_str(), CLAY_BLENDSHAPE_QUERY_NONE, query.host_eval_ctx);

        uint64_t authoredRev = 0u;
        uint64_t targetSig = 0u;
        (void)bsData.QueryTargetCacheKey(dq, authoredRev, targetSig);

        const uint64_t vCount = query.vertex_count;
        const uint64_t deltaCount = query.blendshape_delta_count;
        const int32_t tCount = query.blendshape_target_count;
        const int32_t sCount = query.blendshape_subshape_count;
        if (valid && host == hostPath &&
            authoredRev == authoredRevision &&
            targetSig == targetSignature &&
            vCount == vertexCount &&
            deltaCount == expectedDeltaCount &&
            tCount == targetCount &&
            sCount == subShapeCount) {
            return true;
        }

        std::vector<uint8_t> nextRanges;
        std::vector<uint8_t> nextPts;
        std::vector<uint8_t> nextNorms;
        if (!bsData.PackDeltas(dq, vCount, nextRanges, nextPts, nextNorms, &error)) {
            valid = false;
            if (error.empty())
                error = "Failed to pack blendshape targets.";
            return false;
        }

        rangesBytes = std::move(nextRanges);
        pointDeltaBytes = std::move(nextPts);
        normalDeltaBytes = std::move(nextNorms);
        hostPath = host;
        authoredRevision = authoredRev;
        targetSignature = targetSig;
        vertexCount = vCount;
        expectedDeltaCount = deltaCount;
        targetCount = tCount;
        subShapeCount = sCount;
        valid = true;
        return true;
    }
};

void CopyPaddedSlice(std::vector<uint8_t>& out, uint64_t slotByteSize, const std::vector<uint8_t>& src) {
    out.assign(static_cast<size_t>(slotByteSize), 0u);
    const size_t copyBytes = std::min(out.size(), src.size());
    if (copyBytes > 0u)
        std::memcpy(out.data(), src.data(), copyBytes);
}

std::vector<clay::ext::StreamRef> UsdBlendshapeInputs() {
    return {
        {CLAY_DEFORM_STREAM_INPUT_POINTS, CLAY_DEFORM_SPACE_MESH_LOCAL, "inputPoints"},
        {CLAY_DEFORM_STREAM_TOPOLOGY, CLAY_DEFORM_SPACE_MESH_LOCAL, "topology"},
        {CLAY_DEFORM_STREAM_INPUT_NORMALS, CLAY_DEFORM_SPACE_MESH_LOCAL, "inputNormals"},
        {CLAY_DEFORM_STREAM_INPUT_TANGENT_FRAMES, CLAY_DEFORM_SPACE_MESH_LOCAL, "inputTangentFrames"},
        {CLAY_DEFORM_STREAM_BLENDSHAPE_DELTAS, CLAY_DEFORM_SPACE_MESH_LOCAL, kRangesName},
        {CLAY_DEFORM_STREAM_BLENDSHAPE_DELTAS, CLAY_DEFORM_SPACE_MESH_LOCAL, kPointDeltasName},
        {CLAY_DEFORM_STREAM_BLENDSHAPE_DELTAS, CLAY_DEFORM_SPACE_MESH_LOCAL, kNormalDeltasName},
        {CLAY_DEFORM_STREAM_BLENDSHAPE_WEIGHTS, CLAY_DEFORM_SPACE_UNKNOWN, kWeightsName},
        {CLAY_DEFORM_STREAM_PARAMETER_BLOCK, CLAY_DEFORM_SPACE_UNKNOWN, kParametersName},
    };
}

std::vector<clay::ext::StreamRef> UsdBlendshapeOutputs() {
    return {
        {CLAY_DEFORM_STREAM_EVALUATED_POINTS, CLAY_DEFORM_SPACE_MESH_LOCAL, "points"},
        {CLAY_DEFORM_STREAM_EVALUATED_NORMALS, CLAY_DEFORM_SPACE_MESH_LOCAL, "normals"},
        {CLAY_DEFORM_STREAM_EVALUATED_TANGENT_FRAMES, CLAY_DEFORM_SPACE_MESH_LOCAL, "tangentFrames"},
    };
}

clay::ext::KernelSpec BuildUsdBlendshapeKernel() {
    clay::ext::KernelSpec kernel;
    kernel.adapter = CLAY_DEFORM_ADAPTER_VULKAN_COMPUTE;
    kernel.shaderSpvPath = kBlendshapeShaderSpvPath;
    kernel.entryPoint = "main";
    kernel.workgroupSizeX = 64u;
    kernel.workgroupSizeY = 1u;
    kernel.workgroupSizeZ = 1u;
    kernel.dispatchMode = CLAY_DEFORM_DISPATCH_VERTEX_AND_CORNER;
    kernel.allowInPlace = false;
    kernel.bindings = {
        {CLAY_DEFORM_STREAM_INPUT_POINTS, "inputPoints", 0u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_TOPOLOGY, "topology", 1u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_INPUT_NORMALS, "inputNormals", 2u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_INPUT_TANGENT_FRAMES, "inputTangentFrames", 3u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_BLENDSHAPE_DELTAS, kRangesName, 4u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_BLENDSHAPE_DELTAS, kPointDeltasName, 5u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_BLENDSHAPE_DELTAS, kNormalDeltasName, 6u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_BLENDSHAPE_WEIGHTS, kWeightsName, 7u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_PARAMETER_BLOCK, kParametersName, 8u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_EVALUATED_POINTS, "points", 9u, CLAY_DEFORM_ACCESS_WRITE, "", 0u},
        {CLAY_DEFORM_STREAM_EVALUATED_NORMALS, "normals", 10u, CLAY_DEFORM_ACCESS_WRITE, "", 0u},
        {CLAY_DEFORM_STREAM_EVALUATED_TANGENT_FRAMES, "tangentFrames", 11u, CLAY_DEFORM_ACCESS_WRITE, "", 0u},
    };
    return kernel;
}

clay::ext::KernelManifestSpec MakeBlendshapeKernelManifest() {
    clay::ext::KernelManifestSpec manifest;
    manifest.operationId = kUsdBlendshapeOperationId;
    manifest.operationVersion = kUsdBlendshapeOperationVersion;
    manifest.displayName = kUsdBlendshapeDisplayName;
    manifest.kernel = BuildUsdBlendshapeKernel();
    manifest.inputs = UsdBlendshapeInputs();
    manifest.outputs = UsdBlendshapeOutputs();
    manifest.resourceLayouts = {
        {CLAY_DEFORM_STREAM_TOPOLOGY, "topology",
         CLAY_DEFORM_CARDINALITY_FACE_VARYING_COUNT, 0u, static_cast<uint32_t>(sizeof(uint32_t)),
         true, false, false, CLAY_DEFORM_REFRESH_STATIC, CLAY_DEFORM_SHARE_LOCAL},
        {CLAY_DEFORM_STREAM_BLENDSHAPE_DELTAS, kRangesName,
         CLAY_DEFORM_CARDINALITY_VERTEX_COUNT, 0u, static_cast<uint32_t>(sizeof(uint32_t) * 2u),
         true, false, false, CLAY_DEFORM_REFRESH_STATIC, CLAY_DEFORM_SHARE_LOCAL},
        {CLAY_DEFORM_STREAM_BLENDSHAPE_DELTAS, kPointDeltasName,
         CLAY_DEFORM_CARDINALITY_BLENDSHAPE_DELTA_COUNT, 0u, static_cast<uint32_t>(sizeof(float) * 4u),
         true, false, false, CLAY_DEFORM_REFRESH_STATIC, CLAY_DEFORM_SHARE_LOCAL},
        {CLAY_DEFORM_STREAM_BLENDSHAPE_DELTAS, kNormalDeltasName,
         CLAY_DEFORM_CARDINALITY_BLENDSHAPE_DELTA_COUNT, 0u, static_cast<uint32_t>(sizeof(float) * 4u),
         true, false, false, CLAY_DEFORM_REFRESH_STATIC, CLAY_DEFORM_SHARE_LOCAL},
        {CLAY_DEFORM_STREAM_BLENDSHAPE_WEIGHTS, kWeightsName,
         CLAY_DEFORM_CARDINALITY_BLENDSHAPE_SUBSHAPE_COUNT, 0u, static_cast<uint32_t>(sizeof(float)),
         true, false, false, CLAY_DEFORM_REFRESH_DYNAMIC, CLAY_DEFORM_SHARE_LOCAL},
        {CLAY_DEFORM_STREAM_PARAMETER_BLOCK, kParametersName,
         CLAY_DEFORM_CARDINALITY_FIXED_COUNT, 1u, static_cast<uint32_t>(sizeof(uint32_t) * 4u),
         true, false, false, CLAY_DEFORM_REFRESH_DYNAMIC, CLAY_DEFORM_SHARE_LOCAL},
    };
    manifest.featureFlags = {
        "usdSkelBlendShapes",
        "usdSkelInbetweens",
        "packedBlendshapeDeltas",
    };
    return manifest;
}

class BlendshapeDeformerExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        bsData_ = clay::ext::DeformerBlendshapeData(host);
        if (!bsData_.Valid()) {
            error = "Host does not provide clay.deformer.blendshape_data.";
            return false;
        }

        if (!deformers_.RegisterKernel(host, MakeBlendshapeKernelManifest(), error))
            return false;
        if (!RegisterPayloadProviders(host, error))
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
        deformers_.Clear();
        bsData_ = {};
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
    bool RegisterPayloadProviders(const clay::ext::HostContext& host, std::string& error) {
        const clay::ext::DeformerBlendshapeData bsData = bsData_;

        auto makeTargetProvider = [bsData](const char* name, int which) {
            clay::ext::PayloadProviderSpec p;
            p.operationId = kUsdBlendshapeOperationId;
            p.operationVersion = kUsdBlendshapeOperationVersion;
            p.stream = CLAY_DEFORM_STREAM_BLENDSHAPE_DELTAS;
            p.name = name;
            p.cacheScopeId = kTargetPayloadCacheScope;
            p.createCache = []() -> void* { return new PackedTargetCache(); };
            p.destroyCache = [](void* inst) { delete static_cast<PackedTargetCache*>(inst); };
            p.buildPayload = [bsData, which](const ClayDeformerPayloadQuery& query,
                                             std::vector<uint8_t>& bytes,
                                             std::string& err) -> bool {
                if (query.has_packet == CLAY_FALSE)
                    return false;
                PackedTargetCache fallback;
                PackedTargetCache* cache = query.cache_instance
                    ? static_cast<PackedTargetCache*>(query.cache_instance)
                    : &fallback;
                if (!cache->Ensure(bsData, query, err))
                    return false;
                const auto& src = (which == 0)
                    ? cache->rangesBytes
                    : (which == 1 ? cache->pointDeltaBytes : cache->normalDeltaBytes);
                CopyPaddedSlice(bytes, query.slot_byte_size, src);
                return true;
            };
            p.buildDependencyStamp = [bsData](const ClayDeformerPayloadQuery& query,
                                              const ClayDeformerDependencyStampSink& sink) -> bool {
                const auto dq = clay::ext::DeformerBlendshapeData::MakeQuery(
                    query.mesh_prim_path, CLAY_BLENDSHAPE_QUERY_NONE, query.host_eval_ctx);
                return bsData.StampTargets(dq, sink);
            };
            return p;
        };

        if (!deformers_.RegisterPayloadProvider(host, makeTargetProvider(kRangesName, 0), error))
            return false;
        if (!deformers_.RegisterPayloadProvider(host, makeTargetProvider(kPointDeltasName, 1), error))
            return false;
        if (!deformers_.RegisterPayloadProvider(host, makeTargetProvider(kNormalDeltasName, 2), error))
            return false;

        // weights
        clay::ext::PayloadProviderSpec weights;
        weights.operationId = kUsdBlendshapeOperationId;
        weights.operationVersion = kUsdBlendshapeOperationVersion;
        weights.stream = CLAY_DEFORM_STREAM_BLENDSHAPE_WEIGHTS;
        weights.name = kWeightsName;
        weights.createCache = [bsData]() -> void* { return bsData.CreateWeightCache(); };
        weights.destroyCache = [bsData](void* c) { bsData.DestroyWeightCache(c); };
        weights.buildPayload = [bsData](const ClayDeformerPayloadQuery& query,
                                        std::vector<uint8_t>& bytes,
                                        std::string& err) -> bool {
            const auto dq = clay::ext::DeformerBlendshapeData::MakeQuery(
                query.mesh_prim_path, CLAY_BLENDSHAPE_QUERY_NONE, query.host_eval_ctx);
            return bsData.EvaluateWeights(dq, query.cache_instance, bytes, &err);
        };
        weights.buildDependencyStamp = [bsData](const ClayDeformerPayloadQuery& query,
                                                const ClayDeformerDependencyStampSink& sink) -> bool {
            const auto dq = clay::ext::DeformerBlendshapeData::MakeQuery(
                query.mesh_prim_path, CLAY_BLENDSHAPE_QUERY_NONE, query.host_eval_ctx);
            return bsData.StampWeights(dq, query.cache_instance, sink);
        };
        if (!deformers_.RegisterPayloadProvider(host, std::move(weights), error))
            return false;

        // blendShapeParameters
        clay::ext::PayloadProviderSpec parameters;
        parameters.operationId = kUsdBlendshapeOperationId;
        parameters.operationVersion = kUsdBlendshapeOperationVersion;
        parameters.stream = CLAY_DEFORM_STREAM_PARAMETER_BLOCK;
        parameters.name = kParametersName;
        parameters.buildPayload = [](const ClayDeformerPayloadQuery& query,
                                     std::vector<uint8_t>& bytes,
                                     std::string&) -> bool {
            if (query.has_packet == CLAY_FALSE)
                return false;
            bytes.assign(static_cast<size_t>(query.slot_byte_size), 0u);
            if (bytes.size() < sizeof(uint32_t) * 4u)
                return true;
            const std::array<uint32_t, 4> values{
                static_cast<uint32_t>(query.vertex_count),
                static_cast<uint32_t>(query.face_varying_count),
                static_cast<uint32_t>(std::min<uint64_t>(
                    query.blendshape_delta_count,
                    std::numeric_limits<uint32_t>::max())),
                query.has_blendshape_normal_offsets != CLAY_FALSE ? 1u : 0u,
            };
            std::memcpy(bytes.data(), values.data(), sizeof(values));
            return true;
        };
        parameters.buildDependencyStamp = [](const ClayDeformerPayloadQuery& query,
                                             const ClayDeformerDependencyStampSink& sink) -> bool {
            if (query.has_packet != CLAY_FALSE && sink.add_supplemental) {
                uint64_t seed = 0u;
                HashCombine(seed, query.vertex_count);
                HashCombine(seed, query.face_varying_count);
                HashCombine(seed, static_cast<uint64_t>(query.blendshape_target_count));
                HashCombine(seed, static_cast<uint64_t>(query.blendshape_subshape_count));
                HashCombine(seed, query.blendshape_delta_count);
                HashCombine(seed, static_cast<uint64_t>(query.has_blendshape_normal_offsets));
                sink.add_supplemental(sink.host_ctx, seed);
            } else if (sink.add_mesh_authored_rev) {
                sink.add_mesh_authored_rev(sink.host_ctx);
            }
            return true;
        };
        return deformers_.RegisterPayloadProvider(host, std::move(parameters), error);
    }

    bool RegisterUsdBindingAndOperation(const clay::ext::HostContext& host, std::string& error) {
        const clay::ext::DeformerBlendshapeData bsData = bsData_;

        clay::ext::UsdBindingConsumerSpec binding;
        binding.schemaIdentifier = "SkelBindingAPI";
        binding.typeId = "usd.skel.blendshape";
        binding.displayName = "Blend Shapes";
        binding.enabledProperty = "clay:deformation:blendshapeEnabled";
        binding.deformationSource = CLAY_SCHEMA_SOURCE_USD_BLEND_SHAPE;
        binding.order = 10;
        binding.ownedProperties = {
            "skel:blendShapes",
            "skel:blendShapeTargets",
            "clay:deformation:blendshapeEnabled",
        };
        binding.identify = [bsData](std::string_view hostPrimPath) -> std::string {
            const std::string pathStr(hostPrimPath);
            clay::ext::UsdBlendshapeInfo info;
            if (!bsData.QueryInfo(
                    clay::ext::DeformerBlendshapeData::MakeQuery(pathStr.c_str()), info)) {
                return {};
            }
            if (!info.primExists || !info.isMesh)
                return {};
            return info.targetsRelPath;
        };
        binding.getStatus = [bsData](std::string_view hostPrimPath,
                                     std::string_view) -> clay::ext::SchemaStatusResult {
            const std::string pathStr(hostPrimPath);
            clay::ext::UsdBlendshapeInfo info;
            (void)bsData.QueryInfo(
                clay::ext::DeformerBlendshapeData::MakeQuery(pathStr.c_str()), info);
            return {ToSchemaStatusLevel(info.statusLevel), info.statusMessage};
        };
        if (auto res = schema_.RegisterUsdBindingConsumer(host, std::move(binding)); !res) {
            error = res.Message();
            return false;
        }

        return deformers_.RegisterUsdOperationBuilder(
            host,
            CLAY_DEFORM_USD_SOURCE_BLENDSHAPE,
            [this, bsData](const ClayDeformerBuildContext& bctx,
                           clay::ext::OperationSpec& op,
                           std::string& err) -> bool {
                clay::ext::UsdBlendshapeInfo info;
                const auto dq = clay::ext::DeformerBlendshapeData::MakeQuery(
                    bctx.host_prim_path, CLAY_BLENDSHAPE_QUERY_SIGNATURE, bctx.host_eval_ctx);
                if (!bsData.QueryInfo(dq, info)) {
                    err = "Blendshape binding host mesh prim is unavailable.";
                    return false;
                }
                if (info.statusLevel != CLAY_DEFORM_BINDING_RUNNING) {
                    err = info.statusMessage;
                    return false;
                }
                op.operationId = kUsdBlendshapeOperationId;
                op.operationVersion = kUsdBlendshapeOperationVersion;
                op.displayName = kUsdBlendshapeDisplayName;
                op.sourceType = CLAY_DEFORM_SOURCE_USD_BLENDSHAPE;
                op.runtimePacketKind = CLAY_DEFORM_PACKET_USD_BLENDSHAPE;
                op.sourceSuffix = "usdBlendshapeBinding";
                op.sourceDisplayName = "UsdSkel Blendshapes";
                op.nodeSuffix = "clayBlendshape";
                op.inputs = UsdBlendshapeInputs();
                op.outputs = UsdBlendshapeOutputs();
                op.kernels = {BuildUsdBlendshapeKernel()};
                op.dirtyDependencies = kBaseBlendshapeDirtyFlags |
                    (info.timeDependent ? CLAY_DEFORM_DIRTY_TIME : 0u);
                op.contentSignature = info.targetContentSignature;
                op.boundsCompiler = [](const clay::ext::BoundsCompileHelper& helper) {
                    return clay_blendshape::CompileBlendshapeBounds(helper);
                };
                operationsBuilt_.fetch_add(1u, std::memory_order_relaxed);
                return true;
            },
            error);
    }

    bool RegisterSchemaAndUi(const clay::ext::HostContext& host, std::string& error) {
        const clay::ext::DeformerBlendshapeData bsData = bsData_;

        clay::ext::SchemaPropertySpec enabledProp;
        enabledProp.schemaIdentifier = "ClayDeformationStackAPI";
        enabledProp.propertyId = "clay:deformation:blendshapeEnabled";
        enabledProp.displayOrder = 1;
        if (auto res = schema_.RegisterProperty(host, enabledProp); !res) {
            error = res.Message();
            return false;
        }

        clay::ext::SchemaViewSpec view;
        view.viewId = "usd.skel.blendshape";
        view.consumerTypeId = "usd.skel.blendshape";
        view.schemaIdentifier = "SkelBindingAPI";
        view.kind = CLAY_SCHEMA_VIEW_APPLIED_API;
        view.displayName = "Blend Shapes";
        view.coveredProperties = {
            "skel:blendShapes",
            "skel:blendShapeTargets",
        };
        view.isAvailable = [bsData](std::string_view primary, std::span<const char* const>) -> bool {
            const std::string primStr(primary);
            clay::ext::UsdBlendshapeInfo info;
            return bsData.QueryInfo(
                       clay::ext::DeformerBlendshapeData::MakeQuery(primStr.c_str()), info) &&
                   info.primExists && info.isMesh;
        };
        view.draw = [bsData](const clay::ext::InspectorContext& inspector) {
            const std::string primaryPath(inspector.PrimaryPrimPath());
            clay::ext::UsdBlendshapeInfo info;
            if (!bsData.QueryInfo(
                    clay::ext::DeformerBlendshapeData::MakeQuery(
                        primaryPath.c_str(), CLAY_BLENDSHAPE_QUERY_INSPECTOR),
                    info)) {
                return;
            }

            const std::vector<std::string>& names = info.blendshapeNames;
            const std::string nameCountStr = std::to_string(names.size());
            const std::string targetCountStr = std::to_string(info.targetPathCount);
            const std::array<ClayStatsBarItem, 2> stats{{
                {sizeof(ClayStatsBarItem), nameCountStr.c_str(), "Blend Shapes"},
                {sizeof(ClayStatsBarItem), targetCountStr.c_str(), "Target Prims"},
            }};
            inspector.DrawStatsBar("blendshape_binding_stats", stats, 2);

            if (!info.validCounts) {
                inspector.DrawPropertyMessageBox(
                    "blendshape_binding_status",
                    "Blend-shape names and target counts differ. Repair the binding in the Blend Shape Editor.",
                    CLAY_SEVERITY_WARNING);
            }

            if (inspector.DrawPropertyRowButton("Targets", "open_blendshape_editor", "Open Blend Shape Editor")) {
                const std::string args = clay::ext::Json::Object({{"meshId", primaryPath}}).Dump();
                (void)inspector.OpenEditor("blendshape_editor", "activate", args.c_str());
            }

            if (!info.validCounts || names.empty())
                return;

            const bool followsSkeleton = info.followsSkeleton;
            const bool composedPlayback = info.composedPlayback;
            const bool writable = info.writable;
            const bool activeClip = info.activeClip;
            const bool canBind = info.canBind;
            const bool canKey = info.canKey;
            const std::string& animPath = info.animationPath;
            const std::string& animName = info.animationName;
            const std::string& skelPath = info.skeletonPath;
            const std::string& skelName = info.skeletonName;

            inspector.DrawSubsectionHeader("Animation");

            if (followsSkeleton || composedPlayback) {
                inspector.DrawPropertyRowText(
                    "USD Animation",
                    "blendshape_resolved_clip",
                    animName.empty() ? "(None)" : animName.c_str(),
                    animPath.empty() ? nullptr : animPath.c_str(),
                    false);
            } else {
                std::string clip = animPath;
                clay::ext::InspectorRowOptions opts;
                opts.tooltip = "Choose an existing USD clip to drive these weights.";
                if (inspector.PrimRefRow("USD Animation", clip, "animation.skelClip", opts) &&
                    canBind && !clip.empty()) {
                    const auto targets = inspector.TargetPrimPaths();
                    if (targets.empty()) {
                        const std::string args = clay::ext::Json::Object({
                            {"meshId", primaryPath},
                            {"animationId", clip},
                        }).Dump();
                        (void)inspector.ExecuteCommand("blendshape.bindAnimation", args.c_str());
                    } else {
                        for (const char* target : targets) {
                            if (!target || !*target) continue;
                            clay::ext::UsdBlendshapeInfo tinfo;
                            if (!bsData.QueryInfo(
                                    clay::ext::DeformerBlendshapeData::MakeQuery(
                                        target, CLAY_BLENDSHAPE_QUERY_INSPECTOR),
                                    tinfo) ||
                                !tinfo.isMesh || !tinfo.hasTargets ||
                                tinfo.followsSkeleton || tinfo.appliedTake) {
                                continue;
                            }
                            const std::string args = clay::ext::Json::Object({
                                {"meshId", std::string(target)},
                                {"animationId", clip},
                            }).Dump();
                            (void)inspector.ExecuteCommand("blendshape.bindAnimation", args.c_str());
                        }
                    }
                    return;
                }
            }

            if (followsSkeleton) {
                const std::string label = "From " + skelName;
                inspector.Ui().TextDisabled(label.c_str());
            }
            if (composedPlayback) {
                inspector.Ui().TextDisabled("Playback is controlled by a Take or Mixer.");
            } else if ((animPath.empty() || skelPath.empty()) &&
                       canBind && inspector.TargetPrimPaths().size() <= 1u) {
                const char* btnLabel = animPath.empty() ? "Create Animation" : "Use This Clip";
                if (inspector.Ui().Button(btnLabel, -1.0f, 0.0f)) {
                    clay::ext::Json argsObj = clay::ext::Json::Object({{"meshId", primaryPath}});
                    if (!animPath.empty())
                        argsObj.Set("animationId", animPath);
                    const std::string args = argsObj.Dump();
                    if (inspector.ExecuteCommand("blendshape.bindAnimation", args.c_str())) {
                        clay::ext::UsdBlendshapeInfo refreshed;
                        if (bsData.QueryInfo(
                                clay::ext::DeformerBlendshapeData::MakeQuery(
                                    primaryPath.c_str(), CLAY_BLENDSHAPE_QUERY_INSPECTOR),
                                refreshed) &&
                            !refreshed.animationPath.empty() &&
                            !refreshed.skeletonPath.empty()) {
                            (void)bsData.EditClip(
                                refreshed.animationPath.c_str(), refreshed.skeletonPath.c_str());
                        }
                    }
                    return;
                }
            } else if (!animPath.empty() && !activeClip && !skelPath.empty()) {
                if (inspector.Ui().Button("Edit Animation", -1.0f, 0.0f))
                    (void)bsData.EditClip(animPath.c_str(), skelPath.c_str());
            } else if (!writable) {
                inspector.Ui().TextDisabled("USD animation is read-only in the current layer.");
            } else if (skelPath.empty() && !animPath.empty()) {
                inspector.Ui().TextDisabled("Choose a USD clip to set up its skeleton binding.");
            }

            inspector.DrawSubsectionHeader("Weights");

            for (size_t i = 0; i < names.size(); ++i) {
                const std::string& name = names[i];
                const std::string rowId = "blendshape_clip_weight_" + name;
                if (canKey) {
                    (void)inspector.DrawIndexedAnimatableFloat(
                        name.c_str(),
                        rowId.c_str(),
                        "blendshape.weights",
                        static_cast<int32_t>(i),
                        "Weight in the active USD clip. Meshes using this channel share its keys.");
                } else {
                    const float val = (i < info.evaluatedWeights.size()) ? info.evaluatedWeights[i] : 0.0f;
                    char formatted[64]{};
                    std::snprintf(formatted, sizeof(formatted), "%.3f", static_cast<double>(val));
                    inspector.DrawPropertyRowText(
                        name.c_str(),
                        rowId.c_str(),
                        formatted,
                        "Edit the resolved USD animation to key this weight.",
                        true);
                }
            }
        };
        return ui_.RegisterSchemaView(host, std::move(view), error);
    }

    clay::ext::DeformerBlendshapeData bsData_;
    clay::ext::DeformerRegistry deformers_;
    clay::ext::SchemaRegistry schema_;
    clay::ext::UiRegistry ui_;
    uint64_t reloadCount_ = 0u;
    std::atomic<uint64_t> operationsBuilt_{0u};
};

} // namespace

CLAY_REGISTER_EXTENSION(BlendshapeDeformerExtension)
