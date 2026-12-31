#include <clay_ext/clay_ext.hpp>

#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

namespace clay_alembic {
namespace {

constexpr const char* kSchemaId = "ClayAlembicCacheAPI";
constexpr const char* kConsumerTypeId = "deform.alembic";
constexpr const char* kOperationId = "clay.alembic";
constexpr int32_t kOperationVersion = 1;
constexpr const char* kDisplayName = "Alembic Cache";

struct PlaybackParams {
    double speed = 1.0;
    double offset = 0.0;
    bool loop = false;
    bool held = false;
};

uint64_t HashCombine(uint64_t seed, uint64_t value) noexcept {
    return seed ^ (value + 0x9e3779b97f4a7c15ull + (seed << 6u) + (seed >> 2u));
}

uint64_t HashBytes(uint64_t seed, const uint8_t* data, uint64_t size) noexcept {
    if (!data || size == 0u)
        return seed;
    uint64_t h = 14695981039346656037ull;
    for (uint64_t i = 0; i < size; ++i) {
        h ^= static_cast<uint64_t>(data[i]);
        h *= 1099511628211ull;
    }
    return HashCombine(seed, h);
}

uint64_t ResidentSample(uint64_t first, uint64_t second, bool bufferB) noexcept {
    // Adjacent sample intervals alternate physical A/B roles. Advancing one
    // sample replaces only the retired endpoint, keeping the shared one resident.
    return bufferB == ((first & 1u) != 0u) ? first : second;
}

bool IsFiniteBBox(const ClayBBox3& b) noexcept {
    return std::isfinite(b.min.x) && std::isfinite(b.min.y) && std::isfinite(b.min.z) &&
           std::isfinite(b.max.x) && std::isfinite(b.max.y) && std::isfinite(b.max.z) &&
           b.min.x <= b.max.x && b.min.y <= b.max.y && b.min.z <= b.max.z;
}

std::string MakeBindingKey(const char* meshPrimPath, const char* consumerPath) {
    std::string key = meshPrimPath ? meshPrimPath : "";
    key.push_back('|');
    if (consumerPath)
        key += consumerPath;
    return key;
}

bool DecodePlaybackParams(const ClayDeformerPayloadQuery& query,
                          PlaybackParams& out) noexcept {
    if (!query.node_parameter_data || query.node_parameter_size < sizeof(double) * 4u)
        return false;
    double values[4]{};
    std::memcpy(values, query.node_parameter_data, sizeof(values));
    out.speed = values[0];
    out.offset = values[1];
    out.loop = values[2] != 0.0;
    out.held = values[3] != 0.0;
    return true;
}

std::vector<clay::ext::StreamRef> AlembicInputs() {
    return {
        {CLAY_DEFORM_STREAM_INPUT_TANGENT_FRAMES, CLAY_DEFORM_SPACE_MESH_LOCAL, "inputTangentFrames"},
        {CLAY_DEFORM_STREAM_CUSTOM, CLAY_DEFORM_SPACE_MESH_LOCAL, "samplePointsA"},
        {CLAY_DEFORM_STREAM_CUSTOM, CLAY_DEFORM_SPACE_MESH_LOCAL, "samplePointsB"},
        {CLAY_DEFORM_STREAM_CUSTOM, CLAY_DEFORM_SPACE_MESH_LOCAL, "sampleNormalsA"},
        {CLAY_DEFORM_STREAM_CUSTOM, CLAY_DEFORM_SPACE_MESH_LOCAL, "sampleNormalsB"},
        {CLAY_DEFORM_STREAM_PARAMETER_BLOCK, CLAY_DEFORM_SPACE_UNKNOWN, "cacheParameters"},
        {CLAY_DEFORM_STREAM_REST_POINTS, CLAY_DEFORM_SPACE_MESH_LOCAL, "restPoints"},
        {CLAY_DEFORM_STREAM_TOPOLOGY, CLAY_DEFORM_SPACE_MESH_LOCAL, "topology"},
    };
}

std::vector<clay::ext::StreamRef> AlembicOutputs() {
    return {
        {CLAY_DEFORM_STREAM_EVALUATED_POINTS, CLAY_DEFORM_SPACE_MESH_LOCAL, "points"},
        {CLAY_DEFORM_STREAM_EVALUATED_NORMALS, CLAY_DEFORM_SPACE_MESH_LOCAL, "normals"},
        {CLAY_DEFORM_STREAM_EVALUATED_TANGENT_FRAMES, CLAY_DEFORM_SPACE_MESH_LOCAL, "tangentFrames"},
    };
}

clay::ext::KernelSpec MakeKernelSpec(const std::string& spvPath) {
    clay::ext::KernelSpec kernel;
    kernel.adapter = CLAY_DEFORM_ADAPTER_VULKAN_COMPUTE;
    kernel.shaderSpvPath = spvPath;
    kernel.entryPoint = "main";
    kernel.workgroupSizeX = 64u;
    kernel.workgroupSizeY = 1u;
    kernel.workgroupSizeZ = 1u;
    kernel.dispatchMode = CLAY_DEFORM_DISPATCH_VERTEX_AND_CORNER;
    kernel.allowInPlace = false;
    kernel.prependCountsToPushConstants = true;
    kernel.pushConstantSize = 0u;
    kernel.bindings = {
        {CLAY_DEFORM_STREAM_INPUT_TANGENT_FRAMES, "inputTangentFrames", 0u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_CUSTOM, "samplePointsA", 1u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_CUSTOM, "samplePointsB", 2u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_CUSTOM, "sampleNormalsA", 3u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_CUSTOM, "sampleNormalsB", 4u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_PARAMETER_BLOCK, "cacheParameters", 5u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_REST_POINTS, "restPoints", 6u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_TOPOLOGY, "topology", 7u, CLAY_DEFORM_ACCESS_READ, "", 0u},
        {CLAY_DEFORM_STREAM_EVALUATED_POINTS, "points", 8u, CLAY_DEFORM_ACCESS_WRITE, "", 0u},
        {CLAY_DEFORM_STREAM_EVALUATED_NORMALS, "normals", 9u, CLAY_DEFORM_ACCESS_WRITE, "", 0u},
        {CLAY_DEFORM_STREAM_EVALUATED_TANGENT_FRAMES, "tangentFrames", 10u, CLAY_DEFORM_ACCESS_WRITE, "", 0u},
    };
    return kernel;
}

void CLAY_EXT_CALL ReleaseByteBufferLease(void* leaseUserData) {
    delete static_cast<std::vector<uint8_t>*>(leaseUserData);
}

class FixedBBoxEvaluator final : public clay::ext::BoundsEvaluator {
public:
    explicit FixedBBoxEvaluator(const ClayBBox3& box) noexcept : box_(box) {}

    bool Evaluate(const ClayBBox3& /*input*/,
                  std::span<const ClayDeformerPayloadSlice> /*payloads*/,
                  ClayBBox3& outBounds,
                  uint64_t& outWorkItems) const override {
        if (!IsFiniteBBox(box_))
            return false;
        outBounds = box_;
        outWorkItems = 1u;
        return true;
    }

private:
    ClayBBox3 box_{};
};

class AlembicDeformerExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        assets_ = clay::ext::Assets(host);
        if (!assets_.Available()) {
            error = "Host does not provide clay.assets.";
            return false;
        }

        if (!host.ResolvePackagePath("Shaders/compiled/alembic.comp.spv", spvPath_)) {
            error = "Missing compiled alembic.comp.spv shader in clay.deformer.alembic package.";
            return false;
        }

        // 1. Register Vulkan compute kernel manifest.
        {
            clay::ext::KernelManifestSpec manifest;
            manifest.operationId = kOperationId;
            manifest.operationVersion = kOperationVersion;
            manifest.displayName = kDisplayName;
            manifest.kernel = MakeKernelSpec(spvPath_);
            manifest.inputs = AlembicInputs();
            manifest.outputs = AlembicOutputs();
            manifest.resourceLayouts = {
                {CLAY_DEFORM_STREAM_CUSTOM, "samplePointsA",
                 CLAY_DEFORM_CARDINALITY_VERTEX_COUNT, 1u, 16u, true, false, false,
                 CLAY_DEFORM_REFRESH_DYNAMIC, CLAY_DEFORM_SHARE_LOCAL},
                {CLAY_DEFORM_STREAM_CUSTOM, "samplePointsB",
                 CLAY_DEFORM_CARDINALITY_VERTEX_COUNT, 1u, 16u, true, false, false,
                 CLAY_DEFORM_REFRESH_DYNAMIC, CLAY_DEFORM_SHARE_LOCAL},
                {CLAY_DEFORM_STREAM_CUSTOM, "sampleNormalsA",
                 CLAY_DEFORM_CARDINALITY_FACE_VARYING_COUNT, 1u, 16u, true, false, false,
                 CLAY_DEFORM_REFRESH_DYNAMIC, CLAY_DEFORM_SHARE_LOCAL},
                {CLAY_DEFORM_STREAM_CUSTOM, "sampleNormalsB",
                 CLAY_DEFORM_CARDINALITY_FACE_VARYING_COUNT, 1u, 16u, true, false, false,
                 CLAY_DEFORM_REFRESH_DYNAMIC, CLAY_DEFORM_SHARE_LOCAL},
                {CLAY_DEFORM_STREAM_PARAMETER_BLOCK, "cacheParameters",
                 CLAY_DEFORM_CARDINALITY_FIXED_COUNT, 1u, 16u, true, false, false,
                 CLAY_DEFORM_REFRESH_DYNAMIC, CLAY_DEFORM_SHARE_LOCAL},
                {CLAY_DEFORM_STREAM_TOPOLOGY, "topology",
                 CLAY_DEFORM_CARDINALITY_FACE_VARYING_COUNT, 1u, static_cast<uint32_t>(sizeof(uint32_t)),
                 true, false, false, CLAY_DEFORM_REFRESH_STATIC, CLAY_DEFORM_SHARE_LOCAL},
            };
            if (!deformers_.RegisterKernel(host, manifest, error))
                return false;
        }

        // 2. Register sample and parameter payload providers.
        struct SampleStreamSpec {
            const char* name;
            bool readNormals;
            bool bufferB;
        };
        constexpr std::array<SampleStreamSpec, 4> kSampleStreams{{
            {"samplePointsA", false, false},
            {"samplePointsB", false, true},
            {"sampleNormalsA", true, false},
            {"sampleNormalsB", true, true},
        }};

        for (const SampleStreamSpec& s : kSampleStreams) {
            clay::ext::PayloadProviderSpec spec;
            spec.operationId = kOperationId;
            spec.operationVersion = kOperationVersion;
            spec.adapterSpecific = false;
            spec.adapter = CLAY_DEFORM_ADAPTER_GENERIC_GPU;
            spec.stream = CLAY_DEFORM_STREAM_CUSTOM;
            spec.name = s.name;
            spec.requiresSourceSnapshot = false;
            spec.buildSharedBuffer = [this, readNormals = s.readNormals, bufferB = s.bufferB](
                                         const ClayDeformerPayloadQuery& query,
                                         ClayDeformerSharedBufferView& outBuffer,
                                         std::string& err) {
                return BuildSharedSample(query, readNormals, bufferB, outBuffer, err);
            };
            spec.buildDependencyStamp = [this, bufferB = s.bufferB](
                                            const ClayDeformerPayloadQuery& query,
                                            const ClayDeformerDependencyStampSink& sink) {
                return BuildSampleStamp(query, bufferB, sink);
            };
            if (!deformers_.RegisterPayloadProvider(host, std::move(spec), error))
                return false;
        }

        {
            clay::ext::PayloadProviderSpec spec;
            spec.operationId = kOperationId;
            spec.operationVersion = kOperationVersion;
            spec.adapterSpecific = false;
            spec.adapter = CLAY_DEFORM_ADAPTER_GENERIC_GPU;
            spec.stream = CLAY_DEFORM_STREAM_PARAMETER_BLOCK;
            spec.name = "cacheParameters";
            spec.requiresSourceSnapshot = false;
            spec.buildPayload = [this](const ClayDeformerPayloadQuery& query,
                                       std::vector<uint8_t>& outBytes,
                                       std::string& err) {
                return BuildParameters(query, outBytes, err);
            };
            spec.buildDependencyStamp = [this](const ClayDeformerPayloadQuery& query,
                                               const ClayDeformerDependencyStampSink& sink) {
                return BuildParameterStamp(query, sink);
            };
            if (!deformers_.RegisterPayloadProvider(host, std::move(spec), error))
                return false;
        }

        // 3. Register schema properties, USD read-only policy, and schema consumer.
        int32_t order = 0;
        for (const char* name : {"archive", "meshPath", "sampleCount", "start", "end",
                                 "speed", "offset", "outsideRange", "interpolation"}) {
            clay::ext::SchemaPropertySpec prop;
            prop.schemaIdentifier = kSchemaId;
            prop.propertyId = std::string("clay:alembic:") + name;
            prop.displayOrder = order++;
            prop.editable = order > 5;
            prop.visible = true;
            prop.section = prop.editable ? "Playback" : "Cache Source";
            prop.tooltip = prop.editable
                ? "Playback timing does not change parent movement. Place the cache before other deformers."
                : "Describes the linked USD cache. Change the source using Link or Assign Alembic Cache.";
            if (auto res = schemas_.RegisterProperty(host, prop); !res) {
                error = res.Message();
                return false;
            }
        }

        {
            clay::ext::UsdPropertyPolicySpec policy;
            policy.schemaIdentifier = kSchemaId;
            policy.properties = {
                "clay:alembic:archive",
                "clay:alembic:meshPath",
                "clay:alembic:sampleCount",
                "clay:alembic:start",
                "clay:alembic:end",
            };
            policy.guidance = "Change the cache source using Link or Assign Alembic Cache.";
            if (auto res = schemas_.RegisterUsdPropertyPolicy(host, policy); !res) {
                error = res.Message();
                return false;
            }
        }

        {
            clay::ext::SchemaConsumerSpec consumer;
            consumer.schemaIdentifier = kSchemaId;
            consumer.typeId = kConsumerTypeId;
            consumer.displayName = kDisplayName;
            consumer.category = "Deformer";
            consumer.enabledProperty = "clay:alembic:enabled";
            consumer.kind = CLAY_SCHEMA_CONSUMER_DEFORMER;
            if (auto res = schemas_.RegisterConsumer(host, std::move(consumer)); !res) {
                error = res.Message();
                return false;
            }
        }

        // 4. Register deformer operation builder.
        if (!deformers_.RegisterOperationBuilder(
                host, kConsumerTypeId,
                [this](const clay::ext::ParamSnapshot& params,
                       const ClayDeformerBuildContext& buildCtx,
                       clay::ext::OperationSpec& op,
                       std::string& err) {
                    return BuildOperation(params, buildCtx, op, err);
                },
                error)) {
            return false;
        }

        // 5. Register host MeshCache runtime manager for DomainPreparation.
        if (auto res = assets_.RegisterMeshCacheManager(); !res) {
            if (res.Status() == CLAY_ERR_UNSUPPORTED) {
                host.LogWarning(
                    "SceneRuntimeServices unavailable during initialization; "
                    "Alembic varying-topology preparation manager skipped.",
                    "alembic.runtime");
            } else {
                error = res.Message().empty() ? "Failed to register mesh cache runtime manager."
                                              : res.Message();
                return false;
            }
        }

        return true;
    }

    void Shutdown() override {
        deformers_.Clear();
        schemas_.Clear();
        std::lock_guard<std::mutex> lock(bindingsMutex_);
        bindings_.clear();
    }

    bool SerializeHotState(std::vector<uint8_t>& outBytes) override {
        clay::ext::Json state = clay::ext::Json::Object({
            {"reloadCount", static_cast<int64_t>(reloadCount_ + 1u)},
            {"operationsBuilt", static_cast<int64_t>(operationsBuilt_.load(std::memory_order_relaxed))},
            {"samplesRead", static_cast<int64_t>(samplesRead_.load(std::memory_order_relaxed))},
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
        samplesRead_.store(
            static_cast<uint64_t>(std::max<int64_t>(0, parsed.Int("samplesRead", 0))),
            std::memory_order_relaxed);
        return true;
    }

private:
    struct BindingSlot {
        std::shared_ptr<clay::ext::MeshCacheBinding> binding;
        ClayBBox3 bounds{};
        bool hasBounds = false;
        PlaybackParams params{};
    };

    bool LookupSlot(const ClayDeformerPayloadQuery& query,
                    std::shared_ptr<clay::ext::MeshCacheBinding>& outBinding,
                    PlaybackParams& outParams) const {
        outBinding.reset();
        const bool hasQueryParams = DecodePlaybackParams(query, outParams);
        const std::string key = MakeBindingKey(query.mesh_prim_path, query.consumer_path);

        std::lock_guard<std::mutex> lock(bindingsMutex_);
        auto it = bindings_.find(key);
        if (it == bindings_.end() && query.mesh_prim_path && *query.mesh_prim_path &&
            (!query.consumer_path || !*query.consumer_path)) {
            const std::string prefix = std::string(query.mesh_prim_path) + "|";
            for (auto candidate = bindings_.begin(); candidate != bindings_.end(); ++candidate) {
                if (candidate->first.rfind(prefix, 0) == 0) {
                    it = candidate;
                    break;
                }
            }
        }
        if (it == bindings_.end() || !it->second || !it->second->binding || !it->second->binding->Valid())
            return false;
        outBinding = it->second->binding;
        if (!hasQueryParams)
            outParams = it->second->params;
        return true;
    }

    bool BuildOperation(const clay::ext::ParamSnapshot& params,
                        const ClayDeformerBuildContext& buildCtx,
                        clay::ext::OperationSpec& op,
                        std::string& error) {
        if (!params.IsComplete() || !buildCtx.host_prim_path || !*buildCtx.host_prim_path) {
            error = "Alembic requires a complete mesh component snapshot.";
            return false;
        }

        auto bindingRes = assets_.AcquireMeshCacheBinding(buildCtx.host_prim_path);
        if (!bindingRes || !bindingRes->Valid()) {
            error = bindingRes.Message().empty() ? "Failed to acquire Alembic mesh cache binding."
                                                 : bindingRes.Message();
            return false;
        }
        auto newBinding = std::make_shared<clay::ext::MeshCacheBinding>(std::move(*bindingRes));

        PlaybackParams playback;
        playback.speed = params.FindNumber("speed").value_or(1.0);
        playback.offset = params.FindNumber("offset").value_or(0.0);
        playback.loop = params.FindString("outsideRange").value_or("") == "Loop";
        playback.held = params.FindString("interpolation").value_or("") == "Held";

        if (!std::isfinite(playback.speed) || !std::isfinite(playback.offset)) {
            error = "Cache speed and offset must be finite.";
            return false;
        }

        ClayBBox3 bounds = newBinding->Info().bounds;
        bool hasBounds = newBinding->Info().hasBounds;
        if (!hasBounds) {
            if (auto bRes = newBinding->GetBounds(); bRes && bRes->has_value()) {
                bounds = **bRes;
                hasBounds = true;
            }
        }

        const std::string key = MakeBindingKey(buildCtx.host_prim_path, buildCtx.consumer_path);
        std::shared_ptr<clay::ext::MeshCacheBinding> oldBinding;
        {
            std::lock_guard<std::mutex> lock(bindingsMutex_);
            auto& slotPtr = bindings_[key];
            if (!slotPtr)
                slotPtr = std::make_unique<BindingSlot>();
            oldBinding = std::move(slotPtr->binding);
            slotPtr->binding = std::move(newBinding);
            slotPtr->bounds = bounds;
            slotPtr->hasBounds = hasBounds;
            slotPtr->params = playback;
        }
        oldBinding.reset();
        operationsBuilt_.fetch_add(1u, std::memory_order_relaxed);

        const double parameters[4] = {
            playback.speed,
            playback.offset,
            playback.loop ? 1.0 : 0.0,
            playback.held ? 1.0 : 0.0,
        };

        op.operationId = kOperationId;
        op.operationVersion = kOperationVersion;
        op.displayName = kDisplayName;
        op.sourceType = CLAY_DEFORM_SOURCE_SCHEMA_DEFORMER;
        op.runtimePacketKind = CLAY_DEFORM_PACKET_CUSTOM;
        op.sourceSuffix = "componentInputs";
        op.sourceDisplayName = "Alembic Cache Inputs";
        op.nodeSuffix = "deformer";
        op.inputs = AlembicInputs();
        op.outputs = AlembicOutputs();
        op.kernels = {MakeKernelSpec(spvPath_)};
        op.parameterData.resize(sizeof(parameters));
        std::memcpy(op.parameterData.data(), parameters, sizeof(parameters));
        op.dirtyDependencies =
            CLAY_DEFORM_DIRTY_TIME |
            CLAY_DEFORM_DIRTY_BINDING |
            CLAY_DEFORM_DIRTY_TOPOLOGY |
            CLAY_DEFORM_DIRTY_NODE_PARAMETERS;
        op.boundsCompiler = [this, key](const clay::ext::BoundsCompileHelper&)
            -> std::unique_ptr<clay::ext::BoundsEvaluator> {
            ClayBBox3 box{};
            bool valid = false;
            {
                std::lock_guard<std::mutex> lock(bindingsMutex_);
                const auto it = bindings_.find(key);
                if (it != bindings_.end() && it->second && it->second->hasBounds) {
                    box = it->second->bounds;
                    valid = IsFiniteBBox(box);
                }
            }
            if (!valid)
                return nullptr;
            return std::make_unique<FixedBBoxEvaluator>(box);
        };
        return true;
    }

    bool BuildSampleStamp(const ClayDeformerPayloadQuery& query,
                          bool bufferB,
                          const ClayDeformerDependencyStampSink& sink) const {
        if (!sink.add_supplemental)
            return false;
        std::shared_ptr<clay::ext::MeshCacheBinding> binding;
        PlaybackParams params{};
        if (!LookupSlot(query, binding, params))
            return false;
        const auto revRes = binding->GetSourceRevision();
        if (!revRes || *revRes == 0u)
            return false;
        const auto selRes = binding->SelectSamples(
            params.speed, params.offset, params.loop, params.held);
        if (!selRes)
            return false;
        sink.add_supplemental(sink.host_ctx, *revRes);
        sink.add_supplemental(
            sink.host_ctx,
            ResidentSample(selRes->firstSampleIndex, selRes->secondSampleIndex, bufferB));
        return true;
    }

    bool BuildParameterStamp(const ClayDeformerPayloadQuery& query,
                             const ClayDeformerDependencyStampSink& sink) const {
        if (!sink.add_supplemental)
            return false;
        std::shared_ptr<clay::ext::MeshCacheBinding> binding;
        PlaybackParams params{};
        if (!LookupSlot(query, binding, params))
            return false;
        const auto revRes = binding->GetSourceRevision();
        if (!revRes || *revRes == 0u)
            return false;
        const auto selRes = binding->SelectSamples(
            params.speed, params.offset, params.loop, params.held);
        if (!selRes)
            return false;
        sink.add_supplemental(sink.host_ctx, *revRes);
        sink.add_supplemental(
            sink.host_ctx,
            ResidentSample(selRes->firstSampleIndex, selRes->secondSampleIndex, false));
        sink.add_supplemental(sink.host_ctx, selRes->timeRevision);
        sink.add_supplemental(
            sink.host_ctx,
            HashBytes(0u, query.node_parameter_data, query.node_parameter_size));
        return true;
    }

    bool BuildSharedSample(const ClayDeformerPayloadQuery& query,
                           bool readNormals,
                           bool bufferB,
                           ClayDeformerSharedBufferView& outBuffer,
                           std::string& error) const {
        std::shared_ptr<clay::ext::MeshCacheBinding> binding;
        PlaybackParams params{};
        if (!LookupSlot(query, binding, params)) {
            error = "Alembic binding is unavailable for payload evaluation.";
            return false;
        }

        const auto revRes = binding->GetSourceRevision();
        const uint64_t sourceRev = revRes ? *revRes : 0u;
        const auto selRes = binding->SelectSamples(
            params.speed, params.offset, params.loop, params.held);
        if (!selRes) {
            error = "Failed to select Alembic sample bracket.";
            return false;
        }

        const uint64_t residentIndex = ResidentSample(
            selRes->firstSampleIndex, selRes->secondSampleIndex, bufferB);
        const ClayMeshCacheSampleChannel channel = readNormals
            ? CLAY_MESH_CACHE_CHANNEL_NORMALS_VEC4
            : CLAY_MESH_CACHE_CHANNEL_POSITIONS_VEC4;
        auto sampleRes = binding->ReadSample(residentIndex, channel, query.slot_byte_size);
        if (!sampleRes || sampleRes->empty()) {
            error = sampleRes.Message().empty() ? "Failed to read Alembic sample." : sampleRes.Message();
            return false;
        }

        auto storage = std::make_unique<std::vector<uint8_t>>(std::move(*sampleRes));
        samplesRead_.fetch_add(1u, std::memory_order_relaxed);

        uint64_t identity = HashCombine(0u, sourceRev);
        identity = HashCombine(identity, residentIndex);
        identity = HashCombine(identity, readNormals ? 2u : 1u);
        if (identity == 0u)
            identity = 1u;

        auto* owned = storage.release();
        outBuffer.struct_size = sizeof(ClayDeformerSharedBufferView);
        outBuffer.data = owned->data();
        outBuffer.byte_size = static_cast<uint64_t>(owned->size());
        outBuffer.identity = identity;
        outBuffer.generation = sourceRev != 0u ? sourceRev : 1u;
        outBuffer.lease_user_data = owned;
        outBuffer.release_lease = &ReleaseByteBufferLease;
        outBuffer.gpu_buffer = CLAY_INVALID_HANDLE;
        return true;
    }

    bool BuildParameters(const ClayDeformerPayloadQuery& query,
                         std::vector<uint8_t>& outBytes,
                         std::string& error) const {
        std::shared_ptr<clay::ext::MeshCacheBinding> binding;
        PlaybackParams params{};
        if (!LookupSlot(query, binding, params)) {
            error = "Alembic binding is unavailable for parameter evaluation.";
            return false;
        }

        const auto selRes = binding->SelectSamples(
            params.speed, params.offset, params.loop, params.held);
        if (!selRes) {
            error = "Failed to select Alembic sample parameters.";
            return false;
        }

        const float values[4] = {
            (selRes->firstSampleIndex & 1u) != 0u ? (1.0f - selRes->blendAlpha) : selRes->blendAlpha,
            0.0f,
            0.0f,
            0.0f,
        };
        outBytes.resize(sizeof(values));
        std::memcpy(outBytes.data(), values, sizeof(values));
        return true;
    }

    clay::ext::Assets assets_;
    std::string spvPath_;
    clay::ext::DeformerRegistry deformers_;
    clay::ext::SchemaRegistry schemas_;

    mutable std::mutex bindingsMutex_;
    std::unordered_map<std::string, std::unique_ptr<BindingSlot>> bindings_;

    uint64_t reloadCount_ = 0u;
    std::atomic<uint64_t> operationsBuilt_{0u};
    mutable std::atomic<uint64_t> samplesRead_{0u};
};

} // namespace
} // namespace clay_alembic

CLAY_REGISTER_EXTENSION(clay_alembic::AlembicDeformerExtension)
