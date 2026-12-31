#pragma once

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace clay::mesh_modeling {

using clay::ext::BBox3;
using clay::ext::Color4;
using clay::ext::Json;
using clay::ext::Mat4;
using clay::ext::Quat;
using clay::ext::Ray;
using clay::ext::Vec2;
using clay::ext::Vec3;
using clay::ext::Vec4;
using clay::ext::kPi;

inline constexpr uint32_t kMaxValidStableId = 4294967294u;

inline bool IsFinite(Vec3 v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

inline Vec3 NormalizeOr(Vec3 v, Vec3 fallback = {0.0f, 1.0f, 0.0f}) noexcept {
    const float lsq = v.LengthSq();
    return lsq > 1.0e-12f ? (v * (1.0f / std::sqrt(lsq))) : fallback;
}

inline Vec3 NormalizeOr(Vec3 v, Vec3 primaryFallback, Vec3 secondaryFallback) noexcept {
    if (v.LengthSq() > 1.0e-12f)
        return v * (1.0f / std::sqrt(v.LengthSq()));
    if (primaryFallback.LengthSq() > 1.0e-12f)
        return primaryFallback * (1.0f / std::sqrt(primaryFallback.LengthSq()));
    return secondaryFallback;
}

struct ModelingHotState {
    uint64_t reloadCount = 0u;
    std::string lastToolId;
    Json toolPrefs = Json::Object();
};

struct ModelingPluginHost {
    clay::ext::HostContext host;
    clay::ext::Scene scene;
    clay::ext::MeshEdit meshEdit;
    clay::ext::MeshKernels kernels;
    clay::ext::Spatial spatial;
    clay::ext::Selection selection;
    clay::ext::Commands commands;
    ModelingHotState hotState;
};

ModelingPluginHost& GetModelingHost() noexcept;

struct StructuredError {
    std::string code;
    std::string path;
    std::string message;
    ClayStatusSeverity severity = CLAY_SEVERITY_ERROR;

    bool Empty() const noexcept { return message.empty() && code.empty(); }
};

inline clay::ext::CommandOutcome FailStructured(std::string_view code,
                                                std::string_view path,
                                                std::string_view message,
                                                ClayStatusSeverity severity = CLAY_SEVERITY_ERROR) {
    clay::ext::CommandOutcome out = clay::ext::CommandOutcome::Fail(
        std::string(message), std::string(code), std::string(path));
    out.statusSeverity = severity;
    return out;
}

inline clay::ext::CommandOutcome FailStructured(const StructuredError& err) {
    clay::ext::CommandOutcome out = clay::ext::CommandOutcome::Fail(
        err.message, err.code, err.path);
    out.statusSeverity = err.severity;
    return out;
}

inline clay::ext::CommandOutcome OkResult(const Json& data,
                                          const Json& canonicalParams,
                                          std::string statusMessage = {},
                                          ClayStatusSeverity severity = CLAY_SEVERITY_INFO) {
    clay::ext::CommandOutcome out = clay::ext::CommandOutcome::Ok(data.Dump());
    out.canonicalParamsJson = canonicalParams.Dump();
    out.statusMessage = std::move(statusMessage);
    out.statusSeverity = severity;
    return out;
}

// --- JSON encode helpers ---
Json JsonUint32Array(std::span<const uint32_t> values);
Json JsonIntArray(std::span<const int> values);
Json JsonFloatArray(std::span<const float> values);
Json JsonVec3(Vec3 value);
Json JsonVec3Array(std::span<const Vec3> values);
Json JsonStringArray(std::span<const std::string> values);

// --- JSON Schema helpers delegating to clay::ext::schema ---
namespace Schema {

inline constexpr int64_t kMaxStableId = 4294967294LL;
inline constexpr int64_t kMaxDenseIndex = 1000000000LL;
inline constexpr int64_t kMaxCount = 1000000000LL;

inline Json String(std::string_view desc = {},
                   int64_t minLen = -1,
                   int64_t maxLen = -1) {
    return clay::ext::schema::String(desc, minLen, maxLen);
}

inline Json ConstString(std::string value, std::string_view desc = {}) {
    Json s = Json::Object({{"type", "string"}, {"const", std::move(value)}});
    if (!desc.empty())
        s.Set("description", std::string(desc));
    return s;
}

inline Json Enum(std::initializer_list<std::string> values, std::string_view desc = {}) {
    return clay::ext::schema::Enum(values, desc);
}

inline Json Boolean(std::string_view desc = {}) {
    return clay::ext::schema::Bool(desc);
}

struct IntBound {
    std::optional<int64_t> value;
    constexpr IntBound() noexcept = default;
    constexpr IntBound(std::nullopt_t) noexcept {}
    constexpr IntBound(std::optional<int64_t> v) noexcept : value(v) {}
    template <typename T>
        requires(std::is_arithmetic_v<T> && !std::is_same_v<T, bool>)
    constexpr IntBound(T v) noexcept : value(static_cast<int64_t>(v)) {}
};

inline Json Integer(std::string_view desc = {},
                    IntBound minVal = std::nullopt,
                    IntBound maxVal = std::nullopt) {
    Json s = Json::Object({{"type", "integer"}});
    if (!desc.empty())
        s.Set("description", std::string(desc));
    if (minVal.value.has_value())
        s.Set("minimum", *minVal.value);
    if (maxVal.value.has_value())
        s.Set("maximum", *maxVal.value);
    return s;
}

inline Json Number(std::string_view desc = {},
                   std::optional<double> minVal = std::nullopt,
                   std::optional<double> maxVal = std::nullopt) {
    return clay::ext::schema::Number(minVal, maxVal, desc);
}

inline Json Array(Json itemSchema,
                  std::string_view desc = {},
                  std::optional<size_t> minItems = std::nullopt,
                  std::optional<size_t> maxItems = std::nullopt,
                  bool uniqueItems = false) {
    Json s = clay::ext::schema::Array(
        std::move(itemSchema), desc,
        minItems.has_value() ? static_cast<int64_t>(*minItems) : -1,
        maxItems.has_value() ? static_cast<int64_t>(*maxItems) : -1);
    if (uniqueItems)
        s.Set("uniqueItems", true);
    return s;
}

inline Json Object(Json::ObjectType props,
                   std::vector<std::string> required = {},
                   std::string_view desc = {},
                   bool additionalProperties = false) {
    Json reqArr = Json::Array();
    for (auto& r : required)
        reqArr.Push(std::move(r));
    Json obj = Json::Object({
        {"type", "object"},
        {"properties", Json(std::move(props))},
        {"required", std::move(reqArr)},
        {"additionalProperties", additionalProperties},
    });
    if (!desc.empty())
        obj.Set("description", std::string(desc));
    return obj;
}

inline Json Object(std::initializer_list<std::pair<std::string, Json>> props,
                   std::initializer_list<std::string> required = {},
                   std::string_view desc = {},
                   bool additionalProperties = false) {
    Json obj = clay::ext::schema::Object(props, required, desc);
    if (additionalProperties)
        obj.Set("additionalProperties", true);
    return obj;
}

inline Json OneOf(std::initializer_list<Json> variants, std::string_view desc = {}) {
    Json arr = Json::Array(variants);
    Json obj = Json::Object({{"oneOf", std::move(arr)}});
    if (!desc.empty())
        obj.Set("description", std::string(desc));
    return obj;
}

inline Json PrimObjectId(std::string_view desc = "Explicit dynamic mesh ID.") {
    return clay::ext::schema::PrimPath(desc);
}

inline Json StableIds(std::string_view desc = {},
                      size_t minItems = 1u,
                      size_t maxItems = 1000000u) {
    return Array(Integer("Stable non-negative element ID.", 0LL, kMaxStableId),
                 desc, minItems, maxItems);
}

inline Json Vec3(std::string_view desc = {}) {
    return clay::ext::schema::Vec3(desc);
}

inline Json DenseEdgePair(std::string_view desc = "Dense vertex index pair [v0, v1].") {
    return Array(Integer("Dense vertex index.", 0LL, kMaxDenseIndex),
                 desc, 2u, 2u);
}

inline Json DenseEdgePairs(std::string_view desc = {},
                           size_t minItems = 1u,
                           size_t maxItems = 1000000u) {
    return Array(DenseEdgePair(), desc, minItems, maxItems);
}

inline Json MutationEvidence(
    std::initializer_list<std::pair<std::string, Json>> extraProps = {},
    std::initializer_list<std::string> extraRequired = {},
    std::string_view desc = {}) {
    Json::ObjectType props;
    props.emplace("meshId", PrimObjectId("Affected mesh ID."));
    props.emplace("changed", Boolean("Whether the mesh changed."));
    for (const auto& [k, v] : extraProps)
        props.insert_or_assign(k, v);
    std::vector<std::string> req = {"meshId", "changed"};
    for (const auto& r : extraRequired)
        req.push_back(r);
    return Object(std::move(props), std::move(req), desc);
}

} // namespace Schema

// --- JSON parse helpers ---
bool ParseArgsObject(std::string_view argsJson, Json& outObj, StructuredError& outError);
bool RequireString(const Json& obj, const std::string& key, std::string& out,
                   StructuredError& outError, bool allowEmpty = false);
bool OptionalString(const Json& obj, const std::string& key, std::string& out,
                    StructuredError& outError);
bool RequireBool(const Json& obj, const std::string& key, bool& out, StructuredError& outError);
bool OptionalBool(const Json& obj, const std::string& key, bool& out, StructuredError& outError);
bool RequireNumber(const Json& obj, const std::string& key, double& out, StructuredError& outError);
bool OptionalNumber(const Json& obj, const std::string& key, double& out, StructuredError& outError);
bool RequireInt(const Json& obj, const std::string& key, int& out, StructuredError& outError);
bool OptionalInt(const Json& obj, const std::string& key, int& out, StructuredError& outError);
bool ParseVec3Value(const Json& value, std::string_view path, Vec3& out, StructuredError& outError);
bool RequireVec3(const Json& obj, const std::string& key, Vec3& out, StructuredError& outError);
bool OptionalVec3(const Json& obj, const std::string& key, Vec3& out, StructuredError& outError);

bool ParseUint32Value(const Json& value, std::string_view path, uint32_t& out, StructuredError& outError);
bool ParseUint32Array(const Json& value,
                      std::string_view path,
                      std::vector<uint32_t>& out,
                      bool allowEmpty,
                      bool rejectDuplicates,
                      StructuredError& outError);
bool RequireUint32Array(const Json& obj,
                        const std::string& key,
                        std::vector<uint32_t>& out,
                        bool allowEmpty,
                        bool rejectDuplicates,
                        StructuredError& outError);
bool ParseDenseEdgeValue(const Json& value,
                         std::string_view path,
                         uint32_t& outA,
                         uint32_t& outB,
                         StructuredError& outError);
bool ParseDenseEdgeArray(const Json& value,
                         std::string_view path,
                         std::vector<std::pair<uint32_t, uint32_t>>& out,
                         bool allowEmpty,
                         StructuredError& outError);

std::string LowercaseAscii(std::string value);

inline uint64_t MakeEdgeKey(uint32_t a, uint32_t b) noexcept {
    const uint32_t lo = std::min(a, b);
    const uint32_t hi = std::max(a, b);
    return (static_cast<uint64_t>(lo) << 32u) | static_cast<uint64_t>(hi);
}

inline std::pair<uint32_t, uint32_t> UnpackEdgeKey(uint64_t key) noexcept {
    return {static_cast<uint32_t>(key >> 32u), static_cast<uint32_t>(key & 0xFFFFFFFFu)};
}

// --- Mesh & Scene helpers ---
bool EnsureEditableMesh(const clay::ext::HostContext& host,
                        ClayCommandContext* ctx,
                        const std::string& meshId,
                        StructuredError& outError);

std::string BuildMeshSelectionRevision(const clay::ext::PrimRevisionSnapshot& rev);

std::unordered_map<uint32_t, int> BuildDenseVertexMap(const clay::ext::MeshIndexedSnapshot& snap);
std::unordered_map<uint32_t, int> BuildDenseFaceMap(const clay::ext::MeshIndexedSnapshot& snap);

bool SessionFindEdgeBetweenVertices(const clay::ext::MeshEditSession& session,
                                    uint32_t va,
                                    uint32_t vb,
                                    uint32_t& outEdgeId);

// --- Isolation resolvers ---
clay::ext::Result<void> ResolveScopeIsolation(ClayCommandContext* ctx,
                                              std::string_view argsJson,
                                              ClayCommandIsolationSink& sink);

clay::ext::Result<void> ResolveWholeMeshIsolation(ClayCommandContext* ctx,
                                                  std::string_view argsJson,
                                                  ClayCommandIsolationSink& sink);

} // namespace clay::mesh_modeling
