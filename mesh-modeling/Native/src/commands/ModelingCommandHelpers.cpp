#include "commands/ModelingCommandHelpers.h"

#include <cctype>
#include <cmath>
#include <unordered_set>

namespace clay::mesh_modeling {

ModelingPluginHost& GetModelingHost() noexcept {
    static ModelingPluginHost sHost;
    return sHost;
}

Json JsonUint32Array(std::span<const uint32_t> values) {
    Json::ArrayType arr;
    arr.reserve(values.size());
    for (uint32_t v : values)
        arr.emplace_back(v);
    return Json(std::move(arr));
}

Json JsonIntArray(std::span<const int> values) {
    Json::ArrayType arr;
    arr.reserve(values.size());
    for (int v : values)
        arr.emplace_back(v);
    return Json(std::move(arr));
}

Json JsonFloatArray(std::span<const float> values) {
    Json::ArrayType arr;
    arr.reserve(values.size());
    for (float v : values)
        arr.emplace_back(v);
    return Json(std::move(arr));
}

Json JsonVec3(Vec3 value) {
    return Json(value);
}

Json JsonVec3Array(std::span<const Vec3> values) {
    Json::ArrayType arr;
    arr.reserve(values.size());
    for (Vec3 v : values)
        arr.emplace_back(v);
    return Json(std::move(arr));
}

Json JsonStringArray(std::span<const std::string> values) {
    Json::ArrayType arr;
    arr.reserve(values.size());
    for (const auto& s : values)
        arr.emplace_back(s);
    return Json(std::move(arr));
}

bool ParseArgsObject(std::string_view argsJson, Json& outObj, StructuredError& outError) {
    std::string parseErr;
    if (!Json::Parse(argsJson, outObj, &parseErr) || !outObj.IsObject()) {
        outError = {
            "invalid_arguments", "",
            parseErr.empty() ? "Command arguments must be a JSON object." : parseErr
        };
        return false;
    }
    return true;
}

bool RequireString(const Json& obj, const std::string& key, std::string& out,
                   StructuredError& outError, bool allowEmpty) {
    const Json* v = obj.Get(key);
    if (!v) {
        outError = {"missing_argument", "/" + key,
                    "Missing required string argument '" + key + "'."};
        return false;
    }
    if (!v->IsString() || (!allowEmpty && v->AsString().empty())) {
        outError = {"invalid_argument", "/" + key,
                    "Argument '" + key + "' must be a non-empty string."};
        return false;
    }
    out = v->AsString();
    return true;
}

bool OptionalString(const Json& obj, const std::string& key, std::string& out,
                    StructuredError& outError) {
    const Json* v = obj.Get(key);
    if (!v || v->IsNull())
        return true;
    if (!v->IsString()) {
        outError = {"invalid_argument", "/" + key,
                    "Argument '" + key + "' must be a string."};
        return false;
    }
    out = v->AsString();
    return true;
}

bool RequireBool(const Json& obj, const std::string& key, bool& out, StructuredError& outError) {
    const Json* v = obj.Get(key);
    if (!v) {
        outError = {"missing_argument", "/" + key,
                    "Missing required boolean argument '" + key + "'."};
        return false;
    }
    if (!v->IsBool()) {
        outError = {"invalid_argument", "/" + key,
                    "Argument '" + key + "' must be a boolean."};
        return false;
    }
    out = v->AsBool();
    return true;
}

bool OptionalBool(const Json& obj, const std::string& key, bool& out, StructuredError& outError) {
    const Json* v = obj.Get(key);
    if (!v || v->IsNull())
        return true;
    if (!v->IsBool()) {
        outError = {"invalid_argument", "/" + key,
                    "Argument '" + key + "' must be a boolean."};
        return false;
    }
    out = v->AsBool();
    return true;
}

bool RequireNumber(const Json& obj, const std::string& key, double& out, StructuredError& outError) {
    const Json* v = obj.Get(key);
    if (!v) {
        outError = {"missing_argument", "/" + key,
                    "Missing required numeric argument '" + key + "'."};
        return false;
    }
    if (!v->IsNumber() || !std::isfinite(v->AsDouble())) {
        outError = {"invalid_argument", "/" + key,
                    "Argument '" + key + "' must be a finite number."};
        return false;
    }
    out = v->AsDouble();
    return true;
}

bool OptionalNumber(const Json& obj, const std::string& key, double& out, StructuredError& outError) {
    const Json* v = obj.Get(key);
    if (!v || v->IsNull())
        return true;
    if (!v->IsNumber() || !std::isfinite(v->AsDouble())) {
        outError = {"invalid_argument", "/" + key,
                    "Argument '" + key + "' must be a finite number."};
        return false;
    }
    out = v->AsDouble();
    return true;
}

bool RequireInt(const Json& obj, const std::string& key, int& out, StructuredError& outError) {
    const Json* v = obj.Get(key);
    if (!v) {
        outError = {"missing_argument", "/" + key,
                    "Missing required integer argument '" + key + "'."};
        return false;
    }
    if (!v->IsNumber()) {
        outError = {"invalid_argument", "/" + key,
                    "Argument '" + key + "' must be an integer."};
        return false;
    }
    const double d = v->AsDouble();
    if (!std::isfinite(d) || std::floor(d) != d || d < -2147483648.0 || d > 2147483647.0) {
        outError = {"invalid_argument", "/" + key,
                    "Argument '" + key + "' must be an integer."};
        return false;
    }
    out = static_cast<int>(d);
    return true;
}

bool OptionalInt(const Json& obj, const std::string& key, int& out, StructuredError& outError) {
    const Json* v = obj.Get(key);
    if (!v || v->IsNull())
        return true;
    if (!v->IsNumber()) {
        outError = {"invalid_argument", "/" + key,
                    "Argument '" + key + "' must be an integer."};
        return false;
    }
    const double d = v->AsDouble();
    if (!std::isfinite(d) || std::floor(d) != d || d < -2147483648.0 || d > 2147483647.0) {
        outError = {"invalid_argument", "/" + key,
                    "Argument '" + key + "' must be an integer."};
        return false;
    }
    out = static_cast<int>(d);
    return true;
}

bool ParseVec3Value(const Json& value, std::string_view path, Vec3& out, StructuredError& outError) {
    if (!value.IsArray() || value.AsArray().size() != 3u) {
        outError = {"invalid_argument", std::string(path), "Expected 3-element numeric vector."};
        return false;
    }
    const auto& arr = value.AsArray();
    for (size_t i = 0; i < 3u; ++i) {
        if (!arr[i].IsNumber() || !std::isfinite(arr[i].AsDouble())) {
            outError = {"invalid_argument", std::string(path),
                        "Vector components must be finite numbers."};
            return false;
        }
    }
    out = {
        static_cast<float>(arr[0].AsDouble()),
        static_cast<float>(arr[1].AsDouble()),
        static_cast<float>(arr[2].AsDouble()),
    };
    return true;
}

bool RequireVec3(const Json& obj, const std::string& key, Vec3& out, StructuredError& outError) {
    const Json* v = obj.Get(key);
    if (!v) {
        outError = {"missing_argument", "/" + key,
                    "Missing required vector argument '" + key + "'."};
        return false;
    }
    return ParseVec3Value(*v, "/" + key, out, outError);
}

bool OptionalVec3(const Json& obj, const std::string& key, Vec3& out, StructuredError& outError) {
    const Json* v = obj.Get(key);
    if (!v || v->IsNull())
        return true;
    return ParseVec3Value(*v, "/" + key, out, outError);
}

bool ParseUint32Value(const Json& value, std::string_view path, uint32_t& out, StructuredError& outError) {
    if (!value.IsNumber()) {
        outError = {"invalid_argument", std::string(path),
                    "Expected non-negative 32-bit integer ID."};
        return false;
    }
    const double d = value.AsDouble();
    if (!std::isfinite(d) || std::floor(d) != d || d < 0.0 ||
        d > static_cast<double>(kMaxValidStableId)) {
        outError = {"invalid_argument", std::string(path),
                    "Expected non-negative 32-bit integer ID."};
        return false;
    }
    out = static_cast<uint32_t>(d);
    return true;
}

bool ParseUint32Array(const Json& value,
                      std::string_view path,
                      std::vector<uint32_t>& out,
                      bool allowEmpty,
                      bool rejectDuplicates,
                      StructuredError& outError) {
    if (!value.IsArray()) {
        outError = {"invalid_argument", std::string(path), "Expected array of integer IDs."};
        return false;
    }
    const auto& arr = value.AsArray();
    if (!allowEmpty && arr.empty()) {
        outError = {"invalid_argument", std::string(path), "ID array must not be empty."};
        return false;
    }
    out.clear();
    out.reserve(arr.size());
    std::unordered_set<uint32_t> seen;
    seen.reserve(arr.size());
    for (size_t i = 0; i < arr.size(); ++i) {
        uint32_t id = 0u;
        const std::string itemPath = std::string(path) + "/" + std::to_string(i);
        if (!ParseUint32Value(arr[i], itemPath, id, outError))
            return false;
        if (rejectDuplicates && !seen.insert(id).second) {
            outError = {"duplicate_id", itemPath, "Duplicate ID in array."};
            return false;
        }
        out.push_back(id);
    }
    return true;
}

bool RequireUint32Array(const Json& obj,
                        const std::string& key,
                        std::vector<uint32_t>& out,
                        bool allowEmpty,
                        bool rejectDuplicates,
                        StructuredError& outError) {
    const Json* v = obj.Get(key);
    if (!v) {
        outError = {"missing_argument", "/" + key,
                    "Missing required argument '" + key + "'."};
        return false;
    }
    return ParseUint32Array(*v, "/" + key, out, allowEmpty, rejectDuplicates, outError);
}

bool ParseDenseEdgeValue(const Json& value,
                         std::string_view path,
                         uint32_t& outA,
                         uint32_t& outB,
                         StructuredError& outError) {
    if (!value.IsArray() || value.AsArray().size() != 2u) {
        outError = {"invalid_argument", std::string(path),
                    "Edge must be a 2-element array [v1, v2]."};
        return false;
    }
    const auto& arr = value.AsArray();
    if (!ParseUint32Value(arr[0], std::string(path) + "/0", outA, outError) ||
        !ParseUint32Value(arr[1], std::string(path) + "/1", outB, outError)) {
        return false;
    }
    if (outA == outB) {
        outError = {"invalid_argument", std::string(path),
                    "Edge endpoints must be distinct."};
        return false;
    }
    return true;
}

bool ParseDenseEdgeArray(const Json& value,
                         std::string_view path,
                         std::vector<std::pair<uint32_t, uint32_t>>& out,
                         bool allowEmpty,
                         StructuredError& outError) {
    if (!value.IsArray()) {
        outError = {"invalid_argument", std::string(path), "Expected array of dense edges."};
        return false;
    }
    const auto& arr = value.AsArray();
    if (!allowEmpty && arr.empty()) {
        outError = {"invalid_argument", std::string(path), "Edge array must not be empty."};
        return false;
    }
    out.clear();
    out.reserve(arr.size());
    for (size_t i = 0; i < arr.size(); ++i) {
        uint32_t a = 0u, b = 0u;
        if (!ParseDenseEdgeValue(arr[i], std::string(path) + "/" + std::to_string(i),
                                 a, b, outError)) {
            return false;
        }
        out.emplace_back(a, b);
    }
    return true;
}

std::string LowercaseAscii(std::string value) {
    for (char& ch : value)
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    return value;
}

bool EnsureEditableMesh(const clay::ext::HostContext& host,
                        ClayCommandContext* ctx,
                        const std::string& meshId,
                        StructuredError& outError) {
    const clay::ext::Scene scene(host);
    if (scene.Available()) {
        auto rev = scene.GetPrimRevision(ctx, meshId.c_str());
        if (!rev) {
            outError = {"not_found", "/meshId", "Mesh object not found: " + meshId};
            return false;
        }
        if (!rev.Value().isMesh) {
            outError = {"invalid_target", "/meshId", "Target prim is not a mesh: " + meshId};
            return false;
        }
    }
    const clay::ext::MeshEdit meshEdit(host);
    auto editable = meshEdit.EnsureMeshEditable(meshId.c_str(), ctx);
    if (!editable) {
        std::string reason = editable.Message();
        if (!reason.empty() && reason.front() == '{') {
            Json parsed;
            if (Json::Parse(reason, parsed) && parsed.IsObject() &&
                parsed.Has("code") && parsed.Has("message")) {
                outError = {
                    parsed.String("code", "mesh_not_editable"),
                    parsed.String("path", "/meshId"),
                    parsed.String("message", "Target mesh is not editable."),
                    CLAY_SEVERITY_WARNING,
                };
                return false;
            }
        }
        outError = {
            "mesh_not_editable", "/meshId",
            reason.empty() ? "Target mesh is not editable." : std::move(reason),
            CLAY_SEVERITY_WARNING,
        };
        return false;
    }
    return true;
}

std::string BuildMeshSelectionRevision(const clay::ext::PrimRevisionSnapshot& rev) {
    return std::to_string(rev.identity) + ":" +
           std::to_string(rev.meshTopology) + ":" +
           std::to_string(rev.meshPositions) + ":" +
           std::to_string(rev.worldTransform);
}

std::unordered_map<uint32_t, int> BuildDenseVertexMap(const clay::ext::MeshIndexedSnapshot& snap) {
    std::unordered_map<uint32_t, int> map;
    map.reserve(snap.denseVertexIds.size());
    for (size_t i = 0; i < snap.denseVertexIds.size(); ++i)
        map.emplace(snap.denseVertexIds[i], static_cast<int>(i));
    return map;
}

std::unordered_map<uint32_t, int> BuildDenseFaceMap(const clay::ext::MeshIndexedSnapshot& snap) {
    std::unordered_map<uint32_t, int> map;
    map.reserve(snap.denseFaceIds.size());
    for (size_t i = 0; i < snap.denseFaceIds.size(); ++i)
        map.emplace(snap.denseFaceIds[i], static_cast<int>(i));
    return map;
}

bool SessionFindEdgeBetweenVertices(const clay::ext::MeshEditSession& session,
                                    uint32_t va,
                                    uint32_t vb,
                                    uint32_t& outEdgeId) {
    if (!session || va == vb)
        return false;
    const auto edges = session.GetVertexEdges(va);
    for (uint32_t eid : edges) {
        auto ev = session.GetEdgeVertices(eid);
        if (ev && ((ev.Value().a == va && ev.Value().b == vb) ||
                   (ev.Value().a == vb && ev.Value().b == va))) {
            outEdgeId = eid;
            return true;
        }
    }
    return false;
}

clay::ext::Result<void> ResolveScopeIsolation(ClayCommandContext* /*ctx*/,
                                              std::string_view argsJson,
                                              ClayCommandIsolationSink& sink) {
    Json obj;
    if (!Json::Parse(argsJson, obj) || !obj.IsObject()) {
        if (sink.set_policy)
            sink.set_policy(sink.handle, CLAY_COMMAND_ISOLATION_ALLOWED);
        return clay::ext::Result<void>::Success();
    }
    const bool isAll = obj.String("scope") == "all";
    if (sink.set_policy) {
        sink.set_policy(sink.handle,
                        isAll ? CLAY_COMMAND_ISOLATION_REQUIRES_WHOLE_MESH
                              : CLAY_COMMAND_ISOLATION_ALLOWED);
    }
    if (isAll) {
        const std::string meshId = obj.String("meshId");
        if (!meshId.empty() && sink.add_target)
            sink.add_target(sink.handle, meshId.c_str(), "/meshId");
    }
    return clay::ext::Result<void>::Success();
}

clay::ext::Result<void> ResolveWholeMeshIsolation(ClayCommandContext* /*ctx*/,
                                                  std::string_view argsJson,
                                                  ClayCommandIsolationSink& sink) {
    if (sink.set_policy)
        sink.set_policy(sink.handle, CLAY_COMMAND_ISOLATION_REQUIRES_WHOLE_MESH);
    Json obj;
    if (Json::Parse(argsJson, obj) && obj.IsObject()) {
        const std::string meshId = obj.String("meshId");
        if (!meshId.empty() && sink.add_target)
            sink.add_target(sink.handle, meshId.c_str(), "/meshId");
    }
    return clay::ext::Result<void>::Success();
}

} // namespace clay::mesh_modeling
