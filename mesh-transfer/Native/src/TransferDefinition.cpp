#include "TransferDefinition.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <utility>

namespace clay::transfer {
namespace {

constexpr const char* kPrefix = "clay:transfer:";

const Json& RequireField(const Json& obj, const char* key, const std::string& path = "$") {
    if (!obj.IsObject())
        throw std::runtime_error(path + ": expected object.");
    const Json* p = obj.Get(key);
    if (!p)
        throw std::runtime_error(path + "." + key + ": missing required field.");
    return *p;
}

void RejectUnknownKeys(const Json& obj,
                       const std::set<std::string>& allowed,
                       const std::string& path) {
    if (!obj.IsObject())
        throw std::runtime_error(path + ": expected object.");
    for (const auto& [k, _] : obj.AsObject()) {
        if (!allowed.contains(k))
            throw std::runtime_error(path + "." + k + ": unexpected property.");
    }
}

bool RequireBool(const Json& obj, const char* key, const std::string& path) {
    const Json& v = RequireField(obj, key, path);
    if (!v.IsBool())
        throw std::runtime_error(path + "." + key + ": expected boolean.");
    return v.AsBool();
}

std::string RequireString(const Json& obj, const char* key, const std::string& path,
                          size_t minLen = 0u, size_t maxLen = 4096u) {
    const Json& v = RequireField(obj, key, path);
    if (!v.IsString())
        throw std::runtime_error(path + "." + key + ": expected string.");
    const std::string s = v.AsString();
    if (s.size() < minLen || s.size() > maxLen)
        throw std::runtime_error(path + "." + key + ": string length out of range.");
    return s;
}

int RequireInt(const Json& obj, const char* key, const std::string& path,
               int minVal, int maxVal) {
    const Json& v = RequireField(obj, key, path);
    int out = 0;
    if (!DecodeStrictInt(v, out) || out < minVal || out > maxVal)
        throw std::runtime_error(path + "." + key + ": expected integer in range.");
    return out;
}

double RequireNumber(const Json& obj, const char* key, const std::string& path,
                     double minVal, double maxVal) {
    const Json& v = RequireField(obj, key, path);
    double out = 0.0;
    if (!DecodeFiniteDouble(v, out) || out < minVal || out > maxVal)
        throw std::runtime_error(path + "." + key + ": expected finite number in range.");
    return out;
}

Json PointValue(const TransferDefinitionPoint& p) {
    return Json::Object({
        {"face", p.face},
        {"triangle", Json::Array({p.triangle[0], p.triangle[1], p.triangle[2]})},
        {"barycentric", EncodeVec3(p.barycentric)},
    });
}

TransferDefinitionPoint DecodePoint(const Json& v, const std::string& path) {
    static const std::set<std::string> kKeys{"face", "triangle", "barycentric"};
    RejectUnknownKeys(v, kKeys, path);

    TransferDefinitionPoint p;
    p.face = RequireInt(v, "face", path, 0, std::numeric_limits<int>::max());

    const Json& tri = RequireField(v, "triangle", path);
    if (!tri.IsArray() || tri.AsArray().size() != 3u)
        throw std::runtime_error(path + ".triangle: surface attachments require three corners.");
    for (size_t i = 0; i < 3u; ++i) {
        int corner = 0;
        if (!DecodeStrictInt(tri.AsArray()[i], corner) || corner < 0)
            throw std::runtime_error(path + ".triangle: corner must be non-negative integer.");
        p.triangle[i] = corner;
    }

    const Json& bary = RequireField(v, "barycentric", path);
    if (!bary.IsArray() || bary.AsArray().size() != 3u)
        throw std::runtime_error(path + ".barycentric: surface attachments require three weights.");
    for (size_t i = 0; i < 3u; ++i) {
        double w = 0.0;
        if (!DecodeFiniteDouble(bary.AsArray()[i], w) || w < 0.0 || w > 1.0)
            throw std::runtime_error(path + ".barycentric: weights must be in [0, 1].");
        p.barycentric[i] = static_cast<float>(w);
    }
    const float sum = p.barycentric.x + p.barycentric.y + p.barycentric.z;
    if (std::fabs(sum - 1.0f) > 1.0e-4f)
        throw std::runtime_error("Landmark barycentric weights must be nonnegative and sum to one.");
    return p;
}

TransferDefinitionPoint CapturePoint(const TransferMeshSnapshot& mesh,
                                     const TransferSurfaceLocator& p) {
    if (!mesh.mesh)
        throw std::runtime_error("Mesh snapshot has no geometry.");
    const auto it = std::find(mesh.mesh->denseFaceIds.begin(), mesh.mesh->denseFaceIds.end(), p.faceId);
    if (it == mesh.mesh->denseFaceIds.end())
        throw std::runtime_error("Landmark face no longer exists.");
    return {
        static_cast<int>(it - mesh.mesh->denseFaceIds.begin()),
        p.triangleDenseVertices,
        p.barycentric
    };
}

TransferSurfaceLocator ResolvePoint(const TransferMeshSnapshot& mesh,
                                    const TransferDefinitionPoint& p) {
    if (!mesh.mesh || p.face < 0 || static_cast<size_t>(p.face) >= mesh.mesh->faces.size())
        throw std::runtime_error("Landmark references a missing polygon.");
    const auto face = mesh.mesh->faces[static_cast<size_t>(p.face)];
    std::array<Vec3, 3> vertices{};
    for (size_t i = 0; i < 3u; ++i) {
        const int v = p.triangle[i];
        if (v < 0 || static_cast<size_t>(v) >= mesh.VertexCount() ||
            std::find(face.begin(), face.end(), v) == face.end()) {
            throw std::runtime_error("Landmark triangle does not match current topology.");
        }
        const size_t off = static_cast<size_t>(v) * 3u;
        vertices[i] = {
            mesh.mesh->vertices[off],
            mesh.mesh->vertices[off + 1u],
            mesh.mesh->vertices[off + 2u]
        };
    }
    const Vec3 normal = (vertices[1] - vertices[0]).Cross(vertices[2] - vertices[0]);
    if (normal.LengthSq() < 1.0e-12f)
        throw std::runtime_error("Landmark references a degenerate triangle.");
    const FaceId faceId = static_cast<size_t>(p.face) < mesh.mesh->denseFaceIds.size()
        ? mesh.mesh->denseFaceIds[static_cast<size_t>(p.face)]
        : FaceId{static_cast<uint32_t>(p.face)};
    return {
        mesh.meshId,
        faceId,
        p.triangle,
        p.barycentric,
        vertices[0] * p.barycentric.x + vertices[1] * p.barycentric.y + vertices[2] * p.barycentric.z,
        SafeNormalize(normal),
        mesh.topologyRevision,
        mesh.positionRevision
    };
}

void WriteAttr(const clay::ext::Scene& scene,
               ClayCommandContext* ctx,
               const char* primPath,
               const std::string& suffix,
               const char* usdType,
               const clay::ext::VariantValue& val) {
    const std::string attrName = std::string(kPrefix) + suffix;
    auto res = scene.WriteAttribute(ctx, primPath, attrName.c_str(), val, usdType);
    if (!res) {
        throw std::runtime_error("Cannot write transfer field '" + suffix + "'" +
                                 (res.Message().empty() ? "." : (": " + res.Message())));
    }
}

clay::ext::VariantValue ReadAttr(const clay::ext::Scene& scene,
                                 ClayCommandContext* ctx,
                                 const char* primPath,
                                 const std::string& suffix,
                                 ClayValueType expectedType) {
    const std::string attrName = std::string(kPrefix) + suffix;
    auto res = scene.ReadAttribute(ctx, primPath, attrName.c_str());
    if (!res)
        throw std::runtime_error("Invalid transfer field: " + suffix);
    const clay::ext::VariantValue& out = res.Value();
    if (out.Type() != expectedType) {
        const bool strCompat =
            (expectedType == CLAY_VAL_TOKEN && out.Type() == CLAY_VAL_STRING) ||
            (expectedType == CLAY_VAL_STRING && out.Type() == CLAY_VAL_TOKEN) ||
            (expectedType == CLAY_VAL_ASSET_PATH_ARRAY && out.Type() == CLAY_VAL_STRING_ARRAY) ||
            (expectedType == CLAY_VAL_STRING_ARRAY && out.Type() == CLAY_VAL_ASSET_PATH_ARRAY);
        if (!strCompat)
            throw std::runtime_error("Transfer field has unexpected type: " + suffix);
    }
    return std::move(res.Value());
}

} // namespace

std::string TransferTopologySignature(const TransferMeshSnapshot& mesh) {
    uint64_t hash = 1469598103934665603ULL;
    const auto add = [&](uint64_t v) {
        hash ^= v;
        hash *= 1099511628211ULL;
    };
    add(mesh.VertexCount());
    if (mesh.mesh) {
        for (size_t f = 0; f < mesh.mesh->faces.size(); ++f) {
            const auto face = mesh.mesh->faces[f];
            add(face.size());
            for (int v : face) add(static_cast<uint64_t>(v));
        }
    }
    return std::to_string(hash);
}

std::vector<TransferDefinitionLandmark> CaptureDefinitionLandmarks(
    const TransferMeshSnapshot& source,
    const TransferMeshSnapshot& target,
    std::span<const TransferLandmarkPair> pairs) {
    std::vector<TransferDefinitionLandmark> result;
    result.reserve(pairs.size());
    for (const auto& p : pairs) {
        result.push_back({
            p.id,
            CapturePoint(source, p.source),
            CapturePoint(target, p.target),
            p.weight
        });
    }
    return result;
}

bool ResolveDefinitionLandmarks(const TransferDefinition& definition,
                                const TransferMeshSnapshot& source,
                                const TransferMeshSnapshot& target,
                                std::vector<TransferLandmarkPair>& landmarks,
                                std::string& error) {
    try {
        if (!definition.landmarks.empty() &&
            (definition.sourceTopology != TransferTopologySignature(source) ||
             definition.targetTopology != TransferTopologySignature(target))) {
            throw std::runtime_error(
                "Mesh topology changed. Clear or repair the definition's landmarks before solving.");
        }
        std::vector<TransferLandmarkPair> resolved;
        resolved.reserve(definition.landmarks.size());
        for (const auto& p : definition.landmarks) {
            resolved.push_back({
                p.id,
                ResolvePoint(source, p.source),
                ResolvePoint(target, p.target),
                p.weight
            });
        }
        landmarks = std::move(resolved);
        error.clear();
        return true;
    } catch (const std::exception& e) {
        error = e.what();
        return false;
    }
}

Json TransferDefinitionValue(const TransferDefinition& d) {
    Json landmarks = Json::Array();
    landmarks.MutableArray().reserve(d.landmarks.size());
    for (const auto& p : d.landmarks) {
        landmarks.Push(Json::Object({
            {"id", static_cast<double>(p.id)},
            {"source", PointValue(p.source)},
            {"target", PointValue(p.target)},
            {"weight", static_cast<double>(p.weight)},
        }));
    }

    Json primvars = Json::Array();
    primvars.MutableArray().reserve(d.primvars.size());
    for (const auto& p : d.primvars) {
        primvars.Push(Json::Object({
            {"sourceName", p.sourceName},
            {"targetName", p.targetName},
            {"domain", static_cast<int>(p.sourceDomain)},
            {"conflict", static_cast<int>(p.conflict)},
        }));
    }

    Json textures = Json::Array();
    textures.MutableArray().reserve(d.textures.size());
    for (const auto& t : d.textures) {
        textures.Push(Json::Object({
            {"targetKey", t.targetKey},
            {"outputPath", t.outputPath},
            {"authoredOutputPath", t.authoredOutputPath},
            {"resolutionIndex", t.resolutionIndex},
            {"paddingPixels", t.paddingPixels},
            {"selected", t.selected},
        }));
    }

    const auto& o = d.options;
    return Json::Object({
        {"sourceMeshId", d.sourceMeshId},
        {"targetMeshId", d.targetMeshId},
        {"sourceTopology", d.sourceTopology},
        {"targetTopology", d.targetTopology},
        {"landmarks", std::move(landmarks)},
        {"primvars", std::move(primvars)},
        {"textures", std::move(textures)},
        {"alignMeshes", d.alignMeshes},
        {"previewDeformation", d.previewDeformation},
        {"previewError", d.previewError},
        {"transferPositions", d.transferPositions},
        {"transferNormals", d.transferNormals},
        {"transferPrimvars", d.transferPrimvars},
        {"primvarConflict", static_cast<int>(d.primvarConflict)},
        {"solverOptions", Json::Object({
            {"solveSpace", o.solveSpace == TransferSolveSpace::Local ? "Local" : "World"},
            {"allowUniformScale", o.allowUniformScale},
            {"maximumGraphNodes", static_cast<int64_t>(o.maximumGraphNodes)},
            {"graphNeighborCount", static_cast<int64_t>(o.graphNeighborCount)},
            {"vertexInfluenceCount", static_cast<int64_t>(o.vertexInfluenceCount)},
            {"nonRigidIterations", o.nonRigidIterations},
            {"icpLevels", o.icpLevels},
            {"landmarkWeight", static_cast<double>(o.landmarkWeight)},
            {"rigidityWeight", static_cast<double>(o.rigidityWeight)},
            {"surfaceWeight", static_cast<double>(o.surfaceWeight)},
            {"maximumDistanceFraction", static_cast<double>(o.maximumDistanceFraction)},
            {"minimumNormalAgreement", static_cast<double>(o.minimumNormalAgreement)},
            {"maximumStretch", static_cast<double>(o.maximumStretch)},
        })},
    });
}

TransferDefinition DecodeTransferDefinition(const Json& value) {
    static const std::set<std::string> kTopKeys{
        "sourceMeshId", "targetMeshId", "sourceTopology", "targetTopology",
        "landmarks", "primvars", "textures",
        "alignMeshes", "previewDeformation", "previewError",
        "transferPositions", "transferNormals", "transferPrimvars",
        "primvarConflict", "solverOptions"
    };
    RejectUnknownKeys(value, kTopKeys, "$");

    TransferDefinition d;
    d.sourceMeshId = RequireString(value, "sourceMeshId", "$", 0u, 4096u);
    d.targetMeshId = RequireString(value, "targetMeshId", "$", 0u, 4096u);
    if (!d.sourceMeshId.empty() && d.sourceMeshId == d.targetMeshId)
        throw std::runtime_error("From and To must be different meshes.");
    d.sourceTopology = RequireString(value, "sourceTopology", "$", 0u, 4096u);
    d.targetTopology = RequireString(value, "targetTopology", "$", 0u, 4096u);
    d.alignMeshes = RequireBool(value, "alignMeshes", "$");
    d.previewDeformation = RequireBool(value, "previewDeformation", "$");
    d.previewError = RequireBool(value, "previewError", "$");
    d.transferPositions = RequireBool(value, "transferPositions", "$");
    d.transferNormals = RequireBool(value, "transferNormals", "$");
    d.transferPrimvars = RequireBool(value, "transferPrimvars", "$");
    d.primvarConflict = static_cast<TransferPrimvarConflict>(
        RequireInt(value, "primvarConflict", "$", 0, 2));

    const Json& o = RequireField(value, "solverOptions", "$");
    static const std::set<std::string> kOptKeys{
        "solveSpace", "allowUniformScale",
        "maximumGraphNodes", "graphNeighborCount", "vertexInfluenceCount",
        "nonRigidIterations", "icpLevels",
        "landmarkWeight", "rigidityWeight", "surfaceWeight",
        "maximumDistanceFraction", "minimumNormalAgreement", "maximumStretch"
    };
    RejectUnknownKeys(o, kOptKeys, "$.solverOptions");

    const std::string space = RequireString(o, "solveSpace", "$.solverOptions", 1u, 32u);
    if (space == "Local") d.options.solveSpace = TransferSolveSpace::Local;
    else if (space == "World") d.options.solveSpace = TransferSolveSpace::World;
    else throw std::runtime_error("$.solverOptions.solveSpace: must be 'Local' or 'World'.");

    d.options.allowUniformScale = RequireBool(o, "allowUniformScale", "$.solverOptions");
    d.options.maximumGraphNodes = static_cast<size_t>(
        RequireInt(o, "maximumGraphNodes", "$.solverOptions", 1, 4096));
    d.options.graphNeighborCount = static_cast<size_t>(
        RequireInt(o, "graphNeighborCount", "$.solverOptions", 1, 4096));
    d.options.vertexInfluenceCount = static_cast<size_t>(
        RequireInt(o, "vertexInfluenceCount", "$.solverOptions", 1, 4096));
    d.options.nonRigidIterations = RequireInt(o, "nonRigidIterations", "$.solverOptions", 1, 4096);
    d.options.icpLevels = RequireInt(o, "icpLevels", "$.solverOptions", 1, 4096);
    d.options.landmarkWeight = static_cast<float>(
        RequireNumber(o, "landmarkWeight", "$.solverOptions", 0.0, 1.0e6));
    d.options.rigidityWeight = static_cast<float>(
        RequireNumber(o, "rigidityWeight", "$.solverOptions", 0.0, 1.0e6));
    d.options.surfaceWeight = static_cast<float>(
        RequireNumber(o, "surfaceWeight", "$.solverOptions", 0.0, 1.0e6));
    d.options.maximumDistanceFraction = static_cast<float>(
        RequireNumber(o, "maximumDistanceFraction", "$.solverOptions", 0.0, 1.0e6));
    d.options.minimumNormalAgreement = static_cast<float>(
        RequireNumber(o, "minimumNormalAgreement", "$.solverOptions", -1.0, 1.0));
    d.options.maximumStretch = static_cast<float>(
        RequireNumber(o, "maximumStretch", "$.solverOptions", 0.0, 1.0e6));

    const Json& lms = RequireField(value, "landmarks", "$");
    if (!lms.IsArray() || lms.AsArray().size() > 4096u)
        throw std::runtime_error("$.landmarks: expected array (at most 4096).");
    std::set<uint64_t> ids;
    static const std::set<std::string> kLmKeys{"id", "source", "target", "weight"};
    for (size_t i = 0; i < lms.AsArray().size(); ++i) {
        const std::string itemPath = "$.landmarks[" + std::to_string(i) + "]";
        const Json& p = lms.AsArray()[i];
        RejectUnknownKeys(p, kLmKeys, itemPath);
        uint64_t id = 0u;
        if (!DecodeStrictUint64(RequireField(p, "id", itemPath), id) ||
            id == 0u || !ids.insert(id).second) {
            throw std::runtime_error("Landmark IDs must be unique and positive.");
        }
        const float weight = static_cast<float>(RequireNumber(p, "weight", itemPath, 1.0e-8, 1.0e8));
        d.landmarks.push_back({
            id,
            DecodePoint(RequireField(p, "source", itemPath), itemPath + ".source"),
            DecodePoint(RequireField(p, "target", itemPath), itemPath + ".target"),
            weight
        });
    }

    const Json& pvs = RequireField(value, "primvars", "$");
    if (!pvs.IsArray() || pvs.AsArray().size() > 4096u)
        throw std::runtime_error("$.primvars: expected array (at most 4096).");
    static const std::set<std::string> kPvKeys{"sourceName", "targetName", "domain", "conflict"};
    for (size_t i = 0; i < pvs.AsArray().size(); ++i) {
        const std::string itemPath = "$.primvars[" + std::to_string(i) + "]";
        const Json& p = pvs.AsArray()[i];
        RejectUnknownKeys(p, kPvKeys, itemPath);
        d.primvars.push_back({
            RequireString(p, "sourceName", itemPath, 1u, 256u),
            static_cast<PrimvarDomain>(RequireInt(p, "domain", itemPath, 0, 4)),
            static_cast<TransferPrimvarConflict>(RequireInt(p, "conflict", itemPath, 0, 2)),
            RequireString(p, "targetName", itemPath, 0u, 256u),
        });
    }

    const Json& texs = RequireField(value, "textures", "$");
    if (!texs.IsArray() || texs.AsArray().size() != 4u)
        throw std::runtime_error("Transfer defines four texture channels.");
    static const std::set<std::string> kTexKeys{
        "targetKey", "outputPath", "authoredOutputPath",
        "resolutionIndex", "paddingPixels", "selected"
    };
    for (size_t i = 0; i < 4u; ++i) {
        const std::string itemPath = "$.textures[" + std::to_string(i) + "]";
        const Json& t = texs.AsArray()[i];
        RejectUnknownKeys(t, kTexKeys, itemPath);
        d.textures[i] = {
            RequireString(t, "targetKey", itemPath, 0u, 4096u),
            RequireString(t, "outputPath", itemPath, 0u, 4096u),
            RequireString(t, "authoredOutputPath", itemPath, 0u, 4096u),
            RequireInt(t, "resolutionIndex", itemPath, 0, 3),
            RequireInt(t, "paddingPixels", itemPath, 0, 256),
            RequireBool(t, "selected", itemPath),
        };
    }

    return d;
}

Json TransferDefinitionSchema() {
    const Json point = schema::Object({
        {"face", schema::Integer({}, 0)},
        {"triangle", schema::Array(schema::Integer({}, 0), {}, 3, 3)},
        {"barycentric", schema::Array(schema::Number({}, 0.0, 1.0), {}, 3, 3)},
    }, {"face", "triangle", "barycentric"}, {}, false);

    std::map<std::string, Json> options{
        {"solveSpace", schema::Enum({"Local", "World"})},
        {"allowUniformScale", schema::Boolean()},
        {"maximumGraphNodes", schema::Integer({}, 1, 4096)},
        {"graphNeighborCount", schema::Integer({}, 1, 4096)},
        {"vertexInfluenceCount", schema::Integer({}, 1, 4096)},
        {"nonRigidIterations", schema::Integer({}, 1, 4096)},
        {"icpLevels", schema::Integer({}, 1, 4096)},
        {"landmarkWeight", schema::Number({}, 0.0, 1.0e6)},
        {"rigidityWeight", schema::Number({}, 0.0, 1.0e6)},
        {"surfaceWeight", schema::Number({}, 0.0, 1.0e6)},
        {"maximumDistanceFraction", schema::Number({}, 0.0, 1.0e6)},
        {"minimumNormalAgreement", schema::Number({}, -1.0, 1.0)},
        {"maximumStretch", schema::Number({}, 0.0, 1.0e6)},
    };
    std::vector<std::string> optionKeys;
    for (const auto& [k, _] : options) optionKeys.push_back(k);

    std::map<std::string, Json> fields{
        {"alignMeshes", schema::Boolean()},
        {"landmarks", schema::Array(schema::Object({
            {"id", schema::Integer({}, 1, 9007199254740991LL)},
            {"source", point},
            {"target", point},
            {"weight", schema::Number({}, 1.0e-8, 1.0e8)},
        }, {"id", "source", "target", "weight"}, {}, false), {}, 0, 4096)},
        {"previewDeformation", schema::Boolean()},
        {"previewError", schema::Boolean()},
        {"primvarConflict", schema::Integer({}, 0, 2)},
        {"primvars", schema::Array(schema::Object({
            {"sourceName", schema::String({}, 1, 256)},
            {"targetName", schema::String({}, 0, 256)},
            {"domain", schema::Integer({}, 0, 4)},
            {"conflict", schema::Integer({}, 0, 2)},
        }, {"sourceName", "targetName", "domain", "conflict"}, {}, false), {}, 0, 4096)},
        {"solverOptions", schema::Object(std::move(options), std::move(optionKeys), {}, false)},
        {"sourceMeshId", schema::String({}, 0, 4096)},
        {"sourceTopology", schema::String({}, 0, 4096)},
        {"targetMeshId", schema::String({}, 0, 4096)},
        {"targetTopology", schema::String({}, 0, 4096)},
        {"textures", schema::Array(schema::Object({
            {"targetKey", schema::String({}, 0, 4096)},
            {"outputPath", schema::String({}, 0, 4096)},
            {"authoredOutputPath", schema::String({}, 0, 4096)},
            {"resolutionIndex", schema::Integer({}, 0, 3)},
            {"paddingPixels", schema::Integer({}, 0, 256)},
            {"selected", schema::Boolean()},
        }, {"targetKey", "outputPath", "authoredOutputPath", "resolutionIndex", "paddingPixels", "selected"},
           {}, false), {}, 4, 4)},
        {"transferNormals", schema::Boolean()},
        {"transferPositions", schema::Boolean()},
        {"transferPrimvars", schema::Boolean()},
    };
    std::vector<std::string> keys;
    for (const auto& [k, _] : fields) keys.push_back(k);
    return schema::Object(std::move(fields), std::move(keys), {}, false);
}

bool IsTransferDefinitionPrim(const clay::ext::Scene& scene,
                              ClayCommandContext* ctx,
                              const char* primPath) {
    if (!scene.Available() || !primPath || !*primPath)
        return false;
    if (auto usdType = scene.GetPrimUsdTypeName(ctx, primPath);
        usdType && usdType.Value() == "ClayTransferDefinition") {
        return true;
    }
    if (auto handle = scene.FindPrim(ctx, primPath); handle) {
        if (auto regType = scene.GetPrimTypeId(ctx, handle.Value());
            regType && regType.Value() == "mesh.transferDefinition") {
            return true;
        }
    }
    return false;
}

void WriteTransferDefinition(const clay::ext::Scene& scene,
                             ClayCommandContext* ctx,
                             const char* primPath,
                             const TransferDefinition& d) {
    using V = clay::ext::VariantValue;
    WriteAttr(scene, ctx, primPath, "schemaVersion", "int", V::Int32(1));
    WriteAttr(scene, ctx, primPath, "sourceTopology", "string", V::String(d.sourceTopology));
    WriteAttr(scene, ctx, primPath, "targetTopology", "string", V::String(d.targetTopology));
    WriteAttr(scene, ctx, primPath, "alignMeshes", "bool", V::Bool(d.alignMeshes));
    WriteAttr(scene, ctx, primPath, "previewDeformation", "bool", V::Bool(d.previewDeformation));
    WriteAttr(scene, ctx, primPath, "previewError", "bool", V::Bool(d.previewError));
    WriteAttr(scene, ctx, primPath, "transferPositions", "bool", V::Bool(d.transferPositions));
    WriteAttr(scene, ctx, primPath, "transferNormals", "bool", V::Bool(d.transferNormals));
    WriteAttr(scene, ctx, primPath, "transferPrimvars", "bool", V::Bool(d.transferPrimvars));
    WriteAttr(scene, ctx, primPath, "primvarConflict", "int", V::Int32(static_cast<int32_t>(d.primvarConflict)));

    const auto& o = d.options;
    WriteAttr(scene, ctx, primPath, "solverOptions:solveSpace", "token",
              V::Token(o.solveSpace == TransferSolveSpace::Local ? "Local" : "World"));
    WriteAttr(scene, ctx, primPath, "solverOptions:allowUniformScale", "bool", V::Bool(o.allowUniformScale));
    WriteAttr(scene, ctx, primPath, "solverOptions:maximumGraphNodes", "int",
              V::Int32(static_cast<int32_t>(o.maximumGraphNodes)));
    WriteAttr(scene, ctx, primPath, "solverOptions:graphNeighborCount", "int",
              V::Int32(static_cast<int32_t>(o.graphNeighborCount)));
    WriteAttr(scene, ctx, primPath, "solverOptions:vertexInfluenceCount", "int",
              V::Int32(static_cast<int32_t>(o.vertexInfluenceCount)));
    WriteAttr(scene, ctx, primPath, "solverOptions:nonRigidIterations", "int", V::Int32(o.nonRigidIterations));
    WriteAttr(scene, ctx, primPath, "solverOptions:icpLevels", "int", V::Int32(o.icpLevels));
    WriteAttr(scene, ctx, primPath, "solverOptions:landmarkWeight", "double", V::Double(o.landmarkWeight));
    WriteAttr(scene, ctx, primPath, "solverOptions:rigidityWeight", "double", V::Double(o.rigidityWeight));
    WriteAttr(scene, ctx, primPath, "solverOptions:surfaceWeight", "double", V::Double(o.surfaceWeight));
    WriteAttr(scene, ctx, primPath, "solverOptions:maximumDistanceFraction", "double",
              V::Double(o.maximumDistanceFraction));
    WriteAttr(scene, ctx, primPath, "solverOptions:minimumNormalAgreement", "double",
              V::Double(o.minimumNormalAgreement));
    WriteAttr(scene, ctx, primPath, "solverOptions:maximumStretch", "double", V::Double(o.maximumStretch));

    {
        std::vector<std::string> srcTargets;
        if (!d.sourceMeshId.empty()) srcTargets.push_back(d.sourceMeshId);
        if (auto res = scene.SetRelationshipTargets(ctx, primPath, "clay:transfer:sourceMesh", srcTargets); !res)
            throw std::runtime_error("Cannot author transfer sourceMesh relationship: " + res.Message());

        std::vector<std::string> dstTargets;
        if (!d.targetMeshId.empty()) dstTargets.push_back(d.targetMeshId);
        if (auto res = scene.SetRelationshipTargets(ctx, primPath, "clay:transfer:targetMesh", dstTargets); !res)
            throw std::runtime_error("Cannot author transfer targetMesh relationship: " + res.Message());
    }

    std::vector<uint64_t> ids;
    std::vector<float> weights;
    std::vector<int32_t> sourceFaces, targetFaces;
    std::vector<clay::ext::Vec3i> sourceTriangles, targetTriangles;
    std::vector<Vec3> sourceBary, targetBary;
    ids.reserve(d.landmarks.size());
    weights.reserve(d.landmarks.size());
    sourceFaces.reserve(d.landmarks.size());
    targetFaces.reserve(d.landmarks.size());
    sourceTriangles.reserve(d.landmarks.size());
    targetTriangles.reserve(d.landmarks.size());
    sourceBary.reserve(d.landmarks.size());
    targetBary.reserve(d.landmarks.size());
    for (const auto& p : d.landmarks) {
        ids.push_back(p.id);
        weights.push_back(p.weight);
        sourceFaces.push_back(p.source.face);
        targetFaces.push_back(p.target.face);
        sourceTriangles.push_back({p.source.triangle[0], p.source.triangle[1], p.source.triangle[2]});
        targetTriangles.push_back({p.target.triangle[0], p.target.triangle[1], p.target.triangle[2]});
        sourceBary.push_back(p.source.barycentric);
        targetBary.push_back(p.target.barycentric);
    }
    WriteAttr(scene, ctx, primPath, "landmarks:ids", "uint64[]", V::UInt64Array(std::move(ids)));
    WriteAttr(scene, ctx, primPath, "landmarks:weights", "float[]", V::FloatArray(std::move(weights)));
    WriteAttr(scene, ctx, primPath, "landmarks:sourceFaces", "int[]", V::Int32Array(std::move(sourceFaces)));
    WriteAttr(scene, ctx, primPath, "landmarks:targetFaces", "int[]", V::Int32Array(std::move(targetFaces)));
    WriteAttr(scene, ctx, primPath, "landmarks:sourceTriangles", "int3[]", V::Vec3iArray(std::move(sourceTriangles)));
    WriteAttr(scene, ctx, primPath, "landmarks:targetTriangles", "int3[]", V::Vec3iArray(std::move(targetTriangles)));
    WriteAttr(scene, ctx, primPath, "landmarks:sourceBarycentric", "float3[]", V::Vec3Array(std::move(sourceBary)));
    WriteAttr(scene, ctx, primPath, "landmarks:targetBarycentric", "float3[]", V::Vec3Array(std::move(targetBary)));

    std::vector<std::string> names, targetNames;
    std::vector<int32_t> domains, conflicts;
    for (const auto& p : d.primvars) {
        names.push_back(p.sourceName);
        targetNames.push_back(p.targetName);
        domains.push_back(static_cast<int32_t>(p.sourceDomain));
        conflicts.push_back(static_cast<int32_t>(p.conflict));
    }
    WriteAttr(scene, ctx, primPath, "primvars:names", "string[]", V::StringArray(std::move(names)));
    WriteAttr(scene, ctx, primPath, "primvars:targetNames", "string[]", V::StringArray(std::move(targetNames)));
    WriteAttr(scene, ctx, primPath, "primvars:domains", "int[]", V::Int32Array(std::move(domains)));
    WriteAttr(scene, ctx, primPath, "primvars:conflicts", "int[]", V::Int32Array(std::move(conflicts)));

    std::vector<uint8_t> texSelected;
    std::vector<std::string> texTargetKeys, texOutputPaths, texAuthoredOutputPaths;
    std::vector<int32_t> texResolutionIndices, texPaddingPixels;
    for (const auto& ch : d.textures) {
        texSelected.push_back(ch.selected ? 1u : 0u);
        texTargetKeys.push_back(ch.targetKey);
        texOutputPaths.push_back(ch.outputPath);
        texAuthoredOutputPaths.push_back(ch.authoredOutputPath);
        texResolutionIndices.push_back(ch.resolutionIndex);
        texPaddingPixels.push_back(ch.paddingPixels);
    }
    WriteAttr(scene, ctx, primPath, "textures:selected", "bool[]", V::BoolArray(std::move(texSelected)));
    WriteAttr(scene, ctx, primPath, "textures:targetKeys", "string[]", V::StringArray(std::move(texTargetKeys)));
    WriteAttr(scene, ctx, primPath, "textures:outputPaths", "asset[]", V::AssetPathArray(std::move(texOutputPaths)));
    WriteAttr(scene, ctx, primPath, "textures:authoredOutputPaths", "asset[]", V::AssetPathArray(std::move(texAuthoredOutputPaths)));
    WriteAttr(scene, ctx, primPath, "textures:resolutionIndices", "int[]", V::Int32Array(std::move(texResolutionIndices)));
    WriteAttr(scene, ctx, primPath, "textures:paddingPixels", "int[]", V::Int32Array(std::move(texPaddingPixels)));
}

TransferDefinition ReadTransferDefinition(const clay::ext::Scene& scene,
                                          ClayCommandContext* ctx,
                                          const char* primPath) {
    if (!IsTransferDefinitionPrim(scene, ctx, primPath))
        throw std::runtime_error("Expected a version-1 ClayTransferDefinition.");
    const auto ver = ReadAttr(scene, ctx, primPath, "schemaVersion", CLAY_VAL_INT32);
    if (ver.AsInt64() != 1)
        throw std::runtime_error("Expected a version-1 ClayTransferDefinition.");

    Json value = TransferDefinitionValue({});
    value.Set("sourceTopology", ReadAttr(scene, ctx, primPath, "sourceTopology", CLAY_VAL_STRING).AsString());
    value.Set("targetTopology", ReadAttr(scene, ctx, primPath, "targetTopology", CLAY_VAL_STRING).AsString());
    value.Set("alignMeshes", ReadAttr(scene, ctx, primPath, "alignMeshes", CLAY_VAL_BOOL).AsBool());
    value.Set("previewDeformation", ReadAttr(scene, ctx, primPath, "previewDeformation", CLAY_VAL_BOOL).AsBool());
    value.Set("previewError", ReadAttr(scene, ctx, primPath, "previewError", CLAY_VAL_BOOL).AsBool());
    value.Set("transferPositions", ReadAttr(scene, ctx, primPath, "transferPositions", CLAY_VAL_BOOL).AsBool());
    value.Set("transferNormals", ReadAttr(scene, ctx, primPath, "transferNormals", CLAY_VAL_BOOL).AsBool());
    value.Set("transferPrimvars", ReadAttr(scene, ctx, primPath, "transferPrimvars", CLAY_VAL_BOOL).AsBool());
    value.Set("primvarConflict", ReadAttr(scene, ctx, primPath, "primvarConflict", CLAY_VAL_INT32).AsInt64());

    Json& opts = value["solverOptions"];
    opts.Set("solveSpace", ReadAttr(scene, ctx, primPath, "solverOptions:solveSpace", CLAY_VAL_TOKEN).AsString());
    opts.Set("allowUniformScale", ReadAttr(scene, ctx, primPath, "solverOptions:allowUniformScale", CLAY_VAL_BOOL).AsBool());
    opts.Set("maximumGraphNodes", ReadAttr(scene, ctx, primPath, "solverOptions:maximumGraphNodes", CLAY_VAL_INT32).AsInt64());
    opts.Set("graphNeighborCount", ReadAttr(scene, ctx, primPath, "solverOptions:graphNeighborCount", CLAY_VAL_INT32).AsInt64());
    opts.Set("vertexInfluenceCount", ReadAttr(scene, ctx, primPath, "solverOptions:vertexInfluenceCount", CLAY_VAL_INT32).AsInt64());
    opts.Set("nonRigidIterations", ReadAttr(scene, ctx, primPath, "solverOptions:nonRigidIterations", CLAY_VAL_INT32).AsInt64());
    opts.Set("icpLevels", ReadAttr(scene, ctx, primPath, "solverOptions:icpLevels", CLAY_VAL_INT32).AsInt64());
    opts.Set("landmarkWeight", ReadAttr(scene, ctx, primPath, "solverOptions:landmarkWeight", CLAY_VAL_DOUBLE).AsDouble());
    opts.Set("rigidityWeight", ReadAttr(scene, ctx, primPath, "solverOptions:rigidityWeight", CLAY_VAL_DOUBLE).AsDouble());
    opts.Set("surfaceWeight", ReadAttr(scene, ctx, primPath, "solverOptions:surfaceWeight", CLAY_VAL_DOUBLE).AsDouble());
    opts.Set("maximumDistanceFraction", ReadAttr(scene, ctx, primPath, "solverOptions:maximumDistanceFraction", CLAY_VAL_DOUBLE).AsDouble());
    opts.Set("minimumNormalAgreement", ReadAttr(scene, ctx, primPath, "solverOptions:minimumNormalAgreement", CLAY_VAL_DOUBLE).AsDouble());
    opts.Set("maximumStretch", ReadAttr(scene, ctx, primPath, "solverOptions:maximumStretch", CLAY_VAL_DOUBLE).AsDouble());

    {
        if (auto targetsRes = scene.ReadRelationshipTargets(ctx, primPath, "clay:transfer:sourceMesh"); targetsRes) {
            if (targetsRes.Value().size() > 1u)
                throw std::runtime_error("Invalid transfer sourceMesh relationship.");
            value.Set("sourceMeshId", targetsRes.Value().empty() ? std::string{} : targetsRes.Value().front());
        } else {
            value.Set("sourceMeshId", "");
        }

        if (auto targetsRes = scene.ReadRelationshipTargets(ctx, primPath, "clay:transfer:targetMesh"); targetsRes) {
            if (targetsRes.Value().size() > 1u)
                throw std::runtime_error("Invalid transfer targetMesh relationship.");
            value.Set("targetMeshId", targetsRes.Value().empty() ? std::string{} : targetsRes.Value().front());
        } else {
            value.Set("targetMeshId", "");
        }
    }

    const auto idsV = ReadAttr(scene, ctx, primPath, "landmarks:ids", CLAY_VAL_UINT64_ARRAY);
    const auto weightsV = ReadAttr(scene, ctx, primPath, "landmarks:weights", CLAY_VAL_FLOAT_ARRAY);
    const auto sfV = ReadAttr(scene, ctx, primPath, "landmarks:sourceFaces", CLAY_VAL_INT32_ARRAY);
    const auto tfV = ReadAttr(scene, ctx, primPath, "landmarks:targetFaces", CLAY_VAL_INT32_ARRAY);
    const auto stV = ReadAttr(scene, ctx, primPath, "landmarks:sourceTriangles", CLAY_VAL_VEC3I_ARRAY);
    const auto ttV = ReadAttr(scene, ctx, primPath, "landmarks:targetTriangles", CLAY_VAL_VEC3I_ARRAY);
    const auto sbV = ReadAttr(scene, ctx, primPath, "landmarks:sourceBarycentric", CLAY_VAL_VEC3F_ARRAY);
    const auto tbV = ReadAttr(scene, ctx, primPath, "landmarks:targetBarycentric", CLAY_VAL_VEC3F_ARRAY);
    const auto& ids = idsV.As<std::vector<uint64_t>>();
    const auto& weights = weightsV.As<std::vector<float>>();
    const auto& sf = sfV.As<std::vector<int32_t>>();
    const auto& tf = tfV.As<std::vector<int32_t>>();
    const auto& st = stV.As<std::vector<clay::ext::Vec3i>>();
    const auto& tt = ttV.As<std::vector<clay::ext::Vec3i>>();
    const auto& sb = sbV.As<std::vector<Vec3>>();
    const auto& tb = tbV.As<std::vector<Vec3>>();
    if (ids.size() != weights.size() || ids.size() != sf.size() || ids.size() != tf.size() ||
        ids.size() != st.size() || ids.size() != tt.size() || ids.size() != sb.size() ||
        ids.size() != tb.size()) {
        throw std::runtime_error("Transfer landmark arrays have inconsistent lengths.");
    }
    Json& lmArr = value["landmarks"];
    for (size_t i = 0; i < ids.size(); ++i) {
        lmArr.Push(Json::Object({
            {"id", static_cast<double>(ids[i])},
            {"weight", static_cast<double>(weights[i])},
            {"source", PointValue({sf[i], {st[i].x, st[i].y, st[i].z}, sb[i]})},
            {"target", PointValue({tf[i], {tt[i].x, tt[i].y, tt[i].z}, tb[i]})},
        }));
    }

    const auto namesV = ReadAttr(scene, ctx, primPath, "primvars:names", CLAY_VAL_STRING_ARRAY);
    const auto targetNamesV = ReadAttr(scene, ctx, primPath, "primvars:targetNames", CLAY_VAL_STRING_ARRAY);
    const auto domainsV = ReadAttr(scene, ctx, primPath, "primvars:domains", CLAY_VAL_INT32_ARRAY);
    const auto conflictsV = ReadAttr(scene, ctx, primPath, "primvars:conflicts", CLAY_VAL_INT32_ARRAY);
    const auto& names = namesV.As<std::vector<std::string>>();
    const auto& targetNames = targetNamesV.As<std::vector<std::string>>();
    const auto& domains = domainsV.As<std::vector<int32_t>>();
    const auto& conflicts = conflictsV.As<std::vector<int32_t>>();
    if (names.size() != targetNames.size() || names.size() != domains.size() ||
        names.size() != conflicts.size()) {
        throw std::runtime_error("Transfer primvar arrays have inconsistent lengths.");
    }
    Json& pvArr = value["primvars"];
    for (size_t i = 0; i < names.size(); ++i) {
        pvArr.Push(Json::Object({
            {"sourceName", names[i]},
            {"targetName", targetNames[i]},
            {"domain", domains[i]},
            {"conflict", conflicts[i]},
        }));
    }

    const auto texSelectedV = ReadAttr(scene, ctx, primPath, "textures:selected", CLAY_VAL_BOOL_ARRAY);
    const auto texTargetKeysV = ReadAttr(scene, ctx, primPath, "textures:targetKeys", CLAY_VAL_STRING_ARRAY);
    const auto texOutputPathsV = ReadAttr(scene, ctx, primPath, "textures:outputPaths", CLAY_VAL_ASSET_PATH_ARRAY);
    const auto texAuthoredOutputPathsV = ReadAttr(scene, ctx, primPath, "textures:authoredOutputPaths", CLAY_VAL_ASSET_PATH_ARRAY);
    const auto texResolutionIndicesV = ReadAttr(scene, ctx, primPath, "textures:resolutionIndices", CLAY_VAL_INT32_ARRAY);
    const auto texPaddingPixelsV = ReadAttr(scene, ctx, primPath, "textures:paddingPixels", CLAY_VAL_INT32_ARRAY);
    const auto& texSelected = texSelectedV.As<std::vector<uint8_t>>();
    const auto& texTargetKeys = texTargetKeysV.As<std::vector<std::string>>();
    const auto& texOutputPaths = texOutputPathsV.As<std::vector<std::string>>();
    const auto& texAuthoredOutputPaths = texAuthoredOutputPathsV.As<std::vector<std::string>>();
    const auto& texResolutionIndices = texResolutionIndicesV.As<std::vector<int32_t>>();
    const auto& texPaddingPixels = texPaddingPixelsV.As<std::vector<int32_t>>();
    if (texSelected.size() != texTargetKeys.size() ||
        texSelected.size() != texOutputPaths.size() ||
        texSelected.size() != texAuthoredOutputPaths.size() ||
        texSelected.size() != texResolutionIndices.size() ||
        texSelected.size() != texPaddingPixels.size() ||
        (!texSelected.empty() && texSelected.size() != 4u)) {
        throw std::runtime_error("Transfer texture arrays have inconsistent lengths.");
    }
    auto& texArr = value["textures"].MutableArray();
    for (size_t i = 0; i < texSelected.size(); ++i) {
        Json& item = texArr[i];
        item.Set("selected", texSelected[i] != 0u);
        item.Set("targetKey", texTargetKeys[i]);
        item.Set("outputPath", texOutputPaths[i]);
        item.Set("authoredOutputPath", texAuthoredOutputPaths[i]);
        item.Set("resolutionIndex", texResolutionIndices[i]);
        item.Set("paddingPixels", texPaddingPixels[i]);
    }

    return DecodeTransferDefinition(value);
}

} // namespace clay::transfer
