#include "RetopoDefinition.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

namespace clay::retopo {
namespace {

using J = Json;
using clay::ext::Scene;
using clay::ext::VariantValue;

const std::string kPrefix = "clay:retopo:";

bool IsAsciiAlpha(char c) noexcept {
    return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z');
}

bool IsAsciiDigit(char c) noexcept {
    return c >= '0' && c <= '9';
}

bool OptionalNetworkColumn(std::string_view name) {
    return name == "editMesh" || name == "referenceMeshIds" || name == "segments:loopIds" ||
           name == "segments:cornerA" || name == "segments:cornerB" || name == "segments:divisions" ||
           name == "segments:hardEdge" ||
           name == "faces:patternIndices" || name == "faces:hasPoleTargets" || name == "faces:poleTargets" ||
           name == "cappedLoopIds" || name == "settings:resolutionMode" || name == "settings:surfaceError" ||
           name == "settings:minEdgeLength" || name == "settings:maxEdgeLength" ||
           name == "settings:solverMode" || name == "settings:adaptiveDensity" || name == "settings:guideStrength";
}

J SchemaBoolean(const char* description = nullptr) {
    Json::ObjectType obj;
    obj["type"] = Json("boolean");
    if (description && *description)
        obj["description"] = Json(description);
    return Json(std::move(obj));
}

J SchemaInteger(const char* description = nullptr,
                std::optional<int64_t> minVal = std::nullopt,
                std::optional<int64_t> maxVal = std::nullopt) {
    Json::ObjectType obj;
    obj["type"] = Json("integer");
    if (description && *description)
        obj["description"] = Json(description);
    if (minVal)
        obj["minimum"] = Json(*minVal);
    if (maxVal)
        obj["maximum"] = Json(*maxVal);
    return Json(std::move(obj));
}

J SchemaNumber(const char* description = nullptr,
               std::optional<double> minVal = std::nullopt,
               std::optional<double> maxVal = std::nullopt) {
    Json::ObjectType obj;
    obj["type"] = Json("number");
    if (description && *description)
        obj["description"] = Json(description);
    if (minVal)
        obj["minimum"] = Json(*minVal);
    if (maxVal)
        obj["maximum"] = Json(*maxVal);
    return Json(std::move(obj));
}

J SchemaString(const char* description = nullptr,
               std::optional<size_t> minLen = std::nullopt,
               std::optional<size_t> maxLen = std::nullopt) {
    Json::ObjectType obj;
    obj["type"] = Json("string");
    if (description && *description)
        obj["description"] = Json(description);
    if (minLen)
        obj["minLength"] = Json(static_cast<int64_t>(*minLen));
    if (maxLen)
        obj["maxLength"] = Json(static_cast<int64_t>(*maxLen));
    return Json(std::move(obj));
}

J SchemaPrimObjectId(const char* description = nullptr) {
    return SchemaString(description ? description : "Absolute prim object path.", 1u, 4096u);
}

J SchemaArray(J items,
              const char* description = nullptr,
              std::optional<size_t> minItems = std::nullopt,
              std::optional<size_t> maxItems = std::nullopt) {
    Json::ObjectType obj;
    obj["type"] = Json("array");
    obj["items"] = std::move(items);
    if (description && *description)
        obj["description"] = Json(description);
    if (minItems)
        obj["minItems"] = Json(static_cast<int64_t>(*minItems));
    if (maxItems)
        obj["maxItems"] = Json(static_cast<int64_t>(*maxItems));
    return Json(std::move(obj));
}

J SchemaObject(Json::ObjectType properties,
               std::vector<std::string> required,
               const char* description = nullptr,
               bool additionalProperties = false) {
    Json::ObjectType obj;
    obj["type"] = Json("object");
    if (description && *description)
        obj["description"] = Json(description);
    obj["properties"] = Json(std::move(properties));
    Json::ArrayType reqArr;
    reqArr.reserve(required.size());
    for (std::string& r : required)
        reqArr.push_back(Json(std::move(r)));
    obj["required"] = Json(std::move(reqArr));
    obj["additionalProperties"] = Json(additionalProperties);
    return Json(std::move(obj));
}

const J& Field(const J& value, const std::string& name) {
    const J* found = value.Get(name);
    if (!found)
        throw std::runtime_error("Missing Retopo field: " + name);
    return *found;
}

bool HasField(const J& document, const std::string& name) {
    return document.IsObject() && document.Has(name);
}

std::string RetopoAxisToken(int axis) {
    if (axis == 0) return "X";
    if (axis == 1) return "Y";
    if (axis == 2) return "Z";
    throw std::runtime_error("Invalid Retopo symmetry axis.");
}

int RetopoAxisFromToken(std::string_view token) {
    if (token == "X") return 0;
    if (token == "Y") return 1;
    if (token == "Z") return 2;
    throw std::runtime_error("Invalid Retopo symmetry axis token: " + std::string(token));
}

std::string RetopoDirectionToken(int direction) {
    if (direction == 0) return "PosToNeg";
    if (direction == 1) return "NegToPos";
    throw std::runtime_error("Invalid Retopo symmetry direction.");
}

int RetopoDirectionFromToken(std::string_view token) {
    if (token == "PosToNeg") return 0;
    if (token == "NegToPos") return 1;
    throw std::runtime_error("Invalid Retopo symmetry direction token: " + std::string(token));
}

std::string RetopoResolutionModeToken(int mode) {
    if (mode == 0) return "Uniform";
    if (mode == 1) return "AdaptiveError";
    throw std::runtime_error("Invalid Retopo resolution mode.");
}

int RetopoResolutionModeFromToken(std::string_view token) {
    if (token == "Uniform") return 0;
    if (token == "AdaptiveError") return 1;
    throw std::runtime_error("Invalid Retopo resolution mode token: " + std::string(token));
}

std::string RetopoSolverModeToken(int mode) {
    if (mode == 0) return "ManualPatch";
    if (mode == 1) return "FieldGuided";
    throw std::runtime_error("Invalid Retopo solver mode.");
}

int RetopoSolverModeFromToken(std::string_view token) {
    if (token == "ManualPatch") return 0;
    if (token == "FieldGuided") return 1;
    throw std::runtime_error("Invalid Retopo solver mode token: " + std::string(token));
}

void Push(J& value, const char* name, J item) {
    value[name].MutableArray().push_back(std::move(item));
}

void PushVector(J& value, const char* name, Vec3 p) {
    for (float f : {p.x, p.y, p.z})
        Push(value, name, Json(f));
}

void PushPoint(J& value, const char* group, const SurfacePoint& p) {
    const std::string g(group);
    PushVector(value, (g + ":positions").c_str(), p.world);
    PushVector(value, (g + ":normals").c_str(), p.normal);
    Push(value, (g + ":hasNormals").c_str(), Json(p.hasNormal));
    Push(value, (g + ":objects").c_str(), Json(p.objectId));
}

size_t Count(const J& v, const char* name) {
    return Field(v, name).AsArray().size();
}

const J& Item(const J& v, const std::string& name, size_t i) {
    const auto& a = Field(v, name).AsArray();
    if (i >= a.size())
        throw std::runtime_error("Retopo arrays have inconsistent lengths: " + name);
    return a[i];
}

int Int(const J& v, const std::string& n, size_t i) {
    return static_cast<int>(Item(v, n, i).AsInt());
}

void Size(const J& v, const std::string& n, size_t expected) {
    if (Field(v, n).AsArray().size() != expected)
        throw std::runtime_error("Retopo arrays have inconsistent lengths: " + n);
}

SurfacePoint Point(const J& v, const char* group, size_t i) {
    const std::string g(group);
    SurfacePoint p;
    p.world = {static_cast<float>(Item(v, g + ":positions", i * 3).AsDouble()),
               static_cast<float>(Item(v, g + ":positions", i * 3 + 1).AsDouble()),
               static_cast<float>(Item(v, g + ":positions", i * 3 + 2).AsDouble())};
    p.normal = {static_cast<float>(Item(v, g + ":normals", i * 3).AsDouble()),
                static_cast<float>(Item(v, g + ":normals", i * 3 + 1).AsDouble()),
                static_cast<float>(Item(v, g + ":normals", i * 3 + 2).AsDouble())};
    p.hasNormal = Item(v, g + ":hasNormals", i).AsBool();
    p.objectId = Item(v, g + ":objects", i).AsString();
    if (!p.objectId.empty() && !IsValidAbsoluteUsdPrimPath(p.objectId))
        throw std::runtime_error("Retopo surface references require absolute mesh paths.");
    return p;
}

void PointSizes(const J& v, const char* group, size_t count) {
    const std::string g(group);
    Size(v, g + ":positions", count * 3);
    Size(v, g + ":normals", count * 3);
    Size(v, g + ":hasNormals", count);
    Size(v, g + ":objects", count);
}

std::vector<int> Slice(const J& v, const char* name, size_t& offset, int count) {
    if (count < 0 || static_cast<size_t>(count) > Count(v, name) - std::min(offset, Count(v, name)))
        throw std::runtime_error("Invalid Retopo array count.");
    std::vector<int> result;
    result.reserve(static_cast<size_t>(count));
    for (int i = 0; i < count; ++i)
        result.push_back(Int(v, name, offset++));
    return result;
}

void Append(J& v, const char* name, const std::vector<int>& items) {
    for (int i : items)
        Push(v, name, Json(i));
}

// Validates a JSON value against a JSON schema object (subset used by RetopoDefinitionSchema).
void ValidateAgainstSchema(const J& schema, const J& value, const std::string& path) {
    const J* typeVal = schema.Get("type");
    if (!typeVal || !typeVal->IsString())
        return;
    const std::string type = typeVal->AsString();

    if (type == "boolean") {
        if (!value.IsBool())
            throw std::runtime_error("Invalid Retopo definition at " + path + ": expected boolean.");
        return;
    }
    if (type == "integer" || type == "number") {
        const double num = value.AsDouble();
        if (!value.IsNumber() || !std::isfinite(num))
            throw std::runtime_error("Invalid Retopo definition at " + path + ": expected finite number.");
        if (type == "integer" && std::floor(num) != num)
            throw std::runtime_error("Invalid Retopo definition at " + path + ": expected integer.");
        if (const J* mn = schema.Get("minimum"); mn && mn->IsNumber() && num < mn->AsDouble())
            throw std::runtime_error("Invalid Retopo definition at " + path + ": value below minimum.");
        if (const J* mx = schema.Get("maximum"); mx && mx->IsNumber() && num > mx->AsDouble())
            throw std::runtime_error("Invalid Retopo definition at " + path + ": value above maximum.");
        return;
    }
    if (type == "string") {
        if (!value.IsString())
            throw std::runtime_error("Invalid Retopo definition at " + path + ": expected string.");
        const std::string str = value.AsString();
        if (const J* mn = schema.Get("minLength"); mn && mn->IsNumber() &&
            str.size() < static_cast<size_t>(mn->AsDouble()))
            throw std::runtime_error("Invalid Retopo definition at " + path + ": string too short.");
        if (const J* mx = schema.Get("maxLength"); mx && mx->IsNumber() &&
            str.size() > static_cast<size_t>(mx->AsDouble()))
            throw std::runtime_error("Invalid Retopo definition at " + path + ": string too long.");
        return;
    }
    if (type == "array") {
        if (!value.IsArray())
            throw std::runtime_error("Invalid Retopo definition at " + path + ": expected array.");
        const auto& arr = value.AsArray();
        if (const J* mn = schema.Get("minItems"); mn && mn->IsNumber() &&
            arr.size() < static_cast<size_t>(mn->AsDouble()))
            throw std::runtime_error("Invalid Retopo definition at " + path + ": array too short.");
        if (const J* mx = schema.Get("maxItems"); mx && mx->IsNumber() &&
            arr.size() > static_cast<size_t>(mx->AsDouble()))
            throw std::runtime_error("Invalid Retopo definition at " + path + ": array too long.");
        if (const J* items = schema.Get("items")) {
            for (size_t i = 0; i < arr.size(); ++i)
                ValidateAgainstSchema(*items, arr[i], path + "[" + std::to_string(i) + "]");
        }
        return;
    }
    if (type == "object") {
        if (!value.IsObject())
            throw std::runtime_error("Invalid Retopo definition at " + path + ": expected object.");
        const J* props = schema.Get("properties");
        const J* req = schema.Get("required");
        const J* addProps = schema.Get("additionalProperties");
        const bool allowAdditional = !addProps || !addProps->IsBool() || addProps->AsBool();
        if (req && req->IsArray()) {
            for (const J& r : req->AsArray()) {
                if (r.IsString()) {
                    const std::string key = r.AsString();
                    if (!value.Has(key))
                        throw std::runtime_error("Invalid Retopo definition at " + path + "." + key + ": missing required property.");
                }
            }
        }
        for (const auto& [k, v] : value.AsObject()) {
            const J* propSchema = (props && props->IsObject()) ? props->Get(k) : nullptr;
            if (!propSchema) {
                if (!allowAdditional)
                    throw std::runtime_error("Invalid Retopo definition at " + path + "." + k + ": unexpected property.");
                continue;
            }
            ValidateAgainstSchema(*propSchema, v, path + "." + k);
        }
        return;
    }
}

bool ExactFloatEqual(float a, float b) {
    return a == b && (a != 0.0f || std::signbit(a) == std::signbit(b));
}

bool ExactVec3Equal(const Vec3& a, const Vec3& b) {
    return ExactFloatEqual(a.x, b.x) && ExactFloatEqual(a.y, b.y) && ExactFloatEqual(a.z, b.z);
}

bool ExactSurfacePointEqual(const SurfacePoint& a, const SurfacePoint& b) {
    return ExactVec3Equal(a.world, b.world) && ExactVec3Equal(a.normal, b.normal) && a.hasNormal == b.hasNormal &&
           a.objectId == b.objectId;
}

void CheckFiniteRange(float value, double lo, double hi, const char* name) {
    if (!std::isfinite(value))
        throw std::runtime_error(std::string("Non-finite Retopo numeric value: ") + name);
    if (static_cast<double>(value) < lo || static_cast<double>(value) > hi)
        throw std::runtime_error(std::string("Out-of-range Retopo numeric value: ") + name);
}

void CheckIntRange(int value, int lo, int hi, const char* name) {
    if (value < lo || value > hi)
        throw std::runtime_error(std::string("Out-of-range Retopo integer value: ") + name);
}

void CheckVec3Finite(const Vec3& v, const char* name) {
    for (float c : {v.x, v.y, v.z})
        CheckFiniteRange(c, -1e30, 1e30, name);
}

void CheckSurfacePointValid(const SurfacePoint& p, const char* group) {
    CheckVec3Finite(p.world, group);
    CheckVec3Finite(p.normal, group);
    if (!p.objectId.empty()) {
        if (p.objectId.size() > 4096 || !IsValidAbsoluteUsdPrimPath(p.objectId))
            throw std::runtime_error("Retopo surface references require absolute mesh paths.");
    }
}

void WriteAttrChecked(const Scene& scene,
                      ClayCommandContext* ctx,
                      const std::string& primPath,
                      const std::string& name,
                      const VariantValue& val,
                      const char* usdTypeName) {
    const std::string fullName = kPrefix + name;
    auto res = scene.WriteAttribute(ctx, primPath.c_str(), fullName.c_str(), val, usdTypeName);
    if (!res)
        throw std::runtime_error("Could not write Retopo field " + name + (res.Message().empty() ? "" : (": " + res.Message())));
}

VariantValue ReadAttrRequired(const Scene& scene,
                              ClayCommandContext* ctx,
                              const std::string& primPath,
                              const std::string& name,
                              ClayValueType expectedType) {
    const std::string fullName = kPrefix + name;
    auto res = scene.ReadAttribute(ctx, primPath.c_str(), fullName.c_str());
    if (!res || res->Type() != expectedType)
        throw std::runtime_error("Missing or mistyped Retopo field: " + name);
    return std::move(*res);
}

bool TryReadAttrOptional(const Scene& scene,
                         ClayCommandContext* ctx,
                         const std::string& primPath,
                         const std::string& name,
                         ClayValueType expectedType,
                         VariantValue& out) {
    const std::string fullName = kPrefix + name;
    auto res = scene.ReadAttribute(ctx, primPath.c_str(), fullName.c_str());
    if (!res)
        return false;
    if (res->Type() != expectedType)
        throw std::runtime_error("Mistyped Retopo field: " + name);
    out = std::move(*res);
    return true;
}

void WriteObjectReferences(const Scene& scene,
                           ClayCommandContext* ctx,
                           const std::string& primPath,
                           const std::string& name,
                           const std::vector<std::string>& objectIds) {
    std::vector<std::string> targets;
    std::vector<int32_t> indices;
    indices.reserve(objectIds.size());
    std::unordered_map<std::string, int32_t> indexByPath;
    for (const std::string& id : objectIds) {
        if (id.empty()) {
            indices.push_back(-1);
            continue;
        }
        auto [it, inserted] = indexByPath.emplace(id, static_cast<int32_t>(targets.size()));
        if (inserted)
            targets.push_back(id);
        indices.push_back(it->second);
    }
    const std::string relName = kPrefix + name;
    if (auto res = scene.SetRelationshipTargets(ctx, primPath.c_str(), relName.c_str(), targets); !res)
        throw std::runtime_error("Could not write Retopo surface references: " + res.Message());
    WriteAttrChecked(scene, ctx, primPath, name + ":indices", VariantValue::Int32Array(std::move(indices)), "int[]");
}

std::vector<std::string> ReadObjectReferences(const Scene& scene,
                                              ClayCommandContext* ctx,
                                              const std::string& primPath,
                                              const std::string& name) {
    std::vector<std::string> targets;
    const std::string relName = kPrefix + name;
    if (auto res = scene.ReadRelationshipTargets(ctx, primPath.c_str(), relName.c_str()))
        targets = std::move(*res);

    const VariantValue indicesVal = ReadAttrRequired(scene, ctx, primPath, name + ":indices", CLAY_VAL_INT32_ARRAY);
    const auto& indices = indicesVal.As<std::vector<int32_t>>();
    std::vector<std::string> result;
    result.reserve(indices.size());
    for (int32_t index : indices) {
        if (index < -1 || (index >= 0 && static_cast<size_t>(index) >= targets.size()))
            throw std::runtime_error("Invalid Retopo surface reference index.");
        result.push_back(index < 0 ? std::string{} : targets[static_cast<size_t>(index)]);
    }
    return result;
}

RetopoDefinition DecodeDefinitionColumns(const J& v) {
    RetopoDefinition d;
    if (HasField(v, "editMesh"))
        d.editMesh = Field(v, "editMesh").AsBool();
    if (HasField(v, "referenceMeshIds")) {
        for (const auto& id : Field(v, "referenceMeshIds").AsArray())
            d.referenceMeshIds.push_back(id.AsString());
    }
    for (const auto& id : d.referenceMeshIds) {
        if (!IsValidAbsoluteUsdPrimPath(id))
            throw std::runtime_error("Retopo references require absolute mesh paths.");
    }
    d.outputMeshId = Field(v, "outputMeshId").AsString();
    if (!d.outputMeshId.empty() && !IsValidAbsoluteUsdPrimPath(d.outputMeshId))
        throw std::runtime_error("Retopo output requires an absolute mesh path.");

    d.settings.sampleSpacing = static_cast<float>(Field(v, "settings:sampleSpacing").AsDouble());
    d.settings.snapPixels = static_cast<float>(Field(v, "settings:snapPixels").AsDouble());
    d.settings.nudgeFalloffDistance = static_cast<float>(Field(v, "settings:nudgeFalloffDistance").AsDouble());
    d.settings.drawFilterPixels = static_cast<float>(Field(v, "settings:drawFilterPixels").AsDouble());
    d.settings.simplifyToleranceScale = static_cast<float>(Field(v, "settings:simplifyToleranceScale").AsDouble());
    d.settings.strokeSmoothStrength = static_cast<float>(Field(v, "settings:strokeSmoothStrength").AsDouble());
    d.settings.cornerAngleDegrees = static_cast<float>(Field(v, "settings:cornerAngleDegrees").AsDouble());
    d.settings.maxSegmentCurvatureDegrees = static_cast<float>(Field(v, "settings:maxSegmentCurvatureDegrees").AsDouble());
    d.settings.depthBiasMultiplier = static_cast<float>(Field(v, "settings:depthBiasMultiplier").AsDouble());
    d.settings.strokeSmoothIterations = static_cast<int>(Field(v, "settings:strokeSmoothIterations").AsInt());
    d.settings.autoSpacing = Field(v, "settings:autoSpacing").AsBool();
    if (HasField(v, "settings:resolutionMode")) {
        d.settings.resolutionMode =
            static_cast<RetopoResolutionMode>(static_cast<int>(Field(v, "settings:resolutionMode").AsInt()));
    }
    if (HasField(v, "settings:surfaceError"))
        d.settings.surfaceError = static_cast<float>(Field(v, "settings:surfaceError").AsDouble());
    if (HasField(v, "settings:minEdgeLength"))
        d.settings.minEdgeLength = static_cast<float>(Field(v, "settings:minEdgeLength").AsDouble());
    if (HasField(v, "settings:maxEdgeLength"))
        d.settings.maxEdgeLength = static_cast<float>(Field(v, "settings:maxEdgeLength").AsDouble());
    if (HasField(v, "settings:solverMode")) {
        d.settings.solverMode =
            static_cast<RetopoSolverMode>(static_cast<int>(Field(v, "settings:solverMode").AsInt()));
    }
    if (HasField(v, "settings:adaptiveDensity"))
        d.settings.adaptiveDensity = static_cast<float>(Field(v, "settings:adaptiveDensity").AsDouble());
    if (HasField(v, "settings:guideStrength"))
        d.settings.guideStrength = static_cast<float>(Field(v, "settings:guideStrength").AsDouble());

    d.meshSettings.resolutionMode = d.settings.resolutionMode;
    d.meshSettings.surfaceError = d.settings.surfaceError;
    d.meshSettings.minEdgeLength = d.settings.minEdgeLength;
    d.meshSettings.maxEdgeLength = d.settings.maxEdgeLength;
    d.meshSettings.solverMode = d.settings.solverMode;
    d.meshSettings.adaptiveDensity = d.settings.adaptiveDensity;
    d.meshSettings.guideStrength = d.settings.guideStrength;
    d.meshSettings.relaxIterations = static_cast<int>(Field(v, "mesh:relaxIterations").AsInt());
    d.meshSettings.relaxStrength = static_cast<float>(Field(v, "mesh:relaxStrength").AsDouble());

    d.guides.nextAnchorId = static_cast<int>(Field(v, "nextAnchorId").AsInt());
    d.guides.nextSegmentId = static_cast<int>(Field(v, "nextSegmentId").AsInt());
    d.guides.nextFaceId = static_cast<int>(Field(v, "nextFaceId").AsInt());
    d.symmetry.enabled = Field(v, "symmetry:enabled").AsBool();
    d.symmetry.axis = static_cast<RetopoSymmetryAxis>(static_cast<int>(Field(v, "symmetry:axis").AsInt()));
    d.symmetry.direction =
        static_cast<RetopoSymmetryDirection>(static_cast<int>(Field(v, "symmetry:direction").AsInt()));

    std::set<int> anchors, segments, faces;
    const size_t na = Count(v, "anchors:ids"), ns = Count(v, "segments:ids"), nf = Count(v, "faces:ids");
    PointSizes(v, "anchors", na);
    for (const char* n : {"anchors:corners", "anchors:intersections", "anchors:snapped", "anchors:boundary"})
        Size(v, n, na);
    for (size_t i = 0; i < na; ++i) {
        Anchor a;
        a.id = Int(v, "anchors:ids", i);
        a.point = Point(v, "anchors", i);
        if (a.id <= 0 || a.id >= d.guides.nextAnchorId || !anchors.insert(a.id).second)
            throw std::runtime_error("Duplicate or invalid Retopo anchor ID.");
        a.corner = Item(v, "anchors:corners", i).AsBool();
        a.intersection = Item(v, "anchors:intersections", i).AsBool();
        a.snapped = Item(v, "anchors:snapped", i).AsBool();
        a.boundary = Item(v, "anchors:boundary", i).AsBool();
        d.guides.anchors.push_back(a);
    }

    for (const char* n : {"segments:anchorA", "segments:anchorB", "segments:closed", "segments:boundary",
                          "segments:patchGraph", "segments:controlCounts"})
        Size(v, n, ns);
    for (const char* name : {"segments:loopIds", "segments:cornerA", "segments:cornerB", "segments:divisions",
                             "segments:hardEdge"})
        if (HasField(v, name))
            Size(v, name, ns);

    size_t control = 0;
    PointSizes(v, "controls", Count(v, "controls:objects"));
    for (size_t i = 0; i < ns; ++i) {
        Segment s;
        s.id = Int(v, "segments:ids", i);
        s.anchorA = Int(v, "segments:anchorA", i);
        s.anchorB = Int(v, "segments:anchorB", i);
        if (s.id <= 0 || s.id >= d.guides.nextSegmentId || !segments.insert(s.id).second ||
            !anchors.contains(s.anchorA) || !anchors.contains(s.anchorB))
            throw std::runtime_error("Invalid Retopo segment connectivity.");
        s.closed = Item(v, "segments:closed", i).AsBool();
        s.boundary = Item(v, "segments:boundary", i).AsBool();
        s.patchGraph = Item(v, "segments:patchGraph", i).AsBool();
        if (HasField(v, "segments:loopIds")) s.loopId = Int(v, "segments:loopIds", i);
        if (HasField(v, "segments:cornerA")) s.cornerA = Int(v, "segments:cornerA", i);
        if (HasField(v, "segments:cornerB")) s.cornerB = Int(v, "segments:cornerB", i);
        if (HasField(v, "segments:divisions")) s.divisions = Int(v, "segments:divisions", i);
        if (HasField(v, "segments:hardEdge")) s.hardEdge = Item(v, "segments:hardEdge", i).AsBool();
        if (s.boundary && s.divisions != 0)
            throw std::runtime_error("Existing Retopo mesh boundary divisions are immutable.");
        if (s.closed && s.divisions > 0 && s.divisions < 4)
            throw std::runtime_error("Closed Retopo guides need at least four divisions.");
        const int count = Int(v, "segments:controlCounts", i);
        if (count < 2 ||
            static_cast<size_t>(count) > Count(v, "controls:objects") - std::min(control, Count(v, "controls:objects")))
            throw std::runtime_error("Invalid Retopo control count.");
        for (int j = 0; j < count; ++j)
            s.controls.push_back(Point(v, "controls", control++));
        d.guides.segments.push_back(std::move(s));
    }
    Size(v, "controls:objects", control);

    for (const char* n : {"faces:counts", "faces:cornerCounts", "faces:suppressed"})
        Size(v, n, nf);
    if (HasField(v, "faces:patternIndices")) Size(v, "faces:patternIndices", nf);
    if (HasField(v, "faces:hasPoleTargets")) Size(v, "faces:hasPoleTargets", nf);
    if (HasField(v, "faces:poleTargets")) Size(v, "faces:poleTargets", nf * 3u);

    size_t fa = 0, fs = 0, fc = 0;
    std::unordered_map<int, const Segment*> segmentById;
    segmentById.reserve(d.guides.segments.size());
    for (const Segment& segment : d.guides.segments)
        segmentById.emplace(segment.id, &segment);

    for (size_t i = 0; i < nf; ++i) {
        PatchFace f;
        f.id = Int(v, "faces:ids", i);
        const int count = Int(v, "faces:counts", i);
        if (count < 1 || f.id <= 0 || f.id >= d.guides.nextFaceId || !faces.insert(f.id).second)
            throw std::runtime_error("Invalid Retopo face ID or count.");
        f.anchors = Slice(v, "faces:anchors", fa, count);
        f.segments = Slice(v, "faces:segments", fs, count);
        for (int id : f.anchors) {
            if (!anchors.contains(id))
                throw std::runtime_error("Invalid Retopo face anchor.");
        }
        for (size_t j = 0; j < f.segments.size(); ++j) {
            const auto foundIt = segmentById.find(f.segments[j]);
            const Segment* found = foundIt != segmentById.end() ? foundIt->second : nullptr;
            const int a = f.anchors[j], b = f.anchors[(j + 1) % f.anchors.size()];
            if (!found ||
                !((found->anchorA == a && found->anchorB == b) || (found->anchorA == b && found->anchorB == a)))
                throw std::runtime_error("Invalid Retopo face connectivity.");
            if (count == 1 && (!found->closed || found->controls.size() < 3))
                throw std::runtime_error("A single-segment Retopo patch must be a closed stroke.");
        }
        if (count == 2 && (f.anchors[0] == f.anchors[1] || f.segments[0] == f.segments[1]))
            throw std::runtime_error("A Retopo lens must use two distinct anchors and segments.");
        const auto corners = Slice(v, "faces:corners", fc, Int(v, "faces:cornerCounts", i));
        for (int index : corners) {
            if (index >= count || (!f.cornerIndices.empty() && static_cast<size_t>(index) <= f.cornerIndices.back()))
                throw std::runtime_error("Invalid Retopo patch corner order.");
            f.cornerIndices.push_back(static_cast<size_t>(index));
        }
        f.suppressed = Item(v, "faces:suppressed", i).AsBool();
        if (HasField(v, "faces:patternIndices")) f.patternIndex = Int(v, "faces:patternIndices", i);
        if (HasField(v, "faces:hasPoleTargets")) f.hasPoleTarget = Item(v, "faces:hasPoleTargets", i).AsBool();
        if (HasField(v, "faces:poleTargets")) {
            f.poleTargetWorld = {static_cast<float>(Item(v, "faces:poleTargets", i * 3u).AsDouble()),
                                 static_cast<float>(Item(v, "faces:poleTargets", i * 3u + 1u).AsDouble()),
                                 static_cast<float>(Item(v, "faces:poleTargets", i * 3u + 2u).AsDouble())};
        }
        d.guides.faces.push_back(std::move(f));
    }
    Size(v, "faces:anchors", fa);
    Size(v, "faces:segments", fs);
    Size(v, "faces:corners", fc);

    Size(v, "orders:counts", Count(v, "orders:anchors"));
    size_t order = 0;
    for (size_t i = 0; i < Count(v, "orders:anchors"); ++i) {
        AnchorSegmentOrder o;
        o.anchorId = Int(v, "orders:anchors", i);
        o.segmentIds = Slice(v, "orders:segments", order, Int(v, "orders:counts", i));
        if (!anchors.contains(o.anchorId))
            throw std::runtime_error("Invalid Retopo order anchor.");
        for (int id : o.segmentIds) {
            if (!segments.contains(id))
                throw std::runtime_error("Invalid Retopo order segment.");
        }
        d.guides.anchorSegmentOrders.push_back(std::move(o));
    }
    Size(v, "orders:segments", order);

    size_t suppressed = 0;
    for (size_t i = 0; i < Count(v, "suppressed:counts"); ++i) {
        auto cycle = Slice(v, "suppressed:anchors", suppressed, Int(v, "suppressed:counts", i));
        if (cycle.empty())
            throw std::runtime_error("Invalid Retopo suppressed cycle.");
        for (int id : cycle) {
            if (id <= 0 || id >= d.guides.nextAnchorId)
                throw std::runtime_error("Invalid Retopo suppressed anchor.");
        }
        d.guides.suppressedPatchAnchorCycles.push_back(std::move(cycle));
    }
    Size(v, "suppressed:anchors", suppressed);

    if (HasField(v, "cappedLoopIds")) {
        for (size_t i = 0; i < Count(v, "cappedLoopIds"); ++i) {
            const int loopId = Int(v, "cappedLoopIds", i);
            if (loopId <= 0)
                throw std::runtime_error("Invalid Retopo capped loop ID.");
            d.guides.cappedLoopIds.push_back(loopId);
        }
    }

    d.meshSettings.edgeLength = d.settings.sampleSpacing;
    return d;
}

} // namespace

bool IsValidAbsoluteUsdPrimPath(std::string_view path) noexcept {
    if (path.size() < 2u || path.front() != '/' || path.back() == '/')
        return false;
    size_t pos = 1u;
    while (pos < path.size()) {
        size_t slash = path.find('/', pos);
        if (slash == std::string_view::npos)
            slash = path.size();
        const std::string_view seg = path.substr(pos, slash - pos);
        if (seg.empty())
            return false;
        if (!IsAsciiAlpha(seg.front()) && seg.front() != '_')
            return false;
        for (char c : seg) {
            if (!IsAsciiAlpha(c) && !IsAsciiDigit(c) && c != '_')
                return false;
        }
        pos = slash + 1u;
    }
    return true;
}

std::string UsdParentPath(std::string_view path) {
    if (path.size() <= 1u || path.front() != '/')
        return "/";
    const size_t slash = path.find_last_of('/');
    if (slash == 0u || slash == std::string_view::npos)
        return "/";
    return std::string(path.substr(0u, slash));
}

std::string UsdPrimName(std::string_view path) {
    const size_t slash = path.find_last_of('/');
    if (slash == std::string_view::npos)
        return std::string(path);
    return std::string(path.substr(slash + 1u));
}

Json RetopoDefinitionSchema() {
    Json::ObjectType fields;
    fields["editMesh"] = SchemaBoolean("Existing mesh boundaries are immutable attachment guides.");
    fields["referenceMeshIds"] = SchemaArray(SchemaPrimObjectId("Projection reference mesh."), nullptr, 0u, 4096u);
    fields["outputMeshId"] = SchemaString(nullptr, 0u, 4096u);
    fields["version"] = SchemaInteger(nullptr, 1, 1);
    fields["settings:sampleSpacing"] = SchemaNumber(nullptr, 1e-5, 1e8);
    fields["settings:snapPixels"] = SchemaNumber(nullptr, 1.0, 1000.0);
    fields["settings:nudgeFalloffDistance"] = SchemaNumber(nullptr, 0.0, 1e8);
    fields["settings:drawFilterPixels"] = SchemaNumber(nullptr, 0.0, 1000.0);
    fields["settings:simplifyToleranceScale"] = SchemaNumber(nullptr, 0.0, 100.0);
    fields["settings:strokeSmoothStrength"] = SchemaNumber(nullptr, 0.0, 1.0);
    fields["settings:cornerAngleDegrees"] = SchemaNumber(nullptr, 0.0, 180.0);
    fields["settings:maxSegmentCurvatureDegrees"] = SchemaNumber(nullptr, 0.0, 360.0);
    fields["settings:depthBiasMultiplier"] = SchemaNumber(nullptr, 0.0, 100.0);
    fields["settings:strokeSmoothIterations"] = SchemaInteger(nullptr, 0, 100);
    fields["settings:autoSpacing"] = SchemaBoolean();
    fields["settings:resolutionMode"] = SchemaInteger(nullptr, 0, 1);
    fields["settings:surfaceError"] = SchemaNumber(nullptr, 1e-6, 1e8);
    fields["settings:minEdgeLength"] = SchemaNumber(nullptr, 0.0, 1e8);
    fields["settings:maxEdgeLength"] = SchemaNumber(nullptr, 0.0, 1e8);
    fields["settings:solverMode"] = SchemaInteger(nullptr, 0, 1);
    fields["settings:adaptiveDensity"] = SchemaNumber(nullptr, 0.0, 1.0);
    fields["settings:guideStrength"] = SchemaNumber(nullptr, 0.0, 1.0);
    fields["mesh:relaxIterations"] = SchemaInteger(nullptr, 0, 100);
    fields["mesh:relaxStrength"] = SchemaNumber(nullptr, 0.0, 1.0);
    fields["nextAnchorId"] = SchemaInteger(nullptr, 1, 2147483646);
    fields["nextSegmentId"] = SchemaInteger(nullptr, 1, 2147483646);
    fields["nextFaceId"] = SchemaInteger(nullptr, 1, 2147483646);
    fields["symmetry:axis"] = SchemaInteger(nullptr, 0, 2);
    fields["symmetry:direction"] = SchemaInteger(nullptr, 0, 1);
    fields["symmetry:enabled"] = SchemaBoolean();
    fields["anchors:ids"] = SchemaArray(SchemaInteger(nullptr, 0, 2147483646), nullptr, 0u, 1048576u);
    fields["anchors:positions"] = SchemaArray(SchemaNumber(nullptr, -1e30, 1e30), nullptr, 0u, 1048576u);
    fields["anchors:normals"] = SchemaArray(SchemaNumber(nullptr, -1e30, 1e30), nullptr, 0u, 1048576u);
    fields["anchors:hasNormals"] = SchemaArray(SchemaBoolean(), nullptr, 0u, 1048576u);
    fields["anchors:objects"] = SchemaArray(SchemaString(nullptr, 0u, 4096u), nullptr, 0u, 1048576u);
    fields["anchors:corners"] = SchemaArray(SchemaBoolean(), nullptr, 0u, 1048576u);
    fields["anchors:intersections"] = SchemaArray(SchemaBoolean(), nullptr, 0u, 1048576u);
    fields["anchors:snapped"] = SchemaArray(SchemaBoolean(), nullptr, 0u, 1048576u);
    fields["anchors:boundary"] = SchemaArray(SchemaBoolean(), nullptr, 0u, 1048576u);
    fields["segments:ids"] = SchemaArray(SchemaInteger(nullptr, 0, 2147483646), nullptr, 0u, 1048576u);
    fields["segments:anchorA"] = SchemaArray(SchemaInteger(nullptr, 0, 2147483646), nullptr, 0u, 1048576u);
    fields["segments:anchorB"] = SchemaArray(SchemaInteger(nullptr, 0, 2147483646), nullptr, 0u, 1048576u);
    fields["segments:closed"] = SchemaArray(SchemaBoolean(), nullptr, 0u, 1048576u);
    fields["segments:boundary"] = SchemaArray(SchemaBoolean(), nullptr, 0u, 1048576u);
    fields["segments:patchGraph"] = SchemaArray(SchemaBoolean(), nullptr, 0u, 1048576u);
    fields["segments:loopIds"] = SchemaArray(
        SchemaInteger(nullptr, 0, 2147483646),
        "Closed-stroke identity retained by every split arc; zero means no closed-stroke provenance.", 0u, 1048576u);
    for (const char* name : {"segments:cornerA", "segments:cornerB"}) {
        fields[name] = SchemaArray(
            SchemaInteger(nullptr, -1, 1),
            "Incoming directed corner at the endpoint: -1 automatic, 0 smooth, 1 corner.", 0u, 1048576u);
    }
    fields["segments:divisions"] = SchemaArray(
        SchemaInteger(nullptr, 0, 4096),
        "Output edges per authored guide; zero uses global spacing. Existing mesh boundaries remain fixed.", 0u, 1048576u);
    fields["segments:hardEdge"] = SchemaArray(
        SchemaBoolean(),
        "When true in Field Guided mode, this guide becomes a hard mesh edge constraint; when false, a soft flow guide.",
        0u, 1048576u);
    fields["segments:controlCounts"] = SchemaArray(SchemaInteger(nullptr, 0, 2147483646), nullptr, 0u, 1048576u);
    fields["controls:positions"] = SchemaArray(SchemaNumber(nullptr, -1e30, 1e30), nullptr, 0u, 1048576u);
    fields["controls:normals"] = SchemaArray(SchemaNumber(nullptr, -1e30, 1e30), nullptr, 0u, 1048576u);
    fields["controls:hasNormals"] = SchemaArray(SchemaBoolean(), nullptr, 0u, 1048576u);
    fields["controls:objects"] = SchemaArray(SchemaString(nullptr, 0u, 4096u), nullptr, 0u, 1048576u);
    fields["faces:ids"] = SchemaArray(SchemaInteger(nullptr, 0, 2147483646), nullptr, 0u, 1048576u);
    fields["faces:counts"] = SchemaArray(SchemaInteger(nullptr, 0, 2147483646), nullptr, 0u, 1048576u);
    fields["faces:anchors"] = SchemaArray(SchemaInteger(nullptr, 0, 2147483646), nullptr, 0u, 1048576u);
    fields["faces:segments"] = SchemaArray(SchemaInteger(nullptr, 0, 2147483646), nullptr, 0u, 1048576u);
    fields["faces:cornerCounts"] = SchemaArray(SchemaInteger(nullptr, 0, 2147483646), nullptr, 0u, 1048576u);
    fields["faces:corners"] = SchemaArray(SchemaInteger(nullptr, 0, 2147483646), nullptr, 0u, 1048576u);
    fields["faces:suppressed"] = SchemaArray(SchemaBoolean(), nullptr, 0u, 1048576u);
    fields["faces:patternIndices"] = SchemaArray(SchemaInteger(nullptr, 0, 1024), nullptr, 0u, 1048576u);
    fields["faces:hasPoleTargets"] = SchemaArray(SchemaBoolean(), nullptr, 0u, 1048576u);
    fields["faces:poleTargets"] = SchemaArray(SchemaNumber(nullptr, -1e30, 1e30), nullptr, 0u, 1048576u);
    fields["orders:anchors"] = SchemaArray(SchemaInteger(nullptr, 0, 2147483646), nullptr, 0u, 1048576u);
    fields["orders:counts"] = SchemaArray(SchemaInteger(nullptr, 0, 2147483646), nullptr, 0u, 1048576u);
    fields["orders:segments"] = SchemaArray(SchemaInteger(nullptr, 0, 2147483646), nullptr, 0u, 1048576u);
    fields["suppressed:counts"] = SchemaArray(SchemaInteger(nullptr, 0, 2147483646), nullptr, 0u, 1048576u);
    fields["suppressed:anchors"] = SchemaArray(SchemaInteger(nullptr, 0, 2147483646), nullptr, 0u, 1048576u);
    fields["cappedLoopIds"] = SchemaArray(SchemaInteger(nullptr, 1, 2147483646), nullptr, 0u, 1048576u);

    std::vector<std::string> required;
    for (const auto& [name, schema] : fields) {
        (void)schema;
        if (!OptionalNetworkColumn(name))
            required.push_back(name);
    }
    return SchemaObject(std::move(fields), std::move(required),
                        "Complete world-space Retopo guide authoring columns; counts partition flat arrays.",
                        false);
}

Json RetopoDefinitionValue(const RetopoDefinition& d) {
    J v = J::Object({{"outputMeshId", Json(d.outputMeshId)}, {"version", Json(1)}});
    v["editMesh"] = Json(d.editMesh);
    v["referenceMeshIds"] = J::Array({});
    for (const auto& id : d.referenceMeshIds)
        v["referenceMeshIds"].MutableArray().push_back(Json(id));
    v["settings:sampleSpacing"] = Json(d.settings.sampleSpacing);
    v["settings:snapPixels"] = Json(d.settings.snapPixels);
    v["settings:nudgeFalloffDistance"] = Json(d.settings.nudgeFalloffDistance);
    v["settings:drawFilterPixels"] = Json(d.settings.drawFilterPixels);
    v["settings:simplifyToleranceScale"] = Json(d.settings.simplifyToleranceScale);
    v["settings:strokeSmoothStrength"] = Json(d.settings.strokeSmoothStrength);
    v["settings:cornerAngleDegrees"] = Json(d.settings.cornerAngleDegrees);
    v["settings:maxSegmentCurvatureDegrees"] = Json(d.settings.maxSegmentCurvatureDegrees);
    v["settings:depthBiasMultiplier"] = Json(d.settings.depthBiasMultiplier);
    v["settings:strokeSmoothIterations"] = Json(d.settings.strokeSmoothIterations);
    v["settings:autoSpacing"] = Json(d.settings.autoSpacing);
    v["settings:resolutionMode"] = Json(static_cast<int>(d.settings.resolutionMode));
    v["settings:surfaceError"] = Json(d.settings.surfaceError);
    v["settings:minEdgeLength"] = Json(d.settings.minEdgeLength);
    v["settings:maxEdgeLength"] = Json(d.settings.maxEdgeLength);
    v["settings:solverMode"] = Json(static_cast<int>(d.settings.solverMode));
    v["settings:adaptiveDensity"] = Json(d.settings.adaptiveDensity);
    v["settings:guideStrength"] = Json(d.settings.guideStrength);
    v["mesh:relaxIterations"] = Json(d.meshSettings.relaxIterations);
    v["mesh:relaxStrength"] = Json(d.meshSettings.relaxStrength);
    v["nextAnchorId"] = Json(d.guides.nextAnchorId);
    v["nextSegmentId"] = Json(d.guides.nextSegmentId);
    v["nextFaceId"] = Json(d.guides.nextFaceId);
    v["symmetry:enabled"] = Json(d.symmetry.enabled);
    v["symmetry:axis"] = Json(static_cast<int>(d.symmetry.axis));
    v["symmetry:direction"] = Json(static_cast<int>(d.symmetry.direction));
    v["anchors:ids"] = J::Array({});
    v["anchors:positions"] = J::Array({});
    v["anchors:normals"] = J::Array({});
    v["anchors:hasNormals"] = J::Array({});
    v["anchors:objects"] = J::Array({});
    v["anchors:corners"] = J::Array({});
    v["anchors:intersections"] = J::Array({});
    v["anchors:snapped"] = J::Array({});
    v["anchors:boundary"] = J::Array({});
    v["segments:ids"] = J::Array({});
    v["segments:anchorA"] = J::Array({});
    v["segments:anchorB"] = J::Array({});
    v["segments:closed"] = J::Array({});
    v["segments:boundary"] = J::Array({});
    v["segments:patchGraph"] = J::Array({});
    for (const char* name : {"segments:loopIds", "segments:cornerA", "segments:cornerB", "segments:divisions",
                             "segments:hardEdge"})
        v[name] = J::Array({});
    v["segments:controlCounts"] = J::Array({});
    v["controls:positions"] = J::Array({});
    v["controls:normals"] = J::Array({});
    v["controls:hasNormals"] = J::Array({});
    v["controls:objects"] = J::Array({});
    v["faces:ids"] = J::Array({});
    v["faces:counts"] = J::Array({});
    v["faces:anchors"] = J::Array({});
    v["faces:segments"] = J::Array({});
    v["faces:cornerCounts"] = J::Array({});
    v["faces:corners"] = J::Array({});
    v["faces:suppressed"] = J::Array({});
    v["faces:patternIndices"] = J::Array({});
    v["faces:hasPoleTargets"] = J::Array({});
    v["faces:poleTargets"] = J::Array({});
    v["orders:anchors"] = J::Array({});
    v["orders:counts"] = J::Array({});
    v["orders:segments"] = J::Array({});
    v["suppressed:counts"] = J::Array({});
    v["suppressed:anchors"] = J::Array({});
    v["cappedLoopIds"] = J::Array({});

    size_t controls = 0;
    for (const auto& segment : d.guides.segments)
        controls += segment.controls.size();
    for (auto& [name, field] : v.MutableObject()) {
        if (field.IsArray()) {
            size_t count = name.starts_with("anchors:") ? d.guides.anchors.size()
                         : name.starts_with("segments:") ? d.guides.segments.size()
                         : name.starts_with("controls:") ? controls
                                                         : 0u;
            if (name.ends_with(":positions") || name.ends_with(":normals"))
                count *= 3u;
            field.MutableArray().reserve(count);
        }
    }

    for (const Anchor& a : d.guides.anchors) {
        Push(v, "anchors:ids", Json(a.id));
        PushPoint(v, "anchors", a.point);
        Push(v, "anchors:corners", Json(a.corner));
        Push(v, "anchors:intersections", Json(a.intersection));
        Push(v, "anchors:snapped", Json(a.snapped));
        Push(v, "anchors:boundary", Json(a.boundary));
    }
    for (const Segment& s : d.guides.segments) {
        Push(v, "segments:ids", Json(s.id));
        Push(v, "segments:anchorA", Json(s.anchorA));
        Push(v, "segments:anchorB", Json(s.anchorB));
        Push(v, "segments:closed", Json(s.closed));
        Push(v, "segments:boundary", Json(s.boundary));
        Push(v, "segments:patchGraph", Json(s.patchGraph));
        Push(v, "segments:loopIds", Json(s.loopId));
        Push(v, "segments:divisions", Json(s.divisions));
        Push(v, "segments:hardEdge", Json(s.hardEdge));
        Push(v, "segments:cornerA", Json(s.cornerA));
        Push(v, "segments:cornerB", Json(s.cornerB));
        Push(v, "segments:controlCounts", Json(static_cast<int64_t>(s.controls.size())));
        for (const auto& p : s.controls)
            PushPoint(v, "controls", p);
    }
    for (const PatchFace& f : d.guides.faces) {
        Push(v, "faces:ids", Json(f.id));
        Push(v, "faces:counts", Json(static_cast<int64_t>(f.anchors.size())));
        Append(v, "faces:anchors", f.anchors);
        Append(v, "faces:segments", f.segments);
        Push(v, "faces:cornerCounts", Json(static_cast<int64_t>(f.cornerIndices.size())));
        for (size_t i : f.cornerIndices)
            Push(v, "faces:corners", Json(static_cast<int64_t>(i)));
        Push(v, "faces:suppressed", Json(f.suppressed));
        Push(v, "faces:patternIndices", Json(f.patternIndex));
        Push(v, "faces:hasPoleTargets", Json(f.hasPoleTarget));
        PushVector(v, "faces:poleTargets", f.poleTargetWorld);
    }
    for (const auto& o : d.guides.anchorSegmentOrders) {
        Push(v, "orders:anchors", Json(o.anchorId));
        Push(v, "orders:counts", Json(static_cast<int64_t>(o.segmentIds.size())));
        Append(v, "orders:segments", o.segmentIds);
    }
    for (const auto& c : d.guides.suppressedPatchAnchorCycles) {
        Push(v, "suppressed:counts", Json(static_cast<int64_t>(c.size())));
        Append(v, "suppressed:anchors", c);
    }
    Append(v, "cappedLoopIds", d.guides.cappedLoopIds);
    return v;
}

RetopoDefinition DecodeRetopoDefinition(const Json& value) {
    if (!value.IsObject())
        throw std::runtime_error("Invalid Retopo definition at $: expected object.");
    for (const auto& [name, field] : value.AsObject()) {
        auto finite = [&](const J& item) {
            if (item.IsNumber() && !std::isfinite(item.AsDouble()))
                throw std::runtime_error("Non-finite Retopo numeric value: " + name);
        };
        finite(field);
        if (field.IsArray()) {
            for (const auto& item : field.AsArray())
                finite(item);
        }
    }
    ValidateAgainstSchema(RetopoDefinitionSchema(), value, "$");
    return DecodeDefinitionColumns(value);
}

void ValidateRetopoDefinition(const RetopoDefinition& d) {
    if (d.referenceMeshIds.size() > 4096)
        throw std::runtime_error("Too many Retopo reference meshes.");
    for (const auto& id : d.referenceMeshIds) {
        if (id.empty() || id.size() > 4096 || !IsValidAbsoluteUsdPrimPath(id))
            throw std::runtime_error("Retopo references require absolute mesh paths.");
    }
    if (!d.outputMeshId.empty() &&
        (d.outputMeshId.size() > 4096 || !IsValidAbsoluteUsdPrimPath(d.outputMeshId)))
        throw std::runtime_error("Retopo output requires an absolute mesh path.");

    CheckFiniteRange(d.settings.sampleSpacing, 1e-5, 1e8, "settings:sampleSpacing");
    CheckFiniteRange(d.settings.snapPixels, 1.0, 1000.0, "settings:snapPixels");
    CheckFiniteRange(d.settings.nudgeFalloffDistance, 0.0, 1e8, "settings:nudgeFalloffDistance");
    CheckFiniteRange(d.settings.drawFilterPixels, 0.0, 1000.0, "settings:drawFilterPixels");
    CheckFiniteRange(d.settings.simplifyToleranceScale, 0.0, 100.0, "settings:simplifyToleranceScale");
    CheckFiniteRange(d.settings.strokeSmoothStrength, 0.0, 1.0, "settings:strokeSmoothStrength");
    CheckFiniteRange(d.settings.cornerAngleDegrees, 0.0, 180.0, "settings:cornerAngleDegrees");
    CheckFiniteRange(d.settings.maxSegmentCurvatureDegrees, 0.0, 360.0, "settings:maxSegmentCurvatureDegrees");
    CheckFiniteRange(d.settings.depthBiasMultiplier, 0.0, 100.0, "settings:depthBiasMultiplier");
    CheckIntRange(d.settings.strokeSmoothIterations, 0, 100, "settings:strokeSmoothIterations");
    CheckIntRange(static_cast<int>(d.settings.resolutionMode), 0, 1, "settings:resolutionMode");
    CheckFiniteRange(d.settings.surfaceError, 1e-6, 1e8, "settings:surfaceError");
    CheckFiniteRange(d.settings.minEdgeLength, 0.0, 1e8, "settings:minEdgeLength");
    CheckFiniteRange(d.settings.maxEdgeLength, 0.0, 1e8, "settings:maxEdgeLength");
    CheckIntRange(static_cast<int>(d.settings.solverMode), 0, 1, "settings:solverMode");
    CheckFiniteRange(d.settings.adaptiveDensity, 0.0, 1.0, "settings:adaptiveDensity");
    CheckFiniteRange(d.settings.guideStrength, 0.0, 1.0, "settings:guideStrength");
    CheckIntRange(d.meshSettings.relaxIterations, 0, 100, "mesh:relaxIterations");
    CheckFiniteRange(d.meshSettings.relaxStrength, 0.0, 1.0, "mesh:relaxStrength");
    CheckIntRange(d.guides.nextAnchorId, 1, 2147483646, "nextAnchorId");
    CheckIntRange(d.guides.nextSegmentId, 1, 2147483646, "nextSegmentId");
    CheckIntRange(d.guides.nextFaceId, 1, 2147483646, "nextFaceId");
    CheckIntRange(static_cast<int>(d.symmetry.axis), 0, 2, "symmetry:axis");
    CheckIntRange(static_cast<int>(d.symmetry.direction), 0, 1, "symmetry:direction");

    std::unordered_set<int> anchors;
    anchors.reserve(d.guides.anchors.size());
    for (const Anchor& a : d.guides.anchors) {
        CheckSurfacePointValid(a.point, "anchors");
        if (a.id <= 0 || a.id >= d.guides.nextAnchorId || !anchors.insert(a.id).second)
            throw std::runtime_error("Duplicate or invalid Retopo anchor ID.");
    }

    std::unordered_map<int, const Segment*> segmentById;
    segmentById.reserve(d.guides.segments.size());
    for (const Segment& s : d.guides.segments) {
        if (s.id <= 0 || s.id >= d.guides.nextSegmentId || !segmentById.emplace(s.id, &s).second ||
            !anchors.contains(s.anchorA) || !anchors.contains(s.anchorB))
            throw std::runtime_error("Invalid Retopo segment connectivity.");
        CheckIntRange(s.loopId, 0, 2147483646, "segments:loopIds");
        CheckIntRange(s.cornerA, -1, 1, "segments:cornerA");
        CheckIntRange(s.cornerB, -1, 1, "segments:cornerB");
        CheckIntRange(s.divisions, 0, 4096, "segments:divisions");
        if (s.boundary && s.divisions != 0)
            throw std::runtime_error("Existing Retopo mesh boundary divisions are immutable.");
        if (s.closed && s.divisions > 0 && s.divisions < 4)
            throw std::runtime_error("Closed Retopo guides need at least four divisions.");
        if (s.controls.size() < 2)
            throw std::runtime_error("Invalid Retopo control count.");
        for (const SurfacePoint& p : s.controls)
            CheckSurfacePointValid(p, "controls");
    }

    std::unordered_set<int> faces;
    faces.reserve(d.guides.faces.size());
    for (const PatchFace& f : d.guides.faces) {
        const size_t count = f.anchors.size();
        if (count < 1 || f.segments.size() != count || f.id <= 0 || f.id >= d.guides.nextFaceId ||
            !faces.insert(f.id).second)
            throw std::runtime_error("Invalid Retopo face ID or count.");
        for (int id : f.anchors) {
            if (!anchors.contains(id))
                throw std::runtime_error("Invalid Retopo face anchor.");
        }
        for (size_t j = 0; j < count; ++j) {
            const auto foundIt = segmentById.find(f.segments[j]);
            const Segment* found = foundIt != segmentById.end() ? foundIt->second : nullptr;
            const int a = f.anchors[j], b = f.anchors[(j + 1) % count];
            if (!found ||
                !((found->anchorA == a && found->anchorB == b) || (found->anchorA == b && found->anchorB == a)))
                throw std::runtime_error("Invalid Retopo face connectivity.");
            if (count == 1 && (!found->closed || found->controls.size() < 3))
                throw std::runtime_error("A single-segment Retopo patch must be a closed stroke.");
        }
        if (count == 2 && (f.anchors[0] == f.anchors[1] || f.segments[0] == f.segments[1]))
            throw std::runtime_error("A Retopo lens must use two distinct anchors and segments.");
        for (size_t j = 0; j < f.cornerIndices.size(); ++j) {
            if (f.cornerIndices[j] >= count || (j > 0 && f.cornerIndices[j] <= f.cornerIndices[j - 1]))
                throw std::runtime_error("Invalid Retopo patch corner order.");
        }
        CheckIntRange(f.patternIndex, 0, 1024, "faces:patternIndices");
        CheckVec3Finite(f.poleTargetWorld, "faces:poleTargets");
    }

    for (const AnchorSegmentOrder& o : d.guides.anchorSegmentOrders) {
        if (!anchors.contains(o.anchorId))
            throw std::runtime_error("Invalid Retopo order anchor.");
        for (int id : o.segmentIds) {
            if (!segmentById.contains(id))
                throw std::runtime_error("Invalid Retopo order segment.");
        }
    }

    for (const auto& cycle : d.guides.suppressedPatchAnchorCycles) {
        if (cycle.empty())
            throw std::runtime_error("Invalid Retopo suppressed cycle.");
        for (int id : cycle) {
            if (id <= 0 || id >= d.guides.nextAnchorId)
                throw std::runtime_error("Invalid Retopo suppressed anchor.");
        }
    }
    for (int loopId : d.guides.cappedLoopIds)
        CheckIntRange(loopId, 1, 2147483646, "cappedLoopIds");
}

bool RetopoDefinitionsExactlyEqual(const RetopoDefinition& a, const RetopoDefinition& b) {
    if (a.outputMeshId != b.outputMeshId || a.editMesh != b.editMesh || a.referenceMeshIds != b.referenceMeshIds)
        return false;
    if (!ExactFloatEqual(a.settings.sampleSpacing, b.settings.sampleSpacing) ||
        !ExactFloatEqual(a.settings.snapPixels, b.settings.snapPixels) ||
        !ExactFloatEqual(a.settings.nudgeFalloffDistance, b.settings.nudgeFalloffDistance) ||
        !ExactFloatEqual(a.settings.drawFilterPixels, b.settings.drawFilterPixels) ||
        !ExactFloatEqual(a.settings.simplifyToleranceScale, b.settings.simplifyToleranceScale) ||
        !ExactFloatEqual(a.settings.strokeSmoothStrength, b.settings.strokeSmoothStrength) ||
        !ExactFloatEqual(a.settings.cornerAngleDegrees, b.settings.cornerAngleDegrees) ||
        !ExactFloatEqual(a.settings.maxSegmentCurvatureDegrees, b.settings.maxSegmentCurvatureDegrees) ||
        !ExactFloatEqual(a.settings.depthBiasMultiplier, b.settings.depthBiasMultiplier) ||
        a.settings.strokeSmoothIterations != b.settings.strokeSmoothIterations ||
        a.settings.autoSpacing != b.settings.autoSpacing ||
        a.settings.resolutionMode != b.settings.resolutionMode ||
        !ExactFloatEqual(a.settings.surfaceError, b.settings.surfaceError) ||
        !ExactFloatEqual(a.settings.minEdgeLength, b.settings.minEdgeLength) ||
        !ExactFloatEqual(a.settings.maxEdgeLength, b.settings.maxEdgeLength) ||
        a.settings.solverMode != b.settings.solverMode ||
        !ExactFloatEqual(a.settings.adaptiveDensity, b.settings.adaptiveDensity) ||
        !ExactFloatEqual(a.settings.guideStrength, b.settings.guideStrength) ||
        a.meshSettings.relaxIterations != b.meshSettings.relaxIterations ||
        !ExactFloatEqual(a.meshSettings.relaxStrength, b.meshSettings.relaxStrength) ||
        a.symmetry.enabled != b.symmetry.enabled || a.symmetry.axis != b.symmetry.axis ||
        a.symmetry.direction != b.symmetry.direction)
        return false;

    const auto& ga = a.guides;
    const auto& gb = b.guides;
    if (ga.nextAnchorId != gb.nextAnchorId || ga.nextSegmentId != gb.nextSegmentId || ga.nextFaceId != gb.nextFaceId)
        return false;
    if (ga.anchors.size() != gb.anchors.size() || ga.segments.size() != gb.segments.size() ||
        ga.faces.size() != gb.faces.size() || ga.anchorSegmentOrders.size() != gb.anchorSegmentOrders.size() ||
        ga.suppressedPatchAnchorCycles != gb.suppressedPatchAnchorCycles ||
        ga.cappedLoopIds != gb.cappedLoopIds)
        return false;
    for (size_t i = 0; i < ga.anchors.size(); ++i) {
        const auto& aa = ga.anchors[i];
        const auto& ba = gb.anchors[i];
        if (aa.id != ba.id || !ExactSurfacePointEqual(aa.point, ba.point) || aa.corner != ba.corner ||
            aa.intersection != ba.intersection || aa.snapped != ba.snapped || aa.boundary != ba.boundary)
            return false;
    }
    for (size_t i = 0; i < ga.segments.size(); ++i) {
        const auto& sa = ga.segments[i];
        const auto& sb = gb.segments[i];
        if (sa.id != sb.id || sa.anchorA != sb.anchorA || sa.anchorB != sb.anchorB || sa.closed != sb.closed ||
            sa.boundary != sb.boundary || sa.patchGraph != sb.patchGraph || sa.loopId != sb.loopId ||
            sa.divisions != sb.divisions || sa.hardEdge != sb.hardEdge || sa.cornerA != sb.cornerA ||
            sa.cornerB != sb.cornerB || sa.controls.size() != sb.controls.size())
            return false;
        for (size_t j = 0; j < sa.controls.size(); ++j)
            if (!ExactSurfacePointEqual(sa.controls[j], sb.controls[j]))
                return false;
    }
    for (size_t i = 0; i < ga.faces.size(); ++i) {
        const auto& fa = ga.faces[i];
        const auto& fb = gb.faces[i];
        if (fa.id != fb.id || fa.anchors != fb.anchors || fa.segments != fb.segments ||
            fa.cornerIndices != fb.cornerIndices || fa.suppressed != fb.suppressed ||
            fa.patternIndex != fb.patternIndex || fa.hasPoleTarget != fb.hasPoleTarget ||
            !ExactVec3Equal(fa.poleTargetWorld, fb.poleTargetWorld))
            return false;
    }
    for (size_t i = 0; i < ga.anchorSegmentOrders.size(); ++i) {
        if (ga.anchorSegmentOrders[i].anchorId != gb.anchorSegmentOrders[i].anchorId ||
            ga.anchorSegmentOrders[i].segmentIds != gb.anchorSegmentOrders[i].segmentIds)
            return false;
    }
    return true;
}

void WriteRetopoDefinition(const Scene& scene,
                           ClayCommandContext* ctx,
                           const std::string& primPath,
                           const RetopoDefinition& definition) {
    ValidateRetopoDefinition(definition);

    if (auto res = scene.SetRelationshipTargets(ctx, primPath.c_str(), (kPrefix + "referenceMeshes").c_str(),
                                                definition.referenceMeshIds);
        !res) {
        throw std::runtime_error("Could not write Retopo reference meshes: " + res.Message());
    }
    {
        std::vector<std::string> outputTargets;
        if (!definition.outputMeshId.empty())
            outputTargets.push_back(definition.outputMeshId);
        if (auto res = scene.SetRelationshipTargets(ctx, primPath.c_str(), (kPrefix + "outputMesh").c_str(),
                                                    outputTargets);
            !res) {
            throw std::runtime_error("Could not write Retopo output relationship: " + res.Message());
        }
    }

    WriteAttrChecked(scene, ctx, primPath, "schemaVersion", VariantValue::Int32(1), "int");
    WriteAttrChecked(scene, ctx, primPath, "editMesh", VariantValue::Bool(definition.editMesh), "bool");
    WriteAttrChecked(scene, ctx, primPath, "settings:sampleSpacing", VariantValue::Float(definition.settings.sampleSpacing), "float");
    WriteAttrChecked(scene, ctx, primPath, "settings:snapPixels", VariantValue::Float(definition.settings.snapPixels), "float");
    WriteAttrChecked(scene, ctx, primPath, "settings:nudgeFalloffDistance", VariantValue::Float(definition.settings.nudgeFalloffDistance), "float");
    WriteAttrChecked(scene, ctx, primPath, "settings:drawFilterPixels", VariantValue::Float(definition.settings.drawFilterPixels), "float");
    WriteAttrChecked(scene, ctx, primPath, "settings:simplifyToleranceScale", VariantValue::Float(definition.settings.simplifyToleranceScale), "float");
    WriteAttrChecked(scene, ctx, primPath, "settings:strokeSmoothStrength", VariantValue::Float(definition.settings.strokeSmoothStrength), "float");
    WriteAttrChecked(scene, ctx, primPath, "settings:cornerAngleDegrees", VariantValue::Float(definition.settings.cornerAngleDegrees), "float");
    WriteAttrChecked(scene, ctx, primPath, "settings:maxSegmentCurvatureDegrees", VariantValue::Float(definition.settings.maxSegmentCurvatureDegrees), "float");
    WriteAttrChecked(scene, ctx, primPath, "settings:depthBiasMultiplier", VariantValue::Float(definition.settings.depthBiasMultiplier), "float");
    WriteAttrChecked(scene, ctx, primPath, "settings:strokeSmoothIterations", VariantValue::Int32(definition.settings.strokeSmoothIterations), "int");
    WriteAttrChecked(scene, ctx, primPath, "settings:autoSpacing", VariantValue::Bool(definition.settings.autoSpacing), "bool");
    WriteAttrChecked(scene, ctx, primPath, "settings:resolutionMode",
                     VariantValue::Token(RetopoResolutionModeToken(static_cast<int>(definition.settings.resolutionMode))), "token");
    WriteAttrChecked(scene, ctx, primPath, "settings:surfaceError", VariantValue::Float(definition.settings.surfaceError), "float");
    WriteAttrChecked(scene, ctx, primPath, "settings:minEdgeLength", VariantValue::Float(definition.settings.minEdgeLength), "float");
    WriteAttrChecked(scene, ctx, primPath, "settings:maxEdgeLength", VariantValue::Float(definition.settings.maxEdgeLength), "float");
    WriteAttrChecked(scene, ctx, primPath, "settings:solverMode",
                     VariantValue::Token(RetopoSolverModeToken(static_cast<int>(definition.settings.solverMode))), "token");
    WriteAttrChecked(scene, ctx, primPath, "settings:adaptiveDensity", VariantValue::Float(definition.settings.adaptiveDensity), "float");
    WriteAttrChecked(scene, ctx, primPath, "settings:guideStrength", VariantValue::Float(definition.settings.guideStrength), "float");
    WriteAttrChecked(scene, ctx, primPath, "mesh:relaxIterations", VariantValue::Int32(definition.meshSettings.relaxIterations), "int");
    WriteAttrChecked(scene, ctx, primPath, "mesh:relaxStrength", VariantValue::Float(definition.meshSettings.relaxStrength), "float");
    WriteAttrChecked(scene, ctx, primPath, "nextAnchorId", VariantValue::Int32(definition.guides.nextAnchorId), "int");
    WriteAttrChecked(scene, ctx, primPath, "nextSegmentId", VariantValue::Int32(definition.guides.nextSegmentId), "int");
    WriteAttrChecked(scene, ctx, primPath, "nextFaceId", VariantValue::Int32(definition.guides.nextFaceId), "int");
    WriteAttrChecked(scene, ctx, primPath, "symmetry:enabled", VariantValue::Bool(definition.symmetry.enabled), "bool");
    WriteAttrChecked(scene, ctx, primPath, "symmetry:axis",
                     VariantValue::Token(RetopoAxisToken(static_cast<int>(definition.symmetry.axis))), "token");
    WriteAttrChecked(scene, ctx, primPath, "symmetry:direction",
                     VariantValue::Token(RetopoDirectionToken(static_cast<int>(definition.symmetry.direction))), "token");

    const size_t na = definition.guides.anchors.size();
    std::vector<int32_t> anchorIds;
    std::vector<Vec3> anchorPositions, anchorNormals;
    std::vector<uint8_t> anchorHasNormals, anchorCorners, anchorIntersections, anchorSnapped, anchorBoundary;
    std::vector<std::string> anchorObjects;
    anchorIds.reserve(na);
    anchorPositions.reserve(na);
    anchorNormals.reserve(na);
    anchorHasNormals.reserve(na);
    anchorCorners.reserve(na);
    anchorIntersections.reserve(na);
    anchorSnapped.reserve(na);
    anchorBoundary.reserve(na);
    anchorObjects.reserve(na);
    for (const Anchor& a : definition.guides.anchors) {
        anchorIds.push_back(a.id);
        anchorPositions.push_back(a.point.world);
        anchorNormals.push_back(a.point.normal);
        anchorHasNormals.push_back(a.point.hasNormal ? 1u : 0u);
        anchorObjects.push_back(a.point.objectId);
        anchorCorners.push_back(a.corner ? 1u : 0u);
        anchorIntersections.push_back(a.intersection ? 1u : 0u);
        anchorSnapped.push_back(a.snapped ? 1u : 0u);
        anchorBoundary.push_back(a.boundary ? 1u : 0u);
    }
    WriteAttrChecked(scene, ctx, primPath, "anchors:ids", VariantValue::Int32Array(std::move(anchorIds)), "int[]");
    WriteAttrChecked(scene, ctx, primPath, "anchors:positions", VariantValue::Vec3Array(std::move(anchorPositions)), "point3f[]");
    WriteAttrChecked(scene, ctx, primPath, "anchors:normals", VariantValue::Vec3Array(std::move(anchorNormals)), "normal3f[]");
    WriteAttrChecked(scene, ctx, primPath, "anchors:hasNormals", VariantValue::BoolArray(std::move(anchorHasNormals)), "bool[]");
    WriteObjectReferences(scene, ctx, primPath, "anchors:objects", anchorObjects);
    WriteAttrChecked(scene, ctx, primPath, "anchors:corners", VariantValue::BoolArray(std::move(anchorCorners)), "bool[]");
    WriteAttrChecked(scene, ctx, primPath, "anchors:intersections", VariantValue::BoolArray(std::move(anchorIntersections)), "bool[]");
    WriteAttrChecked(scene, ctx, primPath, "anchors:snapped", VariantValue::BoolArray(std::move(anchorSnapped)), "bool[]");
    WriteAttrChecked(scene, ctx, primPath, "anchors:boundary", VariantValue::BoolArray(std::move(anchorBoundary)), "bool[]");

    const size_t ns = definition.guides.segments.size();
    size_t totalControls = 0;
    for (const Segment& s : definition.guides.segments)
        totalControls += s.controls.size();
    std::vector<int32_t> segIds, segA, segB, segLoopIds, segCornerA, segCornerB, segDivisions, segControlCounts;
    std::vector<uint8_t> segClosed, segBoundary, segPatchGraph, segHardEdge;
    std::vector<Vec3> controlPositions, controlNormals;
    std::vector<uint8_t> controlHasNormals;
    std::vector<std::string> controlObjects;
    segIds.reserve(ns);
    segA.reserve(ns);
    segB.reserve(ns);
    segLoopIds.reserve(ns);
    segCornerA.reserve(ns);
    segCornerB.reserve(ns);
    segDivisions.reserve(ns);
    segControlCounts.reserve(ns);
    segClosed.reserve(ns);
    segBoundary.reserve(ns);
    segPatchGraph.reserve(ns);
    segHardEdge.reserve(ns);
    controlPositions.reserve(totalControls);
    controlNormals.reserve(totalControls);
    controlHasNormals.reserve(totalControls);
    controlObjects.reserve(totalControls);
    for (const Segment& s : definition.guides.segments) {
        segIds.push_back(s.id);
        segA.push_back(s.anchorA);
        segB.push_back(s.anchorB);
        segClosed.push_back(s.closed ? 1u : 0u);
        segBoundary.push_back(s.boundary ? 1u : 0u);
        segPatchGraph.push_back(s.patchGraph ? 1u : 0u);
        segLoopIds.push_back(s.loopId);
        segDivisions.push_back(s.divisions);
        segHardEdge.push_back(s.hardEdge ? 1u : 0u);
        segCornerA.push_back(s.cornerA);
        segCornerB.push_back(s.cornerB);
        segControlCounts.push_back(static_cast<int32_t>(s.controls.size()));
        for (const SurfacePoint& p : s.controls) {
            controlPositions.push_back(p.world);
            controlNormals.push_back(p.normal);
            controlHasNormals.push_back(p.hasNormal ? 1u : 0u);
            controlObjects.push_back(p.objectId);
        }
    }
    WriteAttrChecked(scene, ctx, primPath, "segments:ids", VariantValue::Int32Array(std::move(segIds)), "int[]");
    WriteAttrChecked(scene, ctx, primPath, "segments:anchorA", VariantValue::Int32Array(std::move(segA)), "int[]");
    WriteAttrChecked(scene, ctx, primPath, "segments:anchorB", VariantValue::Int32Array(std::move(segB)), "int[]");
    WriteAttrChecked(scene, ctx, primPath, "segments:closed", VariantValue::BoolArray(std::move(segClosed)), "bool[]");
    WriteAttrChecked(scene, ctx, primPath, "segments:boundary", VariantValue::BoolArray(std::move(segBoundary)), "bool[]");
    WriteAttrChecked(scene, ctx, primPath, "segments:patchGraph", VariantValue::BoolArray(std::move(segPatchGraph)), "bool[]");
    WriteAttrChecked(scene, ctx, primPath, "segments:loopIds", VariantValue::Int32Array(std::move(segLoopIds)), "int[]");
    WriteAttrChecked(scene, ctx, primPath, "segments:divisions", VariantValue::Int32Array(std::move(segDivisions)), "int[]");
    WriteAttrChecked(scene, ctx, primPath, "segments:hardEdge", VariantValue::BoolArray(std::move(segHardEdge)), "bool[]");
    WriteAttrChecked(scene, ctx, primPath, "segments:cornerA", VariantValue::Int32Array(std::move(segCornerA)), "int[]");
    WriteAttrChecked(scene, ctx, primPath, "segments:cornerB", VariantValue::Int32Array(std::move(segCornerB)), "int[]");
    WriteAttrChecked(scene, ctx, primPath, "segments:controlCounts", VariantValue::Int32Array(std::move(segControlCounts)), "int[]");
    WriteAttrChecked(scene, ctx, primPath, "controls:positions", VariantValue::Vec3Array(std::move(controlPositions)), "point3f[]");
    WriteAttrChecked(scene, ctx, primPath, "controls:normals", VariantValue::Vec3Array(std::move(controlNormals)), "normal3f[]");
    WriteAttrChecked(scene, ctx, primPath, "controls:hasNormals", VariantValue::BoolArray(std::move(controlHasNormals)), "bool[]");
    WriteObjectReferences(scene, ctx, primPath, "controls:objects", controlObjects);

    const size_t nf = definition.guides.faces.size();
    size_t totalFaceAnchors = 0, totalFaceCorners = 0;
    for (const PatchFace& f : definition.guides.faces) {
        totalFaceAnchors += f.anchors.size();
        totalFaceCorners += f.cornerIndices.size();
    }
    std::vector<int32_t> faceIds, faceCounts, faceAnchors, faceSegments, faceCornerCounts, faceCorners, facePatternIndices;
    std::vector<uint8_t> faceSuppressed, faceHasPoleTargets;
    std::vector<Vec3> facePoleTargets;
    faceIds.reserve(nf);
    faceCounts.reserve(nf);
    faceAnchors.reserve(totalFaceAnchors);
    faceSegments.reserve(totalFaceAnchors);
    faceCornerCounts.reserve(nf);
    faceCorners.reserve(totalFaceCorners);
    faceSuppressed.reserve(nf);
    facePatternIndices.reserve(nf);
    faceHasPoleTargets.reserve(nf);
    facePoleTargets.reserve(nf);
    for (const PatchFace& f : definition.guides.faces) {
        faceIds.push_back(f.id);
        faceCounts.push_back(static_cast<int32_t>(f.anchors.size()));
        for (int id : f.anchors) faceAnchors.push_back(id);
        for (int id : f.segments) faceSegments.push_back(id);
        faceCornerCounts.push_back(static_cast<int32_t>(f.cornerIndices.size()));
        for (size_t idx : f.cornerIndices) faceCorners.push_back(static_cast<int32_t>(idx));
        faceSuppressed.push_back(f.suppressed ? 1u : 0u);
        facePatternIndices.push_back(f.patternIndex);
        faceHasPoleTargets.push_back(f.hasPoleTarget ? 1u : 0u);
        facePoleTargets.push_back(f.poleTargetWorld);
    }
    WriteAttrChecked(scene, ctx, primPath, "faces:ids", VariantValue::Int32Array(std::move(faceIds)), "int[]");
    WriteAttrChecked(scene, ctx, primPath, "faces:counts", VariantValue::Int32Array(std::move(faceCounts)), "int[]");
    WriteAttrChecked(scene, ctx, primPath, "faces:anchors", VariantValue::Int32Array(std::move(faceAnchors)), "int[]");
    WriteAttrChecked(scene, ctx, primPath, "faces:segments", VariantValue::Int32Array(std::move(faceSegments)), "int[]");
    WriteAttrChecked(scene, ctx, primPath, "faces:cornerCounts", VariantValue::Int32Array(std::move(faceCornerCounts)), "int[]");
    WriteAttrChecked(scene, ctx, primPath, "faces:corners", VariantValue::Int32Array(std::move(faceCorners)), "int[]");
    WriteAttrChecked(scene, ctx, primPath, "faces:suppressed", VariantValue::BoolArray(std::move(faceSuppressed)), "bool[]");
    WriteAttrChecked(scene, ctx, primPath, "faces:patternIndices", VariantValue::Int32Array(std::move(facePatternIndices)), "int[]");
    WriteAttrChecked(scene, ctx, primPath, "faces:hasPoleTargets", VariantValue::BoolArray(std::move(faceHasPoleTargets)), "bool[]");
    WriteAttrChecked(scene, ctx, primPath, "faces:poleTargets", VariantValue::Vec3Array(std::move(facePoleTargets)), "point3f[]");

    const size_t no = definition.guides.anchorSegmentOrders.size();
    size_t totalOrderSegs = 0;
    for (const auto& o : definition.guides.anchorSegmentOrders)
        totalOrderSegs += o.segmentIds.size();
    std::vector<int32_t> orderAnchors, orderCounts, orderSegments;
    orderAnchors.reserve(no);
    orderCounts.reserve(no);
    orderSegments.reserve(totalOrderSegs);
    for (const auto& o : definition.guides.anchorSegmentOrders) {
        orderAnchors.push_back(o.anchorId);
        orderCounts.push_back(static_cast<int32_t>(o.segmentIds.size()));
        for (int id : o.segmentIds) orderSegments.push_back(id);
    }
    WriteAttrChecked(scene, ctx, primPath, "orders:anchors", VariantValue::Int32Array(std::move(orderAnchors)), "int[]");
    WriteAttrChecked(scene, ctx, primPath, "orders:counts", VariantValue::Int32Array(std::move(orderCounts)), "int[]");
    WriteAttrChecked(scene, ctx, primPath, "orders:segments", VariantValue::Int32Array(std::move(orderSegments)), "int[]");

    const size_t nsup = definition.guides.suppressedPatchAnchorCycles.size();
    size_t totalSupAnchors = 0;
    for (const auto& c : definition.guides.suppressedPatchAnchorCycles)
        totalSupAnchors += c.size();
    std::vector<int32_t> supCounts, supAnchors;
    supCounts.reserve(nsup);
    supAnchors.reserve(totalSupAnchors);
    for (const auto& c : definition.guides.suppressedPatchAnchorCycles) {
        supCounts.push_back(static_cast<int32_t>(c.size()));
        for (int id : c) supAnchors.push_back(id);
    }
    WriteAttrChecked(scene, ctx, primPath, "suppressed:counts", VariantValue::Int32Array(std::move(supCounts)), "int[]");
    WriteAttrChecked(scene, ctx, primPath, "suppressed:anchors", VariantValue::Int32Array(std::move(supAnchors)), "int[]");

    std::vector<int32_t> cappedLoops;
    cappedLoops.reserve(definition.guides.cappedLoopIds.size());
    for (int id : definition.guides.cappedLoopIds)
        cappedLoops.push_back(id);
    WriteAttrChecked(scene, ctx, primPath, "cappedLoopIds", VariantValue::Int32Array(std::move(cappedLoops)), "int[]");
}

RetopoDefinition ReadRetopoDefinition(const Scene& scene,
                                      ClayCommandContext* ctx,
                                      const std::string& primPath) {
    auto usdType = scene.GetPrimUsdTypeName(ctx, primPath.c_str());
    if (!usdType || *usdType != "ClayRetopoDefinition")
        throw std::runtime_error("Expected a ClayRetopoDefinition.");

    RetopoDefinition d;
    if (auto targets = scene.ReadRelationshipTargets(ctx, primPath.c_str(), (kPrefix + "referenceMeshes").c_str()))
        d.referenceMeshIds = std::move(*targets);
    if (auto targets = scene.ReadRelationshipTargets(ctx, primPath.c_str(), (kPrefix + "outputMesh").c_str())) {
        if (targets->size() > 1u)
            throw std::runtime_error("Invalid Retopo output relationship.");
        d.outputMeshId = targets->empty() ? std::string{} : targets->front();
    }

    const int version = ReadAttrRequired(scene, ctx, primPath, "schemaVersion", CLAY_VAL_INT32).As<int32_t>();
    if (version != 1)
        throw std::runtime_error("Unsupported Retopo schema version.");

    VariantValue optVal;
    if (TryReadAttrOptional(scene, ctx, primPath, "editMesh", CLAY_VAL_BOOL, optVal))
        d.editMesh = optVal.As<bool>();

    d.settings.sampleSpacing = ReadAttrRequired(scene, ctx, primPath, "settings:sampleSpacing", CLAY_VAL_FLOAT).As<float>();
    d.settings.snapPixels = ReadAttrRequired(scene, ctx, primPath, "settings:snapPixels", CLAY_VAL_FLOAT).As<float>();
    d.settings.nudgeFalloffDistance = ReadAttrRequired(scene, ctx, primPath, "settings:nudgeFalloffDistance", CLAY_VAL_FLOAT).As<float>();
    d.settings.drawFilterPixels = ReadAttrRequired(scene, ctx, primPath, "settings:drawFilterPixels", CLAY_VAL_FLOAT).As<float>();
    d.settings.simplifyToleranceScale = ReadAttrRequired(scene, ctx, primPath, "settings:simplifyToleranceScale", CLAY_VAL_FLOAT).As<float>();
    d.settings.strokeSmoothStrength = ReadAttrRequired(scene, ctx, primPath, "settings:strokeSmoothStrength", CLAY_VAL_FLOAT).As<float>();
    d.settings.cornerAngleDegrees = ReadAttrRequired(scene, ctx, primPath, "settings:cornerAngleDegrees", CLAY_VAL_FLOAT).As<float>();
    d.settings.maxSegmentCurvatureDegrees = ReadAttrRequired(scene, ctx, primPath, "settings:maxSegmentCurvatureDegrees", CLAY_VAL_FLOAT).As<float>();
    d.settings.depthBiasMultiplier = ReadAttrRequired(scene, ctx, primPath, "settings:depthBiasMultiplier", CLAY_VAL_FLOAT).As<float>();
    d.settings.strokeSmoothIterations = ReadAttrRequired(scene, ctx, primPath, "settings:strokeSmoothIterations", CLAY_VAL_INT32).As<int32_t>();
    d.settings.autoSpacing = ReadAttrRequired(scene, ctx, primPath, "settings:autoSpacing", CLAY_VAL_BOOL).As<bool>();

    if (TryReadAttrOptional(scene, ctx, primPath, "settings:resolutionMode", CLAY_VAL_TOKEN, optVal))
        d.settings.resolutionMode = static_cast<RetopoResolutionMode>(RetopoResolutionModeFromToken(optVal.AsString()));
    if (TryReadAttrOptional(scene, ctx, primPath, "settings:surfaceError", CLAY_VAL_FLOAT, optVal))
        d.settings.surfaceError = optVal.As<float>();
    if (TryReadAttrOptional(scene, ctx, primPath, "settings:minEdgeLength", CLAY_VAL_FLOAT, optVal))
        d.settings.minEdgeLength = optVal.As<float>();
    if (TryReadAttrOptional(scene, ctx, primPath, "settings:maxEdgeLength", CLAY_VAL_FLOAT, optVal))
        d.settings.maxEdgeLength = optVal.As<float>();
    if (TryReadAttrOptional(scene, ctx, primPath, "settings:solverMode", CLAY_VAL_TOKEN, optVal))
        d.settings.solverMode = static_cast<RetopoSolverMode>(RetopoSolverModeFromToken(optVal.AsString()));
    if (TryReadAttrOptional(scene, ctx, primPath, "settings:adaptiveDensity", CLAY_VAL_FLOAT, optVal))
        d.settings.adaptiveDensity = optVal.As<float>();
    if (TryReadAttrOptional(scene, ctx, primPath, "settings:guideStrength", CLAY_VAL_FLOAT, optVal))
        d.settings.guideStrength = optVal.As<float>();

    d.meshSettings.resolutionMode = d.settings.resolutionMode;
    d.meshSettings.surfaceError = d.settings.surfaceError;
    d.meshSettings.minEdgeLength = d.settings.minEdgeLength;
    d.meshSettings.maxEdgeLength = d.settings.maxEdgeLength;
    d.meshSettings.solverMode = d.settings.solverMode;
    d.meshSettings.adaptiveDensity = d.settings.adaptiveDensity;
    d.meshSettings.guideStrength = d.settings.guideStrength;
    d.meshSettings.relaxIterations = ReadAttrRequired(scene, ctx, primPath, "mesh:relaxIterations", CLAY_VAL_INT32).As<int32_t>();
    d.meshSettings.relaxStrength = ReadAttrRequired(scene, ctx, primPath, "mesh:relaxStrength", CLAY_VAL_FLOAT).As<float>();

    d.guides.nextAnchorId = ReadAttrRequired(scene, ctx, primPath, "nextAnchorId", CLAY_VAL_INT32).As<int32_t>();
    d.guides.nextSegmentId = ReadAttrRequired(scene, ctx, primPath, "nextSegmentId", CLAY_VAL_INT32).As<int32_t>();
    d.guides.nextFaceId = ReadAttrRequired(scene, ctx, primPath, "nextFaceId", CLAY_VAL_INT32).As<int32_t>();
    d.symmetry.enabled = ReadAttrRequired(scene, ctx, primPath, "symmetry:enabled", CLAY_VAL_BOOL).As<bool>();
    d.symmetry.axis = static_cast<RetopoSymmetryAxis>(
        RetopoAxisFromToken(ReadAttrRequired(scene, ctx, primPath, "symmetry:axis", CLAY_VAL_TOKEN).AsString()));
    d.symmetry.direction = static_cast<RetopoSymmetryDirection>(
        RetopoDirectionFromToken(ReadAttrRequired(scene, ctx, primPath, "symmetry:direction", CLAY_VAL_TOKEN).AsString()));

    const auto anchorIds = ReadAttrRequired(scene, ctx, primPath, "anchors:ids", CLAY_VAL_INT32_ARRAY).As<std::vector<int32_t>>();
    const auto anchorPositions = ReadAttrRequired(scene, ctx, primPath, "anchors:positions", CLAY_VAL_VEC3F_ARRAY).As<std::vector<clay::ext::Vec3>>();
    const auto anchorNormals = ReadAttrRequired(scene, ctx, primPath, "anchors:normals", CLAY_VAL_VEC3F_ARRAY).As<std::vector<clay::ext::Vec3>>();
    const auto anchorHasNormals = ReadAttrRequired(scene, ctx, primPath, "anchors:hasNormals", CLAY_VAL_BOOL_ARRAY).As<std::vector<uint8_t>>();
    const auto anchorObjects = ReadObjectReferences(scene, ctx, primPath, "anchors:objects");
    const auto anchorCorners = ReadAttrRequired(scene, ctx, primPath, "anchors:corners", CLAY_VAL_BOOL_ARRAY).As<std::vector<uint8_t>>();
    const auto anchorIntersections = ReadAttrRequired(scene, ctx, primPath, "anchors:intersections", CLAY_VAL_BOOL_ARRAY).As<std::vector<uint8_t>>();
    const auto anchorSnapped = ReadAttrRequired(scene, ctx, primPath, "anchors:snapped", CLAY_VAL_BOOL_ARRAY).As<std::vector<uint8_t>>();
    const auto anchorBoundary = ReadAttrRequired(scene, ctx, primPath, "anchors:boundary", CLAY_VAL_BOOL_ARRAY).As<std::vector<uint8_t>>();

    const size_t na = anchorIds.size();
    if (anchorPositions.size() != na || anchorNormals.size() != na || anchorHasNormals.size() != na ||
        anchorObjects.size() != na || anchorCorners.size() != na || anchorIntersections.size() != na ||
        anchorSnapped.size() != na || anchorBoundary.size() != na)
        throw std::runtime_error("Retopo anchor arrays have inconsistent lengths.");
    d.guides.anchors.reserve(na);
    for (size_t i = 0; i < na; ++i) {
        Anchor a;
        a.id = anchorIds[i];
        a.point.world = Vec3(anchorPositions[i]);
        a.point.normal = Vec3(anchorNormals[i]);
        a.point.hasNormal = anchorHasNormals[i] != 0u;
        a.point.objectId = anchorObjects[i];
        a.corner = anchorCorners[i] != 0u;
        a.intersection = anchorIntersections[i] != 0u;
        a.snapped = anchorSnapped[i] != 0u;
        a.boundary = anchorBoundary[i] != 0u;
        d.guides.anchors.push_back(std::move(a));
    }

    const auto segIds = ReadAttrRequired(scene, ctx, primPath, "segments:ids", CLAY_VAL_INT32_ARRAY).As<std::vector<int32_t>>();
    const auto segA = ReadAttrRequired(scene, ctx, primPath, "segments:anchorA", CLAY_VAL_INT32_ARRAY).As<std::vector<int32_t>>();
    const auto segB = ReadAttrRequired(scene, ctx, primPath, "segments:anchorB", CLAY_VAL_INT32_ARRAY).As<std::vector<int32_t>>();
    const auto segClosed = ReadAttrRequired(scene, ctx, primPath, "segments:closed", CLAY_VAL_BOOL_ARRAY).As<std::vector<uint8_t>>();
    const auto segBoundary = ReadAttrRequired(scene, ctx, primPath, "segments:boundary", CLAY_VAL_BOOL_ARRAY).As<std::vector<uint8_t>>();
    const auto segPatchGraph = ReadAttrRequired(scene, ctx, primPath, "segments:patchGraph", CLAY_VAL_BOOL_ARRAY).As<std::vector<uint8_t>>();
    const auto segControlCounts = ReadAttrRequired(scene, ctx, primPath, "segments:controlCounts", CLAY_VAL_INT32_ARRAY).As<std::vector<int32_t>>();

    VariantValue segLoopIdsV, segCornerAV, segCornerBV, segDivisionsV, segHardEdgeV;
    const std::vector<int32_t>* segLoopIds = nullptr;
    if (TryReadAttrOptional(scene, ctx, primPath, "segments:loopIds", CLAY_VAL_INT32_ARRAY, segLoopIdsV)) {
        const auto& arr = segLoopIdsV.As<std::vector<int32_t>>();
        if (!arr.empty())
            segLoopIds = &arr;
    }
    const std::vector<int32_t>* segCornerA = nullptr;
    if (TryReadAttrOptional(scene, ctx, primPath, "segments:cornerA", CLAY_VAL_INT32_ARRAY, segCornerAV)) {
        const auto& arr = segCornerAV.As<std::vector<int32_t>>();
        if (!arr.empty())
            segCornerA = &arr;
    }
    const std::vector<int32_t>* segCornerB = nullptr;
    if (TryReadAttrOptional(scene, ctx, primPath, "segments:cornerB", CLAY_VAL_INT32_ARRAY, segCornerBV)) {
        const auto& arr = segCornerBV.As<std::vector<int32_t>>();
        if (!arr.empty())
            segCornerB = &arr;
    }
    const std::vector<int32_t>* segDivisions = nullptr;
    if (TryReadAttrOptional(scene, ctx, primPath, "segments:divisions", CLAY_VAL_INT32_ARRAY, segDivisionsV)) {
        const auto& arr = segDivisionsV.As<std::vector<int32_t>>();
        if (!arr.empty())
            segDivisions = &arr;
    }
    const std::vector<uint8_t>* segHardEdge = nullptr;
    if (TryReadAttrOptional(scene, ctx, primPath, "segments:hardEdge", CLAY_VAL_BOOL_ARRAY, segHardEdgeV)) {
        const auto& arr = segHardEdgeV.As<std::vector<uint8_t>>();
        if (!arr.empty())
            segHardEdge = &arr;
    }

    const auto controlPositions = ReadAttrRequired(scene, ctx, primPath, "controls:positions", CLAY_VAL_VEC3F_ARRAY).As<std::vector<clay::ext::Vec3>>();
    const auto controlNormals = ReadAttrRequired(scene, ctx, primPath, "controls:normals", CLAY_VAL_VEC3F_ARRAY).As<std::vector<clay::ext::Vec3>>();
    const auto controlHasNormals = ReadAttrRequired(scene, ctx, primPath, "controls:hasNormals", CLAY_VAL_BOOL_ARRAY).As<std::vector<uint8_t>>();
    const auto controlObjects = ReadObjectReferences(scene, ctx, primPath, "controls:objects");

    const size_t ns = segIds.size();
    if (segA.size() != ns || segB.size() != ns || segClosed.size() != ns || segBoundary.size() != ns ||
        segPatchGraph.size() != ns || segControlCounts.size() != ns ||
        (segLoopIds && segLoopIds->size() != ns) ||
        (segCornerA && segCornerA->size() != ns) ||
        (segCornerB && segCornerB->size() != ns) ||
        (segDivisions && segDivisions->size() != ns) ||
        (segHardEdge && segHardEdge->size() != ns))
        throw std::runtime_error("Retopo segment arrays have inconsistent lengths.");

    const size_t nc = controlObjects.size();
    if (controlPositions.size() != nc || controlNormals.size() != nc || controlHasNormals.size() != nc)
        throw std::runtime_error("Retopo control arrays have inconsistent lengths.");

    size_t controlOffset = 0;
    d.guides.segments.reserve(ns);
    for (size_t i = 0; i < ns; ++i) {
        Segment s;
        s.id = segIds[i];
        s.anchorA = segA[i];
        s.anchorB = segB[i];
        s.closed = segClosed[i] != 0u;
        s.boundary = segBoundary[i] != 0u;
        s.patchGraph = segPatchGraph[i] != 0u;
        if (segLoopIds) s.loopId = (*segLoopIds)[i];
        if (segCornerA) s.cornerA = (*segCornerA)[i];
        if (segCornerB) s.cornerB = (*segCornerB)[i];
        if (segDivisions) s.divisions = (*segDivisions)[i];
        if (segHardEdge) s.hardEdge = (*segHardEdge)[i] != 0u;
        const int count = segControlCounts[i];
        if (count < 2 || static_cast<size_t>(count) > nc - controlOffset)
            throw std::runtime_error("Invalid Retopo control count.");
        s.controls.reserve(static_cast<size_t>(count));
        for (int j = 0; j < count; ++j) {
            SurfacePoint p;
            p.world = Vec3(controlPositions[controlOffset]);
            p.normal = Vec3(controlNormals[controlOffset]);
            p.hasNormal = controlHasNormals[controlOffset] != 0u;
            p.objectId = controlObjects[controlOffset];
            s.controls.push_back(std::move(p));
            ++controlOffset;
        }
        d.guides.segments.push_back(std::move(s));
    }
    if (controlOffset != nc)
        throw std::runtime_error("Retopo control arrays have trailing elements.");

    const auto faceIds = ReadAttrRequired(scene, ctx, primPath, "faces:ids", CLAY_VAL_INT32_ARRAY).As<std::vector<int32_t>>();
    const auto faceCounts = ReadAttrRequired(scene, ctx, primPath, "faces:counts", CLAY_VAL_INT32_ARRAY).As<std::vector<int32_t>>();
    const auto faceAnchors = ReadAttrRequired(scene, ctx, primPath, "faces:anchors", CLAY_VAL_INT32_ARRAY).As<std::vector<int32_t>>();
    const auto faceSegments = ReadAttrRequired(scene, ctx, primPath, "faces:segments", CLAY_VAL_INT32_ARRAY).As<std::vector<int32_t>>();
    const auto faceCornerCounts = ReadAttrRequired(scene, ctx, primPath, "faces:cornerCounts", CLAY_VAL_INT32_ARRAY).As<std::vector<int32_t>>();
    const auto faceCorners = ReadAttrRequired(scene, ctx, primPath, "faces:corners", CLAY_VAL_INT32_ARRAY).As<std::vector<int32_t>>();
    const auto faceSuppressed = ReadAttrRequired(scene, ctx, primPath, "faces:suppressed", CLAY_VAL_BOOL_ARRAY).As<std::vector<uint8_t>>();

    VariantValue facePatV, faceHasPoleV, facePoleV;
    const std::vector<int32_t>* facePat = nullptr;
    if (TryReadAttrOptional(scene, ctx, primPath, "faces:patternIndices", CLAY_VAL_INT32_ARRAY, facePatV)) {
        const auto& arr = facePatV.As<std::vector<int32_t>>();
        if (!arr.empty())
            facePat = &arr;
    }
    const std::vector<uint8_t>* faceHasPole = nullptr;
    if (TryReadAttrOptional(scene, ctx, primPath, "faces:hasPoleTargets", CLAY_VAL_BOOL_ARRAY, faceHasPoleV)) {
        const auto& arr = faceHasPoleV.As<std::vector<uint8_t>>();
        if (!arr.empty())
            faceHasPole = &arr;
    }
    const std::vector<clay::ext::Vec3>* facePole = nullptr;
    if (TryReadAttrOptional(scene, ctx, primPath, "faces:poleTargets", CLAY_VAL_VEC3F_ARRAY, facePoleV)) {
        const auto& arr = facePoleV.As<std::vector<clay::ext::Vec3>>();
        if (!arr.empty())
            facePole = &arr;
    }

    const size_t nf = faceIds.size();
    if (faceCounts.size() != nf || faceCornerCounts.size() != nf || faceSuppressed.size() != nf ||
        (facePat && facePat->size() != nf) ||
        (faceHasPole && faceHasPole->size() != nf) ||
        (facePole && facePole->size() != nf))
        throw std::runtime_error("Retopo face arrays have inconsistent lengths.");

    size_t fa = 0, fs = 0, fc = 0;
    d.guides.faces.reserve(nf);
    for (size_t i = 0; i < nf; ++i) {
        PatchFace f;
        f.id = faceIds[i];
        const int count = faceCounts[i];
        if (count < 1 || static_cast<size_t>(count) > faceAnchors.size() - fa ||
            static_cast<size_t>(count) > faceSegments.size() - fs)
            throw std::runtime_error("Invalid Retopo face count.");
        f.anchors.assign(faceAnchors.begin() + static_cast<ptrdiff_t>(fa),
                         faceAnchors.begin() + static_cast<ptrdiff_t>(fa + static_cast<size_t>(count)));
        fa += static_cast<size_t>(count);
        f.segments.assign(faceSegments.begin() + static_cast<ptrdiff_t>(fs),
                          faceSegments.begin() + static_cast<ptrdiff_t>(fs + static_cast<size_t>(count)));
        fs += static_cast<size_t>(count);
        const int cornerCount = faceCornerCounts[i];
        if (cornerCount < 0 || static_cast<size_t>(cornerCount) > faceCorners.size() - fc)
            throw std::runtime_error("Invalid Retopo face corner count.");
        f.cornerIndices.reserve(static_cast<size_t>(cornerCount));
        for (int j = 0; j < cornerCount; ++j) {
            const int idx = faceCorners[fc++];
            if (idx < 0)
                throw std::runtime_error("Invalid Retopo patch corner index.");
            f.cornerIndices.push_back(static_cast<size_t>(idx));
        }
        f.suppressed = faceSuppressed[i] != 0u;
        if (facePat) f.patternIndex = (*facePat)[i];
        if (faceHasPole) f.hasPoleTarget = (*faceHasPole)[i] != 0u;
        if (facePole) f.poleTargetWorld = Vec3((*facePole)[i]);
        d.guides.faces.push_back(std::move(f));
    }
    if (fa != faceAnchors.size() || fs != faceSegments.size() || fc != faceCorners.size())
        throw std::runtime_error("Retopo face arrays have trailing elements.");

    const auto orderAnchors = ReadAttrRequired(scene, ctx, primPath, "orders:anchors", CLAY_VAL_INT32_ARRAY).As<std::vector<int32_t>>();
    const auto orderCounts = ReadAttrRequired(scene, ctx, primPath, "orders:counts", CLAY_VAL_INT32_ARRAY).As<std::vector<int32_t>>();
    const auto orderSegments = ReadAttrRequired(scene, ctx, primPath, "orders:segments", CLAY_VAL_INT32_ARRAY).As<std::vector<int32_t>>();
    if (orderCounts.size() != orderAnchors.size())
        throw std::runtime_error("Retopo order arrays have inconsistent lengths.");
    size_t orderOffset = 0;
    d.guides.anchorSegmentOrders.reserve(orderAnchors.size());
    for (size_t i = 0; i < orderAnchors.size(); ++i) {
        const int count = orderCounts[i];
        if (count < 0 || static_cast<size_t>(count) > orderSegments.size() - orderOffset)
            throw std::runtime_error("Invalid Retopo order count.");
        AnchorSegmentOrder o;
        o.anchorId = orderAnchors[i];
        o.segmentIds.assign(orderSegments.begin() + static_cast<ptrdiff_t>(orderOffset),
                            orderSegments.begin() + static_cast<ptrdiff_t>(orderOffset + static_cast<size_t>(count)));
        orderOffset += static_cast<size_t>(count);
        d.guides.anchorSegmentOrders.push_back(std::move(o));
    }
    if (orderOffset != orderSegments.size())
        throw std::runtime_error("Retopo order segments have trailing elements.");

    const auto supCounts = ReadAttrRequired(scene, ctx, primPath, "suppressed:counts", CLAY_VAL_INT32_ARRAY).As<std::vector<int32_t>>();
    const auto supAnchors = ReadAttrRequired(scene, ctx, primPath, "suppressed:anchors", CLAY_VAL_INT32_ARRAY).As<std::vector<int32_t>>();
    size_t supOffset = 0;
    d.guides.suppressedPatchAnchorCycles.reserve(supCounts.size());
    for (size_t i = 0; i < supCounts.size(); ++i) {
        const int count = supCounts[i];
        if (count < 1 || static_cast<size_t>(count) > supAnchors.size() - supOffset)
            throw std::runtime_error("Invalid Retopo suppressed cycle count.");
        std::vector<int> cycle(supAnchors.begin() + static_cast<ptrdiff_t>(supOffset),
                               supAnchors.begin() + static_cast<ptrdiff_t>(supOffset + static_cast<size_t>(count)));
        supOffset += static_cast<size_t>(count);
        d.guides.suppressedPatchAnchorCycles.push_back(std::move(cycle));
    }
    if (supOffset != supAnchors.size())
        throw std::runtime_error("Retopo suppressed anchors have trailing elements.");

    VariantValue cappedV;
    if (TryReadAttrOptional(scene, ctx, primPath, "cappedLoopIds", CLAY_VAL_INT32_ARRAY, cappedV)) {
        const auto& capped = cappedV.As<std::vector<int32_t>>();
        d.guides.cappedLoopIds.assign(capped.begin(), capped.end());
    }

    ValidateRetopoDefinition(d);
    d.meshSettings.edgeLength = d.settings.sampleSpacing;
    return d;
}

} // namespace clay::retopo
