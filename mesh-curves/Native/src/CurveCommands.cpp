#include "CurveCommands.h"

#include "CurveMath.h"
#include "CurveOperations.h"

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace clay::curves {
namespace {

using clay::ext::CommandOutcome;
using clay::ext::CommandRegistry;
using clay::ext::CommandSpec;
using clay::ext::HostContext;
using clay::ext::Json;
using clay::ext::MeshEdit;
using clay::ext::MeshEditSession;
using clay::ext::MeshPositionsData;
using clay::ext::Result;
using clay::ext::Scene;
using clay::ext::Selection;
using clay::ext::UndoGroupScope;
namespace schema = clay::ext::schema;

constexpr size_t kMaxControlPoints = 16384u;
constexpr int64_t kInt32Max = static_cast<int64_t>(std::numeric_limits<int32_t>::max());

CommandOutcome FailCurve(const CurveError& err) {
    return CommandOutcome::Fail(err.message, err.code, err.path);
}

CommandOutcome StructuredFail(std::string code, std::string path, std::string message) {
    return CommandOutcome::Fail(std::move(message), std::move(code), std::move(path));
}

CommandOutcome OkWithCanonical(const Json& data,
                               const Json& canonical,
                               std::vector<uint8_t> undoPayload = {}) {
    const ClayCommandUndoMode mode = undoPayload.empty()
        ? CLAY_CMD_UNDO_HOST_ONLY
        : CLAY_CMD_UNDO_HOST_THEN_PLUGIN;
    CommandOutcome out = CommandOutcome::OkJson(data, std::move(undoPayload), mode);
    out.canonicalParamsJson = canonical.Dump();
    return out;
}

std::string ChildPath(std::string_view base, std::string_view key) {
    std::string out(base);
    out.push_back('/');
    out.append(key);
    return out;
}

std::string IndexPath(std::string_view base, size_t index) {
    std::string out(base);
    out.push_back('/');
    out += std::to_string(index);
    return out;
}

std::string LeafNameOf(std::string_view path) {
    const size_t slash = path.find_last_of('/');
    return slash == std::string_view::npos ? std::string(path) : std::string(path.substr(slash + 1u));
}

Json SchemaNull() {
    return Json::Object({{"type", "null"}});
}

Json SchemaConstString(const char* value) {
    return Json::Object({{"type", "string"}, {"const", value}});
}

Json SchemaOneOf(std::initializer_list<Json> variants) {
    Json arr = Json::Array();
    for (const Json& v : variants) arr.Push(v);
    return Json::Object({{"oneOf", std::move(arr)}});
}

Json Vec3ToJson(Vec3 v) {
    Json arr = Json::Array();
    arr.Push(static_cast<double>(v.x));
    arr.Push(static_cast<double>(v.y));
    arr.Push(static_cast<double>(v.z));
    return arr;
}

Json PointsToJson(const std::vector<Vec3>& points,
                  size_t begin = 0u,
                  size_t end = std::numeric_limits<size_t>::max()) {
    end = std::min(end, points.size());
    begin = std::min(begin, end);
    Json arr = Json::Array();
    for (size_t i = begin; i < end; ++i)
        arr.Push(Vec3ToJson(points[i]));
    return arr;
}

Json FloatsToJson(const std::vector<float>& values,
                  size_t begin = 0u,
                  size_t end = std::numeric_limits<size_t>::max()) {
    end = std::min(end, values.size());
    begin = std::min(begin, end);
    Json arr = Json::Array();
    for (size_t i = begin; i < end; ++i)
        arr.Push(static_cast<double>(values[i]));
    return arr;
}

Json Mat4ToJson(const Mat4& mat) {
    Json arr = Json::Array();
    for (float f : mat.m)
        arr.Push(static_cast<double>(f));
    return arr;
}

Json CountsToJson(const std::vector<int32_t>& counts) {
    Json arr = Json::Array();
    for (int32_t c : counts)
        arr.Push(static_cast<int64_t>(c));
    return arr;
}

Json IntsToJson(const std::vector<int>& values) {
    Json arr = Json::Array();
    for (int v : values)
        arr.Push(static_cast<int64_t>(v));
    return arr;
}

Json UIntsToJson(const std::vector<uint32_t>& values) {
    Json arr = Json::Array();
    for (uint32_t v : values)
        arr.Push(static_cast<int64_t>(v));
    return arr;
}

Json StringsToJson(const std::vector<std::string>& values) {
    Json arr = Json::Array();
    for (const std::string& s : values)
        arr.Push(s);
    return arr;
}

const char* InterpolationName(InterpolationType type) noexcept {
    switch (type) {
        case InterpolationType::Linear: return "Linear";
        case InterpolationType::NativeBezier: return "Bezier";
        case InterpolationType::CatmullRom:
        case InterpolationType::NativeBspline:
        default: return "CatmullRom";
    }
}

bool ParseInterpolationString(std::string_view text, InterpolationType& out) noexcept {
    if (text == "CatmullRom") { out = InterpolationType::CatmullRom; return true; }
    if (text == "Linear") { out = InterpolationType::Linear; return true; }
    if (text == "Bezier") { out = InterpolationType::NativeBezier; return true; }
    return false;
}

const char* SamplingModeName(CurveRailSamplingMode mode) noexcept {
    switch (mode) {
        case CurveRailSamplingMode::ControlPoints: return "controlPoints";
        case CurveRailSamplingMode::UniformArcLength: return "uniformCount";
        case CurveRailSamplingMode::MaxSegmentLength: return "maxSegmentLength";
    }
    return "controlPoints";
}

const char* ResampleModeName(CurveResampleMode mode) noexcept {
    switch (mode) {
        case CurveResampleMode::None: return "none";
        case CurveResampleMode::Count: return "count";
        case CurveResampleMode::Density: return "density";
    }
    return "none";
}

std::string CurveRevisionString(const CurveStateData& curve) {
    std::vector<Vec3> worldPts;
    worldPts.reserve(curve.controlPoints.size());
    for (Vec3 p : curve.controlPoints)
        worldPts.push_back(curve.worldTransform.TransformPoint(p));
    return curve.ComputeStateRevision() + ":" +
           ComputeCurveRailValueHash(worldPts, curve.interpolation, curve.closed);
}

bool ExactKeys(const Json& obj,
               std::string_view path,
               std::initializer_list<std::string_view> allowed,
               CurveError& outErr) {
    if (!obj.IsObject()) {
        outErr = {"invalid_type", std::string(path), "Expected object."};
        return false;
    }
    std::set<std::string_view> names(allowed.begin(), allowed.end());
    for (const auto& [k, ignored] : obj.AsObject()) {
        (void)ignored;
        if (!names.contains(k)) {
            outErr = {"unknown_property", ChildPath(path, k),
                      "Property is not declared by this exact argument shape."};
            return false;
        }
    }
    return true;
}

bool ParseArgsObject(std::string_view argsJson, Json& out, CurveError& outErr) {
    if (argsJson.empty()) {
        out = Json::Object();
        return true;
    }
    std::string parseErr;
    Json parsed;
    if (!Json::Parse(argsJson, parsed, &parseErr) || !parsed.IsObject()) {
        outErr = {"invalid_arguments", "",
                  !parseErr.empty()
                      ? parseErr
                      : "Command arguments must be a JSON object."};
        return false;
    }
    out = std::move(parsed);
    return true;
}

bool DecodeString(const Json& v, std::string_view path, std::string& out, CurveError& err) {
    if (!v.IsString()) {
        err = {"invalid_type", std::string(path), "Expected string."};
        return false;
    }
    out = v.AsString();
    return true;
}

bool DecodeBool(const Json& v, std::string_view path, bool& out, CurveError& err) {
    if (!v.IsBool()) {
        err = {"invalid_type", std::string(path), "Expected boolean."};
        return false;
    }
    out = v.AsBool();
    return true;
}

bool DecodeFloat(const Json& v, std::string_view path, float& out, CurveError& err) {
    if (!v.IsNumber()) {
        err = {"invalid_type", std::string(path), "Expected finite number."};
        return false;
    }
    const double d = v.AsDouble();
    if (!std::isfinite(d)) {
        err = {"invalid_type", std::string(path), "Expected finite number."};
        return false;
    }
    out = static_cast<float>(d);
    if (!std::isfinite(out)) {
        err = {"invalid_value", std::string(path), "Number overflows float."};
        return false;
    }
    return true;
}

bool DecodeInt(const Json& v, std::string_view path, int& out, CurveError& err) {
    if (!v.IsNumber()) {
        err = {"invalid_type", std::string(path), "Expected integer."};
        return false;
    }
    if (v.IsInt()) {
        const int64_t val = v.AsInt();
        if (val < static_cast<int64_t>(std::numeric_limits<int>::min()) ||
            val > static_cast<int64_t>(std::numeric_limits<int>::max())) {
            err = {"invalid_type", std::string(path), "Expected integer."};
            return false;
        }
        out = static_cast<int>(val);
        return true;
    }
    const double d = v.AsDouble();
    if (!std::isfinite(d) || std::floor(d) != d ||
        d < static_cast<double>(std::numeric_limits<int>::min()) ||
        d > static_cast<double>(std::numeric_limits<int>::max())) {
        err = {"invalid_type", std::string(path), "Expected integer."};
        return false;
    }
    out = static_cast<int>(d);
    return true;
}

bool DecodeSizeT(const Json& v, std::string_view path, size_t& out, CurveError& err) {
    if (!v.IsNumber()) {
        err = {"invalid_type", std::string(path), "Expected non-negative integer."};
        return false;
    }
    if (v.IsInt()) {
        const int64_t val = v.AsInt();
        if (val < 0 || val > schema::kJsonSafeIntMax) {
            err = {"invalid_type", std::string(path), "Expected non-negative integer."};
            return false;
        }
        out = static_cast<size_t>(val);
        return true;
    }
    const double d = v.AsDouble();
    if (!std::isfinite(d) || std::floor(d) != d ||
        d < 0.0 || d > static_cast<double>(schema::kJsonSafeIntMax)) {
        err = {"invalid_type", std::string(path), "Expected non-negative integer."};
        return false;
    }
    out = static_cast<size_t>(d);
    return true;
}

bool DecodeUInt32(const Json& v, std::string_view path, uint32_t& out, CurveError& err) {
    if (!v.IsNumber()) {
        err = {"invalid_type", std::string(path), "Expected unsigned integer."};
        return false;
    }
    if (v.IsInt()) {
        const int64_t val = v.AsInt();
        if (val < 0 || val > static_cast<int64_t>(std::numeric_limits<uint32_t>::max())) {
            err = {"invalid_type", std::string(path), "Expected unsigned integer."};
            return false;
        }
        out = static_cast<uint32_t>(val);
        return true;
    }
    const double d = v.AsDouble();
    if (!std::isfinite(d) || std::floor(d) != d ||
        d < 0.0 || d > static_cast<double>(std::numeric_limits<uint32_t>::max())) {
        err = {"invalid_type", std::string(path), "Expected unsigned integer."};
        return false;
    }
    out = static_cast<uint32_t>(d);
    return true;
}

bool DecodeVec3(const Json& v, std::string_view path, Vec3& out, CurveError& err) {
    if (!v.IsArray() || v.AsArray().size() != 3u) {
        err = {"invalid_type", std::string(path), "Expected 3-element number array."};
        return false;
    }
    const auto& arr = v.AsArray();
    if (!DecodeFloat(arr[0], IndexPath(path, 0u), out.x, err) ||
        !DecodeFloat(arr[1], IndexPath(path, 1u), out.y, err) ||
        !DecodeFloat(arr[2], IndexPath(path, 2u), out.z, err)) {
        return false;
    }
    return true;
}

bool DecodeVec3Array(const Json& v, std::string_view path, std::vector<Vec3>& out, CurveError& err) {
    if (!v.IsArray()) {
        err = {"invalid_type", std::string(path), "Expected array."};
        return false;
    }
    const auto& arr = v.AsArray();
    out.clear();
    out.reserve(arr.size());
    for (size_t i = 0; i < arr.size(); ++i) {
        Vec3 pt;
        if (!DecodeVec3(arr[i], IndexPath(path, i), pt, err))
            return false;
        out.push_back(pt);
    }
    return true;
}

bool DecodeInterpolationField(const Json& v, std::string_view path, InterpolationType& out, CurveError& err) {
    std::string s;
    if (!DecodeString(v, path, s, err))
        return false;
    if (!ParseInterpolationString(s, out)) {
        err = {"invalid_enum", std::string(path),
               "Expected one of CatmullRom, Linear, Bezier."};
        return false;
    }
    return true;
}

bool DecodeSamplingPolicy(const Json& v,
                          std::string_view path,
                          CurveRailSamplingPolicy& out,
                          CurveError& err) {
    if (!v.IsObject()) {
        err = {"invalid_type", std::string(path), "Expected object."};
        return false;
    }
    const Json* modeVal = v.Get("mode");
    if (!modeVal) {
        err = {"missing_required_property", ChildPath(path, "mode"), "Missing required property 'mode'."};
        return false;
    }
    std::string mode;
    if (!DecodeString(*modeVal, ChildPath(path, "mode"), mode, err))
        return false;
    if (mode == "controlPoints") {
        if (!ExactKeys(v, path, {"mode", "maxSamples"}, err))
            return false;
        out.mode = CurveRailSamplingMode::ControlPoints;
    } else if (mode == "uniformCount") {
        if (!ExactKeys(v, path, {"mode", "count", "maxSamples"}, err))
            return false;
        const Json* countVal = v.Get("count");
        if (!countVal) {
            err = {"missing_required_property", ChildPath(path, "count"), "Missing required property 'count'."};
            return false;
        }
        if (!DecodeSizeT(*countVal, ChildPath(path, "count"), out.count, err))
            return false;
        out.mode = CurveRailSamplingMode::UniformArcLength;
    } else if (mode == "maxSegmentLength") {
        if (!ExactKeys(v, path, {"mode", "maxSegmentLength", "maxSamples"}, err))
            return false;
        const Json* mslVal = v.Get("maxSegmentLength");
        if (!mslVal) {
            err = {"missing_required_property", ChildPath(path, "maxSegmentLength"),
                   "Missing required property 'maxSegmentLength'."};
            return false;
        }
        if (!DecodeFloat(*mslVal, ChildPath(path, "maxSegmentLength"), out.maxSegmentLength, err))
            return false;
        out.mode = CurveRailSamplingMode::MaxSegmentLength;
    } else {
        err = {"invalid_enum", ChildPath(path, "mode"), "Unknown curve sampling mode."};
        return false;
    }

    out.maxSamples = kMaxCurveRailSamples;
    if (const Json* maxVal = v.Get("maxSamples")) {
        if (!DecodeSizeT(*maxVal, ChildPath(path, "maxSamples"), out.maxSamples, err))
            return false;
    }
    if (out.maxSamples < 2u || out.maxSamples > kMaxCurveRailSamples) {
        err = {"number_out_of_range", ChildPath(path, "maxSamples"),
               "maxSamples must be between 2 and 16384."};
        return false;
    }
    if (out.mode == CurveRailSamplingMode::UniformArcLength &&
        (out.count < 2u || out.count > out.maxSamples)) {
        err = {"number_out_of_range", ChildPath(path, "count"),
               "count must be between 2 and maxSamples."};
        return false;
    }
    if (out.mode == CurveRailSamplingMode::MaxSegmentLength &&
        (!std::isfinite(out.maxSegmentLength) || out.maxSegmentLength <= 0.0f)) {
        err = {"invalid_value", ChildPath(path, "maxSegmentLength"),
               "maxSegmentLength must be positive and finite."};
        return false;
    }
    return true;
}

bool DecodeResampleOptions(const Json& v,
                           std::string_view path,
                           CurveResampleOptions& out,
                           CurveError& err) {
    if (!v.IsObject()) {
        err = {"invalid_type", std::string(path), "Expected object."};
        return false;
    }
    const Json* modeVal = v.Get("mode");
    if (!modeVal) {
        err = {"missing_required_property", ChildPath(path, "mode"), "Missing required property 'mode'."};
        return false;
    }
    std::string mode;
    if (!DecodeString(*modeVal, ChildPath(path, "mode"), mode, err))
        return false;
    if (mode == "none") {
        if (!ExactKeys(v, path, {"mode"}, err))
            return false;
        out.mode = CurveResampleMode::None;
    } else if (mode == "count") {
        if (!ExactKeys(v, path, {"mode", "count"}, err))
            return false;
        const Json* countVal = v.Get("count");
        if (!countVal) {
            err = {"missing_required_property", ChildPath(path, "count"), "Missing required property 'count'."};
            return false;
        }
        if (!DecodeSizeT(*countVal, ChildPath(path, "count"), out.count, err))
            return false;
        out.mode = CurveResampleMode::Count;
        if (out.count < 2u || out.count > kMaxCurveRailSamples) {
            err = {"number_out_of_range", ChildPath(path, "count"),
                   "Count must be between 2 and 16384."};
            return false;
        }
    } else if (mode == "density") {
        if (!ExactKeys(v, path, {"mode", "density"}, err))
            return false;
        const Json* densityVal = v.Get("density");
        if (!densityVal) {
            err = {"missing_required_property", ChildPath(path, "density"), "Missing required property 'density'."};
            return false;
        }
        if (!DecodeFloat(*densityVal, ChildPath(path, "density"), out.density, err))
            return false;
        out.mode = CurveResampleMode::Density;
        if (!std::isfinite(out.density) || out.density <= 0.0f) {
            err = {"invalid_value", ChildPath(path, "density"),
                   "Density must be positive and finite."};
            return false;
        }
    } else {
        err = {"invalid_enum", ChildPath(path, "mode"), "Unknown curve resample mode."};
        return false;
    }
    return true;
}

Json CurveIdSchema() {
    return schema::PrimPath("Absolute USD prim path of a CurveObject.");
}

Json SamplingSchema() {
    const Json maxSamples = schema::Int(
        2, static_cast<int64_t>(kMaxCurveRailSamples),
        "Hard upper bound for the resolved sample count.");
    return SchemaOneOf({
        schema::Object({
            {"mode", SchemaConstString("controlPoints")},
            {"maxSamples", maxSamples},
        }, {"mode"}),
        schema::Object({
            {"mode", SchemaConstString("uniformCount")},
            {"count", schema::Int(
                2, static_cast<int64_t>(kMaxCurveRailSamples),
                "Exact arc-length-spaced sample count.")},
            {"maxSamples", maxSamples},
        }, {"mode", "count"}),
        schema::Object({
            {"mode", SchemaConstString("maxSegmentLength")},
            {"maxSegmentLength", schema::Number(
                std::numeric_limits<double>::min(), std::nullopt,
                "Maximum stage-unit chord length.")},
            {"maxSamples", maxSamples},
        }, {"mode", "maxSegmentLength"}),
    });
}

Json SamplingToJson(const CurveRailSamplingPolicy& sampling) {
    Json obj = Json::Object({
        {"mode", Json(SamplingModeName(sampling.mode))},
        {"maxSamples", Json(static_cast<int64_t>(sampling.maxSamples))},
    });
    if (sampling.mode == CurveRailSamplingMode::UniformArcLength) {
        obj.Set("count", Json(static_cast<int64_t>(sampling.count)));
    } else if (sampling.mode == CurveRailSamplingMode::MaxSegmentLength) {
        obj.Set("maxSegmentLength", Json(static_cast<double>(sampling.maxSegmentLength)));
    }
    return obj;
}

Json ResampleOptionsToJson(const CurveResampleOptions& options) {
    Json obj = Json::Object({
        {"mode", Json(ResampleModeName(options.mode))},
    });
    if (options.mode == CurveResampleMode::Count)
        obj.Set("count", Json(static_cast<int64_t>(options.count)));
    else if (options.mode == CurveResampleMode::Density)
        obj.Set("density", Json(static_cast<double>(options.density)));
    return obj;
}

std::vector<uint8_t> EncodePayloadBytes(const Json& obj) {
    const std::string text = obj.Dump();
    return std::vector<uint8_t>(text.begin(), text.end());
}

bool DecodeSelectionPayload(std::span<const uint8_t> bytes, Json& out) {
    if (bytes.empty()) return false;
    const std::string_view text(reinterpret_cast<const char*>(bytes.data()), bytes.size());
    Json parsed;
    if (!Json::Parse(text, parsed) || !parsed.IsObject()) return false;
    out = std::move(parsed);
    return true;
}

Result<void> RestoreClearedVertexSelection(const HostContext& host,
                                           ClayCommandContext* ctx,
                                           std::span<const uint8_t> payload,
                                           bool isRedo) {
    Json doc;
    if (!DecodeSelectionPayload(payload, doc)) return Result<void>::Success();
    const Json* primVal = doc.Get("clearedVertsPrim");
    const Json* vertsVal = doc.Get("clearedVerts");
    if (!primVal || !primVal->IsString() || !vertsVal || !vertsVal->IsArray())
        return Result<void>::Success();
    const std::string primPath = primVal->AsString();
    Selection sel(host);
    if (!sel) return Result<void>::Success();
    if (isRedo) {
        if (sel.ActiveObject(ctx) == primPath)
            sel.SetSelectedComponents(CLAY_SELECT_VERTEX, {}, CLAY_SEL_OP_REPLACE, primPath.c_str(), ctx);
    } else {
        std::vector<uint32_t> verts;
        const auto& arr = vertsVal->AsArray();
        verts.reserve(arr.size());
        for (const Json& item : arr) {
            if (item.IsNumber() && item.AsDouble() >= 0.0)
                verts.push_back(static_cast<uint32_t>(item.AsInt()));
        }
        sel.SetSelectedComponents(CLAY_SELECT_VERTEX, verts, CLAY_SEL_OP_REPLACE, primPath.c_str(), ctx);
    }
    return Result<void>::Success();
}

bool ApplyCurveStateEdit(const HostContext& host,
                         ClayCommandContext* ctx,
                         const std::string& curveId,
                         const std::optional<std::string>& expectedRevision,
                         std::vector<Vec3> localPoints,
                         InterpolationType interpolation,
                         bool closed,
                         const char* undoLabel,
                         bool& outChanged,
                         std::string& outRevision,
                         std::vector<uint8_t>& outUndoPayload,
                         CurveError& outErr) {
    outChanged = false;
    outRevision.clear();
    outUndoPayload.clear();

    if (localPoints.size() < 2u || localPoints.size() > kMaxControlPoints) {
        outErr = {"array_size_out_of_range", "/localControlPoints",
                  "Curve control points must contain between 2 and 16384 values."};
        return false;
    }
    if (!ValidateCurveTopology(localPoints.size(), interpolation, closed)) {
        outErr = {"invalid_state", "/closed",
                  "Invalid curve topology: Bezier requires 3*n+1 open CVs or 3*n periodic CVs (at least one span)."};
        return false;
    }

    Scene scene(host);
    if (!scene) {
        outErr = {"unavailable_dependency", "/id", "No USD stage is available."};
        return false;
    }

    CurveStateData curve;
    bool primExists = false;
    bool isCurve = false;
    if (!ReadCurveFromScene(host, ctx, curveId, curve, &primExists, &isCurve) ||
        !curve.HasEditableControlPoints()) {
        outErr = {"unknown_target", "/id", "CurveObject not found: " + curveId};
        return false;
    }
    if (curve.curveVertexCounts.size() > 1u) {
        outErr = {"incompatible_curve", "/id",
                  "Only one-spline CurveObjects can be edited as a managed curve."};
        return false;
    }

    const std::string beforeRevision = CurveRevisionString(curve);
    if (expectedRevision && *expectedRevision != beforeRevision) {
        outErr = {"stale_revision", "/expectedRevision",
                  "CurveObject changed after the caller observed it."};
        return false;
    }

    const bool changed =
        curve.controlPoints != localPoints ||
        curve.interpolation != interpolation ||
        curve.closed != closed;
    const bool topologyChanged =
        curve.controlPoints.size() != localPoints.size() ||
        curve.interpolation != interpolation ||
        curve.closed != closed;

    if (changed) {
        if (!PreflightCurveEditSite(host, ctx, curveId, topologyChanged, "/id", outErr))
            return false;

        auto undoBatch = scene.BeginUndoGroup(ctx, undoLabel);
        CurveStateData next = curve;
        next.controlPoints = std::move(localPoints);
        next.curveVertexCounts = {static_cast<int32_t>(next.controlPoints.size())};
        next.interpolation = interpolation;
        next.closed = closed;
        next.pinned = false;
        next.endpointGuides.clear();

        std::string writeErr;
        if (!WriteCurveToScene(host, ctx, curveId, next, &writeErr)) {
            outErr = {"internal_failure", "/localControlPoints",
                      writeErr.empty() ? "Failed to write curve state." : writeErr};
            return false;
        }
        if (undoBatch && undoBatch->Active())
            (void)undoBatch->Commit();

        if (topologyChanged) {
            Selection sel(host);
            if (sel && sel.ActiveObject(ctx) == curveId) {
                const std::vector<uint32_t> prevVerts = sel.SelectedComponents(CLAY_SELECT_VERTEX, curveId.c_str(), ctx);
                if (!prevVerts.empty()) {
                    sel.SetSelectedComponents(CLAY_SELECT_VERTEX, {}, CLAY_SEL_OP_REPLACE, curveId.c_str(), ctx);
                    const Json payloadObj = Json::Object({
                        {"clearedVertsPrim", Json(curveId)},
                        {"clearedVerts", UIntsToJson(prevVerts)},
                    });
                    outUndoPayload = EncodePayloadBytes(payloadObj);
                }
            }
        }
        curve = std::move(next);
    }

    outChanged = changed;
    outRevision = CurveRevisionString(curve);
    return true;
}

bool ReadEditableCurve(const HostContext& host,
                       ClayCommandContext* ctx,
                       const std::string& id,
                       CurveStateData& outCurve) {
    if (!ReadCurveFromScene(host, ctx, id, outCurve))
        return false;
    return outCurve.HasEditableControlPoints();
}

// ----------------------------------------------------------------------------
// 1. curve.create
// ----------------------------------------------------------------------------
CommandSpec MakeCurveCreateSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "curve.create";
    spec.displayName = "Create Curve";
    spec.description = "Creates one curve from ordered world- or parent-local control points.";
    spec.category = "Curve";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isQuery = false;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.inputSchemaJson = schema::Object({
        {"points", schema::Array(schema::Vec3(), "Ordered control points in pointSpace.", 2, static_cast<int64_t>(kMaxControlPoints))},
        {"name", schema::String("Requested display name.", 1, 240)},
        {"id", CurveIdSchema()},
        {"parentId", CurveIdSchema()},
        {"pointSpace", schema::Enum({"world", "local"})},
        {"interpolation", schema::Enum({"CatmullRom", "Linear", "Bezier"})},
        {"closed", schema::Bool()},
    }, {"points"}).Dump();
    spec.resultSchemaJson = schema::Object({
        {"id", CurveIdSchema()},
        {"parentId", SchemaOneOf({SchemaNull(), CurveIdSchema()})},
    }, {"id", "parentId"}).Dump();
    spec.sampleInputJson = Json::Object({
        {"name", Json("RoadPath")},
        {"points", Json::Array({Vec3ToJson({0, 0, 0}), Vec3ToJson({10, 0, 0})})},
        {"interpolation", Json("CatmullRom")},
        {"closed", Json(false)},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"id", Json("/World/RoadPath")},
        {"parentId", Json::Null()},
    }).Dump();
    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        CurveError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailCurve(err);
        if (!ExactKeys(args, "", {"points", "name", "id", "parentId", "pointSpace", "interpolation", "closed"}, err))
            return FailCurve(err);

        const Json* ptsVal = args.Get("points");
        if (!ptsVal)
            return StructuredFail("missing_required_property", "/points", "Missing required property 'points'.");
        std::vector<Vec3> origPoints;
        if (!DecodeVec3Array(*ptsVal, "/points", origPoints, err))
            return FailCurve(err);
        if (origPoints.size() < 2u || origPoints.size() > kMaxControlPoints)
            return StructuredFail("array_size_out_of_range", "/points",
                                  "Curve points must contain between 2 and 16384 values.");

        std::string name = "Curve";
        if (const Json* v = args.Get("name")) {
            if (!DecodeString(*v, "/name", name, err)) return FailCurve(err);
        }
        std::optional<std::string> requestedId;
        if (const Json* v = args.Get("id")) {
            std::string s;
            if (!DecodeString(*v, "/id", s, err)) return FailCurve(err);
            requestedId = std::move(s);
        }
        std::string parentId;
        if (const Json* v = args.Get("parentId")) {
            if (!DecodeString(*v, "/parentId", parentId, err)) return FailCurve(err);
        }
        bool localSpace = false;
        if (const Json* v = args.Get("pointSpace")) {
            std::string ps;
            if (!DecodeString(*v, "/pointSpace", ps, err)) return FailCurve(err);
            if (ps == "local") localSpace = true;
            else if (ps != "world")
                return StructuredFail("invalid_enum", "/pointSpace", "pointSpace must be 'world' or 'local'.");
        }
        InterpolationType interp = InterpolationType::CatmullRom;
        if (const Json* v = args.Get("interpolation")) {
            if (!DecodeInterpolationField(*v, "/interpolation", interp, err)) return FailCurve(err);
        }
        bool closed = false;
        if (const Json* v = args.Get("closed")) {
            if (!DecodeBool(*v, "/closed", closed, err)) return FailCurve(err);
        }

        if (!ValidateCurveTopology(origPoints.size(), interp, closed)) {
            return StructuredFail(
                "invalid_state", "/closed",
                "Invalid curve topology: Bezier requires 3*n+1 open CVs or 3*n periodic CVs (at least one span).");
        }

        Scene scene(host);
        if (!scene)
            return CommandOutcome::Fail("No application context");

        std::vector<Vec3> pts = origPoints;
        if (!parentId.empty()) {
            if (!scene.FindPrim(ctx, parentId.c_str())) {
                if (scene.IsStageRootParent(ctx, parentId.c_str())) {
                    parentId.clear();
                } else {
                    return StructuredFail("unknown_target", "/parentId",
                                          "Curve parent was not found: " + parentId);
                }
            }
            if (!parentId.empty() && !localSpace) {
                Mat4 parentWorld = Mat4::Identity();
                if (auto mat = scene.GetWorldMatrix(ctx, parentId.c_str()))
                    parentWorld = *mat;
                const float det = Upper3x3Determinant(parentWorld);
                if (!std::isfinite(det) || std::fabs(det) <= 1.0e-10f) {
                    return StructuredFail("unsupported_transform", "/parentId",
                                          "Curve points cannot be solved through a singular parent transform.");
                }
                const Mat4 inv = parentWorld.Inverse();
                for (Vec3& p : pts) p = inv.TransformPoint(p);
            }
        }

        if (requestedId && !requestedId->empty()) {
            if (scene.FindPrim(ctx, requestedId->c_str()))
                return CommandOutcome::Fail("Object already exists: " + *requestedId);
        }

        std::string createBaseName = name;
        std::string effectiveParentId = parentId;
        if (requestedId && !requestedId->empty()) {
            const std::string leaf = LeafNameOf(*requestedId);
            if (!leaf.empty()) createBaseName = leaf;
            if (effectiveParentId.empty()) {
                const size_t slash = requestedId->find_last_of('/');
                if (slash != std::string::npos && slash > 0u) {
                    const std::string inferredParent = requestedId->substr(0u, slash);
                    if (inferredParent != "/World" && !scene.IsStageRootParent(ctx, inferredParent.c_str()))
                        effectiveParentId = inferredParent;
                }
            }
        }

        auto undoBatch = scene.BeginUndoGroup(ctx, ("Create " + name).c_str());
        auto created = scene.CreatePrim(
            ctx, "curve",
            effectiveParentId.empty() ? nullptr : effectiveParentId.c_str(),
            createBaseName.c_str());
        if (!created) {
            return CommandOutcome::Fail(created.Message().empty() ? "Failed to create curve." : created.Message());
        }
        const std::string createdId = *created;

        CurveStateData state;
        state.id = createdId;
        state.controlPoints = std::move(pts);
        state.curveVertexCounts = {static_cast<int32_t>(state.controlPoints.size())};
        state.interpolation = interp;
        state.closed = closed;
        std::string writeErr;
        if (!WriteCurveToScene(host, ctx, createdId, state, &writeErr))
            return CommandOutcome::Fail(writeErr.empty() ? "Failed to author curve points." : writeErr);

        if (undoBatch && undoBatch->Active())
            (void)undoBatch->Commit();

        Selection sel(host);
        if (sel) {
            const char* idPtr = createdId.c_str();
            sel.SetSelectedObjects(std::span<const char* const>(&idPtr, 1u), CLAY_SEL_OP_REPLACE, idPtr, ctx);
        }

        const std::string canonicalName = LeafNameOf(createdId).empty() ? name : LeafNameOf(createdId);
        Json canonical = Json::Object({
            {"id", Json(createdId)},
            {"name", Json(canonicalName)},
            {"points", PointsToJson(origPoints)},
            {"pointSpace", Json(localSpace ? "local" : "world")},
            {"interpolation", Json(InterpolationName(interp))},
            {"closed", Json(closed)},
        });
        if (!parentId.empty())
            canonical.Set("parentId", Json(parentId));

        const Json data = Json::Object({
            {"id", Json(createdId)},
            {"parentId", parentId.empty() ? Json::Null() : Json(parentId)},
        });
        return OkWithCanonical(data, canonical);
    };
    return spec;
}

// ----------------------------------------------------------------------------
// 2. curve.addPoint
// ----------------------------------------------------------------------------
CommandSpec MakeCurveAddPointSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "curve.addPoint";
    spec.displayName = "Curve Add Point";
    spec.description =
        "Inserts a world-space knot by index, or splits the curve at parameter. Bezier splits are exact when the position lies on the curve; an offset moves the new anchor and its handles.";
    spec.category = "Curve";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isQuery = false;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.inputSchemaJson = schema::Object({
        {"id", CurveIdSchema()},
        {"x", schema::Number(std::nullopt, std::nullopt, "World-space X in stage units.")},
        {"y", schema::Number(std::nullopt, std::nullopt, "World-space Y in stage units.")},
        {"z", schema::Number(std::nullopt, std::nullopt, "World-space Z in stage units.")},
        {"index", schema::Int(0, 16384, "Knot insertion index; omit to append. Cannot accompany parameter.")},
        {"parameter", schema::Number(0.0, 1.0, "Split parameter strictly inside (0,1); required for Bezier insertion. Existing knots are rejected.")},
    }, {"id", "x", "y", "z"}).Dump();
    spec.resultSchemaJson = schema::Object({
        {"id", CurveIdSchema()},
        {"index", schema::Int(0, 16384)},
    }, {"id", "index"}).Dump();
    spec.sampleInputJson = Json::Object({
        {"id", Json("/World/RoadPath")},
        {"x", Json(15.0)},
        {"y", Json(0.0)},
        {"z", Json(5.0)},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"id", Json("/World/RoadPath")},
        {"index", Json(static_cast<int64_t>(3))},
    }).Dump();
    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        CurveError err;
        if (!ParseArgsObject(argsJson, args, err)) return FailCurve(err);
        if (!ExactKeys(args, "", {"id", "x", "y", "z", "index", "parameter"}, err)) return FailCurve(err);

        std::string id;
        Vec3 worldPos{};
        const Json* idVal = args.Get("id");
        const Json* xVal = args.Get("x");
        const Json* yVal = args.Get("y");
        const Json* zVal = args.Get("z");
        if (!idVal) return StructuredFail("missing_required_property", "/id", "Missing required property 'id'.");
        if (!xVal) return StructuredFail("missing_required_property", "/x", "Missing required property 'x'.");
        if (!yVal) return StructuredFail("missing_required_property", "/y", "Missing required property 'y'.");
        if (!zVal) return StructuredFail("missing_required_property", "/z", "Missing required property 'z'.");
        if (!DecodeString(*idVal, "/id", id, err) ||
            !DecodeFloat(*xVal, "/x", worldPos.x, err) ||
            !DecodeFloat(*yVal, "/y", worldPos.y, err) ||
            !DecodeFloat(*zVal, "/z", worldPos.z, err)) {
            return FailCurve(err);
        }
        std::optional<int> optIndex;
        if (const Json* v = args.Get("index")) {
            int idx = 0;
            if (!DecodeInt(*v, "/index", idx, err)) return FailCurve(err);
            optIndex = idx;
        }
        std::optional<float> optParam;
        if (const Json* v = args.Get("parameter")) {
            float p = 0.0f;
            if (!DecodeFloat(*v, "/parameter", p, err)) return FailCurve(err);
            optParam = p;
        }

        CurveStateData curve;
        if (!ReadEditableCurve(host, ctx, id, curve))
            return CommandOutcome::Fail("CurveObject not found: " + id);
        if (curve.curveVertexCounts.size() > 1u)
            return StructuredFail("invalid_state", "/id", "Point insertion requires a single spline.");
        if (!curve.HasInvertibleTransform())
            return StructuredFail("unsupported_transform", "/id", "World-space curve edits require an invertible transform.");

        const int n = curve.ControlPointCount();
        if (n >= static_cast<int>(kMaxControlPoints))
            return StructuredFail("invalid_state", "/id", "Insertion exceeds the 16384 CV limit.");

        int insertIdx = std::clamp(optIndex.value_or(n), 0, n);
        std::vector<Vec3> pts;
        std::string planErr;
        if (optParam) {
            if (optIndex)
                return StructuredFail("invalid_argument", "/index", "Index and parameter are mutually exclusive.");
            if (!BuildCurveInsertionPlan(curve, *optParam, worldPos, pts, insertIdx, &planErr))
                return StructuredFail("invalid_state", "/parameter", planErr);
        } else {
            if (curve.interpolation == InterpolationType::NativeBezier)
                return StructuredFail("invalid_argument", "/parameter", "Bezier insertion requires a segment parameter.");
            const Vec3 localPos = curve.worldTransform.Inverse().TransformPoint(worldPos);
            pts = curve.controlPoints;
            pts.insert(pts.begin() + insertIdx, localPos);
        }

        bool changed = false;
        std::string revision;
        std::vector<uint8_t> undoPayload;
        if (!ApplyCurveStateEdit(host, ctx, id, std::nullopt, std::move(pts), curve.interpolation,
                                 curve.closed, "Curve Add Point", changed, revision, undoPayload, err)) {
            return FailCurve(err);
        }

        Json canonical = Json::Object({
            {"id", Json(id)},
            {"x", Json(static_cast<double>(worldPos.x))},
            {"y", Json(static_cast<double>(worldPos.y))},
            {"z", Json(static_cast<double>(worldPos.z))},
        });
        if (optParam) {
            canonical.Set("parameter", Json(static_cast<double>(*optParam)));
        } else {
            canonical.Set("index", Json(static_cast<int64_t>(insertIdx)));
        }
        const Json data = Json::Object({
            {"id", Json(id)},
            {"index", Json(static_cast<int64_t>(insertIdx))},
        });
        return OkWithCanonical(data, canonical, std::move(undoPayload));
    };
    spec.undo = [host](ClayCommandContext* ctx, std::span<const uint8_t> payload) -> Result<void> {
        return RestoreClearedVertexSelection(host, ctx, payload, false);
    };
    spec.redo = [host](ClayCommandContext* ctx, std::span<const uint8_t> payload) -> Result<void> {
        return RestoreClearedVertexSelection(host, ctx, payload, true);
    };
    return spec;
}

// ----------------------------------------------------------------------------
// 3. curve.close
// ----------------------------------------------------------------------------
CommandSpec MakeCurveCloseSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "curve.close";
    spec.displayName = "Close Curve";
    spec.description =
        "Merges an open spline's endpoints into a closed curve at the chosen target endpoint. Retains its position and joins the Bezier seam handles without a duplicate seam anchor.";
    spec.category = "Curve";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isQuery = false;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.inputSchemaJson = schema::Object({
        {"id", CurveIdSchema()},
        {"targetEndpoint", schema::Enum({"start", "end"}, "Endpoint whose position is retained; the other endpoint is merged into it.")},
        {"expectedRevision", schema::String("Optional optimistic-concurrency revision.", 1)},
    }, {"id", "targetEndpoint"}).Dump();
    spec.resultSchemaJson = schema::Object({
        {"changed", schema::Bool()},
        {"closed", schema::Bool()},
        {"controlPointCount", schema::Int(3, 16384, "Editable CV count including Bezier handles.")},
        {"anchorCount", schema::Int(1, 16384, "Anchor count excluding Bezier handles.")},
        {"seamPosition", schema::Vec3("Resolved world-space seam position.")},
    }, {"changed", "closed", "controlPointCount", "anchorCount", "seamPosition"}).Dump();
    spec.sampleInputJson = Json::Object({
        {"id", Json("/World/OpenPath")},
        {"targetEndpoint", Json("start")},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"changed", Json(true)},
        {"closed", Json(true)},
        {"controlPointCount", Json(static_cast<int64_t>(3))},
        {"anchorCount", Json(static_cast<int64_t>(3))},
        {"seamPosition", Vec3ToJson({0, 0, 0})},
    }).Dump();
    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        CurveError err;
        if (!ParseArgsObject(argsJson, args, err)) return FailCurve(err);
        if (!ExactKeys(args, "", {"id", "targetEndpoint", "expectedRevision"}, err)) return FailCurve(err);

        const Json* idVal = args.Get("id");
        const Json* targetVal = args.Get("targetEndpoint");
        if (!idVal) return StructuredFail("missing_required_property", "/id", "Missing required property 'id'.");
        if (!targetVal) return StructuredFail("missing_required_property", "/targetEndpoint", "Missing required property 'targetEndpoint'.");
        std::string id, targetEndpoint;
        if (!DecodeString(*idVal, "/id", id, err) ||
            !DecodeString(*targetVal, "/targetEndpoint", targetEndpoint, err)) {
            return FailCurve(err);
        }
        std::optional<std::string> expectedRev;
        if (const Json* v = args.Get("expectedRevision")) {
            std::string r;
            if (!DecodeString(*v, "/expectedRevision", r, err)) return FailCurve(err);
            expectedRev = std::move(r);
        }

        CurveStateData curve;
        if (!ReadEditableCurve(host, ctx, id, curve))
            return StructuredFail("unknown_target", "/id", "Editable curve not found: " + id);
        if (targetEndpoint != "start" && targetEndpoint != "end")
            return StructuredFail("invalid_argument", "/targetEndpoint", "Target endpoint must be start or end.");

        std::vector<Vec3> points;
        std::string planErr;
        const bool targetStart = targetEndpoint == "start";
        if (!BuildCurveClosurePlan(curve, targetStart, points, &planErr))
            return StructuredFail("invalid_state", "/id", planErr);

        const Vec3 seam = curve.worldTransform.TransformPoint(
            targetStart ? curve.controlPoints.front() : curve.controlPoints.back());
        const int count = static_cast<int>(points.size());
        const int anchors = curve.interpolation == InterpolationType::NativeBezier ? count / 3 : count;

        bool changed = false;
        std::string revision;
        std::vector<uint8_t> undoPayload;
        if (!ApplyCurveStateEdit(host, ctx, id, expectedRev, std::move(points), curve.interpolation,
                                 true, "Close Curve", changed, revision, undoPayload, err)) {
            return FailCurve(err);
        }

        Json canonical = Json::Object({
            {"id", Json(id)},
            {"targetEndpoint", Json(targetEndpoint)},
        });
        if (expectedRev)
            canonical.Set("expectedRevision", Json(*expectedRev));

        const Json data = Json::Object({
            {"changed", Json(true)},
            {"closed", Json(true)},
            {"controlPointCount", Json(static_cast<int64_t>(count))},
            {"anchorCount", Json(static_cast<int64_t>(anchors))},
            {"seamPosition", Vec3ToJson(seam)},
        });
        return OkWithCanonical(data, canonical, std::move(undoPayload));
    };
    spec.undo = [host](ClayCommandContext* ctx, std::span<const uint8_t> payload) -> Result<void> {
        return RestoreClearedVertexSelection(host, ctx, payload, false);
    };
    spec.redo = [host](ClayCommandContext* ctx, std::span<const uint8_t> payload) -> Result<void> {
        return RestoreClearedVertexSelection(host, ctx, payload, true);
    };
    return spec;
}

// ----------------------------------------------------------------------------
// 4. curve.removePoint
// ----------------------------------------------------------------------------
CommandSpec MakeCurveRemovePointSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "curve.removePoint";
    spec.displayName = "Curve Remove Point";
    spec.description =
        "Removes one knot or Bezier anchor (native CV index divisible by three), joining its spans and removing its two handles. Retains valid native topology.";
    spec.category = "Curve";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isQuery = false;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.inputSchemaJson = schema::Object({
        {"id", CurveIdSchema()},
        {"index", schema::Int(0, 16383)},
    }, {"id", "index"}).Dump();
    spec.resultSchemaJson = schema::Object({
        {"id", CurveIdSchema()},
        {"index", schema::Int(0, 16383)},
    }, {"id", "index"}).Dump();
    spec.sampleInputJson = Json::Object({
        {"id", Json("/World/RoadPath")},
        {"index", Json(static_cast<int64_t>(2))},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"id", Json("/World/RoadPath")},
        {"index", Json(static_cast<int64_t>(2))},
    }).Dump();
    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        CurveError err;
        if (!ParseArgsObject(argsJson, args, err)) return FailCurve(err);
        if (!ExactKeys(args, "", {"id", "index"}, err)) return FailCurve(err);

        const Json* idVal = args.Get("id");
        const Json* idxVal = args.Get("index");
        if (!idVal) return StructuredFail("missing_required_property", "/id", "Missing required property 'id'.");
        if (!idxVal) return StructuredFail("missing_required_property", "/index", "Missing required property 'index'.");
        std::string id;
        int index = 0;
        if (!DecodeString(*idVal, "/id", id, err) || !DecodeInt(*idxVal, "/index", index, err))
            return FailCurve(err);

        CurveStateData curve;
        if (!ReadEditableCurve(host, ctx, id, curve))
            return CommandOutcome::Fail("CurveObject not found: " + id);
        if (index < 0 || index >= curve.ControlPointCount())
            return CommandOutcome::Fail("Index out of range");

        std::vector<Vec3> points;
        std::string planErr;
        if (!BuildCurveRemovalPlan(curve, index, points, &planErr))
            return StructuredFail("invalid_state", "/index", planErr);

        bool changed = false;
        std::string revision;
        std::vector<uint8_t> undoPayload;
        if (!ApplyCurveStateEdit(host, ctx, id, std::nullopt, std::move(points), curve.interpolation,
                                 curve.closed, "Curve Remove Point", changed, revision, undoPayload, err)) {
            return FailCurve(err);
        }

        const Json canonical = Json::Object({
            {"id", Json(id)},
            {"index", Json(static_cast<int64_t>(index))},
        });
        const Json data = Json::Object({
            {"id", Json(id)},
            {"index", Json(static_cast<int64_t>(index))},
        });
        return OkWithCanonical(data, canonical, std::move(undoPayload));
    };
    spec.undo = [host](ClayCommandContext* ctx, std::span<const uint8_t> payload) -> Result<void> {
        return RestoreClearedVertexSelection(host, ctx, payload, false);
    };
    spec.redo = [host](ClayCommandContext* ctx, std::span<const uint8_t> payload) -> Result<void> {
        return RestoreClearedVertexSelection(host, ctx, payload, true);
    };
    return spec;
}

// ----------------------------------------------------------------------------
// 5. curve.setPoint
// ----------------------------------------------------------------------------
CommandSpec MakeCurveSetPointSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "curve.setPoint";
    spec.displayName = "Curve Set Point";
    spec.description = "Sets one curve control point to an explicit world-space position.";
    spec.category = "Curve";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isQuery = false;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.inputSchemaJson = schema::Object({
        {"id", CurveIdSchema()},
        {"index", schema::Int(0, 16383)},
        {"x", schema::Number()},
        {"y", schema::Number()},
        {"z", schema::Number()},
    }, {"id", "index", "x", "y", "z"}).Dump();
    spec.resultSchemaJson = schema::Object({
        {"id", CurveIdSchema()},
        {"index", schema::Int(0, 16383)},
    }, {"id", "index"}).Dump();
    spec.sampleInputJson = Json::Object({
        {"id", Json("/World/RoadPath")},
        {"index", Json(static_cast<int64_t>(1))},
        {"x", Json(5.0)},
        {"y", Json(2.0)},
        {"z", Json(0.0)},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"id", Json("/World/RoadPath")},
        {"index", Json(static_cast<int64_t>(1))},
    }).Dump();
    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        CurveError err;
        if (!ParseArgsObject(argsJson, args, err)) return FailCurve(err);
        if (!ExactKeys(args, "", {"id", "index", "x", "y", "z"}, err)) return FailCurve(err);

        std::string id;
        int index = 0;
        Vec3 pos{};
        const Json* idVal = args.Get("id");
        const Json* idxVal = args.Get("index");
        const Json* xVal = args.Get("x");
        const Json* yVal = args.Get("y");
        const Json* zVal = args.Get("z");
        if (!idVal) return StructuredFail("missing_required_property", "/id", "Missing required property 'id'.");
        if (!idxVal) return StructuredFail("missing_required_property", "/index", "Missing required property 'index'.");
        if (!xVal) return StructuredFail("missing_required_property", "/x", "Missing required property 'x'.");
        if (!yVal) return StructuredFail("missing_required_property", "/y", "Missing required property 'y'.");
        if (!zVal) return StructuredFail("missing_required_property", "/z", "Missing required property 'z'.");
        if (!DecodeString(*idVal, "/id", id, err) ||
            !DecodeInt(*idxVal, "/index", index, err) ||
            !DecodeFloat(*xVal, "/x", pos.x, err) ||
            !DecodeFloat(*yVal, "/y", pos.y, err) ||
            !DecodeFloat(*zVal, "/z", pos.z, err)) {
            return FailCurve(err);
        }

        Scene scene(host);
        CurveStateData curve;
        if (!ReadEditableCurve(host, ctx, id, curve))
            return CommandOutcome::Fail("CurveObject not found: " + id);
        if (index < 0 || index >= curve.ControlPointCount())
            return CommandOutcome::Fail("Index out of range");
        if (!curve.HasInvertibleTransform())
            return StructuredFail("unsupported_transform", "/id", "World-space curve edits require an invertible transform.");

        const Vec3 newLocal = curve.worldTransform.Inverse().TransformPoint(pos);
        const bool changed = curve.controlPoints[static_cast<size_t>(index)] != newLocal;
        if (changed) {
            if (!PreflightCurveEditSite(host, ctx, id, false, "/id", err))
                return FailCurve(err);
            auto undoBatch = scene.BeginUndoGroup(ctx, "Curve Set Point");
            curve.controlPoints[static_cast<size_t>(index)] = newLocal;
            if (curve.HasManagedInterpolation())
                curve.endpointGuides.clear();
            std::string writeErr;
            if (!WriteCurveToScene(host, ctx, id, curve, &writeErr))
                return CommandOutcome::Fail(writeErr.empty() ? "Failed to write curve point." : writeErr);
            if (undoBatch && undoBatch->Active())
                (void)undoBatch->Commit();
        }

        const Json canonical = Json::Object({
            {"id", Json(id)},
            {"index", Json(static_cast<int64_t>(index))},
            {"x", Json(static_cast<double>(pos.x))},
            {"y", Json(static_cast<double>(pos.y))},
            {"z", Json(static_cast<double>(pos.z))},
        });
        const Json data = Json::Object({
            {"id", Json(id)},
            {"index", Json(static_cast<int64_t>(index))},
        });
        return OkWithCanonical(data, canonical);
    };
    return spec;
}

// ----------------------------------------------------------------------------
// 6. curve.setPoints
// ----------------------------------------------------------------------------
CommandSpec MakeCurveSetPointsSpec(const HostContext& host) {
    const Json pointUpdateSchema = schema::Object({
        {"index", schema::Int(0, 16383, "Zero-based control-point index.")},
        {"position", schema::Vec3("Explicit world-space position in current stage units.")},
    }, {"index", "position"});

    CommandSpec spec;
    spec.id = "curve.setPoints";
    spec.displayName = "Set Curve Points";
    spec.description = "Sets an ordered batch of curve control points to explicit world-space positions.";
    spec.category = "Curve";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isQuery = false;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.inputSchemaJson = schema::Object({
        {"id", CurveIdSchema()},
        {"points", schema::Array(pointUpdateSchema, "Ordered control-point updates; duplicate indices are rejected.", 1, 4096)},
    }, {"id", "points"}).Dump();
    spec.resultSchemaJson = schema::Object({
        {"id", CurveIdSchema()},
        {"changed", schema::Bool()},
        {"indices", schema::Array(schema::Int(0, 16383), "Updated control-point indices in request order.")},
    }, {"id", "changed", "indices"}).Dump();
    spec.sampleInputJson = Json::Object({
        {"id", Json("/World/RoadPath")},
        {"points", Json::Array({
            Json::Object({{"index", Json(static_cast<int64_t>(1))}, {"position", Vec3ToJson({5, 2, 0})}}),
            Json::Object({{"index", Json(static_cast<int64_t>(2))}, {"position", Vec3ToJson({10, 1, 0})}}),
        })},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"id", Json("/World/RoadPath")},
        {"changed", Json(true)},
        {"indices", Json::Array({Json(static_cast<int64_t>(1)), Json(static_cast<int64_t>(2))})},
    }).Dump();
    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        CurveError err;
        if (!ParseArgsObject(argsJson, args, err)) return FailCurve(err);
        if (!ExactKeys(args, "", {"id", "points"}, err)) return FailCurve(err);

        const Json* idVal = args.Get("id");
        const Json* ptsVal = args.Get("points");
        if (!idVal) return StructuredFail("missing_required_property", "/id", "Missing required property 'id'.");
        if (!ptsVal) return StructuredFail("missing_required_property", "/points", "Missing required property 'points'.");
        std::string id;
        if (!DecodeString(*idVal, "/id", id, err)) return FailCurve(err);
        if (!ptsVal->IsArray() || ptsVal->AsArray().empty() || ptsVal->AsArray().size() > 4096u) {
            return StructuredFail("array_size_out_of_range", "/points", "points must contain between 1 and 4096 entries.");
        }

        struct Update { int index = 0; Vec3 pos{}; };
        const auto& ptsArr = ptsVal->AsArray();
        std::vector<Update> updates;
        updates.reserve(ptsArr.size());
        for (size_t i = 0; i < ptsArr.size(); ++i) {
            const std::string itemPath = IndexPath("/points", i);
            const Json& entry = ptsArr[i];
            if (!ExactKeys(entry, itemPath, {"index", "position"}, err)) return FailCurve(err);
            const Json* iVal = entry.Get("index");
            const Json* pVal = entry.Get("position");
            if (!iVal) return StructuredFail("missing_required_property", ChildPath(itemPath, "index"), "Missing 'index'.");
            if (!pVal) return StructuredFail("missing_required_property", ChildPath(itemPath, "position"), "Missing 'position'.");
            Update u;
            if (!DecodeInt(*iVal, ChildPath(itemPath, "index"), u.index, err) ||
                !DecodeVec3(*pVal, ChildPath(itemPath, "position"), u.pos, err)) {
                return FailCurve(err);
            }
            updates.push_back(u);
        }

        Scene scene(host);
        if (!scene)
            return StructuredFail("unavailable_dependency", "/id", "No USD stage is available.");
        CurveStateData curve;
        if (!ReadEditableCurve(host, ctx, id, curve))
            return StructuredFail("unknown_target", "/id", "CurveObject not found: " + id);

        std::set<int> seen;
        for (size_t i = 0; i < updates.size(); ++i) {
            const int idx = updates[i].index;
            if (idx < 0 || idx >= curve.ControlPointCount()) {
                return StructuredFail("invalid_state", IndexPath("/points", i) + "/index",
                                      "Curve control-point index is out of range.");
            }
            if (!seen.insert(idx).second) {
                return StructuredFail("conflict", IndexPath("/points", i) + "/index",
                                      "Duplicate curve control-point indices are not allowed.");
            }
        }
        if (!PreflightCurveEditSite(host, ctx, id, false, "/id", err))
            return FailCurve(err);
        if (!curve.HasInvertibleTransform())
            return StructuredFail("unsupported_transform", "/id", "World-space curve edits require an invertible transform.");

        const Mat4 worldInv = curve.worldTransform.Inverse();
        std::vector<int> changedIndices;
        changedIndices.reserve(updates.size());
        for (const Update& u : updates) {
            const Vec3 newLocal = worldInv.TransformPoint(u.pos);
            if (curve.controlPoints[static_cast<size_t>(u.index)] != newLocal)
                changedIndices.push_back(u.index);
        }
        const bool changed = !changedIndices.empty();

        if (changed) {
            auto undoBatch = scene.BeginUndoGroup(ctx, "Set Curve Points");
            for (const Update& u : updates)
                curve.controlPoints[static_cast<size_t>(u.index)] = worldInv.TransformPoint(u.pos);
            if (curve.HasManagedInterpolation())
                curve.endpointGuides.clear();
            std::string writeErr;
            if (!WriteCurveToScene(host, ctx, id, curve, &writeErr)) {
                return StructuredFail("internal_failure", "/points",
                                      writeErr.empty() ? "Failed to write curve points." : writeErr);
            }
            if (undoBatch && undoBatch->Active())
                (void)undoBatch->Commit();
        }

        Json canonPts = Json::Array();
        for (const Update& u : updates) {
            canonPts.Push(Json::Object({
                {"index", Json(static_cast<int64_t>(u.index))},
                {"position", Vec3ToJson(u.pos)},
            }));
        }
        const Json canonical = Json::Object({
            {"id", Json(id)},
            {"points", std::move(canonPts)},
        });
        const Json data = Json::Object({
            {"id", Json(id)},
            {"changed", Json(changed)},
            {"indices", IntsToJson(changedIndices)},
        });
        return OkWithCanonical(data, canonical);
    };
    return spec;
}

// ----------------------------------------------------------------------------
// 7. curve.setState
// ----------------------------------------------------------------------------
CommandSpec MakeCurveSetStateSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "curve.setState";
    spec.displayName = "Set Curve State";
    spec.description = "Atomically replaces one single-spline curve's local points, interpolation, and wrap.";
    spec.category = "Curve";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isQuery = false;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.inputSchemaJson = schema::Object({
        {"id", CurveIdSchema()},
        {"expectedRevision", schema::String("Optional optimistic-concurrency revision.", 1)},
        {"localControlPoints", schema::Array(schema::Vec3(), "Complete ordered local-space control points.", 2, static_cast<int64_t>(kMaxControlPoints))},
        {"interpolation", schema::Enum({"Linear", "CatmullRom", "Bezier"})},
        {"closed", schema::Bool()},
    }, {"id", "localControlPoints", "interpolation", "closed"}).Dump();
    spec.resultSchemaJson = schema::Object({
        {"id", CurveIdSchema()},
        {"changed", schema::Bool()},
        {"revision", schema::String({}, 1)},
        {"controlPointCount", schema::Int(2, 16384)},
    }, {"id", "changed", "revision", "controlPointCount"}).Dump();
    spec.sampleInputJson = Json::Object({
        {"id", Json("/World/Profile")},
        {"localControlPoints", Json::Array({
            Vec3ToJson({0, 0, 0}), Vec3ToJson({1, 1, 0}), Vec3ToJson({2, 0, 0}),
        })},
        {"interpolation", Json("CatmullRom")},
        {"closed", Json(false)},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"id", Json("/World/Profile")},
        {"changed", Json(true)},
        {"revision", Json("revision")},
        {"controlPointCount", Json(static_cast<int64_t>(3))},
    }).Dump();
    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        CurveError err;
        if (!ParseArgsObject(argsJson, args, err)) return FailCurve(err);
        if (!ExactKeys(args, "", {"id", "expectedRevision", "localControlPoints", "interpolation", "closed"}, err))
            return FailCurve(err);

        const Json* idVal = args.Get("id");
        const Json* ptsVal = args.Get("localControlPoints");
        const Json* interpVal = args.Get("interpolation");
        const Json* closedVal = args.Get("closed");
        if (!idVal) return StructuredFail("missing_required_property", "/id", "Missing 'id'.");
        if (!ptsVal) return StructuredFail("missing_required_property", "/localControlPoints", "Missing 'localControlPoints'.");
        if (!interpVal) return StructuredFail("missing_required_property", "/interpolation", "Missing 'interpolation'.");
        if (!closedVal) return StructuredFail("missing_required_property", "/closed", "Missing 'closed'.");

        std::string id;
        std::vector<Vec3> localPoints;
        InterpolationType interp = InterpolationType::CatmullRom;
        bool closed = false;
        if (!DecodeString(*idVal, "/id", id, err) ||
            !DecodeVec3Array(*ptsVal, "/localControlPoints", localPoints, err) ||
            !DecodeInterpolationField(*interpVal, "/interpolation", interp, err) ||
            !DecodeBool(*closedVal, "/closed", closed, err)) {
            return FailCurve(err);
        }
        std::optional<std::string> expectedRev;
        if (const Json* v = args.Get("expectedRevision")) {
            std::string r;
            if (!DecodeString(*v, "/expectedRevision", r, err)) return FailCurve(err);
            expectedRev = std::move(r);
        }

        const std::vector<Vec3> canonPoints = localPoints;
        bool changed = false;
        std::string revision;
        std::vector<uint8_t> undoPayload;
        if (!ApplyCurveStateEdit(host, ctx, id, expectedRev, std::move(localPoints), interp,
                                 closed, "Set Curve State", changed, revision, undoPayload, err)) {
            return FailCurve(err);
        }

        Json canonical = Json::Object({
            {"id", Json(id)},
            {"localControlPoints", PointsToJson(canonPoints)},
            {"interpolation", Json(InterpolationName(interp))},
            {"closed", Json(closed)},
        });
        if (expectedRev)
            canonical.Set("expectedRevision", Json(*expectedRev));

        const Json data = Json::Object({
            {"id", Json(id)},
            {"changed", Json(changed)},
            {"revision", Json(revision)},
            {"controlPointCount", Json(static_cast<int64_t>(canonPoints.size()))},
        });
        return OkWithCanonical(data, canonical, std::move(undoPayload));
    };
    spec.undo = [host](ClayCommandContext* ctx, std::span<const uint8_t> payload) -> Result<void> {
        return RestoreClearedVertexSelection(host, ctx, payload, false);
    };
    spec.redo = [host](ClayCommandContext* ctx, std::span<const uint8_t> payload) -> Result<void> {
        return RestoreClearedVertexSelection(host, ctx, payload, true);
    };
    return spec;
}

// ----------------------------------------------------------------------------
// 8. curve.setInterpolation
// ----------------------------------------------------------------------------
CommandSpec MakeCurveSetInterpolationSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "curve.setInterpolation";
    spec.displayName = "Curve Set Interpolation";
    spec.description =
        "Converts one spline to Linear, CatmullRom or Bezier. Linear keeps existing knots or Bezier anchors without resampling. Conversion to Bezier preserves the shape exactly; Bezier to CatmullRom samples the original shape.";
    spec.category = "Curve";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isQuery = false;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.inputSchemaJson = schema::Object({
        {"id", CurveIdSchema()},
        {"interpolation", schema::Enum({"CatmullRom", "Linear", "Bezier"})},
    }, {"id", "interpolation"}).Dump();
    spec.resultSchemaJson = schema::Object({
        {"id", CurveIdSchema()},
        {"interpolation", schema::Enum({"CatmullRom", "Linear", "Bezier"})},
    }, {"id", "interpolation"}).Dump();
    spec.sampleInputJson = Json::Object({
        {"id", Json("/World/RoadPath")},
        {"interpolation", Json("Linear")},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"id", Json("/World/RoadPath")},
        {"interpolation", Json("Linear")},
    }).Dump();
    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        CurveError err;
        if (!ParseArgsObject(argsJson, args, err)) return FailCurve(err);
        if (!ExactKeys(args, "", {"id", "interpolation"}, err)) return FailCurve(err);

        const Json* idVal = args.Get("id");
        const Json* interpVal = args.Get("interpolation");
        if (!idVal) return StructuredFail("missing_required_property", "/id", "Missing 'id'.");
        if (!interpVal) return StructuredFail("missing_required_property", "/interpolation", "Missing 'interpolation'.");

        std::string id;
        InterpolationType targetInterp = InterpolationType::CatmullRom;
        if (!DecodeString(*idVal, "/id", id, err) ||
            !DecodeInterpolationField(*interpVal, "/interpolation", targetInterp, err)) {
            return FailCurve(err);
        }

        CurveStateData curve;
        if (!ReadEditableCurve(host, ctx, id, curve))
            return CommandOutcome::Fail("CurveObject not found: " + id);

        std::vector<Vec3> points;
        std::string planErr;
        if (!BuildCurveConversionPlan(curve, targetInterp, points, &planErr))
            return StructuredFail("invalid_state", "/interpolation", planErr);

        bool changed = false;
        std::string revision;
        std::vector<uint8_t> undoPayload;
        if (!ApplyCurveStateEdit(host, ctx, id, std::nullopt, std::move(points), targetInterp,
                                 curve.closed, "Curve Set Interpolation", changed, revision, undoPayload, err)) {
            return FailCurve(err);
        }

        const std::string interpName = InterpolationName(targetInterp);
        const Json canonical = Json::Object({
            {"id", Json(id)},
            {"interpolation", Json(interpName)},
        });
        const Json data = Json::Object({
            {"id", Json(id)},
            {"interpolation", Json(interpName)},
        });
        return OkWithCanonical(data, canonical, std::move(undoPayload));
    };
    spec.undo = [host](ClayCommandContext* ctx, std::span<const uint8_t> payload) -> Result<void> {
        return RestoreClearedVertexSelection(host, ctx, payload, false);
    };
    spec.redo = [host](ClayCommandContext* ctx, std::span<const uint8_t> payload) -> Result<void> {
        return RestoreClearedVertexSelection(host, ctx, payload, true);
    };
    return spec;
}

// ----------------------------------------------------------------------------
// 9. curve.smoothTangents
// ----------------------------------------------------------------------------
CommandSpec MakeCurveSmoothTangentsSpec(const HostContext& host) {
    const Json pointSchema = schema::Object({
        {"index", schema::Int(0, 16383)},
        {"localPosition", schema::Vec3()},
    }, {"index", "localPosition"});

    CommandSpec spec;
    spec.id = "curve.smoothTangents";
    spec.displayName = "Smooth Curve Tangents";
    spec.description =
        "Smooths the CV tangents associated with explicit Bezier handles. Aligns each pair along the neighboring-anchor direction, preserves nonzero handle lengths, and extends collapsed handles to one third of the neighboring span chord.";
    spec.category = "Curve";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isQuery = false;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.inputSchemaJson = schema::Object({
        {"id", CurveIdSchema()},
        {"handleIndices", schema::Array(
            schema::Int(0, 16383, "Native Bezier handle index; anchor indices are rejected."),
            "Unique handle indices; both sides of an anchor are processed once.",
            1, static_cast<int64_t>(kMaxControlPoints))},
        {"expectedRevision", schema::String("Optional optimistic-concurrency revision.", 1)},
    }, {"id", "handleIndices"}).Dump();
    spec.resultSchemaJson = schema::Object({
        {"changed", schema::Bool()},
        {"points", schema::Array(pointSchema, "Changed handle positions in native index order.", 0, static_cast<int64_t>(kMaxControlPoints))},
        {"revision", schema::String({}, 1)},
    }, {"changed", "points", "revision"}).Dump();
    spec.sampleInputJson = Json::Object({
        {"id", Json("/World/Path")},
        {"handleIndices", Json::Array({Json(static_cast<int64_t>(4))})},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"changed", Json(true)},
        {"points", Json::Array({
            Json::Object({{"index", Json(static_cast<int64_t>(2))}, {"localPosition", Vec3ToJson({-1, 0, 0})}}),
            Json::Object({{"index", Json(static_cast<int64_t>(4))}, {"localPosition", Vec3ToJson({1, 0, 0})}}),
        })},
        {"revision", Json("curve-revision")},
    }).Dump();
    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        CurveError err;
        if (!ParseArgsObject(argsJson, args, err)) return FailCurve(err);
        if (!ExactKeys(args, "", {"id", "handleIndices", "expectedRevision"}, err)) return FailCurve(err);

        const Json* idVal = args.Get("id");
        const Json* idxVal = args.Get("handleIndices");
        if (!idVal) return StructuredFail("missing_required_property", "/id", "Missing 'id'.");
        if (!idxVal) return StructuredFail("missing_required_property", "/handleIndices", "Missing 'handleIndices'.");
        std::string id;
        if (!DecodeString(*idVal, "/id", id, err)) return FailCurve(err);
        if (!idxVal->IsArray() || idxVal->AsArray().empty() || idxVal->AsArray().size() > kMaxControlPoints)
            return StructuredFail("array_size_out_of_range", "/handleIndices", "handleIndices must contain 1..16384 indices.");
        const auto& idxArr = idxVal->AsArray();
        std::vector<int> handleIndices;
        handleIndices.reserve(idxArr.size());
        for (size_t i = 0; i < idxArr.size(); ++i) {
            int idx = 0;
            if (!DecodeInt(idxArr[i], IndexPath("/handleIndices", i), idx, err))
                return FailCurve(err);
            handleIndices.push_back(idx);
        }
        std::optional<std::string> expectedRev;
        if (const Json* v = args.Get("expectedRevision")) {
            std::string r;
            if (!DecodeString(*v, "/expectedRevision", r, err)) return FailCurve(err);
            expectedRev = std::move(r);
        }

        CurveStateData curve;
        if (!ReadEditableCurve(host, ctx, id, curve))
            return StructuredFail("unknown_target", "/id", "Editable curve not found: " + id);

        std::vector<Vec3> points;
        std::string planErr;
        if (!BuildCurveSmoothTangentsPlan(curve, handleIndices, points, &planErr))
            return StructuredFail("invalid_argument", "/handleIndices", planErr);

        Json resolved = Json::Array();
        for (size_t i = 0; i < points.size(); ++i) {
            if (points[i] != curve.controlPoints[i]) {
                resolved.Push(Json::Object({
                    {"index", Json(static_cast<int64_t>(i))},
                    {"localPosition", Vec3ToJson(points[i])},
                }));
            }
        }
        const bool changed = !resolved.Empty();

        bool stateChanged = false;
        std::string revision;
        std::vector<uint8_t> undoPayload;
        if (!ApplyCurveStateEdit(host, ctx, id, expectedRev, std::move(points), InterpolationType::NativeBezier,
                                 curve.closed, "Smooth Curve Tangents", stateChanged, revision, undoPayload, err)) {
            return FailCurve(err);
        }

        Json canonical = Json::Object({
            {"id", Json(id)},
            {"handleIndices", IntsToJson(handleIndices)},
        });
        if (expectedRev)
            canonical.Set("expectedRevision", Json(*expectedRev));

        const Json data = Json::Object({
            {"changed", Json(changed)},
            {"points", std::move(resolved)},
            {"revision", Json(revision)},
        });
        return OkWithCanonical(data, canonical, std::move(undoPayload));
    };
    spec.undo = [host](ClayCommandContext* ctx, std::span<const uint8_t> payload) -> Result<void> {
        return RestoreClearedVertexSelection(host, ctx, payload, false);
    };
    spec.redo = [host](ClayCommandContext* ctx, std::span<const uint8_t> payload) -> Result<void> {
        return RestoreClearedVertexSelection(host, ctx, payload, true);
    };
    return spec;
}

// ----------------------------------------------------------------------------
// 10. curve.query
// ----------------------------------------------------------------------------
CommandSpec MakeCurveQuerySpec(const HostContext& host) {
    const auto vectorResult = [](const char* kind) {
        return schema::Object({
            {"kind", SchemaConstString(kind)},
            {"x", schema::Number()},
            {"y", schema::Number()},
            {"z", schema::Number()},
        }, {"kind", "x", "y", "z"});
    };
    const Json distanceResult = schema::Object({
        {"kind", SchemaConstString("distance")},
        {"distance", schema::Number(0.0, std::nullopt, "Arc length in stage units.")},
    }, {"kind", "distance"});

    CommandSpec spec;
    spec.id = "curve.query";
    spec.displayName = "Curve Query";
    spec.description = "Evaluates position, tangent, or arc-length distance at a normalized parameter.";
    spec.category = "Curve";
    spec.mutationKind = CLAY_COMMAND_QUERY;
    spec.isQuery = true;
    spec.isUndoable = false;
    spec.isRepeatable = false;
    spec.inputSchemaJson = schema::Object({
        {"id", CurveIdSchema()},
        {"t", schema::Number(0.0, 1.0)},
        {"what", schema::Enum({"position", "tangent", "distance"})},
    }, {"id", "t", "what"}).Dump();
    spec.resultSchemaJson = SchemaOneOf({
        vectorResult("position"),
        vectorResult("tangent"),
        distanceResult,
    }).Dump();
    spec.sampleInputJson = Json::Object({
        {"id", Json("/World/RoadPath")},
        {"t", Json(0.5)},
        {"what", Json("position")},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"kind", Json("position")},
        {"x", Json(5.0)},
        {"y", Json(0.0)},
        {"z", Json(0.0)},
    }).Dump();
    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        CurveError err;
        if (!ParseArgsObject(argsJson, args, err)) return FailCurve(err);
        if (!ExactKeys(args, "", {"id", "t", "what"}, err)) return FailCurve(err);

        const Json* idVal = args.Get("id");
        const Json* tVal = args.Get("t");
        const Json* whatVal = args.Get("what");
        if (!idVal) return StructuredFail("missing_required_property", "/id", "Missing 'id'.");
        if (!tVal) return StructuredFail("missing_required_property", "/t", "Missing 't'.");
        if (!whatVal) return StructuredFail("missing_required_property", "/what", "Missing 'what'.");

        std::string id, what;
        float t = 0.0f;
        if (!DecodeString(*idVal, "/id", id, err) ||
            !DecodeFloat(*tVal, "/t", t, err) ||
            !DecodeString(*whatVal, "/what", what, err)) {
            return FailCurve(err);
        }
        if (t < 0.0f || t > 1.0f)
            return StructuredFail("number_out_of_range", "/t", "t must be between 0 and 1.");
        if (what != "position" && what != "tangent" && what != "distance")
            return StructuredFail("invalid_enum", "/what", "Expected position, tangent, or distance.");

        CurveStateData curve;
        if (!ReadEditableCurve(host, ctx, id, curve))
            return CommandOutcome::Fail("CurveObject not found");

        Json data = Json::Object();
        if (what == "position") {
            const Vec3 p = curve.EvaluatePosition(t);
            data.Set("kind", Json("position"));
            data.Set("x", Json(static_cast<double>(p.x)));
            data.Set("y", Json(static_cast<double>(p.y)));
            data.Set("z", Json(static_cast<double>(p.z)));
        } else if (what == "tangent") {
            const Vec3 d = curve.EvaluateTangent(t);
            data.Set("kind", Json("tangent"));
            data.Set("x", Json(static_cast<double>(d.x)));
            data.Set("y", Json(static_cast<double>(d.y)));
            data.Set("z", Json(static_cast<double>(d.z)));
        } else {
            const float dist = curve.ParameterToDistance(t);
            data.Set("kind", Json("distance"));
            data.Set("distance", Json(static_cast<double>(dist)));
        }
        return CommandOutcome::OkJson(data);
    };
    return spec;
}

// ----------------------------------------------------------------------------
// 11. curve.distanceToParam
// ----------------------------------------------------------------------------
CommandSpec MakeCurveDistanceToParamSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "curve.distanceToParam";
    spec.displayName = "Curve Distance To Param";
    spec.description = "Converts an arc-length distance to normalized curve parameter t.";
    spec.category = "Curve";
    spec.mutationKind = CLAY_COMMAND_QUERY;
    spec.isQuery = true;
    spec.isUndoable = false;
    spec.isRepeatable = false;
    spec.inputSchemaJson = schema::Object({
        {"id", CurveIdSchema()},
        {"distance", schema::Number(0.0, std::nullopt, "Arc length in stage units.")},
    }, {"id", "distance"}).Dump();
    spec.resultSchemaJson = schema::Object({
        {"t", schema::Number(0.0, 1.0)},
    }, {"t"}).Dump();
    spec.sampleInputJson = Json::Object({
        {"id", Json("/World/RoadPath")},
        {"distance", Json(5.0)},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"t", Json(0.5)},
    }).Dump();
    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        CurveError err;
        if (!ParseArgsObject(argsJson, args, err)) return FailCurve(err);
        if (!ExactKeys(args, "", {"id", "distance"}, err)) return FailCurve(err);

        const Json* idVal = args.Get("id");
        const Json* distVal = args.Get("distance");
        if (!idVal) return StructuredFail("missing_required_property", "/id", "Missing 'id'.");
        if (!distVal) return StructuredFail("missing_required_property", "/distance", "Missing 'distance'.");

        std::string id;
        float distance = 0.0f;
        if (!DecodeString(*idVal, "/id", id, err) || !DecodeFloat(*distVal, "/distance", distance, err))
            return FailCurve(err);
        if (distance < 0.0f)
            return StructuredFail("number_out_of_range", "/distance", "distance must be non-negative.");

        CurveStateData curve;
        if (!ReadEditableCurve(host, ctx, id, curve))
            return CommandOutcome::Fail("CurveObject not found");

        const float t = curve.DistanceToParameter(distance);
        return CommandOutcome::OkJson(Json::Object({
            {"t", Json(static_cast<double>(t))},
        }));
    };
    return spec;
}

// ----------------------------------------------------------------------------
// 12. curve.paramToDistance
// ----------------------------------------------------------------------------
CommandSpec MakeCurveParamToDistanceSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "curve.paramToDistance";
    spec.displayName = "Curve Param To Distance";
    spec.description = "Converts normalized curve parameter t to arc-length distance.";
    spec.category = "Curve";
    spec.mutationKind = CLAY_COMMAND_QUERY;
    spec.isQuery = true;
    spec.isUndoable = false;
    spec.isRepeatable = false;
    spec.inputSchemaJson = schema::Object({
        {"id", CurveIdSchema()},
        {"t", schema::Number(0.0, 1.0)},
    }, {"id", "t"}).Dump();
    spec.resultSchemaJson = schema::Object({
        {"distance", schema::Number(0.0, std::nullopt, "Arc length in stage units.")},
    }, {"distance"}).Dump();
    spec.sampleInputJson = Json::Object({
        {"id", Json("/World/RoadPath")},
        {"t", Json(0.5)},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"distance", Json(5.0)},
    }).Dump();
    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        CurveError err;
        if (!ParseArgsObject(argsJson, args, err)) return FailCurve(err);
        if (!ExactKeys(args, "", {"id", "t"}, err)) return FailCurve(err);

        const Json* idVal = args.Get("id");
        const Json* tVal = args.Get("t");
        if (!idVal) return StructuredFail("missing_required_property", "/id", "Missing 'id'.");
        if (!tVal) return StructuredFail("missing_required_property", "/t", "Missing 't'.");

        std::string id;
        float t = 0.0f;
        if (!DecodeString(*idVal, "/id", id, err) || !DecodeFloat(*tVal, "/t", t, err))
            return FailCurve(err);
        if (t < 0.0f || t > 1.0f)
            return StructuredFail("number_out_of_range", "/t", "t must be between 0 and 1.");

        CurveStateData curve;
        if (!ReadEditableCurve(host, ctx, id, curve))
            return CommandOutcome::Fail("CurveObject not found");

        const float dist = curve.ParameterToDistance(t);
        return CommandOutcome::OkJson(Json::Object({
            {"distance", Json(static_cast<double>(dist))},
        }));
    };
    return spec;
}

// ----------------------------------------------------------------------------
// 13. curve.getState
// ----------------------------------------------------------------------------
CommandSpec MakeCurveGetStateSpec(const HostContext& host) {
    const auto unavailable = [](const char* status) {
        return schema::Object({
            {"id", CurveIdSchema()},
            {"status", SchemaConstString(status)},
            {"message", schema::String()},
        }, {"id", "status", "message"});
    };
    const Json available = schema::Object({
        {"id", CurveIdSchema()},
        {"status", SchemaConstString("ok")},
        {"name", schema::String()},
        {"localToWorld", schema::Array(schema::Number(), "Column-major 4x4 transform.", 16, 16)},
        {"localControlPoints", schema::Array(schema::Vec3(), {}, 2, static_cast<int64_t>(kMaxCurveRailSamples))},
        {"worldControlPoints", schema::Array(schema::Vec3(), {}, 2, static_cast<int64_t>(kMaxCurveRailSamples))},
        {"curveVertexCounts", schema::Array(schema::Int(0, 16384), {}, 1, 1)},
        {"interpolation", schema::Enum({"Linear", "CatmullRom", "Bezier"})},
        {"closed", schema::Bool()},
        {"controlPointCount", schema::Int(2, 16384)},
        {"splineCount", schema::Int(1, 1)},
        {"sampledLength", schema::Number(0.0)},
        {"revision", schema::String({}, 1)},
        {"valueHash", schema::String({}, 16, 16)},
    }, {"id", "status", "name", "localToWorld", "localControlPoints",
        "worldControlPoints", "curveVertexCounts", "interpolation", "closed",
        "controlPointCount", "splineCount", "sampledLength", "revision",
        "valueHash"});

    CommandSpec spec;
    spec.id = "curve.getState";
    spec.displayName = "Get Curve State";
    spec.description = "Returns complete, revisioned CurveObject state in caller ID order.";
    spec.category = "Curve";
    spec.mutationKind = CLAY_COMMAND_QUERY;
    spec.isQuery = true;
    spec.isUndoable = false;
    spec.isRepeatable = false;
    spec.inputSchemaJson = schema::Object({
        {"ids", schema::Array(CurveIdSchema(), "Ordered CurveObject IDs.", 1, 256)},
    }, {"ids"}).Dump();
    spec.resultSchemaJson = schema::Object({
        {"items", schema::Array(SchemaOneOf({available, unavailable("missing"), unavailable("incompatible")}), {}, 1, 256)},
    }, {"items"}).Dump();
    spec.sampleInputJson = Json::Object({
        {"ids", Json::Array({Json("/World/Profile")})},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"items", Json::Array({
            Json::Object({
                {"id", Json("/World/Missing")},
                {"status", Json("missing")},
                {"message", Json("Scene object was not found.")},
            }),
        })},
    }).Dump();
    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        CurveError err;
        if (!ParseArgsObject(argsJson, args, err)) return FailCurve(err);
        if (!ExactKeys(args, "", {"ids"}, err)) return FailCurve(err);

        const Json* idsVal = args.Get("ids");
        if (!idsVal) return StructuredFail("missing_required_property", "/ids", "Missing 'ids'.");
        if (!idsVal->IsArray()) return StructuredFail("invalid_type", "/ids", "Expected array.");
        const auto& idsArr = idsVal->AsArray();
        if (idsArr.empty() || idsArr.size() > 256u)
            return StructuredFail("array_size_out_of_range", "/ids", "ids must contain between 1 and 256 curve IDs.");

        std::vector<std::string> ids;
        ids.reserve(idsArr.size());
        for (size_t i = 0; i < idsArr.size(); ++i) {
            std::string id;
            if (!DecodeString(idsArr[i], IndexPath("/ids", i), id, err))
                return FailCurve(err);
            if (id.empty())
                return StructuredFail("invalid_value", IndexPath("/ids", i), "Curve IDs cannot be empty.");
            ids.push_back(std::move(id));
        }

        Json items = Json::Array();
        for (const std::string& id : ids) {
            CurveStateData curve;
            bool exists = false;
            bool isCurve = false;
            const bool readOk = ReadCurveFromScene(host, ctx, id, curve, &exists, &isCurve);
            if (!exists) {
                items.Push(Json::Object({
                    {"id", Json(id)},
                    {"status", Json("missing")},
                    {"message", Json("Scene object was not found.")},
                }));
                continue;
            }
            if (!isCurve || !readOk) {
                items.Push(Json::Object({
                    {"id", Json(id)},
                    {"status", Json("incompatible")},
                    {"message", Json("Scene object is not a CurveObject.")},
                }));
                continue;
            }

            CurveRailSamplingPolicy lengthPolicy;
            lengthPolicy.mode = CurveRailSamplingMode::UniformArcLength;
            lengthPolicy.count = curve.closed ? 64u : 65u;
            lengthPolicy.maxSamples = 65u;
            const CurveRailSampleOutput sampled = SampleCurveRail(curve, lengthPolicy);
            if (!sampled.success) {
                const std::string msg = sampled.diagnostics.empty()
                    ? "CurveObject cannot be resolved as one modeling rail."
                    : sampled.diagnostics.front().message;
                items.Push(Json::Object({
                    {"id", Json(id)},
                    {"status", Json("incompatible")},
                    {"message", Json(msg)},
                }));
                continue;
            }

            std::vector<int32_t> counts = curve.curveVertexCounts;
            if (counts.empty())
                counts.push_back(static_cast<int32_t>(curve.ControlPointCount()));
            std::vector<Vec3> worldPoints;
            worldPoints.reserve(curve.controlPoints.size());
            for (Vec3 p : curve.controlPoints)
                worldPoints.push_back(curve.worldTransform.TransformPoint(p));

            items.Push(Json::Object({
                {"id", Json(id)},
                {"status", Json("ok")},
                {"name", Json(LeafNameOf(id))},
                {"localToWorld", Mat4ToJson(curve.worldTransform)},
                {"localControlPoints", PointsToJson(curve.controlPoints)},
                {"worldControlPoints", PointsToJson(worldPoints)},
                {"curveVertexCounts", CountsToJson(counts)},
                {"interpolation", Json(InterpolationName(curve.interpolation))},
                {"closed", Json(curve.closed)},
                {"controlPointCount", Json(static_cast<int64_t>(curve.ControlPointCount()))},
                {"splineCount", Json(static_cast<int64_t>(1))},
                {"sampledLength", Json(static_cast<double>(sampled.totalLength))},
                {"revision", Json(sampled.sourceRevision)},
                {"valueHash", Json(sampled.valueHash)},
            }));
        }

        const Json canonical = Json::Object({{"ids", StringsToJson(ids)}});
        const Json data = Json::Object({{"items", std::move(items)}});
        return OkWithCanonical(data, canonical);
    };
    return spec;
}

// ----------------------------------------------------------------------------
// 14. curve.sample
// ----------------------------------------------------------------------------
CommandSpec MakeCurveSampleSpec(const HostContext& host) {
    const Json numberPage = schema::Array(schema::Number(), {}, 0, 4096);
    CommandSpec spec;
    spec.id = "curve.sample";
    spec.displayName = "Sample Curve";
    spec.description = "Samples the exact immutable world-space rail consumed by surface generators.";
    spec.category = "Curve";
    spec.mutationKind = CLAY_COMMAND_QUERY;
    spec.isQuery = true;
    spec.isUndoable = false;
    spec.isRepeatable = false;
    spec.isPaginated = true;
    spec.inputSchemaJson = schema::Object({
        {"id", CurveIdSchema()},
        {"expectedRevision", schema::String("Optional optimistic-concurrency revision.", 1)},
        {"sampling", SamplingSchema()},
        {"offset", schema::Int(0, static_cast<int64_t>(kMaxCurveRailSamples))},
        {"limit", schema::Int(1, 4096)},
    }, {"id", "sampling"}).Dump();
    spec.resultSchemaJson = schema::Object({
        {"id", CurveIdSchema()},
        {"revision", schema::String({}, 1)},
        {"valueHash", schema::String({}, 16, 16)},
        {"interpolation", schema::Enum({"Linear", "CatmullRom", "Bezier"})},
        {"closed", schema::Bool()},
        {"totalLength", schema::Number(0.0)},
        {"totalSampleCount", schema::Int(2, static_cast<int64_t>(kMaxCurveRailSamples))},
        {"offset", schema::Int(0, static_cast<int64_t>(kMaxCurveRailSamples))},
        {"count", schema::Int(0, 4096)},
        {"complete", schema::Bool()},
        {"nextOffset", SchemaOneOf({SchemaNull(), schema::Int(0, static_cast<int64_t>(kMaxCurveRailSamples))})},
        {"duplicateSeamPointOmitted", schema::Bool()},
        {"points", schema::Array(schema::Vec3(), {}, 0, 4096)},
        {"tangents", schema::Array(schema::Vec3(), {}, 0, 4096)},
        {"parameters", numberPage},
        {"distances", numberPage},
    }, {"id", "revision", "valueHash", "interpolation", "closed",
        "totalLength", "totalSampleCount", "offset", "count", "complete",
        "nextOffset", "duplicateSeamPointOmitted", "points", "tangents",
        "parameters", "distances"}).Dump();
    spec.sampleInputJson = Json::Object({
        {"id", Json("/World/Profile")},
        {"sampling", Json::Object({
            {"mode", Json("uniformCount")},
            {"count", Json(static_cast<int64_t>(32))},
        })},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"id", Json("/World/Profile")},
        {"revision", Json("revision")},
        {"valueHash", Json("0000000000000000")},
        {"interpolation", Json("Linear")},
        {"closed", Json(false)},
        {"totalLength", Json(1.0)},
        {"totalSampleCount", Json(static_cast<int64_t>(2))},
        {"offset", Json(static_cast<int64_t>(0))},
        {"count", Json(static_cast<int64_t>(2))},
        {"complete", Json(true)},
        {"nextOffset", Json::Null()},
        {"duplicateSeamPointOmitted", Json(false)},
        {"points", Json::Array({Vec3ToJson({0, 0, 0}), Vec3ToJson({1, 0, 0})})},
        {"tangents", Json::Array({Vec3ToJson({1, 0, 0}), Vec3ToJson({1, 0, 0})})},
        {"parameters", Json::Array({Json(0.0), Json(1.0)})},
        {"distances", Json::Array({Json(0.0), Json(1.0)})},
    }).Dump();
    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        CurveError err;
        if (!ParseArgsObject(argsJson, args, err)) return FailCurve(err);
        if (!ExactKeys(args, "", {"id", "expectedRevision", "sampling", "offset", "limit"}, err))
            return FailCurve(err);

        const Json* idVal = args.Get("id");
        const Json* sampVal = args.Get("sampling");
        if (!idVal) return StructuredFail("missing_required_property", "/id", "Missing 'id'.");
        if (!sampVal) return StructuredFail("missing_required_property", "/sampling", "Missing 'sampling'.");

        std::string id;
        CurveRailSamplingPolicy sampling;
        if (!DecodeString(*idVal, "/id", id, err) ||
            !DecodeSamplingPolicy(*sampVal, "/sampling", sampling, err)) {
            return FailCurve(err);
        }
        if (id.empty())
            return StructuredFail("invalid_value", "/id", "Curve ID cannot be empty.");

        std::optional<std::string> expectedRev;
        if (const Json* v = args.Get("expectedRevision")) {
            std::string r;
            if (!DecodeString(*v, "/expectedRevision", r, err)) return FailCurve(err);
            expectedRev = std::move(r);
        }
        size_t offset = 0u;
        if (const Json* v = args.Get("offset")) {
            if (!DecodeSizeT(*v, "/offset", offset, err)) return FailCurve(err);
        }
        size_t limit = 512u;
        if (const Json* v = args.Get("limit")) {
            if (!DecodeSizeT(*v, "/limit", limit, err)) return FailCurve(err);
        }
        if (limit < 1u || limit > 4096u)
            return StructuredFail("number_out_of_range", "/limit", "limit must be between 1 and 4096.");
        if (offset > kMaxCurveRailSamples)
            return StructuredFail("number_out_of_range", "/offset", "offset exceeds the maximum supported sample count.");

        CurveStateData curve;
        bool exists = false;
        bool isCurve = false;
        const bool readOk = ReadCurveFromScene(host, ctx, id, curve, &exists, &isCurve);
        if (!exists)
            return StructuredFail("not_found", "/id", "CurveObject was not found.");
        if (!isCurve || !readOk)
            return StructuredFail("incompatible_object", "/id", "Scene object is not a CurveObject.");

        const CurveRailSampleOutput sampled = SampleCurveRail(curve, sampling);
        if (expectedRev && !sampled.sourceRevision.empty() && *expectedRev != sampled.sourceRevision) {
            return StructuredFail("stale_revision", "/expectedRevision",
                                  "CurveObject changed after the caller observed it.");
        }
        if (!sampled.success) {
            const CurveRailDiagnostic d = sampled.diagnostics.empty()
                ? CurveRailDiagnostic{"sampling_failed", "/sampling", "Curve rail sampling failed."}
                : sampled.diagnostics.front();
            return StructuredFail(d.code, d.path, d.message);
        }

        const size_t total = sampled.points.size();
        if (offset > total)
            return StructuredFail("page_out_of_range", "/offset", "offset exceeds the resolved sample count.");

        const size_t end = std::min(total, offset + limit);
        const size_t count = end - offset;
        const bool complete = (end == total);

        Json canonical = Json::Object({
            {"id", Json(id)},
            {"sampling", SamplingToJson(sampling)},
            {"offset", Json(static_cast<int64_t>(offset))},
            {"limit", Json(static_cast<int64_t>(limit))},
        });
        if (expectedRev)
            canonical.Set("expectedRevision", Json(*expectedRev));

        const Json data = Json::Object({
            {"id", Json(id)},
            {"revision", Json(sampled.sourceRevision)},
            {"valueHash", Json(sampled.valueHash)},
            {"interpolation", Json(InterpolationName(curve.interpolation))},
            {"closed", Json(sampled.closed)},
            {"totalLength", Json(static_cast<double>(sampled.totalLength))},
            {"totalSampleCount", Json(static_cast<int64_t>(total))},
            {"offset", Json(static_cast<int64_t>(offset))},
            {"count", Json(static_cast<int64_t>(count))},
            {"complete", Json(complete)},
            {"nextOffset", complete ? Json::Null() : Json(static_cast<int64_t>(end))},
            {"duplicateSeamPointOmitted", Json(sampled.duplicateSeamPointOmitted)},
            {"points", PointsToJson(sampled.points, offset, end)},
            {"tangents", PointsToJson(sampled.tangents, offset, end)},
            {"parameters", FloatsToJson(sampled.parameters, offset, end)},
            {"distances", FloatsToJson(sampled.distances, offset, end)},
        });
        return OkWithCanonical(data, canonical);
    };
    return spec;
}

// ----------------------------------------------------------------------------
// 15. curve.resample
// ----------------------------------------------------------------------------
CommandSpec MakeCurveResampleSpec(const HostContext& host) {
    const Json resampleSchema = SchemaOneOf({
        schema::Object({{"mode", SchemaConstString("none")}}, {"mode"}),
        schema::Object({
            {"mode", SchemaConstString("count")},
            {"count", schema::Int(2, 16384, "Exact output CV anchor count. Bezier handles are additional native CVs; total native CVs cannot exceed 16384.")},
        }, {"mode", "count"}),
        schema::Object({
            {"mode", SchemaConstString("density")},
            {"density", schema::Number(std::numeric_limits<double>::min(), std::nullopt, "Target CV anchors per current stage unit; Bezier handles are additional native CVs.")},
        }, {"mode", "density"}),
    });
    const Json curveResult = schema::Object({
        {"id", CurveIdSchema()},
        {"pointCount", schema::Int(2, 16384)},
        {"anchorCount", schema::Int(1, 16384, "CV anchors, excluding Bezier handles.")},
    }, {"id", "pointCount", "anchorCount"});

    CommandSpec spec;
    spec.id = "curve.resample";
    spec.displayName = "Resample Curves";
    spec.description =
        "Resamples, smooths, and converts an explicit ordered batch of Linear, CatmullRom or Bezier curves. Count/density controls CV anchors; Bezier handles are fitted separately.";
    spec.category = "Curve";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isQuery = false;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.inputSchemaJson = schema::Object({
        {"ids", schema::Array(CurveIdSchema(), "Explicit ordered curve IDs.", 1, 4096)},
        {"resample", resampleSchema},
        {"smoothIterations", schema::Int(0, 100, "Laplacian smoothing iterations; zero disables smoothing.")},
        {"interpolation", schema::Enum({"Linear", "CatmullRom", "Bezier"})},
    }, {"ids", "resample", "interpolation"}).Dump();
    spec.resultSchemaJson = schema::Object({
        {"changed", schema::Bool()},
        {"curves", schema::Array(curveResult)},
        {"changedIds", schema::Array(CurveIdSchema())},
    }, {"changed", "curves", "changedIds"}).Dump();
    spec.sampleInputJson = Json::Object({
        {"ids", Json::Array({Json("/World/RoadPath")})},
        {"resample", Json::Object({{"mode", Json("count")}, {"count", Json(static_cast<int64_t>(32))}})},
        {"smoothIterations", Json(static_cast<int64_t>(2))},
        {"interpolation", Json("CatmullRom")},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"changed", Json(true)},
        {"curves", Json::Array({
            Json::Object({
                {"id", Json("/World/RoadPath")},
                {"pointCount", Json(static_cast<int64_t>(32))},
                {"anchorCount", Json(static_cast<int64_t>(32))},
            }),
        })},
        {"changedIds", Json::Array({Json("/World/RoadPath")})},
    }).Dump();
    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        CurveError err;
        if (!ParseArgsObject(argsJson, args, err)) return FailCurve(err);
        if (!ExactKeys(args, "", {"ids", "resample", "smoothIterations", "interpolation"}, err))
            return FailCurve(err);

        const Json* idsVal = args.Get("ids");
        const Json* resVal = args.Get("resample");
        const Json* interpVal = args.Get("interpolation");
        if (!idsVal) return StructuredFail("missing_required_property", "/ids", "Missing 'ids'.");
        if (!resVal) return StructuredFail("missing_required_property", "/resample", "Missing 'resample'.");
        if (!interpVal) return StructuredFail("missing_required_property", "/interpolation", "Missing 'interpolation'.");

        if (!idsVal->IsArray() || idsVal->AsArray().empty() || idsVal->AsArray().size() > 4096u)
            return StructuredFail("array_size_out_of_range", "/ids", "ids must contain between 1 and 4096 entries.");
        const auto& idsArr = idsVal->AsArray();
        std::vector<std::string> ids;
        ids.reserve(idsArr.size());
        for (size_t i = 0; i < idsArr.size(); ++i) {
            std::string s;
            if (!DecodeString(idsArr[i], IndexPath("/ids", i), s, err))
                return FailCurve(err);
            ids.push_back(std::move(s));
        }

        CurveResampleOptions options;
        if (!DecodeResampleOptions(*resVal, "/resample", options, err))
            return FailCurve(err);
        options.smoothIterations = 0;
        if (const Json* smoothVal = args.Get("smoothIterations")) {
            if (!DecodeInt(*smoothVal, "/smoothIterations", options.smoothIterations, err))
                return FailCurve(err);
        }
        if (options.smoothIterations < 0 || options.smoothIterations > 100)
            return StructuredFail("number_out_of_range", "/smoothIterations", "Smooth iterations must be between 0 and 100.");

        InterpolationType interp = InterpolationType::CatmullRom;
        if (!DecodeInterpolationField(*interpVal, "/interpolation", interp, err))
            return FailCurve(err);

        Scene scene(host);
        if (!scene)
            return StructuredFail("unavailable_dependency", "/ids", "No USD stage is available.");

        struct Target {
            std::string id;
            CurveStateData curve;
            CurveResamplePlan plan;
            bool changed = false;
            bool topologyChanged = false;
        };
        std::vector<Target> targets;
        targets.reserve(ids.size());
        std::unordered_set<std::string> seen;

        for (size_t i = 0; i < ids.size(); ++i) {
            const std::string& id = ids[i];
            const std::string path = IndexPath("/ids", i);
            if (!seen.insert(id).second)
                return StructuredFail("conflict", path, "Curve IDs must not contain duplicates.");

            Target target;
            target.id = id;
            if (!ReadEditableCurve(host, ctx, id, target.curve))
                return StructuredFail("unknown_target", path, "CurveObject not found: " + id);

            std::string planErr;
            if (!BuildCurveResamplePlan(target.curve, options, interp, target.plan, &planErr))
                return StructuredFail("invalid_state", path, std::move(planErr));

            target.changed =
                target.plan.localPoints != target.curve.controlPoints ||
                target.curve.interpolation != interp;
            target.topologyChanged =
                target.plan.localPoints.size() != target.curve.controlPoints.size() ||
                target.curve.interpolation != interp;
            if (target.changed) {
                if (!PreflightCurveEditSite(host, ctx, id, target.topologyChanged, path, err))
                    return FailCurve(err);
            }
            targets.push_back(std::move(target));
        }

        const bool anyChanged = std::any_of(targets.begin(), targets.end(), [](const Target& t) { return t.changed; });
        std::vector<uint8_t> undoPayload;
        if (anyChanged) {
            auto undoBatch = scene.BeginUndoGroup(ctx, "Resample Curves");
            for (Target& t : targets) {
                if (!t.changed) continue;
                t.curve.controlPoints = std::move(t.plan.localPoints);
                t.curve.curveVertexCounts = {static_cast<int32_t>(t.curve.controlPoints.size())};
                t.curve.interpolation = interp;
                t.curve.pinned = false;
                t.curve.endpointGuides.clear();
                std::string writeErr;
                if (!WriteCurveToScene(host, ctx, t.id, t.curve, &writeErr))
                    return CommandOutcome::Fail(writeErr.empty() ? "Failed to write resampled curve." : writeErr);
            }
            if (undoBatch && undoBatch->Active())
                (void)undoBatch->Commit();

            Selection sel(host);
            if (sel) {
                const std::string active = sel.ActiveObject(ctx);
                for (const Target& t : targets) {
                    if (!t.topologyChanged || active != t.id) continue;
                    const std::vector<uint32_t> prevVerts = sel.SelectedComponents(CLAY_SELECT_VERTEX, t.id.c_str(), ctx);
                    if (!prevVerts.empty()) {
                        sel.SetSelectedComponents(CLAY_SELECT_VERTEX, {}, CLAY_SEL_OP_REPLACE, t.id.c_str(), ctx);
                        const Json payloadObj = Json::Object({
                            {"clearedVertsPrim", Json(t.id)},
                            {"clearedVerts", UIntsToJson(prevVerts)},
                        });
                        undoPayload = EncodePayloadBytes(payloadObj);
                    }
                    break;
                }
            }
        }

        std::vector<std::string> changedIds;
        Json curveResults = Json::Array();
        for (const Target& t : targets) {
            if (t.changed) changedIds.push_back(t.id);
            const int ptCount = t.curve.ControlPointCount();
            const int anchorCount = (interp == InterpolationType::NativeBezier)
                ? (ptCount + 2) / 3 : ptCount;
            curveResults.Push(Json::Object({
                {"id", Json(t.id)},
                {"pointCount", Json(static_cast<int64_t>(ptCount))},
                {"anchorCount", Json(static_cast<int64_t>(anchorCount))},
            }));
        }

        const Json canonical = Json::Object({
            {"ids", StringsToJson(ids)},
            {"resample", ResampleOptionsToJson(options)},
            {"smoothIterations", Json(static_cast<int64_t>(options.smoothIterations))},
            {"interpolation", Json(InterpolationName(interp))},
        });
        const Json data = Json::Object({
            {"changed", Json(!changedIds.empty())},
            {"curves", std::move(curveResults)},
            {"changedIds", StringsToJson(changedIds)},
        });
        return OkWithCanonical(data, canonical, std::move(undoPayload));
    };
    spec.undo = [host](ClayCommandContext* ctx, std::span<const uint8_t> payload) -> Result<void> {
        return RestoreClearedVertexSelection(host, ctx, payload, false);
    };
    spec.redo = [host](ClayCommandContext* ctx, std::span<const uint8_t> payload) -> Result<void> {
        return RestoreClearedVertexSelection(host, ctx, payload, true);
    };
    return spec;
}

// ----------------------------------------------------------------------------
// 16. curve.createFromMeshEdges
// ----------------------------------------------------------------------------
CommandSpec MakeCurveCreateFromMeshEdgesSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "curve.createFromMeshEdges";
    spec.displayName = "Create Curves From Mesh Edges";
    spec.description = "Creates one linear curve per maximal selected mesh-edge chain.";
    spec.category = "Curve";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isQuery = false;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.inputSchemaJson = schema::Object({
        {"meshId", schema::PrimPath("Absolute USD prim path of the source MeshObject.")},
        {"edgeIds", schema::Array(schema::Int(0, kInt32Max, "Stable mesh edge ID."), "Selected stable edge IDs.", 1, 1048576)},
        {"name", schema::String("Base display name for created curves.", 1, 240)},
    }, {"meshId", "edgeIds"}).Dump();
    spec.resultSchemaJson = schema::Object({
        {"createdIds", schema::Array(CurveIdSchema(), "Created curve IDs in deterministic chain order.", 1, 1048576)},
        {"curveCount", schema::Int(1, 1048576)},
    }, {"createdIds", "curveCount"}).Dump();
    spec.sampleInputJson = Json::Object({
        {"meshId", Json("/World/Body")},
        {"edgeIds", Json::Array({Json(static_cast<int64_t>(4)), Json(static_cast<int64_t>(5))})},
        {"name", Json("PanelSeam")},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"createdIds", Json::Array({Json("/World/PanelSeam")})},
        {"curveCount", Json(static_cast<int64_t>(1))},
    }).Dump();
    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        CurveError err;
        if (!ParseArgsObject(argsJson, args, err)) return FailCurve(err);
        if (!ExactKeys(args, "", {"meshId", "edgeIds", "name"}, err)) return FailCurve(err);

        const Json* meshVal = args.Get("meshId");
        const Json* edgesVal = args.Get("edgeIds");
        if (!meshVal) return StructuredFail("missing_required_property", "/meshId", "Missing 'meshId'.");
        if (!edgesVal) return StructuredFail("missing_required_property", "/edgeIds", "Missing 'edgeIds'.");

        std::string meshId;
        if (!DecodeString(*meshVal, "/meshId", meshId, err)) return FailCurve(err);
        if (!edgesVal->IsArray() || edgesVal->AsArray().empty() || edgesVal->AsArray().size() > 1048576u)
            return StructuredFail("array_size_out_of_range", "/edgeIds", "edgeIds must contain at least one edge ID.");
        const auto& edgesArr = edgesVal->AsArray();
        std::vector<uint32_t> edgeIds;
        edgeIds.reserve(edgesArr.size());
        for (size_t i = 0; i < edgesArr.size(); ++i) {
            uint32_t eid = 0u;
            if (!DecodeUInt32(edgesArr[i], IndexPath("/edgeIds", i), eid, err))
                return FailCurve(err);
            edgeIds.push_back(eid);
        }
        std::string baseName = "EdgeCurve";
        if (const Json* nameVal = args.Get("name")) {
            if (!DecodeString(*nameVal, "/name", baseName, err)) return FailCurve(err);
        }

        Scene scene(host);
        MeshEdit meshEdit(host);
        if (!scene || !meshEdit)
            return StructuredFail("unavailable_dependency", "/meshId", "Mesh edit or scene service is unavailable.");

        auto meshHandle = scene.FindPrim(ctx, meshId.c_str());
        if (!meshHandle)
            return StructuredFail("unknown_target", "/meshId", "MeshObject not found: " + meshId);
        auto typeId = scene.GetPrimTypeId(ctx, *meshHandle);
        if (!typeId || *typeId != "mesh")
            return StructuredFail("unknown_target", "/meshId", "MeshObject not found: " + meshId);

        auto sessionRes = meshEdit.BeginEdit(meshId.c_str(), "CreateCurvesFromMeshEdgesRead",
                                             CLAY_MESH_EDIT_INTENT_GENERIC, CLAY_MESH_RENDER_NONE, ctx);
        if (!sessionRes)
            return StructuredFail("invalid_state", "/meshId", "MeshObject has no editable mesh data.");
        MeshEditSession& session = *sessionRes;

        std::vector<MeshEdgeEndpoint> endpoints;
        endpoints.reserve(edgeIds.size());
        for (size_t i = 0; i < edgeIds.size(); ++i) {
            const uint32_t eid = edgeIds[i];
            if (!session.IsAlive(CLAY_MESH_ELEM_EDGE, eid)) {
                session.Cancel();
                return StructuredFail("invalid_state", "/edgeIds",
                                      "Selected edge " + std::to_string(i) + " does not exist.");
            }
            auto verts = session.GetEdgeVertices(eid);
            if (!verts) {
                session.Cancel();
                return StructuredFail("invalid_state", "/edgeIds", "Selected edge has invalid endpoints.");
            }
            endpoints.push_back({eid, verts->a, verts->b});
        }

        auto posRes = session.GetPositions();
        session.Cancel();
        if (!posRes)
            return StructuredFail("invalid_state", "/meshId", "Failed to read mesh vertex positions.");
        const MeshPositionsData& posData = *posRes;

        std::unordered_map<uint32_t, Vec3> vertPos;
        vertPos.reserve(posData.vertexIds.size());
        for (size_t i = 0; i < posData.vertexIds.size() && i < posData.positions.size(); ++i)
            vertPos.emplace(posData.vertexIds[i], posData.positions[i]);

        std::vector<MeshEdgeCurvePath> paths;
        std::string pathErr;
        if (!BuildMeshEdgeCurvePaths(endpoints, paths, &pathErr))
            return StructuredFail("invalid_state", "/edgeIds", std::move(pathErr));

        Mat4 meshWorld = Mat4::Identity();
        if (auto mat = scene.GetWorldMatrix(ctx, meshId.c_str()))
            meshWorld = *mat;

        std::vector<std::vector<Vec3>> worldPoints;
        worldPoints.reserve(paths.size());
        for (const MeshEdgeCurvePath& path : paths) {
            std::vector<Vec3> pts;
            pts.reserve(path.vertices.size());
            for (uint32_t vid : path.vertices) {
                const auto it = vertPos.find(vid);
                if (it == vertPos.end()) {
                    return StructuredFail("invalid_state", "/edgeIds",
                                          "Selected edge path references a missing mesh vertex.");
                }
                pts.push_back(meshWorld.TransformPoint(it->second));
            }
            worldPoints.push_back(std::move(pts));
        }

        auto undoBatch = scene.BeginUndoGroup(ctx, "Create Curves From Mesh Edges");
        std::vector<std::string> createdIds;
        createdIds.reserve(paths.size());
        for (size_t i = 0; i < paths.size(); ++i) {
            const std::string curveName = paths.size() == 1u
                ? baseName
                : (baseName + " " + std::to_string(i + 1u));
            auto created = scene.CreatePrim(ctx, "curve", nullptr, curveName.c_str());
            if (!created)
                return CommandOutcome::Fail(created.Message().empty() ? "Failed to create curve." : created.Message());
            std::string createdId = *created;

            CurveStateData state;
            state.id = createdId;
            state.controlPoints = std::move(worldPoints[i]);
            state.curveVertexCounts = {static_cast<int32_t>(state.controlPoints.size())};
            state.interpolation = InterpolationType::Linear;
            state.closed = paths[i].closed;
            std::string writeErr;
            if (!WriteCurveToScene(host, ctx, createdId, state, &writeErr))
                return CommandOutcome::Fail(writeErr.empty() ? "Failed to author curve points." : writeErr);

            createdIds.push_back(std::move(createdId));
        }
        if (undoBatch && undoBatch->Active())
            (void)undoBatch->Commit();

        Selection sel(host);
        if (sel && !createdIds.empty()) {
            sel.SetMode(CLAY_SELECT_OBJECT, nullptr, ctx);
            std::vector<const char*> ptrs;
            ptrs.reserve(createdIds.size());
            for (const std::string& cid : createdIds) ptrs.push_back(cid.c_str());
            sel.SetSelectedObjects(ptrs, CLAY_SEL_OP_REPLACE, createdIds.back().c_str(), ctx);
        }

        std::vector<uint8_t> undoPayload = EncodePayloadBytes(Json::Object({
            {"createdIds", StringsToJson(createdIds)},
        }));

        const Json canonical = Json::Object({
            {"meshId", Json(meshId)},
            {"edgeIds", UIntsToJson(edgeIds)},
            {"name", Json(baseName)},
        });
        const Json data = Json::Object({
            {"createdIds", StringsToJson(createdIds)},
            {"curveCount", Json(static_cast<int64_t>(createdIds.size()))},
        });
        return OkWithCanonical(data, canonical, std::move(undoPayload));
    };
    spec.redo = [host](ClayCommandContext* ctx, std::span<const uint8_t> payload) -> Result<void> {
        Json doc;
        if (!DecodeSelectionPayload(payload, doc)) return Result<void>::Success();
        const Json* idsVal = doc.Get("createdIds");
        if (!idsVal || !idsVal->IsArray() || idsVal->AsArray().empty())
            return Result<void>::Success();
        Selection sel(host);
        if (!sel) return Result<void>::Success();
        std::vector<std::string> ids;
        std::vector<const char*> ptrs;
        for (const Json& item : idsVal->AsArray()) {
            if (item.IsString()) ids.push_back(item.AsString());
        }
        ptrs.reserve(ids.size());
        for (const std::string& s : ids) ptrs.push_back(s.c_str());
        if (!ptrs.empty()) {
            sel.SetMode(CLAY_SELECT_OBJECT, nullptr, ctx);
            sel.SetSelectedObjects(ptrs, CLAY_SEL_OP_REPLACE, ptrs.back(), ctx);
        }
        return Result<void>::Success();
    };
    return spec;
}

} // namespace

bool RegisterCurveCommands(const HostContext& host,
                           CommandRegistry& registry,
                           std::string& outError) {
    auto reg = [&](CommandSpec spec) -> bool {
        auto res = registry.Register(host, std::move(spec));
        if (!res) {
            outError = res.Message().empty() ? "Failed to register curve command." : res.Message();
            return false;
        }
        return true;
    };
    return reg(MakeCurveCreateSpec(host)) &&
           reg(MakeCurveAddPointSpec(host)) &&
           reg(MakeCurveCloseSpec(host)) &&
           reg(MakeCurveRemovePointSpec(host)) &&
           reg(MakeCurveSetPointSpec(host)) &&
           reg(MakeCurveSetPointsSpec(host)) &&
           reg(MakeCurveSetStateSpec(host)) &&
           reg(MakeCurveSetInterpolationSpec(host)) &&
           reg(MakeCurveSmoothTangentsSpec(host)) &&
           reg(MakeCurveQuerySpec(host)) &&
           reg(MakeCurveDistanceToParamSpec(host)) &&
           reg(MakeCurveParamToDistanceSpec(host)) &&
           reg(MakeCurveGetStateSpec(host)) &&
           reg(MakeCurveSampleSpec(host)) &&
           reg(MakeCurveResampleSpec(host)) &&
           reg(MakeCurveCreateFromMeshEdgesSpec(host));
}

} // namespace clay::curves
