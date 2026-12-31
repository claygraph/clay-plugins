#include "SurfaceJson.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <initializer_list>
#include <set>
#include <sstream>
#include <string_view>
#include <utility>

namespace clay::surface_modeling {
namespace {

using clay::ext::Json;

constexpr size_t kMaxGeneratorSections = 256u;
constexpr size_t kMaxGeneratorSegments = 4096u;
constexpr size_t kMaxProfileSegments = 1024u;
constexpr size_t kMaxOutputNameBytes = 128u;

class StableHash64 {
public:
    void Bytes(const void* data, size_t size) {
        const auto* bytes = static_cast<const unsigned char*>(data);
        for (size_t index = 0; index < size; ++index) {
            value_ ^= static_cast<uint64_t>(bytes[index]);
            value_ *= 1099511628211ull;
        }
    }
    template <typename T>
    void Scalar(const T& value) {
        Bytes(&value, sizeof(value));
    }
    void Float(float value) {
        if (value == 0.0f) value = 0.0f;
        Scalar(std::bit_cast<uint32_t>(value));
    }
    std::string Hex() const {
        std::ostringstream stream;
        stream << std::hex << std::setfill('0') << std::setw(16) << value_;
        return stream.str();
    }

private:
    uint64_t value_ = 1469598103934665603ull;
};

std::string ChildPath(std::string_view parent, std::string_view child) {
    std::string out(parent);
    out.push_back('/');
    out.append(child);
    return out;
}

bool Fail(DecodeError* error, std::string code, std::string path, std::string message) {
    if (error) {
        error->code = std::move(code);
        error->path = std::move(path);
        error->message = std::move(message);
    }
    return false;
}

bool ExactObject(const Json& value,
                 std::string_view path,
                 std::initializer_list<std::string_view> allowed,
                 DecodeError* error) {
    if (!value.IsObject())
        return Fail(error, "invalid_type", std::string(path), "Expected object.");
    std::set<std::string_view> names(allowed.begin(), allowed.end());
    for (const auto& [key, ignored] : value.AsObject()) {
        (void)ignored;
        if (!names.contains(key)) {
            return Fail(error, "unknown_property", ChildPath(path, key),
                        "Property is not declared by this exact argument shape.");
        }
    }
    return true;
}

bool DecodeString(const Json& value, std::string_view path, std::string& out, DecodeError* error) {
    if (!value.IsString())
        return Fail(error, "invalid_type", std::string(path), "Expected string.");
    out = value.AsString();
    return true;
}

bool DecodeBool(const Json& value, std::string_view path, bool& out, DecodeError* error) {
    if (!value.IsBool())
        return Fail(error, "invalid_type", std::string(path), "Expected boolean.");
    out = value.AsBool();
    return true;
}

bool DecodeFloat(const Json& value, std::string_view path, float& out, DecodeError* error) {
    if (!value.IsNumber())
        return Fail(error, "invalid_type", std::string(path), "Expected finite number.");
    const double d = value.AsDouble();
    if (!std::isfinite(d))
        return Fail(error, "invalid_type", std::string(path), "Expected finite number.");
    out = static_cast<float>(d);
    if (!std::isfinite(out)) {
        return Fail(error, "invalid_value", std::string(path),
                    "Number is outside finite single-precision range.");
    }
    return true;
}

bool DecodeSize(const Json& value, std::string_view path, size_t& out, DecodeError* error) {
    if (!value.IsNumber())
        return Fail(error, "invalid_type", std::string(path), "Expected non-negative integer.");
    if (value.IsInt()) {
        const int64_t iv = value.AsInt();
        if (iv < 0 || iv > 9007199254740991LL)
            return Fail(error, "invalid_type", std::string(path), "Expected non-negative integer.");
        out = static_cast<size_t>(iv);
        return true;
    }
    const double d = value.AsDouble();
    if (!std::isfinite(d) || d < 0.0 || std::floor(d) != d || d > 9007199254740991.0)
        return Fail(error, "invalid_type", std::string(path), "Expected non-negative integer.");
    out = static_cast<size_t>(d);
    return true;
}

bool DecodeVec2(const Json& value, std::string_view path, Vec2& out, DecodeError* error) {
    if (!value.IsArray() || value.Size() != 2u)
        return Fail(error, "invalid_type", std::string(path), "Expected 2-element number array.");
    return DecodeFloat(value[0], ChildPath(path, "0"), out.x, error) &&
           DecodeFloat(value[1], ChildPath(path, "1"), out.y, error);
}

bool DecodeVec3(const Json& value, std::string_view path, Vec3& out, DecodeError* error) {
    if (!value.IsArray() || value.Size() != 3u)
        return Fail(error, "invalid_type", std::string(path), "Expected 3-element number array.");
    return DecodeFloat(value[0], ChildPath(path, "0"), out.x, error) &&
           DecodeFloat(value[1], ChildPath(path, "1"), out.y, error) &&
           DecodeFloat(value[2], ChildPath(path, "2"), out.z, error);
}

bool DecodeVec3Array(const Json& value,
                     std::string_view path,
                     std::vector<Vec3>& out,
                     DecodeError* error) {
    if (!value.IsArray())
        return Fail(error, "invalid_type", std::string(path), "Expected array.");
    const auto& arr = value.AsArray();
    out.clear();
    out.reserve(arr.size());
    for (size_t i = 0; i < arr.size(); ++i) {
        Vec3 pt;
        if (!DecodeVec3(arr[i], ChildPath(path, std::to_string(i)), pt, error))
            return false;
        out.push_back(pt);
    }
    return true;
}

class FieldReader {
public:
    FieldReader(const Json& source, std::string basePath, DecodeError* error)
        : source_(source), basePath_(std::move(basePath)), error_(error) {}

    const Json& Source() const noexcept { return source_; }
    bool Has(std::string_view key) const noexcept { return source_.Get(key) != nullptr; }

    bool Required(std::string_view key, std::string& out) const {
        const Json* v = RequireKey(key);
        return v && DecodeString(*v, ChildPath(basePath_, key), out, error_);
    }
    bool Required(std::string_view key, float& out) const {
        const Json* v = RequireKey(key);
        return v && DecodeFloat(*v, ChildPath(basePath_, key), out, error_);
    }
    bool Required(std::string_view key, size_t& out) const {
        const Json* v = RequireKey(key);
        return v && DecodeSize(*v, ChildPath(basePath_, key), out, error_);
    }
    bool Required(std::string_view key, Vec2& out) const {
        const Json* v = RequireKey(key);
        return v && DecodeVec2(*v, ChildPath(basePath_, key), out, error_);
    }
    bool Required(std::string_view key, Vec3& out) const {
        const Json* v = RequireKey(key);
        return v && DecodeVec3(*v, ChildPath(basePath_, key), out, error_);
    }
    bool Required(std::string_view key, std::vector<Vec3>& out) const {
        const Json* v = RequireKey(key);
        return v && DecodeVec3Array(*v, ChildPath(basePath_, key), out, error_);
    }

    template <typename T, typename Fn>
    bool RequiredWith(std::string_view key, T& out, Fn&& fn) const {
        const Json* v = RequireKey(key);
        return v && fn(*v, ChildPath(basePath_, key), out, error_);
    }

    bool Optional(std::string_view key, std::optional<std::string>& out) const {
        const Json* v = source_.Get(key);
        if (!v) {
            out.reset();
            return true;
        }
        std::string decoded;
        if (!DecodeString(*v, ChildPath(basePath_, key), decoded, error_))
            return false;
        out = std::move(decoded);
        return true;
    }

    bool Defaulted(std::string_view key, std::string& out, std::string def) const {
        const Json* v = source_.Get(key);
        if (!v) { out = std::move(def); return true; }
        return DecodeString(*v, ChildPath(basePath_, key), out, error_);
    }
    bool Defaulted(std::string_view key, bool& out, bool def) const {
        const Json* v = source_.Get(key);
        if (!v) { out = def; return true; }
        return DecodeBool(*v, ChildPath(basePath_, key), out, error_);
    }
    bool Defaulted(std::string_view key, float& out, float def) const {
        const Json* v = source_.Get(key);
        if (!v) { out = def; return true; }
        return DecodeFloat(*v, ChildPath(basePath_, key), out, error_);
    }
    bool Defaulted(std::string_view key, size_t& out, size_t def) const {
        const Json* v = source_.Get(key);
        if (!v) { out = def; return true; }
        return DecodeSize(*v, ChildPath(basePath_, key), out, error_);
    }
    bool Defaulted(std::string_view key, Vec3& out, Vec3 def) const {
        const Json* v = source_.Get(key);
        if (!v) { out = def; return true; }
        return DecodeVec3(*v, ChildPath(basePath_, key), out, error_);
    }

private:
    const Json* RequireKey(std::string_view key) const {
        const Json* v = source_.Get(key);
        if (!v) {
            Fail(error_, "missing_required", ChildPath(basePath_, key),
                 "Required property is missing.");
            return nullptr;
        }
        return v;
    }

    const Json& source_;
    std::string basePath_;
    DecodeError* error_ = nullptr;
};

Json EncodeVec3(Vec3 value) {
    return Json::Array({Json(static_cast<double>(value.x)),
                        Json(static_cast<double>(value.y)),
                        Json(static_cast<double>(value.z))});
}

bool IsNonZero(Vec3 value) noexcept { return value.LengthSq() > 1.0e-16f; }
bool PositiveFinite(float value) noexcept { return std::isfinite(value) && value > 0.0f; }

const char* InterpolationName(CurveRailInterpolation value) noexcept {
    return value == CurveRailInterpolation::Linear ? "Linear" : "CatmullRom";
}

const char* SamplingModeName(CurveRailSamplingMode value) noexcept {
    switch (value) {
        case CurveRailSamplingMode::ControlPoints: return "controlPoints";
        case CurveRailSamplingMode::UniformCount: return "uniformCount";
        case CurveRailSamplingMode::MaxSegmentLength: return "maxSegmentLength";
    }
    return "controlPoints";
}

const char* WindingName(SurfaceWinding value) noexcept {
    return value == SurfaceWinding::CounterClockwise ? "counterClockwise" : "clockwise";
}

bool DecodeWinding(const Json& value, std::string_view path, SurfaceWinding& output, DecodeError* error) {
    std::string s;
    if (!DecodeString(value, path, s, error)) return false;
    if (s == "counterClockwise") { output = SurfaceWinding::CounterClockwise; return true; }
    if (s == "clockwise") { output = SurfaceWinding::Clockwise; return true; }
    return Fail(error, "invalid_enum", std::string(path), "Unknown surface winding.");
}

bool DecodeOutput(const FieldReader& reader,
                  std::string defaultName,
                  SurfaceOutputOptions& output,
                  DecodeError* error) {
    std::optional<std::string> requestedName;
    if (!reader.Optional("name", requestedName) || !reader.Optional("id", output.id))
        return false;
    output.name = requestedName ? *requestedName : std::move(defaultName);
    if ((requestedName && output.name.empty()) || output.name.size() > kMaxOutputNameBytes) {
        return Fail(error, "invalid_value", "/name",
                    "An explicit output name must contain 1 to 128 bytes.");
    }
    if (output.id && output.id->empty())
        return Fail(error, "invalid_value", "/id", "Exact output id cannot be empty.");
    if (const Json* winding = reader.Source().Get("winding")) {
        if (!DecodeWinding(*winding, "/winding", output.winding, error))
            return false;
    }
    return reader.Defaulted("generateUVs", output.generateUVs, true);
}

void EncodeOutput(Json& object, const SurfaceOutputOptions& output) {
    if (!output.name.empty()) object.Set("name", output.name);
    if (output.id) object.Set("id", *output.id);
    object.Set("winding", WindingName(output.winding));
    object.Set("generateUVs", output.generateUVs);
}

bool ValidateCurveRailValue(const CurveRailValue& value, std::string_view path, DecodeError* error) {
    if (value.interpolation != CurveRailInterpolation::Linear) {
        return Fail(error, "unsupported_interpolation", ChildPath(path, "interpolation"),
                    "Virtual rails support Linear interpolation only.");
    }
    if (value.space != CurveRailCoordinateSpace::World) {
        return Fail(error, "unsupported_coordinate_space", ChildPath(path, "space"),
                    "Virtual rails must use world space.");
    }
    if (value.points.size() < 2u || value.points.size() > kMaxInlineCurveRailPoints) {
        return Fail(error, "array_size_out_of_range", ChildPath(path, "points"),
                    "Rail point count must be between 2 and " +
                        std::to_string(kMaxInlineCurveRailPoints) + ".");
    }
    for (size_t i = 0; i < value.points.size(); ++i) {
        if (!IsFinite(value.points[i])) {
            return Fail(error, "invalid_value",
                        ChildPath(ChildPath(path, "points"), std::to_string(i)),
                        "Rail points must be finite.");
        }
    }
    if (value.referenceFrame) {
        const auto& f = *value.referenceFrame;
        if (!IsFinite(f.origin) || !IsFinite(f.xAxis) || !IsFinite(f.yAxis) ||
            !IsFinite(f.zAxis) || !IsNonZero(f.xAxis) || !IsNonZero(f.yAxis) ||
            !IsNonZero(f.zAxis)) {
            return Fail(error, "invalid_reference_frame", ChildPath(path, "frame"),
                        "Rail reference-frame origin and axes must be finite, and each axis must be non-zero.");
        }
    }
    return true;
}

bool DecodeOutputFields(const Json& arguments,
                        std::string defaultName,
                        SurfaceOutputOptions& output,
                        DecodeError* error) {
    FieldReader reader(arguments, {}, error);
    return DecodeOutput(reader, std::move(defaultName), output, error);
}

Json EncodeReferenceFrame(const CurveRailReferenceFrame& frame) {
    return Json::Object({
        {"origin", EncodeVec3(frame.origin)},
        {"xAxis", EncodeVec3(frame.xAxis)},
        {"yAxis", EncodeVec3(frame.yAxis)},
        {"zAxis", EncodeVec3(frame.zAxis)},
    });
}

bool DecodeReferenceFrame(const Json& value,
                          std::string_view path,
                          CurveRailReferenceFrame& output,
                          DecodeError* error) {
    if (!ExactObject(value, path, {"origin", "xAxis", "yAxis", "zAxis"}, error))
        return false;
    FieldReader reader(value, std::string(path), error);
    return reader.Required("origin", output.origin) &&
           reader.Required("xAxis", output.xAxis) &&
           reader.Required("yAxis", output.yAxis) &&
           reader.Required("zAxis", output.zAxis);
}

Json EncodeRevolveAxis(const RevolveAxisSpecification& spec) {
    if (std::holds_alternative<RevolveOpenEndsAxis>(spec.value)) {
        return Json::Object({{"mode", "openEnds"}, {"flip", spec.flip}});
    }
    if (const auto* directional = std::get_if<RevolveDirectionalAxis>(&spec.value)) {
        Json direction = Json::Object();
        if (const auto* cardinal = std::get_if<RevolveCardinalAxis>(&directional->direction)) {
            const char* axis = *cardinal == RevolveCardinalAxis::X ? "x"
                : *cardinal == RevolveCardinalAxis::Y ? "y" : "z";
            direction = Json::Object({{"kind", "cardinal"}, {"axis", axis}});
        } else {
            direction = Json::Object({
                {"kind", "vector"},
                {"vector", EncodeVec3(std::get<Vec3>(directional->direction))},
            });
        }
        const auto anchorName = [](RevolveAxisAnchorMode mode) -> const char* {
            switch (mode) {
                case RevolveAxisAnchorMode::NearestEndpoint: return "nearestEndpoint";
                case RevolveAxisAnchorMode::CurveOrigin: return "curveOrigin";
                case RevolveAxisAnchorMode::BoundsCenter: return "boundsCenter";
                case RevolveAxisAnchorMode::StartPoint: return "startPoint";
                case RevolveAxisAnchorMode::EndPoint: return "endPoint";
                case RevolveAxisAnchorMode::Point: return "point";
            }
            return "nearestEndpoint";
        };
        Json anchor = Json::Object({{"mode", anchorName(directional->anchor.mode)}});
        if (directional->anchor.mode == RevolveAxisAnchorMode::Point)
            anchor.Set("point", EncodeVec3(directional->anchor.point));
        return Json::Object({
            {"mode", "directional"},
            {"space", directional->space == RevolveAxisSpace::Local ? "local" : "global"},
            {"direction", std::move(direction)},
            {"anchor", std::move(anchor)},
            {"flip", spec.flip},
        });
    }
    const auto& explicitAxis = std::get<RevolveExplicitAxis>(spec.value);
    return Json::Object({
        {"mode", "explicit"},
        {"origin", EncodeVec3(explicitAxis.origin)},
        {"direction", EncodeVec3(explicitAxis.direction)},
        {"flip", spec.flip},
    });
}

bool DecodeRevolveAxis(const Json& value,
                       std::string_view path,
                       RevolveAxisSpecification& output,
                       DecodeError* error) {
    if (!value.IsObject())
        return Fail(error, "invalid_type", std::string(path), "Revolve axis must be an object.");
    FieldReader reader(value, std::string(path), error);
    std::string mode;
    if (!reader.Required("mode", mode)) return false;
    if (mode == "openEnds") {
        if (!ExactObject(value, path, {"mode", "flip"}, error) ||
            !reader.Defaulted("flip", output.flip, false)) {
            return false;
        }
        output.value = RevolveOpenEndsAxis{};
        return true;
    }
    if (mode == "explicit") {
        if (!ExactObject(value, path, {"mode", "origin", "direction", "flip"}, error))
            return false;
        RevolveExplicitAxis axis;
        if (!reader.Required("origin", axis.origin) ||
            !reader.Required("direction", axis.direction) ||
            !reader.Defaulted("flip", output.flip, false)) {
            return false;
        }
        if (!IsNonZero(axis.direction)) {
            return Fail(error, "invalid_value", ChildPath(path, "direction"),
                        "Axis direction must be finite and non-zero.");
        }
        output.value = axis;
        return true;
    }
    if (mode != "directional")
        return Fail(error, "invalid_discriminator", ChildPath(path, "mode"), "Unknown revolve axis mode.");
    if (!ExactObject(value, path, {"mode", "space", "direction", "anchor", "flip"}, error))
        return false;
    RevolveDirectionalAxis axis;
    std::string space;
    if (!reader.Required("space", space) || !reader.Defaulted("flip", output.flip, false))
        return false;
    if (space == "local") axis.space = RevolveAxisSpace::Local;
    else if (space == "global") axis.space = RevolveAxisSpace::Global;
    else return Fail(error, "invalid_enum", ChildPath(path, "space"), "Unknown directional-axis space.");

    const Json* direction = value.Get("direction");
    if (!direction)
        return Fail(error, "missing_required", ChildPath(path, "direction"), "Required property is missing.");
    if (!direction->IsObject())
        return Fail(error, "invalid_type", ChildPath(path, "direction"), "Directional axis direction must be an object.");
    const std::string dirPath = ChildPath(path, "direction");
    FieldReader dirReader(*direction, dirPath, error);
    std::string dirKind;
    if (!dirReader.Required("kind", dirKind)) return false;
    if (dirKind == "cardinal") {
        if (!ExactObject(*direction, dirPath, {"kind", "axis"}, error)) return false;
        std::string cardinalName;
        if (!dirReader.Required("axis", cardinalName)) return false;
        if (cardinalName == "x") axis.direction = RevolveCardinalAxis::X;
        else if (cardinalName == "y") axis.direction = RevolveCardinalAxis::Y;
        else if (cardinalName == "z") axis.direction = RevolveCardinalAxis::Z;
        else return Fail(error, "invalid_enum", ChildPath(dirPath, "axis"), "Unknown cardinal axis.");
    } else if (dirKind == "vector") {
        if (!ExactObject(*direction, dirPath, {"kind", "vector"}, error)) return false;
        Vec3 custom;
        if (!dirReader.Required("vector", custom)) return false;
        if (!IsNonZero(custom)) {
            return Fail(error, "invalid_value", ChildPath(dirPath, "vector"),
                        "Custom axis vector must be finite and non-zero.");
        }
        axis.direction = custom;
    } else {
        return Fail(error, "invalid_discriminator", ChildPath(dirPath, "kind"),
                    "Unknown directional-axis direction kind.");
    }

    const Json* anchor = value.Get("anchor");
    if (!anchor)
        return Fail(error, "missing_required", ChildPath(path, "anchor"), "Required property is missing.");
    if (!anchor->IsObject())
        return Fail(error, "invalid_type", ChildPath(path, "anchor"), "Directional axis anchor must be an object.");
    const std::string anchorPath = ChildPath(path, "anchor");
    FieldReader anchorReader(*anchor, anchorPath, error);
    std::string anchorMode;
    if (!anchorReader.Required("mode", anchorMode)) return false;
    const bool pointAnchor = anchorMode == "point";
    if (!ExactObject(*anchor, anchorPath,
                     pointAnchor ? std::initializer_list<std::string_view>{"mode", "point"}
                                 : std::initializer_list<std::string_view>{"mode"},
                     error)) {
        return false;
    }
    if (anchorMode == "nearestEndpoint") axis.anchor.mode = RevolveAxisAnchorMode::NearestEndpoint;
    else if (anchorMode == "curveOrigin") axis.anchor.mode = RevolveAxisAnchorMode::CurveOrigin;
    else if (anchorMode == "boundsCenter") axis.anchor.mode = RevolveAxisAnchorMode::BoundsCenter;
    else if (anchorMode == "startPoint") axis.anchor.mode = RevolveAxisAnchorMode::StartPoint;
    else if (anchorMode == "endPoint") axis.anchor.mode = RevolveAxisAnchorMode::EndPoint;
    else if (pointAnchor) {
        axis.anchor.mode = RevolveAxisAnchorMode::Point;
        if (!anchorReader.Required("point", axis.anchor.point)) return false;
    } else {
        return Fail(error, "invalid_enum", ChildPath(anchorPath, "mode"), "Unknown revolve axis anchor.");
    }
    output.value = axis;
    return true;
}

Json EncodeLoftSection(const LoftSectionRequest& section) {
    return Json::Object({
        {"rail", EncodeCurveRailSource(section.rail)},
        {"reverse", section.reverse},
        {"seamOffset", static_cast<int64_t>(section.seamOffset)},
    });
}

bool DecodeLoftSection(const Json& value, std::string_view path, LoftSectionRequest& output, DecodeError* error) {
    if (!ExactObject(value, path, {"rail", "reverse", "seamOffset"}, error))
        return false;
    FieldReader reader(value, std::string(path), error);
    return reader.RequiredWith("rail", output.rail, DecodeCurveRailSource) &&
           reader.Defaulted("reverse", output.reverse, false) &&
           reader.Defaulted("seamOffset", output.seamOffset, size_t{0});
}

bool DecodeSweepProfile(const Json& value, std::string_view path, SweepProfile& output, DecodeError* error) {
    if (!value.IsObject())
        return Fail(error, "invalid_type", std::string(path), "Sweep profile must be an object.");
    FieldReader reader(value, std::string(path), error);
    std::string kind;
    if (!reader.Required("kind", kind)) return false;
    if (kind == "rail") {
        if (!ExactObject(value, path, {"kind", "rail", "sampling"}, error)) return false;
        SweepRailProfile profile;
        if (!reader.RequiredWith("rail", profile.rail, DecodeCurveRailSource)) return false;
        if (const Json* sampling = value.Get("sampling")) {
            if (!DecodeSamplingPolicy(*sampling, ChildPath(path, "sampling"), profile.sampling, error))
                return false;
        }
        output.value = std::move(profile);
        return true;
    }
    if (kind == "circle") {
        if (!ExactObject(value, path, {"kind", "radius", "segments"}, error)) return false;
        SweepCircleProfile profile;
        if (!reader.Required("radius", profile.radius) ||
            !reader.Defaulted("segments", profile.segments, size_t{16})) {
            return false;
        }
        if (!PositiveFinite(profile.radius) || profile.segments < 3u ||
            profile.segments > kMaxProfileSegments) {
            return Fail(error, "invalid_value", std::string(path),
                        "Circle radius must be positive and segments must be between 3 and 1024.");
        }
        output.value = profile;
        return true;
    }
    if (kind == "rectangle") {
        if (!ExactObject(value, path,
                         {"kind", "width", "height", "widthSubdivisions", "heightSubdivisions"}, error)) {
            return false;
        }
        SweepRectangleProfile profile;
        if (!reader.Required("width", profile.width) ||
            !reader.Required("height", profile.height) ||
            !reader.Defaulted("widthSubdivisions", profile.widthSubdivisions, size_t{1}) ||
            !reader.Defaulted("heightSubdivisions", profile.heightSubdivisions, size_t{1})) {
            return false;
        }
        if (!PositiveFinite(profile.width) || !PositiveFinite(profile.height) ||
            profile.widthSubdivisions < 1u || profile.heightSubdivisions < 1u ||
            profile.widthSubdivisions > kMaxProfileSegments ||
            profile.heightSubdivisions > kMaxProfileSegments) {
            return Fail(error, "invalid_value", std::string(path),
                        "Rectangle dimensions must be positive and subdivisions must be between 1 and 1024.");
        }
        output.value = profile;
        return true;
    }
    if (kind == "ribbon") {
        if (!ExactObject(value, path, {"kind", "width", "subdivisions"}, error)) return false;
        SweepRibbonProfile profile;
        if (!reader.Required("width", profile.width) ||
            !reader.Defaulted("subdivisions", profile.subdivisions, size_t{1})) {
            return false;
        }
        if (!PositiveFinite(profile.width) || profile.subdivisions < 1u ||
            profile.subdivisions > kMaxProfileSegments) {
            return Fail(error, "invalid_value", std::string(path),
                        "Ribbon width must be positive and subdivisions must be between 1 and 1024.");
        }
        output.value = profile;
        return true;
    }
    return Fail(error, "invalid_discriminator", ChildPath(path, "kind"), "Unknown sweep profile kind.");
}

Json EncodeSweepProfile(const SweepProfile& profile) {
    if (const auto* rail = std::get_if<SweepRailProfile>(&profile.value)) {
        return Json::Object({
            {"kind", "rail"},
            {"rail", EncodeCurveRailSource(rail->rail)},
            {"sampling", EncodeSamplingPolicy(rail->sampling)},
        });
    }
    if (const auto* circle = std::get_if<SweepCircleProfile>(&profile.value)) {
        return Json::Object({
            {"kind", "circle"},
            {"radius", static_cast<double>(circle->radius)},
            {"segments", static_cast<int64_t>(circle->segments)},
        });
    }
    if (const auto* rect = std::get_if<SweepRectangleProfile>(&profile.value)) {
        return Json::Object({
            {"kind", "rectangle"},
            {"width", static_cast<double>(rect->width)},
            {"height", static_cast<double>(rect->height)},
            {"widthSubdivisions", static_cast<int64_t>(rect->widthSubdivisions)},
            {"heightSubdivisions", static_cast<int64_t>(rect->heightSubdivisions)},
        });
    }
    const auto& ribbon = std::get<SweepRibbonProfile>(profile.value);
    return Json::Object({
        {"kind", "ribbon"},
        {"width", static_cast<double>(ribbon.width)},
        {"subdivisions", static_cast<int64_t>(ribbon.subdivisions)},
    });
}

template <typename T, typename Decoder>
DecodeResult<T> DecodeExactRequest(const Json& arguments,
                                   std::initializer_list<std::string_view> allowed,
                                   Decoder&& decoder) {
    DecodeResult<T> result;
    if (!ExactObject(arguments, {}, allowed, &result.error))
        return result;
    T output{};
    FieldReader reader(arguments, {}, &result.error);
    if (!std::forward<Decoder>(decoder)(reader, output, &result.error))
        return result;
    result.value = std::move(output);
    return result;
}

bool DecodePatchSide(const Json& value, std::string_view path, PatchSideRequest& output, DecodeError* error) {
    if (!ExactObject(value, path, {"rail", "reverse"}, error)) return false;
    FieldReader reader(value, std::string(path), error);
    return reader.RequiredWith("rail", output.rail, DecodeCurveRailSource) &&
           reader.Defaulted("reverse", output.reverse, false);
}

bool DecodePatchBoundary(const Json& value, std::string_view path, PatchBoundaryRequest& output, DecodeError* error) {
    if (!value.IsObject())
        return Fail(error, "invalid_type", std::string(path), "Patch boundary must be an object.");
    FieldReader reader(value, std::string(path), error);
    std::string kind;
    if (!reader.Required("kind", kind)) return false;
    if (kind == "closedRail") {
        if (!ExactObject(value, path, {"kind", "rail", "sampling", "corners"}, error))
            return false;
        PatchClosedBoundaryRequest boundary;
        if (!reader.RequiredWith("rail", boundary.rail, DecodeCurveRailSource)) return false;
        if (const Json* sampling = value.Get("sampling")) {
            if (!DecodeSamplingPolicy(*sampling, ChildPath(path, "sampling"), boundary.sampling, error))
                return false;
        }
        if (const Json* corners = value.Get("corners")) {
            if (!corners->IsArray() || corners->Size() != 4u) {
                return Fail(error, "invalid_type", ChildPath(path, "corners"),
                            "Patch corners must contain exactly four normalized numbers.");
            }
            std::array<float, 4> decoded{};
            for (size_t i = 0; i < 4u; ++i) {
                if (!DecodeFloat((*corners)[i], ChildPath(ChildPath(path, "corners"), std::to_string(i)),
                                 decoded[i], error)) {
                    return false;
                }
            }
            boundary.corners = decoded;
        }
        output.value = std::move(boundary);
        return true;
    }
    if (kind == "fourSides") {
        if (!ExactObject(value, path, {"kind", "sides"}, error)) return false;
        const Json* sides = value.Get("sides");
        if (!sides || !sides->IsArray() || sides->Size() != 4u) {
            return Fail(error, "array_size_out_of_range", ChildPath(path, "sides"),
                        "A fourSides Patch boundary requires exactly four sides.");
        }
        PatchFourSideBoundaryRequest boundary;
        for (size_t i = 0; i < 4u; ++i) {
            if (!DecodePatchSide((*sides)[i], ChildPath(ChildPath(path, "sides"), std::to_string(i)),
                                 boundary.sides[i], error)) {
                return false;
            }
        }
        output.value = std::move(boundary);
        return true;
    }
    return Fail(error, "invalid_discriminator", ChildPath(path, "kind"), "Unknown Patch boundary kind.");
}

Json EncodePatchBoundary(const PatchBoundaryRequest& boundary) {
    if (const auto* closed = std::get_if<PatchClosedBoundaryRequest>(&boundary.value)) {
        Json encoded = Json::Object({
            {"kind", "closedRail"},
            {"rail", EncodeCurveRailSource(closed->rail)},
            {"sampling", EncodeSamplingPolicy(closed->sampling)},
        });
        if (closed->corners) {
            Json arr = Json::Array();
            for (float v : *closed->corners) arr.Push(static_cast<double>(v));
            encoded.Set("corners", std::move(arr));
        }
        return encoded;
    }
    const auto& four = std::get<PatchFourSideBoundaryRequest>(boundary.value);
    Json sides = Json::Array();
    for (const PatchSideRequest& side : four.sides) {
        sides.Push(Json::Object({
            {"rail", EncodeCurveRailSource(side.rail)},
            {"reverse", side.reverse},
        }));
    }
    return Json::Object({{"kind", "fourSides"}, {"sides", std::move(sides)}});
}

bool DecodePatchReferencePlane(const Json& value, std::string_view path, PatchReferencePlane& output, DecodeError* error) {
    if (!ExactObject(value, path, {"origin", "normal", "xAxis"}, error)) return false;
    FieldReader reader(value, std::string(path), error);
    return reader.Required("origin", output.origin) &&
           reader.Required("normal", output.normal) &&
           reader.Required("xAxis", output.xAxis);
}

bool DecodePatchResolution(const Json& value, std::string_view path, PatchResolutionOptions& output, DecodeError* error) {
    if (!ExactObject(value, path, {"targetEdgeLength", "maxInteriorPoints", "uSegments", "vSegments"}, error))
        return false;
    FieldReader reader(value, std::string(path), error);
    if (!reader.Defaulted("targetEdgeLength", output.targetEdgeLength, 0.0f) ||
        !reader.Defaulted("maxInteriorPoints", output.maxInteriorPoints, size_t{10000}) ||
        !reader.Defaulted("uSegments", output.uSegments, size_t{16}) ||
        !reader.Defaulted("vSegments", output.vSegments, size_t{16})) {
        return false;
    }
    if (!std::isfinite(output.targetEdgeLength) || output.targetEdgeLength < 0.0f ||
        output.maxInteriorPoints < 1u || output.maxInteriorPoints > kMaxIndexedMeshPoints ||
        output.uSegments < 2u || output.uSegments > 4096u ||
        output.vSegments < 2u || output.vSegments > 4096u) {
        return Fail(error, "invalid_value", std::string(path),
                    "Patch resolution must use a non-negative target edge length, bounded point limit, and 2-4096 U/V segments.");
    }
    return true;
}

bool DecodePatchFairing(const Json& value, std::string_view path, PatchFairingOptions& output, DecodeError* error) {
    if (!ExactObject(value, path, {"mode", "membraneWeight", "bendingWeight"}, error))
        return false;
    FieldReader reader(value, std::string(path), error);
    std::string mode;
    if (!reader.Defaulted("mode", mode, std::string("thinPlate")) ||
        !reader.Defaulted("membraneWeight", output.membraneWeight, 0.1f) ||
        !reader.Defaulted("bendingWeight", output.bendingWeight, 1.0f)) {
        return false;
    }
    if (mode == "none") output.mode = PatchFairingMode::None;
    else if (mode == "membrane") output.mode = PatchFairingMode::Membrane;
    else if (mode == "thinPlate") output.mode = PatchFairingMode::ThinPlate;
    else if (mode == "membraneAndBending") output.mode = PatchFairingMode::MembraneAndBending;
    else return Fail(error, "invalid_enum", ChildPath(path, "mode"), "Unknown Patch fairing mode.");
    if (!std::isfinite(output.membraneWeight) || !std::isfinite(output.bendingWeight) ||
        output.membraneWeight < 0.0f || output.bendingWeight < 0.0f) {
        return Fail(error, "invalid_value", std::string(path),
                    "Patch fairing weights must be finite and non-negative.");
    }
    return true;
}

bool DecodePatchConstraint(const Json& value, std::string_view path, PatchPositionConstraint& output, DecodeError* error) {
    if (!ExactObject(value, path, {"kind", "uv", "position", "weight", "hard", "radius", "falloff"}, error))
        return false;
    FieldReader reader(value, std::string(path), error);
    std::string kind;
    if (!reader.Required("kind", kind) || kind != "position") {
        return Fail(error, "invalid_discriminator", ChildPath(path, "kind"),
                    "Patch supports position constraints.");
    }
    std::string falloff;
    if (!reader.Required("uv", output.uv) ||
        !reader.Required("position", output.position) ||
        !reader.Defaulted("weight", output.weight, 1.0f) ||
        !reader.Defaulted("hard", output.hard, true) ||
        !reader.Defaulted("radius", output.radius, 0.0f) ||
        !reader.Defaulted("falloff", falloff, std::string("smoothStep"))) {
        return false;
    }
    if (falloff == "linear") output.falloff = PatchConstraintFalloffMode::Linear;
    else if (falloff == "smoothStep") output.falloff = PatchConstraintFalloffMode::SmoothStep;
    else if (falloff == "smootherStep") output.falloff = PatchConstraintFalloffMode::SmootherStep;
    else return Fail(error, "invalid_enum", ChildPath(path, "falloff"), "Unknown Patch constraint falloff.");
    if (!std::isfinite(output.radius) || output.radius < 0.0f) {
        return Fail(error, "invalid_value", ChildPath(path, "radius"),
                    "Patch constraint radius must be finite and non-negative.");
    }
    return true;
}

const char* PatchTopologyName(PatchTopologyMode mode) noexcept {
    switch (mode) {
        case PatchTopologyMode::Automatic: return "automatic";
        case PatchTopologyMode::Triangulated: return "triangulated";
        case PatchTopologyMode::RectangularQuads: return "rectangularQuads";
    }
    return "automatic";
}

const char* PatchParameterizationName(PatchParameterizationMode mode) noexcept {
    switch (mode) {
        case PatchParameterizationMode::Automatic: return "automatic";
        case PatchParameterizationMode::BestFitPlane: return "bestFitPlane";
        case PatchParameterizationMode::ReferencePlane: return "referencePlane";
        case PatchParameterizationMode::HarmonicDisk: return "harmonicDisk";
    }
    return "automatic";
}

const char* PatchFairingName(PatchFairingMode mode) noexcept {
    switch (mode) {
        case PatchFairingMode::None: return "none";
        case PatchFairingMode::Membrane: return "membrane";
        case PatchFairingMode::ThinPlate: return "thinPlate";
        case PatchFairingMode::MembraneAndBending: return "membraneAndBending";
    }
    return "thinPlate";
}

const char* PatchConstraintFalloffName(PatchConstraintFalloffMode mode) noexcept {
    switch (mode) {
        case PatchConstraintFalloffMode::Linear: return "linear";
        case PatchConstraintFalloffMode::SmoothStep: return "smoothStep";
        case PatchConstraintFalloffMode::SmootherStep: return "smootherStep";
    }
    return "smoothStep";
}

} // namespace

bool DecodeCurveRailValue(const Json& value, std::string_view path, CurveRailValue& output, DecodeError* error) {
    if (!ExactObject(value, path, {"interpolation", "closed", "space", "points", "frame"}, error))
        return false;
    FieldReader reader(value, std::string(path), error);
    std::string interpolation;
    std::string space;
    if (!reader.Defaulted("interpolation", interpolation, std::string("Linear")) ||
        !reader.Defaulted("closed", output.closed, false) ||
        !reader.Defaulted("space", space, std::string("world")) ||
        !reader.Required("points", output.points)) {
        return false;
    }
    if (const Json* frame = value.Get("frame")) {
        CurveRailReferenceFrame decoded;
        if (!DecodeReferenceFrame(*frame, ChildPath(path, "frame"), decoded, error))
            return false;
        output.referenceFrame = decoded;
    }
    if (interpolation == "Linear") output.interpolation = CurveRailInterpolation::Linear;
    else if (interpolation == "CatmullRom") output.interpolation = CurveRailInterpolation::CatmullRom;
    else return Fail(error, "invalid_enum", ChildPath(path, "interpolation"), "Unknown rail interpolation.");
    if (space != "world")
        return Fail(error, "invalid_enum", ChildPath(path, "space"), "Unknown rail coordinate space.");
    output.space = CurveRailCoordinateSpace::World;
    return ValidateCurveRailValue(output, path, error);
}

Json EncodeCurveRailValue(const CurveRailValue& value) {
    Json points = Json::Array();
    for (const Vec3& pt : value.points) points.Push(EncodeVec3(pt));
    Json encoded = Json::Object({
        {"interpolation", InterpolationName(value.interpolation)},
        {"closed", value.closed},
        {"space", "world"},
        {"points", std::move(points)},
    });
    if (value.referenceFrame)
        encoded.Set("frame", EncodeReferenceFrame(*value.referenceFrame));
    return encoded;
}

bool DecodeCurveRailSource(const Json& value, std::string_view path, CurveRailSource& output, DecodeError* error) {
    if (!value.IsObject())
        return Fail(error, "invalid_type", std::string(path), "Curve rail source must be an object.");
    FieldReader reader(value, std::string(path), error);
    std::string kind;
    if (!reader.Required("kind", kind)) return false;

    if (kind == "curveObject") {
        if (!ExactObject(value, path, {"kind", "curveId", "expectedRevision"}, error)) return false;
        CurveObjectRailSource source;
        if (!reader.Required("curveId", source.curveId) ||
            !reader.Optional("expectedRevision", source.expectedRevision)) {
            return false;
        }
        if (source.curveId.empty())
            return Fail(error, "invalid_value", ChildPath(path, "curveId"), "CurveObject id cannot be empty.");
        if (source.expectedRevision && source.expectedRevision->empty())
            return Fail(error, "invalid_value", ChildPath(path, "expectedRevision"), "Expected revision cannot be empty.");
        output.value = std::move(source);
        return true;
    }
    if (kind == "inline") {
        if (!ExactObject(value, path, {"kind", "interpolation", "closed", "space", "points", "frame"}, error))
            return false;
        Json railValue = Json::Object();
        for (const auto& [k, v] : value.AsObject()) {
            if (k != "kind")
                railValue.Set(k, v);
        }
        InlineCurveRailSource source;
        if (!DecodeCurveRailValue(railValue, path, source.value, error))
            return false;
        output.value = std::move(source);
        return true;
    }
    if (kind == "payload") {
        if (!ExactObject(value, path, {"kind", "payloadRef", "payloadType", "expectedHash"}, error))
            return false;
        PayloadCurveRailSource source;
        if (!reader.Required("payloadRef", source.payloadRef) ||
            !reader.Defaulted("payloadType", source.payloadType, std::string(kCurveRailPayloadType)) ||
            !reader.Optional("expectedHash", source.expectedHash)) {
            return false;
        }
        if (source.payloadRef.empty())
            return Fail(error, "invalid_value", ChildPath(path, "payloadRef"), "Payload reference cannot be empty.");
        if (source.payloadType != kCurveRailPayloadType)
            return Fail(error, "unsupported_payload_type", ChildPath(path, "payloadType"), "Unsupported curve rail payload type.");
        if (source.expectedHash && source.expectedHash->empty())
            return Fail(error, "invalid_value", ChildPath(path, "expectedHash"), "Expected payload hash cannot be empty.");
        output.value = std::move(source);
        return true;
    }
    return Fail(error, "invalid_discriminator", ChildPath(path, "kind"), "Unknown curve rail source kind.");
}

Json EncodeCurveRailSource(const CurveRailSource& source) {
    if (const auto* object = std::get_if<CurveObjectRailSource>(&source.value)) {
        Json encoded = Json::Object({{"kind", "curveObject"}, {"curveId", object->curveId}});
        if (object->expectedRevision)
            encoded.Set("expectedRevision", *object->expectedRevision);
        return encoded;
    }
    if (const auto* payload = std::get_if<PayloadCurveRailSource>(&source.value)) {
        Json encoded = Json::Object({
            {"kind", "payload"},
            {"payloadRef", payload->payloadRef},
            {"payloadType", payload->payloadType},
        });
        if (payload->expectedHash)
            encoded.Set("expectedHash", *payload->expectedHash);
        return encoded;
    }
    const auto& inlineSource = std::get<InlineCurveRailSource>(source.value);
    Json encoded = EncodeCurveRailValue(inlineSource.value);
    encoded.Set("kind", "inline");
    return encoded;
}

bool DecodeSamplingPolicy(const Json& value, std::string_view path, CurveRailSamplingPolicy& output, DecodeError* error) {
    if (!ExactObject(value, path, {"mode", "count", "maxSegmentLength", "maxSamples"}, error))
        return false;
    FieldReader reader(value, std::string(path), error);
    std::string mode;
    if (!reader.Defaulted("mode", mode, std::string("controlPoints")) ||
        !reader.Defaulted("maxSamples", output.maxSamples, kMaxCurveRailSamples)) {
        return false;
    }
    if (output.maxSamples < 2u || output.maxSamples > kMaxCurveRailSamples) {
        return Fail(error, "invalid_value", ChildPath(path, "maxSamples"),
                    "maxSamples must be between 2 and " + std::to_string(kMaxCurveRailSamples) + ".");
    }
    if (mode == "controlPoints") {
        if (reader.Has("count") || reader.Has("maxSegmentLength")) {
            return Fail(error, "conflicting_property", std::string(path),
                        "controlPoints sampling cannot declare count or maxSegmentLength.");
        }
        output.mode = CurveRailSamplingMode::ControlPoints;
        output.count = 0u;
        output.maxSegmentLength = 0.0f;
        return true;
    }
    if (mode == "uniformCount") {
        if (reader.Has("maxSegmentLength")) {
            return Fail(error, "conflicting_property", std::string(path),
                        "uniformCount sampling cannot declare maxSegmentLength.");
        }
        output.mode = CurveRailSamplingMode::UniformCount;
        output.maxSegmentLength = 0.0f;
        if (!reader.Required("count", output.count)) return false;
        if (output.count < 2u || output.count > output.maxSamples) {
            return Fail(error, "invalid_value", ChildPath(path, "count"),
                        "Uniform sample count must be between 2 and maxSamples.");
        }
        return true;
    }
    if (mode == "maxSegmentLength") {
        if (reader.Has("count")) {
            return Fail(error, "conflicting_property", std::string(path),
                        "maxSegmentLength sampling cannot declare count.");
        }
        output.mode = CurveRailSamplingMode::MaxSegmentLength;
        output.count = 0u;
        if (!reader.Required("maxSegmentLength", output.maxSegmentLength)) return false;
        if (!PositiveFinite(output.maxSegmentLength)) {
            return Fail(error, "invalid_value", ChildPath(path, "maxSegmentLength"),
                        "Maximum segment length must be positive and finite.");
        }
        return true;
    }
    return Fail(error, "invalid_enum", ChildPath(path, "mode"), "Unknown rail sampling mode.");
}

Json EncodeSamplingPolicy(const CurveRailSamplingPolicy& policy) {
    Json encoded = Json::Object({
        {"mode", SamplingModeName(policy.mode)},
        {"maxSamples", static_cast<int64_t>(policy.maxSamples)},
    });
    if (policy.mode == CurveRailSamplingMode::UniformCount)
        encoded.Set("count", static_cast<int64_t>(policy.count));
    else if (policy.mode == CurveRailSamplingMode::MaxSegmentLength)
        encoded.Set("maxSegmentLength", static_cast<double>(policy.maxSegmentLength));
    return encoded;
}

DecodeResult<RevolveRequest> DecodeRevolveRequest(const Json& arguments) {
    return DecodeExactRequest<RevolveRequest>(
        arguments,
        {"profile", "axis", "startAngleDegrees", "sweepAngleDegrees",
         "radialSegments", "profileSampling", "capProfileStart",
         "capProfileEnd", "weldFullSweep", "name", "id", "winding", "generateUVs"},
        [](const FieldReader& reader, RevolveRequest& output, DecodeError* error) {
            if (!reader.RequiredWith("profile", output.profile, DecodeCurveRailSource)) return false;
            const Json* axis = reader.Source().Get("axis");
            if (!axis) return Fail(error, "missing_required", "/axis", "Required property is missing.");
            if (!DecodeRevolveAxis(*axis, "/axis", output.axis, error)) return false;
            if (!reader.Defaulted("startAngleDegrees", output.startAngleDegrees, 0.0f) ||
                !reader.Defaulted("sweepAngleDegrees", output.sweepAngleDegrees, 360.0f) ||
                !reader.Defaulted("radialSegments", output.radialSegments, size_t{32}) ||
                !reader.Defaulted("capProfileStart", output.capProfileStart, false) ||
                !reader.Defaulted("capProfileEnd", output.capProfileEnd, false) ||
                !reader.Defaulted("weldFullSweep", output.weldFullSweep, true)) {
                return false;
            }
            if (const Json* sampling = reader.Source().Get("profileSampling")) {
                if (!DecodeSamplingPolicy(*sampling, "/profileSampling", output.profileSampling, error))
                    return false;
            }
            if (output.radialSegments < 3u || output.radialSegments > kMaxGeneratorSegments)
                return Fail(error, "invalid_value", "/radialSegments", "radialSegments must be between 3 and 4096.");
            const float absSweep = std::abs(output.sweepAngleDegrees);
            if (absSweep <= 1.0e-6f || absSweep > 360.0f) {
                return Fail(error, "invalid_value", "/sweepAngleDegrees",
                            "Sweep angle must be non-zero and no greater than 360 degrees in magnitude.");
            }
            return DecodeOutputFields(reader.Source(), "", output.output, error);
        });
}

Json EncodeRevolveRequest(const RevolveRequest& request) {
    Json encoded = Json::Object({
        {"profile", EncodeCurveRailSource(request.profile)},
        {"axis", EncodeRevolveAxis(request.axis)},
        {"startAngleDegrees", static_cast<double>(request.startAngleDegrees)},
        {"sweepAngleDegrees", static_cast<double>(request.sweepAngleDegrees)},
        {"radialSegments", static_cast<int64_t>(request.radialSegments)},
        {"profileSampling", EncodeSamplingPolicy(request.profileSampling)},
        {"capProfileStart", request.capProfileStart},
        {"capProfileEnd", request.capProfileEnd},
        {"weldFullSweep", request.weldFullSweep},
    });
    EncodeOutput(encoded, request.output);
    return encoded;
}

DecodeResult<LoftRequest> DecodeLoftRequest(const Json& arguments) {
    return DecodeExactRequest<LoftRequest>(
        arguments,
        {"sections", "sectionSampling", "correspondence",
         "longitudinalInterpolation", "spansPerPair",
         "closeAcrossSections", "capStart", "capEnd", "name", "id", "winding", "generateUVs"},
        [](const FieldReader& reader, LoftRequest& output, DecodeError* error) {
            const Json* sectionsVal = reader.Source().Get("sections");
            if (!sectionsVal) return Fail(error, "missing_required", "/sections", "Required property is missing.");
            if (!sectionsVal->IsArray()) return Fail(error, "invalid_type", "/sections", "Expected array.");
            const auto& arr = sectionsVal->AsArray();
            output.sections.clear();
            output.sections.reserve(arr.size());
            for (size_t i = 0; i < arr.size(); ++i) {
                LoftSectionRequest sec;
                if (!DecodeLoftSection(arr[i], "/sections/" + std::to_string(i), sec, error))
                    return false;
                output.sections.push_back(std::move(sec));
            }
            if (output.sections.size() < 2u || output.sections.size() > kMaxGeneratorSections) {
                return Fail(error, "array_size_out_of_range", "/sections",
                            "Loft requires between 2 and 256 sections.");
            }
            if (const Json* sampling = reader.Source().Get("sectionSampling")) {
                if (!DecodeSamplingPolicy(*sampling, "/sectionSampling", output.sectionSampling, error))
                    return false;
            }
            std::string correspondence;
            if (!reader.Defaulted("correspondence", correspondence, std::string("explicit")))
                return false;
            if (correspondence == "explicit") output.correspondence = LoftCorrespondenceMode::Explicit;
            else if (correspondence == "auto") output.correspondence = LoftCorrespondenceMode::Automatic;
            else return Fail(error, "invalid_enum", "/correspondence", "Unknown Loft correspondence mode.");

            std::string longInterp;
            if (!reader.Defaulted("longitudinalInterpolation", longInterp, std::string("linear")))
                return false;
            if (longInterp == "linear") output.longitudinalInterpolation = CurveRailInterpolation::Linear;
            else if (longInterp == "catmullRom") output.longitudinalInterpolation = CurveRailInterpolation::CatmullRom;
            else return Fail(error, "invalid_enum", "/longitudinalInterpolation", "Unknown Loft longitudinal interpolation.");

            if (!reader.Defaulted("spansPerPair", output.spansPerPair, size_t{1}) ||
                !reader.Defaulted("closeAcrossSections", output.closeAcrossSections, false) ||
                !reader.Defaulted("capStart", output.capStart, false) ||
                !reader.Defaulted("capEnd", output.capEnd, false)) {
                return false;
            }
            if (output.spansPerPair < 1u || output.spansPerPair > kMaxGeneratorSegments)
                return Fail(error, "invalid_value", "/spansPerPair", "spansPerPair must be between 1 and 4096.");
            return DecodeOutputFields(reader.Source(), "", output.output, error);
        });
}

Json EncodeLoftRequest(const LoftRequest& request) {
    Json sections = Json::Array();
    for (const LoftSectionRequest& sec : request.sections)
        sections.Push(EncodeLoftSection(sec));
    Json encoded = Json::Object({
        {"sections", std::move(sections)},
        {"sectionSampling", EncodeSamplingPolicy(request.sectionSampling)},
        {"correspondence", request.correspondence == LoftCorrespondenceMode::Explicit ? "explicit" : "auto"},
        {"longitudinalInterpolation",
         request.longitudinalInterpolation == CurveRailInterpolation::Linear ? "linear" : "catmullRom"},
        {"spansPerPair", static_cast<int64_t>(request.spansPerPair)},
        {"closeAcrossSections", request.closeAcrossSections},
        {"capStart", request.capStart},
        {"capEnd", request.capEnd},
    });
    EncodeOutput(encoded, request.output);
    return encoded;
}

DecodeResult<SweepRequest> DecodeSweepRequest(const Json& arguments) {
    return DecodeExactRequest<SweepRequest>(
        arguments,
        {"path", "pathSampling", "profile", "initialUp", "frameMode",
         "twistDegrees", "startScale", "endScale", "capStart", "capEnd",
         "weldClosedPath", "name", "id", "winding", "generateUVs"},
        [](const FieldReader& reader, SweepRequest& output, DecodeError* error) {
            if (!reader.RequiredWith("path", output.path, DecodeCurveRailSource) ||
                !reader.RequiredWith("profile", output.profile, DecodeSweepProfile)) {
                return false;
            }
            if (const Json* sampling = reader.Source().Get("pathSampling")) {
                if (!DecodeSamplingPolicy(*sampling, "/pathSampling", output.pathSampling, error))
                    return false;
            }
            std::string frameMode;
            if (!reader.Defaulted("initialUp", output.initialUp, Vec3{0.0f, 1.0f, 0.0f}) ||
                !reader.Defaulted("frameMode", frameMode, std::string("parallelTransport")) ||
                !reader.Defaulted("twistDegrees", output.twistDegrees, 0.0f) ||
                !reader.Defaulted("startScale", output.startScale, 1.0f) ||
                !reader.Defaulted("endScale", output.endScale, 1.0f) ||
                !reader.Defaulted("capStart", output.capStart, true) ||
                !reader.Defaulted("capEnd", output.capEnd, true) ||
                !reader.Defaulted("weldClosedPath", output.weldClosedPath, true)) {
                return false;
            }
            if (frameMode != "parallelTransport") {
                return Fail(error, "invalid_enum", "/frameMode",
                            "Sweep supports parallelTransport frames only.");
            }
            output.frameMode = SweepFrameMode::ParallelTransport;
            if (!IsNonZero(output.initialUp))
                return Fail(error, "invalid_value", "/initialUp", "Initial up direction must be non-zero.");
            if (!PositiveFinite(output.startScale) || !PositiveFinite(output.endScale))
                return Fail(error, "invalid_value", "/startScale", "Sweep scale values must be positive and finite.");
            return DecodeOutputFields(reader.Source(), "", output.output, error);
        });
}

Json EncodeSweepRequest(const SweepRequest& request) {
    Json encoded = Json::Object({
        {"path", EncodeCurveRailSource(request.path)},
        {"pathSampling", EncodeSamplingPolicy(request.pathSampling)},
        {"profile", EncodeSweepProfile(request.profile)},
        {"initialUp", EncodeVec3(request.initialUp)},
        {"frameMode", "parallelTransport"},
        {"twistDegrees", static_cast<double>(request.twistDegrees)},
        {"startScale", static_cast<double>(request.startScale)},
        {"endScale", static_cast<double>(request.endScale)},
        {"capStart", request.capStart},
        {"capEnd", request.capEnd},
        {"weldClosedPath", request.weldClosedPath},
    });
    EncodeOutput(encoded, request.output);
    return encoded;
}

DecodeResult<ExtrudeCurveRequest> DecodeExtrudeCurveRequest(const Json& arguments) {
    return DecodeExactRequest<ExtrudeCurveRequest>(
        arguments,
        {"profile", "profileSampling", "direction", "distance",
         "sideSubdivisions", "capStart", "capEnd", "name", "id", "winding", "generateUVs"},
        [](const FieldReader& reader, ExtrudeCurveRequest& output, DecodeError* error) {
            if (!reader.RequiredWith("profile", output.profile, DecodeCurveRailSource) ||
                !reader.Required("direction", output.direction) ||
                !reader.Required("distance", output.distance) ||
                !reader.Defaulted("sideSubdivisions", output.sideSubdivisions, size_t{1}) ||
                !reader.Defaulted("capStart", output.capStart, true) ||
                !reader.Defaulted("capEnd", output.capEnd, true)) {
                return false;
            }
            if (const Json* sampling = reader.Source().Get("profileSampling")) {
                if (!DecodeSamplingPolicy(*sampling, "/profileSampling", output.profileSampling, error))
                    return false;
            }
            if (!IsNonZero(output.direction))
                return Fail(error, "invalid_value", "/direction", "Extrusion direction must be non-zero.");
            if (!std::isfinite(output.distance) || std::abs(output.distance) <= 1.0e-8f)
                return Fail(error, "invalid_value", "/distance", "Extrusion distance must be finite and non-zero.");
            if (output.sideSubdivisions < 1u || output.sideSubdivisions > kMaxGeneratorSegments)
                return Fail(error, "invalid_value", "/sideSubdivisions", "sideSubdivisions must be between 1 and 4096.");
            return DecodeOutputFields(reader.Source(), "Extrude Curve", output.output, error);
        });
}

Json EncodeExtrudeCurveRequest(const ExtrudeCurveRequest& request) {
    Json encoded = Json::Object({
        {"profile", EncodeCurveRailSource(request.profile)},
        {"profileSampling", EncodeSamplingPolicy(request.profileSampling)},
        {"direction", EncodeVec3(request.direction)},
        {"distance", static_cast<double>(request.distance)},
        {"sideSubdivisions", static_cast<int64_t>(request.sideSubdivisions)},
        {"capStart", request.capStart},
        {"capEnd", request.capEnd},
    });
    EncodeOutput(encoded, request.output);
    return encoded;
}

DecodeResult<PatchRequest> DecodePatchRequest(const Json& arguments) {
    return DecodeExactRequest<PatchRequest>(
        arguments,
        {"boundary", "topology", "parameterization", "referencePlane",
         "resolution", "fairing", "positionConstraints", "name", "id", "winding", "generateUVs"},
        [](const FieldReader& reader, PatchRequest& output, DecodeError* error) {
            if (!reader.RequiredWith("boundary", output.boundary, DecodePatchBoundary))
                return false;
            std::string topology;
            std::string parameterization;
            if (!reader.Defaulted("topology", topology, std::string("automatic")) ||
                !reader.Defaulted("parameterization", parameterization, std::string("automatic"))) {
                return false;
            }
            if (topology == "automatic") output.topology = PatchTopologyMode::Automatic;
            else if (topology == "triangulated") output.topology = PatchTopologyMode::Triangulated;
            else if (topology == "rectangularQuads") output.topology = PatchTopologyMode::RectangularQuads;
            else return Fail(error, "invalid_enum", "/topology", "Unknown Patch topology mode.");

            if (parameterization == "automatic") output.parameterization = PatchParameterizationMode::Automatic;
            else if (parameterization == "bestFitPlane") output.parameterization = PatchParameterizationMode::BestFitPlane;
            else if (parameterization == "referencePlane") output.parameterization = PatchParameterizationMode::ReferencePlane;
            else if (parameterization == "harmonicDisk") output.parameterization = PatchParameterizationMode::HarmonicDisk;
            else return Fail(error, "invalid_enum", "/parameterization", "Unknown Patch parameterization mode.");

            if (const Json* plane = reader.Source().Get("referencePlane")) {
                PatchReferencePlane decoded;
                if (!DecodePatchReferencePlane(*plane, "/referencePlane", decoded, error))
                    return false;
                output.referencePlane = decoded;
            }
            if (output.parameterization == PatchParameterizationMode::ReferencePlane && !output.referencePlane) {
                return Fail(error, "missing_required", "/referencePlane",
                            "referencePlane parameterization requires a reference plane.");
            }
            if (const Json* resolution = reader.Source().Get("resolution")) {
                if (!DecodePatchResolution(*resolution, "/resolution", output.resolution, error))
                    return false;
            }
            if (const Json* fairing = reader.Source().Get("fairing")) {
                if (!DecodePatchFairing(*fairing, "/fairing", output.fairing, error))
                    return false;
            }
            if (const Json* constraints = reader.Source().Get("positionConstraints")) {
                if (!constraints->IsArray())
                    return Fail(error, "invalid_type", "/positionConstraints", "Expected array.");
                const auto& arr = constraints->AsArray();
                output.positionConstraints.clear();
                output.positionConstraints.reserve(arr.size());
                for (size_t i = 0; i < arr.size(); ++i) {
                    PatchPositionConstraint c;
                    if (!DecodePatchConstraint(arr[i], "/positionConstraints/" + std::to_string(i), c, error))
                        return false;
                    output.positionConstraints.push_back(std::move(c));
                }
                if (output.positionConstraints.size() > 1024u) {
                    return Fail(error, "array_size_out_of_range", "/positionConstraints",
                                "Patch supports at most 1024 position constraints.");
                }
            }
            return DecodeOutputFields(reader.Source(), "Patch", output.output, error);
        });
}

Json EncodePatchRequest(const PatchRequest& request) {
    Json encoded = Json::Object({
        {"boundary", EncodePatchBoundary(request.boundary)},
        {"topology", PatchTopologyName(request.topology)},
        {"parameterization", PatchParameterizationName(request.parameterization)},
        {"resolution", Json::Object({
            {"targetEdgeLength", static_cast<double>(request.resolution.targetEdgeLength)},
            {"maxInteriorPoints", static_cast<int64_t>(request.resolution.maxInteriorPoints)},
            {"uSegments", static_cast<int64_t>(request.resolution.uSegments)},
            {"vSegments", static_cast<int64_t>(request.resolution.vSegments)},
        })},
        {"fairing", Json::Object({
            {"mode", PatchFairingName(request.fairing.mode)},
            {"membraneWeight", static_cast<double>(request.fairing.membraneWeight)},
            {"bendingWeight", static_cast<double>(request.fairing.bendingWeight)},
        })},
    });
    if (request.referencePlane) {
        encoded.Set("referencePlane", Json::Object({
            {"origin", EncodeVec3(request.referencePlane->origin)},
            {"normal", EncodeVec3(request.referencePlane->normal)},
            {"xAxis", EncodeVec3(request.referencePlane->xAxis)},
        }));
    }
    Json constraints = Json::Array();
    for (const auto& c : request.positionConstraints) {
        constraints.Push(Json::Object({
            {"kind", "position"},
            {"uv", Json::Array({static_cast<double>(c.uv.x), static_cast<double>(c.uv.y)})},
            {"position", EncodeVec3(c.position)},
            {"weight", static_cast<double>(c.weight)},
            {"hard", c.hard},
            {"radius", static_cast<double>(c.radius)},
            {"falloff", PatchConstraintFalloffName(c.falloff)},
        }));
    }
    encoded.Set("positionConstraints", std::move(constraints));
    EncodeOutput(encoded, request.output);
    return encoded;
}

std::string ComputeCurveRailValueHash(const CurveRailSnapshot& snapshot) {
    StableHash64 hash;
    hash.Scalar(static_cast<uint8_t>(snapshot.interpolation));
    hash.Scalar(static_cast<uint8_t>(snapshot.closed ? 1u : 0u));
    hash.Scalar(static_cast<uint64_t>(snapshot.controlPoints.size()));
    for (const Vec3 point : snapshot.controlPoints) {
        hash.Float(point.x);
        hash.Float(point.y);
        hash.Float(point.z);
    }
    return hash.Hex();
}

std::string ComputeCurveRailValueHash(const CurveRailValue& value) {
    CurveRailSnapshot snapshot;
    snapshot.controlPoints = value.points;
    snapshot.interpolation = value.interpolation;
    snapshot.closed = value.closed;
    snapshot.referenceFrame = value.referenceFrame;
    return ComputeCurveRailValueHash(snapshot);
}

std::string ComputeIndexedMeshValueHash(const IndexedMeshData& mesh) {
    StableHash64 hash;
    hash.Scalar(static_cast<uint64_t>(mesh.points.size()));
    for (const Vec3 point : mesh.points) {
        hash.Float(point.x);
        hash.Float(point.y);
        hash.Float(point.z);
    }
    hash.Scalar(static_cast<uint64_t>(mesh.faces.size()));
    for (const auto& face : mesh.faces) {
        hash.Scalar(static_cast<uint64_t>(face.size()));
        for (uint32_t index : face)
            hash.Scalar(index);
    }
    for (const auto& faceUVs : mesh.faceVaryingUVs) {
        for (const Vec2 uv : faceUVs) {
            hash.Float(uv.x);
            hash.Float(uv.y);
        }
    }
    for (const auto& faceNormals : mesh.faceVaryingNormals) {
        for (const Vec3 normal : faceNormals) {
            hash.Float(normal.x);
            hash.Float(normal.y);
            hash.Float(normal.z);
        }
    }
    return hash.Hex();
}

CurveRailSnapshot BuildValueRailSnapshot(
    const CurveRailValue& value,
    CurveRailSourceKind sourceKind,
    std::string sourceId,
    std::string sourceRevision) {
    CurveRailSnapshot snapshot;
    snapshot.controlPoints = value.points;
    snapshot.interpolation = value.interpolation;
    snapshot.closed = value.closed;
    snapshot.sourceKind = sourceKind;
    snapshot.sourceId = std::move(sourceId);
    snapshot.sourceRevision = std::move(sourceRevision);
    snapshot.valueHash = ComputeCurveRailValueHash(value);
    snapshot.referenceFrame = value.referenceFrame;
    return snapshot;
}

} // namespace clay::surface_modeling
