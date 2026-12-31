#include "PrimitiveCommands.h"

#include "MechanicalGeometry.h"
#include "MeshAuthoring.h"
#include "PrimitiveGenerator.h"
#include "SampleAssets.h"

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace clay::primitives {
namespace {

using clay::ext::EulerTRS;
using clay::ext::Json;
using clay::ext::Mat4;
using clay::ext::Vec2;
using clay::ext::Vec3;
namespace sch = clay::ext::schema;

std::string LowerCopy(std::string value) {
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return value;
}

std::string TitleCaseType(const std::string& type) {
    if (type.empty()) return type;
    std::string result = type;
    result[0] = static_cast<char>(std::toupper(static_cast<unsigned char>(result[0])));
    return result;
}

std::string LeafName(std::string_view path) {
    const size_t slash = path.find_last_of('/');
    return slash == std::string_view::npos ? std::string(path) : std::string(path.substr(slash + 1));
}

StageSpace ReadStageSpace(const clay::ext::Scene& scene, ClayCommandContext* ctx) {
    StageSpace space;
    if (auto res = scene.GetStageSettings(ctx); res) {
        space.upAxis = res->upAxis;
        space.metersPerUnit = res->metersPerUnit;
    }
    return space;
}

void OrientMeshToStage(PrimitiveGenerator::PrimitiveMeshData& meshData, const StageSpace& stageSpace) {
    ApplyUpAxisCorrectionToPoints(meshData.verts, CLAY_UP_AXIS_Y, stageSpace.upAxis);
}

double NumberParam(const Json::ObjectType& params, const char* key, double fallback) {
    const auto it = params.find(key);
    return (it != params.end() && it->second.IsNumber()) ? it->second.AsDouble(fallback) : fallback;
}

int IntParam(const Json::ObjectType& params, const char* key, int fallback) {
    return static_cast<int>(NumberParam(params, key, fallback));
}

bool BoolParam(const Json::ObjectType& params, const char* key, bool fallback) {
    const auto it = params.find(key);
    if (it == params.end()) return fallback;
    if (it->second.IsBool()) return it->second.AsBool(fallback);
    if (it->second.IsNumber()) return it->second.AsDouble(0.0) > 0.5;
    return fallback;
}

PrimitiveGenerator::PlatonicSolidType SolidTypeFromIndex(int index) {
    switch (std::clamp(index, 0, 4)) {
        case 0: return PrimitiveGenerator::PlatonicSolidType::Tetrahedron;
        case 1: return PrimitiveGenerator::PlatonicSolidType::Cube;
        case 2: return PrimitiveGenerator::PlatonicSolidType::Octahedron;
        case 3: return PrimitiveGenerator::PlatonicSolidType::Dodecahedron;
        case 4: return PrimitiveGenerator::PlatonicSolidType::Icosahedron;
        default: return PrimitiveGenerator::PlatonicSolidType::Cube;
    }
}

const char* SolidTokenFromIndex(int index) {
    switch (std::clamp(index, 0, 4)) {
        case 0: return "tetrahedron";
        case 1: return "cube";
        case 2: return "octahedron";
        case 3: return "dodecahedron";
        case 4: return "icosahedron";
        default: return "cube";
    }
}

const char* SolidNameFromIndex(int index) {
    switch (std::clamp(index, 0, 4)) {
        case 0: return "Tetrahedron";
        case 1: return "Cube";
        case 2: return "Octahedron";
        case 3: return "Dodecahedron";
        case 4: return "Icosahedron";
        default: return "Cube";
    }
}

std::optional<int> SolidIndexFromType(const std::string& type) {
    if (type == "tetrahedron") return 0;
    if (type == "cube") return 1;
    if (type == "octahedron") return 2;
    if (type == "dodecahedron") return 3;
    if (type == "icosahedron") return 4;
    return std::nullopt;
}

struct GeneratedPrimitive {
    PrimitiveGenerator::PrimitiveMeshData meshData;
    std::string normalizedType;
    std::string defaultName;
};

GeneratedPrimitive GeneratePrimitive(const std::string& rawType,
                                     const Json::ObjectType& params,
                                     const StageSpace& stageSpace,
                                     std::string& error) {
    GeneratedPrimitive generated;
    std::string type = LowerCopy(rawType);
    if (type == "solid") type = "solids";

    if (type == "solids" || SolidIndexFromType(type)) {
        int solidType = IntParam(params, "solidType", 1);
        if (const std::optional<int> explicitSolid = SolidIndexFromType(type))
            solidType = *explicitSolid;
        const float size = static_cast<float>(NumberParam(params, "size", stageSpace.UnitsFromMeters(1.0)));
        if (solidType == 1) {
            generated.meshData = PrimitiveGenerator::GenerateCube(
                IntParam(params, "xDivisions", 1),
                IntParam(params, "yDivisions", 1),
                IntParam(params, "zDivisions", 1),
                size);
        } else {
            generated.meshData = PrimitiveGenerator::GeneratePlatonicSolid(
                SolidTypeFromIndex(solidType), size);
        }
        OrientMeshToStage(generated.meshData, stageSpace);
        generated.normalizedType = SolidTokenFromIndex(solidType);
        generated.defaultName = SolidNameFromIndex(solidType);
        return generated;
    }

    if (type == "sphere") {
        generated.meshData = PrimitiveGenerator::GenerateSphere(
            IntParam(params, "vertDivisions", 16),
            IntParam(params, "horizDivisions", 32),
            static_cast<float>(NumberParam(params, "radius", stageSpace.UnitsFromMeters(0.5))));
        OrientMeshToStage(generated.meshData, stageSpace);
        generated.normalizedType = "sphere";
        generated.defaultName = "Sphere";
        return generated;
    }

    if (type == "plane") {
        generated.meshData = PrimitiveGenerator::GeneratePlane(
            IntParam(params, "xDivisions", 3),
            IntParam(params, "zDivisions", 3),
            static_cast<float>(NumberParam(params, "xSize", stageSpace.UnitsFromMeters(1.0))),
            static_cast<float>(NumberParam(params, "zSize", stageSpace.UnitsFromMeters(1.0))));
        OrientMeshToStage(generated.meshData, stageSpace);
        generated.normalizedType = "plane";
        generated.defaultName = "Plane";
        return generated;
    }

    if (type == "cone") {
        generated.meshData = PrimitiveGenerator::GenerateCone(
            static_cast<float>(NumberParam(params, "height", stageSpace.UnitsFromMeters(1.0))),
            IntParam(params, "divisions", 16),
            static_cast<float>(NumberParam(params, "radius", stageSpace.UnitsFromMeters(0.5))));
        OrientMeshToStage(generated.meshData, stageSpace);
        generated.normalizedType = "cone";
        generated.defaultName = "Cone";
        return generated;
    }

    if (type == "cylinder") {
        generated.meshData = PrimitiveGenerator::GenerateCylinder(
            static_cast<float>(NumberParam(params, "height", stageSpace.UnitsFromMeters(1.0))),
            IntParam(params, "lengthDivisions", 1),
            IntParam(params, "widthDivisions", 16),
            static_cast<float>(NumberParam(params, "radius", stageSpace.UnitsFromMeters(0.5))),
            BoolParam(params, "fillTop", true),
            BoolParam(params, "fillBottom", true));
        OrientMeshToStage(generated.meshData, stageSpace);
        generated.normalizedType = "cylinder";
        generated.defaultName = "Cylinder";
        return generated;
    }

    if (type == "torus") {
        generated.meshData = PrimitiveGenerator::GenerateTorus(
            static_cast<float>(NumberParam(params, "innerRadius", stageSpace.UnitsFromMeters(0.15))),
            static_cast<float>(NumberParam(params, "outerRadius", stageSpace.UnitsFromMeters(0.35))),
            IntParam(params, "tubeSegments", 8),
            IntParam(params, "radialSegments", 16));
        OrientMeshToStage(generated.meshData, stageSpace);
        generated.normalizedType = "torus";
        generated.defaultName = "Torus";
        return generated;
    }

    if (type == "gear" || type == "spring" || type == "bolt" ||
        type == "nut" || type == "rope") {
        MechanicalGeometry::Parameters values;
        for (const auto& [key, val] : params) {
            if (val.IsNumber()) values[key] = static_cast<float>(val.AsDouble());
            else if (val.IsBool()) values[key] = val.AsBool() ? 1.0f : 0.0f;
        }
        std::vector<float> path;
        if (const auto pathIt = params.find("pathPoints");
            pathIt != params.end() && pathIt->second.IsArray()) {
            for (const Json& pt : pathIt->second.AsArray()) {
                if (pt.IsArray() && pt.AsArray().size() == 3) {
                    for (const Json& c : pt.AsArray())
                        path.push_back(static_cast<float>(c.AsDouble()));
                }
            }
        }
        try {
            generated.meshData = MechanicalGeometry::Generate(type, values, path);
        } catch (const std::invalid_argument& e) {
            error = e.what();
            return generated;
        }
        if (path.empty()) OrientMeshToStage(generated.meshData, stageSpace);
        generated.normalizedType = type;
        generated.defaultName = TitleCaseType(type);
        return generated;
    }

    if (type == "sample") {
        error = "Sample characters are imported hierarchies; create a new sample instead of regenerating a mesh.";
        return generated;
    }

    error = "Unsupported primitive type: " + rawType;
    generated.defaultName = TitleCaseType(rawType);
    return generated;
}

bool ReadJsonVec3(const Json& value, Vec3& out) {
    if (!value.IsArray() || value.AsArray().size() != 3) return false;
    const auto& arr = value.AsArray();
    for (size_t i = 0; i < 3; ++i) {
        if (!arr[i].IsNumber()) return false;
    }
    out = {
        static_cast<float>(arr[0].AsDouble()),
        static_cast<float>(arr[1].AsDouble()),
        static_cast<float>(arr[2].AsDouble()),
    };
    return true;
}

void ApplyDimensions(PrimitiveGenerator::PrimitiveMeshData& mesh, Vec3 dimensions) {
    for (size_t i = 0; i + 2 < mesh.verts.size(); i += 3) {
        mesh.verts[i] *= dimensions.x;
        mesh.verts[i + 1] *= dimensions.y;
        mesh.verts[i + 2] *= dimensions.z;
    }
}

Json::ObjectType GeometryToGeneratorParams(const std::string& type,
                                           const Json& geometry,
                                           Vec3& outCubeDimensions,
                                           std::string& outError) {
    Json::ObjectType params;
    outCubeDimensions = {1.0f, 1.0f, 1.0f};
    if (!geometry.IsObject()) {
        outError = "Primitive geometry must be an object.";
        return params;
    }

    auto number = [&](const char* from, const char* to, double fallback) {
        params[to] = Json(geometry.Double(from, fallback));
    };
    auto integer = [&](const char* from, const char* to, int fallback) {
        params[to] = Json(geometry.Double(from, static_cast<double>(fallback)));
    };

    if (type == "cube") {
        const Json* dims = geometry.Get("dimensions");
        if (!dims || !ReadJsonVec3(*dims, outCubeDimensions)) {
            outError = "Cube geometry requires a 3-element dimensions array.";
            return params;
        }
        params["size"] = Json(1.0);
        const Json* divs = geometry.Get("subdivisions");
        if (divs && divs->IsArray() && divs->AsArray().size() == 3) {
            const auto& arr = divs->AsArray();
            params["xDivisions"] = Json(arr[0].AsDouble(1.0));
            params["yDivisions"] = Json(arr[1].AsDouble(1.0));
            params["zDivisions"] = Json(arr[2].AsDouble(1.0));
        } else {
            params["xDivisions"] = Json(1);
            params["yDivisions"] = Json(1);
            params["zDivisions"] = Json(1);
        }
    } else if (type == "sphere") {
        number("radius", "radius", 0.5);
        integer("latitudeSegments", "vertDivisions", 16);
        integer("longitudeSegments", "horizDivisions", 32);
    } else if (type == "plane") {
        const Json* dims = geometry.Get("dimensions");
        if (!dims || !dims->IsArray() || dims->AsArray().size() != 2 ||
            !dims->AsArray()[0].IsNumber() || !dims->AsArray()[1].IsNumber()) {
            outError = "Plane geometry requires a 2-element dimensions array.";
            return params;
        }
        params["xSize"] = dims->AsArray()[0];
        params["zSize"] = dims->AsArray()[1];
        const Json* divs = geometry.Get("subdivisions");
        if (divs && divs->IsArray() && divs->AsArray().size() == 2) {
            const auto& arr = divs->AsArray();
            params["xDivisions"] = Json(arr[0].AsDouble(1.0));
            params["zDivisions"] = Json(arr[1].AsDouble(1.0));
        } else {
            params["xDivisions"] = Json(1);
            params["zDivisions"] = Json(1);
        }
    } else if (type == "cone") {
        number("height", "height", 1.0);
        number("radius", "radius", 0.5);
        integer("radialSegments", "divisions", 16);
    } else if (type == "cylinder") {
        number("height", "height", 1.0);
        number("radius", "radius", 0.5);
        integer("heightSegments", "lengthDivisions", 1);
        integer("radialSegments", "widthDivisions", 16);
        const Json* top = geometry.Get("capTop");
        const Json* bottom = geometry.Get("capBottom");
        params["fillTop"] = Json(!top || !top->IsBool() || top->AsBool(true));
        params["fillBottom"] = Json(!bottom || !bottom->IsBool() || bottom->AsBool(true));
    } else if (type == "torus") {
        number("minorRadius", "innerRadius", 0.15);
        number("majorRadius", "outerRadius", 0.35);
        integer("minorSegments", "tubeSegments", 8);
        integer("majorSegments", "radialSegments", 16);
    } else if (type == "gear" || type == "spring" || type == "bolt" ||
               type == "nut" || type == "rope") {
        for (const auto& [k, v] : geometry.AsObject())
            params[k] = v;
    } else if (type == "sample") {
        params = geometry.AsObject();
    } else {
        number("size", "size", 1.0);
    }
    return params;
}

std::optional<EulerTRS> SolveLocalTransform(const Json& transformJson,
                                            const clay::ext::Scene& scene,
                                            ClayCommandContext* ctx,
                                            const std::string& parentId) {
    Vec3 translation{0.0f, 0.0f, 0.0f};
    Vec3 rotationDeg{0.0f, 0.0f, 0.0f};
    Vec3 scale{1.0f, 1.0f, 1.0f};
    const Json* tVal = transformJson.Get("translation");
    const Json* rVal = transformJson.Get("rotationDegrees");
    const Json* sVal = transformJson.Get("scale");
    const Json* spVal = transformJson.Get("space");
    if (!tVal || !rVal || !sVal || !spVal || !spVal->IsString() ||
        !ReadJsonVec3(*tVal, translation) ||
        !ReadJsonVec3(*rVal, rotationDeg) ||
        !ReadJsonVec3(*sVal, scale)) {
        return std::nullopt;
    }

    Mat4 local = EulerTRS{translation, rotationDeg, scale, CLAY_ROT_XYZ}.ToMat4();

    if (spVal->AsString() == "world" && !parentId.empty()) {
        auto parentWorldRes = scene.GetWorldMatrix(ctx, parentId.c_str(), true);
        if (!parentWorldRes)
            return std::nullopt;
        const Mat4& parentWorld = parentWorldRes.Value();
        const float det = parentWorld.Col0().Dot(parentWorld.Col1().Cross(parentWorld.Col2()));
        if (!std::isfinite(det) || std::fabs(det) <= 1.0e-10f)
            return std::nullopt;
        local = parentWorld.Inverse() * local;
    }

    return DecomposeMatrixToEulerTRS(local);
}

Json IdentityTransformJson() {
    return Json::Object({
        {"translation", Json::Array({0, 0, 0})},
        {"rotationDegrees", Json::Array({0, 0, 0})},
        {"scale", Json::Array({1, 1, 1})},
        {"space", "local"},
    });
}

// ---------------------------------------------------------------------------
// Schema Builders (strict CommandContract compliance)
// ---------------------------------------------------------------------------

constexpr int64_t kInt32Max = 2147483647LL;

Json SchemaNull(std::string_view desc = {}) {
    Json s = Json::Object({{"type", "null"}});
    if (!desc.empty()) s.Set("description", std::string(desc));
    return s;
}

Json SchemaConstString(std::string_view value, std::string_view desc = {}) {
    Json s = sch::String(desc);
    s.Set("const", std::string(value));
    return s;
}

Json SchemaOneOf(Json::ArrayType alts, std::string_view desc = {}) {
    Json s = Json::Object({{"oneOf", Json(std::move(alts))}});
    if (!desc.empty()) s.Set("description", std::string(desc));
    return s;
}

Json SchemaVec2(std::string_view desc = {}) {
    return sch::Array(sch::Number(), desc, 2, 2);
}

Json SchemaTransform(std::string_view desc = {}) {
    return sch::Object({
        {"translation", sch::Vec3("Translation in current stage units.")},
        {"rotationDegrees", sch::Vec3("XYZ Euler rotation in degrees.")},
        {"scale", sch::Vec3("Dimensionless scale factors.")},
        {"space", sch::Enum({"local", "world"}, "Transform interpretation space.")},
    }, {"translation", "rotationDegrees", "scale", "space"}, desc);
}

Json FixedIntegerVector(int64_t size, std::string_view desc, int64_t minimum = 1) {
    return sch::Array(sch::Int(minimum, kInt32Max), desc, size, size);
}

Json PrimitiveGeometrySchema(const std::string& type) {
    if (type == "gear") {
        return sch::Object({
            {"teeth", sch::Int(6, 200, "Tooth count.")},
            {"module", sch::Number(0.000001, std::nullopt, "Metric module in stage units.")},
            {"toothLength", sch::Number(0.000001, std::nullopt, "Radial distance from tooth root to tip in stage units.")},
            {"pressureAngle", sch::Number(10.0, 35.0, "Pressure angle in degrees.")},
            {"faceWidth", sch::Number(0.000001, std::nullopt, "Axial width in stage units.")},
            {"boreDiameter", sch::Number(0.0, std::nullopt, "Bore diameter in stage units.")},
            {"backlash", sch::Number(0.0, std::nullopt, "Circumferential backlash in stage units.")},
        }, {"teeth", "module", "faceWidth"});
    }
    if (type == "spring") {
        return sch::Object({
            {"wireDiameter", sch::Number(0.000001)},
            {"outsideDiameter", sch::Number(0.000001)},
            {"freeLength", sch::Number(0.000001)},
            {"coils", sch::Number(1.0, 256.0)},
            {"endStyle", sch::Int(0, 2, "0 open, 1 closed, 2 ground.")},
            {"closedEnds", sch::Bool()},
            {"leftHanded", sch::Bool()},
        }, {"wireDiameter", "outsideDiameter", "freeLength", "coils"});
    }
    if (type == "bolt") {
        return sch::Object({
            {"diameter", sch::Number(0.000001, std::nullopt, "Nominal metric thread major diameter.")},
            {"pitch", sch::Number(0.000001, std::nullopt, "Metric thread pitch in stage units.")},
            {"length", sch::Number(0.000001, std::nullopt, "Length below head.")},
            {"threadLength", sch::Number(0.000001, std::nullopt, "Threaded length from the tip.")},
            {"headDiameter", sch::Number(0.000001)},
            {"headHeight", sch::Number(0.000001)},
            {"headType", sch::Int(0, 3, "0 hex, 1 socket cap, 2 button, 3 countersunk.")},
            {"radialDivisions", sch::Int(12, 128, "Circumferential divisions for bolt thread and head.")},
        }, {"diameter", "pitch", "length"});
    }
    if (type == "nut") {
        return sch::Object({
            {"diameter", sch::Number(0.000001, std::nullopt, "Nominal metric thread major diameter.")},
            {"pitch", sch::Number(0.000001, std::nullopt, "Metric thread pitch in stage units.")},
            {"acrossFlats", sch::Number(0.000001)},
            {"height", sch::Number(0.000001)},
            {"nutType", sch::Int(0, 2, "0 regular, 1 thin, 2 flange.")},
        }, {"diameter", "pitch", "acrossFlats", "height"});
    }
    if (type == "rope") {
        return sch::Object({
            {"diameter", sch::Number(0.000001)},
            {"length", sch::Number(0.000001, std::nullopt, "Straight rope length when no path is supplied.")},
            {"layLength", sch::Number(0.000001, std::nullopt, "Length per strand revolution.")},
            {"strands", sch::Int(3, 24)},
            {"pathPoints", sch::Array(sch::Vec3("Local stage-unit curve sample."),
                "Optional sampled curve centerline; baked into the resulting mesh.", 2, 4096)},
        }, {"diameter", "length", "layLength"});
    }
    if (type == "cube") {
        return sch::Object({
            {"dimensions", sch::Vec3(
                "Width, height, and depth in current stage units. The cube is centered on its local origin.")},
            {"subdivisions", FixedIntegerVector(3, "Face subdivisions along X, Y, and Z.")},
        }, {"dimensions"});
    }
    if (type == "sphere") {
        return sch::Object({
            {"radius", sch::Number(0.000001, std::nullopt, "Radius in current stage units.")},
            {"latitudeSegments", sch::Int(3, 1024)},
            {"longitudeSegments", sch::Int(3, 1024)},
        }, {"radius"});
    }
    if (type == "plane") {
        return sch::Object({
            {"dimensions", SchemaVec2("Width and depth in current stage units in XZ at local Y=0.")},
            {"subdivisions", FixedIntegerVector(2, "Grid subdivisions along width and depth.")},
        }, {"dimensions"});
    }
    if (type == "cone") {
        return sch::Object({
            {"height", sch::Number(0.000001, std::nullopt, "Height in current stage units.")},
            {"radius", sch::Number(0.000001, std::nullopt, "Base radius in current stage units.")},
            {"radialSegments", sch::Int(3, 1024)},
        }, {"height", "radius"});
    }
    if (type == "cylinder") {
        return sch::Object({
            {"height", sch::Number(0.000001, std::nullopt, "Height in current stage units.")},
            {"radius", sch::Number(0.000001, std::nullopt, "Radius in current stage units.")},
            {"heightSegments", sch::Int(1, 1024)},
            {"radialSegments", sch::Int(3, 1024)},
            {"capTop", sch::Bool()},
            {"capBottom", sch::Bool()},
        }, {"height", "radius"});
    }
    if (type == "torus") {
        return sch::Object({
            {"majorRadius", sch::Number(0.000001, std::nullopt, "Centerline radius in current stage units.")},
            {"minorRadius", sch::Number(0.000001, std::nullopt, "Tube radius in current stage units.")},
            {"majorSegments", sch::Int(3, 1024)},
            {"minorSegments", sch::Int(3, 1024)},
        }, {"majorRadius", "minorRadius"});
    }
    if (type == "sample") {
        return sch::Object({
            {"sample", sch::Enum({"humanoid", "canine", "arachnid", "scorpion"}, "Sample mesh variant.")},
            {"rigged", sch::Bool("Include the supplied skeleton and skinning for Clay, Copper, Spike or Sting.")},
        }, {"sample", "rigged"},
           "Import a bundled character with materials as editable scene content.");
    }
    return sch::Object({
        {"size", sch::Number(0.000001, std::nullopt, "Overall size in current stage units.")},
    }, {"size"});
}

const std::vector<std::string>& AllPrimitiveTypes() {
    static const std::vector<std::string> kTypes = {
        "cube", "sphere", "plane", "cone", "cylinder", "torus", "sample",
        "tetrahedron", "octahedron", "dodecahedron", "icosahedron",
        "gear", "spring", "bolt", "nut", "rope"
    };
    return kTypes;
}

Json BuildCreateInputSchema() {
    Json::ArrayType alternatives;
    for (const std::string& type : AllPrimitiveTypes()) {
        alternatives.push_back(sch::Object({
            {"type", SchemaConstString(type)},
            {"name", sch::String("Requested prim name.", 1)},
            {"parentId", SchemaOneOf({
                sch::PrimPath("Explicit parent object."),
                SchemaNull("Create at the scene root.")})},
            {"geometry", PrimitiveGeometrySchema(type)},
            {"transform", SchemaTransform(
                "Complete initial transform. Translation places the primitive's documented local origin.")},
        }, {"type", "geometry"}));
    }
    Json itemSchema = SchemaOneOf(
        std::move(alternatives),
        "One exact discriminated primitive variant. Type and its matching geometry are required.");
    return sch::Object({
        {"items", sch::Array(std::move(itemSchema),
            "Primitive descriptions authored as one undoable batch.", 1, 4096)},
    }, {"items"});
}

Json BuildCreateResultSchema() {
    return sch::Object({
        {"changed", sch::Bool("True when the ordered primitive batch was created.")},
        {"createdCount", sch::Int(1, 4096, "Number of created primitives.")},
        {"ids", sch::Array(sch::PrimPath(), "Authoritative created IDs in input order.", 1, 4096)},
        {"canonicalization", sch::Array(
            sch::Object({
                {"inputIndex", sch::Int(0, 4095, "Zero-based input item index.")},
                {"field", sch::Enum({"name"}, "Submitted field that Clay resolved differently.")},
                {"requested", sch::String("Submitted value.", 1)},
                {"actual", sch::String("Authoritative value used in the created USD identity.", 1)},
            }, {"inputIndex", "field", "requested", "actual"},
               "Only server-resolved differences; omitted when every submitted value was accepted unchanged."),
            "Sparse server canonicalization differences.")},
    }, {"changed", "createdCount", "ids"});
}

Json BuildCreateFullResultSchema() {
    Json::ArrayType alternatives;
    for (const std::string& type : AllPrimitiveTypes()) {
        alternatives.push_back(sch::Object({
            {"id", sch::PrimPath("Created mesh object ID.")},
            {"type", SchemaConstString(type)},
            {"name", sch::String("Requested prim name.", 1)},
            {"parentId", SchemaOneOf({
                sch::PrimPath("Explicit parent object."),
                SchemaNull("Create at the scene root.")})},
            {"geometry", PrimitiveGeometrySchema(type)},
            {"transform", SchemaTransform(
                "Complete initial transform. Translation places the primitive's documented local origin.")},
        }, {"id", "type", "name", "parentId", "geometry", "transform"}));
    }
    Json itemSchema = SchemaOneOf(
        std::move(alternatives),
        "One exact discriminated primitive variant. Type and its matching geometry are required.");
    return sch::Object({
        {"changed", sch::Bool()},
        {"items", sch::Array(std::move(itemSchema))},
    }, {"items", "changed"});
}

Json BuildModifyPrimitiveOneOfSchema() {
    Json::ArrayType alts;
    for (const std::string& type : AllPrimitiveTypes()) {
        alts.push_back(sch::Object({
            {"type", SchemaConstString(type)},
            {"geometry", PrimitiveGeometrySchema(type)},
        }, {"type", "geometry"}));
    }
    return SchemaOneOf(std::move(alts), "Exact discriminated primitive type and matching geometry.");
}

Json BuildModifyInputSchema() {
    return sch::Object({
        {"id", sch::PrimPath("Primitive mesh object to regenerate.")},
        {"name", sch::String("Resulting prim name.", 1)},
        {"primitive", BuildModifyPrimitiveOneOfSchema()},
    }, {"id", "primitive"}, "One exact primitive update. Type and matching geometry are required.");
}

Json BuildModifyResultSchema() {
    Json canon = sch::Array(
        sch::Object({
            {"path", sch::String({}, 1)},
            {"requestedJson", sch::String()},
            {"actualJson", sch::String()},
        }, {"path", "requestedJson", "actualJson"}),
        "Sparse server-resolved differences from submitted values.");
    return sch::Object({
        {"changed", sch::Bool()},
        {"name", sch::String("Server-selected resulting object name; omitted when the submitted name was accepted unchanged.", 1)},
        {"canonicalization", std::move(canon)},
    }, {"changed"}, "Compact authoritative primitive-modification receipt.");
}

Json BuildModifyFullResultSchema() {
    return sch::Object({
        {"id", sch::PrimPath("Primitive mesh object to regenerate.")},
        {"name", sch::String("Resulting prim name.", 1)},
        {"primitive", BuildModifyPrimitiveOneOfSchema()},
        {"changed", sch::Bool()},
    }, {"id", "name", "primitive", "changed"},
       "The authoritative regenerated primitive identity, type, name, geometry, and change state.");
}

// ---------------------------------------------------------------------------
// Binary Undo Serialization for Mesh Snapshots (lossless & compact)
// ---------------------------------------------------------------------------

class ByteBufWriter {
public:
    template <typename T>
    void Pod(const T& v) {
        const auto* p = reinterpret_cast<const uint8_t*>(&v);
        data_.insert(data_.end(), p, p + sizeof(T));
    }
    void String(std::string_view s) {
        const uint32_t len = static_cast<uint32_t>(s.size());
        Pod(len);
        data_.insert(data_.end(), reinterpret_cast<const uint8_t*>(s.data()),
                     reinterpret_cast<const uint8_t*>(s.data()) + len);
    }
    void Mesh(const PrimitiveGenerator::IndexedPrimitiveMesh& m) {
        String(m.uvSetName);
        Pod(static_cast<uint32_t>(m.vertices.size()));
        for (float f : m.vertices) Pod(f);
        Pod(static_cast<uint32_t>(m.faces.size()));
        for (const auto& f : m.faces) {
            Pod(static_cast<uint32_t>(f.size()));
            for (int v : f) Pod(static_cast<int32_t>(v));
        }
        Pod(static_cast<uint32_t>(m.uvValues.size()));
        for (const Vec2& uv : m.uvValues) {
            Pod(uv.x);
            Pod(uv.y);
        }
        Pod(static_cast<uint32_t>(m.uvLoopIndices.size()));
        for (int32_t idx : m.uvLoopIndices) Pod(idx);
    }
    std::vector<uint8_t> Take() { return std::move(data_); }

private:
    std::vector<uint8_t> data_;
};

class ByteBufReader {
public:
    explicit ByteBufReader(std::span<const uint8_t> bytes) noexcept : bytes_(bytes) {}

    template <typename T>
    bool Pod(T& out) noexcept {
        if (pos_ + sizeof(T) > bytes_.size()) return false;
        std::memcpy(&out, bytes_.data() + pos_, sizeof(T));
        pos_ += sizeof(T);
        return true;
    }
    bool String(std::string& out) {
        uint32_t len = 0;
        if (!Pod(len) || pos_ + len > bytes_.size()) return false;
        out.assign(reinterpret_cast<const char*>(bytes_.data() + pos_), len);
        pos_ += len;
        return true;
    }
    bool Mesh(PrimitiveGenerator::IndexedPrimitiveMesh& m) {
        m = {};
        if (!String(m.uvSetName)) return false;
        uint32_t vc = 0;
        if (!Pod(vc)) return false;
        m.vertices.resize(vc);
        for (uint32_t i = 0; i < vc; ++i) {
            if (!Pod(m.vertices[i])) return false;
        }
        uint32_t fc = 0;
        if (!Pod(fc)) return false;
        m.faces.resize(fc);
        m.faceVertexCounts.resize(fc);
        for (uint32_t i = 0; i < fc; ++i) {
            uint32_t cnt = 0;
            if (!Pod(cnt)) return false;
            m.faceVertexCounts[i] = cnt;
            m.faces[i].resize(cnt);
            for (uint32_t k = 0; k < cnt; ++k) {
                int32_t v = 0;
                if (!Pod(v)) return false;
                m.faces[i][k] = v;
            }
        }
        uint32_t uvc = 0;
        if (!Pod(uvc)) return false;
        m.uvValues.resize(uvc);
        for (uint32_t i = 0; i < uvc; ++i) {
            if (!Pod(m.uvValues[i].x) || !Pod(m.uvValues[i].y)) return false;
        }
        uint32_t lc = 0;
        if (!Pod(lc)) return false;
        m.uvLoopIndices.resize(lc);
        for (uint32_t i = 0; i < lc; ++i) {
            if (!Pod(m.uvLoopIndices[i])) return false;
        }
        return true;
    }

private:
    std::span<const uint8_t> bytes_;
    size_t pos_ = 0;
};

// ---------------------------------------------------------------------------
// Selection Restoration Helper
// ---------------------------------------------------------------------------

void ApplySelection(const clay::ext::Selection& selection,
                    ClayCommandContext* ctx,
                    const std::vector<std::string>& paths,
                    const std::string& activePath) {
    if (!selection) return;
    std::vector<const char*> ptrs;
    ptrs.reserve(paths.size());
    for (const std::string& p : paths) ptrs.push_back(p.c_str());
    const char* active = !activePath.empty()
        ? activePath.c_str()
        : (paths.empty() ? nullptr : paths.back().c_str());
    (void)selection.SetSelectedObjects(ptrs, CLAY_SEL_OP_REPLACE, active, ctx);
}

// ---------------------------------------------------------------------------
// primitive.create
// ---------------------------------------------------------------------------

clay::ext::CommandOutcome ExecuteCreate(const clay::ext::HostContext& host,
                                        ClayCommandContext* ctx,
                                        std::string_view argsJson) {
    Json root;
    std::string parseErr;
    if (!Json::Parse(argsJson, root, &parseErr) || !root.IsObject())
        return clay::ext::CommandOutcome::Fail("Invalid JSON arguments: " + parseErr);

    const Json* itemsVal = root.Get("items");
    if (!itemsVal || !itemsVal->IsArray() || itemsVal->AsArray().empty())
        return clay::ext::CommandOutcome::Fail("primitive.create requires a non-empty 'items' array.");

    clay::ext::Scene scene(host);
    if (!scene)
        return clay::ext::CommandOutcome::Fail("Host does not provide clay.scene.");
    clay::ext::Selection selection(host);

    std::string writableReason;
    if (!scene.IsEditTargetWritable(ctx, &writableReason)) {
        return clay::ext::CommandOutcome::Fail(
            writableReason.empty()
                ? "Active USD edit target layer is read-only."
                : std::move(writableReason),
            "invalid_state",
            "");
    }

    const StageSpace stageSpace = ReadStageSpace(scene, ctx);

    struct PendingItem {
        bool isSample = false;
        const SampleAsset* sampleAsset = nullptr;
        bool sampleRigged = false;
        PrimitiveGenerator::IndexedPrimitiveMesh mesh;
        std::string type;
        std::string requestedName;
        std::string parentId;
        Json geometry;
        Json effectiveTransform;
        EulerTRS localTransform;
        bool hasExplicitTransform = false;
    };

    const auto& itemsArr = itemsVal->AsArray();
    std::vector<PendingItem> pending;
    pending.reserve(itemsArr.size());

    // Preflight the entire batch before mutating any scene state.
    for (size_t i = 0; i < itemsArr.size(); ++i) {
        const Json& item = itemsArr[i];
        if (!item.IsObject())
            return clay::ext::CommandOutcome::Fail("Item at index " + std::to_string(i) + " must be an object.");

        const Json* typeVal = item.Get("type");
        const Json* geomVal = item.Get("geometry");
        if (!typeVal || !typeVal->IsString() || !geomVal || !geomVal->IsObject())
            return clay::ext::CommandOutcome::Fail("Item at index " + std::to_string(i) + " requires string 'type' and object 'geometry'.");

        const std::string type = typeVal->AsString();
        PendingItem p;
        p.type = type;
        p.geometry = *geomVal;

        std::string defaultName;
        if (type == "sample") {
            p.isSample = true;
            const Json* sampleVal = geomVal->Get("sample");
            const Json* riggedVal = geomVal->Get("rigged");
            if (!sampleVal || !sampleVal->IsString() || !riggedVal || !riggedVal->IsBool())
                return clay::ext::CommandOutcome::Fail("Sample item requires string 'sample' and boolean 'rigged'.");
            const std::string sampleName = sampleVal->AsString();
            const SampleAsset* asset = FindSampleAsset(sampleName);
            if (!asset)
                return clay::ext::CommandOutcome::Fail("Unknown sample character: " + sampleName);
            if (riggedVal->AsBool() && !asset->hasSkeleton)
                return clay::ext::CommandOutcome::Fail(std::string(asset->label) + " is mesh-only; its skeleton asset has not been supplied yet.");
            std::string resolvedPath, resolveErr;
            if (!ResolveSampleAssetPath(host, *asset, resolvedPath, resolveErr))
                return clay::ext::CommandOutcome::Fail(resolveErr);
            p.sampleAsset = asset;
            p.sampleRigged = riggedVal->AsBool();
            defaultName = asset->label;
        } else {
            Vec3 cubeDims{1.0f, 1.0f, 1.0f};
            std::string err;
            auto params = GeometryToGeneratorParams(type, *geomVal, cubeDims, err);
            if (!err.empty())
                return clay::ext::CommandOutcome::Fail(err);
            GeneratedPrimitive gen = GeneratePrimitive(type, params, stageSpace, err);
            if (!err.empty())
                return clay::ext::CommandOutcome::Fail(err);
            if (type == "cube")
                ApplyDimensions(gen.meshData, cubeDims);
            p.mesh = PrimitiveGenerator::BuildIndexedMesh(std::move(gen.meshData));
            if (p.mesh.Empty())
                return clay::ext::CommandOutcome::Fail("Primitive generator produced empty geometry.");
            defaultName = gen.defaultName;
        }

        const std::string reqName = item.String("name");
        p.requestedName = reqName.empty() ? defaultName : reqName;

        const std::string reqParent = item.String("parentId");
        if (!reqParent.empty()) {
            p.parentId = reqParent;
            const std::string parentPath = "/items/" + std::to_string(i) + "/parentId";
            if (!scene.FindPrim(ctx, p.parentId.c_str())) {
                if (scene.IsStageRootParent(ctx, p.parentId.c_str())) {
                    p.parentId.clear();
                } else {
                    return clay::ext::CommandOutcome::Fail(
                        "Parent prim not found: " + p.parentId,
                        "unknown_target",
                        parentPath);
                }
            } else {
                std::string parentReason;
                if (!scene.CanCreateChildUnderPrim(ctx, p.parentId.c_str(), &parentReason)) {
                    return clay::ext::CommandOutcome::Fail(
                        parentReason.empty()
                            ? ("Parent does not permit ordinary child creation: " + p.parentId)
                            : std::move(parentReason),
                        "unsupported_operation",
                        parentPath);
                }
            }
        }

        const Json* transformVal = item.Get("transform");
        p.hasExplicitTransform = (transformVal != nullptr && transformVal->IsObject());
        const Json effectiveTransform = p.hasExplicitTransform ? *transformVal : IdentityTransformJson();
        p.effectiveTransform = effectiveTransform;
        auto solved = SolveLocalTransform(effectiveTransform, scene, ctx, p.parentId);
        if (!solved) {
            return clay::ext::CommandOutcome::Fail(
                "World placement cannot be solved through a singular parent transform.",
                "unsupported_transform",
                "/items/" + std::to_string(i) + "/transform");
        }
        p.localTransform = *solved;
        pending.push_back(std::move(p));
    }

    const std::vector<std::string> prevSelection = selection ? selection.SelectedObjects(ctx) : std::vector<std::string>{};
    const std::string prevActive = selection ? selection.ActiveObject(ctx) : std::string{};
    clay::ext::SelectionSnapshot beforeSelectionSnap =
        selection ? selection.CaptureSnapshot(ctx) : clay::ext::SelectionSnapshot{};

    std::vector<std::string> createdIds;
    createdIds.reserve(pending.size());

    clay::ext::UndoGroupScope undoGroup;
    if (auto ugRes = scene.BeginUndoGroup(ctx, "Create Primitive"); ugRes) {
        undoGroup = std::move(ugRes).Value();
    }

    auto cleanupOnFailure = [&]() {
        if (undoGroup.Active()) {
            undoGroup.Cancel();
        } else if (!createdIds.empty()) {
            (void)scene.DeletePrims(ctx, createdIds, true);
        }
        beforeSelectionSnap.Reset();
        ApplySelection(selection, ctx, prevSelection, prevActive);
    };

    for (const PendingItem& src : pending) {
        std::string createdId;
        std::string err;
        if (src.isSample) {
            if (!ImportSampleAsset(host, ctx, *src.sampleAsset, src.sampleRigged,
                                   src.parentId, src.requestedName, src.localTransform,
                                   src.hasExplicitTransform, createdId, err)) {
                cleanupOnFailure();
                return clay::ext::CommandOutcome::Fail(err.empty() ? "Sample import failed." : err);
            }
        } else {
            const char* parentArg = src.parentId.empty() ? nullptr : src.parentId.c_str();
            auto createRes = scene.CreatePrim(ctx, "mesh", parentArg, src.requestedName.c_str());
            if (!createRes) {
                cleanupOnFailure();
                return clay::ext::CommandOutcome::Fail(
                    createRes.Message().empty() ? "Failed to create mesh prim." : createRes.Message());
            }
            createdId = std::move(createRes).Value();
            if (!ApplyIndexedMeshToPrim(host, ctx, createdId.c_str(), src.mesh, "Create Primitive", &err)) {
                createdIds.push_back(createdId);
                cleanupOnFailure();
                return clay::ext::CommandOutcome::Fail(err.empty() ? "Failed to author primitive mesh." : err);
            }
            if (auto trsRes = scene.SetLocalTRS(ctx, createdId.c_str(), src.localTransform); !trsRes) {
                createdIds.push_back(createdId);
                cleanupOnFailure();
                return clay::ext::CommandOutcome::Fail(
                    trsRes.Message().empty() ? "Failed to set primitive transform." : trsRes.Message());
            }
            (void)scene.SetVisibility(ctx, createdId.c_str(), true);
        }

        createdIds.push_back(std::move(createdId));
    }

    if (undoGroup.Active())
        (void)undoGroup.Commit();
    ApplySelection(selection, ctx, createdIds, createdIds.empty() ? "" : createdIds.back());
    if (beforeSelectionSnap.Valid() &&
        beforeSelectionSnap.Commit("Create Primitive Selection", ctx)) {
        (void)beforeSelectionSnap.Release();
    }

    const std::string resultView = clay::ext::Commands(host).GetResultView(ctx);
    Json result;
    if (resultView == "full") {
        Json::ArrayType resolvedItems;
        resolvedItems.reserve(createdIds.size());
        for (size_t i = 0; i < createdIds.size(); ++i) {
            resolvedItems.push_back(Json::Object({
                {"id", createdIds[i]},
                {"type", pending[i].type},
                {"name", LeafName(createdIds[i])},
                {"parentId", pending[i].parentId.empty() ? Json::Null() : Json(pending[i].parentId)},
                {"geometry", pending[i].geometry},
                {"transform", pending[i].effectiveTransform},
            }));
        }
        result = Json::Object({
            {"changed", !createdIds.empty()},
            {"items", Json(std::move(resolvedItems))},
        });
    } else {
        Json::ArrayType idValues;
        Json::ArrayType canonValues;
        idValues.reserve(createdIds.size());
        for (size_t i = 0; i < createdIds.size(); ++i) {
            idValues.push_back(Json(createdIds[i]));
            const std::string actualName = LeafName(createdIds[i]);
            if (actualName != pending[i].requestedName) {
                canonValues.push_back(Json::Object({
                    {"inputIndex", static_cast<int64_t>(i)},
                    {"field", "name"},
                    {"requested", pending[i].requestedName},
                    {"actual", actualName},
                }));
            }
        }

        result = Json::Object({
            {"changed", !createdIds.empty()},
            {"createdCount", static_cast<int64_t>(createdIds.size())},
            {"ids", Json(std::move(idValues))},
        });
        if (!canonValues.empty())
            result.Set("canonicalization", Json(std::move(canonValues)));
    }

    // Host owns both the USD LayerUndoAction (via BeginUndoGroup) and the
    // SelectionAction (via SelectionSnapshot::Commit), so CLAY_CMD_UNDO_HOST_ONLY
    // survives plugin unload and hot-reload with zero plugin DLL dependency.
    return clay::ext::CommandOutcome::OkJson(
        result, {}, CLAY_CMD_UNDO_HOST_ONLY);
}

// ---------------------------------------------------------------------------
// primitive.modify
// ---------------------------------------------------------------------------

clay::ext::CommandOutcome ExecuteModify(const clay::ext::HostContext& host,
                                        ClayCommandContext* ctx,
                                        std::string_view argsJson) {
    Json root;
    std::string parseErr;
    if (!Json::Parse(argsJson, root, &parseErr) || !root.IsObject())
        return clay::ext::CommandOutcome::Fail("Invalid JSON arguments: " + parseErr);

    const std::string targetId = root.String("id");
    const Json* primVal = root.Get("primitive");
    if (targetId.empty() || !primVal || !primVal->IsObject())
        return clay::ext::CommandOutcome::Fail("primitive.modify requires string 'id' and object 'primitive'.");

    const std::string rawType = primVal->String("type");
    const Json* geomVal = primVal->Get("geometry");
    if (rawType.empty() || !geomVal || !geomVal->IsObject())
        return clay::ext::CommandOutcome::Fail("primitive.modify 'primitive' requires string 'type' and object 'geometry'.");

    clay::ext::Scene scene(host);
    if (!scene)
        return clay::ext::CommandOutcome::Fail("Host does not provide clay.scene.");

    std::string writableReason;
    if (!scene.IsEditTargetWritable(ctx, &writableReason)) {
        return clay::ext::CommandOutcome::Fail(
            writableReason.empty()
                ? "Active USD edit target layer is read-only."
                : std::move(writableReason),
            "invalid_state",
            "");
    }

    auto handleRes = scene.FindPrim(ctx, targetId.c_str());
    if (!handleRes)
        return clay::ext::CommandOutcome::Fail("Primitive target not found: " + targetId, "unknown_target", "/id");

    if (auto typeRes = scene.GetPrimTypeId(ctx, handleRes.Value()); typeRes && typeRes.Value() != "mesh")
        return clay::ext::CommandOutcome::Fail("Primitive target is not a mesh object: " + targetId);

    const StageSpace stageSpace = ReadStageSpace(scene, ctx);
    Vec3 cubeDims{1.0f, 1.0f, 1.0f};
    std::string err;
    auto params = GeometryToGeneratorParams(rawType, *geomVal, cubeDims, err);
    if (!err.empty())
        return clay::ext::CommandOutcome::Fail(err);

    GeneratedPrimitive generated = GeneratePrimitive(rawType, params, stageSpace, err);
    if (!err.empty())
        return clay::ext::CommandOutcome::Fail(err);
    if (generated.normalizedType == "cube")
        ApplyDimensions(generated.meshData, cubeDims);

    auto newMesh = PrimitiveGenerator::BuildIndexedMesh(std::move(generated.meshData));
    if (newMesh.Empty())
        return clay::ext::CommandOutcome::Fail("Primitive generator produced empty geometry.");

    PrimitiveGenerator::IndexedPrimitiveMesh beforeMesh;
    if (!CaptureIndexedMeshFromPrim(host, ctx, targetId.c_str(), beforeMesh, &err))
        return clay::ext::CommandOutcome::Fail(err.empty() ? "Failed to capture mesh state before modification." : err);

    const std::string beforeName = LeafName(targetId);
    const std::string reqName = root.String("name");
    const bool hasRequestedName = !reqName.empty();
    const std::string desiredName = hasRequestedName
        ? reqName
        : (beforeName.empty() ? generated.defaultName : beforeName);

    std::string finalPath = targetId;
    const bool didRename = (desiredName != beforeName);
    if (didRename) {
        auto renameRes = scene.RenamePrim(ctx, targetId.c_str(), desiredName.c_str());
        if (!renameRes)
            return clay::ext::CommandOutcome::Fail(
                renameRes.Message().empty() ? "Failed to rename primitive." : renameRes.Message());
        if (!renameRes->empty()) finalPath = std::move(renameRes).Value();
    }

    const std::string editName = "Modify " + desiredName;
    if (!ApplyIndexedMeshToPrim(host, ctx, finalPath.c_str(), newMesh, editName.c_str(), &err)) {
        if (didRename)
            (void)scene.RenamePrim(ctx, finalPath.c_str(), beforeName.c_str());
        return clay::ext::CommandOutcome::Fail(err.empty() ? "Failed to update primitive mesh." : err);
    }

    ByteBufWriter undoBuf;
    undoBuf.String(targetId);
    undoBuf.String(beforeName);
    undoBuf.String(finalPath);
    undoBuf.String(LeafName(finalPath));
    undoBuf.Mesh(beforeMesh);
    undoBuf.Mesh(newMesh);

    const std::string resultView = clay::ext::Commands(host).GetResultView(ctx);
    const std::string actualName = LeafName(finalPath);
    Json result;
    if (resultView == "full") {
        result = Json::Object({
            {"id", finalPath},
            {"name", actualName},
            {"primitive", Json::Object({
                {"type", generated.normalizedType},
                {"geometry", *geomVal},
            })},
            {"changed", true},
        });
    } else {
        result = Json::Object({
            {"changed", true},
        });
        if (!hasRequestedName || actualName != reqName)
            result.Set("name", actualName);
        if (generated.normalizedType != rawType) {
            result.Set("canonicalization", Json::Array({
                Json::Object({
                    {"path", "/primitive/type"},
                    {"requestedJson", Json(rawType).Dump()},
                    {"actualJson", Json(generated.normalizedType).Dump()},
                })
            }));
        }
    }

    return clay::ext::CommandOutcome::OkJson(
        result, undoBuf.Take(), CLAY_CMD_UNDO_PLUGIN_ONLY);
}

clay::ext::Result<void> UndoOrRedoModify(const clay::ext::HostContext& host,
                                         ClayCommandContext* ctx,
                                         std::span<const uint8_t> payload,
                                         bool isUndo) {
    if (payload.empty()) return clay::ext::Result<void>::Success();
    ByteBufReader reader(payload);
    std::string beforePath, beforeName, afterPath, afterName;
    PrimitiveGenerator::IndexedPrimitiveMesh beforeMesh, afterMesh;
    if (!reader.String(beforePath) || !reader.String(beforeName) ||
        !reader.String(afterPath) || !reader.String(afterName) ||
        !reader.Mesh(beforeMesh) || !reader.Mesh(afterMesh)) {
        return clay::ext::Result<void>::Fail(
            CLAY_ERR_INVALID_ARGUMENT, "Corrupt primitive.modify undo payload.");
    }

    clay::ext::Scene scene(host);
    if (!scene)
        return clay::ext::Result<void>::Fail(CLAY_ERR_UNSUPPORTED, "Host does not provide clay.scene.");

    const std::string& fromPath = isUndo ? afterPath : beforePath;
    const std::string& targetName = isUndo ? beforeName : afterName;
    const PrimitiveGenerator::IndexedPrimitiveMesh& targetMesh = isUndo ? beforeMesh : afterMesh;

    std::string activePath = fromPath;
    if (beforePath != afterPath) {
        auto renameRes = scene.RenamePrim(ctx, fromPath.c_str(), targetName.c_str());
        if (!renameRes)
            return clay::ext::Result<void>::Fail(renameRes.Error());
        if (!renameRes->empty()) activePath = std::move(renameRes).Value();
    }

    std::string err;
    if (!ApplyIndexedMeshToPrim(
            host, ctx, activePath.c_str(), targetMesh,
            isUndo ? "Undo Modify Primitive" : "Redo Modify Primitive", &err)) {
        return clay::ext::Result<void>::Fail(CLAY_ERR_UNKNOWN, err);
    }
    return clay::ext::Result<void>::Success();
}

} // namespace

bool RegisterPrimitiveCommands(const clay::ext::HostContext& host,
                               clay::ext::CommandRegistry& registry,
                               std::string& outError) {
    // 1. primitive.create
    {
        Json exampleInputItem = Json::Object({
            {"type", "cube"},
            {"name", "Keep"},
            {"parentId", "/World/Castle"},
            {"geometry", Json::Object({
                {"dimensions", Json::Array({400, 350, 400})},
            })},
            {"transform", Json::Object({
                {"translation", Json::Array({0, 175, 0})},
                {"rotationDegrees", Json::Array({0, 0, 0})},
                {"scale", Json::Array({1, 1, 1})},
                {"space", "local"},
            })},
        });
        Json exampleArgs = Json::Object({{"items", Json::Array({std::move(exampleInputItem)})}});
        Json exampleResult = Json::Object({
            {"changed", true},
            {"createdCount", 1},
            {"ids", Json::Array({"/World/Castle/Keep"})},
        });
        Json fullExampleResult = Json::Object({
            {"changed", true},
            {"items", Json::Array({
                Json::Object({
                    {"id", "/World/Castle/Keep"},
                    {"type", "cube"},
                    {"name", "Keep"},
                    {"parentId", "/World/Castle"},
                    {"geometry", Json::Object({
                        {"dimensions", Json::Array({400, 350, 400})},
                    })},
                    {"transform", Json::Object({
                        {"translation", Json::Array({0, 175, 0})},
                        {"rotationDegrees", Json::Array({0, 0, 0})},
                        {"scale", Json::Array({1, 1, 1})},
                        {"space", "local"},
                    })},
                }),
            })},
        });
        Json additionalViews = Json::Array({
            Json::Object({
                {"name", "full"},
                {"description", "Returns complete authoritative created primitive records in input order."},
                {"resultSchema", BuildCreateFullResultSchema()},
                {"exampleResult", std::move(fullExampleResult)},
            }),
        });

        clay::ext::CommandSpec spec;
        spec.id = "primitive.create";
        spec.displayName = "Create Primitive";
        spec.description =
            "Creates an ordered batch of typed primitive meshes or bundled sample characters. Every item requires a type and "
            "matching geometry; provide explicit identity, parenting, and placement when they matter.";
        spec.category = "Primitive";
        spec.mutationKind = CLAY_COMMAND_MUTATION;
        spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ARGUMENT_DEPENDENT;
        spec.isUndoable = true;
        spec.isRepeatable = true;
        spec.inputSchemaJson = BuildCreateInputSchema().Dump();
        spec.resultSchemaJson = BuildCreateResultSchema().Dump();
        spec.sampleInputJson = exampleArgs.Dump();
        spec.sampleResultJson = exampleResult.Dump();
        spec.additionalResultViewsJson = additionalViews.Dump();
        spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) {
            return ExecuteCreate(host, ctx, argsJson);
        };
        spec.resolveIsolation = [host](ClayCommandContext* ctx,
                                       std::string_view argsJson,
                                       ClayCommandIsolationSink& sink) -> clay::ext::Result<void> {
            Json root;
            std::string parseErr;
            if (!Json::Parse(argsJson, root, &parseErr) || !root.IsObject()) {
                return clay::ext::Result<void>::Fail(
                    CLAY_ERR_INVALID_ARGUMENT,
                    parseErr.empty() ? "Invalid JSON arguments." : parseErr);
            }
            const Json* itemsVal = root.Get("items");
            if (!itemsVal || !itemsVal->IsArray()) {
                return clay::ext::Result<void>::Fail(
                    CLAY_ERR_INVALID_ARGUMENT,
                    "primitive.create requires an 'items' array.");
            }
            clay::ext::Scene scene(host);
            uint32_t resolvedPolicy = CLAY_COMMAND_ISOLATION_ALLOWED;
            const auto& items = itemsVal->AsArray();
            for (size_t i = 0; i < items.size(); ++i) {
                const Json& item = items[i];
                const std::string parentId = item.IsObject() ? item.String("parentId") : std::string{};
                const bool isRoot = parentId.empty() || scene.IsStageRootParent(ctx, parentId.c_str());
                if (!isRoot && sink.add_target) {
                    const std::string argPath = "/items/" + std::to_string(i) + "/parentId";
                    sink.add_target(sink.handle, parentId.c_str(), argPath.c_str());
                }
                if (isRoot || !scene.IsPrimVisibleInIsolation(ctx, parentId.c_str())) {
                    resolvedPolicy = CLAY_COMMAND_ISOLATION_REQUIRES_EXIT_ISOLATION;
                }
            }
            if (sink.set_policy) {
                sink.set_policy(sink.handle, resolvedPolicy);
            }
            return clay::ext::Result<void>::Success();
        };

        if (auto res = registry.Register(host, std::move(spec)); !res) {
            outError = res.Message();
            return false;
        }
    }

    // 2. primitive.modify
    {
        Json exampleArgs = Json::Object({
            {"id", "/World/Ground"},
            {"name", "Ground"},
            {"primitive", Json::Object({
                {"type", "plane"},
                {"geometry", Json::Object({
                    {"dimensions", Json::Array({20, 20})},
                    {"subdivisions", Json::Array({8, 8})},
                })},
            })},
        });
        Json exampleResult = Json::Object({{"changed", true}});
        Json modifyFullExampleResult = Json::Object({
            {"id", "/World/Ground"},
            {"name", "Ground"},
            {"primitive", Json::Object({
                {"type", "plane"},
                {"geometry", Json::Object({
                    {"dimensions", Json::Array({20, 20})},
                    {"subdivisions", Json::Array({8, 8})},
                })},
            })},
            {"changed", true},
        });
        Json modifyAdditionalViews = Json::Array({
            Json::Object({
                {"name", "full"},
                {"description", "Returns the complete authoritative primitive descriptor after regeneration."},
                {"resultSchema", BuildModifyFullResultSchema()},
                {"exampleResult", std::move(modifyFullExampleResult)},
            }),
        });

        clay::ext::CommandSpec spec;
        spec.id = "primitive.modify";
        spec.displayName = "Modify Primitive";
        spec.description =
            "Regenerates one explicitly identified primitive mesh from exact type-specific geometry.";
        spec.category = "Primitive";
        spec.mutationKind = CLAY_COMMAND_MUTATION;
        spec.isolationPolicy = CLAY_COMMAND_ISOLATION_REQUIRES_WHOLE_MESH;
        spec.isUndoable = true;
        spec.isRepeatable = true;
        spec.inputSchemaJson = BuildModifyInputSchema().Dump();
        spec.resultSchemaJson = BuildModifyResultSchema().Dump();
        spec.sampleInputJson = exampleArgs.Dump();
        spec.sampleResultJson = exampleResult.Dump();
        spec.additionalResultViewsJson = modifyAdditionalViews.Dump();
        spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) {
            return ExecuteModify(host, ctx, argsJson);
        };
        spec.resolveIsolation = [](ClayCommandContext*,
                                   std::string_view argsJson,
                                   ClayCommandIsolationSink& sink) -> clay::ext::Result<void> {
            Json root;
            std::string parseErr;
            if (!Json::Parse(argsJson, root, &parseErr) || !root.IsObject()) {
                return clay::ext::Result<void>::Fail(
                    CLAY_ERR_INVALID_ARGUMENT,
                    parseErr.empty() ? "Invalid JSON arguments." : parseErr);
            }
            if (sink.set_policy) {
                sink.set_policy(sink.handle, CLAY_COMMAND_ISOLATION_REQUIRES_WHOLE_MESH);
            }
            const std::string targetId = root.String("id");
            if (!targetId.empty() && sink.add_target) {
                sink.add_target(sink.handle, targetId.c_str(), "/id");
            }
            return clay::ext::Result<void>::Success();
        };
        spec.undo = [host](ClayCommandContext* ctx, std::span<const uint8_t> payload) {
            return UndoOrRedoModify(host, ctx, payload, true);
        };
        spec.redo = [host](ClayCommandContext* ctx, std::span<const uint8_t> payload) {
            return UndoOrRedoModify(host, ctx, payload, false);
        };

        if (auto res = registry.Register(host, std::move(spec)); !res) {
            outError = res.Message();
            return false;
        }
    }

    return true;
}

} // namespace clay::primitives
