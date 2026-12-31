#include "PrimitiveTools.h"

#include "MechanicalGeometry.h"
#include "MeshAuthoring.h"
#include "PrimitiveGenerator.h"
#include "SampleAssets.h"

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace clay::primitives {

bool PrimitiveToolsHotState::Serialize(std::vector<uint8_t>& outBytes) const {
    using clay::ext::Json;
    Json toolsObj = Json::Object();
    for (const auto& [toolId, params] : toolParams) {
        Json paramObj = Json::Object();
        for (const auto& [k, v] : params)
            paramObj.Set(k, static_cast<double>(v));
        toolsObj.Set(toolId, std::move(paramObj));
    }
    const std::string dumped = Json::Object({
        {"version", 1},
        {"activeToolId", activeToolId},
        {"toolParams", std::move(toolsObj)},
    }).Dump();
    outBytes.assign(dumped.begin(), dumped.end());
    return true;
}

bool PrimitiveToolsHotState::Deserialize(std::span<const uint8_t> bytes) {
    using clay::ext::Json;
    toolParams.clear();
    pendingRestore.clear();
    activeToolId.clear();
    if (bytes.empty()) return true;

    const std::string_view sv(reinterpret_cast<const char*>(bytes.data()), bytes.size());
    Json root;
    if (!Json::Parse(sv, root) || !root.IsObject())
        return false;
    activeToolId = root.String("activeToolId");
    if (const Json* toolsObj = root.Get("toolParams"); toolsObj && toolsObj->IsObject()) {
        for (const auto& [toolId, pVal] : toolsObj->AsObject()) {
            if (!pVal.IsObject()) continue;
            std::map<std::string, float> restored;
            for (const auto& [k, v] : pVal.AsObject()) {
                if (v.IsNumber())
                    restored[k] = static_cast<float>(v.AsDouble());
            }
            if (!restored.empty()) {
                toolParams[toolId] = std::move(restored);
                pendingRestore.insert(toolId);
            }
        }
    }
    return true;
}

namespace {

using clay::ext::Json;
using clay::ext::Mat4;
using clay::ext::Vec3;

constexpr float kMinimumPrimitiveExtent = 0.0001f;
constexpr float kUnboundedFloatDisplayMax = 1000000.0f;
constexpr float kUnboundedIntDisplayMax = 1024.0f;

constexpr std::array<const char*, 5> kSolidLabels = {
    "Tetrahedron", "Cube", "Octahedron", "Dodecahedron", "Icosahedron"
};
constexpr std::array<const char*, 5> kSolidTokens = {
    "tetrahedron", "cube", "octahedron", "dodecahedron", "icosahedron"
};
constexpr std::array<const char*, 5> kMechanicalLabels = {
    "Gear", "Spring", "Bolt", "Nut", "Rope"
};
constexpr std::array<const char*, 5> kMechanicalTokens = {
    "gear", "spring", "bolt", "nut", "rope"
};
constexpr std::array<const char*, 4> kSampleTokens = {
    "humanoid", "canine", "arachnid", "scorpion"
};

enum class PrimitiveToolKind {
    Plane,
    Solids,
    Sphere,
    Cone,
    Cylinder,
    Torus,
    Mechanical,
    Sample
};

std::string ParentPathOf(std::string_view path) {
    const size_t slash = path.find_last_of('/');
    if (slash == std::string_view::npos || slash == 0)
        return {};
    std::string parent(path.substr(0, slash));
    if (parent == "/World")
        return {};
    return parent;
}

std::string LeafNameOf(std::string_view path) {
    const size_t slash = path.find_last_of('/');
    return slash == std::string_view::npos ? std::string(path) : std::string(path.substr(slash + 1));
}

float ParamVal(const std::map<std::string, float>& p, const char* key, float fallback) {
    const auto it = p.find(key);
    return it == p.end() ? fallback : it->second;
}

int ClampedIntParam(const std::map<std::string, float>& p, const char* key, int fallback, int lo, int hi) {
    return std::clamp(static_cast<int>(ParamVal(p, key, static_cast<float>(fallback))), lo, hi);
}

StageSpace QueryStageSpace(const clay::ext::HostContext& host) {
    StageSpace space;
    clay::ext::Scene scene(host);
    if (scene) {
        if (auto res = scene.GetStageSettings(nullptr); res) {
            space.upAxis = res->upAxis;
            space.metersPerUnit = res->metersPerUnit;
        }
    }
    return space;
}

std::string GenerateUniqueSiblingName(const clay::ext::HostContext& host,
                                      const std::string& baseName,
                                      const std::string& currentPrimPath) {
    clay::ext::Scene scene(host);
    if (!scene) return baseName;

    const std::string parentPath = ParentPathOf(currentPrimPath);
    auto childrenRes = scene.ListChildren(nullptr, parentPath.empty() ? nullptr : parentPath.c_str());
    if (!childrenRes)
        return baseName;

    std::set<std::string> existingNames;
    for (const std::string& child : childrenRes.Value()) {
        if (child == currentPrimPath) continue;
        existingNames.insert(LeafNameOf(child));
    }

    if (existingNames.find(baseName) == existingNames.end())
        return baseName;

    for (int suffix = 2; suffix < 100000; ++suffix) {
        const std::string candidate = baseName + "_" + std::to_string(suffix);
        if (existingNames.find(candidate) == existingNames.end())
            return candidate;
    }
    return baseName;
}

struct PrimitiveToolState {
    clay::ext::HostContext host{nullptr, nullptr};
    std::shared_ptr<PrimitiveToolsHotState> hotState;
    PrimitiveToolKind kind = PrimitiveToolKind::Plane;
    std::string toolId;
    StageSpace stageSpace;
    std::map<std::string, float> params;
    std::string currentItemId;

    // Mechanical rope curve cache
    std::vector<float> pathPoints;
    std::vector<float> pathOrigin;

    // Live-drag preview state for single-undo commit
    bool hasPendingPreview = false;
    PrimitiveGenerator::IndexedPrimitiveMesh pendingBeforeMesh;

    float UnitsFromMeters(double meters) const noexcept {
        return stageSpace.UnitsFromMeters(meters);
    }

    void SyncHotState() const {
        if (!hotState || toolId.empty()) return;
        hotState->activeToolId = toolId;
        hotState->toolParams[toolId] = params;
    }

    std::string PrimitiveTypeName() const {
        switch (kind) {
            case PrimitiveToolKind::Plane: return "Plane";
            case PrimitiveToolKind::Solids:
                return kSolidLabels[static_cast<size_t>(ClampedIntParam(params, "solidType", 1, 0, 4))];
            case PrimitiveToolKind::Sphere: return "Sphere";
            case PrimitiveToolKind::Cone: return "Cone";
            case PrimitiveToolKind::Cylinder: return "Cylinder";
            case PrimitiveToolKind::Torus: return "Torus";
            case PrimitiveToolKind::Mechanical:
                return kMechanicalLabels[static_cast<size_t>(ClampedIntParam(params, "mechanicalType", 0, 0, 4))];
            case PrimitiveToolKind::Sample:
                return GetSampleAssets()[static_cast<size_t>(ClampedIntParam(params, "sampleType", 0, 0, 3))].character;
        }
        return "Primitive";
    }

    std::map<std::string, float> DefaultParams() const {
        const float u = UnitsFromMeters(1.0);
        switch (kind) {
            case PrimitiveToolKind::Plane:
                return {
                    {"xDivisions", 3.0f},
                    {"zDivisions", 3.0f},
                    {"xSize", u},
                    {"zSize", u},
                };
            case PrimitiveToolKind::Solids:
                return {
                    {"solidType", 1.0f},
                    {"size", u},
                    {"xDivisions", 1.0f},
                    {"yDivisions", 1.0f},
                    {"zDivisions", 1.0f},
                };
            case PrimitiveToolKind::Sphere:
                return {
                    {"radius", UnitsFromMeters(0.5)},
                    {"vertDivisions", 16.0f},
                    {"horizDivisions", 32.0f},
                };
            case PrimitiveToolKind::Cone:
                return {
                    {"radius", UnitsFromMeters(0.5)},
                    {"height", u},
                    {"divisions", 16.0f},
                };
            case PrimitiveToolKind::Cylinder:
                return {
                    {"radius", UnitsFromMeters(0.5)},
                    {"height", u},
                    {"lengthDivisions", 1.0f},
                    {"widthDivisions", 16.0f},
                    {"fillTop", 1.0f},
                    {"fillBottom", 1.0f},
                };
            case PrimitiveToolKind::Torus:
                return {
                    {"innerRadius", UnitsFromMeters(0.15)},
                    {"outerRadius", UnitsFromMeters(0.35)},
                    {"tubeSegments", 8.0f},
                    {"radialSegments", 16.0f},
                };
            case PrimitiveToolKind::Mechanical:
                return {
                    {"mechanicalType", pathPoints.empty() ? 0.0f : 4.0f},
                    {"teeth", 20.0f},
                    {"module", 0.001f * u},
                    {"toothLength", 0.00225f * u},
                    {"pressureAngle", 20.0f},
                    {"faceWidth", 0.01f * u},
                    {"boreDiameter", 0.005f * u},
                    {"backlash", 0.0f},
                    {"wireDiameter", 0.001f * u},
                    {"outsideDiameter", 0.01f * u},
                    {"freeLength", 0.03f * u},
                    {"coils", 6.0f},
                    {"endStyle", 1.0f},
                    {"leftHanded", 0.0f},
                    {"diameter", 0.008f * u},
                    {"pitch", 0.00125f * u},
                    {"length", 0.03f * u},
                    {"radialDivisions", 48.0f},
                    {"threadLength", 0.03f * u},
                    {"headDiameter", 0.013f * u},
                    {"headHeight", 0.0053f * u},
                    {"headType", 0.0f},
                    {"acrossFlats", 0.013f * u},
                    {"height", 0.0065f * u},
                    {"nutType", 0.0f},
                    {"layLength", 0.04f * u},
                    {"strands", 12.0f},
                };
            case PrimitiveToolKind::Sample:
                return {
                    {"sampleType", 0.0f},
                    {"rigged", 0.0f},
                };
        }
        return {};
    }

    Json BuildCreateArgs(const std::string& objectName) const {
        auto num = [&](const char* key, float fallback) {
            return Json(static_cast<double>(ParamVal(params, key, fallback)));
        };

        std::string type = toolId;
        Json geometry = Json::Object();

        switch (kind) {
            case PrimitiveToolKind::Sample: {
                const int idx = ClampedIntParam(params, "sampleType", 0, 0, 3);
                geometry = Json::Object({
                    {"sample", kSampleTokens[static_cast<size_t>(idx)]},
                    {"rigged", ParamVal(params, "rigged", 0.0f) > 0.5f},
                });
                break;
            }
            case PrimitiveToolKind::Solids: {
                const int idx = ClampedIntParam(params, "solidType", 1, 0, 4);
                type = kSolidTokens[static_cast<size_t>(idx)];
                if (type == "cube") {
                    const Json size = num("size", UnitsFromMeters(1.0));
                    geometry = Json::Object({
                        {"dimensions", Json::Array({size, size, size})},
                        {"subdivisions", Json::Array({
                            num("xDivisions", 1), num("yDivisions", 1), num("zDivisions", 1)})},
                    });
                } else {
                    geometry = Json::Object({{"size", num("size", UnitsFromMeters(1.0))}});
                }
                break;
            }
            case PrimitiveToolKind::Sphere:
                geometry = Json::Object({
                    {"radius", num("radius", UnitsFromMeters(0.5))},
                    {"latitudeSegments", num("vertDivisions", 16)},
                    {"longitudeSegments", num("horizDivisions", 32)},
                });
                break;
            case PrimitiveToolKind::Plane:
                geometry = Json::Object({
                    {"dimensions", Json::Array({num("xSize", UnitsFromMeters(1.0)), num("zSize", UnitsFromMeters(1.0))})},
                    {"subdivisions", Json::Array({num("xDivisions", 3), num("zDivisions", 3)})},
                });
                break;
            case PrimitiveToolKind::Cone:
                geometry = Json::Object({
                    {"height", num("height", UnitsFromMeters(1.0))},
                    {"radius", num("radius", UnitsFromMeters(0.5))},
                    {"radialSegments", num("divisions", 16)},
                });
                break;
            case PrimitiveToolKind::Cylinder:
                geometry = Json::Object({
                    {"height", num("height", UnitsFromMeters(1.0))},
                    {"radius", num("radius", UnitsFromMeters(0.5))},
                    {"heightSegments", num("lengthDivisions", 1)},
                    {"radialSegments", num("widthDivisions", 16)},
                    {"capTop", ParamVal(params, "fillTop", 1.0f) > 0.5f},
                    {"capBottom", ParamVal(params, "fillBottom", 1.0f) > 0.5f},
                });
                break;
            case PrimitiveToolKind::Torus:
                geometry = Json::Object({
                    {"majorRadius", num("outerRadius", UnitsFromMeters(0.35))},
                    {"minorRadius", num("innerRadius", UnitsFromMeters(0.15))},
                    {"majorSegments", num("radialSegments", 16)},
                    {"minorSegments", num("tubeSegments", 8)},
                });
                break;
            case PrimitiveToolKind::Mechanical: {
                static const std::vector<std::vector<std::string>> kFields = {
                    {"teeth", "module", "toothLength", "pressureAngle", "faceWidth", "boreDiameter", "backlash"},
                    {"wireDiameter", "outsideDiameter", "freeLength", "coils", "endStyle", "leftHanded"},
                    {"diameter", "pitch", "length", "threadLength", "headDiameter", "headHeight", "headType", "radialDivisions"},
                    {"diameter", "pitch", "acrossFlats", "height", "nutType"},
                    {"diameter", "length", "layLength", "strands"},
                };
                const int idx = ClampedIntParam(params, "mechanicalType", 0, 0, 4);
                type = kMechanicalTokens[static_cast<size_t>(idx)];
                for (const std::string& key : kFields[static_cast<size_t>(idx)]) {
                    const float val = ParamVal(params, key.c_str(), 0.0f);
                    geometry.Set(key, (key == "closedEnds" || key == "leftHanded")
                        ? Json(val > 0.5f)
                        : Json(static_cast<double>(val)));
                }
                if (type == "rope" && !pathPoints.empty()) {
                    Json::ArrayType pts;
                    for (size_t i = 0; i + 2 < pathPoints.size(); i += 3) {
                        pts.push_back(Json::Array({
                            static_cast<double>(pathPoints[i]),
                            static_cast<double>(pathPoints[i + 1]),
                            static_cast<double>(pathPoints[i + 2]),
                        }));
                    }
                    geometry.Set("pathPoints", Json(std::move(pts)));
                }
                break;
            }
        }

        Json item = Json::Object({
            {"type", type},
            {"name", objectName},
            {"geometry", std::move(geometry)},
        });
        if (type == "rope" && pathOrigin.size() == 3) {
            item.Set("transform", Json::Object({
                {"translation", Json::Array({
                    static_cast<double>(pathOrigin[0]),
                    static_cast<double>(pathOrigin[1]),
                    static_cast<double>(pathOrigin[2]),
                })},
                {"rotationDegrees", Json::Array({0, 0, 0})},
                {"scale", Json::Array({1, 1, 1})},
                {"space", "world"},
            }));
        }

        return Json::Object({{"items", Json::Array({std::move(item)})}});
    }

    Json BuildModifyArgs(const std::string& objectId, const std::string& objectName) const {
        Json createArgs = BuildCreateArgs(objectName);
        Json item = std::move(createArgs.MutableObject().at("items").MutableArray().front());
        return Json::Object({
            {"id", objectId},
            {"name", std::move(item.MutableObject().at("name"))},
            {"primitive", Json::Object({
                {"type", std::move(item.MutableObject().at("type"))},
                {"geometry", std::move(item.MutableObject().at("geometry"))},
            })},
        });
    }

    PrimitiveGenerator::PrimitiveMeshData GeneratePreviewGeometry(
        const clay::ext::ToolHost& toolHost) const {
        PrimitiveGenerator::PrimitiveMeshData m;
        bool orientToStage = true;

        switch (kind) {
            case PrimitiveToolKind::Plane:
                m = PrimitiveGenerator::GeneratePlane(
                    static_cast<int>(ParamVal(params, "xDivisions", 3.0f)),
                    static_cast<int>(ParamVal(params, "zDivisions", 3.0f)),
                    ParamVal(params, "xSize", UnitsFromMeters(1.0)),
                    ParamVal(params, "zSize", UnitsFromMeters(1.0)));
                break;
            case PrimitiveToolKind::Solids: {
                const int st = ClampedIntParam(params, "solidType", 1, 0, 4);
                const float sz = ParamVal(params, "size", UnitsFromMeters(1.0));
                if (st == 1) {
                    m = PrimitiveGenerator::GenerateCube(
                        static_cast<int>(ParamVal(params, "xDivisions", 1.0f)),
                        static_cast<int>(ParamVal(params, "yDivisions", 1.0f)),
                        static_cast<int>(ParamVal(params, "zDivisions", 1.0f)),
                        sz);
                } else {
                    static constexpr PrimitiveGenerator::PlatonicSolidType kMap[5] = {
                        PrimitiveGenerator::PlatonicSolidType::Tetrahedron,
                        PrimitiveGenerator::PlatonicSolidType::Cube,
                        PrimitiveGenerator::PlatonicSolidType::Octahedron,
                        PrimitiveGenerator::PlatonicSolidType::Dodecahedron,
                        PrimitiveGenerator::PlatonicSolidType::Icosahedron,
                    };
                    m = PrimitiveGenerator::GeneratePlatonicSolid(kMap[st], sz);
                }
                break;
            }
            case PrimitiveToolKind::Sphere:
                m = PrimitiveGenerator::GenerateSphere(
                    static_cast<int>(ParamVal(params, "vertDivisions", 16.0f)),
                    static_cast<int>(ParamVal(params, "horizDivisions", 32.0f)),
                    ParamVal(params, "radius", UnitsFromMeters(0.5)));
                break;
            case PrimitiveToolKind::Cone:
                m = PrimitiveGenerator::GenerateCone(
                    ParamVal(params, "height", UnitsFromMeters(1.0)),
                    static_cast<int>(ParamVal(params, "divisions", 16.0f)),
                    ParamVal(params, "radius", UnitsFromMeters(0.5)));
                break;
            case PrimitiveToolKind::Cylinder:
                m = PrimitiveGenerator::GenerateCylinder(
                    ParamVal(params, "height", UnitsFromMeters(1.0)),
                    static_cast<int>(ParamVal(params, "lengthDivisions", 1.0f)),
                    static_cast<int>(ParamVal(params, "widthDivisions", 16.0f)),
                    ParamVal(params, "radius", UnitsFromMeters(0.5)),
                    ParamVal(params, "fillTop", 1.0f) > 0.5f,
                    ParamVal(params, "fillBottom", 1.0f) > 0.5f);
                break;
            case PrimitiveToolKind::Torus:
                m = PrimitiveGenerator::GenerateTorus(
                    ParamVal(params, "innerRadius", UnitsFromMeters(0.15)),
                    ParamVal(params, "outerRadius", UnitsFromMeters(0.35)),
                    static_cast<int>(ParamVal(params, "tubeSegments", 8.0f)),
                    static_cast<int>(ParamVal(params, "radialSegments", 16.0f)));
                break;
            case PrimitiveToolKind::Mechanical: {
                const int mt = ClampedIntParam(params, "mechanicalType", 0, 0, 4);
                try {
                    m = MechanicalGeometry::Generate(
                        kMechanicalTokens[static_cast<size_t>(mt)],
                        params,
                        mt == 4 ? pathPoints : std::vector<float>{});
                } catch (const std::invalid_argument& e) {
                    toolHost.SetStatus(e.what(), CLAY_SEVERITY_WARNING);
                    return {};
                }
                if (mt == 4 && !pathPoints.empty())
                    orientToStage = false;
                break;
            }
            case PrimitiveToolKind::Sample:
                return {};
        }

        if (orientToStage && !m.verts.empty())
            ApplyUpAxisCorrectionToPoints(m.verts, CLAY_UP_AXIS_Y, stageSpace.upAxis);
        return m;
    }

    void SampleSelectedCurveIfAny(const clay::ext::ToolHost& toolHost) {
        pathPoints.clear();
        pathOrigin.clear();

        clay::ext::Selection selection(host);
        clay::ext::Scene scene(host);
        std::string curvePath;
        if (selection && scene) {
            const std::string active = selection.ActiveObject(nullptr);
            if (!active.empty()) {
                if (auto h = scene.FindPrim(nullptr, active.c_str()); h) {
                    if (auto typeId = scene.GetPrimTypeId(nullptr, h.Value());
                        typeId && typeId.Value() == "curve") {
                        curvePath = active;
                    }
                }
            }
        }
        if (curvePath.empty())
            curvePath = toolHost.FindSelectedPrimOfType("curve");
        if (curvePath.empty())
            return;

        // Primary path: sample CurveRail via canonical clay.curves
        clay::ext::Curves curves(host);
        if (curves) {
            ClayCurveRailInput rail{};
            rail.struct_size = sizeof(ClayCurveRailInput);
            rail.prim_path = curvePath.c_str();

            ClayCurveRailSampling probe{};
            probe.struct_size = sizeof(ClayCurveRailSampling);
            probe.mode = CLAY_CURVE_SAMPLE_CONTROL_POINTS;

            if (auto probeRes = curves.SampleCurveRail(nullptr, rail, probe);
                probeRes && probeRes->points.size() >= 2 && probeRes->totalLength > 1e-6f) {
                const float stepLen = std::max(UnitsFromMeters(0.01), 1e-5f);
                const int samples = std::clamp(static_cast<int>(probeRes->totalLength / stepLen), 32, 1024);

                ClayCurveRailSampling uniform{};
                uniform.struct_size = sizeof(ClayCurveRailSampling);
                uniform.mode = CLAY_CURVE_SAMPLE_UNIFORM_COUNT;
                uniform.count = static_cast<uint64_t>(samples + 1);

                if (auto sampleRes = curves.SampleCurveRail(nullptr, rail, uniform);
                    sampleRes && sampleRes->points.size() >= 2) {
                    const Vec3 origin = sampleRes->points.front();
                    pathOrigin = {origin.x, origin.y, origin.z};
                    pathPoints.reserve(sampleRes->points.size() * 3);
                    for (const Vec3& pt : sampleRes->points) {
                        pathPoints.push_back(pt.x - origin.x);
                        pathPoints.push_back(pt.y - origin.y);
                        pathPoints.push_back(pt.z - origin.z);
                    }
                    return;
                }
            }

            // Fallback path: read BasisCurves directly via canonical clay.curves
            if (auto bcRes = curves.ReadBasisCurves(nullptr, curvePath.c_str());
                bcRes && bcRes->points.size() >= 2) {
                Mat4 world = Mat4::Identity();
                if (scene) {
                    if (auto wm = scene.GetWorldMatrix(nullptr, curvePath.c_str(), true); wm)
                        world = wm.Value();
                }
                const Vec3 origin = world.TransformPoint(bcRes->points.front());
                pathOrigin = {origin.x, origin.y, origin.z};
                pathPoints.reserve(bcRes->points.size() * 3);
                for (const Vec3& p : bcRes->points) {
                    const Vec3 wp = world.TransformPoint(p);
                    pathPoints.push_back(wp.x - origin.x);
                    pathPoints.push_back(wp.y - origin.y);
                    pathPoints.push_back(wp.z - origin.z);
                }
            }
        }
    }

    void CreateInitialPrimitive(const clay::ext::ToolHost& toolHost) {
        const std::string argsJson = BuildCreateArgs(PrimitiveTypeName()).Dump();
        std::string resultJson, err;
        if (!toolHost.ExecuteCommandJson("primitive.create", argsJson.c_str(), &resultJson, &err)) {
            toolHost.SetStatus(err.empty() ? "Primitive creation failed" : err.c_str(),
                               CLAY_SEVERITY_ERROR);
            currentItemId.clear();
            return;
        }
        Json res;
        if (Json::Parse(resultJson, res)) {
            const auto ids = res.StringArray("ids");
            if (!ids.empty()) currentItemId = ids.front();
        }
    }

    void UpdateLivePreview(const clay::ext::ToolHost& toolHost) {
        if (currentItemId.empty()) return;
        if (!hasPendingPreview) {
            if (!CaptureIndexedMeshFromPrim(host, nullptr, currentItemId.c_str(), pendingBeforeMesh))
                return;
            hasPendingPreview = true;
        }
        auto meshData = GeneratePreviewGeometry(toolHost);
        if (meshData.verts.empty() || meshData.faces.empty()) return;
        auto indexed = PrimitiveGenerator::BuildIndexedMesh(std::move(meshData));
        if (indexed.Empty()) return;
        (void)ApplyIndexedMeshToPrim(host, nullptr, currentItemId.c_str(), indexed, "Preview Primitive");
    }

    void CommitPendingPreview(const clay::ext::ToolHost& toolHost) {
        if (currentItemId.empty() || !hasPendingPreview) return;

        PrimitiveGenerator::IndexedPrimitiveMesh finalSnapshot;
        const bool haveFinal = CaptureIndexedMeshFromPrim(host, nullptr, currentItemId.c_str(), finalSnapshot);

        // Restore pre-drag state before dispatching undoable primitive.modify
        if (!pendingBeforeMesh.Empty())
            (void)ApplyIndexedMeshToPrim(host, nullptr, currentItemId.c_str(), pendingBeforeMesh, "Restore Pre-Drag Mesh");

        const std::string finalName = LeafNameOf(currentItemId);
        const std::string argsJson = BuildModifyArgs(currentItemId, finalName).Dump();
        std::string resultJson, err;
        if (!toolHost.ExecuteCommandJson("primitive.modify", argsJson.c_str(), &resultJson, &err)) {
            if (haveFinal && !finalSnapshot.Empty())
                (void)ApplyIndexedMeshToPrim(host, nullptr, currentItemId.c_str(), finalSnapshot, "Restore Preview Mesh");
            const std::string msg = err.empty() ? ("Modify " + PrimitiveTypeName() + " failed") : err;
            toolHost.SetStatus(msg.c_str(), CLAY_SEVERITY_ERROR);
        }

        pendingBeforeMesh = {};
        hasPendingPreview = false;
    }

    void OnParamChange(const char* key, float value, const clay::ext::ToolHost& toolHost) {
        params[key] = value;
        SyncHotState();
        UpdateLivePreview(toolHost);
    }

    void OnPrimitiveTypeChange(const char* key, float value, const clay::ext::ToolHost& toolHost) {
        if (currentItemId.empty()) return;
        float& param = params[key];
        if (param == value) return;

        CommitPendingPreview(toolHost);
        const float previous = param;
        param = value;
        SyncHotState();

        const std::string uniqueName = GenerateUniqueSiblingName(host, PrimitiveTypeName(), currentItemId);
        const std::string argsJson = BuildModifyArgs(currentItemId, uniqueName).Dump();
        std::string resultJson, err;
        if (!toolHost.ExecuteCommandJson("primitive.modify", argsJson.c_str(), &resultJson, &err)) {
            param = previous;
            SyncHotState();
            if (!err.empty()) toolHost.SetStatus(err.c_str(), CLAY_SEVERITY_ERROR);
            return;
        }
        Json res;
        if (Json::Parse(resultJson, res)) {
            const std::string newId = res.String("id");
            if (!newId.empty()) {
                currentItemId = newId;
                return;
            }
        }
        const std::string parent = ParentPathOf(currentItemId);
        currentItemId = (parent.empty() ? "/World/" : (parent + "/")) + uniqueName;
    }

    void DeleteCurrentSamplePreview(const clay::ext::ToolHost& toolHost) {
        if (currentItemId.empty()) return;
        const std::string deleteArgs = Json::Object({
            {"ids", Json::Array({currentItemId})},
            {"force", true},
        }).Dump();
        if (!toolHost.ExecuteCommandJson("scene.deleteObjects", deleteArgs.c_str())) {
            clay::ext::Scene scene(host);
            if (scene)
                (void)scene.DeletePrims(nullptr, {currentItemId}, true);
        }
        currentItemId.clear();
    }

    void RefreshSamplePreview(const clay::ext::ToolHost& toolHost) {
        DeleteCurrentSamplePreview(toolHost);
        CreateInitialPrimitive(toolHost);
        if (!currentItemId.empty())
            toolHost.SetStatus("Choose a sample to preview. Apply keeps it; Cancel removes it.", CLAY_SEVERITY_INFO);
    }
};

clay::ext::ToolOptionValue MakeFloatOption(std::string id,
                                           std::string label,
                                           float value,
                                           float defaultVal,
                                           float minVal,
                                           float maxVal = kUnboundedFloatDisplayMax,
                                           bool clampMax = false,
                                           std::string tooltip = {}) {
    clay::ext::ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_FLOAT;
    o.floatValue = value;
    o.defaultValue = defaultVal;
    o.minValue = minVal;
    o.maxValue = maxVal;
    o.dragSpeed = std::max(0.01f, std::fabs(defaultVal) * 0.01f);
    o.optionFlags = CLAY_TOOL_OPT_FLAG_HAS_DEFAULT |
                    (clampMax ? 0u : CLAY_TOOL_OPT_FLAG_NO_CLAMP_MAX);
    o.tooltip = std::move(tooltip);
    o.enabled = true;
    return o;
}

clay::ext::ToolOptionValue MakeIntOption(std::string id,
                                         std::string label,
                                         int32_t value,
                                         int32_t defaultVal,
                                         int32_t minVal,
                                         int32_t maxVal = static_cast<int32_t>(kUnboundedIntDisplayMax),
                                         bool clampMax = false) {
    clay::ext::ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_INT;
    o.intValue = value;
    o.defaultValue = static_cast<float>(defaultVal);
    o.minValue = static_cast<float>(minVal);
    o.maxValue = static_cast<float>(maxVal);
    o.dragSpeed = 0.25f;
    o.optionFlags = CLAY_TOOL_OPT_FLAG_HAS_DEFAULT |
                    (clampMax ? 0u : CLAY_TOOL_OPT_FLAG_NO_CLAMP_MAX);
    o.enabled = true;
    return o;
}

clay::ext::ToolOptionValue MakeToggleOption(std::string id, std::string label, bool value, bool enabled = true) {
    clay::ext::ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_TOGGLE;
    o.boolValue = value;
    o.enabled = enabled;
    return o;
}

clay::ext::ToolOptionValue MakeEnumOption(std::string id,
                                          std::string label,
                                          int32_t index,
                                          std::vector<std::string> choices,
                                          bool segmented = false) {
    clay::ext::ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_ENUM;
    const int32_t clamped = choices.empty()
        ? 0
        : std::clamp(index, 0, static_cast<int32_t>(choices.size()) - 1);
    o.intValue = clamped;
    if (!choices.empty()) o.stringValue = choices[static_cast<size_t>(clamped)];
    o.enumOptions = std::move(choices);
    if (segmented) o.optionFlags |= CLAY_TOOL_OPT_FLAG_SEGMENTED;
    o.enabled = true;
    return o;
}

clay::ext::ToolOptionValue MakeLabelOption(std::string id, std::string text) {
    clay::ext::ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(text);
    o.kind = CLAY_TOOL_OPT_LABEL;
    o.enabled = true;
    return o;
}

int ResolveEnumIndex(const ClayToolOptionDesc& desc, const std::vector<std::string>& choices) {
    int idx = desc.int_value;
    if (desc.string_value && *desc.string_value) {
        const std::string_view sv(desc.string_value);
        for (size_t i = 0; i < choices.size(); ++i) {
            if (choices[i] == sv) {
                idx = static_cast<int>(i);
                break;
            }
        }
    }
    return choices.empty() ? 0 : std::clamp(idx, 0, static_cast<int>(choices.size()) - 1);
}

void CollectOptionsForState(const PrimitiveToolState& st, std::vector<clay::ext::ToolOptionValue>& opts) {
    opts.clear();
    const float u = st.UnitsFromMeters(1.0);

    switch (st.kind) {
        case PrimitiveToolKind::Plane: {
            opts.push_back(MakeFloatOption("planeXSize", "X Size", ParamVal(st.params, "xSize", u), u, kMinimumPrimitiveExtent));
            opts.push_back(MakeFloatOption("planeZSize", "Z Size", ParamVal(st.params, "zSize", u), u, kMinimumPrimitiveExtent));
            opts.push_back(MakeIntOption("planeXDivisions", "X Divisions", static_cast<int32_t>(ParamVal(st.params, "xDivisions", 3.0f)), 3, 1));
            opts.push_back(MakeIntOption("planeZDivisions", "Z Divisions", static_cast<int32_t>(ParamVal(st.params, "zDivisions", 3.0f)), 3, 1));
            break;
        }
        case PrimitiveToolKind::Solids: {
            const int solidType = ClampedIntParam(st.params, "solidType", 1, 0, 4);
            opts.push_back(MakeEnumOption("solidType", "Solid", solidType,
                {"Tetrahedron", "Cube", "Octahedron", "Dodecahedron", "Icosahedron"}));
            opts.push_back(MakeFloatOption("solidSize", "Size", ParamVal(st.params, "size", u), u,
                kMinimumPrimitiveExtent, kUnboundedFloatDisplayMax, false, "Size in current stage units."));
            if (solidType == 1) {
                opts.push_back(MakeIntOption("cubeXDivisions", "X Divisions", static_cast<int32_t>(ParamVal(st.params, "xDivisions", 1.0f)), 1, 1));
                opts.push_back(MakeIntOption("cubeYDivisions", "Y Divisions", static_cast<int32_t>(ParamVal(st.params, "yDivisions", 1.0f)), 1, 1));
                opts.push_back(MakeIntOption("cubeZDivisions", "Z Divisions", static_cast<int32_t>(ParamVal(st.params, "zDivisions", 1.0f)), 1, 1));
            }
            break;
        }
        case PrimitiveToolKind::Sphere: {
            const float defR = st.UnitsFromMeters(0.5);
            opts.push_back(MakeFloatOption("sphereRadius", "Radius", ParamVal(st.params, "radius", defR), defR, kMinimumPrimitiveExtent));
            opts.push_back(MakeIntOption("sphereVertDivisions", "Vertical", static_cast<int32_t>(ParamVal(st.params, "vertDivisions", 16.0f)), 16, 2));
            opts.push_back(MakeIntOption("sphereHorizDivisions", "Horizontal", static_cast<int32_t>(ParamVal(st.params, "horizDivisions", 32.0f)), 32, 3));
            break;
        }
        case PrimitiveToolKind::Cone: {
            const float defR = st.UnitsFromMeters(0.5);
            opts.push_back(MakeFloatOption("coneRadius", "Radius", ParamVal(st.params, "radius", defR), defR, kMinimumPrimitiveExtent));
            opts.push_back(MakeFloatOption("coneHeight", "Height", ParamVal(st.params, "height", u), u, kMinimumPrimitiveExtent));
            opts.push_back(MakeIntOption("coneDivisions", "Divisions", static_cast<int32_t>(ParamVal(st.params, "divisions", 16.0f)), 16, 3));
            break;
        }
        case PrimitiveToolKind::Cylinder: {
            const float defR = st.UnitsFromMeters(0.5);
            opts.push_back(MakeFloatOption("cylinderRadius", "Radius", ParamVal(st.params, "radius", defR), defR, kMinimumPrimitiveExtent));
            opts.push_back(MakeFloatOption("cylinderHeight", "Height", ParamVal(st.params, "height", u), u, kMinimumPrimitiveExtent));
            opts.push_back(MakeIntOption("cylinderLengthDivisions", "Length Divisions", static_cast<int32_t>(ParamVal(st.params, "lengthDivisions", 1.0f)), 1, 1));
            opts.push_back(MakeIntOption("cylinderWidthDivisions", "Width Divisions", static_cast<int32_t>(ParamVal(st.params, "widthDivisions", 16.0f)), 16, 3));
            opts.push_back(MakeToggleOption("cylinderFillTop", "Fill Top", ParamVal(st.params, "fillTop", 1.0f) > 0.5f));
            opts.push_back(MakeToggleOption("cylinderFillBottom", "Fill Bottom", ParamVal(st.params, "fillBottom", 1.0f) > 0.5f));
            break;
        }
        case PrimitiveToolKind::Torus: {
            const float defIn = st.UnitsFromMeters(0.15);
            const float defOut = st.UnitsFromMeters(0.35);
            opts.push_back(MakeFloatOption("torusInnerRadius", "Inner Radius", ParamVal(st.params, "innerRadius", defIn), defIn, kMinimumPrimitiveExtent));
            opts.push_back(MakeFloatOption("torusOuterRadius", "Outer Radius", ParamVal(st.params, "outerRadius", defOut), defOut, kMinimumPrimitiveExtent));
            opts.push_back(MakeIntOption("torusTubeSegments", "Tube Segments", static_cast<int32_t>(ParamVal(st.params, "tubeSegments", 8.0f)), 8, 3));
            opts.push_back(MakeIntOption("torusRadialSegments", "Radial Segments", static_cast<int32_t>(ParamVal(st.params, "radialSegments", 16.0f)), 16, 3));
            break;
        }
        case PrimitiveToolKind::Mechanical: {
            const int type = ClampedIntParam(st.params, "mechanicalType", 0, 0, 4);
            opts.push_back(MakeEnumOption("mechanicalType", "Type", type,
                {"Gear", "Spring", "Bolt", "Nut", "Rope"}));
            auto addDim = [&](const char* key, const char* label, float defVal) {
                opts.push_back(MakeFloatOption(key, label, ParamVal(st.params, key, defVal), defVal,
                    kMinimumPrimitiveExtent, kUnboundedFloatDisplayMax, false, "Dimension in current stage units."));
            };
            if (type == 0) {
                opts.push_back(MakeIntOption("teeth", "Teeth", static_cast<int32_t>(ParamVal(st.params, "teeth", 20.0f)), 20, 6, 200, true));
                addDim("module", "Module", 0.001f * u);
                addDim("toothLength", "Tooth Length", 0.00225f * u);
                addDim("faceWidth", "Face Width", 0.01f * u);
                addDim("boreDiameter", "Bore Diameter", 0.005f * u);
                opts.push_back(MakeFloatOption("pressureAngle", "Pressure Angle", ParamVal(st.params, "pressureAngle", 20.0f), 20.0f, 10.0f, 35.0f, true));
                opts.push_back(MakeFloatOption("backlash", "Backlash", ParamVal(st.params, "backlash", 0.0f), 0.0f, 0.0f, ParamVal(st.params, "module", 0.001f * u), true));
            } else if (type == 1) {
                addDim("wireDiameter", "Wire Diameter", 0.001f * u);
                addDim("outsideDiameter", "Outside Diameter", 0.01f * u);
                addDim("freeLength", "Free Length", 0.03f * u);
                addDim("coils", "Coils", 6.0f);
                const int endStyle = ClampedIntParam(st.params, "endStyle", 1, 0, 2);
                opts.push_back(MakeEnumOption("endStyle", "Ends", endStyle, {"Open", "Closed", "Ground"}));
                opts.push_back(MakeToggleOption("leftHanded", "Left Handed", ParamVal(st.params, "leftHanded", 0.0f) > 0.5f));
            } else if (type == 2) {
                const int headType = ClampedIntParam(st.params, "headType", 0, 0, 3);
                opts.push_back(MakeEnumOption("headType", "Head", headType,
                    {"Hex", "Socket Cap", "Button", "Countersunk"}));
                addDim("diameter", "Thread Diameter", 0.008f * u);
                addDim("pitch", "Thread Pitch", 0.00125f * u);
                opts.push_back(MakeIntOption("radialDivisions", "Radial Divisions", static_cast<int32_t>(ParamVal(st.params, "radialDivisions", 48.0f)), 48, 12, 128, true));
                addDim("length", "Length", 0.03f * u);
                addDim("headDiameter", headType == 0 ? "Head Across Flats" : "Head Diameter", 0.013f * u);
                addDim("threadLength", "Thread Length", 0.03f * u);
                addDim("headHeight", "Head Height", 0.0053f * u);
            } else if (type == 3) {
                const int nutType = ClampedIntParam(st.params, "nutType", 0, 0, 2);
                opts.push_back(MakeEnumOption("nutType", "Style", nutType, {"Regular", "Thin", "Flange"}));
                addDim("diameter", "Thread Diameter", 0.008f * u);
                addDim("pitch", "Thread Pitch", 0.00125f * u);
                addDim("acrossFlats", "Across Flats", 0.013f * u);
                addDim("height", "Height", 0.0065f * u);
            } else {
                addDim("diameter", "Diameter", 0.008f * u);
                addDim("length", "Length", 0.3f * u);
                addDim("layLength", "Lay Length", 0.04f * u);
                opts.push_back(MakeIntOption("strands", "Strands", static_cast<int32_t>(ParamVal(st.params, "strands", 12.0f)), 12, 4, 24, true));
            }
            break;
        }
        case PrimitiveToolKind::Sample: {
            const int idx = ClampedIntParam(st.params, "sampleType", 0, 0, 3);
            opts.push_back(MakeEnumOption("sampleType", "", idx, {"Clay", "Copper", "Spike", "Sting"}, true));
            const auto& asset = GetSampleAssets()[static_cast<size_t>(idx)];
            opts.push_back(MakeToggleOption("sampleRigged", "Skeleton + Skinning",
                ParamVal(st.params, "rigged", 0.0f) > 0.5f, asset.hasSkeleton));
            opts.push_back(MakeLabelOption("sampleStatus",
                std::string(asset.character) + (asset.hasSkeleton ? "" : " - mesh only; skeleton coming later")));
            break;
        }
    }
}

void HandleOptionChanged(PrimitiveToolState& st,
                         const std::string& id,
                         const ClayToolOptionDesc& val,
                         const clay::ext::ToolHost& toolHost) {
    switch (st.kind) {
        case PrimitiveToolKind::Plane:
            if (id == "planeXSize") st.OnParamChange("xSize", val.float_value, toolHost);
            else if (id == "planeZSize") st.OnParamChange("zSize", val.float_value, toolHost);
            else if (id == "planeXDivisions") st.OnParamChange("xDivisions", static_cast<float>(val.int_value), toolHost);
            else if (id == "planeZDivisions") st.OnParamChange("zDivisions", static_cast<float>(val.int_value), toolHost);
            break;
        case PrimitiveToolKind::Solids:
            if (id == "solidType") {
                const int idx = ResolveEnumIndex(val, {"Tetrahedron", "Cube", "Octahedron", "Dodecahedron", "Icosahedron"});
                st.OnPrimitiveTypeChange("solidType", static_cast<float>(idx), toolHost);
            } else if (id == "solidSize") st.OnParamChange("size", val.float_value, toolHost);
            else if (id == "cubeXDivisions") st.OnParamChange("xDivisions", static_cast<float>(val.int_value), toolHost);
            else if (id == "cubeYDivisions") st.OnParamChange("yDivisions", static_cast<float>(val.int_value), toolHost);
            else if (id == "cubeZDivisions") st.OnParamChange("zDivisions", static_cast<float>(val.int_value), toolHost);
            break;
        case PrimitiveToolKind::Sphere:
            if (id == "sphereRadius") st.OnParamChange("radius", val.float_value, toolHost);
            else if (id == "sphereVertDivisions") st.OnParamChange("vertDivisions", static_cast<float>(val.int_value), toolHost);
            else if (id == "sphereHorizDivisions") st.OnParamChange("horizDivisions", static_cast<float>(val.int_value), toolHost);
            break;
        case PrimitiveToolKind::Cone:
            if (id == "coneRadius") st.OnParamChange("radius", val.float_value, toolHost);
            else if (id == "coneHeight") st.OnParamChange("height", val.float_value, toolHost);
            else if (id == "coneDivisions") st.OnParamChange("divisions", static_cast<float>(val.int_value), toolHost);
            break;
        case PrimitiveToolKind::Cylinder:
            if (id == "cylinderHeight") st.OnParamChange("height", val.float_value, toolHost);
            else if (id == "cylinderRadius") st.OnParamChange("radius", val.float_value, toolHost);
            else if (id == "cylinderLengthDivisions") st.OnParamChange("lengthDivisions", static_cast<float>(val.int_value), toolHost);
            else if (id == "cylinderWidthDivisions") st.OnParamChange("widthDivisions", static_cast<float>(val.int_value), toolHost);
            else if (id == "cylinderFillTop") st.OnParamChange("fillTop", val.bool_value != CLAY_FALSE ? 1.0f : 0.0f, toolHost);
            else if (id == "cylinderFillBottom") st.OnParamChange("fillBottom", val.bool_value != CLAY_FALSE ? 1.0f : 0.0f, toolHost);
            break;
        case PrimitiveToolKind::Torus:
            if (id == "torusInnerRadius") st.OnParamChange("innerRadius", val.float_value, toolHost);
            else if (id == "torusOuterRadius") st.OnParamChange("outerRadius", val.float_value, toolHost);
            else if (id == "torusTubeSegments") st.OnParamChange("tubeSegments", static_cast<float>(val.int_value), toolHost);
            else if (id == "torusRadialSegments") st.OnParamChange("radialSegments", static_cast<float>(val.int_value), toolHost);
            break;
        case PrimitiveToolKind::Mechanical: {
            if (id == "mechanicalType" || id == "headType" || id == "nutType" || id == "endStyle") {
                const std::vector<std::string> choices =
                    id == "mechanicalType" ? std::vector<std::string>{"Gear", "Spring", "Bolt", "Nut", "Rope"}
                    : id == "headType" ? std::vector<std::string>{"Hex", "Socket Cap", "Button", "Countersunk"}
                    : id == "nutType" ? std::vector<std::string>{"Regular", "Thin", "Flange"}
                    : std::vector<std::string>{"Open", "Closed", "Ground"};
                const int idx = ResolveEnumIndex(val, choices);
                st.OnParamChange(id.c_str(), static_cast<float>(idx), toolHost);
                if (id == "headType") {
                    const float mm = st.UnitsFromMeters(0.001);
                    static constexpr float kDiams[4] = {13.0f, 13.0f, 14.0f, 16.0f};
                    static constexpr float kHeights[4] = {5.3f, 8.0f, 4.4f, 4.4f};
                    const int h = std::clamp(idx, 0, 3);
                    st.OnParamChange("headDiameter", kDiams[h] * mm, toolHost);
                    st.OnParamChange("headHeight", kHeights[h] * mm, toolHost);
                } else if (id == "nutType") {
                    const float mm = st.UnitsFromMeters(0.001);
                    static constexpr float kHeights[3] = {6.5f, 4.0f, 8.0f};
                    st.OnParamChange("height", kHeights[std::clamp(idx, 0, 2)] * mm, toolHost);
                }
            } else if (id == "length" && ClampedIntParam(st.params, "mechanicalType", 0, 0, 4) == 2) {
                st.params["threadLength"] = std::min(ParamVal(st.params, "threadLength", val.float_value), val.float_value);
                st.OnParamChange(id.c_str(), val.float_value, toolHost);
            } else if (id == "threadLength") {
                st.OnParamChange(id.c_str(), std::min(val.float_value, ParamVal(st.params, "length", val.float_value)), toolHost);
            } else if (id == "teeth" || id == "strands" || id == "radialDivisions") {
                st.OnParamChange(id.c_str(), static_cast<float>(val.int_value), toolHost);
            } else if (id == "leftHanded") {
                st.OnParamChange(id.c_str(), val.bool_value != CLAY_FALSE ? 1.0f : 0.0f, toolHost);
            } else {
                st.OnParamChange(id.c_str(), val.float_value, toolHost);
            }
            break;
        }
        case PrimitiveToolKind::Sample: {
            if (id == "sampleType") {
                const int idx = ResolveEnumIndex(val, {"Clay", "Copper", "Spike", "Sting"});
                st.params["sampleType"] = static_cast<float>(idx);
                if (!GetSampleAssets()[static_cast<size_t>(idx)].hasSkeleton)
                    st.params["rigged"] = 0.0f;
                st.SyncHotState();
                st.RefreshSamplePreview(toolHost);
            } else if (id == "sampleRigged") {
                const int idx = ClampedIntParam(st.params, "sampleType", 0, 0, 3);
                st.params["rigged"] = (val.bool_value != CLAY_FALSE && GetSampleAssets()[static_cast<size_t>(idx)].hasSkeleton) ? 1.0f : 0.0f;
                st.SyncHotState();
                st.RefreshSamplePreview(toolHost);
            }
            break;
        }
    }
}

bool RegisterOnePrimitiveTool(const clay::ext::HostContext& host,
                              clay::ext::ToolsRegistry& toolsRegistry,
                              const std::shared_ptr<PrimitiveToolsHotState>& hotState,
                              PrimitiveToolKind kind,
                              const char* toolId,
                              const char* displayName,
                              int32_t order,
                              std::string& outError) {
    clay::ext::ViewportToolSpec<PrimitiveToolState> spec;
    spec.toolId = toolId;
    spec.displayName = displayName;
    spec.category = "Primitives";
    spec.domainId = "scene3d";
    spec.order = order;
    spec.flags = CLAY_TOOL_FLAG_STANDARD_APPLY_CANCEL_FOOTER;
    spec.contextualHelpBody =
        "Adjust the primitive parameters in the tool options. Click the viewport to finish, or press Escape to cancel the new primitive.";

    spec.onActivate = [host, hotState, kind, idStr = std::string(toolId)](
        PrimitiveToolState& st, const clay::ext::ToolHost& toolHost) {
        st.host = host;
        st.hotState = hotState;
        st.kind = kind;
        st.toolId = idStr;
        st.stageSpace = QueryStageSpace(host);
        st.hasPendingPreview = false;
        st.pendingBeforeMesh = {};
        st.currentItemId.clear();

        if (kind == PrimitiveToolKind::Mechanical) {
            st.SampleSelectedCurveIfAny(toolHost);
        } else {
            st.pathPoints.clear();
            st.pathOrigin.clear();
        }

        st.params = st.DefaultParams();
        if (hotState && hotState->pendingRestore.erase(idStr) > 0u) {
            if (const auto it = hotState->toolParams.find(idStr); it != hotState->toolParams.end()) {
                for (const auto& [k, v] : it->second)
                    st.params[k] = v;
            }
        }
        st.SyncHotState();

        if (kind != PrimitiveToolKind::Sample) {
            clay::ext::Selection selection(host);
            if (selection && selection.Mode(nullptr) != CLAY_SELECT_OBJECT)
                (void)selection.SetMode(CLAY_SELECT_OBJECT, nullptr, nullptr);
            st.CreateInitialPrimitive(toolHost);
        } else {
            st.RefreshSamplePreview(toolHost);
        }
    };

    spec.onDeactivate = [](PrimitiveToolState& st, const clay::ext::ToolHost& toolHost) {
        if (st.kind != PrimitiveToolKind::Sample)
            st.CommitPendingPreview(toolHost);
        st.currentItemId.clear();
        st.hasPendingPreview = false;
        st.pendingBeforeMesh = {};
    };

    spec.applyToolSession = [](PrimitiveToolState& st, const clay::ext::ToolHost& toolHost) {
        if (st.kind != PrimitiveToolKind::Sample)
            st.CommitPendingPreview(toolHost);
        st.currentItemId.clear();
        st.hasPendingPreview = false;
        st.pendingBeforeMesh = {};
    };

    spec.cancelToolSession = [](PrimitiveToolState& st, const clay::ext::ToolHost&) {
        st.hasPendingPreview = false;
        st.pendingBeforeMesh = {};
        st.currentItemId.clear();
    };

    spec.onPointerDown = [](PrimitiveToolState&, const ClayToolPointerEvent&, const clay::ext::ToolHost&) {
        return false;
    };

    spec.onPointerUp = [](PrimitiveToolState&, const ClayToolPointerEvent& ev, const clay::ext::ToolHost& toolHost) {
        if (ev.button != static_cast<uint32_t>(CLAY_MOUSE_LEFT)) return false;
        if ((ev.modifiers & static_cast<uint32_t>(CLAY_MOD_ALT)) != 0u) return false; // Alt navigation
        (void)toolHost.ActivateTool("select");
        return true;
    };

    spec.onKeyDown = [](PrimitiveToolState& st,
                        ClayKeyCode key,
                        uint32_t /*modifiers*/,
                        const ClayViewportCamera&,
                        const clay::ext::ToolHost& toolHost) {
        if (key != CLAY_KEY_ESCAPE) return false;
        if (st.kind != PrimitiveToolKind::Sample && st.currentItemId.empty())
            return false;
        if (toolHost.InvokeStandardToolAction("cancel"))
            return true;
        st.hasPendingPreview = false;
        st.pendingBeforeMesh = {};
        if (!st.currentItemId.empty()) {
            clay::ext::Scene scene(st.host);
            if (scene)
                (void)scene.DeletePrims(nullptr, {st.currentItemId}, true);
            st.currentItemId.clear();
        }
        (void)toolHost.ActivateTool("select");
        return true;
    };

    spec.collectOptions = [host, hotState, kind, idStr = std::string(toolId)](
        const PrimitiveToolState& st, std::vector<clay::ext::ToolOptionValue>& out) {
        if (st.toolId.empty()) {
            PrimitiveToolState init;
            init.host = host;
            init.kind = kind;
            init.toolId = idStr;
            init.stageSpace = QueryStageSpace(host);
            init.params = init.DefaultParams();
            if (hotState) {
                if (const auto it = hotState->toolParams.find(idStr); it != hotState->toolParams.end()) {
                    for (const auto& [k, v] : it->second)
                        init.params[k] = v;
                }
            }
            CollectOptionsForState(init, out);
            return;
        }
        CollectOptionsForState(st, out);
    };

    spec.onOptionChanged = [](PrimitiveToolState& st,
                              const std::string& optionId,
                              const ClayToolOptionDesc& value,
                              const clay::ext::ToolHost& toolHost) {
        HandleOptionChanged(st, optionId, value, toolHost);
    };

    spec.onOptionChangeCommit = [](PrimitiveToolState& st,
                                   const std::string&,
                                   const clay::ext::ToolHost& toolHost) {
        if (st.kind != PrimitiveToolKind::Sample)
            st.CommitPendingPreview(toolHost);
    };

    spec.collectHotkeyHints = [idStr = std::string(toolId)](
        const PrimitiveToolState&, std::vector<clay::ext::HotkeyHintSpec>& hints) {
        clay::ext::HotkeyHintSpec finish;
        finish.id = idStr + ".finish";
        finish.label = "Finish Primitive";
        finish.category = "Mouse";
        finish.description = "Click the viewport to keep the primitive and return to selection.";
        finish.displayChord = "LMB";
        finish.order = 0;
        hints.push_back(std::move(finish));

        clay::ext::HotkeyHintSpec cancel;
        cancel.id = idStr + ".cancel";
        cancel.bindingId = "scene3d.tool.key.escape";
        cancel.label = "Cancel Primitive";
        cancel.category = "Tool";
        cancel.description = "Undo the new primitive and return to selection.";
        cancel.order = 1;
        hints.push_back(std::move(cancel));
    };

    return toolsRegistry.RegisterTool(host, std::move(spec), outError);
}

} // namespace

bool RegisterPrimitiveTools(const clay::ext::HostContext& host,
                            clay::ext::ToolsRegistry& toolsRegistry,
                            std::shared_ptr<PrimitiveToolsHotState> hotState,
                            std::string& outError) {
    struct ToolDef {
        PrimitiveToolKind kind;
        const char* id;
        const char* displayName;
    };
    constexpr std::array<ToolDef, 8> kTools{{
        {PrimitiveToolKind::Plane, "plane", "Plane"},
        {PrimitiveToolKind::Solids, "solids", "Solids"},
        {PrimitiveToolKind::Sphere, "sphere", "Sphere"},
        {PrimitiveToolKind::Cone, "cone", "Cone"},
        {PrimitiveToolKind::Cylinder, "cylinder", "Cylinder"},
        {PrimitiveToolKind::Torus, "torus", "Torus"},
        {PrimitiveToolKind::Mechanical, "mechanical", "Mechanical"},
        {PrimitiveToolKind::Sample, "sample", "Sample"},
    }};

    int32_t order = 400;
    for (const ToolDef& def : kTools) {
        if (!RegisterOnePrimitiveTool(host, toolsRegistry, hotState, def.kind, def.id, def.displayName, order++, outError))
            return false;
    }
    return true;
}

} // namespace clay::primitives
