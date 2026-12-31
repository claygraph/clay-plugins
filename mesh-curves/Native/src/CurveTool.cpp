#include "CurveTool.h"

#include "CurveMath.h"
#include "CurveOperations.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace clay::curves {
namespace {

using clay::ext::HostContext;
using clay::ext::HotkeyHintSpec;
using clay::ext::Json;
using clay::ext::OverlayDrawer;
using clay::ext::Scene;
using clay::ext::Selection;
using clay::ext::SelectionSnapshot;
using clay::ext::SnapHit;
using clay::ext::ToolCategorySpec;
using clay::ext::ToolHost;
using clay::ext::ToolOptionValue;
using clay::ext::ToolRaycastHit;
using clay::ext::ToolsRegistry;
using clay::ext::ViewportToolSpec;

constexpr float kPrimitiveDistanceDragSpeed = 1.0f;
constexpr float kPrimitiveAngleDragSpeed = 1.0f;
constexpr float kPrimitiveTurnsDragSpeed = 0.05f;
constexpr float kPrimitiveCountDragSpeed = 0.25f;
constexpr float kEndpointClickSlopPx = 4.0f;
constexpr float kCloseTargetRadiusPx = 14.0f;
constexpr float kCvPickRadiusPx = 12.0f;
constexpr float kCurveSnapRadiusPx = 24.0f;

enum class CurveToolMode {
    Primitive,
    Draw
};

enum class CurvePrimitiveType {
    Circle,
    Ellipse,
    Rectangle,
    RoundedRectangle,
    Capsule,
    Triangle,
    Polygon,
    Star,
    Arc,
    Spiral,
    Helix
};

enum class CurvePrimitivePlane {
    XY,
    XZ,
    YZ
};

enum class SnapHoldMode {
    None,
    Grid,
    Point,
    Curve
};

double MonotonicSeconds() noexcept {
    using Clock = std::chrono::steady_clock;
    static const auto kStart = Clock::now();
    return std::chrono::duration<double>(Clock::now() - kStart).count();
}

std::string LeafNameOf(std::string_view path) {
    const size_t slash = path.find_last_of('/');
    return slash == std::string_view::npos ? std::string(path) : std::string(path.substr(slash + 1u));
}

Json Vec3ToJson(Vec3 v) {
    Json arr = Json::Array();
    arr.Push(static_cast<double>(v.x));
    arr.Push(static_cast<double>(v.y));
    arr.Push(static_cast<double>(v.z));
    return arr;
}

Json PointsToJson(const std::vector<Vec3>& points) {
    Json arr = Json::Array();
    for (Vec3 p : points) arr.Push(Vec3ToJson(p));
    return arr;
}

const char* InterpolationToString(InterpolationType t) noexcept {
    if (t == InterpolationType::Linear) return "Linear";
    if (t == InterpolationType::NativeBezier) return "Bezier";
    return "CatmullRom";
}

const char* PrimitiveTypeLabel(CurvePrimitiveType type) noexcept {
    switch (type) {
        case CurvePrimitiveType::Circle: return "Circle";
        case CurvePrimitiveType::Ellipse: return "Ellipse";
        case CurvePrimitiveType::Rectangle: return "Rectangle";
        case CurvePrimitiveType::RoundedRectangle: return "Rounded Rectangle";
        case CurvePrimitiveType::Capsule: return "Capsule";
        case CurvePrimitiveType::Triangle: return "Triangle";
        case CurvePrimitiveType::Polygon: return "Polygon";
        case CurvePrimitiveType::Star: return "Star";
        case CurvePrimitiveType::Arc: return "Arc";
        case CurvePrimitiveType::Spiral: return "Spiral";
        case CurvePrimitiveType::Helix: return "Helix";
    }
    return "Circle";
}

CurvePrimitiveType PrimitiveTypeFromLabel(std::string_view label) noexcept {
    if (label == "Ellipse") return CurvePrimitiveType::Ellipse;
    if (label == "Rectangle") return CurvePrimitiveType::Rectangle;
    if (label == "Rounded Rectangle") return CurvePrimitiveType::RoundedRectangle;
    if (label == "Capsule") return CurvePrimitiveType::Capsule;
    if (label == "Triangle") return CurvePrimitiveType::Triangle;
    if (label == "Polygon") return CurvePrimitiveType::Polygon;
    if (label == "Star") return CurvePrimitiveType::Star;
    if (label == "Arc") return CurvePrimitiveType::Arc;
    if (label == "Spiral") return CurvePrimitiveType::Spiral;
    if (label == "Helix") return CurvePrimitiveType::Helix;
    return CurvePrimitiveType::Circle;
}

const char* PrimitivePlaneLabel(CurvePrimitivePlane plane) noexcept {
    switch (plane) {
        case CurvePrimitivePlane::XY: return "XY";
        case CurvePrimitivePlane::XZ: return "XZ";
        case CurvePrimitivePlane::YZ: return "YZ";
    }
    return "XZ";
}

CurvePrimitivePlane PrimitivePlaneFromLabel(std::string_view label) noexcept {
    if (label == "XY") return CurvePrimitivePlane::XY;
    if (label == "YZ") return CurvePrimitivePlane::YZ;
    return CurvePrimitivePlane::XZ;
}

std::vector<std::string> PrimitiveTypeOptions() {
    return {
        "Circle", "Ellipse", "Rectangle", "Rounded Rectangle", "Capsule",
        "Triangle", "Polygon", "Star", "Arc", "Spiral", "Helix"
    };
}

bool IsOpenCurveEndpoint(const CurveStateData& curve, int point) noexcept {
    return !curve.closed && curve.ControlPointCount() >= 2 &&
           (point == 0 || point == curve.ControlPointCount() - 1);
}

std::string CurveRevisionToken(const CurveStateData& curve) {
    std::vector<Vec3> worldPts;
    worldPts.reserve(curve.controlPoints.size());
    for (Vec3 p : curve.controlPoints)
        worldPts.push_back(curve.worldTransform.TransformPoint(p));
    return curve.ComputeStateRevision() + ":" +
           ComputeCurveRailValueHash(worldPts, curve.interpolation, curve.closed);
}

Vec3 CameraForwardFromCamera(const ClayViewportCamera& camera) noexcept {
    const Vec3 fwd(camera.camera_forward);
    return fwd.LengthSq() > 1e-12f ? fwd.Normalized() : Vec3{0.0f, 0.0f, -1.0f};
}

Vec3 CameraBackFromCamera(const ClayViewportCamera& camera) noexcept {
    return -CameraForwardFromCamera(camera);
}

bool IsPointInFrontOfCamera(const ClayViewportCamera& camera, Vec3 worldPos) noexcept {
    if (camera.is_orthographic != CLAY_FALSE) return true;
    const Vec3 camPos(camera.camera_position);
    const Vec3 fwd = CameraForwardFromCamera(camera);
    return (worldPos - camPos).Dot(fwd) > 1e-4f;
}

void CollectVisibleCurvePathsRecursive(const Scene& scene,
                                       const char* parentPath,
                                       std::vector<std::string>& outCurvePaths) {
    auto children = scene.ListChildren(nullptr, parentPath);
    if (!children)
        return;
    for (const std::string& child : *children) {
        if (!scene.IsVisibleInHierarchy(nullptr, child.c_str()) ||
            !scene.IsPrimVisibleInIsolation(nullptr, child.c_str())) {
            continue;
        }
        if (auto handle = scene.FindPrim(nullptr, child.c_str())) {
            if (auto typeId = scene.GetPrimTypeId(nullptr, *handle); typeId && *typeId == "curve") {
                outCurvePaths.push_back(child);
            }
        }
        CollectVisibleCurvePathsRecursive(scene, child.c_str(), outCurvePaths);
    }
}

// ToolOption helpers
ToolOptionValue MakeLabel(std::string id, std::string label) {
    ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_LABEL;
    o.enabled = true;
    return o;
}

ToolOptionValue MakeToggle(std::string id, std::string label, bool val, const char* tooltip) {
    ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_TOGGLE;
    o.boolValue = val;
    o.tooltip = tooltip ? tooltip : "";
    o.enabled = true;
    return o;
}

ToolOptionValue MakeEnum(std::string id, std::string label, std::string val,
                         std::vector<std::string> choices, const char* tooltip,
                         uint32_t flags = 0u) {
    ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_ENUM;
    o.stringValue = std::move(val);
    o.enumOptions = std::move(choices);
    o.tooltip = tooltip ? tooltip : "";
    o.optionFlags = flags;
    o.enabled = true;
    return o;
}

ToolOptionValue MakeButton(std::string id, std::string label, bool enabled,
                           const char* tooltip, std::string buttonText = {}) {
    ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_BUTTON;
    o.stringValue = std::move(buttonText);
    o.enabled = enabled;
    o.tooltip = tooltip ? tooltip : "";
    return o;
}

ToolOptionValue MakeFloatDragMin(std::string id, std::string label, float value,
                                 float minVal, float defaultVal, float speed, const char* tooltip) {
    ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_FLOAT;
    o.floatValue = value;
    o.minValue = minVal;
    o.maxValue = 1000000.0f;
    o.defaultValue = defaultVal;
    o.dragSpeed = speed;
    o.optionFlags = CLAY_TOOL_OPT_FLAG_HAS_DEFAULT | CLAY_TOOL_OPT_FLAG_NO_CLAMP_MAX;
    o.tooltip = tooltip ? tooltip : "";
    o.enabled = true;
    return o;
}

ToolOptionValue MakeFloatField(std::string id, std::string label, float value,
                               float defaultVal, float speed, const char* tooltip) {
    ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_FLOAT;
    o.floatValue = value;
    o.minValue = -1000000.0f;
    o.maxValue = 1000000.0f;
    o.defaultValue = defaultVal;
    o.dragSpeed = speed;
    o.optionFlags = CLAY_TOOL_OPT_FLAG_HAS_DEFAULT |
                    CLAY_TOOL_OPT_FLAG_NO_CLAMP_MIN |
                    CLAY_TOOL_OPT_FLAG_NO_CLAMP_MAX;
    o.tooltip = tooltip ? tooltip : "";
    o.enabled = true;
    return o;
}

ToolOptionValue MakeFloatDrag(std::string id, std::string label, float value,
                              float minVal, float maxVal, float defaultVal, float speed,
                              const char* tooltip) {
    ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_FLOAT;
    o.floatValue = value;
    o.minValue = minVal;
    o.maxValue = maxVal;
    o.defaultValue = defaultVal;
    o.dragSpeed = speed;
    o.optionFlags = CLAY_TOOL_OPT_FLAG_HAS_DEFAULT;
    o.tooltip = tooltip ? tooltip : "";
    o.enabled = true;
    return o;
}

ToolOptionValue MakeIntDrag(std::string id, std::string label, int value,
                            int minVal, int maxVal, int defaultVal, float speed,
                            const char* tooltip) {
    ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_INT;
    o.intValue = value;
    o.minValue = static_cast<float>(minVal);
    o.maxValue = static_cast<float>(maxVal);
    o.defaultValue = static_cast<float>(defaultVal);
    o.dragSpeed = speed;
    o.optionFlags = CLAY_TOOL_OPT_FLAG_HAS_DEFAULT;
    o.tooltip = tooltip ? tooltip : "";
    o.enabled = true;
    return o;
}

struct PrimitiveFrame {
    Vec3 center{0.0f, 0.0f, 0.0f};
    Vec3 u{1.0f, 0.0f, 0.0f};
    Vec3 v{0.0f, 0.0f, 1.0f};
    Vec3 normal{0.0f, 1.0f, 0.0f};
};

struct ExtensionState {
    std::string curveId;
    std::string revision;
    Mat4 worldToLocal = Mat4::Identity();
    InterpolationType interpolation = InterpolationType::CatmullRom;
    bool prepend = false;
    size_t originalCvCount = 0u;
};

struct CurveToolState {
    HostContext host{};

    bool editing = false;
    std::string hoverCurveId;
    int hoverPoint = -1;
    float hoverParameter = -1.0f;

    // Edit drag state
    std::string dragCurveId;
    int dragPoint = -1;
    bool dragPullHandles = false;
    int dragHandleAnchor = -1;
    int dragOppositeHandle = -1;
    int dragCloseTarget = -1;
    std::optional<Vec2> endpointPress;
    Vec3 dragClosePosition{};
    Vec3 dragStart{};
    Vec3 dragOffset{};
    std::string dragStateRevision;
    bool dragPreviewActive = false;
    std::vector<Vec3> dragPoints;
    std::vector<Vec3> dragCurrentPoints;
    std::vector<int> dragIndices;

    // Edit-mode marquee box selection state
    bool marqueeActive = false;
    bool marqueeDidDrag = false;
    Vec2 marqueeStart{};
    Vec2 marqueeCurrent{};
    ClayViewportCamera marqueeCamera{};

    // Snap hold state (X=grid, V=point, C=curve)
    SnapHoldMode snapMode = SnapHoldMode::None;

    // Extension / Draw state
    std::optional<ExtensionState> extension;
    std::vector<Vec3> pendingPoints;
    std::vector<Vec3> pendingIncoming;
    std::vector<Vec3> pendingOutgoing;

    Vec3 previewPos{0.0f, 0.0f, 0.0f};
    bool hasPreview = false;
    bool hoveringStartPoint = false;
    bool isDragging = false;

    // Create/Draw options
    CurveToolMode mode = CurveToolMode::Draw;
    InterpolationType interpolationType = InterpolationType::CatmullRom;
    bool closed = false;
    bool snapToSurface = true;

    // Primitive options
    CurvePrimitiveType primitiveType = CurvePrimitiveType::Circle;
    CurvePrimitivePlane primitivePlane = CurvePrimitivePlane::XZ;
    float primitiveRadius = 100.0f;
    float primitiveInnerRadius = 50.0f;
    float primitiveWidth = 200.0f;
    float primitiveHeight = 150.0f;
    float primitiveCornerRadius = 50.0f;
    float primitiveStartAngleDegrees = 0.0f;
    float primitiveSweepAngleDegrees = 180.0f;
    float primitiveTurns = 3.0f;
    int primitiveDivisions = 32;
    int primitiveCornerDivisions = 6;
    int primitiveSides = 6;
    int primitiveStarPoints = 5;

    CurveToolState() {
        const CurvesHotState hot = GetCurvesHotState();
        editing = hot.editing;
        mode = (hot.createMode == 0) ? CurveToolMode::Primitive : CurveToolMode::Draw;
        interpolationType = hot.drawInterpolation == 0
            ? InterpolationType::Linear
            : (hot.drawInterpolation == 2 ? InterpolationType::NativeBezier : InterpolationType::CatmullRom);
        closed = hot.drawClosed;
        snapToSurface = hot.snapToSurface;
        primitiveType = static_cast<CurvePrimitiveType>(std::clamp(hot.primitiveType, 0, 10));
        primitivePlane = static_cast<CurvePrimitivePlane>(std::clamp(hot.primitivePlane, 0, 2));
        primitiveRadius = hot.primitiveRadius;
        primitiveInnerRadius = hot.primitiveInnerRadius;
        primitiveWidth = hot.primitiveWidth;
        primitiveHeight = hot.primitiveHeight;
        primitiveCornerRadius = hot.primitiveCornerRadius;
        primitiveStartAngleDegrees = hot.primitiveStartAngleDeg;
        primitiveSweepAngleDegrees = hot.primitiveSweepAngleDeg;
        primitiveTurns = hot.primitiveTurns;
        primitiveDivisions = hot.primitiveDivisions;
        primitiveCornerDivisions = hot.primitiveCornerDivisions;
        primitiveSides = hot.primitiveSides;
        primitiveStarPoints = hot.primitiveStarPoints;
    }

    void SyncHotState() const noexcept {
        CurvesHotState hot = GetCurvesHotState();
        hot.editing = editing;
        hot.createMode = (mode == CurveToolMode::Primitive) ? 0 : 1;
        hot.drawInterpolation = interpolationType == InterpolationType::Linear
            ? 0 : (interpolationType == InterpolationType::NativeBezier ? 2 : 1);
        hot.drawClosed = closed;
        hot.snapToSurface = snapToSurface;
        hot.primitiveType = static_cast<int32_t>(primitiveType);
        hot.primitivePlane = static_cast<int32_t>(primitivePlane);
        hot.primitiveRadius = primitiveRadius;
        hot.primitiveInnerRadius = primitiveInnerRadius;
        hot.primitiveWidth = primitiveWidth;
        hot.primitiveHeight = primitiveHeight;
        hot.primitiveCornerRadius = primitiveCornerRadius;
        hot.primitiveStartAngleDeg = primitiveStartAngleDegrees;
        hot.primitiveSweepAngleDeg = primitiveSweepAngleDegrees;
        hot.primitiveTurns = primitiveTurns;
        hot.primitiveDivisions = primitiveDivisions;
        hot.primitiveCornerDivisions = primitiveCornerDivisions;
        hot.primitiveSides = primitiveSides;
        hot.primitiveStarPoints = primitiveStarPoints;
        SetCurvesHotState(hot);
    }

    InterpolationType DrawInterpolation() const noexcept {
        return extension ? extension->interpolation : interpolationType;
    }

    bool ReadEditCurve(CurveStateData& outCurve) const {
        if (!host.Valid()) return false;
        Selection sel(host);
        if (!sel) return false;
        const std::string active = sel.ActiveObject(nullptr);
        if (active.empty()) return false;
        const std::vector<std::string> objs = sel.SelectedObjects(nullptr);
        if (std::find(objs.begin(), objs.end(), active) == objs.end())
            return false;
        if (!ReadCurveFromScene(host, nullptr, active, outCurve))
            return false;
        return outCurve.HasEditableControlPoints() && outCurve.curveVertexCounts.size() <= 1u;
    }

    bool SelectEditPoint(const std::string& id, int point) const {
        Selection sel(host);
        if (!sel) return false;
        std::vector<uint32_t> verts;
        if (point >= 0) verts.push_back(static_cast<uint32_t>(point));

        const bool sameMode = sel.Mode(nullptr) == CLAY_SELECT_VERTEX;
        const std::string curActive = sel.ActiveObject(nullptr);
        const std::vector<std::string> curObjs = sel.SelectedObjects(nullptr);
        const std::vector<uint32_t> curVerts = sel.SelectedComponents(CLAY_SELECT_VERTEX, id.c_str(), nullptr);
        if (sameMode && curActive == id && curObjs.size() == 1u && curObjs[0] == id && curVerts == verts)
            return true;

        SelectionSnapshot beforeSnap = sel.CaptureSnapshot(nullptr);
        const std::array<const char*, 1> paths{id.c_str()};
        if (!sel.SetSelectedObjects(paths, CLAY_SEL_OP_REPLACE, id.c_str(), nullptr) ||
            !sel.SetMode(CLAY_SELECT_VERTEX, id.c_str(), nullptr) ||
            !sel.SetSelectedComponents(CLAY_SELECT_VERTEX, verts, CLAY_SEL_OP_REPLACE, id.c_str(), nullptr)) {
            if (beforeSnap.Valid())
                sel.RestoreSnapshot(beforeSnap, nullptr);
            return false;
        }
        if (beforeSnap.Valid()) {
            const bool ok = sel.CommitSelectionChange(beforeSnap, "Select Curve CV", nullptr);
            beforeSnap.Release();
            return ok;
        }
        return true;
    }

    bool UpdateEditVertexSelection(const std::string& curveId,
                                   uint32_t pickedVertex,
                                   bool shift,
                                   bool ctrl) const {
        Selection sel(host);
        if (!sel) return false;
        SelectionSnapshot beforeSnap = sel.CaptureSnapshot(nullptr);
        const std::vector<std::string> curObjs = sel.SelectedObjects(nullptr);
        auto rollback = [&]() {
            if (beforeSnap.Valid())
                sel.RestoreSnapshot(beforeSnap, nullptr);
            return false;
        };
        if (curObjs.empty() || std::find(curObjs.begin(), curObjs.end(), curveId) == curObjs.end()) {
            const std::array<const char*, 1> paths{curveId.c_str()};
            if (!sel.SetSelectedObjects(paths, CLAY_SEL_OP_REPLACE, curveId.c_str(), nullptr))
                return rollback();
        } else if (sel.ActiveObject(nullptr) != curveId) {
            if (!sel.SetActiveObject(curveId.c_str(), nullptr))
                return rollback();
        }
        if (sel.Mode(nullptr) != CLAY_SELECT_VERTEX) {
            if (!sel.SetMode(CLAY_SELECT_VERTEX, curveId.c_str(), nullptr))
                return rollback();
        }
        const std::array<uint32_t, 1> single{pickedVertex};
        const ClaySelectionOp op = (shift && ctrl)
            ? CLAY_SEL_OP_TOGGLE
            : (ctrl ? CLAY_SEL_OP_REMOVE : CLAY_SEL_OP_ADD);
        if (!sel.SetSelectedComponents(CLAY_SELECT_VERTEX, single, op, curveId.c_str(), nullptr))
            return rollback();
        if (beforeSnap.Valid()) {
            const bool committed = sel.CommitSelectionChange(beforeSnap, "Select Curve CV", nullptr);
            beforeSnap.Release();
            if (!committed) return false;
        }
        const std::vector<uint32_t> after = sel.SelectedComponents(CLAY_SELECT_VERTEX, curveId.c_str(), nullptr);
        return std::find(after.begin(), after.end(), pickedVertex) != after.end();
    }

    bool PickSurfaceMesh(const ToolHost& toolHost,
                         const Ray& ray,
                         Vec3& outWorldPos) const {
        ToolRaycastHit hit;
        if (!toolHost.RaycastScene(ray, hit) || !hit.hit || hit.primPath.empty())
            return false;
        Scene scene(host);
        if (!scene) return false;
        auto handle = scene.FindPrim(nullptr, hit.primPath.c_str());
        if (!handle) return false;
        auto typeId = scene.GetPrimTypeId(nullptr, *handle);
        if (!typeId || *typeId != "mesh") return false;
        if (!scene.IsVisibleInHierarchy(nullptr, hit.primPath.c_str()) ||
            !scene.IsPrimVisibleInIsolation(nullptr, hit.primPath.c_str())) {
            return false;
        }
        outWorldPos = hit.point;
        return true;
    }

    Ray RayFromEvent(const ClayToolPointerEvent& ev, const ToolHost& toolHost) const noexcept {
        if (ev.has_ray != CLAY_FALSE)
            return {Vec3(ev.ray.origin), Vec3(ev.ray.direction)};
        Ray ray;
        if (toolHost.ScreenToRay(ev.camera, ev.screen_pos.x, ev.screen_pos.y, ray))
            return ray;
        return {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, -1.0f}};
    }

    Vec3 ProjectCursorUnsnapped(const ClayToolPointerEvent& ev, const ToolHost& toolHost) const {
        const Ray ray = RayFromEvent(ev, toolHost);
        if (snapToSurface) {
            Vec3 hitPos{};
            if (PickSurfaceMesh(toolHost, ray, hitPos))
                return hitPos;
        }

        if (extension && !pendingPoints.empty()) {
            const Vec3 origin = pendingPoints.front();
            const Vec3 normal = CameraForwardFromCamera(ev.camera);
            const float denom = ray.direction.Dot(normal);
            return std::fabs(denom) > 1e-6f
                ? ray.origin + ray.direction * ((origin - ray.origin).Dot(normal) / denom)
                : origin;
        }

        if (ev.camera.is_orthographic != CLAY_FALSE) {
            const Vec3 planeNormal = CameraBackFromCamera(ev.camera);
            const float denom = ray.direction.Dot(planeNormal);
            if (std::fabs(denom) > 1e-6f) {
                const float t = -ray.origin.Dot(planeNormal) / denom;
                return ray.origin + ray.direction * t;
            }
        }

        Vec3 up{0.0f, 1.0f, 0.0f};
        Scene scene(host);
        if (scene) {
            if (auto settings = scene.GetStageSettings(nullptr); settings && settings->upAxis == CLAY_UP_AXIS_Z)
                up = {0.0f, 0.0f, 1.0f};
        }
        const float denom = ray.direction.Dot(up);
        if (std::fabs(denom) > 1e-6f) {
            const float t = -ray.origin.Dot(up) / denom;
            if (t > 0.0f)
                return ray.origin + ray.direction * t;
        }
        return ray.origin + ray.direction * 5.0f;
    }

    Vec3 ApplySnap(const ClayToolPointerEvent& ev,
                   const ToolHost& toolHost,
                   Vec3 unsnapped) const {
        if (snapMode == SnapHoldMode::None)
            return unsnapped;
        uint32_t flag = CLAY_SNAP_FLAG_NONE;
        if (snapMode == SnapHoldMode::Grid) flag = CLAY_SNAP_FLAG_GRID;
        else if (snapMode == SnapHoldMode::Point) flag = CLAY_SNAP_FLAG_POINT;
        else if (snapMode == SnapHoldMode::Curve) flag = CLAY_SNAP_FLAG_CURVE;

        SnapHit snapHit;
        if (toolHost.SnapPoint(ev.camera, ev.screen_pos.x, ev.screen_pos.y, flag, snapHit) && snapHit.hit)
            return snapHit.worldPoint;
        return unsnapped;
    }

    Vec3 ProjectCursor(const ClayToolPointerEvent& ev, const ToolHost& toolHost) const {
        return ApplySnap(ev, toolHost, ProjectCursorUnsnapped(ev, toolHost));
    }

    bool IsPointerOverStartPoint(const ClayToolPointerEvent& ev, const ToolHost& toolHost) const {
        if (extension || pendingPoints.size() < 2u)
            return false;
        Vec2 startScreen{};
        if (!toolHost.ProjectWorldToScreen(ev.camera, pendingPoints.front(), startScreen))
            return false;
        if (!std::isfinite(startScreen.x) || !std::isfinite(startScreen.y))
            return false;
        const float dx = ev.screen_pos.x - startScreen.x;
        const float dy = ev.screen_pos.y - startScreen.y;
        return dx * dx + dy * dy <= kCloseTargetRadiusPx * kCloseTargetRadiusPx;
    }

    std::vector<Vec3> PendingBezierPoints(bool isClosed) const {
        std::vector<Vec3> points;
        if (pendingPoints.empty()) return points;
        const size_t segments = pendingPoints.size() - (isClosed ? 0u : 1u);
        points.reserve(segments * 3u + 1u);
        for (size_t i = 0; i < segments; ++i) {
            points.push_back(pendingPoints[i]);
            points.push_back(pendingOutgoing[i]);
            points.push_back(pendingIncoming[(i + 1u) % pendingPoints.size()]);
        }
        if (!isClosed) points.push_back(pendingPoints.back());
        return points;
    }

    void UpdateEditHover(const ClayToolPointerEvent& ev, const ToolHost& toolHost) {
        hoverCurveId.clear();
        hoverPoint = -1;
        hoverParameter = -1.0f;

        Scene scene(host);
        Selection sel(host);
        if (!scene || !sel) return;

        const std::string activeObj = sel.ActiveObject(nullptr);
        const Vec2 cursorPx(ev.screen_pos);

        // 1. Check active curve's CVs first (12px radius, anchor wins over collapsed handle)
        CurveStateData activeCurve;
        if (!activeObj.empty() && ReadEditCurve(activeCurve) && activeCurve.id == activeObj) {
            int bestIdx = -1;
            float bestDistSq = kCvPickRadiusPx * kCvPickRadiusPx;
            int bestPriority = -1;
            const int n = activeCurve.ControlPointCount();
            for (int i = 0; i < n; ++i) {
                const Vec3 wp = activeCurve.worldTransform.TransformPoint(activeCurve.controlPoints[static_cast<size_t>(i)]);
                if (!IsPointInFrontOfCamera(ev.camera, wp)) continue;
                Vec2 sp{};
                if (!toolHost.ProjectWorldToScreen(ev.camera, wp, sp)) continue;
                const float dx = cursorPx.x - sp.x;
                const float dy = cursorPx.y - sp.y;
                const float dSq = dx * dx + dy * dy;
                if (dSq > kCvPickRadiusPx * kCvPickRadiusPx) continue;
                int priority = 20;
                if (activeCurve.interpolation == InterpolationType::NativeBezier && (i % 3) != 0) {
                    const int anchor = (i % 3 == 1) ? (i - 1) : ((i + 1) % n);
                    if (activeCurve.controlPoints[static_cast<size_t>(i)] ==
                        activeCurve.controlPoints[static_cast<size_t>(anchor)]) {
                        priority = 19;
                    }
                }
                if (bestIdx < 0 || priority > bestPriority ||
                    (priority == bestPriority && dSq < bestDistSq)) {
                    bestIdx = i;
                    bestDistSq = dSq;
                    bestPriority = priority;
                }
            }
            if (bestIdx >= 0) {
                hoverCurveId = activeCurve.id;
                hoverPoint = bestIdx;
                sel.SetHoverComponent(CLAY_SELECT_VERTEX, static_cast<uint32_t>(bestIdx), activeCurve.id.c_str(), nullptr);
                return;
            }
        }

        sel.ClearHover(nullptr);

        // 2. Find nearest visible single-spline editable curve wire within 24px
        std::vector<std::string> curvePaths;
        CollectVisibleCurvePathsRecursive(scene, nullptr, curvePaths);

        std::string bestCurveId;
        CurveStateData bestCurve;
        Vec3 bestWorldHit{};
        float bestWireDistSq = kCurveSnapRadiusPx * kCurveSnapRadiusPx;

        std::vector<Vec3> poly;
        std::vector<int32_t> polyCounts;
        for (const std::string& path : curvePaths) {
            CurveStateData c;
            if (!ReadCurveFromScene(host, nullptr, path, c) ||
                !c.HasEditableControlPoints() || c.curveVertexCounts.size() > 1u) {
                continue;
            }
            c.BuildLocalPolyline(poly, &polyCounts);
            if (poly.size() < 2u) continue;
            Vec3 prevW = c.worldTransform.TransformPoint(poly[0]);
            Vec2 prevS{};
            bool prevValid = IsPointInFrontOfCamera(ev.camera, prevW) &&
                             toolHost.ProjectWorldToScreen(ev.camera, prevW, prevS);
            for (size_t i = 1u; i < poly.size(); ++i) {
                const Vec3 curW = c.worldTransform.TransformPoint(poly[i]);
                Vec2 curS{};
                const bool curValid = IsPointInFrontOfCamera(ev.camera, curW) &&
                                      toolHost.ProjectWorldToScreen(ev.camera, curW, curS);
                if (prevValid && curValid) {
                    float u = 0.0f;
                    const float dSq = PointToSegmentDistanceSq(cursorPx, prevS, curS, &u);
                    if (dSq < bestWireDistSq) {
                        bestWireDistSq = dSq;
                        bestCurveId = path;
                        bestCurve = c;
                        bestWorldHit = clay::ext::Lerp(prevW, curW, u);
                    }
                }
                prevW = curW;
                prevS = curS;
                prevValid = curValid;
            }
        }

        if (bestCurveId.empty())
            return;

        hoverCurveId = bestCurveId;
        hoverParameter = bestCurve.NearestPolylineParameter(bestWorldHit);
        previewPos = bestCurve.EvaluatePosition(hoverParameter);
        const int stride = bestCurve.interpolation == InterpolationType::NativeBezier ? 3 : 1;
        const int segments = (bestCurve.ControlPointCount() - (bestCurve.closed ? 0 : 1)) / stride;
        const float scaled = hoverParameter * static_cast<float>(segments);
        const int knot = static_cast<int>(std::round(scaled));
        if (std::fabs(scaled - static_cast<float>(knot)) <= 1e-4f) {
            hoverPoint = (knot * stride) % bestCurve.ControlPointCount();
            hoverParameter = -1.0f;
            if (bestCurve.id == activeObj)
                sel.SetHoverComponent(CLAY_SELECT_VERTEX, static_cast<uint32_t>(hoverPoint), bestCurve.id.c_str(), nullptr);
            return;
        }
        if (snapToSurface && !activeObj.empty() && activeObj == hoverCurveId) {
            Vec3 hitPos{};
            if (PickSurfaceMesh(toolHost, RayFromEvent(ev, toolHost), hitPos))
                previewPos = hitPos;
        }
    }

    void UpdateEndpointCloseTarget(const ClayToolPointerEvent& ev,
                                   const ToolHost& toolHost,
                                   const CurveStateData& curve) {
        dragCloseTarget = -1;
        if (curve.closed || dragPoints.size() < 2u || dragPullHandles || dragHandleAnchor >= 0 ||
            (dragPoint != 0 && dragPoint != curve.ControlPointCount() - 1) ||
            !ValidateCurveTopology(dragPoints.size() - 1u, curve.interpolation, true)) {
            return;
        }
        const int target = (dragPoint == 0) ? (curve.ControlPointCount() - 1) : 0;
        const Vec3 targetWorld = curve.worldTransform.TransformPoint(dragPoints[static_cast<size_t>(target)]);
        if (!IsPointInFrontOfCamera(ev.camera, targetWorld))
            return;
        Vec2 sp{};
        if (!toolHost.ProjectWorldToScreen(ev.camera, targetWorld, sp))
            return;
        const float dx = ev.screen_pos.x - sp.x;
        const float dy = ev.screen_pos.y - sp.y;
        if (dx * dx + dy * dy <= kCvPickRadiusPx * kCvPickRadiusPx) {
            dragCloseTarget = target;
            dragClosePosition = targetWorld;
        }
    }

    void RestoreEditDrag() {
        if (host.Valid() && !dragCurveId.empty() && dragPreviewActive) {
            (void)ClearCurvePreviewInScene(host, nullptr, dragCurveId);
        }
        dragCurveId.clear();
        endpointPress.reset();
        dragPreviewActive = false;
        dragCurrentPoints.clear();
        dragPoints.clear();
        dragIndices.clear();
        dragStateRevision.clear();
        dragPoint = -1;
        dragPullHandles = false;
        dragHandleAnchor = -1;
        dragOppositeHandle = -1;
        dragCloseTarget = -1;
        isDragging = false;
    }

    void BeginExtension(const ToolHost& toolHost, const CurveStateData& curve, int endpoint) {
        if (!curve.HasInvertibleTransform()) {
            toolHost.SetStatus("This curve cannot be extended in world space.", CLAY_SEVERITY_WARNING);
            return;
        }
        const size_t count = curve.controlPoints.size();
        const size_t addCvs = curve.interpolation == InterpolationType::NativeBezier ? 3u : 1u;
        if (count + addCvs > kMaxCurveRailSamples) {
            toolHost.SetStatus("This curve has reached its control point limit.", CLAY_SEVERITY_WARNING);
            return;
        }
        const Vec3 anchor = curve.worldTransform.TransformPoint(curve.controlPoints[static_cast<size_t>(endpoint)]);
        extension = ExtensionState{
            curve.id,
            CurveRevisionToken(curve),
            curve.worldTransform.Inverse(),
            curve.interpolation,
            endpoint == 0,
            count,
        };
        pendingPoints = {anchor};
        pendingIncoming = {anchor};
        pendingOutgoing = {anchor};
        hasPreview = false;
        toolHost.SetStatus("Extend curve: click to add points, Enter to apply, Escape to cancel");
    }

    void CommitExtension(const ToolHost& toolHost) {
        if (!extension || pendingPoints.size() < 2u) return;
        CurveStateData curve;
        if (!ReadEditCurve(curve) || curve.id != extension->curveId) {
            Cancel(toolHost);
            toolHost.SetStatus("The curve changed. Click an endpoint to start again.", CLAY_SEVERITY_WARNING);
            return;
        }

        const InterpolationType interp = extension->interpolation;
        std::vector<Vec3> points = (interp == InterpolationType::NativeBezier)
            ? PendingBezierPoints(false)
            : pendingPoints;
        points.erase(points.begin());
        for (Vec3& p : points)
            p = extension->worldToLocal.TransformPoint(p);

        const std::vector<Vec3>& original = curve.controlPoints;
        if (extension->prepend) {
            std::reverse(points.begin(), points.end());
            points.insert(points.end(), original.begin(), original.end());
        } else {
            points.insert(points.begin(), original.begin(), original.end());
        }

        const Json args = Json::Object({
            {"id", Json(extension->curveId)},
            {"expectedRevision", Json(extension->revision)},
            {"localControlPoints", PointsToJson(points)},
            {"interpolation", Json(InterpolationToString(interp))},
            {"closed", Json(false)},
        });
        Cancel(toolHost);
        std::string err;
        if (toolHost.ExecuteCommandJson("curve.setState", args.Dump().c_str(), nullptr, &err))
            toolHost.SetStatus("Curve extended.");
        else
            toolHost.SetStatus(err.empty() ? "Failed to extend curve." : err.c_str(), CLAY_SEVERITY_WARNING);
    }

    bool CommitDraw(const ToolHost& toolHost, bool forceClosed = false) {
        if (pendingPoints.size() < 2u) {
            Cancel(toolHost);
            return false;
        }
        const bool isClosed = closed || forceClosed;
        const std::vector<Vec3> points = (interpolationType == InterpolationType::NativeBezier)
            ? PendingBezierPoints(isClosed)
            : pendingPoints;
        const Json args = Json::Object({
            {"name", Json("Curve")},
            {"points", PointsToJson(points)},
            {"interpolation", Json(InterpolationToString(interpolationType))},
            {"closed", Json(isClosed)},
        });
        std::string err;
        if (!toolHost.ExecuteCommandJson("curve.create", args.Dump().c_str(), nullptr, &err)) {
            toolHost.SetStatus(err.empty() ? "Failed to create curve." : err.c_str(), CLAY_SEVERITY_WARNING);
            return false;
        }
        pendingPoints.clear();
        pendingIncoming.clear();
        pendingOutgoing.clear();
        hasPreview = false;
        hoveringStartPoint = false;
        isDragging = false;
        toolHost.SetStatus("Curve committed.");
        return true;
    }

    PrimitiveFrame BuildPrimitiveFrame() const noexcept {
        PrimitiveFrame frame;
        frame.center = previewPos;
        if (primitivePlane == CurvePrimitivePlane::XY) {
            frame.u = {1, 0, 0}; frame.v = {0, 1, 0}; frame.normal = {0, 0, 1};
        } else if (primitivePlane == CurvePrimitivePlane::YZ) {
            frame.u = {0, 1, 0}; frame.v = {0, 0, 1}; frame.normal = {1, 0, 0};
        } else {
            frame.u = {1, 0, 0}; frame.v = {0, 0, 1}; frame.normal = {0, 1, 0};
        }
        return frame;
    }

    bool PrimitiveIsClosed() const noexcept {
        if (primitiveType == CurvePrimitiveType::Arc)
            return std::fabs(primitiveSweepAngleDegrees) >= 359.999f;
        return primitiveType != CurvePrimitiveType::Spiral &&
               primitiveType != CurvePrimitiveType::Helix;
    }

    std::vector<Vec3> BuildPrimitivePoints() const {
        const PrimitiveFrame frame = BuildPrimitiveFrame();
        std::vector<Vec3> points;
        const auto add = [&](float x, float y, float normalOffset = 0.0f) {
            points.push_back(frame.center + frame.u * x + frame.v * y + frame.normal * normalOffset);
        };
        const auto addEllipse = [&](float radiusU, float radiusV, int divisions) {
            const int count = std::clamp(divisions, 3, 4096);
            points.reserve(static_cast<size_t>(count));
            for (int i = 0; i < count; ++i) {
                const float angle = kTwoPi * static_cast<float>(i) / static_cast<float>(count);
                add(std::cos(angle) * radiusU, std::sin(angle) * radiusV);
            }
        };

        const float radius = std::max(primitiveRadius, 0.0001f);
        const float width = std::max(primitiveWidth, 0.0001f);
        const float height = std::max(primitiveHeight, 0.0001f);

        switch (primitiveType) {
            case CurvePrimitiveType::Circle:
                addEllipse(radius, radius, primitiveDivisions);
                break;
            case CurvePrimitiveType::Ellipse:
                addEllipse(width * 0.5f, height * 0.5f, primitiveDivisions);
                break;
            case CurvePrimitiveType::Rectangle: {
                const float hw = width * 0.5f, hh = height * 0.5f;
                add(-hw, -hh); add(hw, -hh); add(hw, hh); add(-hw, hh);
                break;
            }
            case CurvePrimitiveType::RoundedRectangle: {
                const float hw = width * 0.5f, hh = height * 0.5f;
                const float cr = std::clamp(primitiveCornerRadius, 0.0f, std::min(hw, hh));
                if (cr <= 1e-6f) {
                    add(-hw, -hh); add(hw, -hh); add(hw, hh); add(-hw, hh);
                    break;
                }
                const int cd = std::clamp(primitiveCornerDivisions, 1, 1024);
                const std::array<Vec2, 4> centers = {
                    Vec2{hw - cr, -hh + cr},
                    Vec2{hw - cr, hh - cr},
                    Vec2{-hw + cr, hh - cr},
                    Vec2{-hw + cr, -hh + cr},
                };
                for (int corner = 0; corner < 4; ++corner) {
                    const float start = -kHalfPi + static_cast<float>(corner) * kHalfPi;
                    for (int i = 0; i <= cd; ++i) {
                        const float angle = start + kHalfPi * static_cast<float>(i) / static_cast<float>(cd);
                        add(centers[static_cast<size_t>(corner)].x + std::cos(angle) * cr,
                            centers[static_cast<size_t>(corner)].y + std::sin(angle) * cr);
                    }
                }
                break;
            }
            case CurvePrimitiveType::Capsule: {
                const int ed = std::clamp(primitiveCornerDivisions, 2, 1024);
                if (width >= height) {
                    const float er = height * 0.5f;
                    const float offset = width * 0.5f - er;
                    for (int end = 0; end < 2; ++end) {
                        const float cx = (end == 0) ? offset : -offset;
                        const float start = (end == 0) ? -kHalfPi : kHalfPi;
                        for (int i = 0; i <= ed; ++i) {
                            const float angle = start + kPi * static_cast<float>(i) / static_cast<float>(ed);
                            add(cx + std::cos(angle) * er, std::sin(angle) * er);
                        }
                    }
                } else {
                    const float er = width * 0.5f;
                    const float offset = height * 0.5f - er;
                    for (int end = 0; end < 2; ++end) {
                        const float cy = (end == 0) ? offset : -offset;
                        const float start = (end == 0) ? 0.0f : kPi;
                        for (int i = 0; i <= ed; ++i) {
                            const float angle = start + kPi * static_cast<float>(i) / static_cast<float>(ed);
                            add(std::cos(angle) * er, cy + std::sin(angle) * er);
                        }
                    }
                }
                break;
            }
            case CurvePrimitiveType::Triangle:
                add(0.0f, height * 0.5f);
                add(-width * 0.5f, -height * 0.5f);
                add(width * 0.5f, -height * 0.5f);
                break;
            case CurvePrimitiveType::Polygon: {
                const int sides = std::clamp(primitiveSides, 3, 1024);
                points.reserve(static_cast<size_t>(sides));
                for (int i = 0; i < sides; ++i) {
                    const float angle = kHalfPi + kTwoPi * static_cast<float>(i) / static_cast<float>(sides);
                    add(std::cos(angle) * radius, std::sin(angle) * radius);
                }
                break;
            }
            case CurvePrimitiveType::Star: {
                const int sp = std::clamp(primitiveStarPoints, 3, 512);
                const float ir = std::clamp(primitiveInnerRadius, 0.0001f, radius);
                const int count = sp * 2;
                points.reserve(static_cast<size_t>(count));
                for (int i = 0; i < count; ++i) {
                    const float r = (i % 2 == 0) ? radius : ir;
                    const float angle = kHalfPi + kTwoPi * static_cast<float>(i) / static_cast<float>(count);
                    add(std::cos(angle) * r, std::sin(angle) * r);
                }
                break;
            }
            case CurvePrimitiveType::Arc: {
                const bool isClosed = PrimitiveIsClosed();
                const int div = std::clamp(primitiveDivisions, isClosed ? 3 : 1, 4096);
                const int count = isClosed ? div : div + 1;
                points.reserve(static_cast<size_t>(count));
                const float start = DegToRad(primitiveStartAngleDegrees);
                const float sweep = DegToRad(primitiveSweepAngleDegrees);
                for (int i = 0; i < count; ++i) {
                    const float t = static_cast<float>(i) / static_cast<float>(div);
                    const float angle = start + sweep * t;
                    add(std::cos(angle) * radius, std::sin(angle) * radius);
                }
                break;
            }
            case CurvePrimitiveType::Spiral:
            case CurvePrimitiveType::Helix: {
                const int div = std::clamp(primitiveDivisions, 3, 4096);
                const float startR = (primitiveType == CurvePrimitiveType::Spiral)
                    ? std::max(0.0f, primitiveInnerRadius)
                    : radius;
                const float endR = radius;
                const float turns = std::max(0.01f, primitiveTurns);
                points.reserve(static_cast<size_t>(div + 1));
                for (int i = 0; i <= div; ++i) {
                    const float t = static_cast<float>(i) / static_cast<float>(div);
                    const float pr = startR + (endR - startR) * t;
                    const float angle = kTwoPi * turns * t;
                    const float nOff = (primitiveType == CurvePrimitiveType::Helix) ? (t - 0.5f) * height : 0.0f;
                    add(std::cos(angle) * pr, std::sin(angle) * pr, nOff);
                }
                break;
            }
        }
        return points;
    }

    bool CommitPrimitive(const ToolHost& toolHost) {
        if (!hasPreview) return false;
        const std::vector<Vec3> points = BuildPrimitivePoints();
        if (points.size() < 2u) return false;
        const std::string primName = PrimitiveTypeLabel(primitiveType);
        const Json args = Json::Object({
            {"name", Json(primName)},
            {"points", PointsToJson(points)},
            {"interpolation", Json("Linear")},
            {"closed", Json(PrimitiveIsClosed())},
        });
        std::string err;
        if (!toolHost.ExecuteCommandJson("curve.create", args.Dump().c_str(), nullptr, &err)) {
            toolHost.SetStatus(err.empty() ? "Failed to create primitive." : err.c_str(), CLAY_SEVERITY_WARNING);
            return false;
        }
        toolHost.SetStatus((primName + " created.").c_str());
        toolHost.ActivateTool("select");
        return true;
    }

    std::vector<uint32_t> CollectCvsInMarquee(const ToolHost& toolHost,
                                              const CurveStateData& curve) const {
        std::vector<uint32_t> inside;
        const float minX = std::min(marqueeStart.x, marqueeCurrent.x);
        const float maxX = std::max(marqueeStart.x, marqueeCurrent.x);
        const float minY = std::min(marqueeStart.y, marqueeCurrent.y);
        const float maxY = std::max(marqueeStart.y, marqueeCurrent.y);
        const int n = curve.ControlPointCount();
        for (int i = 0; i < n; ++i) {
            const Vec3 wp = curve.worldTransform.TransformPoint(curve.controlPoints[static_cast<size_t>(i)]);
            if (!IsPointInFrontOfCamera(marqueeCamera, wp)) continue;
            Vec2 sp{};
            if (!toolHost.ProjectWorldToScreen(marqueeCamera, wp, sp)) continue;
            if (sp.x >= minX && sp.x <= maxX && sp.y >= minY && sp.y <= maxY)
                inside.push_back(static_cast<uint32_t>(i));
        }
        return inside;
    }

    void UpdateMarqueePreview(const ToolHost& toolHost) const {
        Selection sel(host);
        if (!sel) return;
        CurveStateData curve;
        if (marqueeDidDrag && ReadEditCurve(curve)) {
            const std::vector<uint32_t> inside = CollectCvsInMarquee(toolHost, curve);
            sel.SetSelectionPreview(CLAY_SELECT_VERTEX, inside, curve.id.c_str(), nullptr);
        } else {
            sel.ClearSelectionPreview(nullptr);
        }
    }

    bool CommitMarqueeGesture(const ClayToolPointerEvent& ev, const ToolHost& toolHost) {
        const bool dragged = marqueeDidDrag;
        const bool shift = (ev.modifiers & CLAY_MOD_SHIFT) != 0u;
        const bool ctrl = (ev.modifiers & CLAY_MOD_CTRL) != 0u;
        const ClaySelectionOp op = (shift && ctrl)
            ? CLAY_SEL_OP_TOGGLE
            : (ctrl ? CLAY_SEL_OP_REMOVE : (shift ? CLAY_SEL_OP_ADD : CLAY_SEL_OP_REPLACE));

        Selection sel(host);
        if (sel) sel.ClearSelectionPreview(nullptr);

        const Vec2 minPt{std::min(marqueeStart.x, marqueeCurrent.x),
                         std::min(marqueeStart.y, marqueeCurrent.y)};
        const Vec2 maxPt{std::max(marqueeStart.x, marqueeCurrent.x),
                         std::max(marqueeStart.y, marqueeCurrent.y)};
        const ClayViewportCamera cam = marqueeCamera;
        ResetMarquee(toolHost);
        if (!sel) return true;

        CurveStateData curve;
        const bool hasCurve = ReadEditCurve(curve);
        SelectionSnapshot beforeSnap = sel.CaptureSnapshot(nullptr);
        bool ok = true;

        if (dragged) {
            if (hasCurve) {
                const std::vector<uint32_t> inside = [&]() {
                    std::vector<uint32_t> result;
                    const int n = curve.ControlPointCount();
                    for (int i = 0; i < n; ++i) {
                        const Vec3 wp = curve.worldTransform.TransformPoint(curve.controlPoints[static_cast<size_t>(i)]);
                        if (!IsPointInFrontOfCamera(cam, wp)) continue;
                        Vec2 sp{};
                        if (!toolHost.ProjectWorldToScreen(cam, wp, sp)) continue;
                        if (sp.x >= minPt.x && sp.x <= maxPt.x && sp.y >= minPt.y && sp.y <= maxPt.y)
                            result.push_back(static_cast<uint32_t>(i));
                    }
                    return result;
                }();
                if (sel.Mode(nullptr) != CLAY_SELECT_VERTEX)
                    ok = sel.SetMode(CLAY_SELECT_VERTEX, curve.id.c_str(), nullptr);
                if (ok)
                    ok = sel.SetSelectedComponents(CLAY_SELECT_VERTEX, inside, op, curve.id.c_str(), nullptr);
            } else {
                const auto hits = sel.PickMarquee(cam, minPt, maxPt, CLAY_PICK_MASK_OBJECTS);
                std::vector<std::string> hitPaths;
                std::vector<const char*> ptrs;
                for (const auto& h : hits) {
                    if (!h.primPath.empty() &&
                        std::find(hitPaths.begin(), hitPaths.end(), h.primPath) == hitPaths.end()) {
                        hitPaths.push_back(h.primPath);
                    }
                }
                ptrs.reserve(hitPaths.size());
                for (const auto& p : hitPaths) ptrs.push_back(p.c_str());
                const char* active = hitPaths.empty() ? nullptr : hitPaths.back().c_str();
                ok = sel.SetSelectedObjects(ptrs, op, active, nullptr);
            }
        } else if (!shift && !ctrl) {
            if (hasCurve && sel.Mode(nullptr) == CLAY_SELECT_VERTEX &&
                !sel.SelectedComponents(CLAY_SELECT_VERTEX, curve.id.c_str(), nullptr).empty()) {
                ok = sel.SetSelectedComponents(CLAY_SELECT_VERTEX, {}, CLAY_SEL_OP_REPLACE, curve.id.c_str(), nullptr);
            } else {
                ok = sel.SetSelectedObjects({}, CLAY_SEL_OP_REPLACE, nullptr, nullptr);
            }
        }

        if (!ok) {
            if (beforeSnap.Valid()) sel.RestoreSnapshot(beforeSnap, nullptr);
            return true;
        }
        if (beforeSnap.Valid()) {
            (void)sel.CommitSelectionChange(beforeSnap, dragged ? "Marquee Select Curve CV" : "Clear Curve Selection", nullptr);
            beforeSnap.Release();
        }
        return true;
    }

    void ResetMarquee(const ToolHost& toolHost) {
        marqueeActive = false;
        marqueeDidDrag = false;
        Selection sel(host);
        if (sel) sel.ClearSelectionPreview(nullptr);
        toolHost.SetHasSelectionPreview(false);
        toolHost.SetWantsPointerCapture(false);
    }

    void Cancel(const ToolHost& toolHost) {
        ResetMarquee(toolHost);
        RestoreEditDrag();
        extension.reset();
        hoverCurveId.clear();
        hoverPoint = -1;
        hoverParameter = -1.0f;
        pendingPoints.clear();
        pendingIncoming.clear();
        pendingOutgoing.clear();
        hasPreview = false;
        hoveringStartPoint = false;
        isDragging = false;
    }
};

} // namespace

bool RegisterCurveCategoryAndTool(const HostContext& host,
                                  ToolsRegistry& tools,
                                  std::string& outError) {
    // 1. Register "Curves" tool category matching CategoryColors::Curves (229, 125, 158, 255)
    ToolCategorySpec cat;
    cat.categoryId = "Curves";
    cat.hasAccentColor = true;
    cat.accentColor = Color4{229.0f / 255.0f, 125.0f / 255.0f, 158.0f / 255.0f, 1.0f};
    cat.stageMenuBlock = "top";
    cat.stageMenuPriority = -2;
    if (!tools.RegisterCategory(host, cat, outError))
        return false;

    // 2. Register "curve" viewport tool
    ViewportToolSpec<CurveToolState> spec;
    spec.toolId = "curve";
    spec.displayName = "Curve";
    spec.category = "Curves";
    spec.domainId = "scene3d";
    spec.order = 600;
    spec.flags = CLAY_TOOL_FLAG_STAYS_ACTIVE_ON_SELECTION_MODE_CHG;
    spec.contextualHelpBody =
        "Click to place control points; in Bezier mode drag to pull handles, otherwise drag to adjust the last point; click the pulsing start point to close and finish, Enter commits, and Escape cancels. Hold X for grid, V for scene points, or C for curves.";

    spec.onActivate = [host](CurveToolState& st, const ToolHost& toolHost) {
        st.host = host;
        st.editing = false;
        st.snapMode = SnapHoldMode::None;
        st.ResetMarquee(toolHost);
        st.RestoreEditDrag();
        st.pendingIncoming.clear();
        st.pendingOutgoing.clear();
        st.pendingPoints.clear();
        st.extension.reset();
        st.hoverCurveId.clear();
        st.hoverPoint = -1;
        st.hoverParameter = -1.0f;
        st.previewPos = {0.0f, 0.0f, 0.0f};
        st.hasPreview = (st.mode == CurveToolMode::Primitive);
        st.hoveringStartPoint = false;
        st.isDragging = false;
        st.SyncHotState();

        Selection sel(host);
        if (sel && sel.Mode(nullptr) != CLAY_SELECT_OBJECT)
            sel.SetMode(CLAY_SELECT_OBJECT, nullptr, nullptr);

        if (st.mode == CurveToolMode::Primitive) {
            toolHost.SetStatus("Curve primitive: adjust the origin preview, then Apply to create");
        } else {
            toolHost.SetStatus(
                "Curve draw: click to place points, click the pulsing start point to close, Enter to commit");
        }
    };

    spec.onDeactivate = [](CurveToolState& st, const ToolHost& toolHost) {
        st.Cancel(toolHost);
        st.snapMode = SnapHoldMode::None;
    };

    spec.onCancelSelectionGesture = [](CurveToolState& st, const ToolHost& toolHost) {
        st.ResetMarquee(toolHost);
        Selection sel(st.host);
        if (sel) sel.ClearHover(nullptr);
    };

    spec.onSceneWillChange = [](CurveToolState& st) {
        st.dragCurveId.clear();
        st.dragPreviewActive = false;
        st.dragCurrentPoints.clear();
        st.dragPoints.clear();
        st.dragIndices.clear();
        st.endpointPress.reset();
        st.extension.reset();
        st.pendingPoints.clear();
        st.pendingIncoming.clear();
        st.pendingOutgoing.clear();
        st.marqueeActive = false;
        st.marqueeDidDrag = false;
        st.isDragging = false;
    };

    spec.isActive = [](const CurveToolState& st) -> bool {
        return st.extension.has_value() ||
               st.isDragging ||
               !st.pendingPoints.empty() ||
               (!st.editing && st.mode == CurveToolMode::Primitive && st.hasPreview);
    };

    spec.onPointerDown = [](CurveToolState& st, const ClayToolPointerEvent& ev,
                            const ToolHost& toolHost) -> bool {
        if (ev.button != CLAY_MOUSE_LEFT) return false;
        const bool shift = (ev.modifiers & CLAY_MOD_SHIFT) != 0u;
        const bool ctrl = (ev.modifiers & CLAY_MOD_CTRL) != 0u;
        const bool alt = (ev.modifiers & CLAY_MOD_ALT) != 0u;
        if (alt) return false;

        if (st.editing && !st.extension) {
            st.UpdateEditHover(ev, toolHost);
            if (st.hoverCurveId.empty()) {
                st.marqueeActive = true;
                st.marqueeDidDrag = false;
                st.marqueeStart = Vec2(ev.screen_pos);
                st.marqueeCurrent = Vec2(ev.screen_pos);
                st.marqueeCamera = ev.camera;
                toolHost.SetHasSelectionPreview(false);
                toolHost.SetWantsPointerCapture(true);
                return true;
            }

            Selection sel(st.host);
            const std::vector<std::string> selObjs = sel ? sel.SelectedObjects(nullptr) : std::vector<std::string>{};
            const bool selected = sel &&
                sel.ActiveObject(nullptr) == st.hoverCurveId &&
                std::find(selObjs.begin(), selObjs.end(), st.hoverCurveId) != selObjs.end();

            if (!selected) {
                CurveStateData hovered;
                const bool ok = ReadCurveFromScene(st.host, nullptr, st.hoverCurveId, hovered);
                if (!ok || shift || ctrl || !IsOpenCurveEndpoint(hovered, st.hoverPoint)) {
                    st.SelectEditPoint(st.hoverCurveId, -1);
                    return true;
                }
            }

            if (st.hoverPoint >= 0) {
                CurveStateData hovered;
                const bool okHovered = ReadCurveFromScene(st.host, nullptr, st.hoverCurveId, hovered);
                const bool bezierHandlePull =
                    shift && !ctrl && okHovered &&
                    hovered.interpolation == InterpolationType::NativeBezier &&
                    (st.hoverPoint % 3 == 0);
                const uint32_t pickedV = static_cast<uint32_t>(st.hoverPoint);
                std::vector<uint32_t> curVerts = sel
                    ? sel.SelectedComponents(CLAY_SELECT_VERTEX, st.hoverCurveId.c_str(), nullptr)
                    : std::vector<uint32_t>{};
                const bool alreadySelected = selected && sel &&
                    sel.Mode(nullptr) == CLAY_SELECT_VERTEX &&
                    std::find(curVerts.begin(), curVerts.end(), pickedV) != curVerts.end();

                if (selected && (shift || ctrl) && !bezierHandlePull) {
                    if (!st.UpdateEditVertexSelection(st.hoverCurveId, pickedV, shift, ctrl))
                        return true;
                } else if (bezierHandlePull || !alreadySelected) {
                    if (!st.SelectEditPoint(st.hoverCurveId, st.hoverPoint))
                        return true;
                }

                CurveStateData curve;
                if (!st.ReadEditCurve(curve)) return true;

                st.dragCurveId = curve.id;
                st.dragPoint = st.hoverPoint;
                if (!shift && !ctrl && IsOpenCurveEndpoint(curve, st.dragPoint))
                    st.endpointPress = Vec2(ev.screen_pos);
                st.dragPreviewActive = false;
                st.dragPoints = curve.controlPoints;
                st.dragCurrentPoints = curve.controlPoints;
                st.dragStateRevision = CurveRevisionToken(curve);
                st.dragStart = curve.worldTransform.TransformPoint(st.dragPoints[static_cast<size_t>(st.dragPoint)]);

                const Ray ray = st.RayFromEvent(ev, toolHost);
                const Vec3 normal = CameraForwardFromCamera(ev.camera);
                const float denom = ray.direction.Dot(normal);
                st.dragOffset = std::fabs(denom) > 1e-6f
                    ? st.dragStart - (ray.origin + ray.direction * ((st.dragStart - ray.origin).Dot(normal) / denom))
                    : Vec3{};

                // Gather transformable indices (selected CVs + attached Bezier handles of selected anchors)
                st.dragIndices.clear();
                const std::vector<uint32_t> selectedVerts = sel
                    ? sel.SelectedComponents(CLAY_SELECT_VERTEX, curve.id.c_str(), nullptr)
                    : std::vector<uint32_t>{};
                std::set<int> selSet;
                for (uint32_t v : selectedVerts) {
                    if (v < static_cast<uint32_t>(curve.ControlPointCount())) {
                        selSet.insert(static_cast<int>(v));
                        st.dragIndices.push_back(static_cast<int>(v));
                    }
                }
                if (curve.interpolation == InterpolationType::NativeBezier) {
                    const int count = curve.ControlPointCount();
                    for (int i = 0; i < count; ++i) {
                        if (i % 3 == 0) continue;
                        const int anchor = (i % 3 == 1) ? (i - 1) : ((i + 1) % count);
                        if (!selSet.contains(i) && selSet.contains(anchor))
                            st.dragIndices.push_back(i);
                    }
                }

                st.dragPullHandles = shift &&
                    curve.interpolation == InterpolationType::NativeBezier &&
                    (st.dragPoint % 3 == 0);
                if (st.dragPullHandles)
                    std::erase(st.dragIndices, st.dragPoint);

                st.dragHandleAnchor = -1;
                st.dragOppositeHandle = -1;
                if (curve.interpolation == InterpolationType::NativeBezier && (st.dragPoint % 3 != 0)) {
                    const int count = curve.ControlPointCount();
                    st.dragHandleAnchor = (st.dragPoint % 3 == 1) ? (st.dragPoint - 1) : ((st.dragPoint + 1) % count);
                    st.dragOppositeHandle = (st.dragPoint % 3 == 1)
                        ? (st.dragHandleAnchor > 0 ? st.dragHandleAnchor - 1 : (curve.closed ? count - 1 : -1))
                        : (st.dragHandleAnchor + 1 < count ? st.dragHandleAnchor + 1 : -1);
                    if (st.dragOppositeHandle >= 0 &&
                        std::find(st.dragIndices.begin(), st.dragIndices.end(), st.dragOppositeHandle) == st.dragIndices.end()) {
                        st.dragIndices.push_back(st.dragOppositeHandle);
                    }
                }
                st.isDragging = true;
            } else if (st.hoverParameter > 0.0f && st.hoverParameter < 1.0f) {
                Vec3 pos = st.previewPos;
                if (st.snapToSurface) {
                    Vec3 hitPos{};
                    if (st.PickSurfaceMesh(toolHost, st.RayFromEvent(ev, toolHost), hitPos))
                        pos = hitPos;
                }
                const Json args = Json::Object({
                    {"id", Json(st.hoverCurveId)},
                    {"parameter", Json(static_cast<double>(st.hoverParameter))},
                    {"x", Json(static_cast<double>(pos.x))},
                    {"y", Json(static_cast<double>(pos.y))},
                    {"z", Json(static_cast<double>(pos.z))},
                });
                std::string err;
                if (!toolHost.ExecuteCommandJson("curve.addPoint", args.Dump().c_str(), nullptr, &err)) {
                    if (!err.empty()) toolHost.SetStatus(err.c_str(), CLAY_SEVERITY_WARNING);
                }
                st.hoverParameter = -1.0f;
            }
            return true;
        }

        if (!st.extension && st.mode == CurveToolMode::Primitive)
            return true;

        if (st.IsPointerOverStartPoint(ev, toolHost)) {
            st.hoveringStartPoint = true;
            if (st.CommitDraw(toolHost, true))
                toolHost.ActivateTool("select");
            return true;
        }

        if (st.extension) {
            const size_t spanCvs = st.DrawInterpolation() == InterpolationType::NativeBezier ? 3u : 1u;
            if (st.extension->originalCvCount + st.pendingPoints.size() * spanCvs > kMaxCurveRailSamples) {
                toolHost.SetStatus("This curve has reached its control point limit.", CLAY_SEVERITY_WARNING);
                return true;
            }
        }

        const Vec3 pos = st.ProjectCursor(ev, toolHost);
        st.pendingPoints.push_back(pos);
        st.pendingIncoming.push_back(pos);
        st.pendingOutgoing.push_back(pos);
        st.isDragging = true;
        st.hoveringStartPoint = false;
        st.previewPos = pos;
        st.hasPreview = true;
        return true;
    };

    spec.onPointerMove = [](CurveToolState& st, const ClayToolPointerEvent& ev,
                            const ToolHost& toolHost) -> bool {
        const bool shift = (ev.modifiers & CLAY_MOD_SHIFT) != 0u;
        const bool ctrl = (ev.modifiers & CLAY_MOD_CTRL) != 0u;
        const bool alt = (ev.modifiers & CLAY_MOD_ALT) != 0u;
        if (alt) return false;

        if (st.editing && !st.extension) {
            if (st.marqueeActive) {
                st.marqueeCurrent = Vec2(ev.screen_pos);
                st.marqueeCamera = ev.camera;
                if (!st.marqueeDidDrag && clay::ext::Distance(st.marqueeCurrent, st.marqueeStart) > kEndpointClickSlopPx)
                    st.marqueeDidDrag = true;
                toolHost.SetHasSelectionPreview(st.marqueeDidDrag);
                st.UpdateMarqueePreview(toolHost);
                return true;
            }

            if (st.isDragging) {
                if (st.endpointPress) {
                    if (!shift && !ctrl && clay::ext::Distance(Vec2(ev.screen_pos), *st.endpointPress) <= kEndpointClickSlopPx)
                        return true;
                    st.endpointPress.reset();
                }

                CurveStateData curve;
                if (!st.ReadEditCurve(curve) || curve.id != st.dragCurveId ||
                    curve.ControlPointCount() != static_cast<int>(st.dragPoints.size()) ||
                    st.dragCurrentPoints.size() != st.dragPoints.size()) {
                    st.RestoreEditDrag();
                    return true;
                }

                const Ray ray = st.RayFromEvent(ev, toolHost);
                const Vec3 normal = CameraForwardFromCamera(ev.camera);
                const float denom = ray.direction.Dot(normal);
                Vec3 position = std::fabs(denom) > 1e-6f
                    ? ray.origin + ray.direction * ((st.dragStart - ray.origin).Dot(normal) / denom) + st.dragOffset
                    : st.dragStart;
                if (st.snapToSurface) {
                    Vec3 hitPos{};
                    if (st.PickSurfaceMesh(toolHost, ray, hitPos))
                        position = hitPos;
                }
                position = st.ApplySnap(ev, toolHost, position);
                st.UpdateEndpointCloseTarget(ev, toolHost, curve);
                if (st.dragCloseTarget >= 0) position = st.dragClosePosition;

                const Mat4 inverse = curve.worldTransform.Inverse();
                const Vec3 delta = inverse.TransformPoint(position) - st.dragPoints[static_cast<size_t>(st.dragPoint)];
                for (int index : st.dragIndices) {
                    if (index == st.dragOppositeHandle) continue;
                    Vec3 pt = st.dragPullHandles
                        ? st.dragPoints[static_cast<size_t>(st.dragPoint)] +
                              delta * ((st.dragIndices.size() == 1u || index == st.dragPoint + 1) ? 1.0f : -1.0f)
                        : st.dragPoints[static_cast<size_t>(index)] + delta;
                    if (st.snapToSurface && index != st.dragPoint &&
                        st.snapMode == SnapHoldMode::None && st.dragCloseTarget < 0) {
                        Vec2 sp{};
                        if (toolHost.ProjectWorldToScreen(ev.camera, curve.worldTransform.TransformPoint(pt), sp)) {
                            Ray projRay;
                            if (toolHost.ScreenToRay(ev.camera, sp.x, sp.y, projRay)) {
                                Vec3 hitPos{};
                                if (st.PickSurfaceMesh(toolHost, projRay, hitPos))
                                    pt = inverse.TransformPoint(hitPos);
                            }
                        }
                    }
                    st.dragCurrentPoints[static_cast<size_t>(index)] = pt;
                }
                if (shift && st.dragOppositeHandle >= 0 && st.dragHandleAnchor >= 0) {
                    st.dragCurrentPoints[static_cast<size_t>(st.dragOppositeHandle)] =
                        st.dragPoints[static_cast<size_t>(st.dragHandleAnchor)] * 2.0f -
                        st.dragCurrentPoints[static_cast<size_t>(st.dragPoint)];
                }

                curve.controlPoints = st.dragCurrentPoints;
                curve.curveVertexCounts = {static_cast<int32_t>(curve.controlPoints.size())};
                if (curve.HasManagedInterpolation()) curve.endpointGuides.clear();
                if (PreviewCurveInScene(st.host, nullptr, curve.id, curve))
                    st.dragPreviewActive = true;
                return true;
            }

            st.UpdateEditHover(ev, toolHost);
            return false;
        }

        if (!st.extension && st.mode == CurveToolMode::Primitive)
            return false;

        st.hoveringStartPoint = !st.isDragging && st.IsPointerOverStartPoint(ev, toolHost);
        Vec3 pos = st.ProjectCursor(ev, toolHost);
        if (st.hoveringStartPoint && !st.pendingPoints.empty())
            pos = st.pendingPoints.front();
        st.previewPos = pos;
        st.hasPreview = true;

        if (st.isDragging && !st.pendingPoints.empty()) {
            if (st.DrawInterpolation() == InterpolationType::NativeBezier) {
                st.pendingOutgoing.back() = pos;
                st.pendingIncoming.back() = st.pendingPoints.back() * 2.0f - pos;
                if (st.snapToSurface) {
                    Vec2 sp{};
                    if (toolHost.ProjectWorldToScreen(ev.camera, st.pendingIncoming.back(), sp)) {
                        Ray projRay;
                        if (toolHost.ScreenToRay(ev.camera, sp.x, sp.y, projRay)) {
                            Vec3 hitPos{};
                            if (st.PickSurfaceMesh(toolHost, projRay, hitPos))
                                st.pendingIncoming.back() = hitPos;
                        }
                    }
                }
            } else {
                st.pendingPoints.back() = pos;
                st.pendingIncoming.back() = pos;
                st.pendingOutgoing.back() = pos;
            }
        }
        return false;
    };

    spec.onPointerUp = [](CurveToolState& st, const ClayToolPointerEvent& ev,
                          const ToolHost& toolHost) -> bool {
        if (ev.button != CLAY_MOUSE_LEFT) return false;
        const bool shift = (ev.modifiers & CLAY_MOD_SHIFT) != 0u;
        const bool ctrl = (ev.modifiers & CLAY_MOD_CTRL) != 0u;
        const bool alt = (ev.modifiers & CLAY_MOD_ALT) != 0u;

        if (st.editing && !st.extension) {
            if (st.marqueeActive) {
                st.marqueeCurrent = Vec2(ev.screen_pos);
                st.marqueeCamera = ev.camera;
                return st.CommitMarqueeGesture(ev, toolHost);
            }
            if (!st.isDragging) return true;

            if (st.endpointPress) {
                if (alt) {
                    st.RestoreEditDrag();
                    return true;
                }
                if (!shift && !ctrl && clay::ext::Distance(Vec2(ev.screen_pos), *st.endpointPress) <= kEndpointClickSlopPx) {
                    CurveStateData curve;
                    const int pt = st.dragPoint;
                    const bool current = st.ReadEditCurve(curve) && curve.id == st.dragCurveId;
                    st.RestoreEditDrag();
                    if (current) st.BeginExtension(toolHost, curve, pt);
                    return true;
                }
                st.endpointPress.reset();
            }

            if (st.dragCloseTarget >= 0 && alt) {
                st.RestoreEditDrag();
                return true;
            }

            CurveStateData curve;
            if (st.ReadEditCurve(curve) && curve.id == st.dragCurveId &&
                curve.ControlPointCount() == static_cast<int>(st.dragPoints.size()) &&
                st.dragCurrentPoints.size() == st.dragPoints.size()) {
                if (st.dragCloseTarget >= 0) {
                    st.UpdateEndpointCloseTarget(ev, toolHost, curve);
                }
                if (st.dragCloseTarget >= 0) {
                    const std::string id = st.dragCurveId;
                    const std::string target = (st.dragCloseTarget == 0) ? "start" : "end";
                    st.RestoreEditDrag();
                    const Json args = Json::Object({
                        {"id", Json(id)},
                        {"targetEndpoint", Json(target)},
                    });
                    std::string err;
                    if (!toolHost.ExecuteCommandJson("curve.close", args.Dump().c_str(), nullptr, &err)) {
                        if (!err.empty()) toolHost.SetStatus(err.c_str(), CLAY_SEVERITY_WARNING);
                    }
                    return true;
                }

                Json updates = Json::Array();
                const Mat4 world = curve.worldTransform;
                for (int index : st.dragIndices) {
                    const Vec3 curLocal = st.dragCurrentPoints[static_cast<size_t>(index)];
                    if (curLocal != st.dragPoints[static_cast<size_t>(index)]) {
                        updates.Push(Json::Object({
                            {"index", Json(static_cast<int64_t>(index))},
                            {"position", Vec3ToJson(world.TransformPoint(curLocal))},
                        }));
                    }
                }
                const std::string id = st.dragCurveId;
                st.RestoreEditDrag();
                if (!updates.Empty()) {
                    const Json args = Json::Object({
                        {"id", Json(id)},
                        {"points", std::move(updates)},
                    });
                    std::string err;
                    if (!toolHost.ExecuteCommandJson("curve.setPoints", args.Dump().c_str(), nullptr, &err)) {
                        if (!err.empty()) toolHost.SetStatus(err.c_str(), CLAY_SEVERITY_WARNING);
                    }
                }
            } else {
                st.RestoreEditDrag();
            }
            return true;
        }

        if (!st.extension && st.mode == CurveToolMode::Primitive)
            return true;

        st.isDragging = false;
        st.hoveringStartPoint = st.IsPointerOverStartPoint(ev, toolHost);
        if (st.hoveringStartPoint && !st.pendingPoints.empty()) {
            st.previewPos = st.pendingPoints.front();
            st.hasPreview = true;
        }
        return st.extension.has_value();
    };

    spec.onKeyDown = [](CurveToolState& st, ClayKeyCode key, uint32_t, const ClayViewportCamera&,
                        const ToolHost& toolHost) -> bool {
        if (key == CLAY_KEY_X) { st.snapMode = SnapHoldMode::Grid; return true; }
        if (key == CLAY_KEY_V) { st.snapMode = SnapHoldMode::Point; return true; }
        if (key == CLAY_KEY_C) { st.snapMode = SnapHoldMode::Curve; return true; }

        if (st.extension) {
            if (key == CLAY_KEY_ENTER || key == CLAY_KEY_KP_ENTER) {
                if (st.pendingPoints.size() < 2u) st.Cancel(toolHost);
                else st.CommitExtension(toolHost);
                return true;
            }
            if (key == CLAY_KEY_ESCAPE) {
                st.Cancel(toolHost);
                return true;
            }
        } else if (st.editing) {
            if (key == CLAY_KEY_ESCAPE) {
                if (st.marqueeActive) {
                    st.ResetMarquee(toolHost);
                    return true;
                }
                if (st.isDragging) st.RestoreEditDrag();
                else toolHost.ActivateTool("select");
                return true;
            }
            if (key == CLAY_KEY_DELETE || key == CLAY_KEY_BACKSPACE) {
                if (st.marqueeActive)
                    st.ResetMarquee(toolHost);
                if (st.isDragging) st.RestoreEditDrag();
                CurveStateData curve;
                Selection sel(st.host);
                if (sel && st.ReadEditCurve(curve)) {
                    const std::vector<uint32_t> verts = sel.SelectedComponents(CLAY_SELECT_VERTEX, curve.id.c_str(), nullptr);
                    if (!verts.empty()) {
                        const Json args = Json::Object({
                            {"id", Json(curve.id)},
                            {"index", Json(static_cast<int64_t>(verts.front()))},
                        });
                        std::string err;
                        if (!toolHost.ExecuteCommandJson("curve.removePoint", args.Dump().c_str(), nullptr, &err)) {
                            if (!err.empty()) toolHost.SetStatus(err.c_str(), CLAY_SEVERITY_WARNING);
                        }
                    }
                }
                return true;
            }
            return false;
        }

        if (key == CLAY_KEY_ENTER || key == CLAY_KEY_KP_ENTER) {
            if (st.mode == CurveToolMode::Primitive) {
                if (st.hasPreview) st.CommitPrimitive(toolHost);
            } else if (st.pendingPoints.size() >= 2u) {
                if (st.CommitDraw(toolHost))
                    toolHost.ActivateTool("select");
            } else {
                st.Cancel(toolHost);
            }
            return true;
        }
        if (key == CLAY_KEY_ESCAPE) {
            st.Cancel(toolHost);
            if (st.mode == CurveToolMode::Primitive)
                toolHost.ActivateTool("select");
            return true;
        }
        if (key == CLAY_KEY_BACKSPACE || key == CLAY_KEY_DELETE) {
            if (!st.extension && st.mode == CurveToolMode::Primitive)
                return false;
            if (st.pendingPoints.size() > (st.extension ? 1u : 0u)) {
                st.pendingPoints.pop_back();
                st.pendingIncoming.pop_back();
                st.pendingOutgoing.pop_back();
            }
            st.hoveringStartPoint = false;
            return true;
        }
        return false;
    };

    spec.onKeyUp = [](CurveToolState& st, ClayKeyCode key, uint32_t, const ClayViewportCamera&, const ToolHost&) -> bool {
        if ((key == CLAY_KEY_X && st.snapMode == SnapHoldMode::Grid) ||
            (key == CLAY_KEY_V && st.snapMode == SnapHoldMode::Point) ||
            (key == CLAY_KEY_C && st.snapMode == SnapHoldMode::Curve)) {
            st.snapMode = SnapHoldMode::None;
            return true;
        }
        return false;
    };

    spec.onDrawOverlay = [](CurveToolState& st, const ClayViewportCamera& camera,
                            const OverlayDrawer& drawer, const ToolHost&) {
        constexpr Color4 kPreviewCurveColor{1.0f, 215.0f / 255.0f, 0.0f, 1.0f};
        constexpr Color4 kPreviewPointColor{1.0f, 1.0f, 1.0f, 220.0f / 255.0f};
        constexpr Color4 kPreviewCursorColor{1.0f, 220.0f / 255.0f, 100.0f / 255.0f, 200.0f / 255.0f};

        if (st.editing && !st.extension) {
            if (st.marqueeActive && st.marqueeDidDrag) {
                if (camera.viewport_id == 0u || st.marqueeCamera.viewport_id == 0u ||
                    camera.viewport_id == st.marqueeCamera.viewport_id) {
                    const float vx = st.marqueeCamera.viewport_x;
                    const float vy = st.marqueeCamera.viewport_y;
                    const float x0 = std::min(st.marqueeStart.x, st.marqueeCurrent.x) - vx;
                    const float y0 = std::min(st.marqueeStart.y, st.marqueeCurrent.y) - vy;
                    const float x1 = std::max(st.marqueeStart.x, st.marqueeCurrent.x) - vx;
                    const float y1 = std::max(st.marqueeStart.y, st.marqueeCurrent.y) - vy;
                    const ClayColor4 fillRgba{0.35f, 0.65f, 1.0f, 0.18f};
                    const ClayVec3 n{0.0f, 0.0f, 1.0f};
                    const ClayOverlayTriangleVertex verts[6] = {
                        {{x0, y0, 0.0f}, n, fillRgba},
                        {{x1, y0, 0.0f}, n, fillRgba},
                        {{x1, y1, 0.0f}, n, fillRgba},
                        {{x0, y0, 0.0f}, n, fillRgba},
                        {{x1, y1, 0.0f}, n, fillRgba},
                        {{x0, y1, 0.0f}, n, fillRgba},
                    };
                    drawer.Triangles("curves.marquee", verts, false, 0.0f, "curve");
                    const Color4 borderRgba{0.45f, 0.75f, 1.0f, 0.90f};
                    drawer.Line("curves.marquee", {x0, y0, 0.0f}, {x1, y0, 0.0f}, borderRgba, 1.5f, "curve");
                    drawer.Line("curves.marquee", {x1, y0, 0.0f}, {x1, y1, 0.0f}, borderRgba, 1.5f, "curve");
                    drawer.Line("curves.marquee", {x1, y1, 0.0f}, {x0, y1, 0.0f}, borderRgba, 1.5f, "curve");
                    drawer.Line("curves.marquee", {x0, y1, 0.0f}, {x0, y0, 0.0f}, borderRgba, 1.5f, "curve");
                }
            }
            if (st.isDragging && st.dragCloseTarget >= 0) {
                const float pulse = 0.5f + 0.5f * std::sin(static_cast<float>(MonotonicSeconds()) * 7.0f);
                const Color4 haloColor{145.0f / 255.0f, 240.0f / 255.0f, 192.0f / 255.0f,
                                       (100.0f + 120.0f * pulse) / 255.0f};
                drawer.Point("curves.close-snap", st.dragClosePosition, haloColor,
                             32.0f + 12.0f * pulse, CLAY_OVERLAY_POINT_CIRCLE);
                const Color4 coreColor{145.0f / 255.0f, 240.0f / 255.0f, 192.0f / 255.0f, 245.0f / 255.0f};
                drawer.Point("curves.close-snap", st.dragClosePosition, coreColor,
                             6.0f, CLAY_OVERLAY_POINT_CIRCLE);
            }
            if (st.hoverParameter > 0.0f && !st.isDragging) {
                CurveStateData activeCurve;
                if (st.ReadEditCurve(activeCurve) && activeCurve.id == st.hoverCurveId) {
                    drawer.Point("curves.preview", st.previewPos, kPreviewCursorColor,
                                 14.0f, CLAY_OVERLAY_POINT_CIRCLE);
                }
            }
            return;
        }

        if (!st.extension && st.mode == CurveToolMode::Primitive) {
            if (!st.hasPreview) return;
            const std::vector<Vec3> pts = st.BuildPrimitivePoints();
            if (pts.size() >= 2u) {
                const size_t segCount = st.PrimitiveIsClosed() ? pts.size() : (pts.size() - 1u);
                for (size_t i = 0; i < segCount; ++i) {
                    const size_t next = (i + 1u) % pts.size();
                    drawer.Line("curves.preview", pts[i], pts[next], kPreviewCurveColor, 1.75f);
                }
            }
            drawer.Point("curves.preview", st.previewPos, kPreviewCursorColor, 6.0f, CLAY_OVERLAY_POINT_SQUARE);
            return;
        }

        // Draw pending points
        for (size_t i = 0; i < st.pendingPoints.size(); ++i) {
            Color4 color = kPreviewPointColor;
            float sizePx = 8.0f;
            if (i == 0u && st.hoveringStartPoint) {
                const float pulse = 0.5f + 0.5f * std::sin(static_cast<float>(MonotonicSeconds()) * 7.0f);
                color = {1.0f, (190.0f + pulse * 50.0f) / 255.0f, 70.0f / 255.0f, (190.0f + pulse * 65.0f) / 255.0f};
                sizePx = 11.0f + pulse * 5.0f;
            }
            drawer.Point("curves.preview", st.pendingPoints[i], color, sizePx, CLAY_OVERLAY_POINT_SQUARE);
        }

        const InterpolationType interp = st.DrawInterpolation();
        if (interp == InterpolationType::NativeBezier) {
            for (size_t i = 0; i < st.pendingPoints.size(); ++i) {
                drawer.Line("curves.preview", st.pendingIncoming[i],
                            st.pendingPoints[i], kPreviewPointColor, 1.0f);
                drawer.Line("curves.preview", st.pendingPoints[i],
                            st.pendingOutgoing[i], kPreviewPointColor, 1.0f);
                drawer.Point("curves.preview", st.pendingIncoming[i], kPreviewPointColor, 6.0f);
                drawer.Point("curves.preview", st.pendingOutgoing[i], kPreviewPointColor, 6.0f);
            }
        }

        if (st.pendingPoints.size() >= 2u || (!st.pendingPoints.empty() && st.hasPreview)) {
            std::vector<Vec3> previewPts;
            if (interp == InterpolationType::NativeBezier) {
                previewPts = st.PendingBezierPoints(false);
                if (st.hasPreview && !st.isDragging) {
                    previewPts.push_back(st.pendingOutgoing.back());
                    previewPts.push_back(st.hoveringStartPoint ? st.pendingIncoming.front() : st.previewPos);
                    previewPts.push_back(st.previewPos);
                }
            } else {
                previewPts = st.pendingPoints;
                if (st.hasPreview && !st.isDragging)
                    previewPts.push_back(st.previewPos);
            }

            if (previewPts.size() >= 2u) {
                CurveStateData previewCurve;
                previewCurve.controlPoints = std::move(previewPts);
                previewCurve.interpolation = interp;
                previewCurve.closed = false;

                constexpr int kSamples = 64;
                for (int i = 0; i < kSamples; ++i) {
                    if (i % 2 != 0) continue;
                    const float t0 = static_cast<float>(i) / static_cast<float>(kSamples);
                    const float t1 = static_cast<float>(i + 1) / static_cast<float>(kSamples);
                    drawer.Line("curves.preview",
                                previewCurve.EvaluatePosition(t0),
                                previewCurve.EvaluatePosition(t1),
                                kPreviewCurveColor, 1.5f);
                }
            }
        }

        if (st.hasPreview && !st.isDragging && !st.hoveringStartPoint) {
            drawer.Point("curves.preview", st.previewPos, kPreviewCursorColor, 6.0f, CLAY_OVERLAY_POINT_SQUARE);
        }
    };

    spec.collectOptions = [](const CurveToolState& st, std::vector<ToolOptionValue>& options) {
        options.push_back(MakeEnum(
            "operation", "Operation", st.editing ? "Edit" : "Create", {"Create", "Edit"},
            "Edit existing curves, or create curves by drawing or placing a primitive.",
            CLAY_TOOL_OPT_FLAG_SEGMENTED | CLAY_TOOL_OPT_FLAG_NO_PERSIST));

        if (st.extension) {
            options.push_back(MakeLabel("section.extend", "Extend Curve"));
            options.push_back(MakeToggle("snap_to_surface", "Project to Surface", st.snapToSurface,
                                         "Place points on the nearest visible mesh surface under the cursor."));
            options.push_back(MakeButton("cancel", "Cancel (Escape)", true, "Discard the pending extension."));
            options.push_back(MakeButton("apply", "Apply (Enter)", st.pendingPoints.size() >= 2u,
                                         "Add the pending control points to the existing curve."));
            return;
        }

        if (st.editing) {
            CurveStateData curve;
            const bool hasCurve = st.ReadEditCurve(curve);
            options.push_back(MakeLabel("section.edit",
                                        hasCurve ? LeafNameOf(curve.id) : std::string("Click a curve to select it")));
            if (hasCurve) {
                const std::string interpStr = (curve.interpolation == InterpolationType::CatmullRom)
                    ? "Smooth"
                    : InterpolationToString(curve.interpolation);
                options.push_back(MakeEnum(
                    "interpolation", "Interpolation", interpStr, {"Linear", "Smooth", "Bezier"},
                    "Smooth uses Catmull-Rom. Bezier exposes independent handles; conversion approximates where necessary.",
                    CLAY_TOOL_OPT_FLAG_NO_PERSIST));

                Selection sel(st.host);
                const std::vector<uint32_t> selected = sel
                    ? sel.SelectedComponents(CLAY_SELECT_VERTEX, curve.id.c_str(), nullptr)
                    : std::vector<uint32_t>{};
                const bool removable = !selected.empty() &&
                    (curve.interpolation != InterpolationType::NativeBezier || (selected.front() % 3u) == 0u);
                options.push_back(MakeButton(
                    "remove", "Delete Selected CV", removable,
                    "Delete the selected knot or Bezier anchor and its two handles.", "Delete"));

                const bool bezierPointsSelected = curve.interpolation == InterpolationType::NativeBezier &&
                    std::any_of(selected.begin(), selected.end(), [&](uint32_t v) {
                        return v < static_cast<uint32_t>(curve.ControlPointCount());
                    });
                options.push_back(MakeButton(
                    "smooth_tangents", "Smooth CV Tangents", bezierPointsSelected && !st.isDragging,
                    "Smooth tangents at selected Bezier CVs or handles, preserving handle lengths. Extend collapsed handles automatically.",
                    "Smooth"));
            }
            options.push_back(MakeToggle(
                "snap_to_surface", "Project to Surface", st.snapToSurface,
                "Project dragged CVs and handles or inserted anchors onto the mesh under the cursor."));
            return;
        }

        ToolOptionValue modeOpt = MakeEnum(
            "mode", "Mode", st.mode == CurveToolMode::Primitive ? "Primitive" : "Draw",
            {"Primitive", "Draw"},
            "Primitive previews one origin-centered shape for Apply; Draw places individual control points.",
            CLAY_TOOL_OPT_FLAG_SEGMENTED | CLAY_TOOL_OPT_FLAG_HAS_DEFAULT);
        modeOpt.intValue = (st.mode == CurveToolMode::Primitive) ? 0 : 1;
        modeOpt.defaultValue = 1.0f;
        options.push_back(std::move(modeOpt));

        if (st.mode == CurveToolMode::Draw) {
            options.push_back(MakeLabel("section.curve", "Curve"));
            options.push_back(MakeEnum(
                "interpolation", "Interpolation", InterpolationToString(st.interpolationType),
                {"CatmullRom", "Linear", "Bezier"},
                "How the curve passes between the placed control points."));
            options.push_back(MakeToggle(
                "closed", "Closed", st.closed,
                "Connect the last control point back to the first when committing with Enter."));
            options.push_back(MakeLabel("section.placement", "Placement"));
            options.push_back(MakeToggle(
                "snap_to_surface", "Project to Surface", st.snapToSurface,
                "Place points on the nearest visible mesh surface when one is under the cursor."));
            options.push_back(MakeButton(
                "cancel", "Cancel (Escape)", !st.pendingPoints.empty(),
                "Discard the pending control points."));
            options.push_back(MakeButton(
                "apply", "Apply", st.pendingPoints.size() >= 2u,
                "Create a curve from the pending control points and exit the tool."));
            return;
        }

        options.push_back(MakeLabel("section.primitive", "Primitive"));
        options.push_back(MakeEnum(
            "primitiveType", "Type", PrimitiveTypeLabel(st.primitiveType), PrimitiveTypeOptions(),
            "Curve primitive to preview at the world origin and create with Apply."));

        options.push_back(MakeLabel("section.dimensions", "Dimensions"));
        switch (st.primitiveType) {
            case CurvePrimitiveType::Circle:
            case CurvePrimitiveType::Polygon:
            case CurvePrimitiveType::Arc:
                options.push_back(MakeFloatDragMin(
                    "radius", "Radius", st.primitiveRadius, 0.0001f, 100.0f, kPrimitiveDistanceDragSpeed,
                    "Distance from the primitive center to its outer curve."));
                break;
            case CurvePrimitiveType::Ellipse:
            case CurvePrimitiveType::Rectangle:
            case CurvePrimitiveType::Capsule:
            case CurvePrimitiveType::Triangle:
                options.push_back(MakeFloatDragMin(
                    "width", "Width", st.primitiveWidth, 0.0001f, 200.0f, kPrimitiveDistanceDragSpeed,
                    "Full width of the primitive along its local horizontal axis."));
                options.push_back(MakeFloatDragMin(
                    "height", "Height", st.primitiveHeight, 0.0001f, 150.0f, kPrimitiveDistanceDragSpeed,
                    "Full height of the primitive along its local vertical axis."));
                break;
            case CurvePrimitiveType::RoundedRectangle:
                options.push_back(MakeFloatDragMin(
                    "width", "Width", st.primitiveWidth, 0.0001f, 200.0f, kPrimitiveDistanceDragSpeed,
                    "Full width of the rounded rectangle."));
                options.push_back(MakeFloatDragMin(
                    "height", "Height", st.primitiveHeight, 0.0001f, 150.0f, kPrimitiveDistanceDragSpeed,
                    "Full height of the rounded rectangle."));
                options.push_back(MakeFloatDragMin(
                    "cornerRadius", "Corner Radius", st.primitiveCornerRadius, 0.0f, 50.0f, kPrimitiveDistanceDragSpeed,
                    "Radius of each corner, clamped to half the smaller dimension."));
                break;
            case CurvePrimitiveType::Star:
                options.push_back(MakeFloatDragMin(
                    "radius", "Outer Radius", st.primitiveRadius, 0.0001f, 100.0f, kPrimitiveDistanceDragSpeed,
                    "Distance from the center to each outer star point."));
                options.push_back(MakeFloatDragMin(
                    "innerRadius", "Inner Radius", st.primitiveInnerRadius, 0.0001f, 50.0f, kPrimitiveDistanceDragSpeed,
                    "Distance from the center to each inner star point."));
                break;
            case CurvePrimitiveType::Spiral:
                options.push_back(MakeFloatDragMin(
                    "innerRadius", "Start Radius", st.primitiveInnerRadius, 0.0f, 50.0f, kPrimitiveDistanceDragSpeed,
                    "Radius at the beginning of the spiral."));
                options.push_back(MakeFloatDragMin(
                    "radius", "End Radius", st.primitiveRadius, 0.0001f, 100.0f, kPrimitiveDistanceDragSpeed,
                    "Radius at the end of the spiral."));
                break;
            case CurvePrimitiveType::Helix:
                options.push_back(MakeFloatDragMin(
                    "radius", "Radius", st.primitiveRadius, 0.0001f, 100.0f, kPrimitiveDistanceDragSpeed,
                    "Constant radius of the helix around its local axis."));
                options.push_back(MakeFloatDragMin(
                    "height", "Height", st.primitiveHeight, 0.0001f, 150.0f, kPrimitiveDistanceDragSpeed,
                    "Total distance covered along the helix axis."));
                break;
        }

        if (st.primitiveType != CurvePrimitiveType::Rectangle &&
            st.primitiveType != CurvePrimitiveType::Triangle) {
            options.push_back(MakeLabel("section.shape", "Shape"));
        }
        switch (st.primitiveType) {
            case CurvePrimitiveType::Circle:
            case CurvePrimitiveType::Ellipse:
                options.push_back(MakeIntDrag(
                    "divisions", "Divisions", st.primitiveDivisions, 3, 4096, 32, kPrimitiveCountDragSpeed,
                    "Number of linear curve segments around the primitive."));
                break;
            case CurvePrimitiveType::RoundedRectangle:
                options.push_back(MakeIntDrag(
                    "cornerDivisions", "Corner Divisions", st.primitiveCornerDivisions, 1, 1024, 6, kPrimitiveCountDragSpeed,
                    "Number of linear segments used for each rounded corner."));
                break;
            case CurvePrimitiveType::Capsule:
                options.push_back(MakeIntDrag(
                    "cornerDivisions", "End Divisions", st.primitiveCornerDivisions, 2, 1024, 6, kPrimitiveCountDragSpeed,
                    "Number of linear segments used for each semicircular end."));
                break;
            case CurvePrimitiveType::Polygon:
                options.push_back(MakeIntDrag(
                    "sides", "Sides", st.primitiveSides, 3, 1024, 6, kPrimitiveCountDragSpeed,
                    "Number of equal sides in the regular polygon."));
                break;
            case CurvePrimitiveType::Star:
                options.push_back(MakeIntDrag(
                    "starPoints", "Points", st.primitiveStarPoints, 3, 512, 5, kPrimitiveCountDragSpeed,
                    "Number of outer points in the star."));
                break;
            case CurvePrimitiveType::Arc:
                options.push_back(MakeFloatField(
                    "startAngle", "Start Angle", st.primitiveStartAngleDegrees, 0.0f, kPrimitiveAngleDragSpeed,
                    "Angle of the arc's first point in degrees."));
                options.push_back(MakeFloatDrag(
                    "sweepAngle", "Sweep Angle", st.primitiveSweepAngleDegrees, -360.0f, 360.0f, 180.0f, kPrimitiveAngleDragSpeed,
                    "Signed angular distance covered by the arc; a full turn creates a closed curve."));
                options.push_back(MakeIntDrag(
                    "divisions", "Divisions", st.primitiveDivisions, 1, 4096, 32, kPrimitiveCountDragSpeed,
                    "Number of linear segments along the arc."));
                break;
            case CurvePrimitiveType::Spiral:
            case CurvePrimitiveType::Helix:
                options.push_back(MakeFloatDragMin(
                    "turns", "Turns", st.primitiveTurns, 0.01f, 3.0f, kPrimitiveTurnsDragSpeed,
                    "Number of revolutions from the beginning to the end."));
                options.push_back(MakeIntDrag(
                    "divisions", "Divisions", st.primitiveDivisions, 3, 4096, 32, kPrimitiveCountDragSpeed,
                    "Number of linear segments along the generated curve."));
                break;
            case CurvePrimitiveType::Rectangle:
            case CurvePrimitiveType::Triangle:
                break;
        }

        options.push_back(MakeLabel("section.orientation", "Orientation"));
        options.push_back(MakeEnum(
            "primitivePlane", "Plane", PrimitivePlaneLabel(st.primitivePlane), {"XY", "XZ", "YZ"},
            "World-space plane containing the origin-centered primitive."));
        options.push_back(MakeButton(
            "cancel", "Cancel (Escape)", true, "Discard the primitive preview and exit the tool."));
        options.push_back(MakeButton(
            "apply", "Apply (Enter)", true, "Create the origin-centered primitive and exit the tool."));
    };

    spec.onOptionChanged = [](CurveToolState& st, const std::string& optionId,
                              const ClayToolOptionDesc& value, const ToolHost& toolHost) {
        const std::string strVal = value.string_value ? std::string(value.string_value) : std::string{};
        if (optionId == "operation") {
            const bool next = (strVal == "Edit");
            if (st.editing == next) return;
            st.Cancel(toolHost);
            st.editing = next;
            if (st.editing) {
                CurveStateData curve;
                if (st.ReadEditCurve(curve))
                    st.SelectEditPoint(curve.id, -1);
                toolHost.SetStatus("Curve edit: click the wire to insert or an endpoint to extend");
            } else {
                Selection sel(st.host);
                if (sel) sel.SetMode(CLAY_SELECT_OBJECT, nullptr, nullptr);
                st.hasPreview = (st.mode == CurveToolMode::Primitive);
                if (st.hasPreview) st.previewPos = {0.0f, 0.0f, 0.0f};
            }
            st.SyncHotState();
        } else if (optionId == "remove") {
            if (st.editing && !st.extension) {
                st.RestoreEditDrag();
                CurveStateData curve;
                Selection sel(st.host);
                if (sel && st.ReadEditCurve(curve)) {
                    const std::vector<uint32_t> verts = sel.SelectedComponents(CLAY_SELECT_VERTEX, curve.id.c_str(), nullptr);
                    if (!verts.empty()) {
                        const Json args = Json::Object({
                            {"id", Json(curve.id)},
                            {"index", Json(static_cast<int64_t>(verts.front()))},
                        });
                        std::string err;
                        if (!toolHost.ExecuteCommandJson("curve.removePoint", args.Dump().c_str(), nullptr, &err)) {
                            if (!err.empty()) toolHost.SetStatus(err.c_str(), CLAY_SEVERITY_WARNING);
                        }
                    }
                }
            }
        } else if (optionId == "smooth_tangents") {
            if (!st.editing || st.isDragging) return;
            CurveStateData curve;
            Selection sel(st.host);
            if (!sel || !st.ReadEditCurve(curve) || curve.interpolation != InterpolationType::NativeBezier)
                return;
            std::set<int> resolvedHandles;
            const int count = curve.ControlPointCount();
            for (uint32_t v : sel.SelectedComponents(CLAY_SELECT_VERTEX, curve.id.c_str(), nullptr)) {
                if (v >= static_cast<uint32_t>(count)) continue;
                const int idx = static_cast<int>(v);
                resolvedHandles.insert((idx % 3 != 0) ? idx : (idx + 1 < count ? idx + 1 : idx - 1));
            }
            if (resolvedHandles.empty()) return;
            Json handles = Json::Array();
            for (int h : resolvedHandles) handles.Push(static_cast<int64_t>(h));
            const Json args = Json::Object({
                {"id", Json(curve.id)},
                {"handleIndices", std::move(handles)},
            });
            std::string err;
            if (!toolHost.ExecuteCommandJson("curve.smoothTangents", args.Dump().c_str(), nullptr, &err)) {
                if (!err.empty()) toolHost.SetStatus(err.c_str(), CLAY_SEVERITY_WARNING);
            }
        } else if (optionId == "mode") {
            const CurveToolMode nextMode = (strVal == "Primitive") ? CurveToolMode::Primitive : CurveToolMode::Draw;
            if (nextMode == st.mode) return;
            st.Cancel(toolHost);
            st.mode = nextMode;
            if (st.mode == CurveToolMode::Primitive) {
                st.previewPos = {0.0f, 0.0f, 0.0f};
                st.hasPreview = true;
            }
            st.SyncHotState();
            toolHost.SetStatus(st.mode == CurveToolMode::Primitive
                ? "Curve primitive: adjust the origin preview, then Apply to create"
                : "Curve draw: click to place points, Enter to commit");
        } else if (optionId == "primitiveType") {
            st.primitiveType = PrimitiveTypeFromLabel(strVal);
            if (st.primitiveType != CurvePrimitiveType::Arc)
                st.primitiveDivisions = std::max(st.primitiveDivisions, 3);
            st.SyncHotState();
        } else if (optionId == "primitivePlane") {
            st.primitivePlane = PrimitivePlaneFromLabel(strVal);
            st.SyncHotState();
        } else if (optionId == "radius") {
            st.primitiveRadius = std::max(value.float_value, 0.0001f);
            st.SyncHotState();
        } else if (optionId == "innerRadius") {
            st.primitiveInnerRadius = std::max(value.float_value, 0.0f);
            st.SyncHotState();
        } else if (optionId == "width") {
            st.primitiveWidth = std::max(value.float_value, 0.0001f);
            st.SyncHotState();
        } else if (optionId == "height") {
            st.primitiveHeight = std::max(value.float_value, 0.0001f);
            st.SyncHotState();
        } else if (optionId == "cornerRadius") {
            st.primitiveCornerRadius = std::max(value.float_value, 0.0f);
            st.SyncHotState();
        } else if (optionId == "startAngle") {
            st.primitiveStartAngleDegrees = value.float_value;
            st.SyncHotState();
        } else if (optionId == "sweepAngle") {
            st.primitiveSweepAngleDegrees = std::clamp(value.float_value, -360.0f, 360.0f);
            st.SyncHotState();
        } else if (optionId == "turns") {
            st.primitiveTurns = std::max(value.float_value, 0.01f);
            st.SyncHotState();
        } else if (optionId == "divisions") {
            st.primitiveDivisions = std::clamp(value.int_value, 1, 4096);
            st.SyncHotState();
        } else if (optionId == "cornerDivisions") {
            st.primitiveCornerDivisions = std::clamp(value.int_value, 1, 1024);
            st.SyncHotState();
        } else if (optionId == "sides") {
            st.primitiveSides = std::clamp(value.int_value, 3, 1024);
            st.SyncHotState();
        } else if (optionId == "starPoints") {
            st.primitiveStarPoints = std::clamp(value.int_value, 3, 512);
            st.SyncHotState();
        } else if (optionId == "interpolation") {
            if (st.editing) {
                st.RestoreEditDrag();
                CurveStateData curve;
                if (st.ReadEditCurve(curve)) {
                    const std::string target = (strVal == "Smooth") ? "CatmullRom" : strVal;
                    const Json args = Json::Object({
                        {"id", Json(curve.id)},
                        {"interpolation", Json(target)},
                    });
                    std::string err;
                    if (!toolHost.ExecuteCommandJson("curve.setInterpolation", args.Dump().c_str(), nullptr, &err)) {
                        if (!err.empty()) toolHost.SetStatus(err.c_str(), CLAY_SEVERITY_WARNING);
                    }
                    st.hoverParameter = -1.0f;
                }
            } else {
                st.interpolationType = (strVal == "Bezier")
                    ? InterpolationType::NativeBezier
                    : (strVal == "Linear" ? InterpolationType::Linear : InterpolationType::CatmullRom);
                st.SyncHotState();
            }
        } else if (optionId == "closed") {
            st.closed = value.bool_value != CLAY_FALSE;
            st.SyncHotState();
        } else if (optionId == "snap_to_surface") {
            st.snapToSurface = value.bool_value != CLAY_FALSE;
            st.SyncHotState();
        } else if (optionId == "apply") {
            if (st.extension) {
                st.CommitExtension(toolHost);
            } else if (st.mode == CurveToolMode::Draw) {
                if (st.pendingPoints.size() >= 2u) st.CommitDraw(toolHost);
            } else if (st.hasPreview) {
                st.CommitPrimitive(toolHost);
            }
        } else if (optionId == "cancel") {
            const bool extending = st.extension.has_value();
            st.Cancel(toolHost);
            if (!extending && st.mode == CurveToolMode::Primitive)
                toolHost.ActivateTool("select");
        }
    };

    spec.collectHotkeyHints = [](const CurveToolState& st, std::vector<HotkeyHintSpec>& hints) {
        if (st.editing && !st.extension) {
            hints.push_back({"curve.edit.point", {}, {}, "Select / Insert / Drag", "Mouse",
                             "Click the wire to insert, click an open endpoint to extend, or drag a CV or handle.", "LMB", 0});
            hints.push_back({"curve.edit.handles", {}, {}, "Pull Bezier Handles", "Mouse",
                             "Keep the CV fixed and pull its incoming/outgoing handles together. Open endpoints have one usable handle.", "Shift + LMB", 1});
            hints.push_back({"curve.edit.mirrorHandle", {}, {}, "Mirror Tangent Handle", "Mouse",
                             "Hold Shift while dragging a handle to mirror its opposite across the CV. Release Shift for independent editing.", "Shift + LMB", 2});
            hints.push_back({"curve.edit.close", {}, {}, "Merge Endpoints / Close", "Mouse",
                             "Drag one open endpoint onto the other; release while the snap target pulses to close the curve.", "LMB drag", 3});
            hints.push_back({"curve.edit.remove", "global.delete", {}, "Remove CV", "Tool",
                             "Remove the selected anchor and its Bezier handles.", {}, 1});
            hints.push_back({"curve.edit.cancel", "scene3d.tool.key.escape", {}, "Cancel Drag", "Tool",
                             "Restore the original CV positions, or exit if no drag is active.", {}, 2});
            return;
        }
        if (!st.extension && st.mode == CurveToolMode::Primitive) {
            hints.push_back({"curve.primitive.apply", "scene3d.tool.key.enter", {}, "Apply Primitive", "Tool",
                             "Create the origin-centered primitive and exit.", {}, 0});
            hints.push_back({"curve.primitive.cancel", "scene3d.tool.key.escape", {}, "Cancel Primitive", "Tool",
                             "Discard the primitive preview and exit.", {}, 1});
            return;
        }
        hints.push_back({"curve.gridSnap", "scene3d.tool.key.x", {}, "Snap Grid", "Tool",
                         "Hold to snap curve points to the grid.", "X + LMB", 5});
        hints.push_back({"curve.pointSnap", "scene3d.tool.key.v", {}, "Snap Scene Point", "Tool",
                         "Hold to snap curve points to scene points.", "V + LMB", 6});
        hints.push_back({"curve.curveSnap", "scene3d.tool.key.c", {}, "Snap Curve", "Tool",
                         "Hold to snap curve points along another curve.", "C + LMB", 7});
        hints.push_back({"curve.place", {}, {}, "Place Point", "Mouse",
                         "Place a curve control point.", "LMB", 0});
        if (!st.extension) {
            hints.push_back({"curve.close", {}, {}, "Close Curve", "Mouse",
                             "Click the pulsing first point to create a closed curve and exit.", "LMB", 1});
        }
        hints.push_back({"curve.commit", "scene3d.tool.key.enter", {},
                         st.extension ? "Apply Extension" : "Commit Curve", "Tool",
                         st.extension ? "Add the placed points to the curve." : "Create the curve from placed points.", {}, 2});
        hints.push_back({"curve.cancel", "scene3d.tool.key.escape", {}, "Cancel Curve", "Tool",
                         "Discard the pending curve.", {}, 3});
    };

    spec.queryDebugStateJson = [](const CurveToolState& st) -> std::string {
        return Json::Object({
            {"operation", Json(st.editing ? "Edit" : "Create")},
            {"mode", Json(st.mode == CurveToolMode::Primitive ? "Primitive" : "Draw")},
            {"extending", Json(st.extension.has_value())},
            {"dragging", Json(st.isDragging)},
            {"pendingPointCount", Json(static_cast<int64_t>(st.pendingPoints.size()))},
            {"hoverCurveId", Json(st.hoverCurveId)},
            {"hoverPoint", Json(static_cast<int64_t>(st.hoverPoint))},
        }).Dump();
    };

    return tools.RegisterTool(host, std::move(spec), outError);
}

} // namespace clay::curves
