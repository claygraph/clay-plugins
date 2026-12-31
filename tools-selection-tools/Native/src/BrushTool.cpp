#include "BrushTool.h"

#include "MeshTopologyUtil.h"
#include "SelectionCommands.h"
#include "SelectionStateUtil.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <set>
#include <string>
#include <string_view>
#include <unordered_set>
#include <vector>

namespace clay::selection_tools {

using clay::ext::BBox3;
using clay::ext::BrushToolHost;
using clay::ext::Curves;
using clay::ext::HotkeyHintSpec;
using clay::ext::HostContext;
using clay::ext::Json;
using clay::ext::Mat4;
using clay::ext::MeshEdit;
using clay::ext::MeshEditSession;
using clay::ext::Ray;
using clay::ext::Scene;
using clay::ext::Selection;
using clay::ext::SelectionPickHit;
using clay::ext::Spatial;
using clay::ext::SpatialBvh;
using clay::ext::SpatialHit;
using clay::ext::ToolHost;
using clay::ext::ToolOptionValue;
using clay::ext::ToolRaycastHit;
using clay::ext::ToolsRegistry;
using clay::ext::UiBuilder;
using clay::ext::Vec2;
using clay::ext::Vec3;
using clay::ext::ViewportToolSpec;

namespace {

enum class BrushSelectMode : int32_t {
    Surface = 0,
    Screen = 1,
};

constexpr float kMinScreenBrushSize = 5.0f;
constexpr float kMaxScreenBrushSize = 600.0f;
constexpr float kDefaultScreenBrushSize = 30.0f;

constexpr float kFallbackSurfaceDefaultRadius = 0.1f;
constexpr float kFallbackSurfaceMinRadius = 0.001f;
constexpr float kFallbackSurfaceMaxRadius = 100.0f;
constexpr float kFallbackSurfaceAdjustSensitivity = 0.005f;

struct SurfaceBrushSizing {
    float defaultRadius = kFallbackSurfaceDefaultRadius;
    float minRadius = kFallbackSurfaceMinRadius;
    float maxRadius = kFallbackSurfaceMaxRadius;
    float dragSpeed = kFallbackSurfaceAdjustSensitivity;
};

struct BrushToolState {
    BrushSelectMode mode = BrushSelectMode::Surface;
    float cachedScreenBrushSize = kDefaultScreenBrushSize;
    float cachedDefaultScreenBrushSize = 50.0f;

    float surfaceRadius = kFallbackSurfaceDefaultRadius;
    float surfaceDefaultRadius = kFallbackSurfaceDefaultRadius;
    float surfaceMinRadius = kFallbackSurfaceMinRadius;
    float surfaceMaxRadius = kFallbackSurfaceMaxRadius;
    float surfaceDragSpeed = kFallbackSurfaceAdjustSensitivity;
    bool hasSurfaceSizingContext = false;
    std::string surfaceSizingObjectPath;
    double surfaceSizingMetersPerUnit = 0.0;

    bool isBrushing = false;
    Vec2 lastCursorScreen{};
    bool hasLastCursor = false;

    std::string strokeObjectId;
    ClaySelectionMode strokeMode = CLAY_SELECT_FACE;
    bool strokeIsCurve = false;
    clay::ext::SelectionSnapshot strokeBeforeSnap;
    SelectionSnapshotData strokeBefore;
    std::unordered_set<uint32_t> strokeInvertedIds;

    // Cached mesh data for the active Surface-mode stroke (cleared on release).
    MeshTopologyCache strokeTopo;
    Mat4 strokeWorld = Mat4::Identity();
    Mat4 strokeInvWorld = Mat4::Identity();
    SpatialBvh strokeBvh;

    BrushToolState() {
        const SelectionToolsHotState hot = GetSelectionToolsHotState();
        mode = (hot.brushMode == 1) ? BrushSelectMode::Screen : BrushSelectMode::Surface;
        cachedScreenBrushSize = hot.brushScreenSize;
        surfaceRadius = hot.brushSurfaceRadius;
    }

    void SyncToHotState() const noexcept {
        SelectionToolsHotState hot;
        hot.brushMode = (mode == BrushSelectMode::Screen) ? 1 : 0;
        hot.brushScreenSize = cachedScreenBrushSize;
        hot.brushSurfaceRadius = surfaceRadius;
        SetSelectionToolsHotState(hot);
    }

    void ClearStrokeCache() noexcept {
        strokeBvh.Release();
        strokeTopo = MeshTopologyCache{};
        strokeObjectId.clear();
        strokeInvertedIds.clear();
        strokeBeforeSnap.Reset();
    }
};

double StageMetersPerUnit(const Scene& scene) noexcept {
    double metersPerUnit = 0.01;
    if (scene) {
        if (auto settings = scene.GetStageSettings()) {
            metersPerUnit = settings->metersPerUnit;
        }
    }
    if (!std::isfinite(metersPerUnit) || metersPerUnit <= 0.0)
        metersPerUnit = 0.01;
    return metersPerUnit;
}

float StageUnitsFromMeters(double metersPerUnit, double meters) noexcept {
    return static_cast<float>(meters / metersPerUnit);
}

float ActiveMeshWorldReferenceLength(const Scene& scene,
                                     const std::string& activeObj,
                                     double metersPerUnit) {
    if (scene && !activeObj.empty()) {
        auto rev = scene.GetPrimRevision(nullptr, activeObj.c_str());
        if (rev && rev->isMesh) {
            if (auto bounds = scene.GetBounds(nullptr, activeObj.c_str(), true, false);
                bounds && bounds->IsValid()) {
                const float diameter = (bounds->max - bounds->min).Length();
                if (std::isfinite(diameter) && diameter > 1e-6f)
                    return diameter;
            }
        }
    }
    const float oneMeter = StageUnitsFromMeters(metersPerUnit, 1.0);
    return (std::isfinite(oneMeter) && oneMeter > 1e-6f) ? oneMeter : 1.0f;
}

float ComputeBrushWorldDefaultForCamera(const BBox3& bounds,
                                        const ClayViewportCamera& camera) noexcept {
    if (camera.viewport_width <= 0.0f || camera.viewport_height <= 0.0f)
        return 0.0f;
    const Vec3 camPos(camera.camera_position);
    const Vec3 camFwd(camera.camera_forward);
    const Vec3 center = bounds.IsValid()
        ? ((bounds.min + bounds.max) * 0.5f)
        : (camPos + camFwd);

    float halfHeight = 0.0f;
    if (camera.is_orthographic != CLAY_FALSE) {
        if (!std::isfinite(camera.ortho_height) || camera.ortho_height <= 0.0f)
            return 0.0f;
        halfHeight = camera.ortho_height * 0.5f;
    } else {
        if (!std::isfinite(camera.fov_y_radians) || camera.fov_y_radians <= 0.0f ||
            camera.fov_y_radians >= clay::ext::kPi) {
            return 0.0f;
        }
        const float fwdLen = camFwd.Length();
        if (!std::isfinite(fwdLen) || fwdLen <= 1e-6f)
            return 0.0f;
        const float depth = (center - camPos).Dot(camFwd / fwdLen);
        if (!std::isfinite(depth) || depth <= 0.0f)
            return 0.0f;
        halfHeight = depth * std::tan(camera.fov_y_radians * 0.5f);
    }

    const float units = 2.0f * halfHeight / camera.viewport_height;
    if (!std::isfinite(units) || units <= 0.0f)
        return 0.0f;

    const float extent = std::min(camera.viewport_width, camera.viewport_height);
    const float diaPx = bounds.IsValid() ? ((bounds.max - bounds.min).Length() / units) : 0.0f;
    const float desired = (std::isfinite(diaPx) && diaPx > 0.0f)
        ? (diaPx * 0.06f)
        : (extent * 0.05f);
    const float pixels = (std::isfinite(desired) && desired > 0.0f)
        ? std::clamp(desired, 24.0f, 96.0f)
        : 50.0f;
    return pixels * units;
}

SurfaceBrushSizing BuildSurfaceBrushSizing(const Scene& scene,
                                           const std::string& activeObj,
                                           double metersPerUnit,
                                           float initialRadius) {
    SurfaceBrushSizing sizing;
    const float referenceLength = ActiveMeshWorldReferenceLength(scene, activeObj, metersPerUnit);
    const float oneTenthMillimeter = StageUnitsFromMeters(metersPerUnit, 0.0001);
    const float oneMeter = StageUnitsFromMeters(metersPerUnit, 1.0);

    sizing.minRadius = std::max({
        kFallbackSurfaceMinRadius,
        referenceLength * 0.0001f,
        oneTenthMillimeter,
    });
    sizing.defaultRadius = std::clamp(
        referenceLength * 0.05f,
        sizing.minRadius * 4.0f,
        std::numeric_limits<float>::max());
    if (std::isfinite(initialRadius) && initialRadius > 0.0f) {
        sizing.defaultRadius = initialRadius;
        sizing.minRadius = std::min(sizing.minRadius, initialRadius * 0.25f);
    }
    sizing.maxRadius = std::max({
        kFallbackSurfaceMaxRadius,
        referenceLength,
        sizing.defaultRadius * 8.0f,
        oneMeter,
    });
    sizing.defaultRadius = std::clamp(sizing.defaultRadius, sizing.minRadius, sizing.maxRadius);
    sizing.dragSpeed = std::max({
        sizing.minRadius,
        sizing.defaultRadius * 0.01f,
        referenceLength * 0.0005f,
    });
    return sizing;
}

void SyncScreenSizeCacheFromHost(BrushToolState& state, const ToolHost& toolHost) noexcept {
    if (const BrushToolHost brushHost = toolHost.Brush()) {
        const float liveSize = brushHost.GetBrushSize();
        if (std::isfinite(liveSize) && liveSize > 0.0f)
            state.cachedScreenBrushSize = liveSize;
        const float defSize = brushHost.GetDefaultBrushSize();
        if (std::isfinite(defSize) && defSize > 0.0f)
            state.cachedDefaultScreenBrushSize = defSize;
    }
}

void RefreshSurfaceBrushSizing(const HostContext& host,
                               BrushToolState& state,
                               const ToolHost& toolHost) {
    SyncScreenSizeCacheFromHost(state, toolHost);

    const Selection selection(host);
    const Scene scene(host);
    const BrushToolHost brushHost = toolHost.Brush();
    if (!selection || !scene) {
        state.surfaceDefaultRadius = kFallbackSurfaceDefaultRadius;
        state.surfaceMinRadius = kFallbackSurfaceMinRadius;
        state.surfaceMaxRadius = kFallbackSurfaceMaxRadius;
        state.surfaceDragSpeed = kFallbackSurfaceAdjustSensitivity;
        state.surfaceRadius = std::clamp(
            state.surfaceRadius, state.surfaceMinRadius, state.surfaceMaxRadius);
        state.hasSurfaceSizingContext = false;
        state.surfaceSizingObjectPath.clear();
        state.surfaceSizingMetersPerUnit = 0.0;
        return;
    }

    const std::string activeObj = selection.ActiveObject();
    std::string activeMeshPath;
    if (!activeObj.empty()) {
        if (auto rev = scene.GetPrimRevision(nullptr, activeObj.c_str()); rev && rev->isMesh)
            activeMeshPath = activeObj;
    }
    const double metersPerUnit = StageMetersPerUnit(scene);
    const bool contextChanged =
        !state.hasSurfaceSizingContext ||
        activeMeshPath != state.surfaceSizingObjectPath ||
        std::abs(metersPerUnit - state.surfaceSizingMetersPerUnit) > 1e-9;

    const float hostDefaultWorldRadius =
        brushHost ? brushHost.GetDefaultBrushWorldRadius() : 0.0f;
    const bool hostHasInitialBrushSize =
        std::isfinite(hostDefaultWorldRadius) && hostDefaultWorldRadius > 0.0f;

    float defaultRadius = state.surfaceDefaultRadius;
    if (contextChanged) {
        defaultRadius = hostDefaultWorldRadius;
        if (state.hasSurfaceSizingContext) {
            // A different mesh needs its own view-relative default so the brush
            // matches the newly selected target's scale and view depth.
            defaultRadius = 0.0f;
            ClayViewportPresentationState pres{};
            if (!activeMeshPath.empty() && toolHost.GetViewportPresentationState(pres)) {
                if (auto bounds = scene.GetBounds(nullptr, activeMeshPath.c_str(), true, false);
                    bounds && bounds->IsValid()) {
                    defaultRadius = ComputeBrushWorldDefaultForCamera(*bounds, pres.camera);
                }
            }
        }
    }

    const SurfaceBrushSizing sizing =
        BuildSurfaceBrushSizing(scene, activeMeshPath, metersPerUnit, defaultRadius);

    state.surfaceDefaultRadius = sizing.defaultRadius;
    state.surfaceMinRadius = sizing.minRadius;
    state.surfaceMaxRadius = sizing.maxRadius;
    state.surfaceDragSpeed = sizing.dragSpeed;

    if (contextChanged) {
        state.surfaceRadius = state.surfaceDefaultRadius;
        state.hasSurfaceSizingContext =
            hostHasInitialBrushSize || (std::isfinite(defaultRadius) && defaultRadius > 0.0f);
        state.surfaceSizingObjectPath = activeMeshPath;
        state.surfaceSizingMetersPerUnit = metersPerUnit;
    } else {
        state.surfaceRadius = std::clamp(
            state.surfaceRadius, state.surfaceMinRadius, state.surfaceMaxRadius);
    }
    state.SyncToHotState();
}

SelectionBehavior BrushStrokeBehavior(uint32_t modifiers, bool allowReplace) noexcept {
    SelectionBehavior behavior = SelectionBehavior::FromModifiers(modifiers);
    if (!allowReplace && behavior.IsReplace()) {
        behavior.add = true;
    }
    return behavior;
}

bool SurfaceBrushTouchesEdge(Vec3 center, Vec3 a, Vec3 b, double radiusSq) noexcept {
    const double abx = static_cast<double>(b.x) - a.x;
    const double aby = static_cast<double>(b.y) - a.y;
    const double abz = static_cast<double>(b.z) - a.z;
    const double apx = static_cast<double>(center.x) - a.x;
    const double apy = static_cast<double>(center.y) - a.y;
    const double apz = static_cast<double>(center.z) - a.z;
    const double lenSq = abx * abx + aby * aby + abz * abz;
    double t = 0.0;
    if (lenSq > 1e-18) {
        t = std::clamp((apx * abx + apy * aby + apz * abz) / lenSq, 0.0, 1.0);
    }
    const double dx = apx - abx * t;
    const double dy = apy - aby * t;
    const double dz = apz - abz * t;
    return (dx * dx + dy * dy + dz * dz) <= radiusSq;
}

bool RaycastStrokeMesh(const BrushToolState& state,
                       const ClayToolPointerEvent& ev,
                       const ToolHost& toolHost,
                       Vec3& outWorldHit,
                       int& outStartDenseFace) {
    outStartDenseFace = kNoDenseIndex;
    if (!state.strokeBvh || !state.strokeTopo.IsValid())
        return false;

    Ray worldRay;
    if (ev.has_ray != CLAY_FALSE) {
        worldRay = Ray{Vec3(ev.ray.origin), Vec3(ev.ray.direction)};
    } else if (!toolHost.ScreenToRay(ev.camera, ev.screen_pos.x, ev.screen_pos.y, worldRay)) {
        return false;
    }
    const Vec3 localOrigin = state.strokeInvWorld.TransformPoint(worldRay.origin);
    const Vec3 localDir = state.strokeInvWorld.TransformVector(worldRay.direction).Normalized();
    if (localDir.LengthSq() <= 1e-12f)
        return false;

    auto hitRes = state.strokeBvh.Raycast(Ray{localOrigin, localDir});
    if (!hitRes || !hitRes->hit)
        return false;

    if (hitRes->faceId != CLAY_INVALID_INDEX) {
        if (auto df = state.strokeTopo.DenseFace(hitRes->faceId))
            outStartDenseFace = *df;
    }
    if (outStartDenseFace == kNoDenseIndex && hitRes->faceIndex >= 0 &&
        static_cast<size_t>(hitRes->faceIndex) < state.strokeTopo.FaceCount()) {
        outStartDenseFace = hitRes->faceIndex;
    }
    if (outStartDenseFace == kNoDenseIndex)
        return false;

    outWorldHit = state.strokeWorld.TransformPoint(hitRes->point);
    return true;
}

std::vector<uint32_t> CollectSurfaceMeshComponents(const BrushToolState& state,
                                                   Vec3 worldHit,
                                                   int startDenseFace,
                                                   float worldRadius) {
    std::vector<uint32_t> out;
    if (!state.strokeTopo.IsValid() || startDenseFace < 0 ||
        static_cast<size_t>(startDenseFace) >= state.strokeTopo.FaceCount()) {
        return out;
    }
    if (!std::isfinite(worldRadius) || worldRadius <= 0.0f)
        return out;

    const float inclusiveRadius =
        std::nextafter(worldRadius, std::numeric_limits<float>::infinity());
    const double brushLimit = std::isfinite(inclusiveRadius) ? inclusiveRadius : worldRadius;
    const double brushLimitSq = brushLimit * brushLimit;

    std::vector<uint8_t> faceVisited(state.strokeTopo.FaceCount(), 0u);
    std::vector<uint8_t> edgeVisited(state.strokeTopo.EdgeCount(), 0u);
    std::vector<int> brushFaces;
    brushFaces.reserve(64u);

    auto enqueueFace = [&](int denseFace) {
        if (denseFace < 0 || static_cast<size_t>(denseFace) >= faceVisited.size() ||
            faceVisited[static_cast<size_t>(denseFace)]) {
            return;
        }
        faceVisited[static_cast<size_t>(denseFace)] = 1u;
        brushFaces.push_back(denseFace);
    };

    enqueueFace(startDenseFace);
    for (size_t cursor = 0u; cursor < brushFaces.size(); ++cursor) {
        const int face = brushFaces[cursor];
        if (state.strokeMode == CLAY_SELECT_FACE) {
            const uint32_t fid = state.strokeTopo.FaceIdAt(face);
            if (fid != CLAY_INVALID_INDEX)
                out.push_back(fid);
        }

        for (int edge : state.strokeTopo.FaceEdgesDense(face)) {
            if (edge < 0 || static_cast<size_t>(edge) >= edgeVisited.size() ||
                edgeVisited[static_cast<size_t>(edge)]) {
                continue;
            }
            edgeVisited[static_cast<size_t>(edge)] = 1u;

            const auto verts = state.strokeTopo.EdgeVerticesDense(edge);
            Vec3 localA, localB;
            if (!verts ||
                !state.strokeTopo.TryVertexPosition(verts->first, localA) ||
                !state.strokeTopo.TryVertexPosition(verts->second, localB)) {
                continue;
            }
            const Vec3 worldA = state.strokeWorld.TransformPoint(localA);
            const Vec3 worldB = state.strokeWorld.TransformPoint(localB);
            if (!SurfaceBrushTouchesEdge(worldHit, worldA, worldB, brushLimitSq))
                continue;

            if (state.strokeMode == CLAY_SELECT_EDGE) {
                const uint32_t eid = state.strokeTopo.EdgeIdAt(edge);
                if (eid != CLAY_INVALID_INDEX)
                    out.push_back(eid);
            }
            for (int neighbor : state.strokeTopo.EdgeFacesDense(edge))
                enqueueFace(neighbor);
        }
    }

    if (state.strokeMode == CLAY_SELECT_VERTEX) {
        std::vector<uint8_t> vertVisited(state.strokeTopo.VertexCount(), 0u);
        std::vector<int> brushVertices;
        for (int face : brushFaces) {
            for (int v : state.strokeTopo.FaceVerticesDense(face)) {
                if (v < 0 || static_cast<size_t>(v) >= vertVisited.size() ||
                    vertVisited[static_cast<size_t>(v)]) {
                    continue;
                }
                vertVisited[static_cast<size_t>(v)] = 1u;
                brushVertices.push_back(v);
            }
        }
        std::sort(brushVertices.begin(), brushVertices.end());
        out.reserve(brushVertices.size());
        for (int v : brushVertices) {
            Vec3 localP;
            if (!state.strokeTopo.TryVertexPosition(v, localP))
                continue;
            const Vec3 worldP = state.strokeWorld.TransformPoint(localP);
            const double dx = static_cast<double>(worldP.x) - worldHit.x;
            const double dy = static_cast<double>(worldP.y) - worldHit.y;
            const double dz = static_cast<double>(worldP.z) - worldHit.z;
            if (dx * dx + dy * dy + dz * dz <= brushLimitSq) {
                const uint32_t vid = state.strokeTopo.VertexIdAt(v);
                if (vid != CLAY_INVALID_INDEX)
                    out.push_back(vid);
            }
        }
    }

    return out;
}

void ApplyLiveBrushStamp(const HostContext& host,
                         BrushToolState& state,
                         const ClayToolPointerEvent& ev,
                         const ToolHost& toolHost,
                         Vec2 screenPos,
                         bool allowReplace) {
    const Selection selection(host);
    const Scene scene(host);
    const Curves curves(host);
    if (!selection || state.strokeObjectId.empty())
        return;

    const SelectionBehavior behavior = BrushStrokeBehavior(ev.modifiers, allowReplace);
    const BrushToolHost brushHost = toolHost.Brush();
    const float liveScreenSize = (brushHost && brushHost.GetBrushSize() > 0.0f)
        ? brushHost.GetBrushSize()
        : state.cachedScreenBrushSize;

    std::vector<uint32_t> hitIds;
    if (state.strokeIsCurve && state.strokeMode == CLAY_SELECT_VERTEX) {
        const Vec2 localCenter{screenPos.x - ev.camera.viewport_x, screenPos.y - ev.camera.viewport_y};
        hitIds = PickCurveControlPointsInCircle(
            scene, curves, state.strokeObjectId, ev.camera, localCenter, liveScreenSize);
    } else if (state.mode == BrushSelectMode::Surface &&
               state.strokeTopo.IsValid() && state.strokeBvh) {
        ClayToolPointerEvent stampEv = ev;
        if (std::fabs(screenPos.x - ev.screen_pos.x) > 1e-3f ||
            std::fabs(screenPos.y - ev.screen_pos.y) > 1e-3f) {
            stampEv.screen_pos = screenPos;
            stampEv.viewport_pos = {
                screenPos.x - ev.camera.viewport_x,
                screenPos.y - ev.camera.viewport_y,
            };
            stampEv.has_ray = CLAY_FALSE;
        }
        Vec3 worldHit;
        int startDenseFace = kNoDenseIndex;
        if (RaycastStrokeMesh(state, stampEv, toolHost, worldHit, startDenseFace)) {
            hitIds = CollectSurfaceMeshComponents(state, worldHit, startDenseFace, state.surfaceRadius);
        }
    } else {
        const std::vector<SelectionPickHit> hits = selection.PickBrushRadius(
            ev.camera, screenPos, liveScreenSize, PickMaskForMode(state.strokeMode));
        for (const auto& h : hits) {
            if (!h.hit || h.elementId == CLAY_INVALID_INDEX)
                continue;
            if (!h.primPath.empty() && h.primPath != state.strokeObjectId)
                continue;
            hitIds.push_back(h.elementId);
        }
    }

    if (behavior.IsReplace() && allowReplace) {
        selection.SetSelectedComponents(
            state.strokeMode, {}, CLAY_SEL_OP_REPLACE, state.strokeObjectId.c_str());
        if (hitIds.empty())
            return;
        selection.SetSelectedComponents(
            state.strokeMode, hitIds, CLAY_SEL_OP_ADD, state.strokeObjectId.c_str());
        return;
    }

    if (hitIds.empty())
        return;

    if (behavior.invert) {
        std::vector<uint32_t> firstVisit;
        firstVisit.reserve(hitIds.size());
        for (uint32_t id : hitIds) {
            if (id != CLAY_INVALID_INDEX && state.strokeInvertedIds.insert(id).second)
                firstVisit.push_back(id);
        }
        if (firstVisit.empty())
            return;
        selection.SetSelectedComponents(
            state.strokeMode, firstVisit, CLAY_SEL_OP_TOGGLE, state.strokeObjectId.c_str());
        return;
    }

    const ClaySelectionOp op = behavior.subtract ? CLAY_SEL_OP_REMOVE : CLAY_SEL_OP_ADD;
    selection.SetSelectedComponents(
        state.strokeMode, hitIds, op, state.strokeObjectId.c_str());
}

void FinalizeBrushStroke(const HostContext& host,
                         BrushToolState& state,
                         const ToolHost& toolHost) {
    const Selection selection(host);
    if (!selection) {
        toolHost.SetHasSelectionPreview(false);
        state.ClearStrokeCache();
        return;
    }

    const SelectionSnapshotData after = CaptureSelectionSnapshot(selection);
    const bool changed = SelectionSnapshotsDiffer(state.strokeBefore, after);

    // Keep live-preview status deferral active across CommitSelectionChange so
    // the temporary before-state restoration inside SelCommitSelectionChange
    // does not emit intermediate status entries; selection.setState emits once.
    if (changed) {
        if (state.strokeBeforeSnap.Valid()) {
            selection.CommitSelectionChange(state.strokeBeforeSnap, "Brush Select");
            state.strokeBeforeSnap.Release();
        }
        toolHost.SetHasSelectionPreview(false);
    } else {
        state.strokeBeforeSnap.Reset();
        toolHost.SetHasSelectionPreview(false);
        const std::string status = FormatSelectionStatusEmptyAware(after);
        toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_INFO);
    }

    state.ClearStrokeCache();
}

void UpdateBrushHover(const HostContext& host,
                      const ClayToolPointerEvent& ev,
                      const ToolHost& toolHost) {
    const Selection selection(host);
    const Scene scene(host);
    const Curves curves(host);
    if (!selection)
        return;

    const ClaySelectionMode mode = NormalizePrimarySelectionMode(selection.Mode());
    if (mode == CLAY_SELECT_OBJECT) {
        selection.ClearHover();
        return;
    }

    const std::string activeObj = selection.ActiveObject();
    if (activeObj.empty()) {
        selection.ClearHover();
        return;
    }

    if (mode == CLAY_SELECT_VERTEX && IsCurvePrim(curves, activeObj)) {
        uint32_t cvId = 0;
        if (PickCurveControlPointAt(scene, curves, activeObj, ev.camera,
                                    Vec2(ev.viewport_pos), 14.0f, cvId)) {
            selection.SetHoverComponent(CLAY_SELECT_VERTEX, cvId, activeObj.c_str());
        } else {
            selection.ClearHover();
        }
        return;
    }

    bool respectBackface = true;
    ClayViewportPresentationState pres{};
    if (toolHost.GetViewportPresentationState(pres))
        respectBackface = (pres.wireframe == CLAY_FALSE);

    SelectionPickHit hit;
    if (selection.PickPoint(ev.camera, ev.screen_pos.x, ev.screen_pos.y,
                            PickMaskForMode(mode), hit, respectBackface) &&
        hit.hit && hit.elementId != CLAY_INVALID_INDEX &&
        (hit.primPath.empty() || hit.primPath == activeObj)) {
        selection.SetHoverComponent(mode, hit.elementId, activeObj.c_str());
    } else {
        selection.ClearHover();
    }
}

bool HandleBrushResizeEvent(const HostContext& host,
                            BrushToolState& state,
                            const ClayToolPointerEvent& ev,
                            const ToolHost& toolHost) {
    const BrushToolHost brushHost = toolHost.Brush();
    if (!brushHost || !brushHost.IsBrushResizing())
        return false;

    if (state.mode == BrushSelectMode::Surface) {
        RefreshSurfaceBrushSizing(host, state, toolHost);
        if (brushHost.HandleBrushResize(ev, &state.surfaceRadius,
                                        state.surfaceMinRadius, state.surfaceMaxRadius, true)) {
            state.lastCursorScreen = brushHost.GetBrushResizeAnchor();
            state.SyncToHotState();
            return true;
        }
        return false;
    }

    if (brushHost.HandleBrushResize(ev, nullptr, 0.0f, 0.0f, false)) {
        state.lastCursorScreen = brushHost.GetBrushResizeAnchor();
        SyncScreenSizeCacheFromHost(state, toolHost);
        state.SyncToHotState();
        return true;
    }
    return false;
}

} // namespace

bool RegisterBrushTool(const HostContext& host,
                       ToolsRegistry& toolsRegistry,
                       std::string& error) {
    ViewportToolSpec<BrushToolState> spec;
    spec.toolId = "brush";
    spec.displayName = "Brush";
    spec.category = "Selection";
    spec.domainId = "scene3d";
    spec.order = 2;
    spec.flags = CLAY_TOOL_FLAG_REQUIRES_OBJECT |
                 CLAY_TOOL_FLAG_BRUSH |
                 CLAY_TOOL_FLAG_USES_BRUSH_RESIZE;
    spec.contextualHelpBody =
        "Paint over mesh components to select them. Shift adds, Ctrl removes, "
        "and Ctrl+Shift inverts.";

    spec.onActivate = [host](BrushToolState& state, const ToolHost& toolHost) {
        state.isBrushing = false;
        state.hasLastCursor = false;
        state.ClearStrokeCache();
        toolHost.SetWantsPointerCapture(false);
        toolHost.SetHasSelectionPreview(false);

        ClayViewportPresentationState pres{};
        if (toolHost.GetViewportPresentationState(pres))
            UpdateLastActiveViewportCamera(pres.camera);

        RefreshSurfaceBrushSizing(host, state, toolHost);

        const Selection selection(host);
        if (selection) {
            const std::string activeObj = selection.ActiveObject();
            if (NormalizePrimarySelectionMode(selection.Mode()) == CLAY_SELECT_OBJECT &&
                !activeObj.empty()) {
                selection.SetMode(CLAY_SELECT_FACE, activeObj.c_str());
            }
        }

        if (const BrushToolHost brushHost = toolHost.Brush()) {
            brushHost.SetBrushPreviewVisible(state.mode == BrushSelectMode::Surface);
        }
    };

    spec.onUpdate = [host](BrushToolState& state, const ToolHost& toolHost) {
        RefreshSurfaceBrushSizing(host, state, toolHost);
    };

    spec.onSceneWillChange = [](BrushToolState& state) {
        state.isBrushing = false;
        state.hasLastCursor = false;
        state.hasSurfaceSizingContext = false;
        state.surfaceSizingObjectPath.clear();
        state.surfaceSizingMetersPerUnit = 0.0;
        state.ClearStrokeCache();
    };

    spec.onDeactivate = [host](BrushToolState& state, const ToolHost& toolHost) {
        state.isBrushing = false;
        state.hasLastCursor = false;
        state.ClearStrokeCache();
        toolHost.SetWantsPointerCapture(false);
        toolHost.SetHasSelectionPreview(false);
        if (const BrushToolHost brushHost = toolHost.Brush())
            brushHost.SetBrushPreviewVisible(false);
        const Selection selection(host);
        if (selection)
            selection.ClearHover();
    };

    spec.onCancelSelectionGesture = [host](BrushToolState& state, const ToolHost& toolHost) {
        state.isBrushing = false;
        state.ClearStrokeCache();
        toolHost.SetWantsPointerCapture(false);
        toolHost.SetHasSelectionPreview(false);
        const Selection selection(host);
        if (selection)
            selection.ClearHover();
    };

    spec.onPointerDown = [host](BrushToolState& state,
                                const ClayToolPointerEvent& ev,
                                const ToolHost& toolHost) -> bool {
        UpdateLastActiveViewportCamera(ev.camera);
        if (ev.button != CLAY_MOUSE_LEFT)
            return false;

        const BrushToolHost brushHost = toolHost.Brush();
        if (brushHost && brushHost.IsBrushResizing())
            return true;

        const Selection selection(host);
        const Scene scene(host);
        const Curves curves(host);
        const MeshEdit meshEdit(host);
        const Spatial spatial(host);
        if (!selection)
            return false;

        const ClaySelectionMode selMode = NormalizePrimarySelectionMode(selection.Mode());
        if (selMode == CLAY_SELECT_OBJECT)
            return false;

        const std::string activeObj = selection.ActiveObject();
        if (activeObj.empty())
            return false;

        if (state.mode == BrushSelectMode::Surface) {
            RefreshSurfaceBrushSizing(host, state, toolHost);
            if (brushHost)
                brushHost.UpdateBrushHit(ev.screen_pos.x, ev.screen_pos.y);
        }

        state.ClearStrokeCache();
        state.isBrushing = true;
        state.strokeObjectId = activeObj;
        state.strokeMode = selMode;
        state.strokeIsCurve = (selMode == CLAY_SELECT_VERTEX) && IsCurvePrim(curves, activeObj);
        state.lastCursorScreen = Vec2(ev.screen_pos);
        state.hasLastCursor = true;

        toolHost.SetHasSelectionPreview(true);
        toolHost.SetWantsPointerCapture(true);
        selection.ClearHover();

        state.strokeBefore = CaptureSelectionSnapshot(selection);
        state.strokeBeforeSnap = selection.CaptureSnapshot();

        if (!state.strokeIsCurve && state.mode == BrushSelectMode::Surface) {
            if (scene) {
                if (auto w = scene.GetWorldMatrix(nullptr, activeObj.c_str())) {
                    state.strokeWorld = *w;
                    Mat4 inv;
                    state.strokeInvWorld = w->TryInverse(inv) ? inv : Mat4::Identity();
                }
            }
            if (meshEdit) {
                if (auto sess = meshEdit.BeginEdit(
                        activeObj.c_str(), "BrushSelectTopology",
                        CLAY_MESH_EDIT_INTENT_GENERIC, CLAY_MESH_RENDER_NONE)) {
                    state.strokeTopo.Load(*sess);
                    sess->Cancel();
                }
            }
            if (spatial) {
                if (auto bvh = spatial.AcquireBvh(nullptr, activeObj.c_str(),
                                                  CLAY_SPATIAL_EVALUATED, false)) {
                    state.strokeBvh = std::move(*bvh);
                }
            }
        }

        ApplyLiveBrushStamp(host, state, ev, toolHost, Vec2(ev.screen_pos), /*allowReplace=*/true);
        return true;
    };

    spec.onPointerMove = [host](BrushToolState& state,
                                const ClayToolPointerEvent& ev,
                                const ToolHost& toolHost) -> bool {
        UpdateLastActiveViewportCamera(ev.camera);
        if (HandleBrushResizeEvent(host, state, ev, toolHost))
            return true;

        if (state.mode == BrushSelectMode::Surface) {
            RefreshSurfaceBrushSizing(host, state, toolHost);
            if (const BrushToolHost brushHost = toolHost.Brush())
                brushHost.UpdateBrushHit(ev.screen_pos.x, ev.screen_pos.y);
        }

        if (state.isBrushing) {
            const Selection selection(host);
            if (selection)
                selection.ClearHover();
            const Vec2 cur(ev.screen_pos);
            if (state.hasLastCursor && clay::ext::Distance(state.lastCursorScreen, cur) > 1e-3f) {
                const float dist = clay::ext::Distance(state.lastCursorScreen, cur);
                const BrushToolHost brushHost = toolHost.Brush();
                const float screenRadius = (brushHost && brushHost.GetBrushSize() > 0.0f)
                    ? brushHost.GetBrushSize()
                    : state.cachedScreenBrushSize;
                const float step = std::max(4.0f, screenRadius * 0.25f);
                const int steps = std::clamp(static_cast<int>(std::ceil(dist / step)), 1, 24);
                for (int i = 1; i <= steps; ++i) {
                    const float t = static_cast<float>(i) / static_cast<float>(steps);
                    const Vec2 pt = clay::ext::Lerp(state.lastCursorScreen, cur, t);
                    ApplyLiveBrushStamp(host, state, ev, toolHost, pt, /*allowReplace=*/false);
                }
            } else {
                ApplyLiveBrushStamp(host, state, ev, toolHost, cur, /*allowReplace=*/false);
            }
            state.lastCursorScreen = cur;
            state.hasLastCursor = true;
            return true;
        }

        state.lastCursorScreen = Vec2(ev.screen_pos);
        state.hasLastCursor = true;
        UpdateBrushHover(host, ev, toolHost);
        return false;
    };

    spec.onPointerUp = [host](BrushToolState& state,
                              const ClayToolPointerEvent& ev,
                              const ToolHost& toolHost) -> bool {
        UpdateLastActiveViewportCamera(ev.camera);
        if (ev.button != CLAY_MOUSE_LEFT)
            return false;

        if (!state.isBrushing)
            return false;

        state.isBrushing = false;
        toolHost.SetWantsPointerCapture(false);
        FinalizeBrushStroke(host, state, toolHost);
        return true;
    };

    spec.collectOptions = [](const BrushToolState& state, std::vector<ToolOptionValue>& out) {
        out.clear();
        ToolOptionValue radiusOpt;
        radiusOpt.id = "brushRadius";
        radiusOpt.label = "Radius";
        radiusOpt.kind = CLAY_TOOL_OPT_FLOAT;
        radiusOpt.optionFlags = CLAY_TOOL_OPT_FLAG_HAS_DEFAULT | CLAY_TOOL_OPT_FLAG_NO_PERSIST;

        if (state.mode == BrushSelectMode::Surface) {
            radiusOpt.floatValue = state.surfaceRadius;
            radiusOpt.minValue = state.surfaceMinRadius;
            radiusOpt.maxValue = state.surfaceMaxRadius;
            radiusOpt.defaultValue = state.surfaceDefaultRadius;
            radiusOpt.dragSpeed = state.surfaceDragSpeed;
            radiusOpt.tooltip =
                "Surface radius in stage units. The initial size follows the selection and "
                "viewport zoom; object and parent scale are respected.";
        } else {
            radiusOpt.floatValue = state.cachedScreenBrushSize;
            radiusOpt.minValue = kMinScreenBrushSize;
            radiusOpt.maxValue = kMaxScreenBrushSize;
            radiusOpt.defaultValue = state.cachedDefaultScreenBrushSize;
            radiusOpt.dragSpeed = 1.0f;
            radiusOpt.tooltip =
                "Screen mode radius in pixels. This stays the same apparent size on screen.";
        }
        out.push_back(std::move(radiusOpt));
    };

    spec.onOptionChanged = [host](BrushToolState& state,
                                  const std::string& optionId,
                                  const ClayToolOptionDesc& val,
                                  const ToolHost& toolHost) {
        if (optionId == "brushMode" || optionId == "mode") {
            BrushSelectMode nextMode = state.mode;
            const std::string_view strVal = val.string_value ? std::string_view(val.string_value) : std::string_view{};
            if (strVal == "Screen") {
                nextMode = BrushSelectMode::Screen;
            } else if (strVal == "Surface") {
                nextMode = BrushSelectMode::Surface;
            } else {
                nextMode = (val.int_value == 1) ? BrushSelectMode::Screen : BrushSelectMode::Surface;
            }
            state.mode = nextMode;
            if (state.mode == BrushSelectMode::Surface) {
                RefreshSurfaceBrushSizing(host, state, toolHost);
            } else {
                SyncScreenSizeCacheFromHost(state, toolHost);
            }
            if (const BrushToolHost brushHost = toolHost.Brush()) {
                brushHost.SetBrushPreviewVisible(state.mode == BrushSelectMode::Surface);
            }
            state.SyncToHotState();
            return;
        }

        if (optionId == "brushRadius") {
            if (state.mode == BrushSelectMode::Surface) {
                RefreshSurfaceBrushSizing(host, state, toolHost);
                if (std::isfinite(val.float_value)) {
                    state.surfaceRadius = std::clamp(
                        val.float_value, state.surfaceMinRadius, state.surfaceMaxRadius);
                }
                state.hasSurfaceSizingContext = true;
            } else {
                if (const BrushToolHost brushHost = toolHost.Brush()) {
                    brushHost.SetBrushSize(val.float_value);
                }
                SyncScreenSizeCacheFromHost(state, toolHost);
            }
            state.SyncToHotState();
        }
    };

    spec.queryDebugStateJson = [](const BrushToolState& state) -> std::string {
        return Json::Object({
            {"hasSelectionPreview", state.isBrushing},
            {"brushMode", state.mode == BrushSelectMode::Screen ? "Screen" : "Surface"},
            {"surfaceRadius", static_cast<double>(state.surfaceRadius)},
        }).Dump();
    };

    spec.onDrawPropertyUi = [host](BrushToolState& state,
                                   const UiBuilder& ui,
                                   const ToolHost& toolHost) -> bool {
        int32_t modeIdx = static_cast<int32_t>(state.mode);
        const std::array<const char*, 2> modes = {"Surface", "Screen"};
        if (ui.Combo("Mode", modeIdx, modes)) {
            state.mode = (modeIdx == 1) ? BrushSelectMode::Screen : BrushSelectMode::Surface;
            if (state.mode == BrushSelectMode::Surface)
                RefreshSurfaceBrushSizing(host, state, toolHost);
            else
                SyncScreenSizeCacheFromHost(state, toolHost);
            if (const BrushToolHost brushHost = toolHost.Brush())
                brushHost.SetBrushPreviewVisible(state.mode == BrushSelectMode::Surface);
            state.SyncToHotState();
        }
        if (state.mode == BrushSelectMode::Surface) {
            RefreshSurfaceBrushSizing(host, state, toolHost);
            if (ui.DragFloat("Radius", state.surfaceRadius, state.surfaceDragSpeed,
                             state.surfaceMinRadius, state.surfaceMaxRadius)) {
                state.hasSurfaceSizingContext = true;
                state.SyncToHotState();
            }
        } else {
            SyncScreenSizeCacheFromHost(state, toolHost);
            float screenSize = state.cachedScreenBrushSize;
            if (ui.DragFloat("Radius", screenSize, 1.0f,
                             kMinScreenBrushSize, kMaxScreenBrushSize)) {
                if (const BrushToolHost brushHost = toolHost.Brush())
                    brushHost.SetBrushSize(screenSize);
                SyncScreenSizeCacheFromHost(state, toolHost);
                state.SyncToHotState();
            }
        }
        return true;
    };

    spec.collectHotkeyHints = [](const BrushToolState&, std::vector<HotkeyHintSpec>& hints) {
        hints.push_back({"brush.add", {}, {}, "Add Stroke", "Selection",
                         "Add brushed components to the selection.", "Shift + LMB Drag", 2});
        hints.push_back({"brush.remove", {}, {}, "Remove Stroke", "Selection",
                         "Remove brushed components from the selection.", "Ctrl + LMB Drag", 3});
        hints.push_back({"brush.invert", {}, {}, "Invert Stroke", "Selection",
                         "Toggle brushed components in the selection.", "Ctrl + Shift + LMB Drag", 4});
    };

    return toolsRegistry.RegisterTool(host, std::move(spec), error);
}

} // namespace clay::selection_tools
