#include "M2Common.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace clay::mesh_modeling::m2 {
namespace {

constexpr float kAutoWeldPixels = 12.0f;
constexpr float kHandleGrabPixels = 10.0f;
constexpr float kCloseLoopPixels = 14.0f;
constexpr float kSnapTargetMatchTolSq = 1e-6f;

enum class PolySnapHold {
    None,
    Grid,
    Point,
    Curve
};

struct PolyPlacedPoint {
    Vec3 worldPos{};
    uint32_t targetVertexId = kInvalidId;
    bool hasTargetVertex() const noexcept { return targetVertexId != kInvalidId; }
};

struct PolyToolState {
    bool active = false;
    bool createNewObject = false;

    std::string targetMeshPath;
    M2MeshSnapshot targetMesh;

    std::vector<PolyPlacedPoint> points;
    bool hasHover = false;
    PolyPlacedPoint hoverPoint;
    Vec3 lastPlacementNormal{0.0f, 1.0f, 0.0f};
    bool hoveringCloseFirst = false;

    int draggedPointIndex = -1;
    bool draggingPoint = false;

    PolySnapHold snapHold = PolySnapHold::None;

    void ClearPoints() {
        points.clear();
        hasHover = false;
        hoveringCloseFirst = false;
        draggedPointIndex = -1;
        draggingPoint = false;
    }

    void RefreshTargetMesh() {
        if (createNewObject) {
            targetMeshPath.clear();
            targetMesh = {};
            return;
        }
        const std::string path = ResolveActiveMeshPrimPath(GetM2Host());
        if (path.empty()) {
            targetMeshPath.clear();
            targetMesh = {};
            return;
        }
        M2MeshSnapshot next;
        if (LoadMeshSnapshot(GetM2Host(), path, next, true, false, false)) {
            if (path != targetMeshPath) {
                for (auto& pt : points) pt.targetVertexId = kInvalidId;
            }
            targetMeshPath = path;
            targetMesh = std::move(next);
        } else {
            targetMeshPath.clear();
            targetMesh = {};
        }
    }

    uint32_t FindMatchingTargetVertexWorld(Vec3 worldPos) const noexcept {
        if (!targetMesh.Valid()) return kInvalidId;
        uint32_t bestStable = kInvalidId;
        float bestDistSq = kSnapTargetMatchTolSq;
        for (uint32_t i = 0; i < targetMesh.VertexCount(); ++i) {
            if (!targetMesh.IsVertexVisibleDense(i)) continue;
            const float dSq = DistanceSq(targetMesh.worldPositions[i], worldPos);
            if (dSq <= bestDistSq) {
                bestDistSq = dSq;
                bestStable = targetMesh.StableVertexId(i);
            }
        }
        return bestStable;
    }

    bool TryAutoWeldTargetVertex(const ClayViewportCamera& cam, Vec2 screenPos,
                                 PolyPlacedPoint& outPt) const noexcept {
        if (!targetMesh.Valid()) return false;
        uint32_t bestDense = kInvalidId;
        float bestDistSq = kAutoWeldPixels * kAutoWeldPixels;
        for (uint32_t i = 0; i < targetMesh.VertexCount(); ++i) {
            if (!targetMesh.IsVertexVisibleDense(i)) continue;
            Vec2 sp;
            if (!ProjectWorldToScreen(cam, targetMesh.worldPositions[i], sp)) continue;
            const float dSq = DistanceSq(sp, screenPos);
            if (dSq <= bestDistSq) {
                bestDistSq = dSq;
                bestDense = i;
            }
        }
        if (bestDense == kInvalidId) return false;
        outPt.worldPos = targetMesh.worldPositions[bestDense];
        outPt.targetVertexId = targetMesh.StableVertexId(bestDense);
        return true;
    }

    int FindExistingHandle(const ClayViewportCamera& cam, Vec2 screenPos) const noexcept {
        int best = -1;
        float bestDistSq = kHandleGrabPixels * kHandleGrabPixels;
        for (size_t i = 0; i < points.size(); ++i) {
            Vec2 sp;
            if (!ProjectWorldToScreen(cam, points[i].worldPos, sp)) continue;
            const float dSq = DistanceSq(sp, screenPos);
            if (dSq <= bestDistSq) {
                bestDistSq = dSq;
                best = static_cast<int>(i);
            }
        }
        return best;
    }

    bool ResolvePlacementPoint(const ClayViewportCamera& cam,
                               Vec2 screenPos,
                               const Ray& ray,
                               const clay::ext::ToolHost& host,
                               PolyPlacedPoint& outPt,
                               Vec3* outNormal = nullptr) {
        outPt = {};

        if (snapHold != PolySnapHold::None) {
            uint32_t snapFlag = CLAY_SNAP_FLAG_NONE;
            if (snapHold == PolySnapHold::Grid) snapFlag = CLAY_SNAP_FLAG_GRID;
            else if (snapHold == PolySnapHold::Point) snapFlag = CLAY_SNAP_FLAG_POINT;
            else if (snapHold == PolySnapHold::Curve) snapFlag = CLAY_SNAP_FLAG_CURVE;

            clay::ext::SnapHit hit{};
            if (host.SnapPoint(cam, screenPos.x, screenPos.y, snapFlag, hit) && hit.hit) {
                outPt.worldPos = hit.worldPoint;
                if (snapHold == PolySnapHold::Point) {
                    outPt.targetVertexId = FindMatchingTargetVertexWorld(outPt.worldPos);
                } else {
                    outPt.targetVertexId = kInvalidId;
                }
                if (outNormal) {
                    *outNormal = hit.hasNormal ? NormalizeOr(hit.worldNormal, -CameraForward(cam))
                                               : NormalizeOr(-CameraForward(cam), {0.0f, 1.0f, 0.0f});
                }
                return true;
            }
        }

        if (TryAutoWeldTargetVertex(cam, screenPos, outPt)) {
            if (outNormal) *outNormal = NormalizeOr(-CameraForward(cam), {0.0f, 1.0f, 0.0f});
            return true;
        }

        clay::ext::ToolRaycastHit rcHit{};
        if (host.RaycastScene(ray, rcHit) && rcHit.hit) {
            outPt.worldPos = rcHit.point;
            outPt.targetVertexId = kInvalidId;
            if (outNormal) {
                *outNormal = rcHit.hasNormal
                    ? NormalizeOr(rcHit.normal, -CameraForward(cam))
                    : NormalizeOr(-CameraForward(cam), {0.0f, 1.0f, 0.0f});
            }
            return true;
        }

        Vec3 planePt{};
        Vec3 planeN{0.0f, 1.0f, 0.0f};
        if (IntersectConstructionPlane(GetM2Host(), cam, ray, planePt, &planeN)) {
            outPt.worldPos = planePt;
            outPt.targetVertexId = kInvalidId;
            if (outNormal) *outNormal = planeN;
            return true;
        }
        return false;
    }

    bool CommitPolygon(const clay::ext::ToolHost& host) {
        if (points.size() < 3u)
            return false;

        RefreshTargetMesh();
        const bool appendMode = !createNewObject && targetMesh.Valid();
        const Vec3 expectedNormal = NormalizeOr(lastPlacementNormal, {0.0f, 1.0f, 0.0f});

        Json args = Json::Object();
        if (appendMode) {
            Json ptsJson = Json::Array();
            for (const PolyPlacedPoint& pt : points) {
                if (pt.hasTargetVertex() && targetMesh.FindDenseVertex(pt.targetVertexId).has_value()) {
                    ptsJson.Push(Json::Object({
                        {"kind", "existing"},
                        {"vertexId", static_cast<uint64_t>(pt.targetVertexId)},
                    }));
                } else {
                    const Vec3 localPos = targetMesh.invWorldTransform.TransformPoint(pt.worldPos);
                    ptsJson.Push(Json::Object({
                        {"kind", "newLocal"},
                        {"localPos", Vec3ToJson(localPos)},
                    }));
                }
            }
            args = Json::Object({
                {"mode", "appendToMesh"},
                {"meshId", targetMeshPath},
                {"points", std::move(ptsJson)},
                {"expectedNormal", Vec3ToJson(expectedNormal)},
                {"renderUpdate", "full"},
            });
        } else {
            Json ptsJson = Json::Array();
            for (const PolyPlacedPoint& pt : points) {
                ptsJson.Push(Json::Object({
                    {"kind", "world"},
                    {"worldPos", Vec3ToJson(pt.worldPos)},
                }));
            }
            args = Json::Object({
                {"mode", "createObject"},
                {"name", "Poly"},
                {"points", std::move(ptsJson)},
                {"expectedNormal", Vec3ToJson(expectedNormal)},
            });
        }

        std::string resultJson;
        std::string err;
        const bool ok = host.ExecuteCommandJson("mesh.createPoly", args.Dump().c_str(), &resultJson, &err);
        if (!ok) {
            if (!err.empty()) host.SetStatus(err.c_str(), CLAY_SEVERITY_WARNING);
            return false;
        }

        ClearPoints();
        RefreshTargetMesh();
        return true;
    }
};

} // namespace

bool RegisterPolyTool(const clay::ext::HostContext& host,
                      clay::ext::ToolsRegistry& registry,
                      std::string& outError) {
    clay::ext::ViewportToolSpec<PolyToolState> spec;
    spec.toolId = "poly";
    spec.displayName = "Poly";
    spec.category = "MeshEditing";
    spec.domainId = "scene3d";
    spec.order = 150;
    spec.flags = CLAY_TOOL_FLAG_SOURCE_MESH_EDITING;
    spec.contextualHelpBody =
        "Click to place polygon corners on a surface or construction plane, or drag an existing corner to adjust it. "
        "Hold X (Grid), V (Point), or C (Curve) to snap. Click the first point or press Enter to create the face.";

    spec.onActivate = [](PolyToolState& s, const clay::ext::ToolHost&) {
        s.active = true;
        s.snapHold = PolySnapHold::None;
        GetModelingHost().hotState.lastToolId = "poly";
        s.ClearPoints();
        s.RefreshTargetMesh();
    };

    spec.onDeactivate = [](PolyToolState& s, const clay::ext::ToolHost& host) {
        s.active = false;
        s.snapHold = PolySnapHold::None;
        host.SetWantsPointerCapture(false);
        s.ClearPoints();
    };

    spec.onSceneWillChange = [](PolyToolState& s) {
        s.targetMeshPath.clear();
        s.targetMesh = {};
        s.ClearPoints();
    };

    spec.onHistoryChanged = [](PolyToolState& s, const clay::ext::ToolHost&) {
        if (!s.active) return;
        s.RefreshTargetMesh();
    };

    spec.onPointerDown = [](PolyToolState& s, const ClayToolPointerEvent& ev,
                            const clay::ext::ToolHost& host) -> bool {
        if (ev.button != CLAY_MOUSE_LEFT) return false;
        s.RefreshTargetMesh();

        const Vec2 screenPos(ev.screen_pos);
        Ray ray;
        if (ev.has_ray != CLAY_FALSE) {
            ray.origin = Vec3(ev.ray.origin);
            ray.direction = Vec3(ev.ray.direction).Normalized();
        } else if (!ScreenToRay(ev.camera, screenPos.x, screenPos.y, ray)) {
            return false;
        }

        const int existingIdx = s.FindExistingHandle(ev.camera, screenPos);
        if (existingIdx >= 0) {
            if (existingIdx == 0 && s.points.size() >= 3u) {
                return s.CommitPolygon(host);
            }
            s.draggedPointIndex = existingIdx;
            s.draggingPoint = true;
            host.SetWantsPointerCapture(true);
            return true;
        }

        PolyPlacedPoint placed;
        Vec3 placeNormal = s.lastPlacementNormal;
        if (!s.ResolvePlacementPoint(ev.camera, screenPos, ray, host, placed, &placeNormal))
            return false;

        if (!s.points.empty() && DistanceSq(s.points.back().worldPos, placed.worldPos) < 1e-8f) {
            return true;
        }
        if (s.points.size() >= 3u && DistanceSq(s.points.front().worldPos, placed.worldPos) < 1e-6f) {
            return s.CommitPolygon(host);
        }

        s.lastPlacementNormal = placeNormal;
        s.points.push_back(placed);
        s.draggedPointIndex = static_cast<int>(s.points.size()) - 1;
        s.draggingPoint = true;
        host.SetWantsPointerCapture(true);
        return true;
    };

    spec.onPointerMove = [](PolyToolState& s, const ClayToolPointerEvent& ev,
                            const clay::ext::ToolHost& host) -> bool {
        const Vec2 screenPos(ev.screen_pos);
        Ray ray;
        if (ev.has_ray != CLAY_FALSE) {
            ray.origin = Vec3(ev.ray.origin);
            ray.direction = Vec3(ev.ray.direction).Normalized();
        } else if (!ScreenToRay(ev.camera, screenPos.x, screenPos.y, ray)) {
            return false;
        }

        if (s.draggingPoint && s.draggedPointIndex >= 0 &&
            static_cast<size_t>(s.draggedPointIndex) < s.points.size()) {
            PolyPlacedPoint updated;
            Vec3 placeNormal = s.lastPlacementNormal;
            if (s.ResolvePlacementPoint(ev.camera, screenPos, ray, host, updated, &placeNormal)) {
                s.points[static_cast<size_t>(s.draggedPointIndex)] = updated;
                s.lastPlacementNormal = placeNormal;
            }
            return true;
        }

        s.hoveringCloseFirst = false;
        if (s.points.size() >= 3u) {
            Vec2 firstSp;
            if (ProjectWorldToScreen(ev.camera, s.points.front().worldPos, firstSp) &&
                Distance(firstSp, screenPos) <= kCloseLoopPixels) {
                s.hoveringCloseFirst = true;
                s.hasHover = true;
                s.hoverPoint = s.points.front();
                return false;
            }
        }

        PolyPlacedPoint hov;
        if (s.ResolvePlacementPoint(ev.camera, screenPos, ray, host, hov)) {
            s.hasHover = true;
            s.hoverPoint = hov;
        } else {
            s.hasHover = false;
        }
        return false;
    };

    spec.onPointerUp = [](PolyToolState& s, const ClayToolPointerEvent& ev,
                          const clay::ext::ToolHost& host) -> bool {
        if (ev.button != CLAY_MOUSE_LEFT) return false;
        if (s.draggingPoint) {
            s.draggingPoint = false;
            s.draggedPointIndex = -1;
            host.SetWantsPointerCapture(false);
            return true;
        }
        return false;
    };

    spec.onKeyDown = [](PolyToolState& s, ClayKeyCode key, uint32_t, const ClayViewportCamera&,
                        const clay::ext::ToolHost& host) -> bool {
        if (key == CLAY_KEY_X) { s.snapHold = PolySnapHold::Grid; return true; }
        if (key == CLAY_KEY_V) { s.snapHold = PolySnapHold::Point; return true; }
        if (key == CLAY_KEY_C) { s.snapHold = PolySnapHold::Curve; return true; }
        if (IsEnterKey(key)) {
            if (s.points.size() >= 3u) {
                return s.CommitPolygon(host);
            }
            return true;
        }
        if (key == CLAY_KEY_ESCAPE) {
            if (!s.points.empty()) {
                s.ClearPoints();
                host.SetWantsPointerCapture(false);
                return true;
            }
            return false;
        }
        if (key == CLAY_KEY_BACKSPACE || key == CLAY_KEY_DELETE) {
            if (!s.points.empty()) {
                s.points.pop_back();
                return true;
            }
            return false;
        }
        return false;
    };

    spec.onKeyUp = [](PolyToolState& s, ClayKeyCode key, uint32_t, const ClayViewportCamera&,
                      const clay::ext::ToolHost&) -> bool {
        if (key == CLAY_KEY_X && s.snapHold == PolySnapHold::Grid) { s.snapHold = PolySnapHold::None; return true; }
        if (key == CLAY_KEY_V && s.snapHold == PolySnapHold::Point) { s.snapHold = PolySnapHold::None; return true; }
        if (key == CLAY_KEY_C && s.snapHold == PolySnapHold::Curve) { s.snapHold = PolySnapHold::None; return true; }
        return false;
    };

    spec.onDrawOverlay = [](PolyToolState& s, const ClayViewportCamera& cam,
                            const clay::ext::OverlayDrawer& drawer,
                            const clay::ext::ToolHost&) {
        if (s.points.empty() && !s.hasHover)
            return;

        std::vector<Vec3> previewCorners;
        previewCorners.reserve(s.points.size() + 1u);
        for (const auto& pt : s.points) previewCorners.push_back(pt.worldPos);
        if (s.hasHover && !s.draggingPoint && !s.hoveringCloseFirst) {
            if (previewCorners.empty() || DistanceSq(previewCorners.back(), s.hoverPoint.worldPos) > 1e-8f) {
                previewCorners.push_back(s.hoverPoint.worldPos);
            }
        }

        if (previewCorners.size() >= 3u) {
            DrawTwoSidedPolygonPreview(
                drawer, "mesh.poly.preview", previewCorners,
                Rgba8(90, 200, 255, 85), Rgba8(100, 225, 255, 235), 2.0f, true);
        } else if (previewCorners.size() == 2u) {
            drawer.Line("mesh.poly.preview",
                        previewCorners[0], previewCorners[1],
                        Rgba8(100, 225, 255, 235), 2.0f);
        }

        for (size_t i = 0; i < s.points.size(); ++i) {
            Vec2 sp;
            if (!ProjectWorldToScreen(cam, s.points[i].worldPos, sp)) continue;
            const bool isFirst = (i == 0u);
            const Color4 col = isFirst && s.hoveringCloseFirst
                ? Rgba8(110, 255, 140, 255)
                : (s.points[i].hasTargetVertex() ? Rgba8(100, 240, 150, 255) : Rgba8(255, 210, 75, 255));
            DrawScreenDot(drawer, "mesh.poly.handles", sp, isFirst ? 8.0f : 6.0f, col, true);
            DrawScreenCircle(drawer, "mesh.poly.handles", sp, isFirst ? 5.5f : 4.0f,
                             Rgba8(25, 25, 25, 220), 1.5f, 16);
        }

        if (s.hasHover && !s.draggingPoint) {
            Vec2 sp;
            if (ProjectWorldToScreen(cam, s.hoverPoint.worldPos, sp)) {
                const Color4 col = s.hoverPoint.hasTargetVertex()
                    ? Rgba8(100, 255, 160, 255)
                    : Rgba8(100, 225, 255, 240);
                DrawScreenDot(drawer, "mesh.poly.handles", sp, 6.0f, col, true);
            }
        }
    };

    spec.collectOptions = [](const PolyToolState& s, std::vector<clay::ext::ToolOptionValue>& options) {
        options.push_back(MakeToggleOption(
            "createNewObject", "Create New Mesh", s.createNewObject, true,
            "Always create a new mesh object instead of appending to the selected mesh."));
        if (!s.points.empty()) {
            options.push_back(MakeButtonOption(
                "commit", "Create Poly", s.points.size() >= 3u, "Create",
                "Create polygon from placed corners (Enter)."));
            options.push_back(MakeButtonOption(
                "clear", "Clear", true, "Clear",
                "Clear placed polygon points (Escape)."));
        }
    };

    spec.onOptionChanged = [](PolyToolState& s, const std::string& id,
                              const ClayToolOptionDesc& val,
                              const clay::ext::ToolHost& host) {
        if (id == "createNewObject") {
            s.createNewObject = (val.bool_value != CLAY_FALSE);
            s.RefreshTargetMesh();
        } else if (id == "commit") {
            (void)s.CommitPolygon(host);
        } else if (id == "clear") {
            s.ClearPoints();
        }
    };

    spec.collectHotkeyHints = [](const PolyToolState&, std::vector<clay::ext::HotkeyHintSpec>& hints) {
        hints.push_back({"poly.place", "", "", "Place / Drag Point", "Poly", "Click to place or drag corner", "LMB", 10, true, ""});
        hints.push_back({"poly.snapGrid", "", "", "Grid Snap", "Poly", "Hold to snap to grid", "X", 20, true, ""});
        hints.push_back({"poly.snapPoint", "", "", "Point Snap", "Poly", "Hold to snap to vertices", "V", 30, true, ""});
        hints.push_back({"poly.snapCurve", "", "", "Curve Snap", "Poly", "Hold to snap to curves", "C", 40, true, ""});
        hints.push_back({"poly.commit", "", "", "Create Polygon", "Poly", "Finish polygon", "Enter", 50, true, ""});
        hints.push_back({"poly.undoPoint", "", "", "Remove Last Point", "Poly", "Remove last placed point", "Backspace", 60, true, ""});
        hints.push_back({"poly.cancel", "", "", "Cancel", "Poly", "Clear points", "Escape", 70, true, ""});
    };

    return registry.RegisterTool(host, std::move(spec), outError);
}

} // namespace clay::mesh_modeling::m2
