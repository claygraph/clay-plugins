#include "LassoTool.h"

#include "SelectionCommands.h"
#include "SelectionStateUtil.h"

#include <cmath>
#include <set>
#include <string>
#include <vector>

namespace clay::selection_tools {

using clay::ext::Color4;
using clay::ext::Curves;
using clay::ext::HotkeyHintSpec;
using clay::ext::HostContext;
using clay::ext::Json;
using clay::ext::OverlayDrawer;
using clay::ext::Scene;
using clay::ext::Selection;
using clay::ext::SelectionPickHit;
using clay::ext::ToolHost;
using clay::ext::ToolsRegistry;
using clay::ext::Vec2;
using clay::ext::ViewportToolSpec;

namespace {

constexpr const char* kLassoChannel = "selection.lasso";
constexpr float kMinPointDistance = 3.0f;
constexpr float kDragThreshold = 4.0f;

struct LassoToolState {
    bool isDrawing = false;
    bool didDrag = false;
    bool cullBackfaces = false;
    Vec2 startPos{};
    std::vector<Vec2> points;
    ClayViewportCamera gestureCamera{};
    bool hasGestureCamera = false;

    void Reset() noexcept {
        isDrawing = false;
        didDrag = false;
        points.clear();
        hasGestureCamera = false;
    }
};

bool IsActiveObjectMesh(const HostContext& host, const Selection& selection) {
    if (!selection)
        return false;
    const std::string activeObj = selection.ActiveObject();
    if (activeObj.empty())
        return false;
    const Scene scene(host);
    if (!scene)
        return false;
    const auto rev = scene.GetPrimRevision(nullptr, activeObj.c_str());
    return rev.Ok() && rev.Value().isMesh;
}

void CommitLassoResult(const HostContext& host,
                       const ToolHost& toolHost,
                       const Selection& selection,
                       const std::string& activeObj,
                       ClaySelectionMode mode,
                       const std::vector<uint32_t>& pickedIds,
                       const SelectionBehavior& behavior) {
    const Curves curves(host);
    if (mode == CLAY_SELECT_VERTEX && IsCurvePrim(curves, activeObj)) {
        clay::ext::SelectionSnapshot snap = selection.CaptureSnapshot();
        const std::vector<uint32_t> current =
            selection.SelectedComponents(CLAY_SELECT_VERTEX, activeObj.c_str());
        const std::vector<uint32_t> finalIds =
            ApplyComponentOperation(current, pickedIds, behavior);
        selection.SetSelectedComponents(
            CLAY_SELECT_VERTEX, finalIds, CLAY_SEL_OP_REPLACE, activeObj.c_str());
        if (snap.Valid()) {
            selection.CommitSelectionChange(snap, "Lasso Select");
            snap.Release();
        }
        return;
    }

    const std::vector<uint32_t> current =
        selection.SelectedComponents(mode, activeObj.c_str());
    const Json args = BuildSetComponentsArgsJson(current, pickedIds, activeObj, mode, behavior);
    std::string ignoredResult, ignoredError;
    toolHost.ExecuteCommandJson("selection.setComponents", args.Dump().c_str(),
                                &ignoredResult, &ignoredError);
}

void HandleLassoClick(const HostContext& host,
                      const LassoToolState& state,
                      const ClayToolPointerEvent& ev,
                      const ToolHost& toolHost) {
    const Selection selection(host);
    const Scene scene(host);
    const Curves curves(host);
    if (!selection) return;

    const ClaySelectionMode mode = NormalizePrimarySelectionMode(selection.Mode());
    if (mode == CLAY_SELECT_OBJECT) return;

    const std::string activeObj = selection.ActiveObject();
    if (activeObj.empty()) return;

    const SelectionBehavior behavior = SelectionBehavior::FromModifiers(ev.modifiers);

    if (mode == CLAY_SELECT_VERTEX && IsCurvePrim(curves, activeObj)) {
        uint32_t cvId = 0;
        if (PickCurveControlPointAt(scene, curves, activeObj, ev.camera,
                                    Vec2(ev.viewport_pos), 14.0f, cvId)) {
            CommitLassoResult(host, toolHost, selection, activeObj, mode, {cvId}, behavior);
        } else if (behavior.IsReplace()) {
            CommitLassoResult(host, toolHost, selection, activeObj, mode, {}, behavior);
        }
        return;
    }

    SelectionPickHit hit;
    if (selection.PickPointEx(ev.camera, ev.screen_pos.x, ev.screen_pos.y,
                              PickMaskForMode(mode), hit, true, state.cullBackfaces) &&
        hit.hit && hit.elementId != CLAY_INVALID_INDEX &&
        (hit.primPath.empty() || activeObj == hit.primPath)) {
        CommitLassoResult(host, toolHost, selection, activeObj, mode, {hit.elementId}, behavior);
    } else if (behavior.IsReplace()) {
        CommitLassoResult(host, toolHost, selection, activeObj, mode, {}, behavior);
    }
}

void HandleLassoPolygon(const HostContext& host,
                        const LassoToolState& state,
                        const ClayToolPointerEvent& ev,
                        const ToolHost& toolHost) {
    const Selection selection(host);
    const Scene scene(host);
    const Curves curves(host);
    if (!selection) return;

    const ClaySelectionMode mode = NormalizePrimarySelectionMode(selection.Mode());
    if (mode == CLAY_SELECT_OBJECT) return;

    const std::string activeObj = selection.ActiveObject();
    if (activeObj.empty()) return;

    const SelectionBehavior behavior = SelectionBehavior::FromModifiers(ev.modifiers);
    std::vector<uint32_t> pickedIds;

    if (mode == CLAY_SELECT_VERTEX && IsCurvePrim(curves, activeObj)) {
        std::vector<Vec2> localPoly;
        localPoly.reserve(state.points.size());
        for (const Vec2& p : state.points) {
            localPoly.push_back({p.x - ev.camera.viewport_x, p.y - ev.camera.viewport_y});
        }
        pickedIds = PickCurveControlPointsInPolygon(scene, curves, activeObj, ev.camera, localPoly);
    } else {
        std::vector<ClayVec2> poly;
        poly.reserve(state.points.size());
        for (const Vec2& p : state.points)
            poly.push_back(p);

        const ClayPickOcclusionMode occlusion = state.cullBackfaces
            ? CLAY_PICK_OCCLUSION_CULL_BACKFACES
            : CLAY_PICK_OCCLUSION_FRONT_ONLY;
        const std::vector<SelectionPickHit> hits =
            selection.PickLasso(ev.camera, poly, PickMaskForMode(mode), occlusion);

        std::set<uint32_t> uniqueIds;
        for (const auto& h : hits) {
            if (!h.hit || h.elementId == CLAY_INVALID_INDEX) continue;
            if (!h.primPath.empty() && activeObj != h.primPath) continue;
            uniqueIds.insert(h.elementId);
        }
        pickedIds.assign(uniqueIds.begin(), uniqueIds.end());
    }

    if (!pickedIds.empty() || behavior.IsReplace()) {
        CommitLassoResult(host, toolHost, selection, activeObj, mode, pickedIds, behavior);
    }
}

void UpdateLassoHover(const HostContext& host,
                      const LassoToolState& state,
                      const ClayToolPointerEvent& ev) {
    const Selection selection(host);
    const Scene scene(host);
    const Curves curves(host);
    if (!selection) return;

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

    SelectionPickHit hit;
    if (selection.PickPointEx(ev.camera, ev.screen_pos.x, ev.screen_pos.y,
                              PickMaskForMode(mode), hit, true, state.cullBackfaces) &&
        hit.hit && hit.elementId != CLAY_INVALID_INDEX &&
        (hit.primPath.empty() || activeObj == hit.primPath)) {
        selection.SetHoverComponent(mode, hit.elementId, activeObj.c_str());
    } else {
        selection.ClearHover();
    }
}

} // namespace

bool RegisterLassoTool(const HostContext& host,
                       ToolsRegistry& toolsRegistry,
                       std::string& error) {
    ViewportToolSpec<LassoToolState> spec;
    spec.toolId = "lasso";
    spec.displayName = "Lasso";
    spec.category = "Selection";
    spec.domainId = "scene3d";
    spec.order = 1;
    spec.flags = CLAY_TOOL_FLAG_REQUIRES_OBJECT;
    spec.contextualHelpBody =
        "Draw around components to select them. Shift adds, Ctrl removes, Ctrl+Shift inverts, "
        "and enable Backface Culling to ignore mesh elements facing away from the camera.";

    spec.onActivate = [host](LassoToolState& state, const ToolHost& toolHost) {
        state.Reset();
        bool savedCull = false;
        if (toolHost.ReadPreferenceBool("tools.lasso.options.cullBackfaces.value", savedCull)) {
            state.cullBackfaces = savedCull;
        }
        toolHost.SetWantsPointerCapture(false);
        ClayViewportPresentationState pres{};
        if (toolHost.GetViewportPresentationState(pres))
            UpdateLastActiveViewportCamera(pres.camera);
        const Selection selection(host);
        if (selection && NormalizePrimarySelectionMode(selection.Mode()) == CLAY_SELECT_OBJECT) {
            const std::string activeObj = selection.ActiveObject();
            if (!activeObj.empty())
                selection.SetMode(CLAY_SELECT_FACE, activeObj.c_str());
        }
    };

    spec.onDeactivate = [host](LassoToolState& state, const ToolHost& toolHost) {
        state.Reset();
        toolHost.SetWantsPointerCapture(false);
        const Selection selection(host);
        if (selection) selection.ClearHover();
    };

    spec.onCancelSelectionGesture = [host](LassoToolState& state, const ToolHost& toolHost) {
        state.Reset();
        toolHost.SetWantsPointerCapture(false);
        const Selection selection(host);
        if (selection) selection.ClearHover();
    };

    spec.onPointerDown = [](LassoToolState& state,
                            const ClayToolPointerEvent& ev,
                            const ToolHost& toolHost) -> bool {
        if (ev.button != CLAY_MOUSE_LEFT) return false;
        UpdateLastActiveViewportCamera(ev.camera);
        state.startPos = Vec2(ev.screen_pos);
        state.didDrag = false;
        state.isDrawing = true;
        state.points.clear();
        state.points.push_back(state.startPos);
        state.gestureCamera = ev.camera;
        state.hasGestureCamera = true;
        toolHost.SetWantsPointerCapture(true);
        return true;
    };

    spec.onPointerMove = [host](LassoToolState& state,
                                const ClayToolPointerEvent& ev,
                                const ToolHost&) -> bool {
        UpdateLastActiveViewportCamera(ev.camera);
        if (!state.isDrawing) {
            UpdateLassoHover(host, state, ev);
            return false;
        }
        const Vec2 pos(ev.screen_pos);
        const float dx = pos.x - state.startPos.x;
        const float dy = pos.y - state.startPos.y;
        if (!state.didDrag && (std::fabs(dx) > kDragThreshold || std::fabs(dy) > kDragThreshold))
            state.didDrag = true;

        if (!state.points.empty()) {
            const Vec2 last = state.points.back();
            if (std::hypot(pos.x - last.x, pos.y - last.y) >= kMinPointDistance)
                state.points.push_back(pos);
        }
        return true;
    };

    spec.onPointerUp = [host](LassoToolState& state,
                              const ClayToolPointerEvent& ev,
                              const ToolHost& toolHost) -> bool {
        if (!state.isDrawing) return false;
        UpdateLastActiveViewportCamera(ev.camera);
        state.isDrawing = false;
        toolHost.SetWantsPointerCapture(false);

        if (!state.didDrag) {
            HandleLassoClick(host, state, ev, toolHost);
        } else if (state.points.size() >= 3u) {
            HandleLassoPolygon(host, state, ev, toolHost);
        }
        state.points.clear();
        state.hasGestureCamera = false;
        return true;
    };

    spec.onDrawOverlay = [](LassoToolState& state,
                            const ClayViewportCamera& camera,
                            const OverlayDrawer& drawer,
                            const ToolHost&) {
        UpdateLastActiveViewportCamera(camera);
        if (!state.isDrawing || state.points.size() < 2u || !state.hasGestureCamera)
            return;
        if (camera.viewport_id != 0u && state.gestureCamera.viewport_id != 0u &&
            camera.viewport_id != state.gestureCamera.viewport_id) {
            return;
        }

        const float vx = state.gestureCamera.viewport_x;
        const float vy = state.gestureCamera.viewport_y;

        std::vector<Vec2> localPoints;
        localPoints.reserve(state.points.size());
        for (const Vec2& p : state.points)
            localPoints.push_back({p.x - vx, p.y - vy});

        if (localPoints.size() >= 3u) {
            Vec2 centroid{};
            for (const Vec2& p : localPoints) centroid += p;
            centroid /= static_cast<float>(localPoints.size());

            const ClayColor4 fillRgba{1.0f, 160.0f / 255.0f, 40.0f / 255.0f, 55.0f / 255.0f};
            const ClayVec3 n{0.0f, 0.0f, 1.0f};
            std::vector<ClayOverlayTriangleVertex> fillVerts;
            fillVerts.reserve(localPoints.size() * 3u);
            for (size_t i = 0; i < localPoints.size(); ++i) {
                const Vec2& a = localPoints[i];
                const Vec2& b = localPoints[(i + 1u) % localPoints.size()];
                fillVerts.push_back({{centroid.x, centroid.y, 0.0f}, n, fillRgba});
                fillVerts.push_back({{a.x, a.y, 0.0f}, n, fillRgba});
                fillVerts.push_back({{b.x, b.y, 0.0f}, n, fillRgba});
            }
            drawer.Triangles(kLassoChannel, fillVerts, false, 0.0f, "lasso");
        }

        const Color4 outlineRgba{1.0f, 160.0f / 255.0f, 40.0f / 255.0f, 220.0f / 255.0f};
        for (size_t i = 0; i + 1u < localPoints.size(); ++i) {
            drawer.Line(kLassoChannel,
                        {localPoints[i].x, localPoints[i].y, 0.0f},
                        {localPoints[i + 1u].x, localPoints[i + 1u].y, 0.0f},
                        outlineRgba, 2.0f, "lasso");
        }
        if (localPoints.size() >= 3u) {
            drawer.Line(kLassoChannel,
                        {localPoints.back().x, localPoints.back().y, 0.0f},
                        {localPoints.front().x, localPoints.front().y, 0.0f},
                        outlineRgba, 2.0f, "lasso");
        }
    };

    spec.collectOptions = [host](const LassoToolState& state,
                                 std::vector<clay::ext::ToolOptionValue>& options) {
        options.clear();
        const Selection selection(host);
        if (!IsActiveObjectMesh(host, selection))
            return;

        clay::ext::ToolOptionValue opt;
        opt.id = "cullBackfaces";
        opt.label = "Backface Culling";
        opt.kind = CLAY_TOOL_OPT_TOGGLE;
        opt.boolValue = state.cullBackfaces;
        opt.defaultValue = 0.0f;
        opt.enabled = true;
        opt.optionFlags = CLAY_TOOL_OPT_FLAG_HAS_DEFAULT;
        opt.tooltip = "Ignore mesh faces, edges, and vertices facing away from the camera.";
        options.push_back(std::move(opt));
    };

    spec.onOptionChanged = [](LassoToolState& state,
                              const std::string& optionId,
                              const ClayToolOptionDesc& value,
                              const ToolHost&) {
        if (optionId == "cullBackfaces") {
            state.cullBackfaces = (value.bool_value != CLAY_FALSE);
        }
    };

    spec.collectHotkeyHints = [](const LassoToolState&, std::vector<HotkeyHintSpec>& hints) {
        hints.push_back({"lasso.draw", {}, {}, "Draw Lasso", "Selection",
                         "Drag a freeform outline around components.", "LMB Drag", 0});
        hints.push_back({"lasso.click", {}, {}, "Single Pick", "Selection",
                         "Click without dragging to pick one component.", "LMB", 1});
        hints.push_back({"lasso.add", {}, {}, "Add Lasso", "Selection",
                         "Add lassoed components to the selection.", "Shift + LMB Drag", 2});
        hints.push_back({"lasso.remove", {}, {}, "Remove Lasso", "Selection",
                         "Remove lassoed components from the selection.", "Ctrl + LMB Drag", 3});
        hints.push_back({"lasso.invert", {}, {}, "Invert Lasso", "Selection",
                         "Toggle lassoed components in the selection.", "Ctrl + Shift + LMB Drag", 4});
    };

    return toolsRegistry.RegisterTool(host, std::move(spec), error);
}

} // namespace clay::selection_tools
