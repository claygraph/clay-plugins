#include "DragTool.h"

#include "DragBrushCircleVisibility.h"
#include "MeshSnapshot.h"
#include "SculptMath.h"
#include "StrokeCommit.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace clay::sculpting {

namespace {

const char* DragModeName(DragBrushMode mode) noexcept {
    return mode == DragBrushMode::Slide ? "Slide" : "Grab";
}

const char* DragFalloffName(DragFalloffType falloff) noexcept {
    return falloff == DragFalloffType::World ? "World" : "Surface";
}

void AssignFinite(float& target, float value) noexcept {
    if (std::isfinite(value))
        target = value;
}

clay::ext::ToolOptionValue MakeSlideFloatOption(const char* id,
                                                const char* label,
                                                float value,
                                                float defaultValue,
                                                float dragSpeed,
                                                const char* tooltip) {
    clay::ext::ToolOptionValue opt;
    opt.id = id;
    opt.label = label;
    opt.kind = CLAY_TOOL_OPT_FLOAT;
    opt.floatValue = value;
    opt.defaultValue = defaultValue;
    opt.minValue = 0.0f;
    opt.maxValue = 0.0f;
    opt.dragSpeed = dragSpeed;
    opt.tooltip = tooltip ? tooltip : "";
    opt.optionFlags = CLAY_TOOL_OPT_FLAG_HAS_DEFAULT |
                      CLAY_TOOL_OPT_FLAG_NO_CLAMP_MIN |
                      CLAY_TOOL_OPT_FLAG_NO_CLAMP_MAX;
    return opt;
}

struct DragToolState {
    // --- Brush parameters ---
    DragBrushMode mode = DragBrushMode::Grab;
    DragFalloffType falloffType = DragFalloffType::Surface;
    DragSlideSolverSettings slideSolverSettings;
    float relaxStrength = 0.5f;
    float hardness = 0.5f;
    bool initializedFromHotState = false;

    // --- Cached host brush state (for collectOptions & debug JSON) ---
    float cachedBrushSize = 50.0f;
    float cachedDefaultBrushSize = 50.0f;
    bool cachedBrushResizing = false;

    // --- Stroke state ---
    bool isStroking = false;
    bool isRelaxMode = false;
    float prevX = 0.0f;
    float prevY = 0.0f;
    float accumulatedDeltaX = 0.0f;
    float accumulatedDeltaY = 0.0f;
    std::string strokePrimPath;
    std::string strokeName;
    MeshSnapshot strokeSnapshot;
    Mat4 strokeWorldTransform = Mat4::Identity();
    Mat4 strokeInvWorldTransform = Mat4::Identity();
    std::unique_ptr<IDragStrokeMode> activeDragStroke;
    SurfaceSlideWalkStats lastSlideWalkStats;

    // --- Relax stroke per-vertex history ---
    struct RelaxVertexData {
        uint32_t stableId = CLAY_INVALID_INDEX;
        Vec3 originalPos;
        Vec3 currentPos;
    };
    std::unordered_map<int, RelaxVertexData> relaxVertexData;
    BrushQueryScratch relaxScratch;
    std::vector<uint32_t> relaxDirtyStableIds;
    std::vector<Vec3> relaxPreviewPositions;
    std::vector<int> relaxFaceQueryScratch;

    void LoadHotStateOnce(const std::shared_ptr<DragHotState>& hotState) noexcept {
        if (initializedFromHotState || !hotState)
            return;
        mode = hotState->mode;
        falloffType = hotState->falloffType;
        relaxStrength = hotState->relaxStrength;
        hardness = hotState->hardness;
        slideSolverSettings = hotState->slideSolverSettings;
        initializedFromHotState = true;
    }

    void SaveHotState(const std::shared_ptr<DragHotState>& hotState) const noexcept {
        if (!hotState)
            return;
        hotState->mode = mode;
        hotState->falloffType = falloffType;
        hotState->relaxStrength = relaxStrength;
        hotState->hardness = hardness;
        hotState->slideSolverSettings = slideSolverSettings;
    }

    void ClearStrokeState() {
        activeDragStroke.reset();
        relaxVertexData.clear();
        relaxScratch = BrushQueryScratch{};
        relaxDirtyStableIds.clear();
        relaxPreviewPositions.clear();
        relaxFaceQueryScratch.clear();
        strokeSnapshot.Clear();
        strokePrimPath.clear();
        strokeName.clear();
        isRelaxMode = false;
        accumulatedDeltaX = 0.0f;
        accumulatedDeltaY = 0.0f;
    }

    void SyncFromHost(const clay::ext::ToolHost& host) noexcept {
        const clay::ext::BrushToolHost brush = host.Brush();
        if (!brush.Valid())
            return;
        const float sz = brush.GetBrushSize();
        if (std::isfinite(sz) && sz > 0.0f)
            cachedBrushSize = sz;
        const float defSz = brush.GetDefaultBrushSize();
        if (std::isfinite(defSz) && defSz > 0.0f)
            cachedDefaultBrushSize = defSz;
        cachedBrushResizing = brush.IsBrushResizing();
    }

    bool StrokeHasHistory() const noexcept {
        if (isRelaxMode)
            return !relaxVertexData.empty();
        return activeDragStroke && !activeDragStroke->Empty();
    }

    void CommitStroke(const clay::ext::HostContext& hostCtx,
                      const clay::ext::ToolHost& toolHost) {
        if (!StrokeHasHistory() || strokePrimPath.empty()) {
            ClearStrokeState();
            return;
        }

        std::vector<uint32_t> stableIds;
        std::vector<Vec3> beforePositions;
        std::vector<Vec3> afterPositions;

        if (isRelaxMode) {
            stableIds.reserve(relaxVertexData.size());
            beforePositions.reserve(relaxVertexData.size());
            afterPositions.reserve(relaxVertexData.size());
            for (const auto& [denseIdx, data] : relaxVertexData) {
                (void)denseIdx;
                stableIds.push_back(data.stableId);
                beforePositions.push_back(data.originalPos);
                afterPositions.push_back(data.currentPos);
            }
        } else if (activeDragStroke) {
            lastSlideWalkStats = activeDragStroke->WalkStats();
            activeDragStroke->CollectCommitData(stableIds, beforePositions, afterPositions);
        }

        if (!stableIds.empty()) {
            (void)CommitStrokePositions(
                hostCtx, toolHost, strokePrimPath, strokeName,
                stableIds, beforePositions, afterPositions);
        }
        ClearStrokeState();
    }

    void ApplyRelaxStroke(const clay::ext::HostContext& hostCtx,
                          const clay::ext::ToolHost& toolHost,
                          float screenX,
                          float screenY,
                          const ClayViewportCamera& camera) {
        if (!strokeSnapshot.IsValid() || strokePrimPath.empty() || !HasValidCamera(camera))
            return;

        Mat4 worldTransform = strokeWorldTransform;
        if (TryGetMeshWorldTransform(hostCtx, strokePrimPath, worldTransform)) {
            strokeWorldTransform = worldTransform;
            strokeInvWorldTransform = worldTransform.Inverse();
        }

        BrushHitResult brushHit;
        if (!strokeSnapshot.RaycastBrush(
                screenX, screenY, camera, toolHost,
                strokeWorldTransform, strokeInvWorldTransform,
                cachedBrushSize, brushHit)) {
            return;
        }

        std::vector<VertexInBrush>& vertsInBrush = relaxScratch.vertices;
        if (falloffType == DragFalloffType::Surface && brushHit.faceIndex >= 0) {
            strokeSnapshot.FindVerticesInBrushGeodesic(
                strokeWorldTransform,
                brushHit.hitPoint,
                brushHit.faceIndex,
                brushHit.worldRadius,
                hardness,
                false,
                relaxScratch,
                vertsInBrush);
        } else {
            strokeSnapshot.FindVerticesInBrushEuclidean(
                strokeWorldTransform,
                strokeInvWorldTransform,
                brushHit.hitPoint,
                brushHit.worldRadius,
                hardness,
                false,
                relaxScratch,
                vertsInBrush);
        }

        if (vertsInBrush.empty())
            return;

        relaxDirtyStableIds.clear();
        relaxPreviewPositions.clear();
        relaxDirtyStableIds.reserve(vertsInBrush.size());
        relaxPreviewPositions.reserve(vertsInBrush.size());

        std::vector<std::pair<int, Vec3>> updates;
        updates.reserve(vertsInBrush.size());

        for (const VertexInBrush& vib : vertsInBrush) {
            const int vi = vib.index;
            const uint32_t stableId = strokeSnapshot.StableVertexId(vi);
            if (stableId == CLAY_INVALID_INDEX)
                continue;

            Vec3 relaxedPos;
            if (!strokeSnapshot.ComputeRelaxedVertexPosition(
                    vi, vib.falloff, relaxStrength, true, relaxedPos, &relaxFaceQueryScratch)) {
                continue;
            }

            Vec3 currentPos;
            if (!strokeSnapshot.TryReadCurrentPosition(vi, currentPos))
                continue;
            if (DistanceSq(relaxedPos, currentPos) <= 1.0e-14f)
                continue;

            auto [it, inserted] = relaxVertexData.try_emplace(
                vi, RelaxVertexData{stableId, currentPos, relaxedPos});
            if (!inserted)
                it->second.currentPos = relaxedPos;
            updates.push_back({vi, relaxedPos});
            relaxDirtyStableIds.push_back(stableId);
            relaxPreviewPositions.push_back(relaxedPos);
        }

        auto& livePositions = strokeSnapshot.MutableCurrentPositions();
        for (const auto& [vi, pos] : updates) {
            if (vi >= 0 && static_cast<size_t>(vi) < livePositions.size())
                livePositions[static_cast<size_t>(vi)] = pos;
        }

        if (!relaxDirtyStableIds.empty()) {
            (void)ApplyInteractivePositions(
                hostCtx, strokePrimPath, "Relax Stroke Preview",
                relaxDirtyStableIds, relaxPreviewPositions);
        }
    }
};

void ApplyDragOption(DragToolState& s,
                     const std::string& id,
                     const ClayToolOptionDesc& value,
                     const clay::ext::ToolHost& host) {
    const std::string strVal = value.string_value ? value.string_value : "";
    if (id == "mode") {
        s.mode = (strVal == "Slide") ? DragBrushMode::Slide : DragBrushMode::Grab;
    } else if (id == "falloffSurface") {
        if (value.bool_value != CLAY_FALSE)
            s.falloffType = DragFalloffType::Surface;
    } else if (id == "falloffWorld") {
        if (value.bool_value != CLAY_FALSE)
            s.falloffType = DragFalloffType::World;
    } else if (id == "brushSize") {
        const float clamped = std::clamp(value.float_value, kMinBrushSize, kMaxBrushSize);
        host.Brush().SetBrushSize(clamped);
        s.cachedBrushSize = clamped;
    } else if (id == "relaxStrength") {
        s.relaxStrength = std::clamp(value.float_value, 0.01f, 1.0f);
    } else if (id == "hardness") {
        s.hardness = std::clamp(value.float_value, 0.0f, 1.0f);
    } else if (id == "slideSupportRings") {
        AssignFinite(s.slideSolverSettings.supportRings, value.float_value);
    } else if (id == "slideMaxSolverVertices") {
        AssignFinite(s.slideSolverSettings.maxSolverVertices, value.float_value);
    } else if (id == "slideMaxSubsteps") {
        AssignFinite(s.slideSolverSettings.maxSubsteps, value.float_value);
    } else if (id == "slideIterations") {
        AssignFinite(s.slideSolverSettings.iterationsPerSubstep, value.float_value);
    } else if (id == "slideWalkLimit") {
        AssignFinite(s.slideSolverSettings.surfaceWalkCrossingLimit, value.float_value);
    } else if (id == "slideSubstepScale") {
        AssignFinite(s.slideSolverSettings.maxSubstepRestScale, value.float_value);
    } else if (id == "slideSurfaceStepScale") {
        AssignFinite(s.slideSolverSettings.maxSurfaceStepRestScale, value.float_value);
    } else if (id == "slideFieldSmoothingIterations") {
        AssignFinite(s.slideSolverSettings.fieldSmoothingIterations, value.float_value);
    } else if (id == "slideFieldSmoothingStrength") {
        AssignFinite(s.slideSolverSettings.fieldSmoothingStrength, value.float_value);
    } else if (id == "slideFieldSmoothingPreserve") {
        AssignFinite(s.slideSolverSettings.fieldSmoothingPreserve, value.float_value);
    } else if (id == "slideFieldCurvatureFalloff") {
        AssignFinite(s.slideSolverSettings.fieldSmoothingCurvatureFalloff, value.float_value);
    } else if (id == "slideGoalStiffness") {
        AssignFinite(s.slideSolverSettings.goalStiffness, value.float_value);
    } else if (id == "slideEdgeTension") {
        AssignFinite(s.slideSolverSettings.edgeTensionStiffness, value.float_value);
    } else if (id == "slideCompressionBarrierRatio") {
        AssignFinite(s.slideSolverSettings.edgeCompressionBarrierRatio, value.float_value);
    } else if (id == "slideCompressionBarrier") {
        AssignFinite(s.slideSolverSettings.edgeCompressionBarrierStiffness, value.float_value);
    } else if (id == "slideCompressionRampStart") {
        AssignFinite(s.slideSolverSettings.compressionRampStart, value.float_value);
    } else if (id == "slideCompressionRampEnd") {
        AssignFinite(s.slideSolverSettings.compressionRampEnd, value.float_value);
    } else if (id == "slideCompressionLaplacian") {
        AssignFinite(s.slideSolverSettings.compressionLaplacianStiffness, value.float_value);
    } else if (id == "slideMotionLaplacian") {
        AssignFinite(s.slideSolverSettings.motionLaplacianStiffness, value.float_value);
    } else if (id == "slideAngleStiffness") {
        AssignFinite(s.slideSolverSettings.angleStiffness, value.float_value);
    }
}

bool DrawDragPropertyUi(DragToolState& s,
                        const std::shared_ptr<DragHotState>& hotState,
                        const clay::ext::UiBuilder& ui,
                        const clay::ext::ToolHost& host) {
    if (!ui.Valid())
        return false;
    s.LoadHotStateOnce(hotState);
    s.SyncFromHost(host);

    const Color4 dimColor{0.68f, 0.70f, 0.75f, 1.0f};
    const auto showTip = [&](const char* tip) {
        if (tip && tip[0] != '\0')
            ui.Tooltip(tip);
    };

    ui.TextColored(dimColor, "Mode");
    if (ui.RadioButton("Grab##drag_mode_grab", s.mode == DragBrushMode::Grab)) {
        s.mode = DragBrushMode::Grab;
        s.SaveHotState(hotState);
    }
    showTip("Move stamped vertices in the screen plane using the brush falloff.");
    ui.SameLine(12.0f);
    if (ui.RadioButton("Slide##drag_mode_slide", s.mode == DragBrushMode::Slide)) {
        s.mode = DragBrushMode::Slide;
        s.SaveHotState(hotState);
    }
    showTip("Walk stamped vertices along the pinned stroke-start surface using the transported slide field and local solver.");
    ui.Spacing();

    ui.TextColored(dimColor, "Falloff");
    if (ui.RadioButton("Surface##drag_falloff_surface", s.falloffType == DragFalloffType::Surface)) {
        s.falloffType = DragFalloffType::Surface;
        s.SaveHotState(hotState);
    }
    showTip("Brush membership and falloff follow connected surface distance from the hit point.");
    ui.SameLine(12.0f);
    if (ui.RadioButton("World##drag_falloff_world", s.falloffType == DragFalloffType::World)) {
        s.falloffType = DragFalloffType::World;
        s.SaveHotState(hotState);
    }
    showTip("Brush membership and falloff use straight-line world distance from the hit point.");
    ui.Spacing();

    float brushSize = s.cachedBrushSize;
    if (ui.DragFloat("Radius##drag_brushSize", brushSize, 0.5f, kMinBrushSize, kMaxBrushSize)) {
        brushSize = std::clamp(brushSize, kMinBrushSize, kMaxBrushSize);
        host.Brush().SetBrushSize(brushSize);
        s.cachedBrushSize = brushSize;
    }
    showTip("Screen-space brush radius in pixels, converted to world radius at the surface hit depth.");

    float relax = s.relaxStrength;
    if (ui.DragFloat("Relax Strength##drag_relax", relax, 0.005f, 0.01f, 1.0f)) {
        s.relaxStrength = std::clamp(relax, 0.01f, 1.0f);
        s.SaveHotState(hotState);
    }
    showTip("Strength used for Shift-start relax strokes. Higher smooths positions more aggressively.");

    float hard = s.hardness;
    if (ui.DragFloat("Hardness##drag_hardness", hard, 0.005f, 0.0f, 1.0f)) {
        s.hardness = std::clamp(hard, 0.0f, 1.0f);
        s.SaveHotState(hotState);
    }
    showTip("Brush falloff hardness. Higher keeps more of the radius near full strength; lower gives a softer edge.");

    return true;
}

} // namespace

bool RegisterDragTool(const clay::ext::HostContext& host,
                      clay::ext::ToolsRegistry& tools,
                      std::shared_ptr<DragHotState> hotState,
                      int32_t order,
                      std::string& error) {
    clay::ext::ViewportToolSpec<DragToolState> spec;
    spec.toolId = "drag";
    spec.displayName = "Drag";
    spec.category = "Sculpting";
    spec.domainId = "scene3d";
    spec.order = order;
    spec.flags = CLAY_TOOL_FLAG_BRUSH |
                 CLAY_TOOL_FLAG_USES_BRUSH_RESIZE |
                 CLAY_TOOL_FLAG_REQUIRES_OBJECT |
                 CLAY_TOOL_FLAG_SOURCE_MESH_EDITING;
    spec.contextualHelpBody =
        "Drag to move vertices in screen space. Hold Shift at stroke start to relax instead.";

    spec.onActivate = [host, hotState](DragToolState& s, const clay::ext::ToolHost& toolHost) {
        s.LoadHotStateOnce(hotState);
        clay::ext::Selection selection(host);
        if (selection.Valid())
            selection.SetMode(CLAY_SELECT_OBJECT);
        s.isStroking = false;
        s.ClearStrokeState();
        s.SyncFromHost(toolHost);
        toolHost.SetWantsPointerCapture(false);
    };

    spec.onDeactivate = [host, hotState](DragToolState& s, const clay::ext::ToolHost& toolHost) {
        s.SaveHotState(hotState);
        if (s.isStroking) {
            s.isStroking = false;
            s.CommitStroke(host, toolHost);
        }
        (void)toolHost.CloseHistoryGroup();
        s.ClearStrokeState();
        s.SyncFromHost(toolHost);
        s.cachedBrushResizing = false;
        toolHost.SetWantsPointerCapture(false);
    };

    spec.onUpdate = [hotState](DragToolState& s, const clay::ext::ToolHost& toolHost) {
        s.LoadHotStateOnce(hotState);
        s.SyncFromHost(toolHost);
    };

    spec.onSceneWillChange = [](DragToolState& s) {
        s.isStroking = false;
        s.cachedBrushResizing = false;
        s.ClearStrokeState();
    };

    spec.onCancelSelectionGesture = [host](DragToolState& s, const clay::ext::ToolHost& toolHost) {
        if (s.isStroking) {
            s.isStroking = false;
            s.CommitStroke(host, toolHost);
        }
        s.ClearStrokeState();
        s.SyncFromHost(toolHost);
        s.cachedBrushResizing = false;
        toolHost.SetWantsPointerCapture(false);
    };

    spec.onPointerDown = [host, hotState](DragToolState& s,
                                          const ClayToolPointerEvent& ev,
                                          const clay::ext::ToolHost& toolHost) -> bool {
        s.LoadHotStateOnce(hotState);
        if (ev.button != CLAY_MOUSE_LEFT)
            return false;
        if ((ev.modifiers & CLAY_MOD_ALT) != 0u) // Alt = camera orbit
            return false;
        s.SyncFromHost(toolHost);
        if (toolHost.Brush().IsBrushResizing())
            return true;
        if (!HasValidCamera(ev.camera))
            return false;

        const std::string primPath = ResolveActiveMeshPath(host);
        if (primPath.empty())
            return false;
        if (!EnsureMeshEditable(host, toolHost, primPath)) {
            s.ClearStrokeState();
            return true;
        }

        Mat4 worldTransform;
        if (!TryGetMeshWorldTransform(host, primPath, worldTransform))
            return false;
        const Mat4 invWorldTransform = worldTransform.Inverse();

        MeshSnapshot snapshot;
        if (!MeshSnapshot::Capture(host, primPath, snapshot))
            return false;

        const Vec3 rayO(ev.ray.origin);
        const Vec3 rayD(ev.ray.direction);
        BrushHitResult brushHit;
        if (!snapshot.RaycastBrush(
                ev.screen_pos.x, ev.screen_pos.y, ev.camera, toolHost,
                worldTransform, invWorldTransform, s.cachedBrushSize, brushHit,
                ev.has_ray != CLAY_FALSE ? &rayO : nullptr,
                ev.has_ray != CLAY_FALSE ? &rayD : nullptr)) {
            return true; // Consume click off mesh
        }

        s.ClearStrokeState();
        s.strokePrimPath = primPath;
        s.strokeSnapshot = std::move(snapshot);
        s.strokeWorldTransform = worldTransform;
        s.strokeInvWorldTransform = invWorldTransform;
        s.isRelaxMode = (ev.modifiers & CLAY_MOD_SHIFT) != 0u;
        s.prevX = ev.screen_pos.x;
        s.prevY = ev.screen_pos.y;
        s.accumulatedDeltaX = 0.0f;
        s.accumulatedDeltaY = 0.0f;

        if (s.isRelaxMode) {
            s.strokeName = "Drag (Relax)";
        } else {
            s.activeDragStroke = CreateDragStrokeMode(s.mode);
            DragStrokeSettings settings;
            settings.falloffType = s.falloffType;
            settings.hardness = s.hardness;
            settings.slideSolver = s.slideSolverSettings;
            if (!s.activeDragStroke ||
                !s.activeDragStroke->Begin(
                    host, toolHost, ev.camera,
                    s.strokeSnapshot, worldTransform, invWorldTransform,
                    brushHit, settings)) {
                s.ClearStrokeState();
                return true;
            }
            s.strokeName = s.activeDragStroke->StrokeName();
        }

        s.isStroking = true;
        (void)toolHost.BeginHistoryGroup("Drag");
        toolHost.SetWantsPointerCapture(true);
        return true;
    };

    spec.onPointerMove = [host](DragToolState& s,
                                const ClayToolPointerEvent& ev,
                                const clay::ext::ToolHost& toolHost) -> bool {
        if (toolHost.Brush().HandleBrushResize(ev)) {
            s.SyncFromHost(toolHost);
            return true;
        }
        s.SyncFromHost(toolHost);
        if (HasValidCamera(ev.camera))
            toolHost.Brush().UpdateBrushHit(ev.screen_pos.x, ev.screen_pos.y);

        if (!s.isStroking)
            return false;

        const float deltaX = ev.screen_pos.x - s.prevX;
        const float deltaY = ev.screen_pos.y - s.prevY;
        s.prevX = ev.screen_pos.x;
        s.prevY = ev.screen_pos.y;

        if (s.isRelaxMode) {
            s.ApplyRelaxStroke(host, toolHost, ev.screen_pos.x, ev.screen_pos.y, ev.camera);
        } else if (std::fabs(deltaX) > 0.001f || std::fabs(deltaY) > 0.001f) {
            s.accumulatedDeltaX += deltaX;
            s.accumulatedDeltaY += deltaY;
            if (s.activeDragStroke) {
                s.activeDragStroke->ApplyMove(
                    host, toolHost, deltaX, deltaY, s.accumulatedDeltaX, s.accumulatedDeltaY);
                s.lastSlideWalkStats = s.activeDragStroke->WalkStats();
            }
        }
        return true;
    };

    spec.onPointerUp = [host](DragToolState& s,
                              const ClayToolPointerEvent& ev,
                              const clay::ext::ToolHost& toolHost) -> bool {
        (void)ev;
        s.SyncFromHost(toolHost);
        if (!s.isStroking)
            return false;

        s.isStroking = false;
        toolHost.SetWantsPointerCapture(false);
        s.CommitStroke(host, toolHost);
        return true;
    };

    spec.onScroll = [hotState](DragToolState& s,
                               float delta,
                               const ClayViewportCamera&,
                               const clay::ext::ToolHost& toolHost) -> bool {
        s.LoadHotStateOnce(hotState);
        s.SyncFromHost(toolHost);
        const float step = delta > 0.0f ? 0.05f : -0.05f;
        s.hardness = std::clamp(s.hardness + step, 0.0f, 1.0f);
        s.SaveHotState(hotState);
        return true;
    };

    spec.onKeyDown = [](DragToolState& s,
                        ClayKeyCode,
                        uint32_t,
                        const ClayViewportCamera&,
                        const clay::ext::ToolHost& toolHost) -> bool {
        s.SyncFromHost(toolHost);
        return false;
    };

    spec.onKeyUp = [](DragToolState& s,
                      ClayKeyCode,
                      uint32_t,
                      const ClayViewportCamera&,
                      const clay::ext::ToolHost& toolHost) -> bool {
        s.SyncFromHost(toolHost);
        return false;
    };

    spec.onDrawOverlay = [](DragToolState& s,
                            const ClayViewportCamera&,
                            const clay::ext::OverlayDrawer& drawer,
                            const clay::ext::ToolHost& toolHost) {
        if (!clay::ShouldDrawDragBrushCircle(s.isStroking))
            return;
        clay::ext::ToolRaycastHit hit{};
        float worldRadius = 0.0f;
        float worldPerPixel = 0.0f;
        if (!toolHost.Brush().GetBrushHit(hit, &worldRadius, &worldPerPixel) || worldRadius <= 0.0f)
            return;
        DrawBrushSurfaceRing(drawer, hit.point, hit.normal, worldRadius, "drag");
    };

    spec.collectOptions = [](const DragToolState& s, std::vector<clay::ext::ToolOptionValue>& opts) {
        opts.clear();

        {
            clay::ext::ToolOptionValue o;
            o.id = "mode";
            o.label = "Mode";
            o.kind = CLAY_TOOL_OPT_ENUM;
            o.stringValue = DragModeName(s.mode);
            o.enumOptions = {"Grab", "Slide"};
            o.tooltip = "Grab moves vertices in the screen plane. Slide walks vertices along the pinned stroke-start surface.";
            o.optionFlags = CLAY_TOOL_OPT_FLAG_SEGMENTED;
            opts.push_back(std::move(o));
        }
        {
            clay::ext::ToolOptionValue o;
            o.id = "falloffSurface";
            o.label = "Surface";
            o.kind = CLAY_TOOL_OPT_TOGGLE;
            o.boolValue = (s.falloffType == DragFalloffType::Surface);
            o.tooltip = "Brush membership and falloff follow connected surface distance from the hit point.";
            opts.push_back(std::move(o));
        }
        {
            clay::ext::ToolOptionValue o;
            o.id = "falloffWorld";
            o.label = "World";
            o.kind = CLAY_TOOL_OPT_TOGGLE;
            o.boolValue = (s.falloffType == DragFalloffType::World);
            o.tooltip = "Brush membership and falloff use straight-line world distance from the hit point.";
            opts.push_back(std::move(o));
        }
        {
            clay::ext::ToolOptionValue o;
            o.id = "brushSize";
            o.label = "Radius";
            o.kind = CLAY_TOOL_OPT_FLOAT;
            o.floatValue = s.cachedBrushSize;
            o.minValue = kMinBrushSize;
            o.maxValue = kMaxBrushSize;
            o.defaultValue = s.cachedDefaultBrushSize;
            o.tooltip = "Screen-space brush radius in pixels, converted to world radius at the surface hit depth.";
            o.optionFlags = CLAY_TOOL_OPT_FLAG_HAS_DEFAULT | CLAY_TOOL_OPT_FLAG_NO_PERSIST;
            opts.push_back(std::move(o));
        }
        {
            clay::ext::ToolOptionValue o;
            o.id = "relaxStrength";
            o.label = "Relax Strength";
            o.kind = CLAY_TOOL_OPT_FLOAT;
            o.floatValue = s.relaxStrength;
            o.minValue = 0.01f;
            o.maxValue = 1.0f;
            o.defaultValue = 0.1f;
            o.tooltip = "Strength used for Shift-start relax strokes. Higher smooths positions more aggressively.";
            o.optionFlags = CLAY_TOOL_OPT_FLAG_HAS_DEFAULT;
            opts.push_back(std::move(o));
        }
        {
            clay::ext::ToolOptionValue o;
            o.id = "hardness";
            o.label = "Hardness";
            o.kind = CLAY_TOOL_OPT_FLOAT;
            o.floatValue = s.hardness;
            o.minValue = 0.0f;
            o.maxValue = 1.0f;
            o.defaultValue = 0.0f;
            o.tooltip = "Brush falloff hardness. Higher keeps more of the radius near full strength; lower gives a softer edge.";
            o.optionFlags = CLAY_TOOL_OPT_FLAG_HAS_DEFAULT;
            opts.push_back(std::move(o));
        }

        if (s.mode == DragBrushMode::Slide) {
            const DragSlideSolverSettings d;
            const DragSlideSolverSettings& cur = s.slideSolverSettings;
            opts.push_back(MakeSlideFloatOption(
                "slideSupportRings", "Support Rings", cur.supportRings, d.supportRings, 1.0f,
                "Topology rings included around the grabbed vertices. Higher gives the sheet more room to distribute motion, but costs more."));
            opts.push_back(MakeSlideFloatOption(
                "slideMaxSolverVertices", "Max Solver Vertices", cur.maxSolverVertices, d.maxSolverVertices, 100.0f,
                "Hard cap for the local solver patch. If the cap is hit, outer support can be truncated; raise for large dense strokes."));
            opts.push_back(MakeSlideFloatOption(
                "slideMaxSubsteps", "Max Substeps", cur.maxSubsteps, d.maxSubsteps, 1.0f,
                "Maximum internal replay steps from stroke start to current drag. More helps long pulls follow curved surfaces, but costs more."));
            opts.push_back(MakeSlideFloatOption(
                "slideIterations", "Iterations", cur.iterationsPerSubstep, d.iterationsPerSubstep, 1.0f,
                "Solver iterations per internal substep. More lets goal, edge, smoothing, and angle constraints converge more fully."));
            opts.push_back(MakeSlideFloatOption(
                "slideWalkLimit", "Walk Limit", cur.surfaceWalkCrossingLimit, d.surfaceWalkCrossingLimit, 1.0f,
                "Maximum triangle crossings for one surface-walk chunk. Raise if vertices stop on tiny triangles or tight folds."));
            opts.push_back(MakeSlideFloatOption(
                "slideSubstepScale", "Substep Rest Scale", cur.maxSubstepRestScale, d.maxSubstepRestScale, 0.01f,
                "Target drag distance per substep, measured in average rest edge lengths. Lower is smoother around curvature; higher is faster."));
            opts.push_back(MakeSlideFloatOption(
                "slideSurfaceStepScale", "Surface Step Scale", cur.maxSurfaceStepRestScale, d.maxSurfaceStepRestScale, 0.01f,
                "Surface-walk chunk length, measured in average rest edge lengths. Lower avoids overshooting sharp folds but increases walk calls."));
            opts.push_back(MakeSlideFloatOption(
                "slideFieldSmoothingIterations", "Field Smooth Iters", cur.fieldSmoothingIterations, d.fieldSmoothingIterations, 1.0f,
                "Connection-aware smoothing passes for the transported direction field. More coherence, but too much can over-diffuse into pockets."));
            opts.push_back(MakeSlideFloatOption(
                "slideFieldSmoothingStrength", "Field Smooth", cur.fieldSmoothingStrength, d.fieldSmoothingStrength, 0.01f,
                "Neighbor influence per field-smoothing pass. Higher pulls each triangle direction toward nearby triangles."));
            opts.push_back(MakeSlideFloatOption(
                "slideFieldSmoothingPreserve", "Field Preserve", cur.fieldSmoothingPreserve, d.fieldSmoothingPreserve, 0.01f,
                "Weight preserving the original transported field during smoothing. Higher resists over-smoothing and local direction drift."));
            opts.push_back(MakeSlideFloatOption(
                "slideFieldCurvatureFalloff", "Field Curvature Falloff", cur.fieldSmoothingCurvatureFalloff, d.fieldSmoothingCurvatureFalloff, 0.01f,
                "Reduces field smoothing across face pairs with different normals. Zero smooths freely across folds; higher protects creases/insets."));
            opts.push_back(MakeSlideFloatOption(
                "slideGoalStiffness", "Goal Stiffness", cur.goalStiffness, d.goalStiffness, 0.01f,
                "How strongly grabbed vertices chase their surface-walk targets each iteration. Higher is snappier but can expose walk clamping."));
            opts.push_back(MakeSlideFloatOption(
                "slideEdgeTension", "Edge Tension", cur.edgeTensionStiffness, d.edgeTensionStiffness, 0.01f,
                "Stretch-only edge stiffness. Higher pulls lagging connected vertices along like fabric; zero disables stretch resistance."));
            opts.push_back(MakeSlideFloatOption(
                "slideCompressionBarrierRatio", "Compression Barrier Ratio", cur.edgeCompressionBarrierRatio, d.edgeCompressionBarrierRatio, 0.01f,
                "Fraction of rest length where compressed edges start pushing back. Lower allows more compression before resistance."));
            opts.push_back(MakeSlideFloatOption(
                "slideCompressionBarrier", "Compression Barrier", cur.edgeCompressionBarrierStiffness, d.edgeCompressionBarrierStiffness, 0.01f,
                "Stiffness used once an edge compresses past the barrier ratio. Higher fights collapse but can add sideways jitter."));
            opts.push_back(MakeSlideFloatOption(
                "slideCompressionRampStart", "Compression Ramp Start", cur.compressionRampStart, d.compressionRampStart, 0.01f,
                "Incident-edge compression where compression-weighted smoothing begins to engage."));
            opts.push_back(MakeSlideFloatOption(
                "slideCompressionRampEnd", "Compression Ramp End", cur.compressionRampEnd, d.compressionRampEnd, 0.01f,
                "Incident-edge compression where compression-weighted smoothing reaches full weight."));
            opts.push_back(MakeSlideFloatOption(
                "slideCompressionLaplacian", "Compression Laplacian", cur.compressionLaplacianStiffness, d.compressionLaplacianStiffness, 0.01f,
                "Smooths compressed vertices toward their neighbor average. Helps bunching, but high values can pull motion sideways or leave pockets behind."));
            opts.push_back(MakeSlideFloatOption(
                "slideMotionLaplacian", "Motion Laplacian", cur.motionLaplacianStiffness, d.motionLaplacianStiffness, 0.01f,
                "Smooths each vertex displacement toward neighboring displacements at the end of every solver iteration. Helps large-drag jaggedness."));
            opts.push_back(MakeSlideFloatOption(
                "slideAngleStiffness", "Angle Stiffness", cur.angleStiffness, d.angleStiffness, 0.01f,
                "Preserves triangle shape proportions in compressed regions without area locking. Helps shear, but too much can resist sliding."));
        }
    };

    spec.onOptionChanged = [hotState](DragToolState& s,
                                      const std::string& id,
                                      const ClayToolOptionDesc& value,
                                      const clay::ext::ToolHost& toolHost) {
        s.LoadHotStateOnce(hotState);
        ApplyDragOption(s, id, value, toolHost);
        s.SyncFromHost(toolHost);
        s.SaveHotState(hotState);
    };

    spec.onDrawPropertyUi = [hotState](DragToolState& s,
                                       const clay::ext::UiBuilder& ui,
                                       const clay::ext::ToolHost& toolHost) -> bool {
        return DrawDragPropertyUi(s, hotState, ui, toolHost);
    };

    spec.isActive = [](const DragToolState& s) -> bool {
        return s.isStroking;
    };

    spec.collectHotkeyHints = [](const DragToolState&, std::vector<clay::ext::HotkeyHintSpec>& hints) {
        hints.push_back({
            "drag.move", "", "", "Drag Vertices", "Mouse",
            "Move vertices inside the brush radius.", "LMB Drag", 2, true, ""
        });
        hints.push_back({
            "drag.relax", "", "", "Relax Stroke", "Mouse",
            "Relax vertices inside the brush radius.", "Shift + LMB Drag", 3, true, ""
        });
    };

    spec.queryDebugStateJson = [](const DragToolState& s) -> std::string {
        return clay::ext::Json::Object({
            {"tool", "drag"},
            {"brushSize", static_cast<double>(s.cachedBrushSize)},
            {"wantsPointerCapture", s.isStroking || s.cachedBrushResizing},
            {"mode", DragModeName(s.mode)},
            {"falloff", DragFalloffName(s.falloffType)},
            {"strokeActive", s.isStroking},
            {"slideWalkCalls", s.lastSlideWalkStats.walkCalls},
            {"slideWalkSteps", s.lastSlideWalkStats.walkSteps},
        }).Dump();
    };

    return tools.RegisterTool(host, std::move(spec), error);
}

} // namespace clay::sculpting
