#pragma once

#include "RetopoDefinition.h"
#include "RetopoHostContext.h"
#include "RetopoMeshIndex.h"
#include "meshing/RetopoTubeBuilder.h"
#include "tool/RetopoAppendageBuilder.h"
#include "tool/RetopoBakedMeshOverlay.h"
#include "tool/RetopoBoundarySpanGesture.h"
#include "tool/RetopoEditController.h"
#include "tool/RetopoGuideModel.h"
#include "tool/RetopoGuidePicker.h"
#include "tool/RetopoGuideRenderer.h"
#include "tool/RetopoMeshPreview.h"
#include "tool/RetopoStrokeBuilder.h"
#include "tool/RetopoSurfaceProjector.h"
#include "tool/RetopoSymmetry.h"

#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace clay::retopo {

class RetopoTool {
public:
    RetopoTool();
    ~RetopoTool();

    bool IsAwaitingLaunchDecision() const { return !pendingLaunchMeshId_.empty(); }
    bool IsAwaitingDefinitionDecision() const { return awaitingDefinitionDecision_; }
    const std::string& DefinitionRecoveryError() const { return definitionRecoveryError_; }
    const std::string& TubeGuideGenerationError() const { return tubeGuideGenerationError_; }
    std::span<const int> SelectedGuideIds() const { return selectedGuideIds_; }

    void HandleModalChoice(std::string_view optionId,
                           std::string_view value,
                           const clay::ext::ActionModalHost* modalHost);

    void Activate(const clay::ext::ToolHost& toolHost);
    void Deactivate(const clay::ext::ToolHost& toolHost);
    void OnSceneWillChange();

    bool OnPointerDown(const ClayToolPointerEvent& ev,
                       const clay::ext::ToolHost& toolHost);
    bool OnPointerMove(const ClayToolPointerEvent& ev,
                       const clay::ext::ToolHost& toolHost);
    bool OnPointerUp(const ClayToolPointerEvent& ev,
                     const clay::ext::ToolHost& toolHost);
    void CancelSelectionGesture(const clay::ext::ToolHost& toolHost);
    bool OnKeyDown(ClayKeyCode keyCode,
                   uint32_t modifiers,
                   const ClayViewportCamera& view,
                   const clay::ext::ToolHost& toolHost);
    void Update(const clay::ext::ToolHost& toolHost);
    void OnHistoryChanged(const clay::ext::ToolHost& toolHost);

    void ApplyToolSession(const clay::ext::ToolHost& toolHost);
    void CancelToolSession(const clay::ext::ToolHost& toolHost);

    void BuildViewportOverlay(const ClayViewportCamera& view,
                              const clay::ext::OverlayDrawer& drawer,
                              const clay::ext::ToolHost& toolHost);

    void BuildPropertyEditorOptions(std::vector<clay::ext::ToolOptionValue>& options) const;
    bool DrawPropertyEditorUI(const clay::ext::UiBuilder& ui,
                              const clay::ext::ToolHost& toolHost);
    void OnOptionChanged(const std::string& optionId,
                         const ClayToolOptionDesc& value,
                         const clay::ext::ToolHost& toolHost);

    void CollectHotkeyHints(std::vector<clay::ext::HotkeyHintSpec>& hints) const;
    bool IsActive() const;
    std::string QueryToolDebugStateJson() const;

    std::string SerializeHotStateJson() const;
    bool DeserializeHotStateJson(std::string_view jsonText, std::string& outError);

private:
    enum class Gesture {
        None,
        PickGuide,
        MarqueeGuides,
        DrawStroke,
        DrawOrPromoteBoundarySpan,
        PendingAnchor,
        DragAnchor,
        NudgeSegment,
        AdjustDensity,
        PromoteBoundarySpan,
        SliceThroughMesh,
        DragPole,
        OffsetLoop,
        SlideLoop,
        DrawSpine,
    };

    enum class StrokeMode {
        Path = 0,
        Spine = 1,
    };

    enum class FieldGuideMode {
        FlowGuide = 0,
        HardEdge = 1,
    };

    bool IsFieldGuidedMode() const {
        return settings_.solverMode == RetopoSolverMode::FieldGuided;
    }

    struct ViewportState {
        ClayViewportCamera view{};
        CameraState camera;
        int width = 1;
        int height = 1;
        bool valid = false;
    };

    struct ScreenDragGesture {
        Vec2 startScreen = {0.0f, 0.0f};
        Vec2 startLocal = {0.0f, 0.0f};
        Vec2 currentScreen = {0.0f, 0.0f};
        Vec2 currentLocal = {0.0f, 0.0f};
        bool moved = false;

        void Begin(Vec2 screen, Vec2 local) {
            startScreen = screen;
            startLocal = local;
            currentScreen = screen;
            currentLocal = local;
            moved = false;
        }

        void Update(Vec2 screen, Vec2 local, float moveThresholdPixels) {
            currentScreen = screen;
            currentLocal = local;
            if (Distance(local, startLocal) > moveThresholdPixels)
                moved = true;
        }

        void Clear() {
            startScreen = {};
            startLocal = {};
            currentScreen = {};
            currentLocal = {};
            moved = false;
        }
    };

    struct SliceGuideSegment {
        std::vector<SurfacePoint> controls;
        bool closed = false;
        bool fromClosedLoop = false;
    };

    ViewportState CurrentViewportState(const ClayViewportCamera* viewOverride = nullptr) const;
    void SetStatus(const clay::ext::ToolHost* toolHost,
                   const std::string& message,
                   ClayStatusSeverity severity = CLAY_SEVERITY_INFO) const;
    bool ExecuteHostCommand(const clay::ext::ToolHost* toolHost,
                            const char* commandId,
                            const Json& args,
                            Json* outResult = nullptr,
                            std::string* outError = nullptr) const;
    void SyncHostSymmetryFromTool() const;
    void PullHostSymmetryIntoTool();
    void CacheHotState() const;

    bool DefinitionChangedExternally() const;
    void CaptureDefinitionWatch();

    void ChangeOption(const std::string& optionId,
                      const ClayToolOptionDesc& value,
                      const clay::ext::ToolHost* toolHost);
    bool LoadDefinition(const clay::ext::ToolHost* toolHost);
    bool PersistDefinition(const clay::ext::ToolHost* toolHost);
    bool ResolveDefinitionBindings(Snapshot& snapshot);
    bool ChooseLaunchMode(std::string_view mode,
                          const clay::ext::ToolHost* toolHost,
                          const clay::ext::ActionModalHost* modalHost = nullptr);
    bool RequireDefinitionForEditing(const clay::ext::ToolHost* toolHost);
    bool ChooseDefinition(std::string_view choice,
                          const clay::ext::ToolHost* toolHost);
    void SuspendMissingDefinition(const clay::ext::ToolHost* toolHost);
    void ClearTransientState();
    void ClearGesture();
    void ClearTransientHover();
    void BeginPickedAnchorDrag(const clay::ext::ToolHost& toolHost);
    void BeginPickedGuideDrag(const ViewportState& state,
                              const clay::ext::ToolHost& toolHost);
    void SelectGuide(int id, bool additive);
    void PruneGuideSelection();
    void FinishGuideMarquee(Vec2 screen, Vec2 local, const ViewportState& state);
    void BuildGuideMarqueeOverlay(const ClayViewportCamera& view,
                                  const clay::ext::OverlayDrawer& drawer) const;
    int ResolvedGuideDivisions(const Segment& segment) const;
    void RefreshDensityBaseline();
    bool BeginDensitySlider(const ClayToolPointerEvent& ev);
    void UpdateDensitySlider(Vec2 local);
    void FinishDensitySlider(Vec2 local, const clay::ext::ToolHost& toolHost);
    void BuildDensitySliderOverlay(const ClayViewportCamera& view,
                                   const clay::ext::OverlayDrawer& drawer) const;
    void MarkDivisionPreviewDirty();
    bool ApplyDivisionOverridesToMeshingSnapshot();
    float DepthBias() const;
    void CommitGuideEdit(const Snapshot& before,
                         bool changed,
                         const std::string& actionName,
                         const clay::ext::ToolHost* toolHost,
                         bool previewCurrent = false);
    void CommitGuideEdit(const RetopoEditCommit& commit,
                         const clay::ext::ToolHost* toolHost);
    void GenerateTubeGuides(const clay::ext::ToolHost* toolHost);
    void ClearTubeGuideWarning();
    MeshingGuideView ActiveMeshingGuideView();
    void ProjectSymmetryLineMeshingSnapshot(int firstVirtualSegmentId);
    SurfacePoint ProjectSymmetryLineSurfacePoint(SurfacePoint point) const;
    void MarkMeshPreviewDirty();
    void RebuildMeshingSnapshot(RetopoSurfaceProjector::PatchChartBatch& charts);
    void EnsureMeshPreview(bool retainValidGeometry = false);
    bool BakeMeshPreview(const clay::ext::ToolHost* toolHost);
    void DoneTool(const clay::ext::ToolHost* toolHost);
    std::shared_ptr<const RetopoMeshIndex> ActiveOutputMesh(bool acquireBvh = false) const;
    void CaptureActiveOutputMeshFromSelection();
    void HideActiveOutputMeshForTool();
    void RestoreHiddenOutputMeshes();
    void UpdateActiveBoundaryConstraints();
    void RefreshActiveBoundaryConstraints();
    float SymmetryMergeThreshold() const;
    float SymmetryConstraintTolerance() const;
    bool ApplySymmetryConstraintsToGuides();
    void CommitSymmetryConstraintEdit(const std::string& actionName,
                                      const clay::ext::ToolHost* toolHost);
    void RefreshSymmetryGuideSurface(Vec2 screen);
    void BindSymmetryReference(std::string id);
    void RefreshSymmetryFrame();
    std::string SymmetryGuideObjectId() const;
    std::optional<SurfacePoint> SymmetryLinePreselectPoint(
        const CameraState& camera,
        int viewportWidth,
        int viewportHeight) const;
    void BuildSymmetrySurfaceGuide(const clay::ext::OverlayDrawer& drawer,
                                   float clipDepthBias) const;

    void BuildSliceGestureOverlay(const clay::ext::OverlayDrawer& drawer,
                                  float clipDepthBias) const;
    void UpdateSlicePreview(Vec2 screen,
                            Vec2 local,
                            const ViewportState& state);
    std::vector<SliceGuideSegment> BuildSliceGuideSegments(
        const std::vector<SurfacePoint>& controls) const;
    int AddSliceGuideSegment(SliceGuideSegment segment, int explicitLoopId = 0);
    int ActiveSelectedLoopId() const;
    int ResolveTargetLoopId() const;
    void SelectWholeLoop(int loopId, bool additive);
    std::vector<RetopoMeshPole> InteractableMeshPoles() const;
    std::optional<RetopoMeshPole> PickMeshPole(
        Vec2 local,
        const CameraState& camera,
        int viewportWidth,
        int viewportHeight) const;
    bool BeginPoleDrag(const RetopoMeshPole& pole, Vec2 local);
    void UpdatePoleDrag(Vec2 screen, Vec2 local);
    void FinishPoleDrag(Vec2 screen, Vec2 local,
                        const clay::ext::ToolHost& toolHost);
    bool BeginOffsetLoop(int loopId, Vec2 startLocal,
                         const clay::ext::ToolHost* toolHost);
    void UpdateOffsetLoop(Vec2 screen, Vec2 local, const ViewportState& state);
    bool FinishOffsetLoop(const clay::ext::ToolHost* toolHost);
    void BuildOffsetLoopOverlay(const clay::ext::OverlayDrawer& drawer,
                                float clipDepthBias) const;
    bool BeginLoopSlide(int loopId, Vec2 startScreen);
    void UpdateLoopSlide(Vec2 screen);
    void FinishLoopSlide(const clay::ext::ToolHost& toolHost);
    void SyncResolutionSettingsToMesh();
    void BeginSpineStroke(Vec2 screen, Vec2 local, const SurfacePoint& startPoint);
    void UpdateSpineStroke(Vec2 screen, Vec2 local);
    bool FinishSpineStroke(Vec2 screen, Vec2 local,
                           const clay::ext::ToolHost& toolHost);
    void BuildSpineStrokeOverlay(const clay::ext::OverlayDrawer& drawer,
                                 float clipDepthBias) const;
    bool FinishDrawStroke(Vec2 screen,
                          Vec2 local,
                          const CameraState& camera,
                          int viewportWidth,
                          int viewportHeight,
                          const clay::ext::ToolHost& toolHost);
    bool FinishSliceThroughMesh(Vec2 screen,
                                Vec2 local,
                                const ViewportState& state,
                                const clay::ext::ToolHost& toolHost);
    bool HandleCtrlClickAt(Vec2 local,
                           const CameraState& camera,
                           int viewportWidth,
                           int viewportHeight,
                           const clay::ext::ToolHost& toolHost);
    const PatchFace* FindActivePatchFace(int faceId);
    bool SetActivePatchSuppressed(int faceId, bool suppressed);
    int PickSuppressedPatchMarker(Vec2 local,
                                  const CameraState& camera,
                                  int viewportWidth,
                                  int viewportHeight);
    int PickLivePatchFace(Vec2 local,
                          const CameraState& camera,
                          int viewportWidth,
                          int viewportHeight);
    void UpdateIdleHover(Vec2 local,
                         const CameraState& camera,
                         int viewportWidth,
                         int viewportHeight,
                         bool editModifier,
                         bool deleteModifier);

    bool DeleteAnchorAt(Vec2 local,
                        const CameraState& camera,
                        int viewportWidth,
                        int viewportHeight,
                        const clay::ext::ToolHost& toolHost);
    bool DeleteSegmentAt(Vec2 local,
                         const CameraState& camera,
                         int viewportWidth,
                         int viewportHeight,
                         float thresholdPixels,
                         const clay::ext::ToolHost& toolHost);

    RetopoSettings settings_;
    RetopoGuideModel guides_;
    RetopoSurfaceProjector projector_;
    RetopoGuidePicker picker_;
    RetopoStrokeBuilder strokes_;
    RetopoEditController edits_;
    RetopoGuideRenderer renderer_;
    RetopoMeshSettings meshSettings_;
    RetopoSymmetrySettings symmetry_;
    std::string symmetryReferenceId_;
    uint64_t symmetryRefIdentityRev_ = 0u;
    uint64_t symmetryRefTransformRev_ = 0u;
    bool symmetryFrameBound_ = false;
    bool symmetryFrameValid_ = false;
    RetopoMeshPreview meshPreview_;
    RetopoBakedMeshOverlay bakedMeshOverlay_;
    HoverState hover_;
    RetopoBoundarySpanGesture boundarySpan_;
    ScreenDragGesture sliceGesture_;
    bool sliceFrontmostOnly_ = true;
    Vec2 lastSlicePreviewLocal_ = {};
    std::vector<std::vector<SurfacePoint>> slicePreviewLoops_;
    Vec2 lastCursorLocal_ = {};
    Vec2 lastCursorScreen_ = {};
    ClayViewportCamera lastViewport_{};
    bool hasLastViewport_ = false;

    int poleDragPatchId_ = -1;
    std::vector<int> poleDragAnchorCycle_;
    std::optional<Snapshot> poleDragBefore_;
    bool poleDragChanged_ = false;

    int offsetLoopId_ = 0;
    Vec2 offsetLoopStartLocal_ = {};
    Vec3 offsetLoopCenterWorld_ = {};
    bool offsetLoopClosed_ = true;
    std::vector<SurfacePoint> offsetLoopSource_;
    std::vector<SurfacePoint> offsetLoopPreview_;

    int slideLoopId_ = 0;
    std::optional<Snapshot> slideLoopBefore_;
    SurfacePoint slideLoopStartPoint_;
    std::unordered_map<int, SurfacePoint> slideLoopOriginalAnchors_;
    std::unordered_map<int, std::vector<SurfacePoint>> slideLoopOriginalControls_;
    bool slideLoopChanged_ = false;

    StrokeMode strokeMode_ = StrokeMode::Path;
    FieldGuideMode fieldGuideMode_ = FieldGuideMode::FlowGuide;
    bool activeStrokeHardEdge_ = true;
    std::vector<SurfacePoint> spineRawPoints_;
    Vec2 lastSpineSampleLocal_ = {};
    Vec2 lastSpinePreviewLocal_ = {};
    RetopoAppendageResult spinePreview_;

    ScreenDragGesture marqueeGesture_;
    bool marqueeAdditive_ = false;
    uint64_t marqueeViewportPickId_ = 0u;
    Gesture gesture_ = Gesture::None;
    std::vector<int> selectedGuideIds_;
    Vec2 pointerDownLocal_{};
    int pendingPickAnchor_ = -1;
    int pendingPickGuide_ = -1;
    std::optional<SegmentHit> pendingPickHit_;
    bool pendingPickAdditive_ = false;

    std::unordered_map<int, int> densityBaselineCounts_;
    float densityFactor_ = 1.0f;
    float densityEntryFactor_ = 1.0f;
    float densityTrackStart_ = 0.0f;
    float densityTrackEnd_ = 1.0f;
    std::optional<Snapshot> densityBefore_;
    bool densityHadValidMesh_ = false;
    uint64_t densityViewportPickId_ = 0u;
    bool committingDivisions_ = false;

    std::string pendingLaunchMeshId_;
    std::string tubeGuideGenerationError_;
    std::string activeOutputMeshId_;
    RetopoMeshStamp activeOutputMeshStamp_{};
    std::string definitionId_;
    bool definitionMissing_ = false;
    bool awaitingDefinitionDecision_ = false;
    std::string definitionRecoveryError_;
    RetopoDefinition definition_;
    uint64_t definitionIdentityRev_ = 0u;
    bool hasDefinitionWatch_ = false;
    bool persistingDefinition_ = false;
    bool cancelingSession_ = false;

    std::string symmetryGuideObjectId_;
    std::optional<SurfacePoint> symmetryGuideSurfacePoint_;
    mutable struct SymmetryContourCache {
        std::string objectId;
        RetopoMeshStamp meshStamp;
        Mat4 localToWorld;
        RetopoSymmetryAxis axis = RetopoSymmetryAxis::X;
        std::vector<Vec3> lineVerts;
        std::vector<ColorRGBA8> lineColors;
        bool valid = false;
    } symmetryContourCache_;

    Snapshot meshingSnapshot_;
    bool meshingSnapshotValid_ = false;
    bool hasTubeGuideBands_ = false;
    std::string meshingSnapshotError_;
    std::unordered_map<std::string, bool> hiddenOutputMeshVisibility_;
};

bool RegisterRetopoTool(const clay::ext::HostContext& host,
                        clay::ext::ToolsRegistry& toolsRegistry,
                        std::string& outError);

} // namespace clay::retopo
