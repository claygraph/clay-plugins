#include "SculptTool.h"

#include "MeshSnapshot.h"
#include "SculptMath.h"
#include "SculptingScale.h"
#include "StrokeCommit.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace clay::sculpting {

namespace {

constexpr float kStrokeSampleSpacingBrushFraction = 0.25f;
constexpr float kMinStrokeSampleSpacingPx = 4.0f;
constexpr float kMaxStrokeSampleSpacingPx = 32.0f;

const char* SculptModeName(SculptMode mode) noexcept {
    switch (mode) {
        case SculptMode::Push:   return "Push";
        case SculptMode::Smooth: return "Smooth";
        case SculptMode::Pull:
        default:                 return "Pull";
    }
}

float StrokeSampleSpacing(float brushSize) noexcept {
    float spacing = brushSize * kStrokeSampleSpacingBrushFraction;
    if (!std::isfinite(spacing))
        spacing = kMinStrokeSampleSpacingPx;
    return std::clamp(spacing, kMinStrokeSampleSpacingPx, kMaxStrokeSampleSpacingPx);
}

float SanitizePressure(float rawPressure) noexcept {
    if (!std::isfinite(rawPressure) || rawPressure <= 0.0f)
        return 1.0f;
    return std::clamp(rawPressure, 0.0f, 1.0f);
}

bool ComputeDefaultBrushSizeForMesh(const clay::ext::Scene& scene,
                                    const clay::ext::ToolHost& toolHost,
                                    const std::string& primPath,
                                    float& outPixels) {
    // Safe viewport validity probe (ScreenToRay returns false cleanly when no
    // valid 3D viewport camera is attached).
    Ray probeRay{};
    ClayViewportCamera probeCamera{};
    if (!toolHost.ScreenToRay(probeCamera, 0.0f, 0.0f, probeRay))
        return false;

    BBox3 bounds{};
    if (!TryGetMeshWorldBounds(scene, primPath, bounds))
        return false;

    const Vec3 center = bounds.Center();
    const float diag = bounds.Extent().Length();
    if (!std::isfinite(diag) || diag <= 1.0e-6f)
        return false;

    const clay::ext::BrushToolHost brush = toolHost.Brush();
    if (!brush.Valid())
        return false;

    const float curSize = brush.GetBrushSize();
    if (!std::isfinite(curSize) || curSize <= 1.0e-4f)
        return false;

    const float worldRadius = brush.GetBrushWorldRadius(center);
    if (!std::isfinite(worldRadius) || worldRadius <= 0.0f)
        return false;

    const float unitsPerPixel = worldRadius / curSize;
    if (!std::isfinite(unitsPerPixel) || unitsPerPixel <= 1.0e-9f)
        return false;

    outPixels = DefaultBrushRadiusPixels(diag / unitsPerPixel, 0.0f);
    return true;
}

struct SculptToolState {
    // --- Brush parameters ---
    SculptMode mode = SculptMode::Pull;
    float strength = 0.05f;
    float strengthDefault = 0.05f;
    float strengthMin = 0.001f;
    float strengthMax = 0.5f;
    float strengthDragSpeed = 0.001f;
    float strengthScrollStep = 0.005f;
    float relaxStrength = 0.5f;
    float hardness = 0.5f;
    bool initializedFromHotState = false;

    // --- Cached host brush state ---
    float cachedBrushSize = 50.0f;
    float cachedBrushSizeDefault = 50.0f;
    bool cachedBrushResizing = false;
    bool ctrlHeld = false;

    // --- Per-mesh remembered brush state ---
    struct MeshBrushState {
        float brushSize = 50.0f;
        float brushSizeDefault = 50.0f;
        float strength = 0.05f;
        double metersPerUnit = 0.0;
    };
    std::unordered_map<std::string, MeshBrushState> seenMeshState;
    std::string activeMeshPath;
    double adaptiveDefaultsMetersPerUnit = 0.0;
    bool needsBrushResetOnNextMesh = false;

    // --- Stroke state ---
    bool isStroking = false;
    SculptMode activeStrokeMode = SculptMode::Pull;
    std::string strokePrimPath;
    std::string strokeName;
    MeshSnapshot strokeSnapshot;
    Mat4 strokeWorldTransform = Mat4::Identity();
    Mat4 strokeInvWorldTransform = Mat4::Identity();
    bool hasStrokeSample = false;
    bool hasAppliedStrokeSample = false;
    float lastStrokeSampleX = 0.0f;
    float lastStrokeSampleY = 0.0f;
    bool hasStrokeBrushHit = false;
    BrushHitResult lastStrokeBrushHit;

    // --- Per-vertex stroke data ---
    struct VertexStrokeData {
        uint32_t stableId = CLAY_INVALID_INDEX;
        Vec3 originalPos;
        Vec3 currentPos;
        float maxDisplacement = 0.0f;
    };
    std::unordered_map<int, VertexStrokeData> vertexStrokeData;
    std::unordered_map<int, Vec3> vertexNormals;

    // --- Reusable scratch buffers ---
    BrushQueryScratch queryScratch;
    SculptSmoothScratch sculptSmoothScratch;
    std::vector<int> missingVerticesScratch;
    std::unordered_map<int, Vec3> computedNormalsScratch;
    std::vector<Vec2> displacementSamplesScratch;
    std::vector<Vec2> singleSampleScratch;
    std::vector<int> smoothDirtyVertsScratch;
    std::vector<Vec3> smoothPreviewPositionsScratch;
    std::vector<uint32_t> dirtyStableIdsScratch;
    std::vector<Vec3> previewPositionsScratch;
    std::unordered_map<uint32_t, size_t> dirtySlotByStableIdScratch;

    void LoadHotStateOnce(const std::shared_ptr<SculptHotState>& hotState) noexcept {
        if (initializedFromHotState || !hotState)
            return;
        mode = hotState->mode;
        strength = hotState->strength;
        relaxStrength = hotState->relaxStrength;
        hardness = hotState->hardness;
        initializedFromHotState = true;
    }

    void SaveHotState(const std::shared_ptr<SculptHotState>& hotState) const noexcept {
        if (!hotState)
            return;
        hotState->mode = mode;
        hotState->strength = strength;
        hotState->relaxStrength = relaxStrength;
        hotState->hardness = hardness;
    }

    void SyncFromHost(const clay::ext::ToolHost& toolHost) noexcept {
        const clay::ext::BrushToolHost brush = toolHost.Brush();
        if (!brush.Valid())
            return;
        const float sz = brush.GetBrushSize();
        if (std::isfinite(sz) && sz > 0.0f)
            cachedBrushSize = sz;
        const float defSz = brush.GetDefaultBrushSize();
        if (std::isfinite(defSz) && defSz > 0.0f && cachedBrushSizeDefault <= 0.0f)
            cachedBrushSizeDefault = defSz;
        cachedBrushResizing = brush.IsBrushResizing();
    }

    void SaveActiveMeshState(const clay::ext::ToolHost& toolHost) {
        if (activeMeshPath.empty())
            return;
        SyncFromHost(toolHost);
        MeshBrushState& saved = seenMeshState[activeMeshPath];
        saved.brushSize = cachedBrushSize;
        saved.brushSizeDefault = cachedBrushSizeDefault;
        saved.strength = strength;
        saved.metersPerUnit = adaptiveDefaultsMetersPerUnit;
    }

    void SyncMeshDefaults(const clay::ext::HostContext& hostCtx,
                          const clay::ext::ToolHost& toolHost) {
        SyncFromHost(toolHost);
        clay::ext::Scene scene(hostCtx);
        const std::string meshPath = ResolveActiveMeshPath(hostCtx);
        const double metersPerUnit = SculptingStageMetersPerUnit(scene);
        const bool sameStageScale =
            adaptiveDefaultsMetersPerUnit > 0.0 &&
            std::fabs(metersPerUnit - adaptiveDefaultsMetersPerUnit) <= 1.0e-9;

        if (meshPath == activeMeshPath && sameStageScale)
            return;

        if (!activeMeshPath.empty())
            SaveActiveMeshState(toolHost);

        const SculptingAdaptiveDefaults defaults =
            BuildSculptingAdaptiveDefaults(scene, meshPath);
        strengthDefault = defaults.sculptStrengthDefault;
        strengthMin = defaults.sculptStrengthMin;
        strengthMax = defaults.sculptStrengthMax;
        strengthDragSpeed = defaults.sculptStrengthDragSpeed;
        strengthScrollStep = defaults.sculptStrengthScrollStep;
        adaptiveDefaultsMetersPerUnit = metersPerUnit;

        if (meshPath.empty()) {
            activeMeshPath.clear();
            strength = strengthDefault;
            return;
        }

        const clay::ext::BrushToolHost brush = toolHost.Brush();
        activeMeshPath = meshPath;
        const auto it = seenMeshState.find(meshPath);
        if (it == seenMeshState.end()) {
            strength = strengthDefault;
            float defaultPx = brush.Valid() ? brush.GetDefaultBrushSize() : 50.0f;
            if (ComputeDefaultBrushSizeForMesh(scene, toolHost, meshPath, defaultPx)) {
                cachedBrushSizeDefault = defaultPx;
                brush.SetBrushSize(defaultPx);
                cachedBrushSize = defaultPx;
            } else if (needsBrushResetOnNextMesh && std::isfinite(defaultPx) && defaultPx > 0.0f) {
                cachedBrushSizeDefault = defaultPx;
                brush.SetBrushSize(defaultPx);
                cachedBrushSize = defaultPx;
            } else {
                cachedBrushSizeDefault = std::isfinite(defaultPx) && defaultPx > 0.0f ? defaultPx : 50.0f;
            }
            needsBrushResetOnNextMesh = false;
            SaveActiveMeshState(toolHost);
            return;
        }

        const MeshBrushState& saved = it->second;
        const bool savedSameScale =
            std::fabs(metersPerUnit - saved.metersPerUnit) <= 1.0e-9;
        strength = savedSameScale
                       ? std::clamp(saved.strength, strengthMin, strengthMax)
                       : strengthDefault;
        cachedBrushSizeDefault = saved.brushSizeDefault;
        brush.SetBrushSize(saved.brushSize);
        cachedBrushSize = saved.brushSize;
        SaveActiveMeshState(toolHost);
    }

    void ClearStrokeState() {
        strokeSnapshot.Clear();
        strokePrimPath.clear();
        strokeName.clear();
        vertexStrokeData.clear();
        vertexNormals.clear();
        hasStrokeSample = false;
        hasAppliedStrokeSample = false;
        hasStrokeBrushHit = false;
    }

    void RestoreStrokeOnUneditable(const clay::ext::HostContext& hostCtx) {
        if (vertexStrokeData.empty() || strokePrimPath.empty())
            return;
        std::vector<uint32_t> ids;
        std::vector<Vec3> orig;
        ids.reserve(vertexStrokeData.size());
        orig.reserve(vertexStrokeData.size());
        for (const auto& [vi, data] : vertexStrokeData) {
            (void)vi;
            ids.push_back(data.stableId);
            orig.push_back(data.originalPos);
        }
        (void)RestorePositionsFinal(hostCtx, strokePrimPath, "Restore Sculpt Stroke", ids, orig);
        vertexStrokeData.clear();
        vertexNormals.clear();
    }

    void CommitStroke(const clay::ext::HostContext& hostCtx,
                      const clay::ext::ToolHost& toolHost) {
        if (vertexStrokeData.empty() || strokePrimPath.empty()) {
            ClearStrokeState();
            return;
        }

        std::vector<uint32_t> stableIds;
        std::vector<Vec3> beforePositions;
        std::vector<Vec3> afterPositions;
        stableIds.reserve(vertexStrokeData.size());
        beforePositions.reserve(vertexStrokeData.size());
        afterPositions.reserve(vertexStrokeData.size());

        for (const auto& [vi, data] : vertexStrokeData) {
            (void)vi;
            stableIds.push_back(data.stableId);
            beforePositions.push_back(data.originalPos);
            afterPositions.push_back(data.currentPos);
        }

        (void)CommitStrokePositions(
            hostCtx, toolHost, strokePrimPath, strokeName,
            stableIds, beforePositions, afterPositions);
        ClearStrokeState();
    }

    void EnsureVertexNormals(const std::vector<VertexInBrush>& vertices) {
        if (activeStrokeMode == SculptMode::Smooth)
            return;

        missingVerticesScratch.clear();
        missingVerticesScratch.reserve(vertices.size());
        for (const VertexInBrush& v : vertices) {
            if (vertexNormals.find(v.index) == vertexNormals.end())
                missingVerticesScratch.push_back(v.index);
        }
        if (missingVerticesScratch.empty())
            return;

        strokeSnapshot.ComputeVertexWorldNormals(
            strokeWorldTransform, missingVerticesScratch, computedNormalsScratch);
        vertexNormals.reserve(vertexNormals.size() + computedNormalsScratch.size());
        for (const auto& [vi, normal] : computedNormalsScratch)
            vertexNormals.emplace(vi, normal);
    }

    bool ComputeDisplacedStrokePosition(int vi,
                                        float falloff,
                                        float pressure,
                                        VertexStrokeData& data,
                                        Vec3& outPos) const {
        const auto normalIt = vertexNormals.find(vi);
        if (normalIt == vertexNormals.end())
            return false;

        const float displacementAmount = strength * falloff * pressure;
        if (displacementAmount <= data.maxDisplacement)
            return false;
        data.maxDisplacement = displacementAmount;

        const float direction = (activeStrokeMode == SculptMode::Push) ? -1.0f : 1.0f;
        const Vec3 localDelta =
            strokeInvWorldTransform.TransformVector(normalIt->second * (displacementAmount * direction));
        outPos = data.originalPos + localDelta;
        return true;
    }

    void ApplySmoothSample(const clay::ext::HostContext& hostCtx,
                           const clay::ext::ToolHost& toolHost,
                           float screenX,
                           float screenY,
                           float pressure,
                           const ClayViewportCamera& camera) {
        if (!strokeSnapshot.IsValid() || strokePrimPath.empty())
            return;
        if (!EnsureMeshEditable(hostCtx, toolHost, strokePrimPath)) {
            RestoreStrokeOnUneditable(hostCtx);
            return;
        }
        if (!HasValidCamera(camera))
            return;

        BrushHitResult brushHit;
        if (!strokeSnapshot.RaycastBrush(
                screenX, screenY, camera, toolHost,
                strokeWorldTransform, strokeInvWorldTransform,
                cachedBrushSize, brushHit)) {
            return;
        }

        lastStrokeBrushHit = brushHit;
        hasStrokeBrushHit = true;

        std::vector<VertexInBrush>& vertsInBrush = queryScratch.vertices;
        if (brushHit.faceIndex >= 0) {
            strokeSnapshot.FindVerticesInBrushGeodesic(
                strokeWorldTransform,
                brushHit.hitPoint,
                brushHit.faceIndex,
                brushHit.worldRadius,
                hardness,
                /*useOriginalPositions=*/false,
                queryScratch,
                vertsInBrush);
        } else {
            strokeSnapshot.FindVerticesInBrushEuclidean(
                strokeWorldTransform, strokeInvWorldTransform,
                brushHit.hitPoint, brushHit.worldRadius, hardness,
                /*useOriginalPositions=*/false, queryScratch, vertsInBrush);
        }
        if (vertsInBrush.empty())
            return;

        // When geodesic membership was unavailable (no hit face), front-face cull
        // the Euclidean brush fallback so thin shells do not bleed through.
        if (brushHit.faceIndex < 0) {
            const Vec3 camPos(camera.camera_position);
            missingVerticesScratch.clear();
            missingVerticesScratch.reserve(vertsInBrush.size());
            for (const VertexInBrush& vib : vertsInBrush)
                missingVerticesScratch.push_back(vib.index);
            strokeSnapshot.ComputeVertexWorldNormals(
                strokeWorldTransform, missingVerticesScratch, computedNormalsScratch,
                /*useOriginalPositions=*/false);
            vertsInBrush.erase(
                std::remove_if(
                    vertsInBrush.begin(),
                    vertsInBrush.end(),
                    [&](const VertexInBrush& vib) {
                        Vec3 localPos;
                        if (!strokeSnapshot.TryReadCurrentPosition(vib.index, localPos))
                            return true;
                        const auto normalIt = computedNormalsScratch.find(vib.index);
                        if (normalIt == computedNormalsScratch.end())
                            return false;
                        const Vec3 worldPos = strokeWorldTransform.TransformPoint(localPos);
                        return normalIt->second.Dot(camPos - worldPos) <= 0.0f;
                    }),
                vertsInBrush.end());
            if (vertsInBrush.empty())
                return;
        }

        // Apply volume-preserving Taubin smoothing across the brush patch.
        const float effectiveRelax = relaxStrength * pressure;
        strokeSnapshot.ComputeSculptSmoothPositions(
            vertsInBrush,
            effectiveRelax,
            smoothDirtyVertsScratch,
            smoothPreviewPositionsScratch,
            sculptSmoothScratch);
        if (smoothDirtyVertsScratch.empty())
            return;

        dirtyStableIdsScratch.clear();
        previewPositionsScratch.clear();
        dirtyStableIdsScratch.reserve(smoothDirtyVertsScratch.size());
        previewPositionsScratch.reserve(smoothDirtyVertsScratch.size());

        auto& livePositions = strokeSnapshot.MutableCurrentPositions();
        for (size_t i = 0u; i < smoothDirtyVertsScratch.size(); ++i) {
            const int vi = smoothDirtyVertsScratch[i];
            const Vec3& newPos = smoothPreviewPositionsScratch[i];
            const uint32_t stableId = strokeSnapshot.StableVertexId(vi);
            if (stableId == CLAY_INVALID_INDEX)
                continue;
            Vec3 prePos;
            if (!strokeSnapshot.TryReadCurrentPosition(vi, prePos))
                continue;

            auto [it, inserted] = vertexStrokeData.try_emplace(
                vi, VertexStrokeData{stableId, prePos, newPos, 0.0f});
            if (!inserted)
                it->second.currentPos = newPos;

            if (vi >= 0 && static_cast<size_t>(vi) < livePositions.size())
                livePositions[static_cast<size_t>(vi)] = newPos;

            dirtyStableIdsScratch.push_back(stableId);
            previewPositionsScratch.push_back(newPos);
        }

        if (!dirtyStableIdsScratch.empty()) {
            (void)ApplyInteractivePositions(
                hostCtx, strokePrimPath, "Sculpt Stroke Preview",
                dirtyStableIdsScratch, previewPositionsScratch);
        }
    }

    void ApplyDisplacementStrokeSamples(const clay::ext::HostContext& hostCtx,
                                        const clay::ext::ToolHost& toolHost,
                                        const std::vector<Vec2>& samples,
                                        float pressure,
                                        const ClayViewportCamera& camera) {
        if (samples.empty() || !strokeSnapshot.IsValid() || strokePrimPath.empty())
            return;
        if (!EnsureMeshEditable(hostCtx, toolHost, strokePrimPath)) {
            RestoreStrokeOnUneditable(hostCtx);
            return;
        }
        if (!HasValidCamera(camera))
            return;

        const Vec3 camPos(camera.camera_position);

        dirtyStableIdsScratch.clear();
        previewPositionsScratch.clear();
        dirtySlotByStableIdScratch.clear();

        auto& livePositions = strokeSnapshot.MutableCurrentPositions();

        for (const Vec2& sample : samples) {
            BrushHitResult brushHit;
            if (!strokeSnapshot.RaycastBrush(
                    sample.x, sample.y, camera, toolHost,
                    strokeWorldTransform, strokeInvWorldTransform,
                    cachedBrushSize, brushHit)) {
                continue;
            }

            lastStrokeBrushHit = brushHit;
            hasStrokeBrushHit = true;

            std::vector<VertexInBrush>& vertsInBrush = queryScratch.vertices;
            strokeSnapshot.FindVerticesInBrushEuclidean(
                strokeWorldTransform, strokeInvWorldTransform,
                brushHit.hitPoint, brushHit.worldRadius, hardness,
                /*useOriginalPositions=*/true, queryScratch, vertsInBrush);
            if (vertsInBrush.empty())
                continue;

            EnsureVertexNormals(vertsInBrush);

            dirtyStableIdsScratch.reserve(dirtyStableIdsScratch.size() + vertsInBrush.size());
            previewPositionsScratch.reserve(previewPositionsScratch.size() + vertsInBrush.size());
            dirtySlotByStableIdScratch.reserve(dirtySlotByStableIdScratch.size() + vertsInBrush.size());

            for (const VertexInBrush& vib : vertsInBrush) {
                const int vi = vib.index;
                Vec3 basePos;
                if (!strokeSnapshot.TryReadOriginalPosition(vi, basePos))
                    continue;
                const uint32_t stableId = strokeSnapshot.StableVertexId(vi);
                if (stableId == CLAY_INVALID_INDEX)
                    continue;

                const auto normalIt = vertexNormals.find(vi);
                if (normalIt == vertexNormals.end())
                    continue;

                const Vec3 worldPos = strokeWorldTransform.TransformPoint(basePos);
                const Vec3 viewDir = camPos - worldPos;
                if (normalIt->second.Dot(viewDir) <= 0.0f)
                    continue;

                auto strokeIt = vertexStrokeData.find(vi);
                if (strokeIt == vertexStrokeData.end()) {
                    strokeIt = vertexStrokeData
                                   .emplace(vi, VertexStrokeData{stableId, basePos, basePos, 0.0f})
                                   .first;
                }

                Vec3 previewPos;
                if (!ComputeDisplacedStrokePosition(vi, vib.falloff, pressure, strokeIt->second, previewPos))
                    continue;

                strokeIt->second.currentPos = previewPos;
                if (vi >= 0 && static_cast<size_t>(vi) < livePositions.size())
                    livePositions[static_cast<size_t>(vi)] = previewPos;

                const auto [slotIt, inserted] =
                    dirtySlotByStableIdScratch.emplace(stableId, previewPositionsScratch.size());
                if (inserted) {
                    dirtyStableIdsScratch.push_back(stableId);
                    previewPositionsScratch.push_back(previewPos);
                } else {
                    previewPositionsScratch[slotIt->second] = previewPos;
                }
            }
        }

        if (!dirtyStableIdsScratch.empty()) {
            (void)ApplyInteractivePositions(
                hostCtx, strokePrimPath, "Sculpt Stroke Preview",
                dirtyStableIdsScratch, previewPositionsScratch);
        }
    }

    void ApplyStrokePath(const clay::ext::HostContext& hostCtx,
                         const clay::ext::ToolHost& toolHost,
                         float screenX,
                         float screenY,
                         float pressure,
                         const ClayViewportCamera& camera) {
        if (!hasStrokeSample) {
            hasStrokeSample = true;
            lastStrokeSampleX = screenX;
            lastStrokeSampleY = screenY;
            return;
        }

        const float spacing = StrokeSampleSpacing(cachedBrushSize);
        if (spacing <= 0.0f)
            return;

        float sampleX = lastStrokeSampleX;
        float sampleY = lastStrokeSampleY;
        float nextDistance = hasAppliedStrokeSample ? spacing : (spacing * 0.5f);

        if (activeStrokeMode != SculptMode::Smooth)
            displacementSamplesScratch.clear();

        while (true) {
            const float dx = screenX - sampleX;
            const float dy = screenY - sampleY;
            const float distance = std::sqrt(dx * dx + dy * dy);
            if (distance < nextDistance)
                break;

            const float t = nextDistance / distance;
            sampleX += dx * t;
            sampleY += dy * t;
            if (activeStrokeMode == SculptMode::Smooth) {
                ApplySmoothSample(hostCtx, toolHost, sampleX, sampleY, pressure, camera);
            } else {
                displacementSamplesScratch.push_back({sampleX, sampleY});
            }
            hasAppliedStrokeSample = true;
            nextDistance = spacing;
        }

        if (activeStrokeMode != SculptMode::Smooth && !displacementSamplesScratch.empty()) {
            ApplyDisplacementStrokeSamples(
                hostCtx, toolHost, displacementSamplesScratch, pressure, camera);
        }

        lastStrokeSampleX = sampleX;
        lastStrokeSampleY = sampleY;
    }

    void ApplySingleDab(const clay::ext::HostContext& hostCtx,
                        const clay::ext::ToolHost& toolHost,
                        float screenX,
                        float screenY,
                        float pressure,
                        const ClayViewportCamera& camera) {
        if (activeStrokeMode == SculptMode::Smooth) {
            ApplySmoothSample(hostCtx, toolHost, screenX, screenY, pressure, camera);
        } else {
            singleSampleScratch.clear();
            singleSampleScratch.push_back({screenX, screenY});
            ApplyDisplacementStrokeSamples(
                hostCtx, toolHost, singleSampleScratch, pressure, camera);
        }
    }
};

bool DrawSculptPropertyUi(SculptToolState& s,
                          const std::shared_ptr<SculptHotState>& hotState,
                          const clay::ext::UiBuilder& ui,
                          const clay::ext::ToolHost& toolHost) {
    if (!ui.Valid())
        return false;
    s.LoadHotStateOnce(hotState);
    s.SyncFromHost(toolHost);

    const Color4 dimColor{0.68f, 0.70f, 0.75f, 1.0f};
    const auto showTip = [&](const char* tip) {
        if (tip && tip[0] != '\0')
            ui.Tooltip(tip);
    };

    ui.TextColored(dimColor, "Mode");
    if (ui.RadioButton("Pull##sculpt_mode_pull", s.mode == SculptMode::Pull)) {
        s.mode = SculptMode::Pull;
        s.SaveHotState(hotState);
    }
    showTip("Raise the surface along vertex normals.");
    ui.SameLine(10.0f);
    if (ui.RadioButton("Push##sculpt_mode_push", s.mode == SculptMode::Push)) {
        s.mode = SculptMode::Push;
        s.SaveHotState(hotState);
    }
    showTip("Lower the surface opposite vertex normals.");
    ui.SameLine(10.0f);
    if (ui.RadioButton("Smooth##sculpt_mode_smooth", s.mode == SculptMode::Smooth)) {
        s.mode = SculptMode::Smooth;
        s.SaveHotState(hotState);
    }
    showTip("Relax vertices under the brush.");
    ui.Spacing();

    float radius = s.cachedBrushSize;
    if (ui.DragFloat("Radius##sculpt_brushSize", radius, 0.5f, kMinBrushSize, kMaxBrushSize)) {
        radius = std::clamp(radius, kMinBrushSize, kMaxBrushSize);
        toolHost.Brush().SetBrushSize(radius);
        s.cachedBrushSize = radius;
        s.SaveActiveMeshState(toolHost);
    }
    showTip("Screen-space brush radius in pixels.");

    float str = s.strength;
    if (ui.DragFloat("Strength##sculpt_strength", str,
                     s.strengthDragSpeed, s.strengthMin, s.strengthMax)) {
        s.strength = std::clamp(str, s.strengthMin, s.strengthMax);
        s.SaveActiveMeshState(toolHost);
        s.SaveHotState(hotState);
    }
    showTip("Maximum displacement depth along vertex normals for a stroke.");

    float relax = s.relaxStrength;
    if (ui.DragFloat("Relax Strength##sculpt_relax", relax, 0.005f, 0.01f, 1.0f)) {
        s.relaxStrength = std::clamp(relax, 0.01f, 1.0f);
        s.SaveHotState(hotState);
    }
    showTip("Smoothing strength when in Smooth mode or holding Shift.");

    float hard = s.hardness;
    if (ui.DragFloat("Hardness##sculpt_hardness", hard, 0.005f, 0.0f, 1.0f)) {
        s.hardness = std::clamp(hard, 0.0f, 1.0f);
        s.SaveHotState(hotState);
    }
    showTip("Brush falloff hardness.");

    return true;
}

} // namespace

bool RegisterSculptTool(const clay::ext::HostContext& host,
                        clay::ext::ToolsRegistry& tools,
                        std::shared_ptr<SculptHotState> hotState,
                        int32_t order,
                        std::string& error) {
    clay::ext::ViewportToolSpec<SculptToolState> spec;
    spec.toolId = "sculpt";
    spec.displayName = "Sculpt";
    spec.category = "Sculpting";
    spec.domainId = "scene3d";
    spec.order = order;
    spec.flags = CLAY_TOOL_FLAG_BRUSH |
                 CLAY_TOOL_FLAG_USES_BRUSH_RESIZE |
                 CLAY_TOOL_FLAG_REQUIRES_OBJECT |
                 CLAY_TOOL_FLAG_SOURCE_MESH_EDITING;
    spec.contextualHelpBody =
        "Drag to pull the surface, hold Ctrl to push, and hold Shift to smooth or relax the stroke.";

    spec.onActivate = [host, hotState](SculptToolState& s, const clay::ext::ToolHost& toolHost) {
        s.LoadHotStateOnce(hotState);
        clay::ext::Selection selection(host);
        if (selection.Valid())
            selection.SetMode(CLAY_SELECT_OBJECT);
        s.activeMeshPath.clear();
        s.adaptiveDefaultsMetersPerUnit = 0.0;
        s.ctrlHeld = false;
        s.isStroking = false;
        s.ClearStrokeState();
        s.SyncMeshDefaults(host, toolHost);
        toolHost.SetWantsPointerCapture(false);
    };

    spec.onDeactivate = [host, hotState](SculptToolState& s, const clay::ext::ToolHost& toolHost) {
        s.SaveHotState(hotState);
        s.SaveActiveMeshState(toolHost);
        s.activeMeshPath.clear();
        if (s.isStroking) {
            s.isStroking = false;
            s.CommitStroke(host, toolHost);
        }
        (void)toolHost.CloseHistoryGroup();
        s.ClearStrokeState();
        s.ctrlHeld = false;
        s.cachedBrushResizing = false;
        toolHost.SetWantsPointerCapture(false);
    };

    spec.onUpdate = [host, hotState](SculptToolState& s, const clay::ext::ToolHost& toolHost) {
        s.LoadHotStateOnce(hotState);
        s.SyncMeshDefaults(host, toolHost);
    };

    spec.onSceneWillChange = [](SculptToolState& s) {
        s.seenMeshState.clear();
        s.activeMeshPath.clear();
        s.adaptiveDefaultsMetersPerUnit = 0.0;
        s.needsBrushResetOnNextMesh = true;
        s.isStroking = false;
        s.cachedBrushResizing = false;
        s.ctrlHeld = false;
        s.ClearStrokeState();
    };

    spec.onCancelSelectionGesture = [host](SculptToolState& s, const clay::ext::ToolHost& toolHost) {
        if (s.isStroking) {
            s.isStroking = false;
            s.CommitStroke(host, toolHost);
        }
        s.ClearStrokeState();
        s.SyncFromHost(toolHost);
        s.cachedBrushResizing = false;
        toolHost.SetWantsPointerCapture(false);
    };

    spec.onPointerDown = [host, hotState](SculptToolState& s,
                                          const ClayToolPointerEvent& ev,
                                          const clay::ext::ToolHost& toolHost) -> bool {
        s.LoadHotStateOnce(hotState);
        s.ctrlHeld = (ev.modifiers & CLAY_MOD_CTRL) != 0u;
        if (ev.button != CLAY_MOUSE_LEFT)
            return false;
        if ((ev.modifiers & CLAY_MOD_ALT) != 0u) // Alt = camera orbit
            return false;
        s.SyncMeshDefaults(host, toolHost);
        if (toolHost.Brush().IsBrushResizing())
            return true;
        if (!HasValidCamera(ev.camera))
            return false;

        const std::string primPath = ResolveActiveMeshPath(host);
        if (primPath.empty())
            return false;
        if (!EnsureMeshEditable(host, toolHost, primPath))
            return true;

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
            return true; // Consume click off mesh without starting stroke
        }

        s.ClearStrokeState();
        if ((ev.modifiers & CLAY_MOD_SHIFT) != 0u) {
            s.activeStrokeMode = SculptMode::Smooth;
        } else if ((ev.modifiers & CLAY_MOD_CTRL) != 0u) {
            s.activeStrokeMode = SculptMode::Push;
        } else {
            s.activeStrokeMode = s.mode;
        }

        s.strokeName = (s.activeStrokeMode == SculptMode::Smooth) ? "Sculpt (Relax)"
                     : (s.activeStrokeMode == SculptMode::Push)   ? "Sculpt (Push)"
                                                                  : "Sculpt (Pull)";
        s.strokePrimPath = primPath;
        s.strokeSnapshot = std::move(snapshot);
        s.strokeWorldTransform = worldTransform;
        s.strokeInvWorldTransform = invWorldTransform;
        s.isStroking = true;
        s.hasStrokeSample = true;
        s.hasAppliedStrokeSample = false;
        s.lastStrokeSampleX = ev.screen_pos.x;
        s.lastStrokeSampleY = ev.screen_pos.y;
        s.lastStrokeBrushHit = brushHit;
        s.hasStrokeBrushHit = true;

        (void)toolHost.BeginHistoryGroup("Sculpt");
        toolHost.SetWantsPointerCapture(true);
        // Deliberately do NOT apply a dab on PointerDown: stroke samples are
        // applied along pointer movement, or as a single click dab on PointerUp.
        return true;
    };

    spec.onPointerMove = [host](SculptToolState& s,
                                const ClayToolPointerEvent& ev,
                                const clay::ext::ToolHost& toolHost) -> bool {
        s.ctrlHeld = (ev.modifiers & CLAY_MOD_CTRL) != 0u;
        s.SyncMeshDefaults(host, toolHost);
        if (toolHost.Brush().HandleBrushResize(ev)) {
            s.SyncFromHost(toolHost);
            s.SaveActiveMeshState(toolHost);
            return true;
        }
        s.SyncFromHost(toolHost);
        if (HasValidCamera(ev.camera))
            toolHost.Brush().UpdateBrushHit(ev.screen_pos.x, ev.screen_pos.y);

        if (!s.isStroking)
            return false;

        s.ApplyStrokePath(
            host, toolHost, ev.screen_pos.x, ev.screen_pos.y,
            SanitizePressure(ev.pressure), ev.camera);
        return true;
    };

    spec.onPointerUp = [host](SculptToolState& s,
                              const ClayToolPointerEvent& ev,
                              const clay::ext::ToolHost& toolHost) -> bool {
        s.ctrlHeld = (ev.modifiers & CLAY_MOD_CTRL) != 0u;
        s.SyncFromHost(toolHost);
        if (!s.isStroking)
            return false;

        const float pressure = SanitizePressure(ev.pressure);
        s.ApplyStrokePath(host, toolHost, ev.screen_pos.x, ev.screen_pos.y, pressure, ev.camera);
        if (!s.hasAppliedStrokeSample) {
            s.ApplySingleDab(host, toolHost, ev.screen_pos.x, ev.screen_pos.y, pressure, ev.camera);
            s.hasAppliedStrokeSample = !s.vertexStrokeData.empty();
        }

        s.isStroking = false;
        s.hasStrokeBrushHit = false;
        toolHost.SetWantsPointerCapture(false);
        s.CommitStroke(host, toolHost);
        return true;
    };

    spec.onScroll = [host, hotState](SculptToolState& s,
                                     float delta,
                                     const ClayViewportCamera&,
                                     const clay::ext::ToolHost& toolHost) -> bool {
        s.LoadHotStateOnce(hotState);
        if (s.ctrlHeld) {
            s.SyncMeshDefaults(host, toolHost);
            const float step = delta > 0.0f ? s.strengthScrollStep : -s.strengthScrollStep;
            s.strength = std::clamp(s.strength + step, s.strengthMin, s.strengthMax);
            s.SaveActiveMeshState(toolHost);
        } else {
            s.SyncFromHost(toolHost);
            const float step = delta > 0.0f ? 0.05f : -0.05f;
            s.hardness = std::clamp(s.hardness + step, 0.0f, 1.0f);
        }
        s.SaveHotState(hotState);
        return true;
    };

    spec.onKeyDown = [](SculptToolState& s,
                        ClayKeyCode keyCode,
                        uint32_t modifiers,
                        const ClayViewportCamera&,
                        const clay::ext::ToolHost& toolHost) -> bool {
        if (keyCode == CLAY_KEY_LEFT_CTRL || keyCode == CLAY_KEY_RIGHT_CTRL ||
            (modifiers & CLAY_MOD_CTRL) != 0u) {
            s.ctrlHeld = true;
        }
        s.SyncFromHost(toolHost);
        return false;
    };

    spec.onKeyUp = [](SculptToolState& s,
                      ClayKeyCode keyCode,
                      uint32_t modifiers,
                      const ClayViewportCamera&,
                      const clay::ext::ToolHost& toolHost) -> bool {
        if (keyCode == CLAY_KEY_LEFT_CTRL || keyCode == CLAY_KEY_RIGHT_CTRL ||
            (modifiers & CLAY_MOD_CTRL) == 0u) {
            s.ctrlHeld = false;
        }
        s.SyncFromHost(toolHost);
        return false;
    };

    spec.onDrawOverlay = [](SculptToolState& s,
                            const ClayViewportCamera&,
                            const clay::ext::OverlayDrawer& drawer,
                            const clay::ext::ToolHost& toolHost) {
        if (s.isStroking && s.hasStrokeBrushHit && s.lastStrokeBrushHit.worldRadius > 0.0f) {
            DrawBrushSurfaceRing(
                drawer,
                s.lastStrokeBrushHit.hitPoint,
                s.lastStrokeBrushHit.hitNormal,
                s.lastStrokeBrushHit.worldRadius,
                "sculpt");
            return;
        }
        clay::ext::ToolRaycastHit hit{};
        float worldRadius = 0.0f;
        float worldPerPixel = 0.0f;
        if (!toolHost.Brush().GetBrushHit(hit, &worldRadius, &worldPerPixel) || worldRadius <= 0.0f)
            return;
        DrawBrushSurfaceRing(drawer, hit.point, hit.normal, worldRadius, "sculpt");
    };

    spec.collectOptions = [](const SculptToolState& s, std::vector<clay::ext::ToolOptionValue>& opts) {
        opts.clear();

        {
            clay::ext::ToolOptionValue o;
            o.id = "mode";
            o.label = "Mode";
            o.kind = CLAY_TOOL_OPT_ENUM;
            o.stringValue = SculptModeName(s.mode);
            o.enumOptions = {"Pull", "Push", "Smooth"};
            o.tooltip = "Select Pull, Push, or Smooth sculpting mode.";
            o.optionFlags = CLAY_TOOL_OPT_FLAG_SEGMENTED;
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
            o.defaultValue = s.cachedBrushSizeDefault;
            o.tooltip = "Screen-space brush radius in pixels.";
            o.optionFlags = CLAY_TOOL_OPT_FLAG_HAS_DEFAULT | CLAY_TOOL_OPT_FLAG_NO_PERSIST;
            opts.push_back(std::move(o));
        }
        {
            clay::ext::ToolOptionValue o;
            o.id = "strength";
            o.label = "Strength";
            o.kind = CLAY_TOOL_OPT_FLOAT;
            o.floatValue = s.strength;
            o.minValue = s.strengthMin;
            o.maxValue = s.strengthMax;
            o.defaultValue = s.strengthDefault;
            o.dragSpeed = s.strengthDragSpeed;
            o.tooltip = "Maximum displacement depth along vertex normals for a stroke.";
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
            o.tooltip = "Smoothing strength when in Smooth mode or holding Shift.";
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
            o.tooltip = "Brush falloff hardness.";
            o.optionFlags = CLAY_TOOL_OPT_FLAG_HAS_DEFAULT;
            opts.push_back(std::move(o));
        }
    };

    spec.onOptionChanged = [hotState](SculptToolState& s,
                                      const std::string& id,
                                      const ClayToolOptionDesc& value,
                                      const clay::ext::ToolHost& toolHost) {
        s.LoadHotStateOnce(hotState);
        const std::string strVal = value.string_value ? value.string_value : "";
        if (id == "mode") {
            if (strVal == "Pull") s.mode = SculptMode::Pull;
            else if (strVal == "Push") s.mode = SculptMode::Push;
            else if (strVal == "Smooth") s.mode = SculptMode::Smooth;
        } else if (id == "brushSize") {
            const float clamped = std::clamp(value.float_value, kMinBrushSize, kMaxBrushSize);
            toolHost.Brush().SetBrushSize(clamped);
            s.cachedBrushSize = clamped;
            s.SaveActiveMeshState(toolHost);
        } else if (id == "strength") {
            s.strength = std::clamp(value.float_value, s.strengthMin, s.strengthMax);
            s.SaveActiveMeshState(toolHost);
        } else if (id == "relaxStrength") {
            s.relaxStrength = std::clamp(value.float_value, 0.01f, 1.0f);
        } else if (id == "hardness") {
            s.hardness = std::clamp(value.float_value, 0.0f, 1.0f);
        }
        s.SyncFromHost(toolHost);
        s.SaveHotState(hotState);
    };

    spec.onDrawPropertyUi = [hotState](SculptToolState& s,
                                       const clay::ext::UiBuilder& ui,
                                       const clay::ext::ToolHost& toolHost) -> bool {
        return DrawSculptPropertyUi(s, hotState, ui, toolHost);
    };

    spec.isActive = [](const SculptToolState& s) -> bool {
        return s.isStroking;
    };

    spec.collectHotkeyHints = [](const SculptToolState&, std::vector<clay::ext::HotkeyHintSpec>& hints) {
        hints.push_back({
            "sculpt.pull", "", "", "Pull Stroke", "Mouse",
            "Displace vertices along their normals.", "LMB Drag", 2, true, ""
        });
        hints.push_back({
            "sculpt.push", "", "", "Push Stroke", "Mouse",
            "Displace vertices opposite their normals.", "Ctrl + LMB Drag", 3, true, ""
        });
        hints.push_back({
            "sculpt.smooth", "", "", "Smooth Stroke", "Mouse",
            "Relax vertices under the brush.", "Shift + LMB Drag", 4, true, ""
        });
    };

    spec.queryDebugStateJson = [](const SculptToolState& s) -> std::string {
        return clay::ext::Json::Object({
            {"tool", "sculpt"},
            {"brushSize", static_cast<double>(s.cachedBrushSize)},
            {"wantsPointerCapture", s.isStroking || s.cachedBrushResizing},
            {"brushType", SculptModeName(s.mode)},
            {"strokeActive", s.isStroking},
        }).Dump();
    };

    return tools.RegisterTool(host, std::move(spec), error);
}

} // namespace clay::sculpting
