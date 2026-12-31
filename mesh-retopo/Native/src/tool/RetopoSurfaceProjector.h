#pragma once

#include "RetopoHostContext.h"
#include "RetopoMeshIndex.h"
#include "tool/RetopoTypes.h"

#include <memory>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace clay::retopo {

class RetopoSurfaceChart;
struct RetopoSymmetrySettings;

class RetopoSurfaceProjector {
public:
    class PatchChartBatch {
    public:
        explicit PatchChartBatch(const RetopoSurfaceProjector& projector);
        ~PatchChartBatch();
        PatchChartBatch(const PatchChartBatch&) = delete;
        PatchChartBatch& operator=(const PatchChartBatch&) = delete;

        bool BuildPatchChart(std::span<const SurfacePoint> boundary,
                             RetopoSurfaceChart& chart, std::string& error,
                             bool parameterize = true);
        bool BuildSurfacePaths(std::span<const std::pair<SurfacePoint, SurfacePoint>> endpoints,
                               std::vector<std::vector<SurfacePoint>>& paths,
                               std::string& error);
        bool EmbedGuideNetwork(Snapshot& guides, std::string& error);
        bool FindSurfaceAnnulusBands(
            const Snapshot& embeddedGuides,
            std::vector<std::pair<int, int>>& outLoopPairs,
            std::string& error,
            std::vector<RetopoBranchBridge>* outBranchBridges = nullptr);
        bool AddSymmetryGuideSegments(Snapshot& guides,
                                      const RetopoSymmetrySettings& settings,
                                      float lineTolerance, std::string& error,
                                      int firstVirtualSegmentId = -1);

    private:
        struct Impl;
        std::unique_ptr<Impl> impl_;
    };

    void SetSceneEnabled(bool enabled, ClayCommandContext* cmdCtx = nullptr) {
        sceneEnabled_ = enabled;
        cmdCtx_ = cmdCtx;
    }
    void SetCommandContext(ClayCommandContext* cmdCtx) {
        sceneEnabled_ = true;
        cmdCtx_ = cmdCtx;
    }
    void SetStandaloneMeshes(std::vector<std::shared_ptr<const RetopoMeshIndex>> meshes) {
        standaloneMeshes_ = std::move(meshes);
    }
    bool HasScene() const noexcept {
        return !standaloneMeshes_.empty() ||
               (sceneEnabled_ && GetRetopoHost().Scene().Available());
    }
    ClayCommandContext* CommandContext() const noexcept { return cmdCtx_; }

    void SetViewport(const ClayViewportCamera* view) {
        if (view && HasViewportCamera(*view))
            viewport_ = *view;
        else
            viewport_.reset();
    }
    const std::optional<ClayViewportCamera>& Viewport() const noexcept { return viewport_; }

    void SetExcludedObjectId(std::string id) { excludedObjectId_ = std::move(id); }
    void SetReferenceObjectIds(std::vector<std::string> ids) { referenceObjectIds_ = std::move(ids); }
    const std::vector<std::string>& ReferenceObjectIds() const { return referenceObjectIds_; }
    bool IsExcludedSurface(const std::string& id) const {
        return !id.empty() && id == excludedObjectId_;
    }

    std::shared_ptr<const RetopoMeshIndex> ResolveMesh(const std::string& id,
                                                       bool acquireBvh = true) const;
    std::vector<std::shared_ptr<const RetopoMeshIndex>> CollectVisibleMeshes(
        const std::vector<std::string>& allowedIds = {},
        bool acquireBvh = true) const;

    Vec2 ToViewportLocal(Vec2 screen) const;
    Vec2 ToViewportScreen(Vec2 local) const;
    float DefaultWorldSpacing() const;

    bool BuildSurfacePaths(
        std::span<const std::pair<SurfacePoint, SurfacePoint>> endpoints,
        std::vector<std::vector<SurfacePoint>>& paths,
        std::string& error) const;
    bool BuildPatchChart(std::span<const SurfacePoint> boundary,
                         RetopoSurfaceChart& chart,
                         std::string& error) const;

    Vec3 CameraFacingDragPlaneNormal() const;
    std::optional<Vec3> ViewPlaneDragDelta(Vec2 startScreen,
                                           Vec2 currentScreen,
                                           Vec3 planePoint,
                                           Vec3 planeNormal) const;
    bool IsWorldPointVisible(Vec3 world,
                             const CameraState& camera,
                             const SurfacePoint* sourceFrame = nullptr,
                             float footprintPixels = 2.0f) const;
    std::optional<SurfacePoint> PickSurface(Vec2 screen) const;
    SurfacePoint ProjectWorldGuessToSurface(Vec3 world,
                                            const SurfacePoint& fallback) const;
    SurfacePoint ProjectWorldAlongNormalToSurface(
        Vec3 world,
        Vec3 normal,
        const SurfacePoint& fallback) const;
    SurfacePoint ProjectWorldLocallyToSurface(
        Vec3 world,
        const SurfacePoint& fallback) const;
    std::optional<SurfacePoint> TryProjectWorldAlongNormalToSurface(
        Vec3 world,
        Vec3 normal,
        const SurfacePoint& fallback,
        float maxRayDistance,
        float maxFallbackDistance,
        float minNormalDot,
        bool restrictToFallbackObject,
        int maxFaceRings = -1) const;

private:
    std::optional<SurfacePoint> PickSurfaceRay(const Ray& ray,
                                               bool frontFaceOnly = true,
                                               const std::string& preferredId = {},
                                               bool sourceOnly = false) const;

    bool sceneEnabled_ = false;
    ClayCommandContext* cmdCtx_ = nullptr;
    std::optional<ClayViewportCamera> viewport_;
    std::string excludedObjectId_;
    std::vector<std::string> referenceObjectIds_;
    std::vector<std::shared_ptr<const RetopoMeshIndex>> standaloneMeshes_;
};

} // namespace clay::retopo
