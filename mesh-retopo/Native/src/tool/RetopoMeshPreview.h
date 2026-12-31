#pragma once

#include "RetopoHostContext.h"
#include "meshing/RetopoMeshing.h"
#include "tool/RetopoSurfaceProjector.h"

#include <cstdint>
#include <string>

namespace clay::retopo {

class RetopoMeshPreview {
public:
    ~RetopoMeshPreview();

    void Clear();
    void MarkDirty();
    bool NeedsRebuild(const RetopoMeshSettings& settings) const;

    void Ensure(MeshingGuideView guides,
                const RetopoSurfaceProjector& projector,
                const RetopoMeshSettings& settings,
                const std::string& guideError = {},
                RetopoSurfaceProjector::PatchChartBatch* charts = nullptr,
                bool retainValidGeometry = false);
    void SetResult(RetopoMeshBuildResult result,
                   const RetopoMeshSettings& settings);

    bool HasMesh() const { return result_.HasMesh(); }
    const RetopoMeshBuildResult& Result() const { return result_; }
    const std::string& Status() const { return result_.status; }

    void BuildViewportOverlay(const clay::ext::OverlayDrawer& drawer,
                              const ClayViewportCamera& view,
                              const std::string& channel,
                              const std::string& ownerId) const;

private:
    void ReleaseRetainedResources();
    bool UploadRetainedResources() const;

    RetopoMeshBuildResult result_;
    RetopoMeshSettings cachedSettings_;
    mutable ClayOverlayResourceHandle retainedFill_ = CLAY_INVALID_HANDLE;
    mutable ClayOverlayResourceHandle retainedWire_ = CLAY_INVALID_HANDLE;
    mutable uint64_t retainedRevision_ = 1u;
    mutable size_t retainedFillTriangles_ = 0u;
    mutable size_t retainedWireLines_ = 0u;
    mutable float previewEdgeScale_ = 0.0f;
    mutable bool retainedDirty_ = true;
    bool dirty_ = true;
};

} // namespace clay::retopo
