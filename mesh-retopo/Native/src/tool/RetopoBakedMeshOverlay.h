#pragma once

#include "RetopoHostContext.h"
#include "RetopoMeshIndex.h"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace clay::retopo {

class RetopoBakedMeshOverlay {
public:
    ~RetopoBakedMeshOverlay();

    void Clear();
    void MarkDirty();

    void BuildViewportOverlay(const clay::ext::OverlayDrawer& drawer,
                              const ClayViewportCamera& view,
                              const std::string& channel,
                              const std::shared_ptr<const RetopoMeshIndex>& mesh,
                              const std::string& ownerId,
                              float clipDepthBias = 0.0f,
                              const std::string& bakedDefinitionId = {});

private:
    void Rebuild(const RetopoMeshIndex& mesh);
    void ReleaseRetainedResources();
    bool UploadRetainedResources();

    std::string meshId_;
    std::string bakedDefinitionId_;
    RetopoMeshStamp stamp_;
    std::vector<Vec3> fillVerts_;
    std::vector<Vec3> wireVerts_;
    ClayOverlayResourceHandle retainedFill_ = CLAY_INVALID_HANDLE;
    ClayOverlayResourceHandle retainedWire_ = CLAY_INVALID_HANDLE;
    uint64_t retainedRevision_ = 1u;
    size_t retainedFillTriangles_ = 0u;
    size_t retainedWireLines_ = 0u;
    bool retainedDirty_ = true;
    bool dirty_ = true;
};

} // namespace clay::retopo
