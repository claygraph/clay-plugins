#include "tool/RetopoMeshPreview.h"

#include "RetopoPreviewHelpers.h"

#include <algorithm>
#include <span>
#include <vector>

namespace clay::retopo {
namespace {

void DestroyRetainedHandle(ClayOverlayResourceHandle& handle) noexcept {
    if (handle == CLAY_INVALID_HANDLE)
        return;
    const auto& host = GetRetopoHost();
    if (host.overlayApi && host.overlayApi->destroy_retained_geometry && host.host.Owner())
        (void)host.overlayApi->destroy_retained_geometry(host.host.Owner(), handle);
    handle = CLAY_INVALID_HANDLE;
}

bool UpdateRetainedHandle(ClayOverlayResourceHandle& handle,
                          const char* debugName,
                          ClayOverlayTopology topology,
                          std::span<const Vec3> vertices,
                          uint64_t revision) noexcept {
    static_assert(sizeof(Vec3) == sizeof(float) * 3u);
    const auto& host = GetRetopoHost();
    const ClayOverlayApi* api = host.overlayApi;
    ClayOwnerToken owner = host.host.Owner();
    if (!api || !owner || !api->create_retained_geometry || !api->update_retained_geometry)
        return false;

    if (vertices.empty()) {
        DestroyRetainedHandle(handle);
        return true;
    }

    auto createIfNeeded = [&]() -> bool {
        if (handle != CLAY_INVALID_HANDLE)
            return true;
        clay::ext::ErrorScope err;
        return api->create_retained_geometry(
                   owner, debugName, static_cast<uint32_t>(topology), 3u, CLAY_FALSE, &handle, err.Raw()) ==
               CLAY_OK &&
               handle != CLAY_INVALID_HANDLE;
    };

    if (!createIfNeeded())
        return false;

    const float* posPtr = reinterpret_cast<const float*>(vertices.data());
    ClayStatus st = api->update_retained_geometry(
        owner, handle, posPtr, nullptr, static_cast<uint32_t>(vertices.size()), revision);
    if (st == CLAY_ERR_NOT_FOUND) {
        DestroyRetainedHandle(handle);
        if (!createIfNeeded())
            return false;
        st = api->update_retained_geometry(
            owner, handle, posPtr, nullptr, static_cast<uint32_t>(vertices.size()), revision);
    }
    return st == CLAY_OK;
}

} // namespace

RetopoMeshPreview::~RetopoMeshPreview() {
    ReleaseRetainedResources();
}

void RetopoMeshPreview::Clear() {
    result_ = {};
    ReleaseRetainedResources();
    retainedFillTriangles_ = 0u;
    retainedWireLines_ = 0u;
    previewEdgeScale_ = 0.0f;
    retainedDirty_ = true;
    dirty_ = true;
}

void RetopoMeshPreview::MarkDirty() {
    dirty_ = true;
}

bool RetopoMeshPreview::NeedsRebuild(const RetopoMeshSettings& settings) const {
    const bool geometrySettingsMatch =
        cachedSettings_.edgeLength == settings.edgeLength &&
        cachedSettings_.relaxIterations == settings.relaxIterations &&
        cachedSettings_.relaxStrength == settings.relaxStrength &&
        cachedSettings_.resolutionMode == settings.resolutionMode &&
        cachedSettings_.surfaceError == settings.surfaceError &&
        cachedSettings_.minEdgeLength == settings.minEdgeLength &&
        cachedSettings_.maxEdgeLength == settings.maxEdgeLength &&
        cachedSettings_.solverMode == settings.solverMode &&
        cachedSettings_.adaptiveDensity == settings.adaptiveDensity &&
        cachedSettings_.guideStrength == settings.guideStrength;
    return dirty_ || !geometrySettingsMatch;
}

void RetopoMeshPreview::Ensure(MeshingGuideView guides,
                               const RetopoSurfaceProjector& projector,
                               const RetopoMeshSettings& settings,
                               const std::string& guideError,
                               RetopoSurfaceProjector::PatchChartBatch* charts,
                               bool retainValidGeometry) {
    if (!NeedsRebuild(settings)) {
        cachedSettings_.depthBias = settings.depthBias;
        return;
    }

    cachedSettings_ = settings;
    RetopoMeshBuildResult next = RetopoMesher::Build(guides, projector, settings, charts);
    if (!guideError.empty()) {
        next.status = guideError;
        next.unsupportedRegionCount = std::max(1, next.unsupportedRegionCount);
        next.statusSeverity = next.HasMesh()
            ? RetopoMeshStatusSeverity::Warning
            : RetopoMeshStatusSeverity::Error;
    }
    if (retainValidGeometry && result_.HasMesh() &&
        (next.unsupportedRegionCount > 0 || !next.HasMesh())) {
        result_.divisionsConflict = next.divisionsConflict;
        result_.status = next.status;
        result_.statusSeverity = next.statusSeverity;
        result_.unsupportedRegionCount = std::max(1, next.unsupportedRegionCount);
    } else {
        result_ = std::move(next);
    }
    retainedDirty_ = true;
    dirty_ = false;
}

void RetopoMeshPreview::SetResult(RetopoMeshBuildResult result,
                                  const RetopoMeshSettings& settings) {
    cachedSettings_ = settings;
    result_ = std::move(result);
    retainedDirty_ = true;
    dirty_ = false;
}

void RetopoMeshPreview::BuildViewportOverlay(const clay::ext::OverlayDrawer& drawer,
                                             const ClayViewportCamera& view,
                                             const std::string& channel,
                                             const std::string& ownerId) const {
    if (!result_.HasMesh())
        return;

    if (retainedDirty_ && !drawer.AllowGpuResourceUpdates())
        return;
    if (!UploadRetainedResources())
        return;

    const Mat4 worldMvp = ModelingToolPreview::ViewProjectionForWorld(view);
    const float fillBias = cachedSettings_.depthBias;
    const float wireBias = cachedSettings_.depthBias * 1.15f;

    auto submit = [&](ClayOverlayResourceHandle handle,
                      ColorRGBA8 color,
                      float lineWidth,
                      float depthBias) {
        if (handle == CLAY_INVALID_HANDLE)
            return;
        ClayOverlayStyle style{};
        style.struct_size = sizeof(ClayOverlayStyle);
        style.color = ToColor4(color);
        style.line_width_px = lineWidth;
        style.point_size_px = 1.0f;
        style.blend_mode = static_cast<uint32_t>(CLAY_OVERLAY_BLEND_ALPHA);
        style.write_depth = CLAY_FALSE;
        style.point_shape = static_cast<uint32_t>(CLAY_OVERLAY_POINT_SQUARE);
        style.depth_bias = depthBias;
        style.instance_scale = 1.0f;
        drawer.DrawRetained(channel.c_str(), handle, worldMvp, &style, ownerId.c_str());
    };

    submit(retainedFill_, ModelingToolPreview::kMeshPreviewFill, 1.0f, fillBias);
    submit(retainedWire_, ModelingToolPreview::kMeshPreviewWire, 2.0f, wireBias);
}

void RetopoMeshPreview::ReleaseRetainedResources() {
    DestroyRetainedHandle(retainedFill_);
    DestroyRetainedHandle(retainedWire_);
}

bool RetopoMeshPreview::UploadRetainedResources() const {
    if (!retainedDirty_)
        return true;

    const auto& host = GetRetopoHost();
    if (!host.overlayApi || !host.host.Owner())
        return false;

    ++retainedRevision_;
    retainedFillTriangles_ = result_.previewFillVerts.size() / 3u;
    retainedWireLines_ = result_.previewWireVerts.size() / 2u;
    previewEdgeScale_ = 0.0f;
    if (retainedWireLines_ > 0u) {
        std::vector<float> lengths;
        lengths.reserve(retainedWireLines_);
        for (size_t i = 0; i + 1u < result_.previewWireVerts.size(); i += 2u) {
            lengths.push_back(
                Distance(result_.previewWireVerts[i], result_.previewWireVerts[i + 1u]));
        }
        const size_t p90 = (lengths.size() - 1u) * 9u / 10u;
        std::nth_element(lengths.begin(), lengths.begin() + static_cast<std::ptrdiff_t>(p90), lengths.end());
        previewEdgeScale_ = lengths[p90];
    }

    (void)UpdateRetainedHandle(
        retainedFill_,
        "retopo.preview.fill",
        CLAY_OVERLAY_TOPO_TRIANGLES,
        result_.previewFillVerts,
        retainedRevision_ ^ 0x94d049bb133111ebull);
    (void)UpdateRetainedHandle(
        retainedWire_,
        "retopo.preview.wire",
        CLAY_OVERLAY_TOPO_LINES,
        result_.previewWireVerts,
        retainedRevision_ ^ 0xd6e8feb86659fd93ull);

    retainedDirty_ = false;
    return true;
}

} // namespace clay::retopo
