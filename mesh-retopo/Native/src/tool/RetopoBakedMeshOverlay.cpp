#include "tool/RetopoBakedMeshOverlay.h"

#include "RetopoMeshCommands.h"
#include "RetopoPreviewHelpers.h"

#include <algorithm>
#include <set>
#include <span>
#include <utility>

namespace clay::retopo {
namespace {

constexpr ColorRGBA8 kRetopoBakedFill = {98, 220, 124, 78};
constexpr ColorRGBA8 kRetopoBakedWire = {18, 92, 38, 238};

Vec3 MeshVertexWorld(const RetopoMeshIndex& mesh, const Mat4& world, int denseVertex) {
    const auto positions = mesh.Positions();
    const size_t offset = static_cast<size_t>(denseVertex) * 3u;
    if (denseVertex < 0 || offset + 2u >= positions.size())
        return {};
    return world.TransformPoint({
        positions[offset],
        positions[offset + 1u],
        positions[offset + 2u],
    });
}

void AppendTriangle(std::vector<Vec3>& out, Vec3 a, Vec3 b, Vec3 c) {
    out.push_back(a);
    out.push_back(b);
    out.push_back(c);
}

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

RetopoBakedMeshOverlay::~RetopoBakedMeshOverlay() {
    ReleaseRetainedResources();
}

void RetopoBakedMeshOverlay::Clear() {
    meshId_.clear();
    bakedDefinitionId_.clear();
    stamp_ = {};
    fillVerts_.clear();
    wireVerts_.clear();
    ReleaseRetainedResources();
    retainedFillTriangles_ = 0u;
    retainedWireLines_ = 0u;
    retainedDirty_ = true;
    dirty_ = true;
}

void RetopoBakedMeshOverlay::MarkDirty() {
    dirty_ = true;
}

void RetopoBakedMeshOverlay::BuildViewportOverlay(
    const clay::ext::OverlayDrawer& drawer,
    const ClayViewportCamera& view,
    const std::string& channel,
    const std::shared_ptr<const RetopoMeshIndex>& mesh,
    const std::string& ownerId,
    float clipDepthBias,
    const std::string& bakedDefinitionId) {
    if (!drawer.AllowGpuResourceUpdates())
        return;
    if (!mesh || !mesh->IsValid()) {
        Clear();
        return;
    }

    if (dirty_ ||
        meshId_ != mesh->ObjectId() ||
        bakedDefinitionId_ != bakedDefinitionId ||
        stamp_ != mesh->Stamp()) {
        meshId_ = mesh->ObjectId();
        bakedDefinitionId_ = bakedDefinitionId;
        stamp_ = mesh->Stamp();
        Rebuild(*mesh);
    }

    if (!UploadRetainedResources())
        return;

    const Mat4 worldMvp = ModelingToolPreview::ViewProjectionForWorld(view);
    auto submit = [&](ClayOverlayResourceHandle handle, ColorRGBA8 color, float lineWidth) {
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
        style.depth_bias = clipDepthBias;
        style.instance_scale = 1.0f;
        drawer.DrawRetained(channel.c_str(), handle, worldMvp, &style, ownerId.c_str());
    };

    submit(retainedFill_, kRetopoBakedFill, 1.0f);
    submit(retainedWire_, kRetopoBakedWire, 2.0f);
}

void RetopoBakedMeshOverlay::Rebuild(const RetopoMeshIndex& mesh) {
    dirty_ = false;
    retainedDirty_ = true;
    fillVerts_.clear();
    wireVerts_.clear();

    if (mesh.VertexCount() == 0u || mesh.FaceCount() == 0u)
        return;

    const Mat4 world = mesh.WorldTransform();
    const std::vector<FaceId> ownedFaces = ReadRetopoBakedFaces(mesh, bakedDefinitionId_);
    const std::set<FaceId> owned(ownedFaces.begin(), ownedFaces.end());
    std::set<std::pair<int, int>> edges;
    fillVerts_.reserve(mesh.TriangleCount() * 3u);

    for (size_t faceIndex = 0; faceIndex < mesh.FaceCount(); ++faceIndex) {
        const FaceId fid = mesh.FaceIdAt(static_cast<int>(faceIndex));
        if (fid.IsValid() && owned.contains(fid))
            continue;
        const std::span<const int> face = mesh.FaceVerticesDense(static_cast<int>(faceIndex));
        for (size_t i = 0; i < face.size(); ++i)
            edges.insert(std::minmax(face[i], face[(i + 1u) % face.size()]));
        if (face.size() < 3u)
            continue;

        const Vec3 p0 = MeshVertexWorld(mesh, world, face[0]);
        for (size_t i = 1u; i + 1u < face.size(); ++i) {
            AppendTriangle(fillVerts_,
                           p0,
                           MeshVertexWorld(mesh, world, face[i]),
                           MeshVertexWorld(mesh, world, face[i + 1u]));
        }
    }

    wireVerts_.reserve(edges.size() * 2u);
    for (const auto& edge : edges) {
        wireVerts_.push_back(MeshVertexWorld(mesh, world, edge.first));
        wireVerts_.push_back(MeshVertexWorld(mesh, world, edge.second));
    }
}

void RetopoBakedMeshOverlay::ReleaseRetainedResources() {
    DestroyRetainedHandle(retainedFill_);
    DestroyRetainedHandle(retainedWire_);
}

bool RetopoBakedMeshOverlay::UploadRetainedResources() {
    if (!retainedDirty_)
        return true;

    const auto& host = GetRetopoHost();
    if (!host.overlayApi || !host.host.Owner())
        return false;

    ++retainedRevision_;
    retainedFillTriangles_ = fillVerts_.size() / 3u;
    retainedWireLines_ = wireVerts_.size() / 2u;

    (void)UpdateRetainedHandle(
        retainedFill_,
        "retopo.committed.fill",
        CLAY_OVERLAY_TOPO_TRIANGLES,
        fillVerts_,
        retainedRevision_ ^ 0x3c79ac492ba7b653ull);
    (void)UpdateRetainedHandle(
        retainedWire_,
        "retopo.committed.wire",
        CLAY_OVERLAY_TOPO_LINES,
        wireVerts_,
        retainedRevision_ ^ 0x1c69b3f74ac4ae35ull);

    retainedDirty_ = false;
    return true;
}

} // namespace clay::retopo
