#include "CutLoopPreview.h"
#include "M2Common.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace clay::mesh_modeling::m2 {
namespace {

constexpr const char* kSewEditQuadPointsCommandId = "tool.sew.editQuadPoints";
constexpr const char* kSewTransientHistoryId = "sew.tool.transient";

constexpr const char* kSewEdgeLoopChannel = "mesh.sew.edgeLoop";
constexpr const char* kSewQuadPreviewChannel = "mesh.sew.quadPreview";
constexpr const char* kSewOverlayChannel = "mesh.sew.overlay";

constexpr float kVertexDragPickPx = 12.0f;
constexpr float kMergeTargetAcquirePx = 22.0f;
constexpr float kMergeTargetRetainPx = 30.0f;
constexpr float kQuadVertexSnapPx = 12.0f;
constexpr float kEdgeSnapPx = 13.0f;
constexpr float kQuadPointPickPx = 20.0f;
constexpr float kMergeThreshold = 0.0001f;

enum class SewBuildMode {
    NewMesh,
    EditExisting
};

struct SewEdgePoint {
    int32_t v1 = -1;
    int32_t v2 = -1;
    float t = 0.0f;

    bool operator==(const SewEdgePoint& o) const noexcept {
        return v1 == o.v1 && v2 == o.v2 && t == o.t;
    }
};

struct SewQuadPoint {
    Vec3 worldPos{};
    Vec3 localPos{};
    int32_t vertexIndex = -1;
    uint32_t vertexId = kInvalidId;
    uint32_t detachedVertexId = kInvalidId;
    SewEdgePoint edgePoint{};
    int32_t faceIndex = -1;
    Vec3 surfaceNormal{0.0f, 1.0f, 0.0f};
    bool hasNormal = false;

    bool HasVertexId() const noexcept { return vertexId != kInvalidId; }
    bool HasDetachedVertexId() const noexcept { return detachedVertexId != kInvalidId; }
};

struct VertexPickResult {
    Vec3 worldPos{};
    int32_t vertexIndex = -1;
    uint32_t vertexId = kInvalidId;
    bool isOnActiveMesh = false;
    std::string hitMeshId;

    bool Valid() const noexcept { return vertexId != kInvalidId || vertexIndex >= 0; }
};

struct SurfaceHitResult {
    bool hit = false;
    Vec3 worldPos{};
    Vec3 normal{0.0f, 1.0f, 0.0f};
    bool hasNormal = false;
    bool fromSurface = false;
    bool isActiveMesh = false;
    std::string hitMeshId;
    int32_t denseFace = -1;
    float distance = std::numeric_limits<float>::max();
};

struct PresentationOverrideEntry {
    clay::ext::TransientMeshOverride lease;
    ClayMeshPresentationMode mode = CLAY_MESH_PRES_INHERIT;
};

bool Vec3Equal(Vec3 a, Vec3 b) noexcept {
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

bool QuadPointListsEqual(const std::vector<SewQuadPoint>& a,
                         const std::vector<SewQuadPoint>& b) noexcept {
    if (a.size() != b.size())
        return false;
    for (size_t i = 0; i < a.size(); ++i) {
        const SewQuadPoint& lhs = a[i];
        const SewQuadPoint& rhs = b[i];
        if (!Vec3Equal(lhs.worldPos, rhs.worldPos) ||
            !Vec3Equal(lhs.localPos, rhs.localPos) ||
            lhs.vertexIndex != rhs.vertexIndex ||
            lhs.vertexId != rhs.vertexId ||
            !(lhs.edgePoint == rhs.edgePoint) ||
            lhs.faceIndex != rhs.faceIndex ||
            !Vec3Equal(lhs.surfaceNormal, rhs.surfaceNormal) ||
            lhs.hasNormal != rhs.hasNormal) {
            return false;
        }
    }
    return true;
}

Json QuadPointToJson(const SewQuadPoint& pt) {
    return Json::Object({
        {"worldPos", Vec3ToJson(pt.worldPos)},
        {"localPos", Vec3ToJson(pt.localPos)},
        {"vertexIndex", pt.vertexIndex},
        {"vertexId", pt.HasVertexId() ? Json(static_cast<uint64_t>(pt.vertexId)) : Json(nullptr)},
        {"edgePoint", Json::Object({
            {"v1", pt.edgePoint.v1},
            {"v2", pt.edgePoint.v2},
            {"t", static_cast<double>(pt.edgePoint.t)},
        })},
        {"faceIndex", pt.faceIndex},
        {"surfaceNormal", Vec3ToJson(pt.surfaceNormal)},
        {"hasNormal", pt.hasNormal},
    });
}

bool QuadPointFromJson(const Json& j, SewQuadPoint& out) {
    if (!j.IsObject())
        return false;
    out = {};
    const Json* wp = j.Get("worldPos");
    const Json* lp = j.Get("localPos");
    if (!wp || !JsonReadVec3(*wp, out.worldPos))
        return false;
    if (lp) {
        if (!JsonReadVec3(*lp, out.localPos))
            return false;
    } else {
        out.localPos = out.worldPos;
    }

    if (const Json* vi = j.Get("vertexIndex"); vi && vi->IsNumber() && std::isfinite(vi->AsDouble()))
        out.vertexIndex = static_cast<int32_t>(std::llround(vi->AsDouble()));

    if (const Json* vid = j.Get("vertexId"); vid && vid->IsNumber() && std::isfinite(vid->AsDouble())) {
        const double d = vid->AsDouble();
        if (d >= 0.0 && d <= static_cast<double>(std::numeric_limits<uint32_t>::max()))
            out.vertexId = static_cast<uint32_t>(std::llround(d));
    }

    if (const Json* ep = j.Get("edgePoint"); ep && ep->IsObject()) {
        if (const Json* v1 = ep->Get("v1"); v1 && v1->IsNumber() && std::isfinite(v1->AsDouble()))
            out.edgePoint.v1 = static_cast<int32_t>(std::llround(v1->AsDouble()));
        if (const Json* v2 = ep->Get("v2"); v2 && v2->IsNumber() && std::isfinite(v2->AsDouble()))
            out.edgePoint.v2 = static_cast<int32_t>(std::llround(v2->AsDouble()));
        if (const Json* t = ep->Get("t"); t && t->IsNumber() && std::isfinite(t->AsDouble()))
            out.edgePoint.t = static_cast<float>(t->AsDouble());
    }

    if (const Json* fi = j.Get("faceIndex"); fi && fi->IsNumber() && std::isfinite(fi->AsDouble()))
        out.faceIndex = static_cast<int32_t>(std::llround(fi->AsDouble()));

    if (const Json* hn = j.Get("hasNormal"); hn && hn->IsBool())
        out.hasNormal = hn->AsBool();
    else if (const Json* hsn = j.Get("hasSurfaceNormal"); hsn && hsn->IsBool())
        out.hasNormal = hsn->AsBool();

    if (const Json* sn = j.Get("surfaceNormal")) {
        if (!JsonReadVec3(*sn, out.surfaceNormal) && out.hasNormal)
            return false;
    } else if (out.hasNormal) {
        return false;
    }
    return true;
}

Json QuadPointsArrayToJson(const std::vector<SewQuadPoint>& points) {
    Json arr = Json::Array();
    for (const auto& pt : points)
        arr.Push(QuadPointToJson(pt));
    return arr;
}

bool QuadPointsArrayFromJson(const Json& arr, std::vector<SewQuadPoint>& out) {
    if (!arr.IsArray())
        return false;
    out.clear();
    const auto& items = arr.AsArray();
    out.reserve(items.size());
    for (const Json& item : items) {
        SewQuadPoint pt;
        if (!QuadPointFromJson(item, pt))
            return false;
        out.push_back(std::move(pt));
    }
    return true;
}

struct SewToolState;
SewToolState* g_activeSewTool = nullptr;
uint64_t g_nextSewSessionToken = 1u;

struct SewToolState {
    bool active = false;
    bool isDeactivating = false;
    uint64_t quadSessionToken = 0u;
    SewBuildMode buildMode = SewBuildMode::EditExisting;
    ClayMeshPresentationMode referenceDisplay = CLAY_MESH_PRES_GHOST;
    float offset = 0.01f;

    std::string outputMeshId;
    std::string existingMeshId;
    std::vector<std::string> referenceMeshIds;
    std::set<std::string> guideIds;
    std::unordered_map<std::string, PresentationOverrideEntry> referencePresentationLeases;

    bool hasMadeEdits = false;
    bool switchingSelectionMode = false;
    std::string savedVertexMeshId;
    std::vector<uint32_t> savedVertexIds;

    M2MeshSnapshot editingMesh;

    bool isDraggingVertex = false;
    int32_t draggedVertex = -1;
    uint32_t draggedVertexId = kInvalidId;
    Vec3 draggedOriginalWorldPos{};
    Vec3 draggedCurrentWorldPos{};
    int32_t mergeTargetVertex = -1;
    uint32_t mergeTargetVertexId = kInvalidId;
    Vec3 mergeTargetWorldPos{};
    Vec3 dragPlaneNormal{0.0f, 0.0f, 1.0f};
    Vec3 dragPlanePoint{};

    std::vector<SewQuadPoint> quadPoints;
    std::vector<SewQuadPoint> quadPointHistoryBefore;
    bool isQuadDragging = false;
    SewQuadPoint quadDragPoint{};
    bool quadDragPlacementValid = false;
    int32_t movingQuadPointIndex = -1;
    int32_t hoveredQuadPointIndex = -1;
    std::string lastDragHitMeshId;

    bool hasPreviewFace = false;
    std::vector<int32_t> previewFaceIndices;
    std::array<Vec3, 4> previewFaceWorldPositions{};

    bool ctrlHeld = false;
    EdgeLoopResult edgeLoopPreview;
    bool hasEdgeLoopPreview = false;
    std::vector<Vec3> edgeLoopWorldPositions;
    RetainedLineBatch retainedLoopLines;

    bool shiftHeld = false;
    bool hasLastPointer = false;
    Vec2 lastScreen{};
    ClayViewportCamera lastCamera{};

    int32_t sewCount = 0;
    int32_t quadCount = 0;

    ~SewToolState() {
        if (g_activeSewTool == this)
            g_activeSewTool = nullptr;
        ReleaseAllPresentationOverrides();
        retainedLoopLines.Release();
    }

    void AdvanceSessionToken() noexcept {
        quadSessionToken = ++g_nextSewSessionToken;
    }

    float SurfaceOffset() const noexcept {
        return buildMode == SewBuildMode::NewMesh ? offset : 0.0f;
    }

    std::string EditingMeshId() const {
        const std::string& candidate = (buildMode == SewBuildMode::NewMesh)
            ? outputMeshId
            : existingMeshId;
        if (candidate.empty())
            return {};
        if (!IsMeshPrim(GetM2Host(), candidate))
            return {};
        return candidate;
    }

    bool IsReferenceMesh(const std::string& id) const {
        return std::find(referenceMeshIds.begin(), referenceMeshIds.end(), id) != referenceMeshIds.end();
    }

    bool IsGuide(const std::string& id) const {
        return guideIds.find(id) != guideIds.end();
    }

    void ReleaseAllPresentationOverrides() {
        referencePresentationLeases.clear();
    }

    void RefreshReferencePresentation() {
        const auto& host = GetM2Host();
        const std::string targetId = EditingMeshId();
        for (const std::string& id : referenceMeshIds) {
            if ((!targetId.empty() && id == targetId) || referenceDisplay == CLAY_MESH_PRES_INHERIT) {
                referencePresentationLeases.erase(id);
                continue;
            }
            auto it = referencePresentationLeases.find(id);
            if (it != referencePresentationLeases.end() &&
                it->second.lease.Valid() &&
                it->second.mode == referenceDisplay) {
                continue;
            }
            if (it != referencePresentationLeases.end()) {
                referencePresentationLeases.erase(it);
            }
            auto lease = clay::ext::ViewportDomainRegistry::SetTransientMeshOverride(
                host, id.c_str(), referenceDisplay);
            if (lease.Valid()) {
                PresentationOverrideEntry entry;
                entry.lease = std::move(lease);
                entry.mode = referenceDisplay;
                referencePresentationLeases.emplace(id, std::move(entry));
            }
        }
    }

    bool RefreshEditingMesh() {
        const std::string targetId = EditingMeshId();
        if (targetId.empty()) {
            editingMesh = {};
            return false;
        }
        M2MeshSnapshot next;
        if (!LoadMeshSnapshot(GetM2Host(), targetId, next, true, true, false)) {
            editingMesh = {};
            return false;
        }
        editingMesh = std::move(next);
        return editingMesh.Valid();
    }

    void RefreshEditingPresentation() {
        const auto& host = GetM2Host();
        const std::string targetId = EditingMeshId();
        clay::ext::Selection sel(host);
        if (sel) {
            switchingSelectionMode = true;
            if (!targetId.empty()) {
                const auto curSelected = sel.SelectedObjects();
                if (sel.ActiveObject() != targetId || curSelected.size() != 1u || curSelected.front() != targetId) {
                    const char* pathPtr = targetId.c_str();
                    (void)sel.SetSelectedObjects(
                        std::span<const char* const>(&pathPtr, 1u),
                        CLAY_SEL_OP_REPLACE, targetId.c_str());
                }
                sel.SetMode(CLAY_SELECT_VERTEX, targetId.c_str());
                const std::vector<uint32_t> emptyIds;
                sel.SetSelectedComponents(CLAY_SELECT_VERTEX, emptyIds, CLAY_SEL_OP_REPLACE, targetId.c_str());
            } else {
                sel.SetMode(CLAY_SELECT_OBJECT, nullptr);
            }
            switchingSelectionMode = false;
            sel.ClearHover();
        }
        guideIds.clear();
        for (const std::string& id : referenceMeshIds) {
            if (targetId.empty() || id != targetId)
                guideIds.insert(id);
        }
        RefreshEditingMesh();
        RefreshReferencePresentation();
    }

    void ClearEdgeLoopPreview() {
        hasEdgeLoopPreview = false;
        edgeLoopPreview = {};
        edgeLoopWorldPositions.clear();
    }

    void ResetState() {
        isDraggingVertex = false;
        draggedVertex = -1;
        draggedVertexId = kInvalidId;
        draggedOriginalWorldPos = {};
        draggedCurrentWorldPos = {};
        mergeTargetVertex = -1;
        mergeTargetVertexId = kInvalidId;
        mergeTargetWorldPos = {};

        quadPoints.clear();
        quadPointHistoryBefore.clear();
        isQuadDragging = false;
        quadDragPlacementValid = false;
        movingQuadPointIndex = -1;
        hoveredQuadPointIndex = -1;
        hasPreviewFace = false;
        previewFaceIndices.clear();
        lastDragHitMeshId.clear();

        ctrlHeld = false;
        ClearEdgeLoopPreview();
        shiftHeld = false;

        sewCount = 0;
        quadCount = 0;
        guideIds.clear();
    }

    Vec3 WorldToLocal(Vec3 worldPos) const {
        if (editingMesh.Valid())
            return editingMesh.invWorldTransform.TransformPoint(worldPos);
        const std::string targetId = EditingMeshId();
        if (targetId.empty())
            return worldPos;
        clay::ext::Scene scene(GetM2Host());
        if (scene) {
            if (auto wm = scene.GetWorldMatrix(nullptr, targetId.c_str(), true))
                return wm->Inverse().TransformPoint(worldPos);
        }
        return worldPos;
    }

    static bool ResolveRay(const ClayViewportCamera& cam,
                           float screenX,
                           float screenY,
                           const clay::ext::ToolHost& host,
                           Ray& outRay) noexcept {
        Ray r;
        if (host.ScreenToRay(cam, screenX, screenY, r)) {
            r.direction = r.direction.Normalized();
            if (r.direction.LengthSq() > 1e-8f) {
                outRay = r;
                return true;
            }
        }
        return ScreenToRay(cam, screenX, screenY, outRay);
    }

    static bool ResolveProjectWorldToScreen(const ClayViewportCamera& cam,
                                            Vec3 worldPos,
                                            Vec2& outScreen,
                                            const clay::ext::ToolHost* host = nullptr) noexcept {
        Vec2 mathScreen{};
        if (!ProjectWorldToScreen(cam, worldPos, mathScreen))
            return false;
        if (host) {
            Vec2 sp{};
            if (host->ProjectWorldToScreen(cam, worldPos, sp) &&
                std::isfinite(sp.x) && std::isfinite(sp.y)) {
                outScreen = sp;
                return true;
            }
        }
        outScreen = mathScreen;
        return true;
    }

    static bool IsWireframeView(const clay::ext::ToolHost& host) noexcept {
        ClayViewportPresentationState st{};
        if (host.GetViewportPresentationState(st))
            return st.wireframe != CLAY_FALSE;
        return false;
    }

    bool IsPrimVisibleAndNotIsolated(const std::string& primPath) const {
        if (primPath.empty())
            return false;
        clay::ext::Scene scene(GetM2Host());
        if (!scene)
            return true;
        return scene.IsVisibleInHierarchy(nullptr, primPath.c_str()) &&
               scene.IsPrimVisibleInIsolation(nullptr, primPath.c_str());
    }

    bool MeshOccludesComponents(const std::string& primPath) const {
        const auto it = referencePresentationLeases.find(primPath);
        if (it != referencePresentationLeases.end() &&
            it->second.lease.Valid() &&
            (it->second.mode == CLAY_MESH_PRES_GHOST || it->second.mode == CLAY_MESH_PRES_WIRE)) {
            return false;
        }
        return true;
    }

    bool IsPointOccluded(Vec3 worldPos, Vec3 rayOrigin, float distToCamera, bool wireframeView) const {
        if (wireframeView)
            return false;
        const Vec3 delta = worldPos - rayOrigin;
        const float len = delta.Length();
        if (len <= 1e-6f)
            return false;
        Ray ray;
        ray.origin = rayOrigin;
        ray.direction = delta * (1.0f / len);
        const float threshold = distToCamera - std::max(0.0001f, distToCamera * 0.001f);

        const auto& host = GetM2Host();
        const std::vector<std::string> visibleMeshes = CollectAllVisibleMeshPrimPaths(host);
        for (const std::string& path : visibleMeshes) {
            if (!MeshOccludesComponents(path))
                continue;
            if (editingMesh.Valid() && path == editingMesh.primPath) {
                const auto hit = editingMesh.Raycast(ray, false, true);
                if (hit.hit && hit.distance > 1e-5f && hit.distance < threshold)
                    return true;
                continue;
            }
            M2MeshSnapshot snap;
            if (!LoadMeshSnapshot(host, path, snap, true, false, false))
                continue;
            const auto hit = snap.Raycast(ray, false, true);
            if (hit.hit && hit.distance > 1e-5f && hit.distance < threshold)
                return true;
        }
        return false;
    }

    static bool HasFrontFacingIncidentFace(const M2MeshSnapshot& mesh,
                                           uint32_t denseVertex,
                                           const Ray& ray) noexcept {
        if (denseVertex >= mesh.vertexFaces.size())
            return true;
        const auto& faces = mesh.vertexFaces[denseVertex];
        if (faces.empty())
            return true;
        for (uint32_t f : faces) {
            const Vec3 worldNormal = mesh.FaceNormalWorld(f);
            if (worldNormal.LengthSq() < 1e-12f)
                continue;
            if (worldNormal.Dot(ray.direction) < -0.05f)
                return true;
        }
        return false;
    }

    float EstimateMergeLocalPixelRadius(const M2MeshSnapshot& mesh,
                                        const ClayViewportCamera& cam,
                                        Vec3 referenceWorldPos,
                                        float pixelRadius) const noexcept {
        if (pixelRadius <= 0.0f)
            return kMergeThreshold * 100.0f;
        const float worldPerPx = WorldUnitsPerPixel(cam, referenceWorldPos);
        const float worldRadius = pixelRadius * worldPerPx;
        const Mat4 view(cam.view_matrix);
        const Vec3 right = NormalizeOr({view.m[0], view.m[4], view.m[8]}, {1.0f, 0.0f, 0.0f});
        const Vec3 up = NormalizeOr({view.m[1], view.m[5], view.m[9]}, {0.0f, 1.0f, 0.0f});
        const Vec3 refLocal = mesh.invWorldTransform.TransformPoint(referenceWorldPos);
        const float localRight = Distance(mesh.invWorldTransform.TransformPoint(referenceWorldPos + right * worldRadius), refLocal);
        const float localUp = Distance(mesh.invWorldTransform.TransformPoint(referenceWorldPos + up * worldRadius), refLocal);
        return std::max({kMergeThreshold * 100.0f, localRight, localUp});
    }

    static float ComputeVertexLocalScale(const M2MeshSnapshot& mesh, uint32_t denseVertex) noexcept {
        if (denseVertex >= mesh.localPositions.size())
            return 0.0f;
        const Vec3 srcLocal = mesh.localPositions[denseVertex];
        float scale = 0.0f;
        if (denseVertex < mesh.vertexNeighbors.size()) {
            for (uint32_t nb : mesh.vertexNeighbors[denseVertex]) {
                if (nb < mesh.localPositions.size())
                    scale = std::max(scale, Distance(srcLocal, mesh.localPositions[nb]));
            }
        }
        if (scale > 0.0f)
            return scale;
        if (denseVertex < mesh.vertexFaces.size()) {
            for (uint32_t f : mesh.vertexFaces[denseVertex]) {
                for (uint32_t fv : mesh.faces[f]) {
                    if (fv != denseVertex && fv < mesh.localPositions.size())
                        scale = std::max(scale, Distance(srcLocal, mesh.localPositions[fv]));
                }
            }
        }
        return scale;
    }

    static Vec3 ComputeVertexNormalLocal(const M2MeshSnapshot& mesh, uint32_t denseVertex) noexcept {
        Vec3 acc{};
        if (denseVertex >= mesh.vertexFaces.size())
            return acc;
        for (uint32_t f : mesh.vertexFaces[denseVertex]) {
            const auto& ring = mesh.faces[f];
            if (ring.size() < 3u)
                continue;
            const Vec3 n = (mesh.localPositions[ring[1]] - mesh.localPositions[ring[0]])
                               .Cross(mesh.localPositions[ring[2]] - mesh.localPositions[ring[0]]);
            if (n.LengthSq() > 1e-12f)
                acc += n.Normalized();
        }
        return acc.LengthSq() > 1e-12f ? acc.Normalized() : Vec3{};
    }

    // -------------------------------------------------------------------------
    // Picking
    // -------------------------------------------------------------------------

    int32_t PickExistingQuadPoint(const ClayViewportCamera& cam,
                                  Vec2 screenPos,
                                  const clay::ext::ToolHost& host) const {
        if (quadPoints.empty())
            return -1;
        int32_t closestIdx = -1;
        float closestDist = kQuadPointPickPx;
        for (size_t i = 0; i < quadPoints.size(); ++i) {
            Vec2 sp{};
            if (!ResolveProjectWorldToScreen(cam, quadPoints[i].worldPos, sp, &host))
                continue;
            const float dist = (screenPos - sp).Length();
            if (dist < closestDist) {
                closestDist = dist;
                closestIdx = static_cast<int32_t>(i);
            }
        }
        return closestIdx;
    }

    VertexPickResult PickVertexOnActiveMesh(const ClayViewportCamera& cam,
                                            Vec2 screenPos,
                                            const clay::ext::ToolHost& host,
                                            bool updateHover) {
        VertexPickResult result;
        const std::string targetId = EditingMeshId();
        clay::ext::Selection sel(GetM2Host());
        if (targetId.empty() || !editingMesh.Valid() || !IsPrimVisibleAndNotIsolated(targetId)) {
            if (updateHover && sel)
                sel.ClearHover();
            return result;
        }

        const bool wireframe = IsWireframeView(host);
        float bestDist = kVertexDragPickPx;
        float bestDepth = std::numeric_limits<float>::max();
        bool found = false;

        for (uint32_t dv = 0; dv < editingMesh.VertexCount(); ++dv) {
            if (!editingMesh.IsVertexVisibleDense(dv))
                continue;
            const Vec3 world = editingMesh.worldPositions[dv];
            Vec2 projected{};
            if (!ResolveProjectWorldToScreen(cam, world, projected, &host))
                continue;
            const float dist = (projected - screenPos).Length();
            if (dist > bestDist)
                continue;
            Ray vertexRay;
            if (!ResolveRay(cam, projected.x, projected.y, host, vertexRay))
                continue;
            const float depth = Distance(vertexRay.origin, world);
            if (dist == bestDist && depth >= bestDepth)
                continue;
            if (IsPointOccluded(world, vertexRay.origin, depth, wireframe))
                continue;

            bestDist = dist;
            bestDepth = depth;
            result.worldPos = world;
            result.vertexIndex = static_cast<int32_t>(dv);
            result.vertexId = editingMesh.StableVertexId(dv);
            result.isOnActiveMesh = true;
            result.hitMeshId = targetId;
            found = true;
        }

        if (!found) {
            if (updateHover && sel)
                sel.ClearHover();
            return VertexPickResult{};
        }

        if (updateHover && sel && result.vertexId != kInvalidId)
            sel.SetHoverComponent(CLAY_SELECT_VERTEX, result.vertexId, targetId.c_str());
        return result;
    }

    bool SnapQuadPointToVertex(const M2MeshSnapshot& mesh,
                               bool isEditingMesh,
                               const ClayViewportCamera& cam,
                               Vec2 screenPos,
                               Vec3 surfaceWorldPos,
                               const Ray& ray,
                               const clay::ext::ToolHost& host,
                               SewQuadPoint& outPoint) const {
        if (!mesh.Valid())
            return false;
        const Vec3 centerLocal = mesh.invWorldTransform.TransformPoint(surfaceWorldPos);
        const float localRadius = EstimateMergeLocalPixelRadius(mesh, cam, surfaceWorldPos, kQuadVertexSnapPx) * 2.0f;
        const float localRadiusSq = localRadius * localRadius;
        const bool wireframe = IsWireframeView(host);

        float bestDist = kQuadVertexSnapPx;
        int32_t bestDense = -1;
        Vec3 bestWorld{};

        for (uint32_t dv = 0; dv < mesh.VertexCount(); ++dv) {
            if (!mesh.IsVertexVisibleDense(dv))
                continue;
            if (DistanceSq(mesh.localPositions[dv], centerLocal) > localRadiusSq)
                continue;
            const Vec3 world = mesh.worldPositions[dv];
            Vec2 projected{};
            if (!ResolveProjectWorldToScreen(cam, world, projected, &host))
                continue;
            const float dist = (projected - screenPos).Length();
            if (dist > bestDist)
                continue;
            if (!wireframe) {
                if (!HasFrontFacingIncidentFace(mesh, dv, ray))
                    continue;
                if (IsPointOccluded(world, ray.origin, Distance(world, ray.origin), false))
                    continue;
            }
            bestDist = dist;
            bestDense = static_cast<int32_t>(dv);
            bestWorld = world;
        }

        if (bestDense < 0)
            return false;

        outPoint.worldPos = bestWorld;
        outPoint.localPos = WorldToLocal(bestWorld);
        outPoint.edgePoint = {-1, -1, 0.0f};
        outPoint.faceIndex = -1;
        if (isEditingMesh) {
            outPoint.vertexIndex = bestDense;
            outPoint.vertexId = mesh.StableVertexId(static_cast<uint32_t>(bestDense));
        } else {
            outPoint.vertexIndex = -1;
            outPoint.vertexId = kInvalidId;
        }
        return true;
    }

    bool SnapToEdgeOnActiveMesh(const SurfaceHitResult& hit,
                                const ClayViewportCamera& cam,
                                SewQuadPoint& outPoint) const {
        if (!editingMesh.Valid() || hit.denseFace < 0 ||
            static_cast<uint32_t>(hit.denseFace) >= editingMesh.FaceCount()) {
            return false;
        }
        const auto& ring = editingMesh.faces[static_cast<uint32_t>(hit.denseFace)];
        if (ring.size() < 2u)
            return false;

        const float worldRadius = kEdgeSnapPx * WorldUnitsPerPixel(cam, hit.worldPos);
        float closestDist = worldRadius;
        bool found = false;

        for (size_t i = 0; i < ring.size(); ++i) {
            const uint32_t v1 = ring[i];
            const uint32_t v2 = ring[(i + 1u) % ring.size()];
            const Vec3 p1 = editingMesh.worldPositions[v1];
            const Vec3 p2 = editingMesh.worldPositions[v2];
            const Vec3 edge = p2 - p1;
            const float edgeLen = edge.Length();
            if (edgeLen < 0.0001f)
                continue;
            const Vec3 edgeDir = edge * (1.0f / edgeLen);
            const float t = std::clamp((hit.worldPos - p1).Dot(edgeDir) / edgeLen, 0.0f, 1.0f);
            const Vec3 closest = p1 + edgeDir * (t * edgeLen);
            const float dist = Distance(hit.worldPos, closest);
            if (dist < closestDist) {
                closestDist = dist;
                found = true;
                outPoint.worldPos = closest;
                outPoint.localPos = WorldToLocal(closest);
                outPoint.vertexIndex = -1;
                outPoint.vertexId = kInvalidId;
                outPoint.edgePoint = {static_cast<int32_t>(v1), static_cast<int32_t>(v2), t};
                outPoint.faceIndex = hit.denseFace;
            }
        }
        return found;
    }

    bool ResolveQuadPlacementPoint(const ClayViewportCamera& cam,
                                   Vec2 screenPos,
                                   const clay::ext::ToolHost& host,
                                   SewQuadPoint& outPoint,
                                   std::string& outHitMeshId) {
        outHitMeshId.clear();
        const std::string activeId = EditingMeshId();

        Ray ray;
        if (!ResolveRay(cam, screenPos.x, screenPos.y, host, ray))
            return false;

        SurfaceHitResult placement;
        M2MeshSnapshot hitSnapStorage;
        const M2MeshSnapshot* hitSnapPtr = nullptr;

        if (buildMode == SewBuildMode::EditExisting && activeId.empty())
            return false;

        for (const std::string& refId : referenceMeshIds) {
            if (!IsPrimVisibleAndNotIsolated(refId))
                continue;
            if (editingMesh.Valid() && refId == editingMesh.primPath) {
                const auto hit = editingMesh.Raycast(ray, false, true);
                if (hit.hit && hit.distance < placement.distance) {
                    placement.hit = true;
                    placement.distance = hit.distance;
                    placement.worldPos = hit.worldPoint;
                    placement.normal = hit.worldNormal;
                    placement.hasNormal = hit.worldNormal.LengthSq() > 1e-8f;
                    placement.fromSurface = true;
                    placement.isActiveMesh = (refId == activeId);
                    placement.hitMeshId = refId;
                    placement.denseFace = static_cast<int32_t>(hit.denseFace);
                    hitSnapPtr = &editingMesh;
                }
            } else {
                M2MeshSnapshot snap;
                if (!LoadMeshSnapshot(GetM2Host(), refId, snap, true, false, false))
                    continue;
                const auto hit = snap.Raycast(ray, false, true);
                if (hit.hit && hit.distance < placement.distance) {
                    placement.hit = true;
                    placement.distance = hit.distance;
                    placement.worldPos = hit.worldPoint;
                    placement.normal = hit.worldNormal;
                    placement.hasNormal = hit.worldNormal.LengthSq() > 1e-8f;
                    placement.fromSurface = true;
                    placement.isActiveMesh = (refId == activeId);
                    placement.hitMeshId = refId;
                    placement.denseFace = static_cast<int32_t>(hit.denseFace);
                    hitSnapStorage = std::move(snap);
                    hitSnapPtr = &hitSnapStorage;
                }
            }
        }

        if (!placement.hit) {
            if (buildMode != SewBuildMode::NewMesh)
                return false;
            Vec3 planePt{};
            Vec3 planeNormal{0.0f, 1.0f, 0.0f};
            if (!IntersectConstructionPlane(GetM2Host(), cam, ray, planePt, &planeNormal))
                return false;
            const Vec3 fwd = CameraForward(cam);
            if (planeNormal.Dot(fwd) > 0.0f)
                planeNormal = -planeNormal;
            placement.hit = true;
            placement.worldPos = planePt;
            placement.normal = planeNormal.Normalized();
            placement.hasNormal = true;
            placement.fromSurface = false;
            placement.isActiveMesh = false;
            placement.distance = Distance(ray.origin, planePt);
        }

        if (placement.fromSurface &&
            (!placement.hasNormal || placement.normal.Dot(ray.direction) >= -0.0001f)) {
            return false;
        }

        outPoint = {};
        outPoint.worldPos = placement.worldPos;
        outPoint.localPos = WorldToLocal(placement.worldPos);
        outPoint.faceIndex = -1;
        outPoint.surfaceNormal = placement.normal;
        outPoint.hasNormal = placement.hasNormal;
        outHitMeshId = placement.hitMeshId;

        if (editingMesh.Valid() &&
            SnapQuadPointToVertex(editingMesh, true, cam, screenPos, placement.worldPos, ray, host, outPoint)) {
            outHitMeshId = editingMesh.primPath;
            return true;
        }
        if (hitSnapPtr && (!editingMesh.Valid() || hitSnapPtr->primPath != editingMesh.primPath) &&
            SnapQuadPointToVertex(*hitSnapPtr, false, cam, screenPos, placement.worldPos, ray, host, outPoint)) {
            return true;
        }

        SewQuadPoint edgeSnapped;
        if (placement.isActiveMesh && SnapToEdgeOnActiveMesh(placement, cam, edgeSnapped)) {
            edgeSnapped.surfaceNormal = placement.normal;
            edgeSnapped.hasNormal = placement.hasNormal;
            outPoint = edgeSnapped;
            return true;
        }

        if (placement.isActiveMesh && placement.denseFace >= 0) {
            outPoint.faceIndex = placement.denseFace;
        }
        return true;
    }

    // -------------------------------------------------------------------------
    // Vertex Drag & Sew Operations
    // -------------------------------------------------------------------------

    Vec3 ComputeVertexDragPosition(const ClayViewportCamera& cam,
                                   Vec2 screenPos,
                                   const clay::ext::ToolHost& host) const {
        Ray ray;
        if (!ResolveRay(cam, screenPos.x, screenPos.y, host, ray))
            return draggedCurrentWorldPos;

        if (!guideIds.empty()) {
            float bestDist = std::numeric_limits<float>::max();
            Vec3 bestWorld{};
            Vec3 bestNormal{};
            bool hitGuide = false;
            for (const std::string& gid : guideIds) {
                if (!IsPrimVisibleAndNotIsolated(gid))
                    continue;
                M2MeshSnapshot snap;
                if (!LoadMeshSnapshot(GetM2Host(), gid, snap, true, false, false))
                    continue;
                const auto hit = snap.Raycast(ray, false, true);
                if (hit.hit && hit.distance < bestDist) {
                    bestDist = hit.distance;
                    bestWorld = hit.worldPoint;
                    bestNormal = hit.worldNormal;
                    hitGuide = true;
                }
            }
            if (hitGuide)
                return bestWorld + bestNormal * SurfaceOffset();
        }

        Vec3 planePos{};
        if (RayIntersectPlane(ray, dragPlanePoint, dragPlaneNormal, planePos))
            return planePos;
        return draggedCurrentWorldPos;
    }

    bool ApplyInteractiveVertexPosition(uint32_t vertexId,
                                        Vec3 localPos,
                                        ClayMeshRenderUpdateMode renderMode,
                                        const char* editName) {
        const std::string targetId = EditingMeshId();
        if (targetId.empty() || vertexId == kInvalidId)
            return false;
        clay::ext::MeshEdit meshEdit(GetM2Host());
        if (!meshEdit)
            return false;
        const ClayMeshEditIntent intent =
            (renderMode == CLAY_MESH_RENDER_FINAL_POSITIONS)
                ? CLAY_MESH_EDIT_INTENT_FINALIZE_DEFORM
                : CLAY_MESH_EDIT_INTENT_INTERACTIVE_DEFORM;
        auto sessRes = meshEdit.BeginEdit(targetId.c_str(), editName, intent, renderMode, nullptr);
        if (!sessRes)
            return false;
        auto& sess = *sessRes;
        if (!sess.SetVertexPositionsSparse(std::span<const uint32_t>(&vertexId, 1u),
                                           std::span<const Vec3>(&localPos, 1u))) {
            sess.Cancel();
            return false;
        }
        return static_cast<bool>(sess.Commit());
    }

    void UpdateVertexPosition(int32_t vertexIndex,
                              uint32_t vertexId,
                              Vec3 worldPos,
                              bool finalUpdate) {
        if (vertexId == kInvalidId)
            return;
        const Vec3 localPos = WorldToLocal(worldPos);
        ApplyInteractiveVertexPosition(
            vertexId,
            localPos,
            finalUpdate ? CLAY_MESH_RENDER_FINAL_POSITIONS : CLAY_MESH_RENDER_INTERACTIVE_POSITIONS,
            finalUpdate ? "Move Vertex" : "Move Vertex Preview");

        if (editingMesh.Valid()) {
            if (const auto dv = editingMesh.FindDenseVertex(vertexId)) {
                editingMesh.localPositions[*dv] = localPos;
                editingMesh.worldPositions[*dv] = worldPos;
            }
        }
        for (SewQuadPoint& pt : quadPoints) {
            const bool matchesStable = (pt.vertexId == vertexId);
            const bool matchesDense = (!pt.HasVertexId() && pt.vertexIndex == vertexIndex);
            if (!matchesStable && !matchesDense)
                continue;
            pt.worldPos = worldPos;
            pt.localPos = localPos;
            pt.vertexIndex = vertexIndex;
            pt.vertexId = vertexId;
        }
    }

    VertexPickResult FindMergeCandidate(const ClayViewportCamera& cam,
                                        Vec2 screenPos,
                                        const clay::ext::ToolHost& host) {
        VertexPickResult result;
        const std::string targetId = EditingMeshId();
        if (targetId.empty() || !editingMesh.Valid() || draggedVertexId == kInvalidId)
            return result;

        const auto srcOpt = editingMesh.FindDenseVertex(draggedVertexId);
        if (!srcOpt)
            return result;
        const uint32_t srcDense = *srcOpt;

        Ray ray;
        if (!ResolveRay(cam, screenPos.x, screenPos.y, host, ray))
            return result;

        const Vec3 sourceCurrentLocal = WorldToLocal(draggedCurrentWorldPos);
        const float sourceScale = ComputeVertexLocalScale(editingMesh, srcDense);
        const float localPixelRadius = EstimateMergeLocalPixelRadius(
            editingMesh, cam, draggedCurrentWorldPos, kMergeTargetRetainPx);
        const float minLocalRadius = std::max(kMergeThreshold * 100.0f, localPixelRadius * 1.75f);
        const float localSearchRadius =
            sourceScale > 1e-6f ? std::max(minLocalRadius, sourceScale * 2.5f) : minLocalRadius;
        const float desiredAcceptRadius =
            sourceScale > 1e-6f ? std::max(sourceScale * 1.75f, localPixelRadius * 1.25f) : localSearchRadius;
        const float baseLocalAcceptRadius =
            std::max(kMergeThreshold * 100.0f, std::min(localSearchRadius, desiredAcceptRadius));

        const bool wireframe = IsWireframeView(host);
        float bestScore = std::numeric_limits<float>::max();

        for (uint32_t dv = 0; dv < editingMesh.VertexCount(); ++dv) {
            if (dv == srcDense || !editingMesh.IsVertexVisibleDense(dv))
                continue;
            const uint32_t candId = editingMesh.StableVertexId(dv);
            if (candId == kInvalidId || candId == draggedVertexId)
                continue;

            const Vec3 candLocal = editingMesh.localPositions[dv];
            const float localDist = Distance(candLocal, sourceCurrentLocal);
            if (localDist > localSearchRadius)
                continue;

            const Vec3 candWorld = editingMesh.worldPositions[dv];
            if ((candWorld - ray.origin).Dot(ray.direction) <= 0.0f)
                continue;

            const bool retainedTarget =
                (mergeTargetVertexId != kInvalidId && mergeTargetVertexId == candId) ||
                (mergeTargetVertexId == kInvalidId && mergeTargetVertex == static_cast<int32_t>(dv));
            const float screenLimit = retainedTarget ? kMergeTargetRetainPx : kMergeTargetAcquirePx;
            Vec2 sp{};
            if (!ResolveProjectWorldToScreen(cam, candWorld, sp, &host))
                continue;
            const float screenDist = (sp - screenPos).Length();
            if (screenDist > screenLimit)
                continue;

            const float localLimit = retainedTarget
                ? std::min(localSearchRadius, baseLocalAcceptRadius * 1.3f)
                : baseLocalAcceptRadius;
            if (localDist > localLimit)
                continue;

            if (IsPointOccluded(candWorld, ray.origin, Distance(ray.origin, candWorld), wireframe))
                continue;

            const bool boundaryVertex = editingMesh.IsBoundaryVertexDense(dv);
            const float screenNorm = screenDist / std::max(screenLimit, 1e-4f);
            const float localNorm = localDist / std::max(localLimit, 1e-6f);
            float score = screenNorm * screenNorm * 0.55f + localNorm * localNorm * 0.45f;
            if (boundaryVertex)
                score *= 0.85f;
            if (retainedTarget)
                score *= 0.70f;
            if (score >= bestScore)
                continue;

            bestScore = score;
            result.worldPos = candWorld;
            result.vertexIndex = static_cast<int32_t>(dv);
            result.vertexId = candId;
            result.isOnActiveMesh = true;
            result.hitMeshId = targetId;
        }
        return result;
    }

    void RebindQuadPointsAfterSew(uint32_t sourceVertexId,
                                  int32_t targetDense,
                                  uint32_t targetVertexId,
                                  Vec3 targetWorldPos) {
        if (quadPoints.empty())
            return;
        const Vec3 targetLocalPos = WorldToLocal(targetWorldPos);
        for (SewQuadPoint& pt : quadPoints) {
            const bool matchesStable = (sourceVertexId != kInvalidId && pt.vertexId == sourceVertexId);
            const bool matchesDense = (!pt.HasVertexId() && pt.vertexIndex == draggedVertex);
            if (!matchesStable && !matchesDense)
                continue;
            pt.vertexIndex = targetDense;
            pt.vertexId = targetVertexId;
            pt.worldPos = targetWorldPos;
            pt.localPos = targetLocalPos;
            pt.edgePoint = {-1, -1, 0.0f};
            pt.faceIndex = -1;
        }
        hasPreviewFace = false;
        previewFaceIndices.clear();
    }

    void FinalizeVertexMove(const clay::ext::ToolHost& host,
                            int32_t vertexIndex,
                            Vec3 origWorld,
                            Vec3 newWorld) {
        const std::string targetId = EditingMeshId();
        if (targetId.empty() || draggedVertexId == kInvalidId)
            return;

        if (Distance(origWorld, newWorld) < 0.0001f) {
            UpdateVertexPosition(vertexIndex, draggedVertexId, newWorld, true);
            return;
        }

        hasMadeEdits = true;
        const Vec3 origLocal = WorldToLocal(origWorld);
        const Vec3 newLocal = WorldToLocal(newWorld);

        // 100%-binary undoable vertex deform stroke commit (zero JSON command hacks).
        clay::ext::MeshEdit meshEdit(GetM2Host());
        const uint32_t vid = draggedVertexId;
        auto strokeRes = meshEdit.CommitVertexDeformStroke(
            targetId.c_str(),
            "Move Vertex",
            std::span<const uint32_t>(&vid, 1u),
            std::span<const Vec3>(&origLocal, 1u),
            std::span<const Vec3>(&newLocal, 1u),
            nullptr);
        if (!strokeRes) {
            ApplyInteractiveVertexPosition(
                draggedVertexId, newLocal, CLAY_MESH_RENDER_FINAL_POSITIONS, "Move Vertex");
            const std::string err = strokeRes.Message();
            host.SetStatus(err.empty() ? "Move vertex failed" : err.c_str(), CLAY_SEVERITY_WARNING);
            return;
        }
        RefreshEditingMesh();
        RefreshBoundQuadPointPositions();
        host.SetStatus("Vertex moved.");
    }

    void PerformSew(const clay::ext::ToolHost& host,
                    int32_t sourceVertex,
                    uint32_t sourceVertexId,
                    int32_t targetVertex,
                    uint32_t targetVertexId) {
        const std::string targetId = EditingMeshId();
        if (targetId.empty() || sourceVertexId == kInvalidId || targetVertexId == kInvalidId ||
            sourceVertexId == targetVertexId) {
            FinalizeVertexMove(host, sourceVertex, draggedOriginalWorldPos, draggedCurrentWorldPos);
            host.SetStatus("Sew skipped: merge target is no longer valid.", CLAY_SEVERITY_WARNING);
            return;
        }

        RefreshEditingMesh();
        const auto targetDenseOpt = editingMesh.FindDenseVertex(targetVertexId);
        const auto sourceDenseOpt = editingMesh.FindDenseVertex(sourceVertexId);
        if (!targetDenseOpt || !sourceDenseOpt) {
            FinalizeVertexMove(host, sourceVertex, draggedOriginalWorldPos, draggedCurrentWorldPos);
            host.SetStatus("Sew skipped: merge target is no longer valid.", CLAY_SEVERITY_WARNING);
            return;
        }
        sourceVertex = static_cast<int32_t>(*sourceDenseOpt);
        targetVertex = static_cast<int32_t>(*targetDenseOpt);
        const Vec3 targetLocalPos = editingMesh.localPositions[*targetDenseOpt];
        const Vec3 targetWorldPos = editingMesh.worldPositions[*targetDenseOpt];

        const float localScale = std::max(
            ComputeVertexLocalScale(editingMesh, *sourceDenseOpt),
            ComputeVertexLocalScale(editingMesh, *targetDenseOpt));
        const float mergeDist = Distance(editingMesh.localPositions[*sourceDenseOpt], targetLocalPos);
        const float safeDist = std::max(kMergeThreshold * 100.0f, std::max(0.001f, localScale * 3.0f));
        if (std::isfinite(mergeDist) && std::isfinite(safeDist) && mergeDist > safeDist) {
            FinalizeVertexMove(host, sourceVertex, draggedOriginalWorldPos, draggedCurrentWorldPos);
            host.SetStatus("Sew rejected: merge target is too far from the moved vertex.", CLAY_SEVERITY_WARNING);
            return;
        }

        const Vec3 origLocal = WorldToLocal(draggedOriginalWorldPos);
        ApplyInteractiveVertexPosition(
            sourceVertexId, origLocal, CLAY_MESH_RENDER_NONE, "Prepare Sew Merge Undo");

        const Json args = Json::Object({
            {"meshId", targetId},
            {"preserveTargetPosition", true},
            {"updateSelection", false},
            {"vertexIds", Json::Array({static_cast<uint64_t>(sourceVertexId), static_cast<uint64_t>(targetVertexId)})},
            {"targetVertexId", static_cast<uint64_t>(targetVertexId)},
        });
        std::string err;
        if (!host.ExecuteCommandJson("mesh.mergeVertices", args.Dump().c_str(), nullptr, &err)) {
            FinalizeVertexMove(host, sourceVertex, draggedOriginalWorldPos, draggedCurrentWorldPos);
            host.SetStatus(err.empty() ? "Sew skipped: merge failed, kept vertex move." : err.c_str(),
                           CLAY_SEVERITY_WARNING);
            return;
        }

        hasMadeEdits = true;
        RefreshEditingMesh();
        RebindQuadPointsAfterSew(sourceVertexId, targetVertex, targetVertexId, targetWorldPos);
        RefreshBoundQuadPointPositions();
        sewCount++;

        const std::string srcLabel = sourceVertex >= 0
            ? std::to_string(sourceVertex)
            : ("id " + std::to_string(sourceVertexId));
        const std::string dstLabel = targetVertex >= 0
            ? std::to_string(targetVertex)
            : ("id " + std::to_string(targetVertexId));
        const std::string msg = "Sewn vertex " + srcLabel + " to " + dstLabel;
        host.SetStatus(msg.c_str());
    }

    void FinalizeVertexDrag(const clay::ext::ToolHost& host) {
        isDraggingVertex = false;
        host.SetWantsPointerCapture(false);
        const bool hasDragged = (draggedVertexId != kInvalidId || draggedVertex >= 0);
        const bool hasMerge = (mergeTargetVertexId != kInvalidId || mergeTargetVertex >= 0);
        if (hasDragged && hasMerge) {
            PerformSew(host, draggedVertex, draggedVertexId, mergeTargetVertex, mergeTargetVertexId);
        } else if (hasDragged) {
            FinalizeVertexMove(host, draggedVertex, draggedOriginalWorldPos, draggedCurrentWorldPos);
        }

        draggedVertex = -1;
        draggedVertexId = kInvalidId;
        mergeTargetVertex = -1;
        mergeTargetVertexId = kInvalidId;
        hoveredQuadPointIndex = -1;
        clay::ext::Selection sel(GetM2Host());
        if (sel)
            sel.ClearHover();
    }

    // -------------------------------------------------------------------------
    // Quad Point History & Reconciliation
    // -------------------------------------------------------------------------

    void ApplyQuadPointHistorySnapshot(const std::vector<SewQuadPoint>& points) {
        quadPoints = points;
        isQuadDragging = false;
        movingQuadPointIndex = -1;
        hoveredQuadPointIndex = -1;
        quadDragPlacementValid = false;
        lastDragHitMeshId.clear();
        quadPointHistoryBefore.clear();
        hasPreviewFace = false;
        previewFaceIndices.clear();
        if (shiftHeld && quadPoints.size() >= 3u && hasLastPointer) {
            UpdateFacePreview(lastCamera, lastScreen, nullptr);
        }
    }

    void PushQuadPointHistoryAction(const clay::ext::ToolHost& host,
                                    const std::string& name,
                                    const std::vector<SewQuadPoint>& before) {
        if (QuadPointListsEqual(before, quadPoints))
            return;
        const Json afterJson = QuadPointsArrayToJson(quadPoints);
        ApplyQuadPointHistorySnapshot(before);

        const Json args = Json::Object({
            {"operation", name},
            {"points", afterJson},
            {"historyId", kSewTransientHistoryId},
        });
        std::string err;
        if (!host.ExecuteCommandJson(kSewEditQuadPointsCommandId, args.Dump().c_str(), nullptr, &err)) {
            std::vector<SewQuadPoint> fallback;
            if (QuadPointsArrayFromJson(afterJson, fallback))
                ApplyQuadPointHistorySnapshot(fallback);
            host.SetStatus(err.empty() ? "Sew quad point command failed" : err.c_str(), CLAY_SEVERITY_WARNING);
        }
    }

    void RefreshBoundQuadPointPositions() {
        if (!editingMesh.Valid() || quadPoints.empty())
            return;
        for (SewQuadPoint& pt : quadPoints) {
            if (!pt.HasVertexId())
                continue;
            const auto dv = editingMesh.FindDenseVertex(pt.vertexId);
            if (!dv)
                continue;
            pt.detachedVertexId = kInvalidId;
            pt.localPos = editingMesh.localPositions[*dv];
            pt.worldPos = editingMesh.worldPositions[*dv];
            pt.vertexIndex = static_cast<int32_t>(*dv);
        }
    }

    void OnHistoryChanged() {
        if (isDeactivating || !active)
            return;
        const std::string targetId = EditingMeshId();
        clay::ext::Selection sel(GetM2Host());
        if (sel) {
            const auto curSelected = sel.SelectedObjects();
            const bool needRefresh =
                (!targetId.empty() && (sel.ActiveObject() != targetId ||
                                       curSelected.size() != 1u ||
                                       curSelected.front() != targetId ||
                                       sel.Mode() != CLAY_SELECT_VERTEX)) ||
                (targetId.empty() && sel.Mode() != CLAY_SELECT_OBJECT);
            if (needRefresh)
                RefreshEditingPresentation();
            else
                RefreshEditingMesh();
        } else {
            RefreshEditingMesh();
        }

        for (SewQuadPoint& pt : quadPoints) {
            if (!pt.HasVertexId() && pt.HasDetachedVertexId() &&
                editingMesh.Valid() && editingMesh.FindDenseVertex(pt.detachedVertexId).has_value()) {
                pt.vertexId = pt.detachedVertexId;
                pt.detachedVertexId = kInvalidId;
            }
            if (pt.HasVertexId() &&
                (!editingMesh.Valid() || !editingMesh.FindDenseVertex(pt.vertexId).has_value())) {
                pt.detachedVertexId = pt.vertexId;
                pt.vertexId = kInvalidId;
                pt.vertexIndex = -1;
                pt.edgePoint = {};
                pt.faceIndex = -1;
                if (pt.hasNormal)
                    pt.worldPos -= pt.surfaceNormal.Normalized() * SurfaceOffset();
                pt.localPos = editingMesh.Valid()
                    ? editingMesh.invWorldTransform.TransformPoint(pt.worldPos)
                    : pt.worldPos;
            }
        }
        hasPreviewFace = false;
        previewFaceIndices.clear();
        RefreshBoundQuadPointPositions();
    }

    // -------------------------------------------------------------------------
    // Face Preview Solver
    // -------------------------------------------------------------------------

    void UpdateFacePreview(const ClayViewportCamera& cam,
                           Vec2 cursor,
                           const clay::ext::ToolHost* host) {
        hasPreviewFace = false;
        previewFaceIndices.clear();
        if (quadPoints.size() < 3u)
            return;

        constexpr size_t kMaxNearbyPoints = 8u;
        struct ScreenPoint {
            int32_t index = -1;
            float distSq = std::numeric_limits<float>::max();
            Vec2 screen{};
            Vec3 world{};
            int32_t denseVertex = -1;
        };
        std::array<ScreenPoint, kMaxNearbyPoints> nearby{};

        const bool hasActiveMesh = editingMesh.Valid();
        for (size_t i = 0; i < quadPoints.size(); ++i) {
            const SewQuadPoint& pt = quadPoints[i];
            Vec3 world = pt.worldPos;
            int32_t denseVertex = -1;
            if (pt.HasVertexId()) {
                if (!hasActiveMesh)
                    return;
                const auto dv = editingMesh.FindDenseVertex(pt.vertexId);
                if (!dv)
                    continue;
                denseVertex = static_cast<int32_t>(*dv);
                world = editingMesh.worldPositions[*dv];
            } else if (pt.hasNormal) {
                world += pt.surfaceNormal.Normalized() * SurfaceOffset();
            }
            Vec2 screen{};
            if (!ResolveProjectWorldToScreen(cam, world, screen, host))
                continue;
            const Vec2 delta = cursor - screen;
            const float distSq = delta.Dot(delta);
            if (!std::isfinite(distSq))
                continue;
            for (size_t slot = 0; slot < nearby.size(); ++slot) {
                if (distSq >= nearby[slot].distSq)
                    continue;
                for (size_t tail = nearby.size() - 1u; tail > slot; --tail)
                    nearby[tail] = nearby[tail - 1u];
                nearby[slot] = {static_cast<int32_t>(i), distSq, screen, world, denseVertex};
                break;
            }
        }
        if (nearby[2].index < 0)
            return;

        const float radiusSq = std::max(48.0f * 48.0f, nearby[2].distSq * 3.0625f);
        size_t count = (quadPoints.size() == 4u && nearby[3].index >= 0) ? 4u : 3u;
        while (count < nearby.size() && nearby[count].index >= 0 && nearby[count].distSq <= radiusSq)
            ++count;

        auto cross2 = [](Vec2 a, Vec2 b) noexcept { return a.x * b.y - a.y * b.x; };

        struct Candidate {
            std::array<ScreenPoint, 4> points{};
            size_t count = 0u;
            float quality = 0.0f;
            float score = std::numeric_limits<float>::max();
        };
        Candidate bestQuad, bestTriangle;

        auto evaluate = [&](std::array<ScreenPoint, 4> points, size_t corners) {
            Vec2 center{};
            float distance = 0.0f;
            for (size_t i = 0; i < corners; ++i) {
                center += points[i].screen;
                distance += points[i].distSq;
            }
            center = center * (1.0f / static_cast<float>(corners));
            if (corners == 3u) {
                std::sort(points.begin(), points.begin() + 3,
                          [center](const ScreenPoint& a, const ScreenPoint& b) {
                              return std::atan2(a.screen.y - center.y, a.screen.x - center.x) <
                                     std::atan2(b.screen.y - center.y, b.screen.x - center.x);
                          });
            }
            if (corners == 4u) {
                auto crosses = [&](size_t a, size_t b, size_t c, size_t d) {
                    const Vec2 ab = points[b].screen - points[a].screen;
                    const Vec2 cd = points[d].screen - points[c].screen;
                    return cross2(ab, points[c].screen - points[a].screen) *
                               cross2(ab, points[d].screen - points[a].screen) < 0.0f &&
                           cross2(cd, points[a].screen - points[c].screen) *
                               cross2(cd, points[b].screen - points[c].screen) < 0.0f;
                };
                if (crosses(0, 1, 2, 3) || crosses(1, 2, 3, 0))
                    return;
            }

            bool inside = false;
            bool nearBoundary = false;
            for (size_t i = 0; i < corners; ++i) {
                const Vec2 a = points[i].screen;
                const Vec2 b = points[(i + 1u) % corners].screen;
                const Vec2 edge = b - a;
                const float lengthSq = edge.Dot(edge);
                if (lengthSq < 0.25f)
                    return;
                const float t = std::clamp((cursor - a).Dot(edge) / lengthSq, 0.0f, 1.0f);
                const Vec2 delta = cursor - (a + edge * t);
                nearBoundary |= delta.Dot(delta) <= 4.0f;
                if ((a.y > cursor.y) != (b.y > cursor.y) &&
                    cursor.x < a.x + (cursor.y - a.y) * edge.x / edge.y) {
                    inside = !inside;
                }
            }
            if (!inside && !nearBoundary)
                return;

            float quality = 1.0f;
            float minEdgeSq = std::numeric_limits<float>::max();
            float maxEdgeSq = 0.0f;
            Vec3 normal{};
            Vec3 expectedNormal{};
            for (size_t i = 0; i < corners; ++i) {
                const auto& a = points[i];
                const auto& b = points[(i + 1u) % corners];
                const auto& c = points[(i + 2u) % corners];
                const Vec2 edge = b.screen - a.screen;
                const Vec2 next = c.screen - b.screen;
                const float edgeSq = edge.Dot(edge);
                const float turn = cross2(edge, next);
                if (std::fabs(turn) <= 0.01f)
                    return;
                quality = std::min(quality, std::fabs(turn) / std::sqrt(edgeSq * next.Dot(next)));
                const Vec3 worldEdge = b.world - a.world;
                const float worldEdgeSq = worldEdge.Dot(worldEdge);
                minEdgeSq = std::min(minEdgeSq, worldEdgeSq);
                maxEdgeSq = std::max(maxEdgeSq, worldEdgeSq);
                normal += (a.world - points[0].world).Cross(b.world - points[0].world);
                const SewQuadPoint& qp = quadPoints[static_cast<size_t>(a.index)];
                if (qp.hasNormal)
                    expectedNormal += qp.surfaceNormal;
                for (size_t j = i + 1u; j < corners; ++j) {
                    if (a.denseVertex >= 0 && a.denseVertex == points[j].denseVertex)
                        return;
                }
            }
            if (!std::isfinite(maxEdgeSq) || maxEdgeSq <= 0.0f || minEdgeSq <= maxEdgeSq * 1.0e-8f)
                return;
            quality = std::min(quality, std::sqrt(minEdgeSq / maxEdgeSq));
            normal = normal * (1.0f / maxEdgeSq);
            if (normal.Length() <= 1.0e-6f)
                return;

            const float invMaxEdge = 1.0f / std::sqrt(maxEdgeSq);
            for (size_t i = 0; i < corners; ++i) {
                const Vec3 a = (points[(i + 1u) % corners].world - points[i].world) * invMaxEdge;
                const Vec3 b = (points[(i + 2u) % corners].world - points[(i + 1u) % corners].world) * invMaxEdge;
                const Vec3 turn = a.Cross(b);
                if (std::fabs(turn.Dot(normal)) <= 1.0e-8f)
                    return;
                quality = std::min(quality, turn.Length() / (a.Length() * b.Length()));
            }

            bool reverse = normal.Dot(expectedNormal) < 0.0f;
            std::optional<bool> boundaryReverse;
            bool allBound = true;
            for (size_t i = 0; i < corners; ++i) {
                const int32_t a = points[i].denseVertex;
                const int32_t b = points[(i + 1u) % corners].denseVertex;
                allBound = allBound && (a >= 0);
                if (a < 0 || b < 0 || !hasActiveMesh)
                    continue;
                const auto adjFaces = editingMesh.FacesOfEdgeDense(
                    static_cast<uint32_t>(a), static_cast<uint32_t>(b));
                if (adjFaces.size() >= 2u)
                    return;
                for (uint32_t face : adjFaces) {
                    const auto& loop = editingMesh.faces[face];
                    for (size_t j = 0; j < loop.size(); ++j) {
                        const uint32_t u = loop[j];
                        const uint32_t v = loop[(j + 1u) % loop.size()];
                        if ((u == static_cast<uint32_t>(a) && v == static_cast<uint32_t>(b)) ||
                            (u == static_cast<uint32_t>(b) && v == static_cast<uint32_t>(a))) {
                            const bool requiredReverse = (u == static_cast<uint32_t>(a));
                            if (boundaryReverse && *boundaryReverse != requiredReverse)
                                return;
                            boundaryReverse = requiredReverse;
                        }
                    }
                }
            }
            if (allBound && hasActiveMesh) {
                const uint32_t v0 = static_cast<uint32_t>(points[0].denseVertex);
                if (v0 < editingMesh.vertexFaces.size()) {
                    for (uint32_t face : editingMesh.vertexFaces[v0]) {
                        const auto& loop = editingMesh.faces[face];
                        bool contained = true;
                        for (size_t i = 1u; i < corners; ++i) {
                            const uint32_t vi = static_cast<uint32_t>(points[i].denseVertex);
                            contained = contained && (std::find(loop.begin(), loop.end(), vi) != loop.end());
                        }
                        if (contained)
                            return;
                    }
                }
            }

            reverse = boundaryReverse.value_or(reverse);
            if (reverse)
                std::reverse(points.begin(), points.begin() + static_cast<std::ptrdiff_t>(corners));

            if (corners == 4u) {
                float area = 0.0f;
                for (size_t i = 0; i < 4u; ++i)
                    area += cross2(points[i].screen, points[(i + 1u) % 4u].screen);
                for (size_t i = 0; i < 4u; ++i) {
                    const Vec2 incoming = points[i].screen - points[(i + 3u) % 4u].screen;
                    const Vec2 outgoing = points[(i + 1u) % 4u].screen - points[i].screen;
                    if (cross2(incoming, outgoing) * area < 0.0f) {
                        std::rotate(points.begin(), points.begin() + static_cast<std::ptrdiff_t>(i),
                                    points.begin() + 4);
                        break;
                    }
                }
            }

            Candidate& best = (corners == 4u) ? bestQuad : bestTriangle;
            const float score = distance / (static_cast<float>(corners) * radiusSq) + 0.25f * (1.0f - quality);
            if (score < best.score)
                best = {points, corners, quality, score};
        };

        for (size_t a = 0; a + 2u < count; ++a) {
            for (size_t b = a + 1u; b + 1u < count; ++b) {
                for (size_t c = b + 1u; c < count; ++c) {
                    evaluate({nearby[a], nearby[b], nearby[c], {}}, 3u);
                    for (size_t d = c + 1u; d < count; ++d) {
                        evaluate({nearby[a], nearby[b], nearby[c], nearby[d]}, 4u);
                        evaluate({nearby[a], nearby[b], nearby[d], nearby[c]}, 4u);
                        evaluate({nearby[a], nearby[c], nearby[b], nearby[d]}, 4u);
                    }
                }
            }
        }

        const Candidate& best = bestQuad.count ? bestQuad : bestTriangle;
        if (!best.count)
            return;
        for (size_t i = 0; i < best.count; ++i) {
            previewFaceIndices.push_back(best.points[i].index);
            previewFaceWorldPositions[i] = best.points[i].world;
        }
        hasPreviewFace = true;
    }

    void CreatePreviewFace(const clay::ext::ToolHost& host) {
        if (!hasPreviewFace || (previewFaceIndices.size() != 3u && previewFaceIndices.size() != 4u)) {
            host.SetStatus("Need a valid three- or four-point face preview.");
            return;
        }

        const std::string activeId = EditingMeshId();
        const bool createOutput = (buildMode == SewBuildMode::NewMesh && activeId.empty());
        if (!createOutput && (activeId.empty() || !editingMesh.Valid()))
            return;

        const bool triangle = (previewFaceIndices.size() == 3u);
        Json pointValues = Json::Array();
        std::array<Vec3, 4> cornerWorldPositions{};
        std::array<bool, 4> reused{};
        const Mat4 invXform = (!createOutput && editingMesh.Valid())
            ? editingMesh.invWorldTransform
            : Mat4::Identity();

        for (size_t i = 0; i < previewFaceIndices.size(); ++i) {
            const SewQuadPoint& qp = quadPoints[static_cast<size_t>(previewFaceIndices[i])];
            std::optional<uint32_t> aliveDense;
            if (!createOutput && qp.HasVertexId() && editingMesh.Valid())
                aliveDense = editingMesh.FindDenseVertex(qp.vertexId);
            reused[i] = aliveDense.has_value();

            Vec3 worldPos = qp.worldPos;
            if (reused[i]) {
                worldPos = editingMesh.worldPositions[*aliveDense];
            } else if (qp.hasNormal) {
                worldPos += qp.surfaceNormal.Normalized() * SurfaceOffset();
            }
            cornerWorldPositions[i] = worldPos;

            if (createOutput) {
                pointValues.Push(Json::Object({
                    {"kind", "world"},
                    {"worldPos", Vec3ToJson(worldPos)},
                }));
            } else if (reused[i]) {
                pointValues.Push(Json::Object({
                    {"kind", "existing"},
                    {"vertexId", static_cast<uint64_t>(qp.vertexId)},
                }));
            } else {
                pointValues.Push(Json::Object({
                    {"kind", triangle ? "newLocal" : "new"},
                    {"localPos", Vec3ToJson(invXform.TransformPoint(worldPos))},
                }));
            }
        }

        Json args = Json::Object({
            {"points", std::move(pointValues)},
            {"expectedNormal", Vec3ToJson({0.0f, 0.0f, 0.0f})},
        });
        if (createOutput) {
            args.Set("mode", "createObject");
            args.Set("name", "Sew Mesh");
        } else {
            args.Set("meshId", activeId);
            if (triangle) {
                args.Set("mode", "appendToMesh");
                args.Set("renderUpdate", "full");
            }
        }

        const char* cmdId = (createOutput || triangle) ? "mesh.createPoly" : "mesh.createQuad";
        std::string resJson;
        std::string err;
        const bool prevSwitching = switchingSelectionMode;
        switchingSelectionMode = true;
        const bool ok = host.ExecuteCommandJson(cmdId, args.Dump().c_str(), &resJson, &err);
        switchingSelectionMode = prevSwitching;
        if (!ok) {
            host.SetStatus(err.empty() ? "Create face failed" : err.c_str(), CLAY_SEVERITY_WARNING);
            return;
        }

        Json res;
        (void)Json::Parse(resJson, res);

        if (createOutput) {
            const std::string createdId = res.String("id");
            if (createdId.empty())
                return;
            outputMeshId = createdId;
            RefreshEditingPresentation();
            if (!editingMesh.Valid())
                return;
            for (size_t i = 0; i < previewFaceIndices.size(); ++i) {
                SewQuadPoint& qp = quadPoints[static_cast<size_t>(previewFaceIndices[i])];
                for (uint32_t v = 0; v < editingMesh.VertexCount(); ++v) {
                    if (Distance(editingMesh.worldPositions[v], cornerWorldPositions[i]) <= 1.0e-5f) {
                        qp.vertexId = editingMesh.StableVertexId(v);
                        qp.vertexIndex = static_cast<int32_t>(v);
                        break;
                    }
                }
            }
            for (SewQuadPoint& qp : quadPoints)
                qp.localPos = editingMesh.invWorldTransform.TransformPoint(qp.worldPos);
        } else {
            RefreshEditingMesh();
            if (const Json* ids = res.Get("createdVertexIds"); ids && ids->IsArray()) {
                const auto& arr = ids->AsArray();
                size_t created = 0u;
                for (size_t i = 0; i < previewFaceIndices.size(); ++i) {
                    if (reused[i] || created >= arr.size())
                        continue;
                    SewQuadPoint& qp = quadPoints[static_cast<size_t>(previewFaceIndices[i])];
                    if (arr[created].IsNumber() && arr[created].AsDouble() >= 0.0) {
                        qp.vertexId = static_cast<uint32_t>(std::llround(arr[created].AsDouble()));
                        qp.vertexIndex = -1;
                    }
                    ++created;
                }
            }
        }
        RefreshBoundQuadPointPositions();

        hasMadeEdits = true;
        hasPreviewFace = false;
        previewFaceIndices.clear();
        if (!triangle)
            quadCount++;

        const std::string statusMsg =
            std::string(triangle ? "Triangle created. " : "Quad created. ") +
            std::to_string(quadPoints.size()) + " points available.";
        host.SetStatus(statusMsg.c_str());
    }

    // -------------------------------------------------------------------------
    // Edge Loop Preview, Insertion & Guide Snapping
    // -------------------------------------------------------------------------

    void UpdateEdgeLoopPreview(const ClayViewportCamera& cam,
                               Vec2 screenPos,
                               const clay::ext::ToolHost& host) {
        if (!editingMesh.Valid()) {
            ClearEdgeLoopPreview();
            return;
        }
        Ray ray;
        if (!ResolveRay(cam, screenPos.x, screenPos.y, host, ray)) {
            ClearEdgeLoopPreview();
            return;
        }
        const auto faceHit = editingMesh.Raycast(ray, false, true);
        if (!faceHit.hit || faceHit.denseFace >= editingMesh.FaceCount()) {
            ClearEdgeLoopPreview();
            return;
        }
        const NearestEdgeHit nearest = FindNearestEdgeOnFace(editingMesh, faceHit.denseFace, faceHit.worldPoint);
        if (!nearest.hit) {
            ClearEdgeLoopPreview();
            return;
        }
        EdgeLoopResult loop = ComputeEdgeLoop(
            editingMesh, nearest.v1, nearest.v2, nearest.t, EdgeLoopPlacementMode::Proportional, true);
        if (!loop.valid || loop.points.empty()) {
            ClearEdgeLoopPreview();
            return;
        }
        edgeLoopPreview = std::move(loop);
        hasEdgeLoopPreview = true;
        edgeLoopWorldPositions.clear();
        edgeLoopWorldPositions.reserve(edgeLoopPreview.points.size());
        for (const CutEdgePoint& ep : edgeLoopPreview.points) {
            edgeLoopWorldPositions.push_back(CutEdgePointWorldPos(editingMesh, ep));
        }
    }

    void SnapNewVerticesToGuides(const std::vector<uint32_t>& newVertices) {
        const std::string targetId = EditingMeshId();
        if (targetId.empty() || guideIds.empty() || newVertices.empty())
            return;
        if (!RefreshEditingMesh())
            return;

        std::vector<M2MeshSnapshot> guides;
        guides.reserve(guideIds.size());
        for (const std::string& gid : guideIds) {
            if (!IsPrimVisibleAndNotIsolated(gid))
                continue;
            M2MeshSnapshot snap;
            if (LoadMeshSnapshot(GetM2Host(), gid, snap, true, false, false))
                guides.push_back(std::move(snap));
        }
        if (guides.empty())
            return;

        std::vector<uint32_t> snappedIds;
        std::vector<Vec3> snappedLocals;
        snappedIds.reserve(newVertices.size());
        snappedLocals.reserve(newVertices.size());

        for (uint32_t vid : newVertices) {
            const auto dvOpt = editingMesh.FindDenseVertex(vid);
            if (!dvOpt)
                continue;
            const uint32_t dv = *dvOpt;
            const Vec3 worldPos = editingMesh.worldPositions[dv];
            Vec3 localNorm = ComputeVertexNormalLocal(editingMesh, dv);
            if (localNorm.LengthSq() <= 1e-12f)
                localNorm = {0.0f, 0.0f, 1.0f};
            const Vec3 worldNorm = NormalizeOr(editingMesh.worldTransform.TransformVector(localNorm), {0.0f, 0.0f, 1.0f});

            float closestDist = 1e30f;
            Vec3 closestPoint = worldPos;
            Vec3 closestNormal = worldNorm;
            bool found = false;

            for (int dir = 0; dir < 2; ++dir) {
                Ray ray;
                ray.origin = worldPos;
                ray.direction = (dir == 0) ? worldNorm : -worldNorm;
                for (const M2MeshSnapshot& guide : guides) {
                    const auto hit = guide.Raycast(ray, false, true);
                    if (hit.hit && hit.distance < closestDist) {
                        closestDist = hit.distance;
                        closestPoint = hit.worldPoint;
                        closestNormal = (hit.worldNormal.LengthSq() > 1e-8f) ? hit.worldNormal : worldNorm;
                        found = true;
                    }
                }
            }
            if (found) {
                const Vec3 finalWorld = closestPoint + closestNormal * SurfaceOffset();
                const Vec3 finalLocal = editingMesh.invWorldTransform.TransformPoint(finalWorld);
                snappedIds.push_back(vid);
                snappedLocals.push_back(finalLocal);
            }
        }

        if (!snappedIds.empty()) {
            clay::ext::MeshEdit meshEdit(GetM2Host());
            if (meshEdit) {
                auto sessRes = meshEdit.BeginEdit(
                    targetId.c_str(),
                    "Snap New Vertices To Guides",
                    CLAY_MESH_EDIT_INTENT_FINALIZE_DEFORM,
                    CLAY_MESH_RENDER_FINAL_POSITIONS,
                    nullptr);
                if (sessRes) {
                    auto& sess = *sessRes;
                    if (sess.SetVertexPositionsSparse(snappedIds, snappedLocals))
                        (void)sess.Commit();
                    else
                        sess.Cancel();
                }
            }
            RefreshEditingMesh();
        }
    }

    void InsertEdgeLoop(const clay::ext::ToolHost& host) {
        if (!hasEdgeLoopPreview || edgeLoopPreview.points.empty())
            return;
        const std::string targetId = EditingMeshId();
        if (targetId.empty() || !editingMesh.Valid())
            return;

        const std::string actionName = edgeLoopPreview.isLoop ? "Insert edge loop" : "Insert edge strip";
        const size_t previewCount = edgeLoopPreview.points.size();

        Json pts = Json::Array();
        for (const CutEdgePoint& ep : edgeLoopPreview.points) {
            const uint32_t v1 = editingMesh.StableVertexId(ep.v1);
            const uint32_t v2 = editingMesh.StableVertexId(ep.v2);
            if (v1 == kInvalidId || v2 == kInvalidId) {
                const std::string msg = actionName + " failed: edge-loop preview references stale vertices";
                host.SetStatus(msg.c_str(), CLAY_SEVERITY_ERROR);
                return;
            }
            pts.Push(Json::Object({
                {"v1Id", static_cast<uint64_t>(v1)},
                {"v2Id", static_cast<uint64_t>(v2)},
                {"t", static_cast<double>(std::clamp(ep.t, 0.0f, 1.0f))},
            }));
        }

        const Json args = Json::Object({
            {"meshId", targetId},
            {"paths", Json::Array({std::move(pts)})},
            {"loops", Json::Array({edgeLoopPreview.isLoop})},
        });
        std::string resJson;
        std::string err;
        if (!host.ExecuteCommandJson("mesh.cutPath", args.Dump().c_str(), &resJson, &err)) {
            host.SetStatus(err.empty() ? (actionName + " failed").c_str() : err.c_str(), CLAY_SEVERITY_WARNING);
            return;
        }

        hasMadeEdits = true;

        if (!guideIds.empty() && !resJson.empty()) {
            Json res;
            if (Json::Parse(resJson, res)) {
                const std::vector<uint32_t> createdIds = JsonReadUint32Array(res.Get("createdVertexIds"));
                if (!createdIds.empty())
                    SnapNewVerticesToGuides(createdIds);
            }
        }

        ClearEdgeLoopPreview();
        RefreshEditingMesh();
        RefreshBoundQuadPointPositions();

        const std::string statusMsg = actionName + " (" + std::to_string(previewCount) + " points)";
        host.SetStatus(statusMsg.c_str());
    }

    void AutoAddGuide(const std::string& hitMeshId) {
        if (hitMeshId.empty())
            return;
        const std::string activeId = EditingMeshId();
        if (hitMeshId == activeId)
            return;
        if (IsReferenceMesh(hitMeshId))
            guideIds.insert(hitMeshId);
    }

    void ClearPendingInteraction(const clay::ext::ToolHost& host) {
        if (isDraggingVertex) {
            if (draggedVertexId != kInvalidId)
                UpdateVertexPosition(draggedVertex, draggedVertexId, draggedOriginalWorldPos, true);
            isDraggingVertex = false;
            draggedVertex = -1;
            draggedVertexId = kInvalidId;
            mergeTargetVertex = -1;
            mergeTargetVertexId = kInvalidId;
            host.SetWantsPointerCapture(false);
        }
        AdvanceSessionToken();
        if (clay::ext::Commands cmds(GetM2Host()); cmds) {
            const char* id = kSewTransientHistoryId;
            (void)cmds.RemoveHistoryActionsById(std::span<const char* const>(&id, 1u));
        }
        clay::ext::Selection sel(GetM2Host());
        if (sel)
            sel.ClearHover();
        ResetState();
    }
};

Json SchemaOneOf(std::initializer_list<Json> branches) {
    Json arr = Json::Array();
    for (const Json& b : branches) arr.Push(b);
    return Json::Object({{"oneOf", std::move(arr)}});
}

Json SchemaNull() {
    return Json::Object({{"type", "null"}});
}

std::string BuildSewEditQuadPointsInputSchema() {
    constexpr int64_t kMaxI32 = static_cast<int64_t>(std::numeric_limits<int32_t>::max());
    const Json edgePointSchema = Schema::Object({
        {"v1", Schema::Integer("First dense edge endpoint, or -1.", -1LL, kMaxI32)},
        {"v2", Schema::Integer("Second dense edge endpoint, or -1.", -1LL, kMaxI32)},
        {"t", Schema::Number("Interpolation along the edge.", 0.0, 1.0)},
    }, {"v1", "v2", "t"}, {});

    const Json quadPointSchema = Schema::Object({
        {"worldPos", Schema::Vec3("Guide point in stage world coordinates.")},
        {"localPos", Schema::Vec3("Guide point in target mesh local coordinates.")},
        {"vertexIndex", Schema::Integer("Dense source vertex index, or -1.", -1LL, kMaxI32)},
        {"vertexId", SchemaOneOf({Schema::Integer("Stable source vertex ID.", 0LL, kMaxI32), SchemaNull()})},
        {"edgePoint", edgePointSchema},
        {"faceIndex", Schema::Integer("Dense source face index, or -1.", -1LL, kMaxI32)},
        {"surfaceNormal", Schema::Vec3("Surface normal in mesh local coordinates.")},
        {"hasNormal", Schema::Boolean()},
    }, {"worldPos", "localPos", "vertexIndex", "vertexId",
        "edgePoint", "faceIndex", "surfaceNormal", "hasNormal"},
       "One exact Sew quad guide point.");

    const Json root = Schema::Object({
        {"points", Schema::Array(quadPointSchema, "Complete ordered quad guide snapshot.", 0u)},
        {"operation", Schema::String("Human-readable tool operation.", 1, 256)},
        {"historyId", Schema::String("Transient Sew history coalescing ID.", 1, 256)},
    }, {"points"}, "Exact Sew quad guide snapshot.");
    return root.Dump();
}

std::string BuildSewEditQuadPointsResultSchema() {
    constexpr int64_t kMaxI32 = static_cast<int64_t>(std::numeric_limits<int32_t>::max());
    const Json root = Schema::Object({
        {"pointCount", Schema::Integer("Pending quad point count after edit.", 0LL, kMaxI32)},
        {"operation", SchemaOneOf({Schema::String({}, 1, 256), SchemaNull()})},
        {"historyId", SchemaOneOf({Schema::String({}, 1, 256), SchemaNull()})},
        {"changed", Schema::Boolean()},
    }, {"pointCount", "operation", "historyId", "changed"},
       "Applied Sew quad guide evidence.");
    return root.Dump();
}

} // namespace

bool RegisterSewCommand(const clay::ext::HostContext& host,
                        clay::ext::CommandRegistry& registry,
                        std::string& outError) {
    clay::ext::CommandSpec spec;
    spec.id = kSewEditQuadPointsCommandId;
    spec.displayName = "Edit Sew Quad Points";
    spec.description = "Sets the Sew tool's quad guide point snapshot for retopology workflows.";
    spec.category = "Tool";
    spec.mutationKind = CLAY_COMMAND_TOOL_CONTROL;
    spec.isUndoable = true;
    spec.isRepeatable = false;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_INTERACTIVE;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ALLOWED;
    spec.inputSchemaJson = BuildSewEditQuadPointsInputSchema();
    spec.resultSchemaJson = BuildSewEditQuadPointsResultSchema();
    spec.sampleInputJson = Json::Object({
        {"points", Json::Array()},
        {"operation", "Clear Sew Quad Points"},
        {"historyId", kSewTransientHistoryId},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"pointCount", 0},
        {"operation", "Clear Sew Quad Points"},
        {"historyId", kSewTransientHistoryId},
        {"changed", true},
    }).Dump();

    spec.execute = [](ClayCommandContext*, std::string_view argsJson) -> clay::ext::CommandOutcome {
        Json args;
        std::string parseErr;
        if (!Json::Parse(argsJson, args, &parseErr) || !args.IsObject()) {
            return clay::ext::CommandOutcome::Fail(parseErr.empty() ? "Invalid JSON arguments." : parseErr);
        }
        const Json* pointsVal = args.Get("points");
        if (!pointsVal || !pointsVal->IsArray()) {
            return clay::ext::CommandOutcome::Fail("tool.sew.editQuadPoints requires 'points' array.");
        }

        const Json beforeJson = g_activeSewTool
            ? QuadPointsArrayToJson(g_activeSewTool->quadPoints)
            : Json::Array();
        const uint64_t sessionTok = g_activeSewTool ? g_activeSewTool->quadSessionToken : 0u;

        std::vector<SewQuadPoint> parsedAfter;
        if (!QuadPointsArrayFromJson(*pointsVal, parsedAfter)) {
            return clay::ext::CommandOutcome::Fail("Invalid Sew quad point snapshot.");
        }

        if (g_activeSewTool) {
            g_activeSewTool->ApplyQuadPointHistorySnapshot(parsedAfter);
        }

        const bool changed = (beforeJson.Dump() != pointsVal->Dump());

        Json canonical = Json::Object({
            {"points", *pointsVal},
        });
        Json opOut(nullptr);
        std::string undoLabel = "Edit Sew Quad Points";
        if (const Json* op = args.Get("operation"); op && op->IsString()) {
            canonical.Set("operation", *op);
            opOut = *op;
            if (!op->AsString().empty())
                undoLabel = op->AsString();
        }
        Json hidOut(nullptr);
        if (const Json* hid = args.Get("historyId"); hid && hid->IsString() && !hid->AsString().empty()) {
            canonical.Set("historyId", *hid);
            hidOut = *hid;
        } else {
            canonical.Set("historyId", kSewTransientHistoryId);
        }

        const std::string undoStr = Json::Object({
            {"sessionToken", sessionTok},
            {"before", beforeJson},
            {"after", *pointsVal},
        }).Dump();
        std::vector<uint8_t> undoBytes(undoStr.begin(), undoStr.end());

        const Json result = Json::Object({
            {"pointCount", static_cast<uint64_t>(pointsVal->Size())},
            {"operation", std::move(opOut)},
            {"historyId", std::move(hidOut)},
            {"changed", changed},
        });

        clay::ext::CommandOutcome outcome = clay::ext::CommandOutcome::Ok(
            result.Dump(), std::move(undoBytes), CLAY_CMD_UNDO_PLUGIN_ONLY);
        outcome.canonicalParamsJson = canonical.Dump();
        outcome.statusMessage = "Sew quad points updated.";
        outcome.undoLabel = std::move(undoLabel);
        outcome.pluginHistoryToken = sessionTok;
        return outcome;
    };

    spec.undo = [](ClayCommandContext*, std::span<const uint8_t> undoPayload) -> clay::ext::Result<void> {
        if (undoPayload.empty()) return clay::ext::Result<void>::Success();
        const std::string_view sv(reinterpret_cast<const char*>(undoPayload.data()), undoPayload.size());
        Json payload;
        if (!Json::Parse(sv, payload))
            return clay::ext::Result<void>::Fail(CLAY_ERR_INVALID_ARGUMENT, "Invalid Sew undo payload.");
        const Json* beforeVal = payload.Get("before");
        if (!beforeVal || !beforeVal->IsArray())
            return clay::ext::Result<void>::Fail(CLAY_ERR_INVALID_ARGUMENT, "Missing Sew undo snapshot.");
        const uint64_t tok = static_cast<uint64_t>(std::max<int64_t>(0, payload.Int("sessionToken", 0)));
        if (g_activeSewTool && (tok == 0u || tok == g_activeSewTool->quadSessionToken)) {
            std::vector<SewQuadPoint> pts;
            if (!QuadPointsArrayFromJson(*beforeVal, pts))
                return clay::ext::Result<void>::Fail(CLAY_ERR_INVALID_ARGUMENT, "Malformed Sew undo points.");
            g_activeSewTool->ApplyQuadPointHistorySnapshot(pts);
        }
        return clay::ext::Result<void>::Success();
    };

    spec.redo = [](ClayCommandContext*, std::span<const uint8_t> undoPayload) -> clay::ext::Result<void> {
        if (undoPayload.empty()) return clay::ext::Result<void>::Success();
        const std::string_view sv(reinterpret_cast<const char*>(undoPayload.data()), undoPayload.size());
        Json payload;
        if (!Json::Parse(sv, payload))
            return clay::ext::Result<void>::Fail(CLAY_ERR_INVALID_ARGUMENT, "Invalid Sew redo payload.");
        const Json* afterVal = payload.Get("after");
        if (!afterVal || !afterVal->IsArray())
            return clay::ext::Result<void>::Fail(CLAY_ERR_INVALID_ARGUMENT, "Missing Sew redo snapshot.");
        const uint64_t tok = static_cast<uint64_t>(std::max<int64_t>(0, payload.Int("sessionToken", 0)));
        if (g_activeSewTool && (tok == 0u || tok == g_activeSewTool->quadSessionToken)) {
            std::vector<SewQuadPoint> pts;
            if (!QuadPointsArrayFromJson(*afterVal, pts))
                return clay::ext::Result<void>::Fail(CLAY_ERR_INVALID_ARGUMENT, "Malformed Sew redo points.");
            g_activeSewTool->ApplyQuadPointHistorySnapshot(pts);
        }
        return clay::ext::Result<void>::Success();
    };

    auto res = registry.Register(host, std::move(spec));
    if (!res) {
        outError = res.Message();
        return false;
    }
    return true;
}

bool RegisterSewTool(const clay::ext::HostContext& host,
                     clay::ext::ToolsRegistry& registry,
                     std::string& outError) {
    clay::ext::ViewportToolSpec<SewToolState> spec;
    spec.toolId = "sew";
    spec.displayName = "Sew";
    spec.category = "MeshEditing";
    spec.domainId = "scene3d";
    spec.order = 160;
    spec.flags = 0u;
    spec.isActive = [](const SewToolState& s) -> bool {
        return s.isDraggingVertex || s.isQuadDragging;
    };
    spec.staysActiveOnSelectionModeChange = [](const SewToolState& s) -> bool {
        return s.switchingSelectionMode;
    };
    spec.contextualHelpBody =
        "Drag vertices to move or merge them, click surfaces to place quad points, "
        "hold Shift to create a preview quad or triangle, and Ctrl-click a ghost point "
        "to remove it or elsewhere to insert an edge loop.";

    spec.onActivate = [](SewToolState& s, const clay::ext::ToolHost& host) {
        s.active = true;
        s.isDeactivating = false;
        s.AdvanceSessionToken();
        GetModelingHost().hotState.lastToolId = "sew";
        g_activeSewTool = &s;
        s.ReleaseAllPresentationOverrides();
        s.outputMeshId.clear();
        s.existingMeshId.clear();
        s.referenceMeshIds.clear();
        s.savedVertexIds.clear();
        s.savedVertexMeshId.clear();
        s.buildMode = SewBuildMode::EditExisting;
        s.referenceDisplay = CLAY_MESH_PRES_GHOST;
        s.offset = 0.01f;

        clay::ext::Selection sel(GetM2Host());
        if (sel) {
            s.savedVertexMeshId = sel.ActiveObject();
            if (sel.Mode() == CLAY_SELECT_VERTEX && !s.savedVertexMeshId.empty()) {
                s.savedVertexIds = sel.SelectedComponents(CLAY_SELECT_VERTEX, s.savedVertexMeshId.c_str());
            }
            for (const std::string& id : sel.SelectedObjects()) {
                if (IsMeshPrim(GetM2Host(), id))
                    s.referenceMeshIds.push_back(id);
            }
            if (std::find(s.referenceMeshIds.begin(), s.referenceMeshIds.end(), s.savedVertexMeshId) !=
                s.referenceMeshIds.end()) {
                s.existingMeshId = s.savedVertexMeshId;
            } else if (!s.referenceMeshIds.empty()) {
                s.existingMeshId = s.referenceMeshIds.front();
            }
        }

        s.hasMadeEdits = false;
        s.ResetState();
        s.RefreshEditingPresentation();
        host.SetWantsPointerCapture(false);
    };

    spec.onDeactivate = [](SewToolState& s, const clay::ext::ToolHost& host) {
        s.isDeactivating = true;
        if (s.isDraggingVertex)
            s.FinalizeVertexDrag(host);
        s.ReleaseAllPresentationOverrides();
        s.AdvanceSessionToken();
        if (clay::ext::Commands cmds(GetM2Host()); cmds) {
            const char* id = kSewTransientHistoryId;
            (void)cmds.RemoveHistoryActionsById(std::span<const char* const>(&id, 1u));
        }

        clay::ext::Selection sel(GetM2Host());
        if (sel) {
            if (!s.hasMadeEdits && !s.savedVertexIds.empty() &&
                sel.ActiveObject() == s.savedVertexMeshId &&
                sel.Mode() == CLAY_SELECT_VERTEX) {
                sel.SetSelectedComponents(
                    CLAY_SELECT_VERTEX, s.savedVertexIds, CLAY_SEL_OP_REPLACE, s.savedVertexMeshId.c_str());
            }
            sel.ClearHover();
        }

        host.SetWantsPointerCapture(false);
        s.ResetState();
        s.retainedLoopLines.Release();
        s.isDeactivating = false;
        s.active = false;
        if (g_activeSewTool == &s)
            g_activeSewTool = nullptr;
    };

    spec.onSceneWillChange = [](SewToolState& s) {
        s.ReleaseAllPresentationOverrides();
        s.AdvanceSessionToken();
        if (clay::ext::Commands cmds(GetM2Host()); cmds) {
            const char* id = kSewTransientHistoryId;
            (void)cmds.RemoveHistoryActionsById(std::span<const char* const>(&id, 1u));
        }
        s.outputMeshId.clear();
        s.existingMeshId.clear();
        s.referenceMeshIds.clear();
        s.editingMesh = {};
        s.ResetState();
        s.retainedLoopLines.Release();
    };

    spec.onHistoryChanged = [](SewToolState& s, const clay::ext::ToolHost&) {
        s.OnHistoryChanged();
    };

    spec.onPointerDown = [](SewToolState& s, const ClayToolPointerEvent& ev,
                            const clay::ext::ToolHost& host) -> bool {
        if (ev.button != CLAY_MOUSE_LEFT)
            return false;
        if (HasAlt(ev.modifiers))
            return false;

        s.RefreshEditingMesh();
        const Vec2 screenPos(ev.screen_pos);
        s.hasLastPointer = true;
        s.lastScreen = screenPos;
        s.lastCamera = ev.camera;
        s.shiftHeld = HasShift(ev.modifiers);
        s.ctrlHeld = HasCtrl(ev.modifiers);

        clay::ext::Selection sel(GetM2Host());

        const int32_t existingIdx = s.PickExistingQuadPoint(ev.camera, screenPos, host);
        if (s.ctrlHeld && existingIdx >= 0) {
            s.ClearEdgeLoopPreview();
            s.quadPointHistoryBefore = s.quadPoints;
            s.quadPoints.erase(s.quadPoints.begin() + existingIdx);
            s.hoveredQuadPointIndex = -1;
            s.hasPreviewFace = false;
            s.previewFaceIndices.clear();
            s.PushQuadPointHistoryAction(host, "Remove Quad Point", s.quadPointHistoryBefore);
            s.quadPointHistoryBefore.clear();
            if (sel)
                sel.ClearHover();
            const std::string msg = "Removed quad point. " + std::to_string(s.quadPoints.size()) + " remaining.";
            host.SetStatus(msg.c_str());
            return true;
        }

        if (s.ctrlHeld) {
            if (!s.hasEdgeLoopPreview)
                s.UpdateEdgeLoopPreview(ev.camera, screenPos, host);
            if (s.hasEdgeLoopPreview && !s.edgeLoopPreview.points.empty()) {
                s.InsertEdgeLoop(host);
                return true;
            }
        }

        if (s.shiftHeld && !s.ctrlHeld && s.quadPoints.size() >= 3u) {
            s.UpdateFacePreview(ev.camera, screenPos, &host);
            if (s.hasPreviewFace)
                s.CreatePreviewFace(host);
            return true;
        }

        if (existingIdx >= 0) {
            s.quadPointHistoryBefore = s.quadPoints;
            s.isQuadDragging = true;
            s.movingQuadPointIndex = existingIdx;
            s.hoveredQuadPointIndex = existingIdx;
            s.quadDragPoint = s.quadPoints[static_cast<size_t>(existingIdx)];
            s.quadDragPlacementValid = true;
            host.SetWantsPointerCapture(true);
            if (sel)
                sel.ClearHover();
            return true;
        }

        const VertexPickResult vertex = s.PickVertexOnActiveMesh(ev.camera, screenPos, host, false);
        if (vertex.Valid()) {
            const std::string targetId = s.EditingMeshId();
            if (!targetId.empty()) {
                clay::ext::MeshEdit meshEdit(GetM2Host());
                if (meshEdit) {
                    auto editRes = meshEdit.EnsureMeshEditable(targetId.c_str(), nullptr);
                    if (!editRes) {
                        std::string displayErr = editRes.Message();
                        Json parsedErr;
                        if (!displayErr.empty() && displayErr.front() == '{' &&
                            Json::Parse(displayErr, parsedErr) && parsedErr.IsObject()) {
                            const std::string m = parsedErr.String("message");
                            if (!m.empty()) displayErr = m;
                        }
                        host.SetStatus(
                            displayErr.empty() ? "The active mesh cannot be edited." : displayErr.c_str(),
                            CLAY_SEVERITY_WARNING);
                        return true;
                    }
                }
            }
            s.isDraggingVertex = true;
            s.hoveredQuadPointIndex = -1;
            s.draggedVertex = vertex.vertexIndex;
            s.draggedVertexId = vertex.vertexId;
            s.draggedOriginalWorldPos = vertex.worldPos;
            s.draggedCurrentWorldPos = vertex.worldPos;
            s.mergeTargetVertex = -1;
            s.mergeTargetVertexId = kInvalidId;
            s.dragPlaneNormal = CameraForward(ev.camera);
            s.dragPlanePoint = vertex.worldPos;
            host.SetWantsPointerCapture(true);
            host.SetStatus("Drag to move vertex. Release near another to merge.");
            return true;
        }

        std::string hitMeshId;
        SewQuadPoint placementPoint;
        if (s.ResolveQuadPlacementPoint(ev.camera, screenPos, host, placementPoint, hitMeshId)) {
            s.quadPointHistoryBefore = s.quadPoints;
            s.isQuadDragging = true;
            s.movingQuadPointIndex = -1;
            s.hoveredQuadPointIndex = -1;
            s.quadDragPlacementValid = true;
            s.quadDragPoint = placementPoint;
            s.lastDragHitMeshId = hitMeshId;
            host.SetWantsPointerCapture(true);
            if (sel)
                sel.ClearHover();
            return true;
        }

        return false;
    };

    spec.onPointerMove = [](SewToolState& s, const ClayToolPointerEvent& ev,
                            const clay::ext::ToolHost& host) -> bool {
        const Vec2 screenPos(ev.screen_pos);
        s.hasLastPointer = true;
        s.lastScreen = screenPos;
        s.lastCamera = ev.camera;

        const bool wasShiftHeld = s.shiftHeld;
        const bool wasCtrlHeld = s.ctrlHeld;
        s.shiftHeld = HasShift(ev.modifiers);
        s.ctrlHeld = HasCtrl(ev.modifiers);

        clay::ext::Selection sel(GetM2Host());

        if (HasAlt(ev.modifiers)) {
            s.ClearEdgeLoopPreview();
            if (sel)
                sel.ClearHover();
            return false;
        }

        if (s.ctrlHeld) {
            if (s.isDraggingVertex || s.isQuadDragging) {
                if (s.isDraggingVertex && s.draggedVertexId != kInvalidId)
                    s.UpdateVertexPosition(s.draggedVertex, s.draggedVertexId, s.draggedOriginalWorldPos, true);
                s.isDraggingVertex = false;
                s.isQuadDragging = false;
                s.mergeTargetVertex = -1;
                s.mergeTargetVertexId = kInvalidId;
                s.quadDragPlacementValid = false;
                s.quadPointHistoryBefore.clear();
                host.SetWantsPointerCapture(false);
            }
            s.RefreshEditingMesh();
            s.hasPreviewFace = false;
            s.previewFaceIndices.clear();
            s.hoveredQuadPointIndex = s.PickExistingQuadPoint(ev.camera, screenPos, host);
            if (s.hoveredQuadPointIndex >= 0)
                s.ClearEdgeLoopPreview();
            else
                s.UpdateEdgeLoopPreview(ev.camera, screenPos, host);
            if (sel)
                sel.ClearHover();
            return true;
        } else if (wasCtrlHeld && !s.ctrlHeld) {
            s.ClearEdgeLoopPreview();
        }

        if (wasShiftHeld != s.shiftHeld && !s.shiftHeld) {
            s.hasPreviewFace = false;
            s.previewFaceIndices.clear();
        }

        if (s.isDraggingVertex && (s.draggedVertexId != kInvalidId || s.draggedVertex >= 0)) {
            s.hoveredQuadPointIndex = -1;
            const Vec3 newWorldPos = s.ComputeVertexDragPosition(ev.camera, screenPos, host);
            s.draggedCurrentWorldPos = newWorldPos;
            s.UpdateVertexPosition(s.draggedVertex, s.draggedVertexId, newWorldPos, false);

            const VertexPickResult candidate = s.FindMergeCandidate(ev.camera, screenPos, host);
            const bool sameDragged = (s.draggedVertexId != kInvalidId)
                ? (candidate.vertexId == s.draggedVertexId)
                : (candidate.vertexIndex == s.draggedVertex);
            if (candidate.Valid() && !sameDragged) {
                s.mergeTargetVertex = candidate.vertexIndex;
                s.mergeTargetVertexId = candidate.vertexId;
                s.mergeTargetWorldPos = candidate.worldPos;
                if (sel && candidate.vertexId != kInvalidId) {
                    const std::string targetId = s.EditingMeshId();
                    sel.SetHoverComponent(CLAY_SELECT_VERTEX, candidate.vertexId, targetId.c_str());
                }
            } else {
                s.mergeTargetVertex = -1;
                s.mergeTargetVertexId = kInvalidId;
                if (sel)
                    sel.ClearHover();
            }
            return true;
        }

        if (s.isQuadDragging) {
            s.hoveredQuadPointIndex = -1;
            if (sel)
                sel.ClearHover();
            std::string hitMeshId;
            SewQuadPoint placementPoint;
            if (s.ResolveQuadPlacementPoint(ev.camera, screenPos, host, placementPoint, hitMeshId)) {
                s.quadDragPlacementValid = true;
                s.quadDragPoint = placementPoint;
                s.lastDragHitMeshId = hitMeshId;
            }
            return true;
        }

        s.RefreshEditingMesh();

        if (s.shiftHeld && s.quadPoints.size() >= 3u) {
            s.UpdateFacePreview(ev.camera, screenPos, &host);
        }

        s.hoveredQuadPointIndex = s.PickExistingQuadPoint(ev.camera, screenPos, host);
        if (s.hoveredQuadPointIndex >= 0) {
            if (sel)
                sel.ClearHover();
            return true;
        }

        (void)s.PickVertexOnActiveMesh(ev.camera, screenPos, host, true);
        return false;
    };

    spec.onPointerUp = [](SewToolState& s, const ClayToolPointerEvent& ev,
                          const clay::ext::ToolHost& host) -> bool {
        if (ev.button != CLAY_MOUSE_LEFT)
            return false;

        if (s.isDraggingVertex) {
            s.FinalizeVertexDrag(host);
            return true;
        }

        if (s.isQuadDragging) {
            s.isQuadDragging = false;
            host.SetWantsPointerCapture(false);

            if (!s.quadDragPlacementValid) {
                host.SetStatus(
                    s.movingQuadPointIndex >= 0
                        ? "Quad point unchanged."
                        : "Quad points must be placed on front-facing surfaces.");
                s.movingQuadPointIndex = -1;
                s.hoveredQuadPointIndex = -1;
                s.quadDragPlacementValid = false;
                s.lastDragHitMeshId.clear();
                s.quadPointHistoryBefore.clear();
                return true;
            }

            if (!s.lastDragHitMeshId.empty())
                s.AutoAddGuide(s.lastDragHitMeshId);

            if (s.movingQuadPointIndex >= 0 &&
                static_cast<size_t>(s.movingQuadPointIndex) < s.quadPoints.size()) {
                s.quadPoints[static_cast<size_t>(s.movingQuadPointIndex)] = s.quadDragPoint;
                s.PushQuadPointHistoryAction(host, "Move Quad Point", s.quadPointHistoryBefore);
                host.SetStatus("Quad point moved.");
            } else {
                s.quadPoints.push_back(s.quadDragPoint);
                s.PushQuadPointHistoryAction(host, "Place Quad Point", s.quadPointHistoryBefore);
                std::string msg = "Quad point " + std::to_string(s.quadPoints.size()) + " placed.";
                if (s.quadPoints.size() >= 3u)
                    msg += " Hold Shift to preview a quad or triangle.";
                host.SetStatus(msg.c_str());
            }

            s.movingQuadPointIndex = -1;
            s.hoveredQuadPointIndex = -1;
            s.quadDragPlacementValid = false;
            s.lastDragHitMeshId.clear();
            s.quadPointHistoryBefore.clear();
            return true;
        }

        return false;
    };

    spec.onKeyDown = [](SewToolState& s, ClayKeyCode key, uint32_t, const ClayViewportCamera& cam,
                        const clay::ext::ToolHost& host) -> bool {
        if (IsShiftKey(key)) {
            s.shiftHeld = true;
            if (s.hasLastPointer && !s.isDraggingVertex && !s.isQuadDragging && s.quadPoints.size() >= 3u) {
                s.RefreshEditingMesh();
                s.UpdateFacePreview(cam, s.lastScreen, &host);
            }
            return false;
        }
        if (IsCtrlKey(key)) {
            s.ctrlHeld = true;
            if (s.hasLastPointer && !s.isDraggingVertex && !s.isQuadDragging) {
                s.RefreshEditingMesh();
                s.hoveredQuadPointIndex = s.PickExistingQuadPoint(cam, s.lastScreen, host);
                if (s.hoveredQuadPointIndex >= 0)
                    s.ClearEdgeLoopPreview();
                else
                    s.UpdateEdgeLoopPreview(cam, s.lastScreen, host);
            }
            return false;
        }
        if (key == CLAY_KEY_ESCAPE) {
            if (s.isDraggingVertex && (s.draggedVertexId != kInvalidId || s.draggedVertex >= 0)) {
                s.UpdateVertexPosition(s.draggedVertex, s.draggedVertexId, s.draggedOriginalWorldPos, true);
                s.isDraggingVertex = false;
                s.draggedVertex = -1;
                s.draggedVertexId = kInvalidId;
                s.mergeTargetVertex = -1;
                s.mergeTargetVertexId = kInvalidId;
                s.hoveredQuadPointIndex = -1;
                host.SetWantsPointerCapture(false);
                host.SetStatus("Vertex move cancelled.");
                return true;
            }
            if (s.isQuadDragging) {
                s.isQuadDragging = false;
                s.movingQuadPointIndex = -1;
                s.hoveredQuadPointIndex = -1;
                s.quadDragPlacementValid = false;
                s.quadPointHistoryBefore.clear();
                host.SetWantsPointerCapture(false);
                return true;
            }
            if (!s.quadPoints.empty()) {
                const std::vector<SewQuadPoint> before = s.quadPoints;
                s.quadPoints.clear();
                s.hoveredQuadPointIndex = -1;
                s.hasPreviewFace = false;
                s.previewFaceIndices.clear();
                s.PushQuadPointHistoryAction(host, "Clear Quad Points", before);
                host.SetStatus("Quad points cleared.");
                return true;
            }
            return false;
        }
        if (key == CLAY_KEY_BACKSPACE || key == CLAY_KEY_DELETE) {
            if (!s.quadPoints.empty()) {
                const std::vector<SewQuadPoint> before = s.quadPoints;
                s.quadPoints.pop_back();
                s.hoveredQuadPointIndex = -1;
                s.hasPreviewFace = false;
                s.previewFaceIndices.clear();
                s.PushQuadPointHistoryAction(host, "Remove Quad Point", before);
                const std::string msg = "Removed quad point. " + std::to_string(s.quadPoints.size()) + " remaining.";
                host.SetStatus(msg.c_str());
                return true;
            }
            return false;
        }
        return false;
    };

    spec.onKeyUp = [](SewToolState& s, ClayKeyCode key, uint32_t, const ClayViewportCamera&,
                      const clay::ext::ToolHost&) -> bool {
        if (IsShiftKey(key)) {
            s.shiftHeld = false;
            s.hasPreviewFace = false;
            s.previewFaceIndices.clear();
        } else if (IsCtrlKey(key)) {
            s.ctrlHeld = false;
            s.ClearEdgeLoopPreview();
        }
        return false;
    };

    spec.onDrawOverlay = [](SewToolState& s, const ClayViewportCamera& cam,
                            const clay::ext::OverlayDrawer& drawer,
                            const clay::ext::ToolHost&) {
        if (s.hasEdgeLoopPreview && s.edgeLoopWorldPositions.size() >= 2u) {
            std::vector<std::pair<Vec3, Vec3>> segs;
            const auto& pts = s.edgeLoopWorldPositions;
            segs.reserve(pts.size());
            for (size_t i = 0; i + 1u < pts.size(); ++i)
                segs.emplace_back(pts[i], pts[i + 1u]);
            if (s.edgeLoopPreview.isLoop && pts.size() >= 3u)
                segs.emplace_back(pts.back(), pts.front());
            s.retainedLoopLines.Draw(
                drawer, cam, kSewEdgeLoopChannel, "sew.edgeLoopPreview",
                segs, Rgba8(247, 200, 95, 255), 4.0f);
        }

        if (!HasValidCamera(cam))
            return;

        const bool hasVertexDrag = s.isDraggingVertex;
        const bool hasMergeTarget = (s.mergeTargetVertexId != kInvalidId || s.mergeTargetVertex >= 0);
        const bool hasQuadPoints = !s.quadPoints.empty() || s.isQuadDragging;
        const bool hasFacePreview =
            s.shiftHeld && s.hasPreviewFace &&
            (s.previewFaceIndices.size() == 3u || s.previewFaceIndices.size() == 4u);
        if (!hasVertexDrag && !hasQuadPoints && !hasFacePreview)
            return;

        ScreenPreviewBatch2D overlayBatch;
        auto appendPreviewPoint = [&](Vec3 worldPos, PreviewPointState state) {
            Vec2 sp{};
            if (ProjectWorldToScreen(cam, worldPos, sp))
                overlayBatch.AppendPreviewPoint(sp, state);
        };
        auto appendLine = [&](Vec3 a, Vec3 b, Color4 color) {
            Vec2 sa{}, sb{};
            if (ProjectWorldToScreen(cam, a, sa) && ProjectWorldToScreen(cam, b, sb))
                overlayBatch.AppendLine(sa, sb, color);
        };

        if (hasVertexDrag) {
            appendPreviewPoint(s.draggedCurrentWorldPos, PreviewPointState::Active);
            if (hasMergeTarget) {
                appendPreviewPoint(s.mergeTargetWorldPos, PreviewPointState::WeldTarget);
                appendLine(s.draggedCurrentWorldPos, s.mergeTargetWorldPos, Rgba8(145, 240, 192, 210));
            }
        }

        for (size_t i = 0; i < s.quadPoints.size(); ++i) {
            if (s.isQuadDragging && s.movingQuadPointIndex == static_cast<int32_t>(i))
                continue;
            const SewQuadPoint& pt = s.quadPoints[i];
            const bool boundToVertex = pt.HasVertexId() || pt.vertexIndex >= 0;
            PreviewPointState state = boundToVertex ? PreviewPointState::Welded : PreviewPointState::Free;
            if (s.hoveredQuadPointIndex == static_cast<int32_t>(i))
                state = s.ctrlHeld ? PreviewPointState::Invalid : PreviewPointState::Hovered;
            appendPreviewPoint(pt.worldPos, state);
        }

        if (s.isQuadDragging) {
            const bool boundToVertex = s.quadDragPoint.HasVertexId() || s.quadDragPoint.vertexIndex >= 0;
            if (boundToVertex)
                appendPreviewPoint(s.quadDragPoint.worldPos, PreviewPointState::WeldTarget);
            appendPreviewPoint(s.quadDragPoint.worldPos, PreviewPointState::Active);
        }

        if (hasFacePreview) {
            const size_t cornerCount = s.previewFaceIndices.size();
            std::vector<ClayOverlayTriangleVertex> fillVerts;
            fillVerts.reserve((cornerCount - 2u) * 6u);
            const ClayColor4 fillCol = Rgba8(130, 220, 255, 82);
            const ClayVec3 zeroNormal{0.0f, 0.0f, 0.0f};
            for (size_t i = 1u; i + 1u < cornerCount; ++i) {
                const ClayVec3 a = s.previewFaceWorldPositions[0];
                const ClayVec3 b = s.previewFaceWorldPositions[i];
                const ClayVec3 c = s.previewFaceWorldPositions[i + 1u];
                fillVerts.push_back({a, zeroNormal, fillCol});
                fillVerts.push_back({b, zeroNormal, fillCol});
                fillVerts.push_back({c, zeroNormal, fillCol});
                fillVerts.push_back({c, zeroNormal, fillCol});
                fillVerts.push_back({b, zeroNormal, fillCol});
                fillVerts.push_back({a, zeroNormal, fillCol});
            }
            drawer.Triangles(kSewQuadPreviewChannel, fillVerts, false, 0.0f);

            const Color4 wireCol = Rgba8(22, 62, 128, 235);
            for (size_t i = 0; i < cornerCount; ++i) {
                drawer.Line(kSewQuadPreviewChannel,
                            s.previewFaceWorldPositions[i],
                            s.previewFaceWorldPositions[(i + 1u) % cornerCount],
                            wireCol, 2.0f);
                appendPreviewPoint(s.previewFaceWorldPositions[i], PreviewPointState::Active);
            }
        }

        overlayBatch.Submit(drawer, kSewOverlayChannel, 2.0f);
    };

    spec.collectOptions = [](const SewToolState& s, std::vector<clay::ext::ToolOptionValue>& options) {
        options.push_back(MakeEnumOption(
            "buildMode", "",
            s.buildMode == SewBuildMode::NewMesh ? "New Mesh" : "Edit Existing",
            {"New Mesh", "Edit Existing"}, true, false));

        if (s.buildMode == SewBuildMode::EditExisting) {
            options.push_back(MakePrimReferenceOption(
                "editingMesh", "Editing Mesh", s.existingMeshId, s.referenceMeshIds, !s.referenceMeshIds.empty()));
        } else {
            const std::string activeId = s.EditingMeshId();
            options.push_back(MakePrimReferenceOption(
                "editingMesh", "Editing Mesh", activeId, {}, false));
        }

        if (s.referenceMeshIds.empty()) {
            options.push_back(MakeLabelOption("referenceMeshes", "No reference meshes"));
        } else {
            for (size_t idx = 0; idx < s.referenceMeshIds.size(); ++idx) {
                options.push_back(MakePrimReferenceOption(
                    idx == 0u ? "referenceMeshes" : ("referenceMeshes:" + s.referenceMeshIds[idx]),
                    idx == 0u ? "Reference Meshes" : "Reference Mesh",
                    s.referenceMeshIds[idx], {}, false));
            }
        }

        const std::string refDisplayStr =
            s.referenceDisplay == CLAY_MESH_PRES_GHOST ? "Ghost" :
            s.referenceDisplay == CLAY_MESH_PRES_WIRE ? "Wire" : "Solid";
        options.push_back(MakeEnumOption(
            "referenceDisplay", "Reference Display", refDisplayStr,
            {"Solid", "Ghost", "Wire"}, true, false));

        if (s.buildMode == SewBuildMode::NewMesh) {
            options.push_back(MakeFloatOption(
                "offset", "Offset", s.offset, 0.0f, 0.1f, 0.0f, 0.001f, true, true, true));
        }

        options.push_back(MakeButtonOption(
            "clearQuadPoints", "Clear Quad Points", !s.quadPoints.empty(),
            "Clear " + std::to_string(s.quadPoints.size()) + " Points"));
    };

    spec.onOptionChanged = [](SewToolState& s, const std::string& id,
                              const ClayToolOptionDesc& val,
                              const clay::ext::ToolHost& host) {
        if (id == "buildMode" && val.string_value) {
            const SewBuildMode nextMode = (std::string_view(val.string_value) == "New Mesh")
                ? SewBuildMode::NewMesh : SewBuildMode::EditExisting;
            if (nextMode == s.buildMode)
                return;
            s.ClearPendingInteraction(host);
            s.buildMode = nextMode;
            s.RefreshEditingPresentation();
        } else if (id == "editingMesh" && s.buildMode == SewBuildMode::EditExisting && val.string_value) {
            const std::string_view requested(val.string_value);
            for (const std::string& refId : s.referenceMeshIds) {
                if (requested == refId && refId != s.existingMeshId && IsMeshPrim(GetM2Host(), refId)) {
                    s.ClearPendingInteraction(host);
                    s.existingMeshId = refId;
                    s.RefreshEditingPresentation();
                    break;
                }
            }
        } else if (id == "referenceDisplay" && val.string_value) {
            const std::string_view v(val.string_value);
            if (v == "Ghost")
                s.referenceDisplay = CLAY_MESH_PRES_GHOST;
            else if (v == "Wire")
                s.referenceDisplay = CLAY_MESH_PRES_WIRE;
            else
                s.referenceDisplay = CLAY_MESH_PRES_INHERIT;
            s.RefreshReferencePresentation();
        } else if (id == "offset") {
            s.offset = std::isfinite(val.float_value) ? val.float_value : 0.0f;
        } else if (id == "clearQuadPoints") {
            s.quadPoints.clear();
            s.hoveredQuadPointIndex = -1;
            s.hasPreviewFace = false;
            s.previewFaceIndices.clear();
            host.SetStatus("Quad points cleared.");
        }
    };

    spec.collectHotkeyHints = [](const SewToolState&, std::vector<clay::ext::HotkeyHintSpec>& hints) {
        hints.push_back({"sew.vertex", "", "", "Move or Sew Vertex", "Mouse", "Drag a vertex; release near another vertex to merge.", "LMB Drag", 0, true, ""});
        hints.push_back({"sew.quad", "", "", "Create Preview Face", "Tool", "Create a nearby quad, or a triangle when no suitable quad is available.", "Shift + LMB", 1, true, ""});
        hints.push_back({"sew.removePoint", "", "", "Remove Ghost Point", "Tool", "Hover a ghost point with Ctrl to highlight it red, then click to remove it.", "Ctrl + LMB", 2, true, ""});
        hints.push_back({"sew.loop", "", "", "Insert Edge Loop", "Tool", "Preview and insert an edge loop away from ghost points.", "Ctrl + LMB", 3, true, ""});
    };

    return registry.RegisterTool(host, std::move(spec), outError);
}

} // namespace clay::mesh_modeling::m2
