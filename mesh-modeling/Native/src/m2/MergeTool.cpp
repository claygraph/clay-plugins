#include "M2Common.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <string>
#include <utility>
#include <vector>

namespace clay::mesh_modeling::m2 {
namespace {

constexpr float kPreciseDragThresholdPx = 5.0f;
constexpr float kMinBrushSizePx = 5.0f;
constexpr float kMaxBrushSizePx = 600.0f;

struct MergeToolState {
    bool active = false;
    float brushSizePx = 50.0f;

    std::string activeMeshPath;
    M2MeshSnapshot mesh;

    bool pointerDown = false;
    bool preciseDragActive = false;
    Vec2 pressScreen{};
    Vec2 cursorScreen{};
    Vec2 cursorViewport{};
    Vec2 lastViewportOrigin{};
    bool hasCursor = false;

    uint32_t hoveredDenseVertex = kInvalidId;
    uint32_t grabbedVertexId = kInvalidId;
    uint32_t visualTargetVertexId = kInvalidId;
    std::vector<uint32_t> clusterDenseVertices;
    Vec3 clusterCentroidWorld{};
    bool wantsPointerCapture = false;

    void ResetInteraction() {
        pointerDown = false;
        preciseDragActive = false;
        hoveredDenseVertex = kInvalidId;
        grabbedVertexId = kInvalidId;
        visualTargetVertexId = kInvalidId;
        clusterDenseVertices.clear();
        wantsPointerCapture = false;
    }

    bool RefreshMesh() {
        const std::string path = ResolveActiveMeshPrimPath(GetM2Host());
        if (path.empty()) {
            activeMeshPath.clear();
            mesh = {};
            return false;
        }
        M2MeshSnapshot next;
        if (!LoadMeshSnapshot(GetM2Host(), path, next, true, false, false))
            return false;
        activeMeshPath = path;
        mesh = std::move(next);
        return mesh.Valid();
    }

    uint32_t PickNearestVertexScreen(const ClayViewportCamera& cam,
                                     Vec2 screenPos,
                                     float maxRadiusPx,
                                     uint32_t excludeStableId = kInvalidId) const {
        if (!mesh.Valid()) return kInvalidId;
        const float maxDistSq = maxRadiusPx * maxRadiusPx;

        Ray ray;
        float hitDepth = std::numeric_limits<float>::infinity();
        uint32_t hitFace = kInvalidId;
        if (ScreenToRay(cam, screenPos.x, screenPos.y, ray)) {
            const auto hit = mesh.Raycast(ray, false, true);
            if (hit.hit) {
                hitDepth = hit.distance;
                hitFace = hit.denseFace;
            }
        }

        uint32_t bestDense = kInvalidId;
        float bestScore = std::numeric_limits<float>::max();

        auto considerVertex = [&](uint32_t dv) {
            if (dv >= mesh.VertexCount() || !mesh.IsVertexVisibleDense(dv)) return;
            if (excludeStableId != kInvalidId && mesh.StableVertexId(dv) == excludeStableId) return;
            Vec2 sp;
            float ndcZ = 0.0f;
            if (!ProjectWorldToScreen(cam, mesh.worldPositions[dv], sp, &ndcZ)) return;
            const float dSq = DistanceSq(sp, screenPos);
            if (dSq > maxDistSq) return;

            float score = dSq;
            if (std::isfinite(hitDepth)) {
                const float vDepth = (mesh.worldPositions[dv] - ray.origin).Dot(ray.direction);
                if (vDepth > hitDepth + 0.05f) {
                    score += maxDistSq * 2.0f;
                }
            }
            if (score < bestScore) {
                bestScore = score;
                bestDense = dv;
            }
        };

        if (hitFace != kInvalidId && hitFace < mesh.FaceCount()) {
            for (uint32_t dv : mesh.faces[hitFace]) considerVertex(dv);
            if (bestDense != kInvalidId && bestScore <= maxDistSq * 0.65f) {
                return bestDense;
            }
        }

        for (uint32_t dv = 0; dv < mesh.VertexCount(); ++dv) {
            considerVertex(dv);
        }
        return bestDense;
    }

    void ComputeGeodesicCluster(const ClayViewportCamera& cam,
                                const clay::ext::ToolHost& host,
                                uint32_t seedDense) {
        clusterDenseVertices.clear();
        if (!mesh.Valid() || seedDense >= mesh.VertexCount()) return;

        const Vec3 seedPos = mesh.worldPositions[seedDense];
        const auto brush = host.Brush();
        float worldRadius = brush.GetBrushWorldRadius(seedPos);
        if (!std::isfinite(worldRadius) || worldRadius <= 1e-6f) {
            const float bPx = brush.GetBrushSize() > 0.0f ? brush.GetBrushSize() : brushSizePx;
            worldRadius = bPx * WorldUnitsPerPixel(cam, seedPos);
        }
        worldRadius = std::max(worldRadius, 1e-5f);

        std::vector<float> dist(mesh.VertexCount(), std::numeric_limits<float>::infinity());
        using Entry = std::pair<float, uint32_t>;
        std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> pq;
        dist[seedDense] = 0.0f;
        pq.push({0.0f, seedDense});

        while (!pq.empty()) {
            const auto [d, u] = pq.top();
            pq.pop();
            if (d > dist[u] || d > worldRadius) continue;
            clusterDenseVertices.push_back(u);

            for (uint32_t nb : mesh.vertexNeighbors[u]) {
                if (!mesh.IsVertexVisibleDense(nb)) continue;
                const float step = Distance(mesh.worldPositions[u], mesh.worldPositions[nb]);
                const float nd = d + step;
                if (nd <= worldRadius && nd < dist[nb]) {
                    dist[nb] = nd;
                    pq.push({nd, nb});
                }
            }
        }

        Vec3 sum{};
        for (uint32_t dv : clusterDenseVertices) sum += mesh.worldPositions[dv];
        if (!clusterDenseVertices.empty())
            clusterCentroidWorld = sum * (1.0f / static_cast<float>(clusterDenseVertices.size()));
    }

    bool ExecuteMerge(const clay::ext::ToolHost& host,
                      const std::vector<uint32_t>& stableVertexIds,
                      uint32_t targetStableId,
                      bool preserveTargetPosition) {
        if (activeMeshPath.empty() || stableVertexIds.size() < 2u || targetStableId == kInvalidId)
            return false;
        Json ids = Json::Array();
        for (uint32_t vid : stableVertexIds) ids.Push(static_cast<uint64_t>(vid));

        const Json args = Json::Object({
            {"meshId", activeMeshPath},
            {"vertexIds", std::move(ids)},
            {"targetVertexId", static_cast<uint64_t>(targetStableId)},
            {"preserveTargetPosition", preserveTargetPosition},
            {"updateSelection", false},
        });
        std::string err;
        const bool ok = host.ExecuteCommandJson("mesh.mergeVertices", args.Dump().c_str(), nullptr, &err);
        if (!ok && !err.empty()) {
            host.SetStatus(err.c_str(), CLAY_SEVERITY_WARNING);
        }
        return ok;
    }
};

} // namespace

bool RegisterMergeTool(const clay::ext::HostContext& host,
                       clay::ext::ToolsRegistry& registry,
                       std::string& outError) {
    clay::ext::ViewportToolSpec<MergeToolState> spec;
    spec.toolId = "merge";
    spec.displayName = "Merge";
    spec.category = "MeshEditing";
    spec.domainId = "scene3d";
    spec.order = 140;
    spec.flags = CLAY_TOOL_FLAG_BRUSH | CLAY_TOOL_FLAG_SOURCE_MESH_EDITING;
    spec.contextualHelpBody =
        "Click to merge vertices inside the brush radius to their average position. "
        "Click and drag from one vertex onto another vertex to weld directly to the target vertex. "
        "Hold B and drag to resize the brush.";

    spec.onActivate = [](MergeToolState& s, const clay::ext::ToolHost& host) {
        s.active = true;
        s.ResetInteraction();
        GetModelingHost().hotState.lastToolId = "merge";
        const auto brush = host.Brush();
        const float hostBrush = brush.GetBrushSize();
        if (hostBrush >= kMinBrushSizePx) {
            s.brushSizePx = std::clamp(hostBrush, kMinBrushSizePx, kMaxBrushSizePx);
        } else {
            const float defBrush = brush.GetDefaultBrushSize();
            if (defBrush >= kMinBrushSizePx)
                s.brushSizePx = std::clamp(defBrush, kMinBrushSizePx, kMaxBrushSizePx);
            brush.SetBrushSize(s.brushSizePx);
        }
        s.RefreshMesh();
    };

    spec.onDeactivate = [](MergeToolState& s, const clay::ext::ToolHost& host) {
        s.active = false;
        host.SetWantsPointerCapture(false);
        s.ResetInteraction();
    };

    spec.onSceneWillChange = [](MergeToolState& s) {
        s.activeMeshPath.clear();
        s.mesh = {};
        s.ResetInteraction();
    };

    spec.onHistoryChanged = [](MergeToolState& s, const clay::ext::ToolHost&) {
        if (!s.active) return;
        s.ResetInteraction();
        s.RefreshMesh();
    };

    spec.onPointerDown = [](MergeToolState& s, const ClayToolPointerEvent& ev,
                            const clay::ext::ToolHost& host) -> bool {
        const auto brush = host.Brush();
        if (brush.HandleBrushResize(ev)) {
            s.brushSizePx = brush.GetBrushSize();
            return true;
        }
        if (ev.button != CLAY_MOUSE_LEFT) return false;
        if (!s.RefreshMesh()) return false;

        s.hasCursor = true;
        s.cursorScreen = Vec2(ev.screen_pos);
        s.cursorViewport = Vec2(ev.viewport_pos);
        s.lastViewportOrigin = {ev.camera.viewport_x, ev.camera.viewport_y};
        s.pressScreen = s.cursorScreen;
        brush.UpdateBrushHit(s.cursorScreen.x, s.cursorScreen.y);

        const float currentRadius = std::clamp(
            brush.GetBrushSize() > 0.0f ? brush.GetBrushSize() : s.brushSizePx,
            kMinBrushSizePx, kMaxBrushSizePx);
        s.brushSizePx = currentRadius;

        const uint32_t pickedDense = s.PickNearestVertexScreen(ev.camera, s.cursorScreen, currentRadius);
        if (pickedDense == kInvalidId)
            return false;

        s.hoveredDenseVertex = pickedDense;
        s.grabbedVertexId = s.mesh.StableVertexId(pickedDense);
        s.visualTargetVertexId = kInvalidId;
        s.pointerDown = true;
        s.preciseDragActive = false;
        s.wantsPointerCapture = true;
        host.SetWantsPointerCapture(true);
        s.ComputeGeodesicCluster(ev.camera, host, pickedDense);
        return true;
    };

    spec.onPointerMove = [](MergeToolState& s, const ClayToolPointerEvent& ev,
                            const clay::ext::ToolHost& host) -> bool {
        const auto brush = host.Brush();
        if (brush.HandleBrushResize(ev)) {
            s.brushSizePx = brush.GetBrushSize();
            return true;
        }
        s.hasCursor = true;
        s.cursorScreen = Vec2(ev.screen_pos);
        s.cursorViewport = Vec2(ev.viewport_pos);
        s.lastViewportOrigin = {ev.camera.viewport_x, ev.camera.viewport_y};
        brush.UpdateBrushHit(s.cursorScreen.x, s.cursorScreen.y);

        const float currentRadius = std::clamp(
            brush.GetBrushSize() > 0.0f ? brush.GetBrushSize() : s.brushSizePx,
            kMinBrushSizePx, kMaxBrushSizePx);
        s.brushSizePx = currentRadius;

        if (!s.pointerDown) {
            if (!s.RefreshMesh()) return false;
            const uint32_t pickedDense = s.PickNearestVertexScreen(ev.camera, s.cursorScreen, currentRadius);
            s.hoveredDenseVertex = pickedDense;
            if (pickedDense != kInvalidId) {
                s.ComputeGeodesicCluster(ev.camera, host, pickedDense);
                return true;
            }
            s.clusterDenseVertices.clear();
            return false;
        }

        if (!s.preciseDragActive && Distance(s.pressScreen, s.cursorScreen) >= kPreciseDragThresholdPx) {
            s.preciseDragActive = true;
        }
        if (s.preciseDragActive) {
            const float targetRadius = std::max(currentRadius, 36.0f);
            const uint32_t targetDense = s.PickNearestVertexScreen(
                ev.camera, s.cursorScreen, targetRadius, s.grabbedVertexId);
            s.visualTargetVertexId = (targetDense != kInvalidId)
                ? s.mesh.StableVertexId(targetDense)
                : kInvalidId;
        }
        return true;
    };

    spec.onPointerUp = [](MergeToolState& s, const ClayToolPointerEvent& ev,
                          const clay::ext::ToolHost& host) -> bool {
        const auto brush = host.Brush();
        if (brush.HandleBrushResize(ev)) {
            s.brushSizePx = brush.GetBrushSize();
            return true;
        }
        if (ev.button != CLAY_MOUSE_LEFT || !s.pointerDown) return false;

        s.cursorScreen = Vec2(ev.screen_pos);
        s.cursorViewport = Vec2(ev.viewport_pos);
        s.pointerDown = false;
        s.wantsPointerCapture = false;
        host.SetWantsPointerCapture(false);

        bool merged = false;
        if (s.preciseDragActive) {
            const float targetRadius = std::max(s.brushSizePx, 36.0f);
            const uint32_t targetDense = s.PickNearestVertexScreen(
                ev.camera, s.cursorScreen, targetRadius, s.grabbedVertexId);
            const uint32_t targetStable = (targetDense != kInvalidId)
                ? s.mesh.StableVertexId(targetDense)
                : s.visualTargetVertexId;
            if (s.grabbedVertexId != kInvalidId &&
                targetStable != kInvalidId &&
                s.grabbedVertexId != targetStable) {
                merged = s.ExecuteMerge(host, {s.grabbedVertexId, targetStable}, targetStable, true);
            }
        } else {
            if (s.grabbedVertexId != kInvalidId && s.clusterDenseVertices.size() >= 2u) {
                std::vector<uint32_t> stableIds;
                stableIds.reserve(s.clusterDenseVertices.size());
                for (uint32_t dv : s.clusterDenseVertices)
                    stableIds.push_back(s.mesh.StableVertexId(dv));
                merged = s.ExecuteMerge(host, stableIds, s.grabbedVertexId, true);
            }
        }

        s.ResetInteraction();
        if (merged) s.RefreshMesh();
        return true;
    };

    spec.onKeyDown = [](MergeToolState& s, ClayKeyCode key, uint32_t, const ClayViewportCamera&,
                        const clay::ext::ToolHost& host) -> bool {
        if (key == CLAY_KEY_ESCAPE && (s.pointerDown || s.preciseDragActive)) {
            s.ResetInteraction();
            host.SetWantsPointerCapture(false);
            return true;
        }
        return false;
    };

    spec.onDrawOverlay = [](MergeToolState& s, const ClayViewportCamera& cam,
                            const clay::ext::OverlayDrawer& drawer,
                            const clay::ext::ToolHost& host) {
        if (!s.mesh.Valid()) return;
        const auto brush = host.Brush();
        const float radiusPx = brush.GetBrushSize() > 0.0f ? brush.GetBrushSize() : s.brushSizePx;

        if (brush.IsBrushResizing()) {
            const Vec2 anchor = brush.GetBrushResizeAnchor() - s.lastViewportOrigin;
            DrawScreenCircle(drawer, "mesh.merge", anchor, radiusPx, Rgba8(255, 210, 90, 230), 2.0f, 36);
            return;
        }

        if (s.preciseDragActive && s.grabbedVertexId != kInvalidId) {
            const auto srcDense = s.mesh.FindDenseVertex(s.grabbedVertexId);
            if (!srcDense) return;
            Vec2 srcScreen;
            if (!ProjectWorldToScreen(cam, s.mesh.worldPositions[*srcDense], srcScreen)) return;

            Vec2 endScreen = s.cursorViewport;
            bool hasTarget = false;
            if (s.visualTargetVertexId != kInvalidId) {
                if (const auto dstDense = s.mesh.FindDenseVertex(s.visualTargetVertexId)) {
                    if (ProjectWorldToScreen(cam, s.mesh.worldPositions[*dstDense], endScreen)) {
                        hasTarget = true;
                    }
                }
            }

            const Color4 lineCol = hasTarget ? Rgba8(100, 240, 150, 240) : Rgba8(255, 195, 70, 220);
            DrawScreenLine(drawer, "mesh.merge", srcScreen, endScreen, lineCol, 2.0f);
            DrawScreenDot(drawer, "mesh.merge", srcScreen, 7.0f, Rgba8(255, 210, 80, 255), true);

            if (hasTarget) {
                const float pulse = 7.0f + 2.5f * std::sin(static_cast<float>(MonotonicSeconds() * 8.0));
                DrawScreenDot(drawer, "mesh.merge", endScreen, 8.0f, Rgba8(100, 255, 150, 255), true);
                DrawScreenCircle(drawer, "mesh.merge", endScreen, pulse, Rgba8(100, 255, 150, 230), 2.0f, 20);
            }
            return;
        }

        if (s.hasCursor) {
            DrawScreenCircle(drawer, "mesh.merge", s.cursorViewport, radiusPx,
                             Rgba8(255, 200, 90, 180), 1.5f, 36);
        }
        if (s.hoveredDenseVertex != kInvalidId && s.hoveredDenseVertex < s.mesh.VertexCount() &&
            s.clusterDenseVertices.size() >= 2u) {
            Vec2 centerSp;
            const bool hasCenter = ProjectWorldToScreen(cam, s.mesh.worldPositions[s.hoveredDenseVertex], centerSp);
            for (uint32_t dv : s.clusterDenseVertices) {
                Vec2 sp;
                if (!ProjectWorldToScreen(cam, s.mesh.worldPositions[dv], sp)) continue;
                DrawScreenDot(drawer, "mesh.merge", sp, 5.5f, Rgba8(255, 180, 60, 235), true);
                if (hasCenter) {
                    DrawScreenLine(drawer, "mesh.merge", sp, centerSp, Rgba8(255, 180, 60, 140), 1.25f);
                }
            }
            if (hasCenter) {
                DrawScreenDot(drawer, "mesh.merge", centerSp, 7.5f, Rgba8(100, 240, 160, 255), true);
            }
        }
    };

    spec.collectOptions = [](const MergeToolState& s, std::vector<clay::ext::ToolOptionValue>& options) {
        options.push_back(MakeFloatOption(
            "radius", "Radius", s.brushSizePx, kMinBrushSizePx, kMaxBrushSizePx, 50.0f, 1.0f,
            true, true, false, "Merge brush radius in screen pixels (hold B and drag to resize)."));
    };

    spec.onOptionChanged = [](MergeToolState& s, const std::string& id,
                              const ClayToolOptionDesc& val,
                              const clay::ext::ToolHost& host) {
        if (id == "radius" || id == "brushSize") {
            s.brushSizePx = std::clamp(val.float_value, kMinBrushSizePx, kMaxBrushSizePx);
            host.Brush().SetBrushSize(s.brushSizePx);
        }
    };

    spec.queryDebugStateJson = [](const MergeToolState& s) -> std::string {
        const Json obj = Json::Object({
            {"tool", "merge"},
            {"brushSize", static_cast<double>(s.brushSizePx)},
            {"wantsPointerCapture", s.wantsPointerCapture},
            {"preciseDragActive", s.preciseDragActive},
            {"grabbedVertexId", s.grabbedVertexId != kInvalidId ? Json(static_cast<uint64_t>(s.grabbedVertexId)) : Json(nullptr)},
            {"visualTargetVertexId", s.visualTargetVertexId != kInvalidId ? Json(static_cast<uint64_t>(s.visualTargetVertexId)) : Json(nullptr)},
        });
        return obj.Dump();
    };

    spec.collectHotkeyHints = [](const MergeToolState&, std::vector<clay::ext::HotkeyHintSpec>& hints) {
        hints.push_back({"merge.click", "", "", "Merge Brush Area", "Merge", "Merge vertices within brush radius", "LMB", 10, true, ""});
        hints.push_back({"merge.drag", "", "", "Weld Vertex to Target", "Merge", "Drag vertex onto target vertex", "LMB Drag", 20, true, ""});
    };

    return registry.RegisterTool(host, std::move(spec), outError);
}

} // namespace clay::mesh_modeling::m2
