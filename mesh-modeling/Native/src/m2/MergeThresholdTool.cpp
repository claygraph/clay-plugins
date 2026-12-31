#include "M2Common.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace clay::mesh_modeling::m2 {
namespace {

struct MergeCluster {
    uint32_t targetStableId = kInvalidId;
    std::vector<uint32_t> memberStableIds;
    std::vector<uint32_t> memberDenseIndices;
    Vec3 centroidLocal{};
    Vec3 centroidWorld{};
};

struct MergeThresholdPlan {
    std::vector<MergeCluster> clusters;
    size_t scopedVertexCount = 0u;
    size_t mergedCandidateCount = 0u;
    size_t removedVertexCount = 0u;

    bool HasMerge() const noexcept { return !clusters.empty() && removedVertexCount > 0u; }
};

struct CellKey {
    int64_t x = 0;
    int64_t y = 0;
    int64_t z = 0;
    bool operator==(const CellKey& o) const noexcept { return x == o.x && y == o.y && z == o.z; }
};

struct CellKeyHash {
    size_t operator()(const CellKey& k) const noexcept {
        size_t h = static_cast<size_t>(k.x) * 73856093ULL;
        h ^= static_cast<size_t>(k.y) * 19349663ULL;
        h ^= static_cast<size_t>(k.z) * 83492791ULL;
        return h;
    }
};

MergeThresholdPlan ComputeMergeThresholdPlan(const M2MeshSnapshot& mesh,
                                             const std::vector<uint32_t>& scopeStableIds,
                                             float threshold) {
    MergeThresholdPlan plan{};
    if (!mesh.Valid() || !std::isfinite(threshold) || threshold < 0.0f || scopeStableIds.size() < 2u)
        return plan;

    std::vector<uint32_t> denseIndices;
    std::vector<uint32_t> stableIds;
    denseIndices.reserve(scopeStableIds.size());
    stableIds.reserve(scopeStableIds.size());
    for (uint32_t sid : scopeStableIds) {
        if (const auto dv = mesh.FindDenseVertex(sid)) {
            denseIndices.push_back(*dv);
            stableIds.push_back(sid);
        }
    }
    const size_t n = denseIndices.size();
    plan.scopedVertexCount = n;
    if (n < 2u) return plan;

    std::vector<uint32_t> parent(n);
    for (size_t i = 0; i < n; ++i) parent[i] = static_cast<uint32_t>(i);
    auto findRoot = [&](uint32_t x) -> uint32_t {
        while (parent[x] != x) {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        return x;
    };
    auto unite = [&](uint32_t a, uint32_t b) {
        a = findRoot(a);
        b = findRoot(b);
        if (a == b) return;
        if (stableIds[b] < stableIds[a]) std::swap(a, b);
        parent[b] = a;
    };

    const float threshSq = threshold * threshold;
    if (n <= 64u) {
        for (size_t i = 0; i < n; ++i) {
            const Vec3 pi = mesh.localPositions[denseIndices[i]];
            for (size_t j = i + 1u; j < n; ++j) {
                if (DistanceSq(pi, mesh.localPositions[denseIndices[j]]) <= threshSq) {
                    unite(static_cast<uint32_t>(i), static_cast<uint32_t>(j));
                }
            }
        }
    } else {
        const double cellSize = std::max<double>(static_cast<double>(threshold), 1e-6);
        const double invCell = 1.0 / cellSize;
        std::unordered_map<CellKey, std::vector<uint32_t>, CellKeyHash> grid;
        grid.reserve(n);

        auto cellOf = [invCell](Vec3 p) noexcept -> CellKey {
            return {
                static_cast<int64_t>(std::floor(static_cast<double>(p.x) * invCell)),
                static_cast<int64_t>(std::floor(static_cast<double>(p.y) * invCell)),
                static_cast<int64_t>(std::floor(static_cast<double>(p.z) * invCell)),
            };
        };

        for (size_t i = 0; i < n; ++i) {
            const Vec3 p = mesh.localPositions[denseIndices[i]];
            const CellKey ck = cellOf(p);
            for (int64_t dx = -1; dx <= 1; ++dx) {
                for (int64_t dy = -1; dy <= 1; ++dy) {
                    for (int64_t dz = -1; dz <= 1; ++dz) {
                        const auto it = grid.find({ck.x + dx, ck.y + dy, ck.z + dz});
                        if (it == grid.end()) continue;
                        for (uint32_t other : it->second) {
                            if (DistanceSq(p, mesh.localPositions[denseIndices[other]]) <= threshSq) {
                                unite(static_cast<uint32_t>(i), other);
                            }
                        }
                    }
                }
            }
            grid[ck].push_back(static_cast<uint32_t>(i));
        }
    }

    std::unordered_map<uint32_t, std::vector<uint32_t>> groups;
    for (size_t i = 0; i < n; ++i) {
        groups[findRoot(static_cast<uint32_t>(i))].push_back(static_cast<uint32_t>(i));
    }

    for (auto& [root, members] : groups) {
        if (members.size() < 2u) continue;
        std::sort(members.begin(), members.end(), [&](uint32_t a, uint32_t b) {
            return stableIds[a] < stableIds[b];
        });
        MergeCluster cluster;
        cluster.targetStableId = stableIds[members.front()];
        Vec3 sumLocal{};
        for (uint32_t idx : members) {
            cluster.memberStableIds.push_back(stableIds[idx]);
            cluster.memberDenseIndices.push_back(denseIndices[idx]);
            sumLocal += mesh.localPositions[denseIndices[idx]];
        }
        cluster.centroidLocal = sumLocal * (1.0f / static_cast<float>(members.size()));
        cluster.centroidWorld = mesh.worldTransform.TransformPoint(cluster.centroidLocal);
        plan.mergedCandidateCount += members.size();
        plan.removedVertexCount += (members.size() - 1u);
        plan.clusters.push_back(std::move(cluster));
    }

    std::sort(plan.clusters.begin(), plan.clusters.end(),
              [](const MergeCluster& a, const MergeCluster& b) {
                  return a.targetStableId < b.targetStableId;
              });
    return plan;
}

struct ScopeSnapshot {
    std::string meshPath;
    ClaySelectionMode mode = CLAY_SELECT_OBJECT;
    std::vector<uint32_t> rawComponentIds;
    std::vector<uint32_t> uniqueStableVertices;
    uint64_t topologyRevision = 0u;
    uint64_t positionRevision = 0u;
};

bool CaptureCurrentScope(const clay::ext::HostContext& host,
                         ScopeSnapshot& outScope,
                         M2MeshSnapshot& outMesh) {
    outScope = {};
    const std::string path = ResolveActiveMeshPrimPath(host);
    if (path.empty()) return false;

    clay::ext::Selection sel(host);
    if (!sel) return false;
    const ClaySelectionMode mode = sel.Mode();
    if (mode != CLAY_SELECT_VERTEX && mode != CLAY_SELECT_EDGE && mode != CLAY_SELECT_FACE)
        return false;

    if (!LoadMeshSnapshot(host, path, outMesh, false, false, false))
        return false;

    std::vector<uint32_t> rawIds = sel.SelectedComponents(mode, path.c_str());
    std::sort(rawIds.begin(), rawIds.end());
    rawIds.erase(std::unique(rawIds.begin(), rawIds.end()), rawIds.end());
    if (rawIds.empty()) return false;

    std::unordered_set<uint32_t> uniqueVerts;
    if (mode == CLAY_SELECT_VERTEX) {
        for (uint32_t vid : rawIds) {
            if (outMesh.FindDenseVertex(vid).has_value())
                uniqueVerts.insert(vid);
        }
    } else if (mode == CLAY_SELECT_EDGE) {
        const auto pairs = ResolveSelectedEdgeVertexPairs(host, path, rawIds);
        for (const auto& [a, b] : pairs) {
            if (outMesh.FindDenseVertex(a).has_value()) uniqueVerts.insert(a);
            if (outMesh.FindDenseVertex(b).has_value()) uniqueVerts.insert(b);
        }
    } else if (mode == CLAY_SELECT_FACE) {
        for (uint32_t fid : rawIds) {
            if (const auto df = outMesh.FindDenseFace(fid)) {
                for (uint32_t dv : outMesh.faces[*df]) {
                    uniqueVerts.insert(outMesh.StableVertexId(dv));
                }
            }
        }
    }

    if (uniqueVerts.size() < 2u)
        return false;

    outScope.meshPath = path;
    outScope.mode = mode;
    outScope.rawComponentIds = std::move(rawIds);
    outScope.uniqueStableVertices.assign(uniqueVerts.begin(), uniqueVerts.end());
    std::sort(outScope.uniqueStableVertices.begin(), outScope.uniqueStableVertices.end());
    outScope.topologyRevision = outMesh.topologyRevision;
    outScope.positionRevision = outMesh.positionRevision;
    return true;
}

struct MergeThresholdToolState {
    bool active = false;
    float distance = 0.001f;

    bool hasScope = false;
    ScopeSnapshot scope;
    M2MeshSnapshot mesh;
    MergeThresholdPlan plan;

    void Clear() {
        hasScope = false;
        scope = {};
        mesh = {};
        plan = {};
    }

    bool Refresh() {
        ScopeSnapshot nextScope;
        M2MeshSnapshot nextMesh;
        if (!CaptureCurrentScope(GetM2Host(), nextScope, nextMesh)) {
            Clear();
            return false;
        }
        hasScope = true;
        scope = std::move(nextScope);
        mesh = std::move(nextMesh);
        plan = ComputeMergeThresholdPlan(mesh, scope.uniqueStableVertices, distance);
        return true;
    }

    bool IsScopeCurrent() const {
        if (!active || !hasScope)
            return false;
        const auto& host = GetM2Host();
        const std::string curPath = ResolveActiveMeshPrimPath(host);
        if (curPath != scope.meshPath)
            return false;

        clay::ext::Selection sel(host);
        if (!sel || sel.Mode() != scope.mode)
            return false;
        std::vector<uint32_t> curRaw = sel.SelectedComponents(scope.mode, curPath.c_str());
        std::sort(curRaw.begin(), curRaw.end());
        curRaw.erase(std::unique(curRaw.begin(), curRaw.end()), curRaw.end());
        if (curRaw != scope.rawComponentIds)
            return false;

        clay::ext::MeshEdit meshEdit(host);
        if (!meshEdit) return false;
        auto liveRes = meshEdit.ReadMeshTopology(curPath.c_str(), false);
        if (!liveRes)
            return false;
        if (liveRes->topologyRevision != scope.topologyRevision ||
            liveRes->positionRevision != scope.positionRevision) {
            return false;
        }
        return true;
    }

    bool IsCurrentAndApplicable() const {
        return plan.HasMerge() && IsScopeCurrent();
    }
};

} // namespace

bool RegisterMergeThresholdTool(const clay::ext::HostContext& host,
                                clay::ext::ToolsRegistry& registry,
                                std::string& outError) {
    clay::ext::ViewportToolSpec<MergeThresholdToolState> spec;
    spec.toolId = "mergeThreshold";
    spec.displayName = "Merge Threshold";
    spec.category = "MeshEditing";
    spec.domainId = "scene3d";
    spec.order = 145;
    spec.flags =
        CLAY_TOOL_FLAG_REQUIRES_OBJECT |
        CLAY_TOOL_FLAG_REQUIRES_COMPONENT_SELECTION |
        CLAY_TOOL_FLAG_STANDARD_APPLY_CANCEL_FOOTER |
        CLAY_TOOL_FLAG_SOURCE_MESH_EDITING;
    spec.contextualHelpBody =
        "Adjust the merge distance threshold to preview vertex weld clusters across the current component selection. "
        "Press Enter or click Apply to weld, or Escape to cancel.";

    spec.isAvailable = [](const ClayUiSelectionSnapshotView& snap) -> bool {
        if (!snap.active_prim_path || !*snap.active_prim_path)
            return false;
        const auto mode = static_cast<ClaySelectionMode>(snap.selection_mode);
        if (mode == CLAY_SELECT_VERTEX)
            return snap.vertex_count >= 2u;
        if (mode == CLAY_SELECT_EDGE)
            return snap.edge_count >= 1u;
        if (mode == CLAY_SELECT_FACE)
            return snap.face_count >= 1u;
        return false;
    };

    spec.onActivate = [](MergeThresholdToolState& s, const clay::ext::ToolHost& host) {
        s.active = true;
        GetModelingHost().hotState.lastToolId = "mergeThreshold";
        if (!s.Refresh()) {
            host.SetStatus("Select at least two vertices to use Merge Threshold.", CLAY_SEVERITY_WARNING);
            host.ActivateTool("select");
        }
    };

    spec.onDeactivate = [](MergeThresholdToolState& s, const clay::ext::ToolHost&) {
        s.active = false;
        s.Clear();
    };

    spec.onSceneWillChange = [](MergeThresholdToolState& s) {
        s.Clear();
    };

    spec.onHistoryChanged = [](MergeThresholdToolState& s, const clay::ext::ToolHost&) {
        if (!s.active) return;
        s.Refresh();
    };

    spec.onUpdate = [](MergeThresholdToolState& s, const clay::ext::ToolHost&) {
        if (!s.active) return;
        if (!s.IsScopeCurrent()) {
            s.Refresh();
        }
    };

    spec.canApplyToolSession = [](const MergeThresholdToolState& s) -> bool {
        return s.IsCurrentAndApplicable();
    };

    spec.applyToolSession = [](MergeThresholdToolState& s, const clay::ext::ToolHost& host) {
        if (s.IsCurrentAndApplicable()) {
            Json verts = Json::Array();
            for (uint32_t vid : s.scope.uniqueStableVertices)
                verts.Push(static_cast<uint64_t>(vid));
            const Json args = Json::Object({
                {"scope", "vertices"},
                {"meshId", s.scope.meshPath},
                {"vertexIds", std::move(verts)},
                {"threshold", static_cast<double>(std::max(0.0f, s.distance))},
                {"updateSelection", true},
            });
            std::string err;
            if (!host.ExecuteCommandJson("mesh.mergeVerticesByThreshold", args.Dump().c_str(), nullptr, &err) &&
                !err.empty()) {
                host.SetStatus(err.c_str(), CLAY_SEVERITY_WARNING);
            }
        }
        s.Clear();
        host.ActivateTool("select");
    };

    spec.cancelToolSession = [](MergeThresholdToolState& s, const clay::ext::ToolHost& host) {
        s.Clear();
        host.ActivateTool("select");
    };

    spec.onKeyDown = [](MergeThresholdToolState&, ClayKeyCode key, uint32_t, const ClayViewportCamera&,
                        const clay::ext::ToolHost& host) -> bool {
        if (IsEnterKey(key)) return host.InvokeStandardToolAction("apply");
        if (key == CLAY_KEY_ESCAPE) return host.InvokeStandardToolAction("cancel");
        return false;
    };

    spec.onDrawOverlay = [](MergeThresholdToolState& s, const ClayViewportCamera&,
                            const clay::ext::OverlayDrawer& drawer,
                            const clay::ext::ToolHost&) {
        if (!s.hasScope || !s.plan.HasMerge() || !s.mesh.Valid())
            return;

        const Color4 lineCol = Rgba8(255, 190, 60, 220);
        const Color4 memberCol = Rgba8(255, 140, 50, 235);
        const Color4 centerCol = Rgba8(90, 240, 160, 255);

        for (const MergeCluster& c : s.plan.clusters) {
            drawer.Point("mesh.mergeThreshold", c.centroidWorld, centerCol, 7.0f, CLAY_OVERLAY_POINT_CIRCLE);
            for (uint32_t dv : c.memberDenseIndices) {
                if (dv >= s.mesh.VertexCount()) continue;
                const Vec3 wp = s.mesh.worldPositions[dv];
                drawer.Point("mesh.mergeThreshold", wp, memberCol, 5.0f, CLAY_OVERLAY_POINT_SQUARE);
                drawer.Line("mesh.mergeThreshold", wp, c.centroidWorld, lineCol, 1.5f);
            }
        }
    };

    spec.collectOptions = [](const MergeThresholdToolState& s, std::vector<clay::ext::ToolOptionValue>& options) {
        options.push_back(MakeLabelOption(
            "scope", "Vertices", std::to_string(s.scope.uniqueStableVertices.size()),
            "Number of unique vertices in the active component selection."));
        options.push_back(MakeFloatOption(
            "distance", "Distance", s.distance, 0.0f, 10.0f, 0.001f, 0.001f,
            true, false, true, "Maximum merge distance in stage linear units."));

        std::ostringstream summary;
        if (!s.hasScope) {
            summary << "Select at least two vertices.";
        } else if (!s.plan.HasMerge()) {
            summary << "No vertices within threshold.";
        } else {
            summary << s.plan.clusters.size() << " cluster" << (s.plan.clusters.size() == 1u ? "" : "s")
                    << " (" << s.plan.removedVertexCount << " vertices removed)";
        }
        options.push_back(MakeLabelOption("summary", summary.str()));
    };

    spec.onOptionChanged = [](MergeThresholdToolState& s, const std::string& id,
                              const ClayToolOptionDesc& val,
                              const clay::ext::ToolHost&) {
        if (id == "distance" || id == "threshold") {
            s.distance = std::isfinite(val.float_value) ? std::max(0.0f, val.float_value) : 0.0f;
            if (s.hasScope) {
                s.plan = ComputeMergeThresholdPlan(s.mesh, s.scope.uniqueStableVertices, s.distance);
            } else {
                s.Refresh();
            }
        }
    };

    spec.collectHotkeyHints = [](const MergeThresholdToolState&, std::vector<clay::ext::HotkeyHintSpec>& hints) {
        hints.push_back({"mergeThreshold.apply", "", "", "Apply Merge", "Merge Threshold", "Weld previewed clusters", "Enter", 10, true, ""});
        hints.push_back({"mergeThreshold.cancel", "", "", "Cancel", "Merge Threshold", "Cancel without modifying mesh", "Escape", 20, true, ""});
    };

    return registry.RegisterTool(host, std::move(spec), outError);
}

} // namespace clay::mesh_modeling::m2
