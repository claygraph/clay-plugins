#include "m1/M1InternalTools.h"
#include "m1/M1OverlayPreview.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace clay::mesh_modeling::m1 {

namespace {

constexpr float kAxisLockThresholdPx = 3.0f;
constexpr float kFullWidthDragPixels = 220.0f;
constexpr float kProfileDragSensitivity = 0.005f;

enum class BevelDragMode {
    None = 0,
    PendingAxis = 1,
    WidthVertical = 2,
    ProfileHorizontal = 3
};

float ComputeAdaptiveWidthDragSensitivity(float selectionExtent, float defaultWidth) noexcept {
    const float adaptiveSpan = (std::max)(selectionExtent * 0.25f, defaultWidth * 3.0f);
    return (std::max)(0.0001f, adaptiveSpan / kFullWidthDragPixels);
}

uint64_t PackEdgeKey(uint32_t a, uint32_t b) noexcept {
    if (a > b) std::swap(a, b);
    return (static_cast<uint64_t>(a) << 32u) | static_cast<uint64_t>(b);
}

struct SavedUvSetSlot {
    int32_t slot = 0;
    clay::ext::MeshUvSetData data;
};

struct BevelSelectionMetrics {
    float selectionExtent = 0.0f;
    float selectionRadius = 0.0f;
    float medianEdgeLength = 0.0f;
    float meshScale = 0.0f;
    float preferredWidth = 0.05f;
};

struct BevelToolState {
    clay::ext::HostContext host{nullptr, nullptr};
    SelectionGestureHelper selHelper;

    float width = 0.05f;
    float defaultWidth = 0.05f;
    int32_t segments = 1;
    float profile = 0.5f;
    bool remeshPerimeter = false;
    bool initialWidthPending = true;

    bool livePreviewActive = false;
    bool previewAppliedOnMesh = false;
    bool livePreviewCurrent = false;
    bool livePreviewDirty = false;
    bool livePreviewWidthClamped = false;
    bool autoStartLivePreview = false;
    bool selectionAdjustActive = false;
    bool ignoringHistoryChange = false;
    bool ctrlKeyDown = false;
    bool pointerCtrlDown = false;
    mutable bool commitOnDeactivate = false;
    bool cancelRequested = false;

    std::string livePreviewMeshPath;
    std::vector<uint32_t> livePreviewSourceEdges;
    std::vector<std::pair<uint32_t, uint32_t>> sourceEdgeDensePairs;
    clay::ext::MeshIndexedSnapshot sourceSnap;
    std::vector<SavedUvSetSlot> sourceUvSets;
    ClayMeshAllocationCheckpoint sourceCheckpoint{};
    bool hasSourceCheckpoint = false;
    bool hasSourceSnapshot = false;

    std::vector<uint32_t> lastObservedSelectionEdges;
    float selectionExtent = 0.0f;
    float selectionRadius = 0.0f;

    BevelDragMode dragMode = BevelDragMode::None;
    Vec2 dragStart{};
    Vec2 dragCursor{};
    uint64_t dragViewportId = 0u;
    float widthDragStartValue = 0.05f;
    float widthDragSensitivity = 0.001f;
    float profileDragStartValue = 0.5f;
    bool profileDragClamped = false;
    float segmentScrollRemainder = 0.0f;

    std::string statusMsg;
    std::string warningMsg;

    void SetWarning(std::string msg) {
        statusMsg.clear();
        warningMsg = std::move(msg);
    }

    std::vector<uint32_t> CurrentSelectedEdges() const {
        clay::ext::Selection sel(host);
        if (!sel) return {};
        const std::string meshPath = sel.ActiveObject();
        if (meshPath.empty()) return {};
        return sel.SelectedComponents(CLAY_SELECT_EDGE, meshPath.c_str());
    }

    bool HasCurrentEdgeSelection() const {
        return !CurrentSelectedEdges().empty();
    }

    bool CaptureSourceSnapshotAndMetrics(const std::string& meshPath,
                                         const std::vector<uint32_t>& edgeIds,
                                         BevelSelectionMetrics& outMetrics) {
        outMetrics = {};
        sourceSnap = {};
        sourceUvSets.clear();
        sourceEdgeDensePairs.clear();
        sourceCheckpoint = {};
        hasSourceCheckpoint = false;
        hasSourceSnapshot = false;

        clay::ext::MeshEdit meshEdit(host);
        if (!meshEdit || edgeIds.empty()) return false;
        auto snapRes = meshEdit.ReadMeshTopology(meshPath.c_str(), false);
        if (!snapRes || snapRes->Empty())
            return false;
        sourceSnap = std::move(*snapRes);
        const IndexedTopology topo = BuildIndexedTopology(sourceSnap);

        auto sessionRes = meshEdit.BeginEdit(
            meshPath.c_str(), "InspectBevelSource",
            CLAY_MESH_EDIT_INTENT_GENERIC, CLAY_MESH_RENDER_NONE);
        if (!sessionRes)
            return false;
        auto& session = sessionRes.Value();

        if (auto cpRes = session.CaptureAllocationCheckpoint(); cpRes) {
            sourceCheckpoint = *cpRes;
            hasSourceCheckpoint = true;
        }

        if (auto uvInfos = session.ListUvSets(); uvInfos) {
            for (const auto& info : *uvInfos) {
                if (auto uvData = session.ReadUvSet(info.slot);
                    uvData && !uvData->uvValues.empty() && !uvData->faceVertexCounts.empty()) {
                    sourceUvSets.push_back(SavedUvSetSlot{info.slot, std::move(*uvData)});
                }
            }
        }

        BBox3 meshBounds;
        for (const Vec3& p : topo.positions) {
            if (IsFiniteVec3(p))
                meshBounds.Expand(p);
        }
        const float meshDiag = meshBounds.IsValid() ? meshBounds.Diagonal() : 1.0f;

        BBox3 selBounds;
        float maxEdgeLen = 0.0f;
        std::vector<double> edgeLengths;
        edgeLengths.reserve(edgeIds.size());
        sourceEdgeDensePairs.reserve(edgeIds.size());

        for (uint32_t eid : edgeIds) {
            auto ev = session.GetEdgeVertices(eid);
            if (!ev) continue;
            const int32_t da = topo.FindDenseVertex(ev->a);
            const int32_t db = topo.FindDenseVertex(ev->b);
            if (da < 0 || db < 0) continue;
            const Vec3 pa = topo.positions[static_cast<size_t>(da)];
            const Vec3 pb = topo.positions[static_cast<size_t>(db)];
            if (!IsFiniteVec3(pa) || !IsFiniteVec3(pb)) continue;

            sourceEdgeDensePairs.emplace_back(static_cast<uint32_t>(da), static_cast<uint32_t>(db));
            selBounds.Expand(pa);
            selBounds.Expand(pb);
            const float len = (pb - pa).Length();
            maxEdgeLen = (std::max)(maxEdgeLen, len);
            edgeLengths.push_back(static_cast<double>(len));
        }
        session.Cancel();

        if (!selBounds.IsValid() || edgeLengths.empty())
            return false;

        std::sort(edgeLengths.begin(), edgeLengths.end());
        const double medianLen = edgeLengths[edgeLengths.size() / 2u];
        const double extent = static_cast<double>((std::max)(selBounds.Diagonal(), maxEdgeLen));
        const double selRadius = (std::max)(0.5 * static_cast<double>(selBounds.Diagonal()), medianLen);

        const double upper = (selRadius > 0.0) ? (selRadius * 0.5) : (medianLen * 0.5);
        double preferred = (std::min)(
            upper * 0.45,
            (std::max)(medianLen * 0.25, selRadius * 0.08));
        preferred = (std::max)(preferred, static_cast<double>(meshDiag) * 1.0e-4);
        preferred = (std::max)(preferred, 0.0001);

        outMetrics.selectionExtent = static_cast<float>(extent);
        outMetrics.selectionRadius = static_cast<float>(selRadius);
        outMetrics.medianEdgeLength = static_cast<float>(medianLen);
        outMetrics.meshScale = meshDiag;
        outMetrics.preferredWidth = static_cast<float>(preferred);
        hasSourceSnapshot = true;
        return true;
    }

    bool RestoreSourceMesh(ClayMeshRenderUpdateMode renderMode,
                           std::vector<uint32_t>* outResolvedEdges = nullptr) {
        if (!hasSourceSnapshot || livePreviewMeshPath.empty() || sourceSnap.Empty())
            return false;
        clay::ext::MeshEdit meshEdit(host);
        if (!meshEdit) return false;

        auto sessionRes = meshEdit.BeginEdit(
            livePreviewMeshPath.c_str(), "RestoreBevelSource",
            CLAY_MESH_EDIT_INTENT_INTERACTIVE_DEFORM, renderMode);
        if (!sessionRes) return false;
        auto& session = sessionRes.Value();

        const bool rewound =
            hasSourceCheckpoint && session.RewindSpeculativeAllocations(sourceCheckpoint).Ok();
        if (!rewound) {
            clay::ext::MeshTopologyData topoData;
            topoData.positions = sourceSnap.positions;
            topoData.faceVertexCounts = sourceSnap.faceVertexCounts;
            topoData.faceVertexIndices = sourceSnap.faceVertexIndices;
            topoData.deleteUnreusedSourceVertices = true;
            if (sourceSnap.cornerNormals.size() == sourceSnap.faceVertexIndices.size() &&
                !sourceSnap.cornerNormals.empty()) {
                topoData.cornerNormals = sourceSnap.cornerNormals;
            }

            if (!session.ReplaceTopology(topoData)) {
                session.Cancel();
                return false;
            }

            for (const auto& uv : sourceUvSets)
                (void)session.ReplaceUvSet(uv.slot, uv.data);
        }

        if (outResolvedEdges) {
            outResolvedEdges->clear();
            if (rewound) {
                *outResolvedEdges = livePreviewSourceEdges;
            } else {
                bool exactMatch = (livePreviewSourceEdges.size() == sourceEdgeDensePairs.size());
                if (exactMatch) {
                    for (size_t i = 0; i < livePreviewSourceEdges.size(); ++i) {
                        auto ev = session.GetEdgeVertices(livePreviewSourceEdges[i]);
                        if (!ev ||
                            PackEdgeKey(ev->a, ev->b) !=
                                PackEdgeKey(sourceEdgeDensePairs[i].first, sourceEdgeDensePairs[i].second)) {
                            exactMatch = false;
                            break;
                        }
                    }
                }
                if (exactMatch) {
                    *outResolvedEdges = livePreviewSourceEdges;
                } else {
                    const auto aliveEdges = session.GetAliveElements(CLAY_MESH_ELEM_EDGE);
                    std::unordered_map<uint64_t, uint32_t> edgeByPair;
                    edgeByPair.reserve(aliveEdges.size() * 2u);
                    for (uint32_t eid : aliveEdges) {
                        if (auto ev = session.GetEdgeVertices(eid); ev)
                            edgeByPair[PackEdgeKey(ev->a, ev->b)] = eid;
                    }
                    outResolvedEdges->reserve(sourceEdgeDensePairs.size());
                    for (const auto& pair : sourceEdgeDensePairs) {
                        const auto it = edgeByPair.find(PackEdgeKey(pair.first, pair.second));
                        if (it != edgeByPair.end())
                            outResolvedEdges->push_back(it->second);
                    }
                }
                if (outResolvedEdges->empty())
                    *outResolvedEdges = livePreviewSourceEdges;
            }
        }

        if (!session.Commit()) {
            session.Cancel();
            return false;
        }
        previewAppliedOnMesh = false;
        return true;
    }

    bool RebuildLivePreview(const clay::ext::ToolHost&, bool isInitialBuild = false) {
        if (!livePreviewActive || livePreviewMeshPath.empty() || livePreviewSourceEdges.empty() || !hasSourceSnapshot)
            return false;
        livePreviewDirty = false;

        if (!std::isfinite(width) || width <= 0.0f) {
            if (previewAppliedOnMesh)
                (void)RestoreSourceMesh(CLAY_MESH_RENDER_FULL_REBUILD);
            SetWarning("Bevel width must be finite and positive.");
            livePreviewCurrent = false;
            return false;
        }

        std::vector<uint32_t> bevelEdges = livePreviewSourceEdges;
        if (previewAppliedOnMesh) {
            if (!RestoreSourceMesh(CLAY_MESH_RENDER_NONE, &bevelEdges)) {
                SetWarning("Bevel preview restore failed.");
                livePreviewCurrent = false;
                return false;
            }
        }
        if (bevelEdges.empty()) {
            SetWarning("Bevel source edges are no longer valid.");
            livePreviewCurrent = false;
            return false;
        }

        clay::ext::MeshEdit meshEdit(host);
        clay::ext::MeshKernels kernels(host);
        if (!meshEdit || !kernels) {
            SetWarning("Mesh edit bevel kernel unavailable.");
            livePreviewCurrent = false;
            return false;
        }

        auto sessionRes = meshEdit.BeginEdit(
            livePreviewMeshPath.c_str(), "BevelLivePreview",
            CLAY_MESH_EDIT_INTENT_INTERACTIVE_DEFORM,
            CLAY_MESH_RENDER_QUEUED_FULL_REBUILD);
        if (!sessionRes) {
            SetWarning("Could not start bevel preview session.");
            livePreviewCurrent = false;
            return false;
        }
        auto& session = sessionRes.Value();

        ClayMeshBevelParams params{};
        params.struct_size = sizeof(ClayMeshBevelParams);
        params.edge_ids = bevelEdges.data();
        params.edge_count = static_cast<uint64_t>(bevelEdges.size());
        params.width = width;
        params.segments = std::clamp(segments, 1, 12);
        params.profile = std::clamp(profile, -1.0f, 1.0f);
        params.remesh_perimeter = remeshPerimeter ? CLAY_TRUE : CLAY_FALSE;

        auto bevelRes = kernels.Bevel(session, params);
        if (!bevelRes) {
            session.Cancel();
            livePreviewCurrent = false;
            SetWarning(bevelRes.Message().empty() ? "Bevel preview failed." : bevelRes.Message());
            return false;
        }

        const ClayMeshBevelResult& stats = *bevelRes;
        auto commitRes = session.Commit();
        if (!commitRes) {
            session.Cancel();
            livePreviewCurrent = false;
            SetWarning(commitRes.Message().empty() ? "Bevel preview commit failed." : commitRes.Message());
            return false;
        }

        previewAppliedOnMesh = true;
        livePreviewCurrent = true;
        warningMsg.clear();

        const double appliedWidth = stats.applied_width > 0.0 ? stats.applied_width : static_cast<double>(width);
        const double maxAppliedWidth = stats.maximum_applied_width > 0.0 ? stats.maximum_applied_width : appliedWidth;
        const double requestedWidth = stats.requested_width > 0.0 ? stats.requested_width : static_cast<double>(width);
        const bool widthClamped = stats.width_clamped != CLAY_FALSE;
        const uint64_t fillFaces = (stats.strip_face_count + stats.junction_face_count > 0u)
            ? (stats.strip_face_count + stats.junction_face_count)
            : stats.summary.created_face_count;

        if (isInitialBuild && widthClamped && appliedWidth > 1e-4) {
            width = static_cast<float>(appliedWidth);
            defaultWidth = width;
        }
        livePreviewWidthClamped = widthClamped;

        std::ostringstream ss;
        ss << "Bevel preview, width " << appliedWidth;
        if (maxAppliedWidth > appliedWidth + 1e-6)
            ss << " to " << maxAppliedWidth;
        ss << ", " << fillFaces << (fillFaces == 1u ? " new face" : " new faces");
        if (widthClamped)
            ss << ". Requested width " << requestedWidth;
        ss << ".";
        statusMsg = ss.str();
        return true;
    }

    bool StartLivePreviewFromSelection(const clay::ext::ToolHost& toolHost,
                                       bool buildImmediately) {
        warningMsg.clear();
        clay::ext::Selection sel(host);
        clay::ext::MeshEdit meshEdit(host);
        if (!sel || !meshEdit) return false;

        const std::string meshPath = sel.ActiveObject();
        const auto edges = sel.SelectedComponents(CLAY_SELECT_EDGE, meshPath.c_str());
        lastObservedSelectionEdges = edges;

        if (meshPath.empty()) {
            SetWarning("No active mesh.");
            return false;
        }
        if (edges.empty()) {
            statusMsg = "Select one or more edges.";
            toolHost.SetStatus(statusMsg.c_str(), CLAY_SEVERITY_INFO);
            return false;
        }
        if (auto editRes = meshEdit.EnsureMeshEditable(meshPath.c_str()); !editRes) {
            const std::string displayErr = ExtractReadableError(editRes.Message());
            SetWarning(displayErr.empty() ? "The active mesh cannot be edited." : displayErr);
            return false;
        }

        BevelSelectionMetrics metrics;
        if (!CaptureSourceSnapshotAndMetrics(meshPath, edges, metrics)) {
            SetWarning("Could not inspect selected edges for Bevel.");
            return false;
        }

        livePreviewActive = true;
        previewAppliedOnMesh = false;
        livePreviewCurrent = false;
        livePreviewDirty = true;
        livePreviewWidthClamped = false;
        cancelRequested = false;
        commitOnDeactivate = false;
        livePreviewMeshPath = meshPath;
        livePreviewSourceEdges = edges;
        selectionExtent = metrics.selectionExtent;
        selectionRadius = metrics.selectionRadius;

        const bool initializedWidth = initialWidthPending;
        if (initialWidthPending) {
            width = metrics.preferredWidth;
            defaultWidth = width;
            initialWidthPending = false;
        }

        sel.SetSelectedComponents(CLAY_SELECT_EDGE, {}, CLAY_SEL_OP_REPLACE, meshPath.c_str());
        sel.ClearHover();

        if (buildImmediately)
            return RebuildLivePreview(toolHost, initializedWidth);
        return true;
    }

    void ClearLivePreviewState() {
        dragMode = BevelDragMode::None;
        profileDragClamped = false;
        livePreviewWidthClamped = false;
        selectionExtent = 0.0f;
        selectionRadius = 0.0f;
        segmentScrollRemainder = 0.0f;
        livePreviewActive = false;
        previewAppliedOnMesh = false;
        livePreviewCurrent = false;
        livePreviewDirty = false;
        livePreviewMeshPath.clear();
        livePreviewSourceEdges.clear();
        sourceEdgeDensePairs.clear();
        sourceSnap = {};
        sourceUvSets.clear();
        sourceCheckpoint = {};
        hasSourceCheckpoint = false;
        hasSourceSnapshot = false;
    }

    bool CancelLivePreview(bool restoreSelection, bool restoreGeometry = true) {
        warningMsg.clear();
        if (!livePreviewActive) {
            ClearLivePreviewState();
            return true;
        }
        const std::string meshPath = livePreviewMeshPath;
        const std::vector<uint32_t> sourceEdges = livePreviewSourceEdges;
        bool restored = true;
        if (restoreGeometry && previewAppliedOnMesh) {
            restored = RestoreSourceMesh(CLAY_MESH_RENDER_FULL_REBUILD);
        }
        ClearLivePreviewState();
        statusMsg.clear();

        if (restored && restoreSelection && !meshPath.empty() && !sourceEdges.empty()) {
            clay::ext::Selection sel(host);
            if (sel) {
                sel.SetSelectedComponents(
                    CLAY_SELECT_EDGE, sourceEdges, CLAY_SEL_OP_REPLACE, meshPath.c_str());
            }
        }
        return restored;
    }

    bool BeginSelectionAdjustment(const clay::ext::ToolHost& toolHost) {
        dragMode = BevelDragMode::None;
        profileDragClamped = false;
        if (selectionAdjustActive) return true;
        autoStartLivePreview = false;
        selHelper.Reset(host);
        if (livePreviewActive && !CancelLivePreview(true, true))
            return false;
        warningMsg.clear();
        selectionAdjustActive = true;
        statusMsg = "Bevel preview paused. Click or drag to toggle source edges; release Ctrl to resume.";
        toolHost.SetStatus(statusMsg.c_str(), CLAY_SEVERITY_INFO);
        return true;
    }

    void EndSelectionAdjustment(const clay::ext::ToolHost& toolHost) {
        if (!selectionAdjustActive) return;
        selectionAdjustActive = false;
        selHelper.Reset(host);
        clay::ext::Selection sel(host);
        if (sel) sel.ClearHover();
        statusMsg.clear();
        if (!HasCurrentEdgeSelection()) {
            statusMsg = "Select one or more edges for Bevel.";
            toolHost.SetStatus(statusMsg.c_str(), CLAY_SEVERITY_INFO);
            return;
        }
        (void)StartLivePreviewFromSelection(toolHost, false);
    }

    bool CommitLivePreview(const clay::ext::ToolHost& toolHost) {
        if (!livePreviewActive) return false;
        if (livePreviewDirty)
            (void)RebuildLivePreview(toolHost);
        if (!livePreviewCurrent || !previewAppliedOnMesh) {
            if (warningMsg.empty())
                SetWarning("Bevel preview does not match the current settings.");
            return false;
        }

        const std::string meshPath = livePreviewMeshPath;
        std::vector<uint32_t> bevelEdges;
        if (!RestoreSourceMesh(CLAY_MESH_RENDER_NONE, &bevelEdges)) {
            SetWarning("Bevel commit failed while restoring source mesh.");
            return false;
        }

        Json args = Json::Object({
            {"meshId", meshPath},
            {"edgeIds", JsonUint32Array(bevelEdges)},
            {"width", static_cast<double>(width)},
            {"segments", static_cast<int64_t>(segments)},
            {"profile", static_cast<double>(profile)},
            {"remeshPerimeter", remeshPerimeter},
            {"renderUpdate", "full"}
        });

        std::string resJson;
        std::string err;
        ignoringHistoryChange = true;
        const bool ok = toolHost.ExecuteCommandJson("mesh.bevel", args.Dump().c_str(), &resJson, &err);
        ignoringHistoryChange = false;
        if (!ok) {
            SetWarning(err.empty() ? "Bevel apply failed." : err);
            return false;
        }

        ClearLivePreviewState();
        warningMsg.clear();
        statusMsg = "Bevel applied.";
        toolHost.SetStatus(statusMsg.c_str(), CLAY_SEVERITY_SUCCESS);
        return true;
    }
};

ClayToolPointerEvent MakeToggleSelectionEvent(const ClayToolPointerEvent& ev) noexcept {
    ClayToolPointerEvent out = ev;
    out.modifiers |= (CLAY_MOD_SHIFT | CLAY_MOD_CTRL);
    return out;
}

} // namespace

bool RegisterBevelTool(const clay::ext::HostContext& host,
                       clay::ext::ToolsRegistry& registry,
                       std::string& outError) {
    clay::ext::ViewportToolSpec<BevelToolState> spec;
    spec.toolId = "bevel";
    spec.displayName = "Bevel";
    spec.category = "MeshEditing";
    spec.domainId = "scene3d";
    spec.order = 212;
    spec.flags = CLAY_TOOL_FLAG_REQUIRES_OBJECT |
                 CLAY_TOOL_FLAG_STANDARD_APPLY_CANCEL_FOOTER |
                 CLAY_TOOL_FLAG_SOURCE_MESH_EDITING;
    spec.activationIsolationCommandId = "mesh.bevel";
    spec.contextualHelpBody =
        "Drag vertically to adjust bevel width, horizontally to adjust profile, scroll to change segments, and hold Ctrl to toggle source edges.";

    spec.onActivate = [host](BevelToolState& st, const clay::ext::ToolHost&) {
        st.host = host;
        GetModelingHost().hotState.lastToolId = "bevel";
        st.ClearLivePreviewState();
        st.initialWidthPending = true;
        st.commitOnDeactivate = false;
        st.cancelRequested = false;
        st.ctrlKeyDown = false;
        st.pointerCtrlDown = false;
        st.selectionAdjustActive = false;
        st.lastObservedSelectionEdges.clear();
        clay::ext::Selection sel(host);
        if (sel) {
            const std::string active = sel.ActiveObject();
            if (!active.empty())
                sel.SetMode(CLAY_SELECT_EDGE, active.c_str());
        }
        st.autoStartLivePreview = st.HasCurrentEdgeSelection();
        st.selHelper.Reset(host);
        st.statusMsg.clear();
        st.warningMsg.clear();
    };

    spec.canDeactivate = [](const BevelToolState& st) -> bool {
        if (st.cancelRequested)
            return true;
        if (st.selectionAdjustActive ||
            (st.livePreviewActive && !st.livePreviewCurrent && !st.livePreviewDirty)) {
            return false;
        }
        if (st.livePreviewActive)
            st.commitOnDeactivate = true;
        return true;
    };

    spec.onDeactivate = [](BevelToolState& st, const clay::ext::ToolHost& toolHost) {
        if (st.commitOnDeactivate && !st.cancelRequested && st.livePreviewActive) {
            if (!st.CommitLivePreview(toolHost))
                (void)st.CancelLivePreview(false, true);
        } else if (st.livePreviewActive) {
            (void)st.CancelLivePreview(false, !st.cancelRequested);
        }
        st.commitOnDeactivate = false;
        st.cancelRequested = false;
        st.autoStartLivePreview = false;
        st.selectionAdjustActive = false;
        st.ctrlKeyDown = false;
        st.pointerCtrlDown = false;
        st.selHelper.Reset(st.host);
        st.statusMsg.clear();
        st.warningMsg.clear();
    };

    spec.onSceneWillChange = [](BevelToolState& st) {
        st.cancelRequested = true;
        st.commitOnDeactivate = false;
        st.ClearLivePreviewState();
        st.selectionAdjustActive = false;
        st.ctrlKeyDown = false;
        st.pointerCtrlDown = false;
        st.statusMsg.clear();
        st.warningMsg.clear();
    };

    spec.onHistoryChanged = [](BevelToolState& st, const clay::ext::ToolHost&) {
        if (st.ignoringHistoryChange) return;
        if (st.livePreviewActive)
            st.ClearLivePreviewState();
        st.statusMsg.clear();
        st.warningMsg.clear();
    };

    spec.onCancelSelectionGesture = [](BevelToolState& st, const clay::ext::ToolHost&) {
        st.dragMode = BevelDragMode::None;
        st.profileDragClamped = false;
        st.selHelper.Reset(st.host);
        clay::ext::Selection sel(st.host);
        if (sel) sel.ClearHover();
    };

    spec.onUpdate = [](BevelToolState& st, const clay::ext::ToolHost& toolHost) {
        if (st.ctrlKeyDown || st.pointerCtrlDown) {
            (void)st.BeginSelectionAdjustment(toolHost);
        } else if (st.selectionAdjustActive && !st.selHelper.IsDragging()) {
            st.EndSelectionAdjustment(toolHost);
        }
        if (st.selectionAdjustActive) return;

        if (st.autoStartLivePreview) {
            st.autoStartLivePreview = false;
            (void)st.StartLivePreviewFromSelection(toolHost, true);
            return;
        }

        if (!st.livePreviewActive && !st.selHelper.IsDragging()) {
            const auto edges = st.CurrentSelectedEdges();
            if (edges != st.lastObservedSelectionEdges) {
                st.lastObservedSelectionEdges = edges;
                if (!edges.empty()) {
                    (void)st.StartLivePreviewFromSelection(toolHost, true);
                    return;
                } else {
                    st.warningMsg.clear();
                }
            }
        }

        if (st.livePreviewActive && st.livePreviewDirty) {
            clay::ext::MeshEdit meshEdit(st.host);
            if (!meshEdit || !meshEdit.IsRenderModelLoading(st.livePreviewMeshPath.c_str()))
                (void)st.RebuildLivePreview(toolHost, false);
        }
    };

    spec.onPointerDown = [](BevelToolState& st, const ClayToolPointerEvent& ev,
                            const clay::ext::ToolHost& toolHost) -> bool {
        if (ev.button != CLAY_MOUSE_LEFT || (ev.modifiers & CLAY_MOD_ALT) != 0u) return false;
        st.pointerCtrlDown = (ev.modifiers & CLAY_MOD_CTRL) != 0u;
        const bool ctrl = st.pointerCtrlDown || st.ctrlKeyDown;
        if (ctrl && !st.BeginSelectionAdjustment(toolHost))
            return true;
        if (st.selectionAdjustActive) {
            const auto adj = MakeToggleSelectionEvent(ev);
            return st.selHelper.OnPointerDown(st.host, adj);
        }
        if (st.livePreviewActive) {
            st.dragMode = BevelDragMode::PendingAxis;
            st.dragStart = Vec2(ev.viewport_pos);
            st.dragCursor = st.dragStart;
            st.dragViewportId = ev.camera.viewport_id;
            st.widthDragStartValue = st.width;
            st.profileDragStartValue = st.profile;
            st.profileDragClamped = false;
            st.widthDragSensitivity = ComputeAdaptiveWidthDragSensitivity(
                st.selectionExtent, st.defaultWidth);
            return true;
        }
        return st.selHelper.OnPointerDown(st.host, ev);
    };

    spec.onPointerMove = [](BevelToolState& st, const ClayToolPointerEvent& ev,
                            const clay::ext::ToolHost& toolHost) -> bool {
        st.pointerCtrlDown = (ev.modifiers & CLAY_MOD_CTRL) != 0u;
        const bool ctrl = st.pointerCtrlDown || st.ctrlKeyDown;
        if (st.dragMode != BevelDragMode::None && !ctrl) {
            st.dragCursor = Vec2(ev.viewport_pos);
            const float dx = st.dragCursor.x - st.dragStart.x;
            const float dy = st.dragCursor.y - st.dragStart.y;
            if (st.dragMode == BevelDragMode::PendingAxis) {
                if ((std::max)(std::fabs(dx), std::fabs(dy)) < kAxisLockThresholdPx)
                    return true;
                st.dragMode = (std::fabs(dy) >= std::fabs(dx))
                    ? BevelDragMode::WidthVertical
                    : BevelDragMode::ProfileHorizontal;
            }
            if (st.dragMode == BevelDragMode::WidthVertical) {
                st.initialWidthPending = false;
                st.width = (std::max)(0.0001f, st.widthDragStartValue + (-dy) * st.widthDragSensitivity);
                st.warningMsg.clear();
                st.livePreviewDirty = true;
                st.livePreviewCurrent = false;
            } else if (st.dragMode == BevelDragMode::ProfileHorizontal) {
                const float raw = st.profileDragStartValue + dx * kProfileDragSensitivity;
                st.profileDragClamped = (raw < -1.0f || raw > 1.0f);
                st.profile = std::clamp(raw, -1.0f, 1.0f);
                st.warningMsg.clear();
                st.livePreviewDirty = true;
                st.livePreviewCurrent = false;
            }
            return true;
        }
        if (ctrl && !st.BeginSelectionAdjustment(toolHost))
            return false;
        if (st.selectionAdjustActive) {
            if (!ctrl && !st.selHelper.IsDragging()) {
                st.EndSelectionAdjustment(toolHost);
                return false;
            }
            const auto adj = MakeToggleSelectionEvent(ev);
            const bool consumed = st.selHelper.OnPointerMove(st.host, adj);
            if (!ctrl && !st.selHelper.IsDragging())
                st.EndSelectionAdjustment(toolHost);
            return consumed;
        }
        if (st.livePreviewActive) return false;
        const bool dragActive = st.selHelper.IsDragging();
        const bool consumed = st.selHelper.OnPointerMove(st.host, ev);
        return dragActive ? consumed : false;
    };

    spec.onPointerUp = [](BevelToolState& st, const ClayToolPointerEvent& ev,
                          const clay::ext::ToolHost& toolHost) -> bool {
        st.pointerCtrlDown = (ev.modifiers & CLAY_MOD_CTRL) != 0u;
        if (st.dragMode != BevelDragMode::None && ev.button == CLAY_MOUSE_LEFT) {
            st.dragCursor = Vec2(ev.viewport_pos);
            st.dragMode = BevelDragMode::None;
            st.profileDragClamped = false;
            if (st.livePreviewDirty)
                (void)st.RebuildLivePreview(toolHost, false);
            return true;
        }
        const bool ctrl = st.pointerCtrlDown || st.ctrlKeyDown;
        if (ctrl && !st.BeginSelectionAdjustment(toolHost))
            return false;
        if (st.selectionAdjustActive) {
            const auto adj = MakeToggleSelectionEvent(ev);
            const bool consumed = st.selHelper.IsDragging()
                ? st.selHelper.OnPointerUp(st.host, adj)
                : false;
            if (!ctrl && !st.selHelper.IsDragging())
                st.EndSelectionAdjustment(toolHost);
            return consumed;
        }
        if (st.livePreviewActive) return false;
        return st.selHelper.IsDragging() ? st.selHelper.OnPointerUp(st.host, ev) : false;
    };

    spec.onScroll = [](BevelToolState& st, float delta, const ClayViewportCamera&,
                       const clay::ext::ToolHost&) -> bool {
        if (!st.livePreviewActive || st.selectionAdjustActive || !std::isfinite(delta))
            return false;
        st.segmentScrollRemainder += delta;
        const int32_t steps = static_cast<int32_t>(std::trunc(st.segmentScrollRemainder));
        st.segmentScrollRemainder -= static_cast<float>(steps);
        if (steps != 0) {
            const int32_t nextSeg = std::clamp(st.segments + steps, 1, 12);
            if (nextSeg != st.segments) {
                st.segments = nextSeg;
                st.warningMsg.clear();
                st.livePreviewDirty = true;
                st.livePreviewCurrent = false;
            }
        }
        return true;
    };

    spec.onKeyDown = [](BevelToolState& st, ClayKeyCode key, uint32_t,
                        const ClayViewportCamera&,
                        const clay::ext::ToolHost& toolHost) -> bool {
        if (key == CLAY_KEY_LEFT_CTRL || key == CLAY_KEY_RIGHT_CTRL) {
            st.ctrlKeyDown = true;
            (void)st.BeginSelectionAdjustment(toolHost);
            return false;
        }
        if (key == CLAY_KEY_ESCAPE) {
            st.cancelRequested = true;
            (void)st.CancelLivePreview(true, true);
            st.statusMsg.clear();
            toolHost.ActivateTool("select");
            return true;
        }
        if (key == CLAY_KEY_ENTER || key == CLAY_KEY_KP_ENTER) {
            if (st.selectionAdjustActive) {
                st.statusMsg = "Release Ctrl to resume the Bevel preview before applying.";
                toolHost.SetStatus(st.statusMsg.c_str(), CLAY_SEVERITY_INFO);
                return true;
            }
            if (st.livePreviewActive) {
                if (st.CommitLivePreview(toolHost))
                    toolHost.ActivateTool("select");
            } else {
                (void)st.StartLivePreviewFromSelection(toolHost, true);
            }
            return true;
        }
        return false;
    };

    spec.onKeyUp = [](BevelToolState& st, ClayKeyCode key, uint32_t,
                      const ClayViewportCamera&,
                      const clay::ext::ToolHost& toolHost) -> bool {
        if (key == CLAY_KEY_LEFT_CTRL || key == CLAY_KEY_RIGHT_CTRL) {
            st.ctrlKeyDown = false;
            st.pointerCtrlDown = false;
            if (st.selectionAdjustActive && !st.selHelper.IsDragging())
                st.EndSelectionAdjustment(toolHost);
        }
        return false;
    };

    spec.onDrawOverlay = [](BevelToolState& st, const ClayViewportCamera& camera,
                            const clay::ext::OverlayDrawer& drawer,
                            const clay::ext::ToolHost&) {
        st.selHelper.DrawOverlay(camera, drawer);

        const bool activeAxisDrag =
            (st.dragMode == BevelDragMode::WidthVertical ||
             st.dragMode == BevelDragMode::ProfileHorizontal);
        if (!activeAxisDrag || camera.viewport_id != st.dragViewportId)
            return;

        const bool isWidth = (st.dragMode == BevelDragMode::WidthVertical);
        const bool isClamped = isWidth ? st.livePreviewWidthClamped : st.profileDragClamped;
        const Color4 lineColor = isClamped
            ? ColorRgba8(255, 70, 70, 255)
            : ColorRgba8(70, 230, 110, 255);

        const Vec3 start{st.dragStart.x, st.dragStart.y, 0.0f};
        const Vec3 end = isWidth
            ? Vec3{st.dragStart.x, st.dragCursor.y, 0.0f}
            : Vec3{st.dragCursor.x, st.dragStart.y, 0.0f};
        drawer.Line(kBevelGestureHudChannel, start, end, lineColor, 2.0f, "bevel");
        drawer.Point(kBevelGestureHudChannel, start, lineColor, 7.0f, CLAY_OVERLAY_POINT_CIRCLE, "bevel");

        std::ostringstream label;
        if (isWidth) {
            const int decimals = (st.width < 0.1f) ? 3 : 2;
            label << "Bevel Width: " << std::fixed << std::setprecision(decimals) << st.width;
        } else {
            const float cleanProfile = (std::fabs(st.profile) < 0.005f) ? 0.0f : st.profile;
            label << "Bevel Profile: " << std::fixed << std::setprecision(2) << cleanProfile;
        }
        const std::string text = label.str();

        constexpr float kTextSizePx = 20.0f;
        Vec3 textPos = isWidth
            ? Vec3{end.x + 12.0f, end.y - kTextSizePx * 0.5f, 0.0f}
            : Vec3{end.x + 10.0f, end.y - kTextSizePx - 8.0f, 0.0f};
        if (camera.viewport_width > 0.0f && camera.viewport_height > 0.0f) {
            constexpr float kMargin = 8.0f;
            const float approxW = static_cast<float>(text.size()) * kTextSizePx * 0.58f;
            const float maxX = (std::max)(kMargin, camera.viewport_width - approxW - kMargin);
            const float maxY = (std::max)(kMargin, camera.viewport_height - kTextSizePx - kMargin);
            textPos.x = std::clamp(textPos.x, kMargin, maxX);
            textPos.y = std::clamp(textPos.y, kMargin, maxY);
        }
        drawer.Text(kBevelGestureHudChannel, textPos, text,
                    Color4::White(), kTextSizePx, true, true, "bevel");
    };

    spec.canApplyToolSession = [](const BevelToolState& st) -> bool {
        return !st.selectionAdjustActive &&
               (st.livePreviewActive ? st.livePreviewCurrent : st.HasCurrentEdgeSelection());
    };

    spec.applyToolSession = [](BevelToolState& st, const clay::ext::ToolHost& toolHost) {
        if (st.selectionAdjustActive) {
            st.statusMsg = "Release Ctrl to resume the Bevel preview before applying.";
            toolHost.SetStatus(st.statusMsg.c_str(), CLAY_SEVERITY_INFO);
            return;
        }
        if (st.livePreviewActive) {
            if (st.CommitLivePreview(toolHost))
                toolHost.ActivateTool("select");
        } else {
            (void)st.StartLivePreviewFromSelection(toolHost, true);
        }
    };

    spec.cancelToolSession = [](BevelToolState& st, const clay::ext::ToolHost& toolHost) {
        st.cancelRequested = true;
        (void)st.CancelLivePreview(true, true);
        st.statusMsg.clear();
        toolHost.ActivateTool("select");
    };

    spec.collectOptions = [](const BevelToolState& st, std::vector<clay::ext::ToolOptionValue>& opts) {
        const float widthDragSpeed = (std::max)(
            0.0001f, (std::max)(st.selectionExtent * 0.001f, st.defaultWidth * 0.005f));
        opts.push_back(MakeFloatDragMinOption(
            "width", "Width", st.width, 0.0001f, st.defaultWidth, widthDragSpeed,
            "Perpendicular distance from each selected source edge.",
            CLAY_TOOL_OPT_FLAG_NO_PERSIST));
        opts.push_back(MakeIntDragOption(
            "segments", "Segments", st.segments, 1, 12, 1,
            "Number of spans across the bevel profile."));
        opts.push_back(MakeFloatDragOption(
            "profile", "Profile", st.profile, -1.0f, 1.0f, 0.5f, 0.005f,
            "Zero is flat. Positive values push outward (rounded corner / weld bead) and "
            "negative values pull inward (cove / smooth blend). "
            "Use at least two segments for a curved profile."));
        opts.push_back(MakeToggleOption(
            "remeshPerimeter", "Remesh Perimeter", st.remeshPerimeter,
            "Retriangulate and Delaunay-smooth surrounding faces around the bevel perimeter. "
            "Disable on simpler forms to leave surrounding faces as clean trimmed polygons."));

        if (!st.statusMsg.empty())
            opts.push_back(MakeLabelOption("status", st.statusMsg));
        if (!st.warningMsg.empty())
            opts.push_back(MakeLabelOption("warning", st.warningMsg));

        opts.push_back(MakeButtonOption(
            "cancel", "Cancel", true,
            st.livePreviewActive
                ? "Restore the mesh to the source-edge state and leave Bevel."
                : "Leave Bevel."));

        const bool canApply = !st.selectionAdjustActive &&
            (st.livePreviewActive ? st.livePreviewCurrent : st.HasCurrentEdgeSelection());
        opts.push_back(MakeButtonOption(
            "apply", "Apply", canApply,
            "Commit the current Bevel result and exit the tool."));
    };

    spec.onOptionChanged = [](BevelToolState& st, const std::string& id,
                              const ClayToolOptionDesc& val,
                              const clay::ext::ToolHost& toolHost) {
        bool shapeChanged = false;
        if (id == "width") {
            st.initialWidthPending = false;
            st.width = std::isfinite(val.float_value) ? (std::max)(0.0f, val.float_value) : 0.0f;
            shapeChanged = true;
        } else if (id == "segments") {
            st.segments = std::clamp(val.int_value, 1, 12);
            shapeChanged = true;
        } else if (id == "profile") {
            st.profile = std::isfinite(val.float_value) ? std::clamp(val.float_value, -1.0f, 1.0f) : 0.5f;
            shapeChanged = true;
        } else if (id == "remeshPerimeter") {
            st.remeshPerimeter = (val.bool_value != CLAY_FALSE);
            shapeChanged = true;
        } else if (id == "apply") {
            if (st.selectionAdjustActive) {
                st.statusMsg = "Release Ctrl to resume the Bevel preview before applying.";
                toolHost.SetStatus(st.statusMsg.c_str(), CLAY_SEVERITY_INFO);
                return;
            }
            if (st.livePreviewActive) {
                if (st.CommitLivePreview(toolHost))
                    toolHost.ActivateTool("select");
            } else {
                (void)st.StartLivePreviewFromSelection(toolHost, true);
            }
            return;
        } else if (id == "cancel") {
            st.cancelRequested = true;
            (void)st.CancelLivePreview(true, true);
            st.statusMsg.clear();
            toolHost.ActivateTool("select");
            return;
        }

        if (shapeChanged) {
            st.warningMsg.clear();
            if (st.selectionAdjustActive) {
                st.statusMsg.clear();
            } else if (st.livePreviewActive) {
                st.livePreviewDirty = true;
                st.livePreviewCurrent = false;
            } else if (st.HasCurrentEdgeSelection()) {
                (void)st.StartLivePreviewFromSelection(toolHost, false);
            } else {
                st.statusMsg.clear();
            }
        }
    };

    spec.onOptionChangeCommit = [](BevelToolState& st, const std::string& id,
                                   const clay::ext::ToolHost& toolHost) {
        if (st.livePreviewActive && st.livePreviewDirty &&
            (id == "width" || id == "segments" || id == "profile" || id == "remeshPerimeter")) {
            (void)st.RebuildLivePreview(toolHost, false);
        }
    };

    return registry.RegisterTool(host, std::move(spec), outError);
}

} // namespace clay::mesh_modeling::m1
