#include "m1/M1InternalTools.h"
#include "m1/M1OverlayPreview.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <set>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace clay::mesh_modeling::m1 {

namespace {

enum class BridgeMode {
    Zipper = 0,
    Patch = 1
};

struct BridgeToolState {
    clay::ext::HostContext host{nullptr, nullptr};
    SelectionGestureHelper selHelper;
    BridgeMode mode = BridgeMode::Zipper;
    bool expandToConnected = true;
    bool requestingEdgeMode = false;
    bool pendingEdgeMode = false;
    std::string statusMsg;

    std::string cachedMeshPath;
    uint64_t cachedTopoRev = 0u;
    uint64_t cachedPosRev = 0u;
    Mat4 cachedWorld = Mat4::Identity();
    BridgeMode cachedMode = BridgeMode::Zipper;
    bool cachedExpand = true;
    std::vector<uint32_t> cachedRawSelectedEdgeIds;
    std::vector<uint64_t> orderedSelectedEdges;

    std::vector<Vec3> selectedEdgeVerts;
    std::vector<Color4> selectedEdgeColors;
    std::vector<Vec3> previewFillVerts;
    std::vector<Vec3> previewWireVerts;
    bool renderCacheValid = false;

    void ClearState() {
        orderedSelectedEdges.clear();
        cachedRawSelectedEdgeIds.clear();
        statusMsg.clear();
        InvalidateRenderCache();
    }

    void InvalidateRenderCache() {
        renderCacheValid = false;
        selectedEdgeVerts.clear();
        selectedEdgeColors.clear();
        previewFillVerts.clear();
        previewWireVerts.clear();
    }

    void RequestEdgeMode() {
        clay::ext::Selection sel(host);
        if (!sel) {
            pendingEdgeMode = false;
            return;
        }
        if (sel.Mode() == CLAY_SELECT_EDGE) {
            pendingEdgeMode = false;
            return;
        }
        const std::string active = sel.ActiveObject();
        if (active.empty()) {
            pendingEdgeMode = false;
            return;
        }
        requestingEdgeMode = true;
        pendingEdgeMode = !sel.SetMode(CLAY_SELECT_EDGE, active.c_str());
        requestingEdgeMode = false;
    }

    std::vector<std::pair<uint64_t, uint64_t>> BuildSelectedPairs() const {
        std::vector<std::pair<uint64_t, uint64_t>> pairs;
        if (orderedSelectedEdges.size() < 2u) return pairs;
        if (mode == BridgeMode::Patch || expandToConnected) {
            if (orderedSelectedEdges[0] != orderedSelectedEdges[1])
                pairs.emplace_back(orderedSelectedEdges[0], orderedSelectedEdges[1]);
            return pairs;
        }
        pairs.reserve(orderedSelectedEdges.size() / 2u);
        for (size_t i = 0; i + 1u < orderedSelectedEdges.size(); i += 2u) {
            if (orderedSelectedEdges[i] != orderedSelectedEdges[i + 1u])
                pairs.emplace_back(orderedSelectedEdges[i], orderedSelectedEdges[i + 1u]);
        }
        return pairs;
    }

    bool CanBridge() const {
        return !BuildSelectedPairs().empty();
    }

    void SyncEdgesFromSelection() {
        clay::ext::Selection sel(host);
        clay::ext::MeshEdit meshEdit(host);
        if (!sel || !meshEdit) return;

        const std::string meshPath = sel.ActiveObject();
        if (meshPath.empty()) {
            if (!orderedSelectedEdges.empty() || !cachedMeshPath.empty()) {
                cachedMeshPath.clear();
                orderedSelectedEdges.clear();
                cachedRawSelectedEdgeIds.clear();
                InvalidateRenderCache();
            }
            return;
        }

        const auto rawEdgeIds = sel.SelectedComponents(CLAY_SELECT_EDGE, meshPath.c_str());
        auto snapRes = meshEdit.ReadMeshTopology(meshPath.c_str(), false);
        if (!snapRes || snapRes->Empty()) {
            orderedSelectedEdges.clear();
            InvalidateRenderCache();
            return;
        }
        const auto& snap = *snapRes;

        if (meshPath == cachedMeshPath &&
            snap.topologyRevision == cachedTopoRev &&
            rawEdgeIds == cachedRawSelectedEdgeIds) {
            return;
        }

        cachedMeshPath = meshPath;
        cachedRawSelectedEdgeIds = rawEdgeIds;
        const IndexedTopology topo = BuildIndexedTopology(snap);

        std::set<uint64_t> selectedBoundaryEdges;
        if (!rawEdgeIds.empty()) {
            auto sessionRes = meshEdit.BeginEdit(
                meshPath.c_str(), "InspectBridgeEdges",
                CLAY_MESH_EDIT_INTENT_GENERIC, CLAY_MESH_RENDER_NONE);
            if (sessionRes) {
                auto& session = sessionRes.Value();
                for (uint32_t eid : rawEdgeIds) {
                    auto ev = session.GetEdgeVertices(eid);
                    if (ev) {
                        const int32_t da = topo.FindDenseVertex(ev->a);
                        const int32_t db = topo.FindDenseVertex(ev->b);
                        if (da >= 0 && db >= 0 && da != db) {
                            const uint64_t ek = PackDenseEdgeKey(da, db);
                            if (topo.IsBoundaryEdge(ek))
                                selectedBoundaryEdges.insert(ek);
                        }
                    }
                }
                session.Cancel();
            }
        }

        const auto previous = orderedSelectedEdges;
        orderedSelectedEdges.erase(
            std::remove_if(orderedSelectedEdges.begin(), orderedSelectedEdges.end(),
                           [&](uint64_t ek) { return selectedBoundaryEdges.count(ek) == 0u; }),
            orderedSelectedEdges.end());
        for (uint64_t ek : selectedBoundaryEdges) {
            if (std::find(orderedSelectedEdges.begin(), orderedSelectedEdges.end(), ek) ==
                orderedSelectedEdges.end()) {
                orderedSelectedEdges.push_back(ek);
            }
        }
        if (orderedSelectedEdges != previous || snap.topologyRevision != cachedTopoRev) {
            statusMsg.clear();
            InvalidateRenderCache();
        }
    }

    static int32_t NextBoundaryVertex(const std::unordered_map<int32_t, std::vector<int32_t>>& boundaryAdj,
                                      int32_t v,
                                      int32_t prev) {
        const auto it = boundaryAdj.find(v);
        if (it == boundaryAdj.end() || it->second.size() != 2u)
            return -1;
        return (it->second[0] == prev) ? it->second[1] : it->second[0];
    }

    void AppendPreviewQuad(const Vec3& p0, const Vec3& p1, const Vec3& p2, const Vec3& p3) {
        previewFillVerts.push_back(p0);
        previewFillVerts.push_back(p1);
        previewFillVerts.push_back(p2);
        previewFillVerts.push_back(p0);
        previewFillVerts.push_back(p2);
        previewFillVerts.push_back(p3);

        previewWireVerts.push_back(p0); previewWireVerts.push_back(p1);
        previewWireVerts.push_back(p1); previewWireVerts.push_back(p2);
        previewWireVerts.push_back(p2); previewWireVerts.push_back(p3);
        previewWireVerts.push_back(p3); previewWireVerts.push_back(p0);
    }

    void EnsureRenderCache() {
        clay::ext::Selection sel(host);
        clay::ext::MeshEdit meshEdit(host);
        clay::ext::Scene scene(host);
        if (!sel || !meshEdit) {
            InvalidateRenderCache();
            return;
        }
        const std::string meshPath = sel.ActiveObject();
        if (meshPath.empty()) {
            InvalidateRenderCache();
            return;
        }
        auto snapRes = meshEdit.ReadMeshTopology(meshPath.c_str(), false);
        if (!snapRes || snapRes->Empty()) {
            InvalidateRenderCache();
            return;
        }
        const auto& snap = *snapRes;
        Mat4 world = Mat4::Identity();
        if (scene) {
            if (auto w = scene.GetWorldMatrix(nullptr, meshPath.c_str()))
                world = *w;
        }

        if (renderCacheValid &&
            meshPath == cachedMeshPath &&
            snap.topologyRevision == cachedTopoRev &&
            snap.positionRevision == cachedPosRev &&
            world == cachedWorld &&
            mode == cachedMode &&
            expandToConnected == cachedExpand) {
            return;
        }

        cachedMeshPath = meshPath;
        cachedTopoRev = snap.topologyRevision;
        cachedPosRev = snap.positionRevision;
        cachedWorld = world;
        cachedMode = mode;
        cachedExpand = expandToConnected;
        renderCacheValid = true;

        selectedEdgeVerts.clear();
        selectedEdgeColors.clear();
        previewFillVerts.clear();
        previewWireVerts.clear();

        const IndexedTopology topo = BuildIndexedTopology(snap);
        const size_t nVerts = topo.positions.size();
        for (size_t i = 0; i < orderedSelectedEdges.size(); ++i) {
            const auto [v1, v2] = UnpackDenseEdgeKey(orderedSelectedEdges[i]);
            if (v1 < 0 || v2 < 0 ||
                static_cast<size_t>(v1) >= nVerts || static_cast<size_t>(v2) >= nVerts) {
                continue;
            }
            const Color4 col = (i % 2u == 0u)
                ? OverlayColors::kEdgeAColor
                : OverlayColors::kEdgeBColor;
            selectedEdgeVerts.push_back(world.TransformPoint(topo.positions[static_cast<size_t>(v1)]));
            selectedEdgeVerts.push_back(world.TransformPoint(topo.positions[static_cast<size_t>(v2)]));
            selectedEdgeColors.push_back(col);
            selectedEdgeColors.push_back(col);
        }

        const auto selectedPairs = BuildSelectedPairs();
        if (selectedPairs.empty()) return;

        std::unordered_map<int32_t, std::vector<int32_t>> boundaryAdj;
        for (const auto& [ek, faces] : topo.edgeFaces) {
            if (faces.size() == 1u) {
                const auto [a, b] = UnpackDenseEdgeKey(ek);
                boundaryAdj[a].push_back(b);
                boundaryAdj[b].push_back(a);
            }
        }

        auto emitEdgePairQuad = [&](int32_t a0, int32_t a1, int32_t b0, int32_t b1) {
            if (a0 < 0 || a1 < 0 || b0 < 0 || b1 < 0 ||
                static_cast<size_t>(a0) >= nVerts || static_cast<size_t>(a1) >= nVerts ||
                static_cast<size_t>(b0) >= nVerts || static_cast<size_t>(b1) >= nVerts) {
                return;
            }
            const Vec3 pa0 = world.TransformPoint(topo.positions[static_cast<size_t>(a0)]);
            const Vec3 pa1 = world.TransformPoint(topo.positions[static_cast<size_t>(a1)]);
            const Vec3 pb0 = world.TransformPoint(topo.positions[static_cast<size_t>(b0)]);
            const Vec3 pb1 = world.TransformPoint(topo.positions[static_cast<size_t>(b1)]);
            AppendPreviewQuad(pa0, pa1, pb1, pb0);
        };

        for (const auto& [edgeA, edgeB] : selectedPairs) {
            auto [a0, a1] = UnpackDenseEdgeKey(edgeA);
            auto [b0, b1] = UnpackDenseEdgeKey(edgeB);
            if (a0 < 0 || a1 < 0 || b0 < 0 || b1 < 0 ||
                static_cast<size_t>(a0) >= nVerts || static_cast<size_t>(a1) >= nVerts ||
                static_cast<size_t>(b0) >= nVerts || static_cast<size_t>(b1) >= nVerts) {
                continue;
            }
            const Vec3 pa0 = topo.positions[static_cast<size_t>(a0)];
            const Vec3 pa1 = topo.positions[static_cast<size_t>(a1)];
            const Vec3 pb0 = topo.positions[static_cast<size_t>(b0)];
            const Vec3 pb1 = topo.positions[static_cast<size_t>(b1)];
            if (clay::ext::Distance(pa0, pb1) + clay::ext::Distance(pa1, pb0) <
                clay::ext::Distance(pa0, pb0) + clay::ext::Distance(pa1, pb1)) {
                std::swap(b0, b1);
            }

            emitEdgePairQuad(a0, a1, b0, b1);

            if (mode == BridgeMode::Patch || expandToConnected) {
                std::unordered_set<uint64_t> visitedA;
                std::unordered_set<uint64_t> visitedB;
                visitedA.insert(edgeA);
                visitedB.insert(edgeB);

                for (int dir = 0; dir < 2; ++dir) {
                    int32_t curA = (dir == 0) ? a1 : a0;
                    int32_t prevA = (dir == 0) ? a0 : a1;
                    int32_t curB = (dir == 0) ? b1 : b0;
                    int32_t prevB = (dir == 0) ? b0 : b1;
                    for (int step = 0; step < 2048; ++step) {
                        const int32_t nextA = NextBoundaryVertex(boundaryAdj, curA, prevA);
                        const int32_t nextB = NextBoundaryVertex(boundaryAdj, curB, prevB);
                        if (nextA < 0 || nextB < 0) break;
                        const uint64_t ekA = PackDenseEdgeKey(curA, nextA);
                        const uint64_t ekB = PackDenseEdgeKey(curB, nextB);
                        if (ekA == ekB || visitedA.count(ekA) || visitedB.count(ekB) ||
                            visitedA.count(ekB) || visitedB.count(ekA)) {
                            break;
                        }
                        visitedA.insert(ekA);
                        visitedB.insert(ekB);
                        if (dir == 0)
                            emitEdgePairQuad(curA, nextA, curB, nextB);
                        else
                            emitEdgePairQuad(nextA, curA, nextB, curB);
                        prevA = curA; curA = nextA;
                        prevB = curB; curB = nextB;
                    }
                }
            }
        }
    }

    bool DoBridge(const clay::ext::ToolHost& toolHost) {
        SyncEdgesFromSelection();
        if (!CanBridge()) return false;
        clay::ext::Selection sel(host);
        if (!sel) return false;
        const std::string meshPath = sel.ActiveObject();
        if (meshPath.empty()) return false;

        Json pairsJson = Json::Array();
        for (const auto& [ea, eb] : BuildSelectedPairs()) {
            const auto [a0, a1] = UnpackDenseEdgeKey(ea);
            const auto [b0, b1] = UnpackDenseEdgeKey(eb);
            pairsJson.Push(Json::Object({
                {"edgeA", Json::Array({Json(static_cast<int64_t>(a0)), Json(static_cast<int64_t>(a1))})},
                {"edgeB", Json::Array({Json(static_cast<int64_t>(b0)), Json(static_cast<int64_t>(b1))})}
            }));
        }

        Json args = Json::Object({
            {"meshId", meshPath},
            {"mode", mode == BridgeMode::Patch ? "patch" : "zipper"},
            {"expandToConnected", expandToConnected},
            {"edgePairs", std::move(pairsJson)}
        });

        std::string err;
        if (!toolHost.ExecuteCommandJson("mesh.bridge", args.Dump().c_str(), nullptr, &err)) {
            statusMsg = err.empty() ? "Bridge failed." : err;
            toolHost.SetStatus(statusMsg.c_str(), CLAY_SEVERITY_WARNING);
            return false;
        }
        statusMsg = "Bridge complete.";
        toolHost.SetStatus(statusMsg.c_str(), CLAY_SEVERITY_SUCCESS);
        InvalidateRenderCache();
        cachedRawSelectedEdgeIds.clear();
        SyncEdgesFromSelection();
        return true;
    }
};

} // namespace

bool RegisterBridgeTool(const clay::ext::HostContext& host,
                        clay::ext::ToolsRegistry& registry,
                        std::string& outError) {
    clay::ext::ViewportToolSpec<BridgeToolState> spec;
    spec.toolId = "bridge";
    spec.displayName = "Bridge";
    spec.category = "MeshEditing";
    spec.domainId = "scene3d";
    spec.order = 202;
    spec.flags = CLAY_TOOL_FLAG_REQUIRES_OBJECT |
                 CLAY_TOOL_FLAG_STANDARD_APPLY_CANCEL_FOOTER;
    spec.contextualHelpBody =
        "Select boundary edges on two openings to preview and create a connecting bridge.";

    spec.canDeactivate = [](const BridgeToolState& st) -> bool {
        return !st.requestingEdgeMode;
    };

    spec.onActivate = [host](BridgeToolState& st, const clay::ext::ToolHost&) {
        st.host = host;
        GetModelingHost().hotState.lastToolId = "bridge";
        st.pendingEdgeMode = true;
        st.RequestEdgeMode();
        st.selHelper.Reset(host);
        st.ClearState();
    };

    spec.onDeactivate = [](BridgeToolState& st, const clay::ext::ToolHost&) {
        st.requestingEdgeMode = false;
        st.pendingEdgeMode = false;
        st.selHelper.Reset(st.host);
        st.ClearState();
    };

    spec.onUpdate = [](BridgeToolState& st, const clay::ext::ToolHost&) {
        if (st.pendingEdgeMode)
            st.RequestEdgeMode();
        st.SyncEdgesFromSelection();
    };

    spec.onCancelSelectionGesture = [](BridgeToolState& st, const clay::ext::ToolHost&) {
        st.selHelper.Reset(st.host);
        clay::ext::Selection sel(st.host);
        if (sel) sel.ClearHover();
    };

    spec.onPointerDown = [](BridgeToolState& st, const ClayToolPointerEvent& ev,
                            const clay::ext::ToolHost&) -> bool {
        if (ev.button != CLAY_MOUSE_LEFT || (ev.modifiers & CLAY_MOD_ALT) != 0u)
            return false;
        return st.selHelper.OnPointerDown(st.host, ev);
    };

    spec.onPointerMove = [](BridgeToolState& st, const ClayToolPointerEvent& ev,
                            const clay::ext::ToolHost&) -> bool {
        const bool boxActive = st.selHelper.IsBoxSelecting();
        const bool consumed = st.selHelper.OnPointerMove(st.host, ev);
        return boxActive ? consumed : false;
    };

    spec.onPointerUp = [](BridgeToolState& st, const ClayToolPointerEvent& ev,
                          const clay::ext::ToolHost&) -> bool {
        return st.selHelper.OnPointerUp(st.host, ev);
    };

    spec.onKeyDown = [](BridgeToolState& st, ClayKeyCode key, uint32_t,
                        const ClayViewportCamera&,
                        const clay::ext::ToolHost& toolHost) -> bool {
        if (key == CLAY_KEY_ESCAPE) {
            toolHost.ActivateTool("select");
            return true;
        }
        if (key == CLAY_KEY_ENTER || key == CLAY_KEY_KP_ENTER) {
            st.SyncEdgesFromSelection();
            if (st.CanBridge())
                return st.DoBridge(toolHost);
        }
        return false;
    };

    spec.onDrawOverlay = [](BridgeToolState& st, const ClayViewportCamera& camera,
                            const clay::ext::OverlayDrawer& drawer,
                            const clay::ext::ToolHost&) {
        st.selHelper.DrawOverlay(camera, drawer);
        st.SyncEdgesFromSelection();
        st.EnsureRenderCache();

        if (!st.selectedEdgeVerts.empty()) {
            SubmitColoredLines(drawer, kBridgePreviewChannel,
                               st.selectedEdgeVerts, st.selectedEdgeColors,
                               5.0f, "bridge");
        }
        if (!st.previewFillVerts.empty()) {
            SubmitColoredTriangles(drawer, kBridgePreviewChannel,
                                   st.previewFillVerts, OverlayColors::kMeshPreviewFill,
                                   "bridge", true);
        }
        if (!st.previewWireVerts.empty()) {
            SubmitColoredLines(drawer, kBridgePreviewChannel,
                               st.previewWireVerts, OverlayColors::kMeshPreviewWire,
                               2.0f, "bridge");
        }
    };

    spec.canApplyToolSession = [](const BridgeToolState& st) -> bool {
        return st.CanBridge();
    };

    spec.applyToolSession = [](BridgeToolState& st, const clay::ext::ToolHost& toolHost) {
        st.SyncEdgesFromSelection();
        if (st.CanBridge())
            st.DoBridge(toolHost);
    };

    spec.cancelToolSession = [](BridgeToolState&, const clay::ext::ToolHost& toolHost) {
        toolHost.ActivateTool("select");
    };

    spec.collectOptions = [](const BridgeToolState& st, std::vector<clay::ext::ToolOptionValue>& opts) {
        opts.push_back(MakeEnumOption(
            "mode", "Mode", st.mode == BridgeMode::Patch ? "Patch" : "Zipper",
            {"Zipper", "Patch"}, true,
            "Zipper bridges matching edge pairs; Patch fairs and remeshes between two closed boundary loops."));
        if (st.mode == BridgeMode::Zipper) {
            opts.push_back(MakeToggleOption(
                "expandToConnected", "Expand to Connected", st.expandToConnected,
                "On: follow connected boundary edges. Off: bridge selected edge pairs only."));
        }
        opts.push_back(MakeButtonOption("apply", "Bridge", st.CanBridge(),
                                        "Create bridge faces between selected boundary edges."));
        if (!st.statusMsg.empty())
            opts.push_back(MakeLabelOption("msg", st.statusMsg));
    };

    spec.onOptionChanged = [](BridgeToolState& st, const std::string& id,
                              const ClayToolOptionDesc& val,
                              const clay::ext::ToolHost& toolHost) {
        if (id == "mode" && val.string_value) {
            st.mode = (std::string_view(val.string_value) == "Patch")
                ? BridgeMode::Patch : BridgeMode::Zipper;
            st.statusMsg.clear();
            st.InvalidateRenderCache();
        } else if (id == "expandToConnected") {
            st.expandToConnected = (val.bool_value != CLAY_FALSE);
            st.statusMsg.clear();
            st.InvalidateRenderCache();
        } else if (id == "apply") {
            st.SyncEdgesFromSelection();
            if (st.CanBridge())
                st.DoBridge(toolHost);
        } else if (id == "cancel") {
            toolHost.ActivateTool("select");
        }
    };

    spec.onDrawPropertyUi = [](BridgeToolState& st,
                               const clay::ext::UiBuilder& ui,
                               const clay::ext::ToolHost& toolHost) -> bool {
        st.SyncEdgesFromSelection();

        if (!st.CanBridge()) {
            ui.DrawMessageBox(
                "bridge_select_edges",
                "Select nearby edges on the source and target boundaries.",
                CLAY_SEVERITY_INFO);
        }

        const bool isZipper = (st.mode == BridgeMode::Zipper);
        if (ui.RadioButton("Zipper", isZipper)) {
            if (st.mode != BridgeMode::Zipper) {
                st.mode = BridgeMode::Zipper;
                st.statusMsg.clear();
                st.InvalidateRenderCache();
            }
        }
        ui.Tooltip("Bridge matching edges and optionally follow compatible boundaries.");
        ui.SameLine();
        if (ui.RadioButton("Patch", !isZipper)) {
            if (st.mode != BridgeMode::Patch) {
                st.mode = BridgeMode::Patch;
                st.statusMsg.clear();
                st.InvalidateRenderCache();
            }
        }
        ui.Tooltip("Fair and remesh a complete patch between two closed boundary loops.");
        ui.Spacing();

        if (st.mode == BridgeMode::Zipper) {
            bool expand = st.expandToConnected;
            if (ui.Checkbox("Expand to Connected", expand)) {
                st.expandToConnected = expand;
                st.statusMsg.clear();
                st.InvalidateRenderCache();
            }
            ui.Tooltip("On: follow connected boundary edges. Off: bridge selected edge pairs only.");
            ui.Spacing();
        }

        const bool canBridge = st.CanBridge();
        if (!canBridge) ui.BeginDisabled(true);
        if (ui.Button("Bridge", -1.0f, 0.0f))
            st.DoBridge(toolHost);
        if (!canBridge) ui.EndDisabled();
        ui.Spacing();

        if (!st.statusMsg.empty())
            ui.Text(st.statusMsg.c_str());

        return true;
    };

    return registry.RegisterTool(host, std::move(spec), outError);
}

} // namespace clay::mesh_modeling::m1
