#include "SelectTool.h"

#include "MeshTopologyUtil.h"
#include "SelectionCommands.h"
#include "SelectionStateUtil.h"

#include <algorithm>
#include <cmath>
#include <queue>
#include <set>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace clay::selection_tools {

using clay::ext::Color4;
using clay::ext::Curves;
using clay::ext::HotkeyHintSpec;
using clay::ext::HostContext;
using clay::ext::Json;
using clay::ext::Mat4;
using clay::ext::MeshEdit;
using clay::ext::OverlayDrawer;
using clay::ext::Scene;
using clay::ext::Selection;
using clay::ext::SelectionPickHit;
using clay::ext::ToolHost;
using clay::ext::ToolsRegistry;
using clay::ext::Vec2;
using clay::ext::Vec3;
using clay::ext::ViewportToolSpec;

namespace {

constexpr const char* kMarqueeChannel = "selection.marquee";
constexpr float kDragThresholdPx = 4.0f;

struct SelectToolState {
    bool isDragging = false;
    bool didDrag = false;
    bool cullBackfaces = false;
    Vec2 startScreen{};
    Vec2 currentScreen{};
    ClayViewportCamera gestureCamera{};
    bool hasGestureCamera = false;
    SelectionSnapshotData clickAnchor;
    bool hasClickAnchor = false;

    void Reset() noexcept {
        isDragging = false;
        didDrag = false;
        hasGestureCamera = false;
        clickAnchor = {};
        hasClickAnchor = false;
    }
};

bool IsActiveObjectMesh(const HostContext& host, const Selection& selection) {
    if (!selection)
        return false;
    const std::string activeObj = selection.ActiveObject();
    if (activeObj.empty())
        return false;
    const Scene scene(host);
    if (!scene)
        return false;
    const auto rev = scene.GetPrimRevision(nullptr, activeObj.c_str());
    return rev.Ok() && rev.Value().isMesh;
}

bool ResolveRespectBackface(const ToolHost& toolHost) noexcept {
    ClayViewportPresentationState pres{};
    if (toolHost.GetViewportPresentationState(pres))
        return pres.wireframe == CLAY_FALSE;
    return true;
}

bool LoadActiveMeshTopology(const HostContext& host,
                            const std::string& activeObj,
                            MeshTopologyCache& outTopo) {
    const MeshEdit meshEdit(host);
    if (!meshEdit || activeObj.empty())
        return false;
    auto sess = meshEdit.BeginEdit(
        activeObj.c_str(), "SelectDoubleClickTopology",
        CLAY_MESH_EDIT_INTENT_GENERIC, CLAY_MESH_RENDER_NONE);
    if (!sess || !sess.Value())
        return false;
    const bool loaded = outTopo.Load(sess.Value());
    sess->Cancel();
    return loaded && outTopo.IsValid();
}

bool DenseEdgesShareVertex(const MeshTopologyCache& topo, int a, int b) noexcept {
    const auto av = topo.EdgeVerticesDense(a);
    const auto bv = topo.EdgeVerticesDense(b);
    if (!av || !bv) return false;
    return av->first == bv->first || av->first == bv->second ||
           av->second == bv->first || av->second == bv->second;
}

bool OrderedEdgesFormClosedChain(const MeshTopologyCache& topo,
                                 const std::vector<int>& orderedEdges) noexcept {
    return orderedEdges.size() >= 3u &&
           DenseEdgesShareVertex(topo, orderedEdges.front(), orderedEdges.back());
}

std::vector<int> CircularEdgeSegment(const std::vector<int>& orderedEdges,
                                     size_t from,
                                     size_t to) {
    std::vector<int> result;
    if (orderedEdges.empty() || from >= orderedEdges.size() || to >= orderedEdges.size())
        return result;

    size_t current = from;
    while (true) {
        result.push_back(orderedEdges[current]);
        if (current == to)
            break;
        current = (current + 1u) % orderedEdges.size();
    }
    return result;
}

std::vector<int> ShortestSegmentToSelectedEdge(const MeshTopologyCache& topo,
                                               const std::vector<int>& orderedEdges,
                                               int clickedEdge,
                                               const std::set<int>& selectedEdges) {
    const auto clickedIt = std::find(orderedEdges.begin(), orderedEdges.end(), clickedEdge);
    if (clickedIt == orderedEdges.end())
        return {};

    const size_t clickedIndex = static_cast<size_t>(clickedIt - orderedEdges.begin());
    const bool closed = OrderedEdgesFormClosedChain(topo, orderedEdges);
    std::vector<int> best;

    for (int selectedEdge : selectedEdges) {
        if (selectedEdge == clickedEdge)
            continue;
        const auto selectedIt = std::find(orderedEdges.begin(), orderedEdges.end(), selectedEdge);
        if (selectedIt == orderedEdges.end())
            continue;

        const size_t selectedIndex = static_cast<size_t>(selectedIt - orderedEdges.begin());
        std::vector<int> segment;
        if (!closed) {
            const size_t first = std::min(clickedIndex, selectedIndex);
            const size_t last = std::max(clickedIndex, selectedIndex);
            segment.assign(
                orderedEdges.begin() + static_cast<std::ptrdiff_t>(first),
                orderedEdges.begin() + static_cast<std::ptrdiff_t>(last + 1u));
        } else {
            std::vector<int> forward = CircularEdgeSegment(orderedEdges, clickedIndex, selectedIndex);
            std::vector<int> backward = CircularEdgeSegment(orderedEdges, selectedIndex, clickedIndex);
            std::reverse(backward.begin(), backward.end());
            segment = forward.size() <= backward.size()
                ? std::move(forward)
                : std::move(backward);
        }

        if (!segment.empty() && (best.empty() || segment.size() < best.size()))
            best = std::move(segment);
    }

    return best;
}

bool IsForwardEndpointConnection(const MeshTopologyCache& topo,
                                 const std::set<int>& selectedEdges,
                                 int selectedEdge,
                                 int connectingEdge,
                                 int joint) noexcept {
    const auto incident = topo.VertexEdgesDense(joint);
    const auto selectedIncidentCount = std::count_if(
        incident.begin(), incident.end(),
        [&](int edge) { return selectedEdges.count(edge) > 0u; });
    if (selectedIncidentCount != 1)
        return false;

    const auto selected = topo.EdgeVerticesDense(selectedEdge);
    const auto connecting = topo.EdgeVerticesDense(connectingEdge);
    if (!selected || !connecting)
        return false;

    const int before = (selected->first == joint) ? selected->second : selected->first;
    const int after = (connecting->first == joint) ? connecting->second : connecting->first;
    Vec3 a, b, c;
    if (!topo.TryVertexPosition(before, a) ||
        !topo.TryVertexPosition(joint, b) ||
        !topo.TryVertexPosition(after, c)) {
        return false;
    }

    const Vec3 incoming = b - a;
    const Vec3 outgoing = c - b;
    const float inLenSq = incoming.LengthSq();
    const float outLenSq = outgoing.LengthSq();
    if (inLenSq <= 1e-12f || outLenSq <= 1e-12f)
        return false;

    const float dot = incoming.Dot(outgoing);
    // A 60-degree cone admits forward bends while keeping side clicks distinct.
    return dot > 0.0f && (dot * dot) >= (0.25f * inLenSq * outLenSq);
}

std::vector<int> ShortestConnectedEdgePath(const MeshTopologyCache& topo,
                                           int clickedEdge,
                                           const std::set<int>& selectedEdges,
                                           bool requireForwardEndpoint) {
    std::unordered_map<int, int> parent;
    parent[clickedEdge] = kNoDenseIndex;
    std::queue<int> pending;
    pending.push(clickedEdge);

    while (!pending.empty()) {
        const size_t layerSize = pending.size();
        bool reachedSelection = false;
        for (size_t i = 0; i < layerSize; ++i) {
            const int edge = pending.front();
            pending.pop();
            const auto vertices = topo.EdgeVerticesDense(edge);
            if (!vertices)
                continue;
            for (int joint : {vertices->first, vertices->second}) {
                for (int neighbor : topo.VertexEdgesDense(joint)) {
                    if (neighbor == clickedEdge || neighbor == edge)
                        continue;
                    if (selectedEdges.count(neighbor) > 0u) {
                        reachedSelection = true;
                        if (requireForwardEndpoint &&
                            !IsForwardEndpointConnection(topo, selectedEdges, neighbor, edge, joint)) {
                            continue;
                        }
                        std::vector<int> path{neighbor};
                        for (int current = edge; current != kNoDenseIndex; current = parent.at(current))
                            path.push_back(current);
                        return path;
                    }
                    if (parent.emplace(neighbor, edge).second)
                        pending.push(neighbor);
                }
            }
        }
        // Never take a longer detour around the selection just to reach a forward endpoint.
        if (reachedSelection)
            return {};
    }

    return {};
}

bool FaceShellHasSelectedFaceOtherThanClicked(const MeshTopologyCache& topo,
                                              int clickedDenseFace,
                                              const std::set<int>& selectedDenseFaces) {
    if (clickedDenseFace < 0 || selectedDenseFaces.empty())
        return false;

    std::vector<uint8_t> visited(topo.FaceCount(), 0u);
    if (static_cast<size_t>(clickedDenseFace) >= visited.size())
        return false;

    std::vector<int> queue;
    queue.reserve(topo.FaceCount());
    visited[static_cast<size_t>(clickedDenseFace)] = 1u;
    queue.push_back(clickedDenseFace);

    for (size_t head = 0u; head < queue.size(); ++head) {
        const int face = queue[head];
        for (int vertex : topo.FaceVerticesDense(face)) {
            for (int adjacentFace : topo.VertexFacesDense(vertex)) {
                if (adjacentFace < 0 ||
                    static_cast<size_t>(adjacentFace) >= visited.size() ||
                    visited[static_cast<size_t>(adjacentFace)]) {
                    continue;
                }
                visited[static_cast<size_t>(adjacentFace)] = 1u;
                if (adjacentFace != clickedDenseFace &&
                    selectedDenseFaces.count(adjacentFace) > 0u) {
                    return true;
                }
                queue.push_back(adjacentFace);
            }
        }
    }
    return false;
}

int SharedDenseFaceEdge(const MeshTopologyCache& topo, int faceA, int faceB) noexcept {
    for (int edgeA : topo.FaceEdgesDense(faceA)) {
        for (int edgeB : topo.FaceEdgesDense(faceB)) {
            if (edgeA == edgeB)
                return edgeA;
        }
    }
    return kNoDenseIndex;
}

template <typename Fn>
void VisitVertexNeighbors(const MeshTopologyCache& topo, int denseVertex, Fn&& fn) {
    for (int edge : topo.VertexEdgesDense(denseVertex)) {
        const auto ends = topo.EdgeVerticesDense(edge);
        if (!ends) continue;
        const int other = (ends->first == denseVertex) ? ends->second : ends->first;
        if (other >= 0 && other != denseVertex)
            fn(other);
    }
}

void CommitObjectSelection(const Selection& selection,
                           const ToolHost& toolHost,
                           const std::vector<std::string>& pickedPaths,
                           const SelectionBehavior& behavior) {
    const SelectionSnapshotData before = CaptureSelectionSnapshot(selection);
    std::vector<std::string> next;
    std::string nextActive;

    auto dedupeAppend = [](std::vector<std::string>& dst,
                           std::unordered_set<std::string>& present,
                           const std::vector<std::string>& items) {
        for (const auto& p : items) {
            if (!p.empty() && present.insert(p).second)
                dst.push_back(p);
        }
    };

    if (behavior.IsReplace()) {
        std::unordered_set<std::string> present;
        dedupeAppend(next, present, pickedPaths);
        if (!next.empty())
            nextActive = next.back();
    } else {
        const std::vector<std::string>& baseOrder =
            !before.selectedObjectOrder.empty()
                ? before.selectedObjectOrder
                : before.selectedObjects;
        std::unordered_set<std::string> present;
        dedupeAppend(next, present, baseOrder);

        if (behavior.add) {
            dedupeAppend(next, present, pickedPaths);
            if (!next.empty())
                nextActive = next.back();
        } else if (behavior.subtract) {
            std::unordered_set<std::string> toRemove(pickedPaths.begin(), pickedPaths.end());
            next.erase(
                std::remove_if(next.begin(), next.end(),
                               [&](const std::string& p) { return toRemove.count(p) > 0u; }),
                next.end());
            if (!next.empty())
                nextActive = next.back();
        } else if (behavior.invert) {
            for (const auto& p : pickedPaths) {
                if (p.empty())
                    continue;
                auto it = std::find(next.begin(), next.end(), p);
                if (it != next.end()) {
                    next.erase(it);
                } else {
                    next.push_back(p);
                }
            }
            if (!next.empty())
                nextActive = next.back();
        }
    }

    Json args = Json::Object({
        {"ids", StringArrayToJson(next)},
    });
    if (!nextActive.empty())
        args.Set("activeId", nextActive);
    std::string ignoredResult, ignoredError;
    toolHost.ExecuteCommandJson("selection.setObjects", args.Dump().c_str(), &ignoredResult, &ignoredError);
}

void CommitComponentSelection(const HostContext& host,
                              const ToolHost& toolHost,
                              const Selection& selection,
                              const std::string& activeObj,
                              ClaySelectionMode mode,
                              const std::vector<uint32_t>& pickedIds,
                              const SelectionBehavior& behavior) {
    const Curves curves(host);
    if (mode == CLAY_SELECT_VERTEX && IsCurvePrim(curves, activeObj)) {
        clay::ext::SelectionSnapshot snap = selection.CaptureSnapshot();
        const std::vector<uint32_t> current =
            selection.SelectedComponents(CLAY_SELECT_VERTEX, activeObj.c_str());
        const std::vector<uint32_t> finalIds =
            ApplyComponentOperation(current, pickedIds, behavior);
        selection.SetSelectedComponents(
            CLAY_SELECT_VERTEX, finalIds, CLAY_SEL_OP_REPLACE, activeObj.c_str());
        if (snap.Valid()) {
            selection.CommitSelectionChange(snap, "Select");
            snap.Release();
        }
        return;
    }

    const std::vector<uint32_t> current =
        selection.SelectedComponents(mode, activeObj.c_str());
    const Json args = BuildSetComponentsArgsJson(current, pickedIds, activeObj, mode, behavior);
    std::string ignoredResult, ignoredError;
    toolHost.ExecuteCommandJson("selection.setComponents", args.Dump().c_str(), &ignoredResult, &ignoredError);
}

void ExecuteFaceFloodCommand(const Selection& selection,
                             const ToolHost& toolHost,
                             const std::string& activeObj,
                             uint32_t seedFaceId,
                             const char* operation) {
    const std::vector<uint32_t> baseIds =
        selection.SelectedComponents(CLAY_SELECT_FACE, activeObj.c_str());
    Json args = Json::Object({
        {"meshId", activeObj},
        {"componentType", "face"},
        {"seedIds", Json::Array({static_cast<int64_t>(seedFaceId)})},
        {"operation", operation},
        {"baseIds", UInt32ArrayToJson(baseIds)},
    });
    std::string ignoredResult, ignoredError;
    toolHost.ExecuteCommandJson("selection.flood", args.Dump().c_str(), &ignoredResult, &ignoredError);
}

void HandleSelectDoubleClick(const HostContext& host,
                             const SelectToolState& state,
                             const ClayToolPointerEvent& ev,
                             const ToolHost& toolHost) {
    const Selection selection(host);
    const Scene scene(host);
    const Curves curves(host);
    if (!selection)
        return;

    const ClaySelectionMode mode = NormalizePrimarySelectionMode(selection.Mode());
    if (mode == CLAY_SELECT_OBJECT)
        return;

    const std::string activeObj = selection.ActiveObject();
    if (activeObj.empty())
        return;

    const SelectionBehavior behavior = SelectionBehavior::FromModifiers(ev.modifiers);
    const bool shift = (ev.modifiers & CLAY_MOD_SHIFT) != 0u;

    if (mode == CLAY_SELECT_VERTEX && IsCurvePrim(curves, activeObj)) {
        uint32_t cvId = 0;
        if (PickCurveControlPointAt(scene, curves, activeObj, ev.camera,
                                    Vec2(ev.viewport_pos), 14.0f, cvId)) {
            if (auto data = curves.ReadBasisCurves(nullptr, activeObj.c_str())) {
                std::vector<uint32_t> allIds;
                allIds.reserve(data->points.size());
                for (uint32_t i = 0; i < static_cast<uint32_t>(data->points.size()); ++i)
                    allIds.push_back(i);
                CommitComponentSelection(host, toolHost, selection, activeObj, mode, allIds, behavior);
            }
        }
        return;
    }

    const bool respectBackface = ResolveRespectBackface(toolHost);
    SelectionPickHit hit;
    if (!selection.PickPointEx(ev.camera, ev.screen_pos.x, ev.screen_pos.y,
                               PickMaskForMode(mode), hit, respectBackface,
                               state.cullBackfaces) ||
        !hit.hit || hit.elementId == CLAY_INVALID_INDEX ||
        (!hit.primPath.empty() && hit.primPath != activeObj)) {
        return;
    }

    MeshTopologyCache topo;
    if (!LoadActiveMeshTopology(host, activeObj, topo))
        return;

    const bool anchorValid =
        state.hasClickAnchor &&
        NormalizePrimarySelectionMode(state.clickAnchor.mode) == mode &&
        state.clickAnchor.activeObject == activeObj;

    auto toStableIds = [&](const std::vector<int>& denseIndices) {
        std::vector<uint32_t> stable;
        stable.reserve(denseIndices.size());
        for (int idx : denseIndices) {
            const uint32_t id =
                (mode == CLAY_SELECT_FACE) ? topo.FaceIdAt(idx)
                : (mode == CLAY_SELECT_EDGE) ? topo.EdgeIdAt(idx)
                                             : topo.VertexIdAt(idx);
            if (id != CLAY_INVALID_INDEX)
                stable.push_back(id);
        }
        return stable;
    };

    if (shift) {
        SelectionBehavior addBehavior;
        addBehavior.add = true;

        if (mode == CLAY_SELECT_FACE) {
            const auto denseClickedFace = topo.DenseFace(hit.elementId);
            if (!denseClickedFace)
                return;

            const std::vector<uint32_t> liveFaceIds =
                selection.SelectedComponents(CLAY_SELECT_FACE, activeObj.c_str());
            const std::vector<uint32_t>& sourceFaceIds =
                anchorValid ? state.clickAnchor.selectedFaces : liveFaceIds;
            std::set<int> selFaces;
            for (uint32_t fid : sourceFaceIds) {
                if (auto df = topo.DenseFace(fid))
                    selFaces.insert(*df);
            }

            if (!FaceShellHasSelectedFaceOtherThanClicked(topo, *denseClickedFace, selFaces)) {
                ExecuteFaceFloodCommand(selection, toolHost, activeObj, hit.elementId, "add");
                return;
            }

            std::vector<int> pickedDense;
            if (!selFaces.empty()) {
                int adjSelected = kNoDenseIndex;
                for (int n : topo.AdjacentFacesDense(*denseClickedFace)) {
                    if (selFaces.count(n) > 0u) {
                        adjSelected = n;
                        break;
                    }
                }
                if (adjSelected != kNoDenseIndex) {
                    const int sharedEdge = SharedDenseFaceEdge(topo, *denseClickedFace, adjSelected);
                    if (sharedEdge != kNoDenseIndex)
                        pickedDense = topo.ComputeFaceLoop(*denseClickedFace, sharedEdge);
                }

                if (pickedDense.empty()) {
                    std::unordered_map<int, int> parent;
                    parent[*denseClickedFace] = kNoDenseIndex;
                    std::queue<int> q;
                    q.push(*denseClickedFace);
                    int foundFace = kNoDenseIndex;
                    while (!q.empty() && foundFace == kNoDenseIndex) {
                        const int fi = q.front();
                        q.pop();
                        if (fi != *denseClickedFace && selFaces.count(fi) > 0u) {
                            foundFace = fi;
                            break;
                        }
                        for (int n : topo.AdjacentFacesDense(fi)) {
                            if (parent.emplace(n, fi).second)
                                q.push(n);
                        }
                    }
                    if (foundFace != kNoDenseIndex) {
                        for (int fi = foundFace; fi != kNoDenseIndex; fi = parent.at(fi))
                            pickedDense.push_back(fi);
                    }
                }
            }

            if (pickedDense.empty()) {
                Vec3 localHit = hit.point;
                if (scene) {
                    if (auto w = scene.GetWorldMatrix(nullptr, activeObj.c_str())) {
                        Mat4 inv;
                        if (w->TryInverse(inv))
                            localHit = inv.TransformPoint(hit.point);
                    }
                }
                const int dirEdge = topo.ClosestFaceEdge(*denseClickedFace, localHit);
                if (dirEdge != kNoDenseIndex)
                    pickedDense = topo.ComputeFaceLoop(*denseClickedFace, dirEdge);
            }

            if (!pickedDense.empty()) {
                CommitComponentSelection(
                    host, toolHost, selection, activeObj, mode, toStableIds(pickedDense), addBehavior);
            }
            return;
        }

        if (mode == CLAY_SELECT_EDGE) {
            const auto denseClickedEdge = topo.DenseEdge(hit.elementId);
            if (!denseClickedEdge)
                return;

            const std::vector<uint32_t> liveEdgeIds =
                selection.SelectedComponents(CLAY_SELECT_EDGE, activeObj.c_str());
            const std::vector<uint32_t>& sourceEdgeIds =
                anchorValid ? state.clickAnchor.selectedEdges : liveEdgeIds;
            std::set<int> selEdges;
            for (uint32_t eid : sourceEdgeIds) {
                if (auto de = topo.DenseEdge(eid))
                    selEdges.insert(*de);
            }

            const std::vector<int> loop = topo.ComputeEdgeLoop(*denseClickedEdge);
            std::vector<int> pickedDense;

            if (!selEdges.empty()) {
                bool hasCompleteLoop = false;
                std::set<int> checked;
                for (int seed : selEdges) {
                    if (checked.count(seed) > 0u)
                        continue;
                    const std::vector<int> selectedLoop = topo.ComputeEdgeLoop(seed);
                    checked.insert(selectedLoop.begin(), selectedLoop.end());
                    if (selectedLoop.size() > 1u &&
                        std::all_of(selectedLoop.begin(), selectedLoop.end(),
                                    [&](int edge) { return selEdges.count(edge) > 0u; })) {
                        hasCompleteLoop = true;
                        break;
                    }
                }

                if (!hasCompleteLoop) {
                    pickedDense = ShortestSegmentToSelectedEdge(
                        topo, loop, *denseClickedEdge, selEdges);
                }

                if (pickedDense.empty()) {
                    pickedDense = ShortestConnectedEdgePath(
                        topo, *denseClickedEdge, selEdges, hasCompleteLoop);
                }
            }

            if (pickedDense.empty())
                pickedDense = loop;

            if (!pickedDense.empty()) {
                CommitComponentSelection(
                    host, toolHost, selection, activeObj, mode, toStableIds(pickedDense), addBehavior);
            }
            return;
        }

        if (mode == CLAY_SELECT_VERTEX) {
            const auto denseClickedVert = topo.DenseVertex(hit.elementId);
            if (!denseClickedVert)
                return;

            const std::vector<uint32_t> liveVertIds =
                selection.SelectedComponents(CLAY_SELECT_VERTEX, activeObj.c_str());
            const std::vector<uint32_t>& sourceVertIds =
                anchorValid ? state.clickAnchor.selectedVertices : liveVertIds;
            std::set<int> selVerts;
            for (uint32_t vid : sourceVertIds) {
                if (auto dv = topo.DenseVertex(vid))
                    selVerts.insert(*dv);
            }

            std::vector<int> pickedDense;
            if (!selVerts.empty()) {
                int adjSelected = kNoDenseIndex;
                VisitVertexNeighbors(topo, *denseClickedVert, [&](int n) {
                    if (adjSelected == kNoDenseIndex && selVerts.count(n) > 0u)
                        adjSelected = n;
                });
                if (adjSelected != kNoDenseIndex) {
                    pickedDense = topo.ComputeVertexLoopFromEdge(adjSelected, *denseClickedVert);
                } else {
                    std::unordered_map<int, int> parent;
                    parent[*denseClickedVert] = kNoDenseIndex;
                    std::queue<int> q;
                    q.push(*denseClickedVert);
                    int foundVert = kNoDenseIndex;
                    while (!q.empty() && foundVert == kNoDenseIndex) {
                        const int v = q.front();
                        q.pop();
                        if (v != *denseClickedVert && selVerts.count(v) > 0u) {
                            foundVert = v;
                            break;
                        }
                        VisitVertexNeighbors(topo, v, [&](int n) {
                            if (parent.emplace(n, v).second)
                                q.push(n);
                        });
                    }
                    if (foundVert != kNoDenseIndex) {
                        for (int v = foundVert; v != kNoDenseIndex; v = parent.at(v))
                            pickedDense.push_back(v);
                    }
                }
            }

            if (pickedDense.empty())
                pickedDense = topo.ComputeVertexLoop(*denseClickedVert);

            if (!pickedDense.empty()) {
                CommitComponentSelection(
                    host, toolHost, selection, activeObj, mode, toStableIds(pickedDense), addBehavior);
            }
            return;
        }
        return;
    }

    // Plain / Ctrl double-click (not Shift):
    if (mode == CLAY_SELECT_FACE) {
        const char* op = behavior.subtract ? "subtract"
            : behavior.add ? "add"
            : behavior.invert ? "toggle" : "replace";
        ExecuteFaceFloodCommand(selection, toolHost, activeObj, hit.elementId, op);
        return;
    }

    if (mode == CLAY_SELECT_EDGE) {
        const auto denseClickedEdge = topo.DenseEdge(hit.elementId);
        if (!denseClickedEdge)
            return;
        const std::vector<int> loop = topo.ComputeEdgeLoop(*denseClickedEdge);
        if (!loop.empty()) {
            CommitComponentSelection(
                host, toolHost, selection, activeObj, mode, toStableIds(loop), behavior);
        }
        return;
    }

    if (mode == CLAY_SELECT_VERTEX) {
        const auto denseClickedVert = topo.DenseVertex(hit.elementId);
        if (!denseClickedVert)
            return;
        const std::vector<int> loop = topo.ComputeVertexLoop(*denseClickedVert);
        if (!loop.empty()) {
            CommitComponentSelection(
                host, toolHost, selection, activeObj, mode, toStableIds(loop), behavior);
        }
    }
}

void HandleSelectClick(const HostContext& host,
                       const SelectToolState& state,
                       const ClayToolPointerEvent& ev,
                       const ToolHost& toolHost) {
    const Selection selection(host);
    const Scene scene(host);
    const Curves curves(host);
    if (!selection) return;

    const ClaySelectionMode mode = NormalizePrimarySelectionMode(selection.Mode());
    const SelectionBehavior behavior = SelectionBehavior::FromModifiers(ev.modifiers);

    if (mode == CLAY_SELECT_OBJECT) {
        SelectionPickHit hit;
        if (selection.PickPoint(ev.camera, ev.screen_pos.x, ev.screen_pos.y,
                                CLAY_PICK_MASK_OBJECTS, hit) &&
            hit.hit && !hit.primPath.empty()) {
            if (!hit.subId.empty()) {
                const ClaySelectionOp subOp = behavior.subtract
                    ? CLAY_SEL_OP_REMOVE
                    : (behavior.invert ? CLAY_SEL_OP_TOGGLE
                                       : (behavior.add ? CLAY_SEL_OP_ADD : CLAY_SEL_OP_REPLACE));
                clay::ext::SelectionSnapshot snap = selection.CaptureSnapshot();
                if (selection.SetSubSelection(hit.primPath.c_str(), hit.subId.c_str(), subOp)) {
                    if (snap.Valid()) {
                        selection.CommitSelectionChange(snap, "Select");
                        snap.Release();
                    }
                    return;
                }
            }
            CommitObjectSelection(selection, toolHost, {hit.primPath}, behavior);
            if (!behavior.subtract && !behavior.invert) {
                (void)selection.SetSubSelection(hit.primPath.c_str(), nullptr, CLAY_SEL_OP_REPLACE);
            }
        } else if (behavior.IsReplace()) {
            std::string ignoredResult, ignoredError;
            toolHost.ExecuteCommandJson("selection.clear", "{}", &ignoredResult, &ignoredError);
        }
        return;
    }

    const std::string activeObj = selection.ActiveObject();
    if (activeObj.empty()) return;

    if (mode == CLAY_SELECT_VERTEX && IsCurvePrim(curves, activeObj)) {
        uint32_t cvId = 0;
        if (PickCurveControlPointAt(scene, curves, activeObj, ev.camera,
                                    Vec2(ev.viewport_pos), 14.0f, cvId)) {
            CommitComponentSelection(host, toolHost, selection, activeObj, mode, {cvId}, behavior);
        } else if (behavior.IsReplace()) {
            CommitComponentSelection(host, toolHost, selection, activeObj, mode, {}, behavior);
        }
        return;
    }

    const bool respectBackface = ResolveRespectBackface(toolHost);
    SelectionPickHit hit;
    if (selection.PickPointEx(ev.camera, ev.screen_pos.x, ev.screen_pos.y,
                              PickMaskForMode(mode), hit, respectBackface,
                              state.cullBackfaces) &&
        hit.hit && hit.elementId != CLAY_INVALID_INDEX &&
        (hit.primPath.empty() || hit.primPath == activeObj)) {
        CommitComponentSelection(host, toolHost, selection, activeObj, mode, {hit.elementId}, behavior);
    } else if (behavior.IsReplace()) {
        CommitComponentSelection(host, toolHost, selection, activeObj, mode, {}, behavior);
    }
}

void HandleMarqueeSelect(const HostContext& host,
                         const SelectToolState& state,
                         const ClayToolPointerEvent& ev,
                         const ToolHost& toolHost) {
    const Selection selection(host);
    const Scene scene(host);
    const Curves curves(host);
    if (!selection) return;

    const ClaySelectionMode mode = NormalizePrimarySelectionMode(selection.Mode());
    const SelectionBehavior behavior = SelectionBehavior::FromModifiers(ev.modifiers);

    const Vec2 minScreen{
        std::min(state.startScreen.x, state.currentScreen.x),
        std::min(state.startScreen.y, state.currentScreen.y),
    };
    const Vec2 maxScreen{
        std::max(state.startScreen.x, state.currentScreen.x),
        std::max(state.startScreen.y, state.currentScreen.y),
    };

    if (mode == CLAY_SELECT_OBJECT) {
        const std::vector<SelectionPickHit> hits =
            selection.PickMarquee(ev.camera, minScreen, maxScreen, CLAY_PICK_MASK_OBJECTS);
        std::unordered_set<std::string> seenPaths;
        std::vector<std::string> paths;
        paths.reserve(hits.size());
        for (const auto& h : hits) {
            if (h.hit && !h.primPath.empty() && seenPaths.insert(h.primPath).second)
                paths.push_back(h.primPath);
        }
        if (!paths.empty() || behavior.IsReplace()) {
            CommitObjectSelection(selection, toolHost, paths, behavior);
        }
        return;
    }

    const std::string activeObj = selection.ActiveObject();
    if (activeObj.empty()) return;

    std::vector<uint32_t> pickedIds;
    if (mode == CLAY_SELECT_VERTEX && IsCurvePrim(curves, activeObj)) {
        const ScreenRect localRect{
            minScreen.x - ev.camera.viewport_x,
            minScreen.y - ev.camera.viewport_y,
            maxScreen.x - minScreen.x,
            maxScreen.y - minScreen.y,
        };
        pickedIds = PickCurveControlPointsInRect(scene, curves, activeObj, ev.camera, localRect);
    } else {
        const ClayPickOcclusionMode occlusion = state.cullBackfaces
            ? CLAY_PICK_OCCLUSION_CULL_BACKFACES
            : CLAY_PICK_OCCLUSION_FRONT_ONLY;
        const std::vector<SelectionPickHit> hits =
            selection.PickMarquee(ev.camera, minScreen, maxScreen, PickMaskForMode(mode), occlusion);
        std::set<uint32_t> uniqueIds;
        for (const auto& h : hits) {
            if (!h.hit || h.elementId == CLAY_INVALID_INDEX) continue;
            if (!h.primPath.empty() && h.primPath != activeObj) continue;
            uniqueIds.insert(h.elementId);
        }
        pickedIds.assign(uniqueIds.begin(), uniqueIds.end());
    }

    if (!pickedIds.empty() || behavior.IsReplace()) {
        CommitComponentSelection(host, toolHost, selection, activeObj, mode, pickedIds, behavior);
    }
}

void UpdateSelectHover(const HostContext& host,
                       const SelectToolState& state,
                       const ClayToolPointerEvent& ev,
                       const ToolHost& toolHost) {
    const Selection selection(host);
    const Scene scene(host);
    const Curves curves(host);
    if (!selection) return;

    const ClaySelectionMode mode = NormalizePrimarySelectionMode(selection.Mode());
    if (mode == CLAY_SELECT_OBJECT) {
        selection.ClearHover();
        return;
    }

    const std::string activeObj = selection.ActiveObject();
    if (activeObj.empty()) {
        selection.ClearHover();
        return;
    }

    if (mode == CLAY_SELECT_VERTEX && IsCurvePrim(curves, activeObj)) {
        uint32_t cvId = 0;
        if (PickCurveControlPointAt(scene, curves, activeObj, ev.camera,
                                    Vec2(ev.viewport_pos), 14.0f, cvId)) {
            selection.SetHoverComponent(CLAY_SELECT_VERTEX, cvId, activeObj.c_str());
        } else {
            selection.ClearHover();
        }
        return;
    }

    const bool respectBackface = ResolveRespectBackface(toolHost);
    SelectionPickHit hit;
    if (selection.PickPointEx(ev.camera, ev.screen_pos.x, ev.screen_pos.y,
                              PickMaskForMode(mode), hit, respectBackface,
                              state.cullBackfaces) &&
        hit.hit && hit.elementId != CLAY_INVALID_INDEX &&
        (hit.primPath.empty() || hit.primPath == activeObj)) {
        selection.SetHoverComponent(mode, hit.elementId, activeObj.c_str());
    } else {
        selection.ClearHover();
    }
}

} // namespace

bool RegisterSelectTool(const HostContext& host,
                        ToolsRegistry& toolsRegistry,
                        std::string& error) {
    ViewportToolSpec<SelectToolState> spec;
    spec.toolId = "select";
    spec.displayName = "Select";
    spec.category = "Selection";
    spec.domainId = "scene3d";
    spec.order = 0;
    spec.flags = 0u;
    spec.contextualHelpBody =
        "Click to pick objects or components, double-click for loop or shell selection, "
        "or drag a marquee box. Shift adds, Ctrl removes, Ctrl+Shift toggles, and enable "
        "Backface Culling in component mode to ignore mesh elements facing away from the camera.";

    spec.onActivate = [](SelectToolState& state, const ToolHost& toolHost) {
        state.Reset();
        bool savedCull = false;
        if (toolHost.ReadPreferenceBool("tools.select.options.cullBackfaces.value", savedCull)) {
            state.cullBackfaces = savedCull;
        }
        toolHost.SetWantsPointerCapture(false);
        ClayViewportPresentationState pres{};
        if (toolHost.GetViewportPresentationState(pres))
            UpdateLastActiveViewportCamera(pres.camera);
    };

    spec.onDeactivate = [host](SelectToolState& state, const ToolHost& toolHost) {
        state.Reset();
        toolHost.SetWantsPointerCapture(false);
        const Selection selection(host);
        if (selection) selection.ClearHover();
    };

    spec.onCancelSelectionGesture = [host](SelectToolState& state, const ToolHost& toolHost) {
        state.Reset();
        toolHost.SetWantsPointerCapture(false);
        const Selection selection(host);
        if (selection) selection.ClearHover();
    };

    spec.onPointerDown = [host](SelectToolState& state,
                                const ClayToolPointerEvent& ev,
                                const ToolHost& toolHost) -> bool {
        if (ev.button != CLAY_MOUSE_LEFT) return false;
        UpdateLastActiveViewportCamera(ev.camera);
        if (ev.double_click != CLAY_FALSE) {
            HandleSelectDoubleClick(host, state, ev, toolHost);
            state.hasClickAnchor = false;
            state.isDragging = false;
            state.didDrag = false;
            state.hasGestureCamera = false;
            toolHost.SetWantsPointerCapture(false);
            return true;
        }

        const Selection selection(host);
        if (selection) {
            state.clickAnchor = CaptureSelectionSnapshot(selection);
            state.hasClickAnchor = true;
        } else {
            state.hasClickAnchor = false;
        }

        state.isDragging = true;
        state.didDrag = false;
        state.startScreen = Vec2(ev.screen_pos);
        state.currentScreen = Vec2(ev.screen_pos);
        state.gestureCamera = ev.camera;
        state.hasGestureCamera = true;
        toolHost.SetWantsPointerCapture(true);
        return true;
    };

    spec.onPointerMove = [host](SelectToolState& state,
                                const ClayToolPointerEvent& ev,
                                const ToolHost& toolHost) -> bool {
        UpdateLastActiveViewportCamera(ev.camera);
        if (!state.isDragging) {
            UpdateSelectHover(host, state, ev, toolHost);
            return false;
        }
        state.currentScreen = Vec2(ev.screen_pos);
        if (!state.didDrag &&
            (std::fabs(state.currentScreen.x - state.startScreen.x) > kDragThresholdPx ||
             std::fabs(state.currentScreen.y - state.startScreen.y) > kDragThresholdPx)) {
            state.didDrag = true;
        }
        return true;
    };

    spec.onPointerUp = [host](SelectToolState& state,
                              const ClayToolPointerEvent& ev,
                              const ToolHost& toolHost) -> bool {
        if (!state.isDragging) return false;
        UpdateLastActiveViewportCamera(ev.camera);
        state.currentScreen = Vec2(ev.screen_pos);
        const bool dragged = state.didDrag;
        state.isDragging = false;
        toolHost.SetWantsPointerCapture(false);

        if (dragged) {
            HandleMarqueeSelect(host, state, ev, toolHost);
        } else {
            HandleSelectClick(host, state, ev, toolHost);
        }
        state.hasGestureCamera = false;
        return true;
    };

    spec.onDrawOverlay = [](SelectToolState& state,
                            const ClayViewportCamera& camera,
                            const OverlayDrawer& drawer,
                            const ToolHost&) {
        UpdateLastActiveViewportCamera(camera);
        if (!state.isDragging || !state.didDrag || !state.hasGestureCamera)
            return;
        if (camera.viewport_id != 0u && state.gestureCamera.viewport_id != 0u &&
            camera.viewport_id != state.gestureCamera.viewport_id) {
            return;
        }

        const float vx = state.gestureCamera.viewport_x;
        const float vy = state.gestureCamera.viewport_y;
        const float x0 = std::min(state.startScreen.x, state.currentScreen.x) - vx;
        const float y0 = std::min(state.startScreen.y, state.currentScreen.y) - vy;
        const float x1 = std::max(state.startScreen.x, state.currentScreen.x) - vx;
        const float y1 = std::max(state.startScreen.y, state.currentScreen.y) - vy;

        const ClayColor4 fillRgba{0.35f, 0.65f, 1.0f, 0.18f};
        const ClayVec3 n{0.0f, 0.0f, 1.0f};
        const ClayOverlayTriangleVertex verts[6] = {
            {{x0, y0, 0.0f}, n, fillRgba},
            {{x1, y0, 0.0f}, n, fillRgba},
            {{x1, y1, 0.0f}, n, fillRgba},
            {{x0, y0, 0.0f}, n, fillRgba},
            {{x1, y1, 0.0f}, n, fillRgba},
            {{x0, y1, 0.0f}, n, fillRgba},
        };
        drawer.Triangles(kMarqueeChannel, verts, false, 0.0f, "select");

        const Color4 borderRgba{0.45f, 0.75f, 1.0f, 0.90f};
        drawer.Line(kMarqueeChannel, {x0, y0, 0.0f}, {x1, y0, 0.0f}, borderRgba, 1.5f, "select");
        drawer.Line(kMarqueeChannel, {x1, y0, 0.0f}, {x1, y1, 0.0f}, borderRgba, 1.5f, "select");
        drawer.Line(kMarqueeChannel, {x1, y1, 0.0f}, {x0, y1, 0.0f}, borderRgba, 1.5f, "select");
        drawer.Line(kMarqueeChannel, {x0, y1, 0.0f}, {x0, y0, 0.0f}, borderRgba, 1.5f, "select");
    };

    spec.collectOptions = [host](const SelectToolState& state,
                                 std::vector<clay::ext::ToolOptionValue>& options) {
        options.clear();
        const Selection selection(host);
        if (!selection)
            return;
        if (NormalizePrimarySelectionMode(selection.Mode()) == CLAY_SELECT_OBJECT)
            return;
        if (!IsActiveObjectMesh(host, selection))
            return;

        clay::ext::ToolOptionValue opt;
        opt.id = "cullBackfaces";
        opt.label = "Backface Culling";
        opt.kind = CLAY_TOOL_OPT_TOGGLE;
        opt.boolValue = state.cullBackfaces;
        opt.defaultValue = 0.0f;
        opt.enabled = true;
        opt.optionFlags = CLAY_TOOL_OPT_FLAG_HAS_DEFAULT;
        opt.tooltip = "Ignore mesh faces, edges, and vertices facing away from the camera.";
        options.push_back(std::move(opt));
    };

    spec.onOptionChanged = [](SelectToolState& state,
                              const std::string& optionId,
                              const ClayToolOptionDesc& value,
                              const ToolHost&) {
        if (optionId == "cullBackfaces") {
            state.cullBackfaces = (value.bool_value != CLAY_FALSE);
        }
    };

    spec.collectHotkeyHints = [](const SelectToolState&, std::vector<HotkeyHintSpec>& hints) {
        hints.push_back({"select.pick", {}, {}, "Pick", "Selection",
                         "Select the object or component under the cursor.", "LMB", 0});
        hints.push_back({"select.marquee", {}, {}, "Box Select", "Selection",
                         "Drag a marquee box to select multiple items.", "LMB Drag", 1});
        hints.push_back({"select.add", {}, {}, "Add", "Selection",
                         "Add picked or marquee items to the selection.", "Shift + LMB", 2});
        hints.push_back({"select.remove", {}, {}, "Remove", "Selection",
                         "Remove picked or marquee items from the selection.", "Ctrl + LMB", 3});
        hints.push_back({"select.toggle", {}, {}, "Toggle", "Selection",
                         "Invert picked or marquee items in the selection.", "Ctrl + Shift + LMB", 4});
    };

    return toolsRegistry.RegisterTool(host, std::move(spec), error);
}

} // namespace clay::selection_tools
