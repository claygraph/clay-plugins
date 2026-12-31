#include "m1/M1InternalTools.h"

#include <Eigen/Dense>
#include <Eigen/LU>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace clay::mesh_modeling::m1 {

namespace {

bool ExtractWorldAffine(const Mat4& world,
                        Eigen::Matrix3d& outLinear,
                        Eigen::Vector3d& outOrigin) {
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            outLinear(r, c) = static_cast<double>(world.m[c * 4 + r]);
    outOrigin = Eigen::Vector3d(world.m[12], world.m[13], world.m[14]);
    if (!outLinear.allFinite() || !outOrigin.allFinite())
        return false;
    const Eigen::FullPivLU<Eigen::Matrix3d> lu(outLinear);
    return lu.isInvertible();
}

std::vector<uint8_t> ComputeDenseVertexEditableMask(
    const clay::ext::MeshIndexedSnapshot& snap,
    const clay::ext::MeshEditSession& session) {
    const size_t nVerts = snap.denseVertexIds.size();
    auto visRes = session.GetVertexVisibility(snap.denseVertexIds);
    if (!visRes || visRes.Value().size() != nVerts)
        return std::vector<uint8_t>(nVerts, 1u);
    const std::vector<uint8_t>& visible = visRes.Value();

    bool anyHidden = false;
    for (uint8_t v : visible) {
        if (v == 0u) {
            anyHidden = true;
            break;
        }
    }
    if (!anyHidden)
        return std::vector<uint8_t>(nVerts, 1u);

    std::vector<uint8_t> editable = visible;
    size_t cursor = 0u;
    for (uint32_t cnt : snap.faceVertexCounts) {
        bool faceHasHidden = false;
        for (uint32_t k = 0; k < cnt; ++k) {
            const uint32_t dv = snap.faceVertexIndices[cursor + k];
            if (dv < nVerts && visible[dv] == 0u) {
                faceHasHidden = true;
                break;
            }
        }
        if (faceHasHidden) {
            for (uint32_t k = 0; k < cnt; ++k) {
                const uint32_t dv = snap.faceVertexIndices[cursor + k];
                if (dv < nVerts)
                    editable[dv] = 0u;
            }
        }
        cursor += cnt;
    }
    return editable;
}

struct RedistributePath {
    bool closed = false;
    std::vector<size_t> vertices;
    std::vector<double> distances;
    std::vector<double> offsets;
};

struct RedistributePlanResult {
    std::vector<uint32_t> vertexIds;
    std::vector<uint32_t> edgeIds;
    std::vector<Vec3> sourceLocal;
    std::vector<RedistributePath> paths;
    size_t pinnedVertexCount = 0u;
    Vec3 pivotWorld{};
};

double ComputeRedistributeLoopPhase(const RedistributePath& path) {
    const size_t count = path.vertices.size() - 1u;
    const double length = path.distances.back();
    std::vector<double> residues;
    residues.reserve(count);
    double sum = 0.0, squares = 0.0;
    for (size_t i = 0; i < count; ++i) {
        double r = path.distances[i] / length - static_cast<double>(i) / static_cast<double>(count);
        r -= std::floor(r);
        residues.push_back(r);
        sum += r;
        squares += r * r;
    }
    std::sort(residues.begin(), residues.end());
    double bestCost = (std::numeric_limits<double>::infinity)();
    double bestPhase = 0.0;
    for (double residue : residues) {
        const double mean = sum / static_cast<double>(count);
        const double phase = mean - std::floor(mean);
        const double cost = (std::max)(0.0, squares - sum * mean);
        const double tol = 1.0e-12 * static_cast<double>(count);
        if (cost < bestCost - tol || (std::abs(cost - bestCost) <= tol && phase < bestPhase)) {
            bestCost = cost;
            bestPhase = phase;
        }
        sum += 1.0;
        squares += 2.0 * residue + 1.0;
    }
    return bestPhase * length;
}

bool BuildRedistributePlan(const clay::ext::HostContext& host,
                           const std::string& meshPath,
                           const clay::ext::MeshIndexedSnapshot& snap,
                           ClaySelectionMode mode,
                           const Mat4& world,
                           RedistributePlanResult& outPlan,
                           std::string& outIssue) {
    outPlan = {};
    outIssue.clear();

    clay::ext::Selection sel(host);
    clay::ext::MeshEdit meshEdit(host);
    if (!sel || !meshEdit) {
        outIssue = "Mesh editing services unavailable.";
        return false;
    }

    Eigen::Matrix3d linear;
    Eigen::Vector3d origin;
    if (!ExtractWorldAffine(world, linear, origin)) {
        outIssue = "The mesh needs a finite, invertible transform.";
        return false;
    }

    auto sessionRes = meshEdit.BeginEdit(
        meshPath.c_str(), "InspectRedistribute",
        CLAY_MESH_EDIT_INTENT_GENERIC, CLAY_MESH_RENDER_NONE);
    if (!sessionRes) {
        outIssue = sessionRes.Message().empty()
            ? "Could not inspect target mesh."
            : ExtractReadableError(sessionRes.Message());
        return false;
    }
    clay::ext::MeshEditSession& session = sessionRes.Value();

    std::vector<uint32_t> vertices;
    std::vector<uint32_t> edges;
    if (mode == CLAY_SELECT_EDGE) {
        edges = sel.SelectedComponents(CLAY_SELECT_EDGE, meshPath.c_str());
    } else if (mode == CLAY_SELECT_VERTEX) {
        vertices = sel.SelectedComponents(CLAY_SELECT_VERTEX, meshPath.c_str());
    } else if (mode == CLAY_SELECT_FACE) {
        const auto faces = sel.SelectedComponents(CLAY_SELECT_FACE, meshPath.c_str());
        for (uint32_t fid : faces) {
            const auto corners = session.GetFaceVertices(fid);
            vertices.insert(vertices.end(), corners.begin(), corners.end());
        }
        std::sort(vertices.begin(), vertices.end());
        vertices.erase(std::unique(vertices.begin(), vertices.end()), vertices.end());
    }

    if (vertices.empty() == edges.empty()) {
        outIssue = "Select connected vertices or edge paths.";
        session.Cancel();
        return false;
    }

    const auto editableMask = ComputeDenseVertexEditableMask(snap, session);
    const auto vertMap = BuildDenseVertexMap(snap);

    std::sort(vertices.begin(), vertices.end());
    vertices.erase(std::unique(vertices.begin(), vertices.end()), vertices.end());
    std::sort(edges.begin(), edges.end());
    edges.erase(std::unique(edges.begin(), edges.end()), edges.end());

    if (!vertices.empty()) {
        for (uint32_t vid : vertices) {
            if (!vertMap.contains(vid)) {
                outIssue = "The selection contains missing vertices.";
                session.Cancel();
                return false;
            }
            bool connected = false;
            for (uint32_t eid : session.GetVertexEdges(vid)) {
                auto ev = session.GetEdgeVertices(eid);
                if (!ev)
                    continue;
                if (!std::binary_search(vertices.begin(), vertices.end(), ev.Value().a) ||
                    !std::binary_search(vertices.begin(), vertices.end(), ev.Value().b)) {
                    continue;
                }
                connected = true;
                if (ev.Value().a == vid)
                    edges.push_back(eid);
            }
            if (!connected) {
                outIssue = "Select connected vertex paths; isolated vertices cannot be redistributed.";
                session.Cancel();
                return false;
            }
        }
        std::sort(edges.begin(), edges.end());
        edges.erase(std::unique(edges.begin(), edges.end()), edges.end());
    } else {
        for (uint32_t eid : edges) {
            auto ev = session.GetEdgeVertices(eid);
            if (!ev) {
                outIssue = "The selection contains missing edges.";
                session.Cancel();
                return false;
            }
            vertices.push_back(ev.Value().a);
            vertices.push_back(ev.Value().b);
        }
        std::sort(vertices.begin(), vertices.end());
        vertices.erase(std::unique(vertices.begin(), vertices.end()), vertices.end());
    }

    if (edges.size() < 2u) {
        outIssue = "Select a path with at least three vertices.";
        session.Cancel();
        return false;
    }

    std::unordered_map<uint32_t, size_t> slots;
    slots.reserve(vertices.size());
    std::vector<Vec3> sourceLocal;
    std::vector<Eigen::Vector3d> worldPoints;
    sourceLocal.reserve(vertices.size());
    worldPoints.reserve(vertices.size());
    Eigen::Vector3d center = Eigen::Vector3d::Zero();

    for (uint32_t vid : vertices) {
        const auto it = vertMap.find(vid);
        if (it == vertMap.end()) {
            outIssue = "The selection contains invalid vertex positions.";
            session.Cancel();
            return false;
        }
        const size_t dv = static_cast<size_t>(it->second);
        if (dv >= snap.positions.size()) {
            outIssue = "The selection contains invalid vertex positions.";
            session.Cancel();
            return false;
        }
        const Vec3 lp = snap.positions[dv];
        if (!IsFiniteVec3(lp)) {
            outIssue = "The selection contains invalid vertex positions.";
            session.Cancel();
            return false;
        }
        if (dv < editableMask.size() && editableMask[dv] == 0u) {
            outIssue = "The selection includes vertices outside the editable isolation.";
            session.Cancel();
            return false;
        }
        slots.emplace(vid, sourceLocal.size());
        sourceLocal.push_back(lp);
        worldPoints.push_back(linear * Eigen::Vector3d(lp.x, lp.y, lp.z) + origin);
        center += worldPoints.back() / static_cast<double>(vertices.size());
    }

    const Vec3 pivotWorld{
        static_cast<float>(center.x()),
        static_cast<float>(center.y()),
        static_cast<float>(center.z()),
    };
    if (!IsFiniteVec3(pivotWorld)) {
        outIssue = "The mesh has invalid world positions.";
        session.Cancel();
        return false;
    }

    struct Link { size_t vertex; size_t edge; };
    std::vector<std::vector<Link>> adjacency(vertices.size());
    std::unordered_set<uint32_t> selectedEdgeSet(edges.begin(), edges.end());
    std::unordered_map<uint32_t, bool> completeFaces;
    auto isCompleteFace = [&](uint32_t fid) -> bool {
        const auto found = completeFaces.find(fid);
        if (found != completeFaces.end()) return found->second;
        const auto fEdges = session.GetFaceEdges(fid);
        bool complete = !fEdges.empty();
        for (uint32_t fe : fEdges) {
            if (!selectedEdgeSet.contains(fe)) {
                complete = false;
                break;
            }
        }
        completeFaces.emplace(fid, complete);
        return complete;
    };

    for (size_t i = 0; i < edges.size(); ++i) {
        auto ev = session.GetEdgeVertices(edges[i]);
        if (!ev) {
            outIssue = "The selection contains missing edges.";
            session.Cancel();
            return false;
        }
        const auto incFaces = session.GetEdgeFaces(edges[i]);
        if (incFaces.size() > 2u) {
            outIssue = "Select manifold edge paths.";
            session.Cancel();
            return false;
        }
        if (incFaces.size() == 2u && isCompleteFace(incFaces[0]) && isCompleteFace(incFaces[1])) {
            outIssue = "Select edge paths instead of a surface patch or grid.";
            session.Cancel();
            return false;
        }
        const size_t a = slots.at(ev.Value().a);
        const size_t b = slots.at(ev.Value().b);
        if ((worldPoints[a] - worldPoints[b]).norm() <= 0.0) {
            outIssue = "The selection contains zero-length edges.";
            session.Cancel();
            return false;
        }
        adjacency[a].push_back({b, i});
        adjacency[b].push_back({a, i});
    }
    session.Cancel();

    for (auto& links : adjacency)
        std::sort(links.begin(), links.end(), [](Link a, Link b) { return a.vertex < b.vertex; });

    size_t pinnedVertexCount = 0u;
    for (const auto& links : adjacency)
        if (links.size() != 2u) ++pinnedVertexCount;

    std::vector<bool> visited(edges.size(), false);
    std::vector<RedistributePath> paths;
    auto trace = [&](size_t start, Link first, bool closed) -> bool {
        RedistributePath path;
        path.closed = closed;
        path.vertices.push_back(start);
        path.distances.push_back(0.0);
        size_t previous = start;
        Link next = first;
        for (;;) {
            visited[next.edge] = true;
            path.vertices.push_back(next.vertex);
            const double dist = path.distances.back() + (worldPoints[previous] - worldPoints[next.vertex]).norm();
            if (!std::isfinite(dist) || dist <= path.distances.back()) {
                outIssue = "Selected edge lengths differ too much to redistribute reliably.";
                return false;
            }
            path.distances.push_back(dist);
            if (next.vertex == start || adjacency[next.vertex].size() != 2u)
                break;
            previous = next.vertex;
            const auto& links = adjacency[previous];
            next = (links[0].edge == next.edge) ? links[1] : links[0];
        }
        const double length = path.distances.back();
        const size_t intervals = path.vertices.size() - 1u;
        const double phase = closed ? ComputeRedistributeLoopPhase(path) : 0.0;
        path.offsets.resize(path.vertices.size(), 0.0);
        for (size_t i = 0; i < path.vertices.size(); ++i) {
            double offset = phase + length * static_cast<double>(i) / static_cast<double>(intervals) - path.distances[i];
            if (closed) offset -= std::floor(offset / length + 0.5) * length;
            if (std::abs(offset) <= 1.0e-12 * length) offset = 0.0;
            path.offsets[i] = offset;
        }
        paths.push_back(std::move(path));
        return true;
    };

    for (size_t i = 0; i < adjacency.size(); ++i) {
        if (adjacency[i].size() == 2u) continue;
        for (Link link : adjacency[i]) {
            if (!visited[link.edge] && !trace(i, link, false))
                return false;
        }
    }
    for (size_t i = 0; i < adjacency.size(); ++i) {
        for (Link link : adjacency[i]) {
            if (!visited[link.edge] && !trace(i, link, true))
                return false;
        }
    }

    bool movable = false;
    for (const auto& p : paths)
        movable |= (p.closed || p.vertices.size() > 2u);
    if (!movable) {
        outIssue = "Select paths with interior vertices to redistribute.";
        return false;
    }

    outPlan.vertexIds = std::move(vertices);
    outPlan.edgeIds = std::move(edges);
    outPlan.sourceLocal = std::move(sourceLocal);
    outPlan.paths = std::move(paths);
    outPlan.pinnedVertexCount = pinnedVertexCount;
    outPlan.pivotWorld = pivotWorld;
    return true;
}

struct RedistributeOpState {
    clay::ext::HostContext host{nullptr, nullptr};
    std::string meshPath;
    RedistributePlanResult plan;
    std::vector<Vec3> currentLocal;
    float amount = 1.0f;
    bool changed = false;

    void EvaluateCurrent() {
        currentLocal = plan.sourceLocal;
        if (amount == 0.0f) {
            changed = false;
            return;
        }
        for (const auto& path : plan.paths) {
            const double length = path.distances.back();
            const size_t end = path.vertices.size() - 1u;
            for (size_t i = path.closed ? 0u : 1u; i < end; ++i) {
                if (path.offsets[i] == 0.0)
                    continue;
                double dist = path.distances[i] + static_cast<double>(amount) * path.offsets[i];
                if (path.closed)
                    dist -= std::floor(dist / length) * length;
                const auto upper = std::upper_bound(path.distances.begin(), path.distances.end(), dist);
                const size_t seg = (std::min)(
                    static_cast<size_t>((upper == path.distances.begin()) ? 0 : (upper - path.distances.begin() - 1)),
                    end - 1u);
                const double t = (dist - path.distances[seg]) / (path.distances[seg + 1u] - path.distances[seg]);
                const Vec3 a = plan.sourceLocal[path.vertices[seg]];
                const Vec3 b = plan.sourceLocal[path.vertices[seg + 1u]];
                currentLocal[path.vertices[i]] = {
                    static_cast<float>(a.x + (static_cast<double>(b.x) - a.x) * t),
                    static_cast<float>(a.y + (static_cast<double>(b.y) - a.y) * t),
                    static_cast<float>(a.z + (static_cast<double>(b.z) - a.z) * t),
                };
            }
        }
        changed = HasAnyChange();
    }

    bool WritePositions(const std::vector<Vec3>& pos, bool finalize) const {
        clay::ext::MeshEdit meshEdit(host);
        if (!meshEdit || plan.vertexIds.empty() || pos.size() != plan.vertexIds.size())
            return false;
        auto sessionRes = meshEdit.BeginEdit(
            meshPath.c_str(), "Redistribute",
            finalize ? CLAY_MESH_EDIT_INTENT_FINALIZE_DEFORM : CLAY_MESH_EDIT_INTENT_INTERACTIVE_DEFORM,
            finalize ? CLAY_MESH_RENDER_FINAL_POSITIONS : CLAY_MESH_RENDER_INTERACTIVE_POSITIONS);
        if (!sessionRes) return false;
        auto& session = sessionRes.Value();
        return session.SetVertexPositionsSparse(plan.vertexIds, pos).Ok() && session.Commit().Ok();
    }

    bool HasAnyChange() const noexcept {
        for (size_t i = 0; i < plan.sourceLocal.size() && i < currentLocal.size(); ++i) {
            if (currentLocal[i].x != plan.sourceLocal[i].x ||
                currentLocal[i].y != plan.sourceLocal[i].y ||
                currentLocal[i].z != plan.sourceLocal[i].z) {
                return true;
            }
        }
        return false;
    }
};

struct RedistributeToolState {
    bool startedOp = false;
    std::string issue;
};

} // namespace

bool RegisterRedistributeTool(const clay::ext::HostContext& host,
                              clay::ext::ToolsRegistry& registry,
                              std::string& outError) {
    clay::ext::ViewportToolSpec<RedistributeToolState> spec;
    spec.toolId = "redistribute";
    spec.displayName = "Redistribute";
    spec.category = "MeshEditing";
    spec.domainId = "scene3d";
    spec.order = 209;
    spec.flags = CLAY_TOOL_FLAG_REQUIRES_OBJECT |
                 CLAY_TOOL_FLAG_REQUIRES_COMPONENT_SELECTION |
                 CLAY_TOOL_FLAG_STANDARD_APPLY_CANCEL_FOOTER |
                 CLAY_TOOL_FLAG_PARTICIPATES_IN_EDIT_OPERATIONS |
                 CLAY_TOOL_FLAG_SOURCE_MESH_EDITING;
    spec.contextualHelpBody =
        "Spaces vertices evenly by arc length along selected edge paths or loops while preserving overall shape.";

    spec.onActivate = [host](RedistributeToolState& st, const clay::ext::ToolHost& toolHost) {
        st.startedOp = false;
        st.issue.clear();
        GetModelingHost().hotState.lastToolId = "redistribute";
        if (toolHost.IsEditOperationActive() && !toolHost.AcceptEditOperation())
            return;

        clay::ext::Selection sel(host);
        clay::ext::MeshEdit meshEdit(host);
        clay::ext::Scene scene(host);
        if (!sel || !meshEdit) {
            st.issue = "Mesh editing services unavailable.";
            return;
        }

        const std::string meshPath = sel.ActiveObject();
        const ClaySelectionMode mode = sel.Mode();
        if (meshPath.empty()) {
            st.issue = "No editable mesh selected.";
            toolHost.SetStatus(st.issue.c_str(), CLAY_SEVERITY_WARNING);
            return;
        }
        if (auto editRes = meshEdit.EnsureMeshEditable(meshPath.c_str()); !editRes) {
            st.issue = ExtractReadableError(editRes.Message());
            if (st.issue.empty()) st.issue = "No editable mesh selected.";
            toolHost.SetStatus(st.issue.c_str(), CLAY_SEVERITY_WARNING);
            return;
        }

        auto snapRes = meshEdit.ReadMeshTopology(meshPath.c_str(), false);
        if (!snapRes || snapRes->Empty()) {
            st.issue = snapRes.Message().empty() ? "Active mesh has no geometry." : snapRes.Message();
            toolHost.SetStatus(st.issue.c_str(), CLAY_SEVERITY_WARNING);
            return;
        }

        Mat4 world = Mat4::Identity();
        if (scene) {
            if (auto w = scene.GetWorldMatrix(nullptr, meshPath.c_str()))
                world = *w;
        }

        RedistributePlanResult plan;
        std::string issue;
        if (!BuildRedistributePlan(host, meshPath, *snapRes, mode, world, plan, issue)) {
            st.issue = issue;
            toolHost.SetStatus(st.issue.c_str(), CLAY_SEVERITY_WARNING);
            return;
        }

        auto opState = std::make_shared<RedistributeOpState>();
        opState->host = host;
        opState->meshPath = meshPath;
        opState->plan = std::move(plan);
        opState->amount = 1.0f;

        clay::ext::EditOpSpec opSpec;
        opSpec.name = "Redistribute";
        opSpec.commitCommandId = "mesh.redistribute";
        opSpec.ownerPrimPath = opState->meshPath;
        opSpec.sourcePivotWorld = opState->plan.pivotWorld;
        opSpec.sourcePlaneWorld = Quat::Identity();
        opSpec.sourceNormalWorld = Quat::Identity();

        opSpec.onBegin = [opState](const clay::ext::ToolHost&) -> bool {
            opState->EvaluateCurrent();
            return opState->WritePositions(opState->currentLocal, false);
        };
        opSpec.onAccept = [opState](const clay::ext::ToolHost&) -> bool {
            opState->EvaluateCurrent();
            if (!opState->changed) {
                (void)opState->WritePositions(opState->plan.sourceLocal, true);
                return true;
            }
            clay::ext::MeshEdit me(opState->host);
            if (!me) return false;
            return me.CommitVertexDeformStroke(
                opState->meshPath.c_str(), "Redistribute",
                opState->plan.vertexIds, opState->plan.sourceLocal, opState->currentLocal).Ok();
        };
        opSpec.onCancelPreview = [opState](const clay::ext::ToolHost&) {
            (void)opState->WritePositions(opState->plan.sourceLocal, true);
        };
        opSpec.describeCommit = [opState](clay::ext::EditOpCommitData& out) {
            out.commandId = "mesh.redistribute";
            Json args = Json::Object({
                {"mode", "edges"},
                {"meshId", opState->meshPath},
                {"edgeIds", JsonUint32Array(opState->plan.edgeIds)},
                {"amount", static_cast<double>(opState->amount)}
            });
            out.argsJson = args.Dump();
            Json data = Json::Object({
                {"meshId", opState->meshPath},
                {"changed", opState->changed},
                {"vertexCount", static_cast<uint64_t>(opState->plan.vertexIds.size())},
                {"pathCount", static_cast<uint64_t>(opState->plan.paths.size())},
                {"pinnedVertexCount", static_cast<uint64_t>(opState->plan.pinnedVertexCount)}
            });
            out.resultDataJson = data.Dump();
        };
        opSpec.collectOptions = [opState](std::vector<clay::ext::ToolOptionValue>& opts) {
            opts.push_back(MakeFloatSliderOption(
                "amount", "Amount", opState->amount, 0.0f, 1.0f, 1.0f,
                "Slide vertices along the original paths: 0 restores their positions; 1 gives even spacing. Enter: Apply. Escape: Cancel.",
                CLAY_TOOL_OPT_FLAG_NO_PERSIST));
        };
        opSpec.onOptionChanged = [opState](const std::string& id, const ClayToolOptionDesc& val,
                                           bool committed, const clay::ext::ToolHost&) {
            if (committed || id != "amount" || !std::isfinite(val.float_value))
                return;
            const float nextAmount = std::clamp(val.float_value, 0.0f, 1.0f);
            if (nextAmount == opState->amount)
                return;
            opState->amount = nextAmount;
            opState->EvaluateCurrent();
            (void)opState->WritePositions(opState->currentLocal, false);
        };

        std::string opErr;
        if (!toolHost.BeginEditOperation(std::move(opSpec), &opErr)) {
            st.issue = opErr.empty() ? "Could not start Redistribute." : opErr;
            toolHost.SetStatus(st.issue.c_str(), CLAY_SEVERITY_WARNING);
            return;
        }
        st.startedOp = true;
    };

    spec.canApplyToolSession = [](const RedistributeToolState& st) -> bool {
        return st.issue.empty() && st.startedOp;
    };

    spec.canDeactivate = [host](const RedistributeToolState&) -> bool {
        return AcceptActiveEditOperationIfNeeded(host);
    };

    spec.onDeactivate = [](RedistributeToolState& st, const clay::ext::ToolHost& toolHost) {
        if (toolHost.IsEditOperationActive())
            (void)toolHost.AcceptEditOperation();
        st.startedOp = false;
        st.issue.clear();
    };

    spec.onUpdate = [](RedistributeToolState& st, const clay::ext::ToolHost& toolHost) {
        if (st.startedOp && st.issue.empty() && !toolHost.IsEditOperationActive()) {
            st.startedOp = false;
            toolHost.ActivateTool("select");
        }
    };

    spec.onKeyDown = [](RedistributeToolState& st, ClayKeyCode key, uint32_t,
                        const ClayViewportCamera&,
                        const clay::ext::ToolHost& toolHost) -> bool {
        if (key == CLAY_KEY_ESCAPE) {
            if (!st.issue.empty())
                toolHost.ActivateTool("select");
            else
                (void)toolHost.InvokeStandardToolAction("cancel");
            return true;
        }
        if (key == CLAY_KEY_ENTER || key == CLAY_KEY_KP_ENTER) {
            if (st.issue.empty())
                (void)toolHost.InvokeStandardToolAction("apply");
            return true;
        }
        return false;
    };

    spec.collectOptions = [](const RedistributeToolState& st,
                             std::vector<clay::ext::ToolOptionValue>& opts) {
        auto cancel = MakeButtonOption(
            "cancel", "Cancel", true,
            "Escape: Restore the original positions and leave Redistribute.");
        cancel.optionFlags |= CLAY_TOOL_OPT_FLAG_NO_PERSIST;
        opts.push_back(std::move(cancel));

        auto apply = MakeButtonOption(
            "apply", "Apply", st.issue.empty() && st.startedOp,
            "Enter: Apply Redistribute as one undoable edit.");
        apply.optionFlags |= CLAY_TOOL_OPT_FLAG_NO_PERSIST;
        opts.push_back(std::move(apply));

        if (!st.issue.empty()) {
            auto warning = MakeTextOption("redistribute_issue", st.issue);
            warning.optionFlags |= CLAY_TOOL_OPT_FLAG_NO_PERSIST;
            opts.push_back(std::move(warning));
        }
    };

    spec.onOptionChanged = [](RedistributeToolState& st, const std::string& id,
                              const ClayToolOptionDesc&,
                              const clay::ext::ToolHost& toolHost) {
        if (id == "cancel") {
            toolHost.ActivateTool("select");
        } else if (id == "apply" && st.issue.empty()) {
            (void)toolHost.InvokeStandardToolAction("apply");
        }
    };

    spec.onDrawPropertyUi = [](RedistributeToolState& st,
                               const clay::ext::UiBuilder& ui,
                               const clay::ext::ToolHost&) -> bool {
        if (st.issue.empty())
            return false;
        ui.DrawMessageBox("redistribute_issue", st.issue.c_str(), CLAY_SEVERITY_WARNING);
        return true;
    };

    return registry.RegisterTool(host, std::move(spec), outError);
}

} // namespace clay::mesh_modeling::m1
