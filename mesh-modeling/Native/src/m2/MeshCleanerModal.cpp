#include "M2Common.h"

#include <algorithm>
#include <cstdint>
#include <memory>
#include <set>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace clay::mesh_modeling::m2 {
namespace {

constexpr const char* kMeshCleanerModalId = "mesh.cleaner";

struct MeshCleanupDiagnostics {
    uint64_t topologyRevision = 0u;
    uint64_t positionRevision = 0u;
    bool valid = false;

    size_t zeroAreaFaceCount = 0u;
    size_t duplicateFaceCount = 0u;
    size_t duplicateFacePairCount = 0u;
    size_t isolatedVertexCount = 0u;
    size_t floatingVertexCount = 0u;

    size_t invalidFaceLoopCount = 0u;
    size_t nonFiniteVertexCount = 0u;
    size_t zeroLengthEdgeCount = 0u;
    size_t nonPlanarFaceCount = 0u;
    size_t nonManifoldEdgeCount = 0u;
    size_t nonManifoldVertexFanCount = 0u;
    size_t inconsistentWindingEdgeCount = 0u;
    size_t boundaryEdgeCount = 0u;

    std::vector<uint32_t> zeroAreaCandidateVertices;
    std::vector<uint32_t> duplicateFaceCandidateVertices;
    std::vector<uint32_t> isolatedCandidateVertices;
    std::vector<uint32_t> floatingCandidateVertices;
};

struct MeshCleanerModalState {
    std::vector<std::string> targetMeshPaths;
    bool removeZeroAreaFaces = true;
    bool removeDuplicateFaces = true;
    bool removeIsolatedVertices = true;
    bool removeFloatingVertices = false;
    std::string errorMessage;

    std::unordered_map<std::string, MeshCleanupDiagnostics> cache;

    void LoadHotPrefs() {
        const Json& prefs = GetModelingHost().hotState.toolPrefs;
        if (!prefs.IsObject()) return;
        const Json* sec = prefs.Get("meshCleaner");
        if (!sec || !sec->IsObject()) return;
        removeZeroAreaFaces = sec->Bool("removeZeroAreaFaces", removeZeroAreaFaces);
        removeDuplicateFaces = sec->Bool("removeDuplicateFaces", removeDuplicateFaces);
        removeIsolatedVertices = sec->Bool("removeIsolatedVertices", removeIsolatedVertices);
        removeFloatingVertices = sec->Bool("removeFloatingVertices", removeFloatingVertices);
    }

    void SaveHotPrefs() const {
        Json& prefs = GetModelingHost().hotState.toolPrefs;
        if (!prefs.IsObject()) prefs = Json::Object();
        prefs.Set("meshCleaner", Json::Object({
            {"removeZeroAreaFaces", removeZeroAreaFaces},
            {"removeDuplicateFaces", removeDuplicateFaces},
            {"removeIsolatedVertices", removeIsolatedVertices},
            {"removeFloatingVertices", removeFloatingVertices},
        }));
    }

    void RefreshDiagnostics() {
        const auto& host = GetM2Host();
        clay::ext::MeshEdit meshEdit(host);
        clay::ext::MeshKernels kernels(host);
        if (!meshEdit || !kernels) return;

        for (const std::string& path : targetMeshPaths) {
            auto snapRes = meshEdit.ReadMeshTopology(path.c_str(), false);
            if (!snapRes) {
                cache.erase(path);
                continue;
            }
            const auto& snap = *snapRes;
            auto& entry = cache[path];
            if (entry.valid &&
                entry.topologyRevision == snap.topologyRevision &&
                entry.positionRevision == snap.positionRevision) {
                continue;
            }

            // 100%-binary cleanup diagnostics (zero JSON serialization over ABI)
            auto reportRes = kernels.AnalyzeCleanup(nullptr, path.c_str(), true, true);
            if (!reportRes) {
                entry = {};
                continue;
            }
            const clay::ext::MeshCleanupReport& r = *reportRes;

            entry = {};
            entry.valid = true;
            entry.topologyRevision = snap.topologyRevision;
            entry.positionRevision = snap.positionRevision;

            entry.zeroAreaFaceCount = r.zeroAreaFaces.size();
            entry.duplicateFaceCount = r.removableDuplicateFaces.size();
            entry.duplicateFacePairCount = static_cast<size_t>(r.duplicateFacePairCount);
            entry.isolatedVertexCount = r.isolatedVertices.size();
            entry.floatingVertexCount = r.floatingEdgeVertices.size();

            entry.invalidFaceLoopCount = r.invalidFaceLoops.size();
            entry.nonFiniteVertexCount = r.nonFiniteVertices.size();
            entry.zeroLengthEdgeCount = r.zeroLengthEdges.size();
            entry.nonPlanarFaceCount = r.nonPlanarFaces.size();
            entry.nonManifoldEdgeCount = r.nonManifoldEdges.size();
            entry.nonManifoldVertexFanCount = r.nonManifoldVertexFans.size();
            entry.inconsistentWindingEdgeCount = r.inconsistentWindingEdges.size();
            entry.boundaryEdgeCount = static_cast<size_t>(r.boundaryEdgeCount);

            entry.zeroAreaCandidateVertices = r.zeroAreaCandidateVertices;
            entry.duplicateFaceCandidateVertices = r.duplicateFaceCandidateVertices;
            entry.isolatedCandidateVertices = r.isolatedCandidateVertices;
            entry.floatingCandidateVertices = r.floatingCandidateVertices;
        }
    }

    std::vector<uint32_t> CollectCheckedCandidateVertices(const std::string& path) const {
        std::set<uint32_t> uniqueIds;
        const auto it = cache.find(path);
        if (it == cache.end() || !it->second.valid) return {};
        const auto& d = it->second;
        if (removeZeroAreaFaces)
            uniqueIds.insert(d.zeroAreaCandidateVertices.begin(), d.zeroAreaCandidateVertices.end());
        if (removeDuplicateFaces)
            uniqueIds.insert(d.duplicateFaceCandidateVertices.begin(), d.duplicateFaceCandidateVertices.end());
        if (removeIsolatedVertices)
            uniqueIds.insert(d.isolatedCandidateVertices.begin(), d.isolatedCandidateVertices.end());
        if (removeFloatingVertices)
            uniqueIds.insert(d.floatingCandidateVertices.begin(), d.floatingCandidateVertices.end());
        return std::vector<uint32_t>(uniqueIds.begin(), uniqueIds.end());
    }
};

std::vector<std::string> CollectModalMeshTargets(const ClayActionModalOpenInfo& info) {
    const auto& host = GetM2Host();
    std::vector<std::string> targets;
    std::unordered_set<std::string> seen;
    for (uint32_t i = 0; i < info.selected_count && info.selected_prim_paths; ++i) {
        const char* p = info.selected_prim_paths[i];
        if (!p || !*p) continue;
        std::string s(p);
        if (seen.insert(s).second && IsMeshPrim(host, s)) {
            targets.push_back(std::move(s));
        }
    }
    if (targets.empty()) {
        targets = CollectSelectedMeshPrimPaths(host);
    }
    return targets;
}

} // namespace

bool RegisterMeshCleanerModal(const clay::ext::HostContext& host,
                              clay::ext::UiRegistry& registry,
                              std::string& outError) {
    auto state = std::make_shared<MeshCleanerModalState>();
    state->LoadHotPrefs();

    clay::ext::ActionModalSpec spec;
    spec.modalId = kMeshCleanerModalId;
    spec.title = "Clean";

    spec.getIsolationRequirements = [](const ClayActionModalOpenInfo& info,
                                       ClayCommandIsolationSink& sink) -> bool {
        if (sink.set_policy) {
            sink.set_policy(sink.handle, CLAY_COMMAND_ISOLATION_REQUIRES_WHOLE_MESH);
        }
        const auto targets = CollectModalMeshTargets(info);
        if (sink.add_target) {
            for (const std::string& p : targets) {
                sink.add_target(sink.handle, p.c_str(), "/meshId");
            }
        }
        return true;
    };

    spec.onOpen = [state](const ClayActionModalOpenInfo& info) {
        state->LoadHotPrefs();
        state->targetMeshPaths = CollectModalMeshTargets(info);
        state->errorMessage.clear();
        state->cache.clear();
        state->RefreshDiagnostics();
    };

    spec.onClose = [state]() {
        state->SaveHotPrefs();
        state->errorMessage.clear();
        state->cache.clear();
    };

    spec.draw = [state](const clay::ext::UiBuilder& ui, const clay::ext::ActionModalHost& modalHost) {
        state->RefreshDiagnostics();

        if (state->targetMeshPaths.empty()) {
            ui.DrawMessageBox("clean_no_target", "No editable mesh selected.", CLAY_SEVERITY_WARNING);
        } else if (state->targetMeshPaths.size() == 1u) {
            const std::string hdr = "Target: " + LeafNameOfPath(state->targetMeshPaths.front());
            ui.Text(hdr.c_str());
        } else {
            const std::string hdr = "Targets: " + std::to_string(state->targetMeshPaths.size()) + " selected meshes";
            ui.Text(hdr.c_str());
        }

        size_t totalZero = 0u, totalDup = 0u, totalIso = 0u, totalFloat = 0u;
        size_t totalInvalidLoops = 0u, totalNonFinite = 0u, totalZeroEdges = 0u;
        size_t totalNonPlanar = 0u, totalNonManifoldEdges = 0u, totalNonManifoldFans = 0u;
        size_t totalInconsistent = 0u, totalBoundary = 0u;

        for (const std::string& path : state->targetMeshPaths) {
            const auto it = state->cache.find(path);
            if (it == state->cache.end() || !it->second.valid) continue;
            const auto& d = it->second;
            totalZero += d.zeroAreaFaceCount;
            totalDup += d.duplicateFaceCount;
            totalIso += d.isolatedVertexCount;
            totalFloat += d.floatingVertexCount;
            totalInvalidLoops += d.invalidFaceLoopCount;
            totalNonFinite += d.nonFiniteVertexCount;
            totalZeroEdges += d.zeroLengthEdgeCount;
            totalNonPlanar += d.nonPlanarFaceCount;
            totalNonManifoldEdges += d.nonManifoldEdgeCount;
            totalNonManifoldFans += d.nonManifoldVertexFanCount;
            totalInconsistent += d.inconsistentWindingEdgeCount;
            totalBoundary += d.boundaryEdgeCount;
        }

        ui.Separator();
        ui.Text("Cleanup Operations");

        bool prefChanged = false;
        const std::string zeroLbl = "Zero-Area Faces (" + std::to_string(totalZero) + ")##clean_zero";
        prefChanged |= ui.Checkbox(zeroLbl.c_str(), state->removeZeroAreaFaces);
        const std::string dupLbl = "Duplicate Faces (" + std::to_string(totalDup) + ")##clean_dup";
        prefChanged |= ui.Checkbox(dupLbl.c_str(), state->removeDuplicateFaces);
        const std::string isoLbl = "Isolated Vertices (" + std::to_string(totalIso) + ")##clean_iso";
        prefChanged |= ui.Checkbox(isoLbl.c_str(), state->removeIsolatedVertices);
        const std::string floatLbl = "Floating Vertices (" + std::to_string(totalFloat) + ")##clean_float";
        prefChanged |= ui.Checkbox(floatLbl.c_str(), state->removeFloatingVertices);
        if (prefChanged) state->SaveHotPrefs();

        ui.Spacing();
        if (ui.CollapsingHeader("Additional Checks", false)) {
            auto line = [&](const char* name, size_t count) {
                const std::string text = std::string(name) + ": " + std::to_string(count);
                ui.Text(text.c_str());
            };
            line("Non-Manifold Edges", totalNonManifoldEdges);
            line("Non-Manifold Vertex Fans", totalNonManifoldFans);
            line("Inconsistent Winding Edges", totalInconsistent);
            line("Non-Planar Faces", totalNonPlanar);
            line("Zero-Length Edges", totalZeroEdges);
            line("Invalid Face Loops", totalInvalidLoops);
            line("Non-Finite Vertices", totalNonFinite);
            line("Open Boundary Edges", totalBoundary);
        }

        ui.Spacing();
        ui.DrawMessageBox(
            "clean_info",
            "Removes checked degenerate topology elements without welding vertices. Locked edges are preserved.",
            CLAY_SEVERITY_INFO);

        if (!state->errorMessage.empty()) {
            ui.DrawMessageBox("clean_error", state->errorMessage.c_str(), CLAY_SEVERITY_ERROR);
        }

        ui.Separator();
        const Vec2 btnSize = ui.ModalFooterButtonSize(3);

        if (ui.Button("Cancel", btnSize.x, btnSize.y)) {
            modalHost.Close();
        }

        ui.SameLine();

        std::string selectTargetPath;
        std::vector<uint32_t> selectCandidates;
        if (state->targetMeshPaths.size() == 1u) {
            selectTargetPath = state->targetMeshPaths.front();
            selectCandidates = state->CollectCheckedCandidateVertices(selectTargetPath);
        } else if (!state->targetMeshPaths.empty()) {
            const std::string activePath = ResolveActiveMeshPrimPath(GetM2Host());
            selectTargetPath = !activePath.empty() ? activePath : state->targetMeshPaths.front();
            selectCandidates = state->CollectCheckedCandidateVertices(selectTargetPath);
        }

        const bool canSelect = !selectTargetPath.empty() && !selectCandidates.empty();
        ui.BeginDisabled(!canSelect);
        if (ui.Button("Select", btnSize.x, btnSize.y)) {
            clay::ext::Selection sel(GetM2Host());
            if (sel) {
                auto snap = sel.CaptureSnapshot();
                sel.SetMode(CLAY_SELECT_VERTEX, selectTargetPath.c_str());
                sel.SetSelectedComponents(
                    CLAY_SELECT_VERTEX, selectCandidates, CLAY_SEL_OP_REPLACE, selectTargetPath.c_str());
                if (snap) {
                    (void)snap.Commit("Select Clean Candidates");
                }
                const std::string msg = "Selected " + std::to_string(selectCandidates.size()) + " cleanup candidate vertices";
                modalHost.SetStatus(CLAY_SEVERITY_INFO, msg.c_str());
            }
            modalHost.Close();
        }
        ui.EndDisabled();

        ui.SameLine();

        const bool anyChecked =
            state->removeZeroAreaFaces ||
            state->removeDuplicateFaces ||
            state->removeIsolatedVertices ||
            state->removeFloatingVertices;
        const bool canClean = !state->targetMeshPaths.empty() && anyChecked;
        ui.BeginDisabled(!canClean);
        if (ui.Button("Clean", btnSize.x, btnSize.y)) {
            state->SaveHotPrefs();
            state->errorMessage.clear();
            const bool grouped = modalHost.BeginHistoryGroup("Clean");
            bool allOk = true;
            std::string firstError;

            for (const std::string& path : state->targetMeshPaths) {
                const Json args = Json::Object({
                    {"meshId", path},
                    {"removeZeroAreaFaces", state->removeZeroAreaFaces},
                    {"removeDuplicateFaces", state->removeDuplicateFaces},
                    {"removeIsolatedVertices", state->removeIsolatedVertices},
                    {"removeFloatingVertices", state->removeFloatingVertices},
                });
                std::string err;
                if (!modalHost.ExecuteCommand("mesh.clean", args.Dump().c_str(), &err)) {
                    allOk = false;
                    firstError = err.empty() ? "Mesh cleanup failed." : err;
                    break;
                }
            }

            if (!allOk) {
                if (grouped) (void)modalHost.RollbackHistoryGroup();
                state->errorMessage = firstError;
                modalHost.SetStatus(CLAY_SEVERITY_ERROR, firstError.c_str());
            } else {
                if (grouped && !modalHost.CloseHistoryGroup()) {
                    state->errorMessage = "Failed to finalize Clean history group.";
                    modalHost.SetStatus(CLAY_SEVERITY_ERROR, state->errorMessage.c_str());
                } else {
                    const std::string msg = state->targetMeshPaths.size() == 1u
                        ? ("Cleaned " + LeafNameOfPath(state->targetMeshPaths.front()))
                        : ("Cleaned " + std::to_string(state->targetMeshPaths.size()) + " meshes");
                    modalHost.SetStatus(CLAY_SEVERITY_INFO, msg.c_str());
                    modalHost.Close();
                }
            }
        }
        ui.EndDisabled();
    };

    return registry.RegisterActionModal(host, std::move(spec), outError);
}

} // namespace clay::mesh_modeling::m2
