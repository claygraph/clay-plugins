#include "M2Common.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace clay::mesh_modeling::m2 {
namespace {

constexpr const char* kRetessellateModalId = "mesh.retessellate.settings";

struct RetessellateTarget {
    std::string meshPath;
    bool faceScoped = false;
    std::vector<uint32_t> faceIds;
};

struct RetessellateModalState {
    std::vector<RetessellateTarget> targets;
    size_t inputTriangles = 0u;
    float percentage = 100.0f;
    float maxEdgeLength = 0.0f;
    float surfaceTolerance = 0.0f;
    float creaseAngle = 30.0f;
    bool preserveHardEdges = true;
    float gradation = 0.35f;
    int32_t maxNewVertices = 100000;
    std::string errorMessage;

    void ResetDefaults() {
        targets.clear();
        inputTriangles = 0u;
        percentage = 100.0f;
        maxEdgeLength = 0.0f;
        surfaceTolerance = 0.0f;
        creaseAngle = 30.0f;
        preserveHardEdges = true;
        gradation = 0.35f;
        maxNewVertices = 100000;
        errorMessage.clear();
    }

    void LoadHotPrefs() {
        const Json& prefs = GetModelingHost().hotState.toolPrefs;
        if (!prefs.IsObject()) return;
        const Json* sec = prefs.Get("retessellate");
        if (!sec || !sec->IsObject()) return;
        percentage = std::clamp(static_cast<float>(sec->Double("percentage", percentage)), 1.0f, 10000.0f);
        maxEdgeLength = std::max(0.0f, static_cast<float>(sec->Double("maxEdgeLength", maxEdgeLength)));
        surfaceTolerance = std::max(0.0f, static_cast<float>(sec->Double("surfaceTolerance", surfaceTolerance)));
        creaseAngle = std::clamp(static_cast<float>(sec->Double("creaseAngle", creaseAngle)), 0.0f, 180.0f);
        preserveHardEdges = sec->Bool("preserveHardEdges", preserveHardEdges);
        gradation = std::clamp(static_cast<float>(sec->Double("gradation", gradation)), 0.05f, 1.0f);
        maxNewVertices = std::clamp(static_cast<int32_t>(sec->Int("maxNewVertices", maxNewVertices)), 1, 1000000);
    }

    void SaveHotPrefs() const {
        Json& prefs = GetModelingHost().hotState.toolPrefs;
        if (!prefs.IsObject()) prefs = Json::Object();
        prefs.Set("retessellate", Json::Object({
            {"percentage", static_cast<double>(percentage)},
            {"maxEdgeLength", static_cast<double>(maxEdgeLength)},
            {"surfaceTolerance", static_cast<double>(surfaceTolerance)},
            {"creaseAngle", static_cast<double>(creaseAngle)},
            {"preserveHardEdges", preserveHardEdges},
            {"gradation", static_cast<double>(gradation)},
            {"maxNewVertices", maxNewVertices},
        }));
    }

    void PopulateTargets(const ClayActionModalOpenInfo& info) {
        const auto& host = GetM2Host();
        clay::ext::Selection sel(host);
        clay::ext::MeshEdit meshEdit(host);

        std::vector<uint32_t> selectedFaces;
        const bool isFaceMode = (static_cast<ClaySelectionMode>(info.selection_mode) == CLAY_SELECT_FACE);
        const std::string activeMesh = ResolveActiveMeshPrimPath(host);
        if (isFaceMode && sel && !activeMesh.empty()) {
            selectedFaces = sel.SelectedComponents(CLAY_SELECT_FACE, activeMesh.c_str());
        }
        const bool faceScoped = isFaceMode && !selectedFaces.empty() && !activeMesh.empty();

        std::vector<std::string> meshPaths;
        if (faceScoped) {
            meshPaths.push_back(activeMesh);
        } else {
            std::unordered_set<std::string> seen;
            for (uint32_t i = 0; i < info.selected_count && info.selected_prim_paths; ++i) {
                const char* p = info.selected_prim_paths[i];
                if (!p || !*p) continue;
                std::string s(p);
                if (seen.insert(s).second && IsMeshPrim(host, s)) {
                    meshPaths.push_back(std::move(s));
                }
            }
            if (meshPaths.empty()) {
                meshPaths = CollectSelectedMeshPrimPaths(host);
            }
        }

        std::unordered_set<uint32_t> faceSet(selectedFaces.begin(), selectedFaces.end());
        for (const std::string& path : meshPaths) {
            if (!meshEdit) continue;
            auto snapRes = meshEdit.ReadMeshTopology(path.c_str(), false);
            if (!snapRes) continue;
            const auto& snap = *snapRes;

            RetessellateTarget tgt;
            tgt.meshPath = path;
            tgt.faceScoped = faceScoped;
            if (faceScoped) tgt.faceIds = selectedFaces;

            const size_t fCount = snap.faceVertexCounts.size();
            for (size_t f = 0; f < fCount; ++f) {
                if (faceScoped) {
                    const uint32_t stableFaceId =
                        (f < snap.denseFaceIds.size()) ? snap.denseFaceIds[f] : static_cast<uint32_t>(f);
                    if (!faceSet.contains(stableFaceId)) continue;
                }
                const uint32_t corners = snap.faceVertexCounts[f];
                if (corners >= 3u) inputTriangles += (corners - 2u);
            }
            targets.push_back(std::move(tgt));
        }
    }
};

} // namespace

bool RegisterRetessellateModal(const clay::ext::HostContext& host,
                               clay::ext::UiRegistry& registry,
                               std::string& outError) {
    auto state = std::make_shared<RetessellateModalState>();
    state->LoadHotPrefs();

    clay::ext::ActionModalSpec spec;
    spec.modalId = kRetessellateModalId;
    spec.title = "Retessellate";
    spec.preferredWidth = 500.0f;

    spec.getIsolationRequirements = [](const ClayActionModalOpenInfo& info,
                                       ClayCommandIsolationSink& sink) -> bool {
        const auto& h = GetM2Host();
        clay::ext::Selection sel(h);
        const std::string activeMesh = ResolveActiveMeshPrimPath(h);
        const bool faceScoped =
            (static_cast<ClaySelectionMode>(info.selection_mode) == CLAY_SELECT_FACE) &&
            sel && !activeMesh.empty() &&
            !sel.SelectedComponents(CLAY_SELECT_FACE, activeMesh.c_str()).empty();

        if (sink.set_policy) {
            sink.set_policy(sink.handle,
                            faceScoped ? CLAY_COMMAND_ISOLATION_ALLOWED
                                       : CLAY_COMMAND_ISOLATION_REQUIRES_WHOLE_MESH);
        }
        if (!faceScoped && sink.add_target) {
            std::unordered_set<std::string> seen;
            for (uint32_t i = 0; i < info.selected_count && info.selected_prim_paths; ++i) {
                const char* p = info.selected_prim_paths[i];
                if (!p || !*p) continue;
                std::string s(p);
                if (seen.insert(s).second && IsMeshPrim(h, s)) {
                    sink.add_target(sink.handle, s.c_str(), "/meshId");
                }
            }
            if (seen.empty() && !activeMesh.empty()) {
                sink.add_target(sink.handle, activeMesh.c_str(), "/meshId");
            }
        }
        return true;
    };

    spec.onOpen = [state](const ClayActionModalOpenInfo& info) {
        state->ResetDefaults();
        state->PopulateTargets(info);
    };

    spec.onClose = [state]() {
        state->errorMessage.clear();
    };

    spec.draw = [state](const clay::ext::UiBuilder& ui, const clay::ext::ActionModalHost& modalHost) {
        ui.Text("Tessellation");
        ui.Separator();

        ui.DragFloat("Triangle Budget", state->percentage, 1.0f, 1.0f, 10000.0f);
        if (std::isfinite(state->percentage)) {
            state->percentage = std::clamp(state->percentage, 1.0f, 10000.0f);
        }

        const size_t targetTris = static_cast<size_t>(std::max(
            1.0, std::round(static_cast<double>(state->inputTriangles) *
                            (static_cast<double>(state->percentage) / 100.0))));
        {
            std::ostringstream oss;
            oss << "Target: ~" << targetTris << " triangles (from " << state->inputTriangles << ")";
            ui.Text(oss.str().c_str());
        }

        ui.Checkbox("Preserve Hard Edges", state->preserveHardEdges);

        ui.Spacing();
        if (ui.CollapsingHeader("Advanced", false)) {
            ui.DragFloat("Max Edge Length (0 = Auto)", state->maxEdgeLength, 0.01f, 0.0f, 100000.0f);
            if (state->maxEdgeLength < 0.0f) state->maxEdgeLength = 0.0f;

            ui.DragFloat("Surface Tolerance (0 = Auto)", state->surfaceTolerance, 0.001f, 0.0f, 1000.0f);
            if (state->surfaceTolerance < 0.0f) state->surfaceTolerance = 0.0f;

            ui.BeginDisabled(!state->preserveHardEdges);
            ui.SliderFloat("Crease Angle (deg)", state->creaseAngle, 0.0f, 180.0f);
            ui.EndDisabled();

            ui.SliderFloat("Gradation", state->gradation, 0.05f, 1.0f);

            ui.InputInt("Max New Vertices", state->maxNewVertices);
            state->maxNewVertices = std::clamp(state->maxNewVertices, 1, 1000000);
        }

        ui.Spacing();
        {
            std::ostringstream tgtInfo;
            if (state->targets.size() == 1u) {
                tgtInfo << LeafNameOfPath(state->targets.front().meshPath);
                if (state->targets.front().faceScoped) {
                    tgtInfo << " (" << state->targets.front().faceIds.size() << " selected faces)";
                }
            } else {
                tgtInfo << state->targets.size() << " mesh target(s)";
            }
            ui.Text(tgtInfo.str().c_str());
        }

        ui.DrawMessageBox(
            "retessellate_info",
            "Adaptively rebuild flat and curved surfaces. Preserve holes and authored seams. "
            "Selection boundary vertices and edges remain exact.",
            CLAY_SEVERITY_INFO);

        if (!state->errorMessage.empty()) {
            ui.DrawMessageBox("retessellate_error", state->errorMessage.c_str(), CLAY_SEVERITY_ERROR);
        }

        const Vec2 btnSize = ui.ModalFooterButtonSize(2);

        if (ui.Button("Cancel", btnSize.x, btnSize.y)) {
            modalHost.Close();
        }
        ui.SameLine();

        const bool validParams =
            !state->targets.empty() &&
            std::isfinite(state->percentage) && state->percentage >= 1.0f && state->percentage <= 10000.0f &&
            std::isfinite(state->maxEdgeLength) && state->maxEdgeLength >= 0.0f &&
            std::isfinite(state->surfaceTolerance) && state->surfaceTolerance >= 0.0f &&
            std::isfinite(state->gradation) && state->gradation >= 0.05f && state->gradation <= 1.0f &&
            std::isfinite(state->creaseAngle) && state->creaseAngle >= 0.0f && state->creaseAngle <= 180.0f &&
            state->maxNewVertices >= 1 && state->maxNewVertices <= 1000000;

        ui.BeginDisabled(!validParams);
        if (ui.Button("Retessellate", btnSize.x, btnSize.y)) {
            state->SaveHotPrefs();
            state->errorMessage.clear();
            const bool grouped = modalHost.BeginHistoryGroup("Retessellate");
            bool allOk = true;
            std::string firstError;

            for (const RetessellateTarget& tgt : state->targets) {
                Json args = Json::Object({
                    {"meshId", tgt.meshPath},
                    {"scope", tgt.faceScoped ? "faces" : "all"},
                    {"triangleRatio", static_cast<double>(state->percentage) / 100.0},
                    {"maxEdgeLength", static_cast<double>(state->maxEdgeLength)},
                    {"surfaceTolerance", static_cast<double>(state->surfaceTolerance)},
                    {"gradation", static_cast<double>(state->gradation)},
                    {"maxNewVertices", state->maxNewVertices},
                    {"creaseAngle", static_cast<double>(state->preserveHardEdges ? state->creaseAngle : 180.0f)},
                });
                if (tgt.faceScoped) {
                    Json fIds = Json::Array();
                    for (uint32_t fid : tgt.faceIds) fIds.Push(static_cast<uint64_t>(fid));
                    args.Set("faceIds", std::move(fIds));
                }
                std::string err;
                if (!modalHost.ExecuteCommand("mesh.retessellate", args.Dump().c_str(), &err)) {
                    allOk = false;
                    firstError = err.empty() ? "Retessellate failed." : err;
                    break;
                }
            }

            if (!allOk) {
                if (grouped) (void)modalHost.RollbackHistoryGroup();
                state->errorMessage = firstError;
                modalHost.SetStatus(CLAY_SEVERITY_ERROR, firstError.c_str());
            } else {
                if (grouped && !modalHost.CloseHistoryGroup()) {
                    state->errorMessage = "Failed to finalize Retessellate history group.";
                    modalHost.SetStatus(CLAY_SEVERITY_ERROR, state->errorMessage.c_str());
                } else {
                    modalHost.Close();
                }
            }
        }
        ui.EndDisabled();
    };

    return registry.RegisterActionModal(host, std::move(spec), outError);
}

} // namespace clay::mesh_modeling::m2
