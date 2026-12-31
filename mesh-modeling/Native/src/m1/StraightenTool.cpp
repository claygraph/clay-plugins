#include "m1/M1InternalTools.h"

#include <Eigen/Dense>
#include <Eigen/LU>

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace clay::mesh_modeling::m1 {

namespace {

bool ExtractWorldAffine(const Mat4& world,
                        Eigen::Matrix3d& outLinear,
                        Eigen::Matrix3d& outInverse,
                        Eigen::Vector3d& outOrigin) {
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            outLinear(r, c) = static_cast<double>(world.m[c * 4 + r]);
    outOrigin = Eigen::Vector3d(world.m[12], world.m[13], world.m[14]);
    if (!outLinear.allFinite() || !outOrigin.allFinite())
        return false;
    const Eigen::FullPivLU<Eigen::Matrix3d> lu(outLinear);
    if (!lu.isInvertible())
        return false;
    outInverse = lu.inverse();
    return outInverse.allFinite();
}

enum class StraightenSpacing {
    Preserve = 0,
    Even = 1
};

struct StraightenLineFit {
    Vec3d originWorld{};
    Vec3d dirWorld{};
    std::vector<double> params;
};

Vec3d CanonicalizeDirectionSign(Vec3d d) noexcept {
    const double ax = std::fabs(d.x);
    const double ay = std::fabs(d.y);
    const double az = std::fabs(d.z);
    if (ax >= ay && ax >= az)
        return d.x < 0.0 ? -d : d;
    if (ay >= az)
        return d.y < 0.0 ? -d : d;
    return d.z < 0.0 ? -d : d;
}

bool FitBestLine3D(const std::vector<Vec3d>& worldPts, StraightenLineFit& outFit, std::string& outError) {
    const size_t n = worldPts.size();
    if (n < 2u) {
        outError = "Straighten requires at least 2 selected vertices.";
        return false;
    }

    Vec3d centroid{};
    for (const Vec3d& p : worldPts) centroid += p;
    centroid /= static_cast<double>(n);

    Mat3d cov{};
    for (const Vec3d& p : worldPts) {
        const Vec3d d = p - centroid;
        cov(0, 0) += d.x * d.x; cov(0, 1) += d.x * d.y; cov(0, 2) += d.x * d.z;
        cov(1, 0) += d.y * d.x; cov(1, 1) += d.y * d.y; cov(1, 2) += d.y * d.z;
        cov(2, 0) += d.z * d.x; cov(2, 1) += d.z * d.y; cov(2, 2) += d.z * d.z;
    }

    std::array<double, 3> evals{};
    std::array<Vec3d, 3> evecs{};
    if (!JacobiSymmetricEigen3x3(cov, evals, evecs)) {
        outError = "Could not fit a line to the selected vertices.";
        return false;
    }

    if (evals[2] <= 1e-12) {
        outError = "Selected vertices are coincident and cannot define a line.";
        return false;
    }

    Vec3d dir = evecs[2].Normalized();
    const double tieTol = 1e-9 * (std::max)(1.0, evals[2]);
    if (evals[2] - evals[1] <= tieTol) {
        const bool threeWay = (evals[2] - evals[0] <= tieTol);
        const std::array<Vec3d, 3> worldAxes = {
            Vec3d{1.0, 0.0, 0.0}, Vec3d{0.0, 1.0, 0.0}, Vec3d{0.0, 0.0, 1.0}
        };
        for (const Vec3d& axis : worldAxes) {
            Vec3d proj{};
            if (threeWay) {
                proj = axis;
            } else {
                proj = evecs[2] * axis.Dot(evecs[2]) + evecs[1] * axis.Dot(evecs[1]);
            }
            if (proj.LengthSq() > 1e-12) {
                dir = proj.Normalized();
                break;
            }
        }
    }
    dir = CanonicalizeDirectionSign(dir);

    outFit.originWorld = centroid;
    outFit.dirWorld = dir;
    outFit.params.resize(n);
    for (size_t i = 0; i < n; ++i)
        outFit.params[i] = (worldPts[i] - centroid).Dot(dir);
    return true;
}

std::vector<Vec3> ComputeStraightenTargetsLocal(const StraightenLineFit& fit,
                                                const Eigen::Matrix3d& inverseLinearWorld,
                                                const Eigen::Vector3d& originWorld,
                                                StraightenSpacing spacing) {
    const size_t n = fit.params.size();
    std::vector<double> targetT = fit.params;
    if (spacing == StraightenSpacing::Even && n >= 2u) {
        std::vector<size_t> order(n);
        for (size_t i = 0; i < n; ++i) order[i] = i;
        std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) {
            return fit.params[a] < fit.params[b];
        });
        const double tMin = fit.params[order.front()];
        const double tMax = fit.params[order.back()];
        for (size_t rank = 0; rank < n; ++rank) {
            const double frac = static_cast<double>(rank) / static_cast<double>(n - 1u);
            targetT[order[rank]] = tMin + (tMax - tMin) * frac;
        }
    }

    std::vector<Vec3> outLocal;
    outLocal.reserve(n);
    for (size_t i = 0; i < n; ++i) {
        const Vec3d wp = fit.originWorld + fit.dirWorld * targetT[i];
        const Eigen::Vector3d lp =
            inverseLinearWorld * (Eigen::Vector3d(wp.x, wp.y, wp.z) - originWorld);
        outLocal.push_back({
            static_cast<float>(lp.x()),
            static_cast<float>(lp.y()),
            static_cast<float>(lp.z()),
        });
    }
    return outLocal;
}

struct StraightenOpState {
    clay::ext::HostContext host{nullptr, nullptr};
    std::string meshPath;
    std::vector<uint32_t> vertexIds;
    std::vector<Vec3> sourceLocal;
    std::vector<Vec3> preserveTargetsLocal;
    std::vector<Vec3> evenTargetsLocal;
    std::vector<Vec3> currentLocal;

    StraightenSpacing spacing = StraightenSpacing::Preserve;
    float amount = 1.0f;

    void EvaluateCurrent() {
        const auto& targets = (spacing == StraightenSpacing::Even)
            ? evenTargetsLocal : preserveTargetsLocal;
        currentLocal.resize(sourceLocal.size());
        if (amount == 0.0f) {
            currentLocal = sourceLocal;
            return;
        }
        const double dt = static_cast<double>(amount);
        for (size_t i = 0; i < sourceLocal.size(); ++i) {
            const Vec3& a = sourceLocal[i];
            const Vec3& b = targets[i];
            currentLocal[i] = {
                static_cast<float>(a.x + (static_cast<double>(b.x) - a.x) * dt),
                static_cast<float>(a.y + (static_cast<double>(b.y) - a.y) * dt),
                static_cast<float>(a.z + (static_cast<double>(b.z) - a.z) * dt),
            };
        }
    }

    bool WritePositions(const std::vector<Vec3>& pos, bool finalize) const {
        clay::ext::MeshEdit meshEdit(host);
        if (!meshEdit || vertexIds.empty() || pos.size() != vertexIds.size())
            return false;
        auto sessionRes = meshEdit.BeginEdit(
            meshPath.c_str(), "Straighten",
            finalize ? CLAY_MESH_EDIT_INTENT_FINALIZE_DEFORM : CLAY_MESH_EDIT_INTENT_INTERACTIVE_DEFORM,
            finalize ? CLAY_MESH_RENDER_FINAL_POSITIONS : CLAY_MESH_RENDER_INTERACTIVE_POSITIONS);
        if (!sessionRes) return false;
        auto& session = sessionRes.Value();
        return session.SetVertexPositionsSparse(vertexIds, pos).Ok() && session.Commit().Ok();
    }

    bool HasAnyChange() const noexcept {
        for (size_t i = 0; i < sourceLocal.size() && i < currentLocal.size(); ++i) {
            if (currentLocal[i].x != sourceLocal[i].x ||
                currentLocal[i].y != sourceLocal[i].y ||
                currentLocal[i].z != sourceLocal[i].z)
                return true;
        }
        return false;
    }
};

struct StraightenToolState {
    bool startedOp = false;
};

} // namespace

bool RegisterStraightenTool(const clay::ext::HostContext& host,
                            clay::ext::ToolsRegistry& registry,
                            std::string& outError) {
    clay::ext::ViewportToolSpec<StraightenToolState> spec;
    spec.toolId = "straighten";
    spec.displayName = "Straighten";
    spec.category = "MeshEditing";
    spec.domainId = "scene3d";
    spec.order = 210;
    spec.flags = CLAY_TOOL_FLAG_REQUIRES_OBJECT |
                 CLAY_TOOL_FLAG_REQUIRES_COMPONENT_SELECTION |
                 CLAY_TOOL_FLAG_STANDARD_APPLY_CANCEL_FOOTER |
                 CLAY_TOOL_FLAG_PARTICIPATES_IN_EDIT_OPERATIONS |
                 CLAY_TOOL_FLAG_SOURCE_MESH_EDITING;
    spec.contextualHelpBody =
        "Aligns selected vertices along their best-fit line. Adjust Spacing and Amount, then press Enter to apply or Escape to cancel.";

    spec.onActivate = [host](StraightenToolState& st, const clay::ext::ToolHost& toolHost) {
        st.startedOp = false;
        GetModelingHost().hotState.lastToolId = "straighten";
        if (toolHost.IsEditOperationActive() && !toolHost.AcceptEditOperation())
            return;

        clay::ext::Selection sel(host);
        clay::ext::MeshEdit meshEdit(host);
        clay::ext::Scene scene(host);
        if (!sel || !meshEdit) {
            toolHost.ActivateTool("select");
            return;
        }

        const std::string meshPath = sel.ActiveObject();
        const ClaySelectionMode mode = sel.Mode();
        if (meshPath.empty()) {
            toolHost.SetStatus("No editable mesh selected.", CLAY_SEVERITY_WARNING);
            toolHost.ActivateTool("select");
            return;
        }
        if (auto editRes = meshEdit.EnsureMeshEditable(meshPath.c_str()); !editRes) {
            const std::string msg = ExtractReadableError(editRes.Message());
            toolHost.SetStatus(msg.empty() ? "No editable mesh selected." : msg.c_str(), CLAY_SEVERITY_WARNING);
            toolHost.ActivateTool("select");
            return;
        }

        auto snapRes = meshEdit.ReadMeshTopology(meshPath.c_str(), false);
        if (!snapRes || snapRes->Empty()) {
            toolHost.SetStatus(snapRes.Message().empty() ? "Active mesh has no geometry." : snapRes.Message().c_str(),
                               CLAY_SEVERITY_WARNING);
            toolHost.ActivateTool("select");
            return;
        }
        const IndexedTopology topo = BuildIndexedTopology(*snapRes);
        const auto denseVerts = CollectSelectedDenseVertices(host, meshPath, topo, mode);
        if (denseVerts.size() < 2u) {
            toolHost.SetStatus("Straighten requires at least 2 selected vertices.", CLAY_SEVERITY_WARNING);
            toolHost.ActivateTool("select");
            return;
        }

        Mat4 world = Mat4::Identity();
        if (scene) {
            if (auto w = scene.GetWorldMatrix(nullptr, meshPath.c_str()))
                world = *w;
        }
        Eigen::Matrix3d linearWorld, inverseLinearWorld;
        Eigen::Vector3d originWorld;
        if (!ExtractWorldAffine(world, linearWorld, inverseLinearWorld, originWorld)) {
            toolHost.SetStatus("Straighten requires a finite, invertible object transform.", CLAY_SEVERITY_WARNING);
            toolHost.ActivateTool("select");
            return;
        }

        std::vector<std::pair<uint32_t, int32_t>> selectedPairs;
        selectedPairs.reserve(denseVerts.size());
        for (int32_t dv : denseVerts)
            selectedPairs.emplace_back(topo.denseVertexIds[static_cast<size_t>(dv)], dv);
        std::sort(selectedPairs.begin(), selectedPairs.end());
        selectedPairs.erase(std::unique(selectedPairs.begin(), selectedPairs.end()), selectedPairs.end());

        std::vector<uint32_t> vertexIds;
        std::vector<Vec3> sourceLocal;
        std::vector<Vec3d> worldPts;
        vertexIds.reserve(selectedPairs.size());
        sourceLocal.reserve(selectedPairs.size());
        worldPts.reserve(selectedPairs.size());
        for (const auto& [vid, dv] : selectedPairs) {
            vertexIds.push_back(vid);
            const Vec3 lp = topo.positions[static_cast<size_t>(dv)];
            sourceLocal.push_back(lp);
            const Eigen::Vector3d wp = linearWorld * Eigen::Vector3d(lp.x, lp.y, lp.z) + originWorld;
            worldPts.emplace_back(wp.x(), wp.y(), wp.z());
        }

        StraightenLineFit fit;
        std::string fitErr;
        if (!FitBestLine3D(worldPts, fit, fitErr)) {
            toolHost.SetStatus(fitErr.c_str(), CLAY_SEVERITY_WARNING);
            toolHost.ActivateTool("select");
            return;
        }

        auto opState = std::make_shared<StraightenOpState>();
        opState->host = host;
        opState->meshPath = meshPath;
        opState->vertexIds = std::move(vertexIds);
        opState->sourceLocal = std::move(sourceLocal);
        opState->preserveTargetsLocal = ComputeStraightenTargetsLocal(
            fit, inverseLinearWorld, originWorld, StraightenSpacing::Preserve);
        opState->evenTargetsLocal = ComputeStraightenTargetsLocal(
            fit, inverseLinearWorld, originWorld, StraightenSpacing::Even);
        opState->spacing = StraightenSpacing::Preserve;
        opState->amount = 1.0f;

        clay::ext::EditOpSpec opSpec;
        opSpec.name = "Straighten";
        opSpec.commitCommandId = "mesh.straighten";
        opSpec.ownerPrimPath = opState->meshPath;
        opSpec.sourcePivotWorld = fit.originWorld.ToFloat();
        opSpec.sourcePlaneWorld = BuildOrientationFromYNormal(fit.dirWorld.ToFloat());
        opSpec.sourceNormalWorld = opSpec.sourcePlaneWorld;

        opSpec.onBegin = [opState](const clay::ext::ToolHost&) -> bool {
            opState->EvaluateCurrent();
            return opState->WritePositions(opState->currentLocal, false);
        };
        opSpec.onAccept = [opState](const clay::ext::ToolHost&) -> bool {
            opState->EvaluateCurrent();
            if (!opState->HasAnyChange()) {
                (void)opState->WritePositions(opState->sourceLocal, true);
                return true;
            }
            clay::ext::MeshEdit me(opState->host);
            if (!me) return false;
            return me.CommitVertexDeformStroke(
                opState->meshPath.c_str(), "Straighten",
                opState->vertexIds, opState->sourceLocal, opState->currentLocal).Ok();
        };
        opSpec.onCancelPreview = [opState](const clay::ext::ToolHost&) {
            (void)opState->WritePositions(opState->sourceLocal, true);
        };
        opSpec.describeCommit = [opState](clay::ext::EditOpCommitData& out) {
            out.commandId = "mesh.straighten";
            Json args = Json::Object({
                {"meshId", opState->meshPath},
                {"vertexIds", JsonUint32Array(opState->vertexIds)},
                {"spacing", opState->spacing == StraightenSpacing::Even ? "even" : "preserve"},
                {"amount", static_cast<double>(opState->amount)}
            });
            out.argsJson = args.Dump();
        };
        opSpec.collectOptions = [opState](std::vector<clay::ext::ToolOptionValue>& opts) {
            opts.push_back(MakeEnumOption(
                "spacing", "Spacing",
                opState->spacing == StraightenSpacing::Even ? "Even" : "Preserve",
                {"Preserve", "Even"}, true,
                "Preserve keeps each vertex at its projected position along the line; Even spaces vertices uniformly.",
                CLAY_TOOL_OPT_FLAG_NO_PERSIST));
            opts.push_back(MakeFloatSliderOption(
                "amount", "Amount", opState->amount, 0.0f, 1.0f, 1.0f,
                "Blend between original positions and the fitted line.",
                CLAY_TOOL_OPT_FLAG_NO_PERSIST));
        };
        opSpec.onOptionChanged = [opState](const std::string& id, const ClayToolOptionDesc& val,
                                           bool committed, const clay::ext::ToolHost&) {
            if (committed)
                return;
            StraightenSpacing nextSpacing = opState->spacing;
            float nextAmount = opState->amount;
            if (id == "spacing" && val.string_value) {
                const std::string_view sv(val.string_value);
                if (sv == "Even" || sv == "even")
                    nextSpacing = StraightenSpacing::Even;
                else if (sv == "Preserve" || sv == "preserve")
                    nextSpacing = StraightenSpacing::Preserve;
                else
                    return;
            } else if (id == "amount" && std::isfinite(val.float_value)) {
                nextAmount = std::clamp(val.float_value, 0.0f, 1.0f);
            } else {
                return;
            }
            if (nextSpacing == opState->spacing && nextAmount == opState->amount)
                return;
            const bool unchangedPositions = (nextAmount == 0.0f && opState->amount == 0.0f);
            opState->spacing = nextSpacing;
            opState->amount = nextAmount;
            if (unchangedPositions)
                return;
            opState->EvaluateCurrent();
            (void)opState->WritePositions(opState->currentLocal, false);
        };

        std::string opErr;
        if (!toolHost.BeginEditOperation(std::move(opSpec), &opErr)) {
            if (!opErr.empty()) toolHost.SetStatus(opErr.c_str(), CLAY_SEVERITY_WARNING);
            toolHost.ActivateTool("select");
            return;
        }
        st.startedOp = true;
    };

    spec.canDeactivate = [host](const StraightenToolState&) -> bool {
        return AcceptActiveEditOperationIfNeeded(host);
    };

    spec.onDeactivate = [](StraightenToolState& st, const clay::ext::ToolHost& toolHost) {
        if (toolHost.IsEditOperationActive())
            (void)toolHost.AcceptEditOperation();
        st.startedOp = false;
    };

    spec.onUpdate = [](StraightenToolState& st, const clay::ext::ToolHost& toolHost) {
        if (st.startedOp && !toolHost.IsEditOperationActive()) {
            st.startedOp = false;
            toolHost.ActivateTool("select");
        }
    };

    spec.onKeyDown = [](StraightenToolState&, ClayKeyCode key, uint32_t,
                        const ClayViewportCamera&,
                        const clay::ext::ToolHost& toolHost) -> bool {
        if (key == CLAY_KEY_ESCAPE) {
            (void)toolHost.InvokeStandardToolAction("cancel");
            return true;
        }
        if (key == CLAY_KEY_ENTER || key == CLAY_KEY_KP_ENTER) {
            (void)toolHost.InvokeStandardToolAction("apply");
            return true;
        }
        return false;
    };

    return registry.RegisterTool(host, std::move(spec), outError);
}

} // namespace clay::mesh_modeling::m1
