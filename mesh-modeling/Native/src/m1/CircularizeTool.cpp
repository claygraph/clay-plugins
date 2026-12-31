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

enum class CircularizeSpacing {
    Even = 0,
    Preserve = 1
};

struct CircularizeFit {
    Vec3d centerWorld{};
    Vec3d axisU{};
    Vec3d axisV{};
    Vec3d normal{};
    double radius = 0.0;
    std::vector<double> angles;
};

bool FitBestCircle3D(const std::vector<Vec3d>& worldPts, CircularizeFit& outFit, std::string& outError) {
    const size_t n = worldPts.size();
    if (n < 3u) {
        outError = "Circularize requires at least 3 selected vertices.";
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
        outError = "Could not fit a plane to the selected vertices.";
        return false;
    }

    const double scale = (std::max)(1.0, evals[2]);
    if (evals[1] <= 1e-12 * scale) {
        outError = "Selected vertices are collinear or coincident and cannot form a circle.";
        return false;
    }

    Vec3d normal = evecs[0].Normalized();
    if (std::fabs(normal.x) > 1e-9 ? (normal.x < 0.0)
        : (std::fabs(normal.y) > 1e-9 ? (normal.y < 0.0) : (normal.z < 0.0))) {
        normal = -normal;
    }
    const Vec3d axisU = evecs[2].Normalized();
    const Vec3d axisV = normal.Cross(axisU).Normalized();

    std::vector<double> xs(n), ys(n);
    for (size_t i = 0; i < n; ++i) {
        const Vec3d d = worldPts[i] - centroid;
        xs[i] = d.Dot(axisU);
        ys[i] = d.Dot(axisV);
    }

    Mat3d A{};
    Vec3d rhs{};
    for (size_t i = 0; i < n; ++i) {
        const double x = xs[i];
        const double y = ys[i];
        const double r2 = x * x + y * y;
        A(0, 0) += 4.0 * x * x; A(0, 1) += 4.0 * x * y; A(0, 2) += 2.0 * x;
        A(1, 0) += 4.0 * x * y; A(1, 1) += 4.0 * y * y; A(1, 2) += 2.0 * y;
        A(2, 0) += 2.0 * x;     A(2, 1) += 2.0 * y;     A(2, 2) += 1.0;
        rhs.x += 2.0 * x * r2;
        rhs.y += 2.0 * y * r2;
        rhs.z += r2;
    }

    double cx = 0.0, cy = 0.0, r = 0.0;
    Vec3d sol{};
    if (Solve3x3(A, rhs, sol)) {
        cx = sol.x;
        cy = sol.y;
        const double rSq = sol.z + cx * cx + cy * cy;
        if (rSq > 1e-18 && std::isfinite(rSq))
            r = std::sqrt(rSq);
    }
    if (r <= 1e-9 || !std::isfinite(r)) {
        cx = 0.0;
        cy = 0.0;
        double sumR = 0.0;
        for (size_t i = 0; i < n; ++i)
            sumR += std::hypot(xs[i], ys[i]);
        r = sumR / static_cast<double>(n);
    }
    if (r <= 1e-9 || !std::isfinite(r)) {
        outError = "Selected vertices cannot define a non-degenerate circle.";
        return false;
    }

    auto evalCost = [&](double testCx, double testCy, double testR) -> double {
        double cost = 0.0;
        for (size_t i = 0; i < n; ++i) {
            const double di = std::hypot(xs[i] - testCx, ys[i] - testCy);
            const double ri = di - testR;
            cost += ri * ri;
        }
        return cost;
    };

    double currentCost = evalCost(cx, cy, r);
    for (int iter = 0; iter < 32; ++iter) {
        Mat3d H{};
        Vec3d g{};
        for (size_t i = 0; i < n; ++i) {
            const double dx = xs[i] - cx;
            const double dy = ys[i] - cy;
            const double di = std::hypot(dx, dy);
            if (di < 1e-12) continue;
            const double res = di - r;
            const double j0 = -dx / di;
            const double j1 = -dy / di;
            const double j2 = -1.0;
            H(0, 0) += j0 * j0; H(0, 1) += j0 * j1; H(0, 2) += j0 * j2;
            H(1, 0) += j1 * j0; H(1, 1) += j1 * j1; H(1, 2) += j1 * j2;
            H(2, 0) += j2 * j0; H(2, 1) += j2 * j1; H(2, 2) += j2 * j2;
            g.x -= j0 * res;
            g.y -= j1 * res;
            g.z -= j2 * res;
        }
        H(0, 0) += 1e-12;
        H(1, 1) += 1e-12;
        H(2, 2) += 1e-12;

        Vec3d step{};
        if (!Solve3x3(H, g, step))
            break;

        double alpha = 1.0;
        bool improved = false;
        for (int ls = 0; ls < 10; ++ls) {
            const double ncx = cx + alpha * step.x;
            const double ncy = cy + alpha * step.y;
            const double nr = r + alpha * step.z;
            if (nr > 1e-9) {
                const double nc = evalCost(ncx, ncy, nr);
                if (nc < currentCost) {
                    cx = ncx;
                    cy = ncy;
                    r = nr;
                    currentCost = nc;
                    improved = true;
                    break;
                }
            }
            alpha *= 0.5;
        }
        if (!improved || step.Length() < 1e-11 * (std::max)(1.0, r))
            break;
    }

    outFit.centerWorld = centroid + axisU * cx + axisV * cy;
    outFit.axisU = axisU;
    outFit.axisV = axisV;
    outFit.normal = normal;
    outFit.radius = r;
    outFit.angles.resize(n);
    for (size_t i = 0; i < n; ++i)
        outFit.angles[i] = std::atan2(ys[i] - cy, xs[i] - cx);
    return true;
}

std::vector<Vec3> ComputeCircularizeTargetsLocal(const CircularizeFit& fit,
                                                 const Eigen::Matrix3d& inverseLinearWorld,
                                                 const Eigen::Vector3d& originWorld,
                                                 CircularizeSpacing spacing) {
    const size_t n = fit.angles.size();
    std::vector<double> targetAngles = fit.angles;
    if (spacing == CircularizeSpacing::Even && n >= 3u) {
        std::vector<size_t> order(n);
        for (size_t i = 0; i < n; ++i) order[i] = i;
        std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) {
            return fit.angles[a] < fit.angles[b];
        });
        const double step = kTwoPiD / static_cast<double>(n);
        double sumSin = 0.0;
        double sumCos = 0.0;
        for (size_t rank = 0; rank < n; ++rank) {
            const double diff = fit.angles[order[rank]] - step * static_cast<double>(rank);
            sumSin += std::sin(diff);
            sumCos += std::cos(diff);
        }
        const double phase = (sumSin * sumSin + sumCos * sumCos > 1e-18)
            ? std::atan2(sumSin, sumCos)
            : fit.angles[order[0]];
        for (size_t rank = 0; rank < n; ++rank)
            targetAngles[order[rank]] = phase + step * static_cast<double>(rank);
    }

    std::vector<Vec3> outLocal;
    outLocal.reserve(n);
    for (size_t i = 0; i < n; ++i) {
        const double th = targetAngles[i];
        const Vec3d wp = fit.centerWorld +
                         fit.axisU * (fit.radius * std::cos(th)) +
                         fit.axisV * (fit.radius * std::sin(th));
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

struct CircularizeOpState {
    clay::ext::HostContext host{nullptr, nullptr};
    std::string meshPath;
    std::vector<uint32_t> vertexIds;
    std::vector<Vec3> sourceLocal;
    std::vector<Vec3> evenTargetsLocal;
    std::vector<Vec3> preserveTargetsLocal;
    std::vector<Vec3> currentLocal;

    CircularizeSpacing spacing = CircularizeSpacing::Even;
    float amount = 1.0f;

    void EvaluateCurrent() {
        const auto& targets = (spacing == CircularizeSpacing::Even)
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
            meshPath.c_str(), "Circularize",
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

struct CircularizeToolState {
    clay::ext::HostContext host{nullptr, nullptr};
    bool startedOp = false;
};

} // namespace

bool RegisterCircularizeTool(const clay::ext::HostContext& host,
                             clay::ext::ToolsRegistry& registry,
                             std::string& outError) {
    clay::ext::ViewportToolSpec<CircularizeToolState> spec;
    spec.toolId = "circularize";
    spec.displayName = "Circularize";
    spec.category = "MeshEditing";
    spec.domainId = "scene3d";
    spec.order = 208;
    spec.flags = CLAY_TOOL_FLAG_REQUIRES_OBJECT |
                 CLAY_TOOL_FLAG_REQUIRES_COMPONENT_SELECTION |
                 CLAY_TOOL_FLAG_STANDARD_APPLY_CANCEL_FOOTER |
                 CLAY_TOOL_FLAG_PARTICIPATES_IN_EDIT_OPERATIONS |
                 CLAY_TOOL_FLAG_SOURCE_MESH_EDITING;
    spec.contextualHelpBody =
        "Arranges selected vertices onto a best-fit circle. Adjust Spacing and Amount, then press Enter to apply or Escape to cancel.";

    spec.onActivate = [host](CircularizeToolState& st, const clay::ext::ToolHost& toolHost) {
        st.host = host;
        st.startedOp = false;
        GetModelingHost().hotState.lastToolId = "circularize";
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
        if (denseVerts.size() < 3u) {
            toolHost.SetStatus("Circularize requires at least 3 selected vertices.", CLAY_SEVERITY_WARNING);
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
            toolHost.SetStatus("Circularize requires a finite, invertible object transform.", CLAY_SEVERITY_WARNING);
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

        CircularizeFit fit;
        std::string fitErr;
        if (!FitBestCircle3D(worldPts, fit, fitErr)) {
            toolHost.SetStatus(fitErr.c_str(), CLAY_SEVERITY_WARNING);
            toolHost.ActivateTool("select");
            return;
        }

        auto opState = std::make_shared<CircularizeOpState>();
        opState->host = host;
        opState->meshPath = meshPath;
        opState->vertexIds = std::move(vertexIds);
        opState->sourceLocal = std::move(sourceLocal);
        opState->evenTargetsLocal = ComputeCircularizeTargetsLocal(
            fit, inverseLinearWorld, originWorld, CircularizeSpacing::Even);
        opState->preserveTargetsLocal = ComputeCircularizeTargetsLocal(
            fit, inverseLinearWorld, originWorld, CircularizeSpacing::Preserve);
        opState->spacing = CircularizeSpacing::Even;
        opState->amount = 1.0f;

        clay::ext::EditOpSpec opSpec;
        opSpec.name = "Circularize";
        opSpec.commitCommandId = "mesh.circularize";
        opSpec.ownerPrimPath = opState->meshPath;
        opSpec.sourcePivotWorld = fit.centerWorld.ToFloat();
        opSpec.sourcePlaneWorld = BuildOrientationFromYNormal(fit.normal.ToFloat(), fit.axisU.ToFloat());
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
                opState->meshPath.c_str(), "Circularize",
                opState->vertexIds, opState->sourceLocal, opState->currentLocal).Ok();
        };
        opSpec.onCancelPreview = [opState](const clay::ext::ToolHost&) {
            (void)opState->WritePositions(opState->sourceLocal, true);
        };
        opSpec.describeCommit = [opState](clay::ext::EditOpCommitData& out) {
            out.commandId = "mesh.circularize";
            Json args = Json::Object({
                {"meshId", opState->meshPath},
                {"vertexIds", JsonUint32Array(opState->vertexIds)},
                {"spacing", opState->spacing == CircularizeSpacing::Even ? "even" : "preserve"},
                {"amount", static_cast<double>(opState->amount)}
            });
            out.argsJson = args.Dump();
        };
        opSpec.collectOptions = [opState](std::vector<clay::ext::ToolOptionValue>& opts) {
            opts.push_back(MakeEnumOption(
                "spacing", "Spacing",
                opState->spacing == CircularizeSpacing::Even ? "Even" : "Preserve",
                {"Even", "Preserve"}, true,
                "Even spaces vertices uniformly around the circle; Preserve keeps each vertex at its original angle.",
                CLAY_TOOL_OPT_FLAG_NO_PERSIST));
            opts.push_back(MakeFloatSliderOption(
                "amount", "Amount", opState->amount, 0.0f, 1.0f, 1.0f,
                "Blend between original positions and the fitted circle.",
                CLAY_TOOL_OPT_FLAG_NO_PERSIST));
        };
        opSpec.onOptionChanged = [opState](const std::string& id, const ClayToolOptionDesc& val,
                                           bool committed, const clay::ext::ToolHost&) {
            if (committed)
                return;
            CircularizeSpacing nextSpacing = opState->spacing;
            float nextAmount = opState->amount;
            if (id == "spacing" && val.string_value) {
                const std::string_view sv(val.string_value);
                if (sv == "Preserve" || sv == "preserve")
                    nextSpacing = CircularizeSpacing::Preserve;
                else if (sv == "Even" || sv == "even")
                    nextSpacing = CircularizeSpacing::Even;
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

    spec.canDeactivate = [host](const CircularizeToolState&) -> bool {
        return AcceptActiveEditOperationIfNeeded(host);
    };

    spec.onDeactivate = [](CircularizeToolState& st, const clay::ext::ToolHost& toolHost) {
        if (toolHost.IsEditOperationActive())
            (void)toolHost.AcceptEditOperation();
        st.startedOp = false;
    };

    spec.onUpdate = [](CircularizeToolState& st, const clay::ext::ToolHost& toolHost) {
        if (st.startedOp && !toolHost.IsEditOperationActive()) {
            st.startedOp = false;
            toolHost.ActivateTool("select");
        }
    };

    spec.onKeyDown = [](CircularizeToolState&, ClayKeyCode key, uint32_t,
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
