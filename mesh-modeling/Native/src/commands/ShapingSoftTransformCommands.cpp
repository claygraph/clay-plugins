#include "commands/ModelingCommands.h"
#include "commands/ModelingCommandHelpers.h"

#include <clay_ext/clay_ext.hpp>

#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <Eigen/LU>
#include <Eigen/QR>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <numbers>
#include <numeric>
#include <queue>
#include <span>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace clay::mesh_modeling {
namespace {

using clay::ext::CommandOutcome;
using clay::ext::CommandSpec;
using clay::ext::HostContext;
using clay::ext::MeshEdit;
using clay::ext::MeshEditSession;
using clay::ext::MeshIndexedSnapshot;
using clay::ext::Scene;
using clay::ext::Spatial;

inline Vec3 ToVec3(const Eigen::Vector3d& p) noexcept {
    return {static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())};
}

inline Vec3 BlendVec3D(Vec3 a, Vec3 b, float t) noexcept {
    const double dt = static_cast<double>(t);
    return {
        static_cast<float>(a.x + (static_cast<double>(b.x) - a.x) * dt),
        static_cast<float>(a.y + (static_cast<double>(b.y) - a.y) * dt),
        static_cast<float>(a.z + (static_cast<double>(b.z) - a.z) * dt),
    };
}

inline float SmoothstepFalloff(float distance, float radius) noexcept {
    if (!(radius > 0.0f) || distance >= radius)
        return 0.0f;
    if (distance <= 0.0f)
        return 1.0f;
    const float t = std::clamp(1.0f - distance / radius, 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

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

std::vector<uint8_t> ComputeDenseVertexEditableMask(
    const MeshIndexedSnapshot& snap,
    const MeshEditSession& session) {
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

// ============================================================================
// 1. mesh.circularize
// ============================================================================

struct CircularizeFit {
    Vec3 centerWorld{};
    Vec3 normalWorld{0.0f, 0.0f, 1.0f};
    float radius = 0.0f;
    std::vector<Vec3> targetsWorld;
    std::vector<Vec3> evenTargetsWorld;
};

bool FitCircularizeCircle(std::span<const Vec3> positions, CircularizeFit& fit, std::string& error) {
    fit = {};
    if (positions.size() < 3u) {
        error = "Select at least three distinct, non-collinear mesh vertices.";
        return false;
    }
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (Vec3 p : positions) {
        const Eigen::Vector3d pt(p.x, p.y, p.z);
        if (!pt.allFinite()) {
            error = "Circularize requires finite vertex positions.";
            return false;
        }
        mean += pt;
    }
    mean /= static_cast<double>(positions.size());
    double scale = 0.0;
    for (Vec3 p : positions)
        scale = std::max(scale, (Eigen::Vector3d(p.x, p.y, p.z) - mean).norm());
    if (!(scale > 0.0)) {
        error = "The selected vertices are coincident.";
        return false;
    }
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (Vec3 p : positions) {
        const Eigen::Vector3d d = (Eigen::Vector3d(p.x, p.y, p.z) - mean) / scale;
        covariance += d * d.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> plane(covariance);
    if (plane.info() != Eigen::Success ||
        plane.eigenvalues()[1] <= plane.eigenvalues()[2] * 1.0e-10) {
        error = "The selected vertices are collinear; a circle cannot be fitted.";
        return false;
    }
    const Eigen::Vector3d u = plane.eigenvectors().col(2);
    const Eigen::Vector3d v = plane.eigenvectors().col(1);
    const Eigen::Vector3d normal = u.cross(v);

    Eigen::MatrixXd design(static_cast<Eigen::Index>(positions.size()), 3);
    Eigen::VectorXd squares(static_cast<Eigen::Index>(positions.size()));
    std::vector<Eigen::Vector2d> projected;
    projected.reserve(positions.size());
    for (size_t i = 0; i < positions.size(); ++i) {
        const Vec3 p = positions[i];
        const Eigen::Vector3d d = (Eigen::Vector3d(p.x, p.y, p.z) - mean) / scale;
        const Eigen::Vector2d q(d.dot(u), d.dot(v));
        projected.push_back(q);
        design.row(static_cast<Eigen::Index>(i)) << 2.0 * q.x(), 2.0 * q.y(), 1.0;
        squares[static_cast<Eigen::Index>(i)] = q.squaredNorm();
    }
    const Eigen::Vector3d seed = design.colPivHouseholderQr().solve(squares);
    Eigen::Vector2d center = seed.head<2>();
    auto radiusAt = [&](const Eigen::Vector2d& c) {
        double r = 0.0;
        for (const auto& p : projected) r += (p - c).norm();
        return r / static_cast<double>(projected.size());
    };
    double radius = radiusAt(center);
    auto costAt = [&](const Eigen::Vector2d& c, double r) {
        double cost = 0.0;
        for (const auto& p : projected) {
            const double res = (p - c).norm() - r;
            cost += res * res;
        }
        return cost;
    };
    for (int iter = 0; iter < 32; ++iter) {
        Eigen::Matrix3d hessian = Eigen::Matrix3d::Zero();
        Eigen::Vector3d gradient = Eigen::Vector3d::Zero();
        for (const auto& p : projected) {
            const Eigen::Vector2d d = center - p;
            const double len = d.norm();
            if (len <= 1.0e-12) continue;
            const Eigen::Vector3d jac(d.x() / len, d.y() / len, -1.0);
            hessian += jac * jac.transpose();
            gradient += jac * (len - radius);
        }
        const Eigen::Vector3d step = hessian.colPivHouseholderQr().solve(-gradient);
        if (!step.allFinite() || step.norm() < 1.0e-12) break;
        const double cost = costAt(center, radius);
        bool improved = false;
        for (double w = 1.0; w >= 1.0 / 128.0; w *= 0.5) {
            const Eigen::Vector2d nextC = center + w * step.head<2>();
            const double nextR = radiusAt(nextC);
            if (costAt(nextC, nextR) < cost) {
                center = nextC;
                radius = nextR;
                improved = true;
                break;
            }
        }
        if (!improved) break;
    }

    const Eigen::Vector3d centerWorld = mean + scale * (u * center.x() + v * center.y());
    fit.centerWorld = ToVec3(centerWorld);
    fit.normalWorld = ToVec3(normal);
    fit.radius = static_cast<float>(radius * scale);
    if (!centerWorld.allFinite() || !std::isfinite(fit.radius) || fit.radius <= 0.0f) {
        error = "The selected vertices do not define a finite circle.";
        return false;
    }

    fit.targetsWorld.reserve(positions.size());
    std::vector<std::pair<double, size_t>> angles;
    angles.reserve(positions.size());
    for (const auto& p : projected) {
        Eigen::Vector2d dir = p - center;
        if (dir.norm() <= 1.0e-12) dir = Eigen::Vector2d(1.0, 0.0);
        else dir.normalize();
        angles.emplace_back(std::atan2(dir.y(), dir.x()), angles.size());
        const Vec3 target = ToVec3(centerWorld + radius * scale * (u * dir.x() + v * dir.y()));
        if (!IsFinite(target)) {
            error = "Circularize produced a non-finite target.";
            fit = {};
            return false;
        }
        fit.targetsWorld.push_back(target);
    }
    std::sort(angles.begin(), angles.end());
    const double step = 2.0 * std::numbers::pi / static_cast<double>(angles.size());
    double phase = 0.0;
    for (size_t i = 0; i < angles.size(); ++i)
        phase += angles[i].first - step * static_cast<double>(i);
    phase /= static_cast<double>(angles.size());
    fit.evenTargetsWorld.resize(positions.size());
    for (size_t i = 0; i < angles.size(); ++i) {
        const double angle = phase + step * static_cast<double>(i);
        fit.evenTargetsWorld[angles[i].second] =
            ToVec3(centerWorld + radius * scale * (u * std::cos(angle) + v * std::sin(angle)));
    }
    return true;
}

CommandSpec BuildCircularizeSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.circularize";
    spec.displayName = "Circularize";
    spec.description =
        "Blend explicit mesh vertices onto one best-fit world-space circle with even or preserved angular spacing.";
    spec.category = "Mesh";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = false;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ALLOWED;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    spec.inputSchemaJson = Schema::Object({
        {"meshId", Schema::PrimObjectId()},
        {"vertexIds", Schema::StableIds("Distinct stable vertex IDs defining one circle.", 3u)},
        {"amount", Schema::Number("Original-to-circle blend.", 0.0, 1.0)},
        {"spacing", Schema::Enum({"even", "preserve"}, "Angular spacing; defaults to even.")},
    }, {"meshId", "vertexIds", "amount"}).Dump();

    spec.resultSchemaJson = Schema::MutationEvidence({
        {"vertexCount", Schema::Integer("Number of unique fitted vertices.", 3.0, Schema::kMaxCount)},
        {"centerWorld", Schema::Vec3("Center of the fitted circle.")},
        {"normalWorld", Schema::Vec3("Unit normal of the least-squares plane; sign is arbitrary.")},
        {"radius", Schema::Number("Fitted world-space radius.", 0.0)},
    }, {"vertexCount", "centerWorld", "normalWorld", "radius"}).Dump();

    spec.sampleInputJson = Json::Object({
        {"meshId", "/World/Mesh"},
        {"vertexIds", Json::Array({0, 1, 2, 3})},
        {"amount", 1.0},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Mesh"},
        {"changed", true},
        {"vertexCount", 4},
        {"centerWorld", Vec3{0, 0, 0}},
        {"normalWorld", Vec3{0, 0, 1}},
        {"radius", 1.0},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        std::vector<uint32_t> vertexIds;
        double amountD = 1.0;
        std::string spacing = "even";
        if (!RequireString(args, "meshId", meshId, err) ||
            !RequireUint32Array(args, "vertexIds", vertexIds, false, true, err) ||
            !RequireNumber(args, "amount", amountD, err) ||
            !OptionalString(args, "spacing", spacing, err)) {
            return FailStructured(err);
        }
        if (vertexIds.size() < 3u)
            return FailStructured("invalid_argument", "/vertexIds",
                                  "Select at least three distinct, non-collinear mesh vertices.");
        if (amountD < 0.0 || amountD > 1.0)
            return FailStructured("invalid_amount", "/amount", "Amount must be between 0 and 1.");
        if (spacing != "even" && spacing != "preserve")
            return FailStructured("invalid_argument", "/spacing", "Spacing must be 'even' or 'preserve'.");

        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        const MeshEdit meshEdit(host);
        const Scene scene(host);

        Mat4 world = Mat4::Identity();
        if (scene.Available()) {
            if (auto wm = scene.GetWorldMatrix(ctx, meshId.c_str(), true))
                world = wm.Value();
        }

        Eigen::Matrix3d linear, inverse;
        Eigen::Vector3d origin;
        if (!ExtractWorldAffine(world, linear, inverse, origin))
            return CommandOutcome::Fail("Circularize requires a finite, invertible object transform.");

        auto snapRes = meshEdit.ReadMeshTopology(meshId.c_str(), false, ctx);
        if (!snapRes)
            return CommandOutcome::Fail(snapRes.Message());
        const MeshIndexedSnapshot& snap = snapRes.Value();

        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Circularize", CLAY_MESH_EDIT_INTENT_FINALIZE_DEFORM,
            CLAY_MESH_RENDER_FINAL_POSITIONS, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        const auto editableMask = ComputeDenseVertexEditableMask(snap, session);
        const auto vertMap = BuildDenseVertexMap(snap);

        std::sort(vertexIds.begin(), vertexIds.end());
        std::vector<Vec3> sourceLocal;
        std::vector<Vec3> worldPositions;
        sourceLocal.reserve(vertexIds.size());
        worldPositions.reserve(vertexIds.size());
        for (uint32_t vid : vertexIds) {
            const auto it = vertMap.find(vid);
            if (it == vertMap.end())
                return CommandOutcome::Fail("Circularize contains a stale vertex ID.");
            const size_t dv = static_cast<size_t>(it->second);
            if (dv < editableMask.size() && editableMask[dv] == 0u)
                return CommandOutcome::Fail("Circularize includes a vertex outside the editable component isolation.");
            const Vec3 lp = snap.positions[dv];
            sourceLocal.push_back(lp);
            const Eigen::Vector3d wp = linear * Eigen::Vector3d(lp.x, lp.y, lp.z) + origin;
            worldPositions.push_back(ToVec3(wp));
        }

        CircularizeFit fit;
        std::string fitErr;
        if (!FitCircularizeCircle(worldPositions, fit, fitErr))
            return CommandOutcome::Fail(fitErr);

        const auto& chosenWorld = (spacing == "even") ? fit.evenTargetsWorld : fit.targetsWorld;
        std::vector<Vec3> targetLocal;
        targetLocal.reserve(chosenWorld.size());
        for (Vec3 tw : chosenWorld) {
            const Eigen::Vector3d lp = inverse * (Eigen::Vector3d(tw.x, tw.y, tw.z) - origin);
            const Vec3 p = ToVec3(lp);
            if (!IsFinite(p))
                return CommandOutcome::Fail("Circularize produced a non-finite local position.");
            targetLocal.push_back(p);
        }

        const float amount = static_cast<float>(amountD);
        bool changed = false;
        std::vector<Vec3> finalPositions;
        finalPositions.reserve(vertexIds.size());
        if (amount > 0.0f) {
            for (size_t i = 0; i < vertexIds.size(); ++i) {
                const Vec3 p = BlendVec3D(sourceLocal[i], targetLocal[i], amount);
                finalPositions.push_back(p);
                if (p != sourceLocal[i])
                    changed = true;
            }
        }
        if (changed) {
            if (auto setRes = session.SetVertexPositionsSparse(vertexIds, finalPositions); !setRes)
                return CommandOutcome::Fail(setRes.Message());
            auto commitRes = session.Commit();
            if (!commitRes)
                return CommandOutcome::Fail(commitRes.Message());
            changed = (commitRes.Value().changed != CLAY_FALSE);
        } else {
            session.Cancel();
        }

        Json canonical = Json::Object({
            {"meshId", meshId},
            {"vertexIds", JsonUint32Array(vertexIds)},
            {"amount", amount},
            {"spacing", spacing},
        });
        Json data = Json::Object({
            {"meshId", meshId},
            {"changed", changed},
            {"vertexCount", static_cast<uint64_t>(vertexIds.size())},
            {"centerWorld", fit.centerWorld},
            {"normalWorld", fit.normalWorld},
            {"radius", fit.radius},
        });
        return OkResult(data, canonical,
                        changed ? "Circularized selected vertices" : "Selection unchanged", CLAY_SEVERITY_INFO);
    };
    return spec;
}

// ============================================================================
// 2. mesh.redistribute
// ============================================================================

struct RedistributePath {
    bool closed = false;
    std::vector<size_t> vertices;
    std::vector<double> distances;
    std::vector<double> offsets;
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
    double bestCost = std::numeric_limits<double>::infinity();
    double bestPhase = 0.0;
    for (double residue : residues) {
        const double mean = sum / static_cast<double>(count);
        const double phase = mean - std::floor(mean);
        const double cost = std::max(0.0, squares - sum * mean);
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

CommandSpec BuildRedistributeSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.redistribute";
    spec.displayName = "Redistribute";
    spec.description =
        "Evenly space vertices along captured world-space edge paths, fixing open endpoints and branch junctions.";
    spec.category = "Mesh";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = false;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ALLOWED;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    auto makeBranch = [](bool edges) {
        const std::string field = edges ? "edgeIds" : "vertexIds";
        return Schema::Object({
            {"mode", Schema::ConstString(edges ? "edges" : "vertices")},
            {"meshId", Schema::PrimObjectId()},
            {field, Schema::StableIds(
                edges ? "Distinct stable edges defining the paths."
                      : "Distinct stable vertices; use only mesh edges joining two selected vertices.",
                edges ? 2u : 3u)},
            {"amount", Schema::Number(
                "Travel along the original paths: 0 restores source positions, 1 gives even arc-length spacing.",
                0.0, 1.0)},
        }, {"mode", "meshId", field, "amount"});
    };

    spec.inputSchemaJson =
        Schema::OneOf({makeBranch(true), makeBranch(false)}, "Supply exactly one of edgeIds or vertexIds.").Dump();

    spec.resultSchemaJson = Schema::MutationEvidence({
        {"vertexCount", Schema::Integer("Number of unique path vertices.", 3.0, Schema::kMaxCount)},
        {"pathCount", Schema::Integer("Independent chains between fixed endpoints/junctions, plus free closed loops.", 1.0, Schema::kMaxCount)},
        {"pinnedVertexCount", Schema::Integer("Fixed open endpoints and branch junctions.", 0.0, Schema::kMaxCount)},
    }, {"vertexCount", "pathCount", "pinnedVertexCount"}).Dump();

    spec.sampleInputJson = Json::Object({
        {"mode", "edges"},
        {"meshId", "/World/Mesh"},
        {"edgeIds", Json::Array({0, 1})},
        {"amount", 1.0},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Mesh"},
        {"changed", true},
        {"vertexCount", 3},
        {"pathCount", 1},
        {"pinnedVertexCount", 2},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string mode, meshId;
        double amountD = 1.0;
        if (!RequireString(args, "mode", mode, err) ||
            !RequireString(args, "meshId", meshId, err) ||
            !RequireNumber(args, "amount", amountD, err)) {
            return FailStructured(err);
        }
        if (amountD < 0.0 || amountD > 1.0)
            return FailStructured("invalid_amount", "/amount", "Amount must be between 0 and 1.");

        const bool hasEdges = args.Get("edgeIds") && !args.Get("edgeIds")->IsNull();
        const bool hasVerts = args.Get("vertexIds") && !args.Get("vertexIds")->IsNull();
        if (hasEdges == hasVerts)
            return FailStructured("invalid_selection", "", "Supply exactly one of edgeIds or vertexIds.");

        std::vector<uint32_t> vertices;
        std::vector<uint32_t> edges;
        if (hasEdges) {
            if (mode != "edges")
                return FailStructured("invalid_argument", "/mode", "mode must be 'edges' when edgeIds is supplied.");
            if (!RequireUint32Array(args, "edgeIds", edges, false, true, err))
                return FailStructured(err);
        } else {
            if (mode != "vertices")
                return FailStructured("invalid_argument", "/mode", "mode must be 'vertices' when vertexIds is supplied.");
            if (!RequireUint32Array(args, "vertexIds", vertices, false, true, err))
                return FailStructured(err);
        }
        const char* selPath = hasEdges ? "/edgeIds" : "/vertexIds";

        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        const MeshEdit meshEdit(host);
        const Scene scene(host);

        Mat4 world = Mat4::Identity();
        if (scene.Available()) {
            if (auto wm = scene.GetWorldMatrix(ctx, meshId.c_str(), true))
                world = wm.Value();
        }

        Eigen::Matrix3d linear, inverse;
        Eigen::Vector3d origin;
        if (!ExtractWorldAffine(world, linear, inverse, origin))
            return FailStructured("incompatible_selection", selPath, "The mesh needs a finite, invertible transform.");

        auto snapRes = meshEdit.ReadMeshTopology(meshId.c_str(), false, ctx);
        if (!snapRes)
            return CommandOutcome::Fail(snapRes.Message());
        const MeshIndexedSnapshot& snap = snapRes.Value();

        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Redistribute", CLAY_MESH_EDIT_INTENT_FINALIZE_DEFORM,
            CLAY_MESH_RENDER_FINAL_POSITIONS, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        const auto editableMask = ComputeDenseVertexEditableMask(snap, session);
        const auto vertMap = BuildDenseVertexMap(snap);

        std::sort(vertices.begin(), vertices.end());
        std::sort(edges.begin(), edges.end());

        if (!vertices.empty()) {
            for (uint32_t vid : vertices) {
                if (!vertMap.contains(vid))
                    return FailStructured("incompatible_selection", selPath,
                                          "The selection contains missing vertices.");
                bool connected = false;
                for (uint32_t eid : session.GetVertexEdges(vid)) {
                    auto ev = session.GetEdgeVertices(eid);
                    if (!ev)
                        continue;
                    if (!std::binary_search(vertices.begin(), vertices.end(), ev.Value().a) ||
                        !std::binary_search(vertices.begin(), vertices.end(), ev.Value().b))
                        continue;
                    connected = true;
                    if (ev.Value().a == vid)
                        edges.push_back(eid);
                }
                if (!connected)
                    return FailStructured("incompatible_selection", selPath,
                                          "Select connected vertex paths; isolated vertices cannot be redistributed.");
            }
            std::sort(edges.begin(), edges.end());
            edges.erase(std::unique(edges.begin(), edges.end()), edges.end());
        } else {
            for (uint32_t eid : edges) {
                auto ev = session.GetEdgeVertices(eid);
                if (!ev)
                    return FailStructured("incompatible_selection", selPath,
                                          "The selection contains missing edges.");
                vertices.push_back(ev.Value().a);
                vertices.push_back(ev.Value().b);
            }
            std::sort(vertices.begin(), vertices.end());
            vertices.erase(std::unique(vertices.begin(), vertices.end()), vertices.end());
        }

        if (edges.size() < 2u)
            return FailStructured("incompatible_selection", selPath,
                                  "Select a path with at least three vertices.");

        std::unordered_map<uint32_t, size_t> slots;
        slots.reserve(vertices.size());
        std::vector<Vec3> sourceLocal;
        std::vector<Eigen::Vector3d> worldPoints;
        sourceLocal.reserve(vertices.size());
        worldPoints.reserve(vertices.size());

        for (uint32_t vid : vertices) {
            const auto it = vertMap.find(vid);
            if (it == vertMap.end())
                return FailStructured("incompatible_selection", selPath,
                                      "The selection contains invalid vertex positions.");
            const size_t dv = static_cast<size_t>(it->second);
            const Vec3 lp = snap.positions[dv];
            if (!IsFinite(lp))
                return FailStructured("incompatible_selection", selPath,
                                      "The selection contains invalid vertex positions.");
            if (dv < editableMask.size() && editableMask[dv] == 0u)
                return FailStructured("incompatible_selection", selPath,
                                      "The selection includes vertices outside the editable isolation.");
            slots.emplace(vid, sourceLocal.size());
            sourceLocal.push_back(lp);
            worldPoints.push_back(linear * Eigen::Vector3d(lp.x, lp.y, lp.z) + origin);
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
            if (!ev)
                return FailStructured("incompatible_selection", selPath, "The selection contains missing edges.");
            const auto incFaces = session.GetEdgeFaces(edges[i]);
            if (incFaces.size() > 2u)
                return FailStructured("incompatible_selection", selPath, "Select manifold edge paths.");
            if (incFaces.size() == 2u && isCompleteFace(incFaces[0]) && isCompleteFace(incFaces[1]))
                return FailStructured("incompatible_selection", selPath,
                                      "Select edge paths instead of a surface patch or grid.");
            const size_t a = slots.at(ev.Value().a);
            const size_t b = slots.at(ev.Value().b);
            if ((worldPoints[a] - worldPoints[b]).norm() <= 0.0)
                return FailStructured("incompatible_selection", selPath,
                                      "The selection contains zero-length edges.");
            adjacency[a].push_back({b, i});
            adjacency[b].push_back({a, i});
        }
        for (auto& links : adjacency)
            std::sort(links.begin(), links.end(), [](Link a, Link b) { return a.vertex < b.vertex; });

        size_t pinnedVertexCount = 0u;
        for (const auto& links : adjacency)
            if (links.size() != 2u) ++pinnedVertexCount;

        std::vector<bool> visited(edges.size(), false);
        std::vector<RedistributePath> paths;
        std::string traceErr;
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
                    traceErr = "Selected edge lengths differ too much to redistribute reliably.";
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
                    return FailStructured("incompatible_selection", selPath, traceErr);
            }
        }
        for (size_t i = 0; i < adjacency.size(); ++i) {
            for (Link link : adjacency[i]) {
                if (!visited[link.edge] && !trace(i, link, true))
                    return FailStructured("incompatible_selection", selPath, traceErr);
            }
        }

        bool movable = false;
        for (const auto& p : paths)
            movable |= (p.closed || p.vertices.size() > 2u);
        if (!movable)
            return FailStructured("incompatible_selection", selPath,
                                  "Select paths with interior vertices to redistribute.");

        const float amount = static_cast<float>(amountD);
        std::vector<Vec3> positions = sourceLocal;
        if (amount > 0.0f) {
            for (const auto& path : paths) {
                const double length = path.distances.back();
                const size_t end = path.vertices.size() - 1u;
                for (size_t i = path.closed ? 0u : 1u; i < end; ++i) {
                    if (path.offsets[i] == 0.0) continue;
                    double dist = path.distances[i] + static_cast<double>(amount) * path.offsets[i];
                    if (path.closed) dist -= std::floor(dist / length) * length;
                    const auto upper = std::upper_bound(path.distances.begin(), path.distances.end(), dist);
                    const size_t seg = std::min(static_cast<size_t>(upper - path.distances.begin() - 1), end - 1u);
                    const double t = (dist - path.distances[seg]) / (path.distances[seg + 1u] - path.distances[seg]);
                    const Vec3 a = sourceLocal[path.vertices[seg]];
                    const Vec3 b = sourceLocal[path.vertices[seg + 1u]];
                    positions[path.vertices[i]] = {
                        static_cast<float>(a.x + (static_cast<double>(b.x) - a.x) * t),
                        static_cast<float>(a.y + (static_cast<double>(b.y) - a.y) * t),
                        static_cast<float>(a.z + (static_cast<double>(b.z) - a.z) * t),
                    };
                }
            }
        }

        bool changed = false;
        for (size_t i = 0; i < positions.size(); ++i)
            changed |= (positions[i] != sourceLocal[i]);

        if (changed) {
            if (auto setRes = session.SetVertexPositionsSparse(vertices, positions); !setRes)
                return CommandOutcome::Fail(setRes.Message());
            auto commitRes = session.Commit();
            if (!commitRes)
                return CommandOutcome::Fail(commitRes.Message());
            changed = (commitRes.Value().changed != CLAY_FALSE);
        } else {
            session.Cancel();
        }

        Json canonical = Json::Object({
            {"mode", "edges"},
            {"meshId", meshId},
            {"edgeIds", JsonUint32Array(edges)},
            {"amount", amount},
        });
        Json data = Json::Object({
            {"meshId", meshId},
            {"changed", changed},
            {"vertexCount", static_cast<uint64_t>(vertices.size())},
            {"pathCount", static_cast<uint64_t>(paths.size())},
            {"pinnedVertexCount", static_cast<uint64_t>(pinnedVertexCount)},
        });
        return OkResult(data, canonical,
                        changed ? "Redistributed path vertices" : "Selection unchanged", CLAY_SEVERITY_INFO);
    };
    return spec;
}

// ============================================================================
// 3. mesh.straighten
// ============================================================================

struct StraightenFit {
    Vec3 centerWorld{};
    Vec3 directionWorld{1.0f, 0.0f, 0.0f};
    std::vector<Vec3> targetsWorld;
    std::vector<Vec3> evenTargetsWorld;
};

bool FitStraightenLine(std::span<const Vec3> positions, StraightenFit& fit, std::string& error) {
    fit = {};
    if (positions.size() < 2u) {
        error = "Select at least two distinct mesh vertices.";
        return false;
    }
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    for (Vec3 p : positions) {
        const Eigen::Vector3d pt(p.x, p.y, p.z);
        if (!pt.allFinite()) {
            error = "Straighten requires finite vertex positions.";
            return false;
        }
        center += pt;
    }
    center /= static_cast<double>(positions.size());
    double scale = 0.0;
    for (Vec3 p : positions)
        scale = std::max(scale, (Eigen::Vector3d(p.x, p.y, p.z) - center).norm());
    if (!(scale > 0.0)) {
        error = "The selected vertices are coincident.";
        return false;
    }
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (Vec3 p : positions) {
        const Eigen::Vector3d d = (Eigen::Vector3d(p.x, p.y, p.z) - center) / scale;
        covariance += d * d.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
    if (solver.info() != Eigen::Success || !(solver.eigenvalues()[2] > 0.0)) {
        error = "The selection does not define a finite best-fit line.";
        return false;
    }
    Eigen::Matrix3d principal = Eigen::Matrix3d::Zero();
    const double largest = solver.eigenvalues()[2];
    for (int i = 0; i < 3; ++i) {
        if (largest - solver.eigenvalues()[i] <= largest * 1.0e-10)
            principal += solver.eigenvectors().col(i) * solver.eigenvectors().col(i).transpose();
    }
    Eigen::Vector3d direction = Eigen::Vector3d::Zero();
    for (int axis = 0; axis < 3; ++axis) {
        direction = principal.col(axis);
        if (direction.squaredNorm() > 1.0e-12) break;
    }
    direction.normalize();
    Eigen::Index dominant = 0;
    direction.cwiseAbs().maxCoeff(&dominant);
    if (direction[dominant] < 0.0) direction = -direction;

    std::vector<double> projections;
    projections.reserve(positions.size());
    for (Vec3 p : positions)
        projections.push_back(((Eigen::Vector3d(p.x, p.y, p.z) - center) / scale).dot(direction));
    std::vector<size_t> order(positions.size());
    std::iota(order.begin(), order.end(), 0u);
    std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) {
        return projections[a] < projections[b];
    });

    fit.centerWorld = ToVec3(center);
    fit.directionWorld = ToVec3(direction);
    fit.targetsWorld.resize(positions.size());
    fit.evenTargetsWorld.resize(positions.size());
    const double first = projections[order.front()];
    const double last = projections[order.back()];
    for (size_t rank = 0; rank < order.size(); ++rank) {
        const size_t i = order[rank];
        const double even = first + (last - first) * static_cast<double>(rank) /
                                    static_cast<double>(order.size() - 1u);
        fit.targetsWorld[i] = ToVec3(center + direction * (projections[i] * scale));
        fit.evenTargetsWorld[i] = ToVec3(center + direction * (even * scale));
        if (!IsFinite(fit.targetsWorld[i]) || !IsFinite(fit.evenTargetsWorld[i])) {
            fit = {};
            error = "Straighten produced non-finite target positions.";
            return false;
        }
    }
    return true;
}

CommandSpec BuildStraightenSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.straighten";
    spec.displayName = "Straighten";
    spec.description =
        "Blend explicit mesh vertices onto one best-fit world-space line with preserved or even spacing.";
    spec.category = "Mesh";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = false;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ALLOWED;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    spec.inputSchemaJson = Schema::Object({
        {"meshId", Schema::PrimObjectId()},
        {"vertexIds", Schema::StableIds("Distinct stable vertex IDs defining one line.", 2u)},
        {"amount", Schema::Number("Original-to-line blend.", 0.0, 1.0)},
        {"spacing", Schema::Enum({"even", "preserve"}, "Linear spacing; defaults to preserve.")},
    }, {"meshId", "vertexIds", "amount"}).Dump();

    spec.resultSchemaJson = Schema::MutationEvidence({
        {"vertexCount", Schema::Integer("Number of unique fitted vertices.", 2.0, Schema::kMaxCount)},
        {"centerWorld", Schema::Vec3("Centroid of the fitted vertices.")},
        {"directionWorld", Schema::Vec3("Unit direction of the least-squares line, with deterministic sign.")},
    }, {"vertexCount", "centerWorld", "directionWorld"}).Dump();

    spec.sampleInputJson = Json::Object({
        {"meshId", "/World/Mesh"},
        {"vertexIds", Json::Array({0, 1, 2, 3})},
        {"amount", 1.0},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Mesh"},
        {"changed", true},
        {"vertexCount", 4},
        {"centerWorld", Vec3{0, 0, 0}},
        {"directionWorld", Vec3{1, 0, 0}},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        std::vector<uint32_t> vertexIds;
        double amountD = 1.0;
        std::string spacing = "preserve";
        if (!RequireString(args, "meshId", meshId, err) ||
            !RequireUint32Array(args, "vertexIds", vertexIds, false, true, err) ||
            !RequireNumber(args, "amount", amountD, err) ||
            !OptionalString(args, "spacing", spacing, err)) {
            return FailStructured(err);
        }
        if (vertexIds.size() < 2u)
            return FailStructured("invalid_argument", "/vertexIds",
                                  "Select at least two distinct mesh vertices.");
        if (amountD < 0.0 || amountD > 1.0)
            return FailStructured("invalid_amount", "/amount", "Amount must be between 0 and 1.");
        if (spacing != "even" && spacing != "preserve")
            return FailStructured("invalid_argument", "/spacing", "Spacing must be 'even' or 'preserve'.");

        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        const MeshEdit meshEdit(host);
        const Scene scene(host);

        Mat4 world = Mat4::Identity();
        if (scene.Available()) {
            if (auto wm = scene.GetWorldMatrix(ctx, meshId.c_str(), true))
                world = wm.Value();
        }

        Eigen::Matrix3d linear, inverse;
        Eigen::Vector3d origin;
        if (!ExtractWorldAffine(world, linear, inverse, origin))
            return CommandOutcome::Fail("Straighten requires a finite, invertible object transform.");

        auto snapRes = meshEdit.ReadMeshTopology(meshId.c_str(), false, ctx);
        if (!snapRes)
            return CommandOutcome::Fail(snapRes.Message());
        const MeshIndexedSnapshot& snap = snapRes.Value();

        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Straighten", CLAY_MESH_EDIT_INTENT_FINALIZE_DEFORM,
            CLAY_MESH_RENDER_FINAL_POSITIONS, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        const auto editableMask = ComputeDenseVertexEditableMask(snap, session);
        const auto vertMap = BuildDenseVertexMap(snap);

        std::sort(vertexIds.begin(), vertexIds.end());
        std::vector<Vec3> sourceLocal;
        std::vector<Vec3> worldPositions;
        sourceLocal.reserve(vertexIds.size());
        worldPositions.reserve(vertexIds.size());
        for (uint32_t vid : vertexIds) {
            const auto it = vertMap.find(vid);
            if (it == vertMap.end())
                return CommandOutcome::Fail("Straighten contains a stale vertex ID.");
            const size_t dv = static_cast<size_t>(it->second);
            if (dv < editableMask.size() && editableMask[dv] == 0u)
                return CommandOutcome::Fail("Straighten includes a vertex outside the editable component isolation.");
            const Vec3 lp = snap.positions[dv];
            sourceLocal.push_back(lp);
            const Eigen::Vector3d wp = linear * Eigen::Vector3d(lp.x, lp.y, lp.z) + origin;
            worldPositions.push_back(ToVec3(wp));
        }

        StraightenFit fit;
        std::string fitErr;
        if (!FitStraightenLine(worldPositions, fit, fitErr))
            return CommandOutcome::Fail(fitErr);

        const auto& chosenWorld = (spacing == "even") ? fit.evenTargetsWorld : fit.targetsWorld;
        std::vector<Vec3> targetLocal;
        targetLocal.reserve(chosenWorld.size());
        for (Vec3 tw : chosenWorld) {
            const Eigen::Vector3d lp = inverse * (Eigen::Vector3d(tw.x, tw.y, tw.z) - origin);
            const Vec3 p = ToVec3(lp);
            if (!IsFinite(p))
                return CommandOutcome::Fail("Straighten produced a non-finite local position.");
            targetLocal.push_back(p);
        }

        const float amount = static_cast<float>(amountD);
        bool changed = false;
        std::vector<Vec3> finalPositions;
        finalPositions.reserve(vertexIds.size());
        if (amount > 0.0f) {
            for (size_t i = 0; i < vertexIds.size(); ++i) {
                const Vec3 p = BlendVec3D(sourceLocal[i], targetLocal[i], amount);
                finalPositions.push_back(p);
                if (p != sourceLocal[i])
                    changed = true;
            }
        }
        if (changed) {
            if (auto setRes = session.SetVertexPositionsSparse(vertexIds, finalPositions); !setRes)
                return CommandOutcome::Fail(setRes.Message());
            auto commitRes = session.Commit();
            if (!commitRes)
                return CommandOutcome::Fail(commitRes.Message());
            changed = (commitRes.Value().changed != CLAY_FALSE);
        } else {
            session.Cancel();
        }

        Json canonical = Json::Object({
            {"meshId", meshId},
            {"vertexIds", JsonUint32Array(vertexIds)},
            {"amount", amount},
            {"spacing", spacing},
        });
        Json data = Json::Object({
            {"meshId", meshId},
            {"changed", changed},
            {"vertexCount", static_cast<uint64_t>(vertexIds.size())},
            {"centerWorld", fit.centerWorld},
            {"directionWorld", fit.directionWorld},
        });
        return OkResult(data, canonical,
                        changed ? "Straightened selected vertices" : "Selection unchanged", CLAY_SEVERITY_INFO);
    };
    return spec;
}

// ============================================================================
// 4. mesh.relax
// ============================================================================

void BuildDenseTopologyAdjacency(const MeshIndexedSnapshot& snap,
                                 std::vector<std::vector<int>>& outNeighbors,
                                 std::vector<uint8_t>& outBoundaryVert) {
    const size_t nVerts = snap.positions.size();
    outNeighbors.assign(nVerts, {});
    outBoundaryVert.assign(nVerts, 0u);

    std::unordered_map<uint64_t, uint32_t> edgeFaceCount;
    edgeFaceCount.reserve(snap.faceVertexIndices.size());

    size_t cursor = 0u;
    for (uint32_t cnt : snap.faceVertexCounts) {
        for (uint32_t k = 0; k < cnt; ++k) {
            const uint32_t a = snap.faceVertexIndices[cursor + k];
            const uint32_t b = snap.faceVertexIndices[cursor + ((k + 1u) % cnt)];
            if (a < nVerts && b < nVerts && a != b)
                ++edgeFaceCount[MakeEdgeKey(a, b)];
        }
        cursor += cnt;
    }

    for (const auto& [key, count] : edgeFaceCount) {
        const auto [a, b] = UnpackEdgeKey(key);
        outNeighbors[a].push_back(static_cast<int>(b));
        outNeighbors[b].push_back(static_cast<int>(a));
        if (count == 1u) {
            outBoundaryVert[a] = 1u;
            outBoundaryVert[b] = 1u;
        }
    }
    for (auto& nb : outNeighbors)
        std::sort(nb.begin(), nb.end());
}

void RunWorldEdgeDijkstra(const std::vector<int>& seeds,
                          float maxDist,
                          const std::vector<std::vector<int>>& neighbors,
                          const std::vector<uint8_t>* editableFilter,
                          const std::vector<Vec3>& worldPos,
                          std::vector<float>& outDistances,
                          std::vector<int>& outTouched) {
    outDistances.assign(worldPos.size(), std::numeric_limits<float>::infinity());
    outTouched.clear();

    using Entry = std::pair<float, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> pq;
    for (int s : seeds) {
        if (s < 0 || static_cast<size_t>(s) >= worldPos.size())
            continue;
        if (outDistances[static_cast<size_t>(s)] > 0.0f) {
            outDistances[static_cast<size_t>(s)] = 0.0f;
            pq.emplace(0.0f, s);
        }
    }
    while (!pq.empty()) {
        const auto [d, u] = pq.top();
        pq.pop();
        if (d > outDistances[static_cast<size_t>(u)])
            continue;
        outTouched.push_back(u);
        for (int v : neighbors[static_cast<size_t>(u)]) {
            if (editableFilter && (*editableFilter)[static_cast<size_t>(v)] == 0u)
                continue;
            const float step = clay::ext::Distance(worldPos[static_cast<size_t>(u)], worldPos[static_cast<size_t>(v)]);
            const float nd = d + step;
            if (nd <= maxDist && nd < outDistances[static_cast<size_t>(v)]) {
                outDistances[static_cast<size_t>(v)] = nd;
                pq.emplace(nd, v);
            }
        }
    }
}

CommandSpec BuildRelaxSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.relax";
    spec.displayName = "Relax";
    spec.description =
        "Relax explicit mesh vertices and optional geodesic neighbors, constrained to the original surface by default, without changing topology.";
    spec.category = "Mesh";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = false;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ALLOWED;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    spec.inputSchemaJson = Schema::Object({
        {"meshId", Schema::PrimObjectId()},
        {"vertexIds", Schema::StableIds("Distinct stable primary vertices to relax.", 1u)},
        {"amount", Schema::Number("Original-to-relaxed blend, multiplied by each vertex's falloff weight.", 0.0, 1.0)},
        {"iterations", Schema::Integer("Paired smoothing iterations; defaults to 5.", 1.0, 100.0)},
        {"pinBorders", Schema::Boolean("Keep affected vertices on physical open borders fixed; defaults to true.")},
        {"constrainToSurface", Schema::Boolean(
            "Constrain final blended positions to connected original source triangles; defaults to true. Vertices without valid surface triangles stay fixed.")},
        {"falloff", Schema::Enum({"pinned", "free", "geodesic"},
            "Selection border behavior: pinned fixes selected vertices with unselected neighbors (default); free relaxes all selected vertices; geodesic also influences attached unselected neighbors.")},
        {"falloffDistance", Schema::Number(
            "Geodesic influence distance in world-space stage linear units; defaults to 1. Zero affects only the primary vertices.", 0.0)},
    }, {"meshId", "vertexIds", "amount"}).Dump();

    spec.resultSchemaJson = Schema::MutationEvidence({
        {"vertexCount", Schema::Integer("Number of unique primary vertices.", 1.0, Schema::kMaxCount)},
        {"affectedVertexCount", Schema::Integer("Primary and positive-falloff vertices, including pinned borders.", 1.0, Schema::kMaxCount)},
        {"centerWorld", Schema::Vec3("Original world-space centroid of the primary vertices.")},
        {"pinnedVertexCount", Schema::Integer("Affected vertices pinned on selection or physical mesh borders.", 0.0, Schema::kMaxCount)},
    }, {"vertexCount", "affectedVertexCount", "centerWorld", "pinnedVertexCount"}).Dump();

    spec.sampleInputJson = Json::Object({
        {"meshId", "/World/Mesh"},
        {"vertexIds", Json::Array({0, 1, 2, 3, 4, 5, 6, 7, 8})},
        {"amount", 1.0},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Mesh"},
        {"changed", true},
        {"vertexCount", 9},
        {"affectedVertexCount", 9},
        {"centerWorld", Vec3{0, 0, 0}},
        {"pinnedVertexCount", 8},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        std::string meshId;
        std::vector<uint32_t> primaryVerts;
        double amountD = 1.0;
        int iterations = 5;
        bool pinBorders = true;
        bool constrainToSurface = true;
        std::string falloff = "pinned";
        double falloffDistD = 1.0;

        if (!RequireString(args, "meshId", meshId, err) ||
            !RequireUint32Array(args, "vertexIds", primaryVerts, false, true, err) ||
            !RequireNumber(args, "amount", amountD, err) ||
            !OptionalInt(args, "iterations", iterations, err) ||
            !OptionalBool(args, "pinBorders", pinBorders, err) ||
            !OptionalBool(args, "constrainToSurface", constrainToSurface, err) ||
            !OptionalString(args, "falloff", falloff, err) ||
            !OptionalNumber(args, "falloffDistance", falloffDistD, err)) {
            return FailStructured(err);
        }
        if (amountD < 0.0 || amountD > 1.0)
            return FailStructured("invalid_amount", "/amount", "Amount must be between 0 and 1.");
        if (iterations < 1 || iterations > 100)
            return FailStructured("invalid_iterations", "/iterations", "Iterations must be between 1 and 100.");
        if (falloff != "pinned" && falloff != "free" && falloff != "geodesic")
            return FailStructured("invalid_falloff", "/falloff", "Falloff must be pinned, free or geodesic.");
        if (falloffDistD < 0.0)
            return FailStructured("invalid_distance", "/falloffDistance",
                                  "Falloff distance must be finite and nonnegative.");

        if (!EnsureEditableMesh(host, ctx, meshId, err))
            return FailStructured(err);

        const MeshEdit meshEdit(host);
        const Spatial spatial(host);
        const Scene scene(host);

        Mat4 world = Mat4::Identity();
        if (scene.Available()) {
            if (auto wm = scene.GetWorldMatrix(ctx, meshId.c_str(), true))
                world = wm.Value();
        }

        Eigen::Matrix3d linear, inverse;
        Eigen::Vector3d origin;
        if (!ExtractWorldAffine(world, linear, inverse, origin))
            return CommandOutcome::Fail("Relax requires a finite, invertible object transform.");

        auto snapRes = meshEdit.ReadMeshTopology(meshId.c_str(), false, ctx);
        if (!snapRes)
            return CommandOutcome::Fail(snapRes.Message());
        const MeshIndexedSnapshot& snap = snapRes.Value();

        auto sessionRes = meshEdit.BeginEdit(
            meshId.c_str(), "Relax", CLAY_MESH_EDIT_INTENT_FINALIZE_DEFORM,
            CLAY_MESH_RENDER_FINAL_POSITIONS, ctx);
        if (!sessionRes)
            return CommandOutcome::Fail(sessionRes.Message());
        MeshEditSession& session = sessionRes.Value();

        const auto editableMask = ComputeDenseVertexEditableMask(snap, session);
        const auto vertMap = BuildDenseVertexMap(snap);

        std::vector<Vec3> allWorldPos(snap.positions.size());
        for (size_t i = 0; i < snap.positions.size(); ++i) {
            const Vec3 lp = snap.positions[i];
            const Eigen::Vector3d wp = linear * Eigen::Vector3d(lp.x, lp.y, lp.z) + origin;
            allWorldPos[i] = ToVec3(wp);
            if (!IsFinite(allWorldPos[i]))
                return CommandOutcome::Fail("Relax requires finite vertex positions.");
        }

        std::sort(primaryVerts.begin(), primaryVerts.end());
        std::vector<int> primaryDense;
        primaryDense.reserve(primaryVerts.size());
        Eigen::Vector3d centerAccum = Eigen::Vector3d::Zero();
        for (uint32_t vid : primaryVerts) {
            const auto it = vertMap.find(vid);
            if (it == vertMap.end())
                return CommandOutcome::Fail("Relax contains a stale vertex ID.");
            const int dv = it->second;
            if (static_cast<size_t>(dv) < editableMask.size() && editableMask[static_cast<size_t>(dv)] == 0u)
                return CommandOutcome::Fail("Relax includes a vertex outside the editable component isolation.");
            primaryDense.push_back(dv);
            const Vec3 wp = allWorldPos[static_cast<size_t>(dv)];
            centerAccum += Eigen::Vector3d(wp.x, wp.y, wp.z);
        }
        centerAccum /= static_cast<double>(primaryVerts.size());
        const Vec3 centerWorld = ToVec3(centerAccum);

        std::vector<std::vector<int>> denseNeighbors;
        std::vector<uint8_t> boundaryVert;
        BuildDenseTopologyAdjacency(snap, denseNeighbors, boundaryVert);

        std::vector<std::pair<int, float>> influenced;
        const float falloffDistance = static_cast<float>(falloffDistD);
        if (falloff == "geodesic" && falloffDistance > 0.0f) {
            std::vector<float> distances;
            std::vector<int> touched;
            RunWorldEdgeDijkstra(primaryDense, falloffDistance, denseNeighbors,
                                 &editableMask, allWorldPos, distances, touched);
            for (int dv : touched) {
                const float w = SmoothstepFalloff(distances[static_cast<size_t>(dv)], falloffDistance);
                if (w > 0.0f)
                    influenced.emplace_back(dv, w);
            }
            std::sort(influenced.begin(), influenced.end(), [&](const auto& a, const auto& b) {
                return snap.denseVertexIds[static_cast<size_t>(a.first)] <
                       snap.denseVertexIds[static_cast<size_t>(b.first)];
            });
        } else {
            influenced.reserve(primaryDense.size());
            for (int dv : primaryDense)
                influenced.emplace_back(dv, 1.0f);
        }

        const size_t affectedCount = influenced.size();
        std::vector<uint32_t> planVerts;
        std::vector<int> planDense;
        std::vector<Vec3> sourceLocal;
        std::vector<float> weights;
        std::vector<uint8_t> pinned;
        std::vector<Vec3> stencilPos;
        planVerts.reserve(affectedCount);
        planDense.reserve(affectedCount);
        sourceLocal.reserve(affectedCount);
        weights.reserve(affectedCount);
        pinned.reserve(affectedCount);
        stencilPos.reserve(affectedCount * 2u);

        std::unordered_map<int, size_t> slotByDense;
        slotByDense.reserve(affectedCount * 2u);

        size_t pinnedCount = 0u;
        for (const auto& [dv, w] : influenced) {
            const uint32_t vid = snap.denseVertexIds[static_cast<size_t>(dv)];
            slotByDense.emplace(dv, planVerts.size());
            planVerts.push_back(vid);
            planDense.push_back(dv);
            sourceLocal.push_back(snap.positions[static_cast<size_t>(dv)]);
            const auto& nbs = denseNeighbors[static_cast<size_t>(dv)];
            bool selBorder = false;
            if (falloff == "pinned") {
                for (int nb : nbs) {
                    if (!std::binary_search(primaryVerts.begin(), primaryVerts.end(),
                                            snap.denseVertexIds[static_cast<size_t>(nb)])) {
                        selBorder = true;
                        break;
                    }
                }
            }
            const bool isPinned = selBorder || (pinBorders && boundaryVert[static_cast<size_t>(dv)] != 0u);
            if (isPinned) ++pinnedCount;
            pinned.push_back(isPinned ? 1u : 0u);
            weights.push_back(isPinned ? 0.0f : w);
            stencilPos.push_back(allWorldPos[static_cast<size_t>(dv)]);
        }

        std::vector<std::vector<size_t>> stencilNeighbors(affectedCount);
        for (size_t i = 0; i < affectedCount; ++i) {
            for (int nb : denseNeighbors[static_cast<size_t>(planDense[i])]) {
                const auto [it, inserted] = slotByDense.emplace(nb, stencilPos.size());
                if (inserted)
                    stencilPos.push_back(allWorldPos[static_cast<size_t>(nb)]);
                stencilNeighbors[i].push_back(it->second);
            }
            std::sort(stencilNeighbors[i].begin(), stencilNeighbors[i].end());
        }

        std::vector<Vec3> current = stencilPos;
        std::vector<Vec3> next = current;
        for (int iter = 0; iter < iterations; ++iter) {
            for (double factor : {0.5, -0.53}) {
                for (size_t i = 0; i < affectedCount; ++i) {
                    next[i] = current[i];
                    if (pinned[i] != 0u || stencilNeighbors[i].empty())
                        continue;
                    double sx = 0.0, sy = 0.0, sz = 0.0;
                    for (size_t nb : stencilNeighbors[i]) {
                        sx += current[nb].x;
                        sy += current[nb].y;
                        sz += current[nb].z;
                    }
                    const double deg = static_cast<double>(stencilNeighbors[i].size());
                    next[i] = {
                        static_cast<float>(current[i].x + factor * (sx / deg - current[i].x)),
                        static_cast<float>(current[i].y + factor * (sy / deg - current[i].y)),
                        static_cast<float>(current[i].z + factor * (sz / deg - current[i].z)),
                    };
                    if (!IsFinite(next[i]))
                        return CommandOutcome::Fail("Relax produced a non-finite target position.");
                }
                current.swap(next);
            }
        }

        const float amount = static_cast<float>(amountD);
        std::vector<Vec3> finalLocal = sourceLocal;
        std::vector<uint32_t> movedIds;
        std::vector<size_t> movedSlots;
        std::vector<Vec3> movedLocalTargets;

        for (size_t i = 0; i < affectedCount; ++i) {
            const Vec3 start = stencilPos[i];
            const Vec3 target = current[i];
            const double w = static_cast<double>(amount) * static_cast<double>(weights[i]);
            if (w == 0.0 || start == target)
                continue;
            const Vec3 blendedWorld{
                static_cast<float>(start.x + (static_cast<double>(target.x) - start.x) * w),
                static_cast<float>(start.y + (static_cast<double>(target.y) - start.y) * w),
                static_cast<float>(start.z + (static_cast<double>(target.z) - start.z) * w),
            };
            if (!IsFinite(blendedWorld))
                return CommandOutcome::Fail("Relax produced a non-finite target.");
            const Eigen::Vector3d lp =
                inverse * (Eigen::Vector3d(blendedWorld.x, blendedWorld.y, blendedWorld.z) - origin);
            const Vec3 localTarget = ToVec3(lp);
            if (!IsFinite(localTarget))
                return CommandOutcome::Fail("Relax produced a non-finite local target.");
            finalLocal[i] = localTarget;
            movedIds.push_back(planVerts[i]);
            movedSlots.push_back(i);
            movedLocalTargets.push_back(localTarget);
        }

        if (constrainToSurface && !movedIds.empty() && spatial) {
            if (auto projRes = spatial.SurfaceSlide(ctx, meshId.c_str(), movedIds, movedLocalTargets)) {
                const auto& projected = projRes.Value();
                for (size_t k = 0; k < movedSlots.size() && k < projected.size(); ++k) {
                    if (IsFinite(projected[k]))
                        finalLocal[movedSlots[k]] = projected[k];
                }
            }
        }

        bool changed = (finalLocal != sourceLocal);
        if (changed) {
            if (auto setRes = session.SetVertexPositionsSparse(planVerts, finalLocal); !setRes)
                return CommandOutcome::Fail(setRes.Message());
            auto commitRes = session.Commit();
            if (!commitRes)
                return CommandOutcome::Fail(commitRes.Message());
            changed = (commitRes.Value().changed != CLAY_FALSE);
        } else {
            session.Cancel();
        }

        Json canonical = Json::Object({
            {"meshId", meshId},
            {"vertexIds", JsonUint32Array(primaryVerts)},
            {"amount", amount},
            {"iterations", iterations},
            {"pinBorders", pinBorders},
            {"constrainToSurface", constrainToSurface},
            {"falloff", falloff},
            {"falloffDistance", falloffDistance},
        });
        Json data = Json::Object({
            {"meshId", meshId},
            {"changed", changed},
            {"vertexCount", static_cast<uint64_t>(primaryVerts.size())},
            {"affectedVertexCount", static_cast<uint64_t>(affectedCount)},
            {"pinnedVertexCount", static_cast<uint64_t>(pinnedCount)},
            {"centerWorld", centerWorld},
        });
        return OkResult(data, canonical,
                        changed ? "Relaxed mesh vertices" : "Selection unchanged", CLAY_SEVERITY_INFO);
    };
    return spec;
}

// ============================================================================
// 5 & 6. mesh.selectVerticesSphere & mesh.softTransform
// ============================================================================

Json BuildVertexSelectionSchema() {
    const Json spaceSchema = Schema::Enum({"local", "world"});
    const Json sphereSchema = Schema::Object({
        {"center", Schema::Vec3()},
        {"radius", Schema::Number("Positive sphere radius in the selected space.", 0.0)},
    }, {"center", "radius"});

    Json::ObjectType sphereFields{
        {"kind", Schema::ConstString("sphere")},
        {"meshId", Schema::PrimObjectId()},
        {"revision", Schema::String("Exact selection revision returned by mesh.selectVerticesSphere.", 1, 256)},
        {"space", spaceSchema},
        {"sphere", sphereSchema},
    };
    Json::ObjectType vertFields{
        {"kind", Schema::ConstString("vertices")},
        {"meshId", Schema::PrimObjectId()},
        {"revision", Schema::String("Exact selection revision returned by mesh.selectVerticesSphere.", 1, 256)},
        {"space", spaceSchema},
        {"vertexIds", Schema::Array(
            Schema::Integer({}, 0.0, Schema::kMaxStableId),
            "Explicit stable vertex IDs; selection revision can be obtained from a sphere query.",
            1u, 65536u)},
    };
    return Schema::OneOf({
        Schema::Object(std::move(sphereFields), {"kind", "meshId", "revision", "space", "sphere"}),
        Schema::Object(std::move(vertFields), {"kind", "meshId", "revision", "space", "vertexIds"}),
    });
}

struct ParsedVertexSelection {
    std::string meshId;
    std::string revision;
    std::string space = "world";
    bool isSphere = true;
    Vec3 center{};
    float radius = 1.0f;
    std::vector<uint32_t> vertexIds;
};

Json EncodeVertexSelection(const ParsedVertexSelection& s) {
    Json out = Json::Object({
        {"kind", s.isSphere ? "sphere" : "vertices"},
        {"meshId", s.meshId},
        {"revision", s.revision},
        {"space", s.space},
    });
    if (s.isSphere) {
        out.Set("sphere", Json::Object({
            {"center", s.center},
            {"radius", s.radius},
        }));
    } else {
        out.Set("vertexIds", JsonUint32Array(s.vertexIds));
    }
    return out;
}

Vec3 RotateVectorAxisAngle(Vec3 v, Vec3 axisUnit, float radians) noexcept {
    const float c = std::cos(radians);
    const float s = std::sin(radians);
    return v * c + axisUnit.Cross(v) * s + axisUnit * (axisUnit.Dot(v) * (1.0f - c));
}

CommandSpec BuildSelectVerticesSphereSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.selectVerticesSphere";
    spec.displayName = "Select Vertices in Sphere";
    spec.description =
        "Selects vertices inside a local or world sphere and returns a compact revision-bound selection without changing UI selection.";
    spec.category = "Mesh";
    spec.mutationKind = CLAY_COMMAND_QUERY;
    spec.isQuery = true;
    spec.isUndoable = false;
    spec.isRepeatable = false;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ALLOWED;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    spec.inputSchemaJson = Schema::Object({
        {"meshId", Schema::PrimObjectId()},
        {"center", Schema::Vec3()},
        {"radius", Schema::Number("Positive radius.", 0.0)},
        {"space", Schema::Enum({"local", "world"})},
    }, {"meshId", "center", "radius"}).Dump();

    spec.resultSchemaJson = Schema::Object({
        {"selection", BuildVertexSelectionSchema()},
        {"count", Schema::Integer({}, 0.0, 1000000.0)},
    }, {"selection", "count"}).Dump();

    ParsedVertexSelection sample;
    sample.meshId = "/World/Mesh";
    sample.revision = "1:1:1:1";
    spec.sampleInputJson = Json::Object({
        {"meshId", "/World/Mesh"},
        {"center", Vec3{0, 0, 0}},
        {"radius", 1.0},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"selection", EncodeVertexSelection(sample)},
        {"count", 4},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        ParsedVertexSelection sel;
        double radiusD = 1.0;
        if (!RequireString(args, "meshId", sel.meshId, err) ||
            !RequireVec3(args, "center", sel.center, err) ||
            !RequireNumber(args, "radius", radiusD, err) ||
            !OptionalString(args, "space", sel.space, err)) {
            return FailStructured(err);
        }
        if (!(radiusD > 0.0))
            return FailStructured("invalid_radius", "/radius", "Radius must be positive.");
        if (sel.space != "local" && sel.space != "world")
            return FailStructured("invalid_argument", "/space", "Space must be 'local' or 'world'.");
        sel.radius = static_cast<float>(radiusD);

        const Scene scene(host);
        const MeshEdit meshEdit(host);

        auto revRes = scene.GetPrimRevision(ctx, sel.meshId.c_str());
        if (!revRes || !revRes.Value().isMesh)
            return CommandOutcome::Fail("An editable mesh is required.");

        auto snapRes = meshEdit.ReadMeshTopology(sel.meshId.c_str(), false, ctx);
        if (!snapRes)
            return CommandOutcome::Fail("An editable mesh is required.");
        const MeshIndexedSnapshot& snap = snapRes.Value();
        if (snap.positions.size() > 1000000u)
            return CommandOutcome::Fail("Spatial selection is limited to one million vertices.");

        Mat4 transform = Mat4::Identity();
        if (sel.space == "world") {
            if (auto wm = scene.GetWorldMatrix(ctx, sel.meshId.c_str(), true))
                transform = wm.Value();
        }

        const double radiusSq = static_cast<double>(sel.radius) * static_cast<double>(sel.radius);
        size_t count = 0u;
        for (size_t i = 0; i < snap.positions.size(); ++i) {
            const Vec3 p = transform.TransformPoint(snap.positions[i]);
            if (!IsFinite(p))
                return CommandOutcome::Fail("Mesh positions must be finite.");
            const double dx = static_cast<double>(p.x) - sel.center.x;
            const double dy = static_cast<double>(p.y) - sel.center.y;
            const double dz = static_cast<double>(p.z) - sel.center.z;
            if (dx * dx + dy * dy + dz * dz <= radiusSq)
                ++count;
        }

        sel.revision = BuildMeshSelectionRevision(revRes.Value());
        Json canonical = Json::Object({
            {"meshId", sel.meshId},
            {"center", sel.center},
            {"radius", sel.radius},
            {"space", sel.space},
        });
        Json data = Json::Object({
            {"selection", EncodeVertexSelection(sel)},
            {"count", static_cast<uint64_t>(count)},
        });
        return OkResult(data, canonical, "Sphere selection resolved", CLAY_SEVERITY_INFO);
    };
    return spec;
}

CommandSpec BuildSoftTransformSpec(const HostContext& host) {
    CommandSpec spec;
    spec.id = "mesh.softTransform";
    spec.displayName = "Soft Transform Vertices";
    spec.description =
        "Applies a relative pivoted move, axis-angle rotation and scale to a revision-bound vertex selection with optional world or edge-geodesic falloff.";
    spec.category = "Mesh";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = false;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ALLOWED;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;

    spec.inputSchemaJson = Schema::Object({
        {"selection", BuildVertexSelectionSchema()},
        {"transform", Schema::Object({
            {"pivot", Schema::Vec3()},
            {"translation", Schema::Vec3()},
            {"rotationAxis", Schema::Vec3()},
            {"rotationDegrees", Schema::Number()},
            {"scale", Schema::Vec3()},
        }, {"pivot"})},
        {"falloff", Schema::Object({
            {"mode", Schema::Enum({"world", "geodesic"})},
            {"radius", Schema::Number("Positive world-space influence distance from selected vertices.", 0.0)},
            {"curve", Schema::Enum({"linear", "smoothstep"})},
        }, {"mode", "radius"})},
    }, {"selection", "transform"}).Dump();

    spec.resultSchemaJson = Schema::Object({
        {"meshId", Schema::PrimObjectId()},
        {"changed", Schema::Boolean()},
        {"selectedCount", Schema::Integer({}, 0.0, 1000000.0)},
        {"affectedCount", Schema::Integer({}, 0.0, 1000000.0)},
        {"revision", Schema::String({}, 1, 256)},
    }, {"meshId", "changed", "selectedCount", "affectedCount", "revision"}).Dump();

    ParsedVertexSelection sample;
    sample.meshId = "/World/Mesh";
    sample.revision = "1:1:1:1";
    spec.sampleInputJson = Json::Object({
        {"selection", EncodeVertexSelection(sample)},
        {"transform", Json::Object({
            {"pivot", Vec3{0, 0, 0}},
            {"translation", Vec3{0, 1, 0}},
        })},
        {"falloff", Json::Object({
            {"mode", "geodesic"},
            {"radius", 2.0},
        })},
    }).Dump();
    spec.sampleResultJson = Json::Object({
        {"meshId", "/World/Mesh"},
        {"changed", true},
        {"selectedCount", 4},
        {"affectedCount", 12},
        {"revision", "1:1:2:1"},
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) -> CommandOutcome {
        Json args;
        StructuredError err;
        if (!ParseArgsObject(argsJson, args, err))
            return FailStructured(err);

        const Json* selVal = args.Get("selection");
        if (!selVal || !selVal->IsObject())
            return FailStructured("missing_property", "/selection", "Selection is required.");

        ParsedVertexSelection sel;
        if (!RequireString(*selVal, "meshId", sel.meshId, err) ||
            !RequireString(*selVal, "revision", sel.revision, err) ||
            !RequireString(*selVal, "space", sel.space, err)) {
            return FailStructured(err);
        }
        if (sel.space != "local" && sel.space != "world")
            return FailStructured("invalid_argument", "/selection/space", "Space must be 'local' or 'world'.");

        if (const Json* sphereVal = selVal->Get("sphere"); sphereVal && !sphereVal->IsNull()) {
            if (!sphereVal->IsObject())
                return FailStructured("invalid_argument", "/selection/sphere", "Sphere must be an object.");
            double radD = 1.0;
            if (!RequireVec3(*sphereVal, "center", sel.center, err) ||
                !RequireNumber(*sphereVal, "radius", radD, err)) {
                return FailStructured(err);
            }
            if (!(radD > 0.0))
                return FailStructured("invalid_radius", "/selection", "Radius must be positive.");
            sel.isSphere = true;
            sel.radius = static_cast<float>(radD);
        } else {
            sel.isSphere = false;
            if (!RequireUint32Array(*selVal, "vertexIds", sel.vertexIds, false, true, err))
                return FailStructured(err);
        }

        const Json* xformVal = args.Get("transform");
        if (!xformVal || !xformVal->IsObject())
            return FailStructured("missing_property", "/transform", "Transform is required.");

        Vec3 pivot{};
        Vec3 translation{};
        Vec3 rotationAxis{0.0f, 1.0f, 0.0f};
        double rotationDegreesD = 0.0;
        Vec3 scale{1.0f, 1.0f, 1.0f};
        if (!RequireVec3(*xformVal, "pivot", pivot, err) ||
            !OptionalVec3(*xformVal, "translation", translation, err) ||
            !OptionalVec3(*xformVal, "rotationAxis", rotationAxis, err) ||
            !OptionalNumber(*xformVal, "rotationDegrees", rotationDegreesD, err) ||
            !OptionalVec3(*xformVal, "scale", scale, err)) {
            return FailStructured(err);
        }

        std::string falloffMode = "none";
        double falloffRadiusD = 1.0;
        std::string falloffCurve = "smoothstep";
        if (const Json* fallVal = args.Get("falloff"); fallVal && !fallVal->IsNull()) {
            if (!fallVal->IsObject())
                return FailStructured("invalid_argument", "/falloff", "Falloff must be an object.");
            if (!RequireString(*fallVal, "mode", falloffMode, err) ||
                !RequireNumber(*fallVal, "radius", falloffRadiusD, err) ||
                !OptionalString(*fallVal, "curve", falloffCurve, err)) {
                return FailStructured(err);
            }
            if (falloffMode != "world" && falloffMode != "geodesic")
                return FailStructured("invalid_argument", "/falloff/mode", "Falloff mode must be 'world' or 'geodesic'.");
            if (falloffCurve != "linear" && falloffCurve != "smoothstep")
                return FailStructured("invalid_argument", "/falloff/curve", "Falloff curve must be 'linear' or 'smoothstep'.");
        }
        if (!(falloffRadiusD > 0.0) || rotationAxis.Length() <= 1.0e-6f ||
            scale.x <= 0.0f || scale.y <= 0.0f || scale.z <= 0.0f) {
            return FailStructured("invalid_transform", "/transform",
                                  "Require positive radius/scale and a nonzero rotation axis.");
        }

        if (!EnsureEditableMesh(host, ctx, sel.meshId, err))
            return FailStructured(err);

        const Scene scene(host);
        const MeshEdit meshEdit(host);

        auto revRes = scene.GetPrimRevision(ctx, sel.meshId.c_str());
        if (!revRes || !revRes.Value().isMesh)
            return CommandOutcome::Fail("An editable mesh is required.");

        const std::string liveRevision = BuildMeshSelectionRevision(revRes.Value());
        if (liveRevision != sel.revision) {
            return FailStructured("stale_revision", "/selection/revision",
                                  "Refresh the vertex selection before editing.");
        }

        Mat4 world = Mat4::Identity();
        if (auto wm = scene.GetWorldMatrix(ctx, sel.meshId.c_str(), true))
            world = wm.Value();
        Mat4 inverse;
        if (!world.TryInverse(inverse))
            return CommandOutcome::Fail("Mesh world transform must be invertible.");

        auto snapRes = meshEdit.ReadMeshTopology(sel.meshId.c_str(), false, ctx);
        if (!snapRes)
            return CommandOutcome::Fail(snapRes.Message());
        const MeshIndexedSnapshot& snap = snapRes.Value();
        if (snap.positions.size() > 1000000u)
            return CommandOutcome::Fail("Spatial selection is limited to one million vertices.");

        const size_t nVerts = snap.positions.size();
        const auto vertMap = BuildDenseVertexMap(snap);
        std::vector<Vec3> localPos(nVerts);
        std::vector<Vec3> worldPos(nVerts);
        for (size_t i = 0; i < nVerts; ++i) {
            localPos[i] = snap.positions[i];
            worldPos[i] = world.TransformPoint(localPos[i]);
            if (!IsFinite(localPos[i]) || !IsFinite(worldPos[i]))
                return CommandOutcome::Fail("Mesh positions must be finite.");
        }

        std::vector<int> seedDense;
        if (sel.isSphere) {
            const double radSq = static_cast<double>(sel.radius) * static_cast<double>(sel.radius);
            const auto& queryPos = (sel.space == "world") ? worldPos : localPos;
            for (size_t i = 0; i < nVerts; ++i) {
                const double dx = static_cast<double>(queryPos[i].x) - sel.center.x;
                const double dy = static_cast<double>(queryPos[i].y) - sel.center.y;
                const double dz = static_cast<double>(queryPos[i].z) - sel.center.z;
                if (dx * dx + dy * dy + dz * dz <= radSq)
                    seedDense.push_back(static_cast<int>(i));
            }
        } else {
            seedDense.reserve(sel.vertexIds.size());
            for (uint32_t vid : sel.vertexIds) {
                const auto it = vertMap.find(vid);
                if (it == vertMap.end())
                    return CommandOutcome::Fail("Selection contains a stale vertex ID.");
                seedDense.push_back(it->second);
            }
        }
        std::sort(seedDense.begin(), seedDense.end(), [&](int a, int b) {
            return snap.denseVertexIds[static_cast<size_t>(a)] <
                   snap.denseVertexIds[static_cast<size_t>(b)];
        });

        const float falloffRadius = static_cast<float>(falloffRadiusD);
        std::map<uint32_t, std::pair<int, float>> distancesById;
        for (int dv : seedDense)
            distancesById[snap.denseVertexIds[static_cast<size_t>(dv)]] = {dv, 0.0f};

        if (falloffMode == "geodesic" && !seedDense.empty()) {
            std::vector<std::vector<int>> denseNeighbors;
            std::vector<uint8_t> boundaryVert;
            BuildDenseTopologyAdjacency(snap, denseNeighbors, boundaryVert);
            std::vector<float> dists;
            std::vector<int> touched;
            RunWorldEdgeDijkstra(seedDense, falloffRadius, denseNeighbors, nullptr, worldPos, dists, touched);
            for (int dv : touched)
                distancesById[snap.denseVertexIds[static_cast<size_t>(dv)]] = {dv, dists[static_cast<size_t>(dv)]};
        } else if (falloffMode == "world" && !seedDense.empty()) {
            const float radSq = falloffRadius * falloffRadius;
            for (size_t i = 0; i < nVerts; ++i) {
                const uint32_t vid = snap.denseVertexIds[i];
                if (distancesById.contains(vid))
                    continue;
                float bestSq = radSq + 1.0f;
                for (int s : seedDense) {
                    const float dsq = clay::ext::DistanceSq(worldPos[i], worldPos[static_cast<size_t>(s)]);
                    if (dsq < bestSq) bestSq = dsq;
                }
                if (bestSq <= radSq)
                    distancesById[vid] = {static_cast<int>(i), std::sqrt(bestSq)};
            }
        }

        const Vec3 axisUnit = rotationAxis.Normalized();
        const float rotRad = static_cast<float>(rotationDegreesD) * 0.017453292519943295f;

        std::vector<uint32_t> movedIds;
        std::vector<int> movedDense;
        std::vector<Vec3> movedPositions;
        movedIds.reserve(distancesById.size());
        movedDense.reserve(distancesById.size());
        movedPositions.reserve(distancesById.size());

        for (const auto& [vid, entry] : distancesById) {
            const int dv = entry.first;
            const float dist = entry.second;
            float weight = (falloffMode == "none") ? 1.0f : std::clamp(1.0f - dist / falloffRadius, 0.0f, 1.0f);
            if (falloffCurve == "smoothstep")
                weight = weight * weight * (3.0f - 2.0f * weight);
            if (weight <= 0.0f)
                continue;
            const Vec3 oldLocal = localPos[static_cast<size_t>(dv)];
            const Vec3 p = (sel.space == "world") ? worldPos[static_cast<size_t>(dv)] : oldLocal;
            Vec3 q = p - pivot;
            q = {q.x * scale.x, q.y * scale.y, q.z * scale.z};
            const Vec3 target = pivot + RotateVectorAxisAngle(q, axisUnit, rotRad) + translation;
            if ((target - p).Length() == 0.0f)
                continue;
            const Vec3 blended = p + (target - p) * weight;
            const Vec3 nextLocal = (sel.space == "world") ? inverse.TransformPoint(blended) : blended;
            if (!IsFinite(nextLocal))
                return CommandOutcome::Fail("Transform produced nonfinite positions.");
            if ((nextLocal - oldLocal).Length() <= 1.0e-10f)
                continue;
            movedIds.push_back(vid);
            movedDense.push_back(dv);
            movedPositions.push_back(nextLocal);
        }

        bool changed = false;
        if (!movedIds.empty()) {
            auto sessionRes = meshEdit.BeginEdit(
                sel.meshId.c_str(), "Soft Transform Vertices",
                CLAY_MESH_EDIT_INTENT_FINALIZE_DEFORM, CLAY_MESH_RENDER_FINAL_POSITIONS, ctx);
            if (!sessionRes)
                return CommandOutcome::Fail(sessionRes.Message());
            MeshEditSession& session = sessionRes.Value();

            const auto editableMask = ComputeDenseVertexEditableMask(snap, session);
            for (int dv : movedDense) {
                if (static_cast<size_t>(dv) < editableMask.size() && editableMask[static_cast<size_t>(dv)] == 0u) {
                    session.Cancel();
                    return FailStructured("invalid_state", "/selection",
                                          "Soft transform affects hidden geometry or a locked isolation boundary.");
                }
            }
            if (auto setRes = session.SetVertexPositionsSparse(movedIds, movedPositions); !setRes)
                return CommandOutcome::Fail(setRes.Message());
            auto commitRes = session.Commit();
            if (!commitRes)
                return CommandOutcome::Fail(commitRes.Message());
            changed = (commitRes.Value().changed != CLAY_FALSE);
        }

        std::string outRev = liveRevision;
        if (auto afterRevRes = scene.GetPrimRevision(ctx, sel.meshId.c_str()))
            outRev = BuildMeshSelectionRevision(afterRevRes.Value());

        Json data = Json::Object({
            {"meshId", sel.meshId},
            {"changed", changed},
            {"selectedCount", static_cast<uint64_t>(seedDense.size())},
            {"affectedCount", static_cast<uint64_t>(movedIds.size())},
            {"revision", outRev},
        });
        return OkResult(data, args, "Soft transform complete", CLAY_SEVERITY_INFO);
    };
    return spec;
}

} // namespace

bool RegisterShapingSoftTransformCommands(const HostContext& host,
                                          clay::ext::CommandRegistry& registry,
                                          std::string& outError) {
    return RegisterCommandSpec(host, registry, BuildCircularizeSpec(host), outError) &&
           RegisterCommandSpec(host, registry, BuildRedistributeSpec(host), outError) &&
           RegisterCommandSpec(host, registry, BuildStraightenSpec(host), outError) &&
           RegisterCommandSpec(host, registry, BuildRelaxSpec(host), outError) &&
           RegisterCommandSpec(host, registry, BuildSelectVerticesSphereSpec(host), outError) &&
           RegisterCommandSpec(host, registry, BuildSoftTransformSpec(host), outError);
}

} // namespace clay::mesh_modeling
