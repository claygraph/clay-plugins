/**
 * @file XpbdClothSolver.cpp
 * @brief Official MIT Extended Position-Based Dynamics (XPBD) cloth & chain
 *        solver (`clay.sim.xpbd_cloth`) via clay.sim_solver.v1.
 *
 * Licensed under the MIT License.
 */
#include <clay_ext/extension.hpp>
#include <clay_ext/math.hpp>
#include <clay_ext/sim_solver.hpp>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace {

struct XpbdConstraint {
    uint32_t a = 0;
    uint32_t b = 0;
    float restLength = 0.0f;
};

struct XpbdClothState {
    std::vector<XpbdConstraint> constraints;
    std::vector<ClayVec3> prevPositions;
    bool initialized = false;
};

void BuildConstraints(XpbdClothState& st, const ClaySimStepInput& in) {
    st.constraints.clear();
    if (!in.rest_positions || in.vertex_count == 0)
        return;

    if (in.edge_indices && in.edge_count > 0) {
        st.constraints.reserve(static_cast<size_t>(in.edge_count));
        for (uint64_t e = 0; e < in.edge_count; ++e) {
            const uint32_t a = in.edge_indices[e * 2u + 0u];
            const uint32_t b = in.edge_indices[e * 2u + 1u];
            if (a < in.vertex_count && b < in.vertex_count && a != b) {
                const float len = clay::ext::math::Length(
                    clay::ext::math::Sub(in.rest_positions[b], in.rest_positions[a]));
                st.constraints.push_back(XpbdConstraint{a, b, len});
            }
        }
    } else if (in.vertex_count >= 2) {
        // Fallback chain connectivity when edge list is omitted
        st.constraints.reserve(static_cast<size_t>(in.vertex_count - 1u));
        for (uint64_t i = 0; i + 1u < in.vertex_count; ++i) {
            const float len = clay::ext::math::Length(
                clay::ext::math::Sub(in.rest_positions[i + 1u], in.rest_positions[i]));
            st.constraints.push_back(XpbdConstraint{
                static_cast<uint32_t>(i), static_cast<uint32_t>(i + 1u), len});
        }
    }
    st.initialized = true;
}

void ResolveColliders(ClayVec3& p, const ClaySimStepInput& in) {
    if (!in.colliders || in.collider_count == 0)
        return;
    for (uint64_t c = 0; c < in.collider_count; ++c) {
        const auto& col = in.colliders[c];
        if (col.kind == CLAY_SIM_COLLIDER_PLANE) {
            ClayVec3 n = clay::ext::math::Normalize(col.half_extents);
            if (clay::ext::math::Length(n) < 1e-5f)
                n = {0.0f, 1.0f, 0.0f};
            const float signedDist = clay::ext::math::Dot(
                clay::ext::math::Sub(p, col.center), n);
            if (signedDist < 0.0f)
                p = clay::ext::math::Add(p, clay::ext::math::Mul(n, -signedDist));
        } else if (col.kind == CLAY_SIM_COLLIDER_SPHERE) {
            const ClayVec3 delta = clay::ext::math::Sub(p, col.center);
            const float dist = clay::ext::math::Length(delta);
            const float minR = std::max(0.001f, col.radius);
            if (dist < minR) {
                const ClayVec3 dir = dist > 1e-5f
                    ? clay::ext::math::Mul(delta, 1.0f / dist)
                    : ClayVec3{0.0f, 1.0f, 0.0f};
                p = clay::ext::math::Add(col.center, clay::ext::math::Mul(dir, minR));
            }
        } else if (col.kind == CLAY_SIM_COLLIDER_BOX) {
            const ClayVec3 rel = clay::ext::math::Sub(p, col.center);
            const float dx = col.half_extents.x - std::fabs(rel.x);
            const float dy = col.half_extents.y - std::fabs(rel.y);
            const float dz = col.half_extents.z - std::fabs(rel.z);
            if (dx > 0.0f && dy > 0.0f && dz > 0.0f) {
                if (dx <= dy && dx <= dz)
                    p.x = col.center.x + (rel.x >= 0.0f ? col.half_extents.x : -col.half_extents.x);
                else if (dy <= dx && dy <= dz)
                    p.y = col.center.y + (rel.y >= 0.0f ? col.half_extents.y : -col.half_extents.y);
                else
                    p.z = col.center.z + (rel.z >= 0.0f ? col.half_extents.z : -col.half_extents.z);
            }
        }
    }
}

class XpbdClothExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        clay::ext::SimSolverSpec<XpbdClothState> spec;
        spec.solverId = "clay.sim.xpbd_cloth";
        spec.displayName = "XPBD Cloth Solver";
        spec.category = "Cloth";
        spec.participatesInTransientBake = true;
        spec.params = {
            {"compliance", "Stretch Compliance", 0.0001, 0.0, 0.1},
            {"damping", "Velocity Damping", 0.02, 0.0, 0.5},
            {"iterations", "Constraint Iterations", 6.0, 1.0, 32.0},
        };

        spec.onReset = [](XpbdClothState& st, const ClaySimStepInput& in,
                          ClaySimStepOutput& out, std::string&) {
            BuildConstraints(st, in);
            st.prevPositions.resize(static_cast<size_t>(out.vertex_count));
            for (uint64_t i = 0; i < out.vertex_count; ++i) {
                if (in.rest_positions)
                    out.positions[i] = in.rest_positions[i];
                st.prevPositions[i] = out.positions[i];
                if (out.velocities)
                    out.velocities[i] = {0.0f, 0.0f, 0.0f};
            }
            return true;
        };

        spec.onSubstep = [](XpbdClothState& st, const ClaySimStepInput& in,
                            ClaySimStepOutput& out, std::string&) {
            if (!out.positions || out.vertex_count == 0)
                return true;
            if (!st.initialized || st.prevPositions.size() != static_cast<size_t>(out.vertex_count))
                BuildConstraints(st, in);

            const uint32_t substeps = std::max(1u, in.substeps);
            const float frameDt = static_cast<float>(
                in.delta_time_seconds > 1e-6 ? in.delta_time_seconds : (1.0 / 60.0));
            const float dt = frameDt / static_cast<float>(substeps);
            const float compliance = static_cast<float>(
                std::max(0.0, clay::ext::ReadSimParam(in, "compliance", 0.0001)));
            const float alpha = compliance / (dt * dt);
            const float damp = std::clamp(
                1.0f - static_cast<float>(clay::ext::ReadSimParam(in, "damping", 0.02)) / static_cast<float>(substeps),
                0.5f, 1.0f);
            const int iters = std::clamp(
                static_cast<int>(clay::ext::ReadSimParam(in, "iterations", 6.0)), 1, 32);

            st.prevPositions.resize(static_cast<size_t>(out.vertex_count));

            auto isPinned = [&](uint64_t idx) -> bool {
                return in.pinned_mask && in.pinned_mask[idx] != 0;
            };

            for (uint32_t s = 0; s < substeps; ++s) {
                // 1. Predict positions under gravity
                for (uint64_t i = 0; i < out.vertex_count; ++i) {
                    st.prevPositions[i] = out.positions[i];
                    if (isPinned(i))
                        continue;
                    ClayVec3 v = out.velocities ? out.velocities[i] : ClayVec3{0.0f, 0.0f, 0.0f};
                    v = clay::ext::math::Mul(clay::ext::math::Add(v, clay::ext::math::Mul(in.gravity, dt)), damp);
                    out.positions[i] = clay::ext::math::Add(out.positions[i], clay::ext::math::Mul(v, dt));
                    if (out.velocities)
                        out.velocities[i] = v;
                }

                // 2. Gauss-Seidel XPBD distance constraints + collider projection
                for (int it = 0; it < iters; ++it) {
                    for (const auto& c : st.constraints) {
                        const float wA = isPinned(c.a) ? 0.0f : 1.0f;
                        const float wB = isPinned(c.b) ? 0.0f : 1.0f;
                        const float wSum = wA + wB;
                        if (wSum <= 0.0f)
                            continue;
                        const ClayVec3 diff = clay::ext::math::Sub(out.positions[c.b], out.positions[c.a]);
                        const float dist = clay::ext::math::Length(diff);
                        if (dist < 1e-6f)
                            continue;
                        const float C = dist - c.restLength;
                        const float lambda = -C / (wSum + alpha);
                        const ClayVec3 dir = clay::ext::math::Mul(diff, 1.0f / dist);
                        if (wA > 0.0f)
                            out.positions[c.a] = clay::ext::math::Sub(
                                out.positions[c.a], clay::ext::math::Mul(dir, lambda * wA));
                        if (wB > 0.0f)
                            out.positions[c.b] = clay::ext::math::Add(
                                out.positions[c.b], clay::ext::math::Mul(dir, lambda * wB));
                    }
                    for (uint64_t i = 0; i < out.vertex_count; ++i) {
                        if (!isPinned(i))
                            ResolveColliders(out.positions[i], in);
                    }
                }

                // 3. Derive XPBD velocities from corrected positions
                if (out.velocities) {
                    const float invDt = 1.0f / dt;
                    for (uint64_t i = 0; i < out.vertex_count; ++i) {
                        if (isPinned(i)) {
                            out.velocities[i] = {0.0f, 0.0f, 0.0f};
                        } else {
                            out.velocities[i] = clay::ext::math::Mul(
                                clay::ext::math::Sub(out.positions[i], st.prevPositions[i]), invDt);
                        }
                    }
                }
            }
            return true;
        };

        if (!sim_.RegisterSolver(host, std::move(spec), error))
            return false;
        host.LogInfo("Loaded official MIT clay.sim.xpbd_cloth.");
        return true;
    }

    void Shutdown() override { sim_.Clear(); }

private:
    clay::ext::SimSolverRegistryHandle sim_;
};

} // namespace

CLAY_REGISTER_EXTENSION(XpbdClothExtension)
