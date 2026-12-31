/*
 * RetopoGuidedInstantMeshes.cpp
 *
 * Clean-room wrapper around vendored Instant Meshes for field-aligned retopology.
 * Intentionally stays on flat vertex/face buffers and avoids RetopoMathTypes.h
 * because Instant Meshes headers define globals (Vector3f, Ray, BVH, etc.).
 */

// ---- Instant Meshes headers (global namespace, must come first) -------------
#include <common.h>
#include <hierarchy.h>
#include <field.h>
#include <extract.h>
#include <adjacency.h>
#include <normal.h>
#include <bvh.h>
#include <dedge.h>
#include <subdivide.h>
#include <meshstats.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <set>
#include <span>
#include <string>
#include <vector>

#include "meshing/RetopoGuidedInstantMeshes.h"

namespace clay::retopo {
namespace {

bool ImPointInTri2D(double px, double py,
                    double ax, double ay,
                    double bx, double by,
                    double cx, double cy) noexcept {
    const double c1 = (bx - ax) * (py - ay) - (by - ay) * (px - ax);
    const double c2 = (cx - bx) * (py - by) - (cy - by) * (px - bx);
    const double c3 = (ax - cx) * (py - cy) - (ay - cy) * (px - cx);
    return c1 >= -1.0e-12 && c2 >= -1.0e-12 && c3 >= -1.0e-12;
}

void TriangulatePolygonForIm(const float* vertData,
                             size_t numVerts,
                             const std::vector<int>& poly,
                             std::vector<std::array<int, 3>>& outTris) {
    outTris.clear();
    const size_t n = poly.size();
    if (n < 3u)
        return;
    for (int v : poly) {
        if (v < 0 || static_cast<size_t>(v) >= numVerts)
            return;
    }
    if (n == 3u) {
        outTris.push_back({poly[0], poly[1], poly[2]});
        return;
    }
    auto posAt = [&](int idx) -> ::Vector3f {
        const size_t off = static_cast<size_t>(idx) * 3u;
        return ::Vector3f(vertData[off], vertData[off + 1u], vertData[off + 2u]);
    };
    if (n == 4u) {
        const ::Vector3f p0 = posAt(poly[0]), p1 = posAt(poly[1]), p2 = posAt(poly[2]), p3 = posAt(poly[3]);
        const ::Vector3f n02a = (p1 - p0).cross(p2 - p0);
        const ::Vector3f n02b = (p2 - p0).cross(p3 - p0);
        const ::Vector3f n13a = (p2 - p1).cross(p3 - p1);
        const ::Vector3f n13b = (p3 - p1).cross(p0 - p1);
        const float minA02 = std::min(n02a.squaredNorm(), n02b.squaredNorm());
        const float minA13 = std::min(n13a.squaredNorm(), n13b.squaredNorm());
        const bool ok02 = n02a.dot(n02b) >= 0.0f;
        const bool ok13 = n13a.dot(n13b) >= 0.0f;
        if (ok13 && (!ok02 || minA13 > minA02)) {
            outTris.push_back({poly[1], poly[2], poly[3]});
            outTris.push_back({poly[1], poly[3], poly[0]});
        } else {
            outTris.push_back({poly[0], poly[1], poly[2]});
            outTris.push_back({poly[0], poly[2], poly[3]});
        }
        return;
    }

    ::Vector3f normal = ::Vector3f::Zero();
    for (size_t i = 0; i < n; ++i) {
        const ::Vector3f a = posAt(poly[i]);
        const ::Vector3f b = posAt(poly[(i + 1u) % n]);
        normal.x() += (a.y() - b.y()) * (a.z() + b.z());
        normal.y() += (a.z() - b.z()) * (a.x() + b.x());
        normal.z() += (a.x() - b.x()) * (a.y() + b.y());
    }
    if (normal.squaredNorm() <= 1.0e-18f) {
        for (size_t i = 1u; i + 1u < n; ++i)
            outTris.push_back({poly[0], poly[i], poly[i + 1u]});
        return;
    }
    normal.normalize();
    const ::Vector3f ref = std::fabs(normal.y()) < 0.9f ? ::Vector3f(0.0f, 1.0f, 0.0f) : ::Vector3f(1.0f, 0.0f, 0.0f);
    const ::Vector3f uAxis = ref.cross(normal).normalized();
    const ::Vector3f vAxis = normal.cross(uAxis).normalized();
    const ::Vector3f origin = posAt(poly[0]);

    struct V2 { int id; double x; double y; };
    std::vector<V2> ring;
    ring.reserve(n);
    for (int v : poly) {
        const ::Vector3f d = posAt(v) - origin;
        ring.push_back({v, static_cast<double>(d.dot(uAxis)), static_cast<double>(d.dot(vAxis))});
    }
    double area2 = 0.0;
    for (size_t i = 0; i < ring.size(); ++i) {
        const auto& a = ring[i];
        const auto& b = ring[(i + 1u) % ring.size()];
        area2 += a.x * b.y - b.x * a.y;
    }
    const double sign = area2 >= 0.0 ? 1.0 : -1.0;

    while (ring.size() > 3u) {
        bool clipped = false;
        const size_t m = ring.size();
        for (size_t i = 0; i < m; ++i) {
            const auto& prev = ring[(i + m - 1u) % m];
            const auto& curr = ring[i];
            const auto& next = ring[(i + 1u) % m];
            const double ax = prev.x * sign, ay = prev.y;
            const double bx = curr.x * sign, by = curr.y;
            const double cx = next.x * sign, cy = next.y;
            if ((bx - ax) * (cy - ay) - (by - ay) * (cx - ax) <= 1.0e-12)
                continue;
            bool blocked = false;
            for (size_t j = 0; j < m; ++j) {
                if (j == i || j == (i + m - 1u) % m || j == (i + 1u) % m)
                    continue;
                if (ImPointInTri2D(ring[j].x * sign, ring[j].y, ax, ay, bx, by, cx, cy)) {
                    blocked = true;
                    break;
                }
            }
            if (blocked)
                continue;
            outTris.push_back({prev.id, curr.id, next.id});
            ring.erase(ring.begin() + static_cast<std::ptrdiff_t>(i));
            clipped = true;
            break;
        }
        if (!clipped) {
            for (size_t i = 1u; i + 1u < ring.size(); ++i)
                outTris.push_back({ring[0].id, ring[i].id, ring[i + 1u].id});
            return;
        }
    }
    if (ring.size() == 3u)
        outTris.push_back({ring[0].id, ring[1].id, ring[2].id});
}

} // namespace

GuidedInstantMeshesResult RunGuidedInstantMeshesRaw(
    const float* vertData, size_t numVerts,
    const std::vector<std::vector<int>>& faces,
    const std::vector<GuidedRetopoGuidePolyline>& guides,
    const GuidedInstantMeshesParams& params) {
    GuidedInstantMeshesResult result;
    if (!vertData || numVerts < 3u || faces.empty()) {
        result.error = "Input mesh is too small for Field Guided retopology.";
        return result;
    }

    for (size_t fi = 0; fi < faces.size(); ++fi) {
        for (int vi : faces[fi]) {
            if (vi < 0 || static_cast<size_t>(vi) >= numVerts) {
                result.error = "Input mesh contains an out-of-range vertex index.";
                return result;
            }
        }
    }

    try {
        MatrixXf V_orig(3, numVerts);
        for (size_t i = 0; i < numVerts; ++i) {
            const float x = vertData[i * 3u + 0u];
            const float y = vertData[i * 3u + 1u];
            const float z = vertData[i * 3u + 2u];
            if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
                result.error = "Input mesh contains non-finite vertex coordinates.";
                return result;
            }
            V_orig(0, i) = x;
            V_orig(1, i) = y;
            V_orig(2, i) = z;
        }

        std::vector<std::array<int, 3>> triangles;
        std::vector<std::array<int, 3>> faceTriangles;
        for (const auto& fv : faces) {
            TriangulatePolygonForIm(vertData, numVerts, fv, faceTriangles);
            triangles.insert(triangles.end(), faceTriangles.begin(), faceTriangles.end());
        }
        if (triangles.empty()) {
            result.error = "Input mesh has no valid triangles.";
            return result;
        }

        MatrixXu F_orig(3, triangles.size());
        for (size_t ti = 0; ti < triangles.size(); ++ti) {
            F_orig(0, ti) = static_cast<uint32_t>(triangles[ti][0]);
            F_orig(1, ti) = static_cast<uint32_t>(triangles[ti][1]);
            F_orig(2, ti) = static_cast<uint32_t>(triangles[ti][2]);
        }

        ::MeshStats origStats = compute_mesh_stats(F_orig, V_orig, params.deterministic);
        const float diag      = std::max((origStats.mAABB.max - origStats.mAABB.min).norm(), 1.0e-4f);

        MatrixXf N_orig;
        {
            VectorXu V2E_o, E2E_o;
            VectorXb b_o, nm_o;
            build_dedge(F_orig, V_orig, V2E_o, E2E_o, b_o, nm_o);
            generate_smooth_normals(F_orig, V_orig, V2E_o, E2E_o, nm_o, N_orig);
        }
        auto bvh = std::make_unique<::BVH>(&F_orig, &V_orig, &N_orig, origStats.mAABB);
        bvh->build();

        const float baseFinalEdge = std::clamp(params.baseEdgeLength, diag * 0.004f, diag * 0.35f);
        const float adapt         = std::clamp(params.adaptiveDensity, 0.0f, 1.0f);
        const float solverScale   = params.pureQuad ? (baseFinalEdge * 2.0f) : baseFinalEdge;

        MatrixXf V = V_orig;
        MatrixXu F = F_orig;
        VectorXu V2E, E2E;
        VectorXb boundary, nonManifold;

        const float minExpectedSolverScale = solverScale * (1.0f - 0.72f * adapt);
        const float targetSubdivEdge =
            std::max(std::min(minExpectedSolverScale * 0.45f, static_cast<float>(origStats.mAverageEdgeLength) * 2.0f),
                     diag * 0.005f);
        if (origStats.mMaximumEdgeLength > targetSubdivEdge * 1.15f && V.cols() < 35000) {
            build_dedge(F, V, V2E, E2E, boundary, nonManifold);
            subdivide(F, V, V2E, E2E, boundary, nonManifold, targetSubdivEdge, params.deterministic);
        }
        const ::MeshStats subdivStats = compute_mesh_stats(F, V, params.deterministic);
        const float avgSubdivEdge = std::max(static_cast<float>(subdivStats.mAverageEdgeLength), diag * 1.0e-4f);

        build_dedge(F, V, V2E, E2E, boundary, nonManifold);
        AdjacencyMatrix adj = generate_adjacency_matrix_uniform(F, V2E, E2E, nonManifold);

        MatrixXf           N;
        std::set<uint32_t> crease_in, crease_out;
        std::set<uint32_t> boundary_in, boundary_out;
        for (uint32_t i = 0; i < 3u * static_cast<uint32_t>(F.cols()); ++i) {
            if (E2E[i] == INVALID) {
                boundary_in.insert(F(i % 3u, i / 3u));
                boundary_in.insert(F((i + 1u) % 3u, i / 3u));
            }
        }
        if (params.creaseAngle >= 0.0f)
            generate_crease_normals(F, V, V2E, E2E, boundary, nonManifold, params.creaseAngle, N, crease_in);
        else
            generate_smooth_normals(F, V, V2E, E2E, nonManifold, N);

        VectorXf A;
        compute_dual_vertex_areas(F, V, V2E, E2E, nonManifold, A);

        const uint32_t nv = static_cast<uint32_t>(V.cols());

        VectorXf S0(nv);
        S0.setConstant(solverScale);
        float maxSolverScale = solverScale;

        if (adapt > 1.0e-4f) {
            constexpr float kPiF   = 3.14159265358979323846f;
            const float     minE   = std::max(baseFinalEdge * 0.24f, diag * 0.003f);
            const float     maxE   = baseFinalEdge * 1.60f;
            const float     rayEps = std::max(static_cast<float>(origStats.mAverageEdgeLength) * 0.15f, diag * 1.0e-4f);

            std::vector<float> kappa(nv, 0.0f);
            for (uint32_t i = 0; i < nv; ++i) {
                const ::Vector3f pi = V.col(i);
                const ::Vector3f ni = N.col(i);
                double           sum = 0.0;
                int              cnt = 0;
                for (Link* link = adj[i]; link != adj[i + 1]; ++link) {
                    const uint32_t j = link->id;
                    const float    d = (V.col(j) - pi).norm();
                    if (d <= 1.0e-6f)
                        continue;
                    const float dp = std::clamp(ni.dot(N.col(j)), -1.0f, 1.0f);
                    sum += static_cast<double>(std::acos(dp) / d);
                    ++cnt;
                }
                kappa[i] = cnt > 0 ? static_cast<float>(sum / cnt) : 0.0f;
            }
            for (int pass = 0; pass < 4; ++pass) {
                std::vector<float> next = kappa;
                for (uint32_t i = 0; i < nv; ++i) {
                    float sum = kappa[i];
                    int   cnt = 1;
                    for (Link* link = adj[i]; link != adj[i + 1]; ++link) {
                        sum += kappa[link->id];
                        ++cnt;
                    }
                    next[i] = sum / static_cast<float>(cnt);
                }
                kappa.swap(next);
            }

            std::vector<float> thickness(nv, -1.0f);
            for (uint32_t i = 0; i < nv; ++i) {
                const ::Vector3f pi = V.col(i);
                const ::Vector3f ni = N.col(i);
                ::Ray            ray(pi - ni * rayEps, -ni, 0.0f, diag * 0.65f);
                uint32_t         hitTri = 0;
                ::Float          hitT   = 0.0f;
                if (bvh->rayIntersect(ray, hitTri, hitT) && hitT > rayEps * 0.5f && hitTri < static_cast<uint32_t>(F_orig.cols())) {
                    const ::Vector3f v0 = V_orig.col(F_orig(0, hitTri));
                    const ::Vector3f v1 = V_orig.col(F_orig(1, hitTri));
                    const ::Vector3f v2 = V_orig.col(F_orig(2, hitTri));
                    ::Vector3f       fn = (v1 - v0).cross(v2 - v0);
                    if (fn.squaredNorm() > 1.0e-14f) {
                        fn.normalize();
                        if (fn.dot(ni) < -0.25f)
                            thickness[i] = hitT + rayEps;
                    }
                }
            }
            for (int pass = 0; pass < 4; ++pass) {
                std::vector<float> next = thickness;
                for (uint32_t i = 0; i < nv; ++i) {
                    float sum = thickness[i] > 0.0f ? thickness[i] : 0.0f;
                    int   cnt = thickness[i] > 0.0f ? 1 : 0;
                    for (Link* link = adj[i]; link != adj[i + 1]; ++link) {
                        if (thickness[link->id] > 0.0f) {
                            sum += thickness[link->id];
                            ++cnt;
                        }
                    }
                    if (cnt > 0)
                        next[i] = sum / static_cast<float>(cnt);
                }
                thickness.swap(next);
            }

            const float sagittaEps = std::max(baseFinalEdge * 0.11f, diag * 0.0005f);
            for (uint32_t i = 0; i < nv; ++i) {
                const float sCurv  = kappa[i] > 1.0e-5f ? std::sqrt(8.0f * sagittaEps / kappa[i]) : maxE;
                const float sThick = thickness[i] > 1.0e-5f ? (kPiF * thickness[i] / 10.0f) : maxE;
                const float eAdapt = std::clamp(std::min(sCurv, sThick), minE, maxE);
                const float eFinal = baseFinalEdge * (1.0f - adapt) + eAdapt * adapt;
                S0[i]              = params.pureQuad ? (eFinal * 2.0f) : eFinal;
            }

            constexpr float kGradLimit = 0.16f;
            for (int pass = 0; pass < 8; ++pass) {
                for (uint32_t i = 0; i < nv; ++i) {
                    const ::Vector3f pi = V.col(i);
                    for (Link* link = adj[i]; link != adj[i + 1]; ++link) {
                        const uint32_t j = link->id;
                        const float    d = (V.col(j) - pi).norm();
                        const float    b = S0[j] + kGradLimit * d;
                        if (S0[i] > b)
                            S0[i] = b;
                    }
                }
            }
            for (int pass = 0; pass < 3; ++pass) {
                VectorXf next = S0;
                for (uint32_t i = 0; i < nv; ++i) {
                    float sum = S0[i];
                    int   cnt = 1;
                    for (Link* link = adj[i]; link != adj[i + 1]; ++link) {
                        sum += S0[link->id];
                        ++cnt;
                    }
                    next[i] = sum / static_cast<float>(cnt);
                }
                S0.swap(next);
            }
            const float minSafeScale = std::max(minE, 1.0e-5f);
            for (uint32_t i = 0; i < nv; ++i) {
                if (!std::isfinite(S0[i]) || S0[i] < minSafeScale)
                    S0[i] = minSafeScale;
            }
            maxSolverScale = S0.maxCoeff();
        }

        MultiResolutionHierarchy mRes;
        mRes.setE2E(std::move(E2E));
        mRes.setAdj(std::move(adj));
        mRes.setF(std::move(F));
        mRes.setV(std::move(V));
        mRes.setA(std::move(A));
        mRes.setN(std::move(N));
        mRes.setScale(solverScale);
        mRes.build(params.deterministic);
        if (adapt > 1.0e-4f)
            mRes.setVertexScales(S0);
        mRes.resetSolution();

        struct GuideSeg {
            ::Vector3f a, b, tangent, normal;
            bool       hasNormal = false;
            bool       hardEdge  = false;
        };
        std::vector<GuideSeg> hardSegs;
        std::vector<GuideSeg> flowSegs;
        for (const GuidedRetopoGuidePolyline& g : guides) {
            const size_t nPts = g.points.size() / 3u;
            if (nPts < 2u)
                continue;
            const bool   hasN = g.normals.size() == g.points.size();
            const size_t nSeg = g.closed ? nPts : (nPts - 1u);
            for (size_t i = 0; i < nSeg; ++i) {
                const size_t     i1 = (i + 1u) % nPts;
                const ::Vector3f a(g.points[i * 3u], g.points[i * 3u + 1u], g.points[i * 3u + 2u]);
                const ::Vector3f b(g.points[i1 * 3u], g.points[i1 * 3u + 1u], g.points[i1 * 3u + 2u]);
                const float      len = (b - a).norm();
                if (len <= 1.0e-6f)
                    continue;
                ::Vector3f gn(0.0f, 1.0f, 0.0f);
                bool       okN = false;
                if (hasN) {
                    gn = ::Vector3f(g.normals[i * 3u] + g.normals[i1 * 3u],
                                    g.normals[i * 3u + 1u] + g.normals[i1 * 3u + 1u],
                                    g.normals[i * 3u + 2u] + g.normals[i1 * 3u + 2u]);
                    if (gn.squaredNorm() > 1.0e-12f) {
                        gn.normalize();
                        okN = true;
                    }
                }
                GuideSeg seg{a, b, (b - a) / len, gn, okN, g.hardEdge};
                if (g.hardEdge)
                    hardSegs.push_back(seg);
                else
                    flowSegs.push_back(seg);
            }
        }

        const bool hasConstraints = params.alignToBoundaries || !hardSegs.empty() || !flowSegs.empty();
        if (hasConstraints) {
            mRes.clearConstraints();

            if (params.alignToBoundaries) {
                for (uint32_t i = 0; i < 3u * static_cast<uint32_t>(mRes.F().cols()); ++i) {
                    if (mRes.E2E()[i] == INVALID) {
                        const uint32_t   i0   = mRes.F()(i % 3u, i / 3u);
                        const uint32_t   i1   = mRes.F()((i + 1u) % 3u, i / 3u);
                        const ::Vector3f p0   = mRes.V().col(i0);
                        const ::Vector3f p1   = mRes.V().col(i1);
                        ::Vector3f       edge = p1 - p0;
                        if (edge.squaredNorm() > 1.0e-12f) {
                            edge.normalize();
                            mRes.CO().col(i0) = p0;
                            mRes.CO().col(i1) = p1;
                            mRes.CQ().col(i0) = mRes.CQ().col(i1) = edge;
                            mRes.CQw()[i0] = mRes.CQw()[i1] = 1.0f;
                            mRes.COw()[i0] = mRes.COw()[i1] = 1.0f;
                        }
                    }
                }
            }

            auto closestOnSeg = [](const ::Vector3f& p, const ::Vector3f& a, const ::Vector3f& b, ::Vector3f& outQ) {
                const ::Vector3f ab    = b - a;
                const float      denom = ab.squaredNorm();
                float            t     = 0.0f;
                if (denom > 1.0e-14f)
                    t = std::clamp((p - a).dot(ab) / denom, 0.0f, 1.0f);
                outQ = a + ab * t;
                return (p - outQ).squaredNorm();
            };

            if (!hardSegs.empty()) {
                ::Vector3f hardMin = hardSegs[0].a.cwiseMin(hardSegs[0].b);
                ::Vector3f hardMax = hardSegs[0].a.cwiseMax(hardSegs[0].b);
                for (const GuideSeg& s : hardSegs) {
                    hardMin = hardMin.cwiseMin(s.a).cwiseMin(s.b);
                    hardMax = hardMax.cwiseMax(s.a).cwiseMax(s.b);
                }
                const float maxOrientR = std::max(maxSolverScale * 0.55f, avgSubdivEdge * 1.6f);
                hardMin.array() -= maxOrientR;
                hardMax.array() += maxOrientR;

                for (uint32_t i = 0; i < nv; ++i) {
                    const ::Vector3f pi = mRes.V().col(i);
                    if ((pi.array() < hardMin.array()).any() || (pi.array() > hardMax.array()).any())
                        continue;
                    const ::Vector3f ni       = mRes.N().col(i);
                    const float      orientR  = std::max(mRes.vertexScale(0, i) * 0.55f, avgSubdivEdge * 1.6f);
                    const float      posLockR = std::max(mRes.vertexScale(0, i) * 0.22f, avgSubdivEdge * 1.15f);
                    float            bestSq   = orientR * orientR;
                    ::Vector3f       bestQ    = pi;
                    ::Vector3f       bestTan  = ::Vector3f::Zero();
                    bool             found    = false;
                    for (const GuideSeg& s : hardSegs) {
                        if (s.hasNormal && s.normal.dot(ni) < 0.25f)
                            continue;
                        ::Vector3f  q;
                        const float dSq = closestOnSeg(pi, s.a, s.b, q);
                        if (dSq < bestSq) {
                            bestSq  = dSq;
                            bestQ   = q;
                            bestTan = s.tangent;
                            found   = true;
                        }
                    }
                    if (found) {
                        ::Vector3f tProj = bestTan - ni * ni.dot(bestTan);
                        if (tProj.squaredNorm() > 1.0e-10f) {
                            tProj.normalize();
                            mRes.CQ().col(i) = tProj;
                            mRes.CQw()[i]    = 1.0f;
                            if (bestSq <= posLockR * posLockR) {
                                mRes.CO().col(i) = bestQ;
                                mRes.COw()[i]    = 1.0f;
                                crease_in.insert(i);
                            }
                        }
                    }
                }
            }

            if (!flowSegs.empty()) {
                const float strength   = std::clamp(params.guideStrength, 0.05f, 1.0f);
                const float falloffRad = std::max(solverScale * 2.5f, diag * 0.085f);
                const float falloffSq  = falloffRad * falloffRad;
                ::Vector3f  flowMin    = flowSegs[0].a.cwiseMin(flowSegs[0].b);
                ::Vector3f  flowMax    = flowSegs[0].a.cwiseMax(flowSegs[0].b);
                for (const GuideSeg& s : flowSegs) {
                    flowMin = flowMin.cwiseMin(s.a).cwiseMin(s.b);
                    flowMax = flowMax.cwiseMax(s.a).cwiseMax(s.b);
                }
                flowMin.array() -= falloffRad;
                flowMax.array() += falloffRad;

                for (uint32_t i = 0; i < nv; ++i) {
                    if (mRes.CQw()[i] > 0.0f)
                        continue;
                    const ::Vector3f pi = mRes.V().col(i);
                    if ((pi.array() < flowMin.array()).any() || (pi.array() > flowMax.array()).any())
                        continue;
                    const ::Vector3f ni      = mRes.N().col(i);
                    float            bestSq  = falloffSq;
                    ::Vector3f       bestTan = ::Vector3f::Zero();
                    bool             found   = false;
                    for (const GuideSeg& s : flowSegs) {
                        if (s.hasNormal && s.normal.dot(ni) < 0.20f)
                            continue;
                        ::Vector3f  q;
                        const float dSq = closestOnSeg(pi, s.a, s.b, q);
                        if (dSq < bestSq) {
                            bestSq  = dSq;
                            bestTan = s.tangent;
                            found   = true;
                        }
                    }
                    if (found) {
                        ::Vector3f tProj = bestTan - ni * ni.dot(bestTan);
                        if (tProj.squaredNorm() > 1.0e-10f) {
                            tProj.normalize();
                            const float f    = 1.0f - std::sqrt(bestSq) / falloffRad;
                            const float w    = std::clamp(strength * f * f, 0.08f, 0.92f);
                            mRes.CQ().col(i) = tProj;
                            mRes.CQw()[i]    = w;
                        }
                    }
                }
            }

            mRes.propagateConstraints(4, 4);
        }

        Optimizer optimizer(mRes, false);
        optimizer.setRoSy(4);
        optimizer.setPoSy(4);
        optimizer.setExtrinsic(params.extrinsic);

        optimizer.optimizeOrientations(-1);
        optimizer.notify();
        optimizer.wait();

        optimizer.optimizePositions(-1);
        optimizer.notify();
        optimizer.wait();

        optimizer.shutdown();

        MatrixXf                             O_extr, N_extr, Nf_extr;
        std::vector<std::vector<TaggedLink>> adj_extr;

        extract_graph(mRes, params.extrinsic, 4, 4, adj_extr, O_extr, N_extr,
                      crease_in, crease_out, params.deterministic, true, true, true,
                      &boundary_in, &boundary_out);

        MatrixXu F_extr;
        extract_faces(adj_extr, O_extr, N_extr, Nf_extr, F_extr, 4,
                      maxSolverScale, crease_out, true, params.pureQuad,
                      bvh.get(), params.smoothIterations, &boundary_out);

        const size_t outNv = static_cast<size_t>(O_extr.cols());
        result.vertices.resize(outNv * 3u);
        for (size_t i = 0; i < outNv; ++i) {
            result.vertices[i * 3u + 0u] = O_extr(0, i);
            result.vertices[i * 3u + 1u] = O_extr(1, i);
            result.vertices[i * 3u + 2u] = O_extr(2, i);
        }

        const size_t   outNf = static_cast<size_t>(F_extr.cols());
        const uint32_t rows  = static_cast<uint32_t>(F_extr.rows());
        result.faces.reserve(outNf);
        result.quadCount = 0;
        result.triCount  = 0;
        for (size_t fi = 0; fi < outNf; ++fi) {
            if (rows == 4u && F_extr(2, fi) == F_extr(3, fi)) {
                result.faces.push_back({static_cast<int>(F_extr(0, fi)),
                                        static_cast<int>(F_extr(1, fi)),
                                        static_cast<int>(F_extr(2, fi))});
                ++result.triCount;
            } else if (rows == 4u) {
                result.faces.push_back({static_cast<int>(F_extr(0, fi)),
                                        static_cast<int>(F_extr(1, fi)),
                                        static_cast<int>(F_extr(2, fi)),
                                        static_cast<int>(F_extr(3, fi))});
                ++result.quadCount;
            } else {
                result.faces.push_back({static_cast<int>(F_extr(0, fi)),
                                        static_cast<int>(F_extr(1, fi)),
                                        static_cast<int>(F_extr(2, fi))});
                ++result.triCount;
            }
        }
        result.success = !result.vertices.empty() && !result.faces.empty();
    } catch (const std::exception& e) {
        result.error   = std::string("Field Guided Instant Meshes error: ") + e.what();
        result.success = false;
    }

    return result;
}

} // namespace clay::retopo
