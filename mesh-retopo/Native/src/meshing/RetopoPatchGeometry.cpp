#include "meshing/RetopoPatchGeometry.h"
#include "meshing/RetopoMeshBuilder.h"
#include "meshing/RetopoChartMath.h"

#include <limits>
#include <numeric>
#include <set>

namespace clay::retopo {
using namespace detail;

namespace {
bool FaceHasValidGeometry(const RetopoMeshBuilder& builder, const std::vector<int>& face) {
    const auto& points = builder.Vertices();
    if (face.size() != 4u)
        return false;
    Vec3  normal{};
    float scale = 0.0f;
    for (int vertex : face) {
        if (vertex < 0 || static_cast<size_t>(vertex) >= points.size() || !Finite(points[vertex]))
            return false;
        const auto& point = builder.SurfacePointAt(vertex);
        if (point.hasNormal) {
            if (!Finite(point.normal))
                return false;
            normal += point.normal;
        }
    }
    for (size_t i = 0; i < 4; ++i)
        scale = std::max(scale, (points[face[(i + 1) % 4]] - points[face[i]]).LengthSq());
    if (scale <= 0.0f)
        return false;
    const Vec3 area = AreaVector(points, face);
    if (!Finite(area) || area.LengthSq() <= scale * scale * 1e-12f)
        return false;
    if (normal.LengthSq() < 1e-12f)
        normal = area.Normalized();
    else
        normal = normal.Normalized();
    if (area.Dot(normal) <= scale * 1e-7f)
        return false;
    bool convex = true;
    for (size_t i = 0; i < 4; ++i) {
        const Vec3 a = points[face[(i + 1) % 4]] - points[face[i]];
        const Vec3 b = points[face[(i + 2) % 4]] - points[face[(i + 1) % 4]];
        convex       = convex && a.Cross(b).Dot(normal) >= -scale * 1e-6f;
    }
    if (!convex) {
        const Vec3 plane = area.Normalized(), origin = points[face[0]];
        double     deviation = 0;
        for (int v : face) {
            const double h = (points[v] - origin).Dot(plane);
            deviation      = std::max(deviation, h * h);
        }
        if (deviation <= double(scale) * 1e-12)
            return false;
    }
    auto positive = [&](int a, int b, int c) {
        return (points[face[b]] - points[face[a]]).Cross(points[face[c]] - points[face[a]]).Dot(normal) > scale * 1e-7f;
    };
    return (positive(0, 1, 2) && positive(0, 2, 3)) || (positive(0, 1, 3) && positive(1, 2, 3));
}
} // namespace

bool RetopoFacesHaveValidGeometry(const RetopoMeshBuilder& builder, const std::vector<std::vector<int>>& faces) {
    return std::all_of(faces.begin(), faces.end(),
                       [&](const auto& face) { return FaceHasValidGeometry(builder, face); });
}

void FairRetopoMeshGeometry(RetopoMeshBuilder& builder, const std::vector<std::vector<int>>& faces,
                            std::vector<RetopoFittingDomain>& domains, int iterations, float strength) {

    if (iterations <= 0 || strength <= 0 || faces.empty())
        return;
    const size_t                              count = builder.VertexCount();
    std::vector<std::vector<size_t>>          incident(count);
    std::vector<std::set<int>>                graph(count);
    std::vector<std::map<int, std::set<int>>> wings(count);
    for (size_t f = 0; f < faces.size(); ++f)
        for (size_t j = 0; j < 4; ++j) {
            const int v = faces[f][j], a = faces[f][(j + 1) % 4], b = faces[f][(j + 3) % 4];
            incident[v].push_back(f);
            graph[v].insert(a);
            graph[v].insert(b);
            wings[v][a].insert(b);
            wings[v][b].insert(a);
        }
    struct Stencil {
        std::vector<int>   vertices;
        std::vector<float> weights;
        Vec3               normal;
        double             scale;
    };
    std::vector<Stencil>             stencils;
    std::vector<std::vector<size_t>> affected(count);
    auto                             add = [&](int center, std::vector<int> vertices, std::vector<float> weights) {
        double scale = 0;
        for (int neighbor : graph[center])
            scale += DistanceSq(builder.Vertices()[center], builder.Vertices()[neighbor]);
        scale /= std::max(size_t{1}, graph[center].size());
        const Vec3 normal = builder.SurfacePointAt(center).normal.Normalized();
        if (scale <= 0 || normal.LengthSq() < 0.5f)
            return;
        for (int v : vertices)
            affected[v].push_back(stencils.size());
        stencils.push_back({std::move(vertices), std::move(weights), normal, scale});
    };
    for (size_t v = 0; v < count; ++v) {
        if (incident[v].size() == 4u && graph[v].size() == 4u &&
            std::all_of(wings[v].begin(), wings[v].end(), [](const auto& item) { return item.second.size() == 2u; })) {
            const int a        = *graph[v].begin();
            int       opposite = -1;
            for (int b : graph[v])
                if (b != a && !wings[v][a].contains(b))
                    opposite = b;
            if (opposite >= 0) {
                std::vector<int> other;
                for (int b : graph[v])
                    if (b != a && b != opposite)
                        other.push_back(b);
                add(int(v), {int(v), a, opposite}, {-2, 1, 1});
                add(int(v), {int(v), other[0], other[1]}, {-2, 1, 1});
            }
        } else if (!builder.IsBoundaryVertex(int(v)) && !graph[v].empty()) {
            std::vector<int>   vertices{int(v)};
            std::vector<float> weights{-1};
            for (int b : graph[v]) {
                vertices.push_back(b);
                weights.push_back(1.0f / float(graph[v].size()));
            }
            add(int(v), std::move(vertices), std::move(weights));
        }
    }
    auto stencilEnergy = [&](size_t index, int vertex, Vec3* gradient) {
        const auto& stencil = stencils[index];
        Vec3        residual{};
        float       coefficient = 0;
        const Vec3  origin      = builder.Vertices()[stencil.vertices[0]];
        for (size_t j = 0; j < stencil.vertices.size(); ++j) {
            residual += (builder.Vertices()[stencil.vertices[j]] - origin) * stencil.weights[j];
            if (stencil.vertices[j] == vertex)
                coefficient = stencil.weights[j];
        }
        residual -= stencil.normal * residual.Dot(stencil.normal);
        if (gradient)
            *gradient += residual * float(2 * coefficient / stencil.scale);
        return double(residual.LengthSq()) / stencil.scale;
    };

    struct Location {
        int domain = -1, local = -1;
    };
    std::vector<Location>            locations(count);
    std::vector<std::vector<size_t>> uvIncident(count);
    for (size_t d = 0; d < domains.size(); ++d)
        for (size_t j = 0; j < domains[d].vertices.size(); ++j) {
            const int v = domains[d].vertices[j];
            if (domains[d].hasPoleTarget && domains[d].pinnedPoleLocal == int(j))
                continue;
            if (!builder.IsBoundaryVertex(v))
                locations[v] = {int(d), int(j)};
        }
    for (const auto& domain : domains)
        for (size_t f = 0; f < domain.quads.size(); ++f)
            for (int local : domain.quads[f])
                if (!builder.IsBoundaryVertex(domain.vertices[local]))
                    uvIncident[domain.vertices[local]].push_back(f);
    auto validUV = [](const RetopoFittingDomain& domain, const std::vector<size_t>& incident) {
        for (size_t f : incident) {
            const auto& q  = domain.quads[f];
            const auto& uv = domain.uv;
            if (!((Cross(uv[q[0]], uv[q[1]], uv[q[2]]) > 1e-14 && Cross(uv[q[0]], uv[q[2]], uv[q[3]]) > 1e-14) ||
                  (Cross(uv[q[0]], uv[q[1]], uv[q[3]]) > 1e-14 && Cross(uv[q[1]], uv[q[2]], uv[q[3]]) > 1e-14)))
                return false;
        }
        return true;
    };
    for (int sweep = 0; sweep < std::min(iterations * 2, 64); ++sweep) {
        bool changed = false;
        for (size_t v = 0; v < count; ++v) {
            const auto location = locations[v];
            if (location.domain < 0 || affected[v].empty())
                continue;
            auto&      domain = domains[location.domain];
            auto&      uv     = domain.uv[location.local];
            const auto sample = domain.chart.Evaluate(uv);
            if (!sample)
                continue;
            Vec3   gradient{};
            double before = 0;
            for (size_t j : affected[v])
                before += stencilEnergy(j, int(v), &gradient);
            const RetopoUV g{gradient.Dot(sample->du), gradient.Dot(sample->dv)};
            const double   magnitude = std::hypot(g[0], g[1]);
            if (!std::isfinite(magnitude) || magnitude < 1e-12)
                continue;
            double edge = 0;
            for (int b : graph[v])
                edge += DistanceSq(builder.Vertices()[v], builder.Vertices()[b]);
            edge                = std::sqrt(edge / double(graph[v].size()));
            const double metric = std::max(double(sample->du.Length()), double(sample->dv.Length()));
            if (metric <= 0)
                continue;
            const RetopoUV     savedUV = uv;
            const SurfacePoint saved   = builder.SurfacePointAt(int(v));
            for (int step = 0; step < 12; ++step) {
                const double alpha =
                    std::ldexp(edge * std::clamp(double(strength), 0.0, 0.5) / (metric * magnitude), -step);
                uv                   = {savedUV[0] - g[0] * alpha, savedUV[1] - g[1] * alpha};
                const auto candidate = validUV(domain, uvIncident[v]) ? domain.chart.Evaluate(uv) : std::nullopt;
                if (candidate) {
                    builder.RestoreInteriorSurfacePoint(int(v), candidate->point);
                    double after = 0;
                    for (size_t j : affected[v])
                        after += stencilEnergy(j, int(v), nullptr);
                    if (after < before - std::max(1e-12, before * 1e-7) &&
                        std::all_of(
                            incident[v].begin(), incident[v].end(),
                            [&](size_t f) { return FaceHasValidGeometry(builder, faces[f]); })) {
                        changed = true;
                        break;
                    }
                    builder.RestoreInteriorSurfacePoint(int(v), saved);
                }
                uv = savedUV;
            }
        }
        if (!changed)
            break;
    }
}

bool FitRetopoPatchGeometry(const RetopoPatchPattern& pattern, const std::vector<std::vector<int>>& boundary,
                            RetopoMeshBuilder& builder, const RetopoSurfaceChart& chart,
                            std::vector<std::vector<int>>& faces, std::string& error, size_t& remainingTrialMoves,
                            int qualityIterations, float qualityStrength, RetopoFittingDomain* domain,
                            std::span<const RetopoUV> boundaryUVs, std::optional<Vec3> softPoleTarget) {

    if (!pattern.IsValid() || boundary.size() != pattern.sides.size())
        return false;
    const int                          count = pattern.vertexCount;
    std::vector<int>                   mapping(count, -1);
    std::vector<bool>                  fixed(count, false);
    std::vector<RetopoUV>              uv(count);
    std::vector<std::map<int, double>> graph(count);
    std::vector<std::vector<size_t>>   incident(count);
    size_t                             guide = 0;
    for (size_t k = 0; k < boundary.size(); ++k) {
        if (boundary[k].size() != pattern.sides[k].size())
            return false;
        for (size_t j = 0; j + 1 < boundary[k].size(); ++j) {
            const int v = pattern.sides[k][j];
            mapping[v]  = boundary[k][j];
            fixed[v]    = true;
            uv[v]       = !boundaryUVs.empty() ? boundaryUVs[guide++] : chart.GuideUV(guide++);
        }
    }
    for (size_t f = 0; f < pattern.quads.size(); ++f)
        for (size_t j = 0; j < 4; ++j) {
            const int a = pattern.quads[f][j], b = pattern.quads[f][(j + 1) % 4];
            graph[a][b] = graph[b][a] = 1;
            incident[a].push_back(f);
        }
    std::vector<int> loop;
    for (const auto& side : pattern.sides)
        loop.insert(loop.end(), side.begin(), side.end() - 1);
    const double orientation = chart.SurfaceOrientation();
    Vec3         area{};
    for (const auto& triangle : chart.triangles) {
        const auto& a     = chart.points[triangle[0]];
        const auto& b     = chart.points[triangle[1]];
        const auto& c     = chart.points[triangle[2]];
        const Vec3  cross = (b.world - a.world).Cross(c.world - a.world);
        area += cross;
    }
    const float direction   = orientation < 0 ? -1.0f : 1.0f;
    const Vec3  planeNormal = area.Normalized();
    const Vec3  planeOrigin = chart.points.front().world;
    double      radiusSq = 0, deviationSq = 0;
    auto        includeInPlane = [&](Vec3 p) {
        const Vec3 delta    = p - planeOrigin;
        radiusSq            = std::max(radiusSq, double(delta.LengthSq()));
        const double height = delta.Dot(planeNormal);
        deviationSq         = std::max(deviationSq, height * height);
    };
    for (const auto& p : chart.points)
        includeInPlane(p.world);
    for (int v : loop)
        includeInPlane(builder.Vertices()[mapping[v]]);
    const bool planar = planeNormal.LengthSq() > 0.5f && deviationSq <= radiusSq * 1e-12;
    for (size_t i = 0; planar && i < loop.size(); ++i) {
        const int   v = loop[i];
        const Vec3  a = builder.Vertices()[mapping[loop[(i + loop.size() - 1) % loop.size()]]],
                    b = builder.Vertices()[mapping[v]], c = builder.Vertices()[mapping[loop[(i + 1) % loop.size()]]];
        const float scale = std::max((b - a).LengthSq(), (c - b).LengthSq());
        if (incident[v].size() == 1u && (b - a).Cross(c - b).Dot(planeNormal) < -scale * 1e-6f) {
            error = "Retopo pattern needs another edge at a reflex planar boundary corner.";
            return false;
        }
    }
    if (!SolveDisk(uv, graph, fixed)) {
        error = "Retopo quad layout could not solve its chart system.";
        return false;
    }

    int      pinnedPoleVertex = -1;
    RetopoUV pinnedPoleUV     = {0.0, 0.0};
    bool     appliedPolePin   = false;
    if (softPoleTarget) {
        int bestPoleValence = 0;
        for (int v = 0; v < count; ++v) {
            if (fixed[v])
                continue;
            const int deg = static_cast<int>(graph[v].size());
            if (deg == 4)
                continue;
            if (pinnedPoleVertex < 0 || deg > bestPoleValence) {
                pinnedPoleVertex = v;
                bestPoleValence  = deg;
            }
        }
        if (pinnedPoleVertex >= 0) {
            if (const std::optional<RetopoUV> targetUV = chart.ProjectWorldToUV(*softPoleTarget)) {
                const RetopoUV naturalUV = uv[pinnedPoleVertex];
                auto           uvLayoutValid = [&](const std::vector<RetopoUV>& testUV) {
                    for (const auto& q : pattern.quads) {
                        const bool first = Cross(testUV[q[0]], testUV[q[1]], testUV[q[2]]) > 1e-14 &&
                                           Cross(testUV[q[0]], testUV[q[2]], testUV[q[3]]) > 1e-14;
                        const bool second = Cross(testUV[q[0]], testUV[q[1]], testUV[q[3]]) > 1e-14 &&
                                            Cross(testUV[q[1]], testUV[q[2]], testUV[q[3]]) > 1e-14;
                        if (!first && !second)
                            return false;
                    }
                    for (int v = 0; v < count; ++v)
                        if (!fixed[v] && !chart.Evaluate(testUV[v]))
                            return false;
                    return true;
                };
                for (double alpha : {1.0, 0.85, 0.7, 0.55, 0.4, 0.25, 0.12}) {
                    std::vector<RetopoUV> candUV    = uv;
                    std::vector<bool>     candFixed = fixed;
                    candUV[pinnedPoleVertex]        = {
                        naturalUV[0] + ((*targetUV)[0] - naturalUV[0]) * alpha,
                        naturalUV[1] + ((*targetUV)[1] - naturalUV[1]) * alpha,
                    };
                    candFixed[pinnedPoleVertex] = true;
                    if (SolveDisk(candUV, graph, candFixed) && uvLayoutValid(candUV)) {
                        uv             = std::move(candUV);
                        pinnedPoleUV   = uv[pinnedPoleVertex];
                        appliedPolePin = true;
                        break;
                    }
                }
            }
        }
    }
    const size_t start    = builder.VertexCount();
    auto         rollback = [&] {
        builder.TruncateVertices(start);
        faces.clear();
    };
    for (int v = 0; v < count; ++v)
        if (!fixed[v]) {
            const auto sample = chart.Evaluate(uv[v]);
            if (!sample) {
                rollback();
                error = "Retopo quad layout left its source chart.";
                return false;
            }
            mapping[v] = builder.ProjectedInteriorVertex(sample->point);
        }
    for (const auto& q : pattern.quads) {
        std::vector<int> face;
        for (int v : q)
            face.push_back(mapping[v]);
        if (direction < 0)
            std::reverse(face.begin(), face.end());
        faces.push_back(std::move(face));
    }
    std::vector<double> scales(pattern.quads.size());
    for (size_t f = 0; f < pattern.quads.size(); ++f)
        for (size_t j = 0; j < 4; ++j)
            scales[f] += DistanceSq(builder.Vertices()[mapping[pattern.quads[f][j]]],
                             builder.Vertices()[mapping[pattern.quads[f][(j + 1) % 4]]]) *
                         0.25;
    auto validUV = [&](int vertex) {
        for (size_t f : incident[vertex]) {
            const auto& q = pattern.quads[f];
            const bool first =
                Cross(uv[q[0]], uv[q[1]], uv[q[2]]) > 1e-14 && Cross(uv[q[0]], uv[q[2]], uv[q[3]]) > 1e-14;
            const bool second =
                Cross(uv[q[0]], uv[q[1]], uv[q[3]]) > 1e-14 && Cross(uv[q[1]], uv[q[2]], uv[q[3]]) > 1e-14;
            if (!first && !second)
                return false;
        }
        return true;
    };
    auto minQuadUVMargin = [&](int vertex) {
        double worst = std::numeric_limits<double>::max();
        for (size_t f : incident[vertex]) {
            const auto&  q  = pattern.quads[f];
            const double d1 = std::min(Cross(uv[q[0]], uv[q[1]], uv[q[2]]), Cross(uv[q[0]], uv[q[2]], uv[q[3]]));
            const double d2 = std::min(Cross(uv[q[0]], uv[q[1]], uv[q[3]]), Cross(uv[q[1]], uv[q[2]], uv[q[3]]));
            worst           = std::min(worst, std::max(d1, d2));
        }
        return worst;
    };
    auto allUVValid = [&]() {
        for (int v = 0; v < count; ++v)
            if (!validUV(v))
                return false;
        return true;
    };
    if (!allUVValid()) {
        for (int pass = 0; pass < 64 && !allUVValid(); ++pass) {
            bool improved = false;
            for (int v = 0; v < count; ++v) {
                if (fixed[v] || validUV(v))
                    continue;
                const double   beforeMargin = minQuadUVMargin(v);
                const RetopoUV savedUV      = uv[v];
                RetopoUV       centroid{0.0, 0.0};
                double         wSum = 0.0;
                for (const auto& [nb, w] : graph[v]) {
                    centroid[0] += uv[nb][0] * w;
                    centroid[1] += uv[nb][1] * w;
                    wSum += w;
                }
                if (wSum <= 0.0)
                    continue;
                centroid[0] /= wSum;
                centroid[1] /= wSum;
                RetopoUV bestUV     = savedUV;
                double   bestMargin = beforeMargin;
                for (double alpha : {0.25, 0.5, 0.75, 1.0}) {
                    uv[v] = {savedUV[0] + (centroid[0] - savedUV[0]) * alpha,
                             savedUV[1] + (centroid[1] - savedUV[1]) * alpha};
                    if (!chart.Evaluate(uv[v]))
                        continue;
                    const double m = minQuadUVMargin(v);
                    if (m > bestMargin + 1e-15) {
                        bestMargin = m;
                        bestUV     = uv[v];
                    }
                }
                uv[v] = bestUV;
                if (bestMargin > beforeMargin + 1e-15) {
                    if (const auto s = chart.Evaluate(uv[v])) {
                        builder.RestoreInteriorSurfacePoint(mapping[v], s->point);
                        improved = true;
                    } else {
                        uv[v] = savedUV;
                    }
                }
            }
            if (!improved)
                break;
        }
        std::fill(scales.begin(), scales.end(), 0.0);
        for (size_t f = 0; f < pattern.quads.size(); ++f)
            for (size_t j = 0; j < 4; ++j)
                scales[f] += DistanceSq(builder.Vertices()[mapping[pattern.quads[f][j]]],
                                 builder.Vertices()[mapping[pattern.quads[f][(j + 1) % 4]]]) *
                             0.25;
    }
    if (!allUVValid()) {
        rollback();
        error = "Retopo pattern has a nonconvex initial chart cell.";
        return false;
    }
    auto energy = [&](int vertex, Vec3* gradient, bool quality) {
        double value = 0;
        if (gradient)
            *gradient = {};
        for (size_t f : incident[vertex]) {
            const auto& q = pattern.quads[f];
            Vec3        n{};
            for (int v : q)
                n += builder.SurfacePointAt(mapping[v]).normal;
            n                  = n.Normalized() * direction;
            const double scale = std::max(scales[f], 1e-30);
            for (size_t j = 0; j < 4; ++j) {
                const int    a = q[j], b = q[(j + 1) % 4], c = q[(j + 2) % 4];
                const Vec3   pa = builder.Vertices()[mapping[a]], pb = builder.Vertices()[mapping[b]],
                             pc       = builder.Vertices()[mapping[c]];
                const double jacobian = (pb - pa).Cross(pc - pb).Dot(n) / scale;
                const double deficit  = std::max(0.0, 0.04 - jacobian);
                value += deficit * deficit * 100;
                if (gradient && deficit > 0) {
                    Vec3 derivative{};
                    if (vertex == a)
                        derivative = n.Cross(pc - pb);
                    if (vertex == b)
                        derivative = (pc - pa).Cross(n);
                    if (vertex == c)
                        derivative = n.Cross(pb - pa);
                    *gradient += derivative * float(-200 * deficit / scale);
                }
                if (quality) {
                    const double edge  = (pb - pa).LengthSq() / scale;
                    const double ratio = std::sqrt(std::max(edge, 1e-20));
                    value += 0.002 * std::clamp(double(qualityStrength) / 0.35, 0.0, 3.0) * (ratio - 1) * (ratio - 1);
                    if (gradient && (vertex == a || vertex == b))
                        *gradient += (vertex == a ? pa - pb : pb - pa) *
                                     float(0.004 * std::clamp(double(qualityStrength) / 0.35, 0.0, 3.0) *
                                           (1 - 1 / ratio) / scale);
                }
            }
        }
        return value;
    };

    bool valid         = RetopoFacesHaveValidGeometry(builder, faces);
    int  qualitySweeps = 0;
    for (int sweep = 0; sweep < 512 && remainingTrialMoves > 0; ++sweep) {
        if (valid && (qualitySweeps++ >= qualityIterations || qualityStrength <= 0))
            break;
        bool changed = false;
        for (int v = 0; v < count && remainingTrialMoves > 0; ++v)
            if (!fixed[v] && !(appliedPolePin && v == pinnedPoleVertex && (valid || sweep < 128))) {
                const auto sample = chart.Evaluate(uv[v]);
                if (!sample)
                    continue;
                Vec3         gradient{};
                const double before = energy(v, &gradient, valid);
                RetopoUV     g{gradient.Dot(sample->du), gradient.Dot(sample->dv)};
                const double magnitude = std::hypot(g[0], g[1]);
                if (!std::isfinite(magnitude) || magnitude < 1e-12)
                    continue;
                double radius = 0;
                for (const auto& [j, w] : graph[v])
                    radius += std::hypot(uv[v][0] - uv[j][0], uv[v][1] - uv[j][1]);
                radius /= std::max(size_t{1}, graph[v].size());
                const RetopoUV     savedUV = uv[v];
                const SurfacePoint saved   = builder.SurfacePointAt(mapping[v]);
                for (int step = 0; step < 18 && remainingTrialMoves > 0; ++step) {
                    --remainingTrialMoves;
                    const double alpha   = std::ldexp(radius * 0.3 / magnitude, -step);
                    uv[v]                = {savedUV[0] - g[0] * alpha, savedUV[1] - g[1] * alpha};
                    const auto candidate = validUV(v) ? chart.Evaluate(uv[v]) : std::nullopt;
                    if (candidate) {
                        builder.RestoreInteriorSurfacePoint(mapping[v], candidate->point);
                        if (energy(v, nullptr, valid) < before - std::max(1e-14, before * 1e-9) &&
                            (!valid || std::all_of(incident[v].begin(), incident[v].end(), [&](size_t f) {
                                return FaceHasValidGeometry(builder, faces[f]);
                            }))) {
                            changed = true;
                            break;
                        }
                        builder.RestoreInteriorSurfacePoint(mapping[v], saved);
                    }
                    uv[v] = savedUV;
                }
            }
        const bool nowValid = RetopoFacesHaveValidGeometry(builder, faces);
        if (nowValid && !valid) {
            valid = true;
        }
        if (!changed)
            break;
    }
    if (!RetopoFacesHaveValidGeometry(builder, faces)) {
        rollback();
        error = "Retopo chart fitting could not produce valid straight quad cells with these fixed guides.";
        return false;
    }
    if (domain) {
        domain->vertices        = std::move(mapping);
        domain->uv              = std::move(uv);
        domain->quads           = pattern.quads;
        domain->pinnedPoleLocal = appliedPolePin ? pinnedPoleVertex : -1;
        domain->poleTargetUV    = pinnedPoleUV;
        domain->hasPoleTarget   = appliedPolePin;
    }
    return true;
}
} // namespace clay::retopo
