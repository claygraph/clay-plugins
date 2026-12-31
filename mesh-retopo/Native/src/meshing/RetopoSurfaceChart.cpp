#include "meshing/RetopoSurfaceChart.h"
#include "meshing/RetopoChartMath.h"
#include "CDT.h"

#include <limits>
#include <numeric>
#include <queue>
#include <set>

namespace clay::retopo {
using namespace detail;

bool RetopoSurfaceChart::BuildProxy(std::span<const SurfacePoint> guides, std::string& error) {
    *this = {};
    if (guides.size() < 3 || guides.size() > 250000) {
        error = "Retopo proxy chart needs a bounded polygon boundary with at least three points.";
        return false;
    }
    for (const auto& point : guides) {
        if (!Finite(point.world) || (point.hasNormal && !Finite(point.normal))) {
            error = "Retopo proxy chart boundary contains non-finite geometry.";
            return false;
        }
    }
    std::vector<Vec3> polygon;
    polygon.reserve(guides.size());
    for (const auto& p : guides)
        polygon.push_back(p.world);
    Vec3       area{};
    const Vec3 origin   = polygon.front();
    float      diameter = 0;
    for (size_t i = 0; i < polygon.size(); ++i) {
        area += (polygon[i] - origin).Cross(polygon[(i + 1) % polygon.size()] - origin);
        diameter = std::max(diameter, (polygon[i] - origin).Length());
        points.push_back(guides[i]);
        boundary.push_back(static_cast<int>(i));
        guideVertices.push_back(static_cast<int>(i));
    }
    if (!Finite(area) || !std::isfinite(diameter) || diameter <= 0 ||
        area.LengthSq() <= diameter * diameter * diameter * diameter * 1e-12f) {
        error = "Retopo proxy chart has a degenerate boundary.";
        return false;
    }
    const Vec3 normal = area.Normalized();
    const int                     axis = std::abs(normal.x) >= std::max(std::abs(normal.y), std::abs(normal.z))
                                             ? 0
                                             : (std::abs(normal.y) >= std::abs(normal.z) ? 1 : 2);
    std::vector<CDT::V2d<double>> coords;
    std::vector<CDT::Edge>        constraints;
    for (size_t i = 0; i < polygon.size(); ++i) {
        const double x = (double(polygon[i].x) - origin.x) / diameter;
        const double y = (double(polygon[i].y) - origin.y) / diameter;
        const double z = (double(polygon[i].z) - origin.z) / diameter;
        coords.emplace_back(axis == 0 ? y : x, axis == 2 ? y : z);
        constraints.emplace_back(static_cast<CDT::VertInd>(i), static_cast<CDT::VertInd>((i + 1) % polygon.size()));
    }
    try {
        CDT::Triangulation<double> cdt(CDT::VertexInsertionOrder::AsProvided);
        cdt.insertVertices(coords);
        cdt.insertEdges(constraints);
        cdt.eraseOuterTrianglesAndHoles();
        for (const auto& t : cdt.triangles)
            triangles.push_back({int(t.vertices[0]), int(t.vertices[1]), int(t.vertices[2])});
    } catch (const std::exception& e) {
        error = std::string("Retopo proxy chart boundary: ") + e.what();
        return false;
    }
    for (auto& p : points) {
        if (!p.hasNormal) {
            p.normal    = normal;
            p.hasNormal = true;
        }
    }
    for (int pass = 0; pass < 2; ++pass) {
        std::vector<std::array<int, 3>> refined;
        for (const auto& t : triangles) {
            SurfacePoint p;
            p.world     = (points[t[0]].world + points[t[1]].world + points[t[2]].world) / 3.0f;
            p.normal    = (points[t[0]].normal + points[t[1]].normal + points[t[2]].normal).Normalized();
            p.hasNormal = true;
            if (points.size() >= 250000) {
                error = "Retopo proxy chart exceeds the surface chart vertex budget.";
                return false;
            }
            const int v = static_cast<int>(points.size());
            points.push_back(p);
            refined.push_back({t[0], t[1], v});
            refined.push_back({t[1], t[2], v});
            refined.push_back({t[2], t[0], v});
        }
        triangles = std::move(refined);
    }
    return Parameterize(error);
}

double RetopoSurfaceChart::SurfaceOrientation() const {
    if (referenceTriangleAreas.size() == triangles.size() && !referenceTriangleAreas.empty())
        return std::accumulate(referenceTriangleAreas.begin(), referenceTriangleAreas.end(), 0.0);
    double orientation = 0;
    for (const auto& t : triangles) {
        const auto& a = points[t[0]];
        const auto& b = points[t[1]];
        const auto& c = points[t[2]];
        const Vec3  normal =
            (a.hasNormal ? a.normal : Vec3{}) + (b.hasNormal ? b.normal : Vec3{}) + (c.hasNormal ? c.normal : Vec3{});
        if (normal.LengthSq() > 1e-12f)
            orientation += (b.world - a.world).Cross(c.world - a.world).Dot(normal.Normalized());
    }
    return orientation;
}

int RetopoSurfaceChart::SourceBoundaryOrientation() const {
    if (referenceTriangleAreas.empty() || referenceTriangleAreas.size() != triangles.size())
        return 0;
    const int direction = referenceTriangleAreas.front() > 0 ? 1 : -1;
    for (double area : referenceTriangleAreas)
        if (!std::isfinite(area) || area * direction <= 0)
            return 0;
    return direction;
}

bool RetopoSurfaceChart::Parameterize(std::string& error) {
    return Prepare(error, true);
}
bool RetopoSurfaceChart::OrientDiskTopology(std::string& error) {
    return Prepare(error, false);
}

bool RetopoSurfaceChart::Prepare(std::string& error, bool parameterize) {
    uv_.clear();
    grid_.clear();
    gridSize_ = 0;
    error.clear();
    if (points.empty() || points.size() > 250000u || triangles.empty() || boundary.size() < 3u) {
        error = "Retopo chart is empty or exceeds its work budget.";
        return false;
    }
    std::map<Edge, std::vector<std::pair<int, int>>> uses;
    std::vector<std::map<int, std::set<int>>>        links(points.size());
    std::vector<std::map<int, double>>               graph(points.size());
    std::vector<bool>                                used(points.size(), false), fixed(points.size(), false);
    double                                           length = 0;
    for (size_t k = 0; k < boundary.size(); ++k) {
        const int a = boundary[k], b = boundary[(k + 1) % boundary.size()];
        if (a < 0 || b < 0 || size_t(a) >= points.size() || size_t(b) >= points.size() || fixed[a]) {
            error = "Retopo chart has a repeated or invalid boundary vertex.";
            return false;
        }
        fixed[a] = true;
        length += Distance(points[a].world, points[b].world);
    }
    if (!std::isfinite(length) || length <= 0) {
        error = "Retopo chart has zero boundary length.";
        return false;
    }
    for (size_t f = 0; f < triangles.size(); ++f) {
        const auto& t = triangles[f];
        if (t[0] == t[1] || t[1] == t[2] || t[2] == t[0]) {
            error = "Retopo chart contains a collapsed triangle.";
            return false;
        }
        for (int e = 0; e < 3; ++e) {
            const int a = t[e], b = t[(e + 1) % 3];
            if (a < 0 || b < 0 || size_t(a) >= points.size() || size_t(b) >= points.size() ||
                !Finite(points[a].world) || (points[a].hasNormal && !Finite(points[a].normal))) {
                error = "Retopo chart contains invalid source coordinates.";
                return false;
            }
            used[a]     = true;
            const int c = t[(e + 2) % 3];
            links[a][b].insert(c);
            links[a][c].insert(b);
            uses[detail::Key(a, b)].emplace_back(static_cast<int>(f), a < b ? 1 : -1);
            const Vec3   pa     = points[a].world;
            const Vec3   pb     = points[b].world;
            const Vec3   pc     = points[c].world;
            const double lenAB  = std::max(double(Distance(pa, pb)) / length, 1e-10);
            const Vec3   eAB    = pb - pa;
            const Vec3   eAC    = pc - pa;
            const Vec3   eBA    = pa - pb;
            const Vec3   eBC    = pc - pb;
            auto         halfTan = [](const Vec3& u, const Vec3& v) {
                const double lu = std::sqrt(double(u.LengthSq()));
                const double lv = std::sqrt(double(v.LengthSq()));
                if (lu <= 1e-12 || lv <= 1e-12)
                    return 0.5;
                const double cosT = std::clamp(double(u.Dot(v)) / (lu * lv), -0.999999, 0.999999);
                const double sinT = std::sqrt(std::max(0.0, 1.0 - cosT * cosT));
                return std::clamp(sinT / std::max(1.0 + cosT, 1e-6), 0.1, 10.0);
            };
            const double wA = halfTan(eAB, eAC) / std::max(lenAB, 1e-6);
            const double wB = halfTan(eBA, eBC) / std::max(lenAB, 1e-6);
            graph[a][b] += std::max(0.5 * (wA + wB), 1e-6);
            graph[b][a] += std::max(0.5 * (wA + wB), 1e-6);
        }
    }
    for (size_t v = 0; v < links.size(); ++v) {
        const auto& link = links[v];
        if (link.empty()) {
            error = "Retopo chart has an isolated source vertex.";
            return false;
        }
        int ends = 0;
        for (const auto& [neighbor, next] : link) {
            if (next.size() == 1u)
                ++ends;
            else if (next.size() != 2u) {
                error = "Retopo chart has a nonmanifold source vertex.";
                return false;
            }
        }
        if (ends != (fixed[v] ? 2 : 0)) {
            error = "Retopo chart has an invalid boundary vertex fan.";
            return false;
        }
        std::set<int>    visited;
        std::vector<int> pendingLink{link.begin()->first};
        for (size_t j = 0; j < pendingLink.size(); ++j)
            if (visited.insert(pendingLink[j]).second)
                for (int neighbor : link.at(pendingLink[j]))
                    pendingLink.push_back(neighbor);
        if (visited.size() != link.size()) {
            error = "Retopo chart has a pinched source vertex.";
            return false;
        }
    }
    std::set<Edge> border;
    for (size_t i = 0; i < boundary.size(); ++i)
        border.insert(detail::Key(boundary[i], boundary[(i + 1) % boundary.size()]));
    for (const auto& [edge, faces] : uses)
        if (faces.size() != (border.contains(edge) ? 1u : 2u)) {
            error = "Retopo source region is not a manifold disk bounded by these guides.";
            return false;
        }
    for (const auto& edge : border)
        if (!uses.contains(edge)) {
            error = "Retopo chart is missing a guide edge.";
            return false;
        }
    if (std::count(used.begin(), used.end(), true) != static_cast<ptrdiff_t>(points.size()) ||
        static_cast<long long>(points.size()) - static_cast<long long>(uses.size()) +
                static_cast<long long>(triangles.size()) !=
            1) {
        error = "Retopo source region has holes or disconnected vertices; add a seam.";
        return false;
    }
    std::vector<int> flip(triangles.size(), -1);
    flip[0] = 0;
    std::queue<int> pending;
    pending.push(0);
    while (!pending.empty()) {
        const int f = pending.front();
        pending.pop();
        for (int e = 0; e < 3; ++e) {
            const auto& list = uses[detail::Key(triangles[f][e], triangles[f][(e + 1) % 3])];
            if (list.size() != 2)
                continue;
            const auto mine  = list[0].first == f ? list[0] : list[1];
            const auto other = list[0].first == f ? list[1] : list[0];
            const int  value = flip[f] ^ (mine.second == other.second ? 1 : 0);
            if (flip[other.first] < 0) {
                flip[other.first] = value;
                pending.push(other.first);
            } else if (flip[other.first] != value) {
                error = "Retopo source region is not orientable.";
                return false;
            }
        }
    }
    if (std::find(flip.begin(), flip.end(), -1) != flip.end()) {
        error = "Retopo chart is disconnected.";
        return false;
    }
    const auto first = uses[detail::Key(boundary[0], boundary[1])].front();
    const int  globalFlip =
        (first.second * (flip[first.first] ? -1 : 1) == (boundary[0] < boundary[1] ? 1 : -1)) ? 0 : 1;
    if (!referenceTriangleAreas.empty() && referenceTriangleAreas.size() != triangles.size()) {
        error = "Retopo chart is missing source orientation provenance.";
        return false;
    }
    for (size_t f = 0; f < triangles.size(); ++f) {
        if (!referenceTriangleAreas.empty() &&
            (!std::isfinite(referenceTriangleAreas[f]) || referenceTriangleAreas[f] == 0)) {
            error = "Retopo chart contains a degenerate intrinsic source cell.";
            return false;
        }
        if (flip[f] ^ globalFlip) {
            std::swap(triangles[f][1], triangles[f][2]);
            if (!referenceTriangleAreas.empty())
                referenceTriangleAreas[f] = -referenceTriangleAreas[f];
        }
    }
    if (!parameterize)
        return true;
    for (const auto& t : triangles) {
        const Vec3 area = (points[t[1]].world - points[t[0]].world).Cross(points[t[2]].world - points[t[0]].world);
        if (!Finite(area) || area.LengthSq() <= 0) {
            error = "Retopo chart contains a degenerate source triangle.";
            return false;
        }
    }
    uv_.assign(points.size(), {});
    Vec3       planeNormal{};
    const Vec3 planeOrigin = points[boundary[0]].world;
    for (size_t i = 0; i < boundary.size(); ++i)
        planeNormal += (points[boundary[i]].world - planeOrigin)
                           .Cross(points[boundary[(i + 1) % boundary.size()]].world - planeOrigin);
    planeNormal       = planeNormal.Normalized();
    const Vec3 axis   = (points[boundary[1]].world - planeOrigin).Normalized();
    const Vec3 other  = planeNormal.Cross(axis).Normalized();
    bool       planar = planeNormal.LengthSq() > 0 && other.LengthSq() > 0;
    RetopoUV   lo{std::numeric_limits<double>::max(), std::numeric_limits<double>::max()}, hi{-lo[0], -lo[1]};
    for (size_t i = 0; i < points.size(); ++i) {
        const auto   p = points[i].world;
        const double x = double(p.x) - planeOrigin.x, y = double(p.y) - planeOrigin.y, z = double(p.z) - planeOrigin.z;
        planar = planar && std::abs(x * planeNormal.x + y * planeNormal.y + z * planeNormal.z) <= length * 1e-7;
        uv_[i] = {x * axis.x + y * axis.y + z * axis.z, x * other.x + y * other.y + z * other.z};
        for (size_t k = 0; k < 2; ++k) {
            lo[k] = std::min(lo[k], uv_[i][k]);
            hi[k] = std::max(hi[k], uv_[i][k]);
        }
    }
    const double radius = std::max(hi[0] - lo[0], hi[1] - lo[1]) * 0.5;
    if (radius <= 0)
        planar = false;
    if (planar)
        for (auto& p : uv_)
            for (size_t k = 0; k < 2; ++k)
                p[k] = (p[k] - (lo[k] + hi[k]) * 0.5) / radius;
    double turn = 0;
    for (size_t i = 0; planar && i < boundary.size(); ++i) {
        const auto   a = uv_[boundary[(i + boundary.size() - 1) % boundary.size()]], b = uv_[boundary[i]],
                     c     = uv_[boundary[(i + 1) % boundary.size()]];
        const double cross = Cross(a, b, c), dot = (b[0] - a[0]) * (c[0] - b[0]) + (b[1] - a[1]) * (c[1] - b[1]);
        const double rounding = 1e-7 * (std::hypot(b[0] - a[0], b[1] - a[1]) + std::hypot(c[0] - b[0], c[1] - b[1]));
        if (cross < -rounding)
            planar = false;
        turn += std::atan2(cross, dot);
    }
    planar = planar && std::abs(turn - 6.28318530717958647692) < 1e-5 && boundary.size() <= 2048u;
    for (size_t i = 0; planar && i < boundary.size(); ++i)
        for (size_t j = i + 2; j < boundary.size(); ++j) {
            if (i == 0 && j + 1 == boundary.size())
                continue;
            const auto a = uv_[boundary[i]], b = uv_[boundary[(i + 1) % boundary.size()]], c = uv_[boundary[j]],
                       d = uv_[boundary[(j + 1) % boundary.size()]];
            if (std::max(a[0], b[0]) < std::min(c[0], d[0]) || std::max(c[0], d[0]) < std::min(a[0], b[0]) ||
                std::max(a[1], b[1]) < std::min(c[1], d[1]) || std::max(c[1], d[1]) < std::min(a[1], b[1]))
                continue;
            if (Cross(a, b, c) * Cross(a, b, d) <= 0 && Cross(c, d, a) * Cross(c, d, b) <= 0) {
                planar = false;
                break;
            }
        }
    if (planar)
        for (const auto& t : triangles)
            planar = planar && Cross(uv_[t[0]], uv_[t[1]], uv_[t[2]]) > 1e-18;
    if (!planar) {
        double           distance = 0;
        constexpr double tau      = 6.28318530717958647692;
        for (size_t i = 0; i < boundary.size(); ++i) {
            const double angle = tau * (0.5 * distance / length + 0.5 * double(i) / double(boundary.size()));
            uv_[boundary[i]]   = {std::cos(angle), std::sin(angle)};
            const double edge  = Distance(points[boundary[i]].world, points[boundary[(i + 1) % boundary.size()]].world);
            if (edge / length <= 1e-10) {
                error = "Retopo chart contains coincident guide samples.";
                return false;
            }
            distance += edge;
        }
        if (!SolveDisk(uv_, graph, fixed)) {
            error = "Retopo source parameterization could not solve its Dirichlet system.";
            return false;
        }
    }
    for (const auto& t : triangles)
        if (Cross(uv_[t[0]], uv_[t[1]], uv_[t[2]]) <= 1e-18) {
            error = "Retopo source parameterization collapsed a triangle; split the patch or reduce boundary sampling.";
            return false;
        }
    gridSize_ = std::clamp(int(std::sqrt(double(triangles.size()) / 2)), 4, 128);
    grid_.assign(static_cast<size_t>(gridSize_ * gridSize_), {});
    auto cell = [&](double x) { return std::clamp(int((x + 1) * 0.5 * gridSize_), 0, gridSize_ - 1); };
    for (size_t f = 0; f < triangles.size(); ++f) {
        RetopoUV triangleLo{1, 1}, triangleHi{-1, -1};
        for (int v : triangles[f])
            for (size_t k = 0; k < 2; ++k) {
                triangleLo[k] = std::min(triangleLo[k], uv_[v][k]);
                triangleHi[k] = std::max(triangleHi[k], uv_[v][k]);
            }
        for (int y = cell(triangleLo[1]); y <= cell(triangleHi[1]); ++y)
            for (int x = cell(triangleLo[0]); x <= cell(triangleHi[0]); ++x)
                grid_[static_cast<size_t>(y * gridSize_ + x)].push_back(static_cast<int>(f));
    }
    return true;
}

std::optional<RetopoSurfaceChart::Sample> RetopoSurfaceChart::Evaluate(RetopoUV p) const {
    if (!gridSize_ || !std::isfinite(p[0]) || !std::isfinite(p[1]) || p[0] < -1.00000001 || p[0] > 1.00000001 ||
        p[1] < -1.00000001 || p[1] > 1.00000001)
        return std::nullopt;
    auto cell = [&](double x) { return std::clamp(int((x + 1) * 0.5 * gridSize_), 0, gridSize_ - 1); };
    for (int f : grid_[static_cast<size_t>(cell(p[1]) * gridSize_ + cell(p[0]))]) {
        const auto&  t = triangles[f];
        const auto   a = uv_[t[0]], b = uv_[t[1]], c = uv_[t[2]];
        const double determinant = Cross(a, b, c);
        const double wb = Cross(a, p, c) / determinant, wc = Cross(a, b, p) / determinant, wa = 1 - wb - wc;
        if (std::min({wa, wb, wc}) < -1e-9)
            continue;
        Sample sample;
        sample.point = points[t[0]];
        if (triangleFaces.size() == triangles.size())
            sample.point.faceId = triangleFaces[f];
        const Vec3 ab = points[t[1]].world - points[t[0]].world, ac = points[t[2]].world - points[t[0]].world;
        sample.point.world = points[t[0]].world + ab * float(wb) + ac * float(wc);
        Vec3 normal =
            points[t[0]].normal * float(wa) + points[t[1]].normal * float(wb) + points[t[2]].normal * float(wc);
        if (normal.LengthSq() < 1e-12f)
            normal = ab.Cross(ac);
        sample.point.normal         = normal.Normalized();
        sample.point.hasNormal      = normal.LengthSq() > 1e-12f;
        sample.point.boundaryVertex = {};
        sample.point.boundaryEdge   = {};
        sample.point.boundaryEdgeT  = 0;
        const double invDet = 1.0 / determinant;
        const double dcy    = c[1] - a[1];
        const double dby    = b[1] - a[1];
        const double dbx    = b[0] - a[0];
        const double dcx    = c[0] - a[0];
        sample.du           = {static_cast<float>((double(ab.x) * dcy - double(ac.x) * dby) * invDet),
                               static_cast<float>((double(ab.y) * dcy - double(ac.y) * dby) * invDet),
                               static_cast<float>((double(ab.z) * dcy - double(ac.z) * dby) * invDet)};
        sample.dv           = {static_cast<float>((double(ac.x) * dbx - double(ab.x) * dcx) * invDet),
                               static_cast<float>((double(ac.y) * dbx - double(ab.y) * dcx) * invDet),
                               static_cast<float>((double(ac.z) * dbx - double(ab.z) * dcx) * invDet)};
        if (!Finite(sample.point.world) || !Finite(sample.du) || !Finite(sample.dv))
            return std::nullopt;
        return sample;
    }
    return std::nullopt;
}

std::optional<RetopoUV> RetopoSurfaceChart::ProjectWorldToUV(Vec3 world) const {
    if (triangles.empty() || uv_.size() != points.size() || !Finite(world))
        return std::nullopt;
    double   bestDistSq = std::numeric_limits<double>::max();
    RetopoUV bestUV{};
    bool     found = false;
    for (const auto& t : triangles) {
        const Vec3 a  = points[t[0]].world;
        const Vec3 b  = points[t[1]].world;
        const Vec3 c  = points[t[2]].world;
        const Vec3 ab = b - a;
        const Vec3 ac = c - a;
        const Vec3 ap = world - a;

        const double d1 = double(ab.Dot(ap));
        const double d2 = double(ac.Dot(ap));
        double       w0 = 0.0, w1 = 0.0, w2 = 0.0;
        if (d1 <= 0.0 && d2 <= 0.0) {
            w0 = 1.0;
        } else {
            const Vec3   bp = world - b;
            const double d3 = double(ab.Dot(bp));
            const double d4 = double(ac.Dot(bp));
            if (d3 >= 0.0 && d4 <= d3) {
                w1 = 1.0;
            } else {
                const double vc = d1 * d4 - d3 * d2;
                if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
                    const double v = d1 / std::max(d1 - d3, 1e-30);
                    w0             = 1.0 - v;
                    w1             = v;
                } else {
                    const Vec3   cp = world - c;
                    const double d5 = double(ab.Dot(cp));
                    const double d6 = double(ac.Dot(cp));
                    if (d6 >= 0.0 && d5 <= d6) {
                        w2 = 1.0;
                    } else {
                        const double vb = d5 * d2 - d1 * d6;
                        if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
                            const double w = d2 / std::max(d2 - d6, 1e-30);
                            w0             = 1.0 - w;
                            w2             = w;
                        } else {
                            const double va = d3 * d6 - d5 * d4;
                            if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
                                const double w = (d4 - d3) / std::max((d4 - d3) + (d5 - d6), 1e-30);
                                w1             = 1.0 - w;
                                w2             = w;
                            } else {
                                const double denom = 1.0 / std::max(va + vb + vc, 1e-30);
                                w1                 = vb * denom;
                                w2                 = vc * denom;
                                w0                 = 1.0 - w1 - w2;
                            }
                        }
                    }
                }
            }
        }
        const Vec3   closest = a * float(w0) + b * float(w1) + c * float(w2);
        const double distSq  = double(DistanceSq(world, closest));
        if (distSq < bestDistSq) {
            bestDistSq = distSq;
            bestUV     = {
                uv_[t[0]][0] * w0 + uv_[t[1]][0] * w1 + uv_[t[2]][0] * w2,
                uv_[t[0]][1] * w0 + uv_[t[1]][1] * w1 + uv_[t[2]][1] * w2,
            };
            found = true;
        }
    }
    return found ? std::optional<RetopoUV>(bestUV) : std::nullopt;
}

} // namespace clay::retopo
