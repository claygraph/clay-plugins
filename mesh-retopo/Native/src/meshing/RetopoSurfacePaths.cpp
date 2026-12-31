#include "tool/RetopoSurfaceProjector.h"
#include "tool/RetopoGeometry.h"
#include "meshing/RetopoSurfaceChart.h"
#include "meshing/RetopoTopology.h"
#include "tool/RetopoSymmetry.h"
#include "RetopoMeshIndex.h"
#include "geometrycentral/surface/exact_geodesics.h"
#include "geometrycentral/surface/surface_mesh_factories.h"
#include "geometrycentral/surface/vertex_position_geometry.h"
#include "CDT.h"

#include <algorithm>
#include <limits>
#include <map>
#include <queue>
#include <set>
#include <stdexcept>
#include <tuple>
#include <unordered_map>
#include <unordered_set>

namespace clay::retopo {
namespace gcs = geometrycentral::surface;

namespace {
constexpr uint32_t kInvalidMeshElementId = 0xFFFFFFFFu;

using ChartEdge = std::pair<int, int>;
struct ChartEdgeHash {
    size_t operator()(const ChartEdge& edge) const noexcept {
        return std::hash<uint64_t>{}((uint64_t(uint32_t(edge.first)) << 32) | uint32_t(edge.second));
    }
};

std::vector<gcs::SurfacePoint> TraceLocalPath(gcs::GeodesicAlgorithmExact& exact, gcs::VertexPositionGeometry& geometry,
                                              const gcs::SurfacePoint& start, const gcs::SurfacePoint& end,
                                              double diameter) {
    if (gcs::sharedFace(start, end) != gcs::Face())
        return {start, end};

    const double chord =
        (start.interpolate(geometry.inputVertexPositions) - end.interpolate(geometry.inputVertexPositions)).norm();
    const auto                     sourceFace = start.inSomeFace(), targetFace = end.inSomeFace();
    const double                   maximumRadius = std::max(diameter * 8.0, chord * 1.5);
    double                         radius        = std::max(chord * 1.5, diameter * 0.005);
    std::vector<gcs::SurfacePoint> path;
    for (;;) {
        exact.propagate(sourceFace, radius);
        path = exact.traceBack(targetFace);
        if (path.size() >= 2u || radius >= maximumRadius)
            break;
        radius = std::min(radius * 2.0, maximumRadius);
    }
    if (path.size() < 2u) {
        exact.propagate(sourceFace);
        path = exact.traceBack(targetFace);
    }
    std::reverse(path.begin(), path.end());
    return path;
}

struct PatchReferenceSnapshot {
    std::shared_ptr<const RetopoMeshIndex>                         index;
    RetopoTriangleSurface                                          surface;
    std::vector<geometrycentral::Vector3>                          verts;
    std::vector<std::vector<size_t>>                               tris;
    std::unique_ptr<gcs::SurfaceMesh>                              mesh;
    std::unique_ptr<gcs::VertexPositionGeometry>                   geometry;
    std::unique_ptr<gcs::GeodesicAlgorithmExact>                   exact;
    double                                                         diameter = 1;
    std::map<int, std::vector<int>>                                trianglesByFace;
    std::map<int, std::set<int>>                                   neighborhoods;
    std::vector<SurfacePoint>                                      sourcePoints;
    std::vector<std::array<int, 3>>                                sourceTriangles;
    std::vector<FaceId>                                            sourceFaces;
    std::vector<double>                                            sourceTriangleAreas;
    std::unordered_map<ChartEdge, std::vector<int>, ChartEdgeHash> edgeUses;
    using LocatedKey = std::tuple<float, float, float, float, float, float, bool, uint32_t>;
    std::map<LocatedKey, gcs::SurfacePoint> locatedPoints;
    using TracePointKey = std::tuple<int, size_t, double, double, double>;
    std::map<std::pair<TracePointKey, TracePointKey>, std::vector<gcs::SurfacePoint>> tracedPaths;
    size_t                                                                            memoizedPathPoints = 0;

    std::vector<gcs::SurfacePoint> Trace(const gcs::SurfacePoint& start, const gcs::SurfacePoint& end) {
        if (gcs::sharedFace(start, end) != gcs::Face())
            return {start, end};
        auto key = [](const gcs::SurfacePoint& point) -> TracePointKey {
            if (point.type == gcs::SurfacePointType::Vertex)
                return {int(point.type), point.vertex.getIndex(), 0, 0, 0};
            if (point.type == gcs::SurfacePointType::Edge)
                return {int(point.type), point.edge.getIndex(), point.tEdge, 0, 0};
            return {int(point.type), point.face.getIndex(), point.faceCoords.x, point.faceCoords.y, point.faceCoords.z};
        };
        auto       a = key(start), b = key(end);
        const bool reverse = b < a;
        if (reverse)
            std::swap(a, b);
        const auto found = tracedPaths.find({a, b});
        if (found != tracedPaths.end()) {
            auto path = found->second;
            if (reverse)
                std::reverse(path.begin(), path.end());
            return path;
        }
        auto path = TraceLocalPath(*exact, *geometry, start, end, diameter);
        for (auto& p : path)
            p = Canonical(p);
        if (path.size() >= 2u && tracedPaths.size() < 16384u && memoizedPathPoints + path.size() <= 262144u) {
            auto stored = path;
            if (reverse)
                std::reverse(stored.begin(), stored.end());
            memoizedPathPoints += stored.size();
            tracedPaths.emplace(std::pair{a, b}, std::move(stored));
        }
        return path;
    }

    gcs::SurfacePoint Canonical(const gcs::SurfacePoint& p) const {
        if (p.type == gcs::SurfacePointType::Vertex)
            return p;
        const auto position = p.interpolate(geometry->inputVertexPositions);
        const Vec3 world{float(position.x), float(position.y), float(position.z)};
        const auto face = p.inSomeFace().face;
        for (auto v : face.adjacentVertices()) {
            const auto q = geometry->inputVertexPositions[v];
            if (DistanceSq(world, {float(q.x), float(q.y), float(q.z)}) == 0)
                return gcs::SurfacePoint(v);
        }
        if (p.type == gcs::SurfacePointType::Face)
            for (auto edge : face.adjacentEdges()) {
                const auto   a = geometry->inputVertexPositions[edge.halfedge().vertex()];
                const auto   b = geometry->inputVertexPositions[edge.halfedge().tipVertex()];
                const auto   d = b - a;
                const double t = std::clamp(geometrycentral::dot(position - a, d) / d.norm2(), 0.0, 1.0);
                const auto   q = a + d * t;
                if (DistanceSq(world, {float(q.x), float(q.y), float(q.z)}) == 0)
                    return gcs::SurfacePoint(edge, t);
            }
        return p;
    }

    std::string       objectId;
    gcs::SurfacePoint LocateUncached(const SurfacePoint& p) {
        const float tolerance = static_cast<float>(std::max(diameter * 0.01, 1e-6));
        auto        q         = surface.FindClosestPoint(p.world);
        const auto  hint      = p.objectId == objectId ? index->DenseFace(p.faceId) : std::nullopt;
        if (q && hint) {
            auto [found, inserted] = neighborhoods.emplace(*hint, std::set<int>{*hint});
            if (inserted) {
                std::vector<int> frontier{*hint};
                for (int ring = 0; ring < 8 && !frontier.empty(); ++ring) {
                    std::vector<int> next;
                    for (int f : frontier)
                        for (int neighbor : index->AdjacentFacesDense(f))
                            if (found->second.insert(neighbor).second)
                                next.push_back(neighbor);
                    frontier = std::move(next);
                }
            }
            if (!found->second.contains(q->faceIndex)) {
                double                                    best = double(tolerance) * tolerance;
                std::optional<RetopoTriangleSurfacePoint> localPoint;
                const geometrycentral::Vector3            query{p.world.x, p.world.y, p.world.z};
                for (int face : found->second)
                    for (int t : trianglesByFace[face]) {
                        const geometrycentral::Vector3 v[3] = {verts[tris[t][0]], verts[tris[t][1]], verts[tris[t][2]]};
                        const auto                     ab = v[1] - v[0], ac = v[2] - v[0], ap = query - v[0];
                        const double aa = geometrycentral::dot(ab, ab), cc = geometrycentral::dot(ac, ac),
                                     off = geometrycentral::dot(ab, ac), determinant = aa * cc - off * off;
                        if (determinant <= aa * cc * 1e-14)
                            continue;
                        const double b =
                            (geometrycentral::dot(ap, ab) * cc - geometrycentral::dot(ap, ac) * off) / determinant;
                        const double c =
                            (geometrycentral::dot(ap, ac) * aa - geometrycentral::dot(ap, ab) * off) / determinant;
                        geometrycentral::Vector3 bary{1 - b - c, b, c};
                        if (b < 0 || c < 0 || b + c > 1) {
                            double edgeBest = std::numeric_limits<double>::infinity();
                            for (int e = 0; e < 3; ++e) {
                                const int    next = (e + 1) % 3;
                                const auto   edge = v[next] - v[e];
                                const double at =
                                    std::clamp(geometrycentral::dot(query - v[e], edge) / edge.norm2(), 0.0, 1.0);
                                const double distance = (query - v[e] - edge * at).norm2();
                                if (distance < edgeBest) {
                                    edgeBest   = distance;
                                    bary       = {0, 0, 0};
                                    bary[e]    = 1 - at;
                                    bary[next] = at;
                                }
                            }
                        }
                        const auto   position = v[0] * bary.x + v[1] * bary.y + v[2] * bary.z;
                        const double distance = (position - query).norm2();
                        if (distance >= best)
                            continue;
                        const auto n      = geometry->vertexNormals[mesh->vertex(tris[t][0])] * bary.x +
                                            geometry->vertexNormals[mesh->vertex(tris[t][1])] * bary.y +
                                            geometry->vertexNormals[mesh->vertex(tris[t][2])] * bary.z;
                        const Vec3 normal = Vec3{float(n.x), float(n.y), float(n.z)}.Normalized();
                        if (p.hasNormal && p.normal.Dot(normal) < -0.1f)
                            continue;
                        const auto triangle = *surface.Triangle(t);
                        best                = distance;
                        localPoint = RetopoTriangleSurfacePoint{{float(position.x), float(position.y), float(position.z)},
                                                                {float(bary.x), float(bary.y), float(bary.z)},
                                                                normal,
                                                                float(std::sqrt(distance)),
                                                                t,
                                                                triangle.faceIndex,
                                                                triangle.triangle};
                    }
                if (localPoint)
                    q = localPoint;
            }
        }
        if (!q || q->distance > tolerance)
            throw std::runtime_error("A guide is too far from its reference sheet (distance " +
                                     std::to_string(q ? q->distance : -1) + ", tolerance " + std::to_string(tolerance) +
                                     ").");
        const auto bq     = q->barycentric;
        const auto smooth = geometry->vertexNormals[mesh->vertex(tris[q->triangleIndex][0])] * bq.x +
                            geometry->vertexNormals[mesh->vertex(tris[q->triangleIndex][1])] * bq.y +
                            geometry->vertexNormals[mesh->vertex(tris[q->triangleIndex][2])] * bq.z;
        const Vec3 smoothNormal{float(smooth.x), float(smooth.y), float(smooth.z)};
        if (p.hasNormal && p.normal.Dot(smoothNormal.Normalized()) < -0.1f)
            throw std::runtime_error("A guide normal disagrees with its nearest reference sheet.");
        const auto   f    = mesh->face(static_cast<size_t>(q->triangleIndex));
        const double b[3] = {q->barycentric.x, q->barycentric.y, q->barycentric.z};
        for (size_t k = 0; k < 3; ++k)
            if (b[k] >= 1.0 - 1e-6)
                return gcs::SurfacePoint(mesh->vertex(tris[q->triangleIndex][k]));
        for (size_t k = 0; k < 3; ++k)
            if (b[k] <= 1e-6) {
                const size_t a = (k + 1) % 3, c = (k + 2) % 3;
                auto         edge = mesh->connectingEdge(mesh->vertex(tris[q->triangleIndex][a]),
                                                         mesh->vertex(tris[q->triangleIndex][c]));
                const double t    = b[c] / (b[a] + b[c]);
                return gcs::SurfacePoint(
                    edge, edge.halfedge().vertex().getIndex() == tris[q->triangleIndex][a] ? t : 1.0 - t);
            }
        return gcs::SurfacePoint(f, {b[0], b[1], b[2]});
    }

    gcs::SurfacePoint Locate(const SurfacePoint& p) {
        const auto       normal = p.hasNormal ? p.normal : Vec3{};
        const LocatedKey key{
            p.world.x, p.world.y, p.world.z,   normal.x,
            normal.y,  normal.z,  p.hasNormal, p.objectId == objectId ? p.faceId.value : kInvalidMeshElementId};
        const auto found = locatedPoints.find(key);
        if (found != locatedPoints.end())
            return found->second;
        const auto point = Canonical(LocateUncached(p));
        if (locatedPoints.size() < 65536u)
            locatedPoints.emplace(key, point);
        return point;
    }

    SurfacePoint Sample(const gcs::SurfacePoint& p) const {
        const auto   position = p.interpolate(geometry->inputVertexPositions);
        const auto   normal   = p.interpolate(geometry->vertexNormals);
        SurfacePoint out;
        out.world     = {float(position.x), float(position.y), float(position.z)};
        out.normal    = Vec3{float(normal.x), float(normal.y), float(normal.z)}.Normalized();
        out.hasNormal = out.normal.LengthSq() > 1e-12f;
        out.objectId  = objectId;
        out.faceId    = index->FaceIdAt(surface.Triangle(int(p.inSomeFace().face.getIndex()))->faceIndex);
        return out;
    }

    PatchReferenceSnapshot(std::shared_ptr<const RetopoMeshIndex> reference, const std::string& id) {
        objectId = id;
        index    = std::move(reference);
        if (!index || !index->IsValid() || index->TriIndices().size() / 3u > 1000000u)
            throw std::runtime_error("Reference exceeds the 1,000,000-triangle chart budget.");
        const auto         positions = index->Positions();
        const Mat4         transform = index->WorldTransform();
        std::vector<float> world;
        world.reserve(positions.size());
        for (size_t i = 0; i + 2u < positions.size(); i += 3u) {
            const Vec3 p = transform.TransformPoint({positions[i], positions[i + 1], positions[i + 2]});
            if (!IsFinite(p))
                throw std::runtime_error("Reference has non-finite positions.");
            world.insert(world.end(), {p.x, p.y, p.z});
        }
        std::vector<std::vector<int>> polygons;
        polygons.reserve(index->FaceCount());
        for (size_t i = 0; i < index->FaceCount(); ++i) {
            const auto p = index->FaceVerticesDense(static_cast<int>(i));
            polygons.emplace_back(p.begin(), p.end());
        }
        if (!surface.Build(world, polygons) || surface.TriangleCount() > 1000000u)
            throw std::runtime_error("Reference triangulation is invalid or exceeds the chart budget.");
        std::vector<int> remap(world.size() / 3u, -1);
        verts.reserve(remap.size());
        tris.reserve(surface.TriangleCount());
        for (size_t i = 0; i < surface.TriangleCount(); ++i) {
            std::vector<size_t> tri;
            for (int v : surface.Triangle(static_cast<int>(i))->triangle) {
                if (remap[v] < 0) {
                    remap[v]       = int(verts.size());
                    const size_t j = static_cast<size_t>(v) * 3u;
                    verts.push_back({world[j], world[j + 1], world[j + 2]});
                }
                tri.push_back(size_t(remap[v]));
            }
            tris.push_back(std::move(tri));
        }
        sourceTriangles.reserve(tris.size());
        sourceFaces.reserve(tris.size());
        for (size_t f = 0; f < tris.size(); ++f) {
            sourceTriangles.push_back({int(tris[f][0]), int(tris[f][1]), int(tris[f][2])});
            sourceFaces.push_back(index->FaceIdAt(surface.Triangle(int(f))->faceIndex));
            sourceTriangleAreas.push_back(
                geometrycentral::cross(verts[tris[f][1]] - verts[tris[f][0]], verts[tris[f][2]] - verts[tris[f][0]])
                    .norm());
        }
        edgeUses.reserve(tris.size() * 2u);
        for (size_t f = 0; f < tris.size(); ++f)
            for (int e = 0; e < 3; ++e)
                edgeUses[std::minmax(int(tris[f][e]), int(tris[f][(e + 1) % 3]))].push_back(int(f));
        std::tie(mesh, geometry) = gcs::makeSurfaceMeshAndGeometry(tris, verts);
        mesh->validateConnectivity();
        geometry->requireVertexNormals();
        const auto& bounds = index->WorldBounds();
        diameter           = bounds.IsValid() ? bounds.Extent().Length() : 1.0;
        for (size_t t = 0; t < surface.TriangleCount(); ++t)
            trianglesByFace[surface.Triangle(static_cast<int>(t))->faceIndex].push_back(static_cast<int>(t));
        for (auto v : mesh->vertices()) {
            const auto   p = geometry->inputVertexPositions[v], n = geometry->vertexNormals[v];
            SurfacePoint out;
            out.world     = {float(p.x), float(p.y), float(p.z)};
            out.normal    = Vec3{float(n.x), float(n.y), float(n.z)}.Normalized();
            out.hasNormal = out.normal.LengthSq() > 1e-12f;
            out.objectId  = id;
            sourcePoints.push_back(std::move(out));
        }
        exact = std::make_unique<gcs::GeodesicAlgorithmExact>(*mesh, *geometry);
    }
};
} // namespace

struct RetopoSurfaceProjector::PatchChartBatch::Impl {
    const RetopoSurfaceProjector&                                  projector;
    std::map<std::string, std::unique_ptr<PatchReferenceSnapshot>> references;
    explicit Impl(const RetopoSurfaceProjector& source) : projector(source) {}
};

RetopoSurfaceProjector::PatchChartBatch::PatchChartBatch(const RetopoSurfaceProjector& projector)
    : impl_(std::make_unique<Impl>(projector)) {}
RetopoSurfaceProjector::PatchChartBatch::~PatchChartBatch() = default;

bool RetopoSurfaceProjector::BuildPatchChart(std::span<const SurfacePoint> guides, RetopoSurfaceChart& chart,
                                             std::string& error) const {
    PatchChartBatch batch(*this);
    return batch.BuildPatchChart(guides, chart, error);
}

bool RetopoSurfaceProjector::PatchChartBatch::BuildPatchChart(std::span<const SurfacePoint> guides,
                                                              RetopoSurfaceChart& chart, std::string& error,
                                                              bool parameterize) {
    const auto& projector         = impl_->projector;
    const auto& referenceIds      = projector.referenceObjectIds_;
    auto        IsExcludedSurface = [&](const std::string& id) { return projector.IsExcludedSurface(id); };

    chart = {};
    if (guides.size() < 3u || guides.size() > 4096u) {
        error = "Retopo chart needs a simple, bounded guide loop.";
        return false;
    }
    for (const auto& p : guides)
        if (!IsFinite(p.world) || (p.hasNormal && !IsFinite(p.normal))) {
            error = "Retopo chart guide coordinates or normals are not finite.";
            return false;
        }
    std::string id;
    for (const auto& p : guides)
        if (!p.objectId.empty() && !IsExcludedSurface(p.objectId)) {
            if (!id.empty() && id != p.objectId) {
                error = "Retopo patch guides span different reference meshes.";
                return false;
            }
            id = p.objectId;
        }
    if (id.empty() && std::all_of(guides.begin(), guides.end(), [](const auto& p) { return p.objectId.empty(); }))
        return chart.BuildProxy(guides, error);
    if (id.empty() && !referenceIds.empty())
        id = referenceIds.front();
    const auto reference = projector.ResolveMesh(id, false);
    if (!reference || !reference->IsValid() || IsExcludedSurface(id)) {
        error = "Retopo chart reference surface is missing.";
        return false;
    }
    try {
        auto& entry = impl_->references[id];
        if (!entry)
            entry = std::make_unique<PatchReferenceSnapshot>(reference, id);
        auto&        snapshot  = *entry;
        const auto&  index     = snapshot.index;
        auto&        surface   = snapshot.surface;
        auto&        verts     = snapshot.verts;
        auto&        tris      = snapshot.tris;
        auto&        geometry  = snapshot.geometry;
        const double diameter  = snapshot.diameter;
        const float  tolerance = static_cast<float>(std::max(diameter * 0.01, 1e-6));

        auto locate = [&](const SurfacePoint& p) { return snapshot.Locate(p); };
        struct CutPointPool {
            const std::vector<SurfacePoint>& source;
            std::vector<SurfacePoint>        added;
            size_t                           size() const { return source.size() + added.size(); }
            const SurfacePoint&              operator[](size_t v) const {
                return v < source.size() ? source[v] : added[v - source.size()];
            }
            void push_back(SurfacePoint point) { added.push_back(std::move(point)); }
        } cutPoints{snapshot.sourcePoints, {}};
        struct FaceCuts {
            std::map<int, RetopoUV>          points;
            std::vector<std::pair<int, int>> edges;
        };
        std::map<size_t, FaceCuts>                                                       cuts;
        std::map<std::pair<int, size_t>, std::vector<std::pair<gcs::SurfacePoint, int>>> created;
        std::map<int, gcs::SurfacePoint>                                                 representatives;
        auto addToFace = [&](gcs::Face face, const gcs::SurfacePoint&, int point) {
            const auto p = point < int(verts.size()) ? gcs::SurfacePoint(snapshot.mesh->vertex(size_t(point)))
                                                     : representatives.at(point);
            const auto b = p.inFace(face).faceCoords;
            cuts[face.getIndex()].points[point] = {std::clamp(b.y, 0.0, 1.0), std::clamp(b.z, 0.0, 1.0)};
        };
        auto pointId = [&](const gcs::SurfacePoint& p) {
            if (p.type == gcs::SurfacePointType::Vertex)
                return static_cast<int>(p.vertex.getIndex());
            const auto position = p.interpolate(geometry->inputVertexPositions);
            const Vec3 world{float(position.x), float(position.y), float(position.z)};
            for (auto v : p.inSomeFace().face.adjacentVertices()) {
                if (DistanceSq(cutPoints[v.getIndex()].world, world) == 0)
                    return int(v.getIndex());
            }
            if (p.type == gcs::SurfacePointType::Edge) {
                if (p.tEdge < 1e-6)
                    return static_cast<int>(p.edge.halfedge().vertex().getIndex());
                if (p.tEdge > 1.0 - 1e-6)
                    return static_cast<int>(p.edge.halfedge().tipVertex().getIndex());
            }
            const size_t element = p.type == gcs::SurfacePointType::Edge ? p.edge.getIndex() : p.face.getIndex();
            auto&        bucket  = created[{static_cast<int>(p.type), element}];
            for (const auto& [q, v] : bucket) {
                if (p.type == gcs::SurfacePointType::Edge ? std::abs(p.tEdge - q.tEdge) < 1e-7
                                                          : (p.faceCoords - q.faceCoords).norm() < 1e-7)
                    return v;
                if (DistanceSq(cutPoints[v].world, world) == 0)
                    return v;
            }
            const auto   normal = p.interpolate(geometry->vertexNormals);
            SurfacePoint out;
            out.world     = world;
            out.normal    = Vec3{float(normal.x), float(normal.y), float(normal.z)}.Normalized();
            out.hasNormal = out.normal.LengthSq() > 1e-12f;
            out.objectId  = id;
            out.faceId = index->FaceIdAt(surface.Triangle(static_cast<int>(p.inSomeFace().face.getIndex()))->faceIndex);
            const int v = static_cast<int>(cutPoints.size());
            cutPoints.push_back(std::move(out));
            bucket.emplace_back(p, v);
            representatives.emplace(v, p);
            if (p.type == gcs::SurfacePointType::Edge)
                for (auto f : p.edge.adjacentFaces())
                    addToFace(f, p, v);
            else
                addToFace(p.face, p, v);
            return v;
        };
        std::vector<gcs::SurfacePoint> located;
        for (const auto& p : guides)
            located.push_back(locate(p));
        std::vector<int> guideIds, loop;
        for (const auto& p : located)
            guideIds.push_back(pointId(p));
        for (size_t k = 0; k < guides.size(); ++k) {
            const auto& start = located[k];
            const auto& end   = located[(k + 1) % located.size()];
            auto        path  = snapshot.Trace(start, end);
            if (path.size() < 2u)
                throw std::runtime_error("Guide trace did not connect samples.");
            if ((path.front().interpolate(geometry->inputVertexPositions) -
                 start.interpolate(geometry->inputVertexPositions))
                    .norm() > tolerance)
                throw std::runtime_error("Guide tracing did not reach its start.");
            path.front() = start;
            path.back()  = end;
            for (size_t j = 0; j + 1 < path.size(); ++j) {
                const int a = pointId(path[j]), b = pointId(path[j + 1]);
                if (a == b)
                    continue;
                if (loop.empty() || loop.back() != a)
                    loop.push_back(a);
                const auto shared = gcs::sharedFace(path[j], path[j + 1]);
                if (shared == gcs::Face())
                    throw std::runtime_error("Guide trace is not face-contiguous.");
                auto add = [&](gcs::Face f) {
                    addToFace(f, path[j], a);
                    addToFace(f, path[j + 1], b);
                    cuts[f.getIndex()].edges.emplace_back(a, b);
                };
                const auto edge = gcs::sharedEdge(path[j], path[j + 1]);
                if (edge != gcs::Edge())
                    for (auto f : edge.adjacentFaces())
                        add(f);
                else
                    add(shared);
                if (cutPoints.size() > verts.size() + 20000u)
                    throw std::runtime_error("Guide tracing exceeds the chart budget.");
            }
        }
        if (loop.size() < 3u || std::set<int>(loop.begin(), loop.end()).size() != loop.size())
            throw std::runtime_error("Guides cross or retrace on the reference sheet.");

        using Edge     = ChartEdge;
        using EdgeHash = ChartEdgeHash;
        std::unordered_set<Edge, EdgeHash> barriers;
        for (size_t i = 0; i < loop.size(); ++i)
            barriers.insert(std::minmax(loop[i], loop[(i + 1) % loop.size()]));
        std::vector<std::array<int, 3>> cutTriangles;
        std::vector<FaceId>             cutFaces;
        std::vector<double>             cutAreas;
        const int                       sourceTriangleCount = int(snapshot.sourceTriangles.size());
        std::vector<bool>               replaced(snapshot.sourceTriangles.size(), false);
        for (const auto& [f, data] : cuts)
            replaced[f] = true;
        cutTriangles.reserve(loop.size() * 3u);
        cutFaces.reserve(cutTriangles.capacity());
        for (auto& [f, data] : cuts) {
            data.points[int(tris[f][0])] = {0, 0};
            data.points[int(tris[f][1])] = {1, 0};
            data.points[int(tris[f][2])] = {0, 1};
            std::vector<int>              ids;
            std::vector<CDT::V2d<double>> coords;
            std::map<int, CDT::VertInd>   local;
            for (const auto& [v, p] : data.points) {
                local[v] = static_cast<CDT::VertInd>(ids.size());
                ids.push_back(v);
                coords.push_back({p[0], p[1]});
            }
            std::vector<CDT::Edge> constraints;
            for (int e = 0; e < 3; ++e) {
                const int                           a = int(tris[f][e]), b = int(tris[f][(e + 1) % 3]);
                const auto                          pa = data.points[a], pb = data.points[b];
                const double                        dx = pb[0] - pa[0], dy = pb[1] - pa[1];
                std::vector<std::pair<double, int>> chain;
                for (const auto& [v, p] : data.points) {
                    if (std::abs((p[0] - pa[0]) * dy - (p[1] - pa[1]) * dx) > 1e-9)
                        continue;
                    const double t = ((p[0] - pa[0]) * dx + (p[1] - pa[1]) * dy) / (dx * dx + dy * dy);
                    if (t >= -1e-9 && t <= 1.0 + 1e-9)
                        chain.emplace_back(t, v);
                }
                std::sort(chain.begin(), chain.end());
                for (size_t j = 0; j + 1 < chain.size(); ++j)
                    constraints.emplace_back(local[chain[j].second], local[chain[j + 1].second]);
            }
            for (auto [a, b] : data.edges)
                constraints.emplace_back(local[a], local[b]);
            CDT::Triangulation<double> cdt(CDT::VertexInsertionOrder::AsProvided);
            cdt.insertVertices(coords);
            cdt.insertEdges(constraints);
            cdt.eraseOuterTriangles();
            if (cdt.vertices.size() != ids.size())
                throw std::runtime_error("Guide constraints intersect inside a source triangle.");
            for (const auto& t : cdt.triangles) {
                cutTriangles.push_back({ids[t.vertices[0]], ids[t.vertices[1]], ids[t.vertices[2]]});
                cutFaces.push_back(index->FaceIdAt(surface.Triangle(static_cast<int>(f))->faceIndex));
                const auto a = coords[t.vertices[0]], b = coords[t.vertices[1]], c = coords[t.vertices[2]];
                cutAreas.push_back(((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)) *
                                   snapshot.sourceTriangleAreas[f]);
            }
        }
        std::unordered_map<Edge, std::vector<int>, EdgeHash> uses;
        uses.reserve(cutTriangles.size() * 2u);
        for (size_t f = 0; f < cutTriangles.size(); ++f)
            for (int e = 0; e < 3; ++e)
                uses[std::minmax(cutTriangles[f][e], cutTriangles[f][(e + 1) % 3])].push_back(sourceTriangleCount +
                                                                                              int(f));
        auto triangleAt = [&](int f) -> const std::array<int, 3>& {
            return f < sourceTriangleCount ? snapshot.sourceTriangles[f] : cutTriangles[f - sourceTriangleCount];
        };
        for (auto& [edge, neighbors] : uses) {
            const auto old = snapshot.edgeUses.find(edge);
            if (old != snapshot.edgeUses.end())
                for (int f : old->second)
                    if (!replaced[f])
                        neighbors.push_back(f);
        }
        auto neighbors = [&](const Edge& edge) -> const std::vector<int>& {
            const auto found = uses.find(edge);
            if (found != uses.end())
                return found->second;
            auto&      result   = uses[edge];
            const auto original = snapshot.edgeUses.find(edge);
            if (original != snapshot.edgeUses.end())
                for (int f : original->second)
                    if (!replaced[f])
                        result.push_back(f);
            return result;
        };
        const auto seeds = neighbors(std::minmax(loop[0], loop[1]));
        if (seeds.empty())
            throw std::runtime_error("The guide cut did not form a source boundary.");
        std::vector<int> best;
        double           bestArea = std::numeric_limits<double>::infinity();
        struct Flood {
            std::vector<int>  component;
            std::vector<bool> visited;
            size_t            head = 0;
            double            area = 0;
            bool              done = false;
        };
        std::vector<Flood> floods;
        for (int seed : seeds) {
            Flood flood;
            flood.visited.resize(snapshot.sourceTriangles.size() + cutTriangles.size());
            flood.visited[seed] = true;
            flood.component.push_back(seed);
            floods.push_back(std::move(flood));
        }
        bool active = true;
        while (active) {
            active = false;
            for (auto& flood : floods) {
                if (flood.done)
                    continue;
                active = true;
                if (flood.area >= bestArea) {
                    flood.done = true;
                    continue;
                }
                const int   f = flood.component[flood.head++];
                const auto& t = triangleAt(f);
                flood.area += f < sourceTriangleCount ? snapshot.sourceTriangleAreas[f]
                                                      : std::abs(cutAreas[f - sourceTriangleCount]);
                for (int e = 0; e < 3; ++e) {
                    const Edge key = std::minmax(t[e], t[(e + 1) % 3]);
                    if (barriers.contains(key))
                        continue;
                    for (int next : neighbors(key))
                        if (!flood.visited[next]) {
                            flood.visited[next] = true;
                            flood.component.push_back(next);
                        }
                }
                if (flood.head != flood.component.size())
                    continue;
                flood.done = true;
                std::unordered_map<Edge, int, EdgeHash> incidence;
                incidence.reserve(flood.component.size() * 2u);
                std::unordered_set<int> vertices;
                vertices.reserve(flood.component.size());
                for (int triangle : flood.component) {
                    const auto& cell = triangleAt(triangle);
                    for (int e = 0; e < 3; ++e) {
                        vertices.insert(cell[e]);
                        ++incidence[std::minmax(cell[e], cell[(e + 1) % 3])];
                    }
                }
                bool disk = static_cast<long long>(vertices.size()) - static_cast<long long>(incidence.size()) +
                                static_cast<long long>(flood.component.size()) ==
                            1;
                for (const auto& [edge, n] : incidence)
                    disk = disk && (barriers.contains(edge) ? n == 1 : n == 2);
                for (const auto& edge : barriers)
                    disk = disk && incidence.contains(edge);
                if (disk && flood.area < bestArea) {
                    bestArea = flood.area;
                    best     = std::move(flood.component);
                }
            }
        }
        if (best.empty())
            throw std::runtime_error(
                "The guides do not bound a single source disk; add a seam or separate disconnected sheets.");
        std::unordered_map<int, int> compact;
        compact.reserve(best.size());
        for (int f : best) {
            std::array<int, 3> tri;
            for (int e = 0; e < 3; ++e) {
                const int v         = triangleAt(f)[e];
                auto [it, inserted] = compact.emplace(v, static_cast<int>(chart.points.size()));
                if (inserted)
                    chart.points.push_back(cutPoints[v]);
                tri[e] = it->second;
            }
            chart.triangles.push_back(tri);
            chart.triangleFaces.push_back(f < sourceTriangleCount ? snapshot.sourceFaces[f]
                                                                  : cutFaces[f - sourceTriangleCount]);
            chart.referenceTriangleAreas.push_back(f < sourceTriangleCount ? snapshot.sourceTriangleAreas[f]
                                                                           : cutAreas[f - sourceTriangleCount]);
        }
        for (int v : loop)
            chart.boundary.push_back(compact.at(v));
        for (int v : guideIds)
            chart.guideVertices.push_back(compact.at(v));
        if (!parameterize)
            return chart.OrientDiskTopology(error);

        if (!chart.Parameterize(error)) {
            chart = {};
            return false;
        }
        return true;
    } catch (const std::exception& e) {
        chart = {};
        error = std::string("Retopo surface chart: ") + e.what();
        return false;
    }
}

bool RetopoSurfaceProjector::BuildSurfacePaths(std::span<const std::pair<SurfacePoint, SurfacePoint>> endpoints,
                                               std::vector<std::vector<SurfacePoint>>&                paths,
                                               std::string&                                           error) const {
    PatchChartBatch batch(*this);
    return batch.BuildSurfacePaths(endpoints, paths, error);
}

bool RetopoSurfaceProjector::PatchChartBatch::AddSymmetryGuideSegments(Snapshot&                     guides,
                                                                       const RetopoSymmetrySettings& settings,
                                                                       float lineTolerance, std::string& error,
                                                                       int firstVirtualSegmentId) {
    error.clear();
    if (!settings.enabled)
        return true;
    Snapshot              result = guides;
    const bool            repair = firstVirtualSegmentId >= 0;
    std::set<int>         repairAnchors, repairSegments;
    std::map<int, double> repairLengths;
    if (repair)
        for (const auto& s : result.segments) {
            if (s.id < firstVirtualSegmentId || s.boundary)
                continue;
            const auto* a = FindAnchor(std::span<const Anchor>(result.anchors), s.anchorA);
            const auto* b = FindAnchor(std::span<const Anchor>(result.anchors), s.anchorB);
            if (a && b && !a->boundary && !b->boundary && !a->point.objectId.empty() &&
                a->point.objectId == b->point.objectId && !impl_->projector.IsExcludedSurface(a->point.objectId)) {
                repairAnchors.insert(a->id);
                repairAnchors.insert(b->id);
                repairSegments.insert(s.id);
            }
        }
    if (repair && repairSegments.empty())
        return true;
    auto      coordinate = [&](Vec3 p) { return RetopoSymmetrySignedCoordinate(settings, p); };
    auto      constrain  = [&](SurfacePoint p) {
        p.world = ProjectToRetopoSymmetryPlane(settings, p.world);
        return p;
    };
    std::map<int, int> parents;
    auto               root = [&](int id) {
        while (parents.at(id) != id) {
            parents[id] = parents.at(parents.at(id));
            id          = parents.at(id);
        }
        return id;
    };
    std::map<std::string, std::vector<int>> objects;
    auto                                    collect = [&]() {
        parents.clear();
        objects.clear();
        for (const auto& a : result.anchors)
            parents[a.id] = a.id;
        for (const auto& s : result.segments)
            if (s.patchGraph)
                parents[root(s.anchorB)] = root(s.anchorA);
        for (const auto& a : result.anchors)
            if ((!repair || repairAnchors.contains(a.id)) && !a.boundary && !a.point.objectId.empty() &&
                !impl_->projector.IsExcludedSurface(a.point.objectId) &&
                std::abs(coordinate(a.point.world)) <= lineTolerance)
                objects[a.point.objectId].push_back(a.id);
    };
    try {
        collect();
        bool disconnected = false;
        for (const auto& [id, anchors] : objects) {
            std::set<int> components;
            for (int a : anchors)
                components.insert(root(a));
            disconnected = disconnected || components.size() > 1u;
        }
        if (!repair && !disconnected)
            return true;
        if (!repair && !EmbedGuideNetwork(result, error))
            return false;
        collect();
        for (const auto& [id, anchors] : objects) {
            std::set<int> components;
            for (int a : anchors)
                components.insert(root(a));
            if (!repair && components.size() < 2u)
                continue;
            const auto reference = impl_->projector.ResolveMesh(id, false);
            if (!reference || !reference->IsValid())
                throw std::runtime_error("The symmetry guide reference is missing.");
            auto& entry = impl_->references[id];
            if (!entry)
                entry = std::make_unique<PatchReferenceSnapshot>(reference, id);
            auto& source = *entry;
            struct Node {
                gcs::SurfacePoint point;
                std::vector<int>  edges;
            };
            struct Edge {
                int    a, b;
                size_t face;
                double length;
            };
            std::vector<Node>                     nodes;
            std::vector<Edge>                     edges;
            std::map<std::pair<int, size_t>, int> nodeIds;
            std::map<ChartEdge, int>              edgeIds;
            std::map<size_t, std::vector<int>>    faceEdges;
            auto                                  node = [&](const gcs::SurfacePoint& p) {
                const auto key = std::pair{int(p.type), p.type == gcs::SurfacePointType::Vertex ? p.vertex.getIndex()
                                                                                                : p.edge.getIndex()};
                const auto [at, inserted] = nodeIds.emplace(key, int(nodes.size()));
                if (inserted)
                    nodes.push_back({p, {}});
                return at->second;
            };
            auto sourceCoordinate = [&](const geometrycentral::Vector3& p) {
                const double distance  = coordinate({float(p.x), float(p.y), float(p.z)});
                const auto   origin    = settings.localToWorld.GetTranslation();
                const double magnitude = std::max({std::abs(p.x), std::abs(p.y), std::abs(p.z),
                                                   double(std::abs(origin.x)), double(std::abs(origin.y)),
                                                   double(std::abs(origin.z))});
                const double epsilon   = std::max(1e-12, magnitude * std::numeric_limits<float>::epsilon() * 4);
                return std::abs(distance) <= epsilon ? 0.0 : distance;
            };
            for (auto face : source.mesh->faces()) {
                std::vector<int> hits;
                bool             coplanar = true;
                for (auto v : face.adjacentVertices())
                    coplanar = coplanar && sourceCoordinate(source.geometry->inputVertexPositions[v]) == 0;
                if (coplanar)
                    continue;
                for (auto halfedge : face.adjacentHalfedges()) {
                    const auto   a = halfedge.vertex(), b = halfedge.tipVertex();
                    const double da = sourceCoordinate(source.geometry->inputVertexPositions[a]),
                                 db = sourceCoordinate(source.geometry->inputVertexPositions[b]);
                    if (da == 0)
                        hits.push_back(node(gcs::SurfacePoint(a)));
                    if ((da < 0 && db > 0) || (da > 0 && db < 0)) {
                        const double t = da / (da - db);
                        const auto   e = halfedge.edge();
                        hits.push_back(node(gcs::SurfacePoint(e, e.halfedge().vertex() == a ? t : 1 - t)));
                    }
                }
                std::sort(hits.begin(), hits.end());
                hits.erase(std::unique(hits.begin(), hits.end()), hits.end());
                if (hits.size() != 2u)
                    continue;
                const auto key            = std::minmax(hits[0], hits[1]);
                const auto [at, inserted] = edgeIds.emplace(key, int(edges.size()));
                if (inserted) {
                    const double length = (nodes[hits[0]].point.interpolate(source.geometry->inputVertexPositions) -
                                           nodes[hits[1]].point.interpolate(source.geometry->inputVertexPositions))
                                              .norm();
                    if (length <= 0)
                        throw std::runtime_error("A symmetry section contains a collapsed edge.");
                    edges.push_back({hits[0], hits[1], face.getIndex(), length});
                    nodes[hits[0]].edges.push_back(at->second);
                    nodes[hits[1]].edges.push_back(at->second);
                }
                faceEdges[face.getIndex()].push_back(at->second);
            }
            struct Cut {
                int          anchor, edge;
                double       t;
                SurfacePoint point;
            };
            std::vector<Cut> cuts;
            for (int idAt : anchors) {
                const auto*      anchor  = FindAnchor(std::span<const Anchor>(result.anchors), idAt);
                const auto       located = source.Locate(anchor->point);
                std::set<size_t> faces;
                if (located.type == gcs::SurfacePointType::Face)
                    faces.insert(located.face.getIndex());
                else if (located.type == gcs::SurfacePointType::Edge)
                    for (auto f : located.edge.adjacentFaces())
                        faces.insert(f.getIndex());
                else
                    for (auto f : located.vertex.adjacentFaces())
                        faces.insert(f.getIndex());
                double                         best = std::numeric_limits<double>::infinity(), bestT = 0;
                int                            bestEdge = -1;
                const geometrycentral::Vector3 query{anchor->point.world.x, anchor->point.world.y,
                                                     anchor->point.world.z};
                for (size_t f : faces)
                    for (int e : faceEdges[f]) {
                        const auto   a = nodes[edges[e].a].point.interpolate(source.geometry->inputVertexPositions);
                        const auto   d = nodes[edges[e].b].point.interpolate(source.geometry->inputVertexPositions) - a;
                        const double t = std::clamp(geometrycentral::dot(query - a, d) / d.norm2(), 0.0, 1.0);
                        const double distance = (query - a - d * t).norm2();
                        if (distance < best) {
                            best     = distance;
                            bestT    = t;
                            bestEdge = e;
                        }
                    }
                if (bestEdge < 0 || best > double(lineTolerance) * lineTolerance)
                    throw std::runtime_error("A seam anchor is not on a source-plane section.");
                const auto& e    = edges[bestEdge];
                const auto  face = source.mesh->face(e.face);
                const auto  bary = nodes[e.a].point.inFace(face).faceCoords * (1 - bestT) +
                                   nodes[e.b].point.inFace(face).faceCoords * bestT;
                auto        p    = constrain(source.Sample(source.Canonical(gcs::SurfacePoint(face, bary))));
                cuts.push_back({idAt, bestEdge, bestT, p});
            }
            std::vector<bool> visited(nodes.size(), false);
            for (size_t first = 0; first < nodes.size(); ++first) {
                if (visited[first])
                    continue;
                std::vector<int> component{int(first)};
                bool             branched = false;
                for (size_t j = 0; j < component.size(); ++j) {
                    const int v = component[j];
                    if (visited[v])
                        continue;
                    visited[v] = true;
                    branched   = branched || nodes[v].edges.size() > 2u;
                    for (int e : nodes[v].edges) {
                        const int next = edges[e].a == v ? edges[e].b : edges[e].a;
                        if (!visited[next])
                            component.push_back(next);
                    }
                }
                std::set<int>    componentNodes(component.begin(), component.end());
                std::vector<Cut> local;
                for (const auto& cut : cuts)
                    if (componentNodes.contains(edges[cut.edge].a))
                        local.push_back(cut);
                if (local.size() < 2u)
                    continue;
                if (branched)
                    throw std::runtime_error(
                        "The source-plane section branches. Draw a guide to choose the seam route.");
                int start = *componentNodes.begin();
                for (int v : componentNodes)
                    if (nodes[v].edges.size() == 1u) {
                        start = v;
                        break;
                    }
                std::vector<int>    order{start}, edgeOrder;
                std::vector<double> distance{0};
                int                 at = start, previous = -1;
                do {
                    int nextEdge = -1;
                    for (int e : nodes[at].edges)
                        if (e != previous) {
                            nextEdge = e;
                            break;
                        }
                    if (nextEdge < 0)
                        break;
                    const auto& e    = edges[nextEdge];
                    const int   next = e.a == at ? e.b : e.a;
                    edgeOrder.push_back(nextEdge);
                    order.push_back(next);
                    distance.push_back(distance.back() + e.length);
                    at       = next;
                    previous = nextEdge;
                } while (at != start && edgeOrder.size() <= edges.size());
                const bool   closed = order.front() == order.back();
                const double total  = distance.back();
                struct OrderedCut {
                    Cut    cut;
                    double distance;
                };
                std::vector<OrderedCut> ordered;
                for (const auto& cut : local) {
                    const auto found = std::find(edgeOrder.begin(), edgeOrder.end(), cut.edge);
                    if (found == edgeOrder.end())
                        throw std::runtime_error("A seam section could not be ordered.");
                    const size_t j = size_t(found - edgeOrder.begin());
                    double       d =
                        distance[j] + edges[cut.edge].length * (edges[cut.edge].a == order[j] ? cut.t : 1 - cut.t);
                    if (closed && d >= total)
                        d = 0;
                    ordered.push_back({cut, d});
                }
                std::sort(ordered.begin(), ordered.end(), [](const auto& a, const auto& b) {
                    return std::tie(a.distance, a.cut.anchor) < std::tie(b.distance, b.cut.anchor);
                });
                const size_t intervals = closed ? ordered.size() : ordered.size() - 1u;
                for (size_t j = 0; j < intervals; ++j) {
                    const auto& a = ordered[j];
                    const auto& b = ordered[(j + 1u) % ordered.size()];
                    if (!repair && root(a.cut.anchor) == root(b.cut.anchor))
                        continue;
                    Segment* replace = nullptr;
                    if (repair) {
                        for (auto& s : result.segments)
                            if (repairSegments.contains(s.id) &&
                                ((s.anchorA == a.cut.anchor && s.anchorB == b.cut.anchor) ||
                                 (s.anchorB == a.cut.anchor && s.anchorA == b.cut.anchor))) {
                                replace = &s;
                                break;
                            }
                        if (!replace)
                            continue;
                    }
                    const double end = b.distance + (j + 1u == ordered.size() ? total : 0);
                    if (end <= a.distance)
                        continue;
                    if (replace && repairLengths.contains(replace->id) &&
                        repairLengths.at(replace->id) <= end - a.distance)
                        continue;
                    Segment seam;
                    seam.id      = replace ? replace->id : result.nextSegmentId++;
                    seam.anchorA = a.cut.anchor;
                    seam.anchorB = b.cut.anchor;
                    seam.controls.push_back(a.cut.point);
                    for (int turn = 0; turn <= (closed ? 1 : 0); ++turn)
                        for (size_t k = 0; k < order.size(); ++k) {
                            const double d = distance[k] + turn * total;
                            if (d > a.distance && d < end)
                                seam.controls.push_back(constrain(source.Sample(nodes[order[k]].point)));
                        }
                    seam.controls.push_back(b.cut.point);
                    std::vector<SurfacePoint> compact;
                    for (const auto& p : seam.controls)
                        if (compact.empty() || DistanceSq(compact.back().world, p.world) > 0)
                            compact.push_back(p);
                    seam.controls = std::move(compact);
                    for (const auto& p : seam.controls)
                        seam.renderPoints.push_back(p.world);
                    for (auto& anchor : result.anchors) {
                        if (anchor.id == a.cut.anchor)
                            anchor.point = a.cut.point;
                        if (anchor.id == b.cut.anchor)
                            anchor.point = b.cut.point;
                    }
                    if (replace) {
                        repairLengths[replace->id] = end - a.distance;
                        if (replace->anchorA != seam.anchorA) {
                            std::reverse(seam.controls.begin(), seam.controls.end());
                            std::reverse(seam.renderPoints.begin(), seam.renderPoints.end());
                        }
                        replace->controls     = std::move(seam.controls);
                        replace->renderPoints = std::move(seam.renderPoints);
                    } else
                        result.segments.push_back(std::move(seam));
                }
            }
        }
        bool partialUnresolvedSeam = false;
        if (repair && repairLengths.size() != repairSegments.size()) {
            std::set<int> unresolvedSeamIds;
            for (int id : repairSegments)
                if (!repairLengths.contains(id))
                    unresolvedSeamIds.insert(id);
            std::erase_if(result.segments,
                          [&](const Segment& s) { return unresolvedSeamIds.contains(s.id); });
            std::erase_if(result.faces, [&](const PatchFace& f) {
                return std::any_of(f.segments.begin(), f.segments.end(),
                                   [&](int id) { return unresolvedSeamIds.contains(id); });
            });
            partialUnresolvedSeam = true;
        }
        for (auto& s : result.segments)
            if (!s.controls.empty() && !s.renderPoints.empty()) {
                const auto* a          = FindAnchor(std::span<const Anchor>(result.anchors), s.anchorA);
                const auto* b          = FindAnchor(std::span<const Anchor>(result.anchors), s.anchorB);
                s.controls.front()     = a->point;
                s.controls.back()      = b->point;
                s.renderPoints.front() = a->point.world;
                s.renderPoints.back()  = b->point.world;
            }
        guides = std::move(result);
        if (partialUnresolvedSeam) {
            error = "Retopo symmetry guides: A virtual seam has no adjacent source-plane contour route. Draw a guide "
                    "to choose the seam route.";
            return false;
        }
        return true;
    } catch (const std::exception& e) {
        error = std::string("Retopo symmetry guides: ") + e.what();
        return false;
    }
}

bool RetopoSurfaceProjector::PatchChartBatch::EmbedGuideNetwork(Snapshot& guides, std::string& error) {
    error.clear();
    Snapshot    embedded  = guides;
    const auto& projector = impl_->projector;
    struct Span {
        int      segment, edge;
        float    offset, length;
        RetopoUV a, b;
    };
    std::vector<RetopoSurfaceCrossing> crossings;
    size_t                             work = 0, pointCount = 0;
    try {
        std::map<std::string, std::vector<size_t>> objects;
        for (size_t i = 0; i < embedded.segments.size(); ++i) {
            const auto& s = embedded.segments[i];
            if (!s.patchGraph || s.boundary || !SegmentRenderable(s) || s.controls.empty())
                continue;
            const auto at = std::find_if(s.controls.begin(), s.controls.end(), [&](const auto& p) {
                return !p.objectId.empty() && !projector.IsExcludedSurface(p.objectId);
            });
            if (at != s.controls.end())
                objects[at->objectId].push_back(i);
        }
        for (const auto& [id, segments] : objects) {
            const auto reference = projector.ResolveMesh(id, false);
            if (!reference || !reference->IsValid())
                throw std::runtime_error("The guide reference is missing.");
            auto& entry = impl_->references[id];
            if (!entry)
                entry = std::make_unique<PatchReferenceSnapshot>(reference, id);
            auto&                               source = *entry;
            std::map<size_t, std::vector<Span>> spans;
            std::map<int, float>                lengths;
            for (auto& a : embedded.anchors)
                if (a.point.objectId == id) {
                    const auto p      = source.Sample(source.Locate(a.point));
                    a.point.world     = p.world;
                    a.point.normal    = p.normal;
                    a.point.hasNormal = p.hasNormal;
                    a.point.faceId    = p.faceId;
                }
            for (size_t index : segments) {
                auto&         curve    = embedded.segments[index];
                const Segment original = curve;
                for (const auto& p : original.controls)
                    if (!p.objectId.empty() && p.objectId != id && !projector.IsExcludedSurface(p.objectId))
                        throw std::runtime_error("A guide crosses different reference objects.");
                curve.controls.clear();
                curve.renderPoints.clear();
                float       distance = 0, originalDistance = 0;
                const float originalLength = PolylineLength(original.renderPoints);
                auto        pointAt        = [&](size_t j) {
                    if (j)
                        originalDistance += Distance(original.renderPoints[j - 1u], original.renderPoints[j]);
                    auto p = SampleSurfaceControlFrame(original.controls,
                                                       originalLength > 0 ? originalDistance / originalLength : 0);
                    if (original.controls.size() == original.renderPoints.size() &&
                        DistanceSq(original.controls[j].world, original.renderPoints[j]) == 0)
                        p = original.controls[j];
                    p.world = original.renderPoints[j];
                    if (!j || j + 1u == original.renderPoints.size()) {
                        const auto* anchor = FindAnchor(std::span<const Anchor>(embedded.anchors),
                                                        !j ? original.anchorA : original.anchorB);
                        if (!anchor)
                            throw std::runtime_error("A guide has a missing endpoint.");
                        p = anchor->point;
                    }
                    return source.Locate(p);
                };
                auto start = pointAt(0);
                curve.controls.push_back(source.Sample(start));
                curve.renderPoints.push_back(curve.controls.back().world);
                for (size_t j = 1; j < original.renderPoints.size(); ++j) {
                    const auto end  = pointAt(j);
                    auto       path = source.Trace(start, end);
                    if (path.size() < 2u)
                        throw std::runtime_error("A guide cannot be embedded on its reference sheet.");
                    path.front() = start;
                    path.back()  = end;
                    for (size_t k = 1; k < path.size(); ++k) {
                        const auto  p      = source.Sample(path[k]);
                        const float length = Distance(curve.renderPoints.back(), p.world);
                        if (length <= 1e-7f)
                            continue;
                        const int edge = int(curve.renderPoints.size()) - 1;
                        auto      add  = [&](gcs::Face face) {
                            const auto a = path[k - 1u].inFace(face).faceCoords, b = path[k].inFace(face).faceCoords;
                            spans[face.getIndex()].push_back(
                                {curve.id, edge, distance, length, {a.y, a.z}, {b.y, b.z}});
                        };
                        const auto edgeOnSource = gcs::sharedEdge(path[k - 1u], path[k]);
                        if (edgeOnSource != gcs::Edge())
                            for (auto f : edgeOnSource.adjacentFaces())
                                add(f);
                        else {
                            const auto face = gcs::sharedFace(path[k - 1u], path[k]);
                            if (face == gcs::Face())
                                throw std::runtime_error("An embedded guide leaves its source triangle.");
                            add(face);
                        }
                        distance += length;
                        curve.controls.push_back(p);
                        curve.renderPoints.push_back(p.world);
                        if (++pointCount > 500000u)
                            throw std::runtime_error("Embedded guides exceed the network work budget.");
                    }
                    start = end;
                }
                if (curve.renderPoints.size() < 2u || distance <= 0)
                    throw std::runtime_error("A guide collapses on its reference surface.");
                lengths[curve.id] = distance;
            }
            auto cross = [](RetopoUV a, RetopoUV b) { return a[0] * b[1] - a[1] * b[0]; };
            auto minus = [](RetopoUV a, RetopoUV b) -> RetopoUV { return {a[0] - b[0], a[1] - b[1]}; };
            for (const auto& [face, local] : spans)
                for (size_t i = 0; i < local.size(); ++i)
                    for (size_t j = 0; j < i; ++j) {
                        if (++work > 10000000u)
                            throw std::runtime_error("Surface guide intersections exceed the network work budget.");
                        const auto& a = local[i];
                        const auto& b = local[j];
                        if (a.segment == b.segment && std::abs(a.edge - b.edge) <= 1)
                            continue;
                        const auto   u = minus(a.b, a.a), v = minus(b.b, b.a), w = minus(b.a, a.a);
                        const double determinant = cross(u, v);
                        auto         insert      = [&](double x, double y) {
                            if (x < -1e-7 || x > 1 + 1e-7 || y < -1e-7 || y > 1 + 1e-7)
                                return;
                            x = std::clamp(x, 0.0, 1.0);
                            y = std::clamp(y, 0.0, 1.0);
                            const RetopoUV p{a.a[0] + u[0] * x, a.a[1] + u[1] * x};
                            crossings.push_back({a.segment, b.segment,
                                                 float((a.offset + a.length * x) / lengths.at(a.segment)),
                                                 float((b.offset + b.length * y) / lengths.at(b.segment)),
                                                 source.Sample(gcs::SurfacePoint(source.mesh->face(face),
                                                                                 {1 - p[0] - p[1], p[0], p[1]}))});
                            if (crossings.size() > 500000u)
                                throw std::runtime_error("Surface crossings exceed the network work budget.");
                        };
                        const double uu = u[0] * u[0] + u[1] * u[1], vv = v[0] * v[0] + v[1] * v[1];
                        if (determinant * determinant > uu * vv * 1e-14)
                            insert(cross(w, v) / determinant, cross(w, u) / determinant);
                        else if (uu > 0 && vv > 0 && cross(w, u) * cross(w, u) <= uu * 1e-20) {
                            for (double x : {0.0, 1.0}) {
                                const auto p = minus(RetopoUV{a.a[0] + u[0] * x, a.a[1] + u[1] * x}, b.a);
                                insert(x, (p[0] * v[0] + p[1] * v[1]) / vv);
                            }
                            for (double y : {0.0, 1.0}) {
                                const auto p = minus(RetopoUV{b.a[0] + v[0] * y, b.a[1] + v[1] * y}, a.a);
                                insert((p[0] * u[0] + p[1] * u[1]) / uu, y);
                            }
                        }
                    }
        }
        SplitRetopoNetworkIntersections(embedded, error, crossings, false);
        if (!error.empty())
            return false;
        embedded.anchorSegmentOrders = BuildRetopoAnchorSegmentOrders(embedded.anchors, embedded.segments, {});
        embedded.faces = BuildRetopoPatchFaces(embedded.anchors, embedded.segments, embedded.anchorSegmentOrders,
                                               embedded.faces, embedded.nextFaceId);
        const auto candidates = BuildRetopoPatchFaces(embedded.anchors, embedded.segments, embedded.anchorSegmentOrders,
                                                      embedded.faces, embedded.nextFaceId, true);
        std::set<std::vector<int>> known;
        for (const auto& f : embedded.faces)
            known.insert(CanonicalRetopoCycle(f.segments));
        for (const auto& f : candidates) {
            if (known.contains(CanonicalRetopoCycle(f.segments)))
                continue;
            std::vector<SurfacePoint> boundary;
            bool                      sourceEmbedded = true;
            for (size_t i = 0; i < f.segments.size(); ++i) {
                const auto* curve = FindSegment(std::span<const Segment>(embedded.segments), f.segments[i]);
                if (curve->boundary || curve->controls.size() != curve->renderPoints.size() ||
                    curve->controls.empty() || !objects.contains(curve->controls.front().objectId)) {
                    sourceEmbedded = false;
                    break;
                }
                const bool forward = curve->anchorA == f.anchors[i];
                for (size_t j = 0; j + 1u < curve->renderPoints.size(); ++j) {
                    const size_t k = forward ? j : curve->renderPoints.size() - 1u - j;
                    auto         p = curve->controls[k];
                    p.world        = curve->renderPoints[k];
                    boundary.push_back(std::move(p));
                }
            }
            if (!sourceEmbedded)
                continue;
            RetopoSurfaceChart chart;
            std::string        why;
            if (BuildPatchChart(boundary, chart, why, false) && chart.SourceBoundaryOrientation() > 0)
                embedded.faces.push_back(f);
        }
        guides = std::move(embedded);
        return true;
    } catch (const std::exception& e) {
        error = std::string("Retopo surface guide network: ") + e.what();
        return false;
    }
}

bool RetopoSurfaceProjector::PatchChartBatch::FindSurfaceAnnulusBands(
    const Snapshot& embeddedGuides,
    std::vector<std::pair<int, int>>& outLoopPairs,
    std::string& error,
    std::vector<RetopoBranchBridge>* outBranchBridges) {
    outLoopPairs.clear();
    if (outBranchBridges)
        outBranchBridges->clear();
    error.clear();

    const auto& projector = impl_->projector;
    if (!projector.HasScene())
        return true;

    struct ClosedRingData {
        int                       loopId = 0;
        std::string               objectId;
        std::vector<SurfacePoint> points;
        double                    perimeter = 0.0;
        Vec3                      centroid{};
    };

    std::map<int, std::vector<const Segment*>> groups;
    for (const Segment& s : embeddedGuides.segments) {
        if (!s.patchGraph || s.boundary || !SegmentRenderable(s) || s.controls.empty())
            continue;
        const int id = s.loopId > 0 ? s.loopId : (s.closed ? s.id : 0);
        if (id > 0)
            groups[id].push_back(&s);
    }

    std::map<std::string, std::vector<ClosedRingData>> ringsByObject;
    for (const auto& [loopId, segs] : groups) {
        std::map<int, std::vector<const Segment*>> adj;
        for (const Segment* s : segs) {
            adj[s->anchorA].push_back(s);
            adj[s->anchorB].push_back(s);
        }
        bool isClosedRing = !adj.empty();
        for (const auto& [anchor, inc] : adj) {
            if (inc.size() != 2u) {
                isClosedRing = false;
                break;
            }
        }
        if (!isClosedRing)
            continue;

        const int                 startAnchor = adj.begin()->first;
        int                       at          = startAnchor;
        int                       prevSeg     = -1;
        std::vector<SurfacePoint> ringPoints;
        std::string               objectId;
        bool                      consistentObject = true;

        for (size_t step = 0; step < segs.size(); ++step) {
            const Segment* nextSeg = nullptr;
            for (const Segment* cand : adj[at]) {
                if (cand->id != prevSeg) {
                    nextSeg = cand;
                    break;
                }
            }
            if (!nextSeg) {
                consistentObject = false;
                break;
            }
            const bool                forward = nextSeg->anchorA == at;
            const float               segLen  = PolylineLength(nextSeg->renderPoints);
            float                     dist    = 0.0f;
            std::vector<SurfacePoint> span;
            span.reserve(nextSeg->renderPoints.size());
            for (size_t j = 0; j < nextSeg->renderPoints.size(); ++j) {
                if (j)
                    dist += Distance(nextSeg->renderPoints[j - 1u], nextSeg->renderPoints[j]);
                auto pt = nextSeg->controls.size() == nextSeg->renderPoints.size()
                              ? nextSeg->controls[j]
                              : SampleSurfaceControlFrame(nextSeg->controls, segLen > 0.0f ? dist / segLen : 0.0f);
                pt.world = nextSeg->renderPoints[j];
                if (!pt.objectId.empty()) {
                    if (objectId.empty())
                        objectId = pt.objectId;
                    else if (objectId != pt.objectId)
                        consistentObject = false;
                }
                span.push_back(std::move(pt));
            }
            if (!forward)
                std::reverse(span.begin(), span.end());
            for (size_t j = 0; j + 1u < span.size(); ++j)
                ringPoints.push_back(std::move(span[j]));
            prevSeg = nextSeg->id;
            at      = forward ? nextSeg->anchorB : nextSeg->anchorA;
        }
        if (!consistentObject || at != startAnchor || objectId.empty() ||
            projector.IsExcludedSurface(objectId) || ringPoints.size() < 3u) {
            continue;
        }

        ClosedRingData data;
        data.loopId   = loopId;
        data.objectId = objectId;
        Vec3 sum{};
        for (size_t i = 0; i < ringPoints.size(); ++i) {
            const Vec3& a = ringPoints[i].world;
            const Vec3& b = ringPoints[(i + 1u) % ringPoints.size()].world;
            data.perimeter += static_cast<double>(Distance(a, b));
            sum += a;
        }
        data.centroid = sum * (1.0f / static_cast<float>(ringPoints.size()));
        data.points   = std::move(ringPoints);
        ringsByObject[objectId].push_back(std::move(data));
    }

    std::set<std::pair<int, int>> foundPairs;
    for (const auto& [id, rings] : ringsByObject) {
        if (rings.size() < 2u)
            continue;
        const auto reference = projector.ResolveMesh(id, false);
        if (!reference || !reference->IsValid() || reference->FaceCount() == 0u ||
            reference->TriIndices().size() / 3u > 1000000u)
            continue;

        try {
            auto& entry = impl_->references[id];
            if (!entry)
                entry = std::make_unique<PatchReferenceSnapshot>(reference, id);
            auto& snapshot = *entry;
            auto& verts    = snapshot.verts;
            auto& tris     = snapshot.tris;
            auto& geometry = snapshot.geometry;

            struct CutPointPool {
                const std::vector<SurfacePoint>& source;
                std::vector<SurfacePoint>        added;
                size_t                           size() const { return source.size() + added.size(); }
                const SurfacePoint&              operator[](size_t v) const {
                    return v < source.size() ? source[v] : added[v - source.size()];
                }
                void push_back(SurfacePoint point) { added.push_back(std::move(point)); }
            } cutPoints{snapshot.sourcePoints, {}};

            struct FaceCuts {
                std::map<int, RetopoUV>          points;
                std::vector<std::pair<int, int>> edges;
            };
            std::map<size_t, FaceCuts>                                                       cuts;
            std::map<std::pair<int, size_t>, std::vector<std::pair<gcs::SurfacePoint, int>>> created;
            std::map<int, gcs::SurfacePoint>                                                 representatives;

            auto addToFace = [&](gcs::Face face, int point) {
                const auto p = point < int(verts.size()) ? gcs::SurfacePoint(snapshot.mesh->vertex(size_t(point)))
                                                         : representatives.at(point);
                const auto b = p.inFace(face).faceCoords;
                cuts[face.getIndex()].points[point] = {std::clamp(b.y, 0.0, 1.0), std::clamp(b.z, 0.0, 1.0)};
            };

            auto pointId = [&](const gcs::SurfacePoint& p) -> int {
                if (p.type == gcs::SurfacePointType::Vertex)
                    return static_cast<int>(p.vertex.getIndex());
                const auto position = p.interpolate(geometry->inputVertexPositions);
                const Vec3 world{float(position.x), float(position.y), float(position.z)};
                for (auto v : p.inSomeFace().face.adjacentVertices()) {
                    if (DistanceSq(cutPoints[v.getIndex()].world, world) == 0)
                        return int(v.getIndex());
                }
                if (p.type == gcs::SurfacePointType::Edge) {
                    if (p.tEdge < 1e-6)
                        return static_cast<int>(p.edge.halfedge().vertex().getIndex());
                    if (p.tEdge > 1.0 - 1e-6)
                        return static_cast<int>(p.edge.halfedge().tipVertex().getIndex());
                }
                const size_t element = p.type == gcs::SurfacePointType::Edge ? p.edge.getIndex() : p.face.getIndex();
                auto&        bucket  = created[{static_cast<int>(p.type), element}];
                for (const auto& [q, v] : bucket) {
                    if (p.type == gcs::SurfacePointType::Edge ? std::abs(p.tEdge - q.tEdge) < 1e-7
                                                              : (p.faceCoords - q.faceCoords).norm() < 1e-7)
                        return v;
                    if (DistanceSq(cutPoints[v].world, world) == 0)
                        return v;
                }
                SurfacePoint out;
                out.world    = world;
                out.objectId = id;
                const int v  = static_cast<int>(cutPoints.size());
                cutPoints.push_back(std::move(out));
                bucket.emplace_back(p, v);
                representatives.emplace(v, p);
                if (p.type == gcs::SurfacePointType::Edge)
                    for (auto f : p.edge.adjacentFaces())
                        addToFace(f, v);
                else
                    addToFace(p.face, v);
                return v;
            };

            using Edge     = ChartEdge;
            using EdgeHash = ChartEdgeHash;
            std::unordered_map<Edge, int, EdgeHash> barrierOwner;
            std::vector<std::vector<Edge>>          ringEdges(rings.size());
            bool                                    cutValid = true;

            for (size_t r = 0; r < rings.size() && cutValid; ++r) {
                const auto&                    pts = rings[r].points;
                std::vector<gcs::SurfacePoint> located;
                located.reserve(pts.size());
                for (const auto& p : pts)
                    located.push_back(snapshot.Locate(p));
                for (size_t k = 0; k < located.size(); ++k) {
                    const auto& start = located[k];
                    const auto& end   = located[(k + 1u) % located.size()];
                    auto        path  = snapshot.Trace(start, end);
                    if (path.size() < 2u) {
                        cutValid = false;
                        break;
                    }
                    path.front() = start;
                    path.back()  = end;
                    for (size_t j = 0; j + 1u < path.size(); ++j) {
                        const int a = pointId(path[j]), b = pointId(path[j + 1u]);
                        if (a == b)
                            continue;
                        const Edge e = std::minmax(a, b);
                        const auto [it, inserted] = barrierOwner.emplace(e, static_cast<int>(r));
                        if (!inserted && it->second != static_cast<int>(r)) {
                            it->second = -1;
                        }
                        ringEdges[r].push_back(e);
                        const auto shared = gcs::sharedFace(path[j], path[j + 1u]);
                        if (shared == gcs::Face()) {
                            cutValid = false;
                            break;
                        }
                        auto add = [&](gcs::Face f) {
                            addToFace(f, a);
                            addToFace(f, b);
                            cuts[f.getIndex()].edges.emplace_back(a, b);
                        };
                        const auto edge = gcs::sharedEdge(path[j], path[j + 1u]);
                        if (edge != gcs::Edge())
                            for (auto f : edge.adjacentFaces())
                                add(f);
                        else
                            add(shared);
                        if (cutPoints.size() > verts.size() + 40000u) {
                            cutValid = false;
                            break;
                        }
                    }
                    if (!cutValid)
                        break;
                }
            }
            if (!cutValid)
                continue;

            std::vector<std::array<int, 3>> cutTriangles;
            std::vector<double>             cutAreas;
            const int                       sourceTriangleCount = int(snapshot.sourceTriangles.size());
            std::vector<bool>               replaced(snapshot.sourceTriangles.size(), false);
            for (const auto& [f, data] : cuts)
                replaced[f] = true;

            for (auto& [f, data] : cuts) {
                data.points[int(tris[f][0])] = {0, 0};
                data.points[int(tris[f][1])] = {1, 0};
                data.points[int(tris[f][2])] = {0, 1};
                std::vector<int>              ids;
                std::vector<CDT::V2d<double>> coords;
                std::map<int, CDT::VertInd>   local;
                for (const auto& [v, p] : data.points) {
                    local[v] = static_cast<CDT::VertInd>(ids.size());
                    ids.push_back(v);
                    coords.push_back({p[0], p[1]});
                }
                std::vector<CDT::Edge> constraints;
                for (int e = 0; e < 3; ++e) {
                    const int                           a = int(tris[f][e]), b = int(tris[f][(e + 1) % 3]);
                    const auto                          pa = data.points[a], pb = data.points[b];
                    const double                        dx = pb[0] - pa[0], dy = pb[1] - pa[1];
                    std::vector<std::pair<double, int>> chain;
                    for (const auto& [v, p] : data.points) {
                        if (std::abs((p[0] - pa[0]) * dy - (p[1] - pa[1]) * dx) > 1e-9)
                            continue;
                        const double t = ((p[0] - pa[0]) * dx + (p[1] - pa[1]) * dy) / (dx * dx + dy * dy);
                        if (t >= -1e-9 && t <= 1.0 + 1e-9)
                            chain.emplace_back(t, v);
                    }
                    std::sort(chain.begin(), chain.end());
                    for (size_t j = 0; j + 1 < chain.size(); ++j)
                        constraints.emplace_back(local[chain[j].second], local[chain[j + 1].second]);
                }
                for (auto [a, b] : data.edges)
                    constraints.emplace_back(local[a], local[b]);
                CDT::Triangulation<double> cdt(CDT::VertexInsertionOrder::AsProvided);
                cdt.insertVertices(coords);
                cdt.insertEdges(constraints);
                cdt.eraseOuterTriangles();
                if (cdt.vertices.size() != ids.size()) {
                    cutValid = false;
                    break;
                }
                for (const auto& t : cdt.triangles) {
                    cutTriangles.push_back({ids[t.vertices[0]], ids[t.vertices[1]], ids[t.vertices[2]]});
                    const auto a = coords[t.vertices[0]], b = coords[t.vertices[1]], c = coords[t.vertices[2]];
                    cutAreas.push_back(std::abs(((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)) *
                                                snapshot.sourceTriangleAreas[f]));
                }
            }
            if (!cutValid)
                continue;

            std::unordered_map<Edge, std::vector<int>, EdgeHash> uses;
            uses.reserve(cutTriangles.size() * 2u);
            for (size_t f = 0; f < cutTriangles.size(); ++f)
                for (int e = 0; e < 3; ++e)
                    uses[std::minmax(cutTriangles[f][e], cutTriangles[f][(e + 1) % 3])].push_back(
                        sourceTriangleCount + int(f));
            for (auto& [edge, adjFaces] : uses) {
                const auto old = snapshot.edgeUses.find(edge);
                if (old != snapshot.edgeUses.end())
                    for (int f : old->second)
                        if (!replaced[f])
                            adjFaces.push_back(f);
            }
            auto triangleAt = [&](int f) -> const std::array<int, 3>& {
                return f < sourceTriangleCount ? snapshot.sourceTriangles[f] : cutTriangles[f - sourceTriangleCount];
            };
            auto areaAt = [&](int f) -> double {
                return f < sourceTriangleCount ? std::abs(snapshot.sourceTriangleAreas[f])
                                               : cutAreas[f - sourceTriangleCount];
            };
            auto neighbors = [&](const Edge& edge) -> const std::vector<int>& {
                const auto found = uses.find(edge);
                if (found != uses.end())
                    return found->second;
                auto&      result   = uses[edge];
                const auto original = snapshot.edgeUses.find(edge);
                if (original != snapshot.edgeUses.end())
                    for (int f : original->second)
                        if (!replaced[f])
                            result.push_back(f);
                return result;
            };

            const int         totalTriangles = sourceTriangleCount + int(cutTriangles.size());
            std::vector<bool> visited(static_cast<size_t>(totalTriangles), false);

            for (size_t r = 0; r < rings.size(); ++r) {
                if (ringEdges[r].empty())
                    continue;
                for (int seed : neighbors(ringEdges[r].front())) {
                    if (seed < 0 || seed >= totalTriangles || visited[static_cast<size_t>(seed)])
                        continue;

                    std::vector<int>                   queue{seed};
                    visited[static_cast<size_t>(seed)] = true;
                    std::set<int>                      touchedRings;
                    std::unordered_set<int>            compVerts;
                    std::unordered_set<Edge, EdgeHash> compEdges;
                    bool                               manifoldInterior = true;
                    bool                               sharedBarrier    = false;
                    double                             compArea         = 0.0;

                    for (size_t q = 0; q < queue.size(); ++q) {
                        const int   f = queue[q];
                        const auto& t = triangleAt(f);
                        compArea += areaAt(f);
                        compVerts.insert(t[0]);
                        compVerts.insert(t[1]);
                        compVerts.insert(t[2]);
                        for (int e = 0; e < 3; ++e) {
                            const Edge edge = std::minmax(t[e], t[(e + 1) % 3]);
                            compEdges.insert(edge);
                            const auto bIt = barrierOwner.find(edge);
                            if (bIt != barrierOwner.end()) {
                                if (bIt->second < 0)
                                    sharedBarrier = true;
                                else
                                    touchedRings.insert(bIt->second);
                                continue;
                            }
                            const auto& adj = neighbors(edge);
                            if (adj.size() != 2u) {
                                manifoldInterior = false;
                                continue;
                            }
                            for (int nb : adj) {
                                if (nb >= 0 && nb < totalTriangles && !visited[static_cast<size_t>(nb)]) {
                                    visited[static_cast<size_t>(nb)] = true;
                                    queue.push_back(nb);
                                }
                            }
                        }
                    }

                    if (!manifoldInterior || sharedBarrier || touchedRings.size() < 2u)
                        continue;

                    const int64_t euler = static_cast<int64_t>(compVerts.size()) -
                                          static_cast<int64_t>(compEdges.size()) +
                                          static_cast<int64_t>(queue.size());
                    if (touchedRings.size() == 2u) {
                        if (euler != 0)
                            continue;

                        const size_t rA       = static_cast<size_t>(*touchedRings.begin());
                        const size_t rB       = static_cast<size_t>(*std::next(touchedRings.begin()));
                        const double avgPerim = 0.5 * (rings[rA].perimeter + rings[rB].perimeter);
                        const double maxRad   = std::max(rings[rA].perimeter, rings[rB].perimeter) /
                                                (2.0 * 3.14159265358979323846);
                        const double distCent = static_cast<double>(Distance(rings[rA].centroid, rings[rB].centroid));
                        const double meanW    = compArea / std::max(avgPerim, 1.0e-6);
                        const double refScale = std::max({distCent, maxRad, 1.0e-5});
                        if (meanW > 3.5 * refScale)
                            continue;

                        const int loopA = rings[rA].loopId;
                        const int loopB = rings[rB].loopId;
                        foundPairs.insert({std::min(loopA, loopB), std::max(loopA, loopB)});
                        continue;
                    }

                    if (!outBranchBridges || touchedRings.size() > 8u)
                        continue;
                    const int64_t expectedEuler = 2 - static_cast<int64_t>(touchedRings.size());
                    if (euler != expectedEuler)
                        continue;

                    std::vector<size_t> compRings;
                    compRings.reserve(touchedRings.size());
                    double sumPerim = 0.0;
                    double maxRad   = 0.0;
                    for (int ri : touchedRings) {
                        const size_t rIdx = static_cast<size_t>(ri);
                        compRings.push_back(rIdx);
                        sumPerim += rings[rIdx].perimeter;
                        maxRad = std::max(maxRad, rings[rIdx].perimeter / (2.0 * 3.14159265358979323846));
                    }
                    double maxCentDist = 0.0;
                    for (size_t i = 0; i < compRings.size(); ++i) {
                        for (size_t j = i + 1u; j < compRings.size(); ++j) {
                            maxCentDist = std::max(
                                maxCentDist,
                                static_cast<double>(Distance(rings[compRings[i]].centroid, rings[compRings[j]].centroid)));
                        }
                    }
                    const double meanW    = compArea / std::max(sumPerim, 1.0e-6);
                    const double refScale = std::max({maxCentDist, maxRad, 1.0e-5});
                    if (meanW > 3.5 * refScale)
                        continue;

                    std::unordered_map<int, std::vector<std::pair<int, double>>> compAdj;
                    compAdj.reserve(compVerts.size());
                    std::unordered_map<int, int>                        vertRingOwner;
                    std::unordered_map<size_t, std::unordered_set<int>> ringVerts;
                    for (const Edge& e : compEdges) {
                        const double w = static_cast<double>(Distance(cutPoints[static_cast<size_t>(e.first)].world,
                            cutPoints[static_cast<size_t>(e.second)].world));
                        compAdj[e.first].push_back({e.second, std::max(w, 1.0e-7)});
                        compAdj[e.second].push_back({e.first, std::max(w, 1.0e-7)});
                        const auto bIt = barrierOwner.find(e);
                        if (bIt != barrierOwner.end() && bIt->second >= 0) {
                            const size_t rOwner = static_cast<size_t>(bIt->second);
                            ringVerts[rOwner].insert(e.first);
                            ringVerts[rOwner].insert(e.second);
                            vertRingOwner[e.first]  = bIt->second;
                            vertRingOwner[e.second] = bIt->second;
                        }
                    }

                    auto computeRingParam = [&](size_t rIdx, Vec3 p) -> float {
                        const auto&  pts    = rings[rIdx].points;
                        const double perim  = std::max(rings[rIdx].perimeter, 1.0e-6);
                        double       bestD2 = std::numeric_limits<double>::max();
                        double       bestS  = 0.0;
                        double       acc    = 0.0;
                        for (size_t i = 0; i < pts.size(); ++i) {
                            const Vec3   a  = pts[i].world;
                            const Vec3   b  = pts[(i + 1u) % pts.size()].world;
                            const Vec3   ab = b - a;
                            const float  l2 = ab.LengthSq();
                            const float  t  = l2 > 1.0e-12f ? std::clamp((p - a).Dot(ab) / l2, 0.0f, 1.0f) : 0.0f;
                            const double d2 = static_cast<double>(DistanceSq(p, a + ab * t));
                            if (d2 < bestD2) {
                                bestD2 = d2;
                                bestS  = acc + static_cast<double>(std::sqrt(l2)) * static_cast<double>(t);
                            }
                            acc += static_cast<double>(std::sqrt(l2));
                        }
                        const double f = bestS / perim;
                        return static_cast<float>(f - std::floor(f));
                    };

                    std::unordered_map<size_t, std::unordered_map<int, float>> ringVertParam;
                    for (size_t rIdx : compRings) {
                        for (int v : ringVerts[rIdx])
                            ringVertParam[rIdx][v] = computeRingParam(rIdx, cutPoints[static_cast<size_t>(v)].world);
                    }

                    struct PQItem {
                        double d = 0.0;
                        int    v = -1;
                        bool operator>(const PQItem& o) const { return d > o.d; }
                    };
                    std::unordered_map<int, double> vorDist;
                    std::unordered_map<int, int>    vorOwner;
                    std::unordered_map<int, int>    vorParent;
                    vorDist.reserve(compVerts.size());
                    vorOwner.reserve(compVerts.size());
                    vorParent.reserve(compVerts.size());
                    std::priority_queue<PQItem, std::vector<PQItem>, std::greater<PQItem>> pq;
                    for (size_t rIdx : compRings) {
                        for (int v : ringVerts[rIdx]) {
                            vorDist[v]   = 0.0;
                            vorOwner[v]  = static_cast<int>(rIdx);
                            vorParent[v] = -1;
                            pq.push({0.0, v});
                        }
                    }
                    while (!pq.empty()) {
                        const PQItem cur = pq.top();
                        pq.pop();
                        const auto dIt = vorDist.find(cur.v);
                        if (dIt == vorDist.end() || cur.d > dIt->second + 1.0e-12)
                            continue;
                        const int own = vorOwner[cur.v];
                        for (const auto& [nb, w] : compAdj[cur.v]) {
                            const double nd  = cur.d + w;
                            const auto   nIt = vorDist.find(nb);
                            if (nIt == vorDist.end() || nd < nIt->second - 1.0e-12) {
                                vorDist[nb]   = nd;
                                vorOwner[nb]  = own;
                                vorParent[nb] = cur.v;
                                pq.push({nd, nb});
                            }
                        }
                    }

                    struct PairBridge {
                        size_t           rA   = 0;
                        size_t           rB   = 0;
                        double           dist = std::numeric_limits<double>::max();
                        int              u    = -1;
                        int              v    = -1;
                        std::vector<int> verts;
                    };
                    std::map<std::pair<size_t, size_t>, PairBridge> voronoiPairs;
                    for (const Edge& e : compEdges) {
                        const auto oA = vorOwner.find(e.first);
                        const auto oB = vorOwner.find(e.second);
                        if (oA == vorOwner.end() || oB == vorOwner.end() || oA->second == oB->second)
                            continue;
                        const size_t rA = static_cast<size_t>(std::min(oA->second, oB->second));
                        const size_t rB = static_cast<size_t>(std::max(oA->second, oB->second));
                        const double w  = static_cast<double>(Distance(cutPoints[static_cast<size_t>(e.first)].world,
                            cutPoints[static_cast<size_t>(e.second)].world));
                        const double d  = vorDist[e.first] + w + vorDist[e.second];
                        auto&        pb = voronoiPairs[{rA, rB}];
                        if (d < pb.dist) {
                            pb.rA   = rA;
                            pb.rB   = rB;
                            pb.dist = d;
                            pb.u    = (static_cast<size_t>(oA->second) == rA) ? e.first : e.second;
                            pb.v    = (static_cast<size_t>(oA->second) == rA) ? e.second : e.first;
                        }
                    }
                    for (auto& [key, pb] : voronoiPairs) {
                        std::vector<int> left;
                        for (int x = pb.u; x >= 0; x = vorParent[x])
                            left.push_back(x);
                        std::reverse(left.begin(), left.end());
                        std::vector<int> right;
                        for (int x = pb.v; x >= 0; x = vorParent[x])
                            right.push_back(x);
                        pb.verts = std::move(left);
                        pb.verts.insert(pb.verts.end(), right.begin(), right.end());
                    }

                    size_t trunkRing = compRings.front();
                    for (size_t rIdx : compRings) {
                        if (rings[rIdx].perimeter > rings[trunkRing].perimeter)
                            trunkRing = rIdx;
                    }
                    std::vector<size_t> branches;
                    for (size_t rIdx : compRings)
                        if (rIdx != trunkRing)
                            branches.push_back(rIdx);

                    auto vorDistBetween = [&](size_t a, size_t b) -> double {
                        const auto it = voronoiPairs.find({std::min(a, b), std::max(a, b)});
                        return it != voronoiPairs.end() ? it->second.dist : std::numeric_limits<double>::max();
                    };

                    std::vector<PairBridge> branchCand;
                    for (const auto& [key, pb] : voronoiPairs) {
                        if (key.first == trunkRing || key.second == trunkRing)
                            continue;
                        if (pb.verts.size() < 2u)
                            continue;
                        const double dTrunk = std::max(vorDistBetween(key.first, trunkRing),
                                                       vorDistBetween(key.second, trunkRing));
                        if (dTrunk < std::numeric_limits<double>::max() * 0.5 && pb.dist > dTrunk * 1.85)
                            continue;
                        branchCand.push_back(pb);
                    }
                    std::sort(branchCand.begin(), branchCand.end(),
                              [](const PairBridge& a, const PairBridge& b) { return a.dist < b.dist; });

                    std::unordered_map<size_t, size_t> uf;
                    for (size_t b : branches)
                        uf[b] = b;
                    auto ufFind = [&](size_t x) {
                        while (uf[x] != x) {
                            uf[x] = uf[uf[x]];
                            x     = uf[x];
                        }
                        return x;
                    };

                    struct EmittedBridge {
                        size_t           rA = 0;
                        size_t           rB = 0;
                        std::vector<int> verts;
                    };
                    std::vector<EmittedBridge>                     emitted;
                    std::unordered_set<int>                        blockedInterior;
                    std::unordered_map<size_t, std::vector<float>> ringAttachments;

                    for (const PairBridge& pb : branchCand) {
                        if (ufFind(pb.rA) == ufFind(pb.rB))
                            continue;
                        bool collides = false;
                        for (size_t k = 1u; k + 1u < pb.verts.size(); ++k) {
                            if (blockedInterior.contains(pb.verts[k])) {
                                collides = true;
                                break;
                            }
                        }
                        if (collides)
                            continue;
                        uf[ufFind(pb.rA)] = ufFind(pb.rB);
                        for (size_t k = 1u; k + 1u < pb.verts.size(); ++k)
                            blockedInterior.insert(pb.verts[k]);
                        ringAttachments[pb.rA].push_back(ringVertParam[pb.rA][pb.verts.front()]);
                        ringAttachments[pb.rB].push_back(ringVertParam[pb.rB][pb.verts.back()]);
                        emitted.push_back({pb.rA, pb.rB, pb.verts});
                    }

                    auto wrap01     = [](float t) -> float { return t - std::floor(t); };
                    auto ringDist01 = [&](float a, float b) -> float {
                        const float d = std::fabs(wrap01(a - b));
                        return std::min(d, 1.0f - d);
                    };
                    auto closestRingVert = [&](size_t rIdx, float targetT, float minClearance) -> int {
                        int   bestV = -1;
                        float bestD = std::numeric_limits<float>::max();
                        for (const auto& [v, vt] : ringVertParam[rIdx]) {
                            bool tooClose = false;
                            for (float usedT : ringAttachments[rIdx]) {
                                if (ringDist01(vt, usedT) < minClearance) {
                                    tooClose = true;
                                    break;
                                }
                            }
                            if (tooClose)
                                continue;
                            const float d = ringDist01(vt, targetT);
                            if (d < bestD) {
                                bestD = d;
                                bestV = v;
                            }
                        }
                        return bestV;
                    };

                    auto traceToTrunk = [&](int startVert, float trunkClearance) -> std::vector<int> {
                        if (startVert < 0)
                            return {};
                        std::unordered_map<int, double> dist;
                        std::unordered_map<int, int>    parent;
                        dist.reserve(compVerts.size());
                        parent.reserve(compVerts.size());
                        std::priority_queue<PQItem, std::vector<PQItem>, std::greater<PQItem>> localPq;
                        dist[startVert]   = 0.0;
                        parent[startVert] = -1;
                        localPq.push({0.0, startVert});
                        int reachedTrunk = -1;
                        while (!localPq.empty()) {
                            const PQItem cur = localPq.top();
                            localPq.pop();
                            if (cur.d > dist[cur.v] + 1.0e-12)
                                continue;
                            if (cur.v != startVert) {
                                const auto oIt = vertRingOwner.find(cur.v);
                                if (oIt != vertRingOwner.end()) {
                                    if (static_cast<size_t>(oIt->second) == trunkRing) {
                                        const float tTrunk = ringVertParam[trunkRing][cur.v];
                                        bool        clear  = true;
                                        for (float usedT : ringAttachments[trunkRing]) {
                                            if (ringDist01(tTrunk, usedT) < trunkClearance) {
                                                clear = false;
                                                break;
                                            }
                                        }
                                        if (clear) {
                                            reachedTrunk = cur.v;
                                            break;
                                        }
                                    }
                                    continue;
                                }
                            }
                            for (const auto& [nb, w] : compAdj[cur.v]) {
                                if (blockedInterior.contains(nb))
                                    continue;
                                const double nd  = cur.d + w;
                                const auto   nIt = dist.find(nb);
                                if (nIt == dist.end() || nd < nIt->second - 1.0e-12) {
                                    dist[nb]   = nd;
                                    parent[nb] = cur.v;
                                    localPq.push({nd, nb});
                                }
                            }
                        }
                        if (reachedTrunk < 0)
                            return {};
                        std::vector<int> path;
                        for (int x = reachedTrunk; x >= 0; x = parent[x])
                            path.push_back(x);
                        std::reverse(path.begin(), path.end());
                        return path;
                    };

                    for (size_t bRing : branches) {
                        std::vector<float> sites;
                        auto               att = ringAttachments[bRing];
                        std::sort(att.begin(), att.end());
                        if (att.size() == 1u) {
                            sites.push_back(wrap01(att[0] + 0.25f));
                            sites.push_back(wrap01(att[0] + 0.75f));
                        } else if (att.size() >= 2u) {
                            struct Gap {
                                float span = 0.0f;
                                float mid  = 0.0f;
                            };
                            std::vector<Gap> gaps;
                            for (size_t i = 0; i < att.size(); ++i) {
                                const float a = att[i];
                                const float b = (i + 1u < att.size()) ? att[i + 1u] : (att[0] + 1.0f);
                                gaps.push_back({b - a, wrap01(0.5f * (a + b))});
                            }
                            std::sort(gaps.begin(), gaps.end(),
                                      [](const Gap& x, const Gap& y) { return x.span > y.span; });
                            sites.push_back(gaps[0].mid);
                            if (gaps.size() >= 2u)
                                sites.push_back(gaps[1].mid);
                        } else {
                            float      baseT = 0.0f;
                            const auto it    = voronoiPairs.find({std::min(bRing, trunkRing), std::max(bRing, trunkRing)});
                            if (it != voronoiPairs.end() && !it->second.verts.empty()) {
                                const int vOnBranch = (it->second.rA == bRing) ? it->second.verts.front()
                                                                               : it->second.verts.back();
                                baseT               = ringVertParam[bRing][vOnBranch];
                            }
                            sites.push_back(wrap01(baseT + 0.25f));
                            sites.push_back(wrap01(baseT + 0.75f));
                        }

                        for (float siteT : sites) {
                            int startV = closestRingVert(bRing, siteT, 0.04f);
                            if (startV < 0)
                                startV = closestRingVert(bRing, siteT, 0.01f);
                            std::vector<int> rail = traceToTrunk(startV, 0.025f);
                            if (rail.size() < 2u)
                                rail = traceToTrunk(startV, 0.005f);
                            if (rail.size() < 2u)
                                continue;
                            for (size_t k = 1u; k + 1u < rail.size(); ++k)
                                blockedInterior.insert(rail[k]);
                            ringAttachments[bRing].push_back(ringVertParam[bRing][rail.front()]);
                            ringAttachments[trunkRing].push_back(ringVertParam[trunkRing][rail.back()]);
                            emitted.push_back({bRing, trunkRing, std::move(rail)});
                        }
                    }

                    auto sampleCutVert = [&](int v) -> SurfacePoint {
                        if (v >= 0 && v < static_cast<int>(verts.size()))
                            return snapshot.Sample(gcs::SurfacePoint(snapshot.mesh->vertex(static_cast<size_t>(v))));
                        const auto rIt = representatives.find(v);
                        if (rIt != representatives.end())
                            return snapshot.Sample(rIt->second);
                        return cutPoints[static_cast<size_t>(v)];
                    };

                    for (const EmittedBridge& eb : emitted) {
                        if (eb.verts.size() < 2u)
                            continue;
                        RetopoBranchBridge outBridge;
                        outBridge.loopA = rings[eb.rA].loopId;
                        outBridge.loopB = rings[eb.rB].loopId;
                        outBridge.path.reserve(eb.verts.size());
                        for (int v : eb.verts) {
                            SurfacePoint sp = sampleCutVert(v);
                            if (outBridge.path.empty() ||
                                DistanceSq(outBridge.path.back().world, sp.world) > 1.0e-10f) {
                                outBridge.path.push_back(std::move(sp));
                            }
                        }
                        if (outBridge.path.size() >= 2u)
                            outBranchBridges->push_back(std::move(outBridge));
                    }
                }
            }
        } catch (...) {
        }
    }

    outLoopPairs.assign(foundPairs.begin(), foundPairs.end());
    return true;
}

bool RetopoSurfaceProjector::PatchChartBatch::BuildSurfacePaths(
    std::span<const std::pair<SurfacePoint, SurfacePoint>> endpoints, std::vector<std::vector<SurfacePoint>>& paths,
    std::string& error) {
    const auto& projector         = impl_->projector;
    auto        IsExcludedSurface = [&](const std::string& id) { return projector.IsExcludedSurface(id); };

    paths.clear();
    if (!projector.HasScene() || endpoints.empty()) {
        error = "Retopo tube connections need a loaded reference surface.";
        return false;
    }
    const std::string id        = endpoints.front().first.objectId;
    const auto        reference = projector.ResolveMesh(id, false);
    if (id.empty() || IsExcludedSurface(id) || !reference || !reference->IsValid()) {
        error = "Retopo tube reference surface is missing.";
        return false;
    }
    for (const auto& [a, b] : endpoints)
        if (a.objectId != id || b.objectId != id) {
            error = "Connect rings on the same reference mesh to create a tube.";
            return false;
        }
    if (reference->FaceCount() == 0u || reference->TriIndices().size() / 3u > 1000000u) {
        error = "Retopo tube path tracing needs a valid reference with at most 1,000,000 triangles.";
        return false;
    }
    try {
        auto& entry = impl_->references[id];
        if (!entry)
            entry = std::make_unique<PatchReferenceSnapshot>(reference, id);
        auto&       snapshot  = *entry;
        auto&       surface   = snapshot.surface;
        auto&       geometry  = snapshot.geometry;
        const float diameter  = static_cast<float>(snapshot.diameter);
        const float tolerance = std::max(diameter * 0.01f, 1.0e-5f);
        auto        locate    = [&](const SurfacePoint& point) { return snapshot.Locate(point); };
        for (const auto& [a, b] : endpoints) {
            const auto start  = locate(a), end = locate(b);
            auto       traced = snapshot.Trace(start, end);
            if (traced.size() < 2u)
                throw std::runtime_error("Tube rings are disconnected on the reference surface.");
            std::vector<SurfacePoint> path;
            for (const auto& p : traced) {
                const auto   position = p.interpolate(geometry->inputVertexPositions);
                const auto   normal   = p.interpolate(geometry->vertexNormals);
                SurfacePoint point;
                point.world = {static_cast<float>(position.x), static_cast<float>(position.y),
                               static_cast<float>(position.z)};
                point.normal =
                    Vec3{static_cast<float>(normal.x), static_cast<float>(normal.y), static_cast<float>(normal.z)}
                        .Normalized();
                point.hasNormal     = point.normal.LengthSq() > 1.0e-12f;
                point.objectId      = id;
                const auto triangle = surface.Triangle(static_cast<int>(p.inSomeFace().face.getIndex()));
                if (triangle)
                    point.faceId = reference->FaceIdAt(triangle->faceIndex);
                if (path.empty() || DistanceSq(path.back().world, point.world) > 1.0e-12f)
                    path.push_back(std::move(point));
            }
            if (path.size() < 2u || Distance(path.front().world, a.world) > tolerance ||
                Distance(path.back().world, b.world) > tolerance)
                throw std::runtime_error("Tube path tracing did not reach both rings.");
            path.front() = a;
            path.back()  = b;
            paths.push_back(std::move(path));
        }
        return true;
    } catch (const std::exception& e) {
        paths.clear();
        error = std::string("Retopo tube: ") + e.what();
        return false;
    }
}
} // namespace clay::retopo
