#include "tool/RetopoSliceBuilder.h"

#include "RetopoMeshIndex.h"
#include "RetopoPreviewHelpers.h"
#include "tool/RetopoConstants.h"
#include "tool/RetopoGeometry.h"
#include "tool/RetopoSurfaceProjector.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <unordered_map>
#include <unordered_set>

namespace clay::retopo {
namespace {

struct SlicePlane {
    Vec3 point;
    Vec3 normal;
};

struct SliceNode {
    SurfacePoint point;
    std::vector<int> edges;
};

struct SliceEdge {
    int a = -1;
    int b = -1;
    float length = 0.0f;
};

struct SliceContour {
    std::vector<SurfacePoint> points;
    float length = 0.0f;
};

struct SliceGridKey {
    int64_t x = 0;
    int64_t y = 0;
    int64_t z = 0;

    bool operator==(const SliceGridKey& other) const {
        return x == other.x && y == other.y && z == other.z;
    }
};

struct SliceGridKeyHash {
    size_t operator()(const SliceGridKey& key) const {
        const size_t hx = std::hash<int64_t>{}(key.x);
        const size_t hy = std::hash<int64_t>{}(key.y);
        const size_t hz = std::hash<int64_t>{}(key.z);
        return hx ^ (hy + 0x9e3779b97f4a7c15ull + (hx << 6u) + (hx >> 2u)) ^
               (hz + 0x9e3779b97f4a7c15ull + (hy << 6u) + (hy >> 2u));
    }
};

SliceGridKey SliceGridKeyFor(Vec3 point, float cellSize) {
    const float safeCellSize = std::max(cellSize, 1.0e-6f);
    return {
        static_cast<int64_t>(std::floor(point.x / safeCellSize)),
        static_cast<int64_t>(std::floor(point.y / safeCellSize)),
        static_cast<int64_t>(std::floor(point.z / safeCellSize)),
    };
}

bool ReadSliceDensePosition(std::span<const float> positions,
                            int denseVertex,
                            Vec3& out) {
    if (denseVertex < 0)
        return false;
    const size_t offset = static_cast<size_t>(denseVertex) * 3u;
    if (offset + 2u >= positions.size())
        return false;
    out = {positions[offset], positions[offset + 1u], positions[offset + 2u]};
    return IsFinite(out);
}

std::optional<SlicePlane> BuildSlicePlane(const ClayViewportCamera& viewport,
                                          Vec2 startScreen,
                                          Vec2 endScreen) {
    const Ray startRay =
        ModelingToolPlacement::GetInteractiveRay(viewport, startScreen);
    const Ray endRay =
        ModelingToolPlacement::GetInteractiveRay(viewport, endScreen);

    Vec3 normal = startRay.direction.Cross(endRay.direction);
    if (normal.LengthSq() <= 1.0e-12f) {
        const Vec3 screenAcross = endRay.origin - startRay.origin;
        normal = screenAcross.Cross(startRay.direction);
    }
    if (normal.LengthSq() <= 1.0e-12f)
        return std::nullopt;

    normal = normal.Normalized();
    return SlicePlane{startRay.origin, normal};
}

float SlicePlaneDistance(const SlicePlane& plane, Vec3 point) {
    return (point - plane.point).Dot(plane.normal);
}

bool SlicePlaneIntersectsBounds(const SlicePlane& plane,
                                const BoundingBox3& bounds,
                                float tolerance) {
    if (!bounds.IsValid())
        return true;

    float minDistance = std::numeric_limits<float>::max();
    float maxDistance = -std::numeric_limits<float>::max();
    for (int x = 0; x < 2; ++x) {
        for (int y = 0; y < 2; ++y) {
            for (int z = 0; z < 2; ++z) {
                const Vec3 corner = {
                    x == 0 ? bounds.min.x : bounds.max.x,
                    y == 0 ? bounds.min.y : bounds.max.y,
                    z == 0 ? bounds.min.z : bounds.max.z,
                };
                const float distance = SlicePlaneDistance(plane, corner);
                minDistance = std::min(minDistance, distance);
                maxDistance = std::max(maxDistance, distance);
            }
        }
    }
    return minDistance <= tolerance && maxDistance >= -tolerance;
}

Vec3 FaceWorldNormal(const RetopoMeshIndex& index,
                     int denseFace,
                     std::span<const float> positions,
                     const Mat4& localToWorld,
                     const Mat4& normalMatrix) {
    if (std::optional<Vec3> localNormal = index.FaceNormalDense(denseFace)) {
        Vec3 worldNormal =
            normalMatrix.TransformVector(*localNormal).Normalized();
        if (worldNormal.LengthSq() > 1.0e-12f)
            return worldNormal;
    }

    const std::span<const int> face = index.FaceVerticesDense(denseFace);
    if (face.size() < 3u)
        return {0.0f, 1.0f, 0.0f};

    Vec3 first;
    if (!ReadSliceDensePosition(positions, face.front(), first))
        return {0.0f, 1.0f, 0.0f};
    first = localToWorld.TransformPoint(first);

    for (size_t i = 1u; i + 1u < face.size(); ++i) {
        Vec3 b;
        Vec3 c;
        if (!ReadSliceDensePosition(positions, face[i], b) ||
            !ReadSliceDensePosition(positions, face[i + 1u], c)) {
            continue;
        }
        b = localToWorld.TransformPoint(b);
        c = localToWorld.TransformPoint(c);
        Vec3 normal = (b - first).Cross(c - first);
        if (normal.LengthSq() > 1.0e-12f)
            return normal.Normalized();
    }

    return {0.0f, 1.0f, 0.0f};
}

void AppendUniqueSliceIntersection(std::vector<SurfacePoint>& intersections,
                                   const SurfacePoint& point,
                                   float tolerance) {
    const float toleranceSq = tolerance * tolerance;
    for (const SurfacePoint& existing : intersections) {
        if (DistanceSq(existing.world, point.world) <= toleranceSq)
            return;
    }
    intersections.push_back(point);
}

int FindOrAddSliceNode(
    std::vector<SliceNode>& nodes,
    std::unordered_map<SliceGridKey, std::vector<int>, SliceGridKeyHash>& grid,
    const SurfacePoint& point,
    float tolerance) {
    const SliceGridKey key = SliceGridKeyFor(point.world, tolerance);
    const float toleranceSq = tolerance * tolerance;
    for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dz = -1; dz <= 1; ++dz) {
                const SliceGridKey neighbor{
                    key.x + dx,
                    key.y + dy,
                    key.z + dz,
                };
                const auto found = grid.find(neighbor);
                if (found == grid.end())
                    continue;
                for (int nodeIndex : found->second) {
                    if (nodeIndex < 0 ||
                        static_cast<size_t>(nodeIndex) >= nodes.size()) {
                        continue;
                    }
                    SliceNode& node = nodes[static_cast<size_t>(nodeIndex)];
                    if (DistanceSq(node.point.world, point.world) >
                        toleranceSq) {
                        continue;
                    }
                    if (!node.point.hasNormal && point.hasNormal) {
                        node.point.normal = point.normal;
                        node.point.hasNormal = true;
                    }
                    if (node.point.objectId.empty())
                        node.point.objectId = point.objectId;
                    return nodeIndex;
                }
            }
        }
    }

    const int nodeIndex = static_cast<int>(nodes.size());
    nodes.push_back({point, {}});
    grid[key].push_back(nodeIndex);
    return nodeIndex;
}

uint64_t SliceEdgeKey(int a, int b) {
    const uint32_t lo = static_cast<uint32_t>(std::min(a, b));
    const uint32_t hi = static_cast<uint32_t>(std::max(a, b));
    return (static_cast<uint64_t>(hi) << 32u) | lo;
}

void AddSliceGraphEdge(std::vector<SliceNode>& nodes,
                       std::vector<SliceEdge>& edges,
                       std::unordered_set<uint64_t>& edgeKeys,
                       int a,
                       int b) {
    if (a < 0 || b < 0 || a == b)
        return;
    const uint64_t key = SliceEdgeKey(a, b);
    if (!edgeKeys.insert(key).second)
        return;

    const float length =
        Distance(nodes[static_cast<size_t>(a)].point.world,
            nodes[static_cast<size_t>(b)].point.world);
    if (length <= 1.0e-6f)
        return;

    const int edgeIndex = static_cast<int>(edges.size());
    edges.push_back({a, b, length});
    nodes[static_cast<size_t>(a)].edges.push_back(edgeIndex);
    nodes[static_cast<size_t>(b)].edges.push_back(edgeIndex);
}

void BuildSliceContoursFromGraph(const std::vector<SliceNode>& nodes,
                                 const std::vector<SliceEdge>& edges,
                                 std::vector<SliceContour>& contours) {
    std::vector<uint8_t> used(edges.size(), 0u);
    for (size_t startEdgeIndex = 0; startEdgeIndex < edges.size();
         ++startEdgeIndex) {
        if (used[startEdgeIndex])
            continue;

        const SliceEdge& startEdge = edges[startEdgeIndex];
        std::vector<int> path;
        path.reserve(64u);
        path.push_back(startEdge.a);
        path.push_back(startEdge.b);
        used[startEdgeIndex] = 1u;

        float length = startEdge.length;
        int current = startEdge.b;
        bool closed = false;
        for (size_t step = 0; step <= edges.size(); ++step) {
            if (current == path.front()) {
                closed = true;
                break;
            }

            int nextEdgeIndex = -1;
            for (int candidateEdgeIndex :
                 nodes[static_cast<size_t>(current)].edges) {
                if (candidateEdgeIndex < 0 ||
                    static_cast<size_t>(candidateEdgeIndex) >= edges.size() ||
                    used[static_cast<size_t>(candidateEdgeIndex)]) {
                    continue;
                }
                nextEdgeIndex = candidateEdgeIndex;
                break;
            }
            if (nextEdgeIndex < 0)
                break;

            const SliceEdge& nextEdge =
                edges[static_cast<size_t>(nextEdgeIndex)];
            used[static_cast<size_t>(nextEdgeIndex)] = 1u;
            length += nextEdge.length;
            current = nextEdge.a == current ? nextEdge.b : nextEdge.a;
            path.push_back(current);
        }

        if (!closed || path.size() < 4u)
            continue;

        SliceContour contour;
        contour.length = length;
        contour.points.reserve(path.size() - 1u);
        for (size_t i = 0; i + 1u < path.size(); ++i) {
            contour.points.push_back(
                nodes[static_cast<size_t>(path[i])].point);
        }
        contours.push_back(std::move(contour));
    }
}

void AppendSliceContoursForMesh(const RetopoMeshIndex& index,
                                const SlicePlane& plane,
                                const BoundingBox3& worldBounds,
                                std::vector<SliceContour>& contours) {
    const float diagonal = worldBounds.IsValid()
        ? worldBounds.Extent().Length()
        : 1.0f;
    const float tolerance =
        std::max(diagonal * 1.0e-5f, kMinSegmentLength);
    if (!SlicePlaneIntersectsBounds(plane, worldBounds, tolerance))
        return;

    const std::span<const float> positions = index.Positions();
    if (positions.size() != index.VertexCount() * 3u)
        return;

    const Mat4& localToWorld = index.WorldTransform();
    const Mat4& normalMatrix = index.NormalMatrix();

    // Express plane distance directly in mesh local space:
    // (M * p_local - plane.point) . plane.normal = p_local . localNormal - localOffset
    const Vec3 axisX = localToWorld.TransformVector({1.0f, 0.0f, 0.0f});
    const Vec3 axisY = localToWorld.TransformVector({0.0f, 1.0f, 0.0f});
    const Vec3 axisZ = localToWorld.TransformVector({0.0f, 0.0f, 1.0f});
    const Vec3 localNormal = {
        axisX.Dot(plane.normal),
        axisY.Dot(plane.normal),
        axisZ.Dot(plane.normal),
    };
    const float localOffset =
        plane.point.Dot(plane.normal) - localToWorld.GetTranslation().Dot(plane.normal);
    const bool useFaceCenterCull =
        index.FaceCenters().size() == index.FaceCount();
    const std::span<const Vec3> faceCenters = index.FaceCenters();
    const float faceReachLimit =
        index.MaxFaceReach() * localNormal.Length() + tolerance * 2.0f;

    std::vector<SliceNode> nodes;
    std::vector<SliceEdge> edges;
    std::unordered_set<uint64_t> edgeKeys;
    std::unordered_map<SliceGridKey, std::vector<int>, SliceGridKeyHash>
        nodeGrid;
    std::vector<SurfacePoint> faceIntersections;

    nodes.reserve(128u);
    edges.reserve(128u);
    edgeKeys.reserve(128u);
    nodeGrid.reserve(128u);

    for (size_t faceIndex = 0; faceIndex < index.FaceCount(); ++faceIndex) {
        if (useFaceCenterCull) {
            const float centerDist =
                faceCenters[faceIndex].Dot(localNormal) - localOffset;
            if (std::abs(centerDist) > faceReachLimit)
                continue;
        }
        const int denseFace = static_cast<int>(faceIndex);
        const std::span<const int> face = index.FaceVerticesDense(denseFace);
        if (face.size() < 3u)
            continue;

        bool hasNeg = false;
        bool hasPos = false;
        bool hasOn = false;
        for (int denseV : face) {
            Vec3 localV;
            if (!ReadSliceDensePosition(positions, denseV, localV))
                continue;
            const float d = localV.Dot(localNormal) - localOffset;
            if (std::abs(d) <= tolerance)
                hasOn = true;
            else if (d < 0.0f)
                hasNeg = true;
            else
                hasPos = true;
        }
        if (!hasOn && !(hasNeg && hasPos))
            continue;

        const Vec3 faceNormal =
            FaceWorldNormal(index,
                            denseFace,
                            positions,
                            localToWorld,
                            normalMatrix);
        const FaceId faceId = index.FaceIdAt(denseFace);
        faceIntersections.clear();
        faceIntersections.reserve(face.size());

        for (size_t i = 0; i < face.size(); ++i) {
            const int denseA = face[i];
            const int denseB = face[(i + 1u) % face.size()];

            Vec3 localA;
            Vec3 localB;
            if (!ReadSliceDensePosition(positions, denseA, localA) ||
                !ReadSliceDensePosition(positions, denseB, localB)) {
                continue;
            }
            const Vec3 worldA = localToWorld.TransformPoint(localA);
            const Vec3 worldB = localToWorld.TransformPoint(localB);
            const float distanceA = SlicePlaneDistance(plane, worldA);
            const float distanceB = SlicePlaneDistance(plane, worldB);
            const bool aOnPlane = std::abs(distanceA) <= tolerance;
            const bool bOnPlane = std::abs(distanceB) <= tolerance;
            if (aOnPlane && bOnPlane)
                continue;

            auto makePoint = [&](Vec3 world) {
                SurfacePoint point;
                point.world = world;
                point.normal = faceNormal;
                point.hasNormal = faceNormal.LengthSq() > 1.0e-12f;
                point.objectId = index.ObjectId();
                point.faceId = faceId;
                return point;
            };

            if (aOnPlane)
                AppendUniqueSliceIntersection(faceIntersections,
                                              makePoint(worldA),
                                              tolerance);

            const bool straddles =
                (distanceA < -tolerance && distanceB > tolerance) ||
                (distanceA > tolerance && distanceB < -tolerance);
            if (straddles) {
                const float t =
                    std::clamp(distanceA / (distanceA - distanceB),
                               0.0f,
                               1.0f);
                AppendUniqueSliceIntersection(
                    faceIntersections,
                    makePoint(Lerp(worldA, worldB, t)),
                    tolerance);
            }

            if (bOnPlane)
                AppendUniqueSliceIntersection(faceIntersections,
                                              makePoint(worldB),
                                              tolerance);
        }

        if (faceIntersections.size() < 2u)
            continue;

        for (size_t i = 0; i + 1u < faceIntersections.size(); i += 2u) {
            const int a = FindOrAddSliceNode(nodes,
                                             nodeGrid,
                                             faceIntersections[i],
                                             tolerance);
            const int b = FindOrAddSliceNode(nodes,
                                             nodeGrid,
                                             faceIntersections[i + 1u],
                                             tolerance);
            AddSliceGraphEdge(nodes, edges, edgeKeys, a, b);
        }
    }

    BuildSliceContoursFromGraph(nodes, edges, contours);
}

bool SliceContourProjectsOntoDrag(const SliceContour& contour,
                                  Vec2 startLocal,
                                  Vec2 endLocal,
                                  const CameraState& camera,
                                  int viewportWidth,
                                  int viewportHeight,
                                  float tolerancePixels) {
    if (contour.points.size() < 3u)
        return false;
    if (Distance(startLocal, endLocal) <= kRetopoSliceMinDragPixels)
        return false;

    SelectionProjector projector(camera, viewportWidth, viewportHeight);
    const Vec2 drag = endLocal - startLocal;
    const float dragLength = drag.Length();
    const Vec2 direction = drag / dragLength;
    float minAlong = std::numeric_limits<float>::max();
    float maxAlong = -std::numeric_limits<float>::max();
    float minDistance = std::numeric_limits<float>::max();
    for (const SurfacePoint& point : contour.points) {
        if (!projector.IsInFront(point.world))
            return false;

        const Vec2 screen = projector.ToScreen(point.world);
        const Vec2 offset = screen - startLocal;
        const float along = offset.Dot(direction);
        minAlong = std::min(minAlong, along);
        maxAlong = std::max(maxAlong, along);
        const float distance = (offset - direction * along).Length();
        minDistance = std::min(minDistance, distance);
    }

    return minAlong <= dragLength && maxAlong >= 0.0f &&
           minDistance <= tolerancePixels;
}

bool SliceContourVisibleAlongDrag(const SliceContour& contour,
                                  Vec2 startLocal,
                                  Vec2 endLocal,
                                  const CameraState& camera,
                                  int viewportWidth,
                                  int viewportHeight,
                                  float tolerancePixels,
                                  const RetopoSurfaceProjector& visibilityProjector) {
    if (contour.points.size() < 3u)
        return false;
    const Vec2 drag = endLocal - startLocal;
    const float dragLength = drag.Length();
    if (dragLength <= kRetopoSliceMinDragPixels)
        return false;
    const Vec2 direction = drag / dragLength;
    SelectionProjector projector(camera, viewportWidth, viewportHeight);

    auto testSample = [&](const SurfacePoint& sample) -> bool {
        if (!projector.IsInFront(sample.world))
            return false;
        const Vec2 screen = projector.ToScreen(sample.world);
        const Vec2 offset = screen - startLocal;
        const float along = offset.Dot(direction);
        if (along < -tolerancePixels || along > dragLength + tolerancePixels)
            return false;
        const float perp = (offset - direction * along).Length();
        if (perp > tolerancePixels * 1.5f)
            return false;
        return visibilityProjector.IsWorldPointVisible(
            sample.world, camera, &sample, 6.0f);
    };

    const size_t n = contour.points.size();
    for (size_t i = 0; i < n; ++i) {
        const SurfacePoint& a = contour.points[i];
        const SurfacePoint& b = contour.points[(i + 1u) % n];
        if (testSample(a))
            return true;
        if (testSample(LerpSurfacePoint(a, b, 0.5f)))
            return true;
    }
    return false;
}

std::vector<SurfacePoint> PrepareSliceLoopControls(
    const SliceContour& contour) {
    if (contour.points.size() < 3u)
        return {};
    std::vector<SurfacePoint> controls = contour.points;
    controls.push_back(controls.front());
    return controls;
}

} // namespace

std::vector<std::vector<SurfacePoint>> BuildRetopoSliceLoops(
    const ClayViewportCamera& viewport,
    Vec2 startScreen,
    Vec2 endScreen,
    Vec2 startLocal,
    Vec2 endLocal,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight,
    const RetopoSettings& settings,
    const RetopoSliceOptions& options,
    ClayCommandContext* cmdCtx) {
    const std::optional<SlicePlane> plane =
        BuildSlicePlane(viewport, startScreen, endScreen);
    if (!plane)
        return {};

    std::vector<std::string> allowedReferences;
    if (!options.referenceObjectIds.empty()) {
        allowedReferences.reserve(options.referenceObjectIds.size());
        for (const std::string& id : options.referenceObjectIds) {
            if (!id.empty())
                allowedReferences.push_back(id);
        }
    }

    const auto meshes = GetRetopoMeshCache().CollectVisibleMeshes(
        cmdCtx, allowedReferences, options.excludedObjectId, true, false);

    std::vector<SliceContour> contours;
    contours.reserve(8u);
    for (const auto& index : meshes) {
        if (!index || !index->IsValid())
            continue;
        AppendSliceContoursForMesh(*index, *plane, index->WorldBounds(), contours);
    }

    const float screenTolerance =
        std::max(settings.snapPixels, kRetopoSliceMinDragPixels * 2.0f);
    std::vector<std::vector<SurfacePoint>> loops;
    loops.reserve(contours.size());
    for (const SliceContour& contour : contours) {
        if (!SliceContourProjectsOntoDrag(contour,
                                          startLocal,
                                          endLocal,
                                          camera,
                                          viewportWidth,
                                          viewportHeight,
                                          screenTolerance)) {
            continue;
        }
        if (options.frontmostOnly && options.visibilityProjector &&
            !SliceContourVisibleAlongDrag(contour,
                                          startLocal,
                                          endLocal,
                                          camera,
                                          viewportWidth,
                                          viewportHeight,
                                          screenTolerance,
                                          *options.visibilityProjector)) {
            continue;
        }
        std::vector<SurfacePoint> controls =
            PrepareSliceLoopControls(contour);
        if (!controls.empty())
            loops.push_back(std::move(controls));
    }

    return loops;
}

std::vector<std::vector<SurfacePoint>> BuildRetopoSliceLoops(
    const ClayViewportCamera& viewport,
    Vec2 startScreen,
    Vec2 endScreen,
    Vec2 startLocal,
    Vec2 endLocal,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight,
    const RetopoSettings& settings,
    const std::string& excludedObjectId,
    ClayCommandContext* cmdCtx) {
    RetopoSliceOptions options;
    options.excludedObjectId = excludedObjectId;
    options.frontmostOnly = false;
    return BuildRetopoSliceLoops(viewport,
                                 startScreen,
                                 endScreen,
                                 startLocal,
                                 endLocal,
                                 camera,
                                 viewportWidth,
                                 viewportHeight,
                                 settings,
                                 options,
                                 cmdCtx);
}

} // namespace clay::retopo
