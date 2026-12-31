#include "tool/RetopoSymmetry.h"

#include "tool/RetopoGeometry.h"
#include "meshing/RetopoTopology.h"

#include <algorithm>
#include <cmath>
#include <cctype>
#include <limits>
#include <set>
#include <span>
#include <string>

namespace clay::retopo {
namespace {

constexpr float kRetopoSymmetryMinTolerance = 1.0e-6f;

std::string NormalizeToken(std::string_view token) {
    std::string normalized;
    normalized.reserve(token.size());
    for (char ch : token) {
        if (ch == ' ' || ch == '_' || ch == '-')
            continue;
        normalized.push_back(
            static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
    }
    return normalized;
}

float EditableSideSign(RetopoSymmetryDirection direction) {
    return direction == RetopoSymmetryDirection::PositiveToNegative ? 1.0f
                                                                    : -1.0f;
}

float AxisCoordinate(RetopoSymmetryAxis axis, Vec3 world) {
    switch (axis) {
    case RetopoSymmetryAxis::Y:
        return world.y;
    case RetopoSymmetryAxis::Z:
        return world.z;
    case RetopoSymmetryAxis::X:
    default:
        return world.x;
    }
}

void SetAxisCoordinate(RetopoSymmetryAxis axis, Vec3& world, float value) {
    switch (axis) {
    case RetopoSymmetryAxis::Y:
        world.y = value;
        break;
    case RetopoSymmetryAxis::Z:
        world.z = value;
        break;
    case RetopoSymmetryAxis::X:
    default:
        world.x = value;
        break;
    }
}

bool SurfacePointHasBoundaryBinding(const SurfacePoint& point) {
    return point.boundaryVertex.IsValid() || point.boundaryEdge.IsValid();
}

bool AnchorShouldConstrain(const Anchor& anchor) {
    return !anchor.boundary && !SurfacePointHasBoundaryBinding(anchor.point);
}

bool AnchorOnSymmetryLine(const Anchor& anchor,
                          const RetopoSymmetrySettings& settings,
                          float tolerance) {
    return std::fabs(RetopoSymmetrySignedCoordinate(settings, anchor.point.world)) <=
           std::max(tolerance, kRetopoSymmetryMinTolerance);
}

bool SegmentConnectsAnchors(const Segment& segment, int a, int b) {
    return (segment.anchorA == a && segment.anchorB == b) ||
           (segment.anchorA == b && segment.anchorB == a);
}

bool SnapshotHasPatchSegmentBetween(const Snapshot& snapshot, int a, int b) {
    return std::any_of(snapshot.segments.begin(),
                       snapshot.segments.end(),
                       [&](const Segment& segment) {
                           return segment.patchGraph &&
                                  SegmentConnectsAnchors(segment, a, b);
                       });
}

const Anchor* SnapshotAnchorById(const Snapshot& snapshot, int anchorId) {
    return FindAnchor(std::span<const Anchor>(snapshot.anchors), anchorId);
}

void AppendVirtualSymmetrySegment(Snapshot& snapshot,
                                  int anchorA,
                                  int anchorB) {
    const Anchor* a = SnapshotAnchorById(snapshot, anchorA);
    const Anchor* b = SnapshotAnchorById(snapshot, anchorB);
    if (!a || !b || anchorA == anchorB)
        return;

    Segment segment;
    segment.id = snapshot.nextSegmentId++;
    segment.anchorA = anchorA;
    segment.anchorB = anchorB;
    segment.patchGraph = true;
    segment.controls = {a->point, b->point};
    segment.renderPoints = {a->point.world, b->point.world};
    snapshot.segments.push_back(std::move(segment));
}

void AppendPreviewForFace(RetopoMeshBuildResult& result,
                          const std::vector<int>& face,
                          int patchId) {
    if (face.size() < 3u)
        return;

    auto vertexAt = [&](int index) {
        return index >= 0 && static_cast<size_t>(index) < result.vertices.size()
            ? result.vertices[static_cast<size_t>(index)]
            : Vec3{};
    };

    const Vec3 p0 = vertexAt(face[0]);
    for (size_t i = 1u; i + 1u < face.size(); ++i) {
        result.previewFillVerts.push_back(p0);
        result.previewFillVerts.push_back(vertexAt(face[i]));
        result.previewFillVerts.push_back(vertexAt(face[i + 1u]));
        result.previewFillPatchIds.push_back(patchId);
    }

    for (size_t i = 0; i < face.size(); ++i) {
        result.previewWireVerts.push_back(vertexAt(face[i]));
        result.previewWireVerts.push_back(
            vertexAt(face[(i + 1u) % face.size()]));
    }
}

Vec3 RetopoMirrorPoint(Vec3 point, const RetopoSymmetrySettings& settings) {
    point = settings.worldToLocal.TransformPoint(point);
    SetAxisCoordinate(settings.axis, point, -AxisCoordinate(settings.axis, point));
    return settings.localToWorld.TransformPoint(point);
}

RetopoMeshVertexBinding RetopoSourceBinding(
    const RetopoMeshBuildResult& source,
    size_t vertexIndex) {
    return vertexIndex < source.vertexBindings.size()
        ? source.vertexBindings[vertexIndex]
        : RetopoMeshVertexBinding{};
}

bool AppendMappedFace(RetopoMeshBuildResult& result,
                      const std::vector<int>& sourceFace,
                      const std::vector<int>& vertexMap,
                      bool reverseWinding,
                      int patchId) {
    if (sourceFace.size() < 3u)
        return false;

    std::vector<int> face;
    face.reserve(sourceFace.size());
    auto appendVertex = [&](int sourceIndex) {
        if (sourceIndex < 0 ||
            static_cast<size_t>(sourceIndex) >= vertexMap.size()) {
            return;
        }
        const int mapped = vertexMap[static_cast<size_t>(sourceIndex)];
        if (mapped < 0)
            return;
        if (!face.empty() && face.back() == mapped)
            return;
        face.push_back(mapped);
    };

    if (reverseWinding) {
        for (auto it = sourceFace.rbegin(); it != sourceFace.rend(); ++it)
            appendVertex(*it);
    } else {
        for (int sourceIndex : sourceFace)
            appendVertex(sourceIndex);
    }

    if (face.size() >= 2u && face.front() == face.back())
        face.pop_back();
    if (face.size() < 3u)
        return false;

    std::set<int> unique(face.begin(), face.end());
    if (unique.size() < 3u)
        return false;

    result.faces.push_back(std::move(face));
    result.facePatchIds.push_back(patchId);
    return true;
}

void RebuildRetopoPreviewBuffers(RetopoMeshBuildResult& result) {
    result.previewFillVerts.clear();
    result.previewFillPatchIds.clear();
    result.previewWireVerts.clear();
    result.previewFillVerts.reserve(result.faces.size() * 6u);
    result.previewFillPatchIds.reserve(result.faces.size() * 2u);
    result.previewWireVerts.reserve(result.faces.size() * 8u);
    for (size_t faceIndex = 0; faceIndex < result.faces.size(); ++faceIndex) {
        const int patchId =
            faceIndex < result.facePatchIds.size()
                ? result.facePatchIds[faceIndex]
                : -1;
        AppendPreviewForFace(result, result.faces[faceIndex], patchId);
    }
}

bool BuildDirectRetopoMirrorResult(
    const RetopoMeshBuildResult& source,
    const RetopoSymmetrySettings& settings,
    float mergeThreshold,
    RetopoMeshBuildResult& result) {
    result = source;
    result.vertices.clear();
    result.vertexBindings.clear();
    result.faces.clear();
    result.facePatchIds.clear();

    const float tolerance =
        std::max(mergeThreshold, kRetopoSymmetryMinTolerance);
    const size_t sourceVertexCount = source.vertices.size();
    std::vector<int> sourceMap(sourceVertexCount, -1);
    std::vector<int> mirrorMap(sourceVertexCount, -1);
    result.vertices.reserve(sourceVertexCount * 2u);
    result.vertexBindings.reserve(sourceVertexCount * 2u);

    auto addVertex = [&](Vec3 vertex, RetopoMeshVertexBinding binding) {
        const int index = static_cast<int>(result.vertices.size());
        result.vertices.push_back(vertex);
        result.vertexBindings.push_back(binding);
        return index;
    };

    for (size_t i = 0; i < sourceVertexCount; ++i) {
        Vec3 vertex = source.vertices[i];
        if (std::fabs(RetopoSymmetrySignedCoordinate(settings, vertex)) <= tolerance)
            vertex = ProjectToRetopoSymmetryPlane(settings, vertex);
        sourceMap[i] = addVertex(vertex, RetopoSourceBinding(source, i));
    }

    for (size_t i = 0; i < sourceVertexCount; ++i) {
        const float coordinate =
            RetopoSymmetrySignedCoordinate(settings, source.vertices[i]);
        if (std::fabs(coordinate) <= tolerance) {
            mirrorMap[i] = sourceMap[i];
            continue;
        }
        mirrorMap[i] = addVertex(RetopoMirrorPoint(source.vertices[i],
                                                   settings),
                                 {});
    }

    result.faces.reserve(source.faces.size() * 2u);
    result.facePatchIds.reserve(source.faces.size() * 2u);
    for (size_t faceIndex = 0; faceIndex < source.faces.size(); ++faceIndex) {
        const int patchId =
            faceIndex < source.facePatchIds.size()
                ? source.facePatchIds[faceIndex]
                : -1;
        AppendMappedFace(result,
                         source.faces[faceIndex],
                         sourceMap,
                         false,
                         patchId);
        AppendMappedFace(result,
                         source.faces[faceIndex],
                         mirrorMap,
                         true,
                         patchId);
    }

    RebuildRetopoPreviewBuffers(result);
    return result.HasMesh();
}

} // namespace

std::vector<std::string> RetopoSymmetryAxisOptions() {
    return {"X", "Y", "Z"};
}

std::vector<std::string> RetopoSymmetryDirectionOptions() {
    return {"+ to -", "- to +"};
}

RetopoSymmetryAxis RetopoSymmetryAxisFromToken(std::string_view token) {
    const std::string normalized = NormalizeToken(token);
    if (normalized == "y")
        return RetopoSymmetryAxis::Y;
    if (normalized == "z")
        return RetopoSymmetryAxis::Z;
    return RetopoSymmetryAxis::X;
}

RetopoSymmetryDirection RetopoSymmetryDirectionFromToken(
    std::string_view token) {
    const std::string normalized = NormalizeToken(token);
    if (normalized == "to+" ||
        normalized == "+" ||
        normalized == "neg" ||
        normalized == "negtopos" ||
        normalized == "negativetopositive") {
        return RetopoSymmetryDirection::NegativeToPositive;
    }
    return RetopoSymmetryDirection::PositiveToNegative;
}

const char* RetopoSymmetryAxisToken(RetopoSymmetryAxis axis) {
    switch (axis) {
    case RetopoSymmetryAxis::Y:
        return "Y";
    case RetopoSymmetryAxis::Z:
        return "Z";
    case RetopoSymmetryAxis::X:
    default:
        return "X";
    }
}

const char* RetopoSymmetryDirectionToken(
    RetopoSymmetryDirection direction) {
    return direction == RetopoSymmetryDirection::NegativeToPositive
        ? "- to +"
        : "+ to -";
}

int RetopoSymmetryAxisIndex(RetopoSymmetryAxis axis) {
    switch (axis) {
    case RetopoSymmetryAxis::Y:
        return 1;
    case RetopoSymmetryAxis::Z:
        return 2;
    case RetopoSymmetryAxis::X:
    default:
        return 0;
    }
}

Vec3 RetopoSymmetryPlaneNormal(RetopoSymmetryAxis axis) {
    switch (axis) {
    case RetopoSymmetryAxis::Y:
        return {0.0f, 1.0f, 0.0f};
    case RetopoSymmetryAxis::Z:
        return {0.0f, 0.0f, 1.0f};
    case RetopoSymmetryAxis::X:
    default:
        return {1.0f, 0.0f, 0.0f};
    }
}

Vec3 RetopoSymmetryPlaneNormal(const RetopoSymmetrySettings& settings) {
    return settings.worldToLocal.Transpose().TransformVector(
        RetopoSymmetryPlaneNormal(settings.axis)).Normalized();
}

Vec3 ProjectToRetopoSymmetryPlane(const RetopoSymmetrySettings& settings, Vec3 world) {
    Vec3 local = settings.worldToLocal.TransformPoint(world);
    SetAxisCoordinate(settings.axis, local, 0);
    return settings.localToWorld.TransformPoint(local);
}

float RetopoSymmetrySignedCoordinate(
    const RetopoSymmetrySettings& settings,
    Vec3 world) {
    return RetopoSymmetryPlaneNormal(settings).Dot(world - settings.localToWorld.GetTranslation()) *
           EditableSideSign(settings.direction);
}

bool RetopoSymmetryPointAllowed(const RetopoSymmetrySettings& settings,
                                Vec3 world,
                                float tolerance) {
    if (!settings.enabled)
        return true;
    return RetopoSymmetrySignedCoordinate(settings, world) >=
           -std::max(tolerance, 0.0f);
}

float RetopoSymmetryWorldSnapTolerance(const CameraState& camera,
                                       Vec3 world,
                                       int viewportHeight,
                                       float snapPixels,
                                       float fallbackWorldSpacing) {
    if (viewportHeight <= 1)
        return std::max(fallbackWorldSpacing, kRetopoSymmetryMinTolerance);

    float worldPerPixel = fallbackWorldSpacing;
    if (camera.projection == CameraProjection::Orthographic) {
        worldPerPixel =
            (2.0f * std::max(camera.fovy, 1.0e-6f)) /
            static_cast<float>(viewportHeight);
    } else {
        const float distance = std::max(Distance(camera.position, world), 0.001f);
        const float halfFov = camera.fovy * 0.5f * (kPi / 180.0f);
        worldPerPixel =
            (2.0f * distance * std::tan(halfFov)) /
            static_cast<float>(viewportHeight);
    }
    return std::max(worldPerPixel * std::max(snapPixels, 1.0f),
                    kRetopoSymmetryMinTolerance);
}

bool ConstrainPointToRetopoSymmetry(
    const RetopoSymmetrySettings& settings,
    float snapTolerance,
    Vec3& world) {
    if (!settings.enabled)
        return false;

    const float signedCoordinate = RetopoSymmetrySignedCoordinate(settings, world);
    const float tolerance = std::max(snapTolerance, kRetopoSymmetryMinTolerance);
    if (signedCoordinate > tolerance)
        return false;

    const Vec3 constrained = ProjectToRetopoSymmetryPlane(settings, world);
    if (DistanceSq(constrained, world) <=
        kRetopoSymmetryMinTolerance * kRetopoSymmetryMinTolerance) {
        world = constrained;
        return false;
    }

    world = constrained;
    return true;
}

bool ConstrainSurfacePointToRetopoSymmetry(
    const RetopoSymmetrySettings& settings,
    float snapTolerance,
    SurfacePoint& point) {
    if (SurfacePointHasBoundaryBinding(point))
        return false;
    return ConstrainPointToRetopoSymmetry(settings, snapTolerance, point.world);
}

bool ConstrainStrokeSampleToRetopoSymmetry(
    const RetopoSymmetrySettings& settings,
    float snapTolerance,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight,
    StrokeSample& sample) {
    const float signedCoordinate =
        RetopoSymmetrySignedCoordinate(settings, sample.point.world);
    if (sample.snapAnchor >= 0 || sample.snapSegment >= 0) {
        sample.symmetryLine = sample.symmetryLine || std::abs(signedCoordinate) <= kRetopoSymmetryMinTolerance;
        return false;
    }
    const bool shouldSnapToLine =
        signedCoordinate <=
        std::max(snapTolerance, kRetopoSymmetryMinTolerance);

    if (!ConstrainSurfacePointToRetopoSymmetry(settings, snapTolerance, sample.point)) {
        sample.symmetryLine = sample.symmetryLine || shouldSnapToLine;
        return false;
    }

    sample.snapAnchor = -1;
    sample.snapSegment = -1;
    sample.snapSegmentT = 0.0f;
    sample.intersection = false;
    sample.symmetryLine = true;

    SelectionProjector projector(camera,
                                 std::max(1, viewportWidth),
                                 std::max(1, viewportHeight));
    if (projector.IsInFront(sample.point.world))
        sample.screen = projector.ToScreen(sample.point.world);
    return true;
}

bool ApplyRetopoSymmetryConstraintToSnapshot(
    const RetopoSymmetrySettings& settings,
    float snapTolerance,
    Snapshot& snapshot) {
    if (!settings.enabled)
        return false;

    bool changed = false;
    for (Anchor& anchor : snapshot.anchors) {
        if (!AnchorShouldConstrain(anchor))
            continue;
        changed = ConstrainSurfacePointToRetopoSymmetry(
                      settings,
                      snapTolerance,
                      anchor.point) ||
                  changed;
    }

    for (Segment& segment : snapshot.segments) {
        if (!segment.patchGraph || segment.boundary)
            continue;
        for (SurfacePoint& control : segment.controls) {
            changed = ConstrainSurfacePointToRetopoSymmetry(
                          settings,
                          snapTolerance,
                          control) ||
                      changed;
        }
        for (Vec3& point : segment.renderPoints) {
            changed = ConstrainPointToRetopoSymmetry(
                          settings,
                          snapTolerance,
                          point) ||
                      changed;
        }
    }
    return changed;
}

Snapshot BuildRetopoSymmetryMeshingSnapshot(
    const Snapshot& source,
    const RetopoSymmetrySettings& settings,
    float lineTolerance) {
    if (!settings.enabled)
        return source;

    Snapshot result = source;
    if (result.anchors.empty() || result.segments.empty())
        return result;

    std::vector<int> lineAnchors;
    for (const Anchor& anchor : result.anchors)
        if (AnchorOnSymmetryLine(anchor, settings, lineTolerance))
            lineAnchors.push_back(anchor.id);

    const auto closures = FindRetopoOpenPatchBoundaries(
        result.anchors, result.segments, result.anchorSegmentOrders, lineAnchors);
    for (auto face : closures) {
        const int anchorA = face.anchors.back(), anchorB = face.anchors.front();
        if (SnapshotHasPatchSegmentBetween(result, anchorA, anchorB))
            continue;
        const int closingSegment = result.nextSegmentId;
        AppendVirtualSymmetrySegment(result, anchorA, anchorB);
        face.segments.push_back(closingSegment);
        if (!FinalizeRetopoPatchFace(result.anchors, result.segments, face)) continue;
        face.id = result.nextFaceId++;
        result.faces.push_back(std::move(face));
    }
    result.anchorSegmentOrders = BuildRetopoAnchorSegmentOrders(
        result.anchors, result.segments, result.anchorSegmentOrders);
    return result;
}

std::vector<StrokeSample> CollapseRetopoSymmetryLineRuns(
    std::span<const StrokeSample> samples,
    float minDistance) {
    std::vector<StrokeSample> result;
    result.reserve(samples.size());
    const float minDistanceSq = std::max(minDistance, 0.0f) *
                                std::max(minDistance, 0.0f);

    size_t i = 0;
    while (i < samples.size()) {
        if (!samples[i].symmetryLine) {
            result.push_back(samples[i]);
            ++i;
            continue;
        }

        const size_t runStart = i;
        size_t runEnd = i + 1u;
        while (runEnd < samples.size() && samples[runEnd].symmetryLine)
            ++runEnd;

        auto appendLineSample = [&](const StrokeSample& sample) {
            if (!result.empty() &&
                result.back().symmetryLine &&
                DistanceSq(result.back().point.world, sample.point.world) <=
                    minDistanceSq) {
                result.back() = sample;
                return;
            }
            result.push_back(sample);
        };

        if (runStart == 0u && runEnd == samples.size()) {
            appendLineSample(samples[runEnd - 1u]);
        } else if (runStart == 0u) {
            appendLineSample(samples[runEnd - 1u]);
        } else if (runEnd == samples.size()) {
            appendLineSample(samples[runStart]);
        } else {
            appendLineSample(samples[runStart]);
            if (DistanceSq(samples[runStart].point.world,
                    samples[runEnd - 1u].point.world) > minDistanceSq) {
                appendLineSample(samples[runEnd - 1u]);
            }
        }

        i = runEnd;
    }

    return result;
}

std::vector<BoundaryConstraint> FilterRetopoBoundaryConstraintsForSymmetry(
    const std::vector<BoundaryConstraint>& constraints,
    const RetopoSymmetrySettings& settings,
    float tolerance) {
    if (!settings.enabled)
        return constraints;

    std::vector<BoundaryConstraint> result;
    result.reserve(constraints.size());
    const float effectiveTolerance =
        std::max(tolerance, kRetopoSymmetryMinTolerance);
    for (const BoundaryConstraint& constraint : constraints) {
        if (RetopoSymmetryPointAllowed(settings,
                                       constraint.a.world,
                                       effectiveTolerance) &&
            RetopoSymmetryPointAllowed(settings,
                                       constraint.b.world,
                                       effectiveTolerance)) {
            result.push_back(constraint);
        }
    }
    return result;
}

bool BuildSymmetricRetopoMeshResult(const RetopoMeshBuildResult& source,
                                    const RetopoSymmetrySettings& settings,
                                    float mergeThreshold,
                                    RetopoMeshBuildResult& result,
                                    std::string* error) {
    result = source;
    if (!settings.enabled)
        return true;
    if (!source.HasMesh()) {
        if (error)
            *error = "Retopo symmetry input mesh is empty.";
        return false;
    }

    if (!BuildDirectRetopoMirrorResult(source,
                                       settings,
                                       mergeThreshold,
                                       result)) {
        if (error)
            *error = "Retopo symmetry mirror result was empty.";
        return false;
    }
    result.poles = source.poles;
    const float seamTol = std::max(mergeThreshold, kRetopoSymmetryMinTolerance);
    for (const RetopoMeshPole& pole : source.poles) {
        if (std::fabs(RetopoSymmetrySignedCoordinate(settings, pole.world)) <= seamTol)
            continue;
        RetopoMeshPole mirrored = pole;
        mirrored.vertexIndex    = -1;
        mirrored.world          = RetopoMirrorPoint(pole.world, settings);
        mirrored.draggable      = false;
        result.poles.push_back(mirrored);
    }
    return true;
}

} // namespace clay::retopo
