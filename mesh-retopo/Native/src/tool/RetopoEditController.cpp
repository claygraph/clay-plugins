#include "tool/RetopoEditController.h"

#include "tool/RetopoConstants.h"
#include "tool/RetopoCurveProcessor.h"
#include "tool/RetopoGeometry.h"
#include "tool/RetopoGuideModel.h"
#include "tool/RetopoGuidePicker.h"
#include "tool/RetopoSurfaceProjector.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <optional>
#include <unordered_map>

namespace clay::retopo {
namespace {

std::vector<Vec3> BuildStableNudgeRenderPoints(
    const std::vector<SurfacePoint>& controls,
    const RetopoSettings& settings) {
    std::vector<Vec3> points;
    points.reserve(controls.size());
    for (const SurfacePoint& control : controls) {
        if (points.empty() ||
            DistanceSq(points.back(), control.world) >
                kMinSegmentLength * kMinSegmentLength) {
            points.push_back(control.world);
        }
    }
    if (points.size() < 2u)
        return points;

    const float spacing = std::max(settings.sampleSpacing, 0.001f);
    std::vector<Vec3> renderPoints;
    renderPoints.reserve(points.size() * 2u);
    renderPoints.push_back(points.front());
    for (size_t i = 0; i + 1u < points.size(); ++i) {
        const Vec3 a = points[i];
        const Vec3 b = points[i + 1u];
        const float length = Distance(a, b);
        if (length <= kMinSegmentLength)
            continue;

        const int steps = std::max(
            1,
            static_cast<int>(std::ceil(length / spacing)));
        for (int step = 1; step <= steps; ++step) {
            const float t =
                static_cast<float>(step) / static_cast<float>(steps);
            const Vec3 point = Lerp(a, b, t);
            if (DistanceSq(renderPoints.back(), point) >
                kMinSegmentLength * kMinSegmentLength) {
                renderPoints.push_back(point);
            }
        }
    }
    return renderPoints;
}

float WorldPerPixelAt(const CameraState& camera, Vec3 world, int viewportHeight) {
    if (camera.projection == CameraProjection::Orthographic) {
        return viewportHeight > 1
            ? (2.0f * std::max(camera.fovy, 1.0e-6f)) /
                  static_cast<float>(viewportHeight)
            : 1.0f;
    }

    const float distance = Distance(camera.position, world);
    const float fovRad = camera.fovy * (kPi / 180.0f);
    const float tanHalfFov = std::tan(fovRad * 0.5f);
    return viewportHeight > 1
        ? (2.0f * distance * tanHalfFov) / static_cast<float>(viewportHeight)
        : 1.0f;
}

void CacheScreenSlideBasis(const CameraState& camera,
                           Vec3 world,
                           int viewportHeight,
                           Vec3& outRight,
                           Vec3& outUp,
                           float& outWorldPerPixel) {
    const Mat4 view = camera.getViewMatrix();
    outRight = Vec3{view.m[0], view.m[4], view.m[8]};
    outUp = Vec3{view.m[1], view.m[5], view.m[9]};
    if (outRight.LengthSq() <= 1.0e-12f)
        outRight = {1.0f, 0.0f, 0.0f};
    else
        outRight = outRight.Normalized();
    if (outUp.LengthSq() <= 1.0e-12f)
        outUp = {0.0f, 1.0f, 0.0f};
    else
        outUp = outUp.Normalized();
    outWorldPerPixel =
        std::max(WorldPerPixelAt(camera, world, viewportHeight), 1.0e-6f);
}

SurfaceSlideSolverSettings RetopoNudgeSlideSettings(
    const RetopoSettings& settings) {
    SurfaceSlideSolverSettings solver;
    solver.supportRings = 10.0f;
    solver.maxSolverVertices = 2048.0f;
    solver.maxSubsteps = 32.0f;
    solver.iterationsPerSubstep =
        static_cast<float>(std::max(settings.strokeSmoothIterations, 5));
    solver.maxSubstepRestScale = 0.45f;
    solver.maxSurfaceStepRestScale = 0.25f;
    solver.fieldSmoothingIterations = 3.0f;
    solver.fieldSmoothingStrength = 0.35f;
    solver.goalStiffness = 0.65f;
    solver.edgeTensionStiffness = 0.9f;
    solver.edgeCompressionBarrierRatio = 0.55f;
    solver.edgeCompressionBarrierStiffness = 0.5f;
    solver.compressionLaplacianStiffness = 0.55f;
    solver.motionLaplacianStiffness = 0.55f;
    solver.angleStiffness = 0.0f;
    return solver;
}

int DenseFaceForPoint(const RetopoMeshIndex& index,
                      const SurfacePoint& point) {
    if (!point.faceId.IsValid())
        return -1;
    const std::optional<int> dense = index.DenseFace(point.faceId);
    return dense ? *dense : -1;
}

int ResolveDenseFaceForLocalPoint(const RetopoMeshIndex& index,
                                  const Vec3& localPos,
                                  const Vec3& localNormalHint,
                                  float initialRadius) {
    const auto positions = index.Positions();
    const auto triangles = index.TriIndices();
    if (positions.size() < 9u || triangles.size() < 3u || index.FaceCount() == 0u)
        return -1;

    std::vector<int> candidates;
    float radius = std::max(initialRadius, 0.02f);
    for (int attempt = 0; attempt < 10; ++attempt) {
        candidates.clear();
        index.QueryLocalSphereFacesDense(localPos, radius, candidates);
        if (!candidates.empty())
            break;
        radius *= 2.5f;
    }

    auto scoreCandidates = [&](const std::vector<int>& list, bool checkNormal) -> int {
        float bestDistSq = std::numeric_limits<float>::infinity();
        int bestFace = -1;
        for (int candidate : list) {
            const auto range = index.FaceTriangleRange(candidate);
            for (int t = range.first; t < range.first + range.second; ++t) {
                Vec3 a, b, c;
                if (!TryReadDensePosition(positions, triangles[static_cast<size_t>(t) * 3u], a) ||
                    !TryReadDensePosition(positions, triangles[static_cast<size_t>(t) * 3u + 1u], b) ||
                    !TryReadDensePosition(positions, triangles[static_cast<size_t>(t) * 3u + 2u], c)) {
                    continue;
                }
                if (checkNormal && localNormalHint.LengthSq() > 1.0e-12f) {
                    const Vec3 n = (b - a).Cross(c - a);
                    if (n.LengthSq() > 1.0e-12f && n.Normalized().Dot(localNormalHint) < -0.1f)
                        continue;
                }
                const Vec3 ab = b - a;
                const Vec3 ac = c - a;
                const Vec3 ap = localPos - a;
                const float d1 = ab.Dot(ap);
                const float d2 = ac.Dot(ap);
                Vec3 closest;
                if (d1 <= 0.0f && d2 <= 0.0f) {
                    closest = a;
                } else {
                    const Vec3 bp = localPos - b;
                    const float d3 = ab.Dot(bp);
                    const float d4 = ac.Dot(bp);
                    if (d3 >= 0.0f && d4 <= d3) {
                        closest = b;
                    } else {
                        const float vc = d1 * d4 - d3 * d2;
                        if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) {
                            const float v = d1 / std::max(d1 - d3, 1.0e-12f);
                            closest = a + ab * v;
                        } else {
                            const Vec3 cp = localPos - c;
                            const float d5 = ab.Dot(cp);
                            const float d6 = ac.Dot(cp);
                            if (d6 >= 0.0f && d5 <= d6) {
                                closest = c;
                            } else {
                                const float vb = d5 * d2 - d1 * d6;
                                if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
                                    const float w = d2 / std::max(d2 - d6, 1.0e-12f);
                                    closest = a + ac * w;
                                } else {
                                    const float va = d3 * d6 - d5 * d4;
                                    if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) {
                                        const float w = (d4 - d3) / std::max((d4 - d3) + (d5 - d6), 1.0e-12f);
                                        closest = b + (c - b) * w;
                                    } else {
                                        const float denom = 1.0f / std::max(va + vb + vc, 1.0e-12f);
                                        const float v = vb * denom;
                                        const float w = vc * denom;
                                        closest = a + ab * v + ac * w;
                                    }
                                }
                            }
                        }
                    }
                }
                const float distSq = DistanceSq(closest, localPos);
                if (distSq < bestDistSq) {
                    bestDistSq = distSq;
                    bestFace = candidate;
                }
            }
        }
        return bestFace;
    };

    if (!candidates.empty()) {
        int face = scoreCandidates(candidates, true);
        if (face < 0)
            face = scoreCandidates(candidates, false);
        if (face >= 0)
            return face;
    }

    float bestDistSq = std::numeric_limits<float>::infinity();
    int bestFace = -1;
    const size_t faceCount = index.FaceCount();
    for (size_t f = 0; f < faceCount; ++f) {
        const auto range = index.FaceTriangleRange(static_cast<int>(f));
        for (int t = range.first; t < range.first + range.second; ++t) {
            Vec3 a, b, c;
            if (!TryReadDensePosition(positions, triangles[static_cast<size_t>(t) * 3u], a) ||
                !TryReadDensePosition(positions, triangles[static_cast<size_t>(t) * 3u + 1u], b) ||
                !TryReadDensePosition(positions, triangles[static_cast<size_t>(t) * 3u + 2u], c)) {
                continue;
            }
            const Vec3 center = (a + b + c) * (1.0f / 3.0f);
            const float distSq = DistanceSq(center, localPos);
            if (distSq < bestDistSq) {
                bestDistSq = distSq;
                bestFace = static_cast<int>(f);
            }
        }
    }
    return bestFace;
}

void PushUniqueFace(std::vector<int>& faces, int denseFace) {
    if (denseFace < 0)
        return;
    if (std::find(faces.begin(), faces.end(), denseFace) == faces.end())
        faces.push_back(denseFace);
}

float SmoothAnchorSlideWeight(float fromFixedEndpoint) {
    const float t = RetopoClamp01(fromFixedEndpoint);
    return t * t * (3.0f - 2.0f * t);
}

void ApplySlideOutputToSurfacePoint(
    const SurfaceSlideParticleOutput& output,
    SurfacePoint& control,
    const Mat4& surfaceToWorld,
    const std::shared_ptr<const RetopoMeshIndex>& surfaceIndex,
    const std::string& surfaceObjectId) {
    control.world = surfaceToWorld.TransformPoint(output.localPosition);
    Vec3 normal = surfaceToWorld.TransformVector(output.localNormal);
    if (normal.LengthSq() > 1.0e-12f) {
        control.normal = normal.Normalized();
        control.hasNormal = true;
    }
    control.objectId = surfaceObjectId;
    if (surfaceIndex && output.denseFace >= 0) {
        const FaceId faceId = surfaceIndex->FaceIdAt(output.denseFace);
        if (faceId.IsValid())
            control.faceId = faceId;
    }
}

} // namespace

RetopoEditController::RetopoEditController(const RetopoSettings& settings)
    : settings_(settings) {}

void RetopoEditController::Clear() {
    anchorDrag_ = {};
    segmentNudge_ = {};
    activeAnchorId_ = -1;
    activeSegmentId_ = -1;
}

bool RetopoEditController::CancelGuideEdit(RetopoGuideModel& guides) {
    if (anchorDrag_.anchorId >= 0)
        guides.RestoreSnapshot(anchorDrag_.before);
    else if (segmentNudge_.segmentId >= 0)
        guides.RestoreSnapshot(segmentNudge_.before);
    else
        return false;
    Clear();
    return true;
}

bool RetopoEditController::BeginAnchorDrag(
    int anchorId,
    RetopoGuideModel& guides,
    const std::shared_ptr<const RetopoMeshIndex>& surfaceMesh) {
    Anchor* anchor = guides.FindAnchor(anchorId);
    if (!anchor || anchor->boundary || !surfaceMesh || !surfaceMesh->IsValid())
        return false;

    anchorDrag_ = {};
    anchorDrag_.anchorId = anchorId;
    anchorDrag_.before = guides.CaptureSnapshot();
    anchorDrag_.surfaceObjectId = surfaceMesh->ObjectId();

    size_t attachedCount = 0u;
    for (const Segment& segment : guides.Segments()) {
        if (segment.anchorA == anchorId || segment.anchorB == anchorId)
            ++attachedCount;
    }
    anchorDrag_.segments.reserve(attachedCount);
    for (const Segment& segment : guides.Segments()) {
        if (segment.anchorA != anchorId && segment.anchorB != anchorId)
            continue;
        AnchorSegmentSlideState state;
        if (BuildAnchorSegmentSlide(guides,
                                    segment,
                                    anchorId,
                                    surfaceMesh,
                                    false,
                                    state)) {
            anchorDrag_.segments.push_back(std::move(state));
        } else {
            anchorDrag_ = {};
            return false;
        }
    }
    if (anchorDrag_.segments.empty()) {
        anchorDrag_ = {};
        return false;
    }
    anchorDrag_.surfaceStamp = surfaceMesh->Stamp();
    activeAnchorId_ = anchorId;
    activeSegmentId_ = -1;
    return true;
}

void RetopoEditController::UpdateAnchorDrag(
    Vec2 screen,
    RetopoGuideModel& guides,
    const RetopoSurfaceProjector& projector,
    const RetopoGuidePicker& picker,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight,
    HoverState& hover,
    const std::shared_ptr<const RetopoMeshIndex>& surfaceMesh) {
    if (anchorDrag_.anchorId < 0)
        return;
    if (!surfaceMesh || !surfaceMesh->IsValid() ||
        surfaceMesh->ObjectId() != anchorDrag_.surfaceObjectId ||
        surfaceMesh->Stamp() != anchorDrag_.surfaceStamp) {
        guides.RestoreSnapshot(anchorDrag_.before);
        anchorDrag_ = {};
        return;
    }
    Anchor* anchor = guides.FindAnchor(anchorDrag_.anchorId);
    if (!anchor)
        return;

    const Vec2 local = projector.ToViewportLocal(screen);

    anchorDrag_.snapAnchorId = -1;
    anchorDrag_.snapSegment = false;
    hover.Clear();

    const std::optional<SurfacePoint> projectedPoint =
        projector.PickSurface(screen);
    SurfacePoint draggedPoint =
        projectedPoint ? *projectedPoint : anchor->point;
    bool hasDragTarget = projectedPoint.has_value();
    const int snapAnchorId =
        picker.PickAnchorExcluding(guides,
                                   projector,
                                   local,
                                   camera,
                                   viewportWidth,
                                   viewportHeight,
                                   picker.AnchorRadiusPixels(settings_.snapPixels),
                                   anchorDrag_.anchorId,
                                   true);
    if (snapAnchorId >= 0) {
        if (const Anchor* snapAnchor = guides.FindAnchor(snapAnchorId)) {
            draggedPoint = snapAnchor->point;
            anchorDrag_.snapAnchorId = snapAnchorId;
            hover.anchorId = snapAnchorId;
            hasDragTarget = true;
        }
    } else {
        const std::optional<SegmentHit> segmentHit =
            picker.PickSegmentExcludingAnchor(guides,
                                              projector,
                                              local,
                                              camera,
                                              viewportWidth,
                                              viewportHeight,
                                              settings_.snapPixels,
                                              anchorDrag_.anchorId,
                                              true);
        if (segmentHit) {
            SurfacePoint snapPoint = draggedPoint;
            if (const Segment* segment =
                    guides.FindSegment(segmentHit->segmentId)) {
                snapPoint =
                    SampleSegmentSurfacePoint(*segment, segmentHit->segmentT);
            }
            snapPoint.world = segmentHit->world;
            draggedPoint = snapPoint;
            anchorDrag_.snapSegment = true;
            anchorDrag_.snapSegmentHit = *segmentHit;
            anchorDrag_.snapSegmentHit.world = draggedPoint.world;
            hover.segmentId = segmentHit->segmentId;
            hover.segmentHit = anchorDrag_.snapSegmentHit;
            hover.hasSegmentHit = true;
            hasDragTarget = true;
        }
    }

    if (!hasDragTarget || (!draggedPoint.objectId.empty() &&
        draggedPoint.objectId != anchorDrag_.surfaceObjectId)) {
        return;
    }

    anchor->point = draggedPoint;
    anchorDrag_.changed = true;

    for (AnchorSegmentSlideState& state : anchorDrag_.segments)
        ApplyAnchorSegmentSlide(guides, state, draggedPoint);
}

RetopoEditCommit RetopoEditController::FinishAnchorDrag(
    RetopoGuideModel& guides) {
    const bool merging =
        anchorDrag_.changed &&
        (anchorDrag_.snapAnchorId >= 0 || anchorDrag_.snapSegment);
    if (anchorDrag_.changed) {
        if (anchorDrag_.snapAnchorId >= 0) {
            guides.MergeAnchorIntoAnchor(anchorDrag_.anchorId,
                                         anchorDrag_.snapAnchorId);
        } else if (anchorDrag_.snapSegment) {
            SurfacePoint snapPoint;
            snapPoint.world = anchorDrag_.snapSegmentHit.world;
            snapPoint.hasNormal = false;
            const int targetAnchorId =
                guides.SplitSegmentAtPoint(anchorDrag_.snapSegmentHit.segmentId,
                                           snapPoint,
                                           anchorDrag_.snapSegmentHit.segmentT,
                                           true);
            if (targetAnchorId >= 0)
                guides.MergeAnchorIntoAnchor(anchorDrag_.anchorId, targetAnchorId);
        }
    }

    RetopoEditCommit commit;
    commit.before = anchorDrag_.before;
    commit.changed = anchorDrag_.changed;
    commit.actionName =
        merging ? "Merge Retopo Anchor" : "Move Retopo Anchor";
    anchorDrag_ = {};
    return commit;
}

bool RetopoEditController::BuildAnchorSegmentSlide(
    RetopoGuideModel& guides,
    const Segment& original,
    int movingAnchorId,
    const std::shared_ptr<const RetopoMeshIndex>& surfaceMesh,
    bool allowMovingPointObjectMismatch,
    AnchorSegmentSlideState& out) {
    Segment working = original;
    guides.EnsureSegmentEndpointControls(working);
    if (working.controls.size() < 2u)
        return false;
    if (!allowMovingPointObjectMismatch && working.controls.size() == 2u) {
        const SurfacePoint a = working.controls.front();
        const SurfacePoint b = working.controls.back();
        working.controls.clear();
        for (int i = 0; i < 5; ++i)
            working.controls.push_back(LerpSurfacePoint(a, b, static_cast<float>(i) / 4.0f));
    }

    out = {};
    out.segmentId = working.id;
    out.movingAtStart = working.anchorA == movingAnchorId;
    out.fixedAnchorId = out.movingAtStart ? working.anchorB : working.anchorA;
    out.originalSegment = working;

    const size_t count = working.controls.size();
    if (count < 3u || !surfaceMesh || !surfaceMesh->IsValid())
        return allowMovingPointObjectMismatch;

    const RetopoMeshIndex* surfaceIndex = surfaceMesh.get();

    const SurfacePoint& movingPoint =
        out.movingAtStart ? working.controls.front() : working.controls.back();
    if (!allowMovingPointObjectMismatch &&
        !movingPoint.objectId.empty() &&
        movingPoint.objectId != surfaceMesh->ObjectId()) {
        return false;
    }

    out.surfaceIndex = surfaceMesh;
    out.surfaceObjectId = surfaceMesh->ObjectId();
    out.surfaceToWorld = surfaceMesh->WorldTransform();
    out.worldToSurface = surfaceMesh->InverseWorldTransform();
    out.originalMovingLocal =
        out.worldToSurface.TransformPoint(movingPoint.world);

    out.particles.reserve(count);
    out.edges.reserve(count - 1u);
    out.supportFaces.reserve(count);

    float maxEdgeLocal = std::max(settings_.sampleSpacing, 0.02f);
    for (size_t i = 0; i + 1u < count; ++i) {
        const Vec3 a = out.worldToSurface.TransformPoint(working.controls[i].world);
        const Vec3 b = out.worldToSurface.TransformPoint(working.controls[i + 1u].world);
        maxEdgeLocal = std::max(maxEdgeLocal, Distance(a, b));
    }

    for (size_t i = 0; i < count; ++i) {
        const SurfacePoint& control = working.controls[i];
        const Vec3 localPos = out.worldToSurface.TransformPoint(control.world);
        Vec3 localNormalHint = {};
        if (control.hasNormal) {
            const auto& m = out.surfaceToWorld.m;
            const Vec3 n = control.normal;
            localNormalHint = Vec3{m[0] * n.x + m[1] * n.y + m[2] * n.z,
                                   m[4] * n.x + m[5] * n.y + m[6] * n.z,
                                   m[8] * n.x + m[9] * n.y + m[10] * n.z};
            if (localNormalHint.LengthSq() > 1.0e-12f)
                localNormalHint = localNormalHint.Normalized();
        }
        int denseFace = control.objectId.empty() || control.objectId == surfaceMesh->ObjectId()
            ? DenseFaceForPoint(*surfaceIndex, control) : -1;
        if (denseFace < 0)
            denseFace = ResolveDenseFaceForLocalPoint(*surfaceIndex, localPos, localNormalHint, maxEdgeLocal * 0.5f);
        PushUniqueFace(out.supportFaces, denseFace);

        const bool atStart = i == 0u;
        const bool atEnd = i + 1u == count;
        const bool fixedEndpoint =
            (out.movingAtStart && atEnd) || (!out.movingAtStart && atStart);
        const float t = static_cast<float>(i) /
                        static_cast<float>(count - 1u);
        const float fromFixed =
            out.movingAtStart ? 1.0f - t : t;

        SurfaceSlideParticleInput particle;
        particle.id = static_cast<int>(i);
        particle.localPosition = localPos;
        particle.localNormalHint = localNormalHint;
        particle.weight =
            fixedEndpoint ? 0.0f : SmoothAnchorSlideWeight(fromFixed);
        particle.output = !atStart && !atEnd;
        particle.pinned = fixedEndpoint;
        particle.denseFaceHint = denseFace;
        out.particles.push_back(particle);
    }

    for (size_t i = 0; i + 1u < count; ++i) {
        SurfaceSlideEdgeInput edge;
        edge.a = static_cast<int>(i);
        edge.b = static_cast<int>(i + 1u);
        edge.restLength =
            Distance(out.particles[i].localPosition,
                out.particles[i + 1u].localPosition);
        out.edges.push_back(edge);
    }

    int seedDenseFace = movingPoint.objectId.empty() || movingPoint.objectId == surfaceMesh->ObjectId()
        ? DenseFaceForPoint(*surfaceIndex, movingPoint) : -1;
    if (seedDenseFace < 0) {
        Vec3 seedNormalHint = {};
        if (movingPoint.hasNormal) {
            const auto& m = out.surfaceToWorld.m;
            const Vec3 n = movingPoint.normal;
            seedNormalHint = Vec3{m[0] * n.x + m[1] * n.y + m[2] * n.z,
                                  m[4] * n.x + m[5] * n.y + m[6] * n.z,
                                  m[8] * n.x + m[9] * n.y + m[10] * n.z};
            if (seedNormalHint.LengthSq() > 1.0e-12f)
                seedNormalHint = seedNormalHint.Normalized();
        }
        seedDenseFace = ResolveDenseFaceForLocalPoint(*surfaceIndex, out.originalMovingLocal, seedNormalHint, maxEdgeLocal * 0.5f);
    }
    PushUniqueFace(out.supportFaces, seedDenseFace);

    SurfaceSlideBuildInput input;
    input.surfaceIndex = surfaceIndex;
    input.seedDenseFace = seedDenseFace;
    input.seedLocalPoint = out.originalMovingLocal;
    input.particles = std::span<const SurfaceSlideParticleInput>(
        out.particles.data(),
        out.particles.size());
    input.edges =
        std::span<const SurfaceSlideEdgeInput>(out.edges.data(),
                                               out.edges.size());
    input.supportDenseFaces =
        std::span<const int>(out.supportFaces.data(), out.supportFaces.size());
    input.settings = RetopoNudgeSlideSettings(settings_);
    if (!allowMovingPointObjectMismatch) {
        input.settings.supportRings = 1;
        input.settings.fieldSmoothingIterations = 0;
    }
    out.hasSolver = out.solver.Build(input);
    out.energyDeformation = !allowMovingPointObjectMismatch;
    if (out.hasSolver && out.energyDeformation)
        out.hasSolver = out.solver.PrepareCurveDeformation();
    return allowMovingPointObjectMismatch || out.hasSolver;
}

void RetopoEditController::ApplyAnchorSegmentSlide(
    RetopoGuideModel& guides,
    AnchorSegmentSlideState& state,
    const SurfacePoint& draggedPoint) {
    Segment* segment = guides.FindSegment(state.segmentId);
    if (!segment)
        return;

    segment->controls = state.originalSegment.controls;
    if (segment->controls.size() < 2u) {
        guides.RebuildSegment(*segment);
        return;
    }

    const Anchor* fixedAnchor = guides.FindAnchor(state.fixedAnchorId);
    const SurfacePoint fixedPoint = state.originalSegment.anchorA == state.originalSegment.anchorB
        ? draggedPoint
        : fixedAnchor ? fixedAnchor->point
                      : (state.movingAtStart ? state.originalSegment.controls.back()
                                             : state.originalSegment.controls.front());

    if (state.hasSolver) {
        const Vec3 targetLocal =
            state.worldToSurface.TransformPoint(draggedPoint.world);
        SurfaceSlideWalkStats stats;
        if (state.energyDeformation) {
            const bool loop = state.originalSegment.anchorA == state.originalSegment.anchorB;
            const SurfacePoint& a = (state.movingAtStart || loop) ? draggedPoint : fixedPoint;
            const SurfacePoint& b = (!state.movingAtStart || loop) ? draggedPoint : fixedPoint;
            state.solver.SolveCurveEndpoints(state.worldToSurface.TransformPoint(a.world),
                DenseFaceForPoint(*state.surfaceIndex, a), state.worldToSurface.TransformPoint(b.world),
                DenseFaceForPoint(*state.surfaceIndex, b), stats);
        } else {
            state.solver.Solve(targetLocal - state.originalMovingLocal, stats);
        }
        state.outputs.clear();
        state.solver.AppendOutputs(state.outputs);

        const size_t count = segment->controls.size();
        for (const SurfaceSlideParticleOutput& output : state.outputs) {
            if (output.id <= 0 || static_cast<size_t>(output.id) + 1u >= count)
                continue;
            SurfacePoint& control =
                segment->controls[static_cast<size_t>(output.id)];
            ApplySlideOutputToSurfacePoint(output,
                                           control,
                                           state.surfaceToWorld,
                                           state.surfaceIndex,
                                           state.surfaceObjectId);
        }
    }

    if (state.movingAtStart) {
        segment->controls.front() = draggedPoint;
        segment->controls.back() = fixedPoint;
    } else {
        segment->controls.front() = fixedPoint;
        segment->controls.back() = draggedPoint;
    }
    guides.EnsureSegmentEndpointControls(*segment);
    segment->renderPoints =
        BuildStableNudgeRenderPoints(segment->controls, settings_);
}

bool RetopoEditController::BeginSegmentNudge(
    int segmentId,
    Vec2 startScreen,
    const SurfacePoint& startPoint,
    float segmentT,
    RetopoGuideModel& guides,
    const RetopoSurfaceProjector& projector,
    const std::shared_ptr<const RetopoMeshIndex>& surfaceMesh,
    const CameraState& camera,
    int viewportHeight) {
    Segment* segment = guides.FindSegment(segmentId);
    if (!segment || segment->boundary || !surfaceMesh || !surfaceMesh->IsValid())
        return false;
    const RetopoMeshIndex* surfaceIndex = surfaceMesh.get();

    const Snapshot before = guides.CaptureSnapshot();
    const float effectiveCenterT =
        RetopoCurveProcessor::PrepareSegmentForNudge(
            guides,
            *segment,
            startPoint,
            segmentT,
            projector,
            settings_);

    const size_t count = segment->controls.size();
    if (count < 3u) {
        guides.RestoreSnapshot(before);
        return false;
    }

    segmentNudge_ = {};
    segmentNudge_.segmentId = segmentId;
    segmentNudge_.startScreen = startScreen;
    segmentNudge_.startPoint = startPoint;
    segmentNudge_.centerT = effectiveCenterT;
    segmentNudge_.originalSegment = *segment;
    segmentNudge_.before = before;
    segmentNudge_.surfaceIndex = surfaceMesh;
    segmentNudge_.surfaceObjectId = surfaceMesh->ObjectId();
    segmentNudge_.surfaceStamp = surfaceMesh->Stamp();
    segmentNudge_.surfaceToWorld = surfaceMesh->WorldTransform();
    segmentNudge_.worldToSurface = surfaceMesh->InverseWorldTransform();
    CacheScreenSlideBasis(camera,
                          startPoint.world,
                          viewportHeight,
                          segmentNudge_.worldRight,
                          segmentNudge_.worldUp,
                          segmentNudge_.worldPerPixel);

    segmentNudge_.particles.clear();
    segmentNudge_.edges.clear();
    segmentNudge_.supportFaces.clear();
    segmentNudge_.outputs.clear();
    segmentNudge_.particles.reserve(count);
    segmentNudge_.edges.reserve(count - 1u);
    segmentNudge_.supportFaces.reserve(count);

    const size_t protectedIndex =
        NearestInteriorControlIndex(count, effectiveCenterT);
    const float centerT =
        static_cast<float>(protectedIndex) / static_cast<float>(count - 1u);
    float maxEdgeLocal = std::max(settings_.sampleSpacing, 0.02f);
    for (size_t i = 0; i + 1u < count; ++i) {
        const Vec3 a = segmentNudge_.worldToSurface.TransformPoint(segment->controls[i].world);
        const Vec3 b = segmentNudge_.worldToSurface.TransformPoint(segment->controls[i + 1u].world);
        maxEdgeLocal = std::max(maxEdgeLocal, Distance(a, b));
    }

    for (size_t i = 0; i < count; ++i) {
        const SurfacePoint& control = segment->controls[i];
        const Vec3 localPos = segmentNudge_.worldToSurface.TransformPoint(control.world);
        Vec3 localNormalHint = {};
        if (control.hasNormal) {
            const auto& m = segmentNudge_.surfaceToWorld.m;
            const Vec3 n = control.normal;
            localNormalHint = Vec3{m[0] * n.x + m[1] * n.y + m[2] * n.z,
                                   m[4] * n.x + m[5] * n.y + m[6] * n.z,
                                   m[8] * n.x + m[9] * n.y + m[10] * n.z};
            if (localNormalHint.LengthSq() > 1.0e-12f)
                localNormalHint = localNormalHint.Normalized();
        }
        int denseFace = control.objectId.empty() || control.objectId == surfaceMesh->ObjectId()
            ? DenseFaceForPoint(*surfaceIndex, control) : -1;
        if (denseFace < 0)
            denseFace = ResolveDenseFaceForLocalPoint(*surfaceIndex, localPos, localNormalHint, maxEdgeLocal * 0.5f);
        PushUniqueFace(segmentNudge_.supportFaces, denseFace);
        const bool endpoint = i == 0u || i + 1u == count;
        const float t = static_cast<float>(i) / static_cast<float>(count - 1u);
        SurfaceSlideParticleInput particle;
        particle.id = static_cast<int>(i);
        particle.localPosition = localPos;
        particle.localNormalHint = localNormalHint;
        particle.weight = endpoint ? 0.0f : BeamNudgeWeight(t, centerT);
        particle.output = !endpoint;
        particle.pinned = endpoint;
        particle.denseFaceHint = denseFace;
        segmentNudge_.particles.push_back(particle);
    }

    for (size_t i = 0; i + 1u < count; ++i) {
        SurfaceSlideEdgeInput edge;
        edge.a = static_cast<int>(i);
        edge.b = static_cast<int>(i + 1u);
        edge.restLength =
            Distance(segmentNudge_.particles[i].localPosition,
                segmentNudge_.particles[i + 1u].localPosition);
        segmentNudge_.edges.push_back(edge);
    }

    const Vec3 seedLocalPoint =
        segmentNudge_.worldToSurface.TransformPoint(startPoint.world);
    Vec3 seedNormalHint = {};
    if (startPoint.hasNormal) {
        const auto& m = segmentNudge_.surfaceToWorld.m;
        const Vec3 n = startPoint.normal;
        seedNormalHint = Vec3{m[0] * n.x + m[1] * n.y + m[2] * n.z,
                              m[4] * n.x + m[5] * n.y + m[6] * n.z,
                              m[8] * n.x + m[9] * n.y + m[10] * n.z};
        if (seedNormalHint.LengthSq() > 1.0e-12f)
            seedNormalHint = seedNormalHint.Normalized();
    }
    int seedDenseFace = startPoint.objectId.empty() || startPoint.objectId == surfaceMesh->ObjectId()
        ? DenseFaceForPoint(*surfaceIndex, startPoint) : -1;
    if (seedDenseFace < 0)
        seedDenseFace = ResolveDenseFaceForLocalPoint(*surfaceIndex, seedLocalPoint, seedNormalHint, maxEdgeLocal * 0.5f);
    PushUniqueFace(segmentNudge_.supportFaces, seedDenseFace);

    SurfaceSlideBuildInput input;
    input.surfaceIndex = surfaceIndex;
    input.seedDenseFace = seedDenseFace;
    input.seedLocalPoint = seedLocalPoint;
    input.particles = std::span<const SurfaceSlideParticleInput>(
        segmentNudge_.particles.data(),
        segmentNudge_.particles.size());
    input.edges = std::span<const SurfaceSlideEdgeInput>(
        segmentNudge_.edges.data(),
        segmentNudge_.edges.size());
    input.supportDenseFaces = std::span<const int>(
        segmentNudge_.supportFaces.data(),
        segmentNudge_.supportFaces.size());
    input.settings = RetopoNudgeSlideSettings(settings_);
    if (!segmentNudge_.solver.Build(input)) {
        guides.RestoreSnapshot(before);
        segmentNudge_ = {};
        return false;
    }

    activeSegmentId_ = segmentId;
    activeAnchorId_ = -1;
    return true;
}

void RetopoEditController::UpdateSegmentNudge(
    Vec2 screen,
    RetopoGuideModel& guides,
    const RetopoSurfaceProjector& projector,
    const std::shared_ptr<const RetopoMeshIndex>& surfaceMesh) {
    (void)projector;
    if (segmentNudge_.segmentId < 0)
        return;
    if (!surfaceMesh || !surfaceMesh->IsValid() ||
        surfaceMesh->ObjectId() != segmentNudge_.surfaceObjectId ||
        surfaceMesh->Stamp() != segmentNudge_.surfaceStamp) {
        guides.RestoreSnapshot(segmentNudge_.before);
        segmentNudge_ = {};
        return;
    }
    Segment* segment = guides.FindSegment(segmentNudge_.segmentId);
    if (!segment)
        return;

    const size_t count = segmentNudge_.originalSegment.controls.size();
    if (count < 3u || segmentNudge_.solver.Empty())
        return;

    const std::vector<SurfacePoint>& originalControls =
        segmentNudge_.originalSegment.controls;
    segment->controls = originalControls;
    const float worldDeltaX =
        (screen.x - segmentNudge_.startScreen.x) * segmentNudge_.worldPerPixel;
    const float worldDeltaY =
        -(screen.y - segmentNudge_.startScreen.y) * segmentNudge_.worldPerPixel;
    const Vec3 worldDelta =
        segmentNudge_.worldRight * worldDeltaX +
        segmentNudge_.worldUp * worldDeltaY;
    const Vec3 localDelta =
        segmentNudge_.worldToSurface.TransformVector(worldDelta);

    SurfaceSlideWalkStats stats;
    segmentNudge_.solver.Solve(localDelta, stats);
    segmentNudge_.outputs.clear();
    segmentNudge_.solver.AppendOutputs(segmentNudge_.outputs);
    for (const SurfaceSlideParticleOutput& output : segmentNudge_.outputs) {
        if (output.id <= 0 || static_cast<size_t>(output.id) + 1u >= count)
            continue;

        SurfacePoint& control =
            segment->controls[static_cast<size_t>(output.id)];
        ApplySlideOutputToSurfacePoint(output,
                                       control,
                                       segmentNudge_.surfaceToWorld,
                                       segmentNudge_.surfaceIndex,
                                       segmentNudge_.surfaceObjectId);
    }

    guides.EnsureSegmentEndpointControls(*segment);
    segment->renderPoints =
        BuildStableNudgeRenderPoints(segment->controls, settings_);
    segmentNudge_.changed = true;
}

RetopoEditCommit RetopoEditController::FinishSegmentNudge(
    RetopoGuideModel& guides) {
    if (segmentNudge_.segmentId < 0)
        return {};
    if (!segmentNudge_.changed)
        guides.RestoreSnapshot(segmentNudge_.before);

    RetopoEditCommit commit;
    commit.before = segmentNudge_.before;
    commit.changed = segmentNudge_.changed;
    commit.actionName = "Nudge Retopo Segment";
    segmentNudge_ = {};
    return commit;
}

} // namespace clay::retopo
