#include "tool/RetopoSurfaceProjector.h"

#include "RetopoPreviewHelpers.h"
#include "tool/RetopoGeometry.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_set>
#include <vector>

namespace clay::retopo {
namespace {

bool FaceWithinRings(const RetopoMeshIndex& index,
                     int startFace,
                     int targetFace,
                     int maxRings) {
    if (startFace == targetFace)
        return true;
    if (maxRings < 0)
        return true;
    if (startFace < 0 || targetFace < 0)
        return true;

    std::vector<int> frontier;
    std::vector<int> nextFrontier;
    std::unordered_set<int> visited;
    visited.reserve(128);
    frontier.reserve(32);
    nextFrontier.reserve(32);

    visited.insert(startFace);
    frontier.push_back(startFace);

    for (int ring = 0; ring < maxRings && !frontier.empty(); ++ring) {
        nextFrontier.clear();
        for (int face : frontier) {
            for (int adjacent : index.AdjacentFacesDense(face)) {
                if (adjacent == targetFace)
                    return true;
                if (!visited.insert(adjacent).second)
                    continue;
                nextFrontier.push_back(adjacent);
            }
        }
        frontier.swap(nextFrontier);
    }

    return false;
}

bool FaceWithinRings(const RetopoMeshIndex& index,
                     FaceId startFace,
                     FaceId targetFace,
                     int maxRings) {
    if (maxRings < 0 || startFace == targetFace)
        return true;
    if (!startFace.IsValid() || !targetFace.IsValid())
        return true;

    const std::optional<int> startDense = index.DenseFace(startFace);
    const std::optional<int> targetDense = index.DenseFace(targetFace);
    if (!startDense || !targetDense)
        return true;

    return FaceWithinRings(index, *startDense, *targetDense, maxRings);
}

float SceneProjectionRadius(const RetopoSurfaceProjector& projector,
                            float defaultSpacing) {
    BoundingBox3 bounds;
    const auto meshes = projector.CollectVisibleMeshes(projector.ReferenceObjectIds(), false);
    for (const auto& mesh : meshes) {
        if (mesh && mesh->WorldBounds().IsValid())
            bounds.Expand(mesh->WorldBounds());
    }
    if (!bounds.IsValid() && !projector.ReferenceObjectIds().empty()) {
        const auto allMeshes = projector.CollectVisibleMeshes({}, false);
        for (const auto& mesh : allMeshes) {
            if (mesh && mesh->WorldBounds().IsValid())
                bounds.Expand(mesh->WorldBounds());
        }
    }
    if (!bounds.IsValid())
        return std::max(defaultSpacing * 64.0f, 1.0f);

    const float diagonal = bounds.Extent().Length();
    if (!std::isfinite(diagonal) || diagonal <= 1.0e-5f)
        return std::max(defaultSpacing * 64.0f, 1.0f);

    return std::clamp(std::max(defaultSpacing * 64.0f, diagonal * 0.25f),
                      defaultSpacing * 8.0f,
                      diagonal);
}

} // namespace

std::shared_ptr<const RetopoMeshIndex> RetopoSurfaceProjector::ResolveMesh(
    const std::string& id,
    bool acquireBvh) const {
    if (!HasScene() || id.empty() || IsExcludedSurface(id))
        return {};
    if (!standaloneMeshes_.empty()) {
        for (const auto& m : standaloneMeshes_) {
            if (m && m->IsValid() && m->ObjectId() == id)
                return m;
        }
        return {};
    }
    return GetRetopoMeshCache().Acquire(id, cmdCtx_, true, acquireBvh);
}

std::vector<std::shared_ptr<const RetopoMeshIndex>> RetopoSurfaceProjector::CollectVisibleMeshes(
    const std::vector<std::string>& allowedIds,
    bool acquireBvh) const {
    if (!standaloneMeshes_.empty()) {
        std::vector<std::shared_ptr<const RetopoMeshIndex>> out;
        out.reserve(standaloneMeshes_.size());
        for (const auto& m : standaloneMeshes_) {
            if (!m || !m->IsValid() || IsExcludedSurface(m->ObjectId()))
                continue;
            if (!allowedIds.empty() &&
                std::find(allowedIds.begin(), allowedIds.end(), m->ObjectId()) == allowedIds.end()) {
                continue;
            }
            out.push_back(m);
        }
        return out;
    }
    return GetRetopoMeshCache().CollectVisibleMeshes(cmdCtx_, allowedIds, excludedObjectId_, true, acquireBvh);
}

Vec2 RetopoSurfaceProjector::ToViewportLocal(Vec2 screen) const {
    if (!viewport_)
        return screen;
    return ModelingToolPlacement::ToViewportLocal(*viewport_, screen);
}

Vec2 RetopoSurfaceProjector::ToViewportScreen(Vec2 local) const {
    if (!viewport_)
        return local;
    return ModelingToolPlacement::ToViewportScreen(*viewport_, local);
}

float RetopoSurfaceProjector::DefaultWorldSpacing() const {
    if (!HasScene())
        return 0.05f;
    float extent = 0.0f;
    auto measure = [&](const std::shared_ptr<const RetopoMeshIndex>& mesh) {
        if (!mesh || !mesh->IsValid() || IsExcludedSurface(mesh->ObjectId()))
            return;
        const auto& bounds = mesh->WorldBounds();
        if (!bounds.IsValid())
            return;
        const Vec3 size = bounds.Extent();
        const float candidate = std::max({size.x, size.y, size.z});
        if (std::isfinite(candidate))
            extent = std::max(extent, candidate);
    };

    for (const auto& id : referenceObjectIds_)
        measure(ResolveMesh(id, false));
    if (referenceObjectIds_.empty()) {
        const auto visible = CollectVisibleMeshes({}, false);
        for (const auto& mesh : visible)
            measure(mesh);
    }
    // About 24 edges across the longest reference dimension, at any unit scale.
    return extent > 1.0e-5f ? std::max(extent / 24.0f, 1.0e-5f) : 0.05f;
}

Vec3 RetopoSurfaceProjector::CameraFacingDragPlaneNormal() const {
    if (!viewport_)
        return {0.0f, 0.0f, -1.0f};
    return ModelingToolPlacement::CameraFacingDragPlaneNormal(*viewport_);
}

std::optional<Vec3> RetopoSurfaceProjector::ViewPlaneDragDelta(
    Vec2 startScreen,
    Vec2 currentScreen,
    Vec3 planePoint,
    Vec3 planeNormal) const {
    if (!HasScene() || !viewport_ || planeNormal.LengthSq() <= 1.0e-12f)
        return std::nullopt;

    Vec3 startWorld;
    Vec3 currentWorld;
    if (!ModelingToolPlacement::ProjectScreenToDragPlane(
            *viewport_,
            startScreen,
            planePoint,
            planeNormal,
            startWorld)) {
        return std::nullopt;
    }
    if (!ModelingToolPlacement::ProjectScreenToDragPlane(
            *viewport_,
            currentScreen,
            planePoint,
            planeNormal,
            currentWorld)) {
        return std::nullopt;
    }

    return currentWorld - startWorld;
}

bool RetopoSurfaceProjector::IsWorldPointVisible(
    Vec3 world,
    const CameraState& camera,
    const SurfacePoint* sourceFrame,
    float footprintPixels) const {
    if (!HasScene())
        return true;

    Vec3 viewDirection = camera.target - camera.position;
    if (viewDirection.LengthSq() <= 1.0e-12f)
        return true;
    viewDirection = viewDirection.Normalized();

    const float targetDepth = (world - camera.position).Dot(viewDirection);
    const float nearDepth = std::max(camera.nearClip, 0.01f);
    if (targetDepth <= nearDepth)
        return false;

    Ray visibilityRay;
    if (camera.projection == CameraProjection::Perspective) {
        visibilityRay.direction = (world - camera.position).Normalized();
        visibilityRay.origin = camera.position + (world - camera.position) * (nearDepth / targetDepth);
    } else {
        visibilityRay.direction = viewDirection;
        visibilityRay.origin = world - viewDirection * (targetDepth - nearDepth);
    }
    const std::optional<SurfacePoint> frontmost = PickSurfaceRay(visibilityRay);
    if (!frontmost)
        return true;

    const float frontDepth = (frontmost->world - camera.position).Dot(viewDirection);
    const float magnitude = std::max({std::abs(targetDepth), std::abs(frontDepth),
        std::abs(world.x), std::abs(world.y), std::abs(world.z),
        std::abs(camera.position.x), std::abs(camera.position.y), std::abs(camera.position.z)});
    const float tolerance = std::max(1e-6f,
        magnitude * std::numeric_limits<float>::epsilon() * 8.0f);
    if (frontDepth + tolerance >= targetDepth)
        return true;

    if (!sourceFrame || !HasUsableNormal(*sourceFrame) || sourceFrame->objectId.empty() || !viewport_)
        return false;
    const float vpHeight = std::max(1.0f, viewport_->viewport_height);
    const float pixelWorld = camera.projection == CameraProjection::Perspective
        ? 2.0f * targetDepth * std::tan(camera.fovy * 3.14159265358979323846f / 360.0f) / vpHeight
        : 2.0f * camera.fovy / vpHeight;
    const float radius = std::max(tolerance * 8.0f, pixelWorld * footprintPixels);
    SurfacePoint frame = *sourceFrame;
    frame.world = world;
    const auto mapped = TryProjectWorldAlongNormalToSurface(
        world, frame.normal, frame, radius, radius, -1.0f, true, 2);
    if (!mapped || !HasUsableNormal(*mapped) ||
        mapped->normal.Normalized().Dot(frame.normal.Normalized()) < 0.5f)
        return false;
    return IsWorldPointVisible(mapped->world, camera);
}

std::optional<SurfacePoint> RetopoSurfaceProjector::PickSurface(Vec2 screen) const {
    if (!HasScene() || !viewport_)
        return std::nullopt;
    const Ray ray = ModelingToolPlacement::GetInteractiveRay(*viewport_, screen);
    return PickSurfaceRay(ray);
}

std::optional<SurfacePoint> RetopoSurfaceProjector::PickSurfaceRay(
    const Ray& ray,
    bool frontFaceOnly,
    const std::string& preferredId,
    bool sourceOnly) const {
    if (!HasScene())
        return std::nullopt;

    std::vector<std::shared_ptr<const RetopoMeshIndex>> candidates;
    if (sourceOnly && !preferredId.empty()) {
        if (!IsExcludedSurface(preferredId)) {
            if (auto m = ResolveMesh(preferredId, true))
                candidates.push_back(std::move(m));
        }
    } else {
        candidates = CollectVisibleMeshes({}, true);
    }

    std::optional<RetopoSurfaceHit> bestHit;
    for (const auto& mesh : candidates) {
        if (!mesh || !mesh->IsValid())
            continue;
        const RayHit boxHit = RayIntersectsBox(ray, mesh->WorldBounds());
        if (!boxHit.hit)
            continue;
        if (bestHit && boxHit.distance > bestHit->distance + 1.0e-4f)
            continue;

        const auto hit = mesh->RaycastWorld(ray, frontFaceOnly);
        if (!hit || !hit->hit)
            continue;
        if (!bestHit || hit->distance < bestHit->distance - 1.0e-5f ||
            (std::fabs(hit->distance - bestHit->distance) <= 1.0e-5f &&
             !preferredId.empty() && hit->objectId == preferredId && bestHit->objectId != preferredId)) {
            bestHit = hit;
        }
    }

    if (!bestHit)
        return std::nullopt;

    SurfacePoint point;
    point.world = bestHit->worldPos;
    point.normal = bestHit->hasNormal ? bestHit->normal : Vec3{0.0f, 1.0f, 0.0f};
    point.hasNormal = bestHit->hasNormal;
    point.objectId = bestHit->objectId;
    point.faceId = bestHit->faceId;
    return point;
}

SurfacePoint RetopoSurfaceProjector::ProjectWorldGuessToSurface(
    Vec3 world,
    const SurfacePoint& fallback) const {
    SurfacePoint result = fallback;
    result.world = world;

    if (!HasScene() || !viewport_)
        return result;

    const CameraState camera = CameraStateFromViewportCamera(*viewport_);
    const int viewportWidth = std::max(1, static_cast<int>(viewport_->viewport_width));
    const int viewportHeight = std::max(1, static_cast<int>(viewport_->viewport_height));
    SelectionProjector projector(camera, viewportWidth, viewportHeight);
    if (!projector.IsInFront(world))
        return result;

    const Vec2 local = projector.ToScreen(world);
    std::optional<SurfacePoint> projected = PickSurface(ToViewportScreen(local));
    if (projected)
        return *projected;
    return result;
}

SurfacePoint RetopoSurfaceProjector::ProjectWorldAlongNormalToSurface(
    Vec3 world,
    Vec3 normal,
    const SurfacePoint& fallback) const {
    SurfacePoint result = fallback;
    result.world = world;

    if (!HasScene())
        return result;

    const float maxDistance =
        SceneProjectionRadius(*this, std::max(DefaultWorldSpacing(), 1.0e-4f));
    const std::optional<SurfacePoint> projected =
        TryProjectWorldAlongNormalToSurface(world,
                                            normal,
                                            fallback,
                                            maxDistance,
                                            std::numeric_limits<float>::max(),
                                            -1.0f,
                                            false);
    if (projected)
        return *projected;
    return result;
}

SurfacePoint RetopoSurfaceProjector::ProjectWorldLocallyToSurface(
    Vec3 world,
    const SurfacePoint& fallback) const {
    SurfacePoint result = fallback;
    result.world = world;

    if (!HasScene())
        return result;

    Vec3 normal = fallback.normal;
    if (normal.LengthSq() <= 1.0e-12f)
        return result;
    normal = normal.Normalized();

    const float spacing = std::max(DefaultWorldSpacing(), 1.0e-4f);
    const float maxDistance = std::max(spacing * 10.0f, 0.01f);
    const bool restrictToSource = !fallback.objectId.empty();
    const std::optional<SurfacePoint> projected =
        TryProjectWorldAlongNormalToSurface(world,
                                            normal,
                                            result,
                                            maxDistance,
                                            maxDistance,
                                            -0.35f,
                                            restrictToSource,
                                            12);
    if (projected)
        return *projected;

    return result;
}

std::optional<SurfacePoint> RetopoSurfaceProjector::TryProjectWorldAlongNormalToSurface(
    Vec3 world,
    Vec3 normal,
    const SurfacePoint& fallback,
    float maxRayDistance,
    float maxFallbackDistance,
    float minNormalDot,
    bool restrictToFallbackObject,
    int maxFaceRings) const {
    if (!HasScene())
        return std::nullopt;

    Vec3 axis = normal;
    if (axis.LengthSq() <= 1.0e-12f && fallback.hasNormal)
        axis = fallback.normal;
    if (axis.LengthSq() <= 1.0e-12f)
        return std::nullopt;
    axis = axis.Normalized();

    if (!std::isfinite(maxRayDistance) || maxRayDistance <= 0.0f) {
        maxRayDistance = SceneProjectionRadius(
            *this, std::max(DefaultWorldSpacing(), 1.0e-4f));
    }
    if (!std::isfinite(maxFallbackDistance) || maxFallbackDistance <= 0.0f)
        maxFallbackDistance = std::numeric_limits<float>::max();

    Vec3 fallbackNormal = fallback.normal;
    if (fallbackNormal.LengthSq() > 1.0e-12f)
        fallbackNormal = fallbackNormal.Normalized();

    struct Candidate {
        SurfacePoint point;
        float distance = std::numeric_limits<float>::max();
    };

    auto cast = [&](Vec3 direction,
                    bool sourceOnly) -> std::optional<Candidate> {
        Ray ray;
        const float magnitude = std::max({std::abs(world.x), std::abs(world.y), std::abs(world.z)});
        const float offset = std::max(1e-6f, magnitude * std::numeric_limits<float>::epsilon() * 2.0f);
        ray.origin = world - direction * offset;
        ray.direction = direction;

        const std::optional<SurfacePoint> hitPt =
            PickSurfaceRay(ray, false, fallback.objectId, sourceOnly);
        if (!hitPt)
            return std::nullopt;

        const float distance = Distance(hitPt->world, world);
        if (!std::isfinite(distance) || distance > maxRayDistance)
            return std::nullopt;

        SurfacePoint point = fallback;
        point.world = hitPt->world;
        point.normal = hitPt->hasNormal ? hitPt->normal : fallback.normal;
        point.hasNormal = hitPt->hasNormal || fallback.hasNormal;
        point.objectId = !hitPt->objectId.empty() ? hitPt->objectId : fallback.objectId;
        point.faceId = hitPt->faceId;

        if (maxFaceRings >= 0 &&
            restrictToFallbackObject &&
            !fallback.objectId.empty() &&
            point.objectId == fallback.objectId) {
            const auto mesh = ResolveMesh(point.objectId, false);
            if (mesh && !FaceWithinRings(*mesh, fallback.faceId, point.faceId, maxFaceRings))
                return std::nullopt;
        }

        const float fallbackDistance = Distance(point.world, fallback.world);
        if (!std::isfinite(fallbackDistance) || fallbackDistance > maxFallbackDistance)
            return std::nullopt;

        if (minNormalDot > -1.0f &&
            fallback.hasNormal &&
            fallbackNormal.LengthSq() > 1.0e-12f &&
            point.hasNormal &&
            point.normal.LengthSq() > 1.0e-12f) {
            const Vec3 pointNormal = point.normal.Normalized();
            if (pointNormal.Dot(fallbackNormal) < minNormalDot)
                return std::nullopt;
        }

        if (restrictToFallbackObject &&
            !fallback.objectId.empty() &&
            point.objectId != fallback.objectId) {
            return std::nullopt;
        }

        return Candidate{point, distance};
    };

    auto choose = [](std::optional<Candidate>& best,
                     std::optional<Candidate> candidate) {
        if (!candidate)
            return;
        if (!best || candidate->distance < best->distance)
            best = std::move(candidate);
    };

    auto project = [&](bool sourceOnly) -> std::optional<Candidate> {
        std::optional<Candidate> best;
        choose(best, cast(axis, sourceOnly));
        choose(best, cast(axis * -1.0f, sourceOnly));
        return best;
    };

    if (restrictToFallbackObject) {
        if (std::optional<Candidate> candidate = project(!fallback.objectId.empty()))
            return candidate->point;
        return std::nullopt;
    }

    if (!fallback.objectId.empty()) {
        if (std::optional<Candidate> candidate = project(true))
            return candidate->point;
    }
    if (std::optional<Candidate> candidate = project(false))
        return candidate->point;

    return std::nullopt;
}

} // namespace clay::retopo
